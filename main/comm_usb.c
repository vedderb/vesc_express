/*
	Copyright 2022 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "conf_general.h"
#include "commands.h"
#include "comm_usb.h"
#include "packet.h"
#include "soc/soc_caps.h"

#if defined(HW_USE_USB_RAW) && !SOC_USB_SERIAL_JTAG_SUPPORTED
#error "HW_USE_USB_RAW requires USB Serial/JTAG"
#endif

#if SOC_USB_SERIAL_JTAG_SUPPORTED

#include <stdbool.h>
#include "esp_system.h"
#include "hal/usb_serial_jtag_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_private/periph_ctrl.h"
#include "driver/usb_serial_jtag.h"

#ifdef HW_USE_USB_CDC
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"

#if CONFIG_TINYUSB_CDC_COUNT != 2
#error "HW_USE_USB_CDC requires two CDC interfaces"
#endif
#endif

static PACKET_STATE_t packet_state;
static SemaphoreHandle_t send_mutex;

#ifdef HW_USE_USB_RAW
static StreamBufferHandle_t raw_rx;
static bool use_vesc = true;
static bool reset_packet;

void comm_usb_use_vesc_decoder(bool use) {
	if (!send_mutex) {
		use_vesc = use;
		return;
	}

	xSemaphoreTake(send_mutex, portMAX_DELAY);
	if (use_vesc != use) {
		use_vesc = use;
		reset_packet = true;
		if (raw_rx) {
			xStreamBufferReset(raw_rx);
		}
	}
	xSemaphoreGive(send_mutex);
}

unsigned int comm_usb_read_raw(uint8_t *data, unsigned int len) {
	if (!raw_rx || !len || !xSemaphoreTake(send_mutex, 0)) {
		return 0;
	}

	unsigned int read = use_vesc ? 0 : xStreamBufferReceive(raw_rx, data, len, 0);
	xSemaphoreGive(send_mutex);
	return read;
}
#endif

static void rx_task(void *arg) {
	for (;;) {
#ifdef HW_USE_USB_RAW
		uint8_t buf[64];
		int len = usb_serial_jtag_read_bytes(buf, sizeof(buf), portMAX_DELAY);

		xSemaphoreTake(send_mutex, portMAX_DELAY);
		if (reset_packet) {
			packet_reset(&packet_state);
			reset_packet = false;
		}

		bool vesc = use_vesc;
		if (!vesc && raw_rx && len > 0) {
			xStreamBufferSend(raw_rx, buf, len, 0);
		}
		xSemaphoreGive(send_mutex);

		if (vesc) {
			for (int i = 0;i < len;i++) {
				packet_process_byte(buf[i], &packet_state);
			}
		}
#else
		uint8_t buf[1];
		usb_serial_jtag_read_bytes(buf, 1, portMAX_DELAY);
		packet_process_byte(buf[0], &packet_state);
#endif
	}
}

static void process_packet(unsigned char *data, unsigned int len) {
	commands_process_packet(data, len, comm_usb_send_packet);
}

static unsigned int write_bytes(const uint8_t *buffer, unsigned int len, TickType_t wait) {
	unsigned int sent = 0;
	int fail_cnt = 0;

	while (sent < len) {
		int to_send = len - sent;
		if (to_send > 150) {
			to_send = 150;
		}

		unsigned int sent_now = usb_serial_jtag_write_bytes(buffer + sent, to_send, wait);
		sent += sent_now;

		if (sent_now == 0) {
			fail_cnt++;
			if (!wait || fail_cnt >= 3) {
				break;
			}
		} else {
			fail_cnt = 0;
		}
	}

	return sent;
}

static void send_packet_raw(unsigned char *buffer, unsigned int len) {
#ifdef HW_USE_USB_RAW
	if (!use_vesc) {
		return;
	}
#endif

	write_bytes(buffer, len, 10);
}

#ifdef HW_USE_USB_RAW
unsigned int comm_usb_write_raw(const uint8_t *data, unsigned int len) {
	if (!send_mutex || !xSemaphoreTake(send_mutex, 0)) {
		return 0;
	}

	unsigned int sent = use_vesc ? 0 : write_bytes(data, len, 0);
	xSemaphoreGive(send_mutex);
	return sent;
}
#endif

#ifdef HW_USE_USB_CDC
#define CDC_VESC	TINYUSB_CDC_ACM_0
#define CDC_RAW		TINYUSB_CDC_ACM_1

static PACKET_STATE_t cdc_packet_state;
static TaskHandle_t cdc_rx_handle;
static SemaphoreHandle_t cdc_send_mutex;

static void cdc_send_packet_raw(unsigned char *data, unsigned int len) {
	bool retry = false;

	while (len && tud_cdc_n_ready(CDC_VESC)) {
		size_t sent = tinyusb_cdcacm_write_queue(CDC_VESC, data, len);
		if (!sent && retry) {
			break;
		}

		if (tinyusb_cdcacm_write_flush(CDC_VESC, pdMS_TO_TICKS(10)) != ESP_OK) {
			break;
		}

		retry = !sent;
		data += sent;
		len -= sent;
	}
}

static void cdc_send_packet(unsigned char *data, unsigned int len) {
	xSemaphoreTake(cdc_send_mutex, portMAX_DELAY);
	packet_send_packet(data, len, &cdc_packet_state);
	xSemaphoreGive(cdc_send_mutex);
}

static void cdc_process_packet(unsigned char *data, unsigned int len) {
	commands_process_packet(data, len, cdc_send_packet);
}

static void cdc_rx_callback(int itf, cdcacm_event_t *event) {
	xTaskNotifyGive(cdc_rx_handle);
}

static void cdc_rx_task(void *arg) {
	uint8_t buf[64];

	for (;;) {
		TickType_t wait = cdc_packet_state.rx_write_ptr ? pdMS_TO_TICKS(100) : portMAX_DELAY;
		if (!ulTaskNotifyTake(pdTRUE, wait)) {
			packet_reset(&cdc_packet_state);
			continue;
		}

		size_t len;
		while (tinyusb_cdcacm_read(CDC_VESC, buf, sizeof(buf), &len) == ESP_OK && len) {
			for (size_t i = 0;i < len;i++) {
				packet_process_byte(buf[i], &cdc_packet_state);
			}
		}
	}
}

bool comm_usb_cdc_available(void) {
	return tud_cdc_n_ready(CDC_RAW) && tud_cdc_n_available(CDC_RAW) > 0;
}

unsigned int comm_usb_cdc_read(uint8_t *data, unsigned int len) {
	if (!len || !tud_cdc_n_ready(CDC_RAW)) {
		return 0;
	}

	if (len > CONFIG_TINYUSB_CDC_RX_BUFSIZE) {
		len = CONFIG_TINYUSB_CDC_RX_BUFSIZE;
	}

	size_t read = 0;
	tinyusb_cdcacm_read(CDC_RAW, data, len, &read);
	return read;
}

unsigned int comm_usb_cdc_write(const uint8_t *data, unsigned int len) {
	if (!len || !tud_cdc_n_ready(CDC_RAW)) {
		return 0;
	}

	size_t sent = tinyusb_cdcacm_write_queue(CDC_RAW, data, len);
	tinyusb_cdcacm_write_flush(CDC_RAW, 0);
	return sent;
}
#endif

#if defined(HW_USE_USB_RAW) || defined(HW_USE_USB_CDC)
void comm_usb_reset_raw(void) {
#ifdef HW_USE_USB_RAW
	comm_usb_use_vesc_decoder(true);
#endif

#ifdef HW_USE_USB_CDC
	if (tud_cdc_n_ready(CDC_RAW)) {
		tud_cdc_n_read_flush(CDC_RAW);
		tud_cdc_n_write_clear(CDC_RAW);
	}
#endif
}
#endif

bool comm_usb_is_connected(void) {
#ifdef HW_USE_USB_CDC
	if (tud_cdc_n_ready(CDC_VESC)) {
		return true;
	}
#endif
	return usb_serial_jtag_is_connected();
}

void comm_usb_init(void) {
#if CONFIG_IDF_TARGET_ESP32S31
	if (esp_reset_reason() == ESP_RST_SW) {
		PERIPH_RCC_ATOMIC() {
			usb_serial_jtag_ll_enable_bus_clock(true);
		}
		const usb_serial_jtag_pull_override_vals_t detached = { .dp_pd = true, .dm_pd = true };
		usb_serial_jtag_ll_phy_enable_pull_override(&detached);
		vTaskDelay(pdMS_TO_TICKS(300));
		PERIPH_RCC_ATOMIC() {
			usb_serial_jtag_ll_reset_register();
		}
		usb_serial_jtag_ll_phy_disable_pull_override();
	}
#endif

	usb_serial_jtag_driver_config_t usb_serial_jtag_config;
	usb_serial_jtag_config.rx_buffer_size = 1024;
	usb_serial_jtag_config.tx_buffer_size = 256;
	usb_serial_jtag_driver_install(&usb_serial_jtag_config);

	packet_init(send_packet_raw, process_packet, &packet_state);
	send_mutex = xSemaphoreCreateMutex();
	if (!send_mutex) {
		return;
	}

#ifdef HW_USE_USB_RAW
	raw_rx = xStreamBufferCreate(1024, 1);
#endif

	xTaskCreatePinnedToCore(rx_task, "usb_rx", 3072, NULL, 8, NULL, tskNO_AFFINITY);

#ifdef HW_USE_USB_CDC
	packet_init(cdc_send_packet_raw, cdc_process_packet, &cdc_packet_state);
	cdc_send_mutex = xSemaphoreCreateMutex();
	if (!cdc_send_mutex) {
		return;
	}

	if (xTaskCreatePinnedToCore(cdc_rx_task, "cdc_rx", 3072, NULL,
			8, &cdc_rx_handle, tskNO_AFFINITY) != pdPASS) {
		return;
	}

	tinyusb_config_cdcacm_t vesc = {
			.cdc_port = CDC_VESC,
			.callback_rx = cdc_rx_callback,
	};

	tinyusb_config_cdcacm_t raw = {
			.cdc_port = CDC_RAW,
	};

	tinyusb_config_t cfg = TINYUSB_DEFAULT_CONFIG();
	cfg.task.priority = 8;

	ESP_ERROR_CHECK(tinyusb_cdcacm_init(&vesc));
	ESP_ERROR_CHECK(tinyusb_cdcacm_init(&raw));
	ESP_ERROR_CHECK(tinyusb_driver_install(&cfg));
#endif
}

// Packets are sent from several tasks and share the buffer of the packet state
void comm_usb_send_packet(unsigned char *data, unsigned int len) {
	if (!send_mutex) {
		return;
	}

	xSemaphoreTake(send_mutex, portMAX_DELAY);
	packet_send_packet(data, len, &packet_state);
	xSemaphoreGive(send_mutex);
}
#endif
