/*
	Copyright 2022 - 2024 Benjamin Vedder	benjamin@vedder.se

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

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "datatypes.h"
#include "buffer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_attr.h"
#include "driver/gpio.h"
#include "hal/twai_periph.h"
#if SOC_TWAI_FD_SUPPORTED
#include "hal/twaifd_ll.h"
#define CAN_LL_SET_INTRS(id, mask)	twaifd_ll_enable_intr(TWAIFD_LL_GET_HW(id), mask)
#define CAN_LL_INTR_BEI				TWAIFD_LL_INTR_BUS_ERR
#define CAN_LL_RX_OVERRUN(id)		false
#else
#include "hal/twai_ll.h"
#define CAN_LL_SET_INTRS(id, mask)	twai_ll_set_enabled_intrs(TWAI_LL_GET_HW(id), mask)
#define CAN_LL_INTR_BEI				TWAI_LL_INTR_BEI
#ifdef TWAI_LL_STATUS_MS
#define CAN_LL_RX_OVERRUN(id)		(twai_ll_get_rx_msg_count(TWAI_LL_GET_HW(id)) > 0 && \
									(twai_ll_get_status(TWAI_LL_GET_HW(id)) & TWAI_LL_STATUS_MS))
#else
// On the ESP32 the driver flushes the FIFO on overrun without calling can_rx_done
#define CAN_LL_RX_OVERRUN(id)		false
#endif
#endif
#include "freertos/queue.h"
#include "comm_can.h"
#include "datatypes.h"
#include "conf_general.h"
#include "main.h"
#include "crc.h"
#include "packet.h"
#include "commands.h"
#include "nmea.h"
#include "ublox.h"
#include "lispif.h"
#include "bms.h"
#include "utils.h"
#include <string.h>

// Status messages
static can_status_msg stat_msgs[CAN_STATUS_MSGS_TO_STORE];
static can_status_msg_2 stat_msgs_2[CAN_STATUS_MSGS_TO_STORE];
static can_status_msg_3 stat_msgs_3[CAN_STATUS_MSGS_TO_STORE];
static can_status_msg_4 stat_msgs_4[CAN_STATUS_MSGS_TO_STORE];
static can_status_msg_5 stat_msgs_5[CAN_STATUS_MSGS_TO_STORE];
static can_status_msg_6 stat_msgs_6[CAN_STATUS_MSGS_TO_STORE];
static io_board_adc_values io_board_adc_1_4[CAN_STATUS_MSGS_TO_STORE];
static io_board_adc_values io_board_adc_5_8[CAN_STATUS_MSGS_TO_STORE];
static io_board_digial_inputs io_board_digital_in[CAN_STATUS_MSGS_TO_STORE];
static psw_status psw_stat[CAN_STATUS_MSGS_TO_STORE];

#define RX_BUFFER_NUM				3
#define RX_BUFFER_SIZE				PACKET_MAX_PL_LEN
#define RXBUF_LEN					50

#define TXBUF_LEN 21
#define CAN_BEI_REARM_MS			10

#define TX_TIMEOUT_MS				5
// A lost fragment loses the whole packet, and a long packet from another
// device can keep the bus busy for more than 20 ms at 500k.
#define TX_TIMEOUT_FRAGMENT_MS		30

// How long received frames are forwarded after it was asked for
#define FWD_TIMEOUT_MS				3000

typedef struct {
	uint32_t identifier;
	uint8_t data_length_code;
	bool extd;
	uint8_t data[8];
} can_message_t;

typedef struct {
	twai_frame_t frame;
	uint8_t data[8];
} can_tx_message_t;

typedef struct {
	twai_node_handle_t node;
	QueueHandle_t rx_queue;
	QueueHandle_t tx_free;
	SemaphoreHandle_t send_mutex;
	can_tx_message_t tx_buf[TXBUF_LEN];
	int pin_tx;
	int pin_rx;
	uint32_t bitrate;
	volatile TickType_t recover_tick;
	volatile bool recover_pending;
	volatile int recovery_cnt;
	volatile can_drop_cnt drop_cnt;
	int ctrl_id;
	volatile bool bei_off;
	volatile TickType_t bei_off_tick;
} can_state_t;

static DRAM_ATTR can_state_t can_state;
#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
static DRAM_ATTR can_state_t can2_state;
#endif

static volatile bool init_done = false;
static volatile bool sem_init_done = false;
static volatile bool proc_started = false;
static volatile bool stop_threads = false;
static volatile bool status_running = false;

static SemaphoreHandle_t ping_sem;
// Held for a whole ping, so that pings from different tasks, e.g. a CAN scan
// and LispBM, don't share ping_id and ping_sem.
static SemaphoreHandle_t ping_mutex;
static SemaphoreHandle_t proc_sem;
static SemaphoreHandle_t status_sem;
static volatile HW_TYPE ping_hw_last = HW_TYPE_VESC;
// The CAN ID comm_can_ping waits for a pong from, or -1 when not pinging.
static volatile int ping_id = -1;

typedef struct {
	uint8_t buffer[RX_BUFFER_NUM][RX_BUFFER_SIZE];
	int offset[RX_BUFFER_NUM];
	volatile unsigned int last_id;
	volatile unsigned int response_type;
} can_rx_state_t;

typedef struct {
	can_rx_state_t *rx;
	void (*reply)(unsigned char *data, unsigned int len);
	void (*transmit)(uint32_t id, const uint8_t *data, uint8_t len);
} can_decoder_t;

static can_rx_state_t can_rx_state;

static volatile bool use_vesc_decoder = true;

static bool (*sid_callback)(uint32_t id, uint8_t *data, uint8_t len) = 0;
static bool (*eid_callback)(uint32_t id, uint8_t *data, uint8_t len) = 0;

static void (*volatile fwd_send)(unsigned char *data, unsigned int len) = 0;
static volatile TickType_t fwd_tick = 0;

#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
static volatile bool can2_use_vesc_dec = true;
static volatile bool can2_init_done = false;
static can_rx_state_t can2_rx_state;

static void send_packet_wrapper_can2(unsigned char *data, unsigned int len) {
	comm_can2_send_buffer(can2_rx_state.last_id, data, len, can2_rx_state.response_type);
}
#endif

static void send_packet_wrapper(unsigned char *data, unsigned int len) {
	comm_can_send_buffer(can_rx_state.last_id, data, len, can_rx_state.response_type);
}

static const can_decoder_t can_decoder = {
	.rx = &can_rx_state,
	.reply = send_packet_wrapper,
	.transmit = comm_can_transmit_eid,
};

#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
static const can_decoder_t can2_decoder = {
	.rx = &can2_rx_state,
	.reply = send_packet_wrapper_can2,
	.transmit = comm_can2_transmit_eid,
};
#endif

bool comm_can_is_reply_func(void (*func)(unsigned char *data, unsigned int len)) {
#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
	if (func == send_packet_wrapper_can2) {
		return true;
	}
#endif
	return func == send_packet_wrapper;
}

static void decode_msg(const can_decoder_t *dec, can_message_t *msg, bool is_replaced) {
	can_rx_state_t *rx = dec->rx;
	uint8_t *data8 = msg->data;
	int len = msg->data_length_code;
	int32_t ind = 0;
	uint8_t crc_low;
	uint8_t crc_high;
	uint8_t commands_send;

	uint8_t id = msg->identifier & 0xFF;
	CAN_PACKET_ID cmd = msg->identifier >> 8;

	if (id == 255 || id == backup.config.controller_id) {
		switch (cmd) {
		case CAN_PACKET_FILL_RX_BUFFER: {
			int buf_ind = -1;
			int offset = data8[0];
			data8++;
			len--;

			for (int i = 0; i < RX_BUFFER_NUM;i++) {
				if ((rx->offset[i]) == offset ) {
					buf_ind = i;
					break;
				}
			}

			if (buf_ind < 0) {
				if (offset == 0) {
					buf_ind = 0;
				} else {
					break;
				}
			}

			memcpy(rx->buffer[buf_ind] + offset, data8, len);
			rx->offset[buf_ind] = offset + len;
		} break;

		case CAN_PACKET_FILL_RX_BUFFER_LONG: {
			int buf_ind = -1;
			int offset = (int)data8[0] << 8;
			offset |= data8[1];
			data8 += 2;
			len -= 2;

			for (int i = 0; i < RX_BUFFER_NUM;i++) {
				if ((rx->offset[i]) == offset ) {
					buf_ind = i;
					break;
				}
			}

			if (buf_ind < 0) {
				if (offset == 0) {
					buf_ind = 0;
				} else {
					break;
				}
			}

			if ((offset + len) <= RX_BUFFER_SIZE) {
				memcpy(rx->buffer[buf_ind] + offset, data8, len);
				rx->offset[buf_ind] = offset + len;
			}
		} break;

		case CAN_PACKET_PROCESS_RX_BUFFER: {
			ind = 0;
			unsigned int last_id = data8[ind++];
			commands_send = data8[ind++];

			if (commands_send == 0 || commands_send == 3) {
				rx->last_id = last_id;
			}

			if (commands_send == 3) {
				rx->response_type = 0;
			} else {
				rx->response_type = 1;
			}

			int rxbuf_len = (int)data8[ind++] << 8;
			rxbuf_len |= (int)data8[ind++];

			if (rxbuf_len > RX_BUFFER_SIZE) {
				break;
			}

			int buf_ind = -1;
			for (int i = 0; i < RX_BUFFER_NUM;i++) {
				if ((rx->offset[i]) == rxbuf_len ) {
					buf_ind = i;
					break;
				}
			}

			// Something is wrong, reset all buffers
			if (buf_ind < 0) {
				for (int i = 0; i < RX_BUFFER_NUM;i++) {
					rx->offset[i] = 0;
				}
				break;
			}

			rx->offset[buf_ind] = 0;

			crc_high = data8[ind++];
			crc_low = data8[ind++];

			if (crc16(rx->buffer[buf_ind], rxbuf_len)
					== ((unsigned short) crc_high << 8
							| (unsigned short) crc_low)) {

				if (is_replaced) {
					if (rx->buffer[buf_ind][0] == COMM_JUMP_TO_BOOTLOADER ||
							rx->buffer[buf_ind][0] == COMM_ERASE_NEW_APP ||
							rx->buffer[buf_ind][0] == COMM_WRITE_NEW_APP_DATA ||
							rx->buffer[buf_ind][0] == COMM_WRITE_NEW_APP_DATA_LZO ||
							rx->buffer[buf_ind][0] == COMM_ERASE_BOOTLOADER) {
						break;
					}
				}

				switch (commands_send) {
				case 0:
				case 3:
					commands_process_packet(rx->buffer[buf_ind], rxbuf_len, dec->reply);
					break;
				case 1:
					commands_send_packet_can_last(rx->buffer[buf_ind], rxbuf_len);
					break;
				case 2:
					commands_process_packet(rx->buffer[buf_ind], rxbuf_len, 0);
					break;
				default:
					break;
				}
			}
		} break;

		case CAN_PACKET_PROCESS_SHORT_BUFFER:
			ind = 0;
			unsigned int last_id = data8[ind++];
			commands_send = data8[ind++];

			if (commands_send == 0 || commands_send == 3) {
				rx->last_id = last_id;
			}

			if (commands_send == 3) {
				rx->response_type = 0;
			} else {
				rx->response_type = 1;
			}

			if (is_replaced) {
				if (data8[ind] == COMM_JUMP_TO_BOOTLOADER ||
						data8[ind] == COMM_ERASE_NEW_APP ||
						data8[ind] == COMM_WRITE_NEW_APP_DATA ||
						data8[ind] == COMM_WRITE_NEW_APP_DATA_LZO ||
						data8[ind] == COMM_ERASE_BOOTLOADER) {
					break;
				}
			}

			switch (commands_send) {
			case 0:
			case 3:
				commands_process_packet(data8 + ind, len - ind, dec->reply);
				break;
			case 1:
				commands_send_packet_can_last(data8 + ind, len - ind);
				break;
			case 2:
				commands_process_packet(data8 + ind, len - ind, 0);
				break;
			default:
				break;
			}
			break;

			case CAN_PACKET_PING: {
				uint8_t buffer[2];
				buffer[0] = backup.config.controller_id;
				buffer[1] = HW_TYPE_CUSTOM_MODULE;
				dec->transmit(data8[0] | ((uint32_t)CAN_PACKET_PONG << 8), buffer, 2);
			} break;

			case CAN_PACKET_PONG:
				if (rx != &can_rx_state || !ping_sem) {
					break;
				}
				// Only a pong from the pinged ID counts. One that comes after
				// its ping timed out would otherwise count for the next ping,
				// to another ID.
				if (len < 1 || data8[0] != ping_id) {
					break;
				}
				// Set before the give, which wakes comm_can_ping to read it.
				if (len >= 2) {
					ping_hw_last = data8[1];
				} else {
					ping_hw_last = HW_TYPE_VESC_BMS;
				}
				xSemaphoreGive(ping_sem);
				break;

			default:
				break;
		}
	}

	// The packets below are addressed to all devices, mainly containing status information.

	switch (cmd) {
	case CAN_PACKET_STATUS:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg *stat_tmp = &stat_msgs[i];
			if (stat_tmp->id == id || stat_tmp->id == -1) {
				ind = 0;
				stat_tmp->id = id;
				stat_tmp->rx_time = xTaskGetTickCount();
				stat_tmp->rpm = (float)buffer_get_int32(data8, &ind);
				stat_tmp->current = (float)buffer_get_int16(data8, &ind) / 10.0;
				stat_tmp->duty = (float)buffer_get_int16(data8, &ind) / 1000.0;
				break;
			}
		}
		break;

	case CAN_PACKET_STATUS_2:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg_2 *stat_tmp_2 = &stat_msgs_2[i];
			if (stat_tmp_2->id == id || stat_tmp_2->id == -1) {
				ind = 0;
				stat_tmp_2->id = id;
				stat_tmp_2->rx_time = xTaskGetTickCount();
				stat_tmp_2->amp_hours = (float)buffer_get_int32(data8, &ind) / 1e4;
				stat_tmp_2->amp_hours_charged = (float)buffer_get_int32(data8, &ind) / 1e4;
				break;
			}
		}
		break;

	case CAN_PACKET_STATUS_3:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg_3 *stat_tmp_3 = &stat_msgs_3[i];
			if (stat_tmp_3->id == id || stat_tmp_3->id == -1) {
				ind = 0;
				stat_tmp_3->id = id;
				stat_tmp_3->rx_time = xTaskGetTickCount();
				stat_tmp_3->watt_hours = (float)buffer_get_int32(data8, &ind) / 1e4;
				stat_tmp_3->watt_hours_charged = (float)buffer_get_int32(data8, &ind) / 1e4;
				break;
			}
		}
		break;

	case CAN_PACKET_STATUS_4:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg_4 *stat_tmp_4 = &stat_msgs_4[i];
			if (stat_tmp_4->id == id || stat_tmp_4->id == -1) {
				ind = 0;
				stat_tmp_4->id = id;
				stat_tmp_4->rx_time = xTaskGetTickCount();
				stat_tmp_4->temp_fet = (float)buffer_get_int16(data8, &ind) / 10.0;
				stat_tmp_4->temp_motor = (float)buffer_get_int16(data8, &ind) / 10.0;
				stat_tmp_4->current_in = (float)buffer_get_int16(data8, &ind) / 10.0;
				stat_tmp_4->pid_pos_now = (float)buffer_get_int16(data8, &ind) / 50.0;
				break;
			}
		}
		break;

	case CAN_PACKET_STATUS_5:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg_5 *stat_tmp_5 = &stat_msgs_5[i];
			if (stat_tmp_5->id == id || stat_tmp_5->id == -1) {
				ind = 0;
				stat_tmp_5->id = id;
				stat_tmp_5->rx_time = xTaskGetTickCount();
				stat_tmp_5->tacho_value = buffer_get_int32(data8, &ind);
				stat_tmp_5->v_in = (float)buffer_get_int16(data8, &ind) / 1e1;
				break;
			}
		}
		break;

	case CAN_PACKET_STATUS_6:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			can_status_msg_6 *stat_tmp_6 = &stat_msgs_6[i];
			if (stat_tmp_6->id == id || stat_tmp_6->id == -1) {
				ind = 0;
				stat_tmp_6->id = id;
				stat_tmp_6->rx_time = xTaskGetTickCount();
				stat_tmp_6->adc_1 = buffer_get_float16(data8, 1e3, &ind);
				stat_tmp_6->adc_2 = buffer_get_float16(data8, 1e3, &ind);
				stat_tmp_6->adc_3 = buffer_get_float16(data8, 1e3, &ind);
				stat_tmp_6->ppm = buffer_get_float16(data8, 1e3, &ind);
				break;
			}
		}
		break;

	case CAN_PACKET_IO_BOARD_ADC_1_TO_4:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			io_board_adc_values *msg = &io_board_adc_1_4[i];
			if (msg->id == id || msg->id == -1) {
				ind = 0;
				msg->id = id;
				msg->rx_time = xTaskGetTickCount();
				ind = 0;
				int j = 0;
				while (ind < len) {
					msg->adc_voltages[j++] = buffer_get_float16(data8, 1e2, &ind);
				}
				break;
			}
		}
		break;

	case CAN_PACKET_IO_BOARD_ADC_5_TO_8:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			io_board_adc_values *msg = &io_board_adc_5_8[i];
			if (msg->id == id || msg->id == -1) {
				ind = 0;
				msg->id = id;
				msg->rx_time = xTaskGetTickCount();
				ind = 0;
				int j = 0;
				while (ind < len) {
					msg->adc_voltages[j++] = buffer_get_float16(data8, 1e2, &ind);
				}
				break;
			}
		}
		break;

	case CAN_PACKET_IO_BOARD_DIGITAL_IN:
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			io_board_digial_inputs *msg = &io_board_digital_in[i];
			if (msg->id == id || msg->id == -1) {
				ind = 0;
				msg->id = id;
				msg->rx_time = xTaskGetTickCount();
				msg->inputs = 0;
				ind = 0;
				while (ind < len) {
					msg->inputs |= (uint64_t)data8[ind] << (ind * 8);
					ind++;
				}
				break;
			}
		}
		break;

	case CAN_PACKET_PSW_STAT: {
		for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
			psw_status *msg = &psw_stat[i];
			if (msg->id == id || msg->id == -1) {
				ind = 0;
				msg->id = id;
				msg->rx_time = xTaskGetTickCount();

				msg->v_in = buffer_get_float16(data8, 10.0, &ind);
				msg->v_out = buffer_get_float16(data8, 10.0, &ind);
				msg->temp = buffer_get_float16(data8, 10.0, &ind);
				msg->is_out_on = (data8[ind] >> 0) & 1;
				msg->is_pch_on = (data8[ind] >> 1) & 1;
				msg->is_dsc_on = (data8[ind] >> 2) & 1;
				ind++;
				break;
			}
		}
	} break;

	case CAN_PACKET_GNSS_TIME: {
		if (ublox_init_ok()) {
			break;
		}

		nmea_state_t *s = nmea_get_state();

		s->gga.ms_today = buffer_get_int32(data8, &ind);
		s->rmc.yy = buffer_get_int16(data8, &ind);
		s->rmc.mo = data8[ind++];
		s->rmc.dd = data8[ind++];

		int ms = s->gga.ms_today % 1000;
		int ss = (s->gga.ms_today / 1000) % 60;
		int mm = (s->gga.ms_today / 1000 / 60) % 60;
		int hh = (s->gga.ms_today / 1000 / 60 / 60) % 24;

		s->rmc.hh = hh;
		s->rmc.mm = mm;
		s->rmc.ss = ss;
		s->rmc.ms = ms;

		s->gga_cnt++;
		s->rmc_cnt++;
		s->gga.update_time = xTaskGetTickCount();
		s->rmc.update_time = xTaskGetTickCount();
	} break;

	case CAN_PACKET_GNSS_LAT: {
		if (ublox_init_ok()) {
			break;
		}

		nmea_state_t *s = nmea_get_state();

		ind = 0;
		volatile double tmp = buffer_get_double64(data8, D(1e16), &ind);

		portDISABLE_INTERRUPTS();
		s->gga.lat = tmp;
		portENABLE_INTERRUPTS();

		s->gga_cnt++;
		s->gga.update_time = xTaskGetTickCount();
	} break;

	case CAN_PACKET_GNSS_LON: {
		if (ublox_init_ok()) {
			break;
		}

		nmea_state_t *s = nmea_get_state();

		ind = 0;
		volatile double tmp = buffer_get_double64(data8, D(1e16), &ind);

		portDISABLE_INTERRUPTS();
		s->gga.lon = tmp;
		portENABLE_INTERRUPTS();

		s->gga_cnt++;
		s->gga.update_time = xTaskGetTickCount();
	} break;

	case CAN_PACKET_GNSS_ALT_SPEED_HDOP: {
		if (ublox_init_ok()) {
			break;
		}

		nmea_state_t *s = nmea_get_state();

		s->gga.height = buffer_get_float32_auto(data8, &ind);
		s->rmc.speed = buffer_get_float16(data8, 1.0e2, &ind);
		s->gga.h_dop = buffer_get_float16(data8, 1.0e2, &ind);

		s->gga_cnt++;
		s->rmc_cnt++;
		s->gga.update_time = xTaskGetTickCount();
		s->rmc.update_time = xTaskGetTickCount();
	} break;

	case CAN_PACKET_UPDATE_BAUD: {
		if (rx != &can_rx_state) {
			break;
		}
		ind = 0;
		int kbits = buffer_get_int16(data8, &ind);
		int delay_msec = buffer_get_int16(data8, &ind);
		CAN_BAUD baud = comm_can_kbits_to_baud(kbits);

		if (baud != CAN_BAUD_INVALID) {
			backup.config.can_baud_rate = baud;
			main_store_backup_data();
			comm_can_update_baudrate(delay_msec);
		}
	} break;

	default:
		break;
	}
}

static bool IRAM_ATTR can_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *event, void *arg) {
	can_state_t *state = arg;
	can_message_t msg = {0};
	twai_frame_t frame = {.buffer = msg.data, .buffer_len = sizeof(msg.data)};
	BaseType_t wake = pdFALSE;

	// The driver discards the frames that the FIFO had no room for without
	// reporting them. They come after the last frame that did fit.
	if (state->ctrl_id >= 0 && CAN_LL_RX_OVERRUN(state->ctrl_id)) {
		state->drop_cnt.rx_fifo++;
	}

	if (twai_node_receive_from_isr(node, &frame) == ESP_OK && !frame.header.rtr && !frame.header.fdf
		&& frame.header.dlc <= 8) {
		msg.identifier = frame.header.id;
		msg.data_length_code = frame.header.dlc;
		msg.extd = frame.header.ide;
		if (xQueueSendFromISR(state->rx_queue, &msg, &wake) == pdTRUE) {
			xSemaphoreGiveFromISR(proc_sem, &wake);
		} else {
			state->drop_cnt.rx_queue++;
		}
	}
	return wake == pdTRUE;
}

static bool IRAM_ATTR can_tx_done(twai_node_handle_t node, const twai_tx_done_event_data_t *event, void *arg) {
	can_state_t *state = arg;
	can_tx_message_t *msg = (can_tx_message_t *)event->done_tx_frame;
	BaseType_t wake = pdFALSE;
	xQueueSendFromISR(state->tx_free, &msg, &wake);
	return wake == pdTRUE;
}

static bool IRAM_ATTR can_state_change(
	twai_node_handle_t node, const twai_state_change_event_data_t *event, void *arg) {
	can_state_t *state = arg;
	BaseType_t wake = pdFALSE;
	if (event->new_sta == TWAI_ERROR_BUS_OFF) {
		state->recover_tick = xTaskGetTickCountFromISR();
		state->recover_pending = true;
		xSemaphoreGiveFromISR(proc_sem, &wake);
	}
	return wake == pdTRUE;
}

// A stuck-dominant RX line, e.g. from an unpowered transceiver, makes the
// controller raise a bus error every few bit times, which leaves no CPU time
// for any task. Every bus error turns that interrupt off and process_task turns
// it on again CAN_BEI_REARM_MS later. As only a task can re-arm it, the
// interrupt can never starve the code that re-enables it.
static bool IRAM_ATTR can_error(twai_node_handle_t node, const twai_error_event_data_t *event, void *arg) {
	can_state_t *state = arg;
	BaseType_t wake = pdFALSE;
	if (state->ctrl_id >= 0) {
		CAN_LL_SET_INTRS(state->ctrl_id, TWAI_LL_DRIVER_INTERRUPTS & ~CAN_LL_INTR_BEI);
		state->bei_off_tick = xTaskGetTickCountFromISR();
		state->bei_off = true;
		xSemaphoreGiveFromISR(proc_sem, &wake);
	}
	return wake == pdTRUE;
}

static void can_bei_rearm(can_state_t *state) {
	if (!state->bei_off || (TickType_t)(xTaskGetTickCount() - state->bei_off_tick) < pdMS_TO_TICKS(CAN_BEI_REARM_MS) ||
			!state->send_mutex || xSemaphoreTake(state->send_mutex, 0) != pdTRUE) {
		return;
	}
	// Under send_mutex, so the node is not restarted meanwhile
	if (state->node && state->bei_off) {
		state->bei_off = false;
		CAN_LL_SET_INTRS(state->ctrl_id, TWAI_LL_DRIVER_INTERRUPTS);
	}
	xSemaphoreGive(state->send_mutex);
}

// Controller that drives pin_tx, or -1. The driver does not expose it.
static int can_ctrl_find(int pin_tx) {
#if SOC_TWAI_CONTROLLER_NUM == 1
	(void)pin_tx;
	return 0;
#else
	gpio_io_config_t io;
	if (gpio_get_io_config(pin_tx, &io) != ESP_OK) {
		return -1;
	}
	for (int i = 0; i < SOC_TWAI_CONTROLLER_NUM; i++) {
		if (io.sig_out == twai_periph_signals[i].tx_sig) {
			return i;
		}
	}
	return -1;
#endif
}

static void can_reset_tx(can_state_t *state) {
	xQueueReset(state->tx_free);
	for (int i = 0; i < TXBUF_LEN; i++) {
		can_tx_message_t *msg = &state->tx_buf[i];
		xQueueSend(state->tx_free, &msg, 0);
	}
}

static void can_node_stop(can_state_t *state) {
	if (state->node) {
		twai_node_disable(state->node);
		twai_node_delete(state->node);
		state->node = NULL;
	}
	state->recover_pending = false;
}

static bool can_node_start_locked(can_state_t *state, int pin_tx, int pin_rx, uint32_t bitrate, bool reset_rx);

static bool can_node_start(can_state_t *state, int pin_tx, int pin_rx, uint32_t bitrate) {
	if (!state->send_mutex) {
		state->send_mutex = xSemaphoreCreateMutex();
	}
	if (!state->rx_queue) {
		state->rx_queue = xQueueCreate(RXBUF_LEN, sizeof(can_message_t));
	}
	if (!state->tx_free) {
		state->tx_free = xQueueCreate(TXBUF_LEN, sizeof(can_tx_message_t *));
	}
	if (!state->send_mutex || !state->rx_queue || !state->tx_free) {
		return false;
	}

	xSemaphoreTake(state->send_mutex, portMAX_DELAY);
	bool res = can_node_start_locked(state, pin_tx, pin_rx, bitrate, true);
	xSemaphoreGive(state->send_mutex);
	return res;
}

static bool can_node_start_locked(can_state_t *state, int pin_tx, int pin_rx, uint32_t bitrate, bool reset_rx) {
	can_node_stop(state);
	if (reset_rx) {
		xQueueReset(state->rx_queue);
	}
	can_reset_tx(state);

	twai_onchip_node_config_t config = {
		.io_cfg = {.tx = pin_tx, .rx = pin_rx, .quanta_clk_out = -1, .bus_off_indicator = -1},
		.bit_timing = {.bitrate = bitrate},
		.fail_retry_cnt = -1,
		.tx_queue_depth = TXBUF_LEN - 1,
		.flags.no_receive_rtr = true,
	};
	const twai_event_callbacks_t callbacks = {
		.on_rx_done = can_rx_done,
		.on_tx_done = can_tx_done,
		.on_state_change = can_state_change,
		.on_error = can_error,
	};
	esp_err_t res = twai_new_node_onchip(&config, &state->node);
	if (res == ESP_OK) {
		state->ctrl_id = can_ctrl_find(pin_tx);
		state->bei_off = false;
		res = twai_node_register_event_callbacks(state->node, &callbacks, state);
	}
	if (res == ESP_OK) {
		res = twai_node_enable(state->node);
	}
	if (res != ESP_OK) {
		can_node_stop(state);
	} else {
		state->pin_tx = pin_tx;
		state->pin_rx = pin_rx;
		state->bitrate = bitrate;
	}
	return res == ESP_OK;
}

static void can_recover(can_state_t *state) {
	if (!state->recover_pending || !state->send_mutex || xSemaphoreTake(state->send_mutex, 0) != pdTRUE) {
		return;
	}
	if (state->recover_pending &&
			(TickType_t)(xTaskGetTickCount() - state->recover_tick) >= pdMS_TO_TICKS(100)) {
		if (can_node_start_locked(state, state->pin_tx, state->pin_rx, state->bitrate, false)) {
			state->recovery_cnt++;
		} else {
			state->recover_tick = xTaskGetTickCount();
			state->recover_pending = true;
		}
	}
	xSemaphoreGive(state->send_mutex);
}

static void can_transmit(can_state_t *state, uint32_t id, const uint8_t *data, uint8_t len, bool ext) {
	if (!state->send_mutex) {
		return;
	}
	uint32_t cmd = id >> 8;
	bool is_fragment = ext && cmd >= CAN_PACKET_FILL_RX_BUFFER && cmd <= CAN_PACKET_PROCESS_RX_BUFFER;
	TickType_t timeout = pdMS_TO_TICKS(is_fragment ? TX_TIMEOUT_FRAGMENT_MS : TX_TIMEOUT_MS);

	xSemaphoreTake(state->send_mutex, portMAX_DELAY);
	can_tx_message_t *msg;
	if (!state->node || state->recover_pending) {
		xSemaphoreGive(state->send_mutex);
		return;
	}
	if (xQueueReceive(state->tx_free, &msg, timeout) == pdTRUE) {
		len = len > 8 ? 8 : len;
		msg->frame = (twai_frame_t){
			.header = {.id = id, .dlc = len, .ide = ext},
			.buffer = msg->data,
			.buffer_len = len,
		};
		memcpy(msg->data, data, len);
		if (twai_node_transmit(state->node, &msg->frame, 0) != ESP_OK) {
			xQueueSend(state->tx_free, &msg, 0);
			state->drop_cnt.tx++;
		}
	} else {
		state->drop_cnt.tx++;
	}
	xSemaphoreGive(state->send_mutex);
}

static void fwd_frame(can_message_t *msg) {
	void (*send)(unsigned char *data, unsigned int len) = fwd_send;
	if (!send) {
		return;
	}

	if (xTaskGetTickCount() - fwd_tick >= pdMS_TO_TICKS(FWD_TIMEOUT_MS)) {
		fwd_send = 0;
		return;
	}

	uint8_t buffer[14];
	int32_t ind = 0;
	buffer[ind++] = COMM_CAN_FWD_FRAME;
	buffer_append_uint32(buffer, msg->identifier, &ind);
	buffer[ind++] = msg->extd;
	memcpy(buffer + ind, msg->data, msg->data_length_code);
	ind += msg->data_length_code;
	send(buffer, ind);
}

static void process_task(void *arg) {
	for (;;) {
		bool reclaim = can_state.recover_pending || can_state.bei_off;

#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
		reclaim = reclaim || can2_state.recover_pending || can2_state.bei_off;
#endif

		xSemaphoreTake(proc_sem, reclaim ? pdMS_TO_TICKS(10) : portMAX_DELAY);

		can_recover(&can_state);
#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
		can_recover(&can2_state);
#endif
		can_bei_rearm(&can_state);
#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
		can_bei_rearm(&can2_state);
#endif

		can_message_t rx_message;
		while (can_state.rx_queue && xQueueReceive(can_state.rx_queue, &rx_message, 0) == pdTRUE) {
			can_message_t *msg = &rx_message;

			fwd_frame(msg);

			lispif_process_can(msg->identifier, msg->data, msg->data_length_code, msg->extd);

			// Application RX callbacks (e.g. native lib). If the callback
			// consumes the frame, skip the built-in VESC decoding.
			bool consumed = false;
			if (msg->extd) {
				if (eid_callback) {
					consumed = eid_callback(msg->identifier, msg->data, msg->data_length_code);
				}
			} else {
				if (sid_callback) {
					consumed = sid_callback(msg->identifier, msg->data, msg->data_length_code);
				}
			}

			if (!consumed && use_vesc_decoder) {
				if (!bms_process_can_frame(msg->identifier, msg->data, msg->data_length_code, msg->extd)) {
					if (msg->extd) {
						decode_msg(&can_decoder, msg, false);
					}
				}
			}
		}

#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
		while (can2_state.rx_queue && xQueueReceive(can2_state.rx_queue, &rx_message, 0) == pdTRUE) {
			can_message_t *m = &rx_message;

			lispif_process_can2(m->identifier, m->data, m->data_length_code, m->extd);

			if (can2_use_vesc_dec) {
				if (!bms_process_can_frame(m->identifier, m->data, m->data_length_code, m->extd)) {
					if (m->extd) {
						decode_msg(&can2_decoder, m, false);
					}
				}
			}
		}
#endif
	}

	vTaskDelete(NULL);
}

static void status_task(void *arg) {
	int gga_cnt_last = 0;
	int rmc_cnt_last = 0;

	while (!stop_threads) {
		int rate = backup.config.can_status_rate_hz;

		if (rate < 1) {
			xSemaphoreTake(status_sem, 10);
			continue;
		}

#ifdef HW_CAN_STATUS_ADC0
		{
			int32_t send_index = 0;
			uint8_t buffer[8];

			buffer_append_float16(buffer, HW_CAN_STATUS_ADC0, 1e2, &send_index);
			buffer_append_float16(buffer, HW_CAN_STATUS_ADC1, 1e2, &send_index);
			buffer_append_float16(buffer, HW_CAN_STATUS_ADC2, 1e2, &send_index);
			buffer_append_float16(buffer, HW_CAN_STATUS_ADC3, 1e2, &send_index);
			comm_can_transmit_eid(backup.config.controller_id | ((uint32_t)CAN_PACKET_IO_BOARD_ADC_1_TO_4 << 8), buffer, send_index);
		}
#endif

		{ // GNSS
			nmea_state_t *s = nmea_get_state();

			bool date_valid = true;
			if (s->rmc.yy < 0 || s->rmc.mo < 0 || s->rmc.dd < 0 ||
					s->rmc.hh < 0 || s->rmc.mm < 0 || s->rmc.ss < 0) {
				date_valid = false;
			}

			bool gga_updated = false;
			if (s->gga_cnt != gga_cnt_last) {
				gga_updated = true;
				gga_cnt_last = s->gga_cnt;
			}

			bool rmc_updated = false;
			if (s->rmc_cnt != rmc_cnt_last) {
				rmc_updated = true;
				rmc_cnt_last = s->rmc_cnt;
			}

			if (date_valid && rmc_updated) {
				int32_t send_index = 0;
				uint8_t buffer[8];
				buffer_append_int32(buffer, s->gga.ms_today, &send_index);
				buffer_append_int16(buffer, s->rmc.yy, &send_index);
				buffer[send_index++] = s->rmc.mo;
				buffer[send_index++] = s->rmc.dd;
				comm_can_transmit_eid(backup.config.controller_id | ((uint32_t)CAN_PACKET_GNSS_TIME << 8), buffer, send_index);
			}

			if (gga_updated) {
				// Lat
				int32_t send_index = 0;
				uint8_t buffer[8];
				buffer_append_double64(buffer, s->gga.lat, D(1e16), &send_index);
				comm_can_transmit_eid(backup.config.controller_id | ((uint32_t)CAN_PACKET_GNSS_LAT << 8), buffer, send_index);

				// Lon
				send_index = 0;
				buffer_append_double64(buffer, s->gga.lon, D(1e16), &send_index);
				comm_can_transmit_eid(backup.config.controller_id | ((uint32_t)CAN_PACKET_GNSS_LON << 8), buffer, send_index);

				// Alt, speed, hdop
				send_index = 0;
				buffer_append_float32_auto(buffer, s->gga.height, &send_index);
				buffer_append_float16(buffer, s->rmc.speed, 1.0e2, &send_index);
				buffer_append_float16(buffer, s->gga.h_dop, 1.0e2, &send_index);
				comm_can_transmit_eid(backup.config.controller_id | ((uint32_t)CAN_PACKET_GNSS_ALT_SPEED_HDOP << 8), buffer, send_index);
			}
		}

		xSemaphoreTake(status_sem, configTICK_RATE_HZ / rate);
	}

	status_running = false;
	vTaskDelete(NULL);
}

static uint32_t baudrate_to_bitrate(CAN_BAUD baudrate) {
	switch (baudrate) {
		case CAN_BAUD_125K:
			return 125000;
		case CAN_BAUD_250K:
			return 250000;
		case CAN_BAUD_1M:
			return 1000000;
		case CAN_BAUD_10K:
			return 10000;
		case CAN_BAUD_20K:
			return 20000;
		case CAN_BAUD_50K:
			return 50000;
		case CAN_BAUD_75K:
			// The ESP-IDF 6.1 timing calculator does not find a valid even
			// prescaler when asked for exactly 75000 bit/s with a 40 or 80 MHz
			// TWAI clock. Requesting 75188 instead gives 19 time quanta per bit
			// with a prescaler of 28 at 40 MHz, or 56 at 80 MHz. Both produce
			// about 75187.97 bit/s, which is 0.25% above the nominal 75 kbit/s.
			// This was tested on C6. The same timing fits the other supported
			// ESP targets with 40/80 MHz TWAI clocks. A different source clock
			// or a change to the IDF timing calculator needs to be checked again.
			return 75188;
		case CAN_BAUD_100K:
			return 100000;
		default:
			return 500000;
	}
}

void comm_can_start(int pin_tx, int pin_rx) {
	if (init_done) {
		comm_can_change_pins(pin_tx, pin_rx);
		return;
	}

	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		stat_msgs[i].id = -1;
		stat_msgs_2[i].id = -1;
		stat_msgs_3[i].id = -1;
		stat_msgs_4[i].id = -1;
		stat_msgs_5[i].id = -1;
		stat_msgs_6[i].id = -1;

		io_board_adc_1_4[i].id = -1;
		io_board_adc_5_8[i].id = -1;
		io_board_digital_in[i].id = -1;

		psw_stat[i].id = -1;
	}

	if (!sem_init_done) {
		ping_sem = xSemaphoreCreateBinary();
		ping_mutex = xSemaphoreCreateMutex();
		status_sem = xSemaphoreCreateBinary();
		sem_init_done = true;
	}

	if (!proc_started) {
		proc_sem = xSemaphoreCreateBinary();

		// The process-task is left running after the first init in case comm_can_stop
		// is called from it.
		xTaskCreatePinnedToCore(process_task, "can_proc", 3072, NULL, 8, NULL, tskNO_AFFINITY);
		proc_started = true;
	}

	if (!can_node_start(&can_state, pin_tx, pin_rx, baudrate_to_bitrate(backup.config.can_baud_rate))) {
		return;
	}

	stop_threads = false;
	status_running = true;

	xTaskCreatePinnedToCore(status_task, "can_status", 1024, NULL, 7, NULL, tskNO_AFFINITY);

	init_done = true;
}

void comm_can_stop(void) {
	if (!init_done) {
		return;
	}

	xSemaphoreTake(can_state.send_mutex, portMAX_DELAY);
	init_done = false;
	xSemaphoreGive(can_state.send_mutex);

	stop_threads = true;
	xSemaphoreGive(status_sem);
	while (status_running) {
		vTaskDelay(2);
	}

	xSemaphoreTake(can_state.send_mutex, portMAX_DELAY);
	can_node_stop(&can_state);
	xSemaphoreGive(can_state.send_mutex);
}

int comm_can_get_rx_recovery_cnt(void) {
	return can_state.recovery_cnt;
}

can_drop_cnt comm_can_get_drop_cnt(void) {
	return can_state.drop_cnt;
}

/**
 * Forward the frames that are received to VESC Tool, in addition to
 * processing them here. Forwarding ends when this is not called again
 * within FWD_TIMEOUT_MS, so that it does not go on when VESC Tool is gone.
 *
 * @param send
 * The function to send the frames with as COMM_CAN_FWD_FRAME, 0 to end
 * forwarding now.
 */
void comm_can_fwd_frames(void (*send)(unsigned char *data, unsigned int len)) {
	// Not to a device on the bus, as that takes several frames for each one that is received
	if (send == send_packet_wrapper) {
		send = 0;
	}
#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)
	if (send == send_packet_wrapper_can2) {
		send = 0;
	}
#endif

	fwd_tick = xTaskGetTickCount();
	fwd_send = send;
}

void comm_can_use_vesc_decoder(bool use_vesc_dec) {
	use_vesc_decoder = use_vesc_dec;
}

CAN_BAUD comm_can_kbits_to_baud(int kbits) {
	CAN_BAUD new_baud = CAN_BAUD_INVALID;
	switch (kbits) {
	case 125: new_baud = CAN_BAUD_125K; break;
	case 250: new_baud = CAN_BAUD_250K; break;
	case 500: new_baud = CAN_BAUD_500K; break;
	case 1000: new_baud = CAN_BAUD_1M; break;
	case 10: new_baud = CAN_BAUD_10K; break;
	case 20: new_baud = CAN_BAUD_20K; break;
	case 50: new_baud = CAN_BAUD_50K; break;
	case 75: new_baud = CAN_BAUD_75K; break;
	case 100: new_baud = CAN_BAUD_100K; break;
	default: new_baud = CAN_BAUD_INVALID; break;
	}
	return new_baud;
}

void comm_can_update_baudrate(int delay_msec) {
	if (!init_done) {
		return;
	}
	if (delay_msec > 0) {
		vTaskDelay(pdMS_TO_TICKS(delay_msec));
	}
	init_done = can_node_start(
		&can_state, can_state.pin_tx, can_state.pin_rx, baudrate_to_bitrate(backup.config.can_baud_rate));
}

void comm_can_change_pins(int tx, int rx) {
	if (!init_done || (can_state.pin_tx == tx && can_state.pin_rx == rx)) {
		return;
	}
	init_done = can_node_start(&can_state, tx, rx, baudrate_to_bitrate(backup.config.can_baud_rate));
}

void comm_can_transmit_eid(uint32_t id, const uint8_t *data, uint8_t len) {
	can_transmit(&can_state, id, data, len, true);
}

void comm_can_transmit_sid(uint32_t id, const uint8_t *data, uint8_t len) {
	can_transmit(&can_state, id, data, len, false);
}

// Set a callback for received standard-ID CAN frames. The callback returns
// true if it consumed the frame (skipping the built-in VESC decoding).
void comm_can_set_sid_rx_callback(bool (*p_func)(uint32_t id, uint8_t *data, uint8_t len)) {
	sid_callback = p_func;
}

// Set a callback for received extended-ID CAN frames. See above.
void comm_can_set_eid_rx_callback(bool (*p_func)(uint32_t id, uint8_t *data, uint8_t len)) {
	eid_callback = p_func;
}

/**
 * Send a buffer up to RX_BUFFER_SIZE bytes as fragments. If the buffer is 6 bytes or less
 * it will be sent in a single CAN frame, otherwise it will be split into
 * several frames.
 *
 * @param controller_id
 * The controller id to send to.
 *
 * @param data
 * The payload.
 *
 * @param len
 * The payload length.
 *
 * @param send
 * 0: Packet goes to commands_process_packet of receiver
 * 1: Packet goes to commands_send_packet of receiver
 * 2: Packet goes to commands_process and send function is set to null
 *    so that no reply is sent back.
 * 3: Same as 0, but the reply is processed locally and not sent out on the last interface.
 */
void comm_can_send_buffer(uint8_t controller_id, uint8_t *data, unsigned int len, uint8_t send) {
	uint8_t send_buffer[8];

	if (len <= 6) {
		uint32_t ind = 0;
		send_buffer[ind++] = backup.config.controller_id;
		send_buffer[ind++] = send;
		memcpy(send_buffer + ind, data, len);
		ind += len;
		comm_can_transmit_eid(controller_id |
				((uint32_t)CAN_PACKET_PROCESS_SHORT_BUFFER << 8), send_buffer, ind);
	} else {
		unsigned int end_a = 0;
		for (unsigned int i = 0;i < len;i += 7) {
			if (i > 255) {
				break;
			}

			end_a = i + 7;

			uint8_t send_len = 7;
			send_buffer[0] = i;

			if ((i + 7) <= len) {
				memcpy(send_buffer + 1, data + i, send_len);
			} else {
				send_len = len - i;
				memcpy(send_buffer + 1, data + i, send_len);
			}

			comm_can_transmit_eid(controller_id |
					((uint32_t)CAN_PACKET_FILL_RX_BUFFER << 8), send_buffer, send_len + 1);
		}

		for (unsigned int i = end_a;i < len;i += 6) {
			uint8_t send_len = 6;
			send_buffer[0] = i >> 8;
			send_buffer[1] = i & 0xFF;

			if ((i + 6) <= len) {
				memcpy(send_buffer + 2, data + i, send_len);
			} else {
				send_len = len - i;
				memcpy(send_buffer + 2, data + i, send_len);
			}

			comm_can_transmit_eid(controller_id |
					((uint32_t)CAN_PACKET_FILL_RX_BUFFER_LONG << 8), send_buffer, send_len + 2);
		}

		uint32_t ind = 0;
		send_buffer[ind++] = backup.config.controller_id;
		send_buffer[ind++] = send;
		send_buffer[ind++] = len >> 8;
		send_buffer[ind++] = len & 0xFF;
		unsigned short crc = crc16(data, len);
		send_buffer[ind++] = (uint8_t)(crc >> 8);
		send_buffer[ind++] = (uint8_t)(crc & 0xFF);

		comm_can_transmit_eid(controller_id |
				((uint32_t)CAN_PACKET_PROCESS_RX_BUFFER << 8), send_buffer, ind++);
	}
}

/**
 * Check if a VESC on the CAN-bus responds.
 *
 * @param controller_id
 * The ID of the VESC.
 *
 * @param hw_type
 * The hardware type of the CAN device.
 *
 * @return
 * True for success, false otherwise.
 */
bool comm_can_ping(uint8_t controller_id, HW_TYPE *hw_type) {
	if (!init_done) {
		return false;
	}

	xSemaphoreTake(ping_mutex, portMAX_DELAY);

	// Drop a pong that arrived after an earlier ping timed out.
	xSemaphoreTake(ping_sem, 0);
	ping_id = controller_id;

	uint8_t buffer[1];
	buffer[0] = backup.config.controller_id;
	comm_can_transmit_eid(controller_id | ((uint32_t)CAN_PACKET_PING << 8), buffer, 1);

	bool ret = xSemaphoreTake(ping_sem, 10 / portTICK_PERIOD_MS) == pdTRUE;
	ping_id = -1;

	if (ret) {
		if (hw_type) {
			*hw_type = ping_hw_last;
		}
	}

	xSemaphoreGive(ping_mutex);

	return ret;
}

void comm_can_set_duty(uint8_t controller_id, float duty) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t)(duty * 100000.0), &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_DUTY << 8), buffer, send_index);
}

void comm_can_set_current(uint8_t controller_id, float current) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t)(current * 1000.0), &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT << 8), buffer, send_index);
}

void comm_can_set_current_off_delay(uint8_t controller_id, float current, float off_delay) {
	int32_t send_index = 0;
	uint8_t buffer[6];
	buffer_append_int32(buffer, (int32_t)(current * 1000.0), &send_index);
	buffer_append_float16(buffer, off_delay, 1e3, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT << 8), buffer, send_index);
}

void comm_can_set_current_brake(uint8_t controller_id, float current) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t)(current * 1000.0), &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_BRAKE << 8), buffer, send_index);
}

void comm_can_set_rpm(uint8_t controller_id, float rpm) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t)rpm, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_RPM << 8), buffer, send_index);
}

void comm_can_set_pos(uint8_t controller_id, float pos) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t)(pos * 1000000.0), &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_POS << 8), buffer, send_index);
}

void comm_can_set_current_rel(uint8_t controller_id, float current_rel) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_float32(buffer, current_rel, 1e5, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_REL << 8), buffer, send_index);
}

void comm_can_set_current_rel_off_delay(uint8_t controller_id, float current_rel, float off_delay) {
	int32_t send_index = 0;
	uint8_t buffer[6];
	buffer_append_float32(buffer, current_rel, 1e5, &send_index);
	buffer_append_float16(buffer, off_delay, 1e3, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_REL << 8), buffer, send_index);
}

void comm_can_set_current_brake_rel(uint8_t controller_id, float current_rel) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_float32(buffer, current_rel, 1e5, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_BRAKE_REL << 8), buffer, send_index);
}

void comm_can_set_handbrake(uint8_t controller_id, float current) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_float32(buffer, current, 1e3, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_HANDBRAKE << 8), buffer, send_index);
}

void comm_can_set_handbrake_rel(uint8_t controller_id, float current_rel) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_float32(buffer, current_rel, 1e5, &send_index);
	comm_can_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_SET_CURRENT_HANDBRAKE_REL << 8), buffer, send_index);
}

void comm_can_send_update_baud(int kbits, int delay_msec) {
	int32_t send_index = 0;
	uint8_t buffer[8];
	buffer_append_int16(buffer, kbits, &send_index);
	buffer_append_int16(buffer, delay_msec, &send_index);
	comm_can_transmit_eid(255 |
			((uint32_t)CAN_PACKET_UPDATE_BAUD << 8), buffer, send_index);
}

can_status_msg *comm_can_get_status_msg_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs[index];
	} else {
		return 0;
	}
}

can_status_msg *comm_can_get_status_msg_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs[i].id == id) {
			return &stat_msgs[i];
		}
	}

	return 0;
}

can_status_msg_2 *comm_can_get_status_msg_2_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs_2[index];
	} else {
		return 0;
	}
}

can_status_msg_2 *comm_can_get_status_msg_2_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs_2[i].id == id) {
			return &stat_msgs_2[i];
		}
	}

	return 0;
}

can_status_msg_3 *comm_can_get_status_msg_3_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs_3[index];
	} else {
		return 0;
	}
}

can_status_msg_3 *comm_can_get_status_msg_3_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs_3[i].id == id) {
			return &stat_msgs_3[i];
		}
	}

	return 0;
}

can_status_msg_4 *comm_can_get_status_msg_4_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs_4[index];
	} else {
		return 0;
	}
}

can_status_msg_4 *comm_can_get_status_msg_4_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs_4[i].id == id) {
			return &stat_msgs_4[i];
		}
	}

	return 0;
}

can_status_msg_5 *comm_can_get_status_msg_5_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs_5[index];
	} else {
		return 0;
	}
}

can_status_msg_5 *comm_can_get_status_msg_5_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs_5[i].id == id) {
			return &stat_msgs_5[i];
		}
	}

	return 0;
}

can_status_msg_6 *comm_can_get_status_msg_6_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &stat_msgs_6[index];
	} else {
		return 0;
	}
}

can_status_msg_6 *comm_can_get_status_msg_6_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (stat_msgs_6[i].id == id) {
			return &stat_msgs_6[i];
		}
	}

	return 0;
}

io_board_adc_values *comm_can_get_io_board_adc_1_4_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE && io_board_adc_1_4[index].id >= 0) {
		return &io_board_adc_1_4[index];
	} else {
		return 0;
	}
}

io_board_adc_values *comm_can_get_io_board_adc_1_4_id(int id) {
	if (id == 255 && io_board_adc_1_4[0].id >= 0) {
		return &io_board_adc_1_4[0];
	}

	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (io_board_adc_1_4[i].id == id) {
			return &io_board_adc_1_4[i];
		}
	}

	return 0;
}

io_board_adc_values *comm_can_get_io_board_adc_5_8_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE && io_board_adc_5_8[index].id >= 0) {
		return &io_board_adc_5_8[index];
	} else {
		return 0;
	}
}

io_board_adc_values *comm_can_get_io_board_adc_5_8_id(int id) {
	if (id == 255 && io_board_adc_5_8[0].id >= 0) {
		return &io_board_adc_5_8[0];
	}

	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (io_board_adc_5_8[i].id == id) {
			return &io_board_adc_5_8[i];
		}
	}

	return 0;
}

io_board_digial_inputs *comm_can_get_io_board_digital_in_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &io_board_digital_in[index];
	} else {
		return 0;
	}
}

io_board_digial_inputs *comm_can_get_io_board_digital_in_id(int id) {
	if (id == 255 && io_board_digital_in[0].id >= 0) {
		return &io_board_digital_in[0];
	}

	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (io_board_digital_in[i].id == id) {
			return &io_board_digital_in[i];
		}
	}

	return 0;
}

void comm_can_io_board_set_output_digital(int id, int channel, bool on) {
	int32_t send_index = 0;
	uint8_t buffer[8];

	buffer[send_index++] = channel;
	buffer[send_index++] = 1;
	buffer[send_index++] = on ? 1 : 0;

	comm_can_transmit_eid(id | ((uint32_t)CAN_PACKET_IO_BOARD_SET_OUTPUT_DIGITAL << 8), buffer, send_index);
}

void comm_can_io_board_set_output_pwm(int id, int channel, float duty) {
	int32_t send_index = 0;
	uint8_t buffer[8];

	buffer[send_index++] = channel;
	buffer_append_float16(buffer, duty, 1e3, &send_index);

	comm_can_transmit_eid(id | ((uint32_t)CAN_PACKET_IO_BOARD_SET_OUTPUT_PWM << 8), buffer, send_index);
}

psw_status *comm_can_get_psw_status_index(int index) {
	if (index < CAN_STATUS_MSGS_TO_STORE) {
		return &psw_stat[index];
	} else {
		return 0;
	}
}

psw_status *comm_can_get_psw_status_id(int id) {
	for (int i = 0;i < CAN_STATUS_MSGS_TO_STORE;i++) {
		if (psw_stat[i].id == id) {
			return &psw_stat[i];
		}
	}

	return 0;
}

void comm_can_psw_switch(int id, bool is_on, bool plot) {
	int32_t send_index = 0;
	uint8_t buffer[8];

	buffer[send_index++] = is_on ? 1 : 0;
	buffer[send_index++] = plot ? 1 : 0;

	comm_can_transmit_eid(id | ((uint32_t)CAN_PACKET_PSW_SWITCH << 8), buffer, send_index);
}

void comm_can_update_pid_pos_offset(int id, float angle_now, bool store) {
	int32_t send_index = 0;
	uint8_t buffer[8];

	buffer_append_float32(buffer, angle_now, 1e4, &send_index);
	buffer[send_index++] = store;

	comm_can_transmit_eid(id | ((uint32_t)CAN_PACKET_UPDATE_PID_POS_OFFSET << 8), buffer, send_index);
}

#if defined(CONFIG_IDF_TARGET_ESP32C6) || defined(CONFIG_IDF_TARGET_ESP32S31)

void comm_can2_start(int pin_tx, int pin_rx, int baud_kbits) {
	if (!proc_started) {
		proc_sem = xSemaphoreCreateBinary();
		xTaskCreatePinnedToCore(process_task, "can_proc", 3072, NULL, 8, NULL, tskNO_AFFINITY);
		proc_started = true;
	}
	can2_init_done = can_node_start(
		&can2_state, pin_tx, pin_rx, baudrate_to_bitrate(comm_can_kbits_to_baud(baud_kbits)));
}

void comm_can2_stop(void) {
	if (!can2_init_done) {
		return;
	}
	xSemaphoreTake(can2_state.send_mutex, portMAX_DELAY);
	can2_init_done = false;
	can_node_stop(&can2_state);
	xSemaphoreGive(can2_state.send_mutex);
}

void comm_can2_use_vesc_decoder(bool use) {
	can2_use_vesc_dec = use;
}

bool comm_can2_is_running(void) {
	return can2_init_done;
}

int comm_can2_get_rx_recovery_cnt(void) {
	return can2_state.recovery_cnt;
}

can_drop_cnt comm_can2_get_drop_cnt(void) {
	return can2_state.drop_cnt;
}

void comm_can2_transmit_eid(uint32_t id, const uint8_t *data, uint8_t len) {
	can_transmit(&can2_state, id, data, len, true);
}

void comm_can2_transmit_sid(uint32_t id, const uint8_t *data, uint8_t len) {
	can_transmit(&can2_state, id, data, len, false);
}

void comm_can2_send_buffer(uint8_t controller_id, uint8_t *data, unsigned int len, uint8_t send_type) {
	uint8_t buf[8];

	if (len <= 6) {
		uint32_t ind = 0;
		buf[ind++] = backup.config.controller_id;
		buf[ind++] = send_type;
		memcpy(buf + ind, data, len);
		ind += len;
		comm_can2_transmit_eid(controller_id | ((uint32_t)CAN_PACKET_PROCESS_SHORT_BUFFER << 8), buf, ind);
		return;
	}

	unsigned int end_a = 0;
	for (unsigned int i = 0;i < len;i += 7) {
		if (i > 255) {
			break;
		}

		end_a = i + 7;

		uint8_t send_len = 7;
		buf[0] = i;

		if ((i + 7) <= len) {
			memcpy(buf + 1, data + i, send_len);
		} else {
			send_len = len - i;
			memcpy(buf + 1, data + i, send_len);
		}

		comm_can2_transmit_eid(controller_id |
				((uint32_t)CAN_PACKET_FILL_RX_BUFFER << 8), buf, send_len + 1);
	}

	for (unsigned int i = end_a;i < len;i += 6) {
		uint8_t send_len = 6;
		buf[0] = i >> 8;
		buf[1] = i & 0xFF;

		if ((i + 6) <= len) {
			memcpy(buf + 2, data + i, send_len);
		} else {
			send_len = len - i;
			memcpy(buf + 2, data + i, send_len);
		}

		comm_can2_transmit_eid(controller_id |
				((uint32_t)CAN_PACKET_FILL_RX_BUFFER_LONG << 8), buf, send_len + 2);
	}

	uint32_t ind = 0;
	buf[ind++] = backup.config.controller_id;
	buf[ind++] = send_type;
	buf[ind++] = len >> 8;
	buf[ind++] = len & 0xFF;
	unsigned short crc = crc16(data, len);
	buf[ind++] = (uint8_t)(crc >> 8);
	buf[ind++] = (uint8_t)(crc & 0xFF);

	comm_can2_transmit_eid(controller_id |
			((uint32_t)CAN_PACKET_PROCESS_RX_BUFFER << 8), buf, ind++);
}

#endif /* ESP32C6 || ESP32S31 */
