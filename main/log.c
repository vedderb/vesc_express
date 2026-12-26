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

#include "log.h"
#include "commands.h"
#include "conf_general.h"
#include "nmea.h"

#include "esp_vfs_fat.h"
#ifdef HW_INTERNAL_FS
#include "esp_spiffs.h"
#endif
#include "sdmmc_cmd.h"
#include "soc/soc_caps.h"
#if SOC_SDMMC_HOST_SUPPORTED
#include "driver/sdmmc_host.h"
#endif
#ifdef HW_SDMMC_LDO_CHANNEL
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#endif
#include "esp_vfs.h"
#include "buffer.h"
#include "utils.h"
#include "esp_vfs_fat_nand.h"

#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <dirent.h>
#include <unistd.h>
#include <stdlib.h>
#include <math.h>

typedef struct {
	char key[25];
	char name[30];
	char unit[10];
	int8_t precision;
	bool is_relative;
	bool is_timestamp;
	bool updated;
	double value;
} log_header;

#define LOG_MAX_FIELDS		120

char *file_basepath = "/sdcard/";

// Private variables
static sdmmc_host_t m_host = SDSPI_HOST_DEFAULT();
static sdmmc_card_t *m_card = 0;
static bool m_spi_bus_initialized = false;
#ifdef HW_SDMMC_LDO_CHANNEL
static sd_pwr_ctrl_handle_t m_sd_power = NULL;
#endif
static spi_nand_flash_device_t *nand_flash_device_handle = 0;
#ifdef HW_INTERNAL_FS
static bool m_storage_mounted = false;
#endif

static log_header * volatile m_headers[LOG_MAX_FIELDS] = {0};
static bool m_task_running = false;

static volatile int m_field_num = 0;
static volatile bool m_start = false;
static volatile float m_rate_hz = 10.0;
static volatile bool m_append_time = false;
static volatile bool m_append_gnss = false;
static volatile bool m_append_gnss_time = false;
static volatile bool m_binary = false;

// Binary logs (.vesclog) have a line with VLOG1, the duration in s, the distance in m and the energy in Wh, then the
// header line of the CSV and then the rows, as one stream of bits from an adaptive arithmetic coder. Its state for each
// file:
typedef struct {
	int64_t value; // Last one, in units of the last decimal
	uint16_t changed[2]; // Probability that it changes, without and with a change of the column before
	uint16_t negative;
	uint8_t zeros; // Decimals that were always 0
	uint8_t bits; // Average size of the changes, times 4
} log_column;

typedef struct {
	uint32_t low, high;
	uint16_t more_rows;
	uint16_t more_zeros;
	int64_t start_ms;
	double start[3]; // Of the totals
	uint16_t size[16][16]; // By the average size. The first of each row is for the second bit of numbers of that size.
	log_column columns[];
} log_encoder;

static log_encoder *m_enc = 0; // 0 for CSV
static int m_column = 0;
static bool m_changed = false; // The column before

// Write a bit and adapt p, the probability of a one. A bit that was expected takes less than a bit in the file.
static void put_bit(FILE *f, uint16_t *p, bool bit) {
	log_encoder *e = m_enc;
	uint32_t mid = e->low + (uint32_t)(((uint64_t)(e->high - e->low) * *p) >> 16);

	if (bit) {
		e->high = mid;
		*p += (65535 - *p) >> 5;
	} else {
		e->low = mid + 1;
		*p -= *p >> 5;
	}

	while (((e->low ^ e->high) >> 24) == 0) {
		fputc(e->high >> 24, f);
		e->low <<= 8;
		e->high = e->high << 8 | 255;
	}
}

static void put_binary(FILE *f, int precision, double value, bool updated) {
	static const int16_t units[] = {1, 10, 100, 1000};
	log_column *c = &m_enc->columns[m_column];

	int64_t scale = 1;
	for (int i = 0;i < precision;i++) {
		scale *= 10;
	}
	value *= scale;

	// Not when it is nan or too large
	int64_t diff = 0;
	if (updated && fabs(value) < 1e18) {
		diff = (int64_t)(value + (value < 0.0 ? -0.5 : 0.5)) - c->value;
		c->value += diff;
	}

	put_bit(f, &c->changed[m_changed], diff != 0);
	m_changed = diff != 0;
	if (!m_changed) {
		return;
	}

	while (c->zeros > 0) {
		bool more = diff % units[c->zeros] == 0;
		put_bit(f, &m_enc->more_zeros, more);
		if (more) {
			break;
		}
		c->zeros--;
	}

	put_bit(f, &c->negative, diff < 0);
	uint64_t x = (uint64_t)llabs(diff) / units[c->zeros];
	uint16_t *size = m_enc->size[MIN(c->bits / 4, 15)];

	int bits = 1;
	for (;x >> bits;bits++) {
		put_bit(f, &size[MIN(bits, 15)], true);
	}
	put_bit(f, &size[MIN(bits, 15)], false);
	c->bits += bits - c->bits / 4;

	// The first bit is always 1
	for (int i = bits - 2;i >= 0;i--) {
		uint16_t half = 32768;
		put_bit(f, i == bits - 2 ? &m_enc->size[MIN(bits, 15)][0] : &half, (x >> i) & 1);
	}
}

static void encoder_init(int columns) {
	m_enc = calloc(1, sizeof(log_encoder) + columns * sizeof(log_column));
	if (!m_enc) {
		return;
	}

	m_enc->high = 0xffffffff;
	m_enc->start_ms = utils_ms_tot();
	m_enc->start[0] = m_enc->start[1] = m_enc->start[2] = NAN;
	m_enc->more_rows = m_enc->more_zeros = 32768;
	for (int i = 0;i < 16;i++) {
		for (int j = 0;j < 16;j++) {
			m_enc->size[i][j] = 32768;
		}
	}
	for (int i = 0;i < columns;i++) {
		log_column *c = &m_enc->columns[i];
		c->changed[0] = c->changed[1] = c->negative = 32768;
		c->zeros = 3;
		c->bits = 8;
	}
}

static void encoder_free(void) {
	free(m_enc);
	m_enc = 0;
}

// Always has the same length and is updated while logging, so that a list of the files can show it
static void put_totals(FILE *f, int fields) {
	static const char *keys[] = {"trip_vesc_abs", "cnt_wh", "cnt_wh_chg"};
	int total[3] = {0};

	for (int i = 0;i < fields;i++) {
		log_header *h = m_headers[i];
		for (int j = 0;j < 3;j++) {
			if (strcmp(h->key, keys[j]) == 0 && !isnan(h->value)) {
				if (isnan(m_enc->start[j])) {
					m_enc->start[j] = h->value;
				}
				total[j] = h->value - m_enc->start[j];
			}
		}
	}

	char line[30];
	snprintf(line, sizeof(line), "VLOG1 %7d %7d %7d",
			(int)((utils_ms_tot() - m_enc->start_ms) / 1000), total[0], total[1] - total[2]);
	fseek(f, 0, SEEK_SET);
	fputs(line, f);
	fseek(f, 0, SEEK_END);
}

static void put_value(FILE *f, int precision, double value, bool updated) {
	if (m_enc) {
		put_binary(f, precision, value, updated);
	} else {
		if (m_column) {
			fputc(';', f);
		}
		if (updated) {
			fprintf(f, "%.*f", precision, value);
		}
	}
	m_column++;
}

static void log_task(void *arg) {
	FILE *f_log = 0;
	int fields = 0;
	bool append_time = false;
	bool append_gnss = false;
	bool append_gnss_time = false;
	int gga_cnt_last = 0;
	int rmc_cnt_last = 0;
	int64_t ms_last = utils_ms_tot();
	TickType_t tick_last_fsync = xTaskGetTickCount();

	for (;;) {
		if (!m_card) {
			vTaskDelay(10);
			continue;
		}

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

		// Also when it was started again since the last sample
		if (f_log && (m_field_num <= 0 || m_start)) {
			if (m_enc) {
				put_bit(f_log, &m_enc->more_rows, false);
				for (int i = 24;i >= 0;i -= 8) {
					fputc(m_enc->low >> i, f_log);
				}
				encoder_free();
			}
			fclose(f_log);
			f_log = 0;
		}

		if (m_field_num > 0 && !f_log) {
			if ((m_append_gnss || m_append_gnss_time) && !date_valid) {
				vTaskDelay(configTICK_RATE_HZ / 100);
				continue;
			}
			
			char path[200];

			// Note: This directory is created when COMM_LOG_START is
			//   received.
			sprintf(path, "%slog_can/", file_basepath);
			DIR *dir = opendir(path);
			if (dir) {
				int highest_index = -1;
				struct dirent *entry;
				while ((entry = readdir(dir)) != NULL) {
					// Log name example: "log_001_2025-04-07_17-37-00.csv"
					if (entry->d_type == DT_REG
						&& strncmp(entry->d_name, "log_", 4) == 0) {
						const char *index_start =
							&entry->d_name[strlen("log_")];

						char *digits_end;

						int index = (int)strtol(index_start, &digits_end, 10);
						if (digits_end != index_start
							&& index > highest_index) {
							highest_index = index;
						}
					}
				}
				closedir(dir);

				m_start = false;
				fields = m_field_num;
				append_time = m_append_time;
				append_gnss = m_append_gnss;
				append_gnss_time = m_append_gnss_time;
				if (m_binary) {
					encoder_init(fields + append_time + append_gnss_time + append_gnss * 5);
				}
				const char *type = m_enc ? "vesclog" : "csv";

				if (date_valid) {
					sprintf(
						path,
						"%slog_can/log_%03d_%02d-%02d-%02d_%02d-%02d-%02d.%s",
						file_basepath, highest_index + 1, s->rmc.yy, s->rmc.mo,
						s->rmc.dd, s->rmc.hh, s->rmc.mm, s->rmc.ss, type
					);
				} else {
					sprintf(
						path, "%slog_can/log_%03d.%s", file_basepath,
						highest_index + 1, type
					);
				}
				f_log = fopen(path, "w");

				// Without long file names only the CSV can be created
				if (!f_log && m_enc) {
					encoder_free();
					m_binary = false;
				}
			}

			if (f_log) {
				// To get the first sample
				gga_updated = true;
				rmc_updated = true;

				if (m_enc) {
					put_totals(f_log, fields);
					fputc('\n', f_log);
				}
				for (int i = 0;i < fields;i++) {
					log_header *h = m_headers[i];
					fprintf(f_log, "%s%s:%s:%s:%d:%d:%d", i ? ";" : "",
							h->key, h->name, h->unit,
							h->precision, h->is_relative, h->is_timestamp);
				}
				if (append_time) {
					fputs(";t_day:Time:s:3:0:1", f_log);
				}
				if (append_gnss_time) {
					fputs(";t_day_pos:Time GNSS:s:3:0:1", f_log);
				}
				if (append_gnss) {
					fputs(";gnss_lat:Latitude:deg:7:0:0;gnss_lon:Longitude:deg:7:0:0"
							";gnss_alt:Altitude:m:2:0:0;gnss_h_acc:H. Accuracy GNSS:m:2:0:0"
							";gnss_h_vel:H. Speed GNSS:km/h:2:0:0", f_log);
				}
				fputc('\n', f_log);
			}
		}

		if (f_log && m_field_num > 0) {
			m_column = 0;
			m_changed = false;
			if (m_enc) {
				put_bit(f_log, &m_enc->more_rows, true);
			}

			for (int i = 0;i < fields;i++) {
				log_header *h = m_headers[i];
				bool updated = h->updated;
				h->updated = false;
				put_value(f_log, h->precision, h->value, updated);
			}
			if (append_time) {
				put_value(f_log, 3, (float)utils_ms_today() / 1000.0, true);
			}
			if (append_gnss_time) {
				put_value(f_log, 3, (float)s->gga.ms_today / 1000.0, gga_updated);
			}
			if (append_gnss) {
				int precision = m_enc ? 7 : 8; // The header has 7
				put_value(f_log, precision, s->gga.lat, gga_updated);
				put_value(f_log, precision, s->gga.lon, gga_updated);
				put_value(f_log, 2, s->gga.height, gga_updated);
				put_value(f_log, 2, s->gga.h_dop * 4.0, gga_updated);
				put_value(f_log, 2, s->rmc.speed * 3.6, rmc_updated);
			}
			if (!m_enc) {
				fputc('\n', f_log);
			}

			if (UTILS_AGE_S(tick_last_fsync) > 2.0) {
				tick_last_fsync = xTaskGetTickCount();
				if (m_enc) {
					put_totals(f_log, fields);
				}
				fflush(f_log);
				fsync(fileno(f_log));
			}
		}

		if (m_rate_hz < 0.1) {
			m_rate_hz = 10.0;
		}

		float task_time = (float)(utils_ms_tot() - ms_last) / 1000.0;
		int sleep_time = (int)((float)configTICK_RATE_HZ  * ((1.0 / m_rate_hz) - task_time));
		if (sleep_time < 0) {
			sleep_time = 1;
		}
		vTaskDelay(sleep_time);
		ms_last = utils_ms_tot();
	}
}

esp_err_t log_mount_card(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq) {
	esp_err_t ret;

	esp_vfs_fat_sdmmc_mount_config_t mount_config = {
			.format_if_mount_failed = true,
			.max_files = 5,
			.allocation_unit_size = 8192
	};

	m_host.max_freq_khz = freq;

	spi_bus_config_t bus_cfg = {
			.mosi_io_num = pin_mosi,
			.miso_io_num = pin_miso,
			.sclk_io_num = pin_sck,
			.quadwp_io_num = -1,
			.quadhd_io_num = -1,
			.max_transfer_sz = 4092,
	};

	log_unmount_card();

	ret = spi_bus_initialize(m_host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
	if (ret != ESP_OK) {
		return ret;
	}

	m_spi_bus_initialized = true;

	sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot_config.gpio_cs = pin_cs;
	slot_config.host_id = m_host.slot;

	file_basepath = "/sdcard/";
	ret = esp_vfs_fat_sdspi_mount("/sdcard", &m_host, &slot_config, &mount_config, &m_card);
	if (ret != ESP_OK) {
		log_unmount_card();
	}
	return ret;
}

#if SOC_SDMMC_HOST_SUPPORTED
esp_err_t log_mount_card_sdmmc(int slot, int width, int freq) {
	if (slot < 0 || slot >= SOC_SDMMC_NUM_SLOTS || (width != 1 && width != 4) || freq <= 0) {
		return ESP_ERR_INVALID_ARG;
	}

	log_unmount_card();

	sdmmc_host_t host = SDMMC_HOST_DEFAULT();
	host.slot = slot;
	host.max_freq_khz = freq;

#ifdef HW_SDMMC_LDO_CHANNEL
	const sd_pwr_ctrl_ldo_config_t power_config = {
		.ldo_chan_id = HW_SDMMC_LDO_CHANNEL,
	};
	esp_err_t ret = sd_pwr_ctrl_new_on_chip_ldo(&power_config, &m_sd_power);
	if (ret != ESP_OK) {
		return ret;
	}
	host.pwr_ctrl_handle = m_sd_power;
#endif

	sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
	slot_config.width = width;
	slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

	esp_vfs_fat_sdmmc_mount_config_t mount_config = {
		.format_if_mount_failed = false,
		.max_files = 5,
		.allocation_unit_size = 8192
	};

	file_basepath = "/sdcard/";
	esp_err_t result = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot_config, &mount_config, &m_card);
	if (result != ESP_OK) {
		log_unmount_card();
	}
	return result;
}
#endif

void log_unmount_card(void) {
	if (m_card) {
		esp_vfs_fat_sdcard_unmount("/sdcard", m_card);
		m_card = 0;
	}

#ifdef HW_SDMMC_LDO_CHANNEL
	if (m_sd_power) {
		sd_pwr_ctrl_del_on_chip_ldo(m_sd_power);
		m_sd_power = NULL;
	}
#endif

	if (m_spi_bus_initialized) {
		spi_bus_free(m_host.slot);
		m_spi_bus_initialized = false;
	}
}

bool log_mount_nand_flash(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq) {
	esp_err_t ret;

	const spi_bus_config_t bus_config = {
			.mosi_io_num = pin_mosi,
			.miso_io_num = pin_miso,
			.sclk_io_num = pin_sck,
			.quadwp_io_num = -1,
			.quadhd_io_num = -1,
			.max_transfer_sz = 32,
	};

	spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO);

	spi_device_interface_config_t devcfg = {
			.clock_speed_hz = freq * 1000,
			.mode = 0,
			.spics_io_num = pin_cs,
			.queue_size = 10,
			.flags = SPI_DEVICE_HALFDUPLEX,
	};

	spi_device_handle_t spi;
	spi_bus_add_device(SPI2_HOST, &devcfg, &spi);

	spi_nand_flash_config_t nand_flash_config = {
			.device_handle = spi,
	};

	spi_nand_flash_init_device(&nand_flash_config, &nand_flash_device_handle);

	esp_vfs_fat_mount_config_t config = {
			.max_files = 4,
			.format_if_mount_failed = true,
			.allocation_unit_size = 16 * 1024
	};

	file_basepath = "/nandflash/";
	ret = esp_vfs_fat_nand_mount("/nandflash", nand_flash_device_handle, &config);

	if (ret != ESP_OK) {
		return false;
	}

	return true;
}

void log_unmount_nand_flash (void) {
	if (nand_flash_device_handle) {
		esp_vfs_fat_nand_unmount("/nandflash", nand_flash_device_handle);
		spi_nand_flash_deinit_device(nand_flash_device_handle);
		nand_flash_device_handle = 0;
	}
}

#ifdef HW_INTERNAL_FS
void log_unmount_storage(void) {
	if (m_storage_mounted) {
		esp_vfs_spiffs_unregister("storage");
		m_storage_mounted = false;
	}
}

esp_err_t log_mount_storage(void) {
	log_unmount_storage();

	esp_vfs_spiffs_conf_t conf = {
		.base_path = "/storage",
		.partition_label = "storage",
		.max_files = 6,
		.format_if_mount_failed = true
	};

	esp_err_t ret = esp_vfs_spiffs_register(&conf);
	if (ret == ESP_OK) {
		file_basepath = "/storage/";
		m_storage_mounted = true;
	}

	return ret;
}

esp_err_t log_storage_info(size_t *total, size_t *used) {
	if (!m_storage_mounted) {
		return ESP_ERR_INVALID_STATE;
	}

	return esp_spiffs_info("storage", total, used);
}
#endif

// Allocated with the first use, 0 when there is no memory
static log_header *get_header(int i) {
	if (!m_headers[i]) {
		log_header *h = calloc(1, sizeof(log_header));
		if (h) {
			sprintf(h->key, "key_h%d", i);
			sprintf(h->name, "name_h%d", i);
			h->precision = 2;
		}
		m_headers[i] = h;
	}
	return m_headers[i];
}

void log_process_packet(unsigned char *data, unsigned int len) {
	COMM_PACKET_ID packet_id = data[0];
	data++;
	len--;

	switch (packet_id) {
	case COMM_LOG_START: {
		if (m_field_num > 0) {
			break;
		}

		char path[30];
		sprintf(path, "%slog_can", file_basepath);
		mkdir(path, 0775);

		int32_t ind = 0;
		int field_num = buffer_get_int16(data, &ind);
		m_rate_hz = buffer_get_float32_auto(data, &ind);
		m_append_time = data[ind++];
		m_append_gnss = data[ind++];
		m_append_gnss_time = data[ind++];
		m_binary = len > (unsigned int)ind && (data[ind] & 1); // Not sent by older firmware

		int fields = 0;
		while (fields < MIN(field_num, LOG_MAX_FIELDS) && get_header(fields)) {
			fields++;
		}
		if (!m_task_running) {
			m_task_running = xTaskCreatePinnedToCore(log_task, "log", 3072, NULL, 8, NULL, tskNO_AFFINITY) == pdPASS;
		}
		if (!m_task_running || fields < field_num) {
			commands_printf("Not enough memory for the log, or too many fields");
			break;
		}

		m_start = true;
		m_field_num = fields; // Starts the log
	} break;

	case COMM_LOG_STOP: {
		m_field_num = 0;
	} break;

	case COMM_LOG_CONFIG_FIELD: {
		int32_t ind = 0;
		int field_ind = buffer_get_int16(data, &ind);
		log_header *h = field_ind >= 0 && field_ind < LOG_MAX_FIELDS ? get_header(field_ind) : 0;
		if (h) {
			ind += strlcpy(h->key, (char*)data + ind, sizeof(h->key)) + 1;
			ind += strlcpy(h->name, (char*)data + ind, sizeof(h->name)) + 1;
			ind += strlcpy(h->unit, (char*)data + ind, sizeof(h->unit)) + 1;
			h->precision = data[ind++];
			h->is_relative = data[ind++];
			h->is_timestamp = data[ind++];

			// Not the last value of the log before
			h->value = NAN;
			h->updated = false;
		}
	} break;

	case COMM_LOG_DATA_F32:
	case COMM_LOG_DATA_F64: {
		int32_t ind = 0;
		int field_ind = buffer_get_int16(data, &ind);

		if (field_ind < 0) {
			break;
		}

		while (field_ind < LOG_MAX_FIELDS && ind < len) {
			double value = packet_id == COMM_LOG_DATA_F64 ?
					buffer_get_float64_auto(data, &ind) : buffer_get_float32_auto(data, &ind);
			volatile log_header *h = m_headers[field_ind++];
			if (h) {
				h->value = value;
				h->updated = true;
			}
		}
	} break;

	default:
		break;
	}
}
