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
#include "conf_general.h"
#include "nmea.h"
#include "vesclog/vesclog.h"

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
#include <strings.h>
#include <stdarg.h>
#include <stdio.h>
#include <dirent.h>
#include <unistd.h>
#include <stdlib.h>
#include <fcntl.h>
#include <sys/lock.h>

typedef struct {
	char key[25];
	char name[30];
	char unit[10];
	int8_t precision;
	bool is_relative;
	bool is_timestamp;
	double value;
	bool updated;
} log_header;

#define LOG_MAX_FIELDS		120
#define LOG_PATTERNS		64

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

static volatile log_header m_headers[LOG_MAX_FIELDS];

// Columns appended after the fields, in this order
static const vesclog_column_t m_appended[] = {
	{"t_day", "Time", "s", .precision = 3, .is_timestamp = true},
	{"t_day_pos", "Time GNSS", "s", .precision = 3, .is_timestamp = true},
	{"gnss_lat", "Latitude", "deg", .precision = 8},
	{"gnss_lon", "Longitude", "deg", .precision = 8},
	{"gnss_alt", "Altitude", "m", .precision = 2},
	{"gnss_h_acc", "H. Accuracy GNSS", "m", .precision = 2},
	{"gnss_h_vel", "H. Speed GNSS", "km/h", .precision = 2},
};

static volatile int m_field_num = 0;
static volatile float m_rate_hz = 10.0;
static volatile bool m_append_time = false;
static volatile bool m_append_gnss = false;
static volatile bool m_append_gnss_time = false;
static volatile bool m_binary = false;
// Counts COMM_LOG_START, so that a stop and start between two rows still
// begins a new file.
static volatile unsigned int m_starts = 0;

// The open log, its configuration and the start it belongs to
static int m_fd = -1;
static FILE *m_csv;
static vesclog_encoder_t *m_enc;
static int64_t *m_values;
static uint8_t *m_present;
static int8_t m_precision[LOG_MAX_FIELDS + 7];
static unsigned int m_fields;
static bool m_time, m_gnss_time, m_gnss;
static unsigned int m_file_starts;
static unsigned int m_csv_cell;

// UTC seconds, or 0 for an implausible date
static uint32_t unix_time(const nmea_rmc_info_t *t) {
	if (t->yy < 1970 || t->yy > 2105 || t->mo < 1 || t->mo > 12 || t->dd < 1 || t->dd > 31 ||
			t->hh < 0 || t->hh > 23 || t->mm < 0 || t->mm > 59 || t->ss < 0 || t->ss > 60) {
		return 0;
	}

	// Days from the civil date
	int y = t->yy - (t->mo <= 2);
	int doy = (153 * (t->mo + (t->mo > 2 ? -3 : 9)) + 2) / 5 + t->dd - 1;
	int doe = (y % 400) * 365 + (y % 400) / 4 - (y % 400) / 100 + doy;
	return ((y / 400) * 146097 + doe - 719468) * 86400u + (t->hh * 60 + t->mm) * 60 + t->ss;
}

static bool write_fd(void *ctx, const uint8_t *data, size_t len) {
	return write(m_fd, data, len) == (ssize_t)len;
}

static void close_log(void) {
	if (m_enc) {
		vesclog_end(m_enc);
	}
	if (m_csv) {
		fclose(m_csv);
	} else if (m_fd >= 0) {
		close(m_fd);
	}
	free(m_values);
	m_values = NULL;
	m_enc = NULL;
	m_csv = NULL;
	m_fd = -1;
}

// Opens a new log, in the binary format when it was requested and its encoder
// fits in memory, and as CSV otherwise. False if it could not be created or
// its binary header could not be written.
static bool open_log(const nmea_rmc_info_t *t, bool date_valid, float rate) {
	char path[200];

	// Note: This directory is created when COMM_LOG_START is
	//   received.
	sprintf(path, "%slog_can/", file_basepath);
	DIR *dir = opendir(path);
	if (!dir) {
		return false;
	}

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

	unsigned int starts = m_starts;
	int fields = m_field_num;
	if (fields <= 0) {
		return false;
	}
	m_fields = fields > LOG_MAX_FIELDS ? LOG_MAX_FIELDS : fields;
	m_time = m_append_time;
	m_gnss_time = m_append_gnss_time;
	m_gnss = m_append_gnss;
	bool binary = m_binary;
#if CONFIG_FATFS_LFN_NONE
	// Short FAT names cannot hold the .vesclog extension.
	binary = false;
#endif

	unsigned int nc = m_fields + m_time + m_gnss_time + 5 * m_gnss;
	vesclog_column_t *cols = malloc(nc * sizeof(vesclog_column_t));
	if (!cols) {
		return false;
	}

	unsigned int c = 0;
	for (;c < m_fields;c++) {
		log_header *h = (log_header*)&m_headers[c];
		m_precision[c] = h->precision;
		cols[c] = (vesclog_column_t){h->key, h->name, h->unit,
				vesclog_precision(h->precision), 0, h->is_relative, h->is_timestamp};
	}
	const bool appended[] = {m_time, m_gnss_time, m_gnss, m_gnss, m_gnss, m_gnss, m_gnss};
	for (unsigned int i = 0;i < sizeof(appended);i++) {
		if (appended[i]) {
			m_precision[c] = m_appended[i].precision;
			cols[c++] = m_appended[i];
		}
	}

	size_t enc_size = vesclog_encoder_size(nc, LOG_PATTERNS);
	size_t block_size = (vesclog_block_min(nc) + 511) & ~(size_t)511;
	if (block_size < 1024) {
		block_size = 1024;
	}
	m_values = binary ? malloc(nc * sizeof(int64_t) + enc_size + block_size + VESCLOG_BITMAP_BYTES(nc)) : NULL;
	const char *ext = m_values ? ".vesclog" : ".csv";

	if (date_valid) {
		sprintf(
			path,
			"%slog_can/log_%03d_%02d-%02d-%02d_%02d-%02d-%02d%s",
			file_basepath, highest_index + 1, t->yy, t->mo,
			t->dd, t->hh, t->mm, t->ss, ext
		);
	} else {
		sprintf(
			path, "%slog_can/log_%03d%s", file_basepath,
			highest_index + 1, ext
		);
	}

	if (m_values) {
		m_fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
	} else {
		m_csv = fopen(path, "w");
		m_fd = m_csv ? fileno(m_csv) : -1;
	}

	bool ok = m_fd >= 0;
	if (ok) {
		m_file_starts = starts;
	}
	if (ok && m_values) {
		uint8_t *storage = (uint8_t*)(m_values + nc);
		m_present = storage + enc_size + block_size;
		memset(m_present, 0, VESCLOG_BITMAP_BYTES(nc));
		vesclog_header_t h = {
			.ncols = nc, .pat_max = LOG_PATTERNS, .rate_mhz = (uint32_t)(rate * 1000.0 + 0.5),
			.start_unix_s = unix_time(t), .start_ms_today = utils_ms_today()
		};
		vesclog_assign_roles(cols, nc);
		// The field strings are short enough for the header to fit in the
		// encoder and block memory, which vesclog_begin initializes after the
		// header is written.
		size_t len = vesclog_header(storage, &h, cols);
		ok = len && write_fd(NULL, storage, len);
		m_enc = ok ? vesclog_begin(storage, enc_size, storage + enc_size, block_size, &h, cols, write_fd, NULL) : NULL;
		ok = m_enc != NULL;
	} else if (ok) {
		for (c = 0;c < nc;c++) {
			// CSV logs declare 7 decimals for the coordinates they print with 8.
			int precision = c >= m_fields && m_precision[c] == 8 ? 7 : m_precision[c];
			fprintf(m_csv, "%s%s:%s:%s:%d:%d:%d", c ? ";" : "", cols[c].key, cols[c].name,
					cols[c].unit, precision, cols[c].is_relative, cols[c].is_timestamp);
		}
		fputc('\n', m_csv);
	}
	free(cols);
	return ok;
}

// CSV: the empty cells before cell c, except for the separator that comes
// with its value
static void csv_skip(unsigned int c) {
	for (;m_csv_cell + 1 < c;m_csv_cell++) {
		fputc(';', m_csv);
	}
}

static void put(unsigned int c, double value) {
	if (m_enc) {
		if (vesclog_scale(value, m_precision[c], &m_values[c])) {
			m_present[c / 8] |= 1 << (c % 8);
		}
	} else {
		csv_skip(c);
		fprintf(m_csv, c ? ";%.*f" : "%.*f", m_precision[c], value);
		m_csv_cell = c;
	}
}

// Times are whole milliseconds, which CSV prints rounded to float.
static void put_time(unsigned int c, int32_t ms) {
	if (m_enc) {
		m_values[c] = ms;
		m_present[c / 8] |= 1 << (c % 8);
	} else {
		put(c, (float)ms / 1000.0);
	}
}

static bool write_row(bool gga_updated, bool rmc_updated, uint32_t t_ms) {
	nmea_state_t *s = nmea_get_state();
	unsigned int c = 0;
	for (;c < m_fields;c++) {
		log_header *h = (log_header*)&m_headers[c];
		if (h->updated) {
			put(c, h->value);
			h->updated = false;
		}
	}
	if (m_time) {
		put_time(c++, utils_ms_today());
	}
	if (m_gnss_time) {
		if (gga_updated) {
			put_time(c, s->gga.ms_today);
		}
		c++;
	}
	if (m_gnss) {
		if (gga_updated) {
			put(c, s->gga.lat);
			put(c + 1, s->gga.lon);
			put(c + 2, s->gga.height);
			put(c + 3, s->gga.h_dop * 4.0);
		}
		if (rmc_updated) {
			put(c + 4, s->rmc.speed * 3.6);
		}
		c += 5;
	}

	if (m_csv) {
		csv_skip(c);
		m_csv_cell = 0;
		fputc('\n', m_csv);
		return true;
	}
	bool ok = vesclog_row(m_enc, m_values, m_present, t_ms);
	memset(m_present, 0, VESCLOG_BITMAP_BYTES(c));
	return ok;
}

static TickType_t log_step(void) {
	static int gga_cnt_last = 0;
	static int rmc_cnt_last = 0;
	static TickType_t tick_start, tick_last_fsync;

	if (m_fd >= 0 && (m_field_num <= 0 || m_file_starts != m_starts)) {
		close_log();
	}

	// A .vesclog that fails to write is closed, and recording waits for the
	// next start rather than creating a new file every period.
	if (!m_card || m_field_num <= 0 || (m_fd < 0 && m_file_starts == m_starts)) {
		return 10;
	}

	nmea_state_t *s = nmea_get_state();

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

	float rate = m_rate_hz >= 0.1 ? m_rate_hz : 10.0;
	bool ok = m_fd >= 0;
	if (!ok) {
		nmea_rmc_info_t t = s->rmc;
		bool date_valid = true;
		if (t.yy < 0 || t.mo < 0 || t.dd < 0 ||
				t.hh < 0 || t.mm < 0 || t.ss < 0) {
			date_valid = false;
		}

		if ((m_append_gnss || m_append_gnss_time) && !date_valid) {
			return configTICK_RATE_HZ / 100;
		}

		ok = open_log(&t, date_valid, rate);

		// To get the first sample
		gga_updated = true;
		rmc_updated = true;
		tick_start = tick_last_fsync = xTaskGetTickCount();
	}

	TickType_t now = xTaskGetTickCount();
	ok = ok && write_row(gga_updated, rmc_updated, pdTICKS_TO_MS(now - tick_start));
	if (ok && now - tick_last_fsync >= 2 * configTICK_RATE_HZ) {
		tick_last_fsync = now;
		ok = !m_enc || vesclog_sync(m_enc);
		fsync(m_fd);
	}

	if (!ok) {
		close_log();
	}

	TickType_t period = configTICK_RATE_HZ / rate;
	TickType_t spent = xTaskGetTickCount() - now;
	return spent < period ? period - spent : 1;
}

static void log_task(void *arg) {
	for (;;) {
		vTaskDelay(log_step());
	}
}

// Summaries for file listings, keyed by path and size, which changes as a
// recording grows. Most slots stay pinned so that listing a large directory
// does not evict everything, and a few rotate.
#define INFO_SLOTS		64
#define INFO_RECENT		4
// A clean file ends with its summary. Otherwise only a checkpoint near the
// end is used, which bounds the time a listing spends on each file.
#define INFO_TAIL		(16 * 1024)

typedef struct {
	uint32_t size;
	uint8_t info[VESCLOG_INFO_SIZE];
	char path[];
} log_info_t;

static log_info_t *m_info[INFO_SLOTS];
static unsigned int m_info_recent;
static _lock_t m_info_lock;

static bool read_at(int fd, uint32_t offset, uint8_t *buf, unsigned int len) {
	return lseek(fd, offset, SEEK_SET) == (off_t)offset && read(fd, buf, len) == (ssize_t)len;
}

static bool read_info(const char *path, uint32_t size, uint8_t *info) {
	int fd = open(path, O_RDONLY);
	if (fd < 0) {
		return false;
	}

	// The fixed part of the header has its size at byte 6 and the start time at 16.
	bool ok = false;
	uint8_t h[24];
	unsigned int head = read_at(fd, 0, h, sizeof(h)) && !memcmp(h, "VLOG\1", 5) ? h[6] | h[7] << 8 : 0;
	if (head > sizeof(h) && head <= size) {
		unsigned int tail = size - head < INFO_TAIL ? size - head : INFO_TAIL;
		uint8_t *buf = malloc(tail);
		vesclog_scan_t scan;
		if (buf && read_at(fd, size - tail, buf, tail) && vesclog_scan(buf, tail, &scan) && scan.has_summary) {
			vesclog_info(info, h[16] | h[17] << 8 | h[18] << 16 | (uint32_t)h[19] << 24, &scan);
			ok = true;
		}
		free(buf);
	}
	close(fd);
	return ok;
}

// Returns the length of the listing record of a .vesclog file, or 0.
uint8_t log_file_info(const char *path, uint32_t size, uint8_t *info) {
	const char *ext = strrchr(path, '.');
	if (!ext || strcasecmp(ext, ".vesclog")) {
		return 0;
	}

	// Scanning under the lock makes clear_info wait for a scan in progress.
	_lock_acquire(&m_info_lock);
	int slot = -1;
	for (int i = 0;i < INFO_SLOTS;i++) {
		if (!m_info[i]) {
			slot = i;
		} else if (!strcmp(m_info[i]->path, path)) {
			slot = i;
			break;
		}
	}
	uint8_t len = 0;
	if (slot >= 0 && m_info[slot] && m_info[slot]->size == size) {
		memcpy(info, m_info[slot]->info, VESCLOG_INFO_SIZE);
		len = VESCLOG_INFO_SIZE;
	} else if (read_info(path, size, info)) {
		// Only summaries are kept, so that a failed open or allocation is retried.
		log_info_t *item = malloc(sizeof(*item) + strlen(path) + 1);
		if (item) {
			strcpy(item->path, path);
			item->size = size;
			memcpy(item->info, info, VESCLOG_INFO_SIZE);
			if (slot < 0) {
				slot = m_info_recent++ % INFO_RECENT;
			}
			free(m_info[slot]);
			m_info[slot] = item;
		}
		len = VESCLOG_INFO_SIZE;
	}
	_lock_release(&m_info_lock);
	return len;
}

static void clear_info(void) {
	_lock_acquire(&m_info_lock);
	for (int i = 0;i < INFO_SLOTS;i++) {
		free(m_info[i]);
		m_info[i] = NULL;
	}
	_lock_release(&m_info_lock);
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
		clear_info();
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
		clear_info();
	}
}

#ifdef HW_INTERNAL_FS
void log_unmount_storage(void) {
	if (m_storage_mounted) {
		esp_vfs_spiffs_unregister("storage");
		m_storage_mounted = false;
		clear_info();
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

bool log_init(void) {
	for (int i = 0;i < LOG_MAX_FIELDS;i++) {
		sprintf((char*)m_headers[i].key, "key_h%d", i);
		sprintf((char*)m_headers[i].name, "name_h%d", i);
		strcpy((char*)m_headers[i].unit, "");
		m_headers[i].precision = 2;
		m_headers[i].is_relative = false;
		m_headers[i].is_timestamp = false;
		m_headers[i].value = 0.0;
		m_headers[i].updated = false;
	}

	xTaskCreatePinnedToCore(log_task, "log", 3072, NULL, 8, NULL, tskNO_AFFINITY);

	return true;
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
		m_field_num = buffer_get_int16(data, &ind);
		m_rate_hz = buffer_get_float32_auto(data, &ind);
		m_append_time = data[ind++];
		m_append_gnss = data[ind++];
		m_append_gnss_time = data[ind++];
		m_binary = ind < len && (data[ind] & 1);
		m_starts++;
	} break;

	case COMM_LOG_STOP: {
		m_field_num = 0;
	} break;

	case COMM_LOG_CONFIG_FIELD: {
		int32_t ind = 0;
		int field_ind = buffer_get_int16(data, &ind);
		if (field_ind >= 0 && field_ind < LOG_MAX_FIELDS) {
			strncpy((char*)m_headers[field_ind].key, (char*)data + ind, sizeof(m_headers[field_ind].key));
			m_headers[field_ind].key[sizeof(m_headers[field_ind].key) - 1] = '\0';
			ind += strlen((char*)(data + ind)) + 1;

			strncpy((char*)m_headers[field_ind].name, (char*)data + ind, sizeof(m_headers[field_ind].name));
			m_headers[field_ind].name[sizeof(m_headers[field_ind].name) - 1] = '\0';
			ind += strlen((char*)(data + ind)) + 1;

			strncpy((char*)m_headers[field_ind].unit, (char*)data + ind, sizeof(m_headers[field_ind].unit));
			m_headers[field_ind].unit[sizeof(m_headers[field_ind].unit) - 1] = '\0';
			ind += strlen((char*)(data + ind)) + 1;

			m_headers[field_ind].precision = data[ind++];
			m_headers[field_ind].is_relative = data[ind++];
			m_headers[field_ind].is_timestamp = data[ind++];
		}
	} break;

	case COMM_LOG_DATA_F32: {
		int32_t ind = 0;
		int field_ind = buffer_get_int16(data, &ind);

		if (field_ind < 0) {
			break;
		}

		while (field_ind < LOG_MAX_FIELDS && ind < len) {
			m_headers[field_ind].value = buffer_get_float32_auto(data, &ind);
			m_headers[field_ind].updated = true;
			field_ind++;
		}
	} break;

	case COMM_LOG_DATA_F64: {
		int32_t ind = 0;
		int field_ind = buffer_get_int16(data, &ind);

		if (field_ind < 0) {
			break;
		}

		while (field_ind < LOG_MAX_FIELDS && ind < len) {
			m_headers[field_ind].value = buffer_get_float64_auto(data, &ind);
			m_headers[field_ind].updated = true;
			field_ind++;
		}
	} break;

	default:
		break;
	}
}
