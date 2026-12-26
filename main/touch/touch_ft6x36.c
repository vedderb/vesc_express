/*
	Copyright 2026 Joel Svensson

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

#include "touch_ft6x36.h"
#include <string.h>

#define FT6X36_ADDR				0x38
#define FT6X36_MAX_POINTS		2

// Register map. Touch data starts at TD_STATUS, followed by 6 bytes per point:
// XH (event flag in bits 7:6, X[11:8] in bits 3:0), XL,
// YH (touch id in bits 7:4, Y[11:8] in bits 3:0), YL, weight, misc.
#define FT6X36_REG_TD_STATUS	0x02	// Bits 3:0: number of points
#define FT6X36_REG_CHIP_ID		0xA3

#define FT6X36_EVENT_LIFT_UP	1
#define FT6X36_EVENT_NONE		3

static i2c_port_num_t i2c_port;
static uint16_t screen_width, screen_height;
static bool swap_xy, mirror_x, mirror_y;
static lispif_touch_point_data_t points[FT6X36_MAX_POINTS];
static uint8_t point_count;

static esp_err_t read_data(void);
static esp_err_t get_data(lispif_touch_point_data_t *data, uint8_t *count, uint8_t max_count);

esp_err_t touch_ft6x36_init(i2c_port_num_t port, uint16_t width, uint16_t height, lispif_touch_driver_t *driver) {
	if (!driver || !width || !height) {
		return ESP_ERR_INVALID_ARG;
	}

	i2c_port = port;
	screen_width = width;
	screen_height = height;
	swap_xy = false;
	mirror_x = false;
	mirror_y = false;
	point_count = 0;
	memset(points, 0, sizeof(points));

	// Probe: any chip that answers a read of the chip id register is accepted,
	// as the id differs between family members (0x06, 0x36, 0x64, ...).
	uint8_t reg = FT6X36_REG_CHIP_ID, id;
	esp_err_t res = hwi2c_tx_rx(port, FT6X36_ADDR, &reg, 1, &id, 1, 100);
	if (res == ESP_OK) {
		driver->read_data = read_data;
		driver->get_data = get_data;
	}
	return res;
}

void touch_ft6x36_set_transforms(bool swap, bool mx, bool my) {
	swap_xy = swap;
	mirror_x = mx;
	mirror_y = my;
}

static esp_err_t read_data(void) {
	uint8_t reg = FT6X36_REG_TD_STATUS;
	uint8_t data[1 + 6 * FT6X36_MAX_POINTS];
	esp_err_t res = hwi2c_tx_rx(i2c_port, FT6X36_ADDR, &reg, 1, data, sizeof(data), 20);

	point_count = 0;
	if (res != ESP_OK) {
		return res;
	}

	// The count reads 0x0F right after power-up, treat anything out of range as none
	uint8_t count = data[0] & 0x0F;
	if (count > FT6X36_MAX_POINTS) {
		count = 0;
	}

	for (int i = 0; i < count; i++) {
		const uint8_t *p = &data[1 + i * 6];
		uint8_t event = p[0] >> 6;
		if (event == FT6X36_EVENT_LIFT_UP || event == FT6X36_EVENT_NONE) {
			continue;
		}

		uint16_t x = ((p[0] & 0x0F) << 8) | p[1];
		uint16_t y = ((p[2] & 0x0F) << 8) | p[3];
		if (swap_xy) {
			uint16_t tmp = x;
			x = y;
			y = tmp;
		}
		if (x >= screen_width || y >= screen_height) {
			continue;
		}
		if (mirror_x) {
			x = screen_width - 1 - x;
		}
		if (mirror_y) {
			y = screen_height - 1 - y;
		}

		points[point_count++] = (lispif_touch_point_data_t){p[2] >> 4, x, y, p[4] ? p[4] : 1};
	}

	return ESP_OK;
}

static esp_err_t get_data(lispif_touch_point_data_t *data, uint8_t *count, uint8_t max_count) {
	if (!data || !count || !max_count) {
		return ESP_ERR_INVALID_ARG;
	}
	*count = point_count < max_count ? point_count : max_count;
	memcpy(data, points, *count * sizeof(*data));
	return ESP_OK;
}
