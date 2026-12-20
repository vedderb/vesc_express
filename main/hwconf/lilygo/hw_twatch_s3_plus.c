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

#include "hw_twatch_s3_plus.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#include "hwi2c.h"
#include "commands.h"
#include "lispif.h"
#include "lispbm.h"

// AXP2101 PMU. Register map as used by XPowersLib, which LilyGO's own
// firmware is built on. Check against the AXP2101 datasheet before relying
// on anything beyond power-up.
#define PMU_ADDR					0x34
#define PMU_CHIP_ID_VAL				0x4A

#define PMU_REG_STATUS1				0x00
#define PMU_REG_CHIP_ID				0x03
#define PMU_REG_COMMON_CFG			0x10	// bit 0: power off everything
#define PMU_REG_VBUS_VOL_LIM		0x15	// 3.88 V + n * 80 mV
#define PMU_REG_VBUS_CUR_LIM		0x16	// 0: 100, 1: 500, 2: 900, 3: 1000, 4: 1500, 5: 2000 mA
#define PMU_REG_CHG_CTRL			0x18	// bit 2: RTC backup cell charge enable
#define PMU_REG_PWRKEY				0x27	// bit 3:2: press-on time 128 ms, 512 ms, 1 s, 2 s
											// bit 1:0: hold-off time 4, 6, 8, 10 s
#define PMU_REG_ADC_CTRL			0x30	// bit 0: battery voltage measurement
#define PMU_REG_IRQ_STATUS0			0x48	// 0x48..0x4A, write 1 to clear
#define PMU_REG_VBAT_H				0x34
#define PMU_REG_VBAT_L				0x35
#define PMU_REG_PRECHG_CUR			0x61	// n * 25 mA
#define PMU_REG_CHG_CUR				0x62	// n * 25 mA up to 200 mA
#define PMU_REG_CHG_VOL				0x64	// 1: 4.0, 2: 4.1, 3: 4.2, 4: 4.35, 5: 4.4 V
#define PMU_REG_BTN_CHG_VOL			0x6A	// 2.6 V + n * 100 mV
#define PMU_REG_DCDC_EN				0x80	// bit n: DCDC(n + 1). Bit 0 (DCDC1) feeds the ESP32.
#define PMU_REG_DCDC3_VOL			0x84
#define PMU_REG_LDO_EN0				0x90	// bit 0..3: ALDO1..4, bit 4..5: BLDO1..2
#define PMU_REG_ALDO1_VOL			0x92	// ALDO1..4 at 0x92..0x95, BLDO1..2 at 0x96..0x97
#define PMU_REG_BAT_PERCENT			0xA4

#define PMU_STATUS1_BAT_PRESENT		(1 << 3)

#define PMU_RAIL_ALDO2				(1 << 1)	// backlight
#define PMU_RAIL_ALDO3				(1 << 2)	// display and touch
#define PMU_RAIL_ALDO4				(1 << 3)	// LoRa
#define PMU_RAIL_BLDO1				(1 << 4)	// GNSS (boards with BOOT/RST buttons)
#define PMU_RAIL_BLDO2				(1 << 5)	// DRV2605 enable
#define PMU_DCDC3					(1 << 2)	// GNSS (earlier boards)

// ALDO/BLDO: 0.5 V + n * 100 mV
#define PMU_LDO_MV(mv)				(((mv) - 500) / 100)
// DCDC3 above 1.6 V: code 88 + n * 100 mV
#define PMU_DCDC3_MV(mv)			(88 + ((mv) - 1600) / 100)

static esp_err_t pmu_read(uint8_t reg, uint8_t *val) {
	return hwi2c_tx_rx(TWATCH_I2C_PORT, PMU_ADDR, &reg, 1, val, 1, 100);
}

static esp_err_t pmu_write(uint8_t reg, uint8_t val) {
	uint8_t buf[2] = {reg, val};
	return hwi2c_tx_rx(TWATCH_I2C_PORT, PMU_ADDR, buf, 2, NULL, 0, 100);
}

static esp_err_t pmu_set_bits(uint8_t reg, uint8_t mask) {
	uint8_t val;
	esp_err_t res = pmu_read(reg, &val);
	if (res == ESP_OK) {
		res = pmu_write(reg, val | mask);
	}
	return res;
}

static esp_err_t pmu_clear_bits(uint8_t reg, uint8_t mask) {
	uint8_t val;
	esp_err_t res = pmu_read(reg, &val);
	if (res == ESP_OK) {
		res = pmu_write(reg, val & ~mask);
	}
	return res;
}

// Mirrors LilyGoLib's initPMU, except that:
// - LoRa (ALDO4) is left off.
// - DCDC4 (LS550G GPS core) is left off.
// - The charge voltage is 4.2 V rather than LilyGO's 4.35 V, which is only
//   safe on a high-voltage cell. Raise it once the fitted battery is known.
// Rails that LilyGO turns off are left at their reset state, so nothing
// powered by the PMU's defaults (DCDC1 = ESP32) can be switched off here.
static bool pmu_init(void) {
	uint8_t id = 0;
	if (pmu_read(PMU_REG_CHIP_ID, &id) != ESP_OK || id != PMU_CHIP_ID_VAL) {
		commands_printf("T-Watch: no AXP2101 found (id 0x%02X)", id);
		return false;
	}

	esp_err_t res = ESP_OK;

	// Input and charger limits. LilyGO warns against charging faster than 125 mA.
	res |= pmu_write(PMU_REG_VBUS_VOL_LIM, (4360 - 3880) / 80);
	res |= pmu_write(PMU_REG_VBUS_CUR_LIM, 2);
	res |= pmu_write(PMU_REG_PRECHG_CUR, 50 / 25);
	res |= pmu_write(PMU_REG_CHG_CUR, 125 / 25);
	res |= pmu_write(PMU_REG_CHG_VOL, 3);

	// RTC backup cell
	res |= pmu_write(PMU_REG_BTN_CHG_VOL, (3300 - 2600) / 100);
	res |= pmu_set_bits(PMU_REG_CHG_CTRL, 1 << 2);

	// Battery voltage measurement
	res |= pmu_set_bits(PMU_REG_ADC_CTRL, 1 << 0);

	// Power on after a 128 ms press of the side button, force off after 4 s
	res |= pmu_clear_bits(PMU_REG_PWRKEY, 0x0F);

	// Set rail voltages before switching the rails on
	res |= pmu_write(PMU_REG_ALDO1_VOL + 1, PMU_LDO_MV(3300));	// ALDO2
	res |= pmu_write(PMU_REG_ALDO1_VOL + 2, PMU_LDO_MV(3300));	// ALDO3
	res |= pmu_write(PMU_REG_ALDO1_VOL + 4, PMU_LDO_MV(3300));	// BLDO1
	res |= pmu_write(PMU_REG_ALDO1_VOL + 5, PMU_LDO_MV(3300));	// BLDO2
	res |= pmu_write(PMU_REG_DCDC3_VOL, PMU_DCDC3_MV(3300));

	res |= pmu_set_bits(PMU_REG_LDO_EN0,
			PMU_RAIL_ALDO2 | PMU_RAIL_ALDO3 | PMU_RAIL_BLDO1 | PMU_RAIL_BLDO2);
	res |= pmu_clear_bits(PMU_REG_LDO_EN0, PMU_RAIL_ALDO4);
	res |= pmu_set_bits(PMU_REG_DCDC_EN, PMU_DCDC3);

	if (res != ESP_OK) {
		commands_printf("T-Watch: AXP2101 setup failed");
		return false;
	}

	return true;
}

static int pmu_battery_mv(void) {
	uint8_t status, h, l;
	if (pmu_read(PMU_REG_STATUS1, &status) != ESP_OK || !(status & PMU_STATUS1_BAT_PRESENT) ||
			pmu_read(PMU_REG_VBAT_H, &h) != ESP_OK || pmu_read(PMU_REG_VBAT_L, &l) != ESP_OK) {
		return -1;
	}
	return ((h & 0x1F) << 8) | l;
}

// (pmu-read reg) -> byte
static lbm_value ext_pmu_read(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(1);
	uint8_t val;
	if (pmu_read(lbm_dec_as_u32(args[0]), &val) != ESP_OK) {
		return ENC_SYM_EERROR;
	}
	return lbm_enc_i(val);
}

// (pmu-write reg val) -> t
static lbm_value ext_pmu_write(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(2);
	uint8_t reg = lbm_dec_as_u32(args[0]);
	if (reg == PMU_REG_DCDC_EN && !(lbm_dec_as_u32(args[1]) & 1)) {
		// Clearing DCDC1 powers off the ESP32
		return ENC_SYM_EERROR;
	}
	return pmu_write(reg, lbm_dec_as_u32(args[1])) == ESP_OK ? ENC_SYM_TRUE : ENC_SYM_EERROR;
}

// (pmu-bat-v) -> volts, or -1 if no battery
static lbm_value ext_pmu_bat_v(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);
	int mv = pmu_battery_mv();
	return lbm_enc_float(mv < 0 ? -1.0f : (float)mv / 1000.0f);
}

// (pmu-bat-pct) -> 0..100 from the PMU fuel gauge, or -1 if no battery
static lbm_value ext_pmu_bat_pct(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);
	uint8_t status, pct;
	if (pmu_read(PMU_REG_STATUS1, &status) != ESP_OK || !(status & PMU_STATUS1_BAT_PRESENT) ||
			pmu_read(PMU_REG_BAT_PERCENT, &pct) != ESP_OK) {
		return lbm_enc_i(-1);
	}
	return lbm_enc_i(pct);
}

// (twatch-power-off) turns off every rail, ESP32 included. Only the side
// button turns the watch on again, as a cold boot from the LispBM image.
static lbm_value ext_twatch_power_off(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);

	gpio_set_level(TWATCH_DISP_BL, 0);

	// A pending interrupt could make the PMU power straight back on
	for (int i = 0; i < 3; i++) {
		pmu_write(PMU_REG_IRQ_STATUS0 + i, 0xFF);
	}

	if (pmu_set_bits(PMU_REG_COMMON_CFG, 1 << 0) != ESP_OK) {
		return ENC_SYM_EERROR;
	}

	// Power should drop within milliseconds
	vTaskDelay(pdMS_TO_TICKS(1000));
	return ENC_SYM_EERROR;
}

static void load_extensions(bool main_found) {
	if (main_found) {
		return;
	}

	lbm_add_extension("pmu-read", ext_pmu_read);
	lbm_add_extension("pmu-write", ext_pmu_write);
	lbm_add_extension("pmu-bat-v", ext_pmu_bat_v);
	lbm_add_extension("pmu-bat-pct", ext_pmu_bat_pct);
	lbm_add_extension("twatch-power-off", ext_twatch_power_off);
}

void hw_init(void) {
	// Backlight off until a script has set up the display
	gpio_config_t bl = {
		.pin_bit_mask = BIT64(TWATCH_DISP_BL),
		.mode = GPIO_MODE_OUTPUT,
	};
	gpio_config(&bl);
	gpio_set_level(TWATCH_DISP_BL, 0);

	hwi2c_init(TWATCH_I2C_PORT, TWATCH_I2C_SDA, TWATCH_I2C_SCL, TWATCH_I2C_SPEED, true);

	if (pmu_init()) {
		// Let the display and GPS rails settle before the display is used
		// and ublox_init() probes the receiver.
		vTaskDelay(pdMS_TO_TICKS(100));
	}

	lispif_add_ext_load_callback(load_extensions);
}
