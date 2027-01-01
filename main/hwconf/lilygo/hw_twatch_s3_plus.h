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

/*
 * LilyGO T-Watch S3 Plus: ESP32-S3, 16 MB flash, 8 MB octal PSRAM.
 *
 * Pins are from LilyGO's arduino-esp32 variant (lilygo_twatch_s3/pins_arduino.h)
 * and LilyGoLib (LilyGoWatchS3.cpp). Display and touch are tested on the watch.
 *
 * Peripherals and how to reach them from LispBM:
 * - AXP2101 PMU, BMA423 IMU, PCF8563 RTC and DRV2605 haptics share I2C port 0
 *   on SDA 10 / SCL 11. hw_init() powers the board up through the PMU. Scripts
 *   must open the bus on the same pins, e.g. (i2c-start 'rate-400k 10 11), as
 *   i2c-start with no pins moves port 0 to GPIO 7/6 and cuts the PMU off.
 * - (twatch-power-off) switches the whole watch off through the PMU. A short
 *   press of the side button boots it again, straight into the LispBM image,
 *   so main must set up the display again. RAM and RTC memory are lost.
 * - ST7789 240x240 display on SPI: MOSI 13, SCLK 18, CS 12, DC 38, no reset.
 *   Backlight on GPIO 45, left off by hw_init(): (gpio-write 45 1).
 * - FT6336U touch at 0x38 on its own bus, SDA 39 / SCL 40, INT 16, no reset.
 *   Touch uses I2C port 1 (HW_TOUCH_I2C_PORT) so it does not take port 0 from
 *   the PMU: (touch-load-ft6x36 39 40 -1 16 240 240). Never put the FT6336
 *   to sleep, as without a reset pin it cannot be woken again.
 * - GPS (u-blox MIA-M10Q) on UART 1, handled by ublox.c. The Quectel LS550G
 *   fitted to some units does not speak UBX and is not supported.
 * - SX1262 LoRa (SCK 3, MISO 4, MOSI 1, CS 5, RST 8, BUSY 7, DIO1 9): powered
 *   off, as nothing drives it yet. Enable ALDO4 to use it.
 * - MAX98357A speaker (BCLK 48, WS 15, DOUT 46), PDM mic (CLK 44, DATA 47) and
 *   IR transmitter (GPIO 2): no support yet.
 */

#ifndef MAIN_HWCONF_LILYGO_HW_TWATCH_S3_PLUS_H_
#define MAIN_HWCONF_LILYGO_HW_TWATCH_S3_PLUS_H_

#define HW_NAME						"T-Watch S3 Plus"
#define HW_TARGET					"esp32s3_twatch"

#define HW_INIT_HOOK()				hw_init()

// GPS on UART 1, used by ublox.c (no HW_UART_COMM). RX/TX are from the
// ESP32 side: LilyGO calls Serial1.begin(38400, SERIAL_8N1, 41, 42).
#define UART_NUM					1
#define UART_BAUDRATE				115200
#define UART_TX						42
#define UART_RX						41

// Shared I2C bus: AXP2101, BMA423, PCF8563, DRV2605
#define TWATCH_I2C_PORT				0
#define TWATCH_I2C_SDA				10
#define TWATCH_I2C_SCL				11
#define TWATCH_I2C_SPEED			400000

// Touch on its own I2C bus, see above
#define HW_TOUCH_I2C_PORT			I2C_NUM_1

// Interrupt pins
#define TWATCH_PMU_INT				21
#define TWATCH_IMU_INT				14
#define TWATCH_RTC_INT				17
#define TWATCH_TOUCH_INT			16

// Display
#define TWATCH_DISP_BL				45

// Functions
void hw_init(void);

#endif /* MAIN_HWCONF_LILYGO_HW_TWATCH_S3_PLUS_H_ */
