# VESC Express

The is the codebase for the VESC Express, which is a WiFi and Bluetooth-enabled logger and IO-board. At the moment it is tested and runs on the ESP32, ESP32C3, ESP32C6, ESP32S3, ESP32S31 and ESP32P4.

## Toolchain

Instructions for how to set up the toolchain can be found here:
[https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/get-started/linux-macos-setup.html](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c3/get-started/linux-macos-setup.html)

### Get Release 6.1.1

The instructions linked above will install the master branch of ESP-IDF. To install the stable release you can navigate to the installation directory and use the following commands:

```bash
git clone -b v6.1.1 --recursive https://github.com/espressif/esp-idf.git esp-idf-v6.1.1
cd esp-idf-v6.1.1/
./install.sh esp32 esp32c3 esp32c6 esp32s3 esp32s31 esp32p4
```

Development uses ESP-IDF 6.1.1. Note that different IDF-versions are very likely to cause compatibility issues, so it is strongly recommended to use version 6.1.1.

## Building

Set the target chip/architecture with 
```bash
idf.py set-target <target> 
```

where target is esp32, esp32c3, esp32c6, esp32s3, esp32s31 or esp32p4. You will need to run a fullclean or remove the build directory when changing targets.

Board profiles live in [sdkconfigs/](sdkconfigs/). CMake first looks for
`sdkconfig.defaults.<hw_target>` and falls back to `sdkconfig.defaults.<idf_target>`.
Add a board profile when flash or PSRAM settings differ from the shared defaults.

ESP-IDF generates `sdkconfig` in the project root by default. Use
`-DSDKCONFIG=<path>` to select a different location.

To update a profile, run `idf.py save-defconfig` and copy the generated
`sdkconfig.defaults` to the corresponding file in `sdkconfigs/`.

Once the toolchain is set up in the current path, the project can be built with

```bash
idf.py build
```

That will create vesc_express.bin in the build directory, which can be used with the bootloader in VESC Tool. If the ESP32c3 does not come with firmware preinstalled, the USB-port can be used for flashing firmware using the built-in bootloader. That also requires bootloader.bin and partition-table.bin which also can be found in the build directory. This can be done from VESC Tool or using idf.py.

All targets can be built with

```bash
python build_all.py
```

That will create all required firmware files under the build_output directory, with hardware names as child directories. Each hardware configuration uses a separate build directory and sdkconfig.

### Custom Hardware Targets

If you wish to build the project with custom hardware config files you should add the hardware config files to the "**main/hwconf**" directory and use the HW_NAME build flag
```bash
idf.py build -DHW_NAME="VESC Express T"
```

**Note:** If you ever change the environment variables, or if when you first start using them, you need to first run `idf.py reconfigure` before building (with the environment variables still set of course!), as the build system unfortunately can't automatically detect this change. Running `idf.py fullclean` has the same effect as this forces cmake to rebuild the build configurations.