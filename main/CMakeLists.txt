set(COMPONENT_SRCS
"main.c"
"buffer.c"
"comm_uart.c"
"comm_usb.c"
"comm_can.c"
"comm_ble.c"
"comm_wifi.c"
"packet.c"
"crc.c"
"commands.c"
"conf_custom.c"
"terminal.c"
"mempools.c"
"log.c"
"adc.c"
"ublox.c"
"nmea.c"
"utils.c"
"flash_helper.c"
"bms.c"
"log_comm.c"
"digital_filter.c"

"config/confsrc.c"
"hwconf/hw.c"

"lispif.c"
"lispif_c_lib.c"
"lispif_events.c"
"lbm_vesc_utils.c"
"lispif_vesc_extensions.c"
"lbm_color_extensions.c"
"lispBM/src/env.c"
"lispBM/src/fundamental.c"
"lispBM/src/heap.c"
"lispBM/src/lbm_memory.c"
"lispBM/src/print.c"
"lispBM/src/stack.c"
"lispBM/src/symrepr.c"
"lispBM/src/tokpar.c"
"lispBM/src/extensions.c"
"lispBM/src/lispbm.c"
"lispBM/src/eval_cps.c"
"lispBM/src/eval_bc.c"
"lispBM/platform/freertos/src/platform_mutex.c"
"lispBM/platform/freertos/src/platform_timestamp.c"
"lispBM/src/lbm_channel.c"
"lispBM/src/lbm_c_interop.c"
"lispBM/src/lbm_custom_type.c"
"lispBM/src/lbm_flat_value.c"
"lispBM/src/lbm_prof.c"
"lispBM/src/lbm_defrag_mem.c"
"lispBM/src/lbm_image.c"
"lispBM/src/extensions/array_extensions.c"
"lispBM/src/extensions/math_extensions.c"
"lispBM/src/extensions/string_extensions.c"
"lispBM/src/extensions/display_extensions.c"
"lispBM/src/extensions/mutex_extensions.c"
"lispBM/src/extensions/lbm_dyn_lib.c"
"lispBM/src/extensions/ttf_extensions.c"
"lispBM/src/extensions/schrift.c"
"lispBM/src/extensions/ttf_backend.c"
"lispBM/utils/tjpgd.c"
"lispBM/utils/tinygfx.c"

"wifi/lispif_wifi_extensions.c"

"ble/custom_ble.c"

"rgbled/lispif_rgbled_extensions.c"

"navigation/lispif_nav_extensions.c"

"touch/lispif_touch_extensions.c"
"touch/touch_cst836u.c"
"touch/touch_axs5106.c"
"touch/touch_ft6x36.c"

"display/lispif_disp_extensions.c"
"display/disp_sh8501b.c"
"display/disp_ili9341.c"
"display/disp_ssd1306.c"
"display/disp_st7789.c"
"display/disp_st7789a.c"
"display/disp_ili9488.c"
"display/disp_st7735.c"
"display/disp_ssd1351.c"
"display/disp_icna3306.c"
"display/disp_sh8601.c"
"display/disp_axs15231.c"
"display/disp_gc9a01.c"
"display/disp_jd9853.c"
"display/disp_jd9165.c"
"display/disp_st7701.c"

"drivers/bme280/bme280.c"
"drivers/bme280/bme280_if.c"
"drivers/hwi2c.c"
"drivers/hwspi.c"
"drivers/spi_bb.c"
"drivers/enc_as504x.c"
"drivers/imu/imu.c"
"drivers/imu/lsm6ds3.c"
"drivers/imu/ahrs.c"

"lowzip/lowzip.c"
)

if(CONFIG_BT_NIMBLE_ENABLED)
    list(APPEND COMPONENT_SRCS
        "ble/lispif_ble_extensions.c"
    )
endif()

set(COMPONENT_ADD_INCLUDEDIRS
"."
"config"
"hwconf"
"hwconf/devkits"
"hwconf/jetfleet/jfbms32"
"hwconf/tartan"
"hwconf/trampa"
"hwconf/trampa/bms_rb"
"hwconf/vesc"
"hwconf/vesc/vbms32"
"hwconf/vesc/vdisp_dual"
"hwconf/vesc/scope"
"hwconf/vesc/duet"
"hwconf/vesc/link"
"hwconf/vesc/vdisp_900"
"hwconf/vesc/nanolog"
"hwconf/vesc/vbms16"
"hwconf/vesc/rmcore"
"hwconf/vesc/dash16"
"hwconf/vesc/dash35s"
"hwconf/vesc/wcore"
"hwconf/rescue"
"hwconf/avaspark"
"hwconf/vesc/vbms_inf_sat"
"hwconf/vesc/vbms_inf_mas"
"hwconf/seeed"
"hwconf/lilygo"

"lispBM"
"lispBM/include"
"lispBM/platform/freertos/include"
"lispBM/utils"
"display"
"wifi"
"ble"
"rgbled"
"touch"
"navigation"
"drivers"
"drivers/bme280"
"drivers/imu"
"lowzip"
)

idf_component_register(SRCS ${COMPONENT_SRCS}
    INCLUDE_DIRS ${COMPONENT_ADD_INCLUDEDIRS}
)

# Boards with 4 MB flash are built with -Os. Without -O2 here interpreted code takes 30 % longer there, and sending
# images to displays more than twice as long. The VM in eval_bc.c sets its own level.
# The C6 with 4 MB flash has no space for this.
if(NOT CONFIG_IDF_TARGET_ESP32C6)
    file(GLOB display_drivers RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" "display/disp_*.c")
    set_source_files_properties(
        "lispBM/src/env.c"
        "lispBM/src/eval_bc.c"
        "lispBM/src/eval_cps.c"
        "lispBM/src/extensions.c"
        "lispBM/src/fundamental.c"
        "lispBM/src/heap.c"
        "lispBM/src/lbm_memory.c"
        "lispBM/src/stack.c"
        "lispBM/src/symrepr.c"
        "lispBM/src/extensions/display_extensions.c"
        "lispBM/utils/tinygfx.c"
        "lispBM/utils/tjpgd.c"
        ${display_drivers}
        PROPERTIES COMPILE_OPTIONS "-O2")
endif()

target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")

# Used by lispif_vesc_extensions.c to fix ESP-NOW
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=ieee80211_post_hmac_tx")

# SPIFFS takes about 25 kB of flash, so it is only built when there is a partition for it
if(CONFIG_PARTITION_TABLE_CUSTOM)
    idf_build_get_property(project_dir PROJECT_DIR)
    get_filename_component(partition_file "${CONFIG_PARTITION_TABLE_CUSTOM_FILENAME}" ABSOLUTE BASE_DIR "${project_dir}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${partition_file}")
    file(STRINGS "${partition_file}" storage_partition REGEX "^storage *,")
    if(storage_partition)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE HAS_STORAGE_PARTITION)
    endif()
endif()

if(CONFIG_BT_NIMBLE_ENABLED)
    idf_component_get_property(bt_dir bt COMPONENT_DIR)
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${bt_dir}/host/nimble/nimble/nimble/host/src")
endif()

if(NOT DEFINED ENV{HW_SRC} AND NOT DEFINED ENV{HW_HEADER})
    idf_build_get_property(hw_file VESC_HW_FILE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HW_HEADER="${hw_file}.h" HW_SOURCE="${hw_file}.c")
endif()

add_compile_definitions(
    USE_TINYGFX_FONT_ALL
    LBM_USE_DYN_FUNS
    LBM_USE_DYN_MACROS
    LBM_USE_DYN_LOOPS
    LBM_USE_DYN_ARRAYS
    LBM_USE_TIME_QUOTA
    LBM_USE_ERROR_LINENO
    LBM_USE_MACRO_REST_ARGS
    LBM_USE_BYTECODE
)

if((DEFINED ENV{HW_SRC}) OR (DEFINED ENV{HW_HEADER}))
    if(NOT DEFINED ENV{HW_SRC})
        message(FATAL_ERROR "HW_SRC not defined while HW_HEADER is set. You must either set both or none.")
    endif()
    if(NOT DEFINED ENV{HW_HEADER})
        message(FATAL_ERROR "HW_HEADER not defined while HW_SRC is set. You must either set both or none.")
    endif()
    
    message(STATUS "Setting HW_SOURCE=\"$ENV{HW_SRC}\" and HW_HEADER=\"$ENV{HW_HEADER}\" definitions")
    
    add_compile_definitions(
        HW_SOURCE=\"$ENV{HW_SRC}\"
        HW_HEADER=\"$ENV{HW_HEADER}\"
    )
endif()
