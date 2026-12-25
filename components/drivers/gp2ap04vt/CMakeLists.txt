idf_component_register(
    SRCS
        "drv_gp2ap04vt_init.c"
        "drv_gp2ap04vt_measurement.c"
        "drv_gp2ap04vt_porting.c"
        "gp2ap04vt_api/gp2ap04vt_api.c"
        "gp2ap04vt_api/gp2ap04vt_firmware.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "." "gp2ap04vt_api"
    PRIV_REQUIRES bsp esp_timer freertos logging)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_TOF_SENSOR_COUNT=${CONFIG_APP_TOF_SENSOR_COUNT})
