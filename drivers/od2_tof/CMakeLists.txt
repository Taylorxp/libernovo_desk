# GP2AP04VT 三槽驱动，复用旧工程厂商 API 与移植层。
idf_component_register(
    SRCS "gp2ap04vt_porting/drv_gp2ap04vt_init.c"
         "gp2ap04vt_porting/drv_gp2ap04vt_measurement.c"
         "gp2ap04vt_porting/drv_gp2ap04vt_porting.c"
         "gp2ap04vt_api/gp2ap04vt_api.c"
         "gp2ap04vt_api/gp2ap04vt_firmware.c"
    INCLUDE_DIRS "gp2ap04vt_porting" "gp2ap04vt_api" "gp2ap04vt_logic/include"
    REQUIRES od2_platform freertos esp_timer)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_TOF_SENSOR_COUNT=${CONFIG_APP_TOF_SENSOR_COUNT})
