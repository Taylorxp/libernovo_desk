# USB Serial/JTAG 文本调试终端。
idf_component_register(
    SRCS "src/od2_console.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_system esp_app_format esp_driver_usb_serial_jtag log)
