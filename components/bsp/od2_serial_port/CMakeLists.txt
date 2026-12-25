# USB Serial/JTAG 原始字节通道：文本日志继续走 stdout，二进制帧走独立原始写接口。
idf_component_register(
    SRCS "src/od2_serial_port.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_platform esp_driver_usb_serial_jtag freertos log)
