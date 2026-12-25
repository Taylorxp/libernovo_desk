# USB 二进制调试协议：复用 console 的字节通道，按名义 10 ms 周期输出状态帧并处理命令。
idf_component_register(
    SRCS "src/od2_serial_protocol.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_console od2_contracts od2_desk_service od2_keyboard od2_tof_service
             od2_pressure_guard od2_serial_port od2_exchange od2_platform freertos esp_timer)
