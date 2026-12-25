# 主程序只负责启动顺序和组合根，不包含业务分支。
idf_component_register(
    SRCS "app_main.c"
    REQUIRES od2_platform od2_contracts od2_exchange od2_work_pool od2_supervisor od2_desk_service
             od2_keyboard od2_keyboard_device od2_tof_service od2_follow_service
             od2_control od2_diagnostics od2_console od2_hand_controller od2_ble nvs_flash freertos esp_system
             od2_serial_protocol)
