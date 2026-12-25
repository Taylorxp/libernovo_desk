idf_component_register(SRCS "od2_control_console.c" "od2_motor_console.c" INCLUDE_DIRS "include"
    PRIV_REQUIRES od2_contracts od2_control od2_console od2_desk_service od2_keyboard od2_follow_service
    od2_pressure_guard od2_supervisor od2_work_pool od2_exchange od2_m0603 esp_system freertos)
