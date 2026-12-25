# 统一命令路由、运动仲裁和档位联动控制服务。
idf_component_register(
    SRCS "src/od2_control.c" "src/od2_control_console.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_sys_notify od2_desk_service od2_keyboard
             od2_follow_service od2_tof_service od2_AppStored od2_platform od2_console
             od2_pressure_guard od2_supervisor freertos esp_timer esp_system heap)
