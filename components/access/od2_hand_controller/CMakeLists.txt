# GN1650 手控器按键手势和数码管显示服务。
idf_component_register(
    SRCS "src/od2_hand_controller.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_control od2_exchange od2_gn1650 od2_desk_service
             od2_follow_service od2_platform od2_ble freertos esp_timer
    PRIV_REQUIRES od2_work_pool)
