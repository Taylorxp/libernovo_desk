# 键盘小桌板的距离跟随和升降联动状态机。
idf_component_register(
    SRCS "src/od2_follow_service.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_keyboard od2_platform freertos esp_timer)
