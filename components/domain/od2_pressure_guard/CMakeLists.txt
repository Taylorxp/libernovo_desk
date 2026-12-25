# 压力膜防撞保护组件：双路采样、空载基准、急停和桌面回升。
idf_component_register(
    SRCS "src/od2_pressure_guard.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_platform freertos PRIV_REQUIRES od2_AppStored)
