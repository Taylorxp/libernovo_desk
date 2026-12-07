# 组件初始化监督与降级状态记录。
idf_component_register(
    SRCS "src/od2_supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_sys_notify freertos log)
