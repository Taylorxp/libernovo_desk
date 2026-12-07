# 桌面高度应用状态机与 JCB35N 反馈适配。
idf_component_register(
    SRCS "src/od2_desk_service.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_jcb35n od2_platform freertos)
