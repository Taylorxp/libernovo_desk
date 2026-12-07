# JCB35N 驱动组件只组合共享协议与 UART1 原始传输。
idf_component_register(
    SRCS "drv_jcb35n_cmd.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_platform jcb35n_protocol)
