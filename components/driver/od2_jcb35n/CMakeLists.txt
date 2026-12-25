# JCB35N 驱动组件只组合共享协议与 UART1 原始传输。
idf_component_register(
    SRCS "protocol/src/jcb35n_proto_frm.c" "protocol/src/jcb35n_proto_parse.c"
         "drv_jcb35n_cmd.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "protocol/include"
    REQUIRES od2_platform)
