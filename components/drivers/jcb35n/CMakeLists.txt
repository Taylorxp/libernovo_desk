idf_component_register(
    SRCS
        "drv_jcb35n_cmd.c"
        "jcb35n_proto_frm.c"
        "jcb35n_proto_parse.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES bsp)
