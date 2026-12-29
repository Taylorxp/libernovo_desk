idf_component_register(
    SRCS "app_main.c" "app_startup.c"
    PRIV_REQUIRES access bsp contracts device domain_services exchange governance logging osal storage tasks)
