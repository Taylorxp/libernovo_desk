idf_component_register(
    SRCS
        "app_main.c"
    PRIV_REQUIRES access bsp contracts core device domain_services esp_system exchange freertos logging nvs_flash tasks)
