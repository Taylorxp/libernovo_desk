idf_component_register(
    SRCS "src/backends/esp_idf/platform.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_app_format esp_hw_support esp_system)
