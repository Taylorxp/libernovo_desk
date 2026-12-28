idf_component_register(
    SRCS "src/osal_worker.c" "src/osal_freertos.c" "src/osal_rtos_port.c" "src/backends/esp_idf/osal_freertos_port.c"
    INCLUDE_DIRS "include" "include/backends/esp_idf"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES freertos
    PRIV_REQUIRES esp_timer heap)

target_compile_definitions(${COMPONENT_LIB} PUBLIC CONFIG_OSAL_BACKEND_FREERTOS=1)
