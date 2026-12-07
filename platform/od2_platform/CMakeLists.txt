# 平台组件只负责板级 GPIO、ADC、UART、I2C 资源和安全电平。
idf_component_register(
    SRCS "src/od2_platform.c" "src/bsp_i2c.c" "src/bsp_tof.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES driver esp_adc esp_driver_gpio esp_driver_uart esp_driver_i2c freertos)
