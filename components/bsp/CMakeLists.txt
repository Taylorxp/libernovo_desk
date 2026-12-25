idf_component_register(
    SRCS
        "bsp_i2c.c"
        "bsp_tof.c"
        "od2_platform.c"
        "od2_serial_port.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts
    PRIV_REQUIRES esp_common driver esp_adc esp_driver_gpio esp_driver_i2c esp_driver_uart esp_driver_usb_serial_jtag freertos log logging)
