idf_component_register(
    SRCS
        "src/bsp_gpio.c"
        "src/bsp_uart.c"
        "src/bsp_i2c.c"
        "src/bsp_desk.c"
        "src/bsp_tray_limit.c"
        "src/bsp_tray_m0603b223.c"
        "src/bsp_keypad.c"
        "src/bsp_pressure_film.c"
        "src/bsp_tof.c"
        "src/bsp_platform.c"
        "src/bsp_serial_port.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES contracts
    PRIV_REQUIRES esp_common driver esp_adc esp_driver_gpio esp_driver_i2c esp_driver_uart esp_driver_usb_serial_jtag esp_rom freertos log logging)
