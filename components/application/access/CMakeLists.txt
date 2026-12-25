idf_component_register(
    SRCS
        "ble/ble_mesh_protocol.c"
        "ble/mesh_uuid.c"
        "ble/od2_ble.c"
        "ble/od2_ble_jobs.c"
        "ble/od2_ble_mesh.c"
        "ble/od2_ble_ota.c"
        "ble/od2_ble_protocol.c"
        "ble/od2_ble_tx.c"
        "diagnostics/od2_console.c"
        "diagnostics/od2_control_console.c"
        "diagnostics/od2_motor_console.c"
        "diagnostics/od2_serial_protocol.c"
        "od2_hand_controller.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "ble"
    REQUIRES contracts esp_common
    PRIV_REQUIRES app_update bsp bt cjson core desk_ble_protocol device domain_services esp_app_format esp_hw_support esp_system esp_timer exchange freertos gn1650 log logging m0603 mbedtls network nvs_flash osal platform tasks)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
