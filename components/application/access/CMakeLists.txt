idf_component_register(
    SRCS
        "ble/ble_mesh_protocol.c"
        "ble/mesh_uuid.c"
        "ble/od2_ble.c"
        "ble/od2_ble_jobs.c"
        "ble/od2_ble_mesh.c"
        "ble/od2_ble_ota.c"
        "ble/od2_ble_protocol.c"
        "ble/od2_ble_state_codec.c"
        "ble/od2_ble_legacy_command.c"
        "ble/od2_ble_tx.c"
        "diagnostics/od2_console.c"
        "diagnostics/od2_control_console.c"
        "diagnostics/od2_diagnostic_console.c"
        "diagnostics/od2_control_diagnostic_console.c"
        "diagnostics/od2_trace_console.c"
        "diagnostics/od2_serial_protocol.c"
        "od2_hand_controller.c"
        "od2_access_executor.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "ble"
    REQUIRES contracts
    PRIV_REQUIRES cjson desk_ble_protocol exchange logging network osal storage platform)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
