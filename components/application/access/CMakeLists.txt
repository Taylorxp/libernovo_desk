idf_component_register(
    SRCS
        "ble/ble_mesh_protocol.c"
        "ble/mesh_uuid.c"
        "ble/ble_access.c"
        "ble/ble_ota_jobs.c"
        "ble/ble_mesh.c"
        "ble/ble_ota.c"
        "ble/ble_direct_protocol.c"
        "ble/ble_direct_state_codec.c"
        "ble/ble_direct_legacy_command.c"
        "ble/ble_direct_tx.c"
        "diagnostics/app_console.c"
        "diagnostics/app_control_console.c"
        "diagnostics/app_diagnostic_console.c"
        "diagnostics/app_control_diagnostic_console.c"
        "diagnostics/app_trace_console.c"
        "diagnostics/d2_serial_protocol.c"
        "hand_controller.c"
        "app_access_executor.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "ble"
    REQUIRES contracts
    PRIV_REQUIRES cjson desk_ble_protocol exchange governance logging network osal storage platform)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
