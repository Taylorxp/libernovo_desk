idf_component_register(
    SRCS
        "mesh_port_esp_idf.c"
        "mesh_oob_port_psa.c"
        "ble_ota_port_esp_idf.c"
        "net_ble_host.c"
        "net_ble_unpair.c"
        "net_ble_session.c"
        "net_ble_security.c"
        "net_ble_gatt.c"
        "net_ble_advertising.c"
        "net_ble_mesh_address.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES app_update mbedtls bt desk_ble_protocol esp_hw_support esp_timer freertos platform logging storage esp_common)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
target_include_directories(${COMPONENT_LIB} PRIVATE "${IDF_PATH}/components/bt/host/nimble/nimble/nimble/host/src")
