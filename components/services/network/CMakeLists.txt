idf_component_register(
    SRCS
        "mesh_port_esp_idf.c"
        "mesh_oob_port_psa.c"
        "ble_ota_port_esp_idf.c"
        "od2_ble_host.c"
        "od2_ble_unpair.c"
        "od2_ble_session.c"
        "od2_ble_security.c"
        "od2_ble_gatt.c"
        "od2_ble_advertising.c"
        "od2_ble_mesh_address.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES app_update mbedtls bt desk_ble_protocol esp_hw_support esp_timer freertos platform logging storage esp_common)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
target_include_directories(${COMPONENT_LIB} PRIVATE "${IDF_PATH}/components/bt/host/nimble/nimble/nimble/host/src")
