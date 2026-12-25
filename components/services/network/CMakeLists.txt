idf_component_register(
    SRCS
        "od2_ble_host.c"
        "od2_ble_mesh_address.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES bt desk_ble_protocol esp_hw_support esp_timer freertos nvs_flash)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
target_include_directories(${COMPONENT_LIB} PRIVATE "${IDF_PATH}/components/bt/host/nimble/nimble/nimble/host/src")
