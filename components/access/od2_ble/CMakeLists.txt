# BLE 直连与 BLE Mesh 共用单一 NimBLE Host，广播使用各自独立的身份地址。
idf_component_register(
    SRCS "src/od2_ble_tx.c" "src/od2_ble_jobs.c" "src/od2_ble.c" "src/od2_ble_protocol.c" "src/od2_ble_mesh.c"
         "src/od2_ble_ota.c" "src/mesh_uuid.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES od2_ble_host od2_contracts od2_exchange od2_work_pool od2_control od2_desk_service od2_keyboard od2_follow_service
             od2_tof_service od2_supervisor od2_console desk_ble ble_mesh_protocol cjson bt
             esp_hw_support nvs_flash app_update esp_app_format esp_timer freertos mbedtls)

# 将 Mesh 并发开关限制在 BLE 组件内，默认构建只启动 adapter 直连。
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
