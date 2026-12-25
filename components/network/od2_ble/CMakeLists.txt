# BLE 直连与 BLE Mesh 共用单一 NimBLE Host，广播使用各自独立的身份地址。
idf_component_register(
    SRCS "src/od2_ble_jobs.c" "src/od2_ble.c" "src/od2_ble_protocol.c" "src/od2_ble_mesh.c" "src/od2_ble_mesh_address.c"
         "src/od2_ble_ota.c" "src/mesh_uuid.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_exchange od2_work_pool od2_control od2_desk_service od2_keyboard od2_follow_service
             od2_tof_service od2_supervisor od2_console desk_ble ble_mesh_protocol cjson bt
             esp_hw_support nvs_flash app_update esp_app_format esp_timer freertos mbedtls)

# 将 Mesh 并发开关限制在 BLE 组件内，默认构建只启动 adapter 直连。
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)

# 清配对需要读取 NimBLE 连接发送队列，私有头文件路径固定对应当前 ESP-IDF 6.0.1。
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${IDF_PATH}/components/bt/host/nimble/nimble/nimble/host/src")
