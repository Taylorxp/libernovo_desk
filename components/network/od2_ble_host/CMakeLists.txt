# 网络只依赖 SDK 与纯帧常量；产品命令和设备驱动不能被 Host 引用。
idf_component_register(SRCS "od2_ble_host.c" "od2_ble_mesh_address.c"
    INCLUDE_DIRS "include" PRIV_REQUIRES bt esp_hw_support nvs_flash esp_timer freertos desk_ble)
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_APP_ENABLE_BLE_MESH=$<BOOL:${CONFIG_APP_ENABLE_BLE_MESH}>)
# NimBLE 发送队列诊断使用 IDF 6.0.3 私有接口，只允许本组件包含它。
target_include_directories(${COMPONENT_LIB} PRIVATE "${IDF_PATH}/components/bt/host/nimble/nimble/nimble/host/src")
