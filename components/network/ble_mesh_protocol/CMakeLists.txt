# BLE Mesh 档位 Vendor Model payload 编解码器；零 ESP-IDF 依赖，可直接主机测试。
idf_component_register(
    INCLUDE_DIRS "include"
    SRCS "src/ble_mesh_protocol.c")
