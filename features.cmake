# OD2 编译期硬件拓扑配置；当前仅保留实际使用的 TOF 数量。
set(CONFIG_APP_TOF_SENSOR_COUNT 1)
# BLE Mesh 与 adapter 直连并发会触发控制器断言，默认仅启用直连。
option(CONFIG_APP_ENABLE_BLE_MESH "Enable concurrent BLE Mesh node" OFF)
