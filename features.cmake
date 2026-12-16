# OD2 编译期硬件拓扑配置；当前仅保留实际使用的 TOF 数量。
set(CONFIG_APP_TOF_SENSOR_COUNT 1)
# 默认启用与 vendor 控制器库匹配的 BLE Mesh 并发能力。
option(CONFIG_APP_ENABLE_BLE_MESH "Enable concurrent BLE Mesh node" ON)
