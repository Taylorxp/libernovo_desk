# BLE 直连协议

`desk_ble` 提供 BleFrame 分片、DeskMessage、DeviceIdentity、LegacyObject 和 CRC32C 的有界编解码。

最大完整消息 8192 字节，最小 ATT MTU 160、首选 ATT MTU 512。分片大小由实际 MTU 计算，分片、重组和协议状态由 `od2_ble_protocol` 管理。

本组件不依赖 BLE Host、FreeRTOS 或具体应用状态，可直接做主机侧编解码测试。
