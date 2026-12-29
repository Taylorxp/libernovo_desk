# BLE 直连协议

`desk_ble` 提供 BleFrame 分片、DeskMessage、DeviceIdentity、LegacyObject 和 CRC32C 的有界编解码。

最大完整消息 8192 字节，最小 ATT MTU 160、首选 ATT MTU 512。分片大小由实际 MTU 计算，分片、重组和协议状态由 `ble_direct_protocol` 管理。

本组件不依赖 BLE Host、FreeRTOS 或具体应用状态，可直接做主机侧编解码测试。

存在在线连接时，清配对复用 `DeviceEvent`，`code` 为 `BLE_UNPAIR_REQUEST`（18 字节），`detail` 为空，关联请求标识携带本轮唯一 `request_id`。固件只发送一次，不等待 adapter Response ACK；发送后停止新增业务通知，并在 NimBLE 发送队列和控制器未完成包计数清零后主动断线，再清理本地密钥并显示 `bLE`。adapter 收到通知后自行取消持久自动回连并执行平台解绑，不应依赖回复 ACK；Windows 删除系统配对，macOS 断开并取消自动回连，由用户手动忽略系统设备。无在线连接时协议层不发送此消息，由应用层直接清理本地电脑配对记录。

Legacy 和 Message 使用同组件私有的 [desk_ble_wire.c](desk_ble_wire.c)：共享有界 varint、嵌套消息长度回填及 UTF-8 字节验证。各自仍拥有字段限制、业务含义、错误语义；Identity 对 varint 最短编码与零字节的更严格规则不得合并为宽松解析。Frame 游标仍独立。共享原语不是新的公开层。
