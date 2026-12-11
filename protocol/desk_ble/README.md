# BLE 直连协议

`desk_ble` 提供 BleFrame 分片、DeskMessage、DeviceIdentity、LegacyObject 和 CRC32C 的有界编解码。

最大完整消息 8192 字节，最小 ATT MTU 160、首选 ATT MTU 512。分片大小由实际 MTU 计算，分片、重组和协议状态由 `od2_ble_protocol` 管理。

本组件不依赖 BLE Host、FreeRTOS 或具体应用状态，可直接做主机侧编解码测试。

清配对复用 `DeviceEvent`，`code` 为 `BLE_UNPAIR_REQUEST`（18 字节），`detail` 为空，关联请求标识携带本轮唯一 `request_id`。固件只发送一次，并在 2 s 内等待相同 request_id 的成功 Response ACK。adapter 在通知回调登记待办，由管理线程先通过 reply 接口发送 ACK，不占用普通命令 pending；写入成功后才取消持久自动回连并执行平台解绑。Windows 删除系统配对，macOS 断开并取消自动回连，由用户手动忽略系统设备。ACK 失败不得删除电脑配对；平台解绑失败保留已 ACK 状态并只重试平台操作。固件只在匹配 ACK、断线且本地密钥删除成功后显示 `bLE`。
