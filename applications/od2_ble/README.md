# BLE 直连、Mesh 与 OTA

`od2_ble` 创建唯一 NimBLE Host；默认按 `CONFIG_APP_ENABLE_BLE_MESH=OFF` 只启动 adapter 直连 GATT，设备名称由蓝牙 MAC 后三字节生成。

`CONFIG_APP_ENABLE_BLE_MESH=ON` 可在 Host 同步后启动 Mesh Node，但当前 ESP-IDF 6.0.1 控制器在直连连接与 Mesh 扫描并发时可能触发 `sch_arb.c` 断言，启用前必须完成实机并发验证。

直连使用扩展广播实例 2；启用 Mesh 时使用实例 0/1，并依赖 BLE 5.0 扩展广播、Mesh 多广播实例和对应缓冲。响应特征使用 Notify，写入请求前客户端必须完成通知订阅。

直连主广播携带 Flags 和 Desk Service 128 位 UUID，scan response 携带 `OD_xxxxxx` 名称，与旧工程和 Windows adapter 的发现约定保持一致。

启用 BLE 5.0 Mesh 时，必须在 NimBLE Host 启动前调用 ESP-IDF 的 `bt_mesh_gatts_svcs_add()` 注册 Mesh Provisioning 和 Proxy GATT 服务，否则 `esp_ble_mesh_init()` 会因服务未注册触发断言重启。

Mesh 初始化后若配网使能暂时失败，保留已初始化状态并每 10 s 重试；配网完成后向监督层恢复 READY 状态。

`od2_ble_protocol` 负责分片、LegacyObject 命令、状态和异步回执；`od2_ble_mesh` 负责七字节档位 Vendor Model；`od2_ble_ota` 负责 SHA-256 校验、双分区写入、启动切换和镜像确认。主程序在核心组件启动完成后主动确认当前镜像，不依赖 BLE 客户端是否连接。

BLE 协议和 Mesh 分别持有自己的 `sys_notify_message_t` 静态队列，并在协议任务上下文处理命令结果、故障、动作终态和档位广播事件。

控制命令采用双阶段结果：先返回 BLE 外层请求是否受理，后续运动阻挡、故障、超时或替代通过 `DeviceEvent` 上报，并在 `related_request_id` 中优先携带 adapter Action 编号。

LegacyObject 状态补齐 `desk_motion`、目标高度、故障、运动文字、档位数组和 `gear_action`；
同时上报 `keyboard_speed_rpm`、`keyboard_stepper_acceleration_ms_per_rpm`、`desk_speed_limit` 和
`desk_run_speed` 当前配置值。手控器本地童锁通过根字段 `keypad_child_lock` 上报，与参考工程 od2 同名，
只表示本地按键被屏蔽，不表示远程命令受限。
尚未收到显式定高目标时，`desk_target_height_mm` 上报为 `null`。
`keyboard_motion: query` 直接回执并触发一帧状态。分片大小按实际 ATT MTU 动态计算，最小 MTU 为 160。

一次性随动使用 `keyboard_follow_start=true`，不占用持久开关状态；状态以 `keyboard_follow_status` 上报。
`keyboard_stepper_clear_fault=true` 仅清除反馈安全时仍由软件锁存的故障，硬件仍报错时拒绝。
BLE 状态固定上报三槽 `keyboard_tof_*_distance_mm` 和 `keyboard_tof_*_error_code`；未安装或读取失败槽使用距离
`-1`、错误码 `65535`。随动安全距离通过 `keyboard_follow_safe_distance_mm` 设置和回显。

Windows 删除配对不会通知设备；同一对端再次配对时，固件会删除冲突的旧 bond 并在当前连接上继续配对，且拒绝密钥长度、Secure Connections 或认证等级降级。

设备连接后主动发起安全流程和 ATT MTU 交换。MTU 未达到协议最小值 160 时不发送状态帧、不接受业务写请求；
订阅后仍未完成交换时会再次请求。连接、断开原因、加密结果、订阅和实际 MTU 均写入日志；
加密失败时删除当前对端失配 bond 并断开，等待 adapter 下一次连接重新配对。

协议任务使用 8192 字节静态栈。周期状态仅在连接且已订阅时生成，避免无连接时重复构造 JSON。
