# BLE 直连、Mesh 与 OTA

`od2_ble` 创建唯一 NimBLE Host。默认关闭 Mesh，仅启动 adapter 直连 GATT；BLE 5.0 Mesh 并发模式仍需单独实机验证后再启用。

主广播携带 Desk Service UUID，scan response 携带 `OD_xxxxxx` 名称。连接后主动完成安全流程和 ATT MTU 交换；写入、状态和通知会从 NimBLE 连接同步实际 MTU，低于 160 时拒绝普通业务。

`od2_ble_protocol` 负责分片、LegacyObject 命令、状态和异步回执；控制命令先返回受理结果，后续运动失败通过带原请求标识的 DeviceEvent 上报。

SW5 长按清配对经 `od2_ble_request_unpair()` 提交，复用协议任务及 NimBLE Host 事件：暂停直连广播，单次发送带唯一 `event_request_id` 的 `DeviceEvent.code=BLE_UNPAIR_REQUEST`，2 s 内只接受相同 request_id 的成功 Response ACK。MTU 尚未达到 160 时保留本轮状态并等待实际协商值，不再误取消；未连接、真实发送失败或 ACK 超时仍恢复广播并保留固件与电脑两端密钥，不显示成功提示。ACK 匹配表示 adapter 已接管删除请求；固件随后断线并确认删除全部电脑安全记录、订阅和地址缓存后恢复广播，手控器才显示 `bLE`。删除失败每秒重试，期间拒绝新直连并丢弃旧控制/OTA。保留本机 IRK、Mesh 和其他业务 NVS 数据，不执行整库擦除。

解绑阶段使用临界区同步，NPL 事件仅由协议任务入队，在 Host 上下文删除记录，防止旧连接断线时重新持久化密钥。事件在 Host 初始化后从现有 NPL 池获取，正常停止和启动失败均归还。未新增任务、队列或协议缓冲，手控器栈 3072 B、协议栈 8192 B、Host 配置栈 5120 B 不变。手控器、协议和 Host 的 DEBUG 资源日志每 30 秒可见；需实机观察至少两个周期且最小栈余量不低于 25%。

若旧会话正传输 OTA，开始清配对时由协议任务调用既有 reset 路径中止传输，释放 OTA 句柄和哈希上下文；不会让新连接继承旧更新事务。

随动模式通过 `keyboard_follow_enabled=true|false` 切换 ON/OFF。状态同时上报 `keyboard_follow_enabled`、`keyboard_follow_status` 和 `keyboard_follow_height_delta_mm`。旧客户端发送 `keyboard_follow_start=true` 仍可开启随动，`keyboard_follow_mode` 布尔值继续兼容。

随动高度差通过 `keyboard_follow_height_delta_mm` 设置，范围 10..800 mm，默认 20 mm；安全距离继续使用 `keyboard_follow_safe_distance_mm`，范围 15..50 mm，默认 30 mm。

BLE 状态固定上报三槽 TOF 距离和错误码，未安装或读取失败槽使用距离 `-1`、错误码 `65535`。状态还包含桌高、目标高度、小桌板位置、速度、故障、档位和 Gear Action 终态信息。

手控器本地童锁通过根字段 `keypad_child_lock` 上报，与参考工程 od2 同名，只表示本地按键被屏蔽，不表示远程命令受限。

多来源配置命令受理后，BLE 立即订阅 `OD2_EVENT_STATE_CHANGED` 并发送一帧全量状态；原有 500 ms 周期状态继续作为断线或丢包兜底。状态同时上报 `keyboard_speed_loop_active`、`keyboard_current_loop_active`、`keyboard_fault_latched` 和 `keyboard_control_mode_failed`，用于区分速度环、电流环、软件故障锁存与模式握手失败。

`keyboard_motion: query` 会立即回执并触发一帧状态。`keyboard_stepper_clear_fault=true` 只在反馈安全且硬件无故障时清除软件故障锁存。

小桌板遇阻灵敏度通过 `keyboard_speed_loop_stall_level` 按 1～4 档设置，一档最灵敏（1000 raw）、二档 1400 raw（默认）、三档 1800 raw、四档最钝（2200 raw）；状态同时回读该字段，取值 0 表示当前阈值是现场自定义标定值、不属于任何档位。原始阈值字段 `keyboard_speed_loop_stall_current_raw` 继续保留用于精细标定（数值为母线电流阈值），同帧同时出现时由 raw 字段优先生效。
