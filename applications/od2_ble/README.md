# BLE 直连、Mesh 与 OTA

`od2_ble` 创建唯一 NimBLE Host。默认关闭 Mesh，仅启动 adapter 直连 GATT；BLE 5.0 Mesh 并发模式仍需单独实机验证后再启用。

主广播携带 Desk Service UUID，scan response 携带 `OD_xxxxxx` 名称。连接后主动完成安全流程和 ATT MTU 交换，MTU 低于 160 时拒绝业务写和状态通知。

`od2_ble_protocol` 负责分片、LegacyObject 命令、状态和异步回执；控制命令先返回受理结果，后续运动失败通过带原请求标识的 DeviceEvent 上报。

随动模式通过 `keyboard_follow_enabled=true|false` 切换 ON/OFF。状态同时上报 `keyboard_follow_enabled`、`keyboard_follow_status` 和 `keyboard_follow_height_delta_mm`。旧客户端发送 `keyboard_follow_start=true` 仍可开启随动，`keyboard_follow_mode` 布尔值继续兼容。

随动高度差通过 `keyboard_follow_height_delta_mm` 设置，范围 10..800 mm，默认 20 mm；安全距离继续使用 `keyboard_follow_safe_distance_mm`，范围 15..50 mm，默认 30 mm。

BLE 状态固定上报三槽 TOF 距离和错误码，未安装或读取失败槽使用距离 `-1`、错误码 `65535`。状态还包含桌高、目标高度、小桌板位置、速度、故障、档位和 Gear Action 终态信息。

手控器本地童锁通过根字段 `keypad_child_lock` 上报，与参考工程 od2 同名，只表示本地按键被屏蔽，不表示远程命令受限。

多来源配置命令受理后，BLE 立即订阅 `OD2_EVENT_STATE_CHANGED` 并发送一帧全量状态；原有 500 ms 周期状态继续作为断线或丢包兜底。状态同时上报 `keyboard_speed_loop_active`、`keyboard_current_loop_active`、`keyboard_fault_latched` 和 `keyboard_control_mode_failed`，用于区分速度环、电流环、软件故障锁存与模式握手失败。

`keyboard_motion: query` 会立即回执并触发一帧状态。`keyboard_stepper_clear_fault=true` 只在反馈安全且硬件无故障时清除软件故障锁存。
