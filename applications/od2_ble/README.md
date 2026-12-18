# BLE 直连、Mesh 与 OTA

`od2_ble` 创建唯一 NimBLE Host，默认同时启动 adapter 直连 GATT 和 BLE Mesh Node；`CONFIG_APP_ENABLE_BLE_MESH=OFF` 仅作为隔离直连问题的诊断构建。共存构建必须使用已替换到 ESP-IDF 6.0.1 ESP32-S3 控制器目录的供应商 `libbtdm_app*.a`，原库备份与供应商库校验值应与本次替换一致。

主广播携带 `OD_` 加完整蓝牙 MAC 的十五字符名称，scan response 携带 Desk Service UUID；GAP Device Name 和 Mesh 未配网名称使用同一字符串。共存时直连广播间隔为 200～250 ms，Mesh 初始化后恢复直连首选 MTU。连接后主动完成安全流程和 ATT MTU 交换；写入、状态和通知会从 NimBLE 连接同步实际 MTU，低于 160 时拒绝普通业务。

BLE Mesh Node 在 `esp_ble_mesh_init()` 前使用完整设备 UUID 和固定 HMAC-SHA256 密钥派生十六字节 Static OOB，并在配网能力中声明 Static OOB。该派生密钥必须与配网器一致；日志只打印派生就绪和长度，不输出 OOB 内容。

启用 NimBLE 和 BLE Mesh 时，构建阶段会在 `build/od2_mesh_mtu/` 生成修补后的 Mesh 适配源码，使 PB-GATT 和 Proxy 分段读取当前连接的实际 ATT MTU，而不是全局首选 MTU；该补丁只替换当前工程 `bt` 组件的编译源，不修改 ESP-IDF 安装目录。

Mesh 档位联动日志使用 `Mesh gear broadcast queued`、`Mesh gear RX`、`Mesh gear RX duplicate` 和 `Mesh gear command queued` 分别标识本机广播入队、远端接收、重复丢弃和控制命令入队；失败或跳过路径使用 `WARN` 并打印档位、TID 或原因。档位保存打印 `Mesh gear broadcast skipped reason=gear_save`，明确不会触发 Mesh 广播。

`od2_ble_protocol` 负责分片、LegacyObject 命令、状态和异步回执；控制命令先返回受理结果，后续运动失败通过带原请求标识的 DeviceEvent 上报。

SW5 长按同时提交直连清配对和 Mesh 退网：`od2_ble_request_unpair()` 清除电脑绑定，`od2_ble_request_mesh_reset()` 通过 BLE 协议任务调用本地 Node Reset，清除 Mesh 网络密钥、AppKey、节点地址、模型绑定和序列号状态，完成后等待两秒再恢复 PB-ADV/PB-GATT 可配网广播。直连本地绑定删除后同样保持两秒静默再恢复 instance=2 广播，给 Adapter 和电脑系统留出完成解绑的时间。两项清理相互独立；Adapter 通知失败或发送队列排空超时不会阻止 Mesh 本地退网。只有直连绑定已清理且 Mesh 已退网或原本未配网时，手控器才显示 `bLE`；仅保留本机 IRK 和业务 NVS，不执行整库擦除。发送队列检查依赖当前固定的 ESP-IDF 6.0.1 NimBLE 内部结构，升级 IDF 时必须重新核对。

解绑阶段使用临界区同步，NPL 事件仅由协议任务入队，在 Host 上下文删除记录，防止旧连接断线时重新持久化密钥。事件在 Host 初始化后从现有 NPL 池获取，正常停止和启动失败均归还。未新增任务、队列或协议缓冲，手控器栈 3072 B、协议栈 8192 B、Host 配置栈 5120 B 不变。手控器、协议和 Host 的 DEBUG 资源日志每 30 秒可见；需实机观察至少两个周期且最小栈余量不低于 25%。

若旧会话正传输 OTA，开始清配对时由协议任务调用既有 reset 路径中止传输，释放 OTA 句柄和哈希上下文；不会让新连接继承旧更新事务。

随动模式通过 `keyboard_follow_enabled=true|false` 切换 ON/OFF。状态同时上报 `keyboard_follow_enabled`、`keyboard_follow_status` 和 `keyboard_follow_height_delta_mm`。旧客户端发送 `keyboard_follow_start=true` 仍可开启随动，`keyboard_follow_mode` 布尔值继续兼容。

随动高度差通过 `keyboard_follow_height_delta_mm` 设置，范围 10..800 mm，默认 20 mm；安全距离继续使用 `keyboard_follow_safe_distance_mm`，范围 15..50 mm，默认 30 mm。

BLE 状态固定上报三槽 TOF 距离和错误码，未安装或读取失败槽使用距离 `-1`、错误码 `65535`。状态还包含桌高、目标高度、小桌板位置、速度、故障、档位和 Gear Action 终态信息。

手控器本地童锁通过根字段 `keypad_child_lock` 上报，与参考工程 od2 同名，只表示本地按键被屏蔽，不表示远程命令受限。

多来源配置命令受理后，BLE 立即订阅 `OD2_EVENT_STATE_CHANGED` 并发送一帧全量状态；原有 500 ms 周期状态继续作为断线或丢包兜底。状态同时上报 `keyboard_speed_loop_active`、`keyboard_current_loop_active`、`keyboard_fault_latched` 和 `keyboard_control_mode_failed`，用于区分速度环、电流环、软件故障锁存与模式握手失败。

`keyboard_motion: query` 会立即回执并触发一帧状态。`keyboard_stepper_clear_fault=true` 只在反馈安全且硬件无故障时清除软件故障锁存。

小桌板遇阻灵敏度通过 `keyboard_speed_loop_stall_level` 按 1～4 档设置，一档最灵敏（1000 raw）、二档 1400 raw（默认）、三档 1800 raw、四档最钝（2200 raw）；状态同时回读该字段，取值 0 表示当前阈值是现场自定义标定值、不属于任何档位。原始阈值字段 `keyboard_speed_loop_stall_current_raw` 继续保留用于精细标定（数值为母线电流阈值），同帧同时出现时由 raw 字段优先生效。
