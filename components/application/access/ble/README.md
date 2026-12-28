# BLE 直连、Mesh 与 OTA

此目录是 application/access 内的 BLE 产品接入：Direct 请求/事件、Mesh 档位策略、OTA 作业。唯一 NimBLE/GATT Host 属于 [services/network](../../../services/network/)，通过固定 hooks 接入。默认同时启用 Direct 和 Mesh；`CONFIG_APP_ENABLE_BLE_MESH=OFF` 仅隔离直连诊断。本仓使用 ESP-IDF **6.0.3**；旧 A 材料所述某次 6.0.1 控制器库替换不属于本仓安装步骤。并发射频性能需上板验收，不擅自替换已安装 SDK。

Direct 协议不再独占线程。P5 快组按固定步骤处理四槽 RX、通知、状态或分片；跨步持有一条已编码消息，Host 仅收到独立的一帧。入槽不是 SDK 成功，更不等于对端收到；以真实 SDK 回执推进片号、全量基线和 OTA 确认。慢 Flash/OTA 在 P3，原生 NimBLE 所有权仍在 Host。快组不等待 Host 互斥锁；本地 SDK NPL 适配仅影响构建副本，详见 [架构文档](../../../../docs/ARCHITECTURE.md)。

直连主广播固定使用蓝牙公共地址，携带 `OD_` 加完整蓝牙 MAC 的十五字符名称，scan response 携带 Desk Service UUID；GAP Device Name 保持同一名称。Mesh PB-ADV、PB-GATT 和 Proxy 扩展广播统一使用工厂分配且持久化到 NVS `ble_access/mesh_addr` 的随机静态地址；该地址最高两位必须为 `11`，其余 46 位不得全为 0 或全为 1。启动时先校验并加载地址，再通过 `ble_hs_id_set_rnd()` 设置为 NimBLE 随机身份；地址缺失或非法时只禁用 Mesh，直连公共地址和电脑配对保持不变，地址修改后重启生效。

Mesh PB-GATT 未配网名称使用独立前缀 `ODM_` 加公共蓝牙 MAC 后缀，便于和直连名称区分；该后缀不表示 Mesh 广播使用公共地址，PB-ADV 不携带可读设备名。共存时直连广播间隔为随机 60～100 ms，并在直连实例上请求 `+12 dBm` 发射功率，控制器实际选择值记录在 `BLE direct advertising power` 日志中；Mesh 广播仍使用不指定功率的控制器默认值。Mesh 网络消息改为底层单次发送，以增加直连广播机会并降低 Mesh 数据突发占用；配网 PB-ADV 的可靠重发和 Mesh Proxy 广播参数不受该配置影响。Mesh 初始化后恢复直连首选 MTU。连接后主动完成安全流程和 ATT MTU 交换；写入、状态和通知会从 NimBLE 连接同步实际 MTU，低于 160 时拒绝普通业务。

BLE Mesh Node 在 `esp_ble_mesh_init()` 前使用完整设备 UUID 和固定 HMAC-SHA256 密钥派生十六字节 Static OOB，并在配网能力中声明 Static OOB。该派生密钥必须与配网器一致；日志只打印派生就绪和长度，不输出 OOB 内容。

启用 NimBLE 和 BLE Mesh 时，构建阶段会在 `build/net_mesh_mtu/` 生成修补后的 Mesh 适配源码：PB-GATT 和 Proxy 分段读取当前连接的实际 ATT MTU，而不是全局首选 MTU；PB-ADV、PB-GATT、Proxy 及通用 BLE 扩展广播统一指定随机身份地址。该补丁只替换当前工程 `bt` 组件的编译源，不修改 ESP-IDF 安装目录。

本机档位变化编码一次并分配一次 RAM TID，立即广播后由共享后台的 Mesh 成员按名义 200 ms 间隔推进重发，共发送 5 次且始终使用同一载荷和 TID；每次应用广播由 Mesh 网络层单发一次，不再自动重复三帧。重发期间出现新档位时以最新档位替换旧事务。日志使用 `Mesh gear broadcast scheduled`、`Mesh gear broadcast attempt`、`Mesh gear RX`、`Mesh gear RX duplicate` 和 `Mesh gear command queued` 分别标识广播排程、每次发送结果、远端接收、重复丢弃和控制命令入队；失败或跳过路径使用 `WARN` 并打印档位、TID 或原因。档位保存打印 `Mesh gear broadcast skipped reason=gear_save`，明确不会触发 Mesh 广播。

USB 终端命令 `mesh reset` 只提交当前节点的 Mesh 本地退网，不清理直连 BLE 配对或业务 NVS。终端返回的 `accepted` 仅表示请求已提交，后续由后台的 Mesh 成员推进本地 Node Reset、清理网络信息并延迟恢复未配网广播。

USB 终端命令 `meshaddr show` 显示 NVS 中保存的工厂地址，`meshaddr set XX:XX:XX:XX:XX:XX` 校验并持久化新地址后提示重启生效；也接受连续 12 位十六进制输入。固件不提供清除命令，避免量产后误删唯一地址；每个地址的唯一性由工厂分配台账保证。

`ble_direct_protocol` 负责分片、LegacyObject 命令、状态和异步回执；控制命令先返回受理结果，后续运动失败通过带原请求标识的 DeviceEvent 上报。

对最近一次已结束档位重复发送相同 `gear_cancel_request_id` 时，固件返回受理成功作为幂等确认；该确认不表示重新停止动作，也不会再次结束原档位动作。

SW5 长按同时提交直连清配对和 Mesh 退网：`ble_access_request_unpair()` 清除电脑绑定，`ble_access_request_mesh_reset()` 通过后台的 Mesh 成员调用本地 Node Reset，清除 Mesh 网络密钥、AppKey、节点地址、模型绑定和序列号状态，完成后等待两秒再恢复 PB-ADV/PB-GATT 可配网广播。直连本地绑定删除后同样保持两秒静默再恢复 instance=2 广播，给 Adapter 和电脑系统留出完成解绑的时间。两项清理相互独立；Adapter 通知失败或发送队列排空超时不会阻止 Mesh 本地退网。只有直连绑定已清理且 Mesh 已退网或原本未配网时，手控器才显示 `bLE`；仅保留本机 IRK 和业务 NVS，不执行整库擦除。发送队列检查依赖本仓 ESP-IDF 6.0.3 NimBLE 私有接口（仅 Host 组件依赖），升级 IDF 时必须重新核对。

解绑阶段使用临界区同步，快组用可重试的零等待唤醒请求，复用静态 NPL 事件；Host 在自己的上下文删除记录，防止旧连接断线时重新持久化密钥。事件在 Host 初始化后从现有 NPL 池获取，正常停止或启动回滚必须等 SDK 停机成功后再归还；停机失败时拒绝重启复用，保留旧事件。上述解绑状态机本身不另起 worker；本仓另有共享后台处理 OTA/Mesh/偏好。任务栈、Host 配置、队列和真实测量口径见[资源清单](../../../../docs/RESOURCES.md)；静态栈无法证明最小实机余量。

若旧会话正传输 OTA，新解绑代或失效会话使尚未被领取的旧作业失效，由慢执行器处理取消/清理；已领取的 SDK 操作不能中途打断，已经成功切换启动分区的 FINISH 也不可因掉线撤销。结果仅在原会话仍匹配时发送。

随动模式通过 `keyboard_follow_enabled=true|false` 切换 ON/OFF。状态同时上报 `keyboard_follow_enabled`、`keyboard_follow_status` 和 `keyboard_follow_height_delta_mm`。旧客户端发送 `keyboard_follow_start=true` 仍可开启随动，`keyboard_follow_mode` 布尔值继续兼容。

随动高度差通过 `keyboard_follow_height_delta_mm` 设置，范围 10..800 mm，默认 20 mm；安全距离继续使用 `keyboard_follow_safe_distance_mm`，范围 15..50 mm，默认 30 mm。

BLE 状态固定上报三槽 TOF 距离和错误码，未安装或读取失败槽使用距离 `-1`、错误码 `65535`。状态还包含桌高、目标高度、小桌板位置、速度、故障、档位和 Gear Action 终态信息。

当前选中档位通过根字段 `keyboard_gear` 编码为原生 `desk.current_gear`：未运行过档位时为 0，档位 1～3 开始后更新并保持到下次选择。`gear_sequence_active` 单独表示档位流程是否正在执行。

手控器本地童锁通过根字段 `keypad_child_lock` 上报，与参考工程 od2 同名，只表示本地按键被屏蔽，不表示远程命令受限。

Control 把受理结果、状态变化、动作终态等按值投递到固定的 Direct 通知端点；快组中的 Direct 成员按序取件并尝试回复或刷新状态，无动态订阅。队满/断线不能承诺可靠事件送达，状态重同步也不能重建全部历史终态。状态同时上报 `keyboard_speed_loop_active`、`keyboard_current_loop_active`、`keyboard_fault_latched` 和 `keyboard_control_mode_failed`，用于区分速度环、电流环、软件故障锁存与模式握手失败。

`keyboard_motion: query` 会立即回执并触发一帧状态。`keyboard_stepper_clear_fault=true` 只在反馈安全且硬件无故障时清除软件故障锁存。

小桌板遇阻灵敏度通过 `keyboard_speed_loop_stall_level` 按 1～4 档设置，一档最灵敏（1000 raw）、二档 1400 raw（默认）、三档 1800 raw、四档最钝（2200 raw）；状态同时回读该字段，取值 0 表示当前阈值是现场自定义标定值、不属于任何档位。原始阈值字段 `keyboard_speed_loop_stall_current_raw` 继续保留用于精细标定（数值为母线电流阈值），同帧同时出现时由 raw 字段优先生效。


## 移植边界与执行上下文

| 所有者 | 负责 | 移植时不可改变的约定 |
| --- | --- | --- |
| Access Direct | 编解码、命令受理、状态投影、重组与有限步 TX 游标 | 快速池只投递/轮询一次 Host 工作，不在此处等待 NimBLE 锁。只有对应连接代次的真实 Host 结果才能推进游标。 |
| Access Mesh | 厂商档位载荷、来源与 TID 去重、退网状态、重发策略 | 保留同步入站受理/回包；模型入站上下文只允许在该回调中借用。慢池启动/推进广播，保持同一 TID 共 5 次、间隔 200 ms，不把 SDK 提交等同于空口接收。 |
| Access OTA | 静止准入、消息偏移/大小检查、请求/回复、目标摘要比较、选择写入启动元数据的时机 | 保留同一慢池成员，成功的状态发送才可触发运行镜像确认；只有查询为待验证且标记成功才记录 confirmed。SDK 拒绝的 BEGIN 仍返回原产品结果。 |
| Network 原生后端 | Direct GATT/Host（含非阻塞 NPL 入口）、Mesh 模型与原生回调、OTA 备用分区/写入和标准库 SHA-256、Static OOB 的标准库运算 | 不引入业务线程、不保存临时回包上下文，不把 A 的命令映射换成 B 的 Desk 协议。 |
| Platform / OSAL / Logging / Storage | 版本/蓝牙 MAC/启动随机数/重启；毫秒/微秒时钟、临界区、静态 FIFO；日志；类型化存储会话 | 命名仍由 OD2 决定。网口恢复工厂地址仍读取 `ble_access/mesh_addr` 六字节 blob；升级记录仍为 `od2_ota/confirmed` u8、`update_id` 和 `version` 两个字符串。 |

新平台需提供同一传输、错误值和生命周期契约；替换硬件后必须另做真实 GATT/Mesh 配网、升级与回滚、掉电恢复和并发时延验证。主机测试只验证合同，不代表空口或 Flash 实测。
