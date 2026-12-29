# OD2 通信架构与运行契约

**行为基线：`6923765`（第五轮维护性重构完成态）。** 本文采用现行职责命名，是内部通信机制的主入口，不重新定义对外线协议；产品身份与旧协议字符串见 [命名规则](development/module_naming.md)。架构层级及依赖规则见 [ARCHITECTURE](ARCHITECTURE.md)，功能定位见 [FLOW_INDEX](FLOW_INDEX.md)，容量及板级参数见 [RESOURCES](RESOURCES.md)。[离线 HTML 阅读版](communication.html)。

## 1. 先分清四种“通信”

OD2 是**单写者、事件驱动的分层控制架构**，而不是全局 Pub/Sub，也不是将所有业务放进一个状态机。业务事件、线程调度、硬件反馈和外部传输分别有自己的契约。

| 范畴 | 现行机制 | 为什么这样设计 |
|---|---|---|
| 跨任务命令及结果 | Exchange 固定类型路由、按值复制、有限容量 | 生产者/消费者明确，能给出准入失败原因；不动态订阅或广播一切 |
| 当前事实与采样 | 最新值邮箱、有效性和时间戳、Control 只读观察投影 | 读者无权写回业务；连续采样可以覆盖，不等于可靠事件 |
| 同一执行上下文 | Core/Domain 状态机、注入的类型化 Device 端口同步调用 | 不为了“全事件化”把真实设备受理结果变为不确定异步调用 |
| 跨 SDK/慢域 | 固定单槽作业、显式完成值、会话代次、非阻塞唤醒 | 消除快路径等待 Flash/Host 的设计依赖；不承诺 SDK 操作硬时限 |

任务通知、二值信号量只用于唤醒，不代表已收到 N 条消息。状态机负责业务决策，不是通用通信总线。外部 BLE、Mesh、D2、UART 是各自协议，不是 Exchange 的一部分。

## 2. 一次普通命令如何走完整链路

![命令与回执：接入、固定路由、业务受理、设备事实和 BLE SDK 结算](diagrams/command-flow.svg)

1. 接入者解析并复制为 [app_command_t](../components/common/contracts/include/app_command_contract.h)，带命令、来源、参数及适用的关联标识。Hand/Mesh 特定效果以 intent_flags 表达；Core 不按传输来源决定业务。
2. `app_exchange_submit()` 给出类型化准入及本次启动内非零 trace_id（可选输出）；QUEUED 只说明有可用槽。带可靠 Direct 回执的命令通常先预留记录，急停有无回执降级例外。
3. P6 Control Task 领取值，交给 [app_control.c](../components/application/core/app_control.c)，按 [显式命令归属](../components/application/core/command_traits.c)、维护许可、设备就绪/反馈、已有动作及保护条件仲裁。
4. Core/Domain 在 Control 上下文同步调用已注入的 [Device 端口](../components/common/contracts/include/device_ports.h)。JCB35N 的设备端口返回实际调用结果；M0603 的期望/停止通过自己的 link mailbox 交给 P7 owner。端口成功或 UART TX 成功都不意味着机械到位。
5. Control 产生 `app_command_result_t`（业务受理/拒绝），对有终态契约的请求再产生 `operation_outcome_t`（完成、取消、替换或故障等）；[operation.c](../components/application/core/operation.c) 以及档位、领域状态机以有效的新鲜反馈和契约判断。
6. Direct 读取已保存回执，经分片发送游标、Host 固定帧槽交给 NimBLE SDK。完整匹配发送后结算记录。SDK_SETTLED 不意味着 App 已收到或消费；USB/D2 与 Mesh 没有这套可靠 Direct 回执契约。

| 需要区别的阶段 | 首查证据 |
|---|---|
| 外部语法解析失败 | Access 对应入口和 codec；尚未提交 Exchange 的失败不一定有 trace |
| ADMISSION | QUEUED 或具体失败原因，trace_id |
| DEQUEUE / PURGED | Control 领取、优先领取、已取消或清理 |
| CONTROL_RESULT | 业务受理结果及是否期待终态；设备端口受理不是到位 |
| TERMINAL | 真实操作结算；非所有命令都有动作终态 |
| SDK_SETTLED / RECEIPT_DROPPED | Direct 回执的 SDK 结算或丢弃；非客户端送达证明 |

## 3. Exchange 三个固定端点：容量、所有权和背压

![固定路由与停止配额：同一命令区内隔离配额，独立回执与 Mesh](diagrams/routes.svg)

源码：[公开接口](../components/application/exchange/include/app_exchange.h)、[固定槽位和所有权](../components/application/exchange/app_exchange.c)、[回执记录](../components/application/exchange/app_receipts.c)。普通消费唯一入口为 `app_exchange_take_priority()`：急停优先、其余 FIFO，原仅供旧测试的非优先消费入口已删除；等待配置持久化或普通配额用尽时仍按 Control 调度使用独立停止接口。

| 端点 | 生产者 → 消费者 | 容量 | 满、关闭、覆盖的语义 |
|---|---|---|---|
| CONTROL | Direct / Mesh / Hand / USB(D2) → Control | 12 命令槽：普通 8、桌轴普通停止 1、桌轴急停 1、小桌板普通停止 1、小桌板急停 1 | 普通和停止共享有序区但配额独立；相同类停止正在占槽也可能拒绝；不假设无限急停吞吐 |
| DIRECT | Control、监督、状态提示 → Direct | 12 个回执事务（8 普通+4 停止类）、8 故障 FIFO、1 合并提示 | 回执槽独立于故障/合并状态；失败发送保留记录，完整匹配 SDK 成功才结算；断链与关闭清理相应记录 |
| MESH | Control/local gear → Mesh | 4 档位广播意图 | 满/关闭失败；广播意图不是远端动作完成；从 Mesh 入站仍进入 CONTROL |
| 非端点：Hand lock | Hand → Control | 1 最新值邮箱 | 只保留最新本地童锁样本；不是第四条 FIFO，不限制远端命令 |
| 非端点：Observation | Control → Hand / Direct / USB | 1 完整观察快照 | 新发布替代旧值；关闭 Control 立即无效；不是事件历史 |

### 3.1 停止与普通命令仲裁

- 名义 Control 周期 10 ms（绝对释放、跳过逾期拍），每周期普通输入处理配额 4；急停有独立优先领取，普通配额耗尽后仍能领取急停。等待偏好写回时可优先领取停止。
- 预留停止配额防止被普通命令耗尽，不是硬件急停回路，也不保证无线输入或机电停车的最坏时延。桌轴 UP/DOWN(false) 释放使用桌轴普通停止槽。
- 只有实际紧急分发成功（不是历史回执重放）才取消被越过的同轴或相关双轴启动意图；其他独立轴、查询或配置不能一并清除。成功返回仍需设备新鲜反馈确认动作终态。
- Control 关闭入口以后新消息拒绝，已排队项清理并统计。行政 stop/join 是资源回收，不是业务 STOP，不用强杀线程替代停车。

### 3.2 准入及统计

准入原因按接口实现采集：INVALID_ARGUMENT、NOT_READY、CONTROL_CLOSED、DIRECT_CLOSED、RECEIPT_UNAVAILABLE、ORDINARY_QUOTA、STOP_QUOTA、QUEUE_FULL，以及接入 ID 耗尽 TOKEN_EXHAUSTED。TOKEN_EXHAUSTED 在接入处记录，不占控制槽。实际判断顺序见头文件，不根据枚举编号推导优先级。

`offered/delivered/full/closed/discarded/peak/coalesced/max_wait_ms` 按路由观察。max_wait_ms 只覆盖已领取项在队列中的等待，不是端到端控制、UART 或无线时延；DIRECT 水位包括可读通知和完成回执阶段，不宜拿它当已预留事务总量。

## 4. 反馈与观察：读状态不等于传事件

![设备反馈与观察：从独立采样到 Control 单一发布，再到各接入读者](diagrams/observation.svg)

| 来源 | 权威所有者、交付方式 | 消费及约束 |
|---|---|---|
| M0603 | P7 的 link、协议、最新反馈/目标 mailbox；保留真实回零、局部保护与传输状态 | Device adapter 规范化事实供 Control 读取；目标允许覆盖的字段才采用 latest；不能用该机制替代可靠回执 |
| JCB35N | 具体 Driver 处理 UART1 帧和反馈，经 Device adapter 输出设备状态 | 由 Control 推进 Desk 服务，原始码留在器件边界；有效、在线和新鲜度分别判断 |
| TOF | P4 独立 I²C 采样；快照/时间，失败和无新帧分开 | Follow/非随动保护分别拥有滤波历史，不能共享可写滤波状态 |
| 压力膜 | Control 上下文内经 Pressure Device 取得采样，Guard 拥有保护决策 | 基线、保护阶段、故障首因和真实样本有效；不能以 UI 读取替代保护 |
| 业务投影 | Control 唯一发布 `app_observation_t`（含设备状态/配置/保护值） | Direct、Hand、USB 读同一次投影；不同外设时间未必一致，不直接读可写 Core |
| 专用诊断 | 各 owner 发布只读带有效性的 DTO；Exchange 保存命令阶段 | 诊断只读复制，不引入新的硬件读写路径；诊断时间也不等于采样时间 |

参考 [app_observation.h](../components/common/contracts/include/app_observation.h)、[Device 诊断契约](../components/common/contracts/include/device_diagnostic_contract.h)、[M0603 mailbox](../components/drivers/m0603/m0603_link_mailbox.c)、[TOF 滤波](../components/application/domain_services/tof_filter.c)、[Pressure Guard](../components/application/domain_services/pressure_guard.c)。

## 5. 两个共享池和 SDK：不把慢操作挪回控制域

![快慢共享池和单槽后台事务交换](diagrams/background.svg)

P5 app_fast 固定成员为 Hand → Direct，Hand 到期优先；Hand 10 ms，Direct 最小再次运行间隔 1 ms、基准轮询 5 ms，可被 RX 唤醒。每成员每轮有限一步，5 ms 单步软预算统计而不强制抢占。P3 app_bg 固定顺序 OTA → Mesh → Prefs → tray_store，名义轮询 10 ms，10 ms 单步软预算；慢成员可能阻塞同组，不代表 Flash cache 或 SDK 资源不会影响 P6/P7。NimBLE Host 是 SDK 独立线程，不占这六个应用工作者的统计。

| 跨上下文契约 | 状态/容量与 owner | 异常、完成 |
|---|---|---|
| Direct → Host TX | 固定单帧槽 ≤509 B，IDLE → QUEUED → ACTIVE → DONE；按值提交、连接代次 | 零等待投递，未领取失败可撤销；Host 负责实际 GATT/mbuf/MTU；Direct 收结果推进分片，匹配最后一片才结算 |
| Direct → OTA | RX 重组缓冲租借（8 KiB 级，不再复制整个块），固定单槽作业同上；P3 调用 SDK | 先申请维护许可；QUEUED 可撤销，ACTIVE 不强杀；连接换代不向新客户端错发旧结果；成功设启动分区不被掉线撤销 |
| Control → Prefs | 7 类产品偏好共用一个不可覆盖事务，复制值；P3 写 NVS | DONE 被 Control 消费前不复用。档位表/压力灵敏度与普通标量的前后置应用语义不同；入队、API 应用、重启基线、保存结果分离 |
| M0603 → tray_store | 电机配置独立不可变写入槽；P3 写原版本格式，P7 领完成 | P7 保持推进，不同步阻塞等待 Flash；运行时写屏蔽新普通运动、停止仍优先 |
| Mesh SDK ↔ Access/bg | 原生回调与固定 hooks，按值发布连接/配网事实；慢组推进 Mesh tick 和 4 槽出站意图 | TID 仅在 Control 真正入队后登记；队列满可重试、冲突载荷不回复；去环由显式意图与代次，SDK 调用/空口/远端执行分别证明 |

源码：[共享池成员表](../components/application/tasks/src/service_pool/app_work_pool.c)、[Direct](../components/application/access/ble/ble_direct_protocol.c)、[Host](../components/services/network/net_ble_host.c)、[OTA jobs](../components/application/access/ble/ble_ota_jobs.c)、[Mesh](../components/application/access/ble/ble_mesh.c)、[Prefs](../components/application/preferences/app_persist_jobs.c)、[电机配置 job](../components/drivers/m0603/m0603_config_jobs.c)。

### 5.1 OTA 与会话不是普通运动通信

Control 根据真实新鲜设备反馈与保护状态决定维护准入，先关闭普通运动入口再授权：REQUESTED → GRANTED/DENIED → REVOKED → IDLE（由授权、撤销、释放实际状态决定，不是必经的线性序列）。紧停和压力保护保留；撤销后等待在途 SDK owner 释放，不能把撤销当作 Flash 已停止。OTA 网络接收、写入、设置启动槽、重启后镜像确认各是不同阶段。冷启动确认必须先获 [Supervisor 启动许可](../components/application/exchange/app_supervisor.c)；Direct 状态发送只重试已获批请求，不能证明核心启动或绕过许可。未获许可不 mark-valid，也不写 confirmed；已获许可仍须由 SDK 验证 pending 状态。确认只更新旧 confirmed 键，不覆盖已持久化升级身份；元数据错误与 SDK 结果独立。

BLE 解绑由 [net_ble_unpair.c](../components/services/network/net_ble_unpair.c) 管理阶段、generation、期限及取消；[会话 owner](../components/services/network/net_ble_session.c) 管连接订阅等事实。断链与解绑代次更新在锁内，SDK/hooks/唤醒在锁外。不要把连接号复用当旧会话仍有效。

## 6. 对外协议和内部契约的边界

| 外部链路 | 线上协议真源 | 内部映射与所有权 |
|---|---|---|
| BLE Direct | [DeskMessage schema](../proto/desk_ble_v1.proto)、[构帧/身份/编解码](../components/middleware/desk_ble_protocol/) | [Access BLE](../components/application/access/ble/) 负责交付语义、旧协议映射；[Network](../components/services/network/) 独占 SDK 资源。schema 声明不等于每字段有产品功能 |
| BLE Mesh | [七字节档位载荷](../components/application/access/ble/mesh_payload.md) | Mesh 接入验证/TID/来源及去环；原生模型和 SDK 归 Network |
| USB 文本/D2 | [D2 协议](protocol/od2_binary_protocol_v2.zh.md) | [USB diagnostics](../components/application/access/diagnostics/) 同一个 RX owner；D2 默认关闭，不开新线程；ACK 是准入，不是最终物理结果 |
| JCB35N UART1 | [桌轴私有协议](../components/drivers/jcb35n/protocol.md) | Driver 独立帧/错误；Device 规范化能力/状态，BSP 持有接线和资源 |
| M0603 UART2 | [小桌板私有协议](../components/drivers/m0603/protocol.md) | P7 link 处理帧、真实回零、局部保护、传输；业务状态不下沉到 UART |
| GN1650 / GP2AP04VT / 压力 ADC | 对应 [Driver](../components/drivers/)、[BSP](../components/bsp/) 和 [Device](../components/hardware/device/) | 板级原语与器件语义分开；不接入通用消息总线转发每个采样 |

## 7. 追踪、错误定位与不变量

[Trace 公开契约](../components/application/exchange/include/app_trace.h) 的容量是 **32 个阶段事件，并非 32 个完整事务**。sequence 是启动内 64 位条目序号，trace_id 是启动内 32 位非零命令提交号，request_id 是协议关联号（可复用）。同一阶段 detail 必须按 stage 解读；不记录外部动作字符串和命令载荷。Direct 回执匹配 request_id + trace_id + 命令类型，并受会话代次约束；历史受理与真实终态分别保留，旧事件不得释放新记录。

| 症状 | 先看 | 下一跳 |
|---|---|---|
| 命令无响应 | diag trace：ADMISSION、DEQUEUE、CONTROL_RESULT、关联编号 | 无准入先 Access/Exchange；业务拒绝查 Core/Domain |
| 已受理但不运动或不结束 | diag fault：设备反馈有效性、年龄、回零/保护首因 | 正向推进查 Core/Domain；缺设备事实查 Device/Driver/BSP |
| 手机没有显示终态 | diag trace：TERMINAL、SDK_SETTLED/DROPPED | 有终态而无 SDK 结算查 Direct/Host；已 SDK 结算仍须核实客户端 |
| 参数重启后恢复错误 | diag config：requested/applied/restart baseline、save_error | Core settings → Prefs → Storage 或 tray_store |
| 启动缺功能 | diag boot：25 项独立步骤首次/最近错误；control_console 失败不等于 control_task 失败 | [组合根](../main/app_startup.c)、Tasks 及相应资源 owner |
| 周期变慢 | diag timing：P6/P7、pool active/age、栈和堆 | 定位具体 step，再用实机工作负载测量 Flash/SDK/锁影响 |

**先保留现场。** 已有串口会话优先复用。确认设备、端口与终端不会自动复位；ESP-IDF 6.0.3 的 IDF Monitor 默认连接时复位，需使用相应的 no-reset 选项（`idf.py monitor --no-reset -p COMx`，COMx 是确认后的实际端口；见 [ESP-IDF Monitor 官方说明](https://docs.espressif.com/projects/esp-idf/en/v6.0.3/esp32s3/api-guides/tools/idf-monitor.html#automatic-reset)）。先保存当前启动版本、现有 trace ID、原始输出，不发送运动命令重放故障。环覆盖或无效样本应明确标记不可用。避免在测时窗口内重复打印 console。这里是现场操作指引，不表示已连接设备或验证仓库 wrapper 的复位行为。

完整症状、文件及 Host 用例见 [FLOW_INDEX](FLOW_INDEX.md)；实机测量边界见 [VERIFICATION](VERIFICATION.md)。

## 8. 新增通信通路的评审规则

- 先定义值类型、唯一写者与消费者、执行上下文，再决定 FIFO/latest/同步端口/分阶段 job。不要把新业务藏在通用 IPC 里，也不要新增动态 Broker 作为默认入口。
- 记录容量、复制/借用寿命、锁及唤醒、满/关闭/撤销、超时、重复/晚到以及结果语义；必须说明什么是准入、执行、保存、SDK 交付和物理确认。
- 新接入复用现有命令与观察值，不引用 Core 私有实现；新业务复用 Device 能力，不引用 Driver；同能力新设备从 Device/Driver/BSP 和组合根接入。新的双向回执、命令或硬件能力需要合理契约扩展。
- 真实执行成员由 Tasks 的固定表管理。不得直接增加接入层线程或把慢 SDK 调用安排进快池。动画中的流动只演示值/事件传播，不是周期仿真、物理动作演示或实时性能测量。
