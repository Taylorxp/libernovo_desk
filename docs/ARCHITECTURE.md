# OD2 分层架构与模块所有权

**原则：沿用 A 的产品，吸收 B 的单写者、事件驱动分层控制。** “单写者”是每类权威状态只有一个有权决定它的执行上下文，而不是全部代码放一个线程；“事件驱动”不等于让所有消息广播；“分层”限制依赖和所有权，不要求每个函数调用必经所有层。M0603 的实际反馈和串口状态属于设备驱动，不能为了统一而挪给 BLE 或 Control。

[文档导航与出处](DOCUMENTATION.md) · [功能流与现场排障索引](FLOW_INDEX.md) · [逐项功能](FUNCTIONS.md) · [资源清单](RESOURCES.md) · [验收矩阵](VERIFICATION.md)

## 当前实现速览

**阅读地图：** 本文负责层级、唯一状态所有者、依赖及任务生命周期；[通信契约](COMMUNICATION.md) 负责逐通路的生产/消费、容量、并发、失败与回执；[离线 HTML 架构](architecture.html) / [通信 HTML](communication.html) 提供带动图的阅读版，Markdown 是内容真源。模块命名按 [职责命名规则](development/module_naming.md)：应用、业务、设备、驱动、基础机制各自采用语义命名空间，不使用产品前缀作为 C 标识符。按 [静态状态所有权专项](development/static_state_ownership.md) 将文件作用域可变对象归入职责明确的上下文，原锁、原子和复位边界保留，自有 C 文件每个不超过五个可变 static 对象。[反过度设计专项](development/lean_audit.md) 不改层级和任务表，移除无人使用的旁路与重复实现，并保留真实必要的抽象。

![OD2 运行关系：接入、Exchange、Control 与硬件边界](diagrams/architecture.svg)

从用户输入到动作由 Access → Exchange → Control → Domain → Device → Driver → BSP 推进；这是**主要运行流向，不是逐层强制调用或 CMake 依赖图**。Tasks 负责实际运行上下文，Common Contracts 只定义跨层值类型，Middleware 提供基础机制，Network 独占 SDK，Main 负责组合与启停。设备反馈经适配层成为带有效性/年龄的事实，Control 唯一发布业务观察值，Access 只读。Core 不承担线程创建、UART 或 GATT。

![任务表与两个共享池：六个应用工作者、SDK Host 独立](diagrams/tasks.svg)

| 当前任务 | 优先级 | 名义等待基准 | 静态栈 | 固定职责 |
|---|---:|---:|---:|---|
| m0603_link | 7 | 10 ms | 4096 B | 电机通信、真实回零、设备状态 |
| app_control | 6 | 10 ms | 6144 B | 业务单写者、绝对周期、普通输入配额 4 |
| app_fast | 5 | 5 ms | 8192 B | Hand / Direct 快执行组 |
| usb_console | 5 | 100 ms | 4096 B | CLI/D2；D2 期限优先 |
| tof_service | 4 | 20 ms | 4096 B | TOF 独立采样 |
| app_bg | 3 | 10 ms | 8192 B | OTA / Mesh / Prefs / tray_store |

共 34,816 B 应用静态栈；不包含 app_main、SDK Host、FreeRTOS 系统任务等。表的周期是调度基准，非执行耗时或最坏时延。两组共享池各一个常驻工作者，成员不额外创建任务。同组一步可能推迟下一成员；不借此声称 Flash/SDK 不影响控制。

**模块扩展判断：** 兼容已有能力的设备替换在 Device/Driver 及组装处；复用已有命令的接入扩展在 Access/Exchange 而非 Core；基于已有能力的新业务在 Core/Domain 而非 Driver。新物理轴或新能力、新可靠回执仍须扩展明确契约；现行架构不是支持任意扩展的万能框架。源码边界和 Host 实验通过不替代实时及机电台架验收。


## 1. 两个基线与实现边界

A `fb06f62`：桌控、手控器、TOF、USB、BLE 协议和 M0603 各有实际执行上下文。通用 broker 用有限消息池、运行时订阅和事件键派发；订阅者在各自线程处理。电机 link 自己轮询、应用命令受理与终态分开，是需要保留的优势。普通命令、停止与通知争用通用资源，某些配置写 Flash 在控制周期内，BLE 协议任务也推进 Mesh/OTA，是要通过重构明确的耦合。

B `f84945a8`：Control 仲裁、固定类型路由和只读状态投影，快/慢执行组分别承载无需等待的步骤和可能阻塞的后端。**继承的是规则，而不是 B 的任务总数、队列深度、设备实施、偏好/NVS 或 OTA 分区。**

目标以 A 源树为父基线。采用 B 架构时，有两类变化必须区分：①模块归属或跨线程传递变化，②物理保护阈值、运动策略或外部协议变化。此重构不以后一类“顺手改进”换取前一类整洁度。硬件/产品语义冲突按 A 保留，另列可复现问题。

### 实现状态（按证据查证，不借用 B 的验收）

| 项目 | 新仓证据与状态 |
|---|---|
| 独立产品基线 | 保留 A 的 ESP32-S3 工程、板级配置、`partitions.csv`、默认配置、`proto/desk_ble_v1.proto`、已有手册；不是 B 的镜像或 B NVS 克隆 |
| 组件物理边界 | [根构建入口](../CMakeLists.txt)按层发现组件；设备私有协议和键盘电机适配器已按下节的实际路径归属。不再将“一组目录”当作一条线程 |
| 编码与构建 | B 风格纳入目标工程，参见 [编码风格](development/coding_style.md)。本仓构建结果、资源及验证范围单独登记，不使用源仓的通过结论 |
| 固定入口、事件和执行组 | 见下文“交付态路由与执行组”。判断依据是生产调用点、消费路径和停止顺序，而不是声明了某 API、建了目录、或 B 有同名 worker |
| 平台适配 | 复用 B 的 Platform、OSAL、IPC、日志和 storage 接口形态；移植 SDK 绑定至后端。在网络服务隔离 SDK 对象，产品身份、策略和会话继续由 OD2 所有者决定。不是已支持其他 SoC 或 RTOS 的证明 |
| 上板验收 | 本次未烧录、不产生实机结论；硬件相应项见[待测矩阵](VERIFICATION.md) |

## 2. 从目录找到唯一责任方

目录先回答“这段代码归谁”，不回答“创建几条线程”。[入口](../main/app_main.c)只负责启动与进入监督，[组合根](../main/app_startup.c)负责选择真实设备、安装接口、按次序启动；[根 CMake](../CMakeLists.txt)发现组件，各组件的 CMake 与头文件决定真正的编译边界。八个顶层分组不是八个任务，也不要求调用逐层转发。

| 分组 | 负责什么 | 不负责什么 |
|---|---|---|
| [application](../components/application/) | 产品输入、受理、状态、领域动作、持久化语义与执行编排。下表按问题定位 | 不在接入层重写控制状态，不在执行器发明产品策略 |
| [common/contracts](../components/common/contracts/) | 多个组件共享的具体命令、产品参数、只读模型、设备端口、观察值、持久化与诊断契约；旧聚合头只保留兼容，不用于生产 | 不持有队列、线程或硬件；固定路由在 application/exchange |
| [bsp](../components/bsp/) | 板级 GPIO/UART/I²C/ADC/USB 资源及 IDF 适配 | 不拥有动作事务，不把其他板的接线当作本板配置 |
| [drivers](../components/drivers/) | 具体器件状态和通信所有权；[JCB35N](../components/drivers/jcb35n/) 和 [M0603](../components/drivers/m0603/) 各自维护[桌轴帧](../components/drivers/jcb35n/protocol.md)和[小桌板帧](../components/drivers/m0603/protocol.md)；桌轴只将[反馈值类型](../components/drivers/jcb35n/include/drv_jcb35n_status.h)公开，JCB35N 原始故障码由设备适配转换为三位提示，不再由手控解释。GN1650、GP2AP04VT 同样对自己的通信负责 | 不把电机私有协议升级为产品通用中间件；不同驱动不释放对方资源 |
| [hardware/device](../components/hardware/device/) | 把 Desk、Tray、Keypad、Pressure Film 适配为领域端口，组织 TOF 设备采样 | 不解析业务 BLE/USB 命令，不替 Control 选择运动目标；原 M0603 专用维护命令是 Device 的诊断插件，由组合根注入通用终端注册接口，独立于普通业务控制通道 |
| [middleware](../components/middleware/) | 可复用的 Platform、OSAL、IPC、日志、存储机制与 DeskMessage 编解码；[BLE 线上编解码](../components/middleware/desk_ble_protocol/)独立于产品请求映射 | 不决定接不接受某个档位，不持有电机私有协议，不以入队冒充已持久化 |
| [services/network](../components/services/network/) | 唯一 NimBLE Host 边界及 Mesh、OOB、OTA 的原生端口：GATT/GAP、广播、连接代、SDK 资源、模型/分区句柄及固定 hooks | 不把回调借来的内存交给异步工作者；SDK 接收一帧不代表电机已执行 |
| [third_party](../components/third_party/) | 冻结的外部库及其出处；随具体器件交付的原厂 API 可就近保留在驱动下 | 不承载产品修补，不格式化或删除供应商声明 |

**application 内的六个职责：**

| 子模块 | 何时查这里 |
|---|---|
| [access](../components/application/access/) | 手控输入、[BLE Direct / Mesh / OTA 接入](../components/application/access/ble/)和 [USB 文本 / D2 诊断](../components/application/access/diagnostics/)把外部操作翻译成带来源的请求；不拥有运动状态 |
| [core](../components/application/core/) | Control 是业务准入和仲裁的单写者，协调桌面、小桌板、档位、随动及保护；设备反馈才是到位依据 |
| [domain_services](../components/application/domain_services/) | 桌面、小桌板、随动、压力保护的业务状态机和策略；不关心 GATT 句柄、分区偏移或 UART 帧 |
| [exchange](../components/application/exchange/) | 固定路由、命令邮箱、结果/通知以及满载策略；不判断动作能否执行，没有 broker 工作线程 |
| [preferences](../components/application/preferences/) | 产品偏好的键、迁移、写入事务和结果解析；存储机制在 middleware/storage |
| [tasks](../components/application/tasks/) | 快/慢共享执行组和运行监督；成员仍由其领域所有者提供，执行组不成为设备或业务状态所有者 |

新增模块时先确认状态/资源的唯一写者，再选目录及公开契约：新型号放在 drivers，经 hardware 适配；新增 BLE 产品请求从 access 经 exchange 进入 Control，而不是让 Host 反向依赖 Core。例外依赖应能在组件 CMake 与真实 include 中定位并说明原因。

### 2.0 设备依赖反转

组合根向桌面、手控及压力保护注入静态设备端口（`device_ports.h`）；设备 adapter 独立映射具体器件操作和反馈。Desk 输出返回原驱动受理结果而不是运动完成；压力双路无效/饱和值和原采样节拍不变。Domain Services 不再直接依赖 BSP 或具体驱动。M0603 原有独立通信 owner 与 TOF 独立采样均保留。此阶段保留同步受理时序，后续由 Tasks/Exchange 收口业务输出和状态投影。

### 2.0.1 业务执行分离

档位联动由 Core 内部 `gear` 单独拥有档位表、相位、重叠估计和取消/故障逻辑，Core 通过类型化回调统一关联动作终态。Core 门面只接收命令、单调时刻、持久化完成值和注入的类型化 IO 操作，不引用 OSAL、具体 Device、Exchange 或 Preferences 的组件。Control Task 实际负责队列、等待、停止超车、设备服务推进、NVS 恢复和慢池成员装配；Preferences 只管理单槽事务和同步写入步骤，不再依赖 Tasks。领域层在原控制上下文同步调用注入的设备端口以保持真实受理结果，不能把这些调用描述成纯异步设备输出。

### 2.1 平台边界（机制可替换，产品契约不重定义）

| 基础模块 | 负责与契约 |
|---|---|
| [Platform](../components/middleware/platform/include/platform.h) | 固件版本与 ELF 摘要、启动随机数、蓝牙基址和系统重启。ESP-IDF/Host 后端分开；命名格式、UUID、OOB 输入、何时重启由产品策略决定 |
| [OSAL](../components/middleware/osal/include/osal_api.h) | 静态任务/队列/同步、单调时钟、节拍换算、诊断堆及栈；生产后端为 IDF FreeRTOS。资源仍由调用者分配和管理，不引入任意后台调度或动态创建任务 |
| [IPC](../components/middleware/ipc/include/) | 使用 OSAL 临界区保护短操作、提供最新值邮箱；Exchange 固定路由和 STOP/急停例外保持 OD2 语义。邮箱可覆盖旧样本，不适用于必须逐项受理的运动命令 |
| [公共结果](../components/common/contracts/include/app_status.h)与[日志](../components/middleware/logging/include/app_log.h) | `app_status_t` 以原始数值表达失败，常用结果值与既有 ABI 对齐；平台专有存储/SDK 错误不压扁为通用失败。日志后端可选，诊断文本不能用于动作判定 |
| [Storage](../components/middleware/storage/include/storage_backend.h) | 同步会话与指定键操作，显式提交/关闭；保留 U8/U16、blob、字符串的原生类型、旧 blob 实际长度与错误值。偏好、压感、电机配置各自持有迁移和键定义，不是统一数据库或事务协调器 |
| [Mesh 原生端口](../components/services/network/include/mesh_port.h)、[OOB 端口](../components/services/network/include/mesh_oob_port.h) | 服务层实现模型、SDK 事件、配网动作、同步回复、广播和 OOB 计算。Access 决定地址命名、密钥输入选择、载荷、去重、来源去环、重发和业务受理；入站 context/data 借用只在回调内有效 |
| [OTA 原生端口](../components/services/network/include/ble_ota_port.h) | 服务层持有原生分区选择/容量、擦写句柄与 SHA-256 上下文及镜像确认接口。Access 仍负责块协议、会话、输入租约、校验判定、启动分区切换策略与结果时序 |

异步执行与平台抽象是两件事：如 storage 会话、Flash/分区 API 仍为同步机制，须从原定慢组执行，不得因换了接口就挪进 Control 或快组。低层 BSP、驱动、NimBLE、Mesh/OTA 和 NVS 后端可以直接调用其 SDK；通用/业务 API 不以厂商句柄充当公共契约。Host 替身可验证调用边界与确定性状态变化，不能证明 ESP32 的并发、时延或物理安全，也不等于整机可在任意主机运行。

### 2.2 当前编译依赖清单（与运行图不同）

以 6923765 的真实组件 CMake 的 REQUIRES/PRIV_REQUIRES 为准，只列仓内直接依赖（含 main、cJSON，不列外部 SDK 组件）。方向为本行组件 → 被依赖组件。22 个组件、72 条直接边，无循环。运行图中的返回值、回调与注入端口不一定构成反向编译依赖。下表是基线快照，调整组件后按真实 CMake 重新核对，不能只改图。

| 组件（链接实际 CMake） | 仓内直接依赖 |
|---|---|
| [access](../components/application/access/CMakeLists.txt) | cjson, contracts, desk_ble_protocol, exchange, logging, network, osal, platform, storage |
| [core](../components/application/core/CMakeLists.txt) | contracts, domain_services, logging |
| [domain_services](../components/application/domain_services/CMakeLists.txt) | contracts, logging, osal |
| [exchange](../components/application/exchange/CMakeLists.txt) | contracts, ipc, logging, osal |
| [preferences](../components/application/preferences/CMakeLists.txt) | contracts, osal, storage |
| [tasks](../components/application/tasks/CMakeLists.txt) | access, contracts, core, device, domain_services, exchange, logging, osal, preferences |
| [bsp](../components/bsp/CMakeLists.txt) | contracts, logging |
| [contracts](../components/common/contracts/CMakeLists.txt) | 无 |
| [gn1650](../components/drivers/gn1650/CMakeLists.txt) | bsp, contracts, logging |
| [gp2ap04vt](../components/drivers/gp2ap04vt/CMakeLists.txt) | bsp, logging, osal |
| [jcb35n](../components/drivers/jcb35n/CMakeLists.txt) | bsp |
| [m0603](../components/drivers/m0603/CMakeLists.txt) | bsp, contracts, logging, osal, storage |
| [device](../components/hardware/device/CMakeLists.txt) | bsp, contracts, gn1650, gp2ap04vt, jcb35n, logging, m0603, osal |
| [desk_ble_protocol](../components/middleware/desk_ble_protocol/CMakeLists.txt) | cjson |
| [ipc](../components/middleware/ipc/CMakeLists.txt) | osal |
| [logging](../components/middleware/logging/CMakeLists.txt) | contracts |
| [osal](../components/middleware/osal/CMakeLists.txt) | 无 |
| [platform](../components/middleware/platform/CMakeLists.txt) | 无 |
| [storage](../components/middleware/storage/CMakeLists.txt) | contracts |
| [network](../components/services/network/CMakeLists.txt) | contracts, desk_ble_protocol, logging, platform, storage |
| [cjson](../components/third_party/cjson/CMakeLists.txt) | 无 |
| [main](../main/CMakeLists.txt) | access, bsp, contracts, device, domain_services, exchange, logging, osal, storage, tasks |

**典型禁止关系：** Access 不依赖 Core、Domain、Device、Driver、BSP、Tasks；Core 只依赖 contracts/domain_services/logging，不依赖 Exchange、Device、OSAL 或 SDK；Domain 不依赖具体设备、驱动或接入；Driver 私有头不可跨组件引用，SDK 原生板级资源接口留在 BSP；通用中间件不得逆向依赖产品层。Tasks 通过依赖装配各领域 owner，Main 是组合根，不把二者的依赖数量视为业务耦合。静态检查以 [architecture_check.py](../tools/py/architecture_check.py) 为准，不能证明间接回调或全部运行时竞争正确。

## 3. 三条真实业务链路

### 遥控或实体输入 → 一次运动

1. BLE GATT/USB/手控器输入解析为 `app_command_t`，携带来源、命令、参数及适用请求标识。Mesh 将合法七字节 SET 映射成同一控制意图，来源保留为 Mesh，避免接收后再无条件广播。
2. 路由层交付给 Control。**投递成功不代表已受理**；拒绝、满、未就绪、重复或冲突要保留能观察到的区别。Control 结合最新反馈、原点、运动/保护模式与业务门禁决定是否执行。
3. 域层/设备适配把目标交给具体 owner；M0603 通过独立高优先级 link 推进 UART、模式确认、原点与保护。目标更新是意图，UART 回包才是设备侧反馈，位置终态需再满足 A 对应动作判据。
4. Control 的 `app_command_result_t` 是受理结果；`operation_outcome_t` 是另一个契约，以适用的原请求/动作 ID 关联完成、被 STOP 取消、被替换或失败。BLE 使用自己的会话发送响应/事件，不得因客户端断线自动倒推真实动作失败。

### 采样 → 安全/联动 → 输出

TOF 服务和板级输入提供采样值与时间；Control 在业务节拍内读取设备/传感器快照，推进桌面、小桌板、压力保护、档位及随动。显示和 BLE 读**已发布的观察值**，不对可见状态进行反写。A 的跟随模式、非随动外伸 TOF 判定、压力保护的适用时机不能擅自套用 B。A 的普通上限 225 mm 与结构端 230 mm 分开：结构端不是可直接请求的普通目标。读数缺失、超时、饱和与合法零值都不能等同。

### 参数与 OTA → 慢操作 → 结果

配置先按 A 合法范围及当前运行状态判定，**期望值、设备已应用、NVS 已保存**必须能区分。避免在须限时的工作者等待写 Flash；七类运行时偏好已通过慢组的单事务槽写入，不可覆盖在途写入；Control 领取成功或失败结果后再按原命令语义处理。M0603 运行时配置另有一个不可变写入工作槽，交由慢组 tray_store 成员；启动读取和 SDK 内部存储仍不等于异步业务。OTA 分段使用独立所属的缓冲/分区操作，不能在接收回调借用栈上内存。网络提交、分区写入成功、下一次启动和镜像确认是四步，不可共享一个“成功”状态。A 的 OTA/NVS 坐标见[分区表](../partitions.csv)，**不支持把 B 的镜像/分区当作 A 的 OTA 包**。

## 4. 交付态路由与执行组

### 4.1 已落地：固定端点、按值交付

见 [公开契约](../components/application/exchange/include/app_exchange.h) 与 [实际槽位/实现](../components/application/exchange/app_exchange.c)。原 A 的通用 broker 任务、动态订阅/扇出已退出这些生产链路；没有为 Exchange 再建一个消息分发线程。固定数组保存值与入队 tick，使用 IPC/OSAL 临界区进行有界复制；OSAL 静态二值信号量只用于唤醒 Control，不作为消息计数。

| 端点 | 生产者 → 唯一消费者 | 实际策略 |
|---|---|---|
| `APP_ENDPOINT_CONTROL` | BLE Direct、Mesh、手控器、USB/D2 → Control | 有序命令区共 12 槽：普通命令 8，桌轴/小桌板各有 1 个普通停止及 1 个急停配额。桌轴 UP/DOWN(false) 的释放复用桌轴普通停止配额。普通取件按已准入顺序，急停在同一取件锁中优先；预留只保证普通命令无法占光停止/急停名额，同一配额已占时并非无限接收。正常周期急停只有真实 dispatch 成功（非历史回执重放）才作废被越过的同轴或双轴联动启动意图；另一轴独立意图不撤销。偏好写入等待中保留原 STOP 超车及旧运动作废策略。停机被门禁拒绝时不会误撤销旧请求，查询/普通配置也不一概作废。回零时阻止新普通运动但允许停止/紧停，已取消的回零不自动重新开始 |
| `APP_ENDPOINT_DIRECT` | Control 的受理/终态/状态、监督故障 → BLE 接入 owner | 12 个预留回执事务（普通 8、停止类 4），每事务独立受理/终态阶段；另有 8 个故障 FIFO 和 1 个合并状态提示。入场预留、失败留槽、完整 SDK TX 才结算；旧连接释放，实际历史终态可在有界历史内关联重放。急停不因回执耗尽被阻止，不能将无回执准入报告成可靠成功 |
| `APP_ENDPOINT_MESH` | 本地可广播档位 → Mesh 消费路径 | 4 个档位通知槽；值只表达发起的档位，不是远端执行确认。按 A 的去环和 TID 重发策略发包；从 Mesh 进入 Control 的意图仍走 Control 端点 |

**统一观察值。** Control 是 Exchange 观察值的唯一发布者，BLE、手控、USB 文本/D2 读取同一次发布，不直接读 Core、Domain 或 Device。这是发布的一致性，不代表 UART、TOF 与压力采样物理同时；各设备时间与有效性保留。关闭 Control 端点立即使观察值无效，后续迟到发布忽略；控制队列与观察值各有独立短临界区。OTA BEGIN 先由 Control 依据新鲜反馈和保护状态申请并获得独占维护许可，先关普通运动入口再授权；许可撤销后等待 SDK owner 实际释放，非可中断物理保证。后续须实测发布开销和 D2 历史采样相位。

此外，**手控童锁是 latest 样本，不是第四个 FIFO**：手控器经 IPC 最新值邮箱写入其本地锁值，Control 通过 `app_exchange_take_hand_lock()` 消费后自己更新业务快照；中间变化可覆盖，不占普通运动命令队列。童锁仍只限制本地手势，不为远程命令增加门禁。

三路均可分别关闭：已排队未取件的数据清空，统计 `discarded`；关闭期间新投递统计 `closed`。容量/配额不足计 `full`，状态提示覆盖合并计 coalesced；尝试/取件数分别是 `offered/delivered`，`peak` 为该端点项数最高值，`max_wait_ms` 是已取件从入队 tick 到出队 tick 的最大等待，不包括无线/驱动/机械执行时间。投递失败不应被宣称为动作已受理，统计也不是可靠告警送达协议。设备高频反馈、USB 字节、GATT 分片和芯片 SDK 回调**不是**这三条应用路由；不能用路由数代替所有通路或内存用量。

### 4.2 已落地：两个固定共享执行池，四个独立工作者

本版默认 **6 个应用工作者**，[Tasks 静态任务表](../components/application/tasks/src/core/app_task_table.c) 是任务配置的单一来源：六个显式描述行关联对齐静态栈、TCB、入口、实际周期与健康监督配置。组合根在非任务依赖准备后调用 [app_task_manager](../components/application/tasks/src/core/app_task_manager.c) 推进指定阶段，管理器验证表并遍历本阶段，各行的产品所有者只执行设备准备，实际创建由 Tasks 管理器统一执行；失败由本行回退，前序阶段失败不挡住原有降级启动策略。统计不计入 app_main、FreeRTOS Idle 和由 ESP-IDF/NimBLE 创建的系统任务。无额外 broker、Direct、Hand 或 D2 专属线程。共享池并非通用任务队列，也不是多个不确定 worker 并发执行同一业务；每组一个常驻工作者，固定成员各自保持状态所有权。

|工作者|优先级|执行职责|隔离理由|
|---|---:|---|---|
|`m0603_link`|7|M0603 UART、模式、反馈及局部保护|保留原高优先级独立通信所有者|
|`app_control`|6|两轴业务仲裁、保护、随动、动作终态|不等待低优先级 Flash 作业或 BLE 发送完成|
|`app_fast`|5|Hand / Direct 两个固定成员|到期手控优先；Direct 不做阻塞式分片重试或同步 Host 调用|
|`usb_console`|5|USB 文本、D2 分包/ACK/周期状态|长 CLI 或 USB 背压隔离，不进入快/慢池|
|`tof_service`|4|独立传感器 I²C 和采样|可能超时或等待外设，不能挤占快组|
|`app_bg`|3|OTA / Mesh / Prefs / tray_store 四个固定成员|可能等待 Flash/SDK，不挤占业务仲裁和手控扫描|

[osal_worker](../components/middleware/osal/include/osal_worker.h) 管理静态 worker 的创建、唤醒、状态、栈查询与等待退出；状态查询/通知对正在关闭的句柄使用借用保护。回收必须等该行的业务入口主动返回、借出句柄归零，并由后端确认线程已挂起且不再是任何核的当前线程，之后才删除并释放设备，不强删运行中的线程。这个生命周期等待没有硬期限，不能替代 Control 的运动 STOP 契约。USB 的 `status` 按单表查询六行运行状态、优先级、静态栈与历史剩余栈，未启动行也可见。

**启动编排。** [app_startup_start](../main/app_startup.c) 的固定流程为BSP（先断桥安全态尝试，再 UART/限位/ADC）→ 基础设施（存储/Exchange/传输）→ Desk 准备 → 任务准备（静态表校验/Access 端口绑定，不创建任务）→ POOLS/MOTOR → 控制（CLI/Follow/CONTROL）→ 接入（Hand/BLE/TOF/D2/USB）→ 核心启动许可、条件性镜像确认和正常/降级汇总。保留五个任务阶段顺序和 25 项独立启动证据，无第二张回调表。底层预检失败仍记录独立证据，由设备 owner 依原保护策略重试，不能推定物理安全态；任务表非法或接入执行端口装配失败则关闭已准备的 Desk 服务并终止，不创建应用工作者或确认 OTA。其它失败继续尝试后续阶段。Control CLI 注册属于组合根的独立步骤，失败不再阻止 Control owner 准备业务；诊断不等于运动准入。USB 端口自身转换毫秒为原生 tick。OTA 确认不再无条件继承 A 的降级确认：核心任务槽和 11 项必要启动证据必须通过，非关键接入仍可降级；摘要不代表 SDK 镜像确认成功。详见 [main](../main/README.md)。

**单表生命周期。** 先完成底层及 Desk 准备的尝试，再由任务表按 POOLS → MOTOR → CONTROL → TOF → USB 创建；只有前序阶段已经尝试才能进入后序（不要求成功），重试只启动缺失行。任务 ID、启动阶段、执行组、回收序号、资源、周期、心跳以及启停回调都来自同一份产品描述行；Tasks 管理器独占实际创建与回收，描述行回调只准备资源、请求退出及确认退出后释放；设备逻辑保持在原所有者。行政分组预检通过即关闭 Control 入场及维护许可，然后按 USB → Control → TOF → M0603 顺序回收应用组，再按慢池 → 快池回收后台组；Control 退出并排空偏好续接前不得回收后台组及设备。池必须先解绑全部成员，回收时以同一调度锁关闭新成员入场，线程自然返回后才复用 TCB。任何受管任务不得调用分组回收。未满足外部接入关闭、在途作业排空及独立机电安全条件时，不得调用行政回收；当前产品没有新增远程/USB 停机或重启命令，也没有自动全机重启/重新装配流程。分组回收是可链接的框架接口，生产默认路径不主动调用（链接器可移除未引用的协调函数）；主机用真实管理器及产品所有者适配验证该接口，不表示已完成实机停机。

任务表的等待基准分别为 M0603/Control/慢池 10 ms、TOF 20 ms、快池 5 ms、USB 100 ms（D2 的 10 ms 期限仍优先）；不修改 Hand 或其它业务内部期限。六行在推进循环中记录单调时钟心跳；现有 app_main 在完成启动后交给 Tasks 的监督循环，约每秒检查一次，M0603、Control、TOF、快池初始诊断期限 3000 ms，慢池和 USB 因可能等待较久的 SDK/I/O 只观测不判超时。未创建/创建中/回收中不报警，单一启动代首次超时锁存，异常返回同样诊断；重启该行后复位。监测不新增任务、不修改业务动作或安全策略，不等同独立硬件看门狗；实际时限和安全响应仍需台架验收。

[app_work_pool](../components/application/tasks/src/service_pool/app_work_pool.c) 是固定槽调度机制，唯一只读成员表指定各成员的实际回调、执行组、顺序、最小间隔与期限唤醒策略；诊断同表读取，不以编号范围推断执行组。组合根在开放客户端前独立启动快组与慢组，失败会记录降级；两个池栈各 8,192 字节。快组名义 Hand 10 ms、Direct 5 ms，Direct 可由 RX 通知提前唤醒，避免同一毫秒反复运行。到期 Hand 优先，单轮每成员最多推进一步，Hand 按实际开始时间安排下一拍，不积压或补扫过期输入。慢组按 OTA → Mesh → Prefs → tray_store 顺序每轮各推进一步，任务通知可提前唤醒，空闲时最多等待名义 10 ms 再轮询。各成员分别记录调用数、最长步耗时（微秒）和最长相邻开始间隔（毫秒，包含成员之间的调度与执行等待），`status` 可查看 `app_fast.hand/direct`、`app_bg.ota/mesh/prefs/tray_store` 的调度统计与两池的 `stack_free_bytes`。解除绑定要在池外调用；先禁止新回调，再等待当前步结束，不在调度锁内运行成员。名义周期不是硬截止：CPU 执行、日志、锁争用及 Flash/SDK 调用可拉长同组间隔；无超时的解绑等待不构成确定的停机时限。

- **Hand 路径：**快组 Hand 是手控扫描、消抖、组合键、长按和显示的唯一周期 owner，保留 GN1650 及本地童锁语义。成员共用执行栈但不移交业务状态所有权。手控到期优先于本轮 Direct；推进有限步骤而非处理到空才交还执行权。失采及实际扫描/停止时延须实测。
- **Direct 路径：**快组 Direct 是请求映射、RX 重组、发送游标、事务回执与状态基线的 owner。除维护/强制状态续接外，每轮最多从 RX（或 OTA 完成）、通知、状态三个相位分别处理一项，若产生 TX 则在后续轮次从上次相位续接；一次 TX 步骤最多尝试一片，编码到自有固定缓冲，跨轮不借用调用方栈上的字段。内存不足重试（名义 5 ms，自整条消息开始计 100 ms 的重试窗口，不按每片重置）、全量分片间隔 100 ms 都续接为时间状态，不在快组内 sleep 等待。SDK 已返回成功且代次匹配的最后一片才推进状态基线；未取得完整 SDK 回执时不宣布传输完成。忙 TX/RX 租借及有限通知队列仍会使后续业务等待，不承诺无线急停的固定响应上界。后台作业完成后，Direct 回收对应结果并决定回复，而不是让 Flash worker 操作 GATT 发送游标。
- **Host 路径：**NimBLE SDK 线程和快组分离。Direct 使用一个固定 Host 帧槽（最多 509 B、带会话代次及返回时刻）：`IDLE → QUEUED → ACTIVE → DONE`，帧按值复制，Host 独自调用 GATT/mbuf/实际 MTU；Direct 轮询回执再推进游标。重复维护唤醒可合并，不覆盖已入槽的业务帧。构建时从指定 ESP-IDF 6.0.3 NPL 上游 C 文件生成工程内的扩展编译副本（源哈希和替换次数门禁，不修改已安装 SDK）：`net_npl_eventq_try_put()` 以零等待取得队列锁、以零等待入队，满或锁争用时撤销尚未被 Host 领取的提交，不报告已领取帧投递失败或触发重复发送。实际发送、MTU 查询、解绑 drain/维护由 Host 推进；快组使用缓存/非阻塞投递，Host 的事件只是唤醒而非业务送达承诺。SDK 已受理仍不是对端收到；最末代次校验到 SDK 实际受理之间不能声称原子，不能仅据 Host 注入结果保证空口及任务间延迟。
- **USB 诊断路径：**D2 默认关闭，文本输入/回显、D2 命令解析和 ACK、周期状态由 `usb_console` 串行推进。单字节读取前检查协议期限，读等待不超过下次上报；每轮最多一帧周期状态，写返回后算下一个 10 ms，无补发积压；查询 0x0E 仍先状态后 ACK。重复同方向开关不丢半帧，关闭重开清前代半帧。停终端等待当前操作及线程挂起才回收静态任务资源和 USB。SDK 日志仍可能来自其它线程；长 CLI、USB 写等待或日志可推迟周期状态，既无物理 100 Hz 保证也无硬停止上界。不为 D2 单独分配静态栈。
- **OTA 路径：**单槽作业在 `IDLE → QUEUED → ACTIVE → DONE` 间转移。一份完备的 RX 重组数据在给后台期间不能再次组包，待完成后才释放/重置，因此并不再复制整块 8 KiB。请求关联信息和连接代随回执传回，仅向匹配的会话发送；Host 单槽、MTU、mbuf、分片及重试的换代边界有独立主机测试，但 SDK 最末隙及空口仍待实测，不能作原子发送/远端确认的保证。换代/作废在同一临界区取消尚未被领取的 QUEUED 作业并产生可回收结果；已 ACTIVE 的 SDK 调用不可强行中断，已经切换启动分区的成功 FINISH 不因掉线被撤销。租借期间的 RX 背压、重连、解除绑定等待和活跃 Flash 的最坏时间必须实测；不得推论“后端异步=新动作永不等待/离线能撤销所有已经落盘操作”。
- **Mesh 路径：**周期性的入站/出站业务不能混称为同一条消息。SDK 入站上下文只在真实 Control 队列接纳后记录 TID；队列满可重试，冲突载荷不回复。Direct 连接状态和配网事件按值发布，慢组推进实际 Mesh 共存、配网和重发状态。复位收到后以代次阻止旧广播继续，已进入 SDK 的调用不可撤销。由慢组推进档位广播的在途重发、退网/配网后续等 `tick` 工作；原生 SDK 回调、Direct 会话与启停仍按各自所有权处理，并非整个 BLE 协议栈都在慢组。实际发包、空中收到、对端档位完成要分别证明。
- **偏好路径：**七种动作进入 [app_persist_jobs](../components/application/preferences/app_persist_jobs.c)的一份不可覆盖事务：小桌板速度、随动安全距离、随动高度差、桌轴速度上限、桌轴运行速度、四档双轴表和压力膜灵敏度。复制值后由慢组按 A 的 namespace/key/type 写入；未消费 DONE 前槽不复用。Control 根据原命令语义在保存成功后应用档位表/压力阈值，或在前置效果后结算标量写结果，不能将入队当持久成功。等待期间继续推进反馈和保护，普通命令承受背压，STOP 的例外见上表。压力**灵敏度**与 A/B 通道**空载校准**是不同业务；仍有启动读取、驱动专用配置/工厂维护、SDK 内部存储等其它 I/O，不宣称所有 NVS 都在这个成员。

### 4.3 设计与验收：每类信息选什么机制

下列针对新增通路或后续拆分；不能把它们全当作本版已有独立 FIFO/线程：

| 通信契约 | 合适的手段 | 满载/生命周期必须说明 |
|---|---|---|
| 普通命令与边沿 | 有界、按值、确定消费者的队列；Click/Release 不应随意覆盖 | 失败不能回 ACK 成功；保留来源和请求标识；每拍处理量有界 |
| 停止意图 | 不依赖普通队列余量的独立快速接纳路径；各轴与急停/普通停止不可无条件混成同一位 | 优先送达不等同于物理停车，不绕过未批准的 A 回零/保护语义；记录覆盖和拥塞行为 |
| 设备目标与反馈 | 电机 link 拥有硬件；目标 latest 允许新目标替旧，采样用含时间/有效性的只读快照 | 覆盖不等于两次均执行；不重放过时意图，不仅凭上次非空快照认定就绪 |
| 受理、动作终态、故障 | 各自有界的值类型；业务 owner 决定错误和终态，接入层交付 | 快照能校正“当前是什么”，不能复原断线间的全部事件。Notify 完成也不证明 App 已消费 |
| 持久化、OTA、Mesh 后台 | 有界作业、唯一执行 owner，快慢隔离；每轮配额清楚 | 入队≠Flash 成功；忙、重试、迟到、撤销有定义；一笔 SDK 调用并无实时耗时保证 |
| 观测/诊断 | 采样与上报分开，不为统计扩大关键区或干扰 UART/Control | 队列最高占用、丢弃、线程栈最低余量及延迟口径独立；不据静态栈总量声称最坏延迟达标 |

**执行策略（原则；实际执行组见本节交付说明及资源表）。** 保留 A 独立 M0603 link 的资源所有权；维护一个控制仲裁点。输入扫描、带重试的 TOF 采样、USB 人机终端不是同一实时等级。B 的静态共享执行组适合那些能拆成有限步骤的成员：一个固定 owner 执行快组，另一个 owner 接受可能等待 Flash/NVS 的慢工作；不是任意线程争用同一硬件的通用线程池，也不要求成员各开新任务。不得用“共用一个 pool”掩盖同步阻塞或没有严格上界的重试。实际保留/新增的任务、栈和槽位以[资源登记表](RESOURCES.md)为准。

**生命周期顺序。** 启动先建立资源和消费者，再开放生产入口；停止先关入口，处理或明确丢弃未受理项，等在途操作/回调脱离后才收回 owner 和缓冲。SDK 晚到回调要按会话验证；局部组件失败按 A 降级边界记录，不可因另一设备初始化成功而宣告运动可用。这是新增执行成员/队列必须通过的审查项，并不表示整机软重启和所有晚到回调已经实机验证。

## 5. 扩展时的三条判定

- **新电机/传感器：**若改变的是帧、寄存器或接线，放器件私有协议/driver 或 BSP；若改变的是“何时允许动作、何时算完成”，归业务域与 Control。新增设备不能成为第二个运动仲裁点。
- **新业务/接入：**先定义值类型、生产者/唯一消费者、容量、时效、返回与失败，再选 FIFO/latest/事件。需要新持久字段先明确旧设备和回滚语义；需要新线字段先确认对端和编码兼容。
- **减少线程或 RAM：**先量端到端控制和 M0603 尾延迟、BLE/Mesh/OTA 并发、每线程栈高水位/堆低水位。编译、任务数、静态栈节省均不能取代时序或安全验证；见[同口径测量办法](VERIFICATION.md)。


## 架构扩展验收

- 同能力设备替换：Device 端口保持稳定，Driver 实现协议与资源；组合根选择实例。全新的硬件能力仍需新增领域值契约及组合配置，不能保证不修改业务语义。
- 新接入：编解码、输入映射与输出消费通过 Exchange；使用既有命令无需 Core 修改。新增协议中没有的业务命令才扩展公共契约与 Core。
- 新业务：在 Core/领域服务定义与仲裁，不允许直接依赖 Driver、BSP 或 SDK；现有设备能力可复用，缺失能力才在独立设备扩展实现。
- 实际负向检查覆盖 Access→Core/Driver、Domain→Driver、Core→OSAL/Device、Preferences→Tasks、Device→Access；新增接入与替代 Desk 端口主机链接不含具体驱动或 Core。证明接口依赖与现有能力替换，非另一机型整机或新功能实机认证。

## 三次重构：实际资源和任务所有权验收（自 b7667f7）

本轮不是增加抽象目录，而是收回实际创建、运行和释放权。当前 B 风格的职责路径如下：

| 层级 | 实际源码定位 | 专属责任 |
|---|---|---|
| BSP | [公开接口与私有实现](../components/bsp/README.md) | src/board_cfg.h 仅板级可见；UART/GPIO/I²C 原语、Desk UART1、Tray UART2 和供电桥、限位、键盘线路、压力 ADC、TOF、USB 分别拥有资源初始化/清理接口 |
| Tasks | [src/core](../components/application/tasks/src/core/)、[src/io_tasks](../components/application/tasks/src/io_tasks/)、[src/control_task](../components/application/tasks/src/control_task/)、[src/service_pool](../components/application/tasks/src/service_pool/) | 6 个任务描述行、实际创建/回收、I/O 与 Control 循环、快慢池固定回调和资源诊断。Main 不持有任务表或周期调度 |
| Access | [执行请求端口](../components/application/access/include/app_access_executor.h)、[Legacy 映射](../components/application/access/ble/ble_direct_legacy_command.c)、[状态编码](../components/application/access/ble/ble_direct_state_codec.c) | 接入提供有界步与值映射；只能请求启用/停用/唤醒预定义成员，不持有任务描述、栈、优先级或注册任意回调 |
| Exchange | [组件状态监督值](../components/application/exchange/app_supervisor.c)、固定三路和观察值 | 共享状态/路由与故障值发布，不创建任务、不仲裁运动 |
| Core | [命令历史](../components/application/core/command_history.c)、[TOF 滤波](../components/application/domain_services/tof_filter.c)、档位及 Control | 业务单写者；历史 FIFO/指纹、三帧 TOF 新鲜度、中值独立上下文。Core 保留是否受理、何时输出和保护优先级 |
| Domain | [压力信号](../components/application/domain_services/pressure_signal.c)、[压力校准](../components/application/domain_services/pressure_calibration.c)、Guard | 信号历史和候选基准独立，不读取全局 Guard；静止/故障/越限门控与停止回退事务仍由 Guard 唯一处理 |
| Device / Driver | [M0603 助力](../components/drivers/m0603/m0603_assist.c)、[传输 FIFO/组帧](../components/drivers/m0603/m0603_transport.c)、M0603 link / 电机、JCB35N、GN1650、TOF | 电机与器件线协议、本地反馈和保护；仅接收唤醒函数或提供单步，不掌握执行资源 |
| Network | [GATT](../components/services/network/net_ble_gatt.c)、[Direct 广播](../components/services/network/net_ble_advertising.c)、Host | GATT UUID/权限/缓冲、广播实例/配置归各自所有；Host 保留会话代次、MTU、订阅、维护、TX 及广播资格判断 |

**生命周期契约：** Tasks 行先 prepare，成功才实际静态 create；失败时关闭入口并释放已准备资源。停止时 request_stop → 等待执行函数真实返回和跨核挂起 → join → release。不可借业务 STOP 冒充行政退出，不能强杀在途 I/O。BSP UART 删除失败进入待清理态，下一次初始化先重试删除；ADC 同样保留删除失败句柄。桥安全设置报告实际 GPIO 返回结果，供电/FAULT 失败尝试断桥及回收 UART2，软件成功不是物理安全证明。

**扩展验收：** 新增兼容现有端口的设备，只改变 Driver/Device（物理接线变化由 BSP 处理、确需额外执行域才修改 Tasks）；新增同一产品命令契约的接入不修改 Core。新增基于现有设备能力的业务不改硬件驱动；新增真实产品能力仍需要明确扩展值契约和安全仲裁，不宣称任意新硬件只需改一个文件。依赖图仍为 DAG；新增门禁禁止 Access→Tasks、非 Tasks/OSAL 的实际 worker API、非 BSP 的板级 GPIO/UART/ADC/I²C 原生操作。未使用组件数量或目录深度作为完成指标。

**当时的结构审查结论（已被下节专项治理推进）：** M0603 同步配置写及状态机提取、Core/Guard 事务和 Host 的资源所有权是继续收敛的重点。

## 四次专项重构：状态所有权、交付契约、周期边界（基线 3c868b2）

目标不是增加层级，而是让有风险的操作有明确定义的入口、推进 owner、完成依据和失败路径。沿用现有组件和目录深度，仍是单写者、事件驱动的分层控制架构。

| 阶段 | 实际生产模块 | 所有权与约束 |
|---|---|---|
| P0 停止与准入 | Exchange、Core、Keyboard Device、M0603 link/mailbox | 回零期间 STOP/紧停有通路，取消后不自动续跑；独立停止栏位不可被普通命令覆盖，非可合并意图显式拒绝。设备受理不冒充物理停止。 |
| P0 OTA 维护 | [app_maintenance](../components/application/exchange/app_maintenance.c)、Control Task、OTA owner | REQUESTED → GRANTED/DENIED → REVOKED → IDLE；Control 先关普通运动态入口才授权。自动回零、随动等受维护门禁；紧停/压力保护不被普通门禁阻断。已进入 SDK 的调用不可强行撤销。 |
| P0 回执 | [app_receipts](../components/application/exchange/app_receipts.c)、Direct、Core 历史 | 入场前预留有限记录；受理/终态分开，失败 TX 保留，成功才结算；连接代次和内部序号绑定，历史不覆盖正在执行的事务。无线对端收到不在 SDK 回执保证内。 |
| P1 电机 | M0603 下的 mode、PI、homing、feedback、motion、monitor、transport、assist、config_jobs | 每个独立算法拥有自己的窄状态与输出效果，协调器仍持有跨模块机电一致性和原反馈分发。运行时配置快照由 P3 tray_store 写原格式，P7 领取完成值；等待写回期间禁止新普通运动，停止优先。 |
| P2 Core/Domain | [operation](../components/application/core/operation.c)、[tof_filter](../components/application/domain_services/tof_filter.c)、[pressure_transaction](../components/application/domain_services/pressure_transaction.c) | Core 按实际反馈完成事务；停止须有新的连续反馈，5 秒诊断超时不是安全停止上界。TOF 公用纯算法，不共享两种使用者的历史；Guard 保留采样、校准、触发，回退/停止/故障恢复事务独立。 |
| P3 BSP/Device | Pressure Device、USB Access transport、GP2AP04VT 平台端口 | BSP 只执行原始 ADC 读取；32 次采样、去极值、饱和和错误策略归 Pressure Device。USB Access 只持有字节 transport，组合根注入 BSP；Driver 通过 OSAL 获得时间和互斥。Tasks 不直接引用具体 M0603 型号。 |
| P3 Network | [net_ble_session](../components/services/network/net_ble_session.c)、[net_ble_security](../components/services/network/net_ble_security.c)、GATT、Advertising、Host | 会话 generation/connection/subscription 原子记录，安全策略及配对清理有明确 owner；广播配置成功即拥有实例，失败待清理并重试。ESP-IDF 6.0.3 SDK 已接收 mbuf 时即接管成功/失败释放权，不再双重释放。 |
| P4 Tasks | [显式任务表](../components/application/tasks/src/core/app_task_table.c)、[周期](../components/application/tasks/src/control_task/app_control_schedule.c)、[共享池](../components/application/tasks/src/service_pool/app_work_pool.c) | 六行直接可读，每行仍绑定唯一静态栈/TCB。Control 绝对 10 ms 释放，跳过逾期释放，不补跑；每个周期最多 4 次命令处理，耗尽后仍独立处理急停及持久化等待中的停止。快慢组的单步软预算分别 5/10 ms，只统计超预算，不中断 SDK。 |

### 保留明确的不确定性

Control 的系统业务单写者保留；M0603 跨模式/回零/反馈的物理协调仍需要中央 owner，Host 的 MTU、TX、维护/解绑也仍需要 SDK 生命周期协调。并非所有长文件都已变成独立组件。未承诺全部设备配置的异步执行完成回执、真实 10 ms WCET 或任意网络条件下的急停时限。Flash cache 暂停、SDK/锁争用、实际堆低水位和栈高水位只能由现场数据证实。P5 实机验收保留为下一阶段，不做合并线程或缩栈。

## 五次维护性专项（a93fa9e → 0d0078c）

在现有单写者、固定三路、两池六工作者内收敛真实状态修改者、失败证据和扩展契约。同一 owner 发布只读短锁快照或Control按值观察，不让USB/Access反向访问具体设备或可变Core。没有增加构建组件、目录深度或线程。

| 窄职责 | 实际 owner 和边界 |
|---|---|
| Core 命令归属 | [command_traits.c](../components/application/core/command_traits.c) 显式枚举命令，不按编号区间分发；来源用于关联与诊断，Hand/Mesh携显式业务提示/禁止再广播意图。|
| 配置事务 | [app_control_settings.c](../components/application/core/app_control_settings.c) 唯一持有请求、API受理、重启基线、保存和恢复。同值新请求失败后可补写；同ID原受理和实际终态独立回放。启动速度等待设备实际准备后尝试，绝不绕过回零/维护/保护或额外写NVS。|
| 动作证据 | [gear.c](../components/application/core/gear.c) 每轴受理后的新鲜有效反馈才允许正向推进，ETA需要接近目标，原邻近距离、提前量、超时及停止策略保留。Device声明JCB35N时序并规范化电机静止模式。|
| M0603 | [m0603_homing.c](../components/drivers/m0603/m0603_homing.c) 唯一持有phase、计时计数和原因，协调器执行原硬件效果顺序。真实七阶段供只读诊断，旧协议1/2投影保留。UART有效帧/丢字节/重同步/读错独立计数，Iq与母线独立有效。|
| BLE | [net_ble_unpair.c](../components/services/network/net_ble_unpair.c) 解绑事务代次、阶段、期限归一，Host执行SDK效果、Access编码通知。断链事实和代次取消同锁线性化，hook/SDK/唤醒在锁外。OTA冷启动确认仅更新旧confirmed键，升级身份不覆盖；元数据失败与SDK确认区分；组合根、Direct重试、慢池及回退最终都遵守 Supervisor 的核心启动许可，默认拒绝。|
| Exchange/诊断 | [app_trace.c](../components/application/exchange/app_trace.c) 固定32阶段条目和类型化准入，request_id+trace_id+命令类别校验避免晚到污染；不是无线送达确认。Supervisor、压力/维护许可保留首因。USB诊断独立为 [总入口](../components/application/access/diagnostics/app_diagnostic_console.c)、[trace](../components/application/access/diagnostics/app_trace_console.c)、[Control事务](../components/application/access/diagnostics/app_control_diagnostic_console.c)。|
| 扩展性 | Host实际Core/Domain/Exchange测试替代相同能力端口、新单向入口、业务复用与直连trace。新增独立轴或可靠新双向回执要合理扩展契约/Exchange容量，不承诺任意新增能力不需配套装配。|

详见 [FLOW_INDEX](FLOW_INDEX.md) 症状、首查文件/函数、字段、下一跳及Host用例。物理安全、P6/P7/快慢池/Flash/射频并发时延须台架；不为追求目录或行数继续搬移有明确责任的协调器。
