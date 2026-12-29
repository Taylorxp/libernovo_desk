# OD2 工程资源账本

口径：A = 原始 OD2 固件 `fb06f62c`；目标 = 当前新仓库。**配置容量 ≠ 实际占用 ≠ 现场最坏值。** 本文将板级硬件、协议与存储合同、运行时工作区、SDK 上限、ELF 实数以及待上板采集项分开。A 的现有构建经 project_description、ELF、BIN 和实际分区产物交叉核对；不拿 B 的 Flash/NVS 布局、内存分配或任务数充当目标测量。

## 目标仓库：现在由谁占用资源

本节是 **refactor-od** 的实现，不是 A 或 B 的任务表。板级管脚、UART/I²C、压力膜、普通/结构行程和分区表继续用 A；不会因为采用 B 的分层而改变板子接线或挪 NVS。

|变动资源|目标容量 / 所有者|不应误解为|
|---|---|---|
|业务控制路径|Control 是业务命令准入、档位 / 随动仲裁的唯一写者。固定 Control 命令槽 12 个：普通 8、桌/板普通 STOP 各 1、桌/板紧停各 1；UP/DOWN(false) 松键归桌普通 STOP。|不是十二个任务或无限“可靠队列”。普通 FIFO；正常周期急停先行并只作废此前同轴/双轴联动意图，持久化等待保留原停止超车语义；只有真实受理成功才作废旧意图，不通过取消试图撤销物理输出。|
|定向结果|Direct 12 个预留事务（8 普通、4 停止类），每条可保存受理与终态；8 个故障 FIFO，另有一个合并状态提示；Mesh 4 个本机档位通知槽。端点开放/关闭、有满/关闭/丢弃/已取/峰值/最长等待统计。另有本地童锁最新值邮箱（覆盖更新，不占 Control FIFO），由 Control 读取并发布业务快照。|事务、故障及状态各自限额，失败 TX 保留；SDK 发送成功不等于对端已收，均有界；没有动态订阅者或通用 broker 中转任务。|
|共享执行池|快组 `app_fast`：P5、8192 B、Hand/Direct；慢组 `app_bg`：P3、8192 B、OTA/Mesh/Prefs/tray_store。两组各一个静态 TCB/栈和通知。USB status 按成员给出 calls/max_step_us/max_gap_ms/budget_us/overruns，两组分别给出 stack_free_bytes。|不是工作窃取或任意投递；同组串行，慢组的 10 ms、快组的 5 ms 回访/手控 10 ms 到期都不是实机最坏时限。|
|持久化事务|一个不可覆盖请求槽内联复制双轴档位表或标量；支持小桌板速度、随动安全距离/高度差、桌速上限/运行速度、保存档位、压力膜门限七类。后台写原 NVS 键，Control 消费结果。偏好层只返回成功/失败，不越层改动活动档位或板轴设置。|七种意图共一个槽，不是七个同时写入，不是全系统所有 NVS 都迁移；电机配置仍由 M0603 所有，运行时快照写入交由独立 tray_store 成员；工厂身份独立。|
|OTA 输入所有权|协议任务把完整重组后的只读数据借给唯一 OTA 作业，持有至完成/回收；保留 session 标识。没有另开一份 8 KiB 入站缓冲。|不是流式并发接收任意多个更新，也不是断线可以撤销已经由 SDK 接纳的 Flash 操作。|
|独立实时轴与诊断|M0603 P7/4096 B、Control P6/6144 B、TOF P4/4096 B、USB P5/4096 B。D2 10ms 状态流开关只改变 USB 所有者的工作，不再有独立数组或任务。|加上两池共 6 条应用 worker，总栈 34,816 B；SDK main/idle/BT/timer 等另计。|

**任务创建与查询：** [装配任务表](../components/application/tasks/src/core/app_task_table.c)逐行固定入口、RTOS 名称、优先级、栈预算、TCB 与句柄状态。单表不等于同时创建：tasks 层统一管理阶段和执行组；产品描述行持有 ID/回收序号及所有者启停回调，五个启动阶段中设备准备、控制端点和 USB 注册仍按原顺序，创建失败只回退该 owner。快、慢共享池各占一行，成员不占独立任务栈。USB 的 `status` 显示每行 `running`、`priority`、`stack_bytes`、`stack_free_bytes`；未启动或回收中显示未运行，剩余栈 0 不表示溢出。诊断和通知在短暂借用句柄期间执行。设备管理 stop 须等原循环返回、统一入口确认退出、任务实际自挂起并离开全部 CPU 核，同时所有句柄借用已归还，才回收 TCB 和设备；I/O 不返回时行政 deinit 没有硬时限。业务 STOP、紧停及保护不走这条等待路径。SDK 创建的任务不在本表。任务行同时配置 period_ms（实际循环等待基准）和 heartbeat_timeout_ms（4 个执行器为 3000 ms，慢池与 USB 为 0，只观测）；USB 另输出 task.<name>.health，含 seen、last_ms、expired、returned。原资源输出格式保持，新增 task.<name>.manager 输出 ID、组（0=应用、1=后台）、阶段（0..4）及回收顺序。诊断超时不执行运动命令或自动重启。共享池只在成员全部解除后才允许行政退出，不形成新执行者。

源码：[固定路由](../components/application/exchange/)、[执行组](../components/application/tasks/)、[BLE 产品接入](../components/application/access/ble/)、[Host](../components/services/network/)、[偏好事务](../components/application/preferences/)及 [Control](../components/application/core/)。软实时改进先看阻塞隔离与可诊断性，不能据此宣称延迟已降低或 RAM 已节省。

- 基础机制归属：[OSAL](../components/middleware/osal/) 持有 FreeRTOS 适配；调用者拥有静态执行资源，[IPC](../components/middleware/ipc/) 封装短临界区/最新值邮箱而不新建通用 broker；[storage](../components/middleware/storage/) 仅拥有访问会话机制与本地 NVS 后端，业务数据由其原有模块拥有；原生 Mesh/OTA 句柄和 SHA-256 上下文在 [services/network](../components/services/network/)。适配模块数量不是新增任务数量。日志后端选择见 [features.cmake](../features.cmake)。

## 完整任务表管理：本轮资源实数

以单分支合并基线 6c2dcc5 对比本轮周期/健康与生命周期管理交付源码，ESP-IDF 6.0.3、ESP32-S3 同一构建配置。任务数仍 6，栈总预算仍 34,816 B；不新增监控线程。当前表与管理视图只读 288 + 12 B，相对原六行 144 B 增加 156 B，只读任务表不占静态 DRAM。六行运行态含 TCB 720 B（原 672 B），生命周期阶段位 4 B，池静态组状态 16 B。实际 ELF 总资源：

| 指标 | 6c2dcc5 | 本轮 |
|---|---:|---:|
| 应用镜像 | 913,952 B | 916,560 B（+2,608 B） |
| 静态 DRAM | 115,671 B | 24,135 + 91,584 = 115,719 B（+48 B） |
| IRAM（vectors + text） | 83,839 B | 83,839 B |
| 应用线程及总栈预算 | 6 / 34,816 B | 6 / 34,816 B |
| SDK 生效设置 | 1,842 项 | 差异 0；分区表 SHA256 不变 |

数值来自正常构建的 BIN、ELF、配置和静态链接图，不是运行时最低堆或栈高水位的实际测量。诊断心跳有固定短临界区和常数时间记录开销，控制周期、BLE/OTA/Mesh 并发与现场机电响应需继续测量。

## 平台与任务表迁移后的构建实数

默认 ESP32-S3 / ESP-IDF 6.0.3，比较平台迁移前同产品 `7508f23` 与本轮**最终生产源码 `8a6f877`**。数值取应用 BIN、Xtensa ELF 符号/section 与已生成分区；不是现场峰值。

| 指标 | 迁移前 | 迁移后 |
|---|---:|---:|
| 应用镜像 | 911,424 B | 913,952 B（+2,528） |
| 单 OTA 槽剩余（0x3C0000 B） | 3,020,736 B | 3,018,208 B |
| 静态 DRAM（data + bss） | 115,551 B | 24,135 + 91,536 = 115,671 B（+120） |
| IRAM（vectors + text） | 83,839 B | 83,839 B |
| 应用 worker / 总栈预算 | 6 / 34,816 B | 6 / 34,816 B |
| 本地自有组件 / 直接依赖边（含 main、不计 cJSON） | 18 / 51 | 21 / 78 |

任务表 144 B（只读数据），六行运行态合计 672 B（含原有 TCB、句柄及回收状态），六栈数组仍为 34,816 B，各栈起点满足本端口 16 B 对齐。通用入口在当前编译结果中的 Xtensa 固定帧为 32 B，**已包含在各自的栈预算内**。运行时可用余量和最坏阻塞仍需上板读取，不能用模拟值替代。实际生效 SDK 配置 1,842 项与 A 构建逐键一致；分区表二进制也一致。与 A/B 数据兼容不意味着可以用 B 的镜像交叉升级。

## 目录治理前后：同一产品配置及执行拓扑（历史快照 55f613f）

对照目标仓治理前 `6d632c1` 和治理后 `55f613f` 源码的标准默认 `build/` 目录 ESP-IDF 6.0.3 / ESP32-S3 构建。同一分区表、默认 6 个应用工作者；手控和 Direct 仍共用快组，OTA/Mesh/偏好共用慢组。下列是构建产物和源树统计，**不是现场 RAM 或时延优化结果**。

| 口径 | 治理前 | 治理后 |
|---|---:|---:|
| 应用 BIN | 911,360 B | 911,424 B（+64） |
| 单个 OTA 槽余量（槽长 0x3C0000） | 3,020,800 B | 3,020,736 B |
| 静态 DRAM（data + bss） | 24,231 + 91,336 = 115,567 B | 24,231 + 91,320 = 115,551 B（−16） |
| IRAM（vectors + text） | 83,839 B | 83,839 B |
| 应用工作者 / 栈预算总和 | 6 / 34,816 B | 6 / 34,816 B |
| 自有构建组件 / 本地直接依赖边（含 main，不含 cJSON） | 28 / 97 | 18 / 51 |
| 所有本地构建组件 / 本地直接边 / 其中公开边（含 main、cJSON） | 29 / 99 / 68 | 19 / 53 / 8 |

源码统计按**直接含自有 C/H 的目录**计，57 → 36；只放一个自有 C/H 的目录 41 → 14；相对仓根到源码所在目录的中位 / 最大深度 4 / 5 → 3 / 4。不按空分组、SDK 组件、旧归档文件数或运行任务数计算。分区产物 SHA-256 未变：`f6ab62d5812a25b53c76179a36823664ae673224f16cf0e7aea27377f9e6722b`。另用独立构建目录 `build/layout-verify/` 从零编译得到 911,456 B：构建目录路径进入 SDK 兼容适配的只读字符串，.flash.rodata 比默认构建多 32 B，data/bss/IRAM 一致。不要混用两个构建目录的数值。以下旧阶段的逐库归属是历史对照，不能以旧 archive 名查治理后的 ELF。

## 双执行组阶段构建对照（不是实机测试）

实测对象：本轮生产代码 `f506eac` 与其验证过的 IDF 6.0.3/ESP32-S3 构建（版本字段、时间戳随文档提交可能变化）。对照是 A 自身和上一轮已交付的 `8c1ce79`；所有 DRAM 数均来自 ELF，不是推算的 free heap。

|资源（字节）|原 A `fb06f62c`|本轮之前 `8c1ce79`|双池 / 统一诊断|比本轮之前|
|---|---:|---:|---:|---:|
|应用 BIN|906,976|909,920|911,360|+1,440|
|单个 OTA 槽余量|3,025,184|3,022,240|3,020,800|−1,440|
|.dram0.data|21,911|24,231|24,231|0|
|.dram0.bss|104,536|105,672|91,336|−14,336|
|静态 DRAM 合计|126,447|129,903|115,567|**−14,336（14 KiB）**|
|IRAM vectors + text|83,431|83,531|83,839|+308|
|默认应用 worker 数|7|7|6|−1|
|默认在用应用栈 / 所有已链接应用栈|32,768 / 36,864|37,888 / 41,984|34,816 / 34,816|−3,072 / −7,168|
|自有组件 / 直接依赖边（不计 vendored cJSON）|26 / 79|28 / 96|28 / 97|0 / +1（Hand 私有依赖执行池）|

- 账目：保留相当于旧 Direct 的 8 KiB 做快池，共享后不需独立手控 3 KiB 栈；D2 也不再静态预留 4 KiB。剩余净变化主要来自 TX 分片暂存从整消息容量缩到 509 B，另增 Host 的独立帧与回执。栈、控制块、工作区都已计入 ELF，不能在 14 KiB 之外再加一次。
- ELF 符号（字节）：`fast_stack_`/`worker_stack_` 各 8,192；`fast_tcb_`/`worker_tcb_` 各 100；5 个槽的 `members_` 共 120。`tx_` 为 8,752（含 8,192 消息及 509 帧）；Host `io_` 为 536（含独立 509 B 帧及状态），两者互不借用。入站 4 槽 `s_rx_queue_storage` 2,080；保留 OTA 入站重组租约和原队列容量。
- 分区产物 SHA-256 为 `f6ab62d5812a25b53c76179a36823664ae673224f16cf0e7aea27377f9e6722b`，布局不变。当前构建启用 1000 Hz tick，本地只在构建目录生成带零等待入口的 NPL 源，与原有 Mesh/I²C 适配并列；未写系统 IDF。
- 当前证据仅限静态预算、编译及主机逻辑。USB 输出、JSON 编码/堆、SDK 负载和射频会拉长实际间隔；与同配置旧固件比较 P95/P99/最大值、各栈最低余量和最低堆后，再考虑缩栈。

## 1. 板级资源：外设的唯一用途

|外设 / 实际占用|参数和所有者|注意点|
|---|---|---|
|ESP32-S3|双核 Xtensa，CPU 240 MHz，FreeRTOS tick 1000 Hz|板型不能由程序名推断；以目标 sdkconfig 与板号为准。|
|SPI Flash|8 MiB，DIO，80 MHz|有 bootloader、分区表、NVS、OTA 状态、PHY、两个应用槽；量产合并镜像不是 OTA 应用镜像。|
|外置 PSRAM|板配置 8 MiB Octal（ESPPSRAM64）、40 MHz，启用 malloc|阈值 1024 B 优先内部、预留 32768 B 内部；不是“所有 malloc 都外置”。|
|UART1：JCB35N|GPIO17 TX、18 RX，9600 8N1，无流控；BSP 安装，驱动读写|SDK 环形缓冲 RX512/TX256 B，事件队列长度 0；协议帧最多 16 B，半帧暂存 32 B。|
|UART2：M0603B223|GPIO47 TX、48 RX，115200 8N1，无流控；驱动单一链路所有者|同样 RX512/TX256 B；设备固定帧 10 B，驱动 TX 队列 8 项、RX 缓冲 64 B；ID/模式查询与反馈，不借 USB 口。|
|内收机械限位|GPIO41 输入、上拉、低有效；驱动采样、约 50 ms 去抖|专用回零/初收才要求触限；不是 TOF、外端开关或电机电流测量。|
|供电桥控制|MODE=11、RESET=14、SLEEP=13、FAULT=12；A_EN=9、A_PHASE=10、B_EN=46、B_PHASE=3|启动先将桥置安全；FAULT 为上拉输入，其余为输出。不存在借用压力 GPIO 测电机电流。|
|两路压力膜|GPIO16＝ADC2_CH5(A)，GPIO15＝ADC2_CH4(B)；ADC2 oneshot、12 位、12 dB|各路每拍取 32 次，去高低各 4 次取 24 次均值，饱和单列。电机 Iq/母线电流从 UART 帧来。|
|TOF 单路|I²C1，GPIO38 SDA、39 SCL，100 kHz，内部上拉；GPIO40 为拓扑链使能控制|单槽地址 0x29，单事务限时 100 ms，BSP 连读上限 16 B；仅多槽分支做 0x40 起动态寻址。配置 1 并不改变对外三槽占位格式。|
|GN1650|GPIO5 DIO（双向）、GPIO6 CLK，软件时序；三位显示、DIG4 按键公共线|六键、升降组合扫描；不是与 TOF 共用 I²C 总线。历史说明若把 CLK/DIO 对调，以 board_cfg.h 和实际实现为准。|
|USB Serial/JTAG|芯片内建通道，共用 Console / 可选 D2 / 诊断日志；A sdkconfig 关闭次控制台|自建驱动 TX512、RX256 B；D2 不再领第二个读者，不等于 UART0；端口号由现场 PC 枚举。|
|BLE 射频与地址|一个控制器/Host，直连使用公共身份，Mesh 独立工厂随机静态地址，两个业务共享射频|直连、Mesh 扩展广播资源分别占实例 2、0；Proxy 实例 1；地址写入 NVS 后重启生效。|

依据：`board_cfg.h`、`bsp_platform.c`（install_uart/init_pressure_film_adc/bridge_safe）、`bsp_tof.c`、`drv_gn1650.c`、`bsp_serial_port.c`、`drv_m0603b223_motor.c`、`drv_jcb35n_cmd.c`、`ble_access.c`、`sdkconfig.defaults`。以上 20 个命名 GPIO 为 OD2 显式板级管脚；USB、Flash、PSRAM 固定功能管脚与芯片内部控制资源不计入该 20 项，不是“空闲脚”清单。未发现本产品需要 Wi‑Fi/IP 协议栈作为控制通路。

## 2. Flash 分区与持久化

分区内容来自 A 的 `partitions.csv` 和实际分区二进制；地址以下均为十六进制字节，末地址不包含在内。以下是资源清单，不是刷写操作步骤。

|对象|起址|长度|末地址/责任|
|---|---:|---:|---|
|Bootloader|0x000000|本次 BIN 21,296 B|启动、选槽、回滚；非应用分区|
|分区表|0x008000|文件 3,072 B|表区域至 0x009000；bootloader 与应用必须使用同一布局|
|nvs|0x009000|0x070000|0x079000，业务参数、身份、SDK 绑定及 Mesh 设置|
|otadata|0x079000|0x002000|0x07B000，双槽启动选择/验证元数据|
|phy_init|0x07B000|0x001000|0x07C000，PHY 保留区|
|app0 / ota_0|0x080000|0x3C0000|0x440000，3,932,160 B|
|app1 / ota_1|0x440000|0x3C0000|0x800000，3,932,160 B|

0x07C000～0x080000 为空隙。B 的 NVS 在 0x790000、首应用在 0x10000，不兼容；不可跨产品混刷分区表、合并镜像或拿 A/B 能编译当作可互相 OTA 的依据。

|NVS 所有者 / 命名空间|键与类型|更新、寿命与降级|
|---|---|---|
|应用偏好 `od2_prefs`|gears：带 magic/version、两轴各 4 个目标的 blob；tray_speed u16；follow_safe u8；follow_delta u16；desk_lim_spd u8；desk_run_spd u8；config_meta blob|缺失按出厂默认；桌速“有效”与默认零不同。修改位与内容是独立写入，不承诺断电后跨键原子。|
|电机参数 `od2_m0603`|config blob，v13：magic、版本、大小、校验、参数和 user_modified_mask|助力电流/位置/速度、限位释放电流/时间、堵转解锁、电流遇阻门限、稳定窗口/容差、加速度、8 段 P/I。旧版兼容字段/迁移不得直接删除；motion snapshot 不落盘。|
|压力膜 `od2_press`|delta u16，保存阈值而不是“档位号”|标准 200/400/800；无记录或越界按默认。两路空载基准只在 RAM。|
|无线身份 `od2_ble`|mesh_addr blob，6 B|工厂分配随机静态地址；缺失/非法只使 Mesh 不可用，不代造地址；重启生效。|
|OTA 业务元数据 `od2_ota`|confirmed u8、update_id/version 字符串|与 SDK otadata 不同，不是对当前运行镜像的独立证明；A 写入路径不全面传播写失败。|
|SDK 自管|NimBLE 绑定与身份记录、Mesh 入网/网络信息等|精确内部键属当前 IDF 版本，不是本产品可任意改名的应用 API。清 Direct 绑定、Mesh Node Reset、整分区擦除为不同范围。|
|不写 NVS|童锁、随动开关、自动周期、待办命令、Mesh 近期 TID 窗口和发送序号、压力 A/B 基准、临时原始帧日志|掉电后不应承诺回放旧动作。驱动存在 TOF offset 入口，A 默认主链未见 offset NVS 读写；不能当作 B 的 NVS 槽格式。|

NVS 初始化仅对 NO_FREE_PAGES / NEW_VERSION_FOUND 路径尝试擦除再初始化。常规恢复与整区清除的影响不同；测试恢复应保留工厂地址与旧配置副本。源索引：`app_startup.c`、`app_stored.c`、`config_store.c`、`drv_m0603_config.c`、`pressure_guard.c`、`net_ble_mesh_address.c`、`ble_ota.c`。

## 3. A 基线执行资源（不是目标任务数）

|应用任务|优先级|静态栈 B|唤醒、所有权|
|---|---:|---:|---|
|m0603_link|7|4096|10 ms，电机链路唯一 UART2 业务所有者，普通/优先邮箱和状态快照|
|app_control|6|6144|10 ms，控制准入、桌轴轮询、压力保护、档位/随动编排|
|ble_protocol|5|8192|RX 队列最多等待 20 ms，再推进响应、状态、解绑、Mesh、OTA；不是周期硬 RT|
|usb_console|5|4096|阻塞/轮询 USB 输入，单一字节读者；文本与 D2 复用|
|sys_notify|5|3072|入站或定时唤醒，空闲等待最长 1000 ms，共享发布分发|
|hand_ctrl|4|3072|10 ms 扫键、显示|
|tof_service|4|4096|20 ms 轮询已生成测距帧、更新快照|
|D2 可选状态任务|3|4096|proto on 后创建，off 退出；10 ms 延时、名义约 100 Hz，默认不会运行|

默认 7 个应用 worker，实际预留其中 32,768 B 栈；计入已链接的可选 D2 数组是 8 块/36,864 B。**不能因不开 D2 把 4,096 B 静态数组从 .bss 减掉。** app_main 所在 main 任务、两个 idle、IPC、BT、timer 等 SDK 任务另计。ESP-IDF 此 Xtensa 端口的栈单位为字节；栈数组包含于 ELF，不应再加一次。

|SDK 并发/预算（A 生效 sdkconfig）|值|解释|
|---|---|---|
|FreeRTOS / 监督|2 核、1000 Hz；Task WDT 5 s，监控两核 idle，panic；main 3584 B|main 仍在 1000 ms 循环，排除在应用 worker 统计之外。|
|服务任务栈配置|系统 event 2304 B；IPC 1280 B；esp_timer 3584 B；RTOS timer 2048 B；idle 1536 B；ISR 栈 2096 B|这些是每实例配置或预留，不可全都按“一个任务”求和。|
|NimBLE / 控制器|Host Core1 栈 5120 B；Controller Core0；MAX_CONNECTIONS=3，MAX_BONDS=3，CCCD=8，GATT 并行过程=4；Controller activities=10|这是 SDK 极限；应用 Direct 仍有自己的单连接状态和通知缓冲。|
|无线缓冲|MSYS1：32×600，MSYS2：24×320；ACL from LL 24、size 255；HCI event 257，高/低优先数量 30/8|块大小不含一切分配器和 mbuf 开销，不可据此宣布实际内部堆。|
|Mesh|普通广播缓冲 40，扩展广播缓冲 6；subnet/app-key/model-key/model-group 各 3，CRPL 10；分段 TX/RX 消息各 1，RX SDU 上限 384 B|Vendor Company 0x02E5、model 0x0001；普通 SET 广播 0xFFFF、TTL 3、绑定模型 AppKey；配置服务器默认 TTL 7 不是该包的 TTL。|
|RTOS / SDK 动态内存|NimBLE 按 external，Mesh 按 **internal** 分配，任务创建不放外部 RAM；启用 comprehensive heap poisoning、断言、UART core dump|外 RAM 容量不抵消内部可用堆；现场应同时记录 internal 和 SPIRAM 的最小余量/最大连续块。|

## 4. A 基线 IPC、工作区与协议上限

|资源|尺寸/语义|耗尽/共享关系|
|---|---|---|
|系统通知|全局 message slots 8（ELF 1248 B），ingress 8（96 B），subscription 24（576 B），request 8（288 B），timer 8（1088 B）；普通 payload ≤96 B，ISR ≤16 B|消息引用共享，慢消费者会占槽。生产主要使用 pub/sub，通用 request/response/timer API 的容量不代表已有对应业务。|
|消费队列|Control 通知 8（448 B）；BLE 通知 8（448 B）；Mesh 通知 4（224 B），另有队列控制块|上游发布、入消费队列、业务准入、执行完毕不等价；满队列不是可靠送达。|
|控制层状态|命令历史 8、参数指纹、当前操作与档位快照、4 个双轴点；随动周期 ID 与 3 帧 TOF 历史|身份冲突/首次拒绝重试与取消必须独立验证；快照不能恢复丢失的历史事件。|
|电机链路|最新值运动邮箱、独立停止通道、mode query 标志、静态遥测；串口写超时 50 ms|高频反馈不进普通总线；结构外限 230 mm 和普通命令上限 225 mm 是不同资源约束。板级参考 3000 mA/500 ms 不等于当前所有工况的母线 raw 门限。|
|BLE 帧与重组|≤509 B/帧、≤480 B/片、最多 64 片、重组超时 5000 ms、消息上限 8192 B；低于 ATT MTU160 不开放普通业务|应用设置首选 MTU512，SDK 默认偏好 256；实际连接协商值另测。|
|BLE 静态缓冲|重组、message、encoded、legacy 各 8192，共 32768 B；RX 队列 4 项共 2064 B；Host 请求 509 B、identity 512 B；发送锁及 Host 同步对象基线各 84 B|已包含在 .bss。不能假设四块互斥生命周期以直接重用。还有任务与提交帧、cJSON 上一状态树、协议临时缓冲；后者堆峰值不由 ELF 给出。|
|BLE 待回执|8 个 pending，共 640 B；每项保留 65 B 请求字符串，有效期 180 s；通知 retry 5 ms / 至多约 100 ms；全量分片间隔 100 ms|不等于 8 个并行物理动作或每条通知客户端必达。|
|Mesh 固定资源|近期 src/TID 16 条、当前广播事务 1、7 B 载荷、最多同 TID 5 次、间隔 200 ms；静态 OOB 长 16 B|历史和 TID 在 RAM；NVS 配网数据另计；不列敏感派生材料。|
|传感器|TOF 快照容纳 3、安装 1；全驱动静态互斥；I²C 每次限时 100 ms、重试最多 3，互斥等待不在这 300 ms 内|20 ms 是调度意图，不是总线故障时的最坏耗时。压力采样 10 ms、候选标定 10 样本、7 帧中值 + 3 帧越限确认、每通道独立滤波基准。|
|USB 文本与 D2|20 个命令注册槽，行缓冲 128 B；D2 最大帧 65 B、状态 payload 59 B；原始写接口共享同一 USB 驱动|不要把状态值转换为本板无传感源的温度或 Iq 突变实测值。|
|OTA 会话|1 个静态生命周期，1 个 SDK 写句柄、SHA-256 状态、期望摘要 32 B，update_id/version 各 65 B；目标是非运行 OTA 槽|SDK flash/cache/哈希/协议临时资源动态占用；实际阻塞和掉电恢复须独立测量。|

## 5. A 可复核的构建指纹

ESP-IDF 6.0.3 / ESP32-S3 / size 优化，`project_name=od2_new`、`project_version=v1.0.1-10-gfb06f62`。A 原有本地构建，不是对 A 执行重新编译。数值为字节：

|项目|A ELF / BIN|
|---|---:|
|应用 BIN|906,976（每槽余 3,025,184）|
|factory 合并镜像（含偏移填充）|1,431,264，不是应用本体|
|静态 DRAM = .dram0.data 21,911 + .dram0.bss 104,536|126,447|
|基线 IRAM = .iram0.vectors 1,028 + .iram0.text 82,403|83,431|
|.flash.text / .flash.rodata / .flash.appdesc / .flash.tdata|607,724 / 193,480 / 256 / 16|
|.noinit / .rtc.force_slow / .rtc_reserved|1 / 36 / 24（单列，未加入上面静态 DRAM）|

- 应用 BIN SHA‑256：`46b4e2f2c55add2af538a0f8a990da01a9b57ae48b4adf5771c6ed19c0877554`。
- ELF 文件 SHA‑256：`16c866deeda98644846bb01f551c90196f43d4fb879aa867095c4ce51ee8f247`。
- 分区表 BIN SHA‑256：`f6ab62d5812a25b53c76179a36823664ae673224f16cf0e7aea27377f9e6722b`。

口径：size -A 与 nm -S 对实际 od2_new.elf；不把 dummy/地址间隙当静态 RAM，也不把调试段、ELF 文件长度或合并镜像计入应用 BIN。有效 SDK 全量配置见构建目录的 config/sdkconfig.json 或 .h；每个已链接组件、符号与地址见对应 ELF/MAP 和 project_description.json。不同构建的缓存或原仓库已有 build **不能替代**对新仓库的验证。

## 6. 现场仍需测量的资源

本次软件工作不操作硬件。下表留的是**真实测量项**，不把上面的容量当成运行余量或最坏时延：

|指标|场景 / 记录方法|
|---|---|
|控制/电机实时间隔|稳定桌升降、普通外伸、随动、双轴档位、BLE Direct+Mesh+OTA 并发；测控制周期 P50/P99/P99.9/max、UART 实际发送间隔、排队到控制准入/发停、反馈停稳时间。|
|栈余量|每个已启动应用任务及 SDK NimBLE Host 的最低余量（字节）和运行场景；另测 proto on，区分未启动与零余量。|
|堆与分配|开机/配网/配对/状态分片/OTA 峰值/断连后的 internal 8-bit 和 SPIRAM 空闲、最低空闲、最大连续块、分配失败。|
|拥塞|各队列高水位与拒绝、丢弃、覆盖、超时；协议重组峰值与 cJSON 临时分配峰值；不要用成功通知数推断可靠交付。|
|持久化与上线|NVS 实际 used/free entries、旧工厂地址/参数恢复、异常断电、真实 OTA 回滚；串口连接号、物理电机动作与机械门限一律以台架记录为准。|

## 7. A 链接产物按组件归属（用于拆分前后追账）

ESP-IDF 自带 `esp_idf_size --archives` 分析 A 的 MAP；BSS、DATA 是归属于归档的静态字节，Flash Code/Data 是映射到 Flash 的段，不含运行堆、外设或单个任务实际使用；编译器常量合并、对齐、SDK 档案化会改变归因。下列为有可归属段的本项目归档（含 vendored cJSON）；SDK、libc、射频控制器等的贡献**包含在全 ELF，不在此子表**。公共头/INTERFACE 逻辑无独立归档时，体积计入其使用者。各列不是互斥的固件更新包尺寸。

|归档|BSS B|DATA B|Flash Code B|Flash Data B|
|---|---:|---:|---:|---:|
|libod2_ble.a|47704|434|23345|252|
|libod2_m0603.a|5139|16|20969|48|
|libod2_control.a|8323|32|11297|60|
|libod2_tof.a|481|0|4888|10200|
|libdesk_ble.a|0|0|12201|0|
|libod2_sys_notify.a|6666|8|3895|0|
|libod2_serial_protocol.a|4294|9|2551|512|
|libod2_hand_controller.a|3249|4|2914|0|
|libod2_pressure_guard.a|230|22|5293|0|
|libod2_console.a|4293|0|1184|0|
|libod2_tof_service.a|4265|8|525|0|
|libod2_follow_service.a|195|11|4233|0|
|libod2_platform.a|26|8|2266|64|
|libod2_keyboard.a|102|8|2234|0|
|libmain.a|0|0|2091|252|
|libod2_AppStored.a|0|0|1633|16|
|libod2_gn1650.a|14|0|1575|48|
|libod2_desk_service.a|55|8|1537|0|
|libm0603b223_protocol.a|0|0|1212|256|
|libcjson.a|0|12|1275|0|
|libod2_jcb35n.a|38|0|612|0|
|libjcb35n_protocol.a|0|0|499|8|
|libod2_supervisor.a|88|8|329|0|
|libod2_config_store.a|0|0|412|0|
|libod2_serial_port.a|2|0|341|0|
|libble_mesh_protocol.a|0|0|204|0|
|libod2_contracts.a|0|0|162|0|

默认镜像有三个明显的资源所有者：BLE 归档约 47 KiB 静态内存（48,138 B，含协议栈数组而非全 SDK 蓝牙栈）；TOF 归档 10,200 B Flash Data（包括厂商固件）；即使 D2 默认关闭，归档仍占 BSS 4,294 B。优先按生命周期和运行证据优化，而不是任选最大的数字删除。

### 维护时如何重算

1. 按仓库入口执行 ESP-IDF 6.0.3 的本地 `check`；只对该次成功构建的目录取数据。先读 `project_description.json` 的 `project_name / project_version / target / idf_path / app_elf`，防止误拿另一目录的 bin。
2. 用当前 IDF 环境的 `python -m esp_idf_size --archives <工程.map>` 得全部归档（包括 SDK）。需机器可比对时选 `--format csv`。同一套 `xtensa-esp32s3-elf-size -A <工程.elf>` 分别取 .dram0.data、.dram0.bss、.iram0.vectors、.iram0.text，不按 bin 或 ELF 文件大小倒推 RAM。
3. `xtensa-esp32s3-elf-nm -S --size-sort -td <工程.elf>` 可复核静态数组与符号的实际字节；组件内同名 `s_task_stack` 须用 MAP 归属，不按名字去重。
4. 对 `partition_table/partition-table.bin` 用当前 IDF 的 `components/partition_table/gen_esp32part.py` 解码，比较每项地址和大小；同时对源 `partitions.csv` 和产物记录哈希。配置变更后重核 `config/sdkconfig.json` 与实际发包/线程启动路径。
5. 调整协议队列或线程前后保持硬件、数据负载、IDF/优化级别、Mesh/PSRAM 选项及 `proto on/off` 一致。镜像多出几百字节不等价于现场变慢，静态 RAM 多出几千字节也不等于系统必然缺堆。

### 双池阶段目标归档（与第 7 节 A 同口径）

按生产树 `f506eac` 对应 MAP 使用 `esp_idf_size --archives` 读取；Flash Code/Data 是归档归因，不是完整镜像的分区尺寸。

|目标归档|BSS B|DATA B|Flash Code B|Flash Data B|
|---|---:|---:|---:|---:|
|libod2_ble.a|30427|304|18022|164|
|libod2_m0603.a|5139|16|22177|304|
|libod2_work_pool.a|16712|8|983|21|
|libod2_control.a|7881|32|9650|0|
|libod2_tof.a|481|0|4888|10200|
|libdesk_ble.a|0|0|12197|0|
|libod2_ble_host.a|1705|146|7384|128|
|libod2_console.a|4385|0|1362|0|
|libod2_pressure_guard.a|230|22|5186|0|
|libod2_tof_service.a|4265|8|525|0|
|libod2_follow_service.a|195|11|4257|0|
|libod2_exchange.a|0|2260|1866|0|
|libod2_diagnostics.a|1|0|3396|272|
|libod2_serial_protocol.a|109|1|2445|512|
|libod2_hand_controller.a|77|4|2830|0|
|libod2_platform.a|26|8|2266|64|
|libod2_keyboard.a|102|8|2242|0|
|libod2_AppStored.a|0|52|2233|38|
|libod2_gn1650.a|14|0|1575|48|
|libod2_desk_service.a|55|8|1537|0|
|libod2_jcb35n.a|38|0|1111|8|
|libcjson.a|0|12|1100|0|
|libod2_keyboard_device.a|0|0|570|72|
|libod2_config_store.a|0|0|420|0|
|libmain.a|0|0|411|0|
|libod2_serial_port.a|2|0|341|0|
|libod2_supervisor.a|88|8|242|0|
|libble_mesh_protocol.a|0|0|204|0|
|libod2_contracts.a|0|0|162|0|

## B 编码收口资源复核（相对 c5a48e2）

同一常规 build 路径的实际固件为 913,952 B，静态 DRAM = .dram0.data 24,135 + .dram0.bss 91,536 = 115,671 B，IRAM = .iram0.vectors 1,028 + .iram0.text 82,811 = 83,839 B；与上轮默认固件完全同尺寸。六项任务/快慢池、任务栈 34,816 B、1,842 项 SDK 有效配置及分区表保持不变。历史账本中的旧 `s_` 符号保留当时产物的实测名称，不再作为当前源码命名示例；本轮统一私有符号为 B 的后缀下划线。资源统计并非实际堆余量或线程栈使用量。

## 二次重构边界验收（基线 1b63ae0）

本轮不通过删除线程或缩减既定栈尺寸换取清晰度。Control 观察值增加一份有界发布，旧独立 Core 快照取消；Direct 状态提示单独合并，Mesh 增加有限代次/事件，设备端口及共享成员表均静态分配。与上一记录 33b4920 对比（其后 1b63ae0 仅本地协作配置），ESP-IDF 6.0.3 默认构建：

| 项 | 上一任务表版本 | 二次重构源码验证构建 |
|---|---:|---:|
| 固件 bin (B) | 916560 | 920176 |
| 静态 DRAM (B) | 115719 | 116039 |
| IRAM (B) | 83839 | 83839 |
| 应用工作者 | 6 | 6 |
| 静态任务栈总量 (B) | 34816 | 34816 |
| 局部 CMake 组件（含 main 和 cJSON） | 22 | 22 |
| 局部直接依赖边（含 main 和 cJSON） | 80 | 72 |

本次 ELF 取 .dram0.data 24647 B、.dram0.bss 91392 B、.iram0.vectors 1028 B、.iram0.text 82811 B；此前产物信息为历史记录，不虚构重新构建。组件口径含 main 及 cJSON，和历史仅自有组件的统计口径不同。未测堆低水位、栈高水位及实机周期、空口时延，不做最坏时延承诺。

## 三次重构资源复核（b7667f7 → 50a4fbd）

在相同 ESP-IDF 6.0.3 / ESP32-S3 默认配置下，正常 build 路径 reconfigure 后版本 v1.0.1-71-g50a4fbd：

| 指标 | b7667f7 | 50a4fbd |
|---|---:|---:|
| 应用镜像 B | 920176 | 920000 |
| 静态 DRAM B | 116039 | 115975 |
| IRAM B | 83839 | 83839 |
| 应用 worker | 6 | 6 |
| 静态应用任务栈预算 B | 34816 | 34816 |
| 本地 CMake 组件（含 main/cJSON） | 22 | 22 |
| 本地直接依赖边 | 72 | 73 |
| 自有 C/H | 152 | 189 |
| 真实源目录 | 46 | 49 |
| 源目录最深（从仓库根计） | 6 | 6 |

静态 DRAM 为 .dram0.data 24,647 + .dram0.bss 91,328 B，IRAM 为 .iram0.vectors 1,028 + .iram0.text 82,811 B；净减 64 B 是静态布局结果，不是现场堆低水位。1,842 个有效 SDK 配置键逐项与 A 基线相同，分区二进制 SHA-256 不变。组件边增 1 是实际 Tasks→Access/Driver 及 Exchange 状态职责重组后的拓扑差异，不是增加循环依赖；Access→Tasks 已被禁止。源文件增加是明确状态/资源和算法模块，并没有新增目录深度上限、组件或线程；仍需测量 BLE/OTA/Mesh 并发实际周期、栈高水位和最低空闲堆。

## 四次专项重构资源复核（3c868b2 → e47db54）

同一 ESP-IDF 6.0.3 / ESP32-S3 配置，前次独立干净构建与本次生产代码正常验证构建对照（构建路径与版本字符串可能导致少量镜像差异）：

| 指标 | 3c868b2 | e47db54 验证源码 |
|---|---:|---:|
| app-only bin (B) | 920048 | 926800 |
| 静态 DRAM (B) | 115975 | 118327 |
| IRAM vectors + text (B) | 83839 | 83839 |
| 应用 worker | 6 | 6 |
| 静态应用任务栈 (B) | 34816 | 34816 |
| 固定池成员 | 5 | 6 |
| 自有 C/H | 189 | 219 |

静态 DRAM 增 2352 B，主要为回执与 独占维护/独立事务/测量状态增加的全局资源，不是运行时最低 heap。当前 .dram0.data 26279、.dram0.bss 92048 B。固件增 6752 B；最小 app 分区 0x3c0000，约 76% 空闲。有效 SDK 配置键 1842 项一致；分区二进制 SHA-256 仍为 f6ab62d5812a25b53c76179a36823664ae673224f16cf0e7aea27377f9e6722b。

| 行 | P | 栈 B | 名义基准/软预算 |
|---|---:|---:|---|
| m0603_link | 7 | 4096 | 10 ms，独立通信 |
| app_control | 6 | 6144 | 10 ms 绝对释放，每周期 4 次命令处理配额，急停例外 |
| app_fast | 5 | 8192 | 5 ms；Hand/Direct 每步 5000 us 诊断预算 |
| usb_console | 5 | 4096 | 100 ms，D2 期限独立 |
| tof_service | 4 | 4096 | 20 ms |
| app_bg | 3 | 8192 | 10 ms；OTA/Mesh/Prefs/tray_store 每步 10000 us 诊断预算 |

USB status 新增 control.cycle 的 cycles、max_gap_ms、max_lateness_ms、max_step_us、missed、overruns、quota_hits；池成员输出 budget_us/overruns。计数为当前启动代，控制步骤时长不含周期等待、命令处理和外部设备全部完成时间；相邻周期与迟到统计可反映调度延迟。软预算不是硬件 WCET。实测 BLE/OTA/Mesh 并发、控制周期 p99/max、各线程栈高水位和最低空闲堆前，不继续合并或缩栈。

## 五次维护性专项资源复核（a93fa9e → 0d0078c）

上一轮独立干净构建与本次正式生产源码验证构建，同为ESP-IDF 6.0.3 / ESP32-S3，相同产品配置；不同路径和版本字符串可能导致少量镜像差异。

| 项 | a93fa9e 独立构建 | 0d0078c 生产验证源码 |
|---|---:|---:|
| app-only bin B | 926864 | 945776 |
| 静态 DRAM B | 118327 | 121447 |
| IRAM B | 83839 | 83839 |
| 应用线程 / 栈预算 B | 6 / 34816 | 6 / 34816 |
| 共享池成员 | 6 | 6 |
| 本地组件（含 main/cJSON） | 22 | 22 |
| 直接依赖边 | 72 | 72 |
| 自有 C/H | 219 | 239 |

本次 .dram0.data=28359、.dram0.bss=93088 B；静态DRAM增3120 B、镜像增18912 B，换取有限追踪、首因及真实状态诊断、回执绑定和恢复状态。环固定32个阶段条目，不存外部请求字符串或用户参数；USB按需读取单条和短快照，实时执行者不输出整环。最小 app 分区 0x3c0000，约76%空闲。1842个有效SDK配置值、分区二进制SHA-256均与上一轮一致。运行期heap/栈HWM和USB输出影响须现场测量，不以静态栈不变推断实时性能。

## 可变静态状态归并后的内存核对

同一路径的 ESP-IDF 6.0.3 常规 build，以 5386f52 正常构建为比较基线（目标 esp32s3；本轮提交前实际 map/镜像）：

| 资源 | 基线 B | 收敛后 B | 差值 B |
|---|---:|---:|---:|
| .dram0.data | 28,359 | 29,175 | +816 |
| .dram0.bss | 93,088 | 92,240 | -848 |
| 静态 DRAM 合计 | 121,447 | 121,415 | -32 |
| IRAM（vectors + text） | 83,839 | 83,839 | 0 |
| 应用 bin | 945,776 | 944,592 | -1,184 |
| 6 应用工作者静态栈预算 | 34,816 | 34,816 | 0 |

部分带非零初始化器的锁/数据在组合结构内迁入 .data，不表示增加同量运行时 RAM；比较静态 DRAM 合计而非单独 bss。可变静态对象数量变化与 RAM 字节并不成比例。队列、线程、资源和硬件配置未增加；完整 [状态归属报告](development/static_state_ownership.md)。以上数据不等于当前空闲堆或实际栈余量。

## 反过度设计专项资源核对

同一 ESP-IDF 6.0.3、正常 build 口径（60ab90a1 对比 08799c7e 代码修改）。app-only bin 944,592→944,144 B（-448），静态 DRAM 121,415→121,319 B（-96，来自无消费者 TOF 缓存）。IRAM 83,839 B、6 应用工作者、34,816 B 静态栈、22 组件/72 条直接依赖保持。1842 项有效 SDK 配置及分区表哈希不变。未测最低堆、栈余量或控制时延，不能从源码尺寸推断实际运行收益。[详细证据](development/lean_audit.md)。

### 启动编排专项（基线 6fe3aa39）

aa6c0183 的 ESP-IDF 6.0.3 正常构建：app-only bin 944,144→944,096 B（-48；非运行时内存收益），静态 DRAM 121,319 B、IRAM 83,839 B 保持；分区表一致。6 应用任务、34,816 B 静态栈和 SDK main task 的 3584 B 配置不变。仍用 main task 每秒健康监督，未将其并入可能等待 SDK/I/O 的共享池。详见 [启动流程](../main/README.md)。

### OTA 确认许可专项（基线 37f8aa3b）

39c5933b 的正常 ESP-IDF 6.0.3 构建：app-only bin 944,096→944,448 B（+352，用于必要的启动门禁）；静态 DRAM 121,319 B、IRAM 83,839 B、6 应用任务及 34,816 B 静态栈保持。Supervisor 增加一个模块私有许可标志并复用原短锁，未增加堆分配、任务、消息队列、NVS 键或 SDK 配置。删除的六接口在基线 ELF 无独立符号，不宣称它们节省 ROM/RAM。

### 底层优先启动专项（基线 c7ac2a87）

f9276210 的正常 ESP-IDF 6.0.3 构建：app-only bin 944,448→944,512 B（+64）；静态 DRAM 121,319 B、IRAM 83,839 B、6 应用任务及 34,816 B 静态栈不变。任务表唯一，准备与创建分离；改变资源准备顺序和前置装配失败时 Desk 释放路径，不增加执行器、任务控制块、队列或运行期状态。实际启动耗时需实机测量。
