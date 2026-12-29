# 反过度设计专项审查（refactor/lean-audit）

## 1. 目标、基线与审查边界

原分支 refactor/od2-layered 固定在 60ab90a1，独立分支 refactor/lean-audit 从该提交创建。目标是消除无必要的维护成本和所有权绕行，不再推翻单写者、分层、类型化通信与静态共享执行池。参考 [Ponytail 原则](https://github.com/DietrichGebert/ponytail/blob/main/skills/ponytail/SKILL.md)、[全仓审核方法](https://github.com/DietrichGebert/ponytail/blob/main/skills/ponytail-audit/SKILL.md)；未安装或运行第三方插件，没有引入其外部 hooks、运行依赖或命令。代码表达仍以 B 的 [编码规范](coding_style.md) 和根排版配置为准。

方法：枚举全部自有 C/H（排除六个指纹校验的原厂文件），词法扫描函数体重复、单一引用/声明、宏、可变静态状态、CMake 依赖及现行结构候选。未使用判断再通过 Git 全仓搜索核对生产调用、回调/函数指针、条件分支、构建、主机夹具和文档；不能仅以默认链接裁剪断言其它构型没有用途。优先复核 Hand/Direct/Mesh/D2 → Exchange → Control → Domain → Device/Driver、TOF 只读采样、P7 电机所有权和后台 Flash/OTA/Mesh 路径。对有真实证据的候选实施小补丁；保留未能证明收益的抽象和安全语义。

这是全仓候选扫描和关键路径的专项复核，不是对所有条件编译路径、SDK 内部及并发交错逐行的穷尽证明。真实台架验证单列。

## 2. 已处理的发现（按影响排序）

| 优先级/发现 | 证据、具体处理 | 若不处理 |
|---|---|---|
| 必修：TOF 校准错误的成功返回（底层 API，当前无产品调用） | [measurement](../../components/drivers/gp2ap04vt/drv_gp2ap04vt_measurement.c) 启动 I2C 失败后原先直接返回恢复测距结果；恢复成功却未启动校准。实际 C + 模拟 vendor I/O 测试先断言失败，修复为执行原恢复并返回 false；恢复失败也返回 false；没有新增/接入自动校准。 | 后续接入该 API 可能误以为校准已开始，等待不存在的完成事件。 |
| 值得精简：绕开急停优先的旧消费 API | [Exchange](../../components/application/exchange/app_exchange.c) 中旧 app_exchange_take_command 仅由 Host 调用，允许普通 FIFO 越过已排队的急停语义；生产 Control 使用 take_priority / take_stop / take_urgent。删除旧入口和内部 nullable 分支，Host 在 100 轮满队列实际验证两个急停优先及普通 FIFO 顺序，仍检查取消/重放/配额。 | 将来的调用者可能误选非优先路径；测试验证了生产不走的路径。 |
| 值得精简：缺少拒绝原因的旧维护包装 | [维护许可](../../components/application/exchange/app_maintenance.c) 两个布尔入口只有 Host 调用；保留明确 reason 决策及撤销、UNSPECIFIED 和关闭直到 release 的契约。Host 直接走生产接口。 | 维护首因不可见，重复接口难以同步。 |
| 值得精简：BLE 同源原语重复维护 | [Legacy](../../components/middleware/desk_ble_protocol/desk_ble_legacy.c) 与 [Message](../../components/middleware/desk_ble_protocol/desk_ble_message.c) 用相同算法处理 varint 读/写、嵌套长度开始/回填和 UTF-8。5×2 → 5，在同一个组件新增一个私有 [wire 实现](../../components/middleware/desk_ble_protocol/desk_ble_wire.c) 和内部头；不用通用框架。Identity 严格最短编码、NUL 规则及 Frame 独立游标未合并。 | 线格式或安全边界修复必须维护两份实现。 |
| 值得精简：TOF 双份样本 | [measurement](../../components/drivers/gp2ap04vt/drv_gp2ap04vt_measurement.c) 的 latest_samples_ 每次成功读都在锁内复制，Git 全仓无实际读者；基线 ELF map 为 0x60 B。移除缓存、其 getter/单次测距便捷 API、无调用的内部 ranging setter 和 BSP 固定地址写包装；[Device TOF](../../components/hardware/device/tof_service.c) 仍保留真实公开快照、有效性、年龄、健康和采样序号，驱动锁、日志、校准状态与硬件算法不变（上一条修复除外）。 | 无消费的固定 RAM 和锁内写入，且旁路单次读取可能夺取 data-ready。 |
| 值得精简：M0603 历史校验重复 | [M0603 配置](../../components/drivers/m0603/drv_m0603_config.c) 四个 FNV-1a 函数逐字节算法相同，仅结构大小不同；合为一函数，所有六处调用显式传具体历史布局 sizeof。不改 NVS 记录、填充字节、版本、迁移/回写失败语义。用独立夹具算法生成 v2～v13 的有效和校验破坏记录，与 A 差分。 | 算法多点漂移可能造成升级无法读取旧记录。 |
| 值得精简：D2/快组/随动入口及旧聚合头 | D2 两个直接启停包装仅测试用，改由真实 proto on/off 回调测试；[快组](../../components/application/tasks/src/service_pool/app_work_pool.c) 无调用的直接 fast_kick 删除，实际成员唤醒仍由 Access executor；[随动](../../components/application/domain_services/follow_service.c) 无消费者的单字段 getter 删除，保留完整状态读取；移除仅测试定位使用的聚合头及三个无引用宏。旧 A fixture 仍独立生成旧头，不改历史源码。 | 测试专用旁路与生产重复，公开声明与职责不清。 |
| 值得精简：手控重复复制 | [Hand](../../components/application/access/hand_controller.c) 的 publish_command 仅一个调用点，将已初始化为 HAND_CONTROLLER 来源的 96 B 命令再整体复制并重复赋值；直接提交既有同步复制 Exchange 接口。 | 多一层调用和源代码层的整对象复制（不声称编译器以前未消除）。 |
| 值得精简：纯日志字段混入保护对象 | [pressure_guard.c](../../components/application/domain_services/pressure_guard.c) 的三项纯日志节流状态移入已有 pressure_log_；保护对象直接成员 18→15，日志对象 4→7；三项启停仍按原 guard 的时刻单独复位，其它日志状态原语义不变。5500 波形/动作差分匹配。 | 日志与业务/保护状态维护边界混杂；不是按数字硬拆保护结构。 |

本轮删除 11 个无生产调用入口（其中 1 个组件内部 setter、10 个公开声明）、3 个无引用宏、1 个聚合头、1 个无消费者实际链接的缓存；另去掉一个单调用内部包装。共用私有 BLE 原语包含 5 个真实重复操作。不使用额外公共接口、通用框架、通用 broker 或线程。

## 3. 应当保留的设计和暂不实施的优化

| 候选 | 保留的具体理由 |
|---|---|
| OSAL / Platform / IPC / Logging / Storage / Network 与 Device port | 无 SDK 编译隔离和既有替换/接入扩展测试已有实际价值。一个平台实现不等于抽象无用。 |
| Control P6、M0603 P7 单独所有者及 FAST/BACKGROUND | 安全、周期、SDK 慢调用和资源生命周期不同；不以少几个线程推断获得收益，必须有 P5 时序、最低堆和栈高水位证据。 |
| Exchange 停止配额、候选取消、回执与 Trace | 业务受理、执行终态、SDK 结算不同；不能用布尔值或通用事件代替。active route 的有限数组与短锁应保持。 |
| Hand 的局部投影 vs 完整 Observation、Device TOF 健康/有效性 | 局部读取减少不必要的完整拷贝；不同发布年龄与生命周期不是重复状态。仅删除无人读取的驱动缓存。 |
| Core command traits vs Exchange command class | 业务仲裁/持久化 vs 路由配额与越过 STOP 旧意图属于不同策略；相似 switch 不代表契约相同，禁止 Exchange 反向依赖 Core。 |
| Identity 严格解码，Frame 游标和 D2/Legacy schema | 身份最短 varint/NUL 与 Legacy/Message 接受范围不同；线边界、帧级 CRC、App 兼容不可为减少函数盲目统一。 |
| Motor 协议、压力保护、回零/校准、NVS 历史版本与 OTA 许可 | 固定硬件事实与失败恢复是必须能力，不能按调用次数删除。底层 TOF 校准当前没有产品入口；后续启用仍需静止互锁、可信 20 mm 工装和受控实机。 |
| 长组件文件、静态上下文及诊断 | 49 项逐项有理由；长函数/文件不等于多职责。保护内状态按交易/信号/校准子对象保持，避免通用 mega-struct 或为了阈值新增无功能文件。 |
| 快路径观测锁、数据复制、RF/OTA 同时负载 | 本轮避免新增任何线程、动态分配和热路径日志，实际尾延迟、锁等待、最小堆仍需 P5 数据；不提前改队列或缩栈。 |

这不是对尚存每个公开函数的删减授权：设备生命周期、校准、协议版本与外部可用能力需要独立产品合同；无调用候选不自动等于死代码。

## 4. 量化结果（同一 SDK 和常规 build，代码提交 08799c7e）

| 同口径指标 | 60ab90a1 | 本轮生产修改 | 差值 |
|---|---:|---:|---:|
| 自有 C/H 文件 | 239 | 240 | +1（私有 .c/.h +2，聚合头 -1） |
| 自有 C/H 物理行（含注释） | 34,993 | 34,745 | -248 |
| 词法可识别函数定义 | 1,376 | 1,356 | -20 |
| 文件作用域可变 static 对象 | 138 | 137 | -1 |
| 单文件最大 / 超过5对象的文件 | 5 / 0 | 5 / 0 | 不变 |
| 组件及直接依赖 | 22 / 72 | 22 / 72 | 不变，无环 |
| app-only bin B | 944,592 | 944,144 | -448 |
| 静态 DRAM B（data+bss） | 121,415 | 121,319 | -96 |
| IRAM B | 83,839 | 83,839 | 0 |
| 应用任务 / 静态栈 B | 6 / 34,816 | 6 / 34,816 | 0 |

上述数据不是任务响应性能指标，也不把行数越少等同于架构越好。编译器已裁剪的无调用函数删除后未必再降低 ROM；TOF cache 是实测链接符号消除。1842 个实际 SDK 配置值一致，分区表二进制 SHA-256 仍为 f6ab62d5812a25b53c76179a36823664ae673224f16cf0e7aea27377f9e6722b；旧 NVS/线协议和现行机械参数未修改。

## 5. 分类提交与验收

| 提交 | 验收 |
|---|---|
| d2af63ae BLE 原语去重 | ESP-IDF 6.0.3 check；37 Host（含旧映射、状态投影与边界测试） |
| d2d85dd2 生产契约旁路剪除 | check；Exchange、控制持久化、池、维护、USB D2、NVS 六项定向验证 |
| c6742739 驱动冗余缓存、配置校验 | check；37 Host，独立有效/损坏 v2～v13，252 无 SDK 变体 |
| e1f0b354 手控调用链和压力日志职责 | check；真实手控/快池与 5500 压力波形/动作差分通过 |
| 08799c7e TOF 校准启动错误返回 | check；先复现失败后修复成功；真实 measurement C、模拟 vendor I/O 验证回滚/重试/结果一次消费/轮询，37 Host 全量通过 |

最终结构 49 候选无未解决项，零架构违规，240 自有 C/H 通过 B 风格，37 Host 中包括两种 Mesh 配置的 162 C 与 90 独立公开头编译变体（删聚合头使 254→252，不是跳过现存代码）。99 个 NVS 操作差分匹配 A；六个应用静态任务/队列容量保持。实际 BLE/Mesh 射频、OTA Flash 真实回滚、控制周期尾部、最低堆/栈高水位、机电安全和实物标定未验证；Host 和编译不能代替。未烧录、监视端口、推送或更改 A/B 原仓。

## 6. 后续工程规则

采用 [开发与交付门禁](BUILD.md) 中的精简审查约定，先核对真实调用和兼容性；有用的独立职责应保留，不能为少代码而缩减验证或去掉错误处理。每笔代码提交必须先编译；对边界条件用已有 Host 套件扩充恰好必要的用例，不再增加独立测试框架或无必要 Skill。排障从 [FLOW_INDEX](../FLOW_INDEX.md) 开始。

## 7. 二次复审：OTA 确认与无调用入口（37f8aa3b）

以正确、安全、真实用法优先于行数：2e672f60 修复降级启动仍提交 OTA 镜像确认的真实行为；唯一任务表复核四项核心执行器，Supervisor 只在启动结束评估 11 项必要证据，所有确认路径共用许可及 SDK pending 检查。可选接入故障仍可降级，确认拒绝不改变保护/业务或主动重启。

39c5933b 删除六项确认无生产调用的接口（`bsp_i2c_read`、`net_ble_device_name`、`keyboard_service_structural_max_mm`、`drv_jcb35n_desk_is_rdy`、`drv_gp2ap04vt_is_rdy`、`app_supervisor_component_ready`）；保持结构极限、设备真实反馈/年龄、现用 I2C 写与写读、BLE 运行名称、驱动就绪状态和真实聚合快照。历史名字转换表仍为历史夹具服务，不提供生产兼容别名。其余 11 个候选涉及未启用校准、生命周期/安全 ISR、独立协议解码能力，未获得删除依据，保留。每笔通过构建并完整回归；见 [启动许可](../../main/README.md) 与 [验证记录](../VERIFICATION.md)。
