# refactor-od 协作与编码约束

本仓是 OD2 产品的独立固件仓。产品行为、对外协议、机械参数及历史 NVS 兼容性以 **od2_ble** 的签入基线为起点，架构原则和代码表达规范取自 **esp32-desk-esp-idf-c**。两者有冲突时，不能把另一产品的引脚、参数、分区、键名或上位机线格式套进来。架构、功能与资源索引分别见 [架构](docs/ARCHITECTURE.md)、[功能](docs/FUNCTIONS.md)、[资源](docs/RESOURCES.md)。

## 编码和评审按 B 执行

- 修改自有 C/H 前阅读 [编码规范](docs/development/coding_style.md)。命名、声明、include 顺序、指针、静态对象、模块接口、条件尾注均按该文；排版唯一真源为根目录 `.clang-format`。中文注释、英文日志；不要为了凑数量新增日志。
- 自有头文件统一采用 `#pragma once`；C 结构体、联合体和枚举 typedef 使用语义 tag，文件内可变静态状态以 `_` 结尾，不再使用 `s_` 前缀；日志标签沿用 B 的 `TAG`。上述可机械验证条目由 `tools/py/check_style_contracts.py` 检查。不可为通过门禁修改上游件。
- 新增/实质修改的文件使用中文 Doxygen 的 `@file`、`@brief`；每个函数说明职责、参数、返回值、单位、运行上下文和有证据的约束，没有的条目不编造。公共接口最多三个形参；新增函数原则相同，相关参数用有语义的结构体而非随意拼装。
- 已有历史接口须兼容外部 ABI、SDK 回调和原有线协议；不要为格式顺手改协议或第三方原型。全仓格式迁移也不等于已审核所有历史函数的命名或并发语义。
- 高速路径不得新引入堆分配、阻塞日志或大栈数组。单写者负责业务状态；跨任务传值、定长有界，语义区分命令受理、设备反馈与执行终态。用临界区、原子或 OS 同步建立所有权，`volatile` 不是同步。来自 SDK/ISR 的回调不得逆向执行业务。保留 M0603 独立通信所有者及最新值邮箱。
- 修改内存、执行上下文或队列前，要说明 RAM 预算、溢出/满队列语义、最坏等待、异常回滚及重复启动条件；未取得实机数据，不声称实时性、栈余量或机电行为已达标。
- **只读上游**：`components/third_party/cjson/cJSON.{c,h}` 和 `components/drivers/gp2ap04vt/gp2ap04vt_api/` 内四个 SHARP C/H 禁止自动格式化和无依据改写。周边自有移植层、胶水、协议封装不豁免。不要直接修改已安装 SDK。
- 各阶段先定验收项、实施、审核、验证，再分类提交。经授权的自主任务不需重复确认；提交信息使用 B 的 `feat/fix/docs/refactor/test/build/chore(英文范围): 中文标题`，正文区分“新增功能 / 修复问题 / 影响范围 / 验证情况”。Git 提交不等于推送；编译不等于授权烧录、实机运行或发布。
- 每次代码交付运行 [构建与静态门禁](docs/development/BUILD.md)。结构扫描提示长函数/文件或较多可变静态状态时，优先看职责、时序和状态所有者，合理保留必须记录具体理由和当前文件指纹；不得自动更新指纹以掩盖未经审查的变化。

## OD2 产品约束

| 项 | 必须保持的边界 |
| --- | --- |
| 板卡 | OD2 新板，ESP32-S3，8 MB Flash、8 MB Octal PSRAM、240 MHz；USB Serial/JTAG 是文本控制台，不承载 adapter 二进制协议。 |
| 升降桌 | JCB35N UART1 GPIO17 TX、GPIO18 RX，9600-8-N-1。线协议归本驱动。 |
| 小桌板 | M0603B223 UART2 GPIO47 TX、GPIO48 RX，115200-8-N-1，禁止复用。正常目标不超过 225 mm，230 mm 是结构极限，不是正常命令上限。产品层从设备能力取得限值。 |
| 原点与保护 | GPIO41 低有效是机械原点的唯一来源。上电已触发应先外移释放、停稳、再内移触发确认；收到软件 STOP 或串口 TX 完成不等同于实物已停。堵转终止并上报当前运动，不删除后续合法收回/回零能力。区分结构判定、速度环、电流与进度保护；实际参数以驱动、持久化版本及校准为准，不能把历史资料的一组数字用作通用阈值。 |
| 电源桥 | MODE 11、nRESET 14、nSLEEP 13、nFAULT 12；AIN1/EN 9、AIN2/PH 10、BIN1 46、BIN2 3。上电/异常退出时后四路低，3/46 启动 strap 须台架复核。电机电流来自 UART，不占 GPIO16 ADC。 |
| 其余输入 | GN1650 **GPIO5 DIO、GPIO6 CLK**，以 `components/bsp/src/board_cfg.h` 和驱动调用为准，非 I²C；三位显示正常为桌高厘米、无效为 `---`。压力膜 A=GPIO16、B=GPIO15。TOF 单颗 I²C1 SDA38/SCL39、地址 0x29；GPIO40 链路只在多槽配置使用。 |
| Flash | 保留本仓 `partitions.csv`：NVS 0x9000/0x70000、otadata 0x79000、双 app 0x80000 和 0x440000，各 0x3C0000。禁止把 B 生成的 bin、分区或 NVS 当作本设备升级件。 |
| 受理与完成 | 运动命令受理/拒绝和执行结果分离，终态带原请求标识。已受理不表示物理动作完成，遇阻、故障、不可达、取消或替换不能谎报成功。 |

硬件、机电安全、OTA 真实回滚和压力/跟随并发须受控台架验收。相关资料是接口/接线参考，不能替代实测结果。

<comet-ambient-resume>
<!-- Managed by Comet. Edits inside this block may be replaced by comet init/update. -->
<!-- Contract: comet.resume_probe.v2 -->

## Comet Ambient Resume

在这个仓库中，开始处理需要改动或调查的任务前，如果可能存在活跃 Comet workflow，把当前用户请求传入只读探针：`comet resume-probe . --stdin --json`。

- 如果用户通过宿主明确调用任意 Comet Skill（例如 `@comet`、`/comet`、`@comet-native` 或 `/comet-hotfix`），显式调用优先于本恢复协议；不要运行 resume probe，直接进入被调用的 Skill。
- 如果用户通过宿主明确调用的是非 Comet 的 Skill 或斜杠命令，任务意图已由该调用明确：不要运行 resume probe，直接执行该 Skill。
- 如果你正在 Comet 流程内（包括正在等待用户回复你在流程中提出的问题），不要运行 resume probe；把这类回复（例如方案/选项选择）当作当前 change 的继续，直接按用户的选择推进。
- 选择工作流时，只信任返回的 `workflow`、`skill` 和 `entrySource`。不得扫描或切换另一套 workflow。
- 返回 `auto_resume` 时，简短说明选中的需求，进入 `nextCommand` 指向的永久入口，并沿用 `resume` 中的工作区和下一步。已有信息足够时直接使用，缺少当前动作详情时再查状态。
- 返回 `ask_user` 时，优先采用已有的 `resume.question` 和选项。提出一个具体问题后等待答复。
- `reasonCode: ambient-resume-confirmation-required` 表示发现了相关 change，但本会话尚未确认进入。展示名称和阶段，询问本次是否继续该流程；收到确认后直接加载返回的 `skill`，无需再次扫描。拒绝时按普通任务处理，保留原 change、selection、批准和阶段写入约束。
- 如果当前请求未明确调用 Comet Skill，且 probe 返回 `out_of_scope` 或 `none`，不要进入 Comet workflow。
- `out_of_scope` 或 `none` 只表示不要因为这个新请求进入 Comet workflow；它绝不表示要暂停或退出一个已在进行的 Comet 流程。
- 如果配置或状态无效且没有 `nextCommand`，停止并报告原因；不要猜测另一个 workflow。
- 不能只因为存在 active change 就把无关任务挂到该 change。Native 的未提交改动由 Native 入口检查，不由探针自动归因。
</comet-ambient-resume>
