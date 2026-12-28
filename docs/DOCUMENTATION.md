# 文档导航与来源裁决

本仓重构 **A（OD2 产品）**，不是把 B 固件换名。功能边界、线上字节、板级资源、机械保护和持久数据以 A 的产品契约为基线；分层、公共接口、执行所有权、编码和格式检查采用 B 的方法。两者不一致时明确列出差异，不能把 B 的产品参数移植成 A 的新默认值。

## 从哪里开始

当前文档分六类：架构（含模块归属）、功能、资源、协议、开发/验收、参考资料。每个主题只有一份主入口；组件旁保留实现细节，避免在总览重复协议表格。参考资料中，供应商原件与 A 的历史记录分区保存。

| 想弄清的问题 | 当前仓库的入口 |
|---|---|
| 谁写状态、边界在哪里、为何保留电机线程、任务如何隔离 | [架构与模块所有权](ARCHITECTURE.md) · [离线 HTML](architecture.html) |
| 三条端点、队列配额、准入/受理/完成、会话和后台通信如何工作 | [通信机制与运行契约](COMMUNICATION.md) · [离线 HTML](communication.html) |
| 怎样在目标目录实际编译、格式化、核对产物 | [Windows 开发与交付门禁](development/BUILD.md)；使用本仓入口，不在 A 或 B 工作树构建 |
| 一条功能从哪里触发，何时返回，失败如何表现 | [逐项功能目录](FUNCTIONS.md) |
| 遇到故障先查哪个文件、哪些证据能定位责任、增加功能该改哪一层 | [功能流与现场排障索引](FLOW_INDEX.md) |
| 一个引脚/总线/任务/缓冲区/Flash 分区归谁 | [资源登记表](RESOURCES.md) |
| 修改后用什么证据证明行为没有倒退 | [验收矩阵与测量口径](VERIFICATION.md) |
| BLE 线上字段与兼容性 | [DeskMessage schema](../proto/desk_ble_v1.proto)；同时核对生产编解码和产品接入映射。不把 schema 所有字段当成产品功能 |
| 工装 D2 的帧布局、错误与数据单位 | [D2 二进制调试协议](protocol/od2_binary_protocol_v2.zh.md)。**不同于 BLE**；默认文本终端和可选 D2 不是并行占有同一个 USB RX 的两个生产入口 |
| 保护为何这样处理、旧硬件问题如何复现 | [双路压力膜信号和防撞](reference/hardware/pressure/防撞逻辑说明.md)、[A 既往问题记录](archive/a/State/pitfalls.md)。以目标代码核对，旧日志不是新镜像验收 |

原 A 层级说明：[应用](archive/a/applications.md)、[驱动](archive/a/drivers.md)、[平台](archive/a/platform.md)、[协议](archive/a/protocol.md)已隔离为[历史资料](archive/a/README.md)。这四份中的目录与通用 broker 不代表当前实现。

## 离线图文与维护

源码名称按 [职责命名规则](development/module_naming.md)，历史仓库出处和原来的线协议/NVS 名称不随 C 符号重命名。

架构与通信的 Markdown 是正文真源。HTML 双页共含六幅可独立打开的 [SVG 动图](diagrams/)，可暂停动画、按章节跳转、离线查看和打印；箭头仅表示概念流向。修改 Markdown 或图稿后在根目录运行 `python tools/py/render_architecture_docs.py`（Python 依赖 markdown-it-py），再运行 `python tools/py/render_architecture_docs.py --check` 确认八个生成物同步。无需服务器、CDN 或外网。

## 来源与取舍

**A：** `od2_ble@fb06f62c65bd9db47009582a2109f3d6096281be`。**B：** `esp32-desk-esp-idf-c@f84945a84acf4b4563c9e45189e440a2a2231a5a`。以下出处写的是源提交中的路径，**不保证迁移后的仓库仍有同名目录**。按这两个 Git 树统计：A 的 `docs/` 有 19 个跟踪文件，另有分散的模块 README、schema 和状态记录；B 的 `docs/` 有 115 个跟踪文件，包括历史设计、图、原理图及手册，不能整目录照搬。

| 来源（源树内路径） | 取舍 | 本仓如何使用，哪些内容不继承 |
|---|---|---|
| A `proto/desk_ble_v1.proto`、`protocol/desk_ble/README.md`、`applications/od2_ble/README.md`、`protocol/ble_mesh_protocol/README.md` | 保留 schema、传输和产品契约 | BLE 帧分片/重组、会话、受理/终态关联、Mesh 七字节载荷、来源去环、解绑/地址独立。A 的旧 README 提及 6.0.1 的供应商库，**不是当前 6.0.3 工具链的安装指令**；不替换已安装 SDK |
| A `docs/protocol/od2_binary_protocol_v2.zh.md`、`applications/od2_serial_protocol/README.md`、`applications/od2_console/README.md` | 保留工装协议与命令口区别 | 继承完整 D2 布局、人机文本终端和可选工装的互斥/启用条件；B 已裁掉的调试协议不能成为删除 A 工装的依据 |
| A `applications/od2_control/`、`desk_service/`、`keyboard_service/`、`follow_service/`、`hand_controller/`、`tof_service/` 内的 README | 迁移业务描述，不继承旧任务/路径图 | 档位两轴动作、到位和接管、跟随状态、按键与采样；对照动作代码和当前搭建状态记录到功能目录 |
| A `applications/od2_AppStored/README.md`、`applications/od2_config_store/README.md` 与分区表 | 保留存储语义 | 按版本读取、已有偏好/用户修改位的含义、故障和恢复边界；不能改用 B 的 NVS 布局 |
| A `drivers/od2_m0603/README.md`、`drivers/od2_jcb35n/README.md`、`docs/压力膜/防撞逻辑说明.md` | 保留驱动细节，并标出历史误导 | M0603 GPIO41 原点、225 mm 正常目标和 230 mm 结构边界分开；旧电流 ADC 描述不能覆盖现行 GPIO16 压力膜 A、母线电流来自 UART。新膜说明指出旧膜 PDF 不是现行电气标定依据 |
| A `State/current.md`、`State/pitfalls.md` | 来源保留，作为回归向量 | 如起步停滞宽限和直连广播占用故障。历史“已实机验证”必须带源版本；复用测试场景，不迁移“通过”结论。用户工作树日志不作为发布物 |
| A `applications/od2_sys_notify/README.md`、各层旧 README、`docs/CODING_STANDARD.md` | 旧设计来源，**非新规范依据** | 动态订阅、请求/响应及定时路由说明不能证明新控制链采用它们；旧 OA 样式不与 B 规范并行。以目标实现和根格式配置为准 |
| B `docs/architecture/ARCHITECTURE.zh.md`、`flow_index.zh.md`、`static_execution_pool_v2.zh.md` | 提炼后纳入本仓架构文档 | 采用单写者、静态路由、固定所有者、快慢隔离、输入/结果/快照区分；不默认照搬“五任务十路由”、周期、RAM 或 B 产品名 |
| B `docs/architecture/contract_lifecycle_validation.zh.md`、`docs/development/ble_mesh_acceptance.zh.md` | 提炼后纳入本仓验收矩阵 | 拆开受理与完成、协议与状态投影、会话租约与迟到回调；Mesh 区分接收/入队/本地完成/远端完成。剔除旧 MQTT/HA、AW93307、B 的物理键和速度默认值 |
| A `.gitlab-ci.yml` | 不继承旧 tag 自动发布 | 目标仅可手动运行 Windows Runner 的 ESP-IDF 6.0.3 `check` 与 `host`，无发布或上传。本次只做本地验证，未触发 CI。 |
| B `docs/development/coding_style.md`、`.clang-format` | 选作新仓编码和格式规范 | 完整风格规则见[编码风格](development/coding_style.md)，实际自动排版以根 `.clang-format` 为准。迁移工具应发现本仓的自有 C/H、排除冻结第三方和生成物，不靠复制 B 的目录白名单通过 |
| B `docs/requirement/基于代码实现的功能需求文档.zh.md`、`docs/architecture/board_pins.zh.md` | 仅借用清单组织方法 | 本仓用 A 的触发方式、引脚、门禁、反馈与范围重新编目；B 自有板配置、历史 HA 波形及旧硬件不作依据 |
| B Platform/OSAL/IPC、日志、Storage、BLE OTA 适配 | 复用实际基础接口；OD2 扩展有界队列、通知、能力堆与原始存储类型 | [平台适配契约](ARCHITECTURE.md)描述当前边界；保留 A 的数据布局、模型/消息、保护与执行拓扑，不把 B 底层实现等同于 B 产品行为 |
| B `docs/protocol/ota.zh.md`、部分 `docs/integration/`、`docs/analysis/`、`docs/design/` 与 `docs/superpowers/` | 不导入旧设计树 | 旧 MQTT/Zenoh/HA、旧多电机/键盘/点云、历史迁移与拟议方案不是本固件现行能力。BLE OTA 需按 A 的实际 GATT 消息及 SDK 状态验证，不从旧 NovOS 流程推断 |

## 外部资料：去重，不偷换料号

[板卡](reference/hardware/board/) · [桌面控制盒](reference/hardware/desk/) · [小桌板电机](reference/hardware/tray_motor/) · [手控器](reference/hardware/handset/) · [测距](reference/hardware/tof/) · [压力膜](reference/hardware/pressure/)。按设备找原件；协议与参数先对照当前硬件版本及生产源码，不能仅按文件名选型。

以下四组用两个 Git 基线对应的文件核对了 **完整 SHA-256**；表中只显示前 16 位供人工检索。本仓保留 A 原件即可，不在 B 目录名下再放一份。

| A 原件（本仓保留） | B 对照源 | SHA-256 前缀 |
|---|---|---|
| [OD2主控板(1).pdf](<reference/hardware/board/OD2主控板(1).pdf>) | `docs/datasheets/hardware/OD2主控板.pdf` | `8860C5F12A2D5A98` |
| [GP2AP04VT00F_Specification_V05.pdf](<reference/hardware/tof/GP2AP04VT00F_Specification_V05.pdf>) | `docs/datasheets/TOF/GP2AP04VT00F_Specification_V05.pdf` | `63E39DE6A3D7249F` |
| [JCB35N系列升降桌控制器 外部通讯协议 3级 V1.6.pdf](<reference/hardware/desk/JCB35N系列升降桌控制器 外部通讯协议 3级 V1.6.pdf>) | `docs/datasheets/JCB35N/` 内同名文件 | `E5CD9CF534B2419F` |
| [C427456_数码管驱动_GN1650_规格书_数码管驱动_GN1650_中文规格书 (1).PDF](<reference/hardware/handset/C427456_数码管驱动_GN1650_规格书_数码管驱动_GN1650_中文规格书 (1).PDF>) | `docs/datasheets/key/` 内同名文件 | `99E92C85DB4CFE63` |

A 另保留清闲定制 JCB35N 协议、TOF 软件/用户手册及接线图。**电机资料不等价：**A 的参数表/规格书名含 `235`，B 的规格书名含 `223`，而 A 代码组件使用 M0603B223 名称。文档名不是 BOM 或实物铭牌；不能据此变更 UART 参数、控制环、碰撞阈值或标定。要认定某份为量产料号的真源，应补板卡/电机版本、料号和硬件负责人确认，现阶段保留差异。

供应商资料、第三方源文件及随附声明保留原出处；引用不产生新的再分发授权。本仓不从外网补取手册，不导入个人日志、现场设备身份、Flash dump 或密钥。本表只说明“这个文档适合回答什么”，不替代料号确认、固件编译或实机记录。
