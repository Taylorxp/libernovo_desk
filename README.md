# refactor-od · OD2 桌控固件

面向 OD2 新板的 ESP32-S3 / ESP-IDF **6.0.3** C 固件。产品来自 `od2_ble`：保留 JCB35N 升降、M0603 小桌板独立通信、双轴档位/随动、GN1650 手控器、GP2AP04VT、双路压力膜、BLE Direct/Mesh/OTA 和 USB 诊断。架构采用单写者、事件驱动的分层控制；**不是另一款桌控 B 的固件或 OTA 兼容包**。

默认六个应用工作者：M0603 link、Control、TOF、USB 诊断独立，快共享池 `app_fast` 推进手控和 BLE Direct，慢共享池 `app_bg` 推进 OTA/Mesh/偏好/电机配置写。没有通用 broker 中转线程：固定类型路由和独立 owner 保留命令、受理、终态与通知语义。NimBLE Host 仍是 SDK 自有线程；D2 开启不额外创建线程。六个应用任务的名字、入口、优先级、静态栈/TCB 和句柄由 [Tasks 单表](components/application/tasks/src/core/app_task_table.c)定义；Tasks 是实际创建、循环、唤醒、健康检查和回收的唯一所有者，设备与接入只提供资源生命周期和单步业务。

底层吸收 B 的可移植接口：[Platform](components/middleware/platform/)、[OSAL](components/middleware/osal/)、[IPC](components/middleware/ipc/)、[日志](components/middleware/logging/)、[存储](components/middleware/storage/)和[网络端口](components/services/network/)。它们隔离平台机制，但不改 OD2 产品命令或迁移已有 NVS 值；硬件驱动和 SDK 后端仍需针对目标芯片实现。

## 阅读顺序

| 文档 | 回答的问题 |
|---|---|
| [架构与模块所有权](docs/ARCHITECTURE.md) · [HTML](docs/architecture.html) | 哪一层/线程拥有数据，任务如何组织 |
| [通信机制与运行契约](docs/COMMUNICATION.md) · [HTML](docs/communication.html) | 固定路由、回执、采样、执行组及排查；含 SVG 动图 |
| [功能流与现场排障索引](docs/FLOW_INDEX.md) | 新增/修改功能、症状定位、五类诊断及Host验收 |
| [详细功能目录](docs/FUNCTIONS.md) | 每项功能的入口、条件、结果与兼容边界 |
| [资源登记表](docs/RESOURCES.md) | 芯片、引脚、分区/NVS、任务栈、缓冲与队列分别由谁使用 |
| [文档来源与硬件资料索引](docs/DOCUMENTATION.md) | A/B 哪些资料仍适用，哪些是旧构型、重复手册或待确认料号 |
| [验收矩阵](docs/VERIFICATION.md) | 哪些能在主机验证，哪些必须上板，怎样测并发尾延迟和栈/堆余量 |
| [职责命名空间与产品身份边界](docs/development/module_naming.md) | 新文件、公开符号、任务名及兼容保留项 |
| [静态状态与所有权](docs/development/static_state_ownership.md) | 逐模块上下文分组、原子/锁、初值及对象数量门禁 |
| [反过度设计专项](docs/development/lean_audit.md) | 证据驱动精简、保留的边界及量化验收 |
| [B 同源编码规范](docs/development/coding_style.md) | 自有 C/H 的命名、注释和格式；排版以 [.clang-format](.clang-format) 为准 |

## 构建与核查

Windows 在仓库根目录运行；使用已经安装的 ESP-IDF 6.0.3 工具链，不改动其安装文件：

```powershell
.\tools\windows\dev.cmd -IdfVer 6.0.3 check
.\tools\windows\dev.cmd host
```

`check` 针对本仓运行静态、格式与固件构建检查；`host` 运行主机回归（本轮 37 套），包含真实 C 路径和无 SDK 的上层编译门禁，两者均不烧录、不监视串口或驱动实物。GitLab CI 仅手动验证，不发布；本次未触发。环境、单项入口和参数见[开发与交付门禁](docs/development/BUILD.md)及 [dev.ps1](tools/windows/dev.ps1)。`build/od2_new.bin` 是应用分区镜像，`build/factory.bin` 是包含多个区域的合并镜像，两者不可互换，也不能拿 B 的镜像交叉升级。布局见 [partitions.csv](partitions.csv)。

## 代码入口

[main/app_main.c](main/app_main.c) 是固件入口，[main/app_startup.c](main/app_startup.c) 装配产品；[架构文档 §2](docs/ARCHITECTURE.md) 是代码目录的责任表。常用入口：

- 追一条按键或远端命令：[接入](components/application/access/) → [固定路由](components/application/exchange/) → [控制仲裁](components/application/core/) → [领域动作](components/application/domain_services/)。
- 查电机帧或传感器：[器件驱动](components/drivers/)；JCB35N、M0603 的私有协议随各自驱动维护，不在通用中间件。
- 查 BLE 字节与会话：[schema](proto/desk_ble_v1.proto) → [DeskMessage 编解码](components/middleware/desk_ble_protocol/) → [产品映射](components/application/access/ble/)；[网络服务](components/services/network/)拥有 Host、Mesh 原生模型及 OTA 分区/摘要操作。查 USB 工装见 [D2 协议](docs/protocol/od2_binary_protocol_v2.zh.md)。
- 查线程：[任务和共享执行组](components/application/tasks/)；查引脚、栈和槽位见[资源登记表](docs/RESOURCES.md)。

当前产品默认一路 TOF，配置见 [features.cmake](features.cmake)；小桌板普通命令上限 225 mm 与机械结构 230 mm 端值不可混用。编译通过不等于运动保护、回滚和射频并发已经本机实测。
