# refactor-od · OD2 桌控固件

面向 OD2 新板的 ESP32-S3 / ESP-IDF **6.0.3** C 固件。产品来自 `od2_ble`：保留 JCB35N 升降、M0603 小桌板独立通信、双轴档位/随动、GN1650 手控器、GP2AP04VT、双路压力膜、BLE Direct/Mesh/OTA 和 USB 诊断。架构采用单写者、事件驱动的分层控制；**不是另一款桌控 B 的固件或 OTA 兼容包**。

默认六个应用工作者：M0603 link、Control、TOF、USB 诊断独立，快共享池 `od2_fast` 推进手控和 BLE Direct，慢共享池 `od2_bg` 推进 OTA/Mesh/偏好。没有通用 broker 中转线程：固定类型路由和独立 owner 保留命令、受理、终态与通知语义。NimBLE Host 仍是 SDK 自有线程；D2 开启不额外创建线程。

## 阅读顺序

| 文档 | 回答的问题 |
|---|---|
| [架构与通信契约](docs/ARCHITECTURE.md) | 哪一层/线程拥有数据，命令、受理与实际完成怎样区分 |
| [详细功能目录](docs/FUNCTIONS.md) | 每项功能的入口、条件、结果与兼容边界 |
| [资源登记表](docs/RESOURCES.md) | 芯片、引脚、分区/NVS、任务栈、缓冲与队列分别由谁使用 |
| [文档来源与硬件资料索引](docs/DOCUMENTATION.md) | A/B 哪些资料仍适用，哪些是旧构型、重复手册或待确认料号 |
| [验收矩阵](docs/VERIFICATION.md) | 哪些能在主机验证，哪些必须上板，怎样测并发尾延迟和栈/堆余量 |
| [B 同源编码规范](docs/development/coding_style.md) | 自有 C/H 的命名、注释和格式；排版以 [.clang-format](.clang-format) 为准 |

## 构建与核查

Windows 在仓库根目录运行；使用已经安装的 ESP-IDF 6.0.3 工具链，不改动其安装文件：

```powershell
.\tools\windows\dev.cmd -IdfVer 6.0.3 check
.\tools\windows\dev.cmd host
```

`check` 针对本仓运行静态、格式与固件构建检查；`host` 运行八套真实 C 路径的主机边界检查，两者均不烧录、不监视串口或驱动实物。GitLab CI 仅手动验证，不发布；本次未触发。环境、单项入口和参数见[开发与交付门禁](docs/development/BUILD.md)及 [dev.ps1](tools/windows/dev.ps1)。`build/od2_new.bin` 是应用分区镜像，`build/factory.bin` 是包含多个区域的合并镜像，两者不可互换，也不能拿 B 的镜像交叉升级。布局见 [partitions.csv](partitions.csv)。

## 代码入口

从 [main/app_main.c](main/app_main.c) 看启动和降级，从 [Control](components/core/od2_control/) 看业务仲裁，从 [Exchange](components/exchange/od2_exchange/) 看固定路由与背压，从 [Driver](components/driver/) 看器件私有协议。BLE 的 [SDK/Host](components/network/od2_ble_host/) 与[产品接入](components/access/od2_ble/)分开，USB [诊断命令](components/access/od2_diagnostics/)不属于 Control。运行时 BLE 编解码见 [desk_ble](components/network/desk_ble/)，线上字段定义见 [schema](proto/desk_ble_v1.proto)。USB 默认文本终端，可选 D2 与文本共用同一诊断线程，接口和状态/错误布局见 [D2 协议](docs/protocol/od2_binary_protocol_v2.zh.md)。执行器及其固定成员见 [运行时](components/runtime/od2_work_pool/)。

当前产品默认一路 TOF，配置见 [features.cmake](features.cmake)；小桌板普通命令上限 225 mm 与机械结构 230 mm 端值不可混用。编译通过不等于运动保护、回滚和射频并发已经本机实测。
