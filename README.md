# OD2 新工程

本工程基于 ESP-IDF 6.x，按 `main -> applications -> drivers/protocol -> platform` 分层。

硬件拓扑配置集中在 `features.cmake`。当前 `CONFIG_APP_TOF_SENSOR_COUNT=1`，允许按实际安装调整到 2 或 3。

## 已实现模块

- JCB35N 升降桌驱动与应用状态机。
- M0603B223 驱动复用、高频通信任务、最新值邮箱和组合根键盘驱动注册。
- 应用层小桌板组件统一命名为 `od2_keyboard`，不包含具体型号或 `motor` 标识。
- 桌面、键盘和档位动作采用“受理回执 + 执行终态事件”，动作失败后仍允许 adapter 继续下发新的控制命令。
- GPIO41 机械限位回零、225 mm 正常外伸上限、230 mm 外伸堵转上限。
- GP2AP04VT TOF 支持 1～3 槽，当前配置 1 槽，并保留桌高变化随动状态机。
- BLE 直连 Protobuf 与 BLE Mesh 共用 NimBLE Host，支持同时启动。
- BLE OTA、NVS 四档参数持久化。
- USB Serial/JTAG 文本调试终端。
- GN1650 三数码管和六按键手控器，三数码管按变精度显示桌高（不足 100 cm 显示 0.1 cm）；升+降长按 3 秒切换本地童锁。
- 压力膜双路防撞：GPIO16/GPIO15 采集、空载基准、越限急停和桌面回升；GPIO16 固定用作压力膜 A 路，M0603 电机电流全部来自串口反馈解析。
- 组件初始化失败降级、日志记录和 OS 错误事件上报。
- 采用 `od2_sys_notify` 固定消息池和组件自有队列，订阅回调在订阅组件任务中执行。

## 构建

```powershell
idf.py set-target esp32s3
idf.py build
```

`idf.py build` 或 VS Code ESP-IDF 插件的“编译”按钮完成后，会自动生成可直接从 `0x0` 烧录的完整镜像 `build/factory.bin`。

使用 Flash Download Tool 时只需选择该文件并填写地址 `0x0`，芯片选择 `ESP32-S3`，接口选择 `UART`，Flash 参数为 `80MHz`、`DIO`、`8MB`。

按项目规则，编译、烧录和串口监视由使用者执行。

## USB 调试命令

USB Serial/JTAG 终端提供 `od2_console >` 提示符、字符回显和退格，命令需以 `CR`、`LF` 或 `CRLF` 结束。

```text
help
status
version
reboot
height <630..1221>
desk stop
desk gear run <1..4>
desk gear save <1..4>
keyboard <0..230>
keyboard stop
keyboard follow on
keyboard follow off
keyboard stall-level <1..3>
keyboard stall-current <1..32767>
pressure level <1..3>
pressure calibrate a
pressure calibrate b
mesh reset
```

普通小桌板目标虽可输入到 230 mm，物理控制目标最高为 225 mm；用户显式输入 `keyboard 0` 才会执行物理回零。230 mm 只由外伸堵转事件认定为结构极限。

`mesh reset` 只执行当前节点的 BLE Mesh 本地退网，清除 Mesh 网络密钥、AppKey、节点地址和模型绑定，不清直连 BLE 配对及业务 NVS。

每个应用、驱动、平台和协议模块均维护独立 `README.md`，记录职责、接口、资源、线程安全和验证要求。

`partitions.csv` 为 8 MiB Flash 固定布局：NVS 448 KiB，`app0/app1` 各 3.75 MiB，二者按 64 KiB 对齐，支持 BLE OTA 双分区回滚。
