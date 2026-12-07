我在做什么？[目标]
在 `E:\Code\OD2_NEW` 创建 OD2 全新分层固件，保留现有硬件、BLE、Mesh、TOF、随动、手控器和 OTA 功能。

当前进度？[位置]
已完成工程骨架、平台层、复用协议、M0603/JCB/TOF/GN1650 驱动、键盘驱动注册、OD2 系统通知、桌面/小桌板/随动状态机、USB 终端、BLE 直连、OTA、AppStored 参数持久化、全模块 README，以及与 `novos-adapter-desk-c` 的状态和动作协议对齐；BLE Mesh 默认关闭，并发稳定性待另行验证。

下一步？[行动]
编译烧录默认直连固件后，在 Windows 实机联调当前 BLE adapter 与 OD2 固件。重点验证连接稳定性、状态 `state_ready`、高度/小桌板/档位/取消/失败后续命令、BLE OTA、动态 ATT MTU 分片、M0603 冷启动与软件重启回零、10 rpm 回退速度、位置解卷精度和 3000 mA 外伸堵转判据。

已完成：[列表]
- 建立 `main -> applications -> drivers/protocol -> platform` 分层。
- 删除功能宏开关，仅保留 TOF 硬件拓扑数量宏；跟随与联动仍由运行时命令开启。
- M0603 具体适配移入 `main` 组合根，应用层通过 `od2_keyboard_start()` 在初始化时接收注册驱动。
- 实现 225/230 mm 双边界及 GPIO41 物理回零状态机。
- 实现 BLE OTA、状态快照和组件故障上报。
- 实现 GN1650 六按键和三数码管手控器，保留方向控制、童锁、冲突处理和 SW3～SW6 预留入口。
- 实现 BLE 直连与 Mesh 共用 NimBLE Host、GAP 名称和广播实例规划。
- 实现键盘驱动注册替换、档位持久化、速度持久化和初始化失败降级。
- 修正 8 MiB 分区表，NVS 位于 0x9000，双 OTA 分区按 64 KiB 对齐并恰好占满 Flash。
- BLE 打开 BLE 5.0、扩展广播和 Mesh 多实例配置，Mesh 档位事件已接入广播发送。
- 距离跟随与升降联动拆为独立开关；当前手控器 SW5 跟随和 SW6 自定义均为预留空实现。
- 档位联动改为长行程先回零、桌面稳定后恢复小桌板目标；联动桌面动作前先收到 150 mm 安全端。
- M0603 驱动快照与产品状态解耦，普通目标上限由注册驱动元数据提供。
- 删除应用层 `od2_motor_api` 和 `od2_motor_m0603`，小桌板组件统一命名为 `od2_keyboard`，应用源码中不再出现具体型号或 `motor` 标识。
- `od2_preferences` 改名为 `od2_AppStored`，接口和 NVS 数据保持兼容。
- AppStored 修复独立键盘速度键被旧档位 blob 覆盖的问题。
- 恢复 `CONFIG_APP_TOF_SENSOR_COUNT`，`features.cmake` 当前配置为 1；驱动单 TOF 时直接使用 0x29。
- TOF 服务和跟随逻辑改为使用实际槽数，单 TOF 联动使用 `slot[0]`。
- 桌面、键盘和档位动作增加受理与执行终态分离，阻挡/故障/超时/替代会上报带原请求标识的失败事件。
- 桌面和键盘故障不再永久拒绝后续位置命令；安全方向限制仍保留。
- 手动控制期间暂时挂起自动跟随，避免随动覆盖 adapter 新指令。
- GN1650 按规格书实现 16 位命令、9 位 ACK/NACK、先写显示 RAM 后开显示，三数码管固定显示桌高。
- 手控器 SW1/SW2 控制桌面升/降，SW3～SW6 按坐姿/站姿/跟随/自定义保留空实现入口和 TODO。
- 每个 `main`、应用、驱动、平台和协议模块均增加独立 `README.md`。
- BLE LegacyObject 状态补齐 `desk_motion`、目标高度、桌面/小桌板故障、运动文字、档位数组和 `gear_action` 状态。
- 高度和小桌板 Action 下发携带 `action_id`，执行终态通过 `related_request_id` 关联回 adapter Action。
- 档位支持 `gear_request_id`、`gear_cancel_request_id` 和 `running/succeeded/failed/canceled` 状态机。
- ATT MTU 最小声明改为 160，发送分片按实际协商 MTU 动态计算。
- adapter 增加 8 项有界设备事件队列，约增加 3.1 KiB 堆内存；失败只报告一次，并在同轴停稳后释放运动通道。
- adapter 高度上限统一为 1221 mm，小桌板正常 Action 上限统一为 225 mm。
- 用户明确授权后已执行 ESP-IDF 6.0.1 构建，`build/od2_new.bin` 生成成功，应用分区剩余 82%。
- 固件修复 FreeRTOS 头文件顺序、浮点枚举、BLE Mesh const 限定、USB Serial/JTAG 依赖和协议变量重名等编译问题。
- `novos-adapter-desk-c` 的 BLE 主程序、WinRT bridge 和全量单元测试已构建/运行通过。
- adapter 已适配当前 C SDK 的 `novos_file_config_prepare()`、`novos_zenohc_open_from_env()` 和 SDK 日志接口，保留原 `desk-ble.conf` 配置语义。
- 默认构建已接入 `merge-bin`，VS Code ESP-IDF 插件编译后自动生成可从 `0x0` 烧录的 `build/factory.bin`。
- BLE 5.0 Mesh 启动前已注册 Provisioning/Proxy GATT 服务，修复 `bt_mesh_gatt_init` 断言重启，保留直连与 Mesh 共用 NimBLE Host。
- USB 调试终端已按 `OA_RC_P0.5/debug_console` 改为通用命令注册架构，补齐提示符、字符回显、退格、动态帮助和按行输出；业务命令由 `od2_control` 注册。
- 事件通信已从单体 `od2_event_bus` 迁移到适配后的 `od2_sys_notify`，控制、BLE 和 Mesh 使用各自静态队列，并在自身任务上下文处理回调。
- 启动入口继续保持组件失败只记录和上报后继续；新工程未使用旧 `libernovo-desk` 的失败永久阻塞流程。
- `od2_sys_notify` 迁移和启动降级改造已通过 ESP-IDF 6.0.1 完整构建，生成 `build/od2_new.bin` 和可从 `0x0` 烧录的 `build/factory.bin`。
- BLE 直连广播已恢复旧工程布局：主广播携带服务 UUID，scan response 携带 `OD_xxxxxx` 名称；ESP-IDF 完整构建通过。
- 移除 USB 调试终端的 `?` 帮助别名；输入 `?` 现在仅报告未知命令，不再输出帮助列表。
- M0603 供电桥初始化调整为释放 `nRESET/nSLEEP` 后再检查 `nFAULT`，修复软件重启时驱动可能在 1 ms 内直接启动失败的问题；尚未实机验证。
- M0603 驱动补回旧项目的单圈位置解卷、增量合理性检查、反馈跳变后重新回零、GPIO41 限位 50 ms 去抖和限位停稳重试。
- M0603 上电回退速度由 40 rpm 调整为 10 rpm，回零总超时调整为 25 s；键盘应用在原点未确认时每秒重试回零，直到完成、故障或驱动超时；尚未实机验证。
- 新增 `CONFIG_APP_ENABLE_BLE_MESH` 构建开关并默认关闭，规避 ESP-IDF 6.0.1 控制器在直连连接与 Mesh 扫描并发时的 `sch_arb.c` 断言；直连 GATT 路径保持不变。
