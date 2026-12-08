我在做什么？[目标]
在 `E:\Code\OD2_NEW` 创建 OD2 全新分层固件，保留现有硬件、BLE、Mesh、TOF、随动、手控器和 OTA 功能。

## GN1650 键码与手动升降续发修复（2026-12-08，已修改待验证）

- 按手控器原理图修正原始键码：`0x5F` 映射 SW2 下降，`0x4F` 映射 SW3 坐姿，`0x67` 映射 SW4 站姿，`0x7F` 表示实际可识别的 SW1+SW3。
- 桌面服务在手动上升或下降期间每 200 ms 续发方向命令，松开后由停止命令退出续发；续发失败时急停并进入故障态。
- 当前键盘矩阵无法同时上报独立连接的 SW1/SW2，原升+降长按童锁手势需重新定义。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## M0603 新版模式握手、双向手推助力与串口诊断（2026-12-08，已修改待验证）

- 上电 ID 设置完成后先使能电机并切换速度环，立即请求回零；限位触发、停稳并确认原点后切换电流环。
- 电流环按参考驱动改为速度符号决定 Iq 方向：速度大于 0 输出 `+1200`，小于 0 输出 `-1200`，速度为 0 输出 0；位置超出 `0～225 mm` 或速度超过 80 rpm 时关闭助力，速度回落到 80 rpm 及以下恢复。
- 回零限位处允许 120 ms、最多 3 次的向外释放脉冲；限位释放后抑制 400 ms，再按速度方向恢复双向助力。
- 目标位置、档位、随动和再次回零在发出运动控制前确认速度环与电机使能，行程结束后回到电流环。
- 速度环和电流环下都保持 20 ms 位置查询；电流环控制反馈读取速度和位置，速度环交替读取 Iq 和母线电流。
- 增加完整电机 TX/RX HEX 日志和逐帧参数日志，默认开启；USB 命令 `motorlog on|off` 控制原始帧日志。
- 回零完成后低频只读查询 8 个速度段 P/I 参数并打印实际值；`motorpid show/set/reset` 支持用户显式分段调参和恢复默认。
- ESP32 NVS 维护完整 M0603 参数表，包含速度环 8 段 P/I、手推电流、限位释放电流、保护电流和加速度；上电初始化时逐项下发速度环 PI。
- 小桌板默认移动速度为 40 rpm，adapter 可修改为 1～210 rpm；位置、档位和随动共用该速度上限，回零速度为 40 rpm。
- adapter 可分别修改 JCB35N 的 `desk_speed_limit` 和 `desk_run_speed`，两项速度 Type 原值均保存到 ESP32 NVS 并在启动时恢复。
- `motorpid`、`motorcfg` 支持中文提示和即时修改，`motorsave` 将完整参数表保存到 ESP32 NVS；电机自身 Flash 保存指令不作为常规参数源。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## GN1650 与 M0603 回零/档位修复（2026-12-07，已修改待验证）

- GN1650 按 `codex/my-refactor-modular-architecture` 和原理图恢复 `DIO=GPIO5、CLK=GPIO6`、60 ms 复位、四位 RAM 清屏、旧工程两线时序及六键原始码映射。
- 上电时 GPIO41 已触发限位时只做稳定确认并建立原点，不再向外释放 5 mm。
- `MOTOR_HOMING_DONE` 收到新的回零请求时重新进入回零流程，修复需要重新回零的档位 1、3、4 以及串口档位命令。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## Windows 重复配对恢复（2026-12-07，已修改待验证）

- `od2_ble` 增加 `BLE_GAP_EVENT_REPEAT_PAIRING` 处理，清除设备端与当前连接冲突的旧 bond 并返回重试配对。
- 仅接受保持 bonding 且密钥长度、Secure Connections 和认证等级不降低的新配对。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## M0603 目标停稳判定优化（2026-12-07，已修改待验证）

- 正常位置目标进入 ±1 mm 容差后立即停止位置控制并发送零速命令。
- 新增 `settling` 状态；位置持续处于目标容差内 300 ms 且零速命令已成功入队后才清除对外 `moving`。
- 停车确认不再使用可能长期滞留的 `speed_raw`；零速命令未入队时每 300 ms 重试。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## BLE 目标高度有效性上报（2026-12-07，已修改待验证）

- 新增 `od2_desk_snapshot_t.target_valid`，仅在桌面显式定高命令成功受理后置为有效。
- BLE LegacyObject 在 `target_valid=false` 时上报 `desk_target_height_mm:null`，避免空闲初始值 0 被 adapter 判为非法目标。
- 串口 `status` 增加 `target_valid` 字段，便于区分“无目标”和真实目标高度。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

当前进度？[位置]
已完成工程骨架、平台层、复用协议、M0603/JCB/TOF/GN1650 驱动、键盘驱动注册、OD2 系统通知、桌面/小桌板/随动状态机、USB 终端、BLE 直连、OTA、AppStored 参数持久化、全模块 README，以及与 `novos-adapter-desk-c` 的状态和动作协议对齐；BLE Mesh 默认关闭，并发稳定性待另行验证。

下一步？[行动]
编译烧录默认直连固件后，在 Windows 实机联调当前 BLE adapter 与 OD2 固件。重点验证连接稳定性、状态 `state_ready`、高度/小桌板/档位/取消/失败后续命令、BLE OTA、动态 ATT MTU 分片、M0603 冷启动与软件重启回零、40 rpm 回零、adapter 动态速度、位置解卷精度、速度环旋转限位、电流环双向手推、`+1200/-1200` 方向映射和 3000 mA 外伸堵转判据。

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
- TOF 有效距离改为首次出现或变化达到 1 mm 时打印；无目标、无效状态和量程外帧静默，I2C 通信失败仍按每秒限频告警。
- 随动在目标重新捕获后立即允许第一次伸出，并将远距离触发改为 100 mm 启动、90 mm 取消的回差。
- M0603 速度环控制帧加速度由默认 `0` 改为 `6 ms/rpm`。
