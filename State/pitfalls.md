# 防踩坑记录

## 问题1：文档中的行程和回零描述不能直接覆盖驱动代码
- 现象：部分文档对 M0603B223 行程、位置范围和回零描述与旧驱动实现不一致。
- 原因：产品规则和文档迭代不同步。
- 解决：协议、回零和位置换算以旧驱动代码为准；产品层另行限制正常外伸 225 mm，结构极限 230 mm 仅由外伸堵转认定。
- 证据：旧驱动使用 114 mm/圈、32768 刻度/圈和 GPIO41 低有效限位流程。
- 状态：✅
- 遗留风险：3000 mA 堵转电流和 500 ms 确认时间仍需实机标定。

## 问题2：BLE 直连与 Mesh 不能各自初始化 NimBLE
- 现象：旧工程按编译分支运行直连或 Mesh，不能直接满足并发要求。
- 原因：重复 Host、GAP 和广播生命周期会冲突；共享 Host 并发还会触发 ESP-IDF 控制器 `sch_arb.c 517` 断言。
- 解决：由 `od2_ble` 唯一管理 NimBLE Host、GAP 名称和主可连接广播；默认通过 `CONFIG_APP_ENABLE_BLE_MESH=OFF` 只启动直连，Mesh 入口保留但默认不执行。
- 证据：`oc2_esp` 当前稳定构建同样默认 `OC2_BLE_GATT_ONLY=ON`，其双模式文档记录过相同断言。
- 状态：✅ 默认直连模式已实施，待编译和实机验证；🟡 Mesh 双模式未验证。
- 遗留风险：确需并发时必须替换包含上游控制器修复的版本，或设计直连连接期间暂停 Mesh 扫描的互斥策略。

## 问题3：GN1650 接口名称容易误认为标准 I2C
- 现象：主板 J11 网络名为 `IIC0_CLK/IIC0_DIO`，手控器芯片为 GN1650。
- 原因：GN1650 使用自定义两线同步协议，不遵循标准 I2C 地址和 ACK 语义。
- 解决：GPIO5/6 采用位时序驱动，不使用 ESP-IDF I2C master。
- 证据：手控器原理图和 GN1650 通信端口说明。
- 状态：✅
- 遗留风险：键值命令、段码极性和 ACK 时序仍需实机确认。

## 问题4：双 OTA 分区表不能从 0x2000 开始
- 现象：初始分区表把 `otadata` 放在 0x2000，会覆盖引导器或分区表保留区域。
- 原因：只按容量相加，没有考虑 ESP32-S3 启动器和默认分区表偏移。
- 解决：从 0x9000 开始放置 448 KiB NVS，`app0/app1` 分别对齐到 0x80000 和 0x440000，各 0x3C0000，表尾正好到 0x800000。
- 证据：静态计算总长度为 8 MiB，两个应用分区保持 64 KiB 对齐。
- 状态：✅
- 遗留风险：首次切换新分区表时必须同时烧录 bootloader、分区表和完整固件。

## 问题5：驱动快照反向依赖应用契约
- 现象：M0603 驱动初始直接返回 `od2_tray_snapshot_t`，并通过 CMake 依赖 `od2_contracts`。
- 原因：把产品状态枚举放到了驱动边界。
- 解决：驱动返回 `od2_m0603_snapshot_t`，由 `main/od2_m0603_driver_adapter.c` 在组合根转换为应用快照；目标上限读取注册驱动元数据。
- 证据：`drivers/od2_m0603/CMakeLists.txt` 不依赖应用契约，应用层不含具体型号。
- 状态：✅
- 遗留风险：更换电机后仍须按实际驱动能力配置普通上限和结构极限。

## 问题6：数码管不能常驻显示调试信息
- 现象：初版按故障、档位、进度和托盘位置切换三数码管内容。
- 原因：把调试提示和桌高显示混在一起。
- 解决：三数码管固定显示桌高厘米值，只有高度无效时显示 `---`。
- 证据：`od2_hand_controller` 显示函数只读取桌面高度快照。
- 状态：✅
- 遗留风险：显示刷新频率、段码极性和三位数字排列需实机确认。

## 问题7：OTA 镜像不能依赖 App 连接后才确认
- 现象：初版仅在 BLE 状态发送成功后标记镜像有效，升级后未连接 App 的设备可能在下次重启被回滚。
- 原因：把镜像健康确认绑定到了可选通信路径。
- 解决：新增公开确认入口，主程序在核心组件启动完成后主动标记运行镜像有效；BLE 状态路径保留幂等确认。
- 证据：`app_main` 在启动完成前调用 `od2_ble_confirm_running_image()`。
- 状态：✅
- 遗留风险：当前确认条件为运行应用完成组合根启动，后续如增加关键自检应纳入确认门禁。

## 问题8：距离跟随和升降联动被错误合并
- 现象：初版收到 `keyboard_follow_mode` 时同时修改跟随和联动开关，远程单独控制一项会破坏另一项。
- 原因：未保留旧产品的双开关语义。
- 解决：应用层分别保存两个开关；远端和串口分别控制，手控器 SW5 当前保留跟随空实现入口。
- 证据：`execute_follow_command()` 对 `OD2_SOURCE_HAND_CONTROLLER` 与其他来源采用不同组合逻辑。
- 状态：✅
- 遗留风险：SW5 接入跟随控制后，实机需覆盖本地开关、远程单独开关和断线后的状态一致性。

## 问题9：TOF 数量不能硬编码为 3
- 现象：当前硬件只安装一颗 TOF，但驱动、采样服务和跟随逻辑曾固定遍历三槽，联动还固定使用中间槽。
- 原因：把旧工程三 TOF 配置误当成当前硬件事实。
- 解决：恢复 `CONFIG_APP_TOF_SENSOR_COUNT` 并在 `features.cmake` 配置为 1；驱动单槽不启用菊花链；服务和跟随按实际槽数遍历，联动单槽使用 `slot[0]`。
- 证据：`drv_gp2ap04vt_sensor_cnt()`、`od2_tof_status_t.slot_count` 和跟随健康槽选择均使用运行时实际数量。
- 状态：✅
- 遗留风险：切换到多 TOF 时需同时确认 GPIO40 菊花链接线和地址分配。

## 问题10：应用层不应出现具体驱动型号
- 现象：初版应用层存在 `od2_motor_api`、`od2_motor_m0603` 和 M0603 名称。
- 原因：把小桌板产品抽象和具体驱动适配都放在了应用层。
- 解决：小桌板应用统一命名为 `od2_keyboard`；通用操作表由 `od2_contracts` 定义；具体适配只在 `main` 组合根，`od2_keyboard_start()` 初始化时接收驱动描述。
- 证据：`rg -ni "motor|M0603" applications` 无匹配。
- 状态：✅
- 遗留风险：更换驱动时需新增对应驱动和组合根适配，不修改键盘应用状态机。

## 问题11：独立速度参数会被档位 blob 覆盖
- 现象：AppStored 先读取 `tray_speed`，随后又无条件用档位 blob 内速度覆盖，导致单独保存的速度失效。
- 原因：旧兼容字段和当前独立键同时存在，却没有优先级判断。
- 解决：记录独立速度键是否有效；有效时保持独立值，仅在键不存在时使用 blob 兼容值。
- 证据：`od2_app_stored_load()` 使用 `has_saved_speed` 决定最终速度来源。
- 状态：✅
- 遗留风险：NVS 旧键名继续保留，避免升级后丢失已保存参数。

## 问题12：动作失败曾无法报告且阻塞后续控制
- 现象：档位或独立动作在受理后遇阻停止时，adapter 先收到已受理，之后没有关联原请求的执行失败；键盘故障还可能永久拒绝位置命令。
- 原因：控制层只有一次性分发结果，没有动作终态记录，键盘和桌面又把故障状态当成命令入口锁。
- 解决：为桌面、键盘和档位分别建立动作记录；终态失败通过 `OD2_EVENT_OPERATION_OUTCOME` 上报；BLE 使用 `related_request_id` 关联原请求；故障状态不再永久阻断新命令。
- 证据：挡停、驱动错误、目标未达、超时和替代分别映射为稳定 OS 错误码，命令终态由控制任务根据真实快照更新。
- 状态：✅
- 遗留风险：3 s 无运动判定、65 s 单轴超时和 95 s 档位超时需结合实机响应时间复核。

## 问题13：固件状态契约与 adapter 动作事件关联不一致
- 现象：adapter 能发现 BLE 设备，但固件缺少 `desk_motion` 等字段时状态会被丢弃，设备无法进入 `state_ready`；执行失败事件也只停留在 adapter 日志层。
- 原因：固件只发送旧 LegacyObject 字段，adapter 已要求原生语义别名、档位协议和 Action 编号；BLE 外层请求号不能直接匹配 adapter Action 编号。
- 解决：固件补齐 LegacyObject 状态字段和 `gear_action`，Action 命令携带 `action_id`；adapter 将设备终态先入有界队列，再由主线程匹配 Action，失败后保留同轴到停稳证据再释放。
- 证据：adapter `shadow_state_valid()` 要求 `desk_motion`，`desk_gear_action` 要求 protocol 1；新增测试覆盖设备失败后止损和下一笔控制。
- 状态：✅
- 遗留风险：Windows 实际 ATT MTU、设备失败事件到达时序和真实机械停稳时间需实机验证。

## 问题14：ESP-IDF 6.0 对旧式 C 写法和组件依赖更严格
- 现象：固件首次完整构建出现 `TaskHandle_t` 未定义、枚举成员使用浮点常量、BLE Mesh 上下文 const 不匹配、USB Serial/JTAG 头文件或组件依赖缺失，以及协议变量与参数重名。
- 原因：旧工程写法依赖旧版 ESP-IDF 的间接包含、宏行为或旧组件边界，升级到 ESP-IDF 6.0.1 后不再兼容。
- 解决：显式包含 `freertos/FreeRTOS.h`；将跟随步长改为静态常量；移除不兼容的 const；补充 `esp_driver_usb_serial_jtag` 依赖；修正协议局部变量命名和 USB JTAG 配置类型。
- 证据：`idf.py build` 完成，`build/od2_new.bin` 为 `0xaf4c0` 字节，最小应用分区剩余 82%。
- 状态：✅
- 遗留风险：升级 ESP-IDF 主版本时仍需重新完整构建并复核组件依赖。

## 问题15：desk adapter 与本地 C SDK API 版本不一致
- 现象：adapter 源码编译通过，但 BLE 入口链接编译阶段引用已删除的 `novos_file_config_reader_t`、`novos_zenohc_options_t` 和 `novos_log_configure()`。
- 原因：`novos-core-minimal` 的 C SDK 已改为文件配置预加载、环境变量建链和首次调用读取日志级别，adapter 入口仍停留在旧 API。
- 解决：在 adapter 内改用 `novos_file_config_prepare()` 解析原 `desk-ble.conf`，用 `novos_zenohc_open_from_env()` 建链，并删除旧日志配置调用；路径键继续由 SDK 相对配置文件目录解析。
- 证据：`scripts/build_ble.ps1` 成功生成 `novos-adapter-desk-c.exe` 和 `desk-ble-winrt.dll`；BLE 模式全量单元测试输出“全部测试通过”。
- 状态：✅
- 遗留风险：升级 SDK 后应检查文件配置键表和 Zenoh 环境变量契约，避免运行时配置语义漂移。

## 问题16：BLE 5.0 Mesh Host 启动前缺少 GATT 服务注册
- 现象：设备烧录后直连 GATT 启动，随后在 `bt_mesh_gatt_init` 触发断言并输出 core dump，串口关闭重开后看似没有自动重启。
- 原因：`CONFIG_BLE_MESH_USE_BLE_50=y` 时，ESP-IDF 要求 NimBLE Host 启动前调用 `bt_mesh_gatts_svcs_add()`；当前代码先启动 Host，再执行 `esp_ble_mesh_init()`。
- 解决：在直连 GATT 注册完成、NimBLE Host 启动前调用 `bt_mesh_gatts_svcs_add()`，参考 `oc2_esp` 的直连与 Mesh 共用 Host 顺序。
- 证据：日志明确输出 `assert failed: bt_mesh_gatt_init adapter.c:2552 (g_gatts_svcs_add)`，且 ESP-IDF 源码在断言处检查 Mesh GATT 服务已提前添加。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需重新编译烧录后实机确认直连、PB-GATT 配网和 Proxy GATT 可同时稳定运行。

## 问题17：USB 调试终端未复用参考工程的命令注册架构
- 现象：输入 `help` 后终端无帮助输出，非法短命令可输出；当前控制台还把桌面、键盘和跟随业务直接耦合在一个文件中。
- 原因：`help` 文本为 703 字节，但发送环形缓冲只有 512 字节并采用一次性写入；同时没有采用 `OA_RC_P0.5/debug_console` 的命令注册、提示符和逐行输出结构。
- 解决：终端改为通用命令注册表，业务命令由 `od2_control_console.c` 注册并经系统通知组件执行；输出使用逐行 stdout，输入按可打印字符拼接并支持回显、退格和 CR/LF/CRLF。
- 证据：参考工程使用 `debug_console_register_command()` 和模块自注册；当前旧实现将 703 字节帮助一次写入 512 字节 RingBuffer。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需确认 USB Serial/JTAG 在常用串口工具下提示符、退格和命令输出显示正常。

## 问题18：事件通信未使用 sys_notify，且误用旧工程日志判断启动策略
- 现象：当前工程曾使用单体 `od2_event_bus` 在 Broker 任务直接执行订阅回调，没有组件自有队列、请求响应事务和定时事件；用户提供的 `devices` 阶段失败日志实际来自旧工程 `libernovo-desk`。
- 原因：首版以低资源占用为目标简化了 OA_RC 事件架构；同时未先核对日志中的 `Project name` 和启动入口，误把旧工程行为归到 `OD2_NEW`。
- 解决：适配 `OA_RC_P0.5/applications/sys_notify` 为 `od2_sys_notify`，控制、BLE 和 Mesh 绑定各自静态队列并在自身任务中消费；旧 `od2_event_bus` 已删除。
- 证据：旧日志显示 `Project name: libernovo-desk`，旧入口在 `app_startup_start()` 失败后永久阻塞；当前产物显示 `Project name: od2_new`，当前 `app_main` 对每个组件结果调用监督记录后继续。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需确认系统通知资源水位、订阅回调任务归属和各组件失败后的降级行为。

## 问题19：新固件广播字段位置与旧工程和 Adapter 扫描约定不一致
- 现象：Windows 原生扫描能看到 `OD_02396E`，但 Adapter 扫描候选为空；旧工程设备可被发现。
- 原因：旧工程主广播携带 Desk Service UUID，scan response 携带名称；新工程将名称和 UUID 位置反转，WinRT 广播对象未暴露 scan response 中的服务 UUID。
- 解决：固件主广播恢复 Flags + 128 位 Service UUID，scan response 携带 `OD_xxxxxx`；Adapter 同时保留 `OD_` 名称兜底发现，连接后继续校验 GATT 和 identity。
- 证据：直接 WinRT 扫描输出 `OD_02396E service=0`；修正 Adapter 后扫描探针输出 `ble:p:C49E7E02396E`。
- 状态：🟡 Adapter 已验证，固件已编译，待烧录复扫。
- 遗留风险：新固件烧录后需确认主广播 UUID 能被 WinRT 正确识别，并复测配对、连接、MTU 和状态读取。

## 问题20：M0603 位置直接使用圈数且软件重启后回零前置初始化失败
- 现象：小桌板当前位置与机械位置不一致；执行软件 `reboot` 后日志出现 `Registered keyboard driver start failed: ESP_FAIL`，没有再次出现 `Homing requested`，也没有触发 GPIO41 回零限位。
- 原因：当前驱动每帧直接采用 `revolutions * 32768 + position_raw`，缺少旧项目的连续增量解卷和跳变保护；限位输入没有时间窗去抖。供电桥在 `nRESET/nSLEEP` 仍为低电平时检查 `nFAULT`，容易在软件重启阶段误判并放弃驱动启动。启动回零速度还错误地使用 40 rpm。
- 解决：供电桥改为先释放复位和睡眠、等待 1 ms 后再确认无故障；驱动补回位置解卷、增量合理性检查、异常后重新回零、50 ms 限位去抖和停稳重试；启动回零改为 10 rpm，键盘应用持续重试回零直到原点、故障或超时。
- 证据：原日志显示平台资源 `desk=1 tray=1 limit=1 adc=1` 后约 1 ms 驱动启动失败，未进入成功路径固定的 100 ms 上电等待；原回零日志明确为 `retract at 40 rpm`。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：位置精度还依赖电机反馈稳定性、GPIO41 机械安装和实际速度标定；若异常跳变仍出现，需要结合新增的位置反馈跳变日志继续采集原始圈数和单圈位置。

## 问题21：BLE 直连与 Mesh 并发触发控制器断言
- 现象：adapter 发起连接后输出 `BLE_ERR_MEM_CAPACITY`，随后 `BLE assert sch_arb.c 517`，CPU0 Interrupt WDT 并复位。
- 原因：ESP-IDF 6.0.1 控制器在直连连接、Mesh 持续扫描和扩展广播实例并发时进入错误调度路径；回溯位于 `lld_scan`、`sch_arb` 和 RW BLE ISR。
- 解决：参考 `oc2_esp` 的稳定构建模式，新增 `CONFIG_APP_ENABLE_BLE_MESH` 并默认关闭；Mesh GATT 注册、Mesh 初始化和内部入口均受该开关保护，直连 GATT 保持原路径。
- 证据：双模式日志包含 `hci_err=0x207`、`Advertising start failed: err 519` 和 `sch_arb.c 517`；`oc2_esp` 文档同样记录该组合会触发断言。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：关闭 Mesh 后档位 Mesh 联动不可用；恢复并发前必须验证新版控制器库或新的互斥调度方案。
