# 功能流与现场排障索引

**入口目的：** 根据症状直接找到责任模块、用于验证的证据和下一跳，而不是猜测目录名称。本文是现场定位入口；全量功能、约束、资源和验收口径仍以 [FUNCTIONS](FUNCTIONS.md)、[ARCHITECTURE](ARCHITECTURE.md)、[RESOURCES](RESOURCES.md)、[VERIFICATION](VERIFICATION.md) 为准。

本文的 Desk＝升降桌、Keyboard/Tray＝电动小桌板、Hand/Keypad＝实体手控器。M0603/JCB35N 是具体驱动型号，不是业务名称。源码链接进入实际文件，后附关键符号便于搜索；不以易变行号作为入口。

## 1. 先判定哪一段失败

现场保全优先：复用已连接的串口会话，确认终端连接不会自动复位，再保存当前启动的原始 trace 和相关只读证据。IDF Monitor 默认连接时复位，具体 no-reset 指引及阶段契约见 [COMMUNICATION](COMMUNICATION.md)。不要先重放运动命令或在时延测量期间连续打印诊断。

保持故障现场，只读取版本/日志/状态，记录启动代次、操作来源、原请求标识、实际发生时间、期望与观测值。初次定位不要先恢复默认、清空 NVS、重新配对、切换急停/保护策略或发送运动测试命令。涉及机电故障、压力膜防撞、TOF 或真实 OTA 的操作仅在授权受控台架进行。

| 观察到的成功 | 能证明什么 | 不能证明什么 |
|---|---|---|
| BLE RX 收到、USB/D2 或文本命令返回 accepted/ACK | 对应入口的语法接收或 Exchange 准入；D2 和文本 ACK 只代表准入 | Control 已受理、设备已执行 |
| Exchange 入队 | 有界静态路由留槽成功 | Control 门禁、真实产品动作成功 |
| Control 返回 result | 本次业务受理/拒绝；受理可立即产生终态，也可能后续产生终态 | 电机已停稳、NVS 已完成、客户端已收到 |
| Domain/Device 返回 APP_OK | 已按设备端口接受或提交；例如 M0603 邮箱 | UART 对端已接收、机械到位 |
| 新鲜反馈及 operation outcome | Control 依据设备反馈、失败/取消/超时契约结算 | 未经实机测量的机械停止时限、安全等级 |
| OTA SDK 写/设启动槽/下一次启动确认，BLE SDK TX | 各自 SDK 所处的实际阶段 | 断电后的升级成功、客户端已收到数据、物理安全 |

**统一流向：** Access 翻译命令 → [Exchange](../components/application/exchange/app_exchange.c) 静态准入 → [Control Task](../components/application/tasks/src/control_task/app_control_task.c) 取件 → [Core](../components/application/core/app_control.c) 仲裁 → Domain → Device → Driver → BSP；反向反馈由 Device/Domain 更新，Core 投影到 Exchange，Access 读取后按协议发送。设备驱动内部的状态机不等于 Core 的业务状态机。请求关联、会话代次、物理采样时刻分别记录，勿混用。

## 2. 症状 → 首查模块 → 下一跳

| 现场症状 | 首查责任/关键符号 | 查什么证据及何时转下一层 | 对应 Host 验证 |
|---|---|---|---|
| 开机后部分功能不可用、任务没起来 | [main/app_startup.c](../main/app_startup.c) 装配顺序；[app_supervisor.c](../components/application/exchange/app_supervisor.c) app_supervisor_step_snapshot | 先区分 Startup halted / complete / degraded；记录失败步骤、首错与当前错、重试次数。若在 BSP/Storage 准备时尚未开启 Direct，故障可能只在本地证据及启动日志可见；不能以 BLE 未报告推定底层正常。control_console 失败与 control_task 独立，看组件 ready/failed 不能只凭最后一个成功阶段。任务创建或回收问题转 [app_task_owners.c](../components/application/tasks/src/core/app_task_owners.c)、[app_task_manager.c](../components/application/tasks/src/core/app_task_manager.c)，板级资源问题转 [bsp_platform.c](../components/bsp/src/bsp_platform.c) | [boot phases](../tools/verification/check_task_boot_phases.py)、[task table](../tools/verification/check_task_table.py)、[BSP lifecycle](../tools/verification/check_bsp_lifecycle.py) |
| BLE 扫不到、连接失败、配对异常或订阅不生效 | [net_ble_advertising.c](../components/services/network/net_ble_advertising.c)、[net_ble_host.c](../components/services/network/net_ble_host.c) gap_event/host_sync | 看广播实例、配置失败后的回收、连接/MTU/订阅、会话 generation；安全与解绑分别转 [net_ble_security.c](../components/services/network/net_ble_security.c)、[net_ble_session.c](../components/services/network/net_ble_session.c)。此层正常后才查产品命令 | [GATT resources](../tools/verification/check_gatt_resources.py)、[session](../tools/verification/check_ble_session.py) |
| BLE 能连接，但某一命令返回错、没有响应 | [ble_direct_legacy_command.c](../components/application/access/ble/ble_direct_legacy_command.c) 请求映射；[ble_direct_protocol.c](../components/application/access/ble/ble_direct_protocol.c) submit_direct_command/process_frame | 对照真实输入字段、映射后的 APP_CMD、session 和 token；若未准入，检查 pending 槽、端点状态、命令配额及独立回执资源。NO_MEM 不可直接推断堆耗尽。若已准入，转 [app_exchange.c](../components/application/exchange/app_exchange.c) 和 [app_control.c](../components/application/core/app_control.c) 判断业务门禁 | [BLE projection](../tools/verification/check_ble_projection.py)、[protocol step](../tools/verification/check_ble_protocol_step.py)、[Exchange](../tools/verification/check_exchange.py) |
| 已执行但手机没收到终态、状态重复/丢片、重连收到旧消息 | [ble_direct_protocol.c](../components/application/access/ble/ble_direct_protocol.c) poll_notice/finish_receipt_tx；[app_receipts.c](../components/application/exchange/app_receipts.c) | 区分原动作是否已完成、实际回执是否预留、TX 是否完整提交、旧会话是否释放；编码字段转 [ble_direct_state_codec.c](../components/application/access/ble/ble_direct_state_codec.c)，分片/重试转 [ble_direct_tx.c](../components/application/access/ble/ble_direct_tx.c)，SDK TX 失败转 Host 的 io_host_event。SDK 受理不等于手机确认 | [receipt delivery](../tools/verification/check_receipt_delivery.py)、[TX generation](../tools/verification/check_ble_tx_generation.py) |
| Mesh 档位联动不响应、重复执行或回环 | [ble_mesh.c](../components/application/access/ble/ble_mesh.c) model_callback/seen_tid/service_gear_broadcast | 区分 Mesh 收包、TID 去重、路由准入、Core 档位业务与本地完成；广播意图不是远端已执行。无线适配转 [mesh_port_esp_idf.c](../components/services/network/mesh_port_esp_idf.c) | [network ports](../tools/verification/check_network_ports.py)、[gear](../tools/verification/check_gear_module.py) |
| 实体手控按键、组合键、童锁或显示有问题 | [hand_controller.c](../components/application/access/hand_controller.c) hand_controller_step/handle_press/handle_release | 先查原始键与消抖、长按/松键、童锁、状态投影；原始键或显示不正常转 [keypad_device.c](../components/hardware/device/keypad_device.c)、[drv_gn1650.c](../components/drivers/gn1650/drv_gn1650.c)、[bsp_keypad.c](../components/bsp/src/bsp_keypad.c)，已产生意图转 Exchange/Core | [fast pool](../tools/verification/check_fast_pool.py)（手控执行链） |
| USB 文本命令不识别、D2 ACK/状态帧不对 | [app_console.c](../components/application/access/diagnostics/app_console.c) 输入归属；文本参数 [app_control_console.c](../components/application/access/diagnostics/app_control_console.c)，二进制 [d2_serial_protocol.c](../components/application/access/diagnostics/d2_serial_protocol.c) dispatch_command | 对照 [D2 线格式](protocol/od2_binary_protocol_v2.zh.md)，区分单一 USB owner 的文本/D2 模式。解析及队列 ACK 不是业务完成；电机专用 CLI 则在 Device 本身。无字节输入转 [bsp_serial_port.c](../components/bsp/src/bsp_serial_port.c) | [USB D2](../tools/verification/check_usb_d2.py) |
| 一条运动意图没有被执行，队列未满却被拒绝 | [app_control.c](../components/application/core/app_control.c) app_control_process/dispatch_command；[app_exchange.c](../components/application/exchange/app_exchange.c) app_exchange_take_priority | 准入→取消标记→业务门禁→设备受理。重点看维护许可、回零、压力保护、实际设备错误、命令重复/替换；同 action_id 不应重复驱动。不要为了命令成功绕过保护 | [Exchange](../tools/verification/check_exchange.py)、[operation lifecycle](../tools/verification/check_operation_lifecycle.py)、[homing stop](../tools/verification/check_homing_stop.py)、[maintenance](../tools/verification/check_maintenance.py) |
| 两轴停止延迟、台架已停车但仍无终态 | [operation.c](../components/application/core/operation.c) operation_desk_step/operation_tray_step | 先区分停止命令准入与 actual feedback；查停止后不同时间的桌高/速度样本、故障、超时。不能把缓存旧样本、邮箱完成、无线 ACK 或 5 秒诊断期限当物理停机证据。反馈有问题转对应下两行设备链 | [operation lifecycle](../tools/verification/check_operation_lifecycle.py)、[homing stop](../tools/verification/check_homing_stop.py) |
| 桌面定高/升降不动、实际高度与上报不一致 | [desk_service.c](../components/application/domain_services/desk_service.c) desk_service_handle/consume_feedback | 先查 online、height_valid、target_valid、反馈 sampled_ms、错误、手动续发；若 Domain 正确输出但无有效帧，转 [desk_device.c](../components/hardware/device/desk_device.c)、[drv_jcb35n_cmd.c](../components/drivers/jcb35n/drv_jcb35n_cmd.c)、[jcb35n_proto_parse.c](../components/drivers/jcb35n/jcb35n_proto_parse.c)，最后查 [bsp_desk.c](../components/bsp/src/bsp_desk.c)/UART1 | [device ports](../tools/verification/check_device_ports.py) |
| 小桌板普通定位、回零/取消、外端锁存、遇阻或通信异常 | [keyboard_service.c](../components/application/domain_services/keyboard_service.c) refresh_snapshot/keyboard_service_handle | 查 origin_valid、限位、取消/手动恢复门禁、故障、sampled_ms；设备意图与原始遥测映射在 [m0603_device_adapter.c](../components/hardware/device/m0603_device_adapter.c)。进入驱动后按症状选择下表的 M0603 责任模块，不先改 Core | [homing stop](../tools/verification/check_homing_stop.py)、[M0603 motion domains](../tools/verification/check_m0603_motion_domains.py)、[M0603 monitor](../tools/verification/check_m0603_monitor.py) |
| 档位时序错误、接管后另一轴还在动 | [gear.c](../components/application/core/gear.c) gear_start/gear_tick/gear_abandon | 区分双轴动作的 phase、目标、请求与终态；反馈不真实转各轴 Domain，命令替换与优先权转 Core；不是 M0603 或 JCB35N 的协议行为 | [gear](../tools/verification/check_gear_module.py)、[operation lifecycle](../tools/verification/check_operation_lifecycle.py) |
| 随动不开启、回缩/外伸/控距异常 | [follow_service.c](../components/application/domain_services/follow_service.c) follow_service_update/start_cycle/command_safe_follow_target | 查 enabled、cycle_active、桌高变化/稳定、TOF 新鲜度、运动周期号、目标和停车反馈。Core 的 app_control_tick 负责调度/压力接管；普通非随动外伸保护在 Core，随动与普通各自持有滤波历史，[tof_filter.c](../components/application/domain_services/tof_filter.c) 仅提供共同算法 | [gear](../tools/verification/check_gear_module.py)、[operation lifecycle](../tools/verification/check_operation_lifecycle.py) |
| TOF 丢样/近障误报 | [tof_service.c](../components/hardware/device/tof_service.c) tof_service_step | 看 ready、sample_present、distance_valid、too_close、样本序号/时间与 error_code。无新读数转 [drv_gp2ap04vt_measurement.c](../components/drivers/gp2ap04vt/drv_gp2ap04vt_measurement.c)、[bsp_tof.c](../components/bsp/src/bsp_tof.c)；读数有效但判定异常转上述滤波/业务模块，不先改厂商 API | [operation lifecycle](../tools/verification/check_operation_lifecycle.py)、[device task join](../tools/verification/check_device_task_join.py) |
| 压力膜零值、饱和、校准或防撞回退异常 | 原始采样 [pressure_device.c](../components/hardware/device/pressure_device.c)，保护走 [pressure_guard.c](../components/application/domain_services/pressure_guard.c) pressure_guard_tick | 区分无效通道/饱和、滤波/基准、校准静止条件、触发门限、已经接管或随动期间的策略限制；ADC 访问转 [bsp_pressure_film.c](../components/bsp/src/bsp_pressure_film.c)，算法分别转 [pressure_signal.c](../components/application/domain_services/pressure_signal.c)、[pressure_calibration.c](../components/application/domain_services/pressure_calibration.c)、[pressure_transaction.c](../components/application/domain_services/pressure_transaction.c)，动作跨轴抢占由 Core 处理 | [device ports](../tools/verification/check_device_ports.py)、[pressure modules](../tools/verification/check_pressure_modules.py) |
| 设置已回复但当前值不符、重新开机后丢失 | [app_control.c](../components/application/core/app_control.c) app_control_complete_persistence；[app_persist_jobs.c](../components/application/preferences/app_persist_jobs.c) app_persist_jobs_submit/step/take | 分别核对请求值、运行时生效值、写入结果、开机恢复。通用偏好从 [app_stored.c](../components/application/preferences/app_stored.c) 检查原键/版本；电机专用配置另看下表，公共 Storage 只处理 NVS 会话机制。禁止根据受理 ACK 断言持久化成功 | [control persistence](../tools/verification/check_control_persistence.py)、[preferences](../tools/verification/check_preferences.py)、[motor config jobs](../tools/verification/check_motor_config_jobs.py) |
| OTA 一直等、写入失败、重启后版本不正确 | [ble_ota_jobs.c](../components/application/access/ble/ble_ota_jobs.c) submit/step/take，[ble_ota.c](../components/application/access/ble/ble_ota.c) begin/chunk/finish/confirm_running | 分开维护许可、借用 RX、写入/哈希、选启动槽、启动确认与 NVS 元数据。申请/撤销转 [app_maintenance.c](../components/application/exchange/app_maintenance.c) 与 Core app_control_maintenance_reason；SDK 操作查 [ble_ota_port_esp_idf.c](../components/services/network/ble_ota_port_esp_idf.c)。断连/撤销不可强制打断已开始 SDK 调用 | [OTA jobs](../tools/verification/check_ota_jobs.py)、[maintenance](../tools/verification/check_maintenance.py) |
| 偶发卡顿、命令积压、任务/堆/栈异常 | [app_task_diagnostics.c](../components/application/tasks/src/core/app_task_diagnostics.c)；[app_control_schedule.c](../components/application/tasks/src/control_task/app_control_schedule.c) | 查 Control 迟到、最大间隔、missed、超预算、队列峰值、池成员 gap/step、栈历史余量；快/慢池单步转 [app_work_pool.c](../components/application/tasks/src/service_pool/app_work_pool.c)。慢池 Flash 与 Control/M0603 周期间隔须按时间关联；不得仅凭 P7 不直接写 Flash 推论完全隔离 | [control schedule](../tools/verification/check_control_schedule.py)、[fast pool](../tools/verification/check_fast_pool.py)、[task table](../tools/verification/check_task_table.py) |

### M0603 驱动内部二次分流

| 症状 | 唯一首查责任模块与观察对象 | 验收 |
|---|---|---|
| UART 帧无效、部分帧、发包不连续 | [m0603_transport.c](../components/drivers/m0603/m0603_transport.c) m0603_rx_read/m0603_tx_*；[m0603b223_proto.c](../components/drivers/m0603/m0603b223_proto.c) 私有帧，底层 [bsp_tray_m0603b223.c](../components/bsp/src/bsp_tray_m0603b223.c) | [M0603 modules](../tools/verification/check_m0603_modules.py) |
| 控制意图被覆盖、停止未优先 | [m0603_link_mailbox.c](../components/drivers/m0603/m0603_link_mailbox.c) 受理/保留停止；[drv_m0603_link.c](../components/drivers/m0603/drv_m0603_link.c) 执行、更新快照；不是设备实际停稳 | [homing stop](../tools/verification/check_homing_stop.py) |
| 回零阶段、限位反复、原点恢复 | [m0603_homing.c](../components/drivers/m0603/m0603_homing.c) m0603_homing_step/limit_confirmed；[bsp_tray_limit.c](../components/bsp/src/bsp_tray_limit.c) 原始限位。Domain 的回零取消门禁是另外一层 | [motion domains](../tools/verification/check_m0603_motion_domains.py) |
| 模式握手、速度环/电流环、参数同步重试 | [m0603_mode.c](../components/drivers/m0603/m0603_mode.c)，[m0603_config_sync.c](../components/drivers/m0603/m0603_config_sync.c)；只查看真实模式确认而非用 moving 推测 | [M0603 mode](../tools/verification/check_m0603_mode.py) |
| 编码器、位置曲线、助力、遇阻和进度 | [m0603_feedback.c](../components/drivers/m0603/m0603_feedback.c)、[m0603_motion.c](../components/drivers/m0603/m0603_motion.c)、[m0603_assist.c](../components/drivers/m0603/m0603_assist.c)、[m0603_monitor.c](../components/drivers/m0603/m0603_monitor.c) 分别拥有对应状态；协调器 [drv_m0603b223_motor.c](../components/drivers/m0603/drv_m0603b223_motor.c) 保留跨状态机一致性 | [motion domains](../tools/verification/check_m0603_motion_domains.py)、[M0603 monitor](../tools/verification/check_m0603_monitor.py) |
| 电机设置是否同步/成功写 Flash | 只读 `motorcfg show` 在 [motor_console.c](../components/hardware/device/motor_console.c)，设定受理/写入快照从 [m0603_config_jobs.c](../components/drivers/m0603/m0603_config_jobs.c) 到 [drv_m0603_config.c](../components/drivers/m0603/drv_m0603_config.c) 原记录版本；P3 执行写，不在 P7 同步保存。不要为了排障改保护参数 | [motor config jobs](../tools/verification/check_motor_config_jobs.py)、[preferences](../tools/verification/check_preferences.py) |

## 3. 新增/修复功能：判断最小改动范围

先定义验收现象（输入、设备动作或可观测输出、失败语义）；沿上表定位首次错误事实，写回归用例，再修改责任 owner。接口和共享契约仅在真实数据/能力变化时修改；不要为了让新功能“可调用”在多个 Access 层复制业务门禁。

| 扩展目标 | 合理改动范围与反例 |
|---|---|
| 新增设备 | 替换现有升降桌同能力型号：驱动目录、Device 对应端口适配和必要装配/板资源选择；不能要求 Core 学会新 UART 帧。入口契约见 [device_ports.h](../components/common/contracts/include/device_ports.h)、[keyboard_device_contract.h](../components/common/contracts/include/keyboard_device_contract.h)。若更换器件的能力与时序不同，必须真实声明，不能伪造原点、模式、反馈或安全事实。新增同时独立运行的第三轴不是同能力替换，会合法扩展状态模型、仲裁、资源装配与执行策略。 |
| 新增接入 | 如现有定高命令来自新接口：增加 Access 解析/映射和必要组合注册，复用 [app_command_contract.h](../components/common/contracts/include/app_command_contract.h) 与 Exchange，不改 Core/驱动。若要新增可靠双向会话回执，必须明确 reply owner、来源、会话及容量契约；不能用 UNKNOWN 来源的单向用例证明所有新协议零改动。 |
| 新增业务 | 如调整基于现有桌高/TOF 的随动条件：优先查 follow_service；只有保护抢占、调度或权威状态变更才修改 Core，既有硬件能力无需修改 Driver。新增外部命令类型还应核对入口映射、命令类别、受理/终态、状态投影、持久语义及测试。若需新器件能力，合理扩展真实能力契约，而不是绕过 Device。 |

对应的 [扩展边界 Host 用例](../tools/verification/check_extension_boundaries.py) 检查禁止依赖及实际替代端口/入口调用链。替代端口及入口已通过真实 Core/Domain/Exchange 受理、终态、维护拒绝和直连 trace 关联验证。替代控制盒声明80/35ms，实际端口保持2000/200ms。显式业务意图使 Core 不再特判 Mesh/Hand 来源；新增可靠双向接入仍需要扩展 Access/Exchange 固定回执路由。模拟设备/输入的测试没有实机或网络时序保证，也不能证明任意第三轴或任意新业务都不需契约改动。

举例：小桌板速度设置“无效”要先区分 BLE/D2/文本映射错误、Core 拒绝、设备运行值未应用、重启恢复失败四类。分别查 Access、Core、Domain/Device、Preferences 或 M0603 专用配置。不应该直接在某个入口补一套速度门禁或改 NVS 格式。

## 4. 诊断入口和证据选择

- 现有 USB 文本 `status`（[app_diagnostic_console.c](../components/application/access/diagnostics/app_diagnostic_console.c) app_diagnostic_handle_status）输出已发布的 desk/keyboard/pressure/follow/gear、组件和三路统计，以及 Tasks 注入的任务/池统计；观察值不是直接读取同一时刻硬件。无数据时不能将默认零值当成真实测量。
- `motorcfg show` 查询当前 M0603 参数副本；电机专用命令注册走 [motor_console.c](../components/hardware/device/motor_console.c)，`motorstatus` 只是提交一次查询，`motorlog` 影响日志负载。现场先保留既有运行条件，不默认打开帧日志或发送重配置命令。
- 启动阶段明细来自 [app_supervisor.c](../components/application/exchange/app_supervisor.c) 的实际 step 快照。启动首错与当前状态是不同事实；不清洗历史错误来让当前启动看起来正常。
### 当前 USB 诊断语法

D2 关闭时使用文本终端；以下均仅读取，不发起硬件查询、运动、Flash 或重启，输出属于 USB 执行上下文。

| 命令 | 首先观察 | 精确定位原则 |
|---|---|---|
| diag boot | boot.<step> 的 attempts、current_error、first_error/last_error 及时间 | 外部组件位图为聚合；UART 预检历史与实际 Device 服务重试结果区分。首错不被其他步骤成功覆盖。|
| diag trace | trace_id、request_id、source、command、stage、error、os_error、detail；入口各拒绝原因累计数 | 文本命令如 height 801 返回 queued/rejected-at-ingress + reason + trace_id。按 trace_id 查准入→领取→Control实际受理→终态→完整SDK提交，或 purge/receipt dropped。环最多32个阶段事件，不是32条完整事务或永久历史；overwritten/skipped_stale 表示覆盖/失效，不能用零值代替。BLE request_id 是本机数值令牌，不是外部 action_id 字符串；通过来源、命令、时间和本机trace关联。SDK结算不代表远端接收。|
| diag fault | observation/desk/keyboard 有效性与年龄，tray.homing 真阶段、最近原因、快照年龄，tray.rx 有效帧/丢字节/重同步/读失败，tof.N.health 新帧与有效距离，pressure.diagnostic/maintenance/ble.unpair 阶段与最后原因 | 按上表定位责任模块。Desk online 仅表示本机服务启动；母线 mA 与 Iq 分别有效，不凭心跳推断反馈。压力历史失败保留不代表当前仍故障。|
| diag config | requested、applied_known/applied、restart_baseline_known/restart_baseline、pending、dirty、save_attempted、save_error、saved_this_boot；config.tray_restore | applied 代表领域API受理，非物理动作完成；恢复基线可能为默认值，不能证明NVS有键；本次保存结果单列。启动恢复等待设备就绪，最多5次实际尝试且间隔至少500ms，新的用户受理速度取代旧恢复。|
| diag timing | P6 迟到、漏周期、最大间隔/步耗；P7 相邻起始间隔/步长；池成员 enabled/active/closing、active_age_ms、overruns；栈/堆余量 | 慢池卡住查 active=1 成员；P7 missed_intervals 为额外标称间隔，不是绝对截止。实际Flash对不同核的影响需测量。|

未出现入口trace时查接入解码、连接、参数校验或本地按键。设备具体故障由各owner反馈时间/状态/原因定位；当前追踪并非逐UART帧逐指令记录。按需打印，不在实时线程输出整环。

- 时序验收：保留控制、P7、快/慢池现有隔离；记录 Control 释放/实际开始间隔、BLE/Mesh 并发、P3 NVS 写或运动禁止下 OTA Flash 的重叠窗口、栈高水位、最低空闲堆。结合构建及实机证据判断是否缩栈/合并。Host 差分验证不等于实测最坏时延、空口送达或机电安全。

完成任何修复时，记录本索引中的首查 owner 是否仍正确；若入口或职责转移，只更新这一行和对应模块文档，避免再新增重复的导航清单。

**OTA 升级后仍待确认：**先看 `OTA boot confirmation withheld: <step/core worker not running>` 启动日志与 `diag boot`、`diag timing`，定位 [Supervisor](../components/application/exchange/app_supervisor.c) 的 11 项许可、[任务表](../components/application/tasks/src/core/app_task_table.c) 的四核心运行槽，再核查 [OTA writer](../components/application/access/ble/ble_ota.c) 的 SDK pending/mark 及元数据错误。Direct 状态发送成功不证明镜像获批。参照 [启动契约](../main/README.md)；不要以手工重启替代台架授权或忽略待验证状态。
