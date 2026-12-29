# 主程序：产品装配与启动

[app_main.c](app_main.c) 只负责调用私有启动入口和进入既有任务监督；[app_startup.c](app_startup.c) 是产品组合根，负责端口装配和固定阶段推进。没有第二张启动任务表或新增线程。六个自建工作者的资源及入口仍只在[任务表](../components/application/tasks/src/core/app_task_table.c)定义，表的行不表示同时启动。

## 实际启动次序

|阶段|实际执行先后|
|---|---|
|板级资源（SDK 已启动）|优先尝试 M0603 供电桥断桥安全态，再初始化 UART1、UART2、限位、压力 ADC；五项独立记录。不执行小桌板上电。|
|基础设施|Storage（NVS） → 静态 Exchange → 绑定 USB 字节端口（ms）；全部不创建应用任务|
|设备准备|Desk 服务初始化，保留预检故障后的真实 owner 重试|
|任务准备|`app_tasks_prepare()` 校验静态任务资源表并绑定共享池 Access 执行端口，不创建任务；非法表为 APP_ERR_INVALID_ARG，执行端口冲突为 APP_ERR_INVALID_STATE，失败关闭已准备的 Desk 服务并终止本次启动|
|依赖执行器|POOLS 阶段（快池、慢池）→ MOTOR 阶段（小桌板配置与通信任务；先准备资源，成功后才创建任务）|
|控制|小桌板专用 CLI → Follow → 控制诊断 CLI 独立注册 → CONTROL 阶段|
|接入|Hand → BLE → BLE CLI → TOF 阶段 → 注册 D2 开关（默认关闭）→ USB 阶段|
|完成|任务表复核核心任务槽 → Supervisor 评估 OTA 启动许可 → 通过才提交确认 → 依据任务阶段结果和 25 项启动步骤输出正常或降级摘要 → SDK main task 每秒监督心跳|

Supervisor 持有每项启动证据。无需为每个启动函数另设错误日志或全局状态；单项失败及首次/最近错误仍可通过 `diag boot` 检查。任务准备失败时无应用任务创建或 OTA 确认；此前已尝试板级安全态，且不执行小桌板上电。其它失败延续 A 的降级尝试策略。早期故障在 Exchange/Direct 未就绪时只保留 Supervisor 本地证据和日志，不保证对外通知；底层预检失败不等于物理安全态已建立，后续 owner 仍须满足原安全检查。控制诊断 CLI 注册失败不再阻止 Control 创建，`control_console` 与 `control_task` 是独立证据。其它设备保护、路径准入和任务回收不变；摘要不代表新鲜反馈、机电安全或 OTA SDK 已确认。

具体电机适配属于 [hardware/device](../components/hardware/device/)，任务准备/释放属于 [Tasks](../components/application/tasks/)，USB 命令与 D2 属于 Access，毫秒到原生 tick 的转换在 [BSP 串口端口](../components/bsp/src/bsp_serial_port.c)。本机默认 USB 文本终端，D2 是同一工作者的可选模式。详见[架构](../docs/ARCHITECTURE.md)、[启动合同测试](../tools/verification/check_task_boot_phases.py)和[资源清单](../docs/RESOURCES.md)。

## OTA 冷启动确认许可

本代默认拒绝；只在组合根完成全部启动阶段后，由 [唯一任务表](../components/application/tasks/src/core/app_task_table.c) 检查 FAST/BACKGROUND/MOTOR/CONTROL 的实际运行槽，再由 [Supervisor](../components/application/exchange/app_supervisor.c) 评估 11 项必要证据：task_table、exchange、fast_pool、slow_pool、storage、pressure_adc、desk_service、tray_store、motor_task、control_task、hand。任何一项未尝试或失败、核心工作者未运行/已返回/已过期均拒绝。Desk/MOTOR 的成功准备可覆盖其所负责的 UART、限位/桥初次预检失败；不以平台汇总历史失败否决真实重试成功。TOF/Follow、BLE、USB、D2、诊断注册可独立降级，不属于镜像确认所需的核心软件能力。

[BLE Access](../components/application/access/ble/ble_access.c) 只在许可开放后安排确认；后台不可用时才可从启动上下文执行同一个 [OTA writer](../components/application/access/ble/ble_ota.c)。Direct 状态通知只重试已获许可的请求，不能批准镜像；慢池入队和实际执行均检查本代许可，writer 还检查 SDK 待确认态。拒绝不调用 SDK mark-valid、不改 confirmed、不主动触发重启；如当前镜像处于待验证状态，其后续重启/回滚由启用的 SDK rollback 处理。许可只是启动时的软件证据，不保证此后任务不故障、设备反馈新鲜、校准完成或运动安全。保留原 NVS 键、类型、身份及 SDK 确认/元数据错误的区分。
