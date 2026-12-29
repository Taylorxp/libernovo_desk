# 主程序：产品装配与启动

[app_main.c](app_main.c) 只负责调用私有启动入口和进入既有任务监督；[app_startup.c](app_startup.c) 是产品组合根，负责端口装配和固定阶段推进。没有第二张启动任务表或新增线程。六个自建工作者的资源及入口仍只在[任务表](../components/application/tasks/src/core/app_task_table.c)定义，表的行不表示同时启动。

## 实际启动次序

|阶段|按原先后执行|
|---|---|
|前置装配|验证任务静态资源表，安装共享池 Access 执行端口；非法表为 APP_ERR_INVALID_ARG，执行端口冲突为 APP_ERR_INVALID_STATE，失败终止本次启动|
|基础设施|绑定 USB 字节端口（ms） → 静态 Exchange → 快池、慢池 → Storage|
|设备|BSP 测试五项资源并记录独立证据 → Desk 服务 → MOTOR 阶段（小桌板配置与通信任务）|
|控制|小桌板专用 CLI → Follow → 控制诊断 CLI 独立注册 → CONTROL 阶段|
|接入|Hand → BLE → BLE CLI → TOF 阶段 → 注册 D2 开关（默认关闭）→ USB 阶段|
|完成|调用原 OTA 镜像确认入口 → 依据任务阶段结果和 25 项启动步骤输出正常或降级摘要 → SDK main task 每秒监督心跳|

Supervisor 持有每项启动证据。无需为每个启动函数另设错误日志或全局状态；单项失败及首次/最近错误仍可通过 `diag boot` 检查。前置装配外的失败延续 A 的降级尝试策略。控制诊断 CLI 注册失败不再阻止 Control 创建，`control_console` 与 `control_task` 是独立证据。其他设备保护、路径准入、任务回收和 OTA 降级确认策略不变；摘要不代表新鲜反馈、机电安全或 OTA SDK 已确认。

具体电机适配属于 [hardware/device](../components/hardware/device/)，任务准备/释放属于 [Tasks](../components/application/tasks/)，USB 命令与 D2 属于 Access，毫秒到原生 tick 的转换在 [BSP 串口端口](../components/bsp/src/bsp_serial_port.c)。本机默认 USB 文本终端，D2 是同一工作者的可选模式。详见[架构](../docs/ARCHITECTURE.md)、[启动合同测试](../tools/verification/check_task_boot_phases.py)和[资源清单](../docs/RESOURCES.md)。
