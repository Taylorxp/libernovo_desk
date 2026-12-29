# Tasks：执行与生命周期的唯一所有者

- [src/core/app_task_table.c](src/core/app_task_table.c)：六个固定任务的配置、资源、启动阶段、运行入口和回收顺序。
- [src/core/app_task_manager.c](src/core/app_task_manager.c)：prepare → create → request_stop → join → release，只有这一处创建和回收工作者。
- [src/core/app_task_owners.c](src/core/app_task_owners.c)：装配设备/服务准备与释放回调，真实创建成功与否由管理器报告；Control owner 不注册 CLI，诊断注册由 [产品组合根](../../../main/app_startup.c) 独立记录。
- [src/control_task/app_control_task.c](src/control_task/app_control_task.c)：Control 执行编排；[app_control_schedule.c](src/control_task/app_control_schedule.c) 实现绝对周期、跳过逾期和普通命令配额，核心业务保持独立。
- [src/io_tasks](src/io_tasks/)：独立 M0603、TOF、USB 任务循环、节拍、心跳及唤醒；Driver/Device/Access 只实现单步。
- [src/service_pool/app_work_pool.c](src/service_pool/app_work_pool.c)：唯一六成员表（Hand、Direct、OTA、Mesh、Prefs、tray_store），固定回调、执行组、间隔、实际调度及统计。

Access 仅通过自身的执行请求端口提出启用、停用或唤醒请求，不提供任意函数指针、栈、优先级或任务创建。Tasks 装配该端口，把成员映射到实际静态表；Exchange 持有组件状态快照。Main 只负责固件组合及依赖启动，不管理线程资源。BSP、Storage/Exchange、USB 端口、Desk 资源首先准备；`app_tasks_prepare()` 仅验证静态表并绑定端口，五个任务阶段 POOLS → MOTOR → CONTROL → TOF → USB 由管理器实际创建，池的客户端在各 owner 准备成功后才开放。详见[架构](../../../docs/ARCHITECTURE.md)及[资源清单](../../../docs/RESOURCES.md)。

行政分组回收在预检成功后先关闭 Control 业务入场，随后按原 USB、Control、TOF、Motor 顺序 join，后台组仍须最后释放。业务 STOP 和机电安全不是任务删除；本接口要求调用者独立确认机电安全。

快/慢成员预算为 5000/10000 微秒软诊断目标，实际最长步耗时及超预算次数由 USB status 输出，不强行打断 SDK。六个工作者总栈仍为 34816 B。

diag timing 还显示P7相对启动间隔和额外完整周期、池成员enabled/active/closing及在途年龄。任务health.running与可借用handle独立。软预算及读取诊断不触发删除/业务停止，见 [现场排障索引](../../../docs/FLOW_INDEX.md)。
