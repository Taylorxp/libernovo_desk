# 主程序：产品装配与启动

[app_main.c](app_main.c) 是组合根；六个自建工作者的资源及入口只在[任务表](../components/application/tasks/src/core/od2_task_table.c)定义。表的行是静态资源，不表示同时启动。组合根负责建立静态交换通道、初始化 NVS/板级资源、注册具体 M0603 适配器、启动各组件并记录降级。具体电机适配实现属于 [hardware/device](../components/hardware/device/)，而不是 Control 或 USB；[领域服务](../components/application/domain_services/)只面对小桌板语义。

本机默认启动 USB 文本终端；D2 是同一个 USB 工作者的可选模式，不会额外启动线程。组件记录 READY 表示其软件入口成功，而非传感器读数新鲜、两轴已经静止或 OTA 已获业务验收。实际启动先后及错误路径以本文件对应提交的 C 代码为准。见[总体架构](../docs/ARCHITECTURE.md)和[资源清单](../docs/RESOURCES.md)。
