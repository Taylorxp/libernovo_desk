# USB 文本终端

`app_console` 在 USB Serial/JTAG 上提供文本命令，不实现 USB adapter 二进制协议。

终端只实现通用行编辑、命令注册和基础命令 `help`、`version`、`reboot`，不依赖任何业务模块。业务模块必须在 `app_console_prepare()` 前通过 `app_console_register_command()` 注册命令。

输入行按字符回显，支持退格和 `CR`、`LF`、`CRLF` 行结束符。帮助内容按行输出，不依赖单次大块 TX RingBuffer 写入。控制台任务使用 4096 字节静态栈。

桌面高度、停止、档位、键盘位置、停止、跟随、联动和 `status` 由 [app_control_console.c](app_control_console.c) 注册；实际类型化入口 app_exchange_submit 进入固定Control端点并返回queued/rejected-at-ingress及reason和trace_id。查询由 [app_diagnostic_console.c](app_diagnostic_console.c) 独立呈现，投递成功不代表动作完成。

## [D2](d2.md) 与终端共享执行线程

D2 开启时，终端在每次 USB 读取前按协议给出的下次期限推进周期状态。字节解析、请求 ACK、周期状态与交互文本都由同一线程产生；硬件日志仍使用 SDK 的驱动输出机制。长诊断命令或 USB 背压可延迟 D2 状态，不让别的执行池等待诊断。停终端时等待当前操作和工作者挂起，再删除线程、释放 USB；没有确定的最坏停止时间。重新启动默认不主动上报 D2。

按需文本诊断：diag boot|trace|fault|config|timing，详情见 [现场排障索引](../../../../docs/FLOW_INDEX.md)。固定32条阶段事件，回零实际阶段、反馈年龄、保护/维护首因、配置与在途owner分别来自真实责任模块；不触发新的SDK或硬件操作，D2线格式保持。
