# USB 文本终端

`od2_console` 在 USB Serial/JTAG 上提供文本命令，不实现 USB adapter 二进制协议。

终端只实现通用行编辑、命令注册和基础命令 `help`、`version`、`reboot`，不依赖任何业务模块。业务模块必须在 `od2_console_start()` 前通过 `od2_console_register_command()` 注册命令。

输入行按字符回显，支持退格和 `CR`、`LF`、`CRLF` 行结束符。帮助内容按行输出，不依赖单次大块 TX RingBuffer 写入。控制台任务使用 4096 字节静态栈。

桌面高度、停止、档位、键盘位置、停止、跟随、联动和 `status` 由 `od2_diagnostics` 的终端适配文件注册；运动意图通过 `od2_exchange_command()` 进入固定 Control 端点；查询读取快照，投递成功不代表动作完成。
