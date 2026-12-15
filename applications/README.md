# 应用层

应用层组合驱动、协议和平台资源，实现桌面、小桌板、随动、BLE、手控器和持久化产品行为。应用组件不得直接访问芯片寄存器。

模块之间使用 `od2_sys_notify` 的固定消息池和组件自有队列传递低频命令、状态变化和故障事件；只读快照可直接通过公开查询接口获取。高频驱动通信留在驱动任务内，不进入系统通知组件。

当前组件：

- `od2_contracts`：跨模块命令、状态、错误码和事件载荷。
- `od2_sys_notify`：适配 OA_RC 架构的静态消息池、组件队列、发布订阅、请求响应和定时事件。
- `od2_supervisor`：记录组件初始化和故障状态。
- `od2_control`：统一命令仲裁、档位双轴控制、随动调度和终端业务命令注册；在自身控制任务中消费事件队列。
- `od2_desk_service`：JCB35N 桌面应用状态机。
- `od2_keyboard`：键盘小桌板驱动注册、回零、定位和 225/230 mm 边界状态机。
- `od2_follow_service`：TOF 距离跟随状态机。
- `od2_tof_service`：按实际配置数量采样 GP2AP04VT，当前为单路。
- `od2_hand_controller`：六键手势（含本地童锁）和三数码管桌高显示。
- `od2_ble`：BLE 直连、Mesh、OTA 和统一通知生命周期。
- `od2_console`：USB Serial/JTAG 通用行编辑、命令注册和基础命令终端。
- `od2_serial_port`：USB Serial/JTAG 原始字节通道；文本日志继续走 stdout，二进制帧走独立原始写接口。
- `od2_serial_protocol`：USB 二进制调试协议，默认关闭；终端执行 `proto on` 后复用 console 字节通道，通过原始字节接口输出 50 Hz 状态帧并处理下行命令。
- `od2_AppStored`：四档位置和键盘速度参数持久化。

新增任务、队列或缓冲区前必须完成 RAM 和栈最坏路径评估，并保留资源水位日志。
