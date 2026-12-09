# 统一控制

`od2_control` 消费 USB、手控器、BLE 直连和 Mesh 的命令，串行执行运动仲裁、档位联动、安全收回和跟随调度。

`src/od2_control_console.c` 作为控制模块的终端适配层，向 `od2_console` 注册 `height`、`desk`、`keyboard` 和 `status`；所有动作通过 `od2_sys_notify` 进入控制任务，不直接调用驱动。

控制组件持有自己的 `sys_notify_message_t` 静态队列并在控制任务内消费；订阅回调不运行在 Broker 任务中。

手控器 SW6 和远端一次性命令 `keyboard_follow_start=true` 都启动一次距离随动，设备直接回复是否受理；旧字段 `keyboard_follow_mode=true` 仅作为兼容别名。手控器触发随动不修改升降联动，`keyboard_tray_lift_coordination` 只切换升降联动。

`keyboard_follow_safe_distance_mm` 同时是一次随动最终保持距离，范围 15～50 mm，默认 20 mm，保存到 ESP32 NVS。

档位 1～3 执行原有联动流程；档位 4 当前为保留空操作，所有输入来源均不启动运动、不保存档位，也不打断正在执行的档位流程。

手控器档位 1～3 保存成功后，控制层更新只读保存序号和档位号，供手控器显示 `5-X` 成功反馈；BLE 和 USB 保存不触发本机数码管提示。

手控器童锁状态随 `od2_control_snapshot()` 以 `hand_child_lock` 字段发布，供 BLE 根字段 `keypad_child_lock` 和串口 `status` 回显；童锁只限制本地按键，控制层不拦截远程命令。

档位联动规则：桌高差不超过 50 mm 时先到位小桌板再升降；超过 50 mm 时先物理回零、再升降、最后恢复小桌板目标。联动开启且小桌板超过 150 mm 时，手动桌面动作先收到 150 mm 安全端。

桌面、键盘和档位动作分别记录受理请求与执行终态。目标未到达、桌面/键盘故障、外端堵转、超时或被新命令替代时发送异步失败事件；失败仅锁存本次动作，不阻断下一笔合法命令。手动命令执行期间暂时挂起自动跟随，避免自动目标覆盖 adapter 指令。

档位 Action 支持 `gear_request_id` 和 `gear_cancel_request_id`，通过 `od2_control_snapshot()` 发布协议版本、双轴目标、执行状态、四组持久化档位以及当前小桌板和桌面速度配置；BLE 不直接访问控制任务内部变量。

控制任务为 6144 字节静态栈、10 ms 节拍、8 条系统通知消息队列。任务在自身上下文消费命令，只直接调用应用状态机，不访问芯片寄存器。
