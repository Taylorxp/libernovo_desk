# od2_serial_protocol

USB Serial/JTAG 上的 D2 二进制调试协议，负责：

- 按 10 ms 名义任务间隔输出状态帧（实际频率受采样、调度和串口写耗时影响）（桌高、小桌板位置/速度/Iq 电流/母线电流原始值/TOF/故障位/母线防撞阈值/母线遇阻档位/压力膜遥测）。
- 解析下行命令帧，映射为统一 `od2_command_t` 并发布到控制服务。
- 支持设置母线防撞阈值 `0x10`（与 BLE/键盘共用参数并写入 NVS）。
- 支持按母线遇阻档位设置 `0x12`（1..4 档，分别写入 1000/1400/1800/2200 raw，与 `0x10` 共用同一参数）。
- 支持按压力膜防撞档位设置 `0x13`（1..3 档，分别写入触发偏差 200/400/800，写入 NVS 断电保持）。
- 状态帧偏移 43～53 上报压力膜 A/B 滤波值、空载基准、触发偏差与档位，供上位机绘制波形。
- 状态帧偏移 25 复用为母线电流原始值 `kb_bus_raw`（当前分支原 Iq 增量字段没有数据源）；
  电机温度和 Iq 突变阈值字段保留，但当前分支没有数据源恒为 0；
  `0x11` 突变阈值命令回 `ERROR` 码 `1`（UNSUPPORTED）。
- 状态帧偏移 38 原为保留字节，现上报由母线阈值反查的遇阻档位 1..4（0 表示阈值不属于任何档位）。
- 回复 ACK / ERROR。

## 与 console 的关系

协议**不另建 USB 读取任务**，而是复用 `od2_console` 的读取循环。协议默认关闭，
`proto on|off` 是 console 的内置命令，协议组件只注入开关回调：

1. `od2_serial_protocol_register()` 向 console 注入 `protocol_control` 回调，不注册字节钩子、不创建任务；
2. `od2_console_start()` 启动终端任务，逐字节读取 USB；
3. 在终端执行 `proto on` 后，console 调用回调，才注册字节钩子并创建名义间隔 10 ms 的状态帧任务；
4. console 把每个字节先交给字节处理器；返回 true 的帧字节不回显、不进入文本行；
5. 执行 `proto off` 后注销字节钩子，任务在下一个周期自行退出。

启动顺序：

```text
od2_serial_protocol_register()
od2_console_start()
```

需要协议时，在终端手动执行：

```text
proto on
```

文本命令（`help`、`status`、`motorcfg`、`keyboard` 等）始终保持可用。

## 默认关闭时的行为

- 不注册字节钩子，二进制帧不会被解析，二进制命令会被当作普通文本字节处理。
- 不创建状态帧任务，不会周期输出 `AA 55` 帧。
- 桌面版和浏览器版上位机在连接后提供“开启协议”/“关闭协议”按钮，分别发送
  `proto on` / `proto off`；也可以继续在终端手工切换。

## 帧格式

```text
AA 55 | LEN | CMD | PAYLOAD | CRC16(小端)
```

详细字段、命令 ID 和示例见 `docs/protocol/od2_binary_protocol_v2.zh.md`。

## 资源

| 项目 | 值 |
|---|---|
| 任务栈 | 4096 字节（内部 RAM） |
| 任务优先级 | 3 |
| 状态帧周期 | 10 ms |
| 状态帧长度 | 65 字节（payload 59 字节，含压力膜遥测 15 字节与桌面故障码 1 字节） |

## 依赖

- `od2_console`：字节钩子与文本通道。
- `od2_desk_service`、`od2_keyboard`、`od2_tof_service`、`od2_pressure_guard`：状态快照。
- `od2_exchange`：类型化命令投递到 Control，D2 线协议不因内部路由变更而改动。
- `od2_platform`：日志宏。
