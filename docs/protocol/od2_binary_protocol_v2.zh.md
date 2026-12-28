# OD2 二进制调试协议 D2

版本：D2。整理日期：2026-12-10。移植日期：2026-12-11。

本文是 `od2` 固件与上位机之间的二进制调试接口，取代 D1 文本行协议。
状态帧偏移 31、39 和 `kb_flags` bit8 恒为 0；偏移 25 上报母线电流原始值 `kb_bus_raw`，
偏移 27 上报当前母线电流防撞阈值（不再上报 Iq 阈值），命令 `0x11` 回 `ERROR` 码 `1`。
状态帧偏移 38 上报由母线阈值反查的小桌板遇阻档位（1～4 档，0 表示现场自定义阈值）；
命令 `0x12` 按四档设置母线遇阻灵敏度，命令 `0x10` 可写入任意原始母线阈值用于精细标定。
状态帧扩展到 59 字节：偏移 43～53 上报压力膜 A/B 滤波值、空载基准、触发偏差与防撞档位，
偏移 54～57 追加 A/B 原始 ADC 计数（`-1` 无效），偏移 58 上报桌面控制器当前故障码（`0` 无故障，`0x0E`/`0x0F` 为 H01）；
触发上下限由上位机按「空载基准 ± 触发偏差」计算并钳位到 5～4085，与固件触发判定一致；
命令 `0x13` 按一档/二档/三档设置压力膜防撞灵敏度，写入 NVS 断电保持；
命令 `0x14` / `0x15` 分别重新采集压力膜 A/B 路空载基准（仅内存生效，不写 NVS）。
普通文本日志与二进制帧共用 USB Serial/JTAG，文本日志走 `stdout`，二进制帧走 `bsp_serial_port`
原始字节接口，`app_console` 的文本命令继续可用。

## 启用方式

协议默认关闭。设备启动后只提供文本终端，先通过 USB Serial/JTAG 发送：

```text
proto on
```

设备回 `proto: on` 后才输出状态帧并解析二进制命令。`proto off` 停止协议，
`proto` 查询当前状态。默认关闭时，二进制字节不会被解析，也不会产生状态帧。

桌面版和浏览器版上位机在连接后提供“开启协议”/“关闭协议”按钮，分别发送
`proto on` / `proto off`；也可以继续在终端手工切换。

## 1. 帧格式

```text
AA 55 | LEN | CMD | PAYLOAD[LEN-1] | CRC16(2B, 小端)
```

| 字段 | 长度 | 说明 |
|---|---|---|
| `AA 55` | 2 | 帧头 |
| `LEN` | 1 | `CMD + PAYLOAD` 的字节数，1..60 |
| `CMD` | 1 | 帧类型或命令 ID |
| `PAYLOAD` | `LEN-1` | 命令参数或状态数据 |
| `CRC16` | 2 | CRC16-CCITT-FALSE，覆盖 `LEN`、`CMD`、`PAYLOAD`，低字节在前 |

- 最大帧 65 字节。
- 发送端在每帧前补 `CRLF`；接收端只在行首（流开始或上一个 `\n` 之后）识别 `AA 55`，
  日志正文中的 `0xAA` 不会触发帧解析。`CRLF` 不计入帧长。
- 半帧在后续字节到达时继续组装；长度非法或 CRC 错误时丢弃当前候选帧，回到行首重新同步。
- 文本日志保持 ESP-IDF 原格式，混在帧之间；接收端按行首帧头重新同步。
- 所有多字节字段小端。

## 2. 帧类型

| CMD | 方向 | 含义 |
|---|---|---|
| `0x01` | 设备→上位机 | 状态帧，100 Hz |
| `0x10` | 上位机→设备 | 命令帧 |
| `0x81` | 设备→上位机 | ACK：`cmd_id` + `0` |
| `0x82` | 设备→上位机 | ERROR：`cmd_id` + 错误码 |

错误码：`0` BAD_ARG、`1` UNSUPPORTED、`2` REJECTED、`3` BAD_FRAME。

## 3. 状态 payload（59 字节）

| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u32 | `seq` | 递增序号 |
| 4 | u32 | `t_ms` | 设备单调毫秒 |
| 8 | i16 | `desk_mm` | 桌子高度，`-1` 无效 |
| 10 | i16 | `desk_target_mm` | 桌面定高目标，`-1` 无目标 |
| 12 | u8 | `desk_flags` | bit0 online、1 moving、2 height_valid、3 target_valid、4 error |
| 13 | i32 | `kb_pos_um` | 小桌板位置，微米 |
| 17 | i32 | `kb_target_um` | 小桌板目标，微米 |
| 21 | i16 | `kb_speed_raw` | 速度，0.1 rpm |
| 23 | i16 | `kb_iq_raw` | Iq 电流原始值 |
| 25 | i16 | `kb_bus_raw` | 母线电流原始值（有符号 i16），来自 M0603 串口 `0x02` 反馈解析，不换算 mA；原 Iq 增量字段在当前分支无数据源，已复用为母线电流 |
| 27 | i32 | `kb_collision_limit` | 母线电流防撞阈值原始值，与 `kb_bus_raw` 同量纲 |
| 31 | i8 | `kb_temp_c` | 电机温度，当前分支无数据源，恒为 0 |
| 32 | u8 | `kb_fault` | 故障码，`0x80` 为 Iq 碰撞 |
| 33 | u16 | `kb_flags` | bit0 online、1 origin、2 limit、3 moving、4 homing_failed、5 outer_limit、6 fault、7 collision、8 enabled（当前分支无数据源，恒为 0） |
| 35 | i16 | `tof_mm` | TOF 距离，`-1` 无效 |
| 37 | u8 | `tof_flags` | bit0 ready、1 sampled、2 valid、3 too_close、4 error |
| 38 | u8 | `kb_stall_level` | 小桌板母线遇阻档位，1 一档最灵敏、2 二档默认、3 三档、4 四档最钝；0 表示阈值不属于任何档位（现场自定义标定），旧固件固定为 0 |
| 39 | i32 | `kb_collision_delta` | Iq 突变碰撞阈值原始值，当前分支无数据源，恒为 0 |
| 43 | i16 | `pressure_filtered_a` | 压力膜 A 路滤波值，ADC 计数，`-1` 尚未取得 |
| 45 | i16 | `pressure_filtered_b` | 压力膜 B 路滤波值，ADC 计数，`-1` 尚未取得 |
| 47 | i16 | `pressure_baseline_a` | 压力膜 A 路空载基准，ADC 计数，`-1` 尚未建立或 A 路校准中 |
| 49 | i16 | `pressure_baseline_b` | 压力膜 B 路空载基准，ADC 计数，`-1` 尚未建立或 B 路校准中 |
| 51 | u16 | `pressure_delta` | 压力膜触发偏差，ADC 计数 |
| 53 | u8 | `pressure_level` | 压力膜防撞档位，1 一档最灵敏、2 二档、3 三档最钝；0 表示偏差不属于任何档位 |
| 54 | i16 | `pressure_raw_a` | 压力膜 A 路原始 ADC 计数（未滤波），`-1` 尚未取得或无效 |
| 56 | i16 | `pressure_raw_b` | 压力膜 B 路原始 ADC 计数（未滤波），`-1` 尚未取得或无效 |
| 58 | u8 | `desk_error_code` | 桌面控制器当前故障码，`0` 无故障；`0x0E`/`0x0F` 为 H01（工作制保护/过热保护），其余取值与 JCB35N 错误码表一致 |

帧总长 65 字节（`LEN = 60`）；100 Hz 约 6.5 KB/s。
旧版 39/43/54/58 字节状态帧仍可解析，此时压力膜字段或桌面故障码视为无效/无故障；
58 字节帧缺少桌面故障码段，偏移 58 归一为 0。

当前分支（`binary-protocol`）未合入 Iq 突变防撞改动，偏移 31、39 与 `kb_flags` bit8
恒为 0；偏移 25 已复用为母线电流原始值 `kb_bus_raw`。`kb_pos_um`、`kb_target_um`、`kb_speed_raw`
由当前契约的浮点毫米和 rpm 换算。线格式保持不变；后续如合入防撞改动，Iq 增量需另行安排字段。
偏移 38 已由保留字节改为 `kb_stall_level`，旧上位机忽略该字节即可，不影响已有字段。

## 4. 命令帧

`CMD = 0x10`，payload 第一个字节为命令 ID，其后为参数。所有多字节参数小端：
整数 i32、浮点 f32、动作 u8。需要投递给 Control 的命令在 **D2 解码和入队成功** 后回 ACK；未通过 D2 校验、命令不支持或无法投递，直接回 ERROR。
ACK 不是业务门禁通过、驱动已执行、Flash 已保存或机构已停车的证明。Control 可能随后拒绝；观察后续状态和真实反馈。主动状态查询等本地处理项按该命令自己的返回逻辑。

### 4.1 命令总表

| ID | 命令 | 参数 | 范围 |
|---|---|---|---|
| `0x01` | `DESK_MOTION` | u8 动作 | 0 stop、1 up、2 down、3 emergency_stop |
| `0x02` | `DESK_HEIGHT` | i32 mm | 630..1221 |
| `0x03` | `DESK_GEAR_RUN` | i32 档位 | 1..4 |
| `0x04` | `DESK_GEAR_SAVE` | i32 档位 | 1..4 |
| `0x05` | `DESK_SPEED_LIMIT` | i32 | 0..255，仅桌面空闲 |
| `0x06` | `DESK_RUN_SPEED` | i32 | 0..255 |
| `0x07` | `KEYBOARD_POSITION` | f32 mm | 普通目标 0..225 mm；0 为普通定位，不是 HOME |
| `0x08` | `KEYBOARD_SPEED` | i32 rpm | 1..210 |
| `0x09` | `KEYBOARD_ACCELERATION` | i32 ms/rpm | 0..255 |
| `0x0A` | `KEYBOARD_STOP` | 无 | - |
| `0x0B` | `KEYBOARD_EMERGENCY_STOP` | 无 | - |
| `0x0C` | `KEYBOARD_HOME` | 无 | - |
| `0x0D` | `KEYBOARD_CLEAR_FAULT` | 无 | - |
| `0x0E` | `STATE_GET` | 无 | - |
| `0x10` | `KEYBOARD_COLLISION_LIMIT` | i32 母线电流阈值 | 1..32767；BLE `keyboard_speed_loop_stall_current_raw`、USB `keyboard stall-current` 为同一参数 |
| `0x11` | `KEYBOARD_COLLISION_DELTA` | i32 Iq 突变阈值 | 当前分支不支持，回 `ERROR` 码 `1` |
| `0x12` | `KEYBOARD_STALL_LEVEL` | i32 母线遇阻档位 | 1..4；一档 1000、二档 1400、三档 1800、四档 2200 raw |
| `0x13` | `PRESSURE_LEVEL` | i32 压力膜防撞档位 | 1..3；一档 200、二档 400、三档 800 delta |
| `0x14` | `PRESSURE_CALIBRATE_A` | 无 | 重新采集压力膜 A 路空载基准，不写 NVS |
| `0x15` | `PRESSURE_CALIBRATE_B` | 无 | 重新采集压力膜 B 路空载基准，不写 NVS |

### 4.2 桌子命令

#### `0x01` DESK_MOTION

- `up` / `down`：持续运动，直到收到 `stop` 或 `emergency_stop`。
- `stop` / `emergency_stop`：请求普通停止 / 急停，协议 ACK 不等于物理轴已经停稳。
- 固件映射：`APP_CMD_DESK_UP` / `DESK_DOWN` / `DESK_STOP` / `DESK_EMERGENCY_STOP`。

```text
up              AA 55 03 10 01 01 6F 7F
down            AA 55 03 10 01 02 0C 4F
stop            AA 55 03 10 01 00 4E 6F
emergency_stop  AA 55 03 10 01 03 2D 5F
```

#### `0x02` DESK_HEIGHT

- 设置绝对高度并启动移动；成功后状态帧 `desk_target_mm` 有效。
- 固件映射：`APP_CMD_DESK_HEIGHT`。

```text
900 mm          AA 55 06 10 02 84 03 00 00 75 40
```

#### `0x03` DESK_GEAR_RUN

- 运行档位，联动桌面高度与小桌板位置。
- 固件映射：`APP_CMD_DESK_GEAR_RUN`。

```text
档位 2          AA 55 06 10 03 02 00 00 00 D5 49
```

#### `0x04` DESK_GEAR_SAVE

- 保存当前桌面高度与小桌板位置到指定档位。
- 固件映射：`APP_CMD_DESK_GEAR_SAVE`。

```text
保存档位 2      AA 55 06 10 04 02 00 00 00 01 2E
```

#### `0x05` DESK_SPEED_LIMIT

- 桌面速度上限；桌面运动中设置会被拒绝。
- 固件映射：`APP_CMD_DESK_SPEED_LIMIT`。

```text
128             AA 55 06 10 05 80 00 00 00 00 B4
```

#### `0x06` DESK_RUN_SPEED

- 桌面运行速度。
- 固件映射：`APP_CMD_DESK_RUN_SPEED`。

```text
128             AA 55 06 10 06 80 00 00 00 D2 5A
```

### 4.3 小桌板命令

#### `0x07` KEYBOARD_POSITION

- 绝对位置，单位 mm；`0` 仍为普通定位，依赖已有有效原点。需要实际触限回零时使用专用 `0x0C KEYBOARD_HOME`。
- 必须已建立原点（`kb_flags` bit1），否则拒绝。
- 普通目标上限 225 mm；230 mm 结构极限只用于外伸接近末端时的堵转归类，普通目标不得指向 230。外伸中途或内收方向的阻挡上报碰撞 `0x80`，不会改写位置。
- 外伸结构上限锁存后禁止继续外伸，允许收回和重新回零。
- 固件映射：`APP_CMD_KEYBOARD_POSITION`。

```text
100 mm          AA 55 06 10 07 00 00 C8 42 C0 DA
```

#### `0x08` KEYBOARD_SPEED

- 小桌板速度上限，单位 rpm。
- 固件映射：`APP_CMD_KEYBOARD_SPEED`。

```text
120 rpm         AA 55 06 10 08 78 00 00 00 F4 8F
```

#### `0x09` KEYBOARD_ACCELERATION

- 速度环加速度，单位 ms/rpm。
- 固件映射：`APP_CMD_KEYBOARD_ACCELERATION`。

```text
10              AA 55 06 10 09 0A 00 00 00 B8 8A
```

#### `0x0A` KEYBOARD_STOP

- 受控停止。
- 固件映射：`APP_CMD_KEYBOARD_STOP`。

```text
AA 55 02 10 0A C5 00
```

#### `0x0B` KEYBOARD_EMERGENCY_STOP

- 请求小桌板急停；投递、驱动反馈和机构停稳分别确认。
- 固件映射：`APP_CMD_KEYBOARD_EMERGENCY_STOP`。

```text
AA 55 02 10 0B E4 10
```

#### `0x0C` KEYBOARD_HOME

- 机器回零，必须实际触发 GPIO41 低有效限位。
- 上电时若 GPIO41 已稳定触发，直接进入限位停稳确认；不为释放开关先外伸。未触限时才按回零流程寻找机械限位。
- 固件映射：`APP_CMD_KEYBOARD_HOME`。

```text
AA 55 02 10 0C 03 60
```

#### `0x0D` KEYBOARD_CLEAR_FAULT

- 清除反馈安全后由软件锁存的可恢复故障，包括 Iq 碰撞 `0x80`。
- 固件映射：`APP_CMD_KEYBOARD_CLEAR_FAULT`。

```text
AA 55 02 10 0D 22 70
```

#### `0x10` KEYBOARD_COLLISION_LIMIT

- 设置小桌板母线电流防撞阈值，单位为协议母线电流原始值，范围 1..32767。
- 当前分支由母线电流阈值参与外伸和收回双向遇阻判定，不再依赖 Iq 电流判据。
- 与 BLE、键盘共用同一参数；变更后自动写入 ESP32 NVS，运动期间延迟到空闲保存。
- 固件映射：`APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT`。

```text
1400            AA 55 06 10 10 78 05 00 00 ...
```

#### `0x11` KEYBOARD_COLLISION_DELTA

- 当前分支未接入该命令，固件直接回 `ERROR` 码 `1`（UNSUPPORTED），不修改电机侧契约；
  以下说明保留给后续合入防撞改动时使用。
- 设置 Iq 相对运行基线的突变阈值，单位为协议 Iq 电流原始值，范围 1..32767。
- 运动开始后有 200 ms 起步屏蔽；屏蔽结束后连续 3 个新样本满足增量且位置不推进时触发。
- 与 BLE、键盘共用同一参数；变更后自动写入 ESP32 NVS，运动期间延迟到空闲保存。
- 固件映射：`APP_CMD_KEYBOARD_COLLISION_DELTA`。

```text
2048            AA 55 06 10 11 00 08 00 00 ...
```

#### `0x12` KEYBOARD_STALL_LEVEL

- 用一档/二档/三档/四档语义设置母线遇阻阈值，避免上位机记忆原始电流值。
- 档位与阈值映射（母线电流原始值）：一档 `1000` raw（最灵敏）、二档 `1400` raw（出厂默认）、三档 `1800` raw、四档 `2200` raw（最钝）。
- 档位只写入 `0x10` 所用的同一个母线电流阈值参数，因此断电后随参数表一起恢复；状态帧偏移 38 回读当前档位。
- 档位取值 `1..4` 之外（含 `0`、`5`）回 `ERROR` 码 `0`（BAD_ARG），阈值保持不变。
- 现场用 `0x10` 或 USB `keyboard stall-current` 改成档位表以外的值后，偏移 38 上报 `0`（自定义），
  再用 `0x12` 可随时回到任一档位。
- 与 BLE `keyboard_speed_loop_stall_level`、USB `keyboard stall-level` 共用同一参数；
  档位只改变母线电流遇阻阈值，外伸 230 mm 结构极限与收回普通遇阻语义均不变。
- 固件映射：`APP_CMD_KEYBOARD_STALL_LEVEL`。

```text
一档            AA 55 06 10 12 01 00 00 00 ...
二档            AA 55 06 10 12 02 00 00 00 ...
三档            AA 55 06 10 12 03 00 00 00 ...
四档            AA 55 06 10 12 04 00 00 00 ...
```

#### `0x13` PRESSURE_LEVEL

- 用一档/二档/三档语义设置压力膜防撞触发偏差，避免上位机记忆 ADC 原始计数。
- 档位与偏差映射：一档 `200`（最灵敏）、二档 `400`（出厂默认）、三档 `800`（最钝）；暂定值需实机标定。
- 档位写入 NVS（命名空间 `od2_press`），断电后保持；上电无记录或数值越界时回退二档。
- 档位取值 `1..3` 之外（含 `0`、`4`）回 `ERROR` 码 `0`（BAD_ARG），偏差保持不变；NVS 写入失败同样回执失败且不生效。
- 状态帧偏移 51 回读当前偏差，偏移 53 回读档位；当前只有档位命令，无原始偏差精调命令，偏移 53 理论上不会出现 `0`，保留 `0` 语义给现场自定义场景。
- 与 USB `pressure level` 共用同一参数；档位只改变触发偏差，采样、滤波、空载基准和回退逻辑均不变。
- 固件映射：`APP_CMD_PRESSURE_LEVEL`。

```text
一档            AA 55 06 10 13 01 00 00 00 ...
二档            AA 55 06 10 13 02 00 00 00 ...
三档            AA 55 06 10 13 03 00 00 00 ...
```

#### `0x14` PRESSURE_CALIBRATE_A

- 重新采集压力膜 A 路空载基准（无参数），成功后替换旧基准，新基准可高于或低于旧值；B 路不受影响。
- 仅压力保护处于空闲时受理；校准窗口要求空载、桌面与小桌板静止、控制空闲、反馈有效且样本不饱和，
  约 100 ms 完成，2 s 超时或中途运动失败并保留旧基准。
- D2 ACK 只表示命令已投递，并不证明校准已开始；校准期间状态帧偏移 47 `pressure_baseline_a` 上报 `-1`，
  成功后上报新基准，失败或超时恢复旧基准。
- 基准只在内存中生效，不写入 NVS；断电后按现有自动学习重新建立。
- 该命令不是运动命令，保护事务进行中由保护组件拒绝并记录日志。
- 与 USB `pressure calibrate a` 共用同一逻辑；固件映射：`APP_CMD_PRESSURE_CALIBRATE_A`。

```text
校准 A          AA 55 02 10 14 ...
```

#### `0x15` PRESSURE_CALIBRATE_B

- 重新采集压力膜 B 路空载基准（无参数），行为与 `0x14` 对称，只影响状态帧偏移 49 `pressure_baseline_b`。
- 基准只在内存中生效，不写入 NVS；与 USB `pressure calibrate b` 共用同一逻辑。
- 固件映射：`APP_CMD_PRESSURE_CALIBRATE_B`。

```text
校准 B          AA 55 02 10 15 ...
```

### 4.4 通用命令

#### `0x0E` STATE_GET

- 设备立即补发一帧状态帧，然后回 ACK。

```text
AA 55 02 10 0E 41 40
```

### 4.5 应答与错误码

ACK payload 为 `cmd_id + 0`；ERROR payload 为 `cmd_id + 错误码`。

```text
ACK KEYBOARD_POSITION    AA 55 03 81 07 00 E1 8A
ERR KEYBOARD_POSITION    AA 55 03 82 07 00 B1 D3
```

| 值 | 含义 |
|---|---|
| 0 | `BAD_ARG` 参数非法或越界 |
| 1 | `UNSUPPORTED` 命令 ID 不支持 |
| 2 | `REJECTED` 系统通知不可用 |
| 3 | `BAD_FRAME` 帧格式或 CRC 错误 |

### 4.6 上位机入口

| 指令 | 桌面版 | 浏览器版 |
|---|---|---|
| `DESK_MOTION` | 上升/下降按住、停止、急停 | 同左 + `↑`/`↓`/空格/`Esc` |
| `DESK_HEIGHT` | 定高输入 + 运行 | 定高输入 + 700/900/1100 快捷按钮 |
| `DESK_GEAR_RUN/SAVE` | 档位 1..4 保存/运行 | 同左 |
| `DESK_SPEED_LIMIT/RUN_SPEED` | 速度上限/运行速度设置 | 速度上限设置 |
| `KEYBOARD_POSITION` | 目标距离 + 滑块 | 目标距离 + 滑块 + 0/50/100/150/200/225 快捷按钮 |
| `KEYBOARD_SPEED/ACCELERATION` | 速度、加速度设置 | 同左 |
| `KEYBOARD_COLLISION_LIMIT` | 母线防撞阈值输入（原始值） | 母线防撞阈值输入 |
| `KEYBOARD_STALL_LEVEL` | 母线防撞档位 1～4 下拉 | 母线防撞档位 1～4 下拉 |
| `PRESSURE_LEVEL` | 压力膜防撞档位 1～3 下拉 | 压力膜防撞档位 1～3 下拉 |
| `PRESSURE_CALIBRATE_A/B` | 压力膜分组“校准 A 路”“校准 B 路”按钮；固件调试“压力校准 A/B”文本入口 | 压力膜分组“校准 A 路”“校准 B 路”按钮；固件调试同名文本入口 |
| `KEYBOARD_STOP/EMERGENCY_STOP` | 停止/急停 | 同左 |
| `KEYBOARD_HOME` | 物理回零 | 专用 HOME 按钮；普通 0 mm 定位不要映射到 HOME |
| `KEYBOARD_CLEAR_FAULT` | 清障 | 清障 |
| `STATE_GET` | 手动命令区 | 无 |

## 5. 与文本命令共存

- `app_console` 读取 USB 字节时先交给二进制帧状态机；返回 true 的帧字节不回显、不进入文本行。
- 上行状态帧、ACK、ERROR 发送前补 `CRLF`；上位机命令帧发送前也补 `CRLF`，确保对端在行首识别帧头。
- 非帧字节仍按原逻辑处理，`help`、`status`、`motorcfg`、`keyboard` 等文本命令保持不变。
- 二进制帧通过 `bsp_serial_port` 原始字节接口整帧写入，不经过 `stdout` 的 `LF → CRLF` 行尾转换；
  文本日志继续走 `stdout`，两者共用 USB Serial/JTAG 驱动发送队列，避免帧被日志截断或帧内 `0x0A` 被改写。
- `STATE_GET` 立即补发一帧状态并回 ACK。

## 6. 波形对应

| 波形 | 字段 |
|---|---|
| 桌子高度 | `desk_mm` |
| 小桌板位置 | `kb_pos_um / 1000` |
| TOF 距离 | `tof_mm` |
| 小桌板速度 | `kb_speed_raw / 10` rpm |
| 电流与阈值 | `kb_iq_raw`、`kb_bus_raw`、`kb_collision_limit`、`kb_collision_delta` |
| 遇阻档位 | `kb_stall_level`（1～4，0 表示自定义阈值） |
| 压力膜 A/B 路计数 | 各自独立单轴图：原始值 `pressure_raw_a/b` 细线、滤波值 `pressure_filtered_a/b` 实线、基准 `pressure_baseline_a/b` 虚线、触发上下限 `pressure_baseline_a/b ± pressure_delta` 点划线 |
| 压力膜 A/B 路电压 | 各自独立单轴图（mV）：原始值与滤波值按 `raw × 3300 / 4095` 换算（12 bit ADC、12 dB 衰减），阈值参考线同比例换算，避免与计数混用双 Y 轴 |
| 压力膜档位 | `pressure_level`（1～3，0 表示自定义偏差） |
| 碰撞触发 | `kb_flags` bit7 或 `kb_fault == 0x80` |

## 7. 浏览器上位机

浏览器版位于固件工程根目录 `ble_access/index.html`，使用 Web Serial 连接同一 COM 口，
解析 D2 帧、绘制九张波形并提供快捷控制，其中电机电流图同时绘制 `kb_iq_raw` 与偏移 25 的
母线电流 `kb_bus_raw`；小桌板卡片提供“遇阻档位”下拉（1～4 档，1000/1400/1800/2200 raw）
与母线防撞阈值输入，压力膜提供“压力档位”下拉（1～3 档）、“校准 A 路/校准 B 路”按钮
与 A/B 计数、A/B 电压四张独立波形。需要通过 `localhost` 打开：

```bash
cd od2_ble
python -m http.server 8000
```

然后访问 `http://localhost:8000/index.html`。
