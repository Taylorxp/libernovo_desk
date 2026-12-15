# 统一控制应用

`od2_control` 消费 USB 串口、BLE、Mesh、手控器和其他来源的统一命令，推进桌面、小桌板、TOF 与随动状态机。

运动类命令入口以 `od2_desk_service` 已启动且快照 `online=true` 为就绪条件，不再使用固定 5 s 启动保护。桌面服务可受理后直接放行方向、定高、档位和位置命令；小桌板回零和故障门禁仍按原状态机执行。

随动开关由 `OD2_CMD_FOLLOW_SET` 的布尔值直接控制 ON/OFF，不再采用完成一次后自动关闭的语义。控制任务在桌面升降期间继续运行随动监控，仅在用户手动控制小桌板时暂停当前自动周期。

随动高度差通过 `keyboard follow-delta <10..800>`、BLE `keyboard_follow_height_delta_mm` 和 adapter `desk.keyboard/follow_height_delta_mm` 修改，默认 20 mm，并保存到 NVS。安全距离使用 15..50 mm 范围，默认 30 mm。

随动开启时，档位流程只发送桌面高度命令，不执行档位保存的小桌板位置。桌面实际变化达到阈值后由随动接管；升降联动已删除，随动关闭时档位按保存的双轴目标执行。

手动小桌板位置、回零、停止或急停会取消当前自动随动周期，但不会关闭随动模式。新的合格桌高变化仍会重新触发。回零失败时驱动失能等待 GPIO41，控制层按原请求上报失败；恢复完成并确认电流环后才允许新的随动或位置动作。

控制任务保留 10 ms 命令响应节拍，但随动采用分阶段调度：关闭时跳过随动和 TOF 复制，等待桌高时由新反馈样本或 1000 ms 心跳驱动，自动周期执行时按 50 ms 推进。心跳仍使用带有效时间和动态状态的桌高快照，不绕过 1200 ms 失联保护。

随动开关只由 `od2_follow_service` 保存权威值，控制层不再维护重复副本。USB 串口、手控器、BLE 和 adapter 的命令受理后统一发布 `OD2_EVENT_STATE_CHANGED`，覆盖随动开关、随动安全距离、高度差、小桌板速度/加速度/堵转阈值、桌面速度和档位配置。

手控器童锁状态随 `od2_control_snapshot()` 以 `hand_child_lock` 字段发布，供 BLE 根字段 `keypad_child_lock` 和串口 `status` 回显；童锁只限制本地按键，控制层不拦截远程命令。

串口 `status` 和 BLE 状态同时显示 Iq 原始值、Iq 有效性、堵转阈值、软件故障锁存和模式握手失败状态，用于区分硬件故障、模式恢复失败与回零恢复锁存。

小桌板遇阻灵敏度用 `keyboard stall-level <1..3>` 设置，一档最灵敏、三档最钝，分别对应 Iq 绝对阈值 5120/6144/6656 raw；`keyboard stall-current <raw>` 仍保留用于精细标定。档位命令最终只写入同一个 `speed_loop_stall_current_raw` 参数，因此断电后随参数表一起恢复；串口 `status` 的 `keyboard_protection` 行新增 `stall_level` 字段，0 表示当前阈值不属于任何档位。

压力膜防撞灵敏度用 `pressure level <1..3>` 设置，一档最灵敏、三档最钝，分别对应触发偏差 200/400/800 ADC 计数；档位由压力保护组件换算后写入独立 NVS（`od2_press` 命名空间）断电保持。A/B 两路空载基准用 `pressure calibrate a`、`pressure calibrate b` 分别重新采集，允许高于或低于旧基准，仅内存生效、不写 NVS。串口 `status` 的 `pressure_protection` 行回显滤波值、基准、偏差和档位，串口协议状态帧偏移 43～53 同步上报供上位机绘制波形。
