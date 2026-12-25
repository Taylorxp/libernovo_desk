# 进度停滞看门狗启动宽限 200ms 误杀小桌板起步（2026-12-24，已修复并实机验证）

- 现象：`log_20261224171454.log`、`log_20261224173058.log` 两份日志共 17 次 `Speed-loop progress stall` 判受阻（0x100A），小桌板起步位移不足 0.1mm 即被杀停，档位/随动大量失败；重试同位置有时成功，成败差几十毫秒。
- 原因（直接证据，帧级）：速度环激活后电机需 130~200ms、Iq 爬到约 -300~-390mA 突破静摩擦，而 `PROGRESS_STALL_START_GRACE_MS=200ms` 从速度环激活起算（模式切换握手 150~175ms 期间跟踪被重置），裕量 0~70ms；叠加 20~50ms 反馈帧处理延迟，停滞#1（17:31:28）位置已推进 0.12mm 超阈值但帧未及时处理、停滞#2（17:31:35）推进 0.045mm 差 1.5 tick，均被判死；对照组 17:31:41 同样挣扎 130ms 后解脱，仅余量约 35ms。
- 解决：`drivers/od2_m0603/od2_m0603_link.c` 的 `PROGRESS_STALL_START_GRACE_MS` 由 200ms 放宽到 400ms，覆盖挣扎期加帧延迟并留负载/温度余量；只影响"未观察到有效推进"的启动阶段，推进确认后的 120/300/700ms 窗口不变；真实硬堵转仍由母线判据（500ms/标定电流）兜底，400ms < 500ms 无保护空窗。`drivers/od2_m0603/README.md` 同步描述。
- 证据：`log_20261224175858.log`（新固件）全程 0 次 `Speed-loop progress stall`，20+ 次 `Gear completed`，档位外伸/回缩/到位正常。
- 遗留事项：① 该日志暴露母线遇阻阈值 600 raw（约 73mA）远低于运行包络，巡航中 4 次误触发（其中 2 次外伸被锁存 230mm 结构极限报 0x1003），疑似标定/配置失误，需查阈值来源并按 3000mA 标定值重设验证；② 电机巡航 Iq 常达 -1000~-1130mA 且两次误触发在约 190mm 处，建议检查该行程段导轨/线缆；③ 2026-12-21 日志发现的"旧 `motion_failure` 锁存污染下一轮档位"缺陷本轮未复现但代码未修，见 pitfalls.md。

# 非随动模式外伸接入 TOF 近障避障（2026-12-21，已修复并实机验证）

- 需求：TOF 避障此前只在随动模式生效，非随动外伸（手动位置命令、档位联动小桌板阶段）只有母线电流、进度停滞和电机 0x08 故障位判据；用户确认非随动外伸也应生效。
- 用户确认边界：复用随动安全距离 `follow_safe_distance_mm`（默认 30 mm，15..50 mm）；命中上报新增 `OD2_ERROR_TOF_OBSTACLE=0x1010`；覆盖全部非随动外伸路径（含档位小桌板阶段和随动开启被手动位置命令接管期间）；不锁存 `outer_limit_reached`，仅终止本次运动，障碍移除后新命令可继续控制。
- `applications/od2_contracts/include/od2_contracts.h`：`od2_error_code_t` 新增 `OD2_ERROR_TOF_OBSTACLE = 0x1010`。
- `applications/od2_control/src/od2_control.c`：
  - 新增静态状态 `s_tof_obstacle_triggered`、`s_tof_distance_history_mm[3]`、`s_tof_distance_history_count`、`s_tof_distance_history_sample_ms` 和 `s_tof_outward_min_delta_mm=0.5F`。
  - 新增 `prv_reset_tof_distance_history()`、`prv_filtered_tof_distance()`：读取 `od2_tof_service_get_status`，只取 200 ms 内新鲜样本，跨槽取最近距离，`too_close` 立即返回，普通距离按新帧序号积累三帧中值；无有效样本清历史返回 false。
  - 新增 `prv_guard_tof_outward()`：控制任务每 10 ms 拍在快照后调用；判定 `motion_cycle_id==0 && moving && target_mm > position_mm + 0.5F` 的普通定位外伸（随动周期、内收、回零放行）；三帧中值 `<= follow_safe_distance_mm` 或 `too_close` 时调用 `od2_keyboard_stop_motion()`，打印 `TOF obstacle stop`，以 `ESP_FAIL + OD2_ERROR_TOF_OBSTACLE` 结束活跃的小桌板位置操作；档位处于小桌板阶段时调用 `fail_gear_sequence(ESP_FAIL, OD2_ERROR_TOF_OBSTACLE)` 统一停桌面、进入 `GEAR_FAULT`、清理档位运动状态并结束档位操作，避免 1 s 后重发目标。触发锁存在离开外伸状态（停稳）后解除并打印 `TOF obstacle guard rearmed`。
  - `od2_control_start()` / `od2_control_stop()` 复位触发锁存与距离历史。
- 不变项：随动服务状态机、驱动母线/进度/故障位遇阻判据、状态帧协议格式、档位保存和其他配置均未改；无有效 TOF 样本时不拦截外伸。
- 资源影响：新增约 20 字节静态状态，无新增任务、队列、缓冲区或动态内存；控制任务每拍增加一次 TOF 快照读取和少量比较。
- 文档同步：`applications/od2_control/README.md`、`applications/od2_contracts/README.md`。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待用户验证：①非随动手动外伸接近障碍物（距离 <= 安全距离）时停车并回执 `0x1010`，日志出现 `TOF obstacle stop` ②`too_close` 立即触发不等待三帧 ③内收、回零方向不被拦截 ④随动开启时手动接管外伸同样受保护，随动自身周期不受影响 ⑤档位非随动联动的键盘阶段命中后档位进入故障并停止重发 ⑥障碍移除后新位置命令可正常外伸 ⑦TOF 无有效样本时外伸仍按原电流/进度判据运行 ⑧至少观察两个资源统计周期。
- 冲突处理：由 `stash@{6}` 合入 `main` 时与新增错误码 0x100D～0x100F 冲突，`OD2_ERROR_TOF_OBSTACLE` 顺延为 `0x1010`；档位故障分支复用当前 `main` 的 `fail_gear_sequence()`。

# OD2 直连 BLE 广播生命周期修复（2026-12-24，已修复并实机验证）

- 需求：直连 BLE 被连接后关闭广播，连接断开后重新打开广播，解绑或清除配对信息完成后重新打开广播。
- 修改文件：`applications/od2_ble/src/od2_ble.c`，调整 `gap_event()` 的 `BLE_GAP_EVENT_CONNECT` 与 `BLE_GAP_EVENT_DISCONNECT` 处理。
- 实现：连接成功后停止 `BLE_ADV_INSTANCE` 可连接广播；已有活动连接时终止新的并发连接并保留原连接；只有当前活动连接断开且不在清配对阶段时才恢复广播。`start_advertising()` 入口同时拒绝清理配对和已有活动连接时开启广播，防止维护事件重新打开广播。解绑清理继续沿用现有 `SETTLING` 静默窗口和 `od2_ble_unpair_advertising_resume()` 恢复广播路径。
- 验证情况：已编译并烧录 `COM55`；串口确认设备启动广播、连接后打印 `BLE direct advertising stopped`，连接保持超过 35 秒未再出现 `extended advertise`，Windows BLE 扫描期间目标 `OD_C49E7E03B3F6` 命中数为 0；断开和 Novi `x_desk_ble.unpair` 成功后均重新出现 `extended advertise`，Windows 扫描重新发现目标；重新扫描连接后广播再次关闭且扫描命中数为 0。`git diff --check` 通过。
- 遗留事项：手控器 SW5 长按解绑路径与 Novi 解绑共用固件解绑状态机，尚未单独做按键实测。

# GitLab CI/CD 版本发布流程接入（2026-12-23，已配置待构建发布）

- 需求：按 GitLab CI/CD 落地指南建立标签驱动的 Windows 本机构建和 Release 流程，Runner 使用唯一标签 `od-desk`，首个版本确定为 `v1.0.0`。
- 修改文件：新增 `.gitlab-ci.yml`，配置 `build_firmware` 与 `publish_release` 两个 Job；`.gitignore` 增加 `release/` 忽略规则。
- 构建配置：工程名固定为 `od2_new`，ESP-IDF 路径固定为 `D:\sofatware_tools\esp\.espressif\v6.0.1\esp-idf`，工具目录固定为 `C:\Espressif\tools`；只有匹配 `vX.Y.Z` 或 `vX.Y.Z-rc.N` 的标签可触发流水线。
- 发布行为：构建阶段校验工程名和 `project_version`，收集整机、OTA、Bootloader、分区表、调试符号、烧录参数、发布说明、完整提交记录、清单和 SHA256；发布阶段调用 GitLab Releases API 创建 Release，并拒绝重复发布同名标签。
- 验证情况：已完成 YAML 与 PowerShell 语法检查；本机安装 GitLab Runner 19.7.0，并以 `od-desk-windows` 注册成功（Runner ID 513，认证有效），当前后台运行且 `concurrent=1`。尚未编译固件、未推送 `v1.0.0` 标签、未创建 GitLab Release。
- 遗留事项：提交 CI 配置到远程 `main`，创建并推送 `v1.0.0` 标签验证流水线与发布制品。当前 Runner 以当前用户后台进程运行，注销或重启后需重新启动；如需开机自启，后续在管理员 PowerShell 中安装为 Windows 服务。

# BLE 档位当前值上报补齐（2026-12-22，已构建烧录并实机验证）

- 需求：Adapter 的 `desk.height/current_gear` 一直缺少来源，需要由固件上报当前选中档位，同时验证 `desk.gear/active` 在动作期间变化。
- 修改文件与函数：`applications/od2_ble/src/od2_ble_protocol.c` 的 `send_state()` 新增根字段 `keyboard_gear`，取 `control.gear_action.gear`；`fill_native_desk()` 将 `keyboard_gear` 编码为 `desk.current_gear`，纳入原生增量判断。
- 行为：设备首次启动为 0，档位运行开始后变为目标档位，动作完成后保持为最近选中档位；`gear_sequence_active` 继续表示流程是否正在执行，Adapter `desk.gear/active` 映射不变。
- 资源影响：复用现有控制快照和 BLE 原生字段，不新增 RAM 状态、任务、队列、公共结构或协议键。
- 验证：ESP-IDF 6.0.1 构建通过，应用分区剩余 78%。整机冒烟 33/33 通过；档位 2 运行中观察到 `keyboard_gear=2`、`gear_sequence_active=true`，完成后 active 变回 false，最终桌高 700/701 mm、小桌板 85/86 mm。串口确认小桌板到 0 mm 附近时启动桌面，桌面 714→701 mm 预计剩余 175 ms 时开始伸出。短行程档位 3 专项通过，小桌板保持 0 mm。
- 测试证据：Adapter 仓库 `logs/tests/2026-12-22-gear-state-smoke/`，包括完整录屏、结果 JSON、Adapter/BLE 与固件串口日志及专项结果。

# 档位升降按高度差联动小桌板并重叠末端运动（2026-12-22，已修改待验证）

- 需求：随动关闭时，每轮档位独立复用当前随动高度差判断。绝对高度差未超过阈值时小桌板保持原位；超过阈值时先用普通定位收至 0 mm，再前往新档位保存的小桌板位置。小桌板接近 0 mm 时提前启动桌面，桌面接近目标时提前开始伸出；桌面先到位时必须等待小桌板真实到达 0 mm 后才伸出。小桌板遇阻立即停止并终止档位，不自动反向。
- 修改文件与函数：`applications/od2_control/src/od2_control.c` 的 `start_gear()` 在发出运动命令前冻结档位目标、当前桌高和阈值，按严格大于阈值选择分支；新增 `track_gear_velocity()`、`estimate_gear_time_to_target_ms()`、`send_gear_desk_target()`、`fail_gear_sequence()`、`clear_gear_motion_state()`，由 `tick_gear()` 按 200 ms 预计剩余时间窗口触发下一轴并分别确认两轴完成。随动开启路径保持不变。
- 完成与安全语义：收回和伸出都调用普通 `OD2_CMD_KEYBOARD_POSITION`，不进入 HOME，也不以 GPIO41 触发作为完成条件。桌面提前到位时等待小桌板确认 0 mm 后再伸出到档位保存目标；新目标为 0 mm 时无需第二次运动。小桌板故障、遇阻、停止、新命令接管和总超时继续终止本轮并停止仍在运动的轴。需要收回的档位使用 `s_gear_keyboard_mm[gear - 1]` 作为最终目标，未超过阈值时保持当前实际位置；`gear_action.target_keyboard_mm` 在动作期间锁定为对应实际最终目标。
- 影响范围与资源：仅固件档位控制、模块说明和状态记录。新增 `gear_motion_state_t` 静态状态约 32 B，无动态分配、任务、队列、公共结构体或协议字段变更。Adapter 现有档位目标锁定逻辑无需修改。
- 验证情况：完成调用链和差异静态检查，`git diff --check` 通过；未编译、烧录或实机验证。
- 遗留风险：200 ms 是初始预测窗口，需根据 JCB35N 高度反馈周期、M0603 速度与命令响应实测标定。需要覆盖 19/20/21 mm 边界、上下行、连续两次短按、低速小桌板、小桌板收回和伸出遇阻、桌面先到位、停止及新档位接管。

# 控制命令即时回执与动作终态即时状态（2026-12-21，已修改待验证）

- 需求：固件收到命令后立即返回受理回执，动作执行结束后立即发送终态回执，不等待 500 ms 周期状态；动作链路阻塞等待不超过 200 ms。
- 修改文件与函数：
  - `applications/od2_control/src/od2_control.c`：`execute_command()` 在命令完成准入和异步提交后立即调用 `publish_result()`，档位/随动接管、旧操作收尾、状态刷新和 NVS 持久化放到回执后；晚到的持久化错误记录命令历史并发布失败终态。
  - `applications/od2_ble/src/od2_ble_protocol.c`：`operation_outcome_callback()` 发送 `OD2_OPERATION_COMPLETED/FAULTED/CANCELED_BY_STOP/SUPERSEDED` 事件后立即调用 `send_state()`，提供最终状态证据。
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：`CURRENT_MODE_CONFIRM_TIMEOUT_MS` 从 350 ms 收紧到 200 ms。
- 文档同步：`applications/od2_ble/README.md`、`applications/od2_control/README.md`、`drivers/od2_m0603/README.md`、`docs/OD2新板功能实现总结.md`。
- 不变项：500 ms 周期状态保留为断线或丢包兜底；控制任务 10 ms、BLE 协议任务 20 ms、模式切换 50 ms 固定延时、回零/故障安全看门狗、电机 200 ms target settle 和周期遥测保持不变。
- 资源影响：不新增任务、队列、定时器、结构体字段或动态内存；正常命令后处理由持久化完成后移至回执后。
- 验证情况：完成源码和差异静态检查，`git diff --check` 通过；未编译、烧录、串口监视或实机验证。
- 遗留风险：异步提交后受理回执与硬件任务启动可能并发，协议不保证 OS 先收到 ACK 后机械才启动；持久化失败会在 accepted 后通过终态事件报告。

# OS 行程目标 0 mm 改走普通位置控制（2026-12-21，已修改待验证）

- 需求：上电自动物理回零保持现状；OS 通过普通行程控制小桌板到 0 mm 时按普通位置目标定位，不进入 `home()`、`MOTOR_HOMING_*` 回零校准，也不以 GPIO41 触发作为到位条件。
- 修改文件与函数：
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：`drv_m0603b223_motor_set_target()` 将普通位置请求的 `.seek_retract_limit` 从 `target_um == 0` 改为固定 `false`；`desired_speed()` 注释同步为仅显式寻找原点的零目标须触发限位。
  - `drivers/od2_m0603/include/drv_m0603b223_motor.h`：`drv_m0603b223_motor_set_target()` 接口说明明确 0 mm 按位置容差完成，不进入回零校准。
  - `applications/od2_control/src/od2_control.c`：`keyboard_reached_target()` 注释区分普通 0 mm 容差完成与显式 HOME 的 GPIO41 确认。
- 文档同步：`drivers/od2_m0603/README.md`、`applications/od2_keyboard/README.md`、`applications/od2_follow_service/README.md`。
- 不变项：上电自动回零、显式 `OD2_CMD_KEYBOARD_HOME`、回零失败恢复及其 GPIO41 门禁不变；随动专用 `od2_m0603_motion_request_t.seek_retract_limit=true` 路径保持原样透传。普通 0 mm 移动仍可被 STOP 或新目标接管，并保留已确认原点和实际停点。
- 影响范围：仅普通位置目标对 0 mm 的完成判据由 GPIO41 限位确认改为原有普通位置容差与 200 ms 停稳确认；未增加字段、任务、队列、栈或动态内存，不改变普通非零目标和专用回零入口。
- 验证情况：仅完成调用链核对和 `git diff --check` 静态检查，未编译、烧录或实机验证。待用户构建后确认 OS `position_mm=0` 日志为普通 `Motion profile accepted`，不出现 `Homing requested`、`Retract limit active` 或 `MOTOR_HOMING_LIMIT_SETTLING`，到达 0 mm 附近恢复电流环，并回归上电回零和显式 HOME。
- 遗留风险：若普通 0 mm 定位因惯性越过 0 mm，现有下限与位置有效性检查仍会按原逻辑处理，需实机确认实际停点和上层完成回执。

# 小桌板母线电流防撞确认样本数由 3 改为 2（2026-12-21，已修改待验证）

- 需求：根据 `log_20261221181432.log` 判定，希望母线电流防撞更早触发，经用户确认采用方案 A：确认样本数 3 → 2。
- 直接依据：该日志 8 次 `Bus stall detected` 的 `bus_raw` 均等于第 3 个连续超阈值新鲜母线样本；新鲜母线样本间隔约 41～57 ms；18:15:16 为 1090 → 1171 两个超阈值样本后回落 947，按方案 A 会新增一次停车。
- 修改文件与函数：
  - `drivers/od2_m0603/od2_m0603_link.c`：枚举 `BUS_STALL_CONFIRM_SAMPLES` 由 `3U` 改为 `2U`，更新注释说明缩短触发延迟；`detect_bus_stall()` 的 `Bus stall detected` 日志追加 `confirm_samples=%u` 字段便于实机核对。
  - `drivers/od2_m0603/README.md`、`docs/压力膜/防撞逻辑说明.md`：同步“连续 2 个新鲜母线样本”说明。
- 影响范围：仅 M0603 速度环母线电流遇阻确认窗口缩短 1 个母线反馈周期（本日志实测约 41～57 ms），不改变阈值、方向判断、位置进度看门狗和模式切换流程；无新增字段、任务、队列或动态内存。
- 验证情况：仅完成源码与文档修改，未编译、烧录和实机验证；待重新编译烧录后确认 8 次外伸遇阻的 `Bus stall detected` 值变为第 2 个超阈值样本（如 1635/1579/1599 等），以及 18:15:16 类短时超阈尖峰会触发并切回电流环。

# 压力膜跨任务时间戳负年龄导致反馈误判断线（2026-12-21，已修改待用户编译验证）

- 需求：修复 `log_20261221145632.log` 中 `Pressure feedback invalid ... keyboard_age_ms=-1/-2` 反复清零静止计时，导致 B 路基准越限后长期不收敛的问题。
- 直接证据：23 次 `Pressure feedback invalid` 全部为 `keyboard_online=1 keyboard_fault=0` 且 `keyboard_age_ms=-1/-2`；`converge_ready=1` 全程 0 次，`idle_elapsed_ms` 最大 4927 ms 即被下一次反馈失效清零；`raw_b` 回到 delta 内后基准立即提交（如 `previous=2274 current=1326`、`previous=2284 current=1293`）。
- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`prv_keyboard_feedback_is_fresh()` 与 `prv_calibration_feedback_is_valid()` 将 `now_ms - sampled_ms` 无符号比较改为带符号差值判断，负年龄（快照刚被另一任务刷新）按 0 年龄处理，仅超过 500 ms 或非法状态才判失效。
- 不变项：采样/上报频率、滤波、触发确认、基准提交算法、5 s 越限收敛门限、保护状态机均未改；此前新增的 4 条 INFO 诊断日志暂时保留用于复测确认。
- 影响范围：仅压力膜组件对小桌板反馈新鲜度（停稳确认、失败恢复、校准/静止前提）的判定；桌面反馈比较 `desk->sampled_ms` 与 `now_ms` 来自同一控制任务时间戳，未修改。
- 验证情况：仅源码静态检查，未编译、烧录或实机验证。待复测：B 路越限并静止 >5 s 后日志出现 `converge_ready=1` 且 `Pressure baseline updated` 收敛到当前静态值；`Pressure feedback invalid` 不再出现负 `keyboard_age_ms`；确认稳定后可将新增 INFO 诊断日志降级或移除。

# 压力膜越限 B 路基准长期不更新诊断日志（2026-12-21，已修改待用户编译验证）

- 需求：实机日志 `log_20261221115713.log` 显示 B 路基线降到 962 后，raw_b 回到约 2300 越限持续 20.3 s 未自动收敛，A 路同期约每 142 ms 提交一次但出现 18 次约 280 ms 的翻倍间隔；先加 INFO 日志定位静止计时和候选窗口被反复清零的具体原因。
- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：
  - `pressure_film_guard_state_t` 新增 `last_stationary_log_ms`、`last_feedback_log_ms` 静态限频字段（RAM +8 B）。
  - `prv_calibrate_stationary()` 中静止前提失败、反馈无效两处新增限频 1 s 的 INFO 日志，打印 desk/keyboard 各判定条件、`desk_age_ms`/`keyboard_age_ms`（带符号差值）以及 `now_ms`/`keyboard_sampled_ms`，用于确认是否存在跨任务未来时间戳导致无符号下溢。
  - 越限门控日志改为 INFO 并扩展字段：`stationary_valid`、`idle_elapsed_ms`、`allow_a/allow_b`、A/B 候选计数与极差。
  - `prv_update_calibration()` 窗口极差重置日志由 DEBUG 提升为 INFO。
- 不变项：采样/上报频率、滤波、触发确认、基准提交算法和 5 s 越限收敛门限均未修改，仅增加诊断输出。
- 资源影响：仅新增 8 字节静态状态和限频 1 s 的日志输出，不新增任务、队列、缓冲区或动态内存。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待复现 B 路越限 5 s 以上场景，确认日志出现 `Pressure stationary failed ...` / `Pressure feedback invalid ...` / `Pressure auto calibration gated ...` / `Pressure calibration window reset ...`，重点核对 `keyboard_age_ms` 是否为负值或 `keyboard_sampled_ms > now_ms`。

# 压力膜采样与串口上报提速到 10 ms（2026-12-18，已修改待用户编译验证）

- 需求：将压力膜采样周期由 20 ms 提升到 10 ms，串口状态帧上报周期由 20 ms 提升到 10 ms，自动基准候选窗口随采样自然变为约 100 ms，其余滤波、触发确认点数、档位和超时均不变。
- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`PRESSURE_FILM_SAMPLE_PERIOD_MS` 由 20 改为 10；启动日志追加 `sample_ms=10 baseline_window_ms=100`；同步更新采样、触发确认和遥测读取相关注释。
- `applications/od2_pressure_guard/include/od2_pressure_guard.h`：同步采样周期与手动校准约 100 ms 的接口说明。
- `applications/od2_serial_protocol/src/od2_serial_protocol.c`、`applications/od2_serial_protocol/README.md`：`PROTOCOL_PERIOD_MS` 由 20 改为 10，状态帧约 100 Hz；启动日志 `Binary protocol started: period_ms=10` 直接反映新值。
- 文档：`docs/压力膜/防撞逻辑说明.md`、`docs/protocol/od2_binary_protocol_v2.zh.md` 同步采样周期、上报频率、触发确认约 30 ms、基准候选窗口约 100 ms 和串口带宽约 6.4 KB/s。
- 不变项：7 帧中值滤波、Q8 一阶低通、连续 3 点触发确认、5 s 越限收敛门槛、保护阶段超时、状态帧格式与字段偏移均不变。
- 影响范围：控制任务每 10 ms 执行一次双路各 32 次 ADC 转换，ADC 负载翻倍；保护响应和自动/手动基准更新约提速一倍，抗毛刺时间窗口同步减半；串口状态帧带宽由约 3.2 KB/s 增至约 6.4 KB/s。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待确认启动日志 `Pressure guard started ... sample_ms=10 baseline_window_ms=100`、`Binary protocol started: period_ms=10`，上位机/网页端可正常接收 100 Hz 状态帧，压力波形刷新正常，空载静止约 100 ms 内建立基准，且长时间静态与小桌板运动中无压力误触发。

# 近目标进度停滞改为受阻上报并增加最低爬行速度（2026-12-18 已修改，2026-12-21 实机部分验证）

- 需求：针对 `log_20261218193453.log` 中母线阈值 600 raw 下仍触发 `speed loop progress stall` 且误报外端故障的问题，按用户确认的 A+B 方案：保留进度看门狗但不再把近目标低速停滞锁存为外端结构极限，同时为普通定位增加近目标最低爬行速度。
- 修改文件与函数：
  - `drivers/od2_m0603/od2_m0603_link.c`：`update_speed_loop_progress_stall()` 保留停车切环与日志，但统一 `prv_record_motion_failure(OD2_M0603_MOTION_BLOCKED)`，删除外伸方向置 `outer_limit_reached=true`，新增 `Progress stall classified as blocked` 日志；`prv_record_motion_failure()` 允许 `cycle_id==0` 的普通定位记录失败并输出 `Motion failed cycle=...`。
  - `applications/od2_control/src/od2_control.c`：`service_keyboard_operation()` 在 `keyboard.motion_failure != OK` 时结束本次操作并上报 `OD2_ERROR_POSITION_NOT_REACHED`（外端类型保留 `0x1003`）；`tick_gear()` 增加 `keyboard_blocked`，档位收到普通定位失败时按 `OD2_ERROR_POSITION_NOT_REACHED` 结束并输出 `Gear keyboard motion failure`。
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：新增 `POSITION_CREEP_MIN_SPEED_RAW=60`；`motor_motion_t` 增加 `creep_active`；`desired_speed()` 对普通定位（`deceleration_um==0 && !seek_retract_limit`）在未进入 ±1 mm 容差且比例速度低于 60 raw 时保持 60 raw 爬行，并在状态变化时打印 `Position creep state changed`；停车/新目标/进入容差时清除 `creep_active`。
- 影响范围：普通定位/档位/随动遇阻分类由“外伸即外端锁存”改为“进度停滞=受阻失败”，外端极限仅由母线外伸遇阻和电机 0x08 故障保留；随动减速路径保持原比例减速（未加最低爬行）；新增 1 个 bool 字段，无新增任务、队列或动态内存。
- 文档同步：`drivers/od2_m0603/README.md`、`docs/压力膜/防撞逻辑说明.md`。
- 验证情况：2026-12-21 在 COM5 使用现有 `e62c8f8-dirty` 固件实机自测，结果如下：
  - 近目标爬行：`keyboard 80/102/185/225` 与 D2 `KEYBOARD_POSITION 185.5` 均打印 `Position creep state changed: active=1 speed_raw=-60`，`Target settled` 位置分别为 79.710/101.639/184.644/224.225/185.058 mm，随后 `Keyboard operation complete` 和 `Current loop restored`（87～129 ms）；全程无 `Speed-loop progress stall`、无 `Keyboard outer limit active`、无 `0x1003`。
  - 进度停滞受阻分类（合成触发）：D2 0x08 临时把速度设为 1 rpm 后执行 `keyboard 5`（测后已恢复 60 rpm 并以 `keyboard 80` 验证 `speed_limit_raw=600`），日志依次出现 `Speed-loop progress stall`、`Motion failed cycle=0 reason=2`、`Progress stall classified as blocked: cycle=0 outward=1 near_target=1`、`Keyboard operation ended by motion failure: reason=2 outer=0`，`Current loop restored: elapsed_ms=123`；状态 `outer_limit=0 fault=0x00`，未锁存外端极限。本次为低速合成触发，未做真实机械阻挡测试，档位受阻的 `Gear keyboard motion failure` 分支未单独验证。
  - 外伸母线遇阻分类：临时 `keyboard stall-current 150` 后执行 `desk gear run 2`，13.161 mm 处出现 `Bus stall detected`、`Outward stall classified as structural limit 230 mm`、`Keyboard outer limit active`、`Motion failed cycle=0 reason=3`、`Gear operation finished status=3 os_error=0x00001003`、`Gear sequence fault index=2`；已恢复 `keyboard stall-level 2`（1400 raw）并以 `keyboard 0` 回零解除外端锁存，最终 `outer_limit=0`。
  - 回归：普通定位中 `keyboard stop` 正常停车并 `Current loop restored`；压力膜保护接管（mask=2）可触发 `Motor stop follows active current-mode switch: phase=2` 后完成切环；`keyboard 0` 回零可打印 `Position zeroed at GPIO41 limit`、`Mechanical origin confirmed` 和 `Current loop restored`（102～120 ms）；资源 `heap≈8511～8514 KB`、`min_heap≈8473～8482 KB`、console `stack_free=1964 B`，多轮测试无持续下降。
  - 遗留问题：①测试期间压力膜 B 路在约 114～117 mm 多次下拉超过 `delta=800` 触发 `Pressure protection triggered mask=2`，会中断 185.5 mm、档位 2 和回零运动（详见 `State/pitfalls.md` 2026-12-21 记录）；②`keyboard 0` 到达限位停稳到切环约 1.0～1.1 s，本次 3 次未打印 `Keyboard operation complete target_mm=0.000`，疑似与 `service_keyboard_operation()` 的 1 s 无运动超时竞态，待确认。

# 修复小桌板遇阻后模式切换卡死（2026-12-18 已修改，2026-12-21 已实机验证）

- 需求：修复 `log_20261218183555.log` 中小桌板外伸遇阻后停在速度环、未切回电流环且不再响应的问题。
- 根因：`drv_m0603b223_motor_speed_loop_stall_stop()` 发起 `request_loop_mode(CURRENT)` 后处于 `MODE_SWITCH_DISABLING`，DISABLE 帧尚未发出时 `od2_control::tick_gear()` 因外端锁存自动下发 `KEYBOARD_EMERGENCY_STOP`，`drv_m0603b223_motor_stop()` 清空 TX 队列删掉了 DISABLE 帧，`request_loop_mode()` 又因 `desired==CURRENT && phase==DISABLING` 早退不补发，状态机永久停在 DISABLING，速度环和电流环均不可用。
- 修改文件与函数：
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：
    - `drv_m0603b223_motor_stop()`：切回电流环过程中（`desired_mode==CURRENT` 且 `mode_switch_phase` 为 `DISABLING/DELAY/ENABLING/MODE`）保留在途失能/使能帧，清零运动标志后直接返回并打印 `Motor stop follows active current-mode switch: phase=%u`，不再清空 TX 队列和重复入队刹车帧。
    - `process_mode_control()` 的 `MODE_SWITCH_DISABLING` 分支：检查 TX 队列中是否存在 DISABLE 帧，存在则顺延计时；缺失则重发 DISABLE 并打印 `Motor disable frame resent: retry=%u queued=%u`；重试达到 `MODE_COMMAND_RETRY_MAX` 后置 `MODE_SWITCH_FAILED`、`mode_failed=true`，调用 `stop_motion_safely()` 并打印 `Motor mode switch failed: disable frame retry exhausted`。
- 影响范围：仅 M0603 模式切换与停车路径；复用现有 `mode_retry_count`、`last_mode_command_ms` 字段，无新增结构体字段、任务、队列或动态内存；正常模式切换（失能帧在队列中且按节拍发出）不会触发重发，非电流环切换中的普通停车逻辑不变。
- 分支：基于最新 `main` 创建 `fix/motor-mode-switch-deadlock`。
- 验证情况：2026-12-21 在 COM5 实测档位 2（`desk gear run 2`）外伸遇阻时，`drv_m0603b223_motor_stop()` 命中 `Motor stop follows active current-mode switch: phase=1`；随后 `Motor mode switch confirmed: mode=1 elapsed_ms=118`、`Current loop restored: elapsed_ms=118`，未出现 `Motor disable frame resent`、`Motor mode switch failed` 或 `DISABLING` 卡死。压力膜保护接管时同样出现 `phase=2` 并完成切环（102 ms）。普通定位 `keyboard stop` 也正常回到电流环。
- 遗留事项：物理上为何在 184.38 mm 处推进停滞仍需单独确认。

# Mesh 工厂随机静态地址与直连公共地址分离（2026-12-21，已修改待编译验证）

- 需求：直连继续使用蓝牙公共地址，Adapter 的 `ble:p:<MAC>`、Windows 配对和回连键保持不变；Mesh 的 PB-ADV、PB-GATT、Proxy 及通用扩展广播统一使用工厂分配并持久化到 NVS 的随机静态地址。
- 新增 `applications/od2_ble/src/od2_ble_mesh_address.c`，在 NVS 命名空间 `od2_ble` 的 `mesh_addr` 键保存 6 字节地址；`od2_ble_mesh_address_load()` 和 `od2_ble_mesh_address_save()` 校验最高两位为 `11`、其余 46 位不全为 0 或全为 1，非法或长度不符的 NVS 内容不会生效。
- `applications/od2_ble/src/od2_ble.c` 的 `start_advertising()` 改为显式使用 `BLE_OWN_ADDR_PUBLIC`；新增 `prv_start_mesh()` 在 Host 同步后读取 NVS 地址并调用 `ble_hs_id_set_rnd()`，成功设置后才启动 Mesh。地址缺失或非法时仅跳过 Mesh 并记录 `OD2_COMPONENT_MESH` 失败，直连公共地址继续工作。
- 新增 USB 终端 `meshaddr show` 与 `meshaddr set XX:XX:XX:XX:XX:XX` 命令，也接受连续 12 位十六进制输入；写入成功提示执行 `reboot`，不提供清除命令。新增函数为 `prv_hex_digit_value()`、`prv_parse_mesh_address()`、`prv_format_mesh_address()` 和 `prv_handle_mesh_address_command()`；`od2_ble_register_console_commands()` 同时登记两个静态命令描述。
- `cmake/od2_mesh_mtu_fix.cmake` 在既有构建期 `nimble_host/adapter.c` 副本中，把 `bt_le_ext_adv_start()` 和 `bt_mesh_ble_ext_adv_start()` 的扩展广播地址类型改为 `BLE_OWN_ADDR_RANDOM`，覆盖 PB-ADV、PB-GATT、Proxy 及通用 BLE 扩展广播；不修改 ESP-IDF 安装目录，精确匹配失败会中止配置。
- 构建修复：`od2_mesh_mtu_fix.cmake` 不再用 `string(REGEX MATCHALL)` 检查带末尾分号的赋值语句，改为完整字符串 `string(FIND)` 存在性检查后精确替换，避免 CMake 把匹配结果中的分号拆成两个列表项而误报不支持的 IDF 实现。
- 新增 `docs/Mesh静态随机地址分配表.xlsx`：主表 `地址分配表` 预置 13 列表头和 200 行空记录区，包含直连公共地址、Mesh 随机静态地址、分配状态、写入时间、复读校验等字段，并对直连/Mesh 地址设置重复值提示；`填写说明` 说明地址规则、状态选项和 USB 命令。
- 影响范围与资源：不新增任务、队列、定时器或动态内存；新增文件作用域仅命令描述和解析逻辑，启动路径增加两个 6 字节栈数组及 NVS 读取。直连业务协议、配对存储和 Mesh 网络协议不变。
- 验证情况：仅完成源码静态检查、CMake 匹配条件核对和 Excel 重开检查，未编译、烧录或实机运行。待验证启动日志打印 `BLE Mesh static random address=...`、直连公共地址仍为 `ble:p:<MAC>`、PB-ADV/PB-GATT/Proxy 空口地址与台账一致，以及重启、写入非法地址和缺失 NVS 地址时的行为。
- 遗留事项：工厂必须保证台账地址唯一，固件只校验单地址格式；未配置地址的旧设备升级后默认只有直连，需在产线执行 `meshaddr set` 后重启启用 Mesh。

# 直连广播请求 +12 dBm 发射功率（2026-12-17，已修改待验证）

- 需求：提高直连扩展广播发射功率，同时不影响 Mesh 广播功率。
- `applications/od2_ble/src/od2_ble.c`：新增 `BLE_DIRECT_ADV_TX_POWER_DBM=12`，只在直连扩展广播实例的 `ble_gap_ext_adv_params.tx_power` 中请求 `+12 dBm`；配置时接收控制器返回的 `selected_tx_power` 并打印请求值和实际选择值。
- 不变项：直连广播间隔 60～100 ms、Legacy 可连接可扫描属性、1M PHY、广播载荷及 Mesh 的参数均不修改；Mesh 继续使用 `0x7F` 不指定功率。
- 资源影响：仅增加一个配置阶段局部变量和启动日志，不增加任务、队列、缓冲或动态内存；提高发射功率会增加射频功耗和设备发热。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待确认日志 `BLE direct advertising power requested=12 selected=<实际值>`，并确认控制器实际选择值为 12 或记录其硬件上限。

# 直连广播加速并降低 Mesh 数据空口占用（2026-12-17，已修改待验证）

- 需求：将共存时的直连广播从 200～250 ms 提升到 60～100 ms，同时降低 Mesh 优先级和空口占用。
- `applications/od2_ble/src/od2_ble.c`：共存直连扩展广播间隔调整为 `96～160` 个 0.625 ms 单位，即随机 60～100 ms；Legacy 可连接可扫描广播、1M PHY 和默认信道保持不变。
- `applications/od2_ble/src/od2_ble_mesh.c`：`s_config_server.net_transmit` 从 `ESP_BLE_MESH_TRANSMIT(2, 20)` 改为 `ESP_BLE_MESH_TRANSMIT(0, 20)`，每个 Mesh 网络消息由 3 帧降为 1 帧；Relay 保持关闭，Friend 保持不支持。档位应用层仍按同一载荷和 TID 发送 5 次，每次间隔 200 ms，因此一次档位的实际空口帧由最多 15 帧降为 5 帧。
- 不变项：Mesh PB-ADV 配网重发、PB-GATT/Proxy 广播参数、5 个档位广播事务的 200 ms 调度、直连载荷和发射功率均不变。
- 资源影响：不新增任务、缓冲或动态内存；直连广播频率提高会增加射频与功耗负载，Mesh 普通网络消息失去网络层三次冗余。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待回归直连扫描和重连速度、Mesh 配网、档位五次广播的实际到达、普通 Mesh 状态回复丢包和控制器错误日志。

# 档位取消接口增加最近终态幂等语义（2026-12-17，已修改待验证）

- 需求：已结束档位收到相同 `action_id` 的延迟取消时不再返回 `ESP_ERR_INVALID_STATE`，避免 adapter 将完成后的取消重试判为停止未确认。
- `applications/od2_control/src/od2_control.c`：`cancel_gear_request()` 在无活动档位时比较请求标识与 `s_gear_operation.action_id`；匹配最近终态动作且结果不是 `IDLE` 时记录 `Gear cancel already satisfied` 并返回 `ESP_OK`，不修改档位状态、不再次结束原动作。空标识、未知标识或活动动作不匹配仍拒绝。
- 影响范围：仅 BLE/串口/控制命令共用的档位取消语义；活动档位取消、桌面、小桌板、随动、电机驱动和协议格式不变。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待确认动作完成后重复相同取消得到受理成功，且不会再次进入取消流程或再次结束原动作。

# USB 终端 Mesh 单独退网命令（2026-12-17，已修改待验证）

- 需求：新增 USB 串口终端命令 `mesh reset`，仅让当前节点退出 BLE Mesh 网络，不清直连 BLE 配对和业务 NVS。
- `applications/od2_ble/src/od2_ble.c`：新增 `prv_handle_mesh_command()`、`s_mesh_console_command` 和 `od2_ble_register_console_commands()`；命令严格解析为无参数 `mesh reset`，同步返回 `accepted` 或 `rejected`，实际退网复用 `od2_ble_request_mesh_reset()`。
- `applications/od2_ble/CMakeLists.txt` 增加 `od2_console` 依赖；`main/app_main.c` 在 BLE 启动后、终端启动前注册命令。命令不经过控制任务，不停止运动或更改控制状态。
- 资源影响：仅新增一个静态命令描述，不新增任务、队列、定时器、缓冲区或动态内存。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待执行 `help` 确认命令存在，执行 `mesh reset` 后依次确认 `Mesh leave request queued`、`Mesh leave reset submitted`、`Mesh network reset complete` 和 `Mesh provisioning enabled after reset`，并确认直连配对仍保留。

# Mesh 独立名称与档位五次广播（2026-12-17，已修改待验证）

- 需求：Mesh PB-GATT 使用 `ODM_<蓝牙 MAC>`，直连继续使用 `OD_<蓝牙 MAC>`；本机档位执行后重复广播 5 次，每次间隔 200 ms。
- `applications/od2_ble/src/od2_ble_mesh.c`：`od2_ble_mesh_start()` 生成并校验 17 字节 Mesh 名称缓冲区，仅传给未配网 Mesh 名称接口；`gear_event_callback()` 编码一次载荷和 TID 后立即发送，由 `od2_ble_mesh_tick()` 调用 `service_gear_broadcast()` 推进剩余 4 次发送。单槽邮箱在重叠档位变化时覆盖旧事务，发送、复位和停止路径均检查或清理待发状态。
- 不变项：直连 BLE 名称及广播布局不变；SET/STATUS 仍使用独立操作码，Relay 保持关闭，TID 仍为 RAM 递增，不恢复 NVS 持久化、pending 表或受理后回复逻辑。
- 资源影响：新增 17 字节名称缓冲区和单槽广播状态，不新增任务、队列、定时器或动态分配；发送间隔受现有协议任务 20 ms 节拍影响，实际为 200～220 ms。
- 验证情况：仅完成源码静态检查，未编译、烧录或实机验证。待确认启动日志出现 `Mesh device name ready name=ODM_...`，一次档位执行出现 5 条同一 TID 的 `Mesh gear broadcast attempt` 且间隔约 200 ms。
# 回零校准门禁、位置零定位与设备命令幂等（2026-12-18，待编译与实机验证）

- 上电回零 `HOMING` 窗口只允许状态查询；STOP、取消、急停、位置、HOME、配置、随动和档位命令均由设备拒绝，并返回 `HOMING_IN_PROGRESS`，不再把取消回零记为 `fail_homing`。失败状态通过 `keyboard_move_error=HOMING_FAILED` 同步给上层用于提示手动恢复。
- `keyboard_position_mm=0` 改为普通目标位置，取消后保留原点和实际停点；物理回零只由显式 HOME 命令进入。2026-12-21 起普通位置接口（含 0 mm）固定使用位置容差，不进入 GPIO41 限位确认；相同位置目标、相同档位启动、重复配置值、重复 STOP 和重复跟随关闭保持幂等。
- `od2_control` 仅在新命令受理成功后结束被替代的旧操作；新命令被拒绝时保留旧操作记录。带动作标识的命令增加 8 槽有界历史，同标识同参数复用原回执、同标识不同参数返回 `COMMAND_ID_CONFLICT`；静态内存增量约 0.7 KiB，无新增任务、队列或栈开销。BLE 同步拒绝码改为稳定的 `HOMING_IN_PROGRESS`。
- 公共状态新增独立 `motion_phase`、`position_valid`、`health`、活动命令及最近命令终态；操作终态区分 `completed/canceled_by_stop/superseded/faulted`，正常取消和替代不再借用 `ESP_ERR_INVALID_STATE`。
- 手动命令改为先下发并确认受理成功，再清理旧档位和随动周期；通过 `abandon` 路径只停止未被新命令接管的轴，避免覆盖新目标。档位启动先提交新档位目标，失败时旧档位不变。
- 修改文件：`od2_contracts.h`、`od2_keyboard.c/.h`、`od2_control.c`、`od2_ble_protocol.c`、`od2_follow_service.c` 及对应 README。
- 验证情况：已用 ESP-IDF 6.0.1 完整构建通过，`build/od2_new.bin` 为 `0xd2b50`，应用分区剩余 78%，生成 `build/factory.bin`；尚未烧录或实机运行。

# 触发 GPIO41 限位后立即清零小桌板位置（2026-12-18，已修改待用户编译验证）

- 需求：手动推拉小桌板触发限位开关后，需要立即清零小桌板位置；适用于所有触发限位的场景。
- 修改内容：
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：`motor_position_t` 新增 `limit_zero_latched` 标志；新增 `prv_zero_position_at_limit()`，在 `prv_limit_confirmed()` 去抖确认后立即以当前 `raw_ticks` 重新锚定 `origin_ticks` 并置 `position_um=0`，输出 `Position zeroed at GPIO41 limit` 日志；限位真实释放后解除锁存，每次触发仅清零一次；`drv_m0603b223_motor_poll()` 在 `sample_limit()` 后调用该函数。
  - `drivers/od2_m0603/README.md`：同步限位去抖确认后立即清零原点的说明。
- 行为说明：原点已建立时，任何实际触发 GPIO41 的场景均在 50 ms 去抖确认后立即清零位置；2026-12-21 起 OS 普通 0 mm 位置目标不再主动寻找 GPIO41，随动专用限位确认、手动推拉和重新回零仍适用立即清零。上电首次回零和回零失败恢复在原点未建立时保持原有停稳确认后由 `confirm_origin()` 建立零点的流程。
- 验证情况：源码与文档已修改，未编译、未烧录、未实机验证；待用户编译烧录后验证手动推至限位位置立即显示 0 mm，并回归自动内收与上电回零流程。

# 上位机与网页移除防撞增量入口（2026-12-18，已修改待验证）

- 需求：上位机和网页端不再需要“防撞增量”设置与显示；固件 `0x11` 命令本身已不支持，状态帧偏移 39 固定为 0。
- 修改文件：
  - `od_studio/src/embedded_studio/ui/panels/controls.py`：`_build_collision()` 删除“防撞增量”输入行及设置按钮。
  - `od_studio/src/embedded_studio/domain/od2_commands.py`：`TELEMETRY_FIELDS` 删除 `keyboard_collision_margin`，`NUMERIC_COMMANDS` 删除 `KEYBOARD_COLLISION_MARGIN`。
  - `od_studio/prototypes/desk_html_studio/index.html`、`src/ui/components/tray-controls.js`、`src/domain/commands.js`：删除防撞增量控件、按钮事件、遥测字段和命令范围入口。
  - `od2_ble_test/index.html`：删除小桌板防撞增量行、遥测“防撞增量”指标、电流读数中的增量和按钮事件监听；保留偏移 39 解码与 `0x11` 兼容常量。
  - `od_studio/tests/test_od2_commands.py`：遥测字段数量断言 26→25，删除 `keyboard_collision_margin` 字段断言。
- 保持不变：固件协议帧偏移 39 及 `0x11` 兼容处理、上位机协议偏移 39 解析、CSV 列 `keyboard_collision_margin` 和协议文档中的兼容字段说明，用于兼容旧日志和旧帧。
- 验证情况：源码已修改，未执行测试和实机验证；待用户运行 `od_studio` 测试并打开桌面端、网页原型与根目录网页确认界面不再出现防撞增量入口。

# 母线电流遇阻阈值四档与上位机/网页同步（2026-12-18，已修改待编译验证）

- 需求：不再上报 Iq 阈值，状态帧与设置命令统一改为母线电流阈值；母线阈值分四档 1000/1400/1800/2200 raw（一档最灵敏、四档最钝，默认二档 1400 raw）；上位机和网页端同步四档与母线阈值显示。
- 固件修改：
  - `applications/od2_contracts/include/od2_contracts.h`、`src/od2_contracts.c`：`OD2_KEYBOARD_STALL_LEVEL_MIN/MAX` 改为 1/4，四档阈值 1000/1400/1800/2200 raw；`od2_keyboard_stall_level_raw()`/`_from_raw()` 支持四档；契约快照字段改为 `speed_loop_stall_bus_current_raw`，驱动回调改为 `set_speed_loop_stall_bus_current_raw`。
  - `drivers/od2_m0603/include/od2_m0603_config.h`、`od2_m0603_config.c`：`speed_loop_stall_bus_current_raw` 默认值改为 1400 raw；配置版本 v12 升 v13，新增 v12 未修改的 1024 raw 旧默认值迁移到 1400 raw；v7～v11 迁移默认值改为 1400 raw。
  - `drivers/od2_m0603/include/od2_m0603_link.h`、`od2_m0603_link.c`、`drv_m0603b223_motor.c`、`main/od2_m0603_driver_adapter.c`：快照/设置接口改为母线阈值，adapter 按母线阈值反查四档档位；启动日志改为 `stall_bus_raw`。
  - `applications/od2_keyboard/src/od2_keyboard.c`、`applications/od2_control/src/od2_control_console.c`、`applications/od2_serial_protocol/src/od2_serial_protocol.c`、`applications/od2_ble/src/od2_ble_protocol.c`：`0x10`/`keyboard stall-current` 写入并上报母线阈值，`0x12`/`keyboard stall-level` 支持 1..4 档；状态帧偏移 27 上报母线阈值，偏移 38 上报由母线阈值反查的四档档位（0 自定义）；BLE 字段名保持兼容但数值改为母线阈值。
  - `od2_ble_test/index.html`：小桌板遇阻档位下拉改为四档，阈值标签改为母线防撞阈值、默认 1400，图表参考线和文案同步改为母线防撞阈值。
- 上位机与网页修改（`od_studio`）：
  - 桌面端 `src/embedded_studio/domain/od2_commands.py`、`ui/panels/controls.py`、`ui/panels/trend_area.py`、`ui/panels/firmware_console.py`、`infra/csv_report_template.py`、`domain/od2_protocol.py`：四档档位 1000/1400/1800/2200 raw，文案改为母线防撞档位/母线防撞阈值，默认阈值 1400；电流图 `right_axis_channels` 改为 `(1, 2)` 让母线与阈值共用右轴；固件调试档位范围改为 1..4。
  - 网页原型 `prototypes/desk_html_studio/index.html`、`src/domain/commands.js`、`src/ui/charts/current-chart.js`、`src/ui/components/trend-area.js`、`src/ui/components/firmware-console.js`、`src/infra/demo-device.js`、`src/infra/csv-report.js`：同步四档、母线防撞阈值文案和默认值 1400。
  - `od_studio/tests/test_od2_commands.py`、`tests/test_od2_firmware_console.py`、`docs/protocol/od2_binary_protocol_v2.zh.md`、`docs/development/libernovo_desk_debug.zh.md`：同步四档映射、范围与协议说明。
- 影响范围：状态帧偏移 27 语义从 Iq 阈值改为母线阈值（字段名 `keyboard_collision_limit` 保持不变以兼容 CSV/旧上位机解析）；偏移 38 取值扩展为 1..4；Iq 原始值仍保留在偏移 23 遥测；遇阻判定仍由母线电流、位置进度看门狗和电机 0x08 故障位负责。
- 验证情况：源码与文档已修改，按项目规则未执行编译、烧录和测试；待用户执行 ESP-IDF 编译、od_studio 测试，并实机验证四档切换、串口 `0x10`/`0x12`、状态帧偏移 27/38、BLE、桌面端/网页端图表和旧配置 v12 迁移。

# M0603 移除 Iq 电流遇阻判据（2026-12-18，已修改待编译验证）

- 需求：遇阻判定不再依赖 Iq 电流，只保留母线电流判据、位置进度看门狗和电机 0x08 故障位。
- 修改文件与函数：
  - `drivers/od2_m0603/od2_m0603_link.c`：删除 `detect_iq_jump()`、`detect_iq_absolute_stall()`、`iq_stall_sample_ready()`、`reset_iq_jump_tracking()`、`reset_iq_absolute_tracking()`、`reset_iq_stall_tracking()` 及对应 Iq 窗口/计数/速度参考常量；`PROGRESS_STALL_DECEL_MARGIN_MM` 仅由位置进度看门狗使用；`update_outward_stall()` 改为仅接收母线触发与电机故障位；`update_generic_speed_loop_stall()` 改为仅接收母线触发且只检查 `bus_current_valid`；`link_task()` 只调用 `detect_bus_stall()`、`update_outward_stall()`、`update_generic_speed_loop_stall()` 和 `update_speed_loop_progress_stall()`；所有停车/回零/目标入口统一调用 `reset_bus_stall_tracking()`；位置进度日志改为输出母线字段。
  - `drivers/od2_m0603/README.md`、`docs/压力膜/防撞逻辑说明.md`：同步遇阻判据改为母线、位置看门狗、电机故障位三条路径，Iq 仅保留遥测兼容。
  - Iq 串口解析和快照 Iq 原始值继续保留；Iq 阈值不再作为遇阻上报，状态帧偏移 27、`keyboard stall-current`/`stall-level` 命令随后已在四档母线阈值改动中改为母线阈值。
- 影响范围：M0603 外伸和收回遇阻不再被 Iq 阈值或 Iq 样本有效性影响；外伸母线触发锁存外端，收回母线触发上报 `BLOCKED` 且不锁存外端；回零仍由位置进度看门狗保护。
- 验证情况：源码与文档已修改，未执行编译和实机测试；待用户编译烧录后验证空载双向、外伸/收回施阻、硬撞击响应时间、低母线堵转由看门狗兜底、回零、旧配置迁移及两个 30 s 资源日志周期。

# M0603 双向母线电流遇阻判据（2026-12-18，已修改待编译验证）

- 需求：结合 2026-12-18 CSV/HTML 实测，正常运动母线电流稳定在低值（非锁存中位数 86 raw、稳定外伸中位数 106 raw），有阻力时升至 2000～3400 raw；将母线电流作为外伸和收回双向遇阻主判据，且不以速度变化作为前提条件。
- 修改文件与函数：
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：`motor_comm_t` 增加 `bus_current_sequence`，`update_bus_current_sample()` 每收到新母线帧递增，`drv_m0603b223_motor_get_telemetry()` 透传；`speed_loop_stop_reason_text()` 增加母线停车原因。
  - `drivers/od2_m0603/include/drv_m0603b223_motor.h`：遥测增加 `bus_current_sequence`，停车原因枚举增加 `DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT`。
  - `drivers/od2_m0603/include/od2_m0603_link.h`：快照增加 `bus_current_valid`、`bus_current_sequence`。
  - `drivers/od2_m0603/od2_m0603_link.c`：`update_snapshot()` 复制母线有效性和序号；新增 `reset_bus_stall_tracking()`、`detect_bus_stall()`；`detect_bus_stall()` 要求速度环运动、原点有效、母线反馈新鲜、目标与位置差大于 0.5 mm，连续 3 个新鲜母线样本达到阈值即确认，不判断速度；`update_outward_stall()` 外伸母线触发立即停车、上报 `OUTER_BLOCKED` 并锁存外端；`update_generic_speed_loop_stall()` 收回母线触发按 `BLOCKED` 停车且不锁存外端；`link_task()` 接入母线判定，`reset_iq_stall_tracking()` 同步清零母线计数。
  - `drivers/od2_m0603/include/od2_m0603_config.h`、`od2_m0603_config.c`：新增参数 `OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW` 与字段 `speed_loop_stall_bus_current_raw`，校验范围 1..32767；默认值及配置版本随后在四档改动中更新为 1400 raw/v13。
  - `main/od2_m0603_driver_adapter.c`：`prv_print_motor_config()` 输出新阈值，`prv_parse_config_param()` 增加 `bus_stall_current` 名称映射。
  - `drivers/od2_m0603/README.md`、`docs/压力膜/防撞逻辑说明.md`：同步遇阻判据和参数版本说明。
- 影响范围：仅固件端 M0603 速度环遇阻判定、配置表与调试参数；状态帧协议偏移未改，上位机“防撞阈值”仍显示 Iq 阈值；回零过程不参与母线判据；Iq 突变、Iq 绝对值和位置进度看门狗继续作为兜底。
- 验证情况：源码与文档已修改，按项目规则未执行编译与实机测试；待用户编译烧录后验证空载双向不误触发、外伸/收回施阻能停车、收回遇阻不锁存外端、低电流低母线堵转由看门狗兜底、回零正常、旧 NVS 配置迁移和两个 30 s 资源日志周期。

# 上位机删除电机电流图 ΔIq 波形（2026-12-17，已修改待用户验证）

- 需求：上位机不需要 ΔIq（相邻状态帧 Iq 差值）波形，删除桌面版与网页版的 ΔIq 曲线、读数及相关计算。
- 修改文件：
  - `od_studio/src/embedded_studio/ui/panels/trend_area.py`：`CURRENT_LABELS` 改为 `("Iq", "母线", "防撞阈值")`；构造 `_current_chart` 时去掉第 4 个颜色和 `delta_channel=3`；删除 `_last_iq` 及 `append_sample()`/`clear_trends()` 中的 ΔIq 计算与重置。
  - `od_studio/src/embedded_studio/ui/panels/trend.py`：`MultiTrendChart` 删除仅用于 ΔIq 的 `delta_channel` 参数、`_delta_plot` 子图、`_data_page` 容器及对应配色分支，`_build_plot()` 只构建主图和可选右轴。
  - `od_studio/prototypes/desk_html_studio/src/ui/charts/current-chart.js`：删除 `previousIq`、`lastDelta`、`getLastDelta()`、`drawDelta()` 与 `point.delta`，电流图只绘制 Iq、母线电流和防撞阈值。
  - `od_studio/prototypes/desk_html_studio/src/ui/components/trend-area.js`：读数区删除 `ΔIq` 行和 `current.lastDelta()` 调用。
  - `od_studio/prototypes/desk_html_studio/src/ui/charts/chart-utils.js`：更新 `sliceRange()` 注释中过时的 ΔIq 描述。
  - `od_studio/tests/test_od2_ui.py`：电流图通道数断言 4→3，电流图回归测试改为校验 Iq、母线、防撞阈值三通道及清图行为。
  - `od_studio/docs/development/libernovo_desk_debug.zh.md`：删除“下方增加 ΔIq 子图”的说明。
- 影响范围：仅上位机桌面版与网页原型显示及 UI 回归测试；D2 协议、固件、状态帧字段解析和压力膜相关图表不变。
- 验证情况：源码、测试与文档已修改，未执行测试（按项目规则由用户执行）；待用户运行 `od_studio` UI/协议测试并打开桌面版与网页端确认电机电流图不再出现 ΔIq 曲线与读数。

# D2 状态帧偏移 25 复用上报母线电流原始值（2026-12-17，已修改待用户编译验证）

- 需求/现象：上位机桌面版与网页端电流图只有 Iq 波形、母线电流恒为 0；需要补齐固件 D2 状态帧母线电流字段，且不扩展已满 64 字节的状态帧。
- 原因（代码直接证据）：`applications/od2_serial_protocol/src/od2_serial_protocol.c` 的 `publish_state()` 原先把偏移 25 固定写 0；`applications/od2_contracts/include/od2_contracts.h` 的 `od2_keyboard_snapshot_t` 只有 `current_ma` 和 `iq_current_raw`，没有母线原始值，`main/od2_m0603_driver_adapter.c` 的 `prv_get_snapshot()` 也未复制驱动快照已有的 `bus_current_raw`。od_studio 桌面版 `od2_protocol.py` 和 Web 原型 `protocol.js` 早已按偏移 25 解码 `keyboard_bus_raw`。
- 修改文件：
  - `applications/od2_contracts/include/od2_contracts.h`：`od2_keyboard_snapshot_t` 在 `iq_current_raw` 后新增 `int16_t bus_current_raw`。
  - `main/od2_m0603_driver_adapter.c`：`prv_get_snapshot()` 增加 `.bus_current_raw = driver_snapshot.bus_current_raw`。
  - `applications/od2_serial_protocol/src/od2_serial_protocol.c`：`publish_state()` 偏移 25 改为输出 `keyboard.bus_current_raw`（i16 小端），首次收到非零值打印 `State frame bus current online raw=%d`；新增静态标志 `s_bus_current_logged` 并在 `od2_serial_protocol_start()` 重置。
  - `index.html`：`decodeState()` 偏移 25 改名为 `busRaw`；`applyState()` 将 `[Iq, 母线]` 写入电流图并在首次非零时打印 `Bus current telemetry raw=...`；`drawCurrent()` 叠加蓝色母线曲线与数值标签；遥测面板改为“母线电流”（`mBus`），连接时重置提示标志。
  - 文档：固件 `docs/protocol/od2_binary_protocol_v2.zh.md`、`applications/od2_serial_protocol/README.md`，上位机 `od_studio/docs/protocol/od2_binary_protocol_v2.zh.md` 同步偏移 25 语义与状态帧实际长度（64 字节 / payload 58 字节）。
  - `od_studio/tests/test_od2_protocol.py`：补充 `keyboard_bus_raw` 往返断言与 `test_state_bus_raw_uses_offset_25_signed`，验证偏移 25 有符号 i16 原样解码。
- 资源与影响：契约快照新增 1 个 `int16_t`（约 2 字节，含对齐可能略增）；无新增任务、队列、动态内存、帧缓冲或局部大数组，状态帧仍为 64 字节（`LEN=59`），上位机无需改协议解析和图表代码即可显示母线波形。上位机旧固件仍显示 0。
- 遗留风险：偏移 25 原在固件旧文档中预留为后续 Iq 突变防撞的 `kb_iq_delta_raw`，后续合入该特性需另选字段；驱动快照的母线原始值在 250 ms 反馈超时后保持最后值且状态帧无独立有效位；母线反馈与控制槽交替，波形更新率低于状态帧 50 Hz。
- 验证情况：源码与文档已修改，未编译、未烧录、未实机验证（按项目规则由用户执行）。
- 待用户验证：①`idf.py build flash monitor` 后 `proto on`，母线原始值首次非零时日志出现一次 `State frame bus current online raw=...`，状态帧仍 64 字节、`LEN=59`、CRC 正常 ②od_studio 桌面版与 `desk_html_studio` 电机电流图出现母线曲线，小桌板运动时随母线反馈变化 ③固件根目录 `index.html` 电机电流图出现蓝色母线曲线，遥测“母线电流”与状态帧偏移 25 一致 ④`od_studio` 执行协议测试通过 ⑤至少观察两个资源统计周期。

# M0603 串口母线电流读取与 GPIO16 ADC 残留清理（2026-12-17，已修改待用户编译验证）

- 现象：`status`/BLE 的 `keyboard.current_ma` 恒为 0，无 `Motor total current` 日志；GPIO16 已固定给压力膜 A 路，旧 M0603 ADC 采样路径固定返回 false。
- 原因（代码直接证据）：`sample_bus_current()` 每次轮询把 `bus_current_valid` 置为 `bsp_tray_m0603b223_read_current()` 的返回值，而平台层该接口固定返回 false；同时 `enqueue_control()` 的次反馈槽只请求 `IQ_CURRENT` 或 `POSITION`，从未请求 `BUS_CURRENT(0x02)`，导致 `update_bus_current_sample()` 无调用来源。
- 修改文件：
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：删除 `CURRENT_SAMPLE_MS`、`last_current_sample_ms`、`last_current_log_ms`、`sample_bus_current()` 及初始化和轮询调用；`enqueue_control()` 通过 `next_control_secondary_feedback_type()` 让次反馈槽在 Iq/位置与 `BUS_CURRENT` 间交替；新增 `bus_current_feedback_fresh()` 与 `current_raw_to_absolute_ma()`，`update_bus_current_sample()` 换算无符号绝对值 mA 并在首次收到时打印 `Motor bus current feedback online`；`poll()` 与 `get_telemetry()` 按串口新鲜度刷新 `bus_current_valid`；`is_bus_current_low()` 恢复基于串口母线电流的低电流判据；Iq/母线反馈超时由 100 ms 调整为 250 ms。
  - `drivers/od2_m0603/include/drv_m0603b223_motor.h`：更新 `bus_current_ma` 与 `bus_current_valid` 注释。
  - `platform/od2_platform/src/od2_platform.c`、`platform/od2_platform/include/bsp_tray.h`：删除 `bsp_tray_m0603b223_read_current()` 及其结构体和声明，保留压力膜 GPIO16/ADC2 通道 5 采样。
  - 文档：`AGENTS.md`、`README.md`、`platform/od2_platform/README.md`、`docs/压力膜/防撞逻辑说明.md`、`drivers/od2_m0603/README.md` 同步“电流全部来自串口反馈解析、GPIO16 仅压力膜使用”。
- 资源与影响：无新增缓冲区、任务或动态分配；驱动结构体减少两个 `uint32_t` 字段；次反馈槽交替后 Iq 与母线电流反馈间隔约翻倍，遇阻连续样本确认时间相应增加，需实机复核。
- 验证情况：用户已编译烧录；2026-12-17 COM5 实机运动捕捉（0→100→40→100→50 mm）四段均到位、无故障/堵转/压力保护。串口逐帧反馈已出现 `0x02` 母线电流与 `0x04` Iq 交替；1 Hz 日志同时出现 `Motor IQ current` 与 `Motor total current`；`status` 空闲 `current=1mA`。捕捉结果：外伸 Iq 峰值 623.8~763.6 mA、母线电流峰值 26.0~42.8 mA；内收 Iq 峰值 793.2~898.7 mA、母线电流峰值 52.1~70.8 mA。
- 待用户验证：①确认速度环 Iq 遇阻仍能按预期触发（交替后样本间隔约翻倍）②观察至少两个资源统计周期 ③确认 BLE `keyboard_motor_bus_current_ma` 上位机显示与串口 `current` 一致。

# 跟随调桌期间临时关闭压力膜越限保护（2026-12-17，已修改待用户编译验证）

- 需求：跟随模式开启后调整桌高，小桌板向零点回收过程中可能因不同位置压力膜受力变化误触发急停或原生遇阻回退（`0x68`）；需要增加内部压力膜开关，调桌及本次随动运动结束后恢复。
- 用户确认边界：仅当跟随开启且随动周期 `cycle_active` 进行中时关闭；短按微调及所有未触发随动周期的桌面运动保持压力膜防撞生效，且不区分命令来源（后续补充确认并已修正控制层进入条件）；仅屏蔽越限触发与保护动作，采样/滤波/遥测/基准校准照常运行；桌面停止且本次随动周期结束（完成/失败/取消）后恢复；仅内部自动联动，不新增对外命令或状态字段。
- 后续修正（跟随模式持续生效）：压力膜保护接管原无条件调用 `set_follow_flags(false)`，导致微调触发保护后跟随模式被关闭；现已删除该调用，`takeover_by_pressure_protection()` 仅通过 `cancel_follow_cycle()` 取消当前周期并重置基准，保留跟随模式开启，日志补充 `follow_enabled` 字段。跟随模式仅在用户主动关闭（含童锁联动）时退出。
- 修改文件：
  - `applications/od2_pressure_guard/include/od2_pressure_guard.h`：新增 `od2_pressure_guard_set_protection_enabled(bool protection_enabled)` 声明与 Doxygen 注释。
  - `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`pressure_film_guard_state_t` 新增 `protection_enabled`（启动默认 `true`）；新增开关接口，切换时清空连续越限候选并打印 `Pressure protection temporary switch enabled=%u`；`od2_pressure_guard_tick()` 的 `IDLE` 分支在关闭时跳过 `prv_confirm_trigger_mask()` 屏蔽触发，采样/滤波/遥测/状态日志/校准保持原逻辑；非 `IDLE` 保护事务不受开关影响。
  - `applications/od2_control/src/od2_control.c`：新增静态状态 `s_pressure_protection_suppressed`；新增 `prv_sync_pressure_protection()`，在压力膜 tick 前根据随动状态同步开关（进入条件：随动开启且随动 `cycle_active`；恢复条件：桌面停止且随动周期结束）并打印 `Pressure protection switch suppressed=%u follow_enabled=%u cycle=%u desk_moving=%u at %lu ms`；`control_task()` 在快照后调用；`od2_control_start()`/`od2_control_stop()` 复位该状态。
  - 文档：`docs/压力膜/防撞逻辑说明.md` 新增“跟随调桌临时关闭保护”章节、当前限制与验证要点第 14 条；`applications/od2_control/README.md` 同步说明；`State/pitfalls.md` 新增对应现象与处理记录。
- 资源与影响：压力保护状态与控制层各新增 1 个 `bool`，无新增任务、队列、动态内存或任务栈变化；控制任务调用链新增一次静态状态查询和函数调用，无大局部变量；协议帧、BLE、USB 命令、随动与压力采样算法均不变。
- 验证情况：源码与文档已修改，未编译、未烧录（按项目规则由用户执行）。
- 待用户验证：①开启随动后调整桌高达到阈值触发随动周期，日志出现 `Pressure protection switch suppressed=1` 和 `Pressure protection temporary switch enabled=0` ②小桌板回收/随动期间压力膜读数越限不触发保护、不下发 `0x68` ③桌面停止且随动周期结束后日志出现 `suppressed=0` 和 `enabled=1`，之后持续按压仍正常触发保护 ④跟随开启时短按微调桌高（未达到随动阈值、无随动周期）压力膜防撞全程生效，不出现开关关闭日志 ⑤微调触发压力保护后日志 `Pressure protection takeover ... follow_enabled=1`，跟随模式保持开启且保护结束桌停稳定后按新基准继续生效 ⑥未达高度阈值、未产生随动周期时压力膜保持生效 ⑦调桌中途关闭随动模式仍等桌停且周期结束后恢复 ⑧至少观察两个资源统计周期。

# 压力膜低基准自动恢复与下限负值显示钳位（2026-12-16，已修改待用户编译烧录验证）

- 现象：上位机压力膜 A 路下限显示 `-246`（对应 `base_a=154/554`、`delta=400/800`），同时 A/B 两路基线均停止更新。
- 原因（代码直接证据）：`prv_commit_automatic_calibration()` 拒绝用满量程 `4095` 候选覆盖已建立的非饱和基准，新膜空载恢复满量程后 A 路基线无法升回；A 路越限使 `prv_obstacle_channel_mask()` 非 0，`prv_calibrate_stationary()` 的全局 `automatic_allowed` 同时阻止 B 路提交；上位机 `pressure_trigger_limits()` 直接用 `baseline - delta` 计算下限未做非负钳位。
- 修改文件：
  - `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`prv_commit_automatic_calibration()` 删除非饱和基准禁止饱和候选覆盖规则，低基准恢复 `4095` 时额外打印 `Pressure baseline recovered from low value`；`prv_calibrate_stationary()` 越限门控拆为 A/B 独立 `automatic_allowed_a/b` 并限频打印 `Pressure auto calibration gated`；`prv_update_calibration()` 极差超限重置限频打印 `Pressure calibration window reset`；新增两个静态日志限频时间戳（RAM +8 B）。
  - `od_studio/src/embedded_studio/domain/od2_protocol.py`：`pressure_trigger_limits()` 下限改为 `max(0, baseline - delta)`；`od_studio/prototypes/desk_html_studio/src/domain/commands.js` 的 `pressureTriggerLimits()` 同步 `Math.max(0, baseline - delta)`；`index.html` 的 `drawPressureChannel()` 下限按 `Math.max(0, baselineRaw - delta)` 计算。
  - `od_studio/tests/test_od2_protocol.py`：新增 `pressure_trigger_limits(154, 400) == (554.0, 0.0)` 用例。
  - 文档：`docs/压力膜/防撞逻辑说明.md`、`od_studio/docs/protocol/od2_binary_protocol_v2.zh.md` 同步下限 0 钳位、低基准自动恢复与按路越限门控说明。
- 预期影响：下限不再显示负数；低基准且空载稳定后，在越限门控允许时自动恢复到 `4095`；单路越限不再阻止另一路基线跟踪；采样、滤波、触发确认、保护状态机、协议字节和回退逻辑不变。
- 验证情况：源码与文档已修改，未编译、未烧录、未实机验证；待用户编译烧录后观察 `Pressure baseline updated/recovered` 日志、上下限显示与按压保护回归，并记录至少两个资源统计周期。

# 压力膜 32 次去极值采样与 7 帧中值滤波（2026-12-16，已修改待用户编译烧录验证）

- 需求：在方案 B（5 帧中值 + α=0.5 + 连续 3 帧确认，已烧录验证 195 mm 全程 0 误触发）基础上，用户要求“采样改成 32 次去极值，中值窗口扩到 7 帧试试”，并确认 ADC 去极值采用方案 B（去最高 4 个和最低 4 个），修改后由用户自行编译烧录。
- 修改位置：
  - `platform/od2_platform/src/od2_platform.c`：`PRESSURE_FILM_SAMPLE_COUNT` 16→32，新增 `PRESSURE_FILM_SAMPLE_TRIM_COUNT = 4U`；`prv_read_pressure_channel()` 改为缓存 32 个样本（局部 `int samples[32]`，128 B 栈），插入排序后剔除头尾各 4 个，对剩余 24 个求四舍五入均值；高位跌落诊断日志补充 `max=%d`。
  - `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`PRESSURE_FILM_MEDIAN_HISTORY_COUNT` 4→6，`prv_median5()` 更名为 `prv_median7()`，可剔除连续 ≤3 帧（60 ms）毛刺；α=0.5 低通与连续 3 帧越限确认保持不变。
  - `docs/压力膜/防撞逻辑说明.md` 已同步数据流、参数表与延迟说明。
- 资源与影响：ADC 两路读取耗时约翻倍至 1 ms / 20 ms 周期；平台层新增 128 B 局部数组（去掉原 min 变量），压力保护层静态 RAM 较 5 帧版增加约 16 B；真实持续按压保护延迟由约 80~100 ms 增至约 100~140 ms。
- 待验证项（用户自行编译烧录后）：静态与 0→50→150→195→150→0 mm 往复观察原始/滤波曲线与误触发情况；按压测试确认保护正常；记录两个周期的 `heap`/`min_heap`/`stack_free`（原方案 B 为 `heap=8550791`、`min_heap=8518668`、`stack_free=1996 B`）。大行程持续直流下拉仍需硬件排查。

# 压力膜静态 1 Hz 向下尖峰定位诊断（2026-12-15，已实机定位并完成多位置复测）

- 现象：od_studio 波形中 A 路空载（4095）每隔约 1.00 s 出现一次单帧向下尖峰，B 路仅零星出现；用户要求加诊断日志定位并直接测试，随后要求开启 D2 二进制协议并控制小桌板在 10/50/100/150/180/200/230 mm 多位置往复测试。
- 诊断改动（不改变采样、滤波和保护逻辑）：
  - `platform/od2_platform/src/od2_platform.c`：新增 `s_last_pressure_raw_a/b`（8 B RAM）与 `PRESSURE_FILM_DIP_DIAG_RAW=4000`；`prv_read_pressure_channel()` 统计 16 次采样最小值，仅在均值从 ≥4000 跌入 <4000 的跳变沿打印 `Pressure ADC step down ch=... avg=... min=... prev=...`，避免持续按压时刷屏。
  - `applications/od2_desk_service/src/od2_desk_service.c`：`od2_desk_service_tick()` 仅在 1 Hz 静止查询发送成功时打印 `Desk status query sent t=...`。
  - `drivers/od2_m0603/drv_m0603b223_motor.c`：`drv_m0603b223_motor_poll()` 仅在模式就绪后的 1 Hz 模式查询入队成功时打印 `Motor mode query sent t=...`。
- 直接证据（COM9 烧录后 25 s 日志）：25 s 内 A 路每次跌破 4000（`avg≈3443~3608`、`min≈3432~3455`、`prev=4095`）均发生在 `Desk status query sent` 之后 **12~13 ms**；同一时段 B 路未跌破 4000，M0603 的 1 Hz 模式查询后未出现下拉。`min` 与 `avg` 仅差约 80 计数，说明 16 次转换整体偏低，属于持续数十微秒以上的电压/地线瞬态跌落而非亚微秒数字毛刺。
- 验证情况：ESP-IDF v6.0.3 编译通过（修复了 GCC 15 下匿名枚举与 `adc_channel_t` 直接比较的 `-Werror=enum-compare` 告警），`od2_new.bin` 大小 `0x9fe50`，已烧录 COM9 并通过哈希校验；25 s 运行无保护误触发、无看门狗或错误日志。
- 多位置二进制协议复测（2026-12-15 晚，COM9，等效点击网页“开启协议”即 `proto on`，D2 脚本 `C:\Users\QX\AppData\Local\Temp\od2_tray_test.py` 逐点下发 10/50/100/150/180/200/230/180/100/50/10/0 mm 并短程复测 50/150/100/0 mm）：
  - 通信质量：共解析 3558 帧 64 字节状态帧，CRC 错误 0，确认 58 字节载荷走原始字节接口后二进制链路稳定；测试结束自动恢复 `proto off`。
  - 静态与短程阶段：开始/结束静态各 4 s 以及 0→50→150→100→0 mm 短程往复中 A/B 原始值稳定 4095，0 次高位跌落、0 次保护触发。
  - 大行程外伸异常：外伸超过约 148 mm 后 A 路下拉幅度和持续时间显著增大，共触发 **8 次** `Pressure protection triggered mask=1`；全程 `raw_a` 最低 3318、滤波最低 3418，`raw_b` 最低 3200、滤波最低 3501；200 mm 与 230 mm 目标均在约 177.34 mm 处被压力保护拦截（注：固件本身会把 230 mm 钳位到 225 mm 普通上限）。内收在约 178 mm 起步阶段也触发过 1 次保护，其余内收点正常回到 0.00 mm。
  - 外部输入干扰：外伸阶段日志出现多次 `hand_ctrl: Key pressed key=up/down/follow`，桌面被手动启动升降，因小桌板伸出 >50 mm 且 A 路越限，保护进入 `stop_both=1` 双轴回退；大行程下拉究竟是托盘真实受压/结构干涉还是手部触碰、线束拉伸引起，需在无人触碰且无手控器操作时单独复测区分。
  - 位置精度：外伸存在约 -0.95~-2.65 mm 机械回程间隙（如 150→147.65 mm），内收精度正常（100→99.94、50→50.95、10→11.04、0→0.00 mm）。
- 无人触碰大行程往复复测（2026-12-15 19:38，COM9，`od2_longstroke_test.py` 两轮 0→50→100→150→180→200→230→200→150→100→50→0 mm，`HandKeys=0`）：
  - 通信与静态：6003 帧状态帧 0 CRC 错误，全程无手控器按键事件；开始/结束静态各 6 s 两路均稳定 4095，0 次触发。
  - 150 mm 及以下正常：两轮 50/100/150 mm 均正常到位（误差 -1.0~-1.5 mm）且无保护触发。
  - 190~198 mm 持续受压（直接证据）：第一轮外伸 180→200 mm 在 191.08~195.70 mm 出现持续 114 帧下拉（最低 `raw_a=3222`、滤波 3457），200 mm 停在 195.70 mm 触发保护，230 mm 停在 196.99 mm 再次触发；内收时在 196.73 mm 停车状态下 A 路仍持续低于 3400 长达 20 s（3030 帧），连续拦截 200/150/100 mm 内收指令，直至下发 0 mm 才脱离并正常回到 0.00 mm。第二轮外伸在 191.89~198.10 mm 再次持续下拉（最低 `raw_a=3240`），230 mm 停在 198.06 mm，内收至 192.64 mm 时又短暂被拦，最终 0 mm 指令正常收回。
  - 结论：排除人为触碰后，小桌板在约 **190~198 mm** 区间仍存在真实的持续压力膜受压（停车后仍不释放），非 1 Hz 电气尖峰或单帧毛刺；B 路全程基本保持 4095（仅 4 帧低于 4000）。具体是机械结构干涉、线束拉扯还是环境遮挡物需在 180~200 mm 区间现场排查。
  - 无受压驻留与内收死锁补充（2026-12-15 20:0x，用户确认 190/200/225 mm 无受压）：外伸越过约 190 mm 后即使停车，A 路原始值仍稳定在约 3413（213.7 mm 时约 3635，228.7 mm 时约 3413），B 路稳定 4095，说明 VDDA/ADC 基准正常，仅 GPIO16 直流电位被拉低。保护门控 `trigger_mask != 0 && (tray_moving || stop_both)` 在低值区间形成内收死锁：下发内收指令 → `note_motion` 清 `rearm_mask` → 起步 `moving=1` 即再次触发保护急停；文本 `keyboard 0` 触发物理回零后 1 ms 被压力保护取消，进入 `Homing failed: cancelled by stop; motor disabled pending GPIO41` 与 `Pressure protection failed: tray stop timeout`，需重新上电回零或手动触发 GPIO41 恢复。
  - 分点驻留复测（板子恢复后，三档 delta=800 防拦截，0→190→200→225 mm）：188.7 mm 驻留 5 s `raw_a` 稳定 4095；198.8 mm 驻留 5 s `raw_a` 在 4030~4095 波动；220.5 mm 驻留 5 s `raw_a` 约 3702~3754（停车后缓慢回升）；内收途中停在 213.8 mm 时 `raw_a≈3760`，B 路全程 4095。代码侧已排查确认 GPIO16/ADC2_CH5 仅由 `od2_platform.c` 压力膜采样独占，无其他模块或外设复用，且 8 MB Octal PSRAM 使用 GPIO33~37 不涉及 GPIO16。
  - 测试后设备已通过重新上电检查回到 `position=0.0mm`、`origin=1`、`outer_limit=0`、`fault=0x00`、两路 4095。
- 遗留事项：待用户决定是否保留诊断日志，以及采取硬件隔离（如 UART1 与压力膜走线/共地优化）或软件抗扰措施；大行程外伸下拉已确认在无人触碰下仍于 190~198 mm 持续存在，建议检查该行程区间的托盘底面/压力膜安装/线束走向，或断开 JCB35N 通信线做交叉验证。

# 新压力膜高电平空载基准适配（2026-12-15，已修改待用户编译验证）

- 用户确认：当前新压力膜未施加压力时默认满量程，施加压力后 ADC 计数下降。COM9 两轮监听直接证据：固件与压力 ADC 启动正常，A/B 路绝大部分时间 `raw=4095`；旧固件 A 路曾建立 `base_a=4036`、B 路始终 `base_b=-1`，60 秒复测未观察到有效按压变化，也没有保护触发。
- 原因：`prv_update_calibration()` 原先将包含 `4095` 的候选标记为不可提交，而 `prv_obstacle_channel_mask()` 又要求对应路基准已建立，因此满量程空载的新膜无法完成 A/B 基准初始化；单纯调整 `delta` 无效。
- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`prv_update_calibration()` 允许稳定满量程窗口形成候选；`prv_commit_automatic_calibration()` 允许首次建立饱和基准，同时拒绝用饱和候选覆盖已建立的非饱和基准，并保留原有“只首次建立或上调、不跟随低值下调”规则；基准更新日志追加 `saturated` 字段。
- 不变项：ADC 采样、Q8 滤波、绝对偏差触发、三档默认值、运动门控、急停与 `0x68` 回退、协议和上位机均未修改；没有新增状态字段、任务、队列或动态内存，常驻 RAM 与任务栈不变。
- 文档 `docs/压力膜/防撞逻辑说明.md` 与 `State/pitfalls.md` 已同步新膜电气特性、满量程空载校准边界、硬件信号有效性验证和剩余阈值标定事项。
- 验证情况：已使用 ESP-IDF v6.0.3 编译并烧录到 COM9，`od2_new.bin` 大小 `0x9f990`，写入哈希校验通过。空载 A/B 路均建立 `base=4095`；小桌板约 1→80 mm 时 B 路仅在 78.9 mm 停止附近出现 2 帧下拉（raw 最小 4003、滤波最小 4029），约 80→1 mm 时 A 路仅在 2.26 mm 停止附近出现 2 帧下拉（raw 最小 3611、滤波最小 3853）；两次瞬态时 `moving=0`，基准保持 4095，未误触发。最终桌板约 2.2 mm、`fault=0x00`、组件无失败。
- 待验证：分别按压 A/B 膜确认信号变化与最小碰撞偏差，再验证小桌板运动中和桌面升/降双轴场景；三档 200/400/800 需结合新膜碰撞数据标定，最后观察至少两个资源统计周期并确认无异常。

# 遇阻锁存后允许新命令重新控制小桌板（2026-12-16，已修改待用户编译验证）

- 需求：小桌板外伸遇阻触发电流防撞后，继续下发控制命令无法运动；用户确认遇阻后任意方向的新位置/随动命令都应能解除锁存重新控制，遇阻只终止当次运动并上报失败。
- 修改文件：
  - `drivers/od2_m0603/od2_m0603_link.c`：
    - `execute_command()` 的 `LINK_COMMAND_TARGET` 分支删除 `outer_limit && target_mm > current_position_mm` 拒绝与“仅内收清除锁存”逻辑，改为驱动 `drv_m0603b223_motor_set_target()` 受理后无条件清除 `outer_limit_reached`；清除时打印英文日志 `Outer limit cleared by position target`。
    - `prv_execute_motion()` 删除 `outer_limit && target_um >= telemetry.position_um` 拒绝条件，驱动受理新随动目标后清除 `outer_limit_reached`，并打印 `Outer limit cleared by follow target`。
  - `applications/od2_keyboard/src/od2_keyboard.c`：
    - `od2_keyboard_handle()` 的 `OD2_CMD_KEYBOARD_POSITION` 删除 `OUTER_LIMIT` 状态下向外目标拒绝分支，锁存期间受理位置命令时打印 `Keyboard position accepted while outer limit active`。
    - `refresh_snapshot()` 补充 `KEYBOARD_APP_OUTER_LIMIT` 在驱动锁存解除后的状态恢复（按 `next.moving` 转 `MOVING`/`READY`），并打印 `Keyboard outer limit state cleared`。
  - 文档与约束：`AGENTS.md` 硬件约束同步改为“遇阻仅终止当前运动，新命令可解除锁存并重新控制”；`drivers/od2_m0603/README.md`、`applications/od2_keyboard/README.md` 同步。
- 预期行为：遇阻时当次操作仍以 `OD2_ERROR_KEYBOARD_OUTER_STALL` 结束并急停切电流环；之后任意位置命令（向内/向外/回零）或新随动目标均会解除锁存并运动，再次被阻挡则再次触发遇阻停车。
- 验证情况：源码与状态文档已修改，未编译、未烧录（按项目规则由用户执行）。待验证：①遇阻后下发向外大目标可正常受理并运动 ②向内与回零仍正常 ③日志出现 `Outer limit cleared by position target` / `Keyboard outer limit state cleared` ④再次遇阻仍能停车上报 ⑤至少两个资源统计周期正常。

# 防撞锁存后实时上报真实位置与最后目标（2026-12-16，已修改待用户编译验证）

- 需求：小桌板遇阻触发电流防撞后，手动推拉小桌板，od_studio 上位机与网页端位置需实时更新，目标显示触发前最后下发的真实目标。
- 修改文件：
  - `drivers/od2_m0603/od2_m0603_link.c`：
    - `update_snapshot()`：`outer_limit` 分支删除 `position_mm`/`target_mm` 强制覆盖为 230 mm，仅保留 `outer_limit_reached=true` 与 `fault=false`，位置改用驱动 `telemetry.position_um`，目标用 `s_last_command_target_mm`（最后下发真实目标）；新增限频日志 `Outer limit live report`（位置变化 ≥1 mm 且间隔 ≥1 s）。
    - `update_outward_stall()`、`update_speed_loop_progress_stall()`：锁存时不再覆盖快照位置和目标，只置 `outer_limit_reached=true`、`fault=false`。
    - 新增枚举 `OUTER_LIMIT_REPORT_LOG_INTERVAL_MS = 1000U` 与静态变量 `s_outer_limit_report_log_ms`（RAM +4 B）。
  - `applications/od2_keyboard/src/od2_keyboard.c`：`refresh_snapshot()` 的 `outer_limit_reached` 分支删除 `next.position_mm = structural_max_mm` 覆盖，仅保留状态 `OD2_KEYBOARD_OUTER_LIMIT`；进入该状态的边沿新增英文日志 `Keyboard outer limit active`。
  - 文档：`drivers/od2_m0603/README.md`、`applications/od2_keyboard/README.md` 同步外端锁存期间真实位置/目标上报说明。
- 行为变化：状态帧格式与 od_studio 桌面版/网页端代码不变，上位机直接解码状态帧偏移 13/17 即可随手动推拉实时刷新位置/目标；锁存与重新控制语义见顶部“遇阻锁存后允许新命令重新控制小桌板”条目。
- 验证情况：源码与状态文档已修改，未编译、未烧录（按项目规则由用户执行）。待验证：①外伸遇阻触发锁存后状态帧偏移 13 位置随手动推拉变化、偏移 17 保持触发前最后目标 ②od_studio 桌面版与网页端遥测/位置曲线实时刷新 ③日志出现 `Outer limit live report` 与 `Keyboard outer limit active` ④至少两个资源统计周期正常；锁存解除与重新控制验证见顶部“遇阻锁存后允许新命令重新控制小桌板”条目。

# 压力膜自动基准双向更新与越限自动收敛（2026-12-15，已修改待用户编译验证）

- 需求：用户确认压力膜自动空载基准改为双向更新（小桌板被推拉到外部且放重物或手压时读数可能偏大也可能偏小），静止空闲 5 s 后越限也自动收敛，手动校准与自动校准职责不变。
- 修改文件：`applications/od2_pressure_guard/src/od2_pressure_guard.c`。
  - 枚举新增 `PRESSURE_FILM_AUTO_CONVERGE_DELAY_MS = 5000`；`pressure_film_guard_state_t` 新增 `stationary_idle_since_ms` 与 `stationary_idle_valid`（静态 RAM +8 B，无新任务/队列/动态分配）。
  - `prv_commit_automatic_calibration()`：去掉“仅允许上调”判断，改为双向替换，仅当候选与旧基准相等时跳过；饱和候选仍不提交。
  - `prv_calibrate_stationary()`：维护连续静止空闲计时，运动/控制非空闲/反馈失效时清零并记录 `APP_LOGD`；`automatic_allowed` 改为 `feedback_valid && (obstacle_mask == 0 || 静止空闲满 5 s)`。
  - `prv_start_transaction()`：进入保护事务时清零 `stationary_idle_valid`，结束后重新累计 5 s。
  - 手动校准逻辑与职责不变。
- 文档：`docs/压力膜/防撞逻辑说明.md` 同步数据流、参数表、空载校准说明与当前限制。
- 验证情况：源码与状态文档已修改，未编译、未烧录（按项目规则由用户执行）。待验证：①小桌板推拉或放/取重物后空载读数双向变化，静止后 `base_a/base_b` 双向更新 ②越限后连续静止约 5 s 基准自动收敛，收敛前日志出现 `Stationary idle timer started` ③运动中或控制非空闲时计时清零、施压仍正常触发保护 ④手动 `0x14/0x15` 校准行为不变 ⑤至少两个资源统计周期正常。

# 小行程外伸遇阻防撞与近目标看门狗调整（2026-12-15，已修改待用户编译验证）

- 需求：用户确认大行程和小行程遇阻都需要触发小桌板电流防撞，解决近目标区域绝对电流判据关闭导致小行程遇阻不触发、持续往外顶的问题。
- 修改文件：仅 `drivers/od2_m0603/od2_m0603_link.c`。
  - `detect_iq_absolute_stall()`：普通定位近目标（目标前 `IQ_STALL_DECEL_MARGIN_MM=20mm`）不再整体跳过绝对电流判据；随动减速窗口（`s_motion_deceleration_um > 0` 且处于减速距离内）仍保留原豁免。近目标时使用 `IQ_STALL_NEAR_TARGET_CONFIRM_SAMPLES=10`（约 200ms 新鲜样本）确认，并新增 `s_iq_stall_position_reference_mm` 记录窗口起点位置，要求窗口内位置推进不超过 `s_config_snapshot.outward_stall_position_um`（默认 500um/0.5mm），超过则按正常减速/负载波动重置窗口。日志增加 `near_target` 与 `position_delta_mm`。
  - `update_speed_loop_progress_stall()`：普通定位近目标确认窗口从 700ms 缩短为 `NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS=300ms`（启动宽限仍 200ms）；位置推进阈值在已见到推进的近目标阶段改为 `s_near_target_progress_threshold_mm=0.5mm`，避免 0.05mm 微小爬行反复重置计时；随动减速窗口仍保持 700ms/0.05mm。日志增加 `near_target`。
  - `reset_iq_absolute_tracking()` 同步清零新增位置参考值；静态内存新增 1 个 float，无新任务、队列或动态分配。
- 预期效果：小行程或大行程在目标前 20mm 内遇到阻挡且电流超阈值时约 200ms 内停车并锁存 `outer_limit`；电流未达阈值时位置看门狗最迟约 300ms 兜底停车；正常定位低速到位和随动减速仍不误触发。
- 验证情况：源码与状态文档已修改，未编译、未烧录（按项目规则由用户执行）。待验证：①外伸 +5mm/+10mm 小行程阻挡触发 ②大行程阻挡触发 ③近目标正常到位无误停 ④带载和随动末段未误触发 ⑤至少两个资源统计周期正常。

# 小桌板遇阻状态与电流防撞显示修复（2026-12-15，已修改待用户验证）

- 现象：实机外伸被阻挡时日志打印 `Iq outward absolute stall detected`（`iq_raw=-8727 threshold_raw=6144 position_mm=82.104`），固件随后锁存 `outer_limit`（`kb_flags` bit5）且 `fault_code=0`；网页上位机却把“小桌板状态”显示为“故障”，“电流防撞”显示“正常”。
- 直接原因：固件 `od2_m0603_link.c` 的 `update_outward_stall()` 将外伸堵转统一置 `outer_limit_reached=true`、`fault=false`、位置/目标覆盖为 230 mm，不置 `kb_flags` bit7 或 `kb_fault=0x80`；od_studio 桌面版 `keyboard_state_text()` 与网页 `keyboardStateText()` 都把 bit5 映射成故障，且 `collision_active` / `collisionActive()` 只认 bit7 或 `0x80`。
- 修改（od_studio）：`src/embedded_studio/domain/od2_commands.py` 的 `keyboard_state_text()` 将 bit5 返回独立状态 `outer_limit`；`ui/panels/telemetry.py` 的 `STATE_TEXT` 增加 `outer_limit -> 遇阻`，且 `FAULT_STATES` 不包含它，状态行不再染红；`domain/od2_protocol.py` 的 `collision_active` 把 `keyboard_flags` bit5（0x20）一并视为防撞触发。网页 `prototypes/desk_html_studio/src/domain/commands.js` 的 `keyboardStateText()` bit5 返回“遇阻”，`collisionActive()` 同步包含 bit5。更新 `tests/test_od2_commands.py`、`tests/test_od2_protocol.py`、`tests/test_od2_theme.py` 断言。
- 影响范围：仅 od_studio 桌面版与网页原型显示映射，不改固件协议与状态上报；固件外伸 Iq 堵转与位置无进展看门狗都置 bit5，均显示“遇阻/触发”。
- 验证情况：od_studio `pytest` 全量、`ruff check .`、`check_format.py`、`check_structure.py`、`check_ui.py --strict`、`check_version.py` 均通过；网页 `commands.js` 语法检查通过。未实机连接验证页面显示。
- 遗留风险：协议层仍未区分“外伸中途阻挡”和“结构极限”，统一按 bit5 上报；若需区分需固件另改 `fault_code 0x80`/bit7 语义。

# 压力膜 A/B 独立空载校准命令（2026-12-15，已修改待用户编译验证）

- 需求：固件、od_studio 桌面版、od_studio Web 原型与固件仓 `index.html` 增加压力膜校准指令；用户确认：A/B 各一个独立无参数命令（`0x14` / `0x15`）、校准基准不写 NVS（小桌板不同位置基准随时变化）、三端同步修改。
- 契约 `applications/od2_contracts/include/od2_contracts.h`：`od2_command_type_t` 末尾追加 `OD2_CMD_PRESSURE_CALIBRATE_A`、`OD2_CMD_PRESSURE_CALIBRATE_B`。
- 压力保护 `applications/od2_pressure_guard`：头文件新增 `od2_pressure_guard_calibrate(uint8_t channel_index)`；源文件新增手动校准状态 `pressure_film_manual_calibration_t`（`started_ms`、`active`），A/B 独立；`prv_calibrate_stationary()` 在静止窗口内累计目标通道候选，失败条件为运动/控制不空闲/反馈失效/饱和/2 s 超时，失败保持旧基准与旧 ready；成功后无条件替换旧基准（允许升高或降低）；校准期间遥测快照对应基准上报 `-1`，保护判定继续使用旧基准；进入保护事务时取消进行中的手动校准；基准不写 NVS。
- 控制层 `applications/od2_control/src/od2_control.c`：`dispatch_command()` 增加两个校准命令分支，转发到 `od2_pressure_guard_calibrate(0/1)`。
- 控制台 `od2_control_console.c`：`pressure` 子命令增加 `pressure calibrate a|b`（非法通道回用法提示），`help` 描述同步。
- 串口协议 `od2_serial_protocol.c`：新增 `COMMAND_ID_PRESSURE_CALIBRATE_A 0x14`、`COMMAND_ID_PRESSURE_CALIBRATE_B 0x15`，分别走 `handle_empty_command()`；状态帧仍为 58 字节、无字段变化。
- 固件仓 `index.html`：压力膜卡片增加“校准 A 路”“校准 B 路”按钮，命令表补 `0x14`/`0x15`；`README.md` 文本命令补 `pressure calibrate a|b`。
- od_studio 桌面版：`domain/od2_protocol.py` 命令表补 `PRESSURE_CALIBRATE_A: 0x14`、`PRESSURE_CALIBRATE_B: 0x15`；`domain/od2_commands.py` 将两命令加入 `EMPTY_COMMANDS`；`ui/panels/controls.py` 的 `PressureControls` 增加“校准 A 路”“校准 B 路”按钮；`ui/panels/firmware_console.py` 增加 `pressure calibrate a/b` 文本命令按钮；`docs/protocol/od2_binary_protocol_v2.zh.md` 同步命令总表、命令小节、状态帧基准字段说明、上位机入口表与浏览器上位机说明。
- od_studio Web 原型 `prototypes/desk_html_studio`：`domain/protocol.js` 命令表补 `0x14`/`0x15`；`domain/commands.js` 加入空命令校验；`ui/components/tray-controls.js` 绑定两按钮；`index.html` 压力膜分组增加“校准 A 路/校准 B 路”按钮、固件调试增加 `pressure calibrate a/b` 按钮与手动命令示例；`README.md` 同步说明。
- 文档：两仓 `docs/protocol/od2_binary_protocol_v2.zh.md` 与固件 `docs/压力膜/防撞逻辑说明.md` 已同步空载校准流程、失败语义、不写 NVS 边界与验证要点；`applications/od2_control/README.md` 更新。
- 资源与影响：保护状态静态新增两个手动校准状态（各 8 B，共 16 B）；无新任务、队列或动态分配；状态帧格式、旧上位机兼容性与自动基准逻辑不变；手动校准基准仅内存生效。
- 验证情况：源码与文档已修改，固件未编译、未烧录（按项目规则由用户执行）；od_studio 门禁结果见交付报告。
- 待用户验证：`idf.py build flash monitor` 后 ①`proto on` 下发送 `0x14`/`0x15` 回 ACK，状态帧对应偏移 47/49 短暂为 `-1` 后出现新基准，另一路不变 ②校准中让桌面或小桌板运动、保护进行中或重复发送应失败/拒绝且旧基准保持 ③USB 文本 `pressure calibrate a|b` 与 `status` 基准回显正常 ④断电重启后基准按自动学习重新建立（不写 NVS）⑤三端上位机按钮/文本入口可用，校准期间对应基准显示 `--`。

# D2 二进制帧改走独立原始字节接口（2026-12-15，已修改待用户编译验证）

- 问题：手压小桌板时压力膜 A 路数值进入 `0x0A00~0x0AFF`，D2 状态帧内出现 `0x0A` 字节，经 `stdout` 的 `LF → CRLF` 行尾转换插入 `0x0D`，帧长由 64 变 65/66、CRC 失败，上位机丢弃整帧，压力波形断档并出现每 20 ms 一条短乱码日志。
- 新增 `applications/od2_serial_port` 组件：`od2_serial_port_start()` 安装 USB Serial/JTAG 驱动（TX 512/RX 256）并调用 `usb_serial_jtag_vfs_use_driver()` 让文本 `stdout` 走驱动 TX 环形缓冲；`od2_serial_port_stop()` 恢复 VFS 非驱动模式并按需卸载驱动；`od2_serial_port_read_bytes()` 供 console 读取原始接收字节；`od2_serial_port_write_binary()` 校验参数后一次调用 `usb_serial_jtag_write_bytes()` 原样写入完整数据，不做行尾转换，超时返回 `ESP_ERR_TIMEOUT` 且不写入半块。
- `applications/od2_serial_protocol/src/od2_serial_protocol.c`：`send_frame()` 删除 `fwrite(..., stdout)` / `fflush(stdout)`，把 `\r\n` 前缀与 64 字节帧组装到 66 字节 `line` 缓冲后一次调用 `od2_serial_port_write_binary()`（超时 10 ms），失败通过 `log_write_failure()` 以 1 s 间隔限频告警；状态帧、ACK、ERROR 全部走该二进制接口。移除未使用的 `<stdio.h>` 依赖。
- `applications/od2_console/src/od2_console.c`：驱动安装/卸载与字节读取迁移到 `od2_serial_port`；`od2_console_start()` 调用 `od2_serial_port_start()`，任务创建失败回滚 `od2_serial_port_stop()`；`od2_console_stop()` 调用 `od2_serial_port_stop()`。
- 构建依赖：`applications/od2_serial_protocol/CMakeLists.txt` 新增 `od2_serial_port`，`applications/od2_console/CMakeLists.txt` 以 `od2_serial_port` 替换直接 USB 驱动依赖；未修改 `sdkconfig` / `sdkconfig.defaults`。
- 文档同步：`docs/protocol/od2_binary_protocol_v2.zh.md` 与 `applications/README.md` 更新输出通道说明。
- 资源与影响：无新增任务、队列或动态分配；协议任务发送时栈上 `line[66]` 相比原先 `frame[64]` 增加 2 字节；新增组件静态状态为 2 个 `bool`，协议模块新增 1 个 `int64_t` 限频时间戳；USB 驱动 TX 环形缓冲 512 字节原已分配，改由文本与二进制共用。D2 帧格式、CRC、字段偏移及上位机不变；文本日志仍保留 VFS 的 CRLF 转换。
- 验证情况：源码与文档已修改，未编译、未烧录（按项目规则由用户执行）。
- 待用户验证：①`idf.py build flash monitor` 后启动日志出现 `USB serial port started: tx_buffer=512 rx_buffer=256`，控制台文本与命令正常；②抓原始串口流确认帧前为 `0D 0A AA 55 3B 01`、帧内不再插入 `0D`、帧长恒 64 且逐帧 CRC 通过；③手压使 `pressure_raw_a` / `pressure_filtered_a` 进入 `0x0A00~0x0AFF` 时上位机 `parser.errors` 不增长、压力波形连续、无每 20 ms 短乱码日志；④`proto on/off`、ACK/ERROR 与至少两个资源统计周期正常。

# 压力膜上顶遇阻回退（2026-12-15，已修改待用户编译验证）

- 需求：压力膜保护原先只实现桌面下降时的双轴遇阻回退，桌面上升（上顶）途中施压不会触发桌面回退；用户确认期望上升与下降采用完全一致的保护逻辑，并确认四项边界：小桌板伸出 > 50 mm 门槛同样适用于上顶、回退生效判定按触发方向反向确认高度、`note_motion` 纳入 `DESK_UP` 与定高、一并修复 `refresh_manual_motion()` 未清方向标记的遗漏。
- 契约 `applications/od2_contracts/include/od2_contracts.h`：`od2_desk_snapshot_t` 新增 `bool moving_up`（最近受理的桌面运动方向为上升）。
- 桌面服务 `applications/od2_desk_service/src/od2_desk_service.c`：`OD2_CMD_DESK_UP` 受理时置 `moving_up = command->bool_value`、`moving_down = false` 并打印 `Desk direction up=%u`；`DESK_DOWN`、`DESK_STOP`、`DESK_EMERGENCY_STOP`、`DESK_HEIGHT`、`DESK_MEMORY_RUN`、`OBSTACLE_RETRACT`、`od2_desk_service_stop()`、目标到位/故障/超时分支统一清零 `moving_up`；`refresh_manual_motion()` 失败路径补清 `moving_down/moving_up`，修复既有方向标记残留。
- 压力保护 `applications/od2_pressure_guard/src/od2_pressure_guard.c`：状态新增 `trend_ascending`、`retract_expected_down`；`prv_update_height_trend()` 同步计算上升趋势；IDLE 门控新增 `ascending`（`moving_up || (!moving_down && trend_ascending)`），`stop_both = (descending || ascending) && 小桌板位置 > 50 mm`；`prv_start_transaction()` 记录上升触发方向并打印 `ascending=%u`；`prv_handle_retracting()` 生效判定改为按触发方向反向确认桌高（下降触发期待回升、上升触发期待下降，无有效起点才退回 `!moving`），`retract finished` 日志追加 `descending=%u`；`prv_finish_transaction()` 复位新增状态；`od2_pressure_guard_note_motion()` 新增 `OD2_CMD_DESK_UP` 并在 `DESK_HEIGHT` 受理时直接解除桌面屏蔽。
- 文档 `docs/压力膜/防撞逻辑说明.md`：触发条件、`retracting` 回退生效判定、重新准入说明同步为下降/上升对称，验证要点新增第 10 条上升途中施压验证。
- 资源与影响：保护状态静态增加约 2 字节，无新任务、队列或动态分配；协议帧格式、上位机与驱动 `0x68` 指令均不变。回退生效判定收紧为依赖真实高度反向变化（原先下降路径主要靠 0x68 受理后 `moving` 立即清零通过），需实机确认快速反馈窗口内桌高帧及时刷新。
- 验证情况：源码与文档已修改，未编译、未烧录（按项目规则由用户执行）。
- 待用户验证：①小桌板伸出 > 50 mm 时手动上升与向上定高途中施压，日志 `stop_both=1 ascending=1`，控制器反向下降回退并出现 `retract finished height=... descending=1` ②上升时小桌板未伸出只停小桌板 ③下降双轴回退仍按原行为完成，不再出现 2.5 s 内 `retract command not effective` 误判 ④停止命令可取消回退 ⑤保护结束后手动上升/下降与定高可重新准入。

# 压力膜原始数据上报与三端九图波形（2026-12-15，已修改待用户编译验证）

- 需求：在 54 字节压力膜状态帧基础上，追加 A/B 路原始 ADC 计数上报；od_studio 桌面版、od_studio Web 原型（`desk_html_studio`）与固件仓 `index.html` 增加两路独立波形，并补充「打压电压波形」（用户确认为电压波形，按 3300 mV 满量程换算，A/B 各一张独立单轴图）。触发最大/最小值经用户确认为「触发上下限阈值」（空载基准 ± delta），不占用协议字节，由上位机计算绘制。
- 固件改动：
  - `applications/od2_pressure_guard/include/od2_pressure_guard.h`：`od2_pressure_guard_snapshot_t` 新增 `raw_a`/`raw_b`（i16，`-1` 无效）。
  - `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`s_telemetry` 初值与 `od2_pressure_guard_start()` 初始化 `raw_a/raw_b = -1`；`prv_publish_telemetry()` 填充 `s_guard.raw_a/raw_b`。
  - `applications/od2_serial_protocol/src/od2_serial_protocol.c`：`STATE_PAYLOAD_BYTES` 54→58（恰好用满 64 字节帧上限，`LEN=59`）；`publish_state()` 在偏移 54/56 追加 `put_u16(payload, 54U, (uint16_t)pressure.raw_a)` 与 `56U`。
  - `applications/od2_control/src/od2_control_console.c`：`status` 的 `pressure_protection` 行增加 `raw_a=%d raw_b=%d`。
- 固件仓 `index.html`：状态帧兼容 39/43/54/58 字节（54 字节旧帧缺原始段仍画滤波曲线）；压力区拆为 A/B 计数 + A/B 电压共 4 张独立单轴图（`drawPressureChannel`），绘制原始细线、滤波实线、基准虚线、`基准±delta` 上下限点划线及文字标注；遥测新增原始值与 mV 读数（`raw × 3300 / 4095`）。
- od_studio 桌面版：`domain/od2_protocol.py` 帧长 58（兼容 39/43/54/58）、`StateSample` 增加 `pressure_raw_a/b`，新增 `adc_raw_to_mv()` 与 `pressure_trigger_limits()`；`domain/od2_commands.py` 与 `services/od2_session.py` 增加原始值与滤波电压 mV 投影；`ui/panels/trend.py` 新增 `PressureTrendChart`（原始/滤波双曲线 + 基准/上下限三条水平参考线）；`ui/panels/trend_area.py` 拆为 9 张可停靠趋势图。
- od_studio Web 原型 `prototypes/desk_html_studio`：`protocol.js`、`commands.js`（`adcRawToMv`、`pressureTriggerLimits`）、`session.js`、`demo-device.js` 同步支持 58 字节帧与原始/电压数据；`pressure-chart.js` 改为单路计数/电压双用图；`index.html` 与 `styles/layout.css` 更新为 9 行网格。
- 文档同步：两仓 `docs/protocol/od2_binary_protocol_v2.zh.md` 与 `docs/压力膜/防撞逻辑说明.md` 已更新偏移 54/56、64 字节帧长（50 Hz 约 3.2 KB/s）、波形对应表与验证要点。
- 资源与内存：快照结构体 10→14 B（静态 RAM +4 B）；协议任务 `publish_state()` 栈上 payload +4 B、快照 +4 B（共 +8 B，4096 B 栈充足）；无新增任务、队列或动态分配，旧版 39/43/54 字节帧向后兼容。
- 验证情况：od_studio 全部 7 项门禁通过（`pytest` 247 项、`ruff check .`、`check_format.py`、`check_structure.py`、`check_ui.py --strict`、`check_version.py`）；固件未编译、未烧录（按项目规则由用户执行）。
- 待用户验证：`idf.py build flash monitor` 后 ①`proto on` 状态下帧长 64 字节、`LEN=59`，偏移 54/56 原始 ADC 随按压变化，空载时接近基准、饱和或无效时为 `-1` ②`status` 输出 `raw_a/raw_b` ③桌面版与两网页端 A/B 计数、A/B 电压四张图实时刷新，基准与上下限参考线随档位切换（200/400/800）正确移动 ④50 Hz 下无丢帧或 CRC 错误，至少观察两个资源统计周期确认栈与堆稳定。

## 压力膜波形参考线颜色与纵轴范围修正（2026-12-15，已修改待用户验证）

- 现象：用户反馈上位机与网页压力膜波形中基准值、触发上下限没有呈现为颜色区分的清晰曲线。
- 根因（直接代码证据）：桌面版 `PressureTrendChart` 用 `pg.InfiniteLine` 画三条阈值参考线，但 pyqtgraph 的 Y 轴自动缩放只统计数据曲线、不把 `InfiniteLine` 计入范围，基准 500 / delta 400 时上限 900、下限 100 被裁出画面外；同时基准线复用原始曲线灰色 `palette.muted`，上下限用 accent 蓝，区分度不足。网页端 `index.html` 基准线直接复用滤波曲线颜色，两个网页端上下限共用同一种细点线。
- 修正：桌面版 `src/embedded_studio/ui/panels/trend.py` 将基准线改为 `palette.success` 绿色虚线（1.2px）、上下限改为 `palette.danger` 橙红点线（1.2px），标题读数按参考线颜色染色；新增 `_update_y_range()` 把基准与上下限纳入纵轴范围（`clear()` 时恢复自动缩放）。固件仓 `index.html` 的 `drawPressureChannel()` 改为基准 `#22c55e` 4,4 虚线、上下限 `#ef4444` 2,3 点线并补齐基准值右端标注。od_studio 网页原型 `src/ui/charts/pressure-chart.js` 改为基准 `--curve-d`、上下限 `--danger`，线宽 1.2px，基准标注移到线下避免与上下限重叠。
- 验证情况：od_studio `pytest`（含新增纵轴范围断言）、`ruff`、`check_format.py`、`check_structure.py`、`check_ui.py --strict`、`check_version.py` 全部通过；两网页端 JS 语法检查通过。固件 C 代码与协议未改动。

# 压力膜防撞三档调节与三端波形（2026-12-15，已修改待用户编译验证）

- 需求：压力膜防撞灵敏度支持按档位协议调节，固件与上位机两侧协议文档同步更新；od_studio 桌面版、od_studio 网页版（desk_html_studio）与固件仓 index.html 三端增加压力档位设置和 A/B 滤波波形。用户确认：三档 200/400/800（暂定值需实机标定）、NVS 持久化、状态帧扩展到 54 字节。
- 契约 `applications/od2_contracts`：新增 `OD2_PRESSURE_LEVEL_MIN/MAX`（1/3）、`OD2_PRESSURE_DELTA_MIN/MAX_RAW`（1/2000）与三档偏差 `OD2_PRESSURE_LEVEL_1_DELTA_RAW=200`、`_2_=400`（与现网默认一致）、`_3_=800`；`od2_command_type_t` 末尾追加 `OD2_CMD_PRESSURE_LEVEL`；新增纯换算函数 `od2_pressure_level_delta_raw()`、`od2_pressure_level_from_delta_raw()`。
- 压力保护 `applications/od2_pressure_guard`：新增 `od2_pressure_guard_set_level()`（校验档位→换算偏差→写 NVS `od2_press` 命名空间 `delta` 键→更新 `s_guard.delta_raw`，保存失败保持旧值并回错误）；新增 `od2_pressure_guard_snapshot()` 遥测快照访问器（portMUX 自旋锁，供协议任务跨任务读取 A/B 滤波值、基准、偏差）；`prv_publish_telemetry()` 在 tick 内每拍发布快照（基准滞后一拍不影响 50 Hz 波形）；`od2_pressure_guard_start()` 启动时经 `prv_load_delta_from_nvs()` 恢复偏差，无记录或越界（1..2000 之外）回退默认 400 并告警；CMake 增加 `nvs_flash` 依赖。
- 控制层 `od2_control.c`：`dispatch_command()` 新增 `OD2_CMD_PRESSURE_LEVEL` 分支直通 `od2_pressure_guard_set_level()`；压力档位是配置命令，不进 `prv_command_is_motion`/`is_stop`，保护期间也不被 `od2_pressure_guard_blocks_command()` 拦截（非 IDLE 阶段改档位无害，偏差只在 IDLE 判定用）。
- 控制台 `od2_control_console.c`：新增 `pressure level <1..3>` 文本命令（非法回用法提示）；`status` 新增 `pressure_protection` 行（filtered_a/b、base_a/b、delta、level，level 由偏差反查）。
- 串口协议 `od2_serial_protocol.c`：新增命令 `0x13 PRESSURE_LEVEL`（i32 1..3，非法由 set_level 回 BAD_ARG）；`STATE_PAYLOAD_BYTES` 43→54，偏移 43..53 依次为 `pressure_filtered_a/b`（i16，-1 无效）、`pressure_baseline_a/b`（i16，-1 未建立）、`pressure_delta`（u16）、`pressure_level`（u8，由偏差反查）；帧 49→60 字节，50 Hz 约 3.0 KB/s。
- 固件仓浏览器上位机 `index.html`：`decodeState` 兼容 39/43/54 字节帧（43 字节旧帧压力字段为 null 不画点）；新增"压力膜"卡片（防撞档位下拉+设置按钮下发 `0x13`）；新增"压力膜 A/B 滤波"波形（A/B 滤波实线+基准虚线）；遥测新增 6 项压力指标；charts 网格 3 行改 4 行（压力与电流各占整行 wide）。
- od_studio 桌面版（`main` 分支工作区）：`domain/od2_protocol.py` 帧长 54、`StateSample` 新增 6 个压力字段（默认 None）、`COMMAND_IDS` 加 `PRESSURE_LEVEL=0x13`；`domain/od2_commands.py` 新增档位表/文案/校验与 6 项遥测字段；`services/od2_session.py` 投影压力读数；`ui/panels/controls.py` 新增 `PressureControls`（压力膜组，防撞档位下拉）；`ui/panels/trend_area.py` 新增第六张"压力膜滤波"双曲线图；`ui/panels/firmware_console.py` 新增 `pressure level` 参数行；测试更新为 54 字节帧并新增压力编解码/旧帧兼容/命令/UI 测试（pytest 全过、check_format/check_structure PASS）。
- od_studio 网页版 `prototypes/desk_html_studio`：`src/domain/protocol.js` 帧长 54 与压力字段解码；`commands.js` 档位表与校验；`session.js` 读数投影与演示模式压力数据；新增 `src/ui/charts/pressure-chart.js`（A/B 滤波双曲线+基准虚线）；`index.html` 压力膜分组、第六张图、`pressure level` 调试行与手动命令示例；charts 网格 5 行改 6 行。
- 协议文档两仓同步：固件仓与 od_studio 的 `docs/protocol/od2_binary_protocol_v2.zh.md` 均补状态帧 43..53 偏移表、`0x13` 小节、命令总表、上位机入口表与波形对应表；od_studio 版保留其 0x11 COLLISION_MARGIN 语义差异。`docs/压力膜/防撞逻辑说明.md` 新增"防撞档位"章节并修订"当前限制"（delta 档位配置与 NVS 持久化已提供）。
- 资源：`od2_pressure_guard` 静态新增遥测快照 11 B + 自旋锁 4 B；协议任务 `publish_state` 栈上 payload +11 B（4096 B 栈可忽略）；无新增任务、队列或动态分配；NVS 写发生在控制任务（`nvs_commit` 毫秒级，与 od2_AppStored 直接保存模式一致）。
- 行为不变项：默认二档 400 与现网完全一致；首次上电无 NVS 记录走默认；采样、滤波、空载基准学习、触发判定结构（仅 delta 来源变为可配置）、回退与失败恢复逻辑均不动；BLE 不动（维持"不提供 BLE 压力状态"边界）。
- 验证情况（上位机部分已由助手完成）：od_studio `pytest` 全部通过、`check_format.py`/`check_structure.py` PASS；固件未编译、未烧录（按项目规则由用户执行）。
- 待用户验证：`idf.py build flash monitor` 后 ①启动日志 `Pressure guard started delta=400 level=2` ②`pressure level 1/2/3` → delta 200/400/800 且 `status` 的 `pressure_protection` 行同步，非法 0/4 被拒 ③断电重启档位保持 ④串口 `0x13` 各档回 ACK，状态帧 60 字节、偏移 51/53 正确 ⑤三端波形 A/B 滤波曲线实时刷新，施压偏离基准触发保护 ⑥二档下施压保护行为与改前一致 ⑦至少两个资源统计周期。

# 小桌板遇阻灵敏度三档协议可调（2026-12-14，已编译烧录并实机验证）

- 需求：小桌板电机遇阻即停不稳定（表现为该停不停/停得晚），要求遇阻等级可通过协议按一档/二档/三档调节。用户确认三档方向为一档最灵敏、三档最钝，档位只联动 Iq 绝对阈值，并保留既有 raw 阈值命令用于精细标定。
- 契约 `applications/od2_contracts/include/od2_contracts.h`：新增 `OD2_KEYBOARD_STALL_LEVEL_MIN/MAX`（1/3）与三档阈值 `OD2_KEYBOARD_STALL_LEVEL_1_RAW=5120`、`_2_RAW=6144`（与驱动既有默认值一致）、`_3_RAW=6656`；`od2_command_type_t` 末尾追加 `OD2_CMD_KEYBOARD_STALL_LEVEL`（不位移既有枚举数值）；`od2_keyboard_snapshot_t` 新增 `speed_loop_stall_level`（0 表示阈值不属于任何档位）。
- 契约新增 `applications/od2_contracts/src/od2_contracts.c` 与 `CMakeLists.txt` 的 `SRCS`：实现 `od2_keyboard_stall_level_raw()` 与 `od2_keyboard_stall_level_from_raw()` 两个纯换算函数。按 `docs/CODING_STANDARD.md` 第 13.1 节“头文件不得放置函数实现”，未使用 `static inline` 写法。
- `applications/od2_keyboard/src/od2_keyboard.c`：`od2_keyboard_handle()` 新增 `OD2_CMD_KEYBOARD_STALL_LEVEL` 分支，校验 1..3 后查表并复用既有 `set_speed_loop_stall_current_raw` 驱动回调，打印 `Keyboard stall level applied` INFO 日志。
- `applications/od2_control/src/od2_control.c`：`dispatch_command()` 把新命令加入键盘命令组；`prv_state_change_mask()` 复用 `OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT`，不新增状态位。
- `applications/od2_control/src/od2_control_console.c`：`handle_keyboard_command()` 新增 `keyboard stall-level <1..3>`；`handle_status_command()` 的 `keyboard_protection` 行新增 `stall_level`；`keyboard` 命令帮助文本同步。
- `applications/od2_ble/src/od2_ble_protocol.c` 与 `protocol/desk_ble/desk_ble_legacy.h`：新增字段 `keyboard_speed_loop_stall_level`，状态上报并接受下发；同帧同时出现 raw 阈值时保留 raw 优先生效，避免旧上位机回写状态字段误改灵敏度。
- `applications/od2_serial_protocol/src/od2_serial_protocol.c`：新增命令 `0x12 KEYBOARD_STALL_LEVEL`（i32，1..3）；状态帧偏移 38 原保留字节改为上报档位 0..3，旧上位机忽略该字节即可。
- `main/od2_m0603_driver_adapter.c`：`prv_get_snapshot()` 用当前阈值反查填充 `speed_loop_stall_level`。
- 浏览器上位机 `index.html`：小桌板卡片新增“遇阻档位”下拉（一档最灵敏 / 二档默认 / 三档最钝），点击“设置”下发 `0x12`；遥测指标新增 `遇阻档位` 读数，`decodeState` 按 43 字节帧读取偏移 38，旧 39 字节帧按自定义档位显示。
- 协议文档 `docs/protocol/od2_binary_protocol_v2.zh.md`：偏移 38、命令总表、`0x12` 小节、上位机入口表、波形对应表与浏览器上位机说明同步补齐；`0x12` 小节移到 `0x11` 之后，保持命令编号顺序。
- 持久化：档位最终只写入既有 `speed_loop_stall_current_raw` 参数（NVS 参数表 v11 不做版本变更），断电后随参数表一起恢复。
- 阈值依据（`State/current.md` 2026-12-11 实机数据）：自由匀速 Iq ≈ -3300 raw、正常加速峰值 ≈ -5000~-5200、带载峰值 6434~6973、真实阻挡 -6199~-11684 raw。因此二档 6144 保持现网行为，一档 5120 最早触发，三档 6656 覆盖带载下沿。
- 未改变项：Iq 突变通道（仍与绝对阈值共用同一 raw 值）、速度伴随门槛 8 rpm / 5 rpm、确认样本数 3、位置无进展兜底 120/200/700 ms、外伸 230 mm 结构极限锁存语义全部保持原样。
- 资源：快照新增 1 个 `uint8_t speed_loop_stall_level` 字段。它排在 `uint16_t speed_loop_stall_current_raw` 之后、`uint32_t iq_current_sampled_ms` 之前，使 `od2_keyboard_snapshot_t` 因 4 字节对齐由 68 字节变为 72 字节，常驻 RAM +4 字节（本机 `offsetof`/`sizeof` 实测确认）。无新增任务、队列、动态分配，任务栈不变。
- 验证情况（2026-12-14 实机，COM5，ESP-IDF v6.0.3，`od2_new.bin` 0x9f360，APP 剩余 83%）：
  1. 编译通过，本次改动的 7 个 C 文件全部重编且无任何 `warning:`/`error:`。
  2. 烧录后启动日志 `Motor config ready: stall_raw=6144`，回零走 GPIO41 限位确认，`Current loop restored: elapsed_ms=77`。
  3. `keyboard stall-level 1/2/3` → 日志 `Keyboard stall level applied: level=N current_raw=5120/6144/6656`，且 `motorcfg show` 的 `speed_loop_stall_current_raw` 同步；`status` 的 `stall_current_raw` 与 `stall_level` 一致。
  4. 非法档位 0 与 4 被控制台拒绝（`range must be 1..3`），阈值不变。
  5. `keyboard stall-current 7000` → `stall_level=0`（自定义），验证反查语义正确。
  6. 持久化：设为一档后软复位，启动日志 `stall_raw=5120`，档位随 NVS 恢复。
  7. 串口二进制 `0x12`：1/2/3 档均回 `ACK cmd=0x12`，状态帧偏移 38 依次为 1/2/3、偏移 27 依次为 5120/6144/6656；非法 4 无 ACK 且阈值保持 3 档值。验证脚本首版 LEN 少算 CMD 字节导致 `ERROR code=3`，修正后通过。
  8. 正常运动无误停：`keyboard 150` 到位 149.057 mm，无任何堵转触发，切环 77 ms。
  9. 遇阻验证（固定挡块方案）：初始用手顶边缘时一档 95.387 mm、二档 96.131 mm，因施力不可重复而差异不显著；改用固定硬挡块后三次位置一致。
- 三档固定挡块实测（挡块约在托盘前方 60 mm 处、实际顶到约 84 mm）：

| 档位 | 阈值 raw | 触发位置 mm | 触发 Iq raw | 速度变化 rpm | 切环 ms |
| --- | --- | --- | --- | --- | --- |
| 一档 | 5120 | 85.183 | -8368 | 30.1→20.1（-10.0） | 109 |
| 二档 | 6144 | 84.668 | -9567 | 28.0→17.5（-10.5） | 109 |
| 三档 | 6656 | 84.212 | -8936 | 27.5→18.7（-8.8） | 98 |

- 实测结论：三档功能全部正确，档位与阈值映射、持久化、协议读写均验证通过。但**档位对触发位置的差异很小（约 1 mm，且不单调）**。直接原因（直接日志证据）：触发瞬间 Iq 已达 -8368～-9567 raw，远高于三档阈值，说明实际起决定作用的是“连续 3 样本 + 速度下降 ≥8 rpm”这道二次确认，而不是电流阈值本身；且挡块属于刚性硬阻挡，电流在同一采样窗口内就已远超所有档位阈值。
- 效果定位：档位在“软阻挡/慢速顶住”场景（电流缓慢爬升、最终停在档位阈值附近）才有区分度；刚性硬物阻挡时三档几乎等效。若需要刚性阻挡也明显提前，必须修改速度下降门槛或确认样本数（`od2_m0603_link.c` 的 `IQ_STALL_SPEED_DROP_RPM`/`IQ_STALL_CONFIRM_SAMPLES`），属另一笔独立改动。
- 实机验证后设备状态：已恢复默认二档（6144），托盘 0 mm 原点、`outer_limit=0`、`fault=0x00`、无故障锁存。
- 遗留验证项：BLE 字段 `keyboard_speed_loop_stall_level` 的读写未实测（本轮走串口控制台与二进制协议验证，二者与 BLE 共用同一命令入口和快照）；至少两个 30 s 资源统计周期未专门观察。

# 远程推送前同步规则（2026-12-14，已修改）

- 更新 `D:\Code\od2_ble\AGENTS.md` 和 `D:\Code\novos-adapter-desk-c\AGENTS.md`：推送远程前必须先拉取目标远程基线并完成合并或变基，确认无冲突后再推送；冲突语义不明确时必须向用户澄清。
- 本次 `od2_ble` MR 流程同步执行该规则，将 `origin/main` 新增的压力膜 50 mm 阈值修改合入清配对功能提交，并保留双方 `State/current.md` 记录。
- 验证情况：冲突记录已合并，静态检查和冲突标记检查通过；本次未编译、烧录或运行设备。

# 压力膜小桌板伸出阈值调整为 50 mm（2026-12-14，已实机验证通过）

- 需求：双轴保护（桌面下降且小桌板伸出）的伸出判定阈值由 1 mm 调整为 50 mm，并要求用可集中调整的常量控制。
- 实现：`applications/od2_pressure_guard/src/od2_pressure_guard.c` 参数枚举新增 `PRESSURE_FILM_TRAY_EXTENDED_MM = 50`（中文注释说明单位与语义），删除原 `static const float s_tray_extended_mm = 1.0F`；`od2_pressure_guard_tick()` 的 `extended` 判定改为 `position_mm > (float)PRESSURE_FILM_TRAY_EXTENDED_MM`，仍为“大于”语义。`s_tray_still_mm` 保留不变。
- 行为变化：小桌板位置 ≤ 50 mm 时，桌面下降途中施加压力只会急停小桌板并进入 `stopping_tray`；必须超过 50 mm 才会判定双轴并下发 `0x68` 原生回退。
- 文档：`docs/压力膜/防撞逻辑说明.md` 参数表新增“小桌板伸出阈值 50 mm”，触发条件更新为 `> 50 mm` 并注明枚举常量名。
- 验证情况：编译通过（`od2_new.bin` 0x9f110，APP 剩余 83%）并烧录至 COM5。托盘 59 mm（> 50）时桌面下降途中施压，日志为 `Pressure protection triggered mask=2 stop_both=1` → `takeover stop_desk=0 retract_desk=1` → `Desk obstacle retract command accepted` → `retract finished height=836`，双轴回退路径正常；阈值改动本身未引入编译告警或资源变化。
- 遗留事项：托盘 ≤ 50 mm 的单托盘保护分支由用户确认已实测通过；如需再次调整阈值，只改 `PRESSURE_FILM_TRAY_EXTENDED_MM` 一处。

# BLE 清配对改为发送队列排空后断线（2026-12-14，已修改待实机验证）

- 需求：删除配对事件不再等待 adapter 应用层 ACK；有连接时发送一次 `BLE_UNPAIR_REQUEST`，确认协议栈已无待发送数据后主动断线并清理本地记录；无连接时直接清理本地记录并视为成功。
- `applications/od2_ble/src/od2_ble_protocol.c`：`WAITING_ACK` 改为 `DRAINING`；删除 Response ACK 匹配处理。清配对期间通过 `send_message_control()` 阻止周期状态、控制回执和其他通知继续入队，仅放行本轮解绑通知。`tick_unpair()` 每 20 ms 检查发送队列，成功清空后进入 `CLEARING`。
- `applications/od2_ble/src/od2_ble.c`：新增 `od2_ble_unpair_tx_idle()`，在 Host 锁内检查 NimBLE 的 `bhc_outstanding_pkts`、`bhc_tx_q`、`att_tx_q`、`client_att_busy` 和 `BLE_HS_CONN_F_TX_FRAG`；新增 `od2_ble_unpair_tx_drained()` 连接排空与断线阶段。无连接本地删除逻辑保留。
- `applications/od2_ble/CMakeLists.txt`：增加当前 ESP-IDF 6.0.1 NimBLE Host 私有头文件路径，用于读取协议栈发送状态。
- 异常处理：解绑通知发送失败或 2 s 内发送队列仍未排空时，取消本轮清配对、恢复广播并保留本地配对记录；排空后断线，断线回调完成再删除本地密钥并显示 `bLE`。
- 资源影响：复用现有 Host 事件、协议任务和 `clear_computer_bonds()`，未新增任务、队列、缓冲区或动态分配；增加少量静态状态字段。
- 验证情况：尚未编译、烧录或实机运行；需验证正常连接的发送队列排空、断线、本地删除和 `bLE`，以及无连接、MTU 未就绪、发送失败和排空超时场景。
- 静态检查：`git diff --check` 无空白错误，仅有仓库既有的 CRLF 转换提示；修改后的 C 代码无超过 120 列的行，旧 ACK 阶段和 ACK 接口引用已清零，NimBLE 私有队列字段与当前 IDF 6.0.1 头文件一致。
- 遗留风险：发送队列检查依赖 ESP-IDF v6.0.1 NimBLE 私有连接结构，升级 IDF 时必须重新验证；无 ACK 模式无法确认 adapter 是否实际完成电脑系统侧解绑。

# 压力膜双轴保护改用原生遇阻回退（2026-12-14，已实机验证通过）

- 需求：压力膜触发双轴保护时，不再“先急停再抬升 80 mm”，改用升降控制盒原生 `0x68` 遇阻回退指令。
- `applications/od2_pressure_guard/include/od2_pressure_guard.h`：`od2_pressure_guard_action_t` 移除 `raise_valid`/`raise_target_mm`，新增 `retract_desk`（请求下发原生回退）。
- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：阶段 `stopping_both` + `raising` 合并为 `retracting`；`prv_start_transaction()` 双轴场景置 `retract_desk` 且不再 `stop_desk`；新增 `prv_handle_retracting()`（回退生效判定 + 300 ms 桌高稳定确认，2.5 s 观察窗口、6 s 总时限，异常进入 `failed`）；移除 `last_emit_ms`/`raise_target_mm`/80 mm/200 ms 续发/5 s 超时等回升参数，新增 `retract_start_mm`、`retract_start_valid`、`desk_still_since_ms`、`desk_still_height_mm`、`desk_still_valid`；停止命令取消分支同时覆盖回退阶段。
- `applications/od2_control/src/od2_control.c`：`apply_pressure_action()` 改为在 `retract_desk` 时下发 `OD2_CMD_DESK_OBSTACLE_RETRACT`；`takeover_by_pressure_protection()` 在 `stop_desk || retract_desk` 时结束桌面操作记录，日志增加 `retract_desk` 字段。
- 不变项：压力膜采样、空载基准、触发条件（桌面下降且托盘伸出 > 1 mm）、小桌板单独保护流程、失败态恢复与命令屏蔽语义均保持原样。
- 资源：删除回升目标与续发定时字段，新增 4 个回退判定字段，常驻 RAM 基本持平；无新增任务、队列或动态分配。
- 实机验证（COM5，ESP-IDF v6.0.3，`od2_new.bin` 0x9f100）：按下压力膜后日志依次为 `Pressure protection triggered mask=2 stop_both=1` → `takeover stop_desk=0 retract_desk=1` → `Desk obstacle retract command accepted` → `Pressure protection retract finished height=761`，桌面由 819 mm 反向回退，未出现急停后 80 mm 抬升；第二次触发（mask=1，下降途中）同样以回退结束。
- 验证后设备已恢复：桌面 734 mm、托盘原点 0 mm、`err=0x00`、无故障锁存。
- 遗留事项：回退生效判定依赖控制器回退后的桌高反馈，若控制器回退幅度小于 1 mm 会走 2.5 s 观察窗口；停止命令可取消回退并补发急停；本次未新增 BLE/二进制协议的触发入口。

# JCB35N 遇阻回退指令接入（2026-12-14，已实机验证通过）

- 协议依据：`docs/升降控制盒/清闲定制协议-V1.0.pdf` 第 3～4 页，功能码 `0x68` 执行遇阻回退；命令帧 `F1 F1 68 00 68 7E`（长度 0，无参数），响应帧 `F2 F2 68 00 68 7E`；仅在立柱运行过程中生效（慢停止阶段除外）。
- 协议层：`protocol/jcb35n_protocol/include/jcb35n_proto.h` 新增 `JCB35N_PROTO_CMD_OBSTACLE_RETRACT`；`src/jcb35n_proto_frm.c` 新增 `JCB35N_PROTO_FUNCTION_OBSTACLE_RETRACT (0x68)` 并在 `cmd_function()` 中映射，复用既有 0 载荷帧构造；响应解析既有逻辑已兼容 0x68 帧，无需改动。
- 驱动层：`drivers/od2_jcb35n/include/drv_jcb35n_desk.h` 与 `drv_jcb35n_cmd.c` 新增 `drv_jcb35n_desk_obstacle_retract(void)`，调用 `send_cmd(..., 0U)` 发送单帧。
- 应用契约与路由：`applications/od2_contracts/include/od2_contracts.h` 在 `OD2_CMD_DESK_RUN_SPEED` 后新增 `OD2_CMD_DESK_OBSTACLE_RETRACT`；`applications/od2_control/src/od2_control.c` 的 `is_desk_command()` 上界同步改为 `OD2_CMD_DESK_OBSTACLE_RETRACT`（实机验证时发现原上界 `OD2_CMD_DESK_RUN_SPEED` 拦截了新命令）。
- 桌面服务：`applications/od2_desk_service/src/od2_desk_service.c` 的 `od2_desk_service_handle()` 受理该命令后退出 `DESK_APP_MANUAL_UP/DOWN` 手动续发状态，清除 `moving`/`moving_down` 并开启停止后快速反馈窗口，避免 200 ms 方向续发打断控制器自动回退；新增日志 `Desk obstacle retract command accepted`。
- 调试入口：`applications/od2_control/src/od2_control_console.c` 的 `handle_desk_command()` 新增 `desk retreat` 子命令，帮助文本同步更新。
- 资源：无新增任务、队列、缓冲区或动态分配，常驻 RAM 增量为 0，任务栈不变；实测 `heap=8551739 min_heap=8519616`，控制台栈余量 `2124 B`。
- 验证情况：已由助手在 COM5 执行 `idf.py build flash`（ESP-IDF v6.0.3，`od2_new.bin` 0x9f1d0）并通过 pyserial 验证：
  - 静止发送 `desk retreat`：返回 accepted，日志打印 `Desk obstacle retract command accepted`，无拒绝告警。
  - 735 mm → 800 mm 上升途中（约 650 ms）发送 `desk retreat`：控制器执行反向回退，高度回落至 681 mm，证明运行中触发和退出续发逻辑有效。
  - 测试结束后已恢复桌面至 735 mm，`err=0x00`，全部组件 `ready=0x05ff`。
- 遗留事项：手动升/降（BLE 或手控器持续按住）期间的遇阻回退与控制器慢停止阶段的边界行为可后续按需复测；BLE JSON 与 USB 二进制协议命令字本次未开放，后续如需外部触发再单独扩展。

# 三数码管桌面故障码短提示移植（2026-12-14，已合并 main 待用户编译验证）

- 来源：`stash@{2}`（`WIP: 三数码管桌面故障码短提示`）全部改动 + `stash@{0}` 中 `od2_contracts.h` 的桌面部分（错误码枚举与 `error_sampled_ms`）；只读取 stash 内容后手工落盘，未执行 `git stash apply`，未删除任何 stash。
- 契约 `od2_contracts.h`：新增 `od2_desk_error_code_t`（E01～E13、两个 H01、LOC，数值与 JCB35N 错误码表一致）和 `od2_desk_snapshot_t.error_sampled_ms`（最近一次错误帧时刻）；stash@{0} 中防撞/D2 相关的键盘扩展字段本次未移植，等防撞（stash@{4}）移植时再取。
- 桌面服务 `consume_feedback()`：`error_valid` 语义从"收到过错误帧即置位"改为"当前存在非零故障"；清错帧（错误码 0）刷新时刻、清除标记并让 `DESK_APP_FAULT` 退出到 `DESK_APP_IDLE`；故障出现与清除各打印一次日志。当前分支压力膜新增的 `moving_down` 清理保留在故障分支内。
- 手控器 `od2_hand_controller.c`：新增 `format_desk_fault()`（E01～E13/H01/LOC/Err 字形）与 `HAND_DESK_FAULT_DISPLAY_MS`（2 秒）短提示，同一故障码只打印一次显示日志，故障清除后复位去重；start/stop 均复位 `s_last_fault_display_code`。
- 合并 `origin/main`（童锁 `LOC` 提示）：`od2_hand_controller.c`、`README.md`、`State/current.md` 冲突已解决，两侧常量、辅助函数和 start/stop 复位全部保留；显示优先级链为 `bLE` 闪烁、童锁 `LOC` 提示、`RST`、桌面故障短提示、档位保存闪烁、随动状态、桌高。童锁 `LOC` 是本地手控器提示，桌面故障 `LOC` 是控制器上报的按键锁定故障（0x10），二者互不改状态。
- 影响范围：BLE `desk_error`/`desk_error_code`、串口状态帧 `error_valid` 位（`od2_serial_protocol.c` 仅用 `error_valid`）、控制层与压力膜防撞的故障判断（均为 `error_valid && error_code != 0`）在清错后归零，属修复语义（原实现清错后位仍置位），无破坏。
- RAM：桌面快照 +4 字节（`error_sampled_ms`），手控器 +1 字节静态变量（另含 main 童锁提示约 8 B）；无任务、队列、栈或动态内存变化。
- 验证情况：未编译、未烧录、未运行（按项目规则由用户执行）。建议 `idf.py build` 通过后烧录，制造桌面故障（如断开 AB 控制器通讯线触发 E13）观察数码管。
- 待验证：各故障码字形（E01～E13/H01/LOC/Err）、2 秒后回桌高、控制器持续上报错误帧时按查询周期重复提示、清错帧立即回桌高且 BLE/串口故障位归零、小桌板电机故障不改变面板显示、童锁 `LOC` 与故障短提示叠加时童锁优先且互不锁存、至少两个 DEBUG 资源统计周期。

# 数码管童锁 LOC 提示显示（2026-12-14，已修改待用户编译验证）

- 分支 `child-lock-display`。需求：上锁成功显示 `LOC` 2 秒后回落桌高；锁定期间任意按键触发同样显示 `LOC` 2 秒后回落；解锁不显示提示。显示字符由最初的 `LCK` 改为用户确认的 `LOC`，`L/O/C` 段码驱动层均已支持，`drivers/od2_gn1650` 无改动。
- 实现位置均在 `applications/od2_hand_controller/src/od2_hand_controller.c`：新增常量 `HAND_CHILD_LOCK_DISPLAY_MS=2000` 和静态量 `s_child_lock_display_active/s_child_lock_display_until_ms`；新增 `begin_child_lock_display()` 启动 2 秒窗口；`toggle_child_lock()` 增加 `now_ms` 入参，仅上锁分支调用窗口启动；`handle_press()` 在童锁拦截分支触发窗口（仅 `s_child_locked` 为真，纯释放门控不触发）；`update_display()` 在 `bLE` 闪烁之后、`RST` 之前独占显示 `LOC`，到期回落下层显示；start/stop 复位窗口状态。
- 行为细节：锁定期间重复按键刷新 2 秒窗口（从最后一次按键起算）；窗口到期时若 RST 模式仍活跃则回落 RST（RST 是持续模式显示）；`bLE` 清配对闪烁优先级仍高于 `LOC`。合并故障码短提示后显示优先级链更新为 `bLE`、童锁 `LOC`、`RST`、桌面故障短提示、档位保存闪烁、随动状态、桌高。
- 文档：`applications/od2_hand_controller/README.md` 童锁段落与显示优先级描述已同步；`docs/OD2新板功能实现总结.md` 第 95 行为按键组合硬件确认的遗留描述，与本功能无冲突未改动。
- 资源：新增 2 个静态变量约 8 B，无新增任务、队列、缓冲或动态分配，任务栈不变。
- 验证情况：未编译、未烧录、未实机验证（按项目规则由用户执行）。
- 待验证：`idf.py build flash monitor` 后确认 ①长按升+降 3 秒上锁显示 `LOC` 2 秒回桌高 ②锁定状态分别按升/降/档位/随动键均显示 `LOC` 2 秒回桌高 ③长按升+降解锁直接回桌高无 `LOC` ④日志出现 `Child lock display started/finished`。

# 压力膜分支合并 main 的接口适配与编译修复（2026-12-11，已构建通过待实机验证）

- 合并 `origin/main` 到 `feat/pressure-film`，解决 `README.md`、`State/current.md`、`State/pitfalls.md`、`od2_control.c`、`od2_desk_service.c` 共 5 个文件的冲突，两侧状态记录全部保留。
- 语义适配：压力膜接管改用 main 的 `cancel_follow_cycle()`、单参数 `set_follow_flags(false)` 和 `prv_service_follow_outcome()`；删除已移除的 `s_start_guard_until_ms`、`s_last_dispatch_deferred`、待执行桌面命令队列和旧随动终态接口引用。
- 调度适配：随动采用 main 的 `od2_follow_service_schedule_mode()` 调度，仅在 `service_follow` 条件中加入 `!pressure_active`；`tick_gear()` 在保护期间暂停，保护结束后恢复。
- 编译修复：`od2_pressure_guard.c` 删除对已从契约中删除的 `OD2_CMD_LIFT_COORDINATION_SET` 的两处引用，只保留 `OD2_CMD_FOLLOW_SET`。
- 验证情况：`idf.py build` 通过，`od2_new.bin` 大小 `0x9ef10`，APP 分区剩余 83%；未烧录、未实机验证。
- 待验证：压力膜触发急停与桌面 +80 mm 回升、保护期间运动命令回执 `OD2_ERROR_PRESSURE_PROTECTION`、保护期间随动暂停与恢复、失败态自动恢复与停止命令解除。
- 遗留：GPIO16 固定用于压力膜 A 路；M0603 电流已改为串口反馈解析（Iq 与母线电流），低电流堵转自动解除逻辑恢复，`AGENTS.md` 已同步修订（2026-12-17 更新）。

# D2 串口二进制调试协议与波形上位机移植（2026-12-11，已修改待用户编译验证）

- 来源：`stash@{3}`（`WIP: D2 串口二进制调试协议与波形上位机`）。只读取 stash 内容后重新落盘，未执行 `git stash apply`，未删除任何 stash。
- 移植范围：新增 `applications/od2_serial_protocol`（`CMakeLists.txt`、`README.md`、`include/od2_serial_protocol.h`、`src/od2_serial_protocol.c`）；`od2_console` 增加原始字节钩子和内置 `proto on|off` 命令；`main/CMakeLists.txt` 增加组件依赖；`main/app_main.c` 在 `od2_console_start()` 前注册协议；`applications/README.md` 增加组件说明；仓库根目录新增 `index.html` 波形上位机，协议说明存放到 `docs/protocol/od2_binary_protocol_v2.zh.md`。
- 与 stash 原实现的差异：当前分支 `od2_keyboard_snapshot_t` 没有 `position_um`/`target_um`/`speed_raw`/`iq_delta_raw`/`collision_delta_raw`/`temperature_c`/`motor_enabled`。协议侧改用 `position_mm`、`target_mm` 换算微米，`velocity_rpm` 换算 0.1 rpm；当时偏移 25、31、39 和 `kb_flags` bit8 固定输出 0（2026-12-17 更新：偏移 25 已复用为母线电流原始值 `kb_bus_raw`，偏移 31、39 和 `kb_flags` bit8 仍固定输出 0）；命令 `0x11` 回 `ERROR` 码 `1`。线格式保持 43 字节 payload / 49 字节帧不变，上位机和文档结构不变。
- 明确未移植：stash 中 `app_main.c` 顺带删除 `platform.tray_adc` 判断的改动属于电机/托盘侧，本次不改电机、驱动、键盘和契约代码。
- 资源：协议任务使用 4096 B 静态栈、优先级 3，仅在 `proto on` 后创建；默认关闭，启动阶段只注册一个回调，不创建任务、不占队列。
- 验证情况：未编译、未烧录、未运行（按项目规则由用户执行）。建议 `idf.py build`，烧录后执行 `help` 确认 `proto` 命令存在，再执行 `proto on` 检查 50 Hz 状态帧与 `proto off` 停止；`0x0E` 回一帧状态并 ACK，`0x11` 回 `ERROR(UNSUPPORTED)`。
- 遗留（2026-12-17 更新）：偏移 25 已复用为母线电流原始值 `kb_bus_raw`；合入防撞改动后需恢复偏移 31、39 和 `0x11` 的真实取值，Iq 增量需另选字段；上位机对偏移 31/39 显示为恒 0 属预期。

# 外伸遇阻绝对电流 + 突变判定与电流环助力（2026-12-11，已修改待用户验证）

- 用户确认：本次“遇阻”指外伸方向撞障碍；“电流环阻力”为口误，实际要求停车后切回电流环助力。外伸堵转仍按 230 mm 结构极限锁存并上报 `OUTER_STALL`。
- 实机日志 `od2_phase2.log` 的直接证据：外伸 200 mm 时用手挡住，正常匀速 Iq 约 -3300 raw（0.4 A）；13.06 s 起 Iq 开始爬升，13.19 s 越过 6144，13.98 s 编码器单帧跳变约 4.2 mm 并发生滑齿。纯突变判据的最大窗口差值只有约 2500 raw，因此没有触发；停车实际由位置跳变后的 `restart_homing_after_feedback_error()` 触发，随后回零无进展而失能。
- 按用户确认的方案 A 改为双判据：`detect_iq_absolute_stall()` 在连续 3 个新鲜 Iq 样本（约 60 ms）绝对幅值达到 `speed_loop_stall_current_raw`，且同一窗口内速度下降至少 8 rpm 或已低于 5 rpm 时确认；负载变大但仍在加速或匀速时保留窗口继续观察，不停车。接近目标 20 mm（或随动减速窗口）内速度按定位曲线正常下降，该区间不做绝对电流判停。`detect_iq_jump()` 保留为硬撞击快速通道；两者共用 `iq_stall_sample_ready()` 门禁。`update_outward_stall(now_ms, iq_stall_detected)` 和 `update_generic_speed_loop_stall(iq_stall_detected)` 任一确认后立即停车并切回电流环，模式确认后由手推助力接管；电机 0x08 故障路径保留 150 ms、0.5 mm 位置稳定确认。
- 位置无进展看门狗 `update_speed_loop_progress_stall()` 继续兜底；接近目标 20 mm 或随动减速窗口内确认窗口放宽到 700 ms，避免正常低速到位被误判为无进展；回零阶段仍只用原始编码器推进判断，不参与 Iq 判定。
- 阈值继续使用可远程修改的 `speed_loop_stall_current_raw`：默认 6144 raw（约 0.75 A），BLE 字段与 `keyboard stall-current <raw>` 可直接调整；参数表 v11 迁移规则保持。按本次数据，6144 会在滑齿前约 0.7 s 停车。
- 主要位置：link 的 `reset_iq_stall_tracking`、`reset_iq_jump_tracking`、`reset_iq_absolute_tracking`、`iq_stall_sample_ready`、`detect_iq_jump`、`detect_iq_absolute_stall`、`update_outward_stall`、`update_generic_speed_loop_stall`、`link_task` 及目标/回零/停车入口；config 的版本、默认值和迁移；driver 启动日志。
- 常驻内存：绝对电流判定新增 1 个计数和 1 个序号（约 5 B），突变窗口维持 3 个 int16 和 3 个计数/序号；无新任务、队列或动态分配，任务栈不变。
- 方案 A 已实机验证通过（`od2_phase3.log`）：外伸途中 14.468 s 打印 `Iq absolute stall detected: iq_raw=-6633 threshold_raw=6144 position_mm=78.677 velocity_rpm=-35.1`，随即停车并切环，14.593 s `Current loop restored: elapsed_ms=114`；全程没有位置跳变、没有回零、`fault=0x00`、`fault_latched=0`。外伸堵转仍按既有语义上报 `outer_limit=1` 并把位置覆盖为 230 mm，需要收回或 HOME 清除。
- 电流环助力已实机验证（`od2_assist.log`）：外推得到负向助力、内推得到正向助力，幅值按 200 raw/20 ms 缓升到 1500 raw，停止后回 0。
- 与上一轮滑齿对比：上一轮在 Iq≈-18049、位置跳变 4.2 mm 后才由编码器路径停车并回零；方案 A 在 Iq≈-6633（≈0.81 A）即停车，提前约 0.7 s。
- 多轮复测发现并修正内收误触发：外伸停车后 `keyboard 20` 已受理（`target=20.0mm`），但内收加速电流约 6816 raw 超过 6144，被通用绝对判据再次停车，托盘停在 72.4 mm。现绝对电流判据只在外伸方向累计，内收方向仅保留突变快速通道和位置无进展兜底，避免内收加速误停车。
- 多轮汇总（`od2_multi.log`、`od2_clean3.log`、`od2_clean3b.log`、`od2_notouch*.log`、`od2_more3.log`、`od2_more4.log`、`od2_final1.log`、`od2_more5.log`、`od2_more6.log`、`od2_loadtest6.log`）：外伸阻挡共 31 次，触发位置 6.6～177.4 mm，Iq -6199～-11684 raw（0.76～1.43 A），电流环恢复 97～119 ms；正常轮次每次退回 20 mm（20.80～21.30 mm），无位置跳变、无滑齿、无自动回零。
- 无阻挡短程验证（`od2_more5.log` 第 1 轮）：目标 50 mm 正常到位 49.046 mm，峰值 Iq 5078 raw（0.62 A），电流环恢复 80 ms，退回 20.90 mm，全程无任何堵转触发。结合各轮自由段（匀速约 3000～3400 raw、加速峰值约 5000～5200 raw）可确认判据不会在自由运动中误停车。
- 负载误停修复验证（`od2_loadtest2~5.log`）：2 rpm 速度门槛下负载轮仍会停；改为 8 rpm，并把目标前 20 mm 的推进确认窗口放宽到 700 ms 后，`od2_loadtest4/5.log` 共 6 次带载外伸全部正常到位约 199.0 mm（峰值 Iq 6434～6973），无任何误停，退回 20 mm（20.90～21.00 mm）和回零正常。
- 8 rpm 版本阻挡复测（`od2_loadtest6.log`）：第 1 轮未挡住，正常到位 199.01 mm、峰值 Iq 7226、无误停；第 2 轮 109.4 mm 阻挡，Iq -11684、速度 31.4→22.1 rpm（下降 9.3 rpm）、电流环 117 ms；第 3 轮 177.4 mm 阻挡，Iq -9152、速度 34.9→24.7 rpm（下降 10.2 rpm）、电流环 105 ms；第 4 轮标称“只加负载”但在 147.8 mm、Iq -9357、速度下降 8.1 rpm 时触发停车。第 4 轮是负载还是阻挡尚未确认：若为真实阻挡则 8 rpm 版本阻挡验证通过；若为纯负载则门槛仍需继续提高或增加持续时间确认。
- 未闭环项：由于前方长期有人/物体，尚未取得 200 mm 全程无阻挡数据；此前多次“无接触”测试都在 73～155 mm 处出现同样的电流爬升和减速后停车。已有 50 mm 短程完全自由运动（峰值 5078 raw、无触发）和各轮自由段数据，可支撑“自由运动不误触发”的结论；若后续需要 200 mm 全程数据，应确保测试时前方完全清空。
- 待用户验证：正常加速和换向不误触发（本次匀速 Iq 约 3300 raw，距 6144 有约 2.8 A 等价裕量）；位置无进展兜底；至少两个 DEBUG 资源统计周期。若现场需要调整阈值，可直接用 `keyboard stall-current <raw>` 远程修改。

# MTU 缓存失步导致 SW5 清配对取消（2026-12-11，已修改待验证）

- 实机 SaveWindows2026_12_11_17-49-03.TXT 显示安全握手成功，但固件连续输出 `BLE MTU exchange requested status=2 mtu=23`，全程没有 `BLE MTU updated`；与此同时 adapter 已连接并报告 MTU=512。
- 三次 SW5 长按均进入 `BLE unpair request queued phase=1`，随后在约 20 ms 内输出 `BLE MTU cannot carry fragment mtu=23` 和 `BLE unpair cancelled`。adapter 没有收到 `BLE_UNPAIR_REQUEST`，两端配对均未删除。
- 根因是固件只用 GAP MTU 事件更新 `s_mtu`；事件缺失时缓存一直为 23。NimBLE 的 `ble_att_mtu()` 保存了连接实际 MTU，但原代码没有读取。清配对又直接在 MTU 23 时分片并发送，失败后按普通发送失败取消。
- 修复为在 GATT 写入、订阅、通知和协议查询前从 NimBLE 连接同步实际 MTU。`BLE_HS_EALREADY` 只表示 MTU 请求已发送，不再安排无意义的 500 ms 重试。
- `tick_unpair()` 在 MTU 未达到 160 时保留本轮状态并等待，不再生成请求号或立即取消。达到阈值后仍只发送一次 `BLE_UNPAIR_REQUEST`，等待相同 request_id 的成功 ACK；ACK 后断线删本机密钥，成功后才闪烁。
- 清配对准备、READY 和 WAITING_ACK 分开推进，避免通用维护定时覆盖 ACK 的 2 s 截止时间。清配对期间主动断线不会提前恢复广播；ACK 前连接丢失会取消本轮并恢复广播。
- 增加 INFO 日志 `BLE MTU synchronized`、`BLE MTU exchange requested/result`、`BLE unpair deferred for MTU` 和 `BLE unpair waiting adapter ack`，便于下次实机确认。
- 本次只修改 `od2_ble.c`、`od2_ble_protocol.c`、`od2_ble_internal.h` 和 BLE README；未编译、烧录或运行设备。
# SW5 长按清除两端蓝牙配对（2026-12-11，MTU 时序修复已构建待实机验证）

- SW5 短按在松手时执行原随动预览/切换；单独长按 2000 ms 同时清理直连配对和 Mesh 入网信息，组合键和童锁屏蔽。两项清理都确认完成后才开始 `bLE` 200 ms 亮灭三次。
- 实机日志证明安全握手成功，但 MTU 在安全流程尚未结束时被并发请求，连续返回 `BLE_HS_EALREADY`，连接最终停在 23。现在连接阶段只启动安全流程；`ENC_CHANGE` 成功后才请求 MTU。`EALREADY` 不触发重试，交换失败只记录结果，交回订阅或后续维护路径重新尝试。
- MTU 重试增加截止时间和布尔全局约 8 B，复用协议循环与现有 NPL 维护事件，不新增任务、队列、动态内存或协议缓冲，任务栈不变。2026-12-11 编译失败的原因是交换回调残留调用未定义的 `prv_schedule_mtu_retry()`；已按方案 B 删除该调用并补英文日志，未恢复自动重试。
- `tick_unpair` 单次发送带唯一 `event_request_id` 的 `BLE_UNPAIR_REQUEST`，2 s 内只接受相同请求号的成功 Response ACK。协议任务按 1 s 节流向 Host 投递维护事件；发送失败或 ACK 超时由 Host 恢复广播，不删除固件或电脑配对，也不闪烁。维护期仅放行 WAITING_ACK 入站帧。
- ACK 匹配表示 adapter 已接管请求，固件才进入 CLEARING；Host 断线回调立即调度删除。`clear_computer_bonds` 成功清除电脑安全记录、订阅和地址缓存后恢复广播并置成功显示提示，失败每秒重试。
- adapter 通知回调只登记设备键、请求号和待 ACK；管理线程用不占普通 pending 的 reply 接口先发 Response ACK，成功后取消回连并执行 Windows `UnpairAsync()` 或 macOS 断开。ACK 失败只断链并丢弃待办；平台失败保留 acknowledged 状态，只重试系统解绑。
- 新增固件状态约 48 B，adapter 每设备新增约 72 B、32 槽合计约 2.3 KiB；无新增任务、队列或协议缓冲，任务栈不变。
- 验证：adapter `ble-session-test` 通过，确认单次通知、原请求号、1 次 ACK 和断线后拒绝迟到事件；adapter 主目标因旧运行实例占用 exe 未完成链接。固件 `ninja -C build` 增量构建成功，生成 `od2_new.elf`、`od2_new.bin` 和 `factory.bin`；APP 分区剩余 84%。未烧录或实机操作。MTU 修复后需确认安全握手完成 → MTU 交换 → `BLE MTU updated mtu>=160`，再验证 SW5 通知、ACK 和两端密钥删除。
- 待验证：错误/重复/超时 ACK、删除失败不闪烁、删除成功后闪烁、Windows 系统删除与持久回连撤销、macOS 自动回连撤销；实机观察至少两个 30 s 资源周期。

# 随动参数收敛与 TOF 取数加速（2026-12-11，已修改待用户验证）

- 日志 SaveWindows2026_12_11_14-56-36.TXT 的直接证据：最后一次正常随动从停车到完成 301 ms，其中电流环恢复约 100 ms；一轮内目标方向变化 16 次，14 次停车重新启动平均约 300 ms；TOF 更新中位 54 ms、P90 213 ms、最大 1.22 s，存在明显取数等待与短时断流。
- 参数调整为：安全距离进入容差 ±2 mm；普通反向需要两个独立新 TOF 帧越过 2 mm，帧序号由 TOF 服务维护；too_close 仍立即后退。停车确认与驱动 settle 均为 50 ms，电流环恢复上限 300 ms，目标刷新 40 ms，最后减速窗口 40 mm。
- TOF 芯片继续采用 100 Hz 测量配置；服务轮询由 50 ms 调整为 20 ms，只缩短已生成帧的取数等待。快照增加新帧累计序号，同一帧被重复读取时序号不变，避免把轮询次数误当作独立 TOF 样本。
- 随动样本最大年龄由 1000 ms 收紧到 200 ms，旧距离不再进入运动决策；三帧中值仍保留，避免改成单帧后目标更跳。
- 修改范围：follow 服务的参数、反向两帧确认和样本序号；TOF 服务的轮询与快照序号；contracts 的 TOF 槽位字段；随动/TOF README 和状态记录。无任务、队列或动态内存变更；TOF 槽位每槽增加 4 B，静态快照 3 槽增加 12 B，随动反向确认增加 8 B。
- 静态检查已执行：`git diff --check`、编码/行尾/Tab、括号和接口引用扫描通过。没有编译、烧录、串口监视或运行设备；需用同一场景对比停车次数、目标方向变化、P90 更新间隔和完成耗时。

# GPIO41 上电确认与回零失败恢复（2026-12-11，已修改待用户验证）

- 用户最新确认：上电时 GPIO41 已触发时不需要向外释放，直接进入限位停稳确认并建立原点。上电预释放阶段、相关调用和实现均已删除。
- 上电回零仍必须由真实、50 ms 去抖后持续保持触发的 GPIO41 确认原点；GPIO41 未触发时，电机进入速度环向内寻找限位。
- 回零超时，或堵转后仍未触限，属于回零失败。失败后只发送 `A0/09` 失能，不切电流环、不提供助力；未收到真实模式回帧确认失能时每 100 ms 重发。
- 失败态禁止使能、非零控制、HOME、位置、清故障和编码器异常后自动回零，避免绕过失能等待；应用不再自行清故障或重发 HOME。
- 失败态持续采样 GPIO41。只有已观察到释放、之后稳定触发、ID 仍有效、无硬件故障且失能回帧已确认，才进入恢复。
- 恢复复用本次上电已有 UART/GPIO 和 ID，重新执行 `A0/08`、16 项参数同步、`A0/01` 模式和反馈确认。每 100 ms 发零电流，累计 5 个不同真实回帧时刻的零速样本，再建立原点并开放双向助力。
- 恢复期间限位释放、模式/参数失败、硬件故障或超时均重新失能，等待下一次稳定触限。
- 普通 0 mm 内收仍作为可中断位置目标，保留已确认原点；STOP 或新目标可接管。仅 `seek_retract_limit=true` 的手动零目标、上电回零和失败恢复必须真实触限；随动 TOF 后退到 0 mm 使用普通 ±1 mm 完成语义。随动算法未修改。
- 普通零目标的限位确认状态在接管和取消时同步清理，避免 `position_retract` 残留导致后续目标误入回零流程。
- 主要位置：motor 的 `prv_limit_confirmed`、`prv_disable_homing_motor`、`fail_homing`、`confirm_origin`、`prv_process_failed_homing`、`prv_process_homing_recovery`、`process_homing`、`desired_speed`、`target_within_tolerance`、stop/clear-fault/stall 入口；link 的 `speed_loop_motion_expected`、`update_speed_loop_progress_stall`；keyboard 快照恢复门禁；control 的 `keyboard_reached_target`。
- 常驻状态变化：`motor_comm_t` 增加 4 B，`motor_homing_t` 增加 8 B；同时删除 `motor_assist_t` 中不再使用的限位释放布尔、时间戳和电流/样本字段，字段尺寸合计约 24 B。`motor_state_t` 的最终净变化需按链接后的目标类型对齐确认，不再沿用旧结构的固定基准值。应用另删除一个 `uint32_t` 时间戳。无新增任务、队列、缓冲区或动态分配，任务栈大小未改。
- 静态检查：新增代码无 Tab、120 列检查通过；活动代码括号及预处理分支配对通过；工作区 `git diff --check` 仅报告既有 CRLF 转换警告。未调用编译器、烧录器或设备运行。
- 待用户构建并实机验证：冷启动 GPIO41 已触发直接确认、冷启动未触发向内寻位、超时/堵转后只失能、手动触限恢复、恢复中再次释放、清故障门禁、普通 0 mm 中断和双向助力；DEBUG 日志至少观察两个资源统计周期。

# 随动服务补全 esp_timer 组件依赖（2026-12-11，已修改待用户验证）

- 编译日志直接显示 `od2_follow_service.c` 无法找到 `esp_timer.h`，编译命令生成的 include 路径中没有 ESP-IDF `esp_timer` 组件目录。
- `od2_follow_service` 在 `fail_cycle()` 中调用 `esp_timer_get_time()`，源文件同时包含 `esp_timer.h`，但组件注册未声明 `esp_timer` 依赖。
- 在 `applications/od2_follow_service/CMakeLists.txt` 的 `REQUIRES` 中补入 `esp_timer`，由 ESP-IDF 自动生成对应头文件搜索路径。
- 本次仅调整组件构建依赖，未修改随动状态机、电机控制、任务、队列、缓冲区或动态内存。
- 当前未代替用户执行编译、烧录或设备运行；需重新构建确认该错误消失，并继续观察后续编译结果。

# GPIO41 上电外放历史记录（已被顶部最新实现取代）

- 该段记录的是上电已触限先外放、停稳后再向内触限的旧策略，现已由顶部“直接停稳确认原点”的最新要求取代。
- 保留标题用于追溯旧审查，不再作为当前控制行为依据。

# 实时双向随动与周期终态（2026-12-11，已修改待用户验证）

- 已确认并实施：剩余位移为三个独立有效 TOF 样本的中值减安全距离，绝对目标按当前位置实时重算；安全距离内后退，too_close 立即按近障处理。目标夹到注册驱动普通行程；无目标确认 200 ms 后伸到普通上限，到位结束，230 mm 只用于既有结构保护。
- 最后 40 mm 按剩余距离比例减速；不修改保存的最高速度。随动距离条件为 ±2 mm、50 ms 稳定确认；发送停车后最多等待 300 ms 完成真实零速和电流环恢复。低速随动推进观察窗为 700 ms，普通定位的原推进窗口保留。
- 失败先于到位判定；同周期拒绝/堵转结果持久保存在驱动快照，STOP 和目标刷新不能抹除。成功、失败和取消均生成独立完成序号；成功后以稳定完成高度更新基准，失败后稳定再重建基准。
- 新增/调整静态文本检查在落盘后执行；状态文档已记录 14 个本轮目标文件及现有工作区并行改动。堵转后本轮失败、清除目标和滤波历史、保留 ON，桌稳重建基准后等待新的桌高变化，不以旧高度差自动重试。
- 暂停和恢复失效缓存，解决最大目标一直为 225 mm 时停车后不再启动的问题；当前周期只对仍执行中的同周期相同目标去重。初始内收保留真实 GPIO41 约束，未触发限位不会被当作到位；同一内收可被 TOF 目标接管，随动停车则取消尚未触发的内收确认并保留已有原点。0 mm 寻限位避免整数截断为零速度。
- 控制层先回受理结果，首轮终态保留原开启请求标识；之后自动轮次使用内部来源/请求 0。关闭、手动接管和停止服务取消活动记录；失败后控制入口继续可接受合法命令。
- 主要位置：follow 的 set_follow_target / command_safe_follow_target / update_height_follow / update_follow_stop / fail_cycle / complete_cycle；keyboard 的 od2_keyboard_set_motion；control 的 execute_command / prv_service_follow_outcome / cancel_follow_cycle；adapter 的 prv_set_motion；link 的 prv_execute_motion / prv_record_motion_failure / update_snapshot / 三条堵转路径；底层 set_motion / desired_speed / stop 和速度反馈解析。
- 写入前按 32 位布局估算本补丁常驻数据净增约 200 B（全局符号对齐另计）：两个邮箱各 +16 B；link 与 keyboard 快照各 +16 B；底层遥测与 motion 各 +8 B；控制请求 108 B + 完成序号 4 B；减速状态 +4 B；随动标量净增约 4 B。两个上层请求均 16 B、底层请求 12 B，邮箱 20→36 B。无新任务、队列、动态分配，现有 6144 B 控制栈与 4096 B 通信栈不变。
- 栈路径检查：控制任务→keyboard_tick→refresh_snapshot→adapter→link 读快照，以及控制任务→随动→keyboard→adapter→邮箱提交；通信任务→prv_execute_motion→底层受理/切环，以及通信任务→poll→协议解析/发送。邮箱局部副本合计 +32 B；快照读取链每层 +16 B，随动提交附加 16 B 请求；新执行分支遥测 72 B + 请求 12 B，无递归或新大于 256 B 的局部对象。新增局部数据按每任务不超过约 160 B 估算，ABI、日志库和中断开销须以实机高水位确认，不能视为栈安全已验证。
- 保留控制任务并补充通信任务每 30 s 的 DEBUG heap/min_heap/stack_hwm；资源均静态，启动失败回滚已有任务资源，停止清邮箱和随动请求，周期标识跨随动服务重复启动保留。至少观察两个打印周期，并要求最小栈余量不少于分配量 25%。
- 当前验证：已完成调用链、接口和内存布局审查，并已落盘执行 `git diff --check`、UTF-8 无 BOM、LF、文件末尾换行、Tab、静态括号、未声明旧字段、原型前置声明与新增代码 120 列扫描，均通过。没有编译、烧录、监视串口或运行设备。
- 待用户验证：225 mm 饱和目标暂停恢复、实时接近/远离、too_close 后退、无目标到上限、最后 40 mm 减速、±2 mm 停车、提前堵转保持 ON 且无重试、下一次桌高变化、手动接管、模式失败/离线/反馈丢失、TOF 20 ms 取数与两帧反向确认。
- 遗留：旧外伸电流/确认时间与 AGENTS.md 的实验约束存在既有差异，本补丁未调整 Iq 阈值/NVS。普通命令/配置共用邮箱、普通外端方向与助力锁存、平台重复初始化及独立回零工作仍需分别处理。已保留工作区并行回零改动，不将其纳入本补丁验证结论。用户实机通过后本功能单独提交。

# 小桌板回零失败恢复历史审查（已被顶部最新实现取代）

- 该段曾记录“上电已触限先外放、停稳后再向内重新触限”；此说法与当前需求冲突，已由顶部实现取代。
- 当前行为：上电已稳定触限时直接停稳确认原点，不主动外移；未触限时通过速度环向内寻找。
- 失败仍统一失能并等待稳定 GPIO41，恢复时重新使能、同步参数、确认电流环，累计 5 个新鲜零速样本后建立原点；这部分与顶部一致。
- 普通 0 mm 内收保持可中断位置语义；显式 `seek_retract_limit=true` 的零目标完成必须真实触限。
- 历史实现细节、内存估算和旧验证项不再作为当前验收依据，以顶部最新记录为准。

# M0603 主动模式状态查询串口命令（2026-12-11，已修改待验证）

- 新增 USB 命令 `motorstatus`，主动请求一次模式状态查询帧 `01750000000000000047`，参数非法时只输出用法。
- `main/od2_m0603_driver_adapter.c` 注册命令并输出受理结果；`od2_m0603_link_query_status()` 使用受临界区保护的独立标志交给通信任务，避免覆盖运动邮箱，重复待处理请求合并。
- `drv_m0603b223_motor_query_status()` 检查初始化和上电 ID 设置状态，复用现有查询组帧、去重及 UART 队列；队列满或 ID 未就绪时通过英文日志报告失败，不等待回帧、不自动重试。
- `accepted` 仅表示通信层接收请求；回帧仍沿用现有 `0x75` 解析。默认不打印原始回帧，可先执行 `motorlog on` 观察模式、使能和故障反馈；周期查询和安全停车优先级保持原状。
- 启动和停止均清空查询标志；不创建新资源，不增加任务栈、队列容量或动态分配。新增可写常驻对象为一个 `bool`（1 字节，链接对齐另计）；命令描述位于只读区，控制台命令表使用已有空位。
- 栈路径为控制台解析→通信层标志提交，以及通信任务→驱动查询→既有组帧和入队；新增命令参数缓冲为 8 字节，任务内增加一个布尔局部变量，复用已有 10 字节组帧缓冲，无递归和大局部对象。编译后的实际栈余量待设备确认。
- `git diff --check`、UTF-8/无 BOM、文件末尾换行、本次新增代码 120 列/无 Tab 检查通过；按现有 CRC-8/MAXIM 算法复核查询校验字节为 `0x47`。
- 保留现有资源统计；未执行编译、烧录或串口运行，待用户验证收发、非法参数、重复请求、运动并发，并至少观察两个资源统计周期的任务栈余量、当前及最低剩余堆。

# M0603 手推助力回差、滤波与缓升（2026-12-10，已修改待验证）

- 手推速度改为三帧中值滤波；达到 10 raw（1 rpm）且连续 3 帧同向时启动助力，降至 5 raw（0.5 rpm）并连续 3 帧后停止。
- 目标助力电流按 `滤波速度 × 20` 计算，并限制在 300～1500 raw。
- 实际电流每 20 ms 最多变化 200 raw；方向反转前必须先回零并保持 150 ms，再从反方向缓升。
- 限位释放完成后的“速度归零前暂停助力”保护保持不变。
- 新增少量滤波、方向和换向状态，不新增任务、队列或动态内存；尚未编译、烧录和实机验证。

# 随动等待心跳与高度差追溯（2026-12-10，已修改待验证）

- 随动等待桌高变化时，除新样本事件外每 1000 ms 执行一次心跳检查，避免样本事件漏失导致长期不触发。
- 心跳仍要求有效桌高快照，1200 ms 样本失联保护不变。
- 每次相对基准高度差发生变化时输出基准、当前高度、带符号高度差、阈值、样本年龄和桌面运动状态。
- 未修改 20 mm 触发阈值、JCB 空闲查询周期或随动 50 ms 执行周期；尚未编译、烧录和实机验证。

# M0603 GPIO41 单次递增加流释放（2026-12-10，已修改待验证）

- 将 GPIO41 触发后的固定 `-800 raw` 周期脉冲改为每次触发只执行一轮递增加流释放。
- 释放电流从 0 开始，每 20 ms 增加 `-100 raw`，硬上限为 `-2000 raw`；连续检测到限位释放约 20 ms 后立即输出 0。
- 同一触发期间不周期重试；达到最终电流或超时仍未释放时停止并记录错误，限位稳定释放后才重新布防。
- 该历史记录中的上电 GPIO41 外放流程已被当前实现删除；现在上电已触限时直接停稳确认原点。
- 释放结束或失败后暂停手推助力，直到速度连续归零 200 ms，避免助力继续推动或阻挡机构。
- M0603 参数表升级到 v10，未修改的旧默认释放电流从 `-800 raw` 迁移到 `-2000 raw`；旧重试字段只保留 NVS 兼容。
- 未新增任务、队列或动态内存；尚未编译、烧录和实机验证。

# 随动桌高样本有效期与 JCB 轮询周期对齐（2026-12-10，已修改待验证）

- 随动桌高样本最大年龄由 300 ms 调整为 1200 ms，覆盖 JCB35N 空闲 1 s 查询周期并保留 200 ms 通信余量。
- 仍要求桌面 `moving=false`，但 150 ms 稳定窗口内允许相对参考高度波动小于 5 mm；累计变化达到 5 mm 才重置计时。
- 样本超时加入一条限频英文告警，便于区分随动主动停车与驱动堵转。
- 未修改 JCB35N 空闲查询周期、随动 50 ms 执行周期或任务栈；尚未编译、烧录和实机验证。

# M0603 堵转检测编译错误修复（2026-12-10，已修改待验证）

- 删除 `update_generic_speed_loop_stall()` 中重复且无副作用的 Iq 绝对值三目表达式。
- 保留已定义的 `iq_magnitude` 计算结果，并增加中文注释说明后续堵转判定直接复用该值。
- 未修改堵转阈值、采样计数、停车和电流环恢复行为，也未新增任务、队列或动态内存。
- `git diff --check` 已通过；当前尚未编译、烧录和实机验证。

# M0603 模式切换统一失能再使能（2026-12-10，已修改待验证）

- 速度环与电流环互切统一执行失能、50 ms 固定延时、使能、目标模式下发和模式确认。
- 覆盖定位开始、定位结束、回零、遇阻停车、模式失败恢复和上电启动；回零取消及回零失败已改为失能等待 GPIO41。
- 惯性速度不阻止模式切换；模式确认前不输出运动给定或手推助力。
- 主动模式切换失能不会触发速度 PI 参数表重新同步；真实失能仍会重新同步。
- 新增模式切换阶段、确认模式和重试日志；未新增任务、队列或动态内存。
- 当前尚未编译、烧录和实机验证。
# 删除升降联动并收紧物理回零（2026-12-10，已修改待验证）

- 删除随动关闭时的通用升降联动，档位仍按保存的桌面高度和小桌板位置执行双轴控制。
- 删除档位因桌高差超过 50 mm 先物理回零的逻辑；物理回零只允许上电和显式 `HOME`/`keyboard 0`。
- 随动开启时继续按可配置高度差触发小桌板内收和 TOF 跟随，默认 20 mm。
- 删除 cooperation/coordination 命令、状态、USB 入口、手控器入口和 BLE 字段。
- M0603 回零取消后请求电流环的旧策略已被 12 月 11 日确认的回零失败失能等待 GPIO41 流程取代；HOME 前清除外极限锁存。
- 未新增任务、队列或动态内存；待编译、烧录和实机验证。
我在做什么？[目标]

## 合并远端手控器键位与本地方向续发（2026-12-11，已修改待验证）

- 合并后键位以新布局为准：SW1/SW3 升/降、SW2/SW4/SW6 档位、SW5 随动；到底 RST 固定以 SW3 判断下降键。
- 保留本地运动入口和续发增强：控制层按桌面服务在线状态受理；手控器升/降键按住期间每 200 ms 续发，松开或童锁/组合键路径立即清零续发状态。
- 保留 JCB35N 启动保护后首查、1 s 空闲查询和失败重试；保留 M0603 正常帧日志默认关闭。
- 合并结果已删除升降联动命令入口；童锁只关闭随动并停止本机动作，档位继续作为独立的桌面与键盘双轴场景。
- BLE 状态保留 keyboard_speed_loop_active、keyboard_current_loop_active 和新增的 keypad_child_lock。
- 当前仅完成源码与文档冲突合并，尚未编译、烧录和实机验证。

## 通用配置域存储与安全距离 30 mm（2026-12-10，已修改待验证）

- 新增 `od2_config_store` 通用组件，各配置域使用独立 NVS namespace，共享 `settings_version` 和 128 位用户修改位。
- `od2_prefs` 已接入该组件，覆盖小桌板速度、跟随安全距离、随动高度差、桌面速度上限、运行速度和档位表。
- 随动安全距离默认值由 20 mm 调整为 30 mm，允许范围保持 15～50 mm。
- 旧 NVS 中安全距离 20 mm 首次迁移为 30 mm；其他有效旧值保留并标记为用户已修改。
- 后续 TOF 标定可新增独立配置域并复用同一元数据接口，不需要修改应用配置或 M0603 存储结构。
- 未新增任务、队列或动态内存；当前尚未编译、烧录和实机验证。

## 电流环助力电流调整为 1500 raw（2026-12-10，已修改待验证）

- M0603 电流环手推助力默认幅值调整为 `1500 raw`，按 4 A 满量程约等于 `183.1 mA`。
- 参数表在 v9 引入 `user_modified_mask`，当前已升级到 v10：用户显式修改过的参数不再被后续默认值迁移覆盖，未修改参数可继续应用新默认值。
- v2～v6 没有修改位元数据，迁移时先执行现有一次性默认值升级，再将已知参数保守标为已修改，避免覆盖旧设备现场参数。
- v7 中 `assist_max_speed_rpm` 未标记为用户修改时自动迁移到 180 rpm，已修改值保持不变。
- v7/v8 中助力电流未标记为用户修改时自动迁移到 1500 raw，已修改值保持不变。
- 该版本当时按速度符号直接输出 `+1500/-1500`；当前已由顶部的中值滤波、10/5 raw 回差、最低 300 raw 和缓升方案替代。
- 未新增任务、队列或动态内存；当前尚未编译、烧录和实机验证。

## 回零原始位置看门狗、350 ms 恢复与失败去死锁（2026-12-09，已修改待验证）

- 回零进度看门狗已有原始编码器分支；当前已排除回零阶段的普通 1 mm 容差短路，初次 target=0、position=-1 会进入原始编码器推进判断。
- 回零失败后的电流环保持策略已由 12 月 11 日流程取代：失败立即失能，稳定触发 GPIO41 后重新使能、同步参数、确认电流环并采集 5 个新鲜零速样本。
- 速度环停车原因区分 Iq 阈值、位置进度和外伸极限；手动限位恢复日志改为“请求已提交，等待驱动确认”。
- 速度运动阶段首次无推进 200 ms、推进后停滞 120 ms触发恢复；高 Iq 通用确认 120 ms，外伸确认默认 150 ms。
- 电流环待确认模式查询改为 50 ms、模式重试改为 100 ms、总确认窗口改为 350 ms（2026-12-21 收紧为 200 ms）；确认后打印 `Current loop restored elapsed_ms`。
- M0603 参数表当前为 v10；旧默认外伸确认 500 ms 的迁移规则在 v5 引入，并保留到当前迁移链。
- `mode_failed` 不再永久阻止普通恢复；回零失败态例外，必须由 GPIO41 恢复状态机解除使能门禁，避免自动重试绕过安全等待。
- 零位置请求优先作为物理回零处理，不再因原点无效被位置检查提前拒绝。
- 随动失败时保留上一次成功高度基准，500 ms 后重试，并记录 `direction=up|down` 与带符号高度差。
- 未新增任务、队列深度或任务栈；常驻 RAM 仅增加少量遥测和重试时间字段。`git diff --check`、120 列和 Tab 静态检查通过，当前尚未编译、烧录和实机验证。

## 随动实时目标、速度环恢复与多来源状态同步（2026-12-09，已修改待验证）

- 随动外伸目标保持基于实时小桌板位置计算，目标死区由 3 mm 收紧到 1 mm，并在每次实际覆盖目标时打印位置和目标。
- M0603 速度环快照改为表示已确认的 `mode=0x02`，不再要求当前存在 moving/settling；速度环控制帧固定请求 Iq，并每 50 ms发送零速保持帧维持诊断样本。
- 通用 Iq 堵转检测移除 `velocity_rpm <= 5` 条件；位置进度看门狗在已有推进后 120 ms 无进展、首次完全无推进 200 ms 时强制停车并请求电流环。
- 电流环请求最长等待 350 ms（2026-12-21 收紧为 200 ms），每 100 ms 重发零速和模式切换；目标已到但速度环异常空闲时主动请求电流环，模式握手失败会显式上报并允许新请求恢复。
- 控制层删除随动和升降联动重复状态副本，统一从随动服务读取权威值；USB、手控器、BLE 和 adapter 的配置命令受理后发布 `OD2_EVENT_STATE_CHANGED`。
- BLE/adapter 订阅状态变化后立即发送全量状态，500 ms 周期广播保留兜底；数码管 SW6 不再乐观改值，始终显示随动服务确认状态。
- 未新增任务、队列深度或任务栈；新增状态事件载荷为 8 字节。当前尚未编译、烧录和实机验证。
- 已完成 `git diff --check`、遗留旧变量搜索、120 列和 Tab 检查，均未发现新增格式问题。

## 随动分阶段调度与关闭态降载（2026-12-09，已修改待验证）

- 随动服务增加 `OFF`、`WAIT_DESK_SAMPLE`、`ACTIVE` 三种调度阶段，不新增独立任务。
- 随动和联动全部关闭时，控制任务跳过随动状态机及 TOF 快照复制。
- 等待桌高变化时，仅在 `desk.sampled_ms` 变化或开关/配置命令立即更新时运行；执行阶段按 50 ms 推进。
- TOF 快照只在立即更新、新桌高校验和随动执行阶段复制，不再固定每 10 ms 复制。
- 保留 10 ms 控制任务节拍以维持 BLE、手控器、停止和急停命令响应。
- 未修改任务栈、队列深度、动态内存或控制任务周期；当前仅完成源码与文档修改，尚未编译、烧录和实机验证。

## 随动快速停稳、平滑跟踪与电流环恢复（2026-12-09，已修改待验证）

- M0603 速度环 Iq 遇阻实验初值由 16384 raw 调整为 8192 raw，约等于 1 A；参数表当前为 v10，旧版本的默认值会按迁移链升级。
- 速度环正常目标、软件最小边界和最大边界都会进入 200 ms settling，零速反馈确认后切换电流环。
- 键盘通用快照增加 `current_loop_active`，随动到位后必须确认电流环恢复才结束周期。
- 随动不再每个周期覆盖已下发目标；加入三帧中值 TOF 滤波、1 mm 目标死区和 200 ms 到位稳定确认。
- 桌面停止后 500 ms 窗口内 JCB35N 每 25 ms 查询高度，随动使用 150 ms 高度不变窗口，正常情况下 200 ms 内开始外伸。
- 当前尚未编译、烧录和实机验证。

## 桌高变化随动、RST 与回零限位恢复（2026-12-09，已修改待验证）

- 随动改为持续 ON/OFF 模式，开关可由手控 SW6、USB 串口、BLE 和 adapter 控制。
- 桌高变化阈值默认 20 mm，范围 10..800 mm，通过 NVS `follow_delta` 保存。
- 桌高达到阈值后先以位置目标 0 mm 内收，桌面停止稳定后按 TOF 安全距离外伸；无目标或距离不足时使用普通行程上限。
- 随动开启时档位流程只控制桌面，旧升降联动路径跳过；随动关闭时保留原行为。
- SW6 第一次显示当前 `ON`/`OFF`，2 秒内第二次按下切换；RST 在桌高到底并持续按下降键 5 秒后显示，收到新高度样本恢复桌高。
- 物理回零中断后进入手动限位恢复状态，必须手动触发 GPIO41 后才重新确认原点并允许随动或行程控制。
- adapter 增加 `follow_enabled` 和 `follow_height_delta_mm` 属性，并保留 `follow_start=true` 兼容入口。
- 未新增任务、队列或动态缓冲区；当前尚未编译、烧录和实机验证。
在 `E:\Code\OD2_NEW` 创建 OD2 全新分层固件，保留现有硬件、BLE、Mesh、TOF、随动、手控器和 OTA 功能。

## 压力膜防撞保护接入（2026-12-09，已修改待验证）

- 新增 `applications/od2_pressure_guard`：控制任务内每 20 ms 读取压力膜 A=GPIO16、B=GPIO15（ADC2、12 bit、12 dB），每路 16 次成功转换取均值，Q8 一阶低通 alpha=0.5。
- 空载基准按每路连续 10 点、去一高一低建立；自动基准只初始化或上调，饱和候选不提交；默认 delta=400，滤波值相对本路基准的绝对偏差严格大于 delta 才触发。
- 小桌板运动中原点有效时触发，只急停小桌板并等待真实停稳 300 ms；桌面下降且小桌板伸出超过 1 mm 时双轴急停，下一控制拍按最新桌高 +80 mm 回升，每 200 ms 续发同一目标，5 s 超时。
- 保护期间 `od2_control` 拒绝新的运动命令并回执 `OD2_ERROR_PRESSURE_PROTECTION`；停止命令可取消回升，档位、随动和待执行桌面动作在接管时取消。
- GPIO16 固定分配给压力膜 A 路，M0603 不再使用 ADC 电流采样；Iq 与母线电流均从串口协议反馈解析（2026-12-17 更新）。
- 本轮不包含 BLE 压力状态、A/B 空载校准命令、delta 配置和 NVS 持久化。
- 2026-12-10 已重新编译并烧录：修复 `build` 缓存来自 `od2_ble` 副本导致压力膜组件未编入旧镜像的问题；固件日志出现 `Pressure raw_a/raw_b` 与 `Pressure baseline updated`，A/B 采样正常，静止后自动基准实测 `base_a≈2101`、`base_b≈113`，`delta=400`。
- 2026-12-10 实机测试确认防撞触发：A 路施压触发 `mask=1 stop_both=1`，桌面 764→844 mm 回升；同轮暴露失败锁存问题。
- 2026-12-10 失败态改为可恢复：保持急停并按 1 s 周期检查采样、反馈、故障和两轴静止条件，满足后回到 `idle` 且不自动回升；停止命令可立即解除失败态；桌面静止时桌高反馈有效期放宽到 6 s，解决与桌面服务 5 s 轮询的冲突。
- 2026-12-10 二次实机测试确认自动恢复与停止解除生效；同时发现回升命令后首帧桌高约 200 ms 才返回，而保护按运动 500 ms 判定，导致回升在 11 ms 内误判失败、桌面实际未抬起。
- 2026-12-10 增加回升启动宽限 2 s：`prv_handle_raising()` 在进入回升后的宽限期内等待首帧桌高并继续续发目标，超过 2 s 仍无反馈才失败。
- 待验证：回升启动宽限后桌面能否正常抬升到 +80 mm、失败态自动恢复与停止命令解除、静止放宽后的桌高判定、连续两次触发的稳定性、小桌板单独运动只停小桌板、保护期间运动命令回执 `OD2_ERROR_PRESSURE_PROTECTION`。

## M0603 速度环 Iq 遇阻检测与电流环回落（2026-12-09，已修改待验证）

- 速度环遇阻判据改用 M0603 串口反馈 Iq 原始值，不转换为 mA，也不再使用 ADC 母线电流判断速度环遇阻。
- 新增 `keyboard_speed_loop_stall_current_raw`，范围 1～32767 原始值，当前默认 8192（按 4 A 满量程换算约 1 A）；adapter、统一控制命令和 `keyboard stall-current <raw>` 均可修改，并保存到 ESP32 NVS。
- 非外伸速度环场景连续取得 3 个新鲜高 Iq 样本后停车并切回现有电流环；外伸默认使用 150 ms、0.5 mm 判据并锁存 230 mm 结构极限。
- 当前通用高 Iq 检测直接排除全部回零阶段；未触发 GPIO41 时也没有执行该软件高 Iq 判定，见顶部审查记录。
- Iq 和母线总电流在两路反馈均新鲜时每 1 秒按固定格式连续打印两行 mA，不受 `motorlog off` 控制；日志不打印阈值。
- M0603 配置当前为 v10，并保留 v2～v9 的外伸电流阈值、速度、限位释放和用户修改位迁移链。
- 未修改任务栈、队列深度或动态缓冲区；当前仅完成源码与文档修改，尚未编译、烧录和实机验证。

## 手控器按键日志（2026-12-09，已修改待验证）

- 手控器在每次稳定按下/释放边沿输出 INFO 日志，键名包括 `up`、`down`、`gear1`、`gear2`、`gear3`、`follow` 和组合 `up+down`。
- 按下日志携带 `mask` 和 `blocked`，用于区分正常输入与童锁/释放门控屏蔽；童锁组合首次识别时额外输出 `Child lock chord armed`。
- 日志只在按键边沿输出，不进入 10 ms 周期路径。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## 手控器童锁（2026-12-09，已修改待验证）

- 按键业务定义与参考工程 od2 对齐：SW1=升（KI1）、SW3=降（KI2）、SW2/SW4/SW6=档位 1/2/3、SW5=随动；相对旧映射互换 SW2/SW3 和 SW5/SW6。
- GN1650 只能上报同 SEG 的 KI1+KI2 组合码，即升+降；按住两者 3 秒切换童锁。
- 上锁时停止本机桌面和小桌板动作并关闭随动与升降联动，解锁只停止动作；切换后全部按键释放才恢复本地输入。
- 童锁只屏蔽本地手控器按键，BLE、USB 和其他远程命令保持可用；状态通过控制快照 `hand_child_lock`、BLE 根字段 `keypad_child_lock` 和串口 `status` 回显。
- 童锁不持久化，启动和重新启动均默认解锁。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## GN1650 桌高显示精度提升（2026-12-09，已修改待验证）

- 三数码管在桌高不足 100 cm 时按 0.1 cm 显示，630～999 mm 对应 `63.0`～`99.9`；达到 100 cm 后按整数厘米四舍五入显示，1000～1221 mm 对应 `100`～`122`，与参考工程 od2 的变精度方案一致。
- `od2_gn1650_display_text()` 增加小数点掩码参数，驱动显示缓存同时比较文本和掩码，第四位 RAM 继续固定写 0。
- 档位保存 `5-X` 闪烁显示不受影响；高度无效时仍显示 `---`。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## TOF 状态与随动安全距离 adapter 上报（2026-12-08，已修改待验证）

- BLE 固定上报三槽 TOF 距离和原始测距状态码；未安装槽位使用距离 `-1`、错误码 `65535`。
- TOF 服务在两次有效测距帧之间保留最近一次结果，I2C 失败时标记错误码 `65535`。
- `keyboard_follow_safe_distance_mm` 已接入 BLE 命令、状态回显、控制层和随动服务，范围 15～50 mm，当前默认 30 mm。
- 安全距离同时作为一次随动最终保持距离，并通过 ESP32 NVS `follow_safe` 键掉电保存。
- 当前仅完成源码与文档修改，尚未编译、烧录和实机验证。

## 小桌板加速度、一次性随动与故障清除 adapter 对接（2026-12-08，已修改待验证）

- M0603 的小桌板加速度复用唯一变量 `acceleration_ms_per_rpm`，由 BLE 原样透传到速度环控制帧，不做 Hz/s 换算；默认值继续为 `6`。
- BLE 新增 `keyboard_stepper_acceleration_ms_per_rpm` 状态回显，adapter 可读取当前实际配置。
- 随动当前为持续 ON/OFF；`keyboard_follow_start=true` 和 `keyboard_follow_mode` 仅作为持续开关的兼容输入，状态由随动服务发布。
- `keyboard_stepper_clear_fault=true` 已接入应用、驱动操作表、M0603 link 和驱动层；回零失败时清故障被拒绝，必须等待 GPIO41 恢复状态机完成。
- BLE 状态补充 `keyboard_motor_model`、`keyboard_motor_error_code`、`keyboard_follow_status` 和加速度值；回零失败或仅有软件锁存时使用 `255` 作为稳定错误码。
- 未修改任务栈、队列深度或动态缓冲区；当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## 项目经理视角功能总结文档（2026-12-08，已完成）

- 新增 `docs/OD2新板功能实现总结.md`，按产品功能、主要使用场景、交付状态、当前边界和下一阶段验收建议组织。
- 文档明确区分“源码已实现”“基础版本已构建”和“待实机验收”，未展开引脚、任务、协议帧等底层实现细节。
- 本次仅新增和校验文档，未修改固件源码，未执行编译、烧录或实机验证。

## 小桌板与桌面速度配置 adapter 读写（2026-12-08，已修改待验证）

- 小桌板 `keyboard_speed_rpm` 作为跟随、行程和回零共用配置速度，范围 1～210 rpm，默认 40 rpm；回零不再固定使用 40 rpm。
- 回零总超时按当前速度覆盖完整行程并附加 5 s 停车余量，避免 1 rpm 合法配置被固定 25 s 超时误判。
- 跟随、控制层键盘动作总超时增至 140 s、档位总超时增至 300 s；无运动和无反馈的短周期失败判定保持不变。
- BLE 命令和状态统一使用 `keyboard_speed_rpm`，同时兼容旧命令字段 `keyboard_motor_target_speed_rpm`；adapter 的 `desk.keyboard/speed_rpm` 对齐为同一范围。
- BLE 状态上报当前 `keyboard_speed_rpm`、`desk_speed_limit` 和 `desk_run_speed`；桌面速度只在已有保存值时上报。
- 桌面 `0x13` 速度上限仅允许在静止状态设置，`0x67` 运行速度保持可独立设置；两项继续保存到 ESP32 NVS 并在启动时恢复。
- 按用户确认，`0x13` 文档要求的控制器重新复位本轮不处理。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## 随动最外端收尾与 BLE 重启回连恢复（2026-12-08，已修改待验证）

- 随动当前安全距离默认 30 mm；距离不大于安全距离加 1 mm 时下发普通行程上限，并非不移动结束。
- 随动目标达到普通行程上限后，位置进入 `command_max_mm-2 mm` 范围即先停止并成功结束，不再等待 TOF 距离或电机 moving 标志下降。
- 修复最外端完成后仍重复下发 `target_um=225000` 的顺序问题，完成事件之后不会再刷新随动目标。
- BLE 建链后主动发起安全流程和 ATT MTU 交换；MTU 低于 160 时禁止业务写和状态通知，订阅后仍未协商时自动重试。
- BLE 增加连接、断开、加密、订阅和 MTU 诊断日志；加密失败时删除当前对端失配 bond 并断开等待重新配对。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## GN1650 档位按键、SW6 随动与档位 4 空操作（2026-12-08，已修改待验证）

- SW3、SW4、SW5 分别映射档位 1、2、3；松开时持续不足 350 ms 触发档位运行，按住达到 350 ms 立即触发一次档位保存。
- 手控器档位 1～3 保存成功后，数码管显示 `5-X`，亮 200 ms、灭 200 ms，共三次闪烁后恢复桌高。
- SW6 第一次显示当前随动状态，2 s 内第二次按下切换持续 ON/OFF；当前没有独立升降联动开关。
- BLE、USB、手控器及其他统一命令来源下发档位 4 时均按成功空操作处理，不运动、不保存、不打断当前档位流程。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## GN1650 键码与手动升降续发修复（2026-12-08，已修改待验证）

- 按手控器原理图修正原始键码：`0x5F` 映射 SW2 下降，`0x4F`、`0x67` 分别映射 SW3、SW4，`0x7F` 表示实际可识别的 SW1+SW3。
- 桌面服务在手动上升或下降期间每 200 ms 续发方向命令，松开后由停止命令退出续发；续发失败时急停并进入故障态。
- 当前键盘矩阵无法同时上报独立连接的 SW1/SW2，原升+降长按童锁手势需重新定义；已于 2026-12-09 对齐 od2 键位并以 KI1+KI2（升+降）实现。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## M0603 新版模式握手、双向手推助力与串口诊断（2026-12-08，已修改待验证）

- 上电 ID 设置完成后先使能电机并切换速度环，立即请求回零；限位触发、停稳并确认原点后切换电流环。
- 电流环曾按参考驱动改为速度符号决定 Iq 方向；该直接满幅切换方案当前已由顶部带滤波、回差、方向确认和零电流换向保持的方案替代。
- 该历史记录中的回零限位释放流程已被当前实现删除；上电回零、失败恢复及正常回零均以真实 GPIO41 和停稳反馈确认原点。
- 目标位置、档位、随动和再次回零在发出运动控制前确认速度环与电机使能，行程结束后回到电流环。
- 速度环和电流环下都保持 20 ms 位置查询；电流环控制反馈读取速度和位置，速度环控制反馈固定读取速度和 Iq，未交替请求母线总电流。
- 增加完整电机 TX/RX HEX 日志和逐帧参数日志，默认关闭；USB 命令 `motorlog on|off` 在当前运行中临时控制这些日志。
- 回零完成后低频只读查询 8 个速度段 P/I 参数并打印实际值；`motorpid show/set/reset` 支持用户显式分段调参和恢复默认。
- ESP32 NVS 维护完整 M0603 参数表，包含速度环 8 段 P/I、手推电流、限位释放电流、保护电流和加速度；上电初始化时逐项下发速度环 PI。
- 小桌板默认移动速度为 40 rpm，adapter 可修改为 1～210 rpm；位置、档位、随动和回零共用该配置速度。
- adapter 可分别修改并读取 JCB35N 的 `desk_speed_limit` 和 `desk_run_speed`，两项速度 Type 原值均保存到 ESP32 NVS 并在启动时恢复。
- `motorpid`、`motorcfg` 支持中文提示和即时修改，`motorsave` 将完整参数表保存到 ESP32 NVS；电机自身 Flash 保存指令不作为常规参数源。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## 一次性距离随动与 adapter 终态回执（2026-12-08，已修改待验证）

- 当前持续随动由桌高变化触发；`keyboard_follow_start=true` 仅兼容开启该模式。
- 有效距离不大于安全距离加 1 mm 时下发普通行程上限；其他有效距离按实时位置加距离减安全距离计算目标。
- 执行中连续无目标或过近 200 ms 后下发普通行程上限；首次外伸计算也可直接选上限，进入外端 2 mm 容差后停止并等待电流环。
- 当前随动先普通 0 mm 内收，再外伸；没有 30 s 周期总超时，只有收尾电流环恢复 500 ms 超时。
- 模式开关命令可通过原请求回执；自动周期完成不再关闭开关，周期完成信息尚未由控制层关联为独立请求终态。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## GN1650 与 M0603 回零/档位修复（2026-12-07，已修改待验证）

- GN1650 按 `codex/my-refactor-modular-architecture` 和原理图恢复 `DIO=GPIO5、CLK=GPIO6`、60 ms 复位、四位 RAM 清屏、旧工程两线时序及六键原始码映射。
- 该历史记录中的上电预释放已被当前实现删除；上电已触限时直接停稳确认原点。
- `MOTOR_HOMING_DONE` 收到新的回零请求时重新进入回零流程，修复需要重新回零的档位 1、3、4 以及串口档位命令。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## Windows 重复配对恢复（2026-12-07，已修改待验证）

- `od2_ble` 增加 `BLE_GAP_EVENT_REPEAT_PAIRING` 处理，清除设备端与当前连接冲突的旧 bond 并返回重试配对。
- 仅接受保持 bonding 且密钥长度、Secure Connections 和认证等级不降低的新配对。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## M0603 目标停稳判定优化（2026-12-07，已修改待验证）

- 正常位置目标进入 ±1 mm 容差后立即停止位置控制并发送零速命令。
- 新增 `settling` 状态；位置持续处于目标容差内 300 ms 且零速命令已成功入队后才清除对外 `moving`。
- 停车确认不再使用可能长期滞留的 `speed_raw`；零速命令未入队时每 300 ms 重试。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

## BLE 目标高度有效性上报（2026-12-07，已修改待验证）

- 新增 `od2_desk_snapshot_t.target_valid`，仅在桌面显式定高命令成功受理后置为有效。
- BLE LegacyObject 在 `target_valid=false` 时上报 `desk_target_height_mm:null`，避免空闲初始值 0 被 adapter 判为非法目标。
- 串口 `status` 增加 `target_valid` 字段，便于区分“无目标”和真实目标高度。
- 当前仅完成源码和文档修改，尚未编译、烧录和实机验证。

当前进度？[位置]
已完成工程骨架、平台层、复用协议、M0603/JCB/TOF/GN1650 驱动、键盘驱动注册、OD2 系统通知、桌面/小桌板/随动状态机、USB 终端、BLE 直连、OTA、AppStored 参数持久化、全模块 README，以及与 `novos-adapter-desk-c` 的状态和动作协议对齐；BLE Mesh 默认开启并已替换供应商控制器库，并发稳定性待编译和实机验证。

下一步？[行动]
编译烧录默认直连固件后，在 Windows 实机联调当前 BLE adapter 与 OD2 固件。重点验证连接稳定性、状态 `state_ready`、高度/小桌板/档位/取消/失败后续命令、BLE OTA、动态 ATT MTU 分片、M0603 冷启动与软件重启回零、adapter 动态速度与回零同速、位置解卷精度、速度环旋转限位、电流环双向手推、`+1500/-1500` 方向映射和 Iq 原始阈值外伸堵转判据。

已完成：[列表]
- 建立 `main -> applications -> drivers/protocol -> platform` 分层。
- 删除功能宏开关，仅保留 TOF 硬件拓扑数量宏；跟随与联动仍由运行时命令开启。
- M0603 具体适配移入 `main` 组合根，应用层通过 `od2_keyboard_start()` 在初始化时接收注册驱动。
- 实现 225/230 mm 双边界及 GPIO41 物理回零状态机。
- 实现 BLE OTA、状态快照和组件故障上报。
- 实现 GN1650 六按键和三数码管手控器，保留方向控制、童锁和冲突处理；SW2/SW4/SW6 控制档位 1～3，SW5 触发一次性随动。
- 实现 BLE 直连与 Mesh 共用 NimBLE Host、GAP 名称和广播实例规划。
- 实现键盘驱动注册替换、档位持久化、速度持久化和初始化失败降级。
- 修正 8 MiB 分区表，NVS 位于 0x9000，双 OTA 分区按 64 KiB 对齐并恰好占满 Flash。
- BLE 打开 BLE 5.0、扩展广播和 Mesh 多实例配置，Mesh 档位事件已接入广播发送。
- 距离跟随与升降联动拆为独立开关；手控器 SW6 触发一次性距离随动，不修改升降联动。
- 档位在随动关闭时先到保存的小桌板位置、再到桌高；随动开启时只控制桌高，不再先回零或先收至 150 mm。
- M0603 驱动快照与产品状态解耦，普通目标上限由注册驱动元数据提供。
- 删除应用层 `od2_motor_api` 和 `od2_motor_m0603`，小桌板组件统一命名为 `od2_keyboard`，应用源码中不再出现具体型号或 `motor` 标识。
- `od2_preferences` 改名为 `od2_AppStored`，接口和 NVS 数据保持兼容。
- AppStored 修复独立键盘速度键被旧档位 blob 覆盖的问题。
- 恢复 `CONFIG_APP_TOF_SENSOR_COUNT`，`features.cmake` 当前配置为 1；驱动单 TOF 时直接使用 0x29。
- TOF 服务和跟随逻辑改为使用实际槽数，单 TOF 联动使用 `slot[0]`。
- 桌面、键盘和档位动作增加受理与执行终态分离，阻挡/故障/超时/替代会上报带原请求标识的失败事件。
- 桌面和键盘故障不再永久拒绝后续位置命令；安全方向限制仍保留。
- 手动控制期间暂时挂起自动跟随，避免随动覆盖 adapter 新指令。
- GN1650 按规格书实现 16 位命令、9 位 ACK/NACK、先写显示 RAM 后开显示，三数码管固定显示桌高。
- 手控器 SW1/SW3 控制桌面升/降，SW2/SW4/SW6 控制档位 1～3，SW5 触发一次性随动。
- 每个 `main`、应用、驱动、平台和协议模块均增加独立 `README.md`。
- BLE LegacyObject 状态补齐 `desk_motion`、目标高度、桌面/小桌板故障、运动文字、档位数组和 `gear_action` 状态。
- 高度和小桌板 Action 下发携带 `action_id`，执行终态通过 `related_request_id` 关联回 adapter Action。
- 档位支持 `gear_request_id`、`gear_cancel_request_id` 和 `running/succeeded/failed/canceled` 状态机。
- ATT MTU 最小声明改为 160，发送分片按实际协商 MTU 动态计算。
- adapter 增加 8 项有界设备事件队列，约增加 3.1 KiB 堆内存；失败只报告一次，并在同轴停稳后释放运动通道。
- adapter 高度上限统一为 1221 mm，小桌板正常 Action 上限统一为 225 mm。
- 用户明确授权后已执行 ESP-IDF 6.0.1 构建，`build/od2_new.bin` 生成成功，应用分区剩余 82%。
- 固件修复 FreeRTOS 头文件顺序、浮点枚举、BLE Mesh const 限定、USB Serial/JTAG 依赖和协议变量重名等编译问题。
- `novos-adapter-desk-c` 的 BLE 主程序、WinRT bridge 和全量单元测试已构建/运行通过。
- adapter 已适配当前 C SDK 的 `novos_file_config_prepare()`、`novos_zenohc_open_from_env()` 和 SDK 日志接口，保留原 `desk-ble.conf` 配置语义。
- 默认构建已接入 `merge-bin`，VS Code ESP-IDF 插件编译后自动生成可从 `0x0` 烧录的 `build/factory.bin`。
- BLE 5.0 Mesh 启动前已注册 Provisioning/Proxy GATT 服务，修复 `bt_mesh_gatt_init` 断言重启，保留直连与 Mesh 共用 NimBLE Host。
- USB 调试终端已按 `OA_RC_P0.5/debug_console` 改为通用命令注册架构，补齐提示符、字符回显、退格、动态帮助和按行输出；业务命令由 `od2_control` 注册。
- 事件通信已从单体 `od2_event_bus` 迁移到适配后的 `od2_sys_notify`，控制、BLE 和 Mesh 使用各自静态队列，并在自身任务上下文处理回调。
- 启动入口继续保持组件失败只记录和上报后继续；新工程未使用旧 `libernovo-desk` 的失败永久阻塞流程。
- `od2_sys_notify` 迁移和启动降级改造已通过 ESP-IDF 6.0.1 完整构建，生成 `build/od2_new.bin` 和可从 `0x0` 烧录的 `build/factory.bin`。
- BLE 直连主广播已改为携带 `OD_` 加完整蓝牙 MAC，scan response 携带 Desk Service UUID；OD2 Adapter 需复验从扫描响应提取服务 UUID。
- 移除 USB 调试终端的 `?` 帮助别名；输入 `?` 现在仅报告未知命令，不再输出帮助列表。
- M0603 供电桥初始化调整为释放 `nRESET/nSLEEP` 后再检查 `nFAULT`，修复软件重启时驱动可能在 1 ms 内直接启动失败的问题；尚未实机验证。
- M0603 驱动补回旧项目的单圈位置解卷、增量合理性检查、反馈跳变后重新回零、GPIO41 限位 50 ms 去抖和限位停稳重试。
- M0603 上电回退速度早期曾调整为 10 rpm、回零总超时调整为 25 s；当前已改为使用用户配置的共用速度，并按完整行程动态计算回零超时；尚未实机验证。
- `CONFIG_APP_ENABLE_BLE_MESH` 默认开启，并与供应商 ESP32-S3 控制器库配套用于直连和 Mesh 并发。
- TOF 有效距离改为首次出现或变化达到 1 mm 时打印；无目标、无效状态和量程外帧静默，I2C 通信失败仍按每秒限频告警。
- 当前随动只由桌高相对基准变化触发；旧目标重新捕获的 20 mm 首步和 100/90 mm 触发回差不在有效控制路径中。
- M0603 速度环控制帧加速度由默认 `0` 改为 `6 ms/rpm`。

## BLE 直连与 Mesh 默认共存（2026-12-15，已修改待验证）

- `features.cmake` 的 `CONFIG_APP_ENABLE_BLE_MESH` 默认值改为 `ON`；现有 `build/CMakeCache.txt` 已同步改为 `ON`，等待用户重新生成并烧录。
- `od2_ble_start()` 按参考工程顺序，在 Mesh 5.0 模式下只通过 `bt_mesh_gatts_svcs_add()` 注册基础 GATT 与 Mesh 服务，再注册直连服务和启动 Host。
- Mesh 初始化后恢复直连首选 MTU；共存时直连广播间隔设为 200～250 ms，Mesh 启动失败时仍保留直连并如实记录模式。
- 主广播改为 `OD_` 加完整六字节蓝牙 MAC，扫描响应携带 Desk Service UUID；GAP 与 Mesh 未配网名称继续共用同一字符串。
- 已备份并替换 ESP-IDF 6.0.1 中 `libbtdm_app.a` 和 `libbtdm_app_flash.a`；供应商库仅 `arch_main.o`、`lld_scan.o` 与 IDF 原库不同。
- Mesh 档位联动补齐发送入队、接收、重复、控制入队、执行受理和保存不广播日志；控制事件发布失败也会打印事件标识和结果。
- BLE Mesh Node 新增与配网器一致的 Static OOB 能力：使用完整 UUID 按 HMAC-SHA256 派生十六字节 OOB，并在 `esp_ble_mesh_init()` 前配置 `oob_type`、`static_val` 和 `static_val_len`。
- 增加参考工程同类的构建期 Mesh MTU 修补：将 `bt` 组件的 `nimble_host/adapter.c` 替换为构建目录生成的副本，使 PB-GATT 公钥按当前连接实际 ATT MTU 分包。
- SW5 长按新增异步 Mesh 退网：由 BLE 协议任务执行 Node Reset，清理网络密钥、AppKey、地址、模型绑定及去重状态，随后恢复 PB-ADV/PB-GATT 可配网广播；直连绑定与 Mesh 退网都成功后才显示 `bLE`。
- SW5 清理完成后直连和 Mesh 配网广播都等待两秒再恢复，降低电脑系统尚未完成解绑就立即重连旧绑定的概率。
- BLE 控制器最大活动数 `CONFIG_BT_CTRL_BLE_MAX_ACT` 由 6 调整为 10，增加约 3.3 KiB 内部 RAM 占用，用于减少 Mesh 与直连并发时的 `err 519`。
- 当前仅完成源码、文档和外置库替换，尚未编译、烧录和实机验证；需重点验证 Adapter 可从扫描响应识别服务 UUID，并观察两个资源统计周期。

## BLE 回执 ACK 与三次重发（2026-12-21，待编译与实机验证）

- `od2_ble_protocol.c` 为每个命令回执保留 `request_id`、`message_id`、`result` 与错误码，初始发送后在 50 ms 间隔检查 ACK，最多重发 3 次。
- Adapter 返回同 `request_id` 和 `message_id` 的 RESPONSE ACK 后立即清除待重发项，旧回执 ACK 不会误清新回执。
- 新增 8 项待确认状态，预计增加约 1.3 KiB 静态 RAM，不增加队列深度，不提高协议任务 8 KiB 栈。
- 验证情况：仅完成源码与 `git diff --check`，未执行固件编译、烧录或设备运行；待实机检查 ACK 断包重发、堆与任务栈高水位。

## BLE 状态全量分频、增量与全量优先（2026-12-22，实机验证通过）

- od2_ble_protocol.c 将周期全量调整为 3000 ms；单一状态变化按 200 ms 去重后只编码变化字段，增量携带 base_state_seq，基于最近一次全量快照计算。
- 全量状态继续携带 LegacyObject 与全部原生字段；单个全量消息的分片之间间隔 100 ms，发送锁覆盖整条消息，增量不会插入同一条全量消息的分片之间。
- 状态变化进入现有 sys_notify 队列，全量发送完成后才处理，因此全量优先；全量期间发生的变化会对比最新快照后发送，最终状态不丢失。
- 首帧订阅、连接恢复和 GET_STATE 仍立即发送完整状态；未变化时不产生增量。
- 验证情况：固件已完成构建烧录；真机全功能烟测 33 项全部通过。串口记录显示稳定期全量间隔约 3000 ms，运动增量约 210 ms，全量分片间隔约 101 ms；全量 seq=91 后立即出现增量 seq=92。
- 证据日志：D:\Code\novos-adapter-desk-c\logs\tests\2026-12-22-full-smoke\serial-preflight-actions.log。
- 遗留风险：adapter 当前 2 s 空闲新鲜度诊断会把 3 s 全量周期标记为 state_report_delayed，不影响 state_ready，阈值是否调整待确认。
- 联合录屏：adapter 与固件 33/33 全功能烟测通过，视频位于 D:\Code\novos-adapter-desk-c\logs\tests\2026-12-22-full-smoke\od2-full-smoke.webm。

## 压力膜基线独立更新与桌面故障码锁存修复（2026-12-23，待编译与实机验证）

- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：`prv_calibration_feedback_is_valid()` 移除桌面控制器故障码判断，压力膜自动/手动空载校准只依赖键盘反馈在线且无故障；`prv_calibrate_stationary()` 在桌面故障期间继续校准时打印一次 `Pressure calibration continues during desk fault code=...`。
- `applications/od2_desk_service/src/od2_desk_service.c`：`consume_feedback()` 收到正常 `0x01` 高度帧时解除锁存故障并打印 `Desk fault cleared by height status previous=0x..`；同一故障只在首次出现或错误码变化时发送急停，避免每秒调用 `stop_and_discard_rx()` 清空 RX 丢弃高度帧。
- `applications/od2_serial_protocol/src/od2_serial_protocol.c`：D2 状态 payload 从 58 字节扩展到 59 字节，偏移 58 上报 `desk_error_code`（`0` 无故障，`0x0E`/`0x0F` 为 H01），帧上限从 64 字节调整为 65 字节；故障码变化时打印 `State frame desk fault code updated code=0x..`。
- `od_studio` 同步扩展 D2 解析与显示：桌面端 `od2_state.py`、`od2_protocol.py`、`od2_commands.py`、`od2_session.py`、`ui/panels/telemetry.py` 和网页版 `prototypes/desk_html_studio/src/domain/protocol.js`、`domain/commands.js`、`services/session.js`、`ui/components/telemetry.js` 增加 `desk_error_code` 解析、`desk_fault` 遥测字段（H01 显示为 `H01 工作制保护` 或 `H01 过热保护`）及红色故障高亮；旧 39/43/54/58 字节状态帧继续兼容。
- 文档：`docs/protocol/od2_binary_protocol_v2.zh.md`、`applications/od2_serial_protocol/README.md`、`docs/压力膜/防撞逻辑说明.md` 以及 `od_studio` 协议文档已同步更新。
- 验证情况：仅完成源码与语法检查，未执行固件编译、烧录、上位机 pytest 或设备运行。
- 遗留事项：协议帧长变为 65 字节，旧版上位机/网页解析 59 字节状态帧会拒绝，需要与更新后的 `od_studio` 配套使用；实测确认 H01 上报及故障恢复后基线自动更新。

## 压力膜触发阈值钳位调整（2026-12-23，待编译与实机验证）

- `applications/od2_pressure_guard/src/od2_pressure_guard.c`：新增 `PRESSURE_FILM_TRIGGER_LIMIT_MIN_RAW=5`、`PRESSURE_FILM_TRIGGER_LIMIT_MAX_RAW=4085`；`prv_obstacle_channel_mask()` 改为按单路 `baseline ± delta` 后钳位到 5..4085，再以 `filtered < lower || filtered > upper` 判定越限；新增 `prv_trigger_limit_clamp()`、`prv_channel_over_limit()` 及钳位限频日志 `Pressure trigger limit clamped channel=.. baseline=.. delta=.. raw_lower=.. raw_upper=.. lower=.. upper=.. filtered=.. over_limit=..`。
- `od_studio` 桌面端 `od2_protocol.py`、CSV/HTML 波形报告模板，网页端 `commands.js`、`csv-report.js` 与固件仓 `index.html` 同步改为 5..4085 钳位；更新 `tests/test_od2_protocol.py` 与上位机/固件协议说明文档。
- 预期影响：阈值落出 ADC 量程时不再钳到 0/4095，到达 0/4095 饱和边界可以越限触发；但空载基准接近 4095 时上限会被钳到 4085，未受压 4086..4095 可能满足 `filtered > upper`，需实机确认是否误触发。
- 验证情况：仅完成源码审阅与 `git diff --check`，未执行固件编译、烧录或实机验证。
