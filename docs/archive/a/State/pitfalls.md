## 进度停滞看门狗 200ms 启动宽限误杀小桌板静摩擦挣扎期（2026-12-24，已修复并实机验证）

- 现象：小桌板起步后位移不足 0.1mm 即被 `Speed-loop progress stall` 判受阻（0x100A）杀停，档位/随动频繁失败；同位置重试有时成功，成败只差几十毫秒或 1.5 个编码器 tick。
- 原因（直接证据）：电机突破静摩擦需 130~200ms（Iq 爬到约 -300~-390mA，速度仅 0.1~2rpm），而 `PROGRESS_STALL_START_GRACE_MS=200ms` 从速度环激活起算（模式切换握手 150~175ms 期间进度跟踪被重置，`od2_m0603_link.c` 非速度环分支 `reset_progress_tracking`），裕量 0~70ms，再叠加 20~50ms 反馈帧处理延迟；`motorlog` 帧数据显示被杀案例中一个位置帧已推进 0.12mm 超 0.05mm 阈值但未被及时采用，另一个推进 0.045mm 差 1.5 tick。
- 解决：`PROGRESS_STALL_START_GRACE_MS` 200ms → 400ms，仅放宽"未观察到有效推进"的启动阶段；推进确认后的确认窗（120ms 普通 / 300ms 近目标 / 700ms 随动）不变；真实硬堵转仍由母线判据 500ms 兜底，无保护空窗。
- 证据：`log_20261224173058.log` 三例外伸起步帧级对比（两杀一成，物理过程一致，成败差 20~35ms）；修复后 `log_20261224175858.log` 全程 0 次进度停滞判死、20+ 次 `Gear completed`。
- 当前状态：已修复并实机验证。
- 遗留风险：400ms 仍接近重载/低温下静摩擦解脱时间的两倍裕量边界，若负载显著增加（桌面线缆拖拽等）仍可能误判，需观察；机械侧降低静摩擦（导轨润滑/异物）可进一步拉开裕量。

## 直连 BLE 连接后未停止广播导致并发连接覆盖当前连接（2026-12-24，已修复并实机验证）

- 现象：旧 Novi 正在通过 BLE 控制档位时，另一中心设备接入；随后电脑侧 `gear_run` 写请求返回 `WRITE_NOT_PERMITTED`，Adapter 撤销链路，界面显示蓝牙断开。
- 原因（直接证据）：`gap_event()` 在 `BLE_GAP_EVENT_CONNECT` 成功分支没有停止 `BLE_ADV_INSTANCE` 可连接广播，且 NimBLE 最大连接数配置为 3；任何新连接都会覆盖全局 `s_connection`，后续原连接的 GATT 请求因 `connection != s_connection` 被拒绝。补充实机验证时发现，资源统计和 MTU 轮询复用 `s_unpair_event`，其 `IDLE` 分支无条件调用 `start_advertising()`，会在已连接状态下周期性重开广播。
- 解决：连接成功时停止直连广播；已有活动连接时终止新连接且不覆盖 `s_connection`；断开事件仅在当前活动连接释放后恢复广播；`start_advertising()` 入口禁止在清理配对或已有活动连接时启动广播；解绑清理路径继续在静默窗口结束后恢复广播。
- 证据：`applications/od2_ble/src/od2_ble.c` 的 `gap_event()` 与 `request_access()`；设备日志显示两个连接并存后，旧连接收到 `WRITE_NOT_PERMITTED`。
- 当前状态：已解决并完成实机验证。串口确认连接后停止广播、断开和解绑后恢复广播；Windows BLE 扫描确认连接期间目标广播命中为 0，断开及解绑后重新发现目标；重新连接后目标广播再次消失。
- 遗留风险：手控器 SW5 长按解绑尚未单独按键实测；其与 Novi 解绑共用同一固件解绑状态机。

## Adapter 当前档位缺失且 active 观察值不变化（2026-12-22，已修复并实机验证）

- 现象：Adapter `desk.height/current_gear` 不更新；上层观察 `desk.gear/active` 长期为 false。
- 原因（直接代码证据）：固件根状态只包含 `gear_sequence_active`、`gear_action.gear` 等字段，`fill_native_desk()` 也没有设置 `desk.current_gear`；此前实机日志已经存在 `gear_sequence_active=true→false`，Adapter 映射代码及单元测试也包含 `gear_sequence_active→desk.gear/active`。
- 解决：`od2_ble_protocol.c` 新增根字段 `keyboard_gear=control.gear_action.gear`，并在原生档位状态中编码为 `desk.current_gear`；Adapter 新增连续 false→true→false 与 current_gear 0→3 的属性回归，产品映射语义不变。
- 证据：档位 2 冒烟日志中，动作期间 `keyboard_gear=2`、`gear_sequence_active=true`，完成状态为 `keyboard_gear=2`、`gear_sequence_active=false`；Adapter 属性回归通过；完整冒烟正常项 `adapter.gear_run_state` 的 detail 同时记录 active_seen/current_seen。
- 当前状态：固件已构建烧录，整机录屏冒烟 33/33 通过；专项短行程通过并恢复测试前档位 1 数据。
- 遗留风险：上层客户端若在动作完成后才查询 active，应显示 false；需用本次 Adapter 构建确认实际 UI 订阅收到动作期间 true，否则继续排查客户端缓存。

## 档位升降导致小桌板无差别移动且阶段间等待完整停稳（2026-12-22，已修改待验证）

- 现象：随动关闭时运行档位，小桌板总是先去该档位保存的位置；各阶段等待上一轴完整终态才发出下一轴命令，短途调高也会移动小桌板，且没有末端重叠。
- 原因（直接代码证据）：`od2_control.c::start_gear()` 直接下发 `s_gear_keyboard_mm`，`tick_gear()` 只在键盘到位后发送桌面目标，桌面到位直接进入完成，已有 `GEAR_KEYBOARD_LAST` 未使用。
- 解决：新增一轮档位独立的判断结果和运动进度。运动前按当前桌高与目标高度绝对差及 `keyboard_follow_height_delta_mm` 决定是否收回，严格大于才普通定位到 0 mm，再前往本轮新档位保存的小桌板目标；通过连续有效位置样本估计两轴预计剩余时间，在 200 ms 窗口内提前启动下一轴。桌面先到位时等待小桌板确认 0 mm 后伸出，故障与遇阻继续停车并终止本轮。
- 证据：`od2_control.c::start_gear()`、`clear_gear_motion_state()`、`track_gear_velocity()`、`estimate_gear_time_to_target_ms()`、`tick_gear()`；普通位置入口仍经 `send_keyboard_target()` 调用 `OD2_CMD_KEYBOARD_POSITION`。
- 当前状态：源码与文档已修改，`git diff --check` 通过；未编译、烧录或实机验证。
- 遗留风险：预测窗口和反馈新鲜度上限需实机标定；不同桌面与高转速小桌板组合可能提前触发较远，或速度变化导致预测偏差，最终由位置反馈和保守等待条件兜底。

## 命令与动作终态等待周期状态导致收敛延迟（2026-12-21，已修改待验证）

- 现象：命令受理结果跨过控制任务后处理、状态刷新和 NVS 持久化才发送；动作完成虽有即时终态事件，但 BLE 只等 500 ms 周期状态回显，adapter 只能下一帧确认。
- 原因（直接代码证据）：`execute_command()` 在 `publish_result()` 前执行接管、旧操作收尾、快照刷新和持久化；`operation_outcome_callback()` 发送事件后未发送状态；电流环模式确认窗口为 350 ms。
- 解决：控制层在准入和异步提交后立即回执，后处理移到回执后；BLE 终态回调立即补发全量状态；电流环确认缩短为 200 ms。
- 证据：`od2_control.c::execute_command()`、`od2_ble_protocol.c::operation_outcome_callback()`、`drv_m0603b223_motor.c` 中 `CURRENT_MODE_CONFIRM_TIMEOUT_MS`。
- 状态：源码和文档已修改，`git diff --check` 通过；未编译、烧录或实机验证。
- 遗留风险：控制回执和硬件任务可能并行启动，不提供“OS 收到 ACK 后电机才允许启动”的分布式顺序保证；200 ms 模式确认需要实机覆盖蓝牙、总线及反馈抖动。

## OS 行程控制到 0 mm 误进入 GPIO41 限位确认（2026-12-21，已修改待验证）

- 现象：OS 通过 `desk.keyboard/position_mm=0` 下发普通行程目标时，小桌板到达 0 mm 附近可能进入 `MOTOR_HOMING_LIMIT_SETTLING` 并要求 GPIO41 确认，表现接近回零校准。
- 原因（直接代码证据）：`applications/od2_keyboard/src/od2_keyboard.c` 的 `od2_keyboard_set_target_mm()` 经驱动注册表进入 `main/od2_m0603_driver_adapter.c`、`od2_m0603_link_set_target_mm()` 和 `drv_m0603b223_motor_set_target()`；旧实现使用 `.seek_retract_limit = target_um == 0`，使所有 0 mm 普通目标与专用寻限位请求混用同一完成条件。
- 解决：`drv_m0603b223_motor_set_target()` 固定 `.seek_retract_limit = false`，普通 0 mm 目标按原有 ±1 mm 容差和 200 ms 停稳完成；上电自动回零、显式 HOME、失败恢复和随动直接调用 `drv_m0603b223_motor_set_motion()` 时显式传入的专用值均不改动。
- 证据：`desired_speed()`、`target_within_tolerance()`、`drv_m0603b223_motor_start_homing()` 与 `od2_m0603_link.c::execute_command()` 的调用分支；普通位置目标只经 `drv_m0603b223_motor_set_target()`，随动经 `prv_execute_motion()` 透传 `seek_retract_limit`。
- 状态：源码与文档已修改，`git diff --check` 通过；未编译、未烧录、未实机验证。
- 遗留风险：若实机在普通 0 mm 定位中存在越过零点、容差停稳后位置为负或上层 1 s 无运动超时，需结合日志确认现有下限/完成判据是否还需单独调整；本次未改这些策略。

## 小桌板母线防撞触发偏晚（2026-12-21，已按方案 A 修改待验证）

- 现象：`log_20261221181432.log` 与配套 CSV 中，母线电流越过阈值到红线/停车有约 47～114 ms 延迟，每次日志 `bus_raw` 均为第 3 个连续超阈值新鲜母线样本。
- 原因（直接代码证据）：`od2_m0603_link.c` 的 `detect_bus_stall()` 要求 `BUS_STALL_CONFIRM_SAMPLES = 3U` 个连续新鲜母线样本；速度环次反馈槽在 Iq 与母线间交替，本日志实测新鲜母线样本间隔约 41～57 ms，3 样本确认需约 80～114 ms。
- 解决：按用户确认的方案 A 将 `BUS_STALL_CONFIRM_SAMPLES` 由 `3U` 改为 `2U`，并在 `Bus stall detected` 日志增加 `confirm_samples` 字段；同步 README 与防撞说明文档。
- 证据：CSV 中 8 次触发前序列分别为 1411→1635→2053（阈值 1400）、1416→1579→1574、1548→1599→1559、1085→1069→1248（阈值 1000）、1100→1396→1492、1024→1156→1227、845→1044→1370（阈值 800）、1115→1487→1579；日志 `bus_raw` 均等于序列最后一个值。
- 状态：源码与文档已修改，未编译、烧录、实机验证。
- 遗留风险：改为 2 样本后，18:15:16 的 1090→1171 两个连续超阈值样本（阈值 1000，随后回落 947）会触发一次停车；需实机确认该误触发是否可接受，必要时再增加过滤条件。

## 压力膜反馈网络跨任务负时间戳导致越限基准不收敛（2026-12-21，已修改待实机验证）

- 现象：`log_20261221145632.log` 中 23 次 `Pressure feedback invalid` 全部为 `keyboard_online=1 keyboard_fault=0`，`keyboard_age_ms=-1`（22 次）或 `-2`（1 次）；`converge_ready=1` 全程 0 次，`idle_elapsed_ms` 最大 4927 ms 随后被清零；B 路基准 948/2284 等值越限期间长时间不更新，`raw_b` 回到 delta 内后立即提交。
- 原因（代码直接证据）：控制任务 `od2_control.c:1083` 取 `now_ms` 后读取小桌板快照，而 `m0603_link` 任务在 `od2_m0603_link.c:147` 用独立时刻写 `sampled_ms`，两者可相差 1~2 ms；`od2_pressure_guard.c:272/533` 用无符号减法 `now_ms - keyboard->sampled_ms <= 500`，负差被当成约 42 亿 ms，误判反馈失效，同时清零静止计时并重置候选。
- 解决：`prv_keyboard_feedback_is_fresh()` 与 `prv_calibration_feedback_is_valid()` 改为带符号差值，`age_ms < 0` 按 0 年龄处理（另一任务刚刷新），超过 500 ms 或状态不合法仍判失效；诊断日志暂保留。
- 证据：`log_20261221145632.log` 第 29 行 `keyboard_age_ms=-1 now_ms=5579 keyboard_sampled_ms=5580`、第 3210 行 `keyboard_age_ms=-2 now_ms=84543 keyboard_sampled_ms=84545`、第 3775 行 `idle_elapsed_ms=4927 converge_ready=0 allow_b=0`；同日志 `Pressure auto calibration gated` 47 次，`converge_ready=1` 0 次。
- 状态：源码已修改，未编译、烧录、实机验证。
- 遗留风险：同一 `m0603_link` 快照字段（如 `position_sampled_ms`、`velocity_sampled_ms`）若在其他模块也存在无符号年龄比较，需后续排查；诊断 INFO 日志验证通过后应降级或移除。

## 压力膜越限后 B 路基准长期不收敛（2026-12-21，诊断日志已加待验证）

- 现象：日志 `log_20261221115713.log` 中 `t=1402768` B 路基线由 1736 更新为 962 后，`raw_b` 回到约 2300 持续越限（delta=800），直到 `t=1423089`（约 20.3 s）才更新为 1249；同期 A 路基准约每 142 ms 提交一次，但出现 18 次约 280 ms 的翻倍间隔。
- 代码直接证据：B 路偏差超过 delta 后 `automatic_allowed_b` 需 `converge_ready` 才允许提交，`converge_ready` 要求 `stationary_idle_valid` 连续保持满 5 s（`od2_pressure_guard.c:566-574`）；任何一次 `prv_calibration_is_stationary()` 或 `prv_calibration_feedback_is_valid()` 失败都会清零计时并重置候选（`:538-561`）。
- 推测性原因：控制任务在 `od2_control.c:1083` 取 `now_ms` 后读取小桌板快照，而 `keyboard->sampled_ms` 由 `m0603_link` 任务独立取时写入（`od2_m0603_link.c:147`）；压力组件用无符号减法 `view->now_ms - keyboard->sampled_ms <= 500`（`:270`、`:533`），若快照刷新晚于控制任务取时几毫秒会产生未来时间戳并下溢失效，导致静止计时频繁被清零、5 s 永远凑不满。
- 解决（本次仅加诊断）：在 `prv_calibrate_stationary()` 静止失败/反馈失效处新增限频 1 s 的 INFO 日志输出 desk/keyboard 各判定条件及带符号 `desk_age_ms`/`keyboard_age_ms`；越限门控日志提升为 INFO 并扩展静止计时、候选计数与极差；窗口极差重置日志提升为 INFO。
- 证据：`log_20261221115713.log` 第 35469 行起 `base_b=962` 持续到第 35907 行；CSV 重建 B 路样本窗口极差在 1403030 后基本不超 256，无法单独解释整段 20 s。
- 状态：诊断日志源码已修改，未编译、烧录、实机验证。
- 遗留风险：若日志确认 `keyboard_age_ms` 为负或 `keyboard_sampled_ms > now_ms`，需随后修复时间戳比较并实机复测 5 s 收敛；诊断日志稳定后应降级或移除。

## 压力膜 B 路在大行程外伸/回零约 114～117 mm 触发 mask=2 保护（2026-12-21，实机自测发现，待排查）

- 现象：COM5 自测中多次在小桌板外伸约 114～117 mm 时打印 `Pressure protection triggered mask=2 stop_both=0 ascending=0`，小桌板被压力保护停车；D2 `KEYBOARD_POSITION 185.5` 在 114.7 mm 被中断，`desk gear run 2` 在 117.3 mm 被中断；从 185.5 mm 回零途中也触发 mask=2，压力保护取消回零导致 `Homing failed: cancelled by stop; motor disabled pending GPIO41`，随后 `Pressure protection failed: tray stop timeout`，需重启恢复。
- 证据：phase2 日志外伸到 114.7 mm 时 `raw_b` 由 2552 降至 1086，`base_b=2460`、`delta=800`；phase3 gear 2 启动前 `base_b=2452`，117.3 mm 处触发 mask=2；重启后 0 mm 处 `base_b≈2428～2543`。先移动到 80 mm 让自动基准适应到 `base_b≈2036` 后，再从 80 mm 发 185.5 mm 目标可正常到达并 `Current loop restored`（87 ms）。
- 状态：未修改代码；待硬件/结构排查 B 路压力膜受力、线束或 ADC 通道，并决定是否调整空载基准/保护逻辑。
- 遗留风险：B 路误触发会中断定位、档位与回零；回零途中被压力保护取消会进入失能等待 GPIO41，需重启或手动推至限位恢复。

## keyboard 0 回零完成未输出 Keyboard operation complete 疑似与 1 s 无运动超时竞态（2026-12-21，自测发现，待确认）

- 现象：3 次 `keyboard 0` 回零均打印 `Position zeroed at GPIO41 limit`、`Mechanical origin confirmed`、`Homing complete` 切环和 `Current loop restored`（模式确认 102～120 ms），状态 `origin=1 position=0.0mm`，但 25～30 s 内未出现 `od2_control: Keyboard operation complete target_mm=0.000`。
- 代码证据：`begin_limit_settle()` 调用的 `stop_motion_safely()` 清 `motion.moving=false`，限位停稳及切环期间驱动快照 `moving=false`；`service_keyboard_operation()` 在 `saw_motion && now_ms - last_motion_ms >= 1000U` 时直接 `finish_operation(... OD2_ERROR_POSITION_NOT_REACHED)` 且不打印日志。本次 `Position zeroed` 到 `Current loop restored` 约 1.10～1.11 s 超过 1 s；`log_20261218202646.log` 同区间约 0.87 s 时能打印完成日志。
- 状态：未修改代码；待确认是否需要在回零停稳/切环期间不计入 1 s 无运动超时，并核对 adapter/BLE 侧 `keyboard 0` 终态是否被误报为位置未达。
- 遗留风险：机械回零正常，但控制层终态可能对外失败，影响档位回零阶段或客户端重试逻辑。

## CMake MATCHALL 含分号导致 Mesh 地址补丁校验误判（2026-12-21，已修改待构建验证）

- 现象：Ninja 报 `rebuilding 'build.ninja': subcommand failed`，构建目录中的 `adapter.c` 仍是旧版本；CMake 尚未生成新配置就退出。
- 原因（直接代码证据）：`od2_mesh_mtu_fix.cmake` 将带末尾 `;` 的 `adv_params.own_addr_type = BLE_OWN_ADDR_PUBLIC;` 作为 `string(REGEX MATCHALL)` 的结果保存；CMake 把匹配文本末尾分号当列表分隔符，使一个匹配变成两个列表项，`list(LENGTH)` 得到 `2` 并触发 `FATAL_ERROR`。
- 解决：改为对完整原始赋值块执行 `string(FIND)` 存在性检查，再用 `string(REPLACE)` 精确替换，不再把含分号的匹配结果当列表计数。
- 证据：隔离 CMake 4.0.3 复现原逻辑得到错误的 `ext_own_count=2`；修复后核验 `ext_own_offset=47387`、`ble_ext_offset=55976`、`remaining_ext_offset=-1`、`random_assignments=2`，三个原有匹配块均唯一命中且两处随机地址替换生效。
- 状态：CMake 补丁已修改并通过隔离表达式验证，尚未由用户重新执行项目配置、编译和实机验证。
- 遗留风险：后续若升级 ESP-IDF，仍需重新核验精确文本匹配；本次修复只解除配置阶段的错误，固件 C 编译和运行结果以用户重新构建为准。

## 直连与 Mesh 共用公共广播地址造成入口身份冲突风险（2026-12-21，已修改待验证）

- 现象：直连和 Mesh 使用不同广播名称时，两条广播仍可能携带同一个公共蓝牙地址；Windows 按地址建立连接后可能选中 Mesh PB-GATT/Proxy 服务入口，直连操作随后出现身份读取失败或回连对象混淆。
- 原因（直接代码证据）：`start_advertising()` 原先通过 `ble_hs_id_infer_auto()` 推断地址，空随机身份时得到公共地址；ESP-IDF 6.0.1 的 Mesh `adapter.c` 在 `bt_le_ext_adv_start()` 中固定设置 `BLE_OWN_ADDR_PUBLIC`，`bt_mesh_ble_ext_adv_start()` 零初始化也落到公共地址。
- 解决：直连广播显式固定 `BLE_OWN_ADDR_PUBLIC`；Mesh 启动前从 NVS `od2_ble/mesh_addr` 读取工厂随机静态地址并通过 `ble_hs_id_set_rnd()` 设置随机身份；构建补丁把 Mesh 两个扩展广播入口统一改为 `BLE_OWN_ADDR_RANDOM`。地址缺失或非法时仅关闭 Mesh。
- 证据：`applications/od2_ble/src/od2_ble.c` 的 `start_advertising()`、`prv_start_mesh()`，`applications/od2_ble/src/od2_ble_mesh_address.c` 的地址校验与 NVS 读写，`cmake/od2_mesh_mtu_fix.cmake` 对 `adapter.c` 地址类型的替换及 `docs/Mesh静态随机地址分配表.xlsx` 工厂台账约定。
- 状态：源码与文档已修改；Excel 已重开核对并通过重复值提示测试；固件尚未编译、烧录或实机验证。
- 遗留风险：随机静态地址本身不会自动保证全局唯一，必须由工厂分配台账去重；升级设备若 NVS 未写入地址，Mesh 不会启动但直连仍可用；需实机验证直连并行连接、PB-GATT 配网、Proxy 连接和掉电重启地址不变。

## 档位成功后取消被拒绝导致客户端保留停止目标（2026-12-17，已修改待验证）

- 现象：档位动作已成功并回到空闲后，adapter 对同一 `action_id` 的延迟取消持续收到 `ESP_ERR_INVALID_STATE`；客户端随后把桌面和小桌板锁存在停止未确认状态。
- 原因：`cancel_gear_request()` 只接受当前活动档位，档位完成后直接返回拒绝，没有区分“同一动作已经正常结束”和“无关或无效动作”。
- 解决：无活动档位时，若请求标识匹配最近终态档位且结果不是 `IDLE`，返回 `ESP_OK` 并记录 `Gear cancel already satisfied`；不改变档位状态，也不再次结束原动作。其他取消仍拒绝。
- 证据：设备日志中 `Gear completed` 后出现相同 `action_id` 的 `Gear cancel ignored`；当前控制层无活动档位且 `gear_action.status=succeeded`。
- 状态：源码已修改，待编译、烧录和客户端恢复流程验证。
- 遗留风险：该处理只覆盖固件当前保留的最近一个终态档位；若已被更晚档位覆盖，旧标识取消仍会被拒绝。客户端跨断线或换 boot 的旧资源锁清理仍需独立保证。
## 回零中 STOP 被升级为回零失败并锁死适配器动作（2026-12-18，已修改待验证）

- 现象：位置 0 被固件转换为物理回零，用户取消后出现 `OD2_OPERATION_SUPERSEDED`、小桌板位置 `-1`、故障锁存，适配器随后长期等待有效位置无法释放运动资源。
- 原因：`od2_keyboard_handle()` 将位置 0 转成 HOME；回零活跃时 `drv_m0603b223_motor_stop()` 调用 `fail_homing("cancelled by stop")`，清原点并锁存故障。控制层又在命令受理前结束旧操作，正常取消借用 `ESP_ERR_INVALID_STATE`。
- 解决：设备在 `HOMING` 期间拒绝所有控制命令并返回 `HOMING_IN_PROGRESS`；位置 0 走普通定位；回零失败以 `HOMING_FAILED` 同步；仅在命令成功后 supersede 旧操作；补齐 STOP、相同目标、相同档位和相同配置值的幂等路径。
- 证据：`od2_keyboard_is_homing()`、`od2_keyboard_handle()`、`execute_command()`、BLE `result_callback()`；事故动作 `41884746-9fc4-4973-8c69-0cf77f74c5a4` 的时序与修复前代码逐项一致。
- 当前状态：源码和文档已修改；ESP-IDF 6.0.1 完整构建通过，尚未烧录或实机验证。
- 遗留风险：适配器仍需完成去策略与完整状态同步；设备侧所有自动流程命令的幂等需在后续回归中覆盖。

## 手动推拉到 GPIO41 限位后位置未立即清零（2026-12-18，已修改待用户编译验证）

- 现象：手动推拉小桌板（电流环助力）到达内限位、触发 GPIO41 后，逻辑位置仍保留原值或未重新锚定原点，位置显示不是 0 mm；当时自动 0 mm 内收也需等待停稳样本确认后才清零。
- 原因（直接代码证据）：`drivers/od2_m0603/drv_m0603b223_motor.c` 的 `process_current_assist()` 在 `limit_stable_active` 分支只清零助力电流，不更新 `origin_ticks` 和 `position_um`；正常内收依赖 `begin_limit_settle()` 后累计 5 个停稳样本再经 `confirm_origin()` 才把位置置 0，去抖确认触发时刻没有立即清零逻辑。
- 解决：新增 `prv_zero_position_at_limit()`，使用 `prv_limit_confirmed()` 的去抖结果，在原点已建立且位置反馈新鲜时立即执行 `origin_ticks = raw_ticks`、`position_um = 0`；以 `limit_zero_latched` 做触发边沿锁存，限位释放后重新武装；在 `drv_m0603b223_motor_poll()` 的 `sample_limit()` 后调用。原点未建立时仍由 `confirm_origin()` 在停稳确认后建立零点。
- 证据：`drv_m0603b223_motor.c` 的 `sample_limit()`、`prv_limit_confirmed()`、`process_current_assist()`、`confirm_origin()` 及 `drv_m0603b223_motor_poll()` 调用顺序。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：立即清零后逻辑位置会跳变为 0，若触发限位时仍有未完成速度环目标，后续由现有 `begin_limit_settle()` 接管；需实机确认手动推拉、自动内收、重新回零及向外脱离限位时不会重复误清零。

## 问题28：M0603 遇阻仍依赖 Iq 电流判据
- 现象：2026-12-18 首次改造后，`link_task()` 仍同时调用 `detect_iq_jump()` 和 `detect_iq_absolute_stall()`，遇阻控制仍受 Iq 阈值、速度条件和 Iq 样本有效性影响。
- 原因：上一版保留 Iq 作为兜底，但实测表明正常运动母线基线低且稳，Iq 绝对阈值信噪比低，且堵转锁存后 Iq 不再更新。
- 解决：移除全部 Iq 遇阻判据及对应跟踪状态，遇阻只保留母线电流判据、位置进度看门狗和电机 0x08 故障位；Iq 仅保留遥测、配置和协议兼容。
- 证据：`drivers/od2_m0603/od2_m0603_link.c` 的 `link_task()`、`detect_bus_stall()`、`update_outward_stall()`、`update_generic_speed_loop_stall()`、`update_speed_loop_progress_stall()`。
- 状态：源码与文档已修改，待编译烧录和实机验证。
- 遗留风险：移除 Iq 突变快速通道后，硬撞击响应依赖母线和位置看门狗，需实机确认响应时间；`keyboard stall-current`/`stall-level` 已在后续四档改动中改为写母线阈值；Iq 冻结旧值仍会显示在上位机图表，尚未修复。

## 问题27：M0603 遇阻判据过度依赖 Iq 阈值与锁存后 Iq 冻结
- 现象：2026-12-18 实测中正常运动母线基线低且稳定，有阻力时母线升至 2000～3400 raw；Iq 阈值 6144 raw 仅为正常外伸基线约 1.8 倍，且 4 次锁存中 2 次触发时 Iq 低于阈值、依赖位置进度看门狗。堵转停车切电流环后不再请求 Iq，状态帧继续上报旧值，CSV/HTML 中 Iq 出现 4.5～7.5 s 恒定假平台，而母线持续刷新。
- 原因：现有绝对 Iq 判据还要求速度下降/接近停转，对慢速受阻响应受速度条件牵制；电流环反馈槽轮流请求位置/母线，不请求 Iq，上位机和导出文件未按 `iq_current_valid` 过滤。
- 解决：本次新增外伸与收回双向母线电流遇阻主判据，连续 3 个新鲜母线样本超阈值即止停，不依赖速度变化；Iq 突变、Iq 绝对值和位置进度看门狗保留兜底。
- 证据：`od2_m0603_link.c` 的 `detect_iq_absolute_stall()`、`detect_bus_stall()`、`update_outward_stall()`、`update_generic_speed_loop_stall()`；`drv_m0603b223_motor.c` 的 `next_control_secondary_feedback_type()`；`data_20261218120323.csv` 第 5～575 行及 4 段碰撞锁存区间 Iq 仅 1 个不同值。
- 状态：源码与文档已修改，待编译烧录和实机验证。
- 遗留风险：母线完全堵死回落时需位置看门狗兜底；回零不参与母线判据；Iq 冻结旧值仍通过状态帧和上位机图表显示，尚未修复；母线阈值已改为四档 1000/1400/1800/2200 raw（默认二档 1400 raw），仍需实机标定最终值。

## D2 状态帧偏移 25 恒为 0 导致上位机母线电流无波形（2026-12-17，已修改待用户编译验证）

- 现象：od_studio 桌面版和 Web 原型电流图只有 Iq 曲线，母线电流恒为 0；BLE 已有母线电流 mA 字段。
- 原因（直接代码证据）：`applications/od2_serial_protocol/src/od2_serial_protocol.c` 的 `publish_state()` 固定向偏移 25 写 0；`applications/od2_contracts/include/od2_contracts.h` 的 `od2_keyboard_snapshot_t` 没有母线原始值字段，`main/od2_m0603_driver_adapter.c` 的 `prv_get_snapshot()` 未复制驱动快照已有的 `bus_current_raw`；而 od_studio 两处 `protocol.py`/`protocol.js` 早已把偏移 25 解码为 `keyboard_bus_raw`。
- 解决：状态帧保持 58 字节 payload / 64 字节帧，复用偏移 25 为 `kb_bus_raw`；契约快照新增 `int16_t bus_current_raw` 并在 adapter 透传；`publish_state()` 输出原始值并在首次非零打印 `State frame bus current online raw=%d`；固件根目录 `index.html` 同步按母线解析并叠加绘制，页面日志首次非零打印 `Bus current telemetry raw=...`；固件/上位机协议文档与串口协议 README 同步；od_studio 测试补充有符号 i16 偏移 25 回归断言。
- 证据：`od2_serial_protocol.c:217-226`、`od2_contracts.h:279-281`、`od2_m0603_driver_adapter.c:141-145`、`index.html` 的 `decodeState()`/`applyState()`/`drawCurrent()`、`od_studio/src/embedded_studio/domain/od2_protocol.py:278-308`。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：偏移 25 原为后续 Iq 突变防撞的 `kb_iq_delta_raw` 预留，复用后该功能需另选字段；母线 raw 在 250 ms 反馈超时后保持最后值且状态帧无独立有效位；状态帧已恰好 64 字节，后续新增字段需复用现有字段或同步调整两端帧长上限。

## 跟随调桌回收小桌板时压力膜受力变化误触发遇阻回退（2026-12-17，已修改待用户编译验证）

- 现象：跟随模式开启后调整桌高，小桌板向零点回收过程中可能因压力膜在不同位置受力不同而误触发压力保护，桌面与小桌板运动时进一步下发原生遇阻回退（`0x68`）。
- 原因（直接代码证据）：`applications/od2_pressure_guard/src/od2_pressure_guard.c` 的 `od2_pressure_guard_tick()` 在 `IDLE` 阶段只要连续 3 帧越限且 `tray_moving || stop_both` 成立就进入保护事务；`stop_both` 由桌面下降/上升且小桌板伸出超过 50 mm 判定。随动服务通过 `od2_keyboard_set_motion()` 直接驱动小桌板内收，期间压力膜保护未区分随动调桌场景，组件也没有可临时屏蔽触发的开关。
- 解决：压力保护组件新增 `od2_pressure_guard_set_protection_enabled()`，关闭时仅跳过 `prv_confirm_trigger_mask()` 屏蔽触发并清零候选，采样、滤波、遥测、日志和基准校准保持运行，已进入的保护事务继续完成；控制层新增 `prv_sync_pressure_protection()`，仅当随动开启且随动 `cycle_active` 时关闭，桌面停止且随动周期结束后恢复。短按微调等未触发随动周期的桌面运动（所有命令来源一致）不关闭压力膜保护。该开关仅内部自动联动，不改变协议与命令。
- 补充修复（跟随模式被压力接管关闭）：测试发现跟随开启时短按微调触发压力保护后跟随模式被关闭；直接原因是 `takeover_by_pressure_protection()` 无条件调用 `set_follow_flags(false)`。现已删除该调用，接管仅取消当前随动周期并重置基准，日志增加 `follow_enabled` 字段；跟随模式仅在用户主动关闭或童锁联动时退出。
- 证据：`od2_pressure_guard.c` 的 `prv_start_transaction()` 与 `od2_pressure_guard_tick()` 触发门控；`od2_follow_service.c` 的 `start_cycle()`/`complete_cycle()`/`od2_follow_service_get_status()`；`od2_control.c` 的 `control_task()` 原调度顺序为压力膜 tick 早于随动更新。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：关闭期间基准校准仍在运行，静止时可能自动更新基准；恢复后若小桌板在新位置静态读数已超 delta，静止状态下不会立即触发，依赖原有静止空闲 5 s 自动收敛或手动校准。短按微调桌高期间压力膜保持生效，桌面运动且小桌板伸出超过 50 mm 时施压仍可能触发原有遇阻回退，需实机确认该行为符合预期；同时确认随动周期结束边沿及中途关闭随动模式的恢复时机。压力接管保留跟随模式后，需实机确认保护结束且桌面稳定后随动按新基准继续生效，且无活动周期时 `cancel_follow_cycle()` 结束挂起随动请求终态的语义可接受。

## 压力膜下限出现负值且两路基线停止更新（2026-12-16，已修改待用户编译烧录验证）

- 现象：上位机压力膜 A 路下限显示 `-246`，A/B 两路基线不再更新。
- 原因（代码直接证据）：下限 `-246` 对应 `base_a=154 (delta=400)` 或 `554 (delta=800)`；`prv_commit_automatic_calibration()` 原规则拒绝饱和候选覆盖非饱和基准，导致低基准在空载恢复 `4095` 后永久无法升回；`prv_calibrate_stationary()` 用全局 `automatic_allowed` 门控两路提交，A 路越限使 B 路也被阻止；上位机 `pressure_trigger_limits()`（及 Web/`index.html`）直接输出 `baseline - delta` 未做 0 钳位。
- 解决：固件删除非饱和基准禁止被稳定 4095 候选覆盖的规则，低基准恢复时打印 `Pressure baseline recovered from low value`；越限门控改为 A/B 按通道独立判断并限频记录门控/极差重置日志；上位机桌面版、Web 原型和 `index.html` 将下限钳位到 0，并补充单测与协议/逻辑文档。
- 证据：`applications/od2_pressure_guard/src/od2_pressure_guard.c` 的 `prv_update_calibration()`、`prv_commit_automatic_calibration()`、`prv_calibrate_stationary()`；`od_studio/src/embedded_studio/domain/od2_protocol.py:475-480`；`index.html` 的 `drawPressureChannel()`。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：低基准期间若持续运动或反馈失效导致 5 s 静止空闲计时反复清零，恢复会延后；膜上长时间静止受压超过 5 s 仍会把受压读数学成基准的既有语义不变；实机需确认 `Pressure baseline updated/recovered` 日志与上位机下限显示。

## 压力膜静态 1 Hz 向下尖峰与大行程外伸误触发（2026-12-15，已实机定位，待处理）

- 现象：新压力膜空载基准为 4095 时，od_studio 60 s 波形中 A 路每隔约 1.00 s 出现一次单帧向下尖峰（滤波值下拉约 300~350 计数），B 路仅零星出现，静态未误触发二档（400）保护；开启 D2 协议做大行程外伸时，小桌板在 148~178 mm 区间反复触发 A 路压力保护（mask=1），导致 200/230 mm 目标被拦截在约 177.3 mm。
- 原因（实机日志直接证据）：在 `prv_read_pressure_channel()` 增加高位跌落沿日志（≥4000 跌至 <4000），并在 JCB35N 1 Hz 静止查询、M0603 1 Hz 模式查询发送点打印时间戳。COM9 抓取 25 s：A 路全部 15 次下拉均出现在 `Desk status query sent` 之后 **12~13 ms**，与 M0603 查询无时间关联。9600 波特率下 8 字节 UART1 帧发送约 8.3 ms，随后控制盒应答/光耦或共地负载产生瞬态跌落；16 次采样的 `min` 与 `avg` 仅差约 80 计数，证明整帧电压均偏低，而非单个 ADC 采样周期的引脚毛刺。空载信号顶在 ADC 满量程削顶区，向上波动被隐藏，仅向下跌落可见。
- 大行程外伸复测证据（2026-12-15 晚，`proto on` 下 3558 帧、0 CRC 错误）：静态和 0~150 mm 短程往复无下拉、无触发；外伸超过约 148 mm 后 A 路出现持续多帧深度下拉（最低 `raw_a=3318`、滤波 3418，跌破 4095-400=3695），共触发 8 次 `mask=1` 保护，200/230 mm 均在约 177.34 mm 被拦截（230 mm 命令本身会被固件钳位到 225 mm）；同阶段存在多次 `hand_ctrl: Key pressed key=up/down/follow` 物理按键输入并引发双轴回退。
- 无人触碰大行程复测（2026-12-15 19:38，`HandKeys=0`，两轮大行程）：确认大行程下拉与人为触碰无关——两轮 150 mm 及以下均正常无触发；外伸至约 **190~198 mm** 时 A 路出现持续 94~124 帧深度下拉（`raw_a` 最低 3166~3276），200/230 mm 均在 195.70~198.10 mm 被拦停；第一轮内收停在 196.73 mm 时 A 路仍持续低于 3400 约 20 s（3030 帧），连续拦截 200/150/100 mm 内收，直到下发 0 mm 才脱离。说明该位置存在持续物理受压或传感器/线束受挤，而非单帧电气干扰；测试后设备已恢复正常回零。
- 处理过程：先通过像素间距确认尖峰周期为 1.00 s，再新增三处低频诊断日志完成对齐；期间修复了 GCC 15 下匿名枚举与 `adc_channel_t` 比较的编译告警，编译烧录通过。
- 当前状态：根因已定位到升降桌 JCB35N 每秒状态查询引发的瞬态电源/地弹或串扰；诊断日志保留在 `od2_platform.c`、`od2_desk_service.c`、`drv_m0603b223_motor.c`。
- 遗留风险：若切换至一档（delta=200）或碰撞叠加该瞬态，存在误触发风险；大幅下拉也可能突破 A 路空载校准窗口极差 128 导致候选重置；190~198 mm 区间的持续下拉若不解除，小桌板将难以完成 200~225 mm 全行程外伸。后续硬件排查与软件抗扰方案需单独确认。
- 软件抗扰处理（2026-12-16 已修改待用户编译烧录验证）：在 `od2_platform.c` 中将每路 ADC 采样由 16 次均值改为 32 次排序去最高/最低各 4 个后取 24 点均值（局部数组 128 B 栈）；在 `od2_pressure_guard.c` 中将中值窗口由 5 帧扩为 7 帧（可剔除连续 ≤3 帧毛刺），保持 Q8 低通 α=0.5 与连续 3 帧越限确认。此前 5 帧版已实机验证 195 mm 驻留及往复 0 误触发；7 帧版预期保护延迟约 100~140 ms。该改动仅针对短脉冲尖峰，不用于掩盖 >190 mm 的持续直流下拉；原始尖峰需硬件侧排查根除。
- 低值区间死锁与回零取消风险（2026-12-15 无受压实测发现）：A 路在 >190 mm 停车无受压时仍稳定低于基准（188.7 mm 为 4095，198.8 mm 约 4030~4095，220.5 mm 约 3702~3754，213.8 mm 约 3760，B 路始终 4095 排除 ADC 基准异常）。因 `od2_pressure_guard_tick()` 在收到新位置/回零命令后先清 `REARM_TRAY_MASK`，一旦起步 `keyboard->moving=1` 且低值未恢复，会立即再次触发保护并取消回零，触发 `fail_homing` 使电机失能等待 GPIO41。固件侧已确认 GPIO16 无其他外设复用；需检查大行程段 A 路信号线/地线是否受拉、磨破或绝缘漏电，并评估保护逻辑是否需要区分内收逃离与继续外伸。

## 新压力膜满量程空载导致基准无法建立（2026-12-15，已修复待验证）

- 现象：更换新压力膜后，COM9 周期日志大部分时间为 `raw_a=4095 raw_b=4095`，旧固件 B 路长期 `base_b=-1`，无法进入有效防撞判定；A 路曾短暂建立 `base_a=4036`，但没有观察到保护触发。
- 直接证据与用户确认：平台日志 `pressure=1`、`Pressure guard started` 正常，说明采样链已运行；用户确认新膜未受压默认满量程、受压后 ADC 下降。代码上 `prv_update_calibration()` 原先拒绝饱和候选，`prv_obstacle_channel_mask()` 又要求 `calibration.ready`，两者共同导致满量程空载无法建立基准。
- 解决：稳定满量程窗口允许形成候选；首次基准可为 `4095`，已有非饱和基准则拒绝被饱和候选覆盖。保留自动基准只上调、不下调以及原有绝对偏差触发规则。
- 状态：源码与文档已修改，并已编译烧录验证空载基准和桌板伸缩。空载 A/B 均为 4095；伸缩过程中仅停止附近出现短暂下拉，未误触发、未改写基准。实际按压和碰撞阈值仍待验证。
- 遗留风险：固件无法区分新膜正常满量程空载与传感器开路、短路或接线错误造成的持续满量程，必须实测按压后 ADC 下降；三档 `200/400/800` 仍是旧暂定值，需用新膜最小碰撞偏差重新标定。桌板停止附近曾观察到 A 路原始值最大下拉 484、滤波下拉 242 和 B 路原始值下拉 92，后续标定时需区分停止瞬态与真实碰撞。
## 遇阻锁存后无法再次控制小桌板运动（2026-12-16，已修改待用户编译验证）

- 现象：小桌板外伸遇阻触发电流防撞后，继续下发位置命令（尤其是向外目标）无法运动。
- 原因（直接代码证据）：`applications/od2_keyboard/src/od2_keyboard.c` 的 `od2_keyboard_handle()` 在 `KEYBOARD_APP_OUTER_LIMIT` 状态下拒绝 `command->float_value > current.position_mm` 的目标；`drivers/od2_m0603/od2_m0603_link.c` 的 `execute_command()` 在 `outer_limit && target_mm > current_position_mm` 时直接返回，且仅 `target_mm < current_position_mm` 才清除锁存；`prv_execute_motion()` 也拒绝 `outer_limit` 下的非内收随动目标。位置改为真实值后，外伸目标会被上述判断全部拦截。
- 解决：删除上述向外/方向拒绝条件，位置目标与随动目标经驱动受理后无条件清除 `outer_limit_reached`；键盘应用补上 `OUTER_LIMIT` 向 `MOVING/READY` 的状态恢复；`AGENTS.md` 与两份 README 同步新语义（遇阻只终止当次运动，新命令可重新控制）。
- 证据：`od2_keyboard.c` 的 `od2_keyboard_handle()`/`refresh_snapshot()`，`od2_m0603_link.c` 的 `execute_command()`/`prv_execute_motion()`。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：`AGENTS.md` 原“禁止继续外伸”约束已被用户确认的新需求取代；遇阻后重新外伸再次受阻会继续走原有电流/进度判据并锁存，需实机确认不会在解除锁存瞬间发生误判或反复误停。

## 防撞锁存后手动推拉小桌板位置不上报更新（2026-12-16，已修改待用户编译验证）

- 现象：小桌板外伸遇阻触发电流防撞后，手动推拉小桌板，od_studio 桌面版与网页端位置信息不更新。
- 原因（直接代码证据）：`drivers/od2_m0603/od2_m0603_link.c` 的 `update_snapshot()` 在 `outer_limit_reached` 锁存时把 `position_mm`/`target_mm` 强制覆盖为结构上限 230 mm，`update_outward_stall()` 与 `update_speed_loop_progress_stall()` 锁存时也写入 230 mm；`applications/od2_keyboard/src/od2_keyboard.c` 的 `refresh_snapshot()` 在 `outer_limit_reached` 分支再次把 `position_mm` 覆盖为 `structural_max_mm`。驱动层电流环下仍每 20 ms 查询位置并更新 `telemetry.position_um`，但被上层覆盖；od_studio 两端只是直接显示状态帧偏移 13/17。
- 解决：删除上述两处位置/目标 230 mm 覆盖，仅保留 `outer_limit_reached` 锁存与 `fault=false`；位置使用驱动真实遥测，目标使用 `s_last_command_target_mm`（触发前最后下发目标）。锁存解除与重新控制语义已由顶部“遇阻锁存后无法再次控制小桌板运动”条目更新为新命令受理后解除锁存。
- 证据：`od2_m0603_link.c` 的 `update_snapshot()`/`update_outward_stall()`/`update_speed_loop_progress_stall()`，`od2_keyboard.c` 的 `refresh_snapshot()`，`od2_serial_protocol.c:214-215`，od_studio `od2_protocol.py:299-304` 与 `protocol.js:134`。
- 状态：源码与文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：状态帧位置现在反映真实位置，依赖该字段的外伸拒绝、档位保存、随动目标需实机回归；目标在收到 STOP/EMERGENCY_STOP 时会更新为当前真实位置（既有语义）。

## 小行程近目标外伸遇阻不触发防撞并持续外顶（2026-12-15，已修改待用户编译验证）

- 现象：用户反馈小桌板防撞在大行程遇阻时会触发，小行程遇阻时不触发并出现往外顶的现象。
- 原因（直接代码与实机证据）：
  - `drivers/od2_m0603/od2_m0603_link.c` 的 `detect_iq_absolute_stall()` 在目标前 20mm（`IQ_STALL_DECEL_MARGIN_MM`）内直接清空并禁用绝对电流判据。
  - `update_speed_loop_progress_stall()` 在近目标使用 700ms 确认窗口，且位置推进超过 0.05mm 就重置计时，遇阻缓慢爬行时可能长期不触发。
  - 实机 0→225mm 大行程在 124.162mm / 177.248mm 触发 `Iq outward absolute stall detected`（iq -10402/-8466，速度仍 21.7/25.8rpm），确认大行程走绝对电流路径；小行程自由运动不触发且无物理阻挡数据，根因来自代码路径。
- 解决：普通定位近目标恢复绝对电流判止，改为连续 10 个新鲜样本（约 200ms）且窗口内位置推进不超过 `outward_stall_position_um`（默认 0.5mm）才确认堵转；位置推进更大时按正常减速/负载波动重置窗口。随动减速窗口保持原豁免。近目标进度看门狗确认窗口缩短到 300ms，推进阈值提高到 0.5mm，避免微小爬行无限续命。
- 状态：源码与状态文档已修改，未编译、未烧录，未实机验证小行程阻挡。
- 遗留风险：近目标绝对判据阈值、10 样本和 0.5mm/300ms 参数均为暂定值，需按实机小行程阻挡、正常低速到位和带载减速数据标定；若小行程仍有外顶需继续收紧阈值或增加电流确认。

## 小桌板外伸遇阻被上位机显示为“故障”且电流防撞显示“正常”（2026-12-15，已修复待用户验证）

- 现象：实机阻挡小桌板外伸时，日志出现 `Iq outward absolute stall detected`，网页“小桌板状态”显示“故障”，但“电流防撞”显示“正常”。
- 原因（直接代码与日志证据）：`drivers/od2_m0603/od2_m0603_link.c` 的 `update_outward_stall()` 与 `update_speed_loop_progress_stall()` 在确认外伸堵转后都置 `outer_limit_reached=true`、`fault=false`、位置/目标 230 mm，不置 `kb_flags` bit7 或 `kb_fault=0x80`；`main/od2_m0603_driver_adapter.c:150` 在 `outer_limit_reached` 时把 `fault_code` 强制为 0。od_studio 桌面版 `keyboard_state_text()` 与网页 `keyboardStateText()` 却把 bit5 映射成故障；`collision_active` / `collisionActive()` 只认 bit7 或 `0x80`。
- 解决：od_studio 桌面版与网页均把 bit5 独立显示为“遇阻”，不纳入故障色；电流防撞字段同时把 bit5 视为“触发”。不改固件上报逻辑。
- 证据：`od_studio/log.log` 第 19～22 行；`od2_m0603_link.c` 的 `update_outward_stall()` / `update_speed_loop_progress_stall()`；`od_studio` 相关 domain 函数与测试。
- 状态：od_studio 全部门禁与网页脚本语法检查通过；未实机连接验证显示。
- 遗留风险：固件外伸堵转与位置看门狗共用 bit5，协议层未区分中途阻挡与结构极限，且网页/上位机把任何 bit5 都显示为防撞触发；若需严格区分需固件另行上报。

## D2 二进制帧经 stdout 行尾转换被插入 0x0D 导致 CRC 失败和压力波形断档（2026-12-15，已修改待用户编译验证）

- 现象：小桌板手动伸出、未升降，手压小桌板时压力膜波形断档、每 20 ms 出现一条 1~2 字符乱码日志；串口抓包中 `pressure_guard` 文本日志仍按 1 Hz 正常输出。
- 原因（直接证据）：`applications/od2_serial_protocol/src/od2_serial_protocol.c` 的 `send_frame()` 通过 `fwrite(..., stdout)` 发送帧和 `"\r\n"`；`sdkconfig` 配置 `CONFIG_LIBC_STDOUT_LINE_ENDING_CRLF=y`，ESP-IDF v6 `usb_serial_jtag_vfs.c` 的 `usb_serial_jtag_write()` 对每个 `'\n'` 前插入 `'\r'`。帧内任意 `0x0A` 变成 `0D 0A` 导致帧长 64→65/66 且 CRC 失败，帧前缀变成 `0D 0D 0A`。真实留档 4861 帧中 715 帧因此失败，去掉插入的 `0D` 后 4861 帧全部通过；坏帧中 629 帧是压力 A 路 `raw_a`/`filtered_a` 处于 `0x0A00~0x0AFF`（如 2769=0x0AD1、2772=0x0AD4），高字节 `0x0A` 触发转换。
- 解决：新增 `applications/od2_serial_port` 原始字节通道组件，启动驱动后调用 `usb_serial_jtag_vfs_use_driver()` 统一文本与二进制 TX 路径；`send_frame()` 把 `\r\n` + 帧组装为 66 字节缓冲，通过 `od2_serial_port_write_binary()` 一次 `usb_serial_jtag_write_bytes()` 原样写入，不经 VFS 行尾转换。未改 `sdkconfig`、帧格式与上位机。
- 证据：`State/current.md` 及 od_studio `log.log` 分析；串口原始留档前缀 `0D 0D 0A` 与帧内插入 `0D` 分布。
- 状态：源码、文档已修改，未编译、未烧录、未实机验证。
- 遗留风险：文本日志在驱动模式下逐字符写入，极端情况下一条文本日志可能被二进制帧从中间拆成两段，帧本身完整；需实机确认日志显示可接受，若要求文本整行原子需再统一文本输出接口。

## 压力膜保护只按下压方向实现导致上顶不触发回退（2026-12-15，已修复待用户验证）

- 现象：用户反馈压力膜只实现下降遇阻回退，没有上顶遇阻回退。
- 原因（代码直接证据）：越限判定 `prv_obstacle_channel_mask()` 本身不分方向，但保护链 5 处只按下降实现：`od2_desk_snapshot_t` 只有 `moving_down`；`prv_update_height_trend()` 只有 `trend_descending`；IDLE 门控 `descending` 与 `stop_both = descending && extended` 不识别上升；`prv_handle_retracting()` 只认高度回升；`od2_pressure_guard_note_motion()` 无 `DESK_UP`。上升途中施压时或完全不触发（小桌板静止），或只停小桌板（小桌板运动中），桌面不停也不回退。控制器 `0x68` 与驱动层已支持按当前方向反向回退（`State/current.md` 记录上升途中 `desk retreat` 反向回退至 681 mm）。
- 解决：桌面快照新增 `moving_up` 并在各受理/停止/故障路径设置或清零；保护状态新增 `trend_ascending`、`retract_expected_down`；上升门控与下降对称，`stop_both` 使用 `(descending || ascending) && extended`；回退生效按触发方向反向确认高度；`note_motion` 支持 `DESK_UP` 与定高；同时补齐 `refresh_manual_motion()` 失败路径未清方向的既有遗漏。
- 状态：源码与文档已修改，未编译、未烧录，未实机验证。
- 遗留风险：回退生效判定收紧为必须看到桌高反向变化（无有效起点才退回 `!moving`），若快速反馈窗口内桌高帧刷新不及时，2.5 s 观察窗口可能判 `retract command not effective`，需实机确认。

## pyqtgraph InfiniteLine 不参与自动缩放导致压力阈值线被裁出画面（2026-12-15，已修复待用户验证）

- 现象：压力膜波形中基准线与「基准±delta」触发上下限不明显，用户反馈应有一条不同颜色的清晰曲线。
- 原因（代码直接证据）：桌面版 `PressureTrendChart` 用 `pg.InfiniteLine` 添加三条水平参考线，pyqtgraph 的 Y 轴自动缩放只统计 `PlotCurveItem` 数据范围，不包含 `InfiniteLine`。基准 500、二档 delta 400 时上下限为 100/900，而原始/滤波曲线只在 500 附近波动，纵轴缩放到 460~540，上下限被裁出画面；基准线颜色还与原始细线同为 `palette.muted`。网页端 `index.html` 基准线复用了滤波曲线颜色，两个网页端上下限共用 `--curve-e` 细点线。
- 解决：桌面版在 `append_pressure()` 后调用 `_update_y_range()`，把全部样本与基准/上下限合并计算 `setYRange` 并 `disableAutoRange(axis="y")`，`clear()` 时 `enableAutoRange(axis="y")`；基准线改 `palette.success` 绿色虚线、上下限改 `palette.danger` 橙红点线。网页端分别改为 `#22c55e` / `#ef4444` 与 `--curve-d` / `--danger`，并补齐基准数值标注。
- 状态：od_studio 全部门禁与两网页端 JS 语法检查通过；未实机连接设备验证显示效果。
- 遗留风险：桌面版手动缩放后会在下一次 `append_pressure()` 被 `_update_y_range()` 覆盖回自动适应范围；若后续需要支持用户拖拽缩放，需改为只在参考线变化时重算。

## 遇阻档位在刚性硬阻挡下几乎无区分度（2026-12-14，实机验证后确认）

- 现象：三档（5120/6144/6656 raw）在同一固定硬挡块位置实测，触发位置分别为 85.183/84.668/84.212 mm，极差约 1 mm 且不单调，档位几乎没有体感差异。
- 原因（直接日志证据）：三次触发的 Iq 分别为 -8368/-9567/-8936 raw，全部远高于三档阈值。起决定作用的是 `detect_iq_absolute_stall()` 的二次确认条件——连续 3 个新鲜样本（约 60 ms）且速度下降 ≥8 rpm 或已 <5 rpm；刚性挡块会让电流在同一采样窗口内就冲到阈值的 1.3～1.5 倍，因此阈值取 5120 还是 6656 都同样命中。
- 结论定位：档位只在“软阻挡/慢速顶住”场景（电流缓慢爬升、最终稳定在档位阈值附近）具备区分度；刚性撞击由 Iq 突变通道和二次确认主导，三档等效。
- 若要让刚性阻挡也明显提前：必须调整 `od2_m0603_link.c` 的 `IQ_STALL_SPEED_DROP_RPM`（现 8）或 `IQ_STALL_CONFIRM_SAMPLES`（现 3），这属于判定逻辑改动，需单独出方案并重新标定，不能靠调电流阈值实现。
- 验证方法教训：用手顶托盘边缘做对比时，两次施力差异导致触发位置为 95.4/96.1 mm，看似“档位无效”，实为施力不可重复。必须用固定位置硬挡块才能做档位间对比；同时挡块要只顶托盘前端边缘，压托盘上表面会先触发压力膜保护（`Pressure protection triggered mask=1`），测不到电机遇阻判据。
- 状态：三档功能本身已验证正确（映射、持久化、协议读写、非法值拒绝均通过），此条只记录“档位效果的物理边界”。
- 遗留风险：`IQ_STALL_SPEED_DROP_RPM=8` 与 `IQ_STALL_CONFIRM_SAMPLES=3` 是决定停车早晚的主要因素，且 8 rpm 门槛此前已有“纯负载下降 8.1 rpm 即误停”的记录（见本文另一条），两者存在相互制约，调整前需重新做负载与阻挡的对比测试。

## 遇阻档位阈值与正常加速电流重叠的误停风险（2026-12-14，已实现待实机标定）

- 现象背景：用户反馈小桌板遇阻即停不稳定，表现为“该停不停/停得晚”，希望通过协议按一档/二档/三档调节遇阻等级。
- 直接证据（代码 + 既有实机数据）：判定链在 `od2_m0603_link.c` 的 `detect_iq_absolute_stall()`，除 Iq 绝对阈值外还要求连续 3 个新鲜样本（约 60 ms）且速度下降 ≥8 rpm 或已 <5 rpm；`State/current.md` 2026-12-11 记录自由匀速 Iq ≈ -3300 raw、加速峰值 ≈ -5000~-5200、带载峰值 6434~6973、真实阻挡 -6199~-11684 raw。
- 风险：一档 5120 raw 低于正常加速峰值 5200 raw，若加速与阻挡窗口重叠可能提前停车；三档 6656 raw 低于带载峰值上沿 6973 raw，极端带载下可能与阻挡混淆。
- 处理：档位只映射 Iq 绝对阈值，速度伴随门槛、确认样本数和位置无进展兜底全部保持原值；二档固定 6144 raw 与现网默认完全一致，因此不改档位时行为不变。现场若一档误停，先用 `keyboard stall-current` 微调，再把一档常量改为 5376 raw。
- 另一处易错点（本次实现时遇到并改正）：新命令 `OD2_CMD_KEYBOARD_STALL_LEVEL` 必须追加在 `od2_command_type_t` 末尾。若插在中间会位移既有枚举数值，重演 2026-12-14“新增桌面命令枚举插入位置导致控制层路由拒绝”的同类问题；同时 `is_desk_command()` 使用的范围判断 `type >= OD2_CMD_DESK_UP && type <= OD2_CMD_DESK_OBSTACLE_RETRACT` 不受影响。
- 状态：源码与文档已修改；未编译、未烧录。档位与阈值双向映射已在本机用独立小程序验证（越界返回 0，1/2/3 往返一致）。
- 遗留风险：三个阈值均来自既有日志的统计区间而非逐台标定，最终值仍需按实机三档对比测试收敛；档位反查依赖阈值精确等于档位表值，现场用 `stall-current` 改过阈值后状态上报会是 0（自定义），属预期行为。

## adapter 不回复 ACK 导致清配对四次超时（2026-12-14，已修改待实机验证）

- 现象：`SaveWindows2026_12_14_15-24-48.TXT` 中 generation 1～4 均输出 `BLE unpair waiting adapter ack`，约 2 s 后分别输出 `BLE unpair cancelled`；没有 ACK、本地删除或 `bLE` 显示。
- 直接证据：两次请求期间连接持续发送 GATT notify；重新连接后 `conn=2` 已完成加密、订阅且 MTU=512，但仍未收到匹配 Response ACK。
- 原因：旧流程把 adapter 应用层 ACK 作为断线前置条件；adapter 未回复时无法进入断线删除阶段。
- 解决：移除 ACK 等待。清配对期间停止新增业务通知，发送 `BLE_UNPAIR_REQUEST` 后检查 NimBLE ATT 队列、主机发送队列、分片状态和控制器未完成包计数，全部为零后主动断线并清理本地记录。
- 状态：源码和文档已修改，待编译、烧录和实机验证。
- 遗留风险：发送队列实现依赖 ESP-IDF 6.0.1 NimBLE 私有结构；无 ACK 时无法确认 adapter 是否成功删除 Windows/macOS 系统配对。

## 无连接清配对停留在 READY 且无法删除本地 bond（2026-12-14，已修改待实机验证）

- 现象：SW5 清配对在无在线连接时仍停止广播并进入 `READY`，但 MTU 始终低于 160，`tick_unpair()` 只重复延迟发送，既无法获得 adapter ACK，也无法进入本地删除，广播恢复也被非 `IDLE` 状态阻止。
- 原因：清理链路强制要求先发送 `BLE_UNPAIR_REQUEST` 并收到匹配 ACK；`READY` 状态没有“无连接时转本地清理”的出口。
- 解决：`unpair_host_event()` 在完成广播停止后检查 `s_connection`；无连接时立即切换到 `CLEARING`，复用 `clear_computer_bonds()`、广播恢复和成功提示。有连接时保持原 ACK 流程。
- 状态：源码和文档已修改，待编译、烧录及实机验证。
- 遗留风险：无连接分支无法删除电脑系统侧配对，只确认设备本地删除成功；用户仍需在电脑端手动移除旧配对。

## 压力膜双轴保护由“急停 + 抬升 80 mm”改为原生遇阻回退（2026-12-14，已实机验证）

- 背景：原实现触发后先对桌面急停，再按最新桌高 +80 mm 下发定高并在应用层每 200 ms 续发；用户要求改为升降控制盒原生 `0x68` 遇阻回退，由控制器自身完成反向回退。
- 关键约束：`0x68` 仅在立柱运行过程中生效（慢停止阶段除外），因此必须在桌面仍处于下降运动时下发，而不能先急停再回退——否则指令会落在静止或慢停止阶段而无效。
- 实现：压力膜双轴触发拍直接下发 `OD2_CMD_DESK_OBSTACLE_RETRACT`（不置 `stop_desk`），同时急停小桌板；`od2_desk_service` 受理后退出桌面手动续发状态并开启快速反馈窗口，保证回退过程不被 200 ms 续发打断，且桌高反馈足够及时。
- 完成判定：回退生效表现为桌高相对触发点回升或控制器停止下降；桌高连续 300 ms 变化不超过 1 mm 判定回退停稳。2.5 s 内未见生效、6 s 未停稳、采样失效或控制器报故障进入 `failed` 并急停两轴。
- 证据：实机 `Pressure protection triggered mask=2 stop_both=1` 后紧跟 `takeover stop_desk=0 retract_desk=1` 与 `Desk obstacle retract command accepted`，1.4 s 后 `retract finished height=761`，桌面由 819 mm 反向回退，无 80 mm 抬升。
- 状态：已实机验证通过，设备恢复至桌面 734 mm、托盘原点、无故障。
- 遗留风险：若控制器回退幅度极小（< 1 mm）或回退后高度帧间隔较长，会退化为按观察窗口计时判定；触发瞬间桌高无效时不做回升比对，仅依赖停稳判定。

## 新增桌面命令枚举插入位置导致控制层路由拒绝（2026-12-14，已修复并实机验证）

- 现象：新增 `OD2_CMD_DESK_OBSTACLE_RETRACT` 后，COM5 执行 `desk retreat` 控制台返回 `accepted`，但控制任务异步打印 `W od2_control: Command rejected type=10 error=ESP_ERR_NOT_SUPPORTED`。
- 原因：`od2_contracts.h` 将新枚举插在 `OD2_CMD_DESK_RUN_SPEED`（值为 9）之后，新命令值为 10；而 `od2_control.c` 的 `is_desk_command()` 范围为 `type >= OD2_CMD_DESK_UP && type <= OD2_CMD_DESK_RUN_SPEED`，上界未包含新枚举，导致 `dispatch_command()` 落入默认不支持分支。
- 解决：将 `is_desk_command()` 上界改为 `OD2_CMD_DESK_OBSTACLE_RETRACT`。
- 证据：修复前日志出现 `type=10 error=ESP_ERR_NOT_SUPPORTED`；重新编译烧录后静止与运行中发送均打印 `I desk_app: Desk obstacle retract command accepted`，运行中触发后桌面从上升途中反向回退至 681 mm。
- 状态：已修复并在 COM5 实机验证通过。
- 遗留风险：控制台 `publish_console_command()` 为异步入队，终端 `accepted` 仅表示入队成功，验证新命令时必须同时检查控制任务日志确认实际受理结果。

## 压力膜分支合并后引用已删除的升降联动命令导致编译失败（2026-12-11，已修复并构建通过）

- 现象：`idf.py build` 在 `od2_pressure_guard.c:625` 和 `:704` 报 `'OD2_CMD_LIFT_COORDINATION_SET' undeclared`，构建停在压力膜组件。
- 原因：分支基于 2026-12-09 旧契约，main 之后删除升降联动命令；压力膜组件 `prv_command_is_motion()` 和 `od2_pressure_guard_note_motion()` 仍引用该枚举。Git 文本合并无冲突，属于语义过期引用。
- 解决：删除两处 `case`，运动判定与重新准入只保留 `OD2_CMD_FOLLOW_SET`，并补中文注释说明命令已从主线移除。
- 证据：构建日志直接给出未声明标识符；修复后全仓 grep `LIFT_COORDINATION` 为 0，重新执行 `idf.py build` 成功生成 `od2_new.bin`（0x9ef10，APP 剩余 83%）。
- 状态：源码已修复并构建通过；未烧录、未实机验证。
- 遗留风险：其他基于旧契约编写的功能分支可能仍有同类语义过期引用；合并老旧分支时应按契约变更逐项核对枚举、接口和字段。

## 桌面负载变大被绝对电流判据误判为遇阻（2026-12-11，已修改待验证）

- 现象：`od2_more6.log` 第 2 轮标称无阻挡、目标 50 mm，托盘在 6.58 mm 处停车；逐帧速度从 0 持续上升到 21.5 rpm，位置继续前进，只有 Iq 达到 -6728 raw。
- 原因（直接日志证据）：方案 A 的外伸绝对判据只看 Iq 绝对值和连续样本数，没有区分“负载变大但仍在运动”和“被障碍拖停”。
- 解决：`detect_iq_absolute_stall()` 增加速度伴随条件：以 3 样本窗口起点的速度为参考，窗口结束时速度下降至少 8 rpm 或已低于 5 rpm 才确认；负载增大但速度稳定时保留窗口继续观察，不清零、不停车。接近目标 20 mm（或随动减速窗口）内正常减速不按绝对电流判停。突变快速通道和位置无进展兜底保持不变。
- 证据：同轮自由 50 mm 行程峰值 Iq 4497 未触发；带载加速的 Iq 在速度上升过程中越过 6144，说明必须同时看速度趋势。
- 状态：源码已修改，待编译、烧录和“带载不挡 / 真实阻挡”对比测试。
- 补充修复：8 rpm 门槛测试中，位置无进展看门狗在目标前约 1.2 mm 的低速段把正常减速误判为无进展。已把“目标前 20 mm 或随动减速窗口内”的推进确认窗口由 120 ms 放宽到 700 ms。
- 复测：`od2_loadtest4/5.log` 共 6 次带载外伸全部正常到位约 199.0 mm（峰值 Iq 6434～6973），无再误停。`od2_loadtest6.log` 第 2、3 轮真实阻挡在 109.4/177.4 mm 停车，速度下降 9.3/10.2 rpm，电流环 117/105 ms；第 4 轮标称纯负载时下降 8.1 rpm 触发停车，待确认是负载还是阻挡。
- 遗留风险：速度反馈噪声、低速段速度下降门槛的灵敏度，以及负载突变造成速度短暂下降的场景仍需实测标定。

## 慢速顶住时纯 Iq 突变判据漏检并引发滑齿后回零（2026-12-11，已实测并修改待复测）

- 现象：外伸 200 mm 用手挡住时，设备没有在遇阻处停车并切电流环，而是约 2 s 后出现 `Position feedback discontinuity; restarting homing`，随后回零无进展、失能等待 GPIO41。
- 原因（直接日志 + 代码证据）：`od2_phase2.log` 显示 Iq 从 13.06 s 起缓慢爬升（-3300 → -6136 → -18049 raw），3 样本窗口最大差值只有约 2500 raw，未达到 6144 的突变阈值；13.98 s 编码器单帧跳变约 4.2 mm，`position_delta_is_plausible()` 失败，`restart_homing_after_feedback_error()` 触发回零；回零首次无进展宽限 200 ms 早于 500 ms 反向加速时间，因此 223 ms 后判失败并失能。
- 解决（用户确认方案 A）：新增 `detect_iq_absolute_stall()`，连续 3 个新鲜样本（约 60 ms）绝对幅值达到 6144 raw 即确认，不要求位置停止；保留 `detect_iq_jump()` 作为硬撞击快速通道；`update_outward_stall`/`update_generic_speed_loop_stall` 任一确认即停车并切回电流环。位置无进展看门狗继续兜底。阈值仍可通过 `keyboard stall-current` 远程调整。
- 证据：正常匀速 Iq 约 -3300 raw（0.4 A），加速峰值约 -5200 raw，距 6144 有裕量；按数据 6144 会在 13.19 s 越过、约 13.25 s 确认停车，比 13.98 s 的滑齿提前约 0.7 s。
- 状态：方案 A 外伸验证通过：`od2_phase3.log` 在 `iq_raw=-6633`、位置 78.677 mm、速度 -35.1 rpm 时停车，114 ms 后电流环恢复，未再出现编码器跳变或回零；`od2_assist.log` 验证双向助力正常。
- 复测发现：`od2_clean3.log` 中外伸停车后 `keyboard 20` 已受理，但内收加速电流约 6816 raw 超过 6144，被通用绝对判据误停车，托盘停在 72.4 mm。已把绝对电流判据限制为外伸方向，内收方向只保留突变快速通道和位置无进展兜底。
- 遗留风险：阈值调得过低会在正常加速时误停车；滑齿后编码器跳变仍会触发自动回零（位置已不可信），若方案 A 生效则不应再走到该路径。停在 225~230 mm 时助力仍受 `assist_max_um` 位置范围限制。

## MTU 事件丢失导致清配对通知始终发送失败（2026-12-11，已修改待实机验证）

- 现象：SW5 长按后日志出现 `BLE unpair request queued phase=1`、`BLE unpair prepared`，但约 20 ms 后立即 `BLE unpair cancelled`；设备无 `bLE`，Windows 配对记录仍在。
- 原因：adapter 已报告 MTU=512，固件缓存却因未收到 GAP MTU 更新事件一直保持 23。协议层因此拒绝分片发送，`tick_unpair()` 把发送失败当作最终失败并取消。
- 解决：从 NimBLE 已建立连接读取实际 ATT MTU，并在 GATT 写入、通知、订阅和协议侧查询时同步；MTU 低于 160 时保留清配对维护状态等待，达到后重新尝试一次发送。ACK 2 s 超时、发送错误和 ACK 前断线仍取消并恢复广播。
- 证据：SaveWindows2026_12_11_17-49-03.TXT 三次清配对均出现 `BLE MTU cannot carry fragment mtu=23`；全文无 `BLE MTU updated`。adapter 同期 MTU=512，且无任何 `BLE_UNPAIR_REQUEST` 或 ACK 日志。
- 状态：源码和状态文档已修改；尚未编译、烧录和实机验证。
- 遗留风险：若 NimBLE 对端始终未完成 MTU 交换，清配对会保持等待而不是删除密钥。需要下一次实机确认 `BLE MTU synchronized mtu>=160`、通知、ACK、断线和本机删除链路都出现。
## 安全握手期间并发请求 MTU 导致连接停在 23（2026-12-11，已修复待实机验证）

- 现象：设备日志显示安全请求成功后立即请求 MTU 并返回 `status=2`；约 1 s 后加密完成，MTU 仍为 23。协议要求 160，长按通知在发送前被取消。
- 原因：连接回调在启动安全握手后立即调用 `ble_gattc_exchange_mtu()`，NimBLE 返回 `BLE_HS_EALREADY`；`ENC_CHANGE` 成功后未补发，订阅回调第二次尝试仍被占用。
- 解决：MTU 请求先读取连接描述符，仅在已加密时发起；安全握手成功后立即补发。`BLE_HS_EALREADY` 不触发重试，交换失败只记录英文日志，交回订阅或后续维护路径重新尝试。连接、断线、Host reset 和停止均清空重试状态。
- 证据：SaveWindows2026_12_11_17-18-01.TXT 第 1166-1191 行两次 MTU 请求均为 status=2，之后无 MTU 更新日志。SaveWindows2026_12_11_17-49-03.TXT 的首次清配对还出现 `BLE MTU cannot carry fragment mtu=23`。
- 状态：源码已修改；2026-12-11 构建曾因交换回调残留调用未定义的 `prv_schedule_mtu_retry()` 失败，现已按方案 B 删除调用并补英文日志。尚未重新编译、烧录。待实机确认 MTU 达到 160 以上、通知与 ACK 成功、删除成功后 `bLE` 才闪烁。

## 固件未确认 adapter 收件即删除本端密钥（2026-12-11，ACK 收口已修改待验证）

- 现象：adapter 未收到通知时，固件仍可能在三次发送后删除本端密钥；adapter 继续自动回连，旧配对和 GATT 服务发现失败形成断连循环。数码管还会在触发瞬间误报成功。
- 原因：旧实现按发送次数而不是 adapter 确认推进，且显示在手势触发时启动；维护期拒绝所有入站 GATT 写入，会连同 ACK 一起拒绝。
- 解决：单次通知、匹配 `event_request_id` 的 Response ACK、2 s 超时；WAITING_ACK 仅放行入站帧。ACK 匹配才断线删本机密钥，删除成功才置显示提示。adapter 先 ACK 成功再执行系统解绑，ACK 失败不删电脑配对；平台失败保留 acknowledged 只重试平台操作。
- 证据：adapter 日志已观测首次 `Windows BLE unpair result status=0`；后续设备端删除没有新 `BLE_UNPAIR_REQUEST`，证明通知失败会留下自动回连。adapter host 回归现验证 1 次通知、1 次 ACK、请求号匹配。
- 状态：源码和文档已修改；adapter host 测试通过，主目标因旧进程占用未完成链接。固件 `ninja -C build` 增量构建成功，APP 分区剩余 84%；未烧录和实机验证。遗留：通知/ACK 丢包时需用户重新长按；macOS 仍需手动忽略系统设备。

## 人体附近随动停走过密与 TOF 取数延迟（2026-12-11，已修改待用户验证）

- 现象：随动接近人体时结束和恢复节奏慢；日志单轮 175 次目标下发、16 次方向变化，14 次中途停车后再启动。
- 原因：±1 mm 到达容差与安全区反向阈值共用，距离单帧抖动会触发相反目标；最后 80 mm 使低速段过长。TOF 100 Hz 帧由 50 ms 服务轮询取走，日志 P90 更新约 213 ms。
- 解决：停车容差调为 ±2 mm，反向要求两个独立新帧越过 2 mm；too_close 保持立即后退。停车确认和驱动 settle 调为 50 ms，恢复上限 300 ms，刷新调为 40 ms，减速窗口调为 40 mm。TOF 轮询调为 20 ms，并用新帧序号排除同帧重复确认。
- 证据：SaveWindows2026_12_11_14-56-36.TXT 最后一次停车到完成 301 ms；TOF 更新中位 54 ms、P90 213 ms。
- 状态：源码与文档已修改并通过静态格式、括号和引用检查；未编译和实机运行。
- 遗留风险：±2 mm 是否符合人体安全距离体验、三帧中值造成的固有延迟、TOF 在人体反射面的噪声以及最低速推进仍需实机复测。若 P90 仍超过约 80 ms，下一步应改为测量中断或任务通知取帧。

## GPIO41 上电已触限误触发外移及失败恢复语义分散（2026-12-11，已修改待用户验证）

- 现象：上电时 GPIO41 已经触发，旧流程仍进入 `MOTOR_HOMING_PRE_RELEASE` 主动外移；若释放失败，会反复回零失败。失败后的切环、零电流保持和应用层清故障路径也未统一。
- 原因：旧状态机把“已触限”错误理解为必须先解除开关，再把释放作为原点确认前置条件；同时 `fail_homing()` 没有统一失能，应用又自行清故障重发 HOME。
- 解决：删除上电预释放阶段、调用和相关释放实现。上电已触限时直接停稳确认原点；未触限时仍向内寻找 GPIO41。回零失败统一只发 `A0/09`，真实失能回帧确认后等待稳定触限。
- 恢复：保留已有 UART/GPIO 和 ID，重新执行使能、16 项参数同步、电流环模式确认，并累计 5 个不同真实控制回帧的零速样本；成功后建立原点并开放双向助力。
- 门禁：FAILED 下模式自动重试、HOME、位置、清故障和编码器异常重启回零都不能绕过恢复。普通零目标仍可中断；`seek_retract_limit=true` 时完成必须真实触限，TOF 后退到 0 mm 保持普通容差完成。
- 状态：源码与文档已修改，待构建及上电已触发/未触发、回零超时、堵转无触限、恢复中断和双向助力实机验证。
- 遗留风险：上电直接确认依赖 GPIO41 的真实电平及 50 ms 去抖；失败恢复依赖模式、参数和反馈协议按预期回帧，仍需实机确认。

## 随动最大目标去重阻断恢复及近障方向错误（2026-12-11，已修改待用户验证）

- 现象（直接日志证据）：SaveWindows2026_12_10_18-56-52.TXT 中运行时刻 458680 ms 下发 225 mm，位置约 63.1 mm；约 51 ms 后停车，随后约 33.5 s 没有新目标，492231 ms 目标变成 219.3 mm、位置约 55.6 mm 才重新下发。
- 原因（直接代码证据）：旧 set_follow_target 只比较缓存目标，桌稳暂停停车未清目标；饱和到普通上限后缓存长期相同，恢复被去重。旧 TOF 无效、too_close 和安全距离内共走最大目标分支，无法满足已确认的双向安全距离策略。
- 解决：每 40 ms 重算绝对目标，去重仅在同周期仍在执行且无失败时成立；停车/结束/取消清目标与三帧历史。有效近距离和 too_close 后退，无目标才到普通上限。40 mm 距离减速与 ±2 mm/50 ms 停车使用整笔 motion 请求，保存速度不变。
- 终态证据链：link 记录周期拒绝/通用堵转/外伸堵转，随动先读取持久失败，避免外端覆盖位置 230 mm 被误认为成功；控制层消费 completion_sequence，首轮关联原开启请求。失败后保留 ON，等待稳定桌高的新变化，不进行 500 ms 自动重试。
- 停车确认：新增真实位置/速度回帧时间，不以读取快照的时刻或 moving=false 单独宣告停车。低速末段观察窗 700 ms，最低 0.1 rpm 推进 0.05 mm 约需 263 ms，避免沿用 120 ms 的窗口过早认定无推进。
- 状态：源码与两组件文档已修改并落盘，`git diff --check`、编码/行尾/Tab及静态引用检查通过；未编译、烧录或运行。用户需验证饱和恢复、接近/后退、丢失、堵转、下一轮、异常与两周期资源统计。
- 遗留风险：TOF 噪声、最低速度下实际推进、机械惯性和 100 ms/500 ms 窗口需实机标定。日志不能证明每次停车的物理原因；旧电流阈值与硬件实验约束差异未在本次随动补丁中改变。普通邮箱覆盖及独立回零修复另行跟踪。

## 手推助力按速度符号直接切换满幅电流导致抖动（2026-12-10，已修改待验证）

- 现象：小桌板跟随结束进入电流环后，速度在零附近小幅波动，Iq 在 `+1500/-1500/0 raw` 之间高频切换；6.5 s 内出现 222 次正负反向，位置基本不变但机构持续抖动。
- 原因：提交 `51ddb67` 删除了启动/停止速度回差和方向锁存，改为任意非零速度直接输出满幅同号电流；提交 `dedd196` 随后将默认电流从 1200 raw 提到 1500 raw，并将助力速度上限从 80 rpm 开放到 180 rpm，放大了振幅和持续时间。
- 解决：增加三帧中值滤波、10/5 raw（1/0.5 rpm）启动停止回差、连续 3 帧方向确认、速度乘 20 且限制在 300～1500 raw 的电流、每 20 ms 最多 200 raw 的电流缓升，以及换向前 150 ms 零电流保持。
- 证据：串口日志速度范围仅 `-132～77 raw`，远低于旧 80 rpm 上限对应 800 raw；因此 80→180 配置不是根因。抖动从速度符号频繁翻转时开始，且输出几乎立即在正负满幅间变化。
- 状态：源码和文档已修改，待编译、烧录和静置、慢推、快速推、换向四类场景验证。
- 遗留风险：1 rpm启动门限、0.5 rpm停止门限、最低300 raw和缓升斜率仍需按实际机构手感及静止噪声标定。

## 随动等待只依赖新样本事件导致首次高度变化可能漏触发（2026-12-10，已修改待验证）

- 现象：随动开启后第一次桌高变化未触发，第二次变化才启动；日志只能确认最终一次累计 `+21 mm` 触发，缺少第一次变化的完整高度差记录。
- 原因：等待阶段只在 `desk.sampled_ms` 变化时调用随动状态机；如果新样本事件未送达控制调度，即使已有足够高度差也可能等待下一次采样。旧日志没有记录中间高度差，无法区分漏调度与实际变化不足 20 mm。
- 解决：等待阶段增加 1000 ms 心跳检查，并记录每次高度差变化及样本年龄；仍保留 1200 ms 失联保护和原 20 mm 阈值。
- 状态：源码和文档已修改，待编译、烧录并重复验证首次、小幅、跨阈值和高速变化场景。
- 遗留风险：若第一次实际变化确实不足 20 mm，心跳不会强制触发，这是预期阈值行为。

## GPIO41 固定周期释放电流持续阻挡手推（2026-12-10，已修改待验证）

- 现象：GPIO41 触发后，日志反复出现 `Limit release started` 和 `-800 raw` 输出，每次释放结束后等待 500 ms 再次输出；用户手推时感到持续阻力。
- 原因：旧逻辑在电流环中按固定 `-800 raw`、120 ms 和最多 3 次执行周期脉冲；上电已有触发、回零触发和手动恢复触发都会进入该流程，不会在机构刚离开限位时结束。
- 历史方案曾改为单轮斜坡释放；当前上电预释放和限位释放实现已删除。上电已触限时直接停稳确认原点，释放后助力保持逻辑不再参与当前回零流程。
- 证据：历史串口日志在 18:14:43～18:15:05 多次出现限位释放启动与 `iq=-800`；该旧释放实现现已删除，保留记录仅用于追溯。
- 状态：源码和文档已修改，待编译、烧录及上电触发、手动触发、正常回零三类场景验证。
- 遗留风险：-100 raw/20 ms 的斜坡和 -2000 raw 上限仍需按实际机构负载标定；达到上限仍未释放时会停止且不自动重试。

## JCB 空闲轮询周期大于随动样本有效期导致外伸反复停止（2026-12-10，已修改待验证）

- 现象：随动目标已下发且速度环能够短暂确认，但约 100～200 ms 后出现 `reason=motion stop` 并切回电流环；桌高变化超过 20 mm 时小桌板无法持续跟随外伸。
- 原因：随动每 50 ms 要求桌高样本年龄不超过 300 ms，而 JCB35N 在停止后 500 ms 高频窗口结束即改为每 1 s 查询一次；空闲阶段样本必然超过旧阈值，随动状态机因此反复停止正在外伸的小桌板。
- 解决：将随动桌高样本最大年龄调整为 1200 ms，并允许静止时 1～4 mm 高度跳动存在；桌面仍需 `moving=false`，且 150 ms 内相对参考值波动必须小于 5 mm。
- 证据：18:14:47 起多次日志均为目标下发后速度环确认，随后很快出现 `motion stop`；代码中旧阈值为 300 ms，而 JCB 空闲查询周期为 1000 ms。
- 状态：源码和文档已修改，待编译、烧录并验证档位下降/上升超过 20 mm、长时间外伸和 JCB 丢帧场景。
- 遗留风险：JCB 连续丢帧超过 1200 ms 时仍会停止自动外伸；若空闲查询再延长，需要同步复核该阈值。

## 速度环堵转修复引入重复表达式导致构建失败（2026-12-10，已修复待验证）

- 现象：构建 `od2_m0603_link.c` 时报告第 247 行 `statement with no effect [-Werror=unused-value]`，随后 `ninja` 停止。
- 原因：`iq_magnitude` 已在前一行完整定义并赋值，新增代码又单独写入一份相同的三目表达式；该表达式没有赋值、调用或副作用，项目启用 `-Werror` 后由警告升级为编译错误。
- 解决：删除重复表达式，保留已有的绝对值计算，并增加中文注释说明后续堵转判定复用该结果。
- 证据：Git diff 显示第 247 行是当前工作区新增内容，第 245～246 行已经完成相同计算；编译器直接指向该行并报告表达式无效果。
- 状态：源码与文档已修改，`git diff --check` 已通过；待用户重新编译验证。
- 遗留风险：当前错误消除后，构建仍可能暴露后续编译问题，需以完整构建结果为准。

## 速度环和电流环直接切模式导致恢复不稳定（2026-12-10，已修改待验证）

- 现象：遇阻、回零结束和定位结束时直接下发目标模式，偶发模式反馈未切换成功或旧环状态残留。
- 原因：模式切换没有明确失能阶段，直接 `A0/01`/`A0/02` 依赖电机内部状态复位。
- 解决：统一执行失能、50 ms、使能、目标模式和模式确认；主动失能不重置 PI 参数同步；模式未确认不允许运动或助力。
- 状态：源码已修改，待编译、烧录和连续切换验证。
- 遗留风险：50 ms 延时是否足够需要实机确认；模式确认失败时仍保持零给定并等待有限重试。
## 档位 225 mm 临近目标被误判外伸停滞（2026-12-10，已修改待验证）

- 现象：档位目标 225 mm，小桌板到达约 224.03 mm 后日志打印 `Speed-loop progress stall`，档位以 `0x1003` 外伸极限失败；电机随后持续打印正负 `Assist current`。
- 原因：驱动层 ±1 mm 目标容差已认为到位并进入 settling，但链路层推进看门狗只按位置变化判断，未排除“目标已进入容差”；外伸结构极限判定也未排除临近目标。
- 解决：链路层在 `|target-position| <= 1 mm` 时停止推进看门狗；外伸结构极限只在目标并非临近目标时成立。
- 证据：日志目标 `225.000 mm`、位置 `224.047 mm`，误差约 0.953 mm；驱动目标容差为 1000 um，但被链路层提前判成外伸极限。
- 状态：代码已修改，待重新编译和实机验证。
- 遗留风险：若 225 mm 机械终点实际无法达到 ±1 mm，需重新标定位置换算或允许驱动 settling 完成；持续助力日志仍需实机确认属于手推波动还是长期误驱动。
## 升降联动误触发回零并导致键盘锁死（2026-12-10，已修改待验证）

- 现象：档位保存后继续运行，桌高差超过 50 mm 时小桌板被强制回零；回零被停止后原点失效，档位和位置控制被拒。
- 原因：档位流程将 0 mm 自动转成物理 `KEYBOARD_HOME`；回零取消路径直接返回，未发送刹车和切换电流环；HOME 路径未清除外极限锁存。
- 解决：删除桌高差先回零和通用升降联动；普通 0 mm 内收使用普通定位；HOME 前清除外极限。回零取消后请求电流环的旧策略已由 12 月 11 日确认的“失能等待 GPIO41”流程取代。
- 证据：日志显示 `Homing failed: cancelled by stop` 后持续 `type=10 ESP_ERR_INVALID_STATE`；代码路径对应 `send_keyboard_target(0.0F)`、`drv_m0603b223_motor_stop()` 提前返回和 `LINK_COMMAND_HOME` 未清 lock。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：机械安全不再依赖自动升降联动，需确认硬件防撞和用户操作边界；电流环恢复和手动 GPIO41 恢复仍需实机确认。
# 防踩坑记录

## 压力保护失败后永久锁存且桌高反馈时效冲突（2026-12-10，已修改待验证）

- 现象：压力膜第二次触发后日志出现 `Pressure protection failed: desk feedback unavailable before raise`，随后 `phase=failed`，所有运动命令被拒绝，只能断电重启。
- 原因：桌面服务静止时每 5 s 才查询一次桌高（`od2_desk_service.c` 中 `period_ms = moving ? 200 : 5000`），而压力保护要求桌高帧年龄不超过 500 ms；同时 `failed` 状态没有退出路径，只能靠应用重新启动清除。
- 解决：`prv_desk_feedback_is_fresh()` 静止时按 6 s、运动时按 500 ms 判定；`prv_handle_failed()` 改为每秒检查采样、反馈、故障和两轴静止条件，满足后 `prv_finish_transaction()` 回到 `idle` 且不自动回升；`failed` 态收到停止命令立即解除。
- 证据：实测日志 `W (104606) Pressure protection triggered mask=1 stop_both=1` 后 14 ms 即 `E (104620) Pressure protection failed: desk feedback unavailable before raise`，此时桌面刚急停、静止轮询周期为 5 s。
- 状态：源码与文档已修改，待编译、烧录和实机验证。
- 遗留风险：静止时使用最多 6 s 前的桌高，桌高帧丢失期间仍需保证 `height_valid`；B 路空载 raw 仅约 113，触发空间需硬件确认。
- 补充（2026-12-10 二次测试）：回升命令下发后桌面 `moving` 立即为真，但首帧桌高约 200 ms 才返回，保护按运动 500 ms 判定会在 11 ms 内误判 `desk feedback unavailable during raise`，桌面实际未抬起。已在 `prv_handle_raising()` 增加 2 s 启动宽限，宽限内等待首帧并继续续发目标，超时才失败。

## 压力膜防撞不生效：build 缓存来自另一个工程副本（2026-12-10，已解决）

- 现象：设备运行后串口只有 `m0603b223`、`drv_gp2ap04vt` 等驱动日志，完全没有 `pressure_guard` 周期日志，压力膜施压无任何保护动作。
- 原因：`od2_ble_test/build` 的 CMake 缓存实际由 `od2_ble` 目录生成，`idf.py build` 报 `CMakeCache.txt directory ... is different than .../od2_ble`，构建被拒绝；此前烧录的始终是不含压力膜组件的旧镜像。
- 解决：将损坏的 build 目录改名为 `build_stale_od2ble` 保留，重新全量 `idf.py build` 并烧录；新镜像确认包含 `Pressure guard started`、`Pressure raw_a` 和 `od2_pressure_guard_tick`。
- 证据：构建日志 `CMake Error ... does not match the source .../od2_ble/CMakeLists.txt`；旧 `od2_new.bin` 与 `factory.bin` 均搜不到 `Pressure guard started`；新固件日志出现 `Pressure raw_a=... base_a=...` 与 `Pressure baseline updated`。
- 状态：已解决，压力膜 A/B 采样正常，空载后基准自动建立（实测 base_a≈2101、base_b≈113）。
- 遗留风险：两个工程目录仅差 `_test`，复制目录时若连同 build 一起复制会再次触发同类问题；B 路空载 raw 仅约 113，需实测确认受压方向是否存在足够触发空间。

## 手控器旧键位续发与远端新键位合并冲突（2026-12-11，已解决待验证）

- 现象：本地版本按 SW1/SW2 判断升降并增加 200 ms 续发；远端版本把键位调整为 SW1/SW3 升降、SW2/SW4/SW6 档位、SW5 随动。
- 原因：两边的方向掩码、RST 下降键、童锁组合和组合键分支都改到同一段代码，若直接选择任一侧会丢失续发或恢复旧键位。
- 解决：采用远端新键位；续发函数和边沿处理改用 SW1/SW3；RST 沿用 SW3；童锁使用远端专用切换函数并同步清理续发状态；删除已移除的升降联动命令。
- 证据：GN1650 映射 0x4F 为 SW3，组合码业务为 SW1+SW3；合并后的 contracts/control 已不存在升降联动命令标识。
- 状态：源码、README 与状态记录已合并，待编译、烧录及方向按住、童锁、档位、随动和到底 RST 实机验证。
- 遗留风险：新键位与物理手控器面板、参考工程 od2 及 BLE 字段的最终一致性仍需实机确认。

## 所有NVS配置共用一个修改标志会阻止无关默认值迁移（2026-12-10，已修改待验证）

- 现象：若用户只修改一个应用参数，全局 bool 会导致所有其他参数都无法应用新默认值。
- 解决：新增 `od2_config_store`，按配置域提供独立 128 位修改位；应用配置域共享一个位图，M0603 和后续 TOF 使用各自域。
- 迁移：旧 `od2_prefs` 没有修改位，首次加载时安全距离 20 mm 迁移为 30 mm，其他有效旧参数保留并标记已修改。
- 遗留风险：旧版本无法区分“用户刻意设置的20 mm”和旧默认20 mm，首次迁移会统一改为30 mm。
- 状态：源码与文档已修改，待编译和多版本NVS迁移验证。

## 旧 M0603 配置没有修改位导致默认值迁移可能覆盖现场参数（2026-12-10，已修改待验证）

- 现象：仅根据“当前值是否等于旧默认值”判断迁移，无法区分系统默认 `1200` 和用户刻意设置的 `1200`。
- 原因：v2～v6 NVS 参数表没有记录用户是否显式修改过某个参数。
- 解决：参数表在 v7 增加 `user_modified_mask`，当前已升级到 v10；新版本按参数置位，迁移默认值时只处理未修改位。旧版本先执行一次性迁移，再把已知参数保守标记为已修改。
- 兼容：`motorcfg set` 和 `motorpid set` 自动置位；`motorcfg reset` 清空全部修改位，`motorpid reset` 只清除速度环 P/I 修改位。
- 状态：源码与文档已修改，待编译和 NVS 迁移验证。

## 回零失败残留反馈阻断恢复且失败语义不统一（2026-12-11，已修改待用户验证）

- 现象：回零失败后最后一次速度反馈可能非零；旧流程切电流环并周期发送零保持，应用又通过清故障重发 HOME，失败态和限位恢复职责分散。
- 原因：旧 `fail_homing()` 只锁存故障，不同调用者分别切速度/电流环；`maintain_homing_recovery_zero()` 仅刷新反馈，`process_homing()` 不处理失败态，应用 `tick_manual_limit_recovery()` 又尝试绕过错失能流程。
- 解决：失败后只发 `A0/09`，按真实模式回帧确认失能；未确认时每 100 ms 重发，失败态禁止使能和非零控制，并持续采样 GPIO41。稳定触发后保留 ID/UART/GPIO，重新执行使能、16 项参数同步、电流环模式与反馈确认，累计 5 个不同反馈时刻的零速样本后建立原点。
- 证据：`prv_disable_homing_motor()` 先清控制队列并只入队 DISABLE；`send_queued_frame()` 在 FAILED 下禁止把失能推进为延时使能；`accept_frame()` 只在真实 `motor_enabled=false` 回帧后标记失能；`request_loop_mode()`、`process_mode_control()`、清故障、编码器异常和 stall 入口均受门禁。
- 状态：源码与文档已修改，待编译、烧录和 GPIO41 恢复实机验证。
- 遗留风险：若电机持续不回模式反馈，失败态会保持失能并重试，不能进入恢复；这是当前安全等待行为，最终由实机确认反馈协议。

## 回零期间逻辑位置为 -1 导致位置看门狗误判堵转（2026-12-09，已修改待验证）

- 现象：上电回零约 500 ms后打印 `Speed-loop progress stall`，随后 `Homing failed` 和手动限位恢复，所有位置命令失败。
- 原因：回零期间逻辑位置尚未建立，快照固定为 `position_mm=-1`；位置看门狗比较 `-1` 与 `-1`，忽略原始编码器已连续变化。
- 直接证据：16:19:24 日志中回零从 2117 ms开始，原始位置从 16714 变化到 22520 以上，约移动 20.2 mm，但看门狗在 2624 ms仍报告 `position_mm=-1` 无进展。
- 解决：回零阶段使用 `raw_position_ticks`，有效移动达到 16 tick 即重置进度计时；逻辑位置只用于原点建立后的普通运动。
- 状态：源码与文档已修改，待编译、烧录和回零实机验证。
- 遗留风险：16 tick 约 0.056 mm，编码器抖动阈值仍需结合多块电机确认。

## mode_failed 永久阻断所有恢复入口（2026-12-09，已修改待验证）

- 现象：速度环握手或电流环恢复失败后，位置、回零和清故障全部返回 `ESP_ERR_INVALID_STATE`，只能重启。
- 原因：位置目标和回零都检查 `!mode_failed`，清故障又要求 `mode_ready=true`，形成无法自行退出的闭环。
- 解决：模式失败不再阻止新位置、回零和清故障；驱动每 500 ms 自动重试，这些请求也会立即重新建立模式握手，模式失败和软件故障锁存分别上报。
- 证据：旧日志持续 `mode=0x02` 且无 `01 64` 控制帧，控制命令反复被拒；新日志中电流环实际切换只耗时约 47 ms，说明主要问题不是切换速度。
- 状态：源码与文档已修改，待编译和恢复流程验证。
- 遗留风险：若硬件持续拒绝模式切换，系统会保持零速并上报 `mode_failed`，不会伪装成已恢复；回零失败态另由 GPIO41 恢复状态机门禁。

## 随动失败清除高度基准导致触发被吞（2026-12-09，已修改待验证）

- 现象：桌高已经超过 2 cm，但某些恢复过程后没有执行小桌板内收，尤其容易误判为只有下降方向有效。
- 原因：随动失败时清除基准，下一次采样立即把当前高度设为新基准，已经满足阈值的高度变化被丢弃。
- 解决：失败时保留上一次成功基准，500 ms后重试；只有成功周期、关闭随动或人工取消才更新/清除基准。触发日志记录方向、基准、当前高度和带符号高度差。
- 状态：源码与文档已修改，待编译、烧录和上升/下降对称验证。
- 遗留风险：持续故障且高度一直超过阈值时，将按 500 ms 间隔重试并打印有限频率日志。

## 速度环堵转检测受速度门限和 moving 标志阻断（2026-12-09，已修改待验证）

- 现象：随动外伸遇阻后模式长期保持 `mode=0x02`，日志没有 `01 64` 控制帧、Iq 样本或堵转日志。
- 原因：通用检测要求速度绝对值不超过 5 rpm，机械堵转时速度反馈可能仍高于该值；外伸检测又依赖 `speed_loop_active`，而旧快照只在 moving/settling/homing 时置真。
- 解决：通用检测移除速度门限；`speed_loop_active` 改为真实速度环模式；速度环固定请求 Iq，新增位置无进展看门狗，并让电流环请求周期重发零速和模式切换。
- 证据：15:37 日志从约 78.8 s到 97.3 s持续 `mode=0x02`，控制帧和 Iq 样本均为 0；15:39 日志处于 `mode=0x01` 助力路径，未覆盖切换过程。
- 状态：源码与文档已修改，待编译、烧录和实机阻挡验证。
- 遗留风险：`8192 raw` 阈值仍缺少真实堵转 Iq 数据；本轮先用位置进度看门狗保证恢复，最终阈值需根据新日志标定。

## 多来源状态由入口各自维护导致显示不一致（2026-12-09，已修改待验证）

- 现象：手控数码管可能在命令被拒绝后提前显示新随动状态，BLE/adapter 修改状态后最长需要等待周期广播。
- 原因：手控器保存乐观显示值，控制层还保留随动和升降联动副本，BLE 只按 500 ms周期读取状态。
- 解决：服务层保持唯一权威状态；命令受理后发布统一状态变化事件，BLE 立即刷新；数码管每次显示都读取随动服务当前值。
- 状态：源码与文档已修改，待编译、烧录和多通道并发验证。
- 遗留风险：BLE 未连接时事件只更新内部队列，仍需依赖重连后的全量状态。

## 速度环软件边界停车后不会恢复电流环（2026-12-09，已修改待验证）

- 现象：小桌板到达外端或内端后，模式反馈长期停留在 `mode=0x02`，没有控制帧和 Iq 样本，手感像卡住。
- 原因：`desired_speed()` 的 `beyond_min/beyond_max` 分支只清除 moving，没有设置 settling，因此不会触发 `Target settled -> current loop`。
- 解决：边界停车统一进入 200 ms settling；电流环切换前要求零速反馈；键盘快照暴露 `current_loop_active`，随动等待确认后才完成。
- 证据：用户日志 16 次模式查询全部为 speed，`01 64` 控制帧和 Iq 样本数量均为 0。
- 状态：源码已修改，待编译、烧录和内外端停稳实机验证。
- 遗留风险：若零速反馈长期不到，驱动会保持 settling 并重发零速，不再静默停留在速度环。

## 随动目标被当前位置覆盖导致提前完成（2026-12-09，已修改待验证）

- 现象：随动外伸时容易一顿一顿，偶发在目标未真正到位时结束。
- 原因：服务每个 10 ms 周期把 `s_last_target_mm` 更新为当前位置，随后又用当前位置与该目标比较，误差恒为零。
- 解决：目标变量只由目标下发函数更新；加入 1 mm 死区、三帧中值滤波和 200 ms 到位稳定确认。
- 状态：源码已修改，待实机验证。
- 遗留风险：TOF 大幅跳变仍需根据实机数据调整滤波窗口。

## 随动不能直接中断物理回零后继续位置控制（2026-12-09，已修改待验证）

- 现象：桌面在小桌板物理回零途中停止时，如果继续使用位置目标，小桌板可能按错误原点运动。
- 原因：M0603 驱动物理回零被停止会清除原点并锁存回零失败；此时没有可信绝对位置。
- 解决：自动随动内收改用可中断的位置目标 0 mm，不打断已确认原点；真正回零中断时驱动立即失能等待，应用拒绝随动和行程目标，直到 GPIO41 稳定触发并由驱动重新确认电流环和原点。
- 证据：`drv_m0603b223_motor_stop()` 在回零等待或寻找阶段调用 `fail_homing("cancelled by stop")`，随后 `origin_valid=false`。
- 状态：源码已修改，待编译、烧录和回零中断、手动触限、恢复控制实机验证。
- 遗留风险：手动推动速度和限位稳定时间需要按实际机构确认。

## 一次性随动语义与持续桌高监控冲突（2026-12-09，已修改待验证）

- 现象：旧随动完成一次后自动关闭，无法在手动升降、档位切换和多轮桌高变化中持续工作。
- 原因：`complete_follow()` 成功后清除 `follow_enabled`，控制层还以一次性操作记录结束随动。
- 解决：随动保留 ON/OFF 模式；以稳定桌高为基准，变化达到阈值触发一轮内收和跟随，完成后等待下一次变化。SW6 改为首次显示状态、第二次切换。
- 证据：新状态机使用 `OD2_FOLLOW_WAIT_DESK_ACTIVITY` 保持待命，周期完成只更新基准，不关闭模式。
- 状态：源码已修改，待编译、烧录和多来源开关、低阈值、高阈值实机验证。
- 遗留风险：800 mm 阈值高于当前桌面实际最大高差约 591 mm，实际效果等同任意有效高度变化触发。

## 回零触限与速度环 Iq 遇阻共用电流峰值（2026-12-09，已修改待验证）


- 现象：回零本身运行在速度环，正常撞到 GPIO41 机械限位时会产生 Iq 峰值；若直接套用遇阻阈值，可能在限位去抖和原点确认前中断正常回零。
- 原因：遇阻检测和机械回零均依赖速度环高电流，但二者对 GPIO41 已触发状态的安全含义不同。
- 解决：回零过程中 GPIO41 已触发时排除遇阻累计；GPIO41 未触发但连续 3 个新鲜 Iq 样本超阈值时，停车、标记回零失败并失能。正常定位、档位和随动遇阻仍按各自流程停车；回零失败不再切电流环。
- 证据：`homing_failed` 会使应用进入故障态；当前恢复代码要求真实失能回帧及稳定 GPIO41 后才重新使能，恢复期间不调用助力输出。
- 状态：源码与文档已修改，待编译、烧录以及 GPIO41 正常触限、回零途中阻挡、定位/档位/随动遇阻实机验证。
- 遗留风险：高 Iq 样本确认次数固定为 3，Iq 新鲜度窗口为 100 ms，需结合实机通信抖动和机构堵转持续时间确认。

## 手控器童锁手势在现有硬件无法触发（2026-12-09，已修改待验证）

- 现象：手控器已有升+降长按 3 秒童锁逻辑，但实际按键永远不会进入该分支，童锁不可用，也没有对外的锁状态。
- 原因：GN1650 只输出同 SEG 的 KI1+KI2 专用组合码；旧业务映射把 KI2 定义为档位 1、KI4 定义为下降，导致升+降无法同时上报。
- 解决：按键业务定义对齐参考工程 od2，SW1/KI1=升、SW3/KI2=降、SW2/SW4/SW6=档位 1/2/3、SW5=随动，KI1+KI2 即升+降；升+降长按 3 秒切换童锁，上锁停止本机动作并关闭随动与升降联动，解锁只停止动作，切换后等待全部释放；控制快照新增 `hand_child_lock`，BLE 上报 `keypad_child_lock`，串口 `status` 同步回显。
- 证据：参考工程 od2 使用升降双键组合并上报根字段 `keypad_child_lock`；GN1650 规格书与现有驱动映射均表明只有 KI1+KI2 组合码。
- 状态：源码和文档已修改，待编译、烧录及组合键锁定/解锁、锁定期间本地屏蔽、远程命令可用、重启解锁实机验证。
- 遗留风险：本次同时互换了 SW2/SW3 和 SW5/SW6 的业务含义，需在实机确认六键功能、升+降手感与误触概率。

## 数码管桌高显示精度不足（2026-12-09，已修改待验证）

- 现象：桌高只按整数厘米显示，725 mm 显示 `72`，1 mm 级的高度变化在数码管上不可见。
- 原因：`update_display()` 直接使用 `(height_mm + 5) / 10` 取整，GN1650 驱动接口只接收三位字符，无法点亮小数点。
- 解决：不足 100 cm 时按毫米原值输出三位并叠加第 2 位小数点（`63.0`～`99.9`），达到 100 cm 后继续按整数厘米四舍五入（`100`～`122`）；驱动新增 `decimal_point_mask` 并纳入显示缓存比较。
- 证据：参考工程 od2 的 `encode_height()` 采用同一变精度方案；JCB35N 反馈字段本身为 1 mm 分辨率。
- 状态：源码和文档已修改，待编译、烧录和 630/725/999/1000/1005/1221 mm 边界实机验证。
- 遗留风险：运动中高度每变化 1 mm 就刷新一次显示，需实机确认读数稳定性；1000 mm 及以上仍为整数厘米。

## TOF 与随动安全距离未进入 BLE 状态（2026-12-08，已修改待验证）

- 现象：adapter 已创建 TOF 距离/错误码和 `follow_safe_distance_mm` 属性，但固件状态没有对应字段，设置安全距离也不会生效。
- 原因：BLE 状态组装未读取 TOF 服务，也没有 TOF 组件依赖；随动安全距离和一次随动目标距离均硬编码为 20 mm。
- 解决：BLE 上报三槽 TOF 距离和原始 `range_status`；安全距离进入命令、NVS、随动状态和最终目标计算，未安装槽统一使用 `-1/65535`。
- 证据：原 `send_state()` 无 TOF 字段，原 BLE 分发无 `keyboard_follow_safe_distance_mm` 分支，`FOLLOW_TARGET_DISTANCE_MM` 固定为 20。
- 状态：源码与文档已修改，待编译、烧录及 adapter 设置/回显、TOF 单槽和三槽状态、I2C 失败态实机验证。
- 遗留风险：近障但状态码为 0 时距离仍为无效，当前只通过 `too_close` 参与随动安全，不额外暴露专用错误码。

## 小桌板加速度、随动与清故障未真正进入 adapter（2026-12-08，已修改待验证）

- 现象：adapter 可生成加速度、随动和清故障字段，但固件既不解析加速度和清故障，也未上报原始电机故障码；随动仍以开关回显判断。
- 原因：固件缺少对应命令类型、驱动操作和状态字段；M0603 协议只有一个速度环加速度字段，没有独立减速度和清故障帧；BLE 状态每 500 ms 才发送，快速完成的一次性随动无法被旧开关回显捕获。
- 解决：加速度改用单一 `acceleration_ms_per_rpm` 原样下发；随动改为一次性 `follow_start` 并使用设备命令回执；清故障按反馈安全条件清除软件锁存，硬件仍报故障时拒绝；BLE 补充加速度、型号、错误码和随动状态。
- 证据：旧 `dispatch_legacy()` 没有加速度和 `keyboard_stepper_clear_fault` 分支，adapter 清故障门控依赖但固件未上报 `keyboard_motor_error_code`；驱动还可能出现硬件码已归零但 `fault_latched` 仍为真的情况，现统一映射为 `255`。
- 状态：源码与测试已修改，待编译、烧录及 adapter 设置、回显、随动回执和故障清除实机验证。
- 遗留风险：NVS 加速度保存会在电机空闲后完成；若设置后立即断电，可能保留旧值。

## adapter 速度配置字段不匹配且当前值未回显（2026-12-08，已修改待验证）

- 现象：adapter 已提供小桌板速度和 JCB35N 两项速度属性，但小桌板设置无法落到固件；adapter 也读不到三项当前配置值。
- 原因：adapter 下发 `keyboard_speed_rpm`，固件只解析 `keyboard_motor_target_speed_rpm`；BLE 状态组装未发送速度字段；M0603 回零还固定使用 40 rpm，与可配置速度不一致。
- 解决：固件统一识别并回显 `keyboard_speed_rpm`，桌面回显 `desk_speed_limit`、`desk_run_speed`；回零改用 `max_speed_raw` 并按速度计算超时，同时扩展跟随、键盘动作和档位在低速下的总超时；adapter 小桌板速度范围改为 1～210 rpm。
- 证据：原 `dispatch_legacy()` 仅查询旧目标速度字段，原 `send_state()` 不含速度配置；原回零路径直接使用 `HOMING_SPEED_RAW=400`。
- 状态：源码已修改，待编译、烧录和 adapter 设置、状态回显、掉电恢复、回零速度实机验证。
- 遗留风险：`0x13` 的控制器复位要求按用户确认暂不处理，实际生效时机仍需后续确认。

## 手控器档位保存成功缺少显示反馈（2026-12-08，已修改待验证）

- 现象：长按档位键完成保存后，数码管仍只显示桌高，用户无法确认当前保存的是哪个档位。
- 原因：控制层保存结果异步产生且原有命令结果载荷不含档位号，手控器也没有保存成功序号可供显示状态机消费。
- 解决：控制层仅对来源为手控器的档位 1～3 保存成功事件更新档位号和递增序号；手控器轮询序号并显示 `5-X`，亮灭各 200 ms、共三次后恢复桌高。
- 证据：`save_gear()` 在 NVS 保存成功后才返回成功，`execute_command()` 随后记录手控器保存结果；数码管段码表已支持数字和 `-`。
- 状态：源码已修改，待编译、烧录和档位 1～3 保存成功三次闪烁、保存失败无提示、闪烁后高度恢复实机验证。
- 遗留风险：200 ms 闪烁节奏和保存结果到显示的延迟需要在实机上确认。

## 随动完成后仍会补发最外端目标（2026-12-08，已修改待验证）

- 现象：日志中随动已经记录 `Follow completed success=1`，1 ms 后又出现一次 `target_um=225000`，外部表现为随动完成后仍在运动或未稳定结束。
- 原因：旧逻辑在同一个控制周期内先刷新外向目标，再检查位置是否达到最外端；完成日志使用目标值作为位置，也掩盖了实际位置与目标的差异。
- 解决：新增最大行程目标标记，在任何目标刷新之前判断 `command_max_mm-2 mm`；到达后先停止并完成，目标距离统一改为 20 mm，完成日志同时打印实际位置和目标。
- 证据：用户日志 287953 ms 到位并停止，287957 ms 完成随动，287958 ms 仍接受 `target_um=225000`。
- 状态：源码已修改，待编译、烧录和无目标伸出、TOF 未达到 20 mm、最外端完成及完成后续状态实机验证。
- 遗留风险：2 mm 容差需要结合机械位置重复性确认；如果结构回差较大，应继续按实机数据调整容差。

## BLE 重启后首轮回连 MTU 与安全状态未初始化（2026-12-08，已修改待验证）

- 现象：设备重启后 adapter 自动回连反复失败，日志短时间出现多次扩展广播重新启动。
- 原因：每次连接只把固件侧 MTU 重置为 23，没有主动发起 ATT MTU 交换；历史重启日志多次出现 `BLE MTU cannot carry fragment mtu=23`。同时固件只在常驻配对回调中处理旧 bond，没有主动恢复加密，也没有记录连接和断开原因。
- 解决：连接后主动发起安全和 MTU 流程；MTU 小于 160 时拒绝业务写且不生成状态通知，订阅后再次请求；记录连接地址、断开 reason、加密状态、订阅和 MTU；加密失败时清理当前对端失配 bond 并断开重连。
- 证据：历史日志在重启连接后出现 `BLE MTU cannot carry fragment mtu=23`；当前用户日志在约 9 秒内有 6 次 `extended advertise; instance=2`，但缺少连接和断开 reason。
- 状态：源码已修改，待编译、烧录和连续冷启动、软件重启、自动回连、MTU 160 以上、旧 bond 加密恢复实机验证。
- 遗留风险：目前仍需通过新日志确认 adapter 实际断开 reason；如果 Windows 在加密失败后不重新发起配对，还需要 adapter 侧配合清理缓存设备。

## 手控器 SW6 缺少一次性随动触发（2026-12-08，已修改待验证）

- 现象：一次性随动服务和控制层已经完成，但手控器 SW6 仍为空实现，本地无法启动随动。
- 原因：SW6 预留入口未发布 `OD2_CMD_FOLLOW_SET=true`，且控制层对手控器随动命令沿用旧的随动与联动联动逻辑。
- 解决：SW6 每次按下发布一次随动请求；控制层处理随动开启时保持当前升降联动状态不变，童锁则显式关闭随动和联动两项。
- 证据：一次性随动由 `FOLLOW_SET=true` 启动，并在完成序号更新后自动关闭；当前 GN1650 按键事件仅在稳定按下边沿调用一次。
- 状态：源码已修改，待编译、烧录和 SW6 单次触发、近距离直接完成、无目标伸出、随动与联动独立性实机验证。
- 遗留风险：随动执行期间再次按 SW6 会被控制层拒绝，需要实机确认按键反馈和后续重新触发行为。

## GN1650 档位键缺少短按与长按区分（2026-12-08，已修改待验证）

- 现象：SW3、SW4、SW5 原为预留空实现，无法运行或保存档位；档位 4 虽为保留档位，但外部命令仍会进入档位执行状态机。
- 原因：手控器没有档位按键按下时长状态，统一命令入口也没有对档位 4 做来源无关的保留处理。
- 解决：SW3/SW4/SW5 按 350 ms 区分短按运行和长按保存；档位 4 在统一命令入口直接完成空操作并返回成功，不改变当前档位状态。
- 证据：手控器按下事件只在该边沿触发一次，原预留处理未发布命令；`execute_command()` 是所有 USB、BLE、Mesh 和手控器命令的共同入口。
- 状态：源码已修改，待编译、烧录和短按、长按、按住后松开、档位 4 多来源空操作实机验证。
- 遗留风险：350 ms 从消抖后的稳定按下时刻计算，实际触发时刻会包含约 35 ms 按键消抖时间。

## M0603 位置窗口助力形成正反馈并往返失控（2026-12-08，已修改待验证）

- 现象：手推助力启动后电流在 `-800` 和 `+800` 间切换，速度达到约 -101～130 rpm，位置往返约 194 mm，最终回到限位后电流为 0。
- 原因：助力电流自身推动位置变化，200 ms 位置窗口又把该变化识别为新的手推方向，形成正反馈；120 ms 限位释放脉冲也没有解除限位，后续助力被限位保护关闭。
- 解决：当时按参考驱动改为速度符号决定 Iq 正负，位置使用解卷后的 `position_um` 安全范围；该直接满幅切换后续已由本文件顶部的滤波、回差和缓升方案替代。小桌板默认移动速度为 40 rpm，adapter 可修改为 1～210 rpm；后续已改为跟随、行程和回零共用该配置速度。
- 证据：5.6 秒日志中控制给定统计为 `-800` 85 帧、`+800` 49 帧、0 93 帧，速度反馈非零 121 帧。
- 状态：源码已修改，待编译、烧录和双向手推、限位释放及 180 rpm 助力上限实机验证。
- 遗留风险：位置上下限、速度上限和限位释放脉冲仍需按机构行程、手感和静态摩擦实测标定。

## 随动固定 20 mm 步长导致响应过慢（2026-12-08，已修改待验证）

- 现象：随动每次只移动约 20 mm，单步需要约 1.4～2.2 秒，下一步之间还会停顿 1 到数秒。
- 原因：旧状态机使用固定 20 mm 步长，并在小桌板 moving 时直接返回，必须等待每一步停止后才能重新计算；100 mm/90 mm 远距离回差进一步增加等待。
- 解决：距离随动改为一次性连续目标，使用 `当前位置 + TOF 距离 - 20 mm` 计算外向目标并每 50 ms 覆盖；距离不大于 20 mm 直接成功，无目标 500 ms 后伸出至 225 mm，完成或失败通过原 request_id 上报 adapter。
- 证据：日志中首次 TOF 为 642.4 mm，但目标仅从约 1.4 mm 移动到 20.5 mm；8 次单步到位时间均在 1.42～2.23 秒。
- 状态：源码已修改，待编译、烧录和一次性随动、无目标、近距离直接成功及 adapter 终态实机验证。
- 遗留风险：TOF 距离跳变可能造成过快的大目标更新，后续仍需按实机数据增加中值或稳定性过滤。

## GN1650 下降键无响应且升降长按提前停车（2026-12-08，已修改待验证）

- 现象：手控器上方向键可以动作，下降键无响应；方向键长按约短时后停止，无法持续升降。
- 原因：原映射把 SW2 下降的 `0x5F` 识别为 SW4，导致下降命令未发布；同时 JCB35N 要求升降命令每 200 ms 续发一次，当前代码只在按下时发送一次，控制盒约 500 ms 后自动停车。
- 解决：按原理图修正 SW2/SW3/SW4 和组合原始码映射；手控器按住方向键时每 200 ms 续发请求，桌面服务再按 200 ms 维持控制器通信，停止或松开后退出续发。
- 证据：原理图显示 SW2 接 KI4、SW3 接 KI2、SW4 接 KI5；GN1650 规格书在 DIG4 下分别返回 `0x5F`、`0x4F`、`0x67`。JCB35N 协议要求运行状态每 200 ms 续发升降命令，超时约 500 ms 自动停车。
- 状态：源码已修改，待编译、烧录和下降键、短按、长按、松开停止实机验证。
- 遗留风险：当前矩阵无法同时上报 SW1/SW2；已于 2026-12-09 对齐 od2 键位，KI1+KI2 即升+降，见上方童锁记录。

## M0603 电流环速度反馈为 0 且限位阻止手推助力（2026-12-08，已修改待验证）

- 现象：速度环抖动；电流环手推时没有助力，控制帧始终为零给定，速度反馈 `f1_raw` 始终为 0。
- 原因：新版电机仅在速度环提供有效速度反馈，电流环中即使位置有变化也返回速度 0；原助力阈值依赖速度，因此无法触发。回零限位触发时原逻辑直接禁止非零电流，使机构静止在限位后无法获得离开限位的初始助力。
- 当时解决：电流环同时读取速度和位置，速度符号决定助力方向，并增加限位释放脉冲；该限位释放方案后续已删除，现由顶部“上电已触限直接停稳确认”的实现取代。
- 证据：两份日志共 659 帧控制给定全部为 0，速度反馈全部为 0；位置在 1698～1715 tick 内抖动，100 ms 至 1 s 窗口净位移均不超过 15 tick，说明没有形成持续推拉位移。
- 状态：源码已修改，待编译、烧录和双向手推、限位释放、速度环低速抖动实机验证。
- 遗留风险：速度符号助力、位置安全范围、180 rpm 助力上限和限位释放脉冲仍需实机校准。

## M0603 参数同时保存在电机和 ESP32 会导致版本漂移（2026-12-08，已修改待验证）

- 现象：电机支持 `BD/FE` 保存自身 Flash，ESP32 又需要维护相同 PID 和电流参数，两个参数源可能不一致。
- 原因：直接依赖电机 Flash 时，ESP32 升级参数表或更换电机后无法保证实际运行参数一致。
- 解决：新增 ESP32 NVS 参数表作为唯一参数源；上电使能后逐项下发 8 段 P/I，电流和运动参数直接在 ESP32 状态机生效；`motorsave` 只保存 ESP32 NVS，不再调用电机 `BD/FE`。
- 证据：PID 表同时提供实时写入和 `BD/FE` 保存，但电机掉电会从自身 Flash 恢复；由上电重新下发可消除该依赖。
- 状态：源码已修改，待编译、烧录、掉电恢复和逐段调参实机验证。
- 遗留风险：首次未保存 NVS 时使用代码默认值；参数写入失败会阻止行程控制，仍需验证 16 帧下发重试和异常恢复。

## GN1650 初始化失败与 M0603 已回零后无法再次回零（2026-12-07，已修改待验证）

- 现象：手控器组件 id=7 启动失败，数码管和按键均不工作；档位 3、4 和串口档位在 phase=1 约 3.2 秒后报 `POSITION_NOT_REACHED`。
- 原因：当前 GN1650 的引脚定义、复位等待、初始化序列、总线时序和键码均与已实机验证的参考分支不同；M0603 在 `MOTOR_HOMING_DONE` 时把后续回零请求直接视为成功，实际没有产生走向限位的运动。
- 解决：GN1650 恢复 `DIO=GPIO5、CLK=GPIO6`、60 ms 复位、关闭显示后清四位 RAM、5/10 us 两线时序和参考键码；M0603 允许从 DONE 重新回零；上电已触发限位时直接停稳确认原点，不再主动外放。
- 证据：日志中手控器无任何 GN1650 初始化日志且组件失败；档位失败均在无需回零的档位 2 成功后出现，错误码固定为 `0x100A`。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：GN1650 外部上拉、显示段序、组合键及 M0603 限位去抖仍需实机复验。

## Windows 删除配对后设备旧 bond 阻止再次连接（2026-12-07，已修改待验证）

- 现象：Windows 删除设备配对后，设备端仍保存旧 bond；再次连接时新配对与旧密钥不匹配，连接持续失败。
- 原因：Windows 删除配对不会向设备发送删除命令；当前固件未处理 `BLE_GAP_EVENT_REPEAT_PAIRING`，与旧工程相比缺少冲突 bond 清理。
- 解决：在 GAP 回调中查询当前连接的 identity address，删除旧 peer bond 后返回 `BLE_GAP_REPEAT_PAIRING_RETRY`；安全等级下降时继续拒绝。
- 证据：旧工程 `app_ble_direct.c` 已实现相同恢复逻辑，当前工程只配置了 bonding 和 NVS 持久化，没有重复配对事件分支。
- 状态：源码已修改，待编译、烧录和 Windows 删除配对后重连验证。
- 遗留风险：JUST_WORKS 不提供 MITM 防护，仍需验证不同 Windows 地址类型和多次重复配对。

## M0603 残留速度导致位置到位仍持续上报运动（2026-12-07，已修改待验证）

- 现象：小桌板目标 90 mm，位置约 3 秒已稳定在 90.00～90.17 mm，但状态持续上报 `moving=true / motion=forward`，adapter 等待停止证据直到 25 秒超时。
- 原因：进入目标容差后内部运动标志已清除，但对外 `moving` 仍按 `speed_raw != 0` 上报；零速控制发送后不再要求新的控制反馈，残留非零速度可能长期不解锁。
- 解决：目标进入 ±1 mm 后进入独立 `settling` 状态并发送零速命令；位置连续稳定 300 ms 且零速命令已入队后清除对外运动状态，零速命令未入队时按 300 ms 重试。
- 证据：`desired_speed()` 在目标容差内返回零速，`drv_m0603b223_motor_get_telemetry()` 原实现仍将非零 `speed_raw` 并入 `moving`。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：300 ms 稳定窗口、±1 mm 容差和零速镜像确认方式仍需按实际机械响应复测。

## BLE 桌面目标初始值 0 不应作为有效高度上报（2026-12-07，已修改待验证）

- 现象：桌面空闲时实际高度 900 mm，但 `desk_target_height_mm` 上报 0，adapter 将整帧判定为 target invalid，导致 `state_ready=false`。
- 原因：JCB35N 状态只提供当前高度，不提供目标高度；桌面快照的 `target_mm` 零初始化，只有显式定高命令才会赋值。
- 解决：新增 `target_valid`，无目标时 BLE 上报 `null`，有目标时上报最近一次成功受理的定高值。
- 证据：`od2_desk_service_start()` 初始快照仅设置在线状态，`OD2_CMD_DESK_HEIGHT` 成功后才写入 `target_mm`。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：旧固件仍会发送 0，adapter 端兼容尚未增加。

## 问题1：文档中的行程和回零描述不能直接覆盖驱动代码
- 现象：部分文档对 M0603B223 行程、位置范围和回零描述与旧驱动实现不一致。
- 原因：产品规则和文档迭代不同步。
- 解决：协议、回零和位置换算以旧驱动代码为准；产品层另行限制正常外伸 225 mm，结构极限 230 mm 仅由外伸堵转认定。
- 证据：旧驱动使用 114 mm/圈、32768 刻度/圈和 GPIO41 低有效限位流程。
- 状态：✅
- 遗留风险：外伸堵转的 Iq 原始阈值和 500 ms 确认时间仍需实机标定。

## 问题2：BLE 直连与 Mesh 不能各自初始化 NimBLE
- 现象：旧工程按编译分支运行直连或 Mesh，不能直接满足并发要求。
- 原因：重复 Host、GAP 和广播生命周期会冲突；共享 Host 并发还会触发 ESP-IDF 控制器 `sch_arb.c 517` 断言。
- 解决：由 `od2_ble` 唯一管理 NimBLE Host、GAP 名称和主可连接广播；默认同时启动直连和 Mesh，并配套供应商控制器库；`CONFIG_APP_ENABLE_BLE_MESH=OFF` 仅保留作直连隔离。
- 证据：当前 `features.cmake` 默认 `ON`，Mesh 5.0 服务由 `bt_mesh_gatts_svcs_add()` 在 Host 启动前统一注册。
- 状态：🟡 源码和库已修改，待编译和实机验证。
- 遗留风险：共享 Host 并发仍依赖供应商 `lld_scan.o` 修补效果，必须完成冷启动、重复建链及持续收发验收。

## 问题3：GN1650 接口名称容易误认为标准 I2C
- 现象：主板 J11 网络名为 `IIC0_CLK/IIC0_DIO`，手控器芯片为 GN1650。
- 原因：GN1650 使用自定义两线同步协议，不遵循标准 I2C 地址和 ACK 语义。
- 解决：GPIO5/6 采用位时序驱动，不使用 ESP-IDF I2C master。
- 证据：手控器原理图和 GN1650 通信端口说明。
- 状态：✅
- 遗留风险：键值命令、段码极性和 ACK 时序仍需实机确认。

## 问题4：双 OTA 分区表不能从 0x2000 开始
- 现象：初始分区表把 `otadata` 放在 0x2000，会覆盖引导器或分区表保留区域。
- 原因：只按容量相加，没有考虑 ESP32-S3 启动器和默认分区表偏移。
- 解决：从 0x9000 开始放置 448 KiB NVS，`app0/app1` 分别对齐到 0x80000 和 0x440000，各 0x3C0000，表尾正好到 0x800000。
- 证据：静态计算总长度为 8 MiB，两个应用分区保持 64 KiB 对齐。
- 状态：✅
- 遗留风险：首次切换新分区表时必须同时烧录 bootloader、分区表和完整固件。

## 问题5：驱动快照反向依赖应用契约
- 现象：M0603 驱动初始直接返回 `od2_tray_snapshot_t`，并通过 CMake 依赖 `od2_contracts`。
- 原因：把产品状态枚举放到了驱动边界。
- 解决：驱动返回 `od2_m0603_snapshot_t`，由 `main/od2_m0603_driver_adapter.c` 在组合根转换为应用快照；目标上限读取注册驱动元数据。
- 证据：`drivers/od2_m0603/CMakeLists.txt` 不依赖应用契约，应用层不含具体型号。
- 状态：✅
- 遗留风险：更换电机后仍须按实际驱动能力配置普通上限和结构极限。

## 问题6：数码管不能常驻显示调试信息
- 现象：初版按故障、档位、进度和托盘位置切换三数码管内容。
- 原因：把调试提示和桌高显示混在一起。
- 解决：三数码管固定显示桌高，不足 100 cm 时以 0.1 cm 显示，只有高度无效时显示 `---`。
- 证据：`od2_hand_controller` 显示函数只读取桌面高度快照。
- 状态：✅
- 遗留风险：显示刷新频率、段码极性和三位数字排列需实机确认。

## 问题7：OTA 镜像不能依赖 App 连接后才确认
- 现象：初版仅在 BLE 状态发送成功后标记镜像有效，升级后未连接 App 的设备可能在下次重启被回滚。
- 原因：把镜像健康确认绑定到了可选通信路径。
- 解决：新增公开确认入口，主程序在核心组件启动完成后主动标记运行镜像有效；BLE 状态路径保留幂等确认。
- 证据：`app_main` 在启动完成前调用 `od2_ble_confirm_running_image()`。
- 状态：✅
- 遗留风险：当前确认条件为运行应用完成组合根启动，后续如增加关键自检应纳入确认门禁。

## 问题8：距离跟随和升降联动被错误合并
- 现象：初版收到 `keyboard_follow_mode` 时同时修改跟随和联动开关，远程单独控制一项会破坏另一项。
- 原因：未保留旧产品的双开关语义。
- 解决：应用层分别保存两个开关；远端和串口分别控制，手控器 SW6 只触发一次性随动，不修改升降联动。
- 证据：`execute_follow_command()` 处理随动开启时保留当前升降联动状态；童锁通过独立命令关闭两项。
- 状态：✅
- 遗留风险：SW6 接入一次性随动后，实机需覆盖本地触发、远程单独开关和断线后的状态一致性。

## 问题9：TOF 数量不能硬编码为 3
- 现象：当前硬件只安装一颗 TOF，但驱动、采样服务和跟随逻辑曾固定遍历三槽，联动还固定使用中间槽。
- 原因：把旧工程三 TOF 配置误当成当前硬件事实。
- 解决：恢复 `CONFIG_APP_TOF_SENSOR_COUNT` 并在 `features.cmake` 配置为 1；驱动单槽不启用菊花链；服务和跟随按实际槽数遍历，联动单槽使用 `slot[0]`。
- 证据：`drv_gp2ap04vt_sensor_cnt()`、`od2_tof_status_t.slot_count` 和跟随健康槽选择均使用运行时实际数量。
- 状态：✅
- 遗留风险：切换到多 TOF 时需同时确认 GPIO40 菊花链接线和地址分配。

## 问题10：应用层不应出现具体驱动型号
- 现象：初版应用层存在 `od2_motor_api`、`od2_motor_m0603` 和 M0603 名称。
- 原因：把小桌板产品抽象和具体驱动适配都放在了应用层。
- 解决：小桌板应用统一命名为 `od2_keyboard`；通用操作表由 `od2_contracts` 定义；具体适配只在 `main` 组合根，`od2_keyboard_start()` 初始化时接收驱动描述。
- 证据：`rg -ni "motor|M0603" applications` 无匹配。
- 状态：✅
- 遗留风险：更换驱动时需新增对应驱动和组合根适配，不修改键盘应用状态机。

## 问题11：独立速度参数会被档位 blob 覆盖
- 现象：AppStored 先读取 `tray_speed`，随后又无条件用档位 blob 内速度覆盖，导致单独保存的速度失效。
- 原因：旧兼容字段和当前独立键同时存在，却没有优先级判断。
- 解决：记录独立速度键是否有效；有效时保持独立值，仅在键不存在时使用 blob 兼容值。
- 证据：`od2_app_stored_load()` 使用 `has_saved_speed` 决定最终速度来源。
- 状态：✅
- 遗留风险：NVS 旧键名继续保留，避免升级后丢失已保存参数。

## 问题12：动作失败曾无法报告且阻塞后续控制
- 现象：档位或独立动作在受理后遇阻停止时，adapter 先收到已受理，之后没有关联原请求的执行失败；键盘故障还可能永久拒绝位置命令。
- 原因：控制层只有一次性分发结果，没有动作终态记录，键盘和桌面又把故障状态当成命令入口锁。
- 解决：为桌面、键盘和档位分别建立动作记录；终态失败通过 `OD2_EVENT_OPERATION_OUTCOME` 上报；BLE 使用 `related_request_id` 关联原请求；故障状态不再永久阻断新命令。
- 证据：挡停、驱动错误、目标未达、超时和替代分别映射为稳定 OS 错误码，命令终态由控制任务根据真实快照更新。
- 状态：✅
- 遗留风险：3 s 无运动判定、65 s 单轴超时和 95 s 档位超时需结合实机响应时间复核。

## 问题13：固件状态契约与 adapter 动作事件关联不一致
- 现象：adapter 能发现 BLE 设备，但固件缺少 `desk_motion` 等字段时状态会被丢弃，设备无法进入 `state_ready`；执行失败事件也只停留在 adapter 日志层。
- 原因：固件只发送旧 LegacyObject 字段，adapter 已要求原生语义别名、档位协议和 Action 编号；BLE 外层请求号不能直接匹配 adapter Action 编号。
- 解决：固件补齐 LegacyObject 状态字段和 `gear_action`，Action 命令携带 `action_id`；adapter 将设备终态先入有界队列，再由主线程匹配 Action，失败后保留同轴到停稳证据再释放。
- 证据：adapter `shadow_state_valid()` 要求 `desk_motion`，`desk_gear_action` 要求 protocol 1；新增测试覆盖设备失败后止损和下一笔控制。
- 状态：✅
- 遗留风险：Windows 实际 ATT MTU、设备失败事件到达时序和真实机械停稳时间需实机验证。

## 问题14：ESP-IDF 6.0 对旧式 C 写法和组件依赖更严格
- 现象：固件首次完整构建出现 `TaskHandle_t` 未定义、枚举成员使用浮点常量、BLE Mesh 上下文 const 不匹配、USB Serial/JTAG 头文件或组件依赖缺失，以及协议变量与参数重名。
- 原因：旧工程写法依赖旧版 ESP-IDF 的间接包含、宏行为或旧组件边界，升级到 ESP-IDF 6.0.1 后不再兼容。
- 解决：显式包含 `freertos/FreeRTOS.h`；将跟随步长改为静态常量；移除不兼容的 const；补充 `esp_driver_usb_serial_jtag` 依赖；修正协议局部变量命名和 USB JTAG 配置类型。
- 证据：`idf.py build` 完成，`build/od2_new.bin` 为 `0xaf4c0` 字节，最小应用分区剩余 82%。
- 状态：✅
- 遗留风险：升级 ESP-IDF 主版本时仍需重新完整构建并复核组件依赖。

## 问题15：desk adapter 与本地 C SDK API 版本不一致
- 现象：adapter 源码编译通过，但 BLE 入口链接编译阶段引用已删除的 `novos_file_config_reader_t`、`novos_zenohc_options_t` 和 `novos_log_configure()`。
- 原因：`novos-core-minimal` 的 C SDK 已改为文件配置预加载、环境变量建链和首次调用读取日志级别，adapter 入口仍停留在旧 API。
- 解决：在 adapter 内改用 `novos_file_config_prepare()` 解析原 `desk-ble.conf`，用 `novos_zenohc_open_from_env()` 建链，并删除旧日志配置调用；路径键继续由 SDK 相对配置文件目录解析。
- 证据：`scripts/build_ble.ps1` 成功生成 `novos-adapter-desk-c.exe` 和 `desk-ble-winrt.dll`；BLE 模式全量单元测试输出“全部测试通过”。
- 状态：✅
- 遗留风险：升级 SDK 后应检查文件配置键表和 Zenoh 环境变量契约，避免运行时配置语义漂移。

## 问题16：BLE 5.0 Mesh Host 启动前缺少 GATT 服务注册
- 现象：设备烧录后直连 GATT 启动，随后在 `bt_mesh_gatt_init` 触发断言并输出 core dump，串口关闭重开后看似没有自动重启。
- 原因：`CONFIG_BLE_MESH_USE_BLE_50=y` 时，ESP-IDF 要求 NimBLE Host 启动前调用 `bt_mesh_gatts_svcs_add()`；当前代码先启动 Host，再执行 `esp_ble_mesh_init()`。
- 解决：在直连 GATT 注册完成、NimBLE Host 启动前调用 `bt_mesh_gatts_svcs_add()`，参考 `oc2_esp` 的直连与 Mesh 共用 Host 顺序。
- 证据：日志明确输出 `assert failed: bt_mesh_gatt_init adapter.c:2552 (g_gatts_svcs_add)`，且 ESP-IDF 源码在断言处检查 Mesh GATT 服务已提前添加。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需重新编译烧录后实机确认直连、PB-GATT 配网和 Proxy GATT 可同时稳定运行。

## 问题17：USB 调试终端未复用参考工程的命令注册架构
- 现象：输入 `help` 后终端无帮助输出，非法短命令可输出；当前控制台还把桌面、键盘和跟随业务直接耦合在一个文件中。
- 原因：`help` 文本为 703 字节，但发送环形缓冲只有 512 字节并采用一次性写入；同时没有采用 `OA_RC_P0.5/debug_console` 的命令注册、提示符和逐行输出结构。
- 解决：终端改为通用命令注册表，业务命令由 `od2_control_console.c` 注册并经系统通知组件执行；输出使用逐行 stdout，输入按可打印字符拼接并支持回显、退格和 CR/LF/CRLF。
- 证据：参考工程使用 `debug_console_register_command()` 和模块自注册；当前旧实现将 703 字节帮助一次写入 512 字节 RingBuffer。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需确认 USB Serial/JTAG 在常用串口工具下提示符、退格和命令输出显示正常。

## 问题18：事件通信未使用 sys_notify，且误用旧工程日志判断启动策略
- 现象：当前工程曾使用单体 `od2_event_bus` 在 Broker 任务直接执行订阅回调，没有组件自有队列、请求响应事务和定时事件；用户提供的 `devices` 阶段失败日志实际来自旧工程 `libernovo-desk`。
- 原因：首版以低资源占用为目标简化了 OA_RC 事件架构；同时未先核对日志中的 `Project name` 和启动入口，误把旧工程行为归到 `OD2_NEW`。
- 解决：适配 `OA_RC_P0.5/applications/sys_notify` 为 `od2_sys_notify`，控制、BLE 和 Mesh 绑定各自静态队列并在自身任务中消费；旧 `od2_event_bus` 已删除。
- 证据：旧日志显示 `Project name: libernovo-desk`，旧入口在 `app_startup_start()` 失败后永久阻塞；当前产物显示 `Project name: od2_new`，当前 `app_main` 对每个组件结果调用监督记录后继续。
- 状态：🟡 编译已通过，待实机验证。
- 遗留风险：需确认系统通知资源水位、订阅回调任务归属和各组件失败后的降级行为。

## 问题19：新固件广播字段位置与旧工程和 Adapter 扫描约定不一致
- 现象：Windows 原生扫描能看到 `OD_02396E`，但 Adapter 扫描候选为空；旧工程设备可被发现。
- 原因：旧工程主广播携带 Desk Service UUID，scan response 携带名称；新工程将名称和 UUID 位置反转，WinRT 广播对象未暴露 scan response 中的服务 UUID。
- 解决：历史上曾恢复为“主广播 UUID、扫描响应名称”。当前按参考工程要求改为“主广播 `OD_<完整MAC>`、扫描响应 Service UUID”，Adapter 必须通过主动扫描解析扫描响应。
- 证据：直接 WinRT 扫描输出 `OD_02396E service=0`；修正 Adapter 后扫描探针输出 `ble:p:C49E7E02396E`。
- 状态：🟡 固件已修改，待烧录复扫；旧“主广播 UUID”布局已被当前要求覆盖。
- 遗留风险：需确认 OD2 Adapter 能从扫描响应发现并选择设备，并复测配对、连接、MTU 和状态读取。

## 问题20：M0603 位置直接使用圈数且软件重启后回零前置初始化失败
- 现象：小桌板当前位置与机械位置不一致；执行软件 `reboot` 后日志出现 `Registered keyboard driver start failed: ESP_FAIL`，没有再次出现 `Homing requested`，也没有触发 GPIO41 回零限位。
- 原因：当前驱动每帧直接采用 `revolutions * 32768 + position_raw`，缺少旧项目的连续增量解卷和跳变保护；限位输入没有时间窗去抖。供电桥在 `nRESET/nSLEEP` 仍为低电平时检查 `nFAULT`，容易在软件重启阶段误判并放弃驱动启动。启动回零速度还错误地使用 40 rpm。
- 解决：供电桥改为先释放复位和睡眠、等待 1 ms 后再确认无故障；驱动补回位置解卷、增量合理性检查、异常后重新回零、50 ms 限位去抖和停稳重试；启动回零改为 10 rpm，键盘应用持续重试回零直到原点、故障或超时。
- 证据：原日志显示平台资源 `desk=1 tray=1 limit=1 adc=1` 后约 1 ms 驱动启动失败，未进入成功路径固定的 100 ms 上电等待；原回零日志明确为 `retract at 40 rpm`。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：位置精度还依赖电机反馈稳定性、GPIO41 机械安装和实际速度标定；若异常跳变仍出现，需要结合新增的位置反馈跳变日志继续采集原始圈数和单圈位置。

## 问题21：BLE 直连与 Mesh 并发触发控制器断言
- 现象：adapter 发起连接后输出 `BLE_ERR_MEM_CAPACITY`，随后 `BLE assert sch_arb.c 517`，CPU0 Interrupt WDT 并复位。
- 原因：ESP-IDF 6.0.1 控制器在直连连接、Mesh 持续扫描和扩展广播实例并发时进入错误调度路径；回溯位于 `lld_scan`、`sch_arb` 和 RW BLE ISR。
- 解决：替换供应商 ESP32-S3 控制器库，默认开启 Mesh；按参考顺序注册服务，恢复 Mesh 初始化后的直连首选 MTU，并把共存直连广播间隔设为 200～250 ms。
- 证据：供应商 `libbtdm_app.a` 的 101 个对象中仅 `arch_main.o`、`lld_scan.o` 与 IDF 原库不同，后者三个扫描调度函数大小发生变化；原库已备份。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：供应商库为黑盒二进制，尚未证明 ABI 和并发稳定性；需实机覆盖冷启动、Windows 重复建链、Mesh 配网及持续收发。

## 问题22：TOF 无目标原始值被打印且有效距离不可见
- 现象：无目标时日志反复出现 `range=2222`，识别到有效目标时没有毫米距离输出。
- 原因：有效帧日志使用 `APP_LOGD`，但固件最大日志级别为 INFO；无效帧告警直接打印厂商原始 `range`，且没有区分目标变化。
- 解决：移除无效帧和量程外原始值日志；有效滤波距离首次出现或变化达到 1 mm 时用 INFO 打印，目标丢失后重新捕获会再次立即打印。
- 证据：`read_slot_impl_()` 原顺序为无条件 `APP_LOGD("Range=...")`，随后对无效状态按秒打印 `range=%d`；当前仅在 `distance_valid=true` 后调用变化日志。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：若地址 `0x29` 的 I2C 初始化仍失败，不会产生距离日志，需要先排除接线、供电和上拉问题。

## 问题23：随动从无目标恢复后不启动
- 现象：随动已受理，目标重新出现后小桌板没有发出第一步；日志中的距离常在 70～120 mm 间变化。
- 原因：普通跟随只在距离大于 100 mm 且连续稳定 1 s 后伸出，24～100 mm 仅进入运行态；距离每次低于 100 mm 都会清零稳定计时。
- 解决：增加目标出现/丢失边沿检测，重新捕获目标后立即允许一次 20 mm 伸出；远距离触发改为 100 mm 启动、90 mm 取消的回差。
- 证据：原实现无目标分支直接回到预检查，重新出现有效距离后仍受 100 mm 和 1 s 条件限制。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：目标丢失期间仍需停止小桌板；重新捕获后的第一步仍受桌面运动、近障、回零和电机故障门禁限制。

## 问题24：M0603 速度环加速度使用协议默认值
- 现象：速度环冲击偏硬，速度指令使用加速度字段 `0`。
- 原因：控制帧固定写入 `frame[6]=0`，规格书中 0 等价于默认 `1 ms/rpm`。
- 解决：将控制帧加速度字段改为 `6 ms/rpm`，减缓启动、换向和随动分段运动冲击。
- 证据：控制帧构造位置为 `m0603b223_proto_build_control()` 的 DATA[6]。
- 状态：🟡 代码已修改，待编译和实机验证。
- 遗留风险：该参数作用于所有速度环控制帧，包括回零和位置控制输出，最终手感需实机确认。

## 问题26：M0603 串口母线电流未读取导致电流恒为 0
- 现象：`status`/BLE 的 `keyboard.current_ma` 恒为 0，无 `Motor total current` 日志；GPIO16 已固定给压力膜 A 路后旧 ADC 采样路径恒失败。
- 原因：`sample_bus_current()` 每 20 ms 从固定返回 false 的 `bsp_tray_m0603b223_read_current()` 刷新 `bus_current_valid/bus_current_ma`；控制帧次反馈槽固定只请求 `IQ_CURRENT` 或 `POSITION`，从未请求 `BUS_CURRENT(0x02)`，串口解析函数无输入。
- 解决：删除 M0603 电流 ADC 残留（`sample_bus_current()`、相关计时字段、平台 `read_current()` 接口及结构体）；控制帧次反馈槽恢复在 Iq/位置与母线电流间交替；`update_bus_current_sample()` 按 `raw × 4000 / 32767` 换算无符号绝对值 mA，`poll()`/`get_telemetry()` 按串口反馈新鲜度刷新 `bus_current_valid`，反馈超时调整为 250 ms；首次收到打印 `Motor bus current feedback online`。
- 证据：`drivers/od2_m0603/drv_m0603b223_motor.c` 的 `next_control_secondary_feedback_type()`、`update_bus_current_sample()`、`bus_current_feedback_fresh()`、`poll()`；`platform/od2_platform/src/od2_platform.c` 已无 `read_current()`；`platform/od2_platform/include/bsp_tray.h` 已删除电流结构体和声明。
- 状态：源码与文档已修改，待用户编译烧录和实机验证。
- 遗留风险：次反馈槽交替使 Iq/母线样本间隔约翻倍，需实机确认 Iq 遇阻时序及 `Motor total current` 周期；GPIO16 仅归压力膜 A 路，不得再被其他模块复用。

## 问题25：压力膜与 M0603 电流采样共用 GPIO16
- 现象：新板 GPIO16 同时被 M0603 电流采样和压力膜 A 路引用，二者不能同时工作。
- 原因：参考工程压力膜固定使用 A=GPIO16、B=GPIO15（ADC2 通道 5/4），而当前驱动把 GPIO16 作为 M0603 供电电流 ADC。
- 解决：GPIO16 固定分配给压力膜 A 路，ADC2 改为压力膜双路 12 bit/12 dB；M0603 电流 ADC 不再初始化，后于 2026-12-17 彻底删除 `bsp_tray_m0603b223_read_current()` 接口，电流全部改为串口反馈解析（见问题26）。
- 证据：`platform/od2_platform/src/od2_platform.c` 的 ADC 初始化和 `bsp_tray_m0603b223_init()` 条件；GPIO16/15 对应 ESP32-S3 ADC2 通道 5/4。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：压力膜 A 路电压不得被当作电流读取；GPIO16 仅用于压力膜 A 路。

## 问题26：BLE Mesh Node 未声明 Static OOB 导致配网被拒绝
- 现象：Provisioner 建立 PB-GATT 链路并读取 Node 能力后，以 `Provisioning rejected: Static OOB required` 关闭链路；设备侧未收到网络信息，也未进入 AppKey 和 Vendor Model 配置。
- 原因：配网器强制要求 Static OOB，而 OD2 的 `esp_ble_mesh_prov_t` 只配置了完整 UUID，没有设置 `oob_type`、`static_val` 和 `static_val_len`。
- 解决：新增与配网器一致的 HMAC-SHA256 Static OOB 派生，在蓝牙 MAC 写入 UUID 后、`esp_ble_mesh_init()` 前完成派生，并在配网能力结构体中声明静态 OOB 和十六字节值。
- 证据：Provisioner 日志的能力协商拒绝原因与 OD2 原配网结构体缺少 Static OOB 字段一致；现有 UUID `321098c377bca0c20000000000000000` 与候选设备一致。
- 状态：源码已修改，待编译、烧录和实机验证。
- 遗留风险：派生密钥或完整 UUID 任一侧不一致都会转为后续认证失败；禁止打印实际 OOB 内容。

## 问题27：PB-GATT 按全局首选 MTU 分段导致公钥被截断
- 现象：Static OOB 能力协商已通过，但 Provisioner 在公钥阶段报 `Invalid length 18 for type 0x03` 并断开链路。
- 原因：ESP-IDF 6.0.1 的 `bt_mesh_gatt_get_mtu()` 返回全局 `ble_att_preferred_mtu()`；OD2 直连将首选 MTU 恢复为 512，而 PB-GATT 实际连接 MTU 为 23，Mesh 误按完整包发送公钥并被 NimBLE 截成二十字节。
- 解决：参考 OC2 的构建期修补，将 `bt` 组件编译源中的 `nimble_host/adapter.c` 替换为构建目录生成的副本，使 `bt_mesh_gatt_get_mtu()` 返回 `ble_att_mtu(conn->handle)`，失败时回退默认 MTU 23。
- 证据：设备日志显示 PB-GATT `mtu=23`；配网器随后收到的类型 `0x03` 长度正好为 18，即二十字节通知去掉 Proxy PDU 头和类型字节后的尺寸。
- 状态：源码已修改，待重新配置、编译和配网验证。
- 遗留风险：该 CMake 补丁精确匹配 ESP-IDF 6.0.1 `adapter.c`，升级 ESP-IDF 后会主动中止构建，必须重新对照参考工程复核。

## 问题28：清理后立即广播导致对端用旧绑定回连
- 现象：SW5 清理本地直连密钥和 Mesh 信息后立即恢复广播，电脑仍按旧绑定发起连接，设备进入安全恢复并连续断开。
- 原因：Adapter 和 Windows 的系统解绑需要时间，设备在本机删除完成后立即恢复广播，形成双方状态不同步窗口；同时控制器最大活动数为 6，Mesh 重连时多次出现 `err 519`。
- 解决：直连本地清理和 Mesh Reset 完成后分别等待两秒再恢复对应广播；控制器最大活动数提高到 10，为并发广播、扫描和连接预留槽位。
- 证据：日志在首次清理后立即恢复 instance=2，随后电脑连续三次以 `encryption change status=7` 失败；同一时段出现 79 次 `BLE_ERR_MEM_CAPACITY`。
- 状态：源码已修改，待重新编译、烧录和实机验证。
- 遗留风险：两秒延迟只能降低竞态概率，不能证明 Windows 系统解绑已完成；内部 RAM 额外占用约 3.3 KiB，需观察两个资源周期的最低堆值。

## 问题29：小桌板遇阻切回电流环期间被急停清队列导致模式切换卡死
- 现象：2026-12-18 18:36:34 档位 2 外伸到 184.38 mm（目标 185.5 mm）触发 `speed loop progress stall` 后，日志出现 `Motor mode switch start: from=2 to=1 reason=speed loop progress stall`，但之后不再出现 `Motor mode switch confirmed: mode=1`、`Motor mode switch failed` 或 `Current loop restored`；电机模式反馈持续 `mode=0x02 state_raw=0x01 enabled=1 fault=0x00`，`speed_loop_active` 与 `current_loop_active` 均为 0，TX 只剩 `01 74`/`01 75` 查询帧，没有 `01 64` 控制帧和 `01 A0` 模式帧，小桌板不再响应且未切回电流环。
- 原因：直接证据链：`drv_m0603b223_motor_speed_loop_stall_stop()` 调用 `request_loop_mode(CURRENT)`，清空 TX 队列、置 `mode_switch_phase=MODE_SWITCH_DISABLING` 并把 DISABLE 帧（`01 A0 09`）入队，但该帧要等 link_task 下一轮 `drv_m0603b223_motor_poll()` 末尾的 `send_queued_frame()` 才发出；同一轮之后 `od2_control::tick_gear()` 看到 `keyboard.outer_limit_reached` 立即下发 `OD2_CMD_KEYBOARD_EMERGENCY_STOP`，经 `od2_keyboard_emergency_stop()` → `LINK_COMMAND_EMERGENCY_STOP` → `drv_m0603b223_motor_stop()`，在原 `motor_.comm.tx.count = 0U` 处把队列中唯一的 DISABLE 帧删掉；随后 `request_loop_mode(CURRENT, "motion stop")` 因 `desired_mode==CURRENT && phase==DISABLING` 提前返回，不再补发 DISABLE。`send_queued_frame()` 的 `DISABLING→DELAY` 推进只在真正发送失能帧时触发，而 `process_mode_control()` 的 `case MODE_SWITCH_DISABLING: return;` 无超时、无重发，状态机永久停在 DISABLING，`speed_mode_ready()`/`current_mode_ready()` 均为假，速度环和电流环分支都无法进入。
- 解决：`drivers/od2_m0603/drv_m0603b223_motor.c`：1) `drv_m0603b223_motor_stop()` 在 `desired_mode==CURRENT` 且 `mode_switch_phase` 处于 `DISABLING/DELAY/ENABLING/MODE` 时保留在途模式切换，只清零运动标志并输出 `Motor stop follows active current-mode switch: phase=%u`，不再清空 TX 队列或重复入队刹车帧；2) `process_mode_control()` 的 `MODE_SWITCH_DISABLING` 分支增加失能帧检查：队列中已有 DISABLE 帧则顺延计时，缺失则重发并输出 `Motor disable frame resent: retry=%u queued=%u`，重试达到 `MODE_COMMAND_RETRY_MAX` 后置 `MODE_SWITCH_FAILED`、上报 `Motor mode switch failed: disable frame retry exhausted` 并清理运动。
- 证据：日志 `log_20261218183555.log` 行 923-929（44308 模式切换开始、44309 遇阻停车、44312 外端锁存、44315-44317 档位故障），18:38:20 后 TX 统计仅 `01 74`/`01 75`、模式反馈固定 `mode=0x02 enabled=1`；代码路径 `drv_m0603b223_motor.c` 的 `request_loop_mode()`、`process_mode_control()`、`drv_m0603b223_motor_stop()`、`send_queued_frame()`，以及 `od2_control::tick_gear()`、`od2_keyboard_emergency_stop()`、`od2_m0603_link.c` 的 `LINK_COMMAND_EMERGENCY_STOP` 分支。
- 状态：✅ 2026-12-21 COM5 实机自测通过：档位 2 外伸阈值 150 raw 于 13.161 mm 触发外伸母线遇阻，日志出现 `Motor stop follows active current-mode switch: phase=1`（压力接管时为 phase=2），随后 `Motor mode switch confirmed: mode=1` 与 `Current loop restored`（102～118 ms），无 `Motor disable frame resent`、`Motor mode switch failed` 或 `DISABLING` 卡死；恢复阈值档位 2 并回零后状态正常。
- 遗留风险：本次仅修复模式切换队列/丢帧问题；物理上为何在 184.38 mm 处推进停滞（阻力、机械限位或电机输出）日志证据不足，需单独验证；`DISABLING` 重发分支未在丢帧场景单独触发验证。

## 问题30：小桌板近目标低速停滞被进度看门狗误判为外端防撞
- 现象：`log_20261218193453.log` 中母线阈值已改为 600 raw，触发时 `bus_raw` 仅 5～81 raw，但 11 次打印 `Speed-loop progress stall`，位置停在 184.154～184.456 mm（目标 185.5 mm），速度仅 -0.1～-0.6 rpm；随后出现 `Keyboard outer limit active` 和档位 `0x1003` 外端故障；`iq_raw` 仅作为诊断字段打印。
- 原因：进度看门狗在目标前 20 mm 内要求 300 ms 推进 0.5 mm；`desired_speed()` 的 `speed = -(error / 50)` 在误差 1.0～1.35 mm 时仅给定约 2.0～2.7 rpm，实际被静摩擦卡在到位容差边界 184.5 mm 之前；看门狗对外伸进度停滞无条件置 `outer_limit_reached=true` 并记录 `OUTER_BLOCKED`，把低速未到位误报为外端结构极限；同时 `prv_record_motion_failure()` 忽略 `cycle_id==0` 的普通定位目标，档位流程无法感知受阻。
- 解决：按用户确认的 A+B 方案修改：1) `drivers/od2_m0603/od2_m0603_link.c` 的 `update_speed_loop_progress_stall()` 保留看门狗停车并切回电流环，但统一记录 `OD2_M0603_MOTION_BLOCKED`、不再锁存 `outer_limit_reached`，新增日志 `Progress stall classified as blocked`；`prv_record_motion_failure()` 允许普通定位 `cycle_id==0` 记录运动失败并输出 `Motion failed cycle=...`。2) `applications/od2_control/src/od2_control.c` 的 `service_keyboard_operation()` 和 `tick_gear()` 消费 `keyboard.motion_failure`，受阻时结束操作/档位并以 `OD2_ERROR_POSITION_NOT_REACHED` 上报，不再等待超时或按外端故障处理。3) `drivers/od2_m0603/drv_m0603b223_motor.c` 的 `desired_speed()` 为普通定位近目标增加最低爬行速度 `POSITION_CREEP_MIN_SPEED_RAW=60`（6 rpm），仅在比例速度低于该值且未进入 ±1 mm 容差时生效，并通过 `creep_active` 状态变化打印 `Position creep state changed`。
- 证据：日志 `log_20261218193453.log` 19:35:13 / 19:35:46 / 19:35:50 / 19:37:42 等 11 次进度遇阻的 `position_mm/velocity_rpm/bus_raw/iq_raw`；代码 `od2_m0603_link.c` 的 `update_speed_loop_progress_stall()`、`prv_record_motion_failure()`，`od2_control.c` 的 `tick_gear()`、`service_keyboard_operation()`，`drv_m0603b223_motor.c` 的 `desired_speed()`；当前分支无 Iq 触阻判定。
- 状态：✅ 2026-12-21 COM5 实机自测通过：`keyboard 80/102/185/225` 与 D2 `KEYBOARD_POSITION 185.5` 均以 `Position creep state changed: active=1 speed_raw=-60` 进入 ±1 mm 并 `Target settled`（79.710/101.639/184.644/224.225/185.058 mm），无进度停滞和外端故障；1 rpm 低速合成触发时日志为 `Motion failed cycle=0 reason=2`、`Progress stall classified as blocked: cycle=0 outward=1 near_target=1`、`Keyboard operation ended by motion failure: reason=2 outer=0`，状态 `outer_limit=0`、`fault=0x00`，未锁存外端；外伸母线遇阻（阈值 150）仍按结构极限锁存并上报 `0x1003`，回零后锁存清零。
- 遗留风险：最低爬行速度 60 raw 为初步取值，本次未做真实机械阻挡测试，档位受阻 `Gear keyboard motion failure` 分支未单独验证；测试中还发现压力膜 B 路在 114～117 mm 触发 `mask=2` 保护会中断长行程动作（见顶部 2026-12-21 记录）；随动减速路径未应用该最低爬行速度，仍保持原比例减速。

## BLE 命令回执可能因单次通知丢失（2026-12-21，已修改待验证）

- 现象：adapter 等待命令回执时，单次 BLE 通知丢失会导致上层只能等待 OS 超时或取消。
- 处理：回执首帧保留原消息序号，50 ms 未收到精确 ACK 时重发，最多 3 次；ACK 同时匹配 `request_id` 和 `message_id`，防止旧回执误确认。
- 当前状态：源码已修改，`git diff --check` 通过，未编译或烧录；实际重发周期受协议任务 20 ms 接收等待影响，名义 50 ms、抖动不超过一个任务循环。
- 遗留风险：待确认表满时替换最早到期项，极端并发下最旧回执可能提前停止重发；需结合 8 路 pending 上限与实机并发验证。

## 高频全量状态占满 BLE 发送缓冲（2026-12-22，已修复）

- 现象：固件高频发送约 2.2 KB 全量状态时，无 DLE 的短连接持续拥堵，adapter 重组超时。
- 原因：每帧全量占 5 个 BLE 分片，周期性重复发送未变化字段占满 NimBLE 通知缓冲。
- 处理：全量改为 3 s；变化字段 200 ms 去重后发增量；全量分片之间 100 ms；发送锁覆盖整条消息保证全量优先。
- 证据：真机日志稳定期全量间隔约 3000 ms、变化期增量约 210 ms、分片间隔约 101 ms；全量序列与增量 base 连续，无发送失败。
- 状态：已通过全功能烟测。
- 遗留风险：空闲时没有变化增量，adapter 2 s 新鲜度诊断会提示延迟，但全量仍按约定 3 s 到达且 state_ready=true。

## 桌面故障码 0x0E 锁存导致压力膜基线长期不更新（2026-12-23，已修改待验证）

- 现象：`log_20261222202108.log` 中 20:35:50 后压力膜基线一直为 `base_a=1617 base_b=3691`，持续约 13.5 小时；期间每秒打印 `Pressure feedback invalid ... desk_error_code=14`，但桌面静止检查仍能通过。
- 原因（直接证据）：20:35:53 控制器上报一次 `Desk fault code=0x0E`（H01 工作制保护）；固件 `consume_feedback()` 只在收到错误帧且错误码为 0 时清故障，而 JCB35N 协议正常状态用 `0x01` 高度帧回复、附录没有 `0x00` 清错码，因此故障标记永久锁存；压力保护 `prv_calibration_feedback_is_valid()` 又把桌面 `error_code != 0` 当作反馈无效，导致候选窗口仍滚动但自动/手动基线提交全被门控。同时每秒重复急停调用 `stop_and_discard_rx()` 会清空 RX 缓冲，可能丢弃恢复帧。
- 解决：`consume_feedback()` 收到正常高度帧即解除锁存故障，同一故障仅首次或错误码变化时急停；`prv_calibration_feedback_is_valid()` 不再检查桌面故障码；D2 状态帧新增偏移 58 `desk_error_code`，`od_studio` 桌面端与网页端显示 H01 文案并高亮。
- 证据：日志第 25075 行为最后一条 `Pressure baseline updated`，第 25192 行 `Desk fault code=0x0E`，之后 47096 条 `feedback invalid` 且 `Desk fault cleared` 为 0；`od2_pressure_guard.c` 原先的反馈门控路径（`feedback_valid` → `automatic_allowed_a/b` → `prv_commit_automatic_calibration()`）；协议 PDF 6.2.1/6.2.2 状态回复定义。
- 状态：源码与文档已修改，语法检查通过；未编译、烧录或实机验证。
- 遗留风险：需实机确认控制器故障后是否确实恢复 `0x01` 高度帧、H01 期间上位机/网页显示与恢复后基线自动更新；帧长从 64 增至 65 字节，旧上位机不兼容。

## 压力膜阈值钳到 0/4095 导致饱和边界无法触发（2026-12-23，已修改待验证）

- 现象：当 `baseline ± delta` 越过 ADC 量程并被钳到 0/4095 时，即使压力膜受压到达 0 或 4095，也无法触发遇阻回退。
- 原因（直接证据）：旧触发判定使用 `deviation > delta || deviation < -delta`，且上位机将阈值钳到 0/4095；例如 `baseline=154, delta=400` 时下限显示 0，但 filtered=0 的偏差仅 -154，不满足 `< -400`；`baseline=4095, delta=400` 时上限显示 4095，但 filtered=4095 偏差为 0，不满足 `> 400`。
- 解决：固件与上位机/网页统一将有效上下限钳位到 5..4085，固件按钳位后的 `filtered < lower || filtered > upper` 判定，并增加钳位日志。
- 状态：源码与文档已修改，`git diff --check` 通过；未编译、烧录或实机验证。
- 遗留风险：当前新膜空载接近 4095，`baseline + delta` 会被钳到 4085，未受压 4086..4095 可能误触发；需实机验证并确认是否需按方向或基准范围进一步限制。
