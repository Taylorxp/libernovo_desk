# 文件作用域静态状态与所有权专项

## 1. 审查口径与结论

以 5386f52 为起点，按 [B 编码规范 §4.4/§4.5](coding_style.md) 审查 113 个自有 C、126 个头文件。文件作用域 `static` 函数、真正只读常量及局部静态变量不算可变文件作用域对象；数组或结构体实例按一个对象计，并非按成员数或字节数。此前扫描把指向常量的可变 TAG 指针也计入对象：41 个 TAG 改成 `static const char *const TAG`，使指针与指向的字符串都不可改。

| 指标 | 处理前 | 处理后 |
|---|---:|---:|
| 自有 C 文件 | 113 | 113 |
| 可变文件作用域 static 对象（含原 TAG 指针） | 383 | 138 |
| 排除原 41 个 TAG 后的可变状态对象 | 342 | 138 |
| 超过 5 个对象的 C 文件 | 17 | 0 |
| 单文件最高对象数 | 38 | 5 |
| 需要结构职责复核的候选 | 64 | 49 |

共归并 17 个存在多余分散对象的模块，未将所有状态混为一个全局大结构。B 的“建议不超过 5”在本项目固化为静态门禁；若将来确有新器件资源必须单独持有，需重新评估模块职责，不允许通过旧指纹例外悄悄扩散。只读 TAG 改为真正只读，其他合法静态实例不为了数量强行合并。

## 2. 每个热点文件的实际归属

以下“前”含原 TAG 指针，“后”只统计可变文件作用域对象。每组均在本 C 文件内定义类型、无 extern 或运行时分配。

| 模块 | 前 → 后 | 当前语义分组 |
|---|---:|---|
| [follow_service.c](../../components/application/domain_services/follow_service.c) | 38 → 5 | follow_config（开关/参数/状态）、follow_sensor（TOF 样本历史）、follow_baseline（桌高基线）、follow_motion（target、cycle）、follow_publication（完成与原发布锁） |
| [ble_direct_protocol.c](../../components/application/access/ble/ble_direct_protocol.c) | 34 → 5 | direct_ingress（静态 RX 队列与生命周期）、direct_receive（重组/借用缓冲）、direct_metadata（身份、标识和原 meta lock）、direct_state（状态游标、重启）、direct_receipts（请求/回执记录） |
| [hand_controller.c](../../components/application/access/hand_controller.c) | 32 → 5 | hand_input（消抖/手势）、hand_gear（档位）、hand_reset（复位手势）、hand_display（显示缓存/提示）、原 unpair_gesture |
| [app_control.c](../../components/application/core/app_control.c) | 24 → 5 | control_runtime（门禁、IO、反馈续接）、settings（已有配置事务）、control_operations（四类动作）、control_observation（投影序号/手控事实）、control_history（历史及结果） |
| [ble_mesh.c](../../components/application/access/ble/ble_mesh.c) | 22 → 5 | mesh_lifecycle、mesh_dedup（入站 TID）、mesh_tx（广播重发）、mesh_provision（配网/共存）、mesh_reset（复位及原锁） |
| [net_ble_host.c](../../components/services/network/net_ble_host.c) | 16 → 5 | host_lifecycle、host_mtu、host_maintenance（唤醒/解绑）、原 io 单帧槽、独立的通知资源耗尽日志标记 |
| [drv_m0603_link.c](../../components/drivers/m0603/drv_m0603_link.c) | 15 → 3 | link_shared（原短锁、反馈/邮箱及启动）、link_motion（P7 监测与目标）、link_store（配置写回门禁） |
| [d2_serial_protocol.c](../../components/application/access/diagnostics/d2_serial_protocol.c) | 14 → 3 | d2_session（原子会话与上报）、d2_parser（USB 单写解析）、d2_report（诊断边沿） |
| [desk_service.c](../../components/application/domain_services/desk_service.c) | 13 → 3 | desk_lifecycle、desk_runtime、desk_view（独立快照和原锁） |
| [keyboard_service.c](../../components/application/domain_services/keyboard_service.c) | 11 → 3 | keyboard_lifecycle、keyboard_motion、keyboard_view |
| [gear.c](../../components/application/core/gear.c) | 10 → 2 | gear_runner（当前联动事务）、gear_presets（四档表） |
| [pressure_guard.c](../../components/application/domain_services/pressure_guard.c) | 10 → 4 | pressure_runtime、原 guard、pressure_log、pressure_view |
| [app_console.c](../../components/application/access/diagnostics/app_console.c) | 8 → 2 | console_registration 与原原子 started |
| [mesh_port_esp_idf.c](../../components/services/network/mesh_port_esp_idf.c) | 8 → 2 | mesh_composition（SDK 描述图）、mesh_port_runtime（配网及 callbacks） |
| [app_control_task.c](../../components/application/tasks/src/control_task/app_control_task.c) | 7 → 2 | control_task_context、control_cycle_view |
| [drv_gn1650.c](../../components/drivers/gn1650/drv_gn1650.c) | 7 → 1 | gn1650_context（显示、启动与读取诊断） |
| [net_ble_gatt.c](../../components/services/network/net_ble_gatt.c) | 6 → 1 | gatt_context（注册句柄、固定缓冲与 port） |

## 3. 为什么不是每个模块一个巨大结构体

Control、P7、电机保护、SDK Host 和 USB 的执行 owner 并没有改变。把独立的数据放在同一个实例并不赋予其他线程写权限。状态按职责分组，不以“所有字段都在一个锁下”作为新承诺：

- Control 独占业务事务、跟随、压力、档位；已有子状态机依然持有各自狭窄状态。观察副本保持原短锁；跨模块只通过已有 typed contract。
- Direct 的队列存储、RX 借用、回执事务、状态投影和共享元数据处于不同的生命周期；原 meta lock 与原子标志、Host 单帧槽、晚到请求/回执检查不变。
- M0603 的 link lock 继续保护原范围；配置在途门禁与 P7 目标/监控不合成一个可整体清零的快照。D2 原子代次仍是跨任务唯一开关，解析器、定时及上报仍由 USB owner 推进。
- SDK Mesh composition 的配置模型、vendor op 表（含结束哨兵）、模型和元素数组组成同一固定静态描述图，数组基址及成员地址生命周期为进程期；不迁移到栈、堆或跨线程副本。
- 静态实例保持原隐式零初始化、指定初始化器和原 start/stop/reset 路径。不能 `memset` 整体清零包含锁、原子或 SDK 注册资源的上下文。现行新增上下文直接成员最高 11（Direct 状态推进），保留该具体交易避免引入第三层访问路径，未形成超过 15 成员的新上下文。既有复杂业务类型及线上/持久化结构不为本次数量归并修改。

## 4. 验证与后续新增规范

明确区分对象数、字段数、内存与并发。已有字段没有消失；锁、原子、初值和数据有效性保留。这不是通过少算常量或改扫描规则制造出的内存节省。逐字段映射后将新成员访问反向对应旧符号，排除声明和注释，对所有改动的生产 C 文件的其余词法 token 核对一致；保持所有函数、锁调用、赋值、分支、复位、参数与业务字面量。历史提取式 Host 仪表用精确上下文成员映射，不改生产逻辑、不向固件加入兼容宏；整模块 Host 测试和 IDF 编译使用真实上下文。

新增状态前回答：谁是唯一写者、谁读、是否同生命周期、如何初始化/复位、共享锁/原子范围是否改变。属于同一职责放入已有 context；只有切实需要独立 owner 时另设实例。不要为凑 <=5 跨层共享对象、混装静态资源，或把生命周期不一致的字段一起重置。用 [静态门禁](../../tools/py/check_style_contracts.py) 的正/反边界测试防止回退。原 17 个状态审查项全部撤销；仅 gear/ble_mesh 因明确新增结构声明及成员访问排版增长触发 600 行提示，专项说明已登记；没有借长文件理由保留分散状态。

范围与验收结果见 [VERIFICATION](../VERIFICATION.md)；资源变化见 [RESOURCES](../RESOURCES.md)。实机控制周期、Flash 停顿、栈/堆和物理安全仍需台架，不因对象数减少宣称达标。

## 5. 后续精简复核（独立 lean-audit 分支）

本报告第 1～4 节是 60ab90a1 交付时的历史数据。本轮去除无读者的 TOF 驱动缓存后 138→137 个可变静态对象，最大 5 不变。压力业务对象三项纯日志计时迁入已有 pressure_log_，直接成员由 18→15、日志对象由 4→7；三个字段仍仅在原启停时刻复位，其它日志状态不变。未为满足数量把不同 owner 合并。见 [专项审查](lean_audit.md)。
