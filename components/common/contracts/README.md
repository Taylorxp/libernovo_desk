# OD2 公共数据契约

`app_contracts_legacy` 定义命令类型、命令来源、组件状态、键盘小桌板驱动操作表、桌面/键盘/TOF 快照、跟随状态和稳定 OS 错误码。

动作终态事件使用原命令来源、BLE 外层请求编号和可选 Action 关联编号，区分完成、失败和已被新命令替代；它不承担高频数据传递。

`app_control_snapshot_t` 统一发布档位数组、档位阶段、档位 Action 终态和手控器童锁状态，供 BLE 协议层和串口读取。事件载荷不得超过 128 字节；`app_command_t` 和 `operation_outcome_t` 使用编译期断言约束。模块间不得自行复制这组类型或修改枚举数值。

本组件不创建任务、不访问硬件，也不许可动态分配。

稳定 OS 错误码 `APP_ERROR_TOF_OBSTACLE=0x1010` 表示非随动外伸过程中 TOF 检测到近障并停车，只终止当次运动，不锁存外端结构上限。

[app_contracts_legacy.c](app_contracts_legacy.c) 只放跨模块共用的纯换算函数：遇阻档位与母线电流遇阻阈值原始值之间的双向映射（`keyboard_service_stall_level_raw()`、`keyboard_service_stall_level_from_raw()`）。档位表第一档 1000 raw、第二档 1400 raw、第三档 1800 raw、第四档 2200 raw，一档最灵敏；阈值不在档位表内（现场自定义标定）时反查结果为 0。同文件还提供压力膜防撞档位与触发偏差的双向映射（`pressure_level_delta_raw()`、`pressure_level_from_delta_raw()`）：一档 200、二档 400、三档 800，一档最灵敏，偏差不在档位表内时反查为 0。
