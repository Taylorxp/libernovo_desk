/**
 * @file gear.h
 * @brief Core 内部档位序列所有者；只在控制上下文调用。
 */
#pragma once
#include "app_observation.h"
#include "app_persistence_contract.h"

/** 由 Core 提供统一动作跟踪与时钟，不向序列模块公开核心状态。 */
typedef struct gear_io {
    uint32_t (*now_ms)(void);
    bool (*active)(uint32_t *started_ms);
    void (*finish)(app_status_t error, uint32_t os_error);
    void (*changed)(void);
} gear_io_t;

/** @brief 装配存量档位表与静态运行端口。 */
void gear_configure(
    const uint16_t heights[APP_GEAR_COUNT], const uint16_t positions_tenths[APP_GEAR_COUNT], const gear_io_t *io);
/** @brief 从当前反馈构造完整档位保存请求。 */
app_status_t gear_prepare_save(uint8_t gear, app_persist_request_t *request);
/** @brief 仅在实际持久成功后替换档位设置。 */
void gear_apply_saved(const app_persist_request_t *request);
/** @brief 填充档位序列自有的快照字段，统一动作记录由 Core 补充。 */
void gear_fill(app_control_snapshot_t *snapshot);
/** @brief 判断档位运行阶段是否未结束。 */
bool gear_is_active(void);
/** @brief 非随动外伸的档位阶段是否需要 TOF 保护收尾。 */
bool gear_keyboard_leg(void);
/** @brief 受理指定档位，返回实际设备受理结果。 */
app_status_t gear_start(uint8_t gear);
/** @brief 推进当前档位的有限步骤。 */
void gear_tick(void);
/** @brief 取消档位并按原所有权停止未接管设备。 */
void gear_cancel(void);
/** @brief 新动作受理后放弃旧档位，保留已由新动作接管的轴。 */
void gear_abandon(app_command_type_t replacement);
/** @brief 结束发生故障的档位流程。 */
void gear_fail(app_status_t error, uint32_t os_error);
