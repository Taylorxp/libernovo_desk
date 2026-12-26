/** @file od2_supervisor.h @brief 分阶段启动证据和兼容组件状态。 */
#pragma once
#include "od2_state_model.h"
#include "od2_status.h"
#include <stdbool.h>

/** @brief 固定启动步骤，不复用外部组件编号。 */
typedef enum od2_boot_step {
    OD2_BOOT_TASK_TABLE,
    OD2_BOOT_CONSOLE_TRANSPORT,
    OD2_BOOT_EXCHANGE,
    OD2_BOOT_FAST_POOL,
    OD2_BOOT_SLOW_POOL,
    OD2_BOOT_STORAGE,
    OD2_BOOT_PLATFORM,
    OD2_BOOT_DESK_UART,
    OD2_BOOT_TRAY_UART,
    OD2_BOOT_TRAY_BRIDGE,
    OD2_BOOT_LIMIT_GPIO,
    OD2_BOOT_PRESSURE_ADC,
    OD2_BOOT_DESK_SERVICE,
    OD2_BOOT_TRAY_STORE,
    OD2_BOOT_MOTOR_TASK,
    OD2_BOOT_TRAY_CONSOLE,
    OD2_BOOT_FOLLOW,
    OD2_BOOT_CONTROL_CONSOLE,
    OD2_BOOT_CONTROL_TASK,
    OD2_BOOT_HAND,
    OD2_BOOT_BLE,
    OD2_BOOT_BLE_CONSOLE,
    OD2_BOOT_TOF_TASK,
    OD2_BOOT_D2_CONSOLE,
    OD2_BOOT_USB_TASK,
    OD2_BOOT_STEP_COUNT
} od2_boot_step_t;

/** @brief 本次启动代同一步骤的当前状态及历史失败证据。 */
typedef struct od2_boot_step_view {
    uint32_t     attempts;
    od2_status_t current_error;
    od2_status_t first_error;
    od2_status_t last_error;
    uint32_t     first_error_ms;
    uint32_t     last_error_ms;
    uint32_t     updated_ms;
} od2_boot_step_view_t;

/** @brief 记录独立步骤；同一步重试成功可恢复，其他步骤不能覆盖。 */
void od2_supervisor_record_step(od2_boot_step_t step, od2_status_t error);
/** @brief 步骤固定名称。 */
const char *od2_supervisor_step_name(od2_boot_step_t step);
/** @brief 复制步骤证据；未尝试时 attempts 为零。 */
bool od2_supervisor_step_snapshot(od2_boot_step_t step, od2_boot_step_view_t *view);
/** @brief 独立运行组件状态（如 Mesh），不覆盖启动步骤。 */
void od2_supervisor_record(od2_component_t component, od2_status_t error);
/** @brief 原 ABI 组件状态，由各独立步骤聚合。 */
bool od2_supervisor_snapshot(od2_system_snapshot_t *snapshot);
bool od2_supervisor_component_ready(od2_component_t component);
