/** @file app_supervisor.h @brief 分阶段启动证据和兼容组件状态。 */
#pragma once
#include "app_state_model.h"
#include "app_status.h"
#include <stdbool.h>

/** @brief 固定启动步骤，不复用外部组件编号。 */
typedef enum app_boot_step {
    APP_BOOT_TASK_TABLE,
    APP_BOOT_CONSOLE_TRANSPORT,
    APP_BOOT_EXCHANGE,
    APP_BOOT_FAST_POOL,
    APP_BOOT_SLOW_POOL,
    APP_BOOT_STORAGE,
    APP_BOOT_PLATFORM,
    APP_BOOT_DESK_UART,
    APP_BOOT_TRAY_UART,
    APP_BOOT_TRAY_BRIDGE,
    APP_BOOT_LIMIT_GPIO,
    APP_BOOT_PRESSURE_ADC,
    APP_BOOT_DESK_SERVICE,
    APP_BOOT_TRAY_STORE,
    APP_BOOT_MOTOR_TASK,
    APP_BOOT_TRAY_CONSOLE,
    APP_BOOT_FOLLOW,
    APP_BOOT_CONTROL_CONSOLE,
    APP_BOOT_CONTROL_TASK,
    APP_BOOT_HAND,
    APP_BOOT_BLE,
    APP_BOOT_BLE_CONSOLE,
    APP_BOOT_TOF_TASK,
    APP_BOOT_D2_CONSOLE,
    APP_BOOT_USB_TASK,
    APP_BOOT_STEP_COUNT
} app_boot_step_t;

/** @brief 本次启动代同一步骤的当前状态及历史失败证据。 */
typedef struct app_boot_step_view {
    uint32_t     attempts;
    app_status_t current_error;
    app_status_t first_error;
    app_status_t last_error;
    uint32_t     first_error_ms;
    uint32_t     last_error_ms;
    uint32_t     updated_ms;
} app_boot_step_view_t;

/** @brief 记录独立步骤；同一步重试成功可恢复，其他步骤不能覆盖。 */
void app_supervisor_record_step(app_boot_step_t step, app_status_t error);
/** @brief 步骤固定名称。 */
const char *app_supervisor_step_name(app_boot_step_t step);
/** @brief 复制步骤证据；未尝试时 attempts 为零。 */
bool app_supervisor_step_snapshot(app_boot_step_t step, app_boot_step_view_t *view);
/** @brief 启动结束后由组合根一次性评估 OTA 确认许可；不是运动或硬件安全验收。
 * @param core_workers_running 核心执行器均有运行中的任务槽。
 * @return 所有必要启动步骤和执行器通过；可提交镜像确认请求。
 */
bool app_supervisor_finish_boot(bool core_workers_running);
/** @brief 本启动代的确认许可。默认拒绝；不等于 SDK 已确认。 */
bool app_supervisor_ota_boot_allowed(void);
/** @brief 独立运行组件状态（如 Mesh），不覆盖启动步骤。 */
void app_supervisor_record(app_component_t component, app_status_t error);
/** @brief 原 ABI 组件状态，由各独立步骤聚合。 */
bool app_supervisor_snapshot(app_system_snapshot_t *snapshot);
bool app_supervisor_component_ready(app_component_t component);
