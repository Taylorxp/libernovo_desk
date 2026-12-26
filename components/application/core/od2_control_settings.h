/** @file od2_control_settings.h @brief Control 唯一配置事务所有者。 */
#pragma once
#include "od2_command_traits.h"
#include "od2_control.h"

typedef struct od2_scalar_value {
    int32_t      requested; /**< 最近一次准入后的设置请求。 */
    uint16_t     applied;   /**< 领域设备 API 已接受的值，不代表物理设备已执行。 */
    uint16_t     durable;   /**< 恢复的有效值或成功写入的值；不保证默认值已占据 NVS 键。 */
    od2_status_t save_error;
    bool         save_attempted;
    bool         saved_this_boot;
    bool         applied_valid;
    bool         durable_valid;
} od2_scalar_value_t;

typedef enum od2_setting_plan {
    OD2_SETTING_OTHER,
    OD2_SETTING_APPLY,
    OD2_SETTING_SAVE_ONLY,
    OD2_SETTING_CURRENT,
} od2_setting_plan_t;

typedef struct od2_setting_write {
    od2_command_t command;
    bool          publish;
} od2_setting_write_t;

typedef struct od2_tray_restore {
    od2_tray_restore_state_t state;
    od2_status_t             last_error; /**< 最近实际尝试的受理结果；尚未尝试为 NOT_FINISHED。 */
    uint32_t                 started_ms;
    uint32_t                 last_attempt_ms;
    uint16_t                 value;
    uint8_t                  attempts;
    od2_status_t (*apply)(const od2_command_t *command);
} od2_tray_restore_t;

typedef struct od2_control_settings {
    od2_scalar_value_t  scalars[OD2_SCALAR_COUNT - 1U];
    od2_setting_write_t write;
    od2_tray_restore_t  tray_restore;
    uint16_t            pending_value;
    bool                pending;
    bool                online;
    bool (*submit)(const od2_persist_request_t *request);
} od2_control_settings_t;

/** @brief 恢复配置基线；设备是否受理在之后分别记录。 */
void od2_control_settings_init(
    od2_control_settings_t *settings, const od2_control_config_t *config,
    bool (*submit)(const od2_persist_request_t *request));
/** @brief 启动时只登记本次恢复值，真正受理待设备就绪。 */
void od2_control_settings_restore_begin(
    od2_control_settings_t *settings, uint32_t now_ms, od2_status_t (*apply)(const od2_command_t *command));
/** @brief 推进有界恢复；返回本次是否结算，ready 由 Core 真实状态和原业务门禁提供。 */
bool od2_control_settings_restore_step(od2_control_settings_t *settings, uint32_t now_ms, bool ready);
/** @brief 行政关闭时作废未结算的启动恢复，不提交任何设备命令。 */
void od2_control_settings_restore_cancel(od2_control_settings_t *settings);
/** @brief 仅 Control 设置持久化执行器可用性。 */
void od2_control_settings_online(od2_control_settings_t *settings, bool online);
/** @brief 对新动作标识，区分需受理、仅补写以及已持久化同值。 */
od2_setting_plan_t od2_control_settings_plan(od2_control_settings_t *settings, const od2_command_t *command);
/** @brief 仅在对应领域 API 受理成功后更新运行值。 */
void od2_control_settings_applied(od2_control_settings_t *settings, od2_command_type_t type, uint16_t value);
/** @brief 填充旧公开快照字段；未受理的启动恢复值仅作配置基线。 */
void od2_control_settings_fill(const od2_control_settings_t *settings, od2_control_snapshot_t *snapshot);
/** @brief 仅 Control 生成诊断值副本；不暴露可写状态。 */
void od2_control_settings_fill_diag(
    const od2_control_settings_t *settings, od2_setting_diag_t entries[OD2_SETTING_DIAG_COUNT]);
/** @brief 唯一持久化事务入场；失败不会覆盖仍在途事务。 */
bool od2_control_settings_submit(
    od2_control_settings_t *settings, const od2_setting_write_t *write, const od2_persist_request_t *request);
/** @brief 有匹配完成值时结算。返回记录仅供本次同步续接，下一笔提交覆盖它。 */
const od2_setting_write_t *od2_control_settings_complete(
    od2_control_settings_t *settings, const od2_persist_request_t *request, od2_status_t error);
/** @brief 是否尚有已提交且未结算的事务。 */
bool od2_control_settings_pending(const od2_control_settings_t *settings);
