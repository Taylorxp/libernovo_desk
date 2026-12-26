/** @file od2_pressure_transaction.h @brief 防撞回退、停稳和失败恢复的独立事务上下文。 */
#pragma once
#include "od2_pressure_guard.h"

enum {
    PRESSURE_FILM_FEEDBACK_TIMEOUT_MS    = 500,     /**< 位置反馈允许最大年龄。 */
    PRESSURE_FILM_STATIC_DESK_TIMEOUT_MS = 6000,    /**< 桌面静止时允许的桌高帧年龄，单位 ms。 */
    PRESSURE_FILM_REARM_DESK_MASK        = 1U << 0, /**< 桌面重新准入屏蔽位。 */
    PRESSURE_FILM_REARM_TRAY_MASK        = 1U << 1, /**< 小桌板重新准入屏蔽位。 */
};
typedef enum pressure_film_phase {
    PRESSURE_FILM_PHASE_IDLE = 0,      /**< 未触发保护。 */
    PRESSURE_FILM_PHASE_RETRACTING,    /**< 已下发原生遇阻回退，等待控制器回退并停稳。 */
    PRESSURE_FILM_PHASE_STOPPING_TRAY, /**< 仅急停小桌板并等待停稳。 */
    PRESSURE_FILM_PHASE_FAILED,        /**< 保护无法完成，保持急停并锁存。 */
} pressure_film_phase_t;
typedef struct od2_pressure_transaction {
    uint32_t              trigger_ms;            /**< 触发或结束边界时刻。 */
    uint32_t              phase_started_ms;      /**< 当前阶段起点时刻。 */
    uint32_t              last_stop_emit_ms;     /**< 最近急停输出时刻。 */
    uint32_t              last_recover_check_ms; /**< 失败态最近一次恢复条件检查时刻。 */
    uint32_t              trend_sampled_ms;      /**< 最近参与趋势计算的桌高帧时刻。 */
    uint32_t              tray_still_since_ms;   /**< 小桌板停稳窗口起点。 */
    uint32_t              tray_still_sampled_ms; /**< 小桌板停稳窗口最近帧时刻。 */
    uint32_t              desk_still_since_ms;   /**< 回退后桌高稳定窗口起点。 */
    int32_t               trend_height_mm;       /**< 趋势计算中的上一有效桌高。 */
    int32_t               retract_start_mm;      /**< 触发瞬间桌高，用于判定回退是否生效。 */
    int32_t               desk_still_height_mm;  /**< 回退阶段稳定窗口参考桌高，单位 mm。 */
    float                 tray_still_pos_mm;     /**< 停稳窗口起点位置，单位 mm。 */
    pressure_film_phase_t phase;                 /**< 当前保护阶段。 */
    uint8_t               trigger_mask;          /**< 触发通道位，位 0 为 A、位 1 为 B。 */
    uint8_t               rearm_mask;            /**< 结束后等待新运动的轴屏蔽位。 */
    bool                  trend_valid;           /**< 已有可用于趋势比较的桌高。 */
    bool                  trend_descending;      /**< 最近两帧真实桌高下降。 */
    bool                  trend_ascending;       /**< 最近两帧真实桌高上升，用于上顶判定。 */
    bool                  retract_expected_down; /**< 本次回退由上升触发，期待桌高反向下降。 */
    bool                  tray_still_valid;      /**< 已建立小桌板停稳窗口。 */
    bool                  desk_still_valid;      /**< 已建立回退后桌高稳定窗口。 */
    bool                  retract_start_valid;   /**< 触发瞬间桌高有效，可用作回退基准。 */
    bool                  stop_desk;             /**< 本次事务同时停止桌面。 */
    bool                  force_stop_requested;  /**< 停止命令请求取消回升。 */
} od2_pressure_transaction_t;

typedef struct od2_pressure_transaction_request {
    const od2_pressure_guard_view_t *view;
    uint8_t                          trigger_mask;
    bool                             stop_both;
} od2_pressure_transaction_request_t;

typedef struct od2_pressure_transaction_input {
    const od2_pressure_guard_view_t *view;
    bool                             pressure_fresh;
} od2_pressure_transaction_input_t;

bool od2_pressure_desk_feedback_fresh(const od2_desk_snapshot_t *desk, uint32_t now_ms, uint32_t max_age_ms);
bool od2_pressure_tray_feedback_fresh(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms);
void od2_pressure_transaction_observe_idle(od2_pressure_transaction_t *state, const od2_pressure_guard_view_t *view);
void od2_pressure_transaction_start(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_request_t *request,
    od2_pressure_guard_action_t *action);
void od2_pressure_transaction_step(
    od2_pressure_transaction_t *state, const od2_pressure_transaction_input_t *input,
    od2_pressure_guard_action_t *action);
void od2_pressure_transaction_note_motion(od2_pressure_transaction_t *state, const od2_command_t *command);
