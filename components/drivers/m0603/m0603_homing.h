/** @file m0603_homing.h @brief 机械回零阶段、限位去抖及停稳确认的独立上下文。 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define HOMING_SETTLE_SAMPLES 5U

typedef enum motor_homing_phase {
    MOTOR_HOMING_NOT_STARTED = 0, /**< 尚未收到上电回零请求。 */
    MOTOR_HOMING_WAITING,         /**< 等待电机握手与位置反馈。 */
    MOTOR_HOMING_SEEKING,         /**< 向限位方向回退。 */
    MOTOR_HOMING_LIMIT_SETTLING,  /**< 限位触发后的静止确认。 */
    MOTOR_HOMING_DONE,            /**< 机械原点已确认。 */
    MOTOR_HOMING_FAILED,          /**< 回零失败，失能等待实际限位触发。 */
    MOTOR_HOMING_RECOVERING,      /**< 限位触发后重新握手并在电流环确认原点。 */
} motor_homing_phase_t;

typedef struct motor_homing {
    motor_homing_phase_t phase;                    /**< 当前回零阶段。 */
    uint32_t             deadline_ms;              /**< 当前阶段截止时刻，单位 ms。 */
    uint32_t             overall_deadline_ms;      /**< 回零总截止时刻，单位 ms。 */
    uint32_t             last_brake_ms;            /**< 最近一次回零刹车入队时刻，单位 ms。 */
    uint32_t             limit_candidate_since_ms; /**< 限位候选电平起始时刻，单位 ms。 */
    uint32_t             last_stop_feedback_ms;    /**< 已计入停稳确认的最近控制反馈时刻。 */
    uint8_t              stable_samples;           /**< 连续稳定反馈样本数。 */
    uint8_t              settle_retry_count;       /**< 限位稳定确认已重试次数。 */
    bool                 confirm_existing_limit;   /**< 原点已有效时确认现有限位，不再重新寻找。 */
    bool                 limit_read_failed;        /**< 本次反馈周期限位读取失败。 */
    bool                 limit_candidate_active;   /**< 限位候选电平。 */
    bool                 limit_stable_active;      /**< 去抖后的限位电平。 */
    bool                 limit_filter_initialized; /**< 去抖状态是否已初始化。 */
    bool                 recovery_limit_armed;     /**< 失败后已观察到释放，允许下一次稳定触发恢复。 */
    bool                 position_retract;         /**< 普通零目标的限位确认可被新位置目标中断，保留原有原点。 */
} motor_homing_t;
typedef struct m0603_homing_ops {
    void (*recovery_step)(uint32_t now_ms);
    void (*begin_settle)(uint32_t now_ms);
    bool (*retry_settle)(uint32_t now_ms);
    void (*fail)(const char *reason);
    void (*seek)(void);
    bool (*control)(int16_t speed, bool brake);
    bool (*maintain_brake)(uint32_t now_ms);
    void (*resume_seek)(void);
    void (*confirm_origin)(uint32_t now_ms);
} m0603_homing_ops_t;

typedef struct m0603_homing_input {
    const m0603_homing_ops_t *ops;
    bool                      limit_confirmed, fault_latched, mode_failed, config_failed, feedback_ready, control_valid;
    int16_t                   max_speed_raw, speed_raw;
    uint32_t                  last_control_feedback_ms;
} m0603_homing_input_t;

/** @brief 采样失败按触发处理但不得用于确认原点，维持原去抖窗口。 */
typedef struct m0603_limit_sample {
    bool     read_ok;
    bool     active;
    uint32_t now_ms;
} m0603_limit_sample_t;
bool m0603_homing_sample_limit(motor_homing_t *state, const m0603_limit_sample_t *sample);
bool m0603_homing_limit_confirmed(const motor_homing_t *state, uint32_t now_ms);
void m0603_homing_step(motor_homing_t *state, const m0603_homing_input_t *input, uint32_t now_ms);
