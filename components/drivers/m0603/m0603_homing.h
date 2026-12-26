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
    const char          *last_reason;              /**< 最近一次阶段变化原因；指向静态字符串，供本地诊断。 */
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

/** @brief 区分显式回零与反馈跳变恢复；后者保留已有收回上下文。 */
typedef enum m0603_homing_wait_reason {
    M0603_WAIT_REQUEST,
    M0603_WAIT_FEEDBACK_LOSS,
} m0603_homing_wait_reason_t;
typedef enum m0603_homing_interrupt {
    M0603_RETRACT_NEW_TARGET,
    M0603_RETRACT_STOP,
} m0603_homing_interrupt_t;
/** @brief 单帧控制反馈；重复时戳及无效反馈不计入停稳样本。 */
typedef struct m0603_stopped_feedback {
    uint32_t stamp_ms;
    bool     valid;
    int16_t  speed_raw;
} m0603_stopped_feedback_t;
typedef struct m0603_homing_clock {
    uint32_t now_ms;
    uint32_t deadline_ms;
    uint32_t feedback_ms;
} m0603_homing_clock_t;

/** @brief 所有阶段和阶段计数均由本模块写入；协调器按原顺序实施硬件副作用。 */
bool m0603_homing_active(motor_homing_phase_t phase);
void m0603_homing_wait(motor_homing_t *state, uint32_t deadline_ms, m0603_homing_wait_reason_t reason);
void m0603_homing_refresh_deadline(motor_homing_t *state, uint32_t deadline_ms);
void m0603_homing_confirm_existing(motor_homing_t *state);
void m0603_homing_seek(motor_homing_t *state);
/** @brief 准备限位刹车，普通收回才更新总期限；已经停稳确认时返回 false，不得重复制动。 */
bool m0603_homing_prepare_settle(motor_homing_t *state, uint32_t deadline_ms);
/** @brief 仅在协调器成功制动后打开确认窗口，以当前控制反馈为去重基准。 */
void m0603_homing_begin_settle(motor_homing_t *state, uint32_t now_ms, uint32_t feedback_ms);
bool m0603_homing_settle_can_retry(const motor_homing_t *state);
/** @brief 重试帧成功入队后才消耗一次重试并重置停稳窗口。 */
void m0603_homing_retry_sent(motor_homing_t *state, uint32_t now_ms);
bool m0603_homing_brake_due(const motor_homing_t *state, uint32_t now_ms);
void m0603_homing_brake_sent(motor_homing_t *state, uint32_t now_ms);
/** @brief 忽略无效或相同时戳，累计相异的零速反馈；达到既定连续样本数时返回 true。 */
bool m0603_homing_sample_stopped(motor_homing_t *state, const m0603_stopped_feedback_t *feedback);
/** @brief 按原上下文恢复，普通收回保留原点并返回 true，真正回零继续寻位。 */
bool m0603_homing_resume(motor_homing_t *state);
void m0603_homing_interrupt_retract(motor_homing_t *state, m0603_homing_interrupt_t cause);
void m0603_homing_rearm_retract(motor_homing_t *state);
void m0603_homing_confirm_origin(motor_homing_t *state);
/** @brief 锁存实际失败原因；reason 必须是静态生命周期的字符串。 */
void m0603_homing_fail(motor_homing_t *state, const char *reason);
void m0603_homing_observe_release(motor_homing_t *state);
/** @brief 协调器已确认驱动失能和真实限位；仅初始化恢复阶段并允许立即发送首个刹车帧。 */
void m0603_homing_begin_recovery(motor_homing_t *state, const m0603_homing_clock_t *clock);
void m0603_homing_clear_for_restart(motor_homing_t *state);
