/** @file m0603_mode.h @brief 电机模式握手独立状态机，输入仅为本拍反馈和准入事实。 */
#pragma once
#include "drv_m0603b223_motor.h"
#include "m0603b223_proto.h"

#define MODE_COMMAND_RETRY_MS  100U
#define MODE_COMMAND_RETRY_MAX 3U

typedef enum motor_mode_switch_phase {
    MODE_SWITCH_IDLE = 0,
    MODE_SWITCH_DISABLING,
    MODE_SWITCH_DELAY,
    MODE_SWITCH_ENABLING,
    MODE_SWITCH_MODE,
    MODE_SWITCH_CONFIRMED,
    MODE_SWITCH_FAILED,
} motor_mode_switch_phase_t;

typedef enum motor_loop_mode {
    MOTOR_LOOP_MODE_UNKNOWN = 0,
    MOTOR_LOOP_MODE_CURRENT,
    MOTOR_LOOP_MODE_SPEED,
} motor_loop_mode_t;

typedef struct motor_control {
    motor_loop_mode_t confirmed_mode;
    motor_loop_mode_t desired_mode;
    uint32_t          mode_requested_ms;
    uint32_t          last_mode_command_ms;
    uint32_t          mode_failed_since_ms;
    uint8_t           mode_retry_count;
    bool              mode_failed;
    uint8_t           mode_switch_phase;
    uint32_t          mode_switch_started_ms;
} motor_control_t;
typedef struct m0603_mode_ops {
    void (*clear_tx)(void);
    bool (*disable_queued)(void);
    bool (*action)(m0603b223_proto_motor_action_t action);
    bool (*mode)(m0603b223_proto_mode_t mode);
    bool (*stop)(void);
    void (*sync_config)(uint32_t now_ms);
} m0603_mode_ops_t;

typedef struct m0603_mode_context {
    motor_control_t           *state;     /**< 唯一 P7 状态。 */
    drv_m0603b223_telemetry_t *telemetry; /**< 只读使能/模式，写 mode_ready。 */
    const m0603_mode_ops_t    *ops;
    bool                       homing_failed;
    bool                       id_busy;
    bool                       fault_latched;
    bool                       config_sync_done;
    uint32_t                   id_done_ms;
} m0603_mode_context_t;

typedef struct m0603_mode_request {
    motor_loop_mode_t mode;
    const char       *reason;
    uint32_t          now_ms;
} m0603_mode_request_t;

/** @brief 请求失能→延时→使能→模式确认，保持原重试策略。 */
void m0603_mode_request(const m0603_mode_context_t *context, const m0603_mode_request_t *request);
/** @brief 推进一个模式握手步骤；输出只通过有界驱动回调。 */
void m0603_mode_step(const m0603_mode_context_t *context, uint32_t now_ms);
