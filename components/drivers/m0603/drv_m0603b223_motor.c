/** @file drv_m0603b223_motor.c @brief 新电机 UART 启动、原始位置反馈及目标控制。 */
#include "drv_m0603b223_motor.h"

#include <stddef.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include "app_contracts.h"
#include "app_log.h"
#include "bsp_tray.h"
#include "m0603b223_proto.h"
#include "od2_m0603_config.h"

#define MOTOR_ID               1U
#define FRAME_INTERVAL_MS      10U
#define POSITION_QUERY_MS      20U
#define MODE_QUERY_MS          1000U
#define MODE_QUERY_PENDING_MS  50U
#define MODE_COMMAND_RETRY_MS  100U
#define MODE_COMMAND_RETRY_MAX 3U
/* 电流环模式确认窗口不超过 200 ms，避免拉长动作终态。 */
#define CURRENT_MODE_CONFIRM_TIMEOUT_MS 200U
#define MODE_SWITCH_POWER_OFF_DELAY_MS  50U
#define MODE_FAILED_RETRY_MS            500U
#define ID_SETTLE_MS                    50U
#define VERSION_QUERY_MS                5000U
#define ONLINE_TIMEOUT_MS               1500U
#define POSITION_TIMEOUT_MS             300U
#define CONTROL_RETRY_MS                300U
#define TARGET_TOLERANCE_UM             1000
/* 普通定位近目标最低爬行速度，避免比例减速到 2 rpm 附近被静摩擦卡在容差外，待实机标定。 */
#define POSITION_CREEP_MIN_SPEED_RAW 60
#define TARGET_SETTLE_MS             200U
#define UART_TX_TIMEOUT_MS           50U
#define TX_QUEUE_CAPACITY            8U
#define RX_BUFFER_CAPACITY           64U
#define POSITION_TOLERANCE_UM        800
#define POSITION_FEEDBACK_MAX_GAP_MS 120U
#define MOTOR_SPEED_RAW_PER_MINUTE   600LL
#define TRAVEL_UM                    APP_TRAY_M0603B223_STROKE_UM
#define MICROMETERS_PER_REVOLUTION   APP_TRAY_M0603B223_UM_PER_REV
#define POSITION_SCALE               APP_TRAY_M0603B223_POSITION_TICKS_PER_REV
#define DEFAULT_MAX_SPEED_RAW        400
#define HARD_MAX_SPEED_RAW           2100
#define NORMAL_MAX_SPEED_RPM         210U
#define HOMING_MIN_TIMEOUT_MS        25000U
#define HOMING_TIMEOUT_MARGIN_MS     5000U
#define HOMING_SETTLE_TOUT_MS        2000U
#define HOMING_BRAKE_RETRY_MS        100U
#define HOMING_SETTLE_SAMPLES        5U
#define HOMING_SETTLE_RETRY_MAX      2U
#define HOMING_LIMIT_DEBOUNCE_MS     50U
#define M0603_STALL_FAULT_CODE       0x08U
#define ASSIST_CONTROL_MS            20U
#define ASSIST_SPEED_FILTER_SAMPLES  3U
#define ASSIST_START_SPEED_RAW       10
#define ASSIST_STOP_SPEED_RAW        5
#define ASSIST_DIRECTION_SAMPLES     3U
#define ASSIST_CURRENT_GAIN          20
#define ASSIST_MIN_CURRENT_RAW       300
#define ASSIST_MAX_CURRENT_RAW       1500
#define ASSIST_CURRENT_SLEW_RAW      200
#define ASSIST_REVERSE_ZERO_MS       150U
#define SPEED_PI_SEGMENT_COUNT       8U
#define SPEED_PI_SELECTOR_BASE       0x50U
#define SPEED_PI_QUERY_MS            100U
#define SPEED_PI_START_DELAY_MS      1000U
#define SPEED_PI_CONFIG_RETRY_MS     200U
#define SPEED_PI_CONFIG_RETRY_MAX    3U
/* 次反馈槽交替请求 Iq/位置与母线电流，刷新周期约为原两倍，超时放宽到 250 ms。 */
#define IQ_CURRENT_FEEDBACK_TIMEOUT_MS    250U
#define BUS_CURRENT_FEEDBACK_TIMEOUT_MS   250U
#define SPEED_LOOP_TELEMETRY_KEEPALIVE_MS 50U
#define MOTOR_CURRENT_LOG_INTERVAL_MS     1000U
#define MOTOR_CURRENT_RAW_FULL_SCALE      32767.0
#define MOTOR_CURRENT_FULL_SCALE_MA       4000.0

static const char  *TAG                = "m0603b223";
static portMUX_TYPE s_uart_log_lock    = portMUX_INITIALIZER_UNLOCKED;
static bool         s_uart_log_enabled = false;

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

typedef struct motor_tx_queue {
    uint8_t  frames[TX_QUEUE_CAPACITY][M0603B223_PROTO_FRAME_SIZE];
    uint8_t  count;
    uint32_t last_send_ms;
    bool     sent;
} motor_tx_queue_t;

typedef struct motor_comm {
    motor_tx_queue_t tx;
    uint8_t          rx[RX_BUFFER_CAPACITY];
    uint8_t          rx_size;
    uint8_t          id_frames_pending;
    bool             id_write_failed;
    uint32_t         last_response_ms;
    uint32_t         last_position_ms;
    uint32_t         last_position_query_ms;
    uint32_t         last_mode_query_ms;
    uint32_t         last_version_query_ms;
    uint32_t         last_zero_control_ms;
    uint32_t         last_iq_current_ms;
    uint32_t         last_bus_current_ms;
    uint32_t         last_speed_telemetry_ms;
    uint32_t         last_motor_current_log_ms;
    uint32_t         iq_current_sequence;
    /* 母线反馈序号每次收到新帧递增，供遇阻判据识别新鲜样本。 */
    uint32_t bus_current_sequence;
    uint32_t id_done_ms;
    uint32_t last_control_feedback_ms; /**< 最近一次控制反馈时刻，用于限位停稳确认。 */
    uint8_t  last_feedback_1_type;
    uint8_t  last_feedback_2_type;
} motor_comm_t;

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
    uint8_t           config_index;
    uint8_t           config_retry_count;
    uint32_t          last_config_command_ms;
    bool              config_command_pending;
    bool              config_sync_done;
    bool              config_sync_failed;
} motor_control_t;

typedef struct motor_assist {
    bool     active;
    int16_t  current_raw;
    uint32_t last_assist_update_ms;
    uint32_t last_control_ms;
    int16_t  logged_current_raw;
    bool     overspeed_latched;
    int16_t  filtered_speed_raw;
    int16_t  speed_history[ASSIST_SPEED_FILTER_SAMPLES];
    int8_t   assist_direction;
    int8_t   candidate_direction;
    int8_t   reverse_direction;
    bool     reverse_pending;
    uint8_t  speed_history_index;
    uint8_t  speed_history_count;
    uint8_t  direction_samples;
    uint8_t  stop_samples;
    uint8_t  reverse_samples;
    uint32_t reverse_zero_since_ms;
} motor_assist_t;

typedef struct motor_tuning {
    uint32_t speed_p[SPEED_PI_SEGMENT_COUNT];
    uint32_t speed_i[SPEED_PI_SEGMENT_COUNT];
    uint16_t received_mask;
    uint8_t  next_selector;
    uint32_t last_query_ms;
    bool     active;
    bool     logged;
} motor_tuning_t;

typedef struct motor_motion {
    bool     moving;
    bool     settling; /**< 已进入目标容差并等待零速指令后的停车确认。 */
    bool     fault_latched;
    bool     zero_sent;
    int32_t  target_um;
    int16_t  max_speed_raw;
    uint32_t settle_since_ms;            /**< 连续处于目标容差内的起始时刻。 */
    bool     stall_low_current_timing;   /**< 是否正在累计低电流持续时间。 */
    bool     stall_clear_armed;          /**< 是否暂时忽略低电流下的旧堵转状态。 */
    uint32_t stall_low_current_since_ms; /**< 低电流计时起点，单位 ms。 */
    uint32_t deceleration_um;            /**< 本次运动减速窗口，单位 um；0 为普通定位。 */
    uint16_t settle_ms;                  /**< 本次运动零速到位确认时间，单位 ms。 */
    bool     seek_retract_limit;         /**< 0 mm 是否必须触发 GPIO41。 */
    bool     creep_active;               /**< 普通定位是否正在以最低爬行速度逼近目标。 */
} motor_motion_t;

/** M0603B223 回零阶段。 */
typedef enum motor_homing_phase {
    MOTOR_HOMING_NOT_STARTED = 0, /**< 尚未收到上电回零请求。 */
    MOTOR_HOMING_WAITING,         /**< 等待电机握手与位置反馈。 */
    MOTOR_HOMING_SEEKING,         /**< 向限位方向回退。 */
    MOTOR_HOMING_LIMIT_SETTLING,  /**< 限位触发后的静止确认。 */
    MOTOR_HOMING_DONE,            /**< 机械原点已确认。 */
    MOTOR_HOMING_FAILED,          /**< 回零失败，失能等待实际限位触发。 */
    MOTOR_HOMING_RECOVERING,      /**< 限位触发后重新握手并在电流环确认原点。 */
} motor_homing_phase_t;

/** M0603B223 回零进度与稳定确认状态。 */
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

/** M0603B223 原始位置与机械零点坐标。 */
typedef struct motor_position {
    int64_t  raw_ticks;          /**< 电机原始累计位置计数。 */
    int64_t  origin_ticks;       /**< 限位确认时的原始累计位置计数。 */
    uint16_t last_position_raw;  /**< 上一帧单圈原始位置。 */
    bool     has_last_position;  /**< 是否存在可连续解卷的上一帧位置。 */
    bool     raw_valid;          /**< 是否已取得原始位置反馈。 */
    bool     origin_valid;       /**< 是否已由机械限位建立逻辑零点。 */
    bool     limit_zero_latched; /**< 本次限位触发是否已完成立即清零，释放后重新武装。 */
} motor_position_t;

typedef struct motor_state {
    bool                      initialized;
    od2_m0603_config_t        config;
    motor_comm_t              comm;
    motor_control_t           control;
    motor_assist_t            assist;
    motor_tuning_t            tuning;
    motor_motion_t            motion;
    motor_homing_t            homing;
    motor_position_t          position;
    drv_m0603b223_telemetry_t telemetry;
} motor_state_t;

static motor_state_t motor_;
static bool          id_setup_started_this_boot_;

static bool start_id_setup(void);
static void begin_limit_settle(uint32_t now_ms);
static bool retry_limit_settle(uint32_t now_ms);
static bool speed_mode_ready(void);
static void log_uart_frame(const char *direction, const uint8_t *frame);

/** @brief 读取串口原始帧日志开关。 */
static bool uart_log_enabled(void)
{
    portENTER_CRITICAL(&s_uart_log_lock);
    const bool enabled = s_uart_log_enabled;
    portEXIT_CRITICAL(&s_uart_log_lock);
    return enabled;
}

/** @brief 判断无符号毫秒时间是否已到达截止点。 */
static bool elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

/* 按当前共用速度覆盖完整行程并保留停车余量，计算回零总超时。 */
static uint32_t homing_timeout_ms(void)
{
    const int32_t speed_raw  = motor_.motion.max_speed_raw > 0 ? motor_.motion.max_speed_raw : DEFAULT_MAX_SPEED_RAW;
    const int64_t travel_ms  = TRAVEL_UM * 600000LL / ((int64_t)MICROMETERS_PER_REVOLUTION * speed_raw);
    const int64_t timeout_ms = travel_ms + HOMING_TIMEOUT_MARGIN_MS;
    if (timeout_ms < HOMING_MIN_TIMEOUT_MS) {
        return HOMING_MIN_TIMEOUT_MS;
    }
    if (timeout_ms > UINT32_MAX) {
        return UINT32_MAX;
    }
    return (uint32_t)timeout_ms;
}

/** @brief 将固定长度帧放入发送队列。 */
static bool enqueue_frame(const uint8_t *frame)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    if (queue->count >= TX_QUEUE_CAPACITY) {
        APP_LOGW(TAG, "UART command queue full: command=0x%02x", (unsigned int)frame[1]);
        return false;
    }
    memcpy(queue->frames[queue->count++], frame, M0603B223_PROTO_FRAME_SIZE);
    return true;
}

/** @brief 将指定查询加入队列并合并重复查询。 */
static bool enqueue_query(m0603b223_proto_command_t command)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == (uint8_t)command) {
            return true;
        }
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_query(MOTOR_ID, command, frame) && enqueue_frame(frame);
}

/** @brief 将模式命令放入发送队列。 */
static bool enqueue_mode(m0603b223_proto_mode_t mode)
{
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_set_mode(MOTOR_ID, mode, frame) && enqueue_frame(frame);
}

/** @brief 将电机使能或失能命令放入发送队列。 */
static bool enqueue_motor_action(m0603b223_proto_motor_action_t action)
{
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_motor_action(MOTOR_ID, action, frame) && enqueue_frame(frame);
}

/** @brief 将指定速度段 P 或 I 只读查询放入发送队列。 */
static bool enqueue_speed_pi_query(uint8_t segment, bool integral)
{
    const m0603b223_speed_pi_query_t query = {
        .motor_id = MOTOR_ID,
        .segment  = segment,
        .integral = integral,
    };
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_speed_pi_query(&query, frame) && enqueue_frame(frame);
}

/** @brief 将速度环 PI 写入、保存或恢复命令放入发送队列。 */
static bool enqueue_speed_pi_config(const m0603b223_speed_pi_config_t *request)
{
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_speed_pi_config(request, frame) && enqueue_frame(frame);
}

/* 控制帧只有两个反馈槽：速度槽固定，次槽在 Iq/位置与串口母线电流之间交替请求。 */
static uint8_t next_control_secondary_feedback_type(void)
{
    if (motor_.control.desired_mode == MOTOR_LOOP_MODE_CURRENT) {
        return motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_POSITION
                   ? M0603B223_PROTO_FEEDBACK_BUS_CURRENT
                   : M0603B223_PROTO_FEEDBACK_POSITION;
    }
    return motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_IQ_CURRENT
               ? M0603B223_PROTO_FEEDBACK_BUS_CURRENT
               : M0603B223_PROTO_FEEDBACK_IQ_CURRENT;
}

/** @brief 更新待发送控制给定并合并同周期旧给定。 */
static bool enqueue_control(int16_t setpoint, bool brake)
{
    const uint8_t                     secondary_type = next_control_secondary_feedback_type();
    const m0603b223_control_request_t request        = {
               .motor_id                = MOTOR_ID,
               .setpoint                = setpoint,
               .brake                   = brake,
               .feedback_1_type         = M0603B223_PROTO_FEEDBACK_SPEED,
               .feedback_2_type         = secondary_type,
               .acceleration_ms_per_rpm = motor_.config.acceleration_ms_per_rpm,
    };
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    if (!m0603b223_proto_build_control(&request, frame)) {
        return false;
    }
    motor_tx_queue_t *queue = &motor_.comm.tx;
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == M0603B223_PROTO_CMD_CONTROL) {
            memcpy(queue->frames[index], frame, sizeof(frame));
            return true;
        }
    }
    return enqueue_frame(frame);
}

/**
 * @brief 停止运动并移除待发送的速度指令。
 *
 * @retval true 状态已清除，且不需要刹车或刹车帧入队成功。
 * @retval false 需要刹车但刹车帧入队失败。
 */
static bool stop_motion_safely(void)
{
    motor_tx_queue_t *queue        = &motor_.comm.tx;
    const bool        should_brake = speed_mode_ready() && motor_.comm.id_frames_pending == 0U;
    motor_.motion.moving           = false;
    motor_.motion.settling         = false;
    motor_.motion.zero_sent        = false;
    motor_.motion.settle_since_ms  = 0U;
    /* 异常停车后下一笔定位必须重新提供运动曲线。 */
    motor_.motion.deceleration_um    = 0U;
    motor_.motion.settle_ms          = TARGET_SETTLE_MS;
    motor_.motion.seek_retract_limit = false;
    motor_.motion.creep_active       = false;
    for (uint8_t index = 0U; index < queue->count;) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == M0603B223_PROTO_CMD_CONTROL) {
            --queue->count;
            memmove(
                queue->frames[index], queue->frames[index + 1U],
                (size_t)(queue->count - index) * sizeof(queue->frames[0]));
        } else {
            ++index;
        }
    }
    if (should_brake && !enqueue_control(0, true)) {
        APP_LOGE(TAG, "Motor brake queue failed");
        return false;
    }
    return true;
}

/* 判断当前回零流程是否仍占用电机控制。 */
static bool homing_phase_active(motor_homing_phase_t phase)
{
    return phase == MOTOR_HOMING_WAITING || phase == MOTOR_HOMING_SEEKING || phase == MOTOR_HOMING_LIMIT_SETTLING ||
           phase == MOTOR_HOMING_RECOVERING;
}

/** @brief 判断速度环、使能与反馈是否同时就绪。 */
static bool speed_mode_ready(void)
{
    return motor_.control.mode_switch_phase == MODE_SWITCH_CONFIRMED && motor_.telemetry.motor_enabled &&
           motor_.telemetry.mode_ready && motor_.telemetry.mode == (uint8_t)M0603B223_PROTO_MODE_SPEED;
}

/** @brief 判断电流环、使能与反馈是否同时就绪。 */
static bool current_mode_ready(void)
{
    return motor_.control.mode_switch_phase == MODE_SWITCH_CONFIRMED && motor_.telemetry.motor_enabled &&
           motor_.telemetry.mode_ready && motor_.telemetry.mode == (uint8_t)M0603B223_PROTO_MODE_CURRENT;
}

/** @brief 清除电流环手推检测状态。 */
static void reset_assist_tracking(void)
{
    motor_.assist.active                = false;
    motor_.assist.current_raw           = 0;
    motor_.assist.logged_current_raw    = 0;
    motor_.assist.overspeed_latched     = false;
    motor_.assist.filtered_speed_raw    = 0;
    motor_.assist.assist_direction      = 0;
    motor_.assist.candidate_direction   = 0;
    motor_.assist.reverse_direction     = 0;
    motor_.assist.reverse_pending       = false;
    motor_.assist.speed_history_index   = 0U;
    motor_.assist.speed_history_count   = 0U;
    motor_.assist.direction_samples     = 0U;
    motor_.assist.stop_samples          = 0U;
    motor_.assist.reverse_samples       = 0U;
    motor_.assist.reverse_zero_since_ms = 0U;
    motor_.assist.last_assist_update_ms = 0U;
    motor_.telemetry.assist_active      = false;
    motor_.telemetry.assist_current_raw = 0;
}

/* 返回速度环安全停车原因的可读文本。 */
static const char *speed_loop_stop_reason_text(drv_m0603b223_speed_loop_stop_reason_t reason)
{
    switch (reason) {
    case DRV_M0603B223_SPEED_LOOP_STOP_IQ_CURRENT:
        return "speed loop Iq stall";
    case DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT:
        return "speed loop bus current stall";
    case DRV_M0603B223_SPEED_LOOP_STOP_PROGRESS:
        return "speed loop progress stall";
    case DRV_M0603B223_SPEED_LOOP_STOP_OUTWARD_LIMIT:
        return "speed loop outward stall";
    default:
        return "speed loop stall";
    }
}

/** @brief 请求目标控制模式；互切时先失能、延时、再使能并确认模式。 */
static void request_loop_mode(motor_loop_mode_t mode, const char *reason, uint32_t now_ms)
{
    /* 失败等待阶段只能失能；限位恢复状态机负责解除该门禁。 */
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        APP_LOGW(TAG, "Motor mode request rejected: waiting for GPIO41 reason=%s", reason);
        return;
    }
    if (mode == MOTOR_LOOP_MODE_UNKNOWN) {
        return;
    }
    if (motor_.control.mode_switch_phase == MODE_SWITCH_CONFIRMED && motor_.control.confirmed_mode == mode) {
        return;
    }
    if (motor_.control.desired_mode == mode && (motor_.control.mode_switch_phase == MODE_SWITCH_DISABLING ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_DELAY ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_ENABLING ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_MODE)) {
        return;
    }
    motor_.comm.tx.count                  = 0U;
    motor_.control.desired_mode           = mode;
    motor_.control.mode_requested_ms      = now_ms;
    motor_.control.mode_switch_started_ms = now_ms;
    motor_.control.last_mode_command_ms   = now_ms - MODE_COMMAND_RETRY_MS;
    motor_.control.mode_failed_since_ms   = now_ms;
    motor_.control.mode_retry_count       = 0U;
    motor_.control.mode_failed            = false;
    motor_.control.mode_switch_phase      = MODE_SWITCH_DISABLING;
    motor_.telemetry.mode_ready           = false;
    if (!enqueue_motor_action(M0603B223_PROTO_MOTOR_DISABLE)) {
        motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
        motor_.control.mode_failed          = true;
        motor_.control.mode_failed_since_ms = now_ms;
        return;
    }
    APP_LOGI(
        TAG, "Motor mode switch start: from=%u to=%u reason=%s", (unsigned int)motor_.control.confirmed_mode,
        (unsigned int)mode, reason);
}

/** @brief 获取上电参数同步中的目标速度段和 P/I 类型。 */
static void get_config_selector(uint8_t index, uint8_t *segment, bool *integral)
{
    if (segment != NULL) {
        *segment = (uint8_t)(index / 2U);
    }
    if (integral != NULL) {
        *integral = (index & 0x01U) != 0U;
    }
}

/** @brief 重新开始参数表下发握手。 */
static void reset_config_sync_state(void)
{
    motor_.control.config_index           = 0U;
    motor_.control.config_retry_count     = 0U;
    motor_.control.config_command_pending = false;
    motor_.control.config_sync_done       = false;
    motor_.control.config_sync_failed     = false;
}

/** @brief 逐项发送 ESP32 参数表中的速度环 PI，并等待电机确认。 */
static void process_config_sync(uint32_t now_ms)
{
    if (motor_.control.config_sync_done || motor_.control.config_sync_failed) {
        return;
    }
    if (motor_.control.config_index >= SPEED_PI_SEGMENT_COUNT * 2U) {
        motor_.control.config_sync_done = true;
        APP_LOGI(TAG, "Motor parameter table applied");
        return;
    }
    if (motor_.control.config_command_pending &&
        !elapsed(now_ms, motor_.control.last_config_command_ms + SPEED_PI_CONFIG_RETRY_MS)) {
        return;
    }
    if (motor_.control.config_retry_count >= SPEED_PI_CONFIG_RETRY_MAX) {
        motor_.control.config_sync_failed = true;
        (void)stop_motion_safely();
        APP_LOGE(TAG, "Motor parameter sync failed: index=%u", (unsigned int)motor_.control.config_index);
        return;
    }
    uint8_t segment  = 0U;
    bool    integral = false;
    get_config_selector(motor_.control.config_index, &segment, &integral);
    const m0603b223_speed_pi_config_t request = {
        .motor_id = MOTOR_ID,
        .segment  = segment,
        .integral = integral,
        .value    = integral ? motor_.config.speed_i_num[segment] : motor_.config.speed_p_num[segment],
        .action   = M0603B223_SPEED_PI_WRITE,
    };
    if (!enqueue_speed_pi_config(&request)) {
        return;
    }
    motor_.control.config_command_pending = true;
    motor_.control.last_config_command_ms = now_ms;
    ++motor_.control.config_retry_count;
    if (uart_log_enabled()) {
        APP_LOGI(
            TAG, "Motor parameter send: index=%u segment=%u type=%c retry=%u",
            (unsigned int)motor_.control.config_index, (unsigned int)segment, integral ? 'I' : 'P',
            (unsigned int)motor_.control.config_retry_count);
    }
}

/** @brief 记录电流环从请求到确认的实际耗时。 */
static void log_current_loop_restored(uint32_t now_ms)
{
    APP_LOGI(TAG, "Current loop restored: elapsed_ms=%lu", (unsigned long)(now_ms - motor_.control.mode_requested_ms));
}

/** @brief 推进失能、使能与目标模式握手。 */
static void process_mode_control(uint32_t now_ms)
{
    /* 已失能的回零失败状态禁止自动模式重试重新使能电机。 */
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return;
    }
    if (motor_.comm.id_frames_pending != 0U || motor_.comm.id_write_failed ||
        now_ms - motor_.comm.id_done_ms < ID_SETTLE_MS ||
        (motor_.motion.fault_latched && motor_.control.desired_mode != MOTOR_LOOP_MODE_CURRENT)) {
        return;
    }
    const uint8_t desired_mode   = (uint8_t)motor_.control.desired_mode;
    const bool    mode_confirmed = motor_.telemetry.motor_enabled && motor_.telemetry.mode == desired_mode;
    if (motor_.control.mode_failed) {
        if (mode_confirmed) {
            motor_.control.mode_failed       = false;
            motor_.control.mode_retry_count  = 0U;
            motor_.control.confirmed_mode    = motor_.control.desired_mode;
            motor_.control.mode_switch_phase = MODE_SWITCH_CONFIRMED;
            motor_.telemetry.mode_ready      = true;
            return;
        }
        if (!elapsed(now_ms, motor_.control.mode_failed_since_ms + MODE_FAILED_RETRY_MS)) {
            return;
        }
        motor_.control.mode_failed            = false;
        motor_.control.mode_retry_count       = 0U;
        motor_.control.mode_requested_ms      = now_ms;
        motor_.control.mode_switch_started_ms = now_ms;
        motor_.control.last_mode_command_ms   = now_ms - MODE_COMMAND_RETRY_MS;
        motor_.control.mode_switch_phase      = MODE_SWITCH_DISABLING;
        (void)enqueue_motor_action(M0603B223_PROTO_MOTOR_DISABLE);
        return;
    }
    if (!motor_.telemetry.motor_enabled && motor_.control.mode_switch_phase != MODE_SWITCH_DISABLING &&
        motor_.control.mode_switch_phase != MODE_SWITCH_DELAY) {
        motor_.telemetry.mode_ready = false;
    }
    if (!motor_.control.config_sync_done && motor_.control.mode_switch_phase == MODE_SWITCH_CONFIRMED) {
        motor_.telemetry.mode_ready = false;
        process_config_sync(now_ms);
        return;
    }
    switch ((motor_mode_switch_phase_t)motor_.control.mode_switch_phase) {
    case MODE_SWITCH_DISABLING: {
        /* 失能帧可能被清队列操作移除：超时未发出时补发，重试耗尽后按切换失败处理。 */
        if (!elapsed(now_ms, motor_.control.last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
            return;
        }
        bool              disable_queued = false;
        motor_tx_queue_t *queue          = &motor_.comm.tx;
        for (uint8_t index = 0U; index < queue->count; ++index) {
            if (queue->frames[index][0] == MOTOR_ID &&
                queue->frames[index][1] == (uint8_t)M0603B223_PROTO_CMD_SET_MODE &&
                queue->frames[index][2] == (uint8_t)M0603B223_PROTO_MOTOR_DISABLE) {
                disable_queued = true;
                break;
            }
        }
        if (disable_queued) {
            /* 失能帧仍在队列中，说明发送节拍尚未到达，顺延重试计时即可。 */
            motor_.control.last_mode_command_ms = now_ms;
            return;
        }
        if (motor_.control.mode_retry_count >= MODE_COMMAND_RETRY_MAX) {
            motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
            motor_.control.mode_failed          = true;
            motor_.control.mode_failed_since_ms = now_ms;
            (void)stop_motion_safely();
            APP_LOGE(TAG, "Motor mode switch failed: disable frame retry exhausted");
            return;
        }
        ++motor_.control.mode_retry_count;
        motor_.control.last_mode_command_ms = now_ms;
        const bool queued                   = enqueue_motor_action(M0603B223_PROTO_MOTOR_DISABLE);
        APP_LOGW(
            TAG, "Motor disable frame resent: retry=%u queued=%u", (unsigned int)motor_.control.mode_retry_count,
            (unsigned int)queued);
        break;
    }
    case MODE_SWITCH_DELAY:
        if (!elapsed(now_ms, motor_.control.mode_switch_started_ms + MODE_SWITCH_POWER_OFF_DELAY_MS)) {
            return;
        }
        motor_.control.mode_switch_phase    = MODE_SWITCH_ENABLING;
        motor_.control.last_mode_command_ms = now_ms;
        motor_.control.mode_retry_count     = 0U;
        if (!enqueue_motor_action(M0603B223_PROTO_MOTOR_ENABLE)) {
            motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
            motor_.control.mode_failed          = true;
            motor_.control.mode_failed_since_ms = now_ms;
        }
        break;
    case MODE_SWITCH_ENABLING:
        if (!motor_.telemetry.motor_enabled) {
            if (elapsed(now_ms, motor_.control.last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
                if (motor_.control.mode_retry_count >= MODE_COMMAND_RETRY_MAX) {
                    motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
                    motor_.control.mode_failed          = true;
                    motor_.control.mode_failed_since_ms = now_ms;
                } else {
                    ++motor_.control.mode_retry_count;
                    motor_.control.last_mode_command_ms = now_ms;
                    (void)enqueue_motor_action(M0603B223_PROTO_MOTOR_ENABLE);
                }
            }
            return;
        }
        motor_.control.mode_switch_phase    = MODE_SWITCH_MODE;
        motor_.control.last_mode_command_ms = now_ms;
        if (!enqueue_mode((m0603b223_proto_mode_t)desired_mode)) {
            motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
            motor_.control.mode_failed          = true;
            motor_.control.mode_failed_since_ms = now_ms;
        }
        break;
    case MODE_SWITCH_MODE:
        if (mode_confirmed) {
            motor_.control.confirmed_mode    = motor_.control.desired_mode;
            motor_.control.mode_switch_phase = MODE_SWITCH_CONFIRMED;
            motor_.control.mode_retry_count  = 0U;
            motor_.control.mode_failed       = false;
            motor_.telemetry.mode_ready      = true;
            APP_LOGI(
                TAG, "Motor mode switch confirmed: mode=%u elapsed_ms=%lu", (unsigned int)desired_mode,
                (unsigned long)(now_ms - motor_.control.mode_requested_ms));
            if (desired_mode == (uint8_t)MOTOR_LOOP_MODE_CURRENT) {
                log_current_loop_restored(now_ms);
            }
            return;
        }
        if (!elapsed(now_ms, motor_.control.last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
            return;
        }
        const bool timeout = desired_mode == (uint8_t)MOTOR_LOOP_MODE_CURRENT
                                 ? elapsed(now_ms, motor_.control.mode_requested_ms + CURRENT_MODE_CONFIRM_TIMEOUT_MS)
                                 : motor_.control.mode_retry_count >= MODE_COMMAND_RETRY_MAX;
        if (timeout) {
            motor_.control.mode_switch_phase    = MODE_SWITCH_FAILED;
            motor_.control.mode_failed          = true;
            motor_.control.mode_failed_since_ms = now_ms;
            (void)stop_motion_safely();
            APP_LOGE(
                TAG, "Motor mode switch failed: desired_mode=%u enabled=%u mode=%u", (unsigned int)desired_mode,
                (unsigned int)motor_.telemetry.motor_enabled, (unsigned int)motor_.telemetry.mode);
            return;
        }
        ++motor_.control.mode_retry_count;
        motor_.control.last_mode_command_ms = now_ms;
        (void)enqueue_mode((m0603b223_proto_mode_t)desired_mode);
        break;
    case MODE_SWITCH_FAILED:
        motor_.telemetry.mode_ready = false;
        break;
    case MODE_SWITCH_IDLE:
    case MODE_SWITCH_CONFIRMED:
    default:
        break;
    }
}

/** @brief 判断故障码是否仅包含堵转故障位。 */
static bool is_stall_only_fault(uint8_t fault_code)
{
    const uint8_t non_stall_bits = fault_code & (uint8_t)~M0603_STALL_FAULT_CODE;
    return (fault_code & M0603_STALL_FAULT_CODE) != 0U && non_stall_bits == 0U;
}

/** @brief 判断串口母线电流是否有效且低于堵转恢复阈值。 */
static bool is_bus_current_low(void)
{
    /* 母线电流全部来自串口解析，仅新鲜有效样本参与低电流堵转恢复判定。 */
    return motor_.telemetry.bus_current_valid && motor_.telemetry.bus_current_ma < motor_.config.stall_clear_current_ma;
}

/* 判断串口母线电流反馈是否仍在有效期内。 */
static bool bus_current_feedback_fresh(uint32_t now_ms)
{
    return motor_.comm.last_bus_current_ms != 0U &&
           now_ms - motor_.comm.last_bus_current_ms < BUS_CURRENT_FEEDBACK_TIMEOUT_MS;
}

/** @brief 判断低电流恢复期间是否应忽略旧堵转状态。 */
static bool should_ignore_stall_fault(uint8_t fault_code)
{
    return motor_.motion.stall_clear_armed && is_stall_only_fault(fault_code) && is_bus_current_low();
}

/** @brief 停止运动并锁存电机报告的故障。 */
static void latch_motor_fault(uint8_t fault_code)
{
    (void)stop_motion_safely();
    motor_.telemetry.fault_code = fault_code;
    motor_.motion.fault_latched = true;
    reset_assist_tracking();
    if (!is_stall_only_fault(fault_code)) {
        motor_.motion.stall_low_current_timing = false;
        motor_.motion.stall_clear_armed        = false;
    }
}

/** @brief 将通信错误转为离线状态。 */
static void mark_communication_failed(void)
{
    (void)stop_motion_safely();
    motor_.telemetry.online        = false;
    motor_.telemetry.motor_enabled = false;
    motor_.telemetry.mode_ready    = false;
    motor_.telemetry.control_valid = false;
    reset_assist_tracking();
    motor_.control.mode_retry_count = 0U;
    motor_.control.mode_failed      = false;
    reset_config_sync_state();
}

/** @brief 采样通用机械限位并完成时间窗去抖；读取失败时按已触发处理。 */
static void sample_limit(uint32_t now_ms)
{
    bool       active               = true;
    const bool read_ok              = bsp_tray_limit_active(&active);
    motor_.homing.limit_read_failed = !read_ok;
    motor_.telemetry.limit_active   = read_ok ? active : true;
    const bool sampled_active       = motor_.telemetry.limit_active;
    if (!motor_.homing.limit_filter_initialized) {
        motor_.homing.limit_candidate_active   = sampled_active;
        motor_.homing.limit_stable_active      = sampled_active;
        motor_.homing.limit_candidate_since_ms = now_ms;
        motor_.homing.limit_filter_initialized = true;
    } else if (sampled_active != motor_.homing.limit_candidate_active) {
        motor_.homing.limit_candidate_active   = sampled_active;
        motor_.homing.limit_candidate_since_ms = now_ms;
    } else if (
        sampled_active != motor_.homing.limit_stable_active &&
        elapsed(now_ms, motor_.homing.limit_candidate_since_ms + HOMING_LIMIT_DEBOUNCE_MS)) {
        motor_.homing.limit_stable_active = sampled_active;
    }
}

/** @brief 判断回零所需的握手、模式与位置反馈是否就绪。 */
static bool homing_feedback_ready(uint32_t now_ms)
{
    const bool online       = motor_.telemetry.online;
    const bool mode_ready   = speed_mode_ready();
    const bool raw_valid    = motor_.position.raw_valid;
    const bool id_done      = motor_.comm.id_frames_pending == 0U && !motor_.comm.id_write_failed;
    const bool feedback_new = now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
    return online && mode_ready && motor_.control.config_sync_done && raw_valid && id_done && feedback_new;
}

/* 仅认可真实读取成功、完成去抖且仍保持触发的机械限位。 */
static bool prv_limit_confirmed(uint32_t now_ms)
{
    return !motor_.homing.limit_read_failed && motor_.homing.limit_candidate_active &&
           motor_.homing.limit_stable_active &&
           elapsed(now_ms, motor_.homing.limit_candidate_since_ms + HOMING_LIMIT_DEBOUNCE_MS);
}

/* 限位去抖确认后立即将当前位置重新锚定为机械零点，每次触发只清零一次。 */
static void prv_zero_position_at_limit(uint32_t now_ms)
{
    if (!prv_limit_confirmed(now_ms)) {
        /* 只有限位真实释放后才解除锁存，避免持续触发或向外脱离过程中重复清零。 */
        if (!motor_.homing.limit_read_failed && !motor_.homing.limit_candidate_active &&
            !motor_.homing.limit_stable_active) {
            motor_.position.limit_zero_latched = false;
        }
        return;
    }
    if (motor_.position.limit_zero_latched) {
        return;
    }
    if (!motor_.position.origin_valid) {
        /* 原点尚未建立时由回零停稳确认流程建立零点，这里只锁存本次触发。 */
        motor_.position.limit_zero_latched = true;
        return;
    }
    if (!motor_.position.raw_valid || now_ms - motor_.comm.last_position_ms >= POSITION_TIMEOUT_MS) {
        return;
    }
    const int32_t previous_position_um = motor_.telemetry.position_um;
    motor_.position.origin_ticks       = motor_.position.raw_ticks;
    motor_.telemetry.position_um       = 0;
    motor_.position.limit_zero_latched = true;
    APP_LOGI(
        TAG, "Position zeroed at GPIO41 limit: raw_ticks=%lld previous_position_um=%ld",
        (long long)motor_.position.raw_ticks, (long)previous_position_um);
}

/* 回零失败后只发送失能动作，未确认失能时按固定间隔重试。 */
static void prv_disable_homing_motor(uint32_t now_ms)
{
    motor_.comm.tx.count                = 0U;
    motor_.control.mode_switch_phase    = MODE_SWITCH_DISABLING;
    motor_.control.last_mode_command_ms = now_ms;
    if (!enqueue_motor_action(M0603B223_PROTO_MOTOR_DISABLE)) {
        APP_LOGE(TAG, "Homing recovery motor disable queue failed");
    }
}

/** @brief 回零失败后清除运动给定并失能，等待用户实际触发机械限位。 */
static void fail_homing(const char *reason)
{
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return;
    }
    const uint32_t now_ms              = (uint32_t)(esp_timer_get_time() / 1000);
    motor_.homing.phase                = MOTOR_HOMING_FAILED;
    motor_.homing.stable_samples       = 0U;
    motor_.homing.settle_retry_count   = 0U;
    motor_.motion.fault_latched        = true;
    motor_.telemetry.homing_failed     = true;
    motor_.motion.target_um            = 0;
    motor_.motion.moving               = false;
    motor_.motion.settling             = false;
    motor_.motion.zero_sent            = false;
    motor_.motion.settle_since_ms      = 0U;
    motor_.position.origin_valid       = false;
    motor_.telemetry.origin_valid      = false;
    motor_.telemetry.position_um       = -1;
    motor_.telemetry.mode_ready        = false;
    motor_.control.desired_mode        = MOTOR_LOOP_MODE_UNKNOWN;
    motor_.control.confirmed_mode      = MOTOR_LOOP_MODE_UNKNOWN;
    motor_.homing.recovery_limit_armed = !motor_.homing.limit_candidate_active;
    motor_.homing.position_retract     = false;
    reset_assist_tracking();
    prv_disable_homing_motor(now_ms);
    APP_LOGE(TAG, "Homing failed: %s; motor disabled pending GPIO41", reason);
}

/** @brief 用当前原始位置建立机械零点并完成回零。 */
static void confirm_origin(uint32_t now_ms)
{
    /* 原点只来自真实限位和新鲜零速反馈，绝不以逻辑位置容差代替。 */
    if (!prv_limit_confirmed(now_ms) || !motor_.position.raw_valid ||
        now_ms - motor_.comm.last_position_ms >= POSITION_TIMEOUT_MS || !motor_.telemetry.control_valid ||
        motor_.telemetry.speed_raw != 0 || now_ms - motor_.comm.last_control_feedback_ms >= POSITION_TIMEOUT_MS ||
        motor_.motion.fault_latched || motor_.telemetry.fault_code != 0U) {
        fail_homing("limit or stopped feedback unavailable");
        return;
    }
    motor_.position.origin_ticks         = motor_.position.raw_ticks;
    motor_.position.origin_valid         = true;
    motor_.telemetry.origin_valid        = true;
    motor_.telemetry.position_um         = 0;
    motor_.telemetry.homing_failed       = false;
    motor_.motion.target_um              = 0;
    motor_.motion.moving                 = false;
    motor_.motion.settling               = false;
    motor_.motion.settle_since_ms        = 0U;
    motor_.motion.zero_sent              = true;
    motor_.homing.phase                  = MOTOR_HOMING_DONE;
    motor_.homing.stable_samples         = 0U;
    motor_.homing.settle_retry_count     = 0U;
    motor_.homing.confirm_existing_limit = false;
    motor_.homing.position_retract       = false;
    motor_.comm.last_zero_control_ms     = now_ms;
    APP_LOGI(TAG, "Mechanical origin confirmed at raw_ticks=%lld", (long long)motor_.position.origin_ticks);
    request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "homing complete", now_ms);
}

/* 失败后持续观察限位；仅在确认失能及真实限位触发后重新初始化电机控制。 */
static void prv_process_failed_homing(uint32_t now_ms)
{
    if (!motor_.homing.limit_read_failed && !motor_.homing.limit_candidate_active &&
        !motor_.homing.limit_stable_active) {
        motor_.homing.recovery_limit_armed = true;
    }
    const bool disabled = motor_.telemetry.online && !motor_.telemetry.motor_enabled &&
                          motor_.control.mode_switch_phase == MODE_SWITCH_IDLE;
    if (!disabled && elapsed(now_ms, motor_.control.last_mode_command_ms + MODE_COMMAND_RETRY_MS)) {
        prv_disable_homing_motor(now_ms);
    }
    if (!disabled || !motor_.homing.recovery_limit_armed || !prv_limit_confirmed(now_ms) ||
        motor_.comm.id_frames_pending != 0U || motor_.comm.id_write_failed || motor_.telemetry.fault_code != 0U) {
        return;
    }
    /* 保留本次上电 ID 和 UART/GPIO 资源，只重新执行模式、参数与反馈握手。 */
    motor_.homing.phase                 = MOTOR_HOMING_RECOVERING;
    motor_.homing.deadline_ms           = now_ms + homing_timeout_ms();
    motor_.homing.stable_samples        = 0U;
    motor_.homing.last_stop_feedback_ms = motor_.comm.last_control_feedback_ms;
    motor_.homing.last_brake_ms         = now_ms - HOMING_BRAKE_RETRY_MS;
    motor_.motion.fault_latched         = false;
    motor_.telemetry.control_valid      = false;
    motor_.position.has_last_position   = false;
    motor_.position.raw_valid           = false;
    motor_.control.mode_switch_phase    = MODE_SWITCH_IDLE;
    reset_config_sync_state();
    request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "GPIO41 homing recovery", now_ms);
    APP_LOGI(TAG, "Homing recovery initialized: GPIO41 active; waiting for current mode and parameters");
}

/* 限位恢复阶段只发零电流，参数与新鲜停稳反馈确认完成后才开放双向助力。 */
static void prv_process_homing_recovery(uint32_t now_ms)
{
    if (motor_.homing.limit_read_failed || !motor_.homing.limit_candidate_active ||
        !motor_.homing.limit_stable_active || motor_.motion.fault_latched || motor_.control.mode_failed ||
        motor_.control.config_sync_failed || elapsed(now_ms, motor_.homing.deadline_ms)) {
        fail_homing("GPIO41 recovery handshake failed or limit released");
        return;
    }
    if (!current_mode_ready() || !motor_.control.config_sync_done || !motor_.position.raw_valid ||
        now_ms - motor_.comm.last_position_ms >= POSITION_TIMEOUT_MS) {
        return;
    }
    if (elapsed(now_ms, motor_.homing.last_brake_ms + HOMING_BRAKE_RETRY_MS) && enqueue_control(0, false)) {
        motor_.homing.last_brake_ms = now_ms;
    }
    if (motor_.telemetry.control_valid && motor_.comm.last_control_feedback_ms != motor_.homing.last_stop_feedback_ms) {
        motor_.homing.last_stop_feedback_ms = motor_.comm.last_control_feedback_ms;
        motor_.homing.stable_samples =
            motor_.telemetry.speed_raw == 0 ? (uint8_t)(motor_.homing.stable_samples + 1U) : 0U;
    }
    if (motor_.homing.stable_samples >= HOMING_SETTLE_SAMPLES) {
        confirm_origin(now_ms);
        if (motor_.homing.phase == MOTOR_HOMING_DONE) {
            APP_LOGI(TAG, "Homing GPIO41 recovery confirmed: bidirectional current assist ready");
        }
    }
}

/** @brief 开始等待限位触发后的静止确认。 */
static void begin_limit_settle(uint32_t now_ms)
{
    if (motor_.homing.phase == MOTOR_HOMING_LIMIT_SETTLING) {
        return;
    }
    /* 普通零目标仍允许随动或人工新目标接管，不把它升级成不可中断的重新回零。 */
    motor_.homing.position_retract = motor_.homing.phase == MOTOR_HOMING_DONE;
    if (motor_.homing.position_retract) {
        motor_.homing.overall_deadline_ms = now_ms + homing_timeout_ms();
    }
    if (!stop_motion_safely()) {
        fail_homing("limit brake queue failed");
        return;
    }
    motor_.homing.phase                 = MOTOR_HOMING_LIMIT_SETTLING;
    motor_.homing.deadline_ms           = now_ms + HOMING_SETTLE_TOUT_MS;
    motor_.homing.last_brake_ms         = now_ms;
    motor_.homing.stable_samples        = 0U;
    motor_.homing.last_stop_feedback_ms = motor_.comm.last_control_feedback_ms;
    motor_.homing.settle_retry_count    = 0U;
    motor_.motion.target_um             = 0;
    APP_LOGI(
        TAG, "Retract limit active; waiting for stable stop: position_retract=%u",
        (unsigned int)motor_.homing.position_retract);
}

/** @brief 在限位稳定确认超时后重发刹车并重新开始稳定采样。 */
static bool retry_limit_settle(uint32_t now_ms)
{
    if (motor_.homing.settle_retry_count >= HOMING_SETTLE_RETRY_MAX) {
        return false;
    }
    if (!enqueue_control(0, true)) {
        return false;
    }
    ++motor_.homing.settle_retry_count;
    motor_.homing.deadline_ms    = now_ms + HOMING_SETTLE_TOUT_MS;
    motor_.homing.last_brake_ms  = now_ms;
    motor_.homing.stable_samples = 0U;
    motor_.motion.zero_sent      = true;
    APP_LOGW(TAG, "Limit settle retry: retry=%u", (unsigned int)motor_.homing.settle_retry_count);
    return true;
}

/** @brief 开始向机械限位方向回退。 */
static void begin_homing_seek(void)
{
    motor_.homing.phase          = MOTOR_HOMING_SEEKING;
    motor_.homing.deadline_ms    = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples = 0U;
    motor_.motion.moving         = true;
    motor_.motion.zero_sent      = false;
    APP_LOGI(TAG, "Homing started: retract at %u rpm", motor_.motion.max_speed_raw / 10U);
}

/** @brief 限位在静止确认阶段释放时继续寻找真实限位。 */
static void resume_homing_seek(void)
{
    /* 普通零目标的限位抖动继续普通定位，保持其可中断语义及已有原点。 */
    const bool ordinary_retract    = motor_.homing.position_retract;
    motor_.homing.phase            = ordinary_retract ? MOTOR_HOMING_DONE : MOTOR_HOMING_SEEKING;
    motor_.homing.position_retract = false;
    motor_.homing.deadline_ms      = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples   = 0U;
    motor_.motion.moving           = true;
    motor_.motion.zero_sent        = false;
    APP_LOGW(TAG, "Limit released during settle; resuming seek: origin_retained=%u", (unsigned int)ordinary_retract);
}

/**
 * @brief 静止确认期间在速度反馈仍非零时周期性重发刹车。
 *
 * @param now_ms 当前时间，单位 ms。
 * @retval true 当前无需重发或刹车帧入队成功。
 * @retval false 刹车帧入队失败。
 * @note 仅由控制任务调用。
 */
static bool maintain_homing_brake(uint32_t now_ms)
{
    /* 即使缓存速度为零也继续查询零速，停稳样本必须来自不同控制反馈。 */
    if (!elapsed(now_ms, motor_.homing.last_brake_ms + HOMING_BRAKE_RETRY_MS)) {
        return true;
    }
    if (!enqueue_control(0, true)) {
        return false;
    }
    motor_.homing.last_brake_ms = now_ms;
    motor_.motion.zero_sent     = true;
    return true;
}

/** @brief 推进 M0603B223 上电回零和正常回退触发的归零流程。 */
static void process_homing(uint32_t now_ms)
{
    const motor_homing_phase_t phase = motor_.homing.phase;
    /* 失败后的恢复不再主动向内寻位，实际限位必须保持到重新初始化完成。 */
    if (phase == MOTOR_HOMING_RECOVERING) {
        prv_process_homing_recovery(now_ms);
        return;
    }
    if (phase == MOTOR_HOMING_NOT_STARTED || phase == MOTOR_HOMING_DONE || phase == MOTOR_HOMING_FAILED) {
        return;
    }
    if (phase == MOTOR_HOMING_SEEKING && prv_limit_confirmed(now_ms)) {
        begin_limit_settle(now_ms);
        return;
    }
    if (phase != MOTOR_HOMING_LIMIT_SETTLING && elapsed(now_ms, motor_.homing.overall_deadline_ms)) {
        fail_homing("timeout");
        return;
    }
    if (elapsed(now_ms, motor_.homing.deadline_ms)) {
        if (phase != MOTOR_HOMING_LIMIT_SETTLING || !retry_limit_settle(now_ms)) {
            fail_homing(phase == MOTOR_HOMING_LIMIT_SETTLING ? "limit settle timeout" : "timeout");
        }
        return;
    }
    if (motor_.homing.limit_read_failed) {
        fail_homing("limit input read failed");
        return;
    }
    if (motor_.motion.fault_latched) {
        fail_homing("motor fault");
        return;
    }
    if (motor_.control.mode_failed) {
        fail_homing("mode switch failed");
        return;
    }
    if (motor_.control.config_sync_failed) {
        fail_homing("parameter sync failed");
        return;
    }
    if (phase != MOTOR_HOMING_WAITING && !homing_feedback_ready(now_ms)) {
        fail_homing("feedback unavailable");
        return;
    }

    const bool active = prv_limit_confirmed(now_ms);
    switch (phase) {
    case MOTOR_HOMING_WAITING:
        if (!homing_feedback_ready(now_ms)) {
            return;
        }
        if (active) {
            /* GPIO41 已触发时直接停稳确认，不为了解除信号主动向外运动。 */
            motor_.homing.confirm_existing_limit = true;
            APP_LOGI(TAG, "Startup limit already active; confirming origin without outward release");
            begin_limit_settle(now_ms);
        } else {
            motor_.homing.confirm_existing_limit = false;
            begin_homing_seek();
        }
        break;
    case MOTOR_HOMING_SEEKING:
        if (!enqueue_control(motor_.motion.max_speed_raw, false)) {
            fail_homing("seek command queue failed");
        }
        break;
    case MOTOR_HOMING_LIMIT_SETTLING:
        if (!maintain_homing_brake(now_ms)) {
            fail_homing("limit brake retry failed");
            break;
        }
        if (!active) {
            if (motor_.homing.confirm_existing_limit) {
                fail_homing("existing limit released during confirmation");
            } else {
                resume_homing_seek();
            }
            break;
        }
        /* 连续停稳次数只随新反馈增加，不能把同一份缓存重复算作五个样本。 */
        if (motor_.telemetry.control_valid &&
            motor_.comm.last_control_feedback_ms != motor_.homing.last_stop_feedback_ms) {
            motor_.homing.last_stop_feedback_ms = motor_.comm.last_control_feedback_ms;
            motor_.homing.stable_samples =
                (active && motor_.telemetry.speed_raw == 0) ? (uint8_t)(motor_.homing.stable_samples + 1U) : 0U;
        }
        if (motor_.homing.stable_samples >= HOMING_SETTLE_SAMPLES) {
            confirm_origin(now_ms);
        }
        break;
    default:
        break;
    }
}

/** @brief 在堵转后母线电流持续低于阈值时清除软件锁存。 */
static void update_stall_clear_state(uint32_t now_ms)
{
    if (!is_bus_current_low()) {
        motor_.motion.stall_low_current_timing = false;
        motor_.motion.stall_clear_armed        = false;
        return;
    }
    const bool stall_latched = motor_.motion.fault_latched && is_stall_only_fault(motor_.telemetry.fault_code);
    if (!stall_latched) {
        return;
    }
    if (!motor_.motion.stall_low_current_timing) {
        motor_.motion.stall_low_current_timing   = true;
        motor_.motion.stall_low_current_since_ms = now_ms;
        return;
    }
    if (!elapsed(now_ms, motor_.motion.stall_low_current_since_ms + motor_.config.stall_clear_hold_ms)) {
        return;
    }
    motor_.motion.fault_latched            = false;
    motor_.motion.stall_low_current_timing = false;
    motor_.motion.stall_clear_armed        = true;
    motor_.motion.moving                   = false;
    motor_.motion.zero_sent                = false;
    motor_.telemetry.fault_code            = 0U;
    motor_.comm.last_zero_control_ms       = now_ms - CONTROL_RETRY_MS;
    APP_LOGI(TAG, "Stall fault cleared after low supply current");
}

/** @brief 周期发送队首帧并确认 UART 发送完成。 */
static void send_queued_frame(uint32_t now_ms)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    if (queue->count == 0U || (queue->sent && now_ms - queue->last_send_ms < FRAME_INTERVAL_MS)) {
        return;
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    memcpy(frame, queue->frames[0], sizeof(frame));
    --queue->count;
    memmove(queue->frames, queue->frames + 1, (size_t)queue->count * sizeof(queue->frames[0]));
    queue->last_send_ms = now_ms;
    queue->sent         = true;
    const bool id_frame = frame[0] == 0xAAU && frame[1] == 0x55U;
    if (frame[1] == (uint8_t)M0603B223_PROTO_CMD_CONTROL) {
        motor_.comm.last_feedback_1_type = frame[4];
        motor_.comm.last_feedback_2_type = frame[5];
    }
    log_uart_frame("TX", frame);
    if (!bsp_tray_m0603b223_write(frame, sizeof(frame))) {
        APP_LOGE(TAG, "UART write failed: command=0x%02x", (unsigned int)frame[1]);
        if (id_frame)
            motor_.comm.id_write_failed = true;
        mark_communication_failed();
        return;
    }
    if (!bsp_tray_m0603b223_wait_tx_done(UART_TX_TIMEOUT_MS)) {
        APP_LOGE(TAG, "UART TX completion timeout or failure: command=0x%02x", (unsigned int)frame[1]);
        if (id_frame)
            motor_.comm.id_write_failed = true;
        mark_communication_failed();
        return;
    }
    queue->last_send_ms = (uint32_t)(esp_timer_get_time() / 1000);
    /* 失能等待 GPIO41 时不得把失能动作推进成自动使能延时阶段。 */
    if (motor_.homing.phase != MOTOR_HOMING_FAILED && frame[1] == (uint8_t)M0603B223_PROTO_CMD_SET_MODE &&
        frame[2] == (uint8_t)M0603B223_PROTO_MOTOR_DISABLE) {
        motor_.control.mode_switch_phase      = MODE_SWITCH_DELAY;
        motor_.control.mode_switch_started_ms = queue->last_send_ms;
    }
    if (id_frame && motor_.comm.id_frames_pending > 0U) {
        --motor_.comm.id_frames_pending;
        if (motor_.comm.id_frames_pending == 0U) {
            motor_.comm.id_done_ms = now_ms;
        }
    }
}

/** @brief 按 32768 刻度周期计算相邻单圈位置的带符号增量。 */
static int32_t position_sample_delta(uint16_t previous_raw, uint16_t current_raw)
{
    const int32_t scale = (int32_t)POSITION_SCALE;
    const int32_t half  = scale / 2;
    int32_t       delta = (int32_t)current_raw - (int32_t)previous_raw;
    if (delta > half) {
        delta -= scale;
    } else if (delta < -half) {
        delta += scale;
    }
    return delta;
}

/** @brief 判断相邻位置增量是否符合当前速度和时间间隔。 */
static bool position_delta_is_plausible(int32_t delta, uint32_t elapsed_ms, int16_t max_speed_raw)
{
    if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
        return false;
    }
    const int64_t absolute_delta   = delta < 0 ? -(int64_t)delta : (int64_t)delta;
    const int64_t speed_raw        = max_speed_raw > 0 ? (int64_t)max_speed_raw : (int64_t)DEFAULT_MAX_SPEED_RAW;
    const int64_t ticks_per_second = speed_raw * POSITION_SCALE / MOTOR_SPEED_RAW_PER_MINUTE;
    const int64_t expected_ticks   = ticks_per_second * elapsed_ms / 1000LL;
    const int64_t tolerance_ticks  = POSITION_TOLERANCE_UM * POSITION_SCALE / MICROMETERS_PER_REVOLUTION;
    const int64_t allowed_ticks    = expected_ticks + expected_ticks / 2LL + tolerance_ticks;
    return absolute_delta <= allowed_ticks && absolute_delta < POSITION_SCALE / 2LL;
}

/** @brief 位置反馈异常后安全停车并从限位重新建立零点。 */
static void restart_homing_after_feedback_error(uint32_t now_ms)
{
    /* 手动推板阶段的编码器变化不得绕过失能等待；恢复握手异常则重新失能。 */
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return;
    }
    if (motor_.homing.phase == MOTOR_HOMING_RECOVERING) {
        fail_homing("position feedback discontinuity during GPIO41 recovery");
        return;
    }
    (void)stop_motion_safely();
    motor_.homing.phase                    = MOTOR_HOMING_WAITING;
    motor_.homing.overall_deadline_ms      = now_ms + homing_timeout_ms();
    motor_.homing.deadline_ms              = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples           = 0U;
    motor_.homing.settle_retry_count       = 0U;
    motor_.homing.limit_filter_initialized = false;
    motor_.motion.target_um                = 0;
    motor_.position.origin_valid           = false;
    motor_.telemetry.origin_valid          = false;
    motor_.telemetry.position_um           = -1;
    motor_.telemetry.homing_failed         = false;
    request_loop_mode(MOTOR_LOOP_MODE_SPEED, "feedback recovery", now_ms);
    APP_LOGW(TAG, "Position feedback discontinuity; restarting homing");
}

/** @brief 将单圈位置按连续增量展开为累计原始位置。 */
static void update_position_raw(const m0603b223_proto_telemetry_t *feedback, uint32_t now_ms)
{
    const int64_t protocol_raw_ticks = (int64_t)feedback->revolutions * POSITION_SCALE + feedback->position_raw;
    int64_t       next_raw_ticks     = protocol_raw_ticks;
    bool          restart_homing     = false;
    if (motor_.position.has_last_position) {
        const int32_t  delta      = position_sample_delta(motor_.position.last_position_raw, feedback->position_raw);
        const uint32_t elapsed_ms = now_ms - motor_.comm.last_position_ms;
        const int16_t  speed_limit_raw = motor_.telemetry.mode == (uint8_t)M0603B223_PROTO_MODE_CURRENT
                                             ? HARD_MAX_SPEED_RAW
                                             : motor_.motion.max_speed_raw;
        if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
            APP_LOGW(TAG, "Position feedback gap=%lums; resynchronizing", (unsigned long)elapsed_ms);
        } else if (!position_delta_is_plausible(delta, elapsed_ms, speed_limit_raw)) {
            restart_homing = true;
        } else {
            next_raw_ticks = motor_.position.raw_ticks + delta;
        }
    }
    motor_.position.raw_ticks         = next_raw_ticks;
    motor_.position.last_position_raw = feedback->position_raw;
    motor_.position.has_last_position = true;
    motor_.position.raw_valid         = true;
    motor_.comm.last_position_ms      = now_ms;
    if (restart_homing) {
        motor_.position.origin_valid  = false;
        motor_.telemetry.origin_valid = false;
        motor_.telemetry.position_um  = -1;
        restart_homing_after_feedback_error(now_ms);
    }
}

/** @brief 在日志开关启用时输出一帧完整 HEX。 */
static void log_uart_frame(const char *direction, const uint8_t *frame)
{
    if (frame == NULL || !uart_log_enabled()) {
        return;
    }
    APP_LOGI(
        TAG, "Motor %s: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X", direction, (unsigned int)frame[0],
        (unsigned int)frame[1], (unsigned int)frame[2], (unsigned int)frame[3], (unsigned int)frame[4],
        (unsigned int)frame[5], (unsigned int)frame[6], (unsigned int)frame[7], (unsigned int)frame[8],
        (unsigned int)frame[9]);
}

/** @brief 输出一帧反馈中可解析的字段。 */
static void log_uart_feedback(const m0603b223_proto_telemetry_t *feedback)
{
    if (feedback == NULL || !uart_log_enabled()) {
        return;
    }
    switch (feedback->command) {
    case M0603B223_PROTO_CMD_SET_ID_RESPONSE:
        APP_LOGI(TAG, "Motor ID feedback: fault=0x%02X", (unsigned int)feedback->fault_code);
        break;
    case M0603B223_PROTO_CMD_CONTROL:
        APP_LOGI(
            TAG,
            "Motor control feedback: f1_type=0x%02X f1_raw=%d f2_type=0x%02X f2_raw=%d "
            "accel_ms_per_rpm=%u temp_c=%d fault=0x%02X",
            (unsigned int)motor_.comm.last_feedback_1_type, feedback->feedback_1_raw,
            (unsigned int)motor_.comm.last_feedback_2_type, feedback->feedback_2_raw,
            (unsigned int)feedback->acceleration_time_ms_per_rpm, feedback->temperature_c,
            (unsigned int)feedback->fault_code);
        break;
    case M0603B223_PROTO_CMD_FEEDBACK:
        APP_LOGI(
            TAG, "Motor position feedback: revolutions=%ld position_raw=%u fault=0x%02X", (long)feedback->revolutions,
            (unsigned int)feedback->position_raw, (unsigned int)feedback->fault_code);
        break;
    case M0603B223_PROTO_CMD_SET_MODE:
    case M0603B223_PROTO_CMD_QUERY_MODE:
        APP_LOGI(
            TAG, "Motor mode feedback: mode=0x%02X state_raw=0x%02X enabled=%u fault=0x%02X",
            (unsigned int)feedback->mode, (unsigned int)feedback->motor_state_raw,
            (unsigned int)feedback->motor_enabled, (unsigned int)feedback->fault_code);
        break;
    case M0603B223_PROTO_CMD_QUERY_SPEED_PI:
        APP_LOGI(
            TAG, "Motor speed PI feedback: selector=0x%02X value=%lu", (unsigned int)feedback->speed_pi_selector,
            (unsigned long)feedback->speed_pi_value);
        break;
    case M0603B223_PROTO_CMD_WRITE_SPEED_PI:
        APP_LOGI(
            TAG, "Motor speed PI config feedback: selector=0x%02X value=%lu", (unsigned int)feedback->speed_pi_selector,
            (unsigned long)feedback->speed_pi_value);
        break;
    case M0603B223_PROTO_CMD_QUERY_VERSION:
        APP_LOGI(
            TAG,
            "Motor version feedback: date=20%02u-%02u-%02u model=0x%02X software=0x%02X "
            "hardware=0x%02X",
            (unsigned int)feedback->version_year, (unsigned int)feedback->version_month,
            (unsigned int)feedback->version_day, (unsigned int)feedback->motor_model,
            (unsigned int)feedback->software_version, (unsigned int)feedback->hardware_version);
        break;
    default:
        break;
    }
}

/* 按 4 A / 32767 满量程把有符号原始电流转换为 mA。 */
static double current_raw_to_ma(int16_t current_raw)
{
    return (double)current_raw * MOTOR_CURRENT_FULL_SCALE_MA / MOTOR_CURRENT_RAW_FULL_SCALE;
}

/* 记录新的 Iq 样本、采样时刻和用于遇阻判定的序号。 */
static void update_iq_current_sample(int16_t current_raw, uint32_t now_ms)
{
    motor_.telemetry.iq_current_raw = current_raw;
    motor_.comm.last_iq_current_ms  = now_ms;
    ++motor_.comm.iq_current_sequence;
}

/* 把有符号原始电流换算为四舍五入后的无符号绝对值 mA。 */
static uint16_t current_raw_to_absolute_ma(int16_t current_raw)
{
    double ma = current_raw_to_ma(current_raw);
    if (ma < 0.0) {
        ma = -ma;
    }
    ma += 0.5;
    return ma > (double)UINT16_MAX ? UINT16_MAX : (uint16_t)ma;
}

/* 记录新的串口母线电流样本、换算 mA 并刷新采样时刻。 */
static void update_bus_current_sample(int16_t current_raw, uint32_t now_ms)
{
    const bool first_sample            = motor_.comm.last_bus_current_ms == 0U;
    motor_.telemetry.bus_current_raw   = current_raw;
    motor_.telemetry.bus_current_ma    = current_raw_to_absolute_ma(current_raw);
    motor_.telemetry.bus_current_valid = true;
    motor_.comm.last_bus_current_ms    = now_ms;
    /* 序号用于母线遇阻判据按新鲜样本连续确认，避免重复计数同一帧。 */
    ++motor_.comm.bus_current_sequence;
    if (first_sample) {
        /* 首次收到串口母线电流时打印一次，确认协议反馈类型已生效。 */
        APP_LOGI(
            TAG, "Motor bus current feedback online: raw=%d ma=%u", current_raw,
            (unsigned int)motor_.telemetry.bus_current_ma);
    }
}

/* 任一电流反馈新鲜时，每 1 s 独立打印可用样本。 */
static void log_motor_current_feedback(uint32_t now_ms)
{
    const bool iq_fresh = motor_.comm.last_iq_current_ms != 0U &&
                          now_ms - motor_.comm.last_iq_current_ms < IQ_CURRENT_FEEDBACK_TIMEOUT_MS;
    const bool bus_fresh = bus_current_feedback_fresh(now_ms);
    if ((!iq_fresh && !bus_fresh) ||
        !elapsed(now_ms, motor_.comm.last_motor_current_log_ms + MOTOR_CURRENT_LOG_INTERVAL_MS)) {
        return;
    }
    motor_.comm.last_motor_current_log_ms = now_ms;
    if (iq_fresh) {
        APP_LOGI(
            TAG, "Motor IQ current: raw=%d ma=%.1f", motor_.telemetry.iq_current_raw,
            current_raw_to_ma(motor_.telemetry.iq_current_raw));
    }
    if (bus_fresh) {
        APP_LOGI(
            TAG, "Motor total current: raw=%d ma=%.1f", motor_.telemetry.bus_current_raw,
            current_raw_to_ma(motor_.telemetry.bus_current_raw));
    }
}

/** @brief 根据有效反馈更新电机状态。 */
static void accept_frame(const m0603b223_proto_telemetry_t *feedback, uint32_t now_ms)
{
    const bool was_online        = motor_.telemetry.online;
    motor_.comm.last_response_ms = now_ms;
    motor_.telemetry.online      = true;
    if (!was_online) {
        motor_.control.mode_retry_count     = 0U;
        motor_.control.mode_failed          = false;
        motor_.control.last_mode_command_ms = now_ms - MODE_COMMAND_RETRY_MS;
    }
    if (feedback->command == M0603B223_PROTO_CMD_SET_ID_RESPONSE) {
        const bool ignore_stall = should_ignore_stall_fault(feedback->fault_code);
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
        }
    } else if (
        feedback->command == M0603B223_PROTO_CMD_QUERY_MODE || feedback->command == M0603B223_PROTO_CMD_SET_MODE) {
        const bool was_enabled = motor_.telemetry.motor_enabled;
        if (feedback->mode != UINT8_MAX) {
            motor_.telemetry.mode = feedback->mode;
        }
        motor_.telemetry.motor_enabled = feedback->motor_enabled;
        /* 只由真实模式反馈确认失能，不能用本地清标志冒充电机已经停止使能。 */
        if (motor_.homing.phase == MOTOR_HOMING_FAILED && !feedback->motor_enabled &&
            motor_.control.mode_switch_phase != MODE_SWITCH_IDLE) {
            motor_.control.mode_switch_phase = MODE_SWITCH_IDLE;
            APP_LOGI(TAG, "Homing recovery motor disabled confirmed; waiting for GPIO41");
        }
        motor_.telemetry.mode_ready = motor_.control.mode_switch_phase == MODE_SWITCH_CONFIRMED &&
                                      motor_.telemetry.motor_enabled &&
                                      motor_.telemetry.mode == (uint8_t)motor_.control.desired_mode;
        const bool planned_mode_disable = motor_.control.mode_switch_phase == MODE_SWITCH_DISABLING ||
                                          motor_.control.mode_switch_phase == MODE_SWITCH_DELAY ||
                                          motor_.control.mode_switch_phase == MODE_SWITCH_ENABLING ||
                                          motor_.control.mode_switch_phase == MODE_SWITCH_MODE;
        if (was_enabled && !motor_.telemetry.motor_enabled && !planned_mode_disable) {
            reset_config_sync_state();
        }
        if (!was_enabled && motor_.telemetry.motor_enabled) {
            motor_.control.mode_retry_count     = 0U;
            motor_.control.last_mode_command_ms = now_ms - MODE_COMMAND_RETRY_MS;
        }
        const bool ignore_stall     = should_ignore_stall_fault(feedback->fault_code);
        motor_.telemetry.fault_code = ignore_stall ? 0U : feedback->fault_code;
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
        }
    } else if (feedback->command == M0603B223_PROTO_CMD_FEEDBACK) {
        const bool ignore_stall = should_ignore_stall_fault(feedback->fault_code);
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
            return;
        }
        update_position_raw(feedback, now_ms);
        if (motor_.position.origin_valid) {
            const int64_t logical_ticks = motor_.position.origin_ticks - motor_.position.raw_ticks;
            int64_t       position      = logical_ticks * MICROMETERS_PER_REVOLUTION / POSITION_SCALE;
            if (position < 0) {
                position = 0;
            } else if (position > TRAVEL_UM) {
                position = TRAVEL_UM;
            }
            motor_.telemetry.position_um = (int32_t)position;
        } else {
            motor_.telemetry.position_um = -1;
        }
        motor_.telemetry.origin_valid = motor_.position.origin_valid;
        motor_.telemetry.fault_code   = ignore_stall ? 0U : feedback->fault_code;
    } else if (feedback->command == M0603B223_PROTO_CMD_CONTROL) {
        motor_.telemetry.control_valid = true;
        /* 回零停稳确认按实际控制反馈时间推进，普通缓存读取不会增加样本数。 */
        motor_.comm.last_control_feedback_ms = now_ms;
        motor_.telemetry.temperature_c       = feedback->temperature_c;
        if (motor_.comm.last_feedback_1_type == M0603B223_PROTO_FEEDBACK_SPEED) {
            /* 保留实际速度回帧时刻，供上层确认物理停车。 */
            motor_.telemetry.speed_raw           = feedback->feedback_1_raw;
            motor_.telemetry.velocity_sampled_ms = now_ms;
        } else if (motor_.comm.last_feedback_1_type == M0603B223_PROTO_FEEDBACK_IQ_CURRENT) {
            update_iq_current_sample(feedback->feedback_1_raw, now_ms);
        } else if (motor_.comm.last_feedback_1_type == M0603B223_PROTO_FEEDBACK_BUS_CURRENT) {
            update_bus_current_sample(feedback->feedback_1_raw, now_ms);
        } else if (motor_.comm.last_feedback_1_type == M0603B223_PROTO_FEEDBACK_POSITION) {
            motor_.telemetry.control_position_raw = feedback->feedback_1_raw;
        }
        if (motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_SPEED) {
            motor_.telemetry.speed_raw           = feedback->feedback_2_raw;
            motor_.telemetry.velocity_sampled_ms = now_ms;
        } else if (motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_IQ_CURRENT) {
            update_iq_current_sample(feedback->feedback_2_raw, now_ms);
        } else if (motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_BUS_CURRENT) {
            update_bus_current_sample(feedback->feedback_2_raw, now_ms);
        } else if (motor_.comm.last_feedback_2_type == M0603B223_PROTO_FEEDBACK_POSITION) {
            motor_.telemetry.control_position_raw = feedback->feedback_2_raw;
        }
        const bool ignore_stall = should_ignore_stall_fault(feedback->fault_code);
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
            return;
        }
        motor_.telemetry.fault_code = ignore_stall ? 0U : feedback->fault_code;
    } else if (feedback->command == M0603B223_PROTO_CMD_QUERY_SPEED_PI) {
        const uint8_t selector = feedback->speed_pi_selector;
        const bool    integral = (selector & 0x01U) != 0U;
        const uint8_t segment  = (uint8_t)((selector - SPEED_PI_SELECTOR_BASE) / 2U);
        if (segment < SPEED_PI_SEGMENT_COUNT) {
            if (integral) {
                motor_.tuning.speed_i[segment] = feedback->speed_pi_value;
            } else {
                motor_.tuning.speed_p[segment] = feedback->speed_pi_value;
            }
            motor_.tuning.received_mask |= (uint16_t)(1U << (2U * segment + (integral ? 0U : 1U)));
        }
    } else if (
        feedback->command == M0603B223_PROTO_CMD_WRITE_SPEED_PI &&
        feedback->speed_pi_selector >= SPEED_PI_SELECTOR_BASE &&
        feedback->speed_pi_selector < SPEED_PI_SELECTOR_BASE + SPEED_PI_SEGMENT_COUNT * 2U) {
        const uint8_t selector = feedback->speed_pi_selector;
        const bool    integral = (selector & 0x01U) != 0U;
        const uint8_t segment  = (uint8_t)((selector - SPEED_PI_SELECTOR_BASE) / 2U);
        if (!motor_.control.config_sync_done && motor_.control.config_command_pending) {
            const uint8_t expected_selector = (uint8_t)(SPEED_PI_SELECTOR_BASE + motor_.control.config_index);
            if (selector == expected_selector) {
                ++motor_.control.config_index;
                motor_.control.config_retry_count     = 0U;
                motor_.control.config_command_pending = false;
            }
        }
        if (integral) {
            motor_.tuning.speed_i[segment] = feedback->speed_pi_value;
        } else {
            motor_.tuning.speed_p[segment] = feedback->speed_pi_value;
        }
    }
}

/** @brief 从接收缓存重同步并消费所有完整有效帧。 */
static void consume_rx_frames(uint32_t now_ms)
{
    bool discarded = false;
    while (motor_.comm.rx_size >= M0603B223_PROTO_FRAME_SIZE) {
        m0603b223_proto_telemetry_t feedback;
        if (m0603b223_proto_parse(motor_.comm.rx, MOTOR_ID, &feedback) != M0603B223_PROTO_PARSE_INVALID) {
            log_uart_frame("RX", motor_.comm.rx);
            log_uart_feedback(&feedback);
            accept_frame(&feedback, now_ms);
            motor_.comm.rx_size -= M0603B223_PROTO_FRAME_SIZE;
            memmove(motor_.comm.rx, motor_.comm.rx + M0603B223_PROTO_FRAME_SIZE, (size_t)motor_.comm.rx_size);
            continue;
        }
        discarded = true;
        --motor_.comm.rx_size;
        memmove(motor_.comm.rx, motor_.comm.rx + 1U, (size_t)motor_.comm.rx_size);
    }
    if (discarded) {
        //APP_LOGW(TAG, "Discarding invalid RX bytes before the next valid frame");
    }
}

/** @brief 读取串口数据并恢复任意顺序的反馈帧。 */
static bool receive_bytes(uint32_t now_ms)
{
    uint8_t data[32];
    size_t  received = 0U;
    if (!bsp_tray_m0603b223_read(data, sizeof(data), &received)) {
        APP_LOGE(TAG, "UART read failed");
        mark_communication_failed();
        return false;
    }
    for (size_t index = 0U; index < received; ++index) {
        if (motor_.comm.rx_size >= RX_BUFFER_CAPACITY) {
            motor_.comm.rx_size = 0U;
        }
        motor_.comm.rx[motor_.comm.rx_size++] = data[index];
    }
    consume_rx_frames(now_ms);
    return true;
}

/** @brief 普通目标使用位置容差；显式寻找原点的零目标必须实际触发机械限位。 */
static bool target_within_tolerance(void)
{
    if (motor_.motion.target_um == 0 && motor_.motion.seek_retract_limit) {
        /* 只有明确要求寻找机械原点的手动零目标才必须真实触发 GPIO41。 */
        return motor_.position.origin_valid && prv_limit_confirmed((uint32_t)(esp_timer_get_time() / 1000));
    }
    const int64_t error = (int64_t)motor_.motion.target_um - motor_.telemetry.position_um;

    return motor_.telemetry.position_um >= 0 && error >= -TARGET_TOLERANCE_UM && error <= TARGET_TOLERANCE_UM;
}

/** @brief 根据机械零点逻辑位置计算目标物理速度。 */
static int16_t desired_speed(uint32_t now_ms)
{
    const bool    limit_active = motor_.homing.limit_stable_active;
    const int64_t error        = (int64_t)motor_.motion.target_um - motor_.telemetry.position_um;
    /* 仅显式寻找原点的零目标须触发限位；普通位置目标按容差完成。 */
    if (motor_.motion.seek_retract_limit && motor_.motion.target_um == 0 && prv_limit_confirmed(now_ms)) {
        begin_limit_settle(now_ms);
        return 0;
    }
    const bool seek_retract_limit = motor_.motion.seek_retract_limit && motor_.motion.target_um == 0 && !limit_active;
    const bool within_tolerance = !seek_retract_limit && error >= -TARGET_TOLERANCE_UM && error <= TARGET_TOLERANCE_UM;
    const bool beyond_min       = !seek_retract_limit && motor_.telemetry.position_um <= 0 && error < 0;
    const bool beyond_max       = motor_.telemetry.position_um >= TRAVEL_UM && error > 0;
    if (within_tolerance || beyond_min || beyond_max) {
        motor_.motion.moving          = false;
        motor_.motion.settling        = true;
        motor_.motion.settle_since_ms = now_ms;
        motor_.motion.zero_sent       = false;
        motor_.motion.creep_active    = false;
        return 0;
    }
    /* 随动按距离比例减速；普通定位近目标保留最低爬行速度避免静摩擦卡死。 */
    int64_t speed = -(error / 50);
    if (motor_.motion.deceleration_um > 0U) {
        const int64_t magnitude = error < 0 ? -error : error;
        const int64_t limited   = magnitude < motor_.motion.deceleration_um ? magnitude : motor_.motion.deceleration_um;
        int64_t       speed_magnitude = (int64_t)motor_.motion.max_speed_raw * limited / motor_.motion.deceleration_um;
        if (speed_magnitude == 0 && !within_tolerance) {
            speed_magnitude = 1;
        }
        speed = error < 0 ? speed_magnitude : -speed_magnitude;
    }
    /* 寻找真实内限位时保持至少 1 rpm，避免坐标先归零导致整数截断停车。 */
    if (seek_retract_limit && speed < 10) {
        speed = 10;
    }
    /* 普通定位近目标比例给定过低时保持最低爬行速度，避免静摩擦停在到位容差外。 */
    if (motor_.motion.deceleration_um == 0U && !seek_retract_limit && speed > -(int64_t)POSITION_CREEP_MIN_SPEED_RAW &&
        speed < (int64_t)POSITION_CREEP_MIN_SPEED_RAW) {
        speed = error < 0 ? (int64_t)POSITION_CREEP_MIN_SPEED_RAW : -(int64_t)POSITION_CREEP_MIN_SPEED_RAW;
    }
    if (speed > motor_.motion.max_speed_raw) {
        speed = motor_.motion.max_speed_raw;
    }
    if (speed < -motor_.motion.max_speed_raw) {
        speed = -motor_.motion.max_speed_raw;
    }
    const int64_t creep_magnitude = speed < 0 ? -speed : speed;
    const bool    creep_active    = motor_.motion.deceleration_um == 0U && !seek_retract_limit &&
                              creep_magnitude <= (int64_t)POSITION_CREEP_MIN_SPEED_RAW;
    if (creep_active != motor_.motion.creep_active) {
        motor_.motion.creep_active = creep_active;
        APP_LOGI(
            TAG, "Position creep state changed: active=%u speed_raw=%d position_um=%ld target_um=%ld",
            (unsigned int)creep_active, (int)speed, (long)motor_.telemetry.position_um, (long)motor_.motion.target_um);
    }
    if (speed == 0) {
        motor_.motion.moving          = false;
        motor_.motion.settling        = true;
        motor_.motion.settle_since_ms = now_ms;
        motor_.motion.zero_sent       = false;
        motor_.motion.creep_active    = false;
        return 0;
    }
    if (speed > 0 && limit_active) {
        begin_limit_settle(now_ms);
        return 0;
    }
    return (int16_t)speed;
}

/* 计算有符号整数的绝对值。 */
static int32_t assist_speed_magnitude(int16_t speed_raw)
{
    return speed_raw < 0 ? -(int32_t)speed_raw : speed_raw;
}

/* 返回速度符号；是否允许启动由独立速度门限判断。 */
static int8_t assist_speed_sign(int16_t speed_raw)
{
    if (speed_raw > 0) {
        return 1;
    }
    if (speed_raw < 0) {
        return -1;
    }
    return 0;
}

/* 把最新速度样本写入三帧中值滤波，降低单帧噪声对助力的影响。 */
static void update_assist_speed_filter(void)
{
    motor_.assist.speed_history[motor_.assist.speed_history_index] = motor_.telemetry.speed_raw;
    motor_.assist.speed_history_index =
        (uint8_t)((motor_.assist.speed_history_index + 1U) % ASSIST_SPEED_FILTER_SAMPLES);
    if (motor_.assist.speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        ++motor_.assist.speed_history_count;
    }
    if (motor_.assist.speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        motor_.assist.filtered_speed_raw = 0;
        return;
    }
    int16_t sorted[ASSIST_SPEED_FILTER_SAMPLES];
    for (size_t index = 0U; index < ASSIST_SPEED_FILTER_SAMPLES; ++index) {
        sorted[index] = motor_.assist.speed_history[index];
    }
    for (size_t left = 0U; left + 1U < ASSIST_SPEED_FILTER_SAMPLES; ++left) {
        for (size_t right = left + 1U; right < ASSIST_SPEED_FILTER_SAMPLES; ++right) {
            if (sorted[right] < sorted[left]) {
                const int16_t temporary = sorted[left];
                sorted[left]            = sorted[right];
                sorted[right]           = temporary;
            }
        }
    }
    motor_.assist.filtered_speed_raw = sorted[ASSIST_SPEED_FILTER_SAMPLES / 2U];
}

/* 按固定斜率推进实际助力电流，避免正负满幅直接切换。 */
static int16_t slew_assist_current(int16_t target_current_raw)
{
    const int32_t difference = (int32_t)target_current_raw - motor_.assist.current_raw;
    if (difference > ASSIST_CURRENT_SLEW_RAW) {
        return (int16_t)(motor_.assist.current_raw + ASSIST_CURRENT_SLEW_RAW);
    }
    if (difference < -ASSIST_CURRENT_SLEW_RAW) {
        return (int16_t)(motor_.assist.current_raw - ASSIST_CURRENT_SLEW_RAW);
    }
    return target_current_raw;
}

/* 用中值速度、方向和回差更新手推助力目标，换向时先保持零电流。 */
static int16_t update_assist_control_state(uint32_t now_ms)
{
    update_assist_speed_filter();
    if (motor_.assist.speed_history_count < ASSIST_SPEED_FILTER_SAMPLES) {
        return 0;
    }
    const int16_t speed_raw       = motor_.assist.filtered_speed_raw;
    const int32_t speed_magnitude = assist_speed_magnitude(speed_raw);
    const int32_t max_speed_raw   = (int32_t)motor_.config.assist_max_speed_rpm * 10;
    if (max_speed_raw == 0 || speed_magnitude > max_speed_raw) {
        motor_.assist.overspeed_latched   = true;
        motor_.assist.assist_direction    = 0;
        motor_.assist.candidate_direction = 0;
        motor_.assist.reverse_pending     = false;
        motor_.assist.direction_samples   = 0U;
        motor_.assist.stop_samples        = 0U;
        motor_.assist.reverse_samples     = 0U;
        return 0;
    }
    motor_.assist.overspeed_latched = false;
    const int8_t speed_sign         = assist_speed_sign(speed_raw);
    const bool   above_start_speed  = speed_magnitude >= ASSIST_START_SPEED_RAW;

    if (motor_.assist.reverse_pending) {
        motor_.assist.reverse_zero_since_ms =
            motor_.assist.current_raw == 0 && motor_.assist.reverse_zero_since_ms == 0U
                ? now_ms
                : motor_.assist.reverse_zero_since_ms;
        const bool still_reversing = speed_sign == motor_.assist.reverse_direction && above_start_speed;
        if (!still_reversing) {
            motor_.assist.reverse_pending       = false;
            motor_.assist.reverse_direction     = 0;
            motor_.assist.reverse_samples       = 0U;
            motor_.assist.reverse_zero_since_ms = 0U;
            return 0;
        }
        if (motor_.assist.current_raw == 0 && now_ms - motor_.assist.reverse_zero_since_ms >= ASSIST_REVERSE_ZERO_MS) {
            motor_.assist.assist_direction      = motor_.assist.reverse_direction;
            motor_.assist.candidate_direction   = motor_.assist.reverse_direction;
            motor_.assist.reverse_pending       = false;
            motor_.assist.reverse_direction     = 0;
            motor_.assist.reverse_samples       = 0U;
            motor_.assist.reverse_zero_since_ms = 0U;
            motor_.assist.direction_samples     = ASSIST_DIRECTION_SAMPLES;
        } else {
            return 0;
        }
    }

    if (motor_.assist.assist_direction == 0) {
        if (!above_start_speed) {
            motor_.assist.candidate_direction = 0;
            motor_.assist.direction_samples   = 0U;
            return 0;
        }
        if (speed_sign == motor_.assist.candidate_direction) {
            if (motor_.assist.direction_samples < UINT8_MAX) {
                ++motor_.assist.direction_samples;
            }
        } else {
            motor_.assist.candidate_direction = speed_sign;
            motor_.assist.direction_samples   = 1U;
        }
        if (motor_.assist.direction_samples < ASSIST_DIRECTION_SAMPLES) {
            return 0;
        }
        motor_.assist.assist_direction = speed_sign;
        motor_.assist.stop_samples     = 0U;
    }

    if (speed_magnitude <= ASSIST_STOP_SPEED_RAW) {
        if (motor_.assist.stop_samples < UINT8_MAX) {
            ++motor_.assist.stop_samples;
        }
        if (motor_.assist.stop_samples >= ASSIST_DIRECTION_SAMPLES) {
            motor_.assist.assist_direction    = 0;
            motor_.assist.candidate_direction = 0;
            motor_.assist.direction_samples   = 0U;
            motor_.assist.stop_samples        = 0U;
        }
        return 0;
    }
    motor_.assist.stop_samples = 0U;

    if (above_start_speed && speed_sign != motor_.assist.assist_direction) {
        if (speed_sign == motor_.assist.reverse_direction) {
            if (motor_.assist.reverse_samples < UINT8_MAX) {
                ++motor_.assist.reverse_samples;
            }
        } else {
            motor_.assist.reverse_direction = speed_sign;
            motor_.assist.reverse_samples   = 1U;
        }
        if (motor_.assist.reverse_samples >= ASSIST_DIRECTION_SAMPLES) {
            motor_.assist.assist_direction      = 0;
            motor_.assist.reverse_pending       = true;
            motor_.assist.reverse_zero_since_ms = 0U;
        }
        return 0;
    }
    motor_.assist.reverse_direction = 0;
    motor_.assist.reverse_samples   = 0U;
    if (speed_sign != motor_.assist.assist_direction) {
        return 0;
    }
    const int32_t configured_limit = motor_.config.assist_current_raw < ASSIST_MAX_CURRENT_RAW
                                         ? (int32_t)motor_.config.assist_current_raw
                                         : ASSIST_MAX_CURRENT_RAW;
    const int32_t minimum_current =
        configured_limit < ASSIST_MIN_CURRENT_RAW ? configured_limit : ASSIST_MIN_CURRENT_RAW;
    const int32_t proportional_current = speed_magnitude * ASSIST_CURRENT_GAIN;
    const int32_t target_magnitude =
        proportional_current > configured_limit
            ? configured_limit
            : (proportional_current < minimum_current ? minimum_current : proportional_current);
    return (int16_t)(target_magnitude * motor_.assist.assist_direction);
}

/** @brief 根据速度方向和位置安全范围维护电流助力。 */
static void process_current_assist(uint32_t now_ms)
{
    int16_t output_current = 0;
    if (!current_mode_ready() || motor_.control.desired_mode != MOTOR_LOOP_MODE_CURRENT || motor_.motion.moving ||
        motor_.motion.settling || motor_.motion.fault_latched) {
        reset_assist_tracking();
    } else if (motor_.homing.limit_stable_active) {
        /* 限位持续触发时清空助力，仅保持零输出，不主动离开限位。 */
        reset_assist_tracking();
        motor_.telemetry.assist_active      = false;
        motor_.telemetry.assist_current_raw = 0;
        APP_LOGD(TAG, "Current assist held at active limit: output=0");
        if (elapsed(now_ms, motor_.assist.last_control_ms + ASSIST_CONTROL_MS) && enqueue_control(0, false)) {
            motor_.assist.last_control_ms = now_ms;
        }
        return;
    } else {
        const bool position_allowed = motor_.telemetry.position_um >= motor_.config.assist_min_um &&
                                      motor_.telemetry.position_um <= motor_.config.assist_max_um;
        if (elapsed(now_ms, motor_.assist.last_assist_update_ms + ASSIST_CONTROL_MS)) {
            motor_.assist.last_assist_update_ms = now_ms;
            if (position_allowed) {
                output_current = slew_assist_current(update_assist_control_state(now_ms));
            } else {
                motor_.assist.assist_direction    = 0;
                motor_.assist.candidate_direction = 0;
                motor_.assist.reverse_pending     = false;
                motor_.assist.direction_samples   = 0U;
                motor_.assist.stop_samples        = 0U;
                motor_.assist.reverse_samples     = 0U;
                motor_.assist.speed_history_count = 0U;
                motor_.assist.filtered_speed_raw  = 0;
                output_current                    = slew_assist_current(0);
            }
        } else {
            output_current = motor_.assist.current_raw;
        }
    }
    motor_.assist.active                = output_current != 0;
    motor_.assist.current_raw           = output_current;
    motor_.telemetry.assist_active      = motor_.assist.active;
    motor_.telemetry.assist_current_raw = output_current;
    if (output_current != motor_.assist.logged_current_raw) {
        motor_.assist.logged_current_raw = output_current;
        APP_LOGI(
            TAG,
            "Assist current: speed_raw=%d filtered_raw=%d direction=%d "
            "position_raw=%d position_um=%ld iq=%d",
            motor_.telemetry.speed_raw, motor_.assist.filtered_speed_raw, motor_.assist.assist_direction,
            motor_.telemetry.control_position_raw, (long)motor_.telemetry.position_um, output_current);
    }
    if (elapsed(now_ms, motor_.assist.last_control_ms + ASSIST_CONTROL_MS) && enqueue_control(output_current, false)) {
        motor_.assist.last_control_ms = now_ms;
    }
}

/** @brief 在回零稳定后低频回读速度环分段 PI 参数并打印。 */
static void process_speed_pi_audit(uint32_t now_ms)
{
    const bool homing_active = motor_.homing.phase != MOTOR_HOMING_DONE;
    if (motor_.tuning.logged || !current_mode_ready() || homing_active || motor_.motion.moving ||
        motor_.motion.settling) {
        return;
    }
    if (!motor_.tuning.active) {
        if (now_ms - motor_.comm.last_zero_control_ms < SPEED_PI_START_DELAY_MS) {
            return;
        }
        motor_.tuning.active        = true;
        motor_.tuning.next_selector = 0U;
        motor_.tuning.last_query_ms = now_ms - SPEED_PI_QUERY_MS;
        APP_LOGI(TAG, "Speed PI audit started");
    }
    if (motor_.tuning.received_mask == UINT16_MAX) {
        APP_LOGI(
            TAG, "Speed PI P: %lu %lu %lu %lu %lu %lu %lu %lu", (unsigned long)motor_.tuning.speed_p[0],
            (unsigned long)motor_.tuning.speed_p[1], (unsigned long)motor_.tuning.speed_p[2],
            (unsigned long)motor_.tuning.speed_p[3], (unsigned long)motor_.tuning.speed_p[4],
            (unsigned long)motor_.tuning.speed_p[5], (unsigned long)motor_.tuning.speed_p[6],
            (unsigned long)motor_.tuning.speed_p[7]);
        APP_LOGI(
            TAG, "Speed PI I: %lu %lu %lu %lu %lu %lu %lu %lu", (unsigned long)motor_.tuning.speed_i[0],
            (unsigned long)motor_.tuning.speed_i[1], (unsigned long)motor_.tuning.speed_i[2],
            (unsigned long)motor_.tuning.speed_i[3], (unsigned long)motor_.tuning.speed_i[4],
            (unsigned long)motor_.tuning.speed_i[5], (unsigned long)motor_.tuning.speed_i[6],
            (unsigned long)motor_.tuning.speed_i[7]);
        motor_.tuning.active = false;
        motor_.tuning.logged = true;
        return;
    }
    if (motor_.tuning.next_selector >= SPEED_PI_SEGMENT_COUNT * 2U) {
        if (elapsed(now_ms, motor_.tuning.last_query_ms + SPEED_PI_QUERY_MS * 5U)) {
            APP_LOGW(TAG, "Speed PI audit incomplete: mask=0x%04X", motor_.tuning.received_mask);
            motor_.tuning.active = false;
            motor_.tuning.logged = true;
        }
        return;
    }
    if (!elapsed(now_ms, motor_.tuning.last_query_ms + SPEED_PI_QUERY_MS)) {
        return;
    }
    const uint8_t selector_index = motor_.tuning.next_selector;
    const uint8_t segment        = selector_index / 2U;
    const bool    integral       = (selector_index & 0x01U) != 0U;
    if (enqueue_speed_pi_query(segment, integral)) {
        motor_.tuning.last_query_ms = now_ms;
        ++motor_.tuning.next_selector;
    }
}

bool drv_m0603b223_motor_init(void)
{
    if (motor_.initialized)
        return true;
    if (!bsp_tray_limit_init()) {
        return false;
    }
    if (!bsp_tray_m0603b223_init()) {
        bsp_tray_limit_deinit();
        return false;
    }
    memset(&motor_, 0, sizeof(motor_));
    const esp_err_t config_error = od2_m0603_config_load(&motor_.config);
    if (config_error != ESP_OK) {
        APP_LOGW(TAG, "Motor config not loaded, using defaults: %s", esp_err_to_name(config_error));
    }
    /* 打印生效的母线电流遇阻阈值，便于核对 NVS 迁移和实机标定结果。 */
    APP_LOGI(
        TAG, "Motor config ready: stall_bus_raw=%u acceleration_ms_per_rpm=%u",
        (unsigned int)motor_.config.speed_loop_stall_bus_current_raw,
        (unsigned int)motor_.config.acceleration_ms_per_rpm);
    motor_.initialized                    = true;
    motor_.control.desired_mode           = MOTOR_LOOP_MODE_SPEED;
    motor_.control.confirmed_mode         = MOTOR_LOOP_MODE_UNKNOWN;
    motor_.control.mode_switch_phase      = MODE_SWITCH_IDLE;
    motor_.motion.target_um               = 0;
    motor_.motion.max_speed_raw           = DEFAULT_MAX_SPEED_RAW;
    motor_.telemetry.position_um          = -1;
    motor_.telemetry.assist_current_raw   = 0;
    motor_.telemetry.target_speed_rpm     = DEFAULT_MAX_SPEED_RAW / 10U;
    const uint32_t now_ms                 = (uint32_t)(esp_timer_get_time() / 1000);
    motor_.comm.last_position_query_ms    = now_ms - POSITION_QUERY_MS;
    motor_.comm.last_mode_query_ms        = now_ms - MODE_QUERY_MS;
    motor_.comm.last_version_query_ms     = now_ms - VERSION_QUERY_MS;
    motor_.comm.last_motor_current_log_ms = now_ms - MOTOR_CURRENT_LOG_INTERVAL_MS;
    if (!id_setup_started_this_boot_ && !start_id_setup()) {
        bsp_tray_m0603b223_deinit();
        bsp_tray_limit_deinit();
        memset(&motor_, 0, sizeof(motor_));
        return false;
    }
    return true;
}

void drv_m0603b223_motor_deinit(void)
{
    if (motor_.initialized) {
        (void)stop_motion_safely();
        uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
        if (m0603b223_proto_build_motor_action(MOTOR_ID, M0603B223_PROTO_MOTOR_DISABLE, frame)) {
            log_uart_frame("TX", frame);
            (void)bsp_tray_m0603b223_write(frame, sizeof(frame));
            (void)bsp_tray_m0603b223_wait_tx_done(UART_TX_TIMEOUT_MS);
        }
        bsp_tray_m0603b223_deinit();
        bsp_tray_limit_deinit();
        memset(&motor_, 0, sizeof(motor_));
    }
}

void drv_m0603b223_motor_poll(void)
{
    if (!motor_.initialized)
        return;
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    (void)receive_bytes(now_ms);
    log_motor_current_feedback(now_ms);
    sample_limit(now_ms);
    /* 手动推拉或自动内收触发 GPIO41 限位后，立即把当前位置清零并重新锚定原点。 */
    prv_zero_position_at_limit(now_ms);
    /* 母线电流有效性跟随串口反馈新鲜度，不再读取 GPIO16 ADC。 */
    motor_.telemetry.bus_current_valid = bus_current_feedback_fresh(now_ms);
    update_stall_clear_state(now_ms);
    if (motor_.telemetry.online && now_ms - motor_.comm.last_response_ms >= ONLINE_TIMEOUT_MS) {
        if (motor_.motion.moving)
            (void)stop_motion_safely();
        motor_.telemetry.online         = false;
        motor_.telemetry.motor_enabled  = false;
        motor_.telemetry.mode_ready     = false;
        motor_.telemetry.control_valid  = false;
        motor_.control.mode_retry_count = 0U;
        motor_.control.mode_failed      = false;
        reset_config_sync_state();
        APP_LOGW(TAG, "Motor offline: feedback timeout");
    }
    if ((motor_.motion.moving || motor_.motion.settling) &&
        now_ms - motor_.comm.last_position_ms >= POSITION_TIMEOUT_MS) {
        APP_LOGE(TAG, "Motor motion locked: position feedback timeout");
        (void)stop_motion_safely();
    }

    /* 即使模式或参数尚未就绪，失败状态仍必须持续失能并监控 GPIO41。 */
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        prv_process_failed_homing(now_ms);
    }

    const bool id_setup_done = motor_.comm.id_frames_pending == 0U && !motor_.comm.id_write_failed;
    if (id_setup_done) {
        const uint32_t mode_query_ms = motor_.telemetry.mode_ready ? MODE_QUERY_MS : MODE_QUERY_PENDING_MS;
        if (elapsed(now_ms, motor_.comm.last_mode_query_ms + mode_query_ms) &&
            enqueue_query(M0603B223_PROTO_CMD_QUERY_MODE)) {
            motor_.comm.last_mode_query_ms = now_ms;
            /* 诊断日志：仅记录模式就绪后的 1 Hz 查询时刻，用于对齐压力膜周期下拉。 */
            if (motor_.telemetry.mode_ready) {
                APP_LOGI(TAG, "Motor mode query sent t=%lu", (unsigned long)now_ms);
            }
        }
        if (elapsed(now_ms, motor_.comm.last_position_query_ms + POSITION_QUERY_MS) &&
            enqueue_query(M0603B223_PROTO_CMD_FEEDBACK)) {
            motor_.comm.last_position_query_ms = now_ms;
        }
        if (elapsed(now_ms, motor_.comm.last_version_query_ms + VERSION_QUERY_MS) &&
            enqueue_query(M0603B223_PROTO_CMD_QUERY_VERSION)) {
            motor_.comm.last_version_query_ms = now_ms;
        }
        process_mode_control(now_ms);
        const bool homing_active = homing_phase_active(motor_.homing.phase);
        if (homing_active) {
            process_homing(now_ms);
        } else if (motor_.homing.phase == MOTOR_HOMING_DONE && motor_.homing.limit_read_failed) {
            fail_homing("limit input read failed");
        } else if (motor_.homing.phase == MOTOR_HOMING_DONE && speed_mode_ready() && !motor_.motion.fault_latched) {
            if (motor_.motion.moving) {
                const int16_t speed  = desired_speed(now_ms);
                const bool    queued = enqueue_control(speed, speed == 0);
                if (queued && speed == 0) {
                    motor_.motion.zero_sent          = true;
                    motor_.comm.last_zero_control_ms = now_ms;
                }
            } else if (motor_.motion.settling) {
                const bool feedback_fresh = now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
                if (feedback_fresh && !target_within_tolerance()) {
                    motor_.motion.settling  = false;
                    motor_.motion.moving    = true;
                    motor_.motion.zero_sent = false;
                } else if (
                    feedback_fresh && motor_.telemetry.speed_raw == 0 && motor_.motion.zero_sent &&
                    elapsed(
                        now_ms, motor_.motion.settle_since_ms +
                                    (motor_.motion.settle_ms > 0U ? motor_.motion.settle_ms : TARGET_SETTLE_MS))) {
                    motor_.motion.settling = false;
                    APP_LOGI(TAG, "Target settled: position_um=%ld", (long)motor_.telemetry.position_um);
                    request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "target settled", now_ms);
                } else if (
                    !motor_.motion.zero_sent || elapsed(now_ms, motor_.comm.last_zero_control_ms + CONTROL_RETRY_MS)) {
                    if (enqueue_control(0, true)) {
                        motor_.motion.zero_sent          = true;
                        motor_.comm.last_zero_control_ms = now_ms;
                    }
                }
            } else if (
                elapsed(now_ms, motor_.comm.last_speed_telemetry_ms + SPEED_LOOP_TELEMETRY_KEEPALIVE_MS) &&
                enqueue_control(0, true)) {
                motor_.comm.last_speed_telemetry_ms = now_ms;
            } else if (
                motor_.control.desired_mode == MOTOR_LOOP_MODE_SPEED && target_within_tolerance() &&
                now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS) {
                request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "idle speed watchdog", now_ms);
            }
        } else if (motor_.homing.phase == MOTOR_HOMING_DONE && current_mode_ready() && !motor_.motion.fault_latched) {
            process_current_assist(now_ms);
            process_speed_pi_audit(now_ms);
        }
    }
    send_queued_frame(now_ms);
}

/** @brief 在本次主控上电周期内启动一次五帧 ID 设置序列。 */
static bool start_id_setup(void)
{
    if (!motor_.initialized || id_setup_started_this_boot_) {
        return false;
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    if (!m0603b223_proto_build_set_id(MOTOR_ID, frame))
        return false;
    motor_.comm.tx.count                  = 0U;
    id_setup_started_this_boot_           = true;
    motor_.comm.id_frames_pending         = 5U;
    motor_.control.desired_mode           = MOTOR_LOOP_MODE_SPEED;
    motor_.control.confirmed_mode         = MOTOR_LOOP_MODE_UNKNOWN;
    motor_.control.mode_switch_phase      = MODE_SWITCH_DISABLING;
    motor_.control.mode_switch_started_ms = 0U;
    motor_.control.last_mode_command_ms   = 0U;
    motor_.control.mode_retry_count       = 0U;
    motor_.control.mode_failed            = false;
    reset_config_sync_state();
    for (uint8_t index = 0U; index < 5U; ++index) {
        if (!enqueue_frame(frame)) {
            motor_.comm.id_write_failed = true;
            id_setup_started_this_boot_ = false;
            return false;
        }
    }
    if (!enqueue_motor_action(M0603B223_PROTO_MOTOR_DISABLE)) {
        motor_.comm.id_write_failed = true;
        id_setup_started_this_boot_ = false;
        return false;
    }
    motor_.telemetry.mode_ready         = false;
    motor_.telemetry.motor_enabled      = false;
    motor_.telemetry.control_valid      = false;
    motor_.telemetry.assist_active      = false;
    motor_.telemetry.assist_current_raw = 0;
    motor_.motion.zero_sent             = false;
    if (uart_log_enabled()) {
        APP_LOGI(TAG, "Motor power-on ID sequence queued: id=%u", (unsigned int)MOTOR_ID);
    }
    return true;
}

bool drv_m0603b223_motor_start_homing(void)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (!motor_.initialized || motor_.motion.fault_latched || motor_.comm.id_write_failed ||
        motor_.control.config_sync_failed) {
        return false;
    }
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return false;
    }
    if (motor_.control.mode_failed) {
        request_loop_mode(MOTOR_LOOP_MODE_SPEED, "homing mode recovery", now_ms);
    }
    if (motor_.homing.phase == MOTOR_HOMING_DONE) {
        request_loop_mode(MOTOR_LOOP_MODE_SPEED, "homing requested", now_ms);
        if (motor_.homing.limit_stable_active && homing_feedback_ready(now_ms)) {
            motor_.homing.confirm_existing_limit = true;
            begin_limit_settle(now_ms);
            return true;
        }
    }
    if (motor_.homing.phase != MOTOR_HOMING_NOT_STARTED && motor_.homing.phase != MOTOR_HOMING_DONE) {
        return true;
    }
    if (motor_.homing.phase == MOTOR_HOMING_NOT_STARTED) {
        request_loop_mode(MOTOR_LOOP_MODE_SPEED, "homing requested", now_ms);
    }
    motor_.homing.phase                    = MOTOR_HOMING_WAITING;
    motor_.homing.overall_deadline_ms      = now_ms + homing_timeout_ms();
    motor_.homing.deadline_ms              = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples           = 0U;
    motor_.homing.settle_retry_count       = 0U;
    motor_.homing.limit_filter_initialized = false;
    motor_.homing.confirm_existing_limit   = false;
    motor_.homing.position_retract         = false;
    motor_.motion.moving                   = false;
    motor_.motion.settling                 = false;
    motor_.motion.settle_since_ms          = 0U;
    motor_.motion.target_um                = 0;
    APP_LOGI(TAG, "Homing requested");
    return true;
}

/* 普通定位显式使用原曲线，避免沿用上轮随动的减速参数。 */
bool drv_m0603b223_motor_set_target(int32_t target_um)
{
    const drv_m0603b223_motion_request_t request = {
        .target_um = target_um,
        .settle_ms = TARGET_SETTLE_MS,
        /* 普通位置目标（含 0 mm）按位置容差完成，不进入回零点确认流程。 */
        .seek_retract_limit = false,
    };
    return drv_m0603b223_motor_set_motion(&request);
}

/* 受理位置与速度曲线；模式主动失能期间允许覆盖尚在执行的目标。 */
bool drv_m0603b223_motor_set_motion(const drv_m0603b223_motion_request_t *request)
{
    if (request == NULL || request->settle_ms == 0U || request->deceleration_um > (uint32_t)TRAVEL_UM) {
        APP_LOGW(TAG, "Motion request rejected: invalid profile");
        return false;
    }
    const int32_t  target_um = request->target_um;
    const uint32_t now_ms    = (uint32_t)(esp_timer_get_time() / 1000);
    /* 初始内收可被 TOF 接管，但尚未触发的 GPIO41 确认不能视为已到位。 */
    const bool ordinary_retract = motor_.homing.phase == MOTOR_HOMING_LIMIT_SETTLING && motor_.homing.position_retract;
    const bool ordinary_retract_in_progress =
        motor_.homing.phase == MOTOR_HOMING_DONE && motor_.homing.position_retract;
    /* 主动切环暂时失能仍可覆盖目标，普通零目标确认可被 TOF 接管。 */
    const bool switching_mode = !motor_.control.mode_failed &&
                                motor_.control.mode_switch_phase >= MODE_SWITCH_DISABLING &&
                                motor_.control.mode_switch_phase <= MODE_SWITCH_MODE;
    const bool feedback_ready = motor_.initialized && motor_.telemetry.online &&
                                (motor_.telemetry.motor_enabled || switching_mode) && motor_.position.origin_valid &&
                                (motor_.homing.phase == MOTOR_HOMING_DONE || ordinary_retract);
    const bool setup_ready = !motor_.motion.fault_latched && motor_.comm.id_frames_pending == 0U &&
                             !motor_.comm.id_write_failed && motor_.control.config_sync_done &&
                             !motor_.control.config_sync_failed;
    const bool target_in_range = target_um >= 0 && target_um <= TRAVEL_UM;
    const bool feedback_fresh  = now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
    if (!feedback_ready || !setup_ready || !target_in_range || !feedback_fresh) {
        APP_LOGW(
            TAG,
            "Motor target rejected: online=%u enabled=%u origin=%u homing_done=%u "
            "fault=%u mode_failed=%u config_done=%u",
            (unsigned int)motor_.telemetry.online, (unsigned int)motor_.telemetry.motor_enabled,
            (unsigned int)motor_.position.origin_valid, (unsigned int)(motor_.homing.phase == MOTOR_HOMING_DONE),
            (unsigned int)motor_.motion.fault_latched, (unsigned int)motor_.control.mode_failed,
            (unsigned int)motor_.control.config_sync_done);
        return false;
    }
    /* 普通零目标确认可被新位置接管，保留已有原点。 */
    if (ordinary_retract) {
        motor_.homing.phase            = MOTOR_HOMING_DONE;
        motor_.homing.position_retract = false;
        APP_LOGI(TAG, "Zero target limit confirmation superseded by position target");
    }
    const bool profile_changed = !motor_.motion.moving || motor_.motion.deceleration_um != request->deceleration_um;
    request_loop_mode(MOTOR_LOOP_MODE_SPEED, "position target", now_ms);
    /* 整体应用随动参数，不修改用户保存的最高速度。 */
    motor_.motion.deceleration_um    = request->deceleration_um;
    motor_.motion.settle_ms          = request->settle_ms;
    motor_.motion.seek_retract_limit = request->seek_retract_limit;
    if (ordinary_retract_in_progress && request->seek_retract_limit) {
        /* 随动停车取消确认后再收到零目标，重新进入可中断的限位确认阶段。 */
        motor_.homing.phase            = MOTOR_HOMING_LIMIT_SETTLING;
        motor_.homing.position_retract = true;
    }
    if (target_um == 0 && request->seek_retract_limit) {
        APP_LOGI(TAG, "Zero target accepted: GPIO41 confirmation required");
    }
    motor_.motion.target_um       = target_um;
    motor_.motion.moving          = true;
    motor_.motion.settling        = false;
    motor_.motion.settle_since_ms = 0U;
    motor_.motion.zero_sent       = false;
    motor_.motion.creep_active    = false;
    /* 连续刷新目标不逐帧打印，实际目标由随动服务限频记录。 */
    if (profile_changed) {
        APP_LOGI(
            TAG, "Motion profile accepted: target_um=%ld speed_limit_raw=%d decel_um=%lu settle_ms=%u", (long)target_um,
            motor_.motion.max_speed_raw, (unsigned long)request->deceleration_um, (unsigned)request->settle_ms);
    }
    return true;
}

bool drv_m0603b223_motor_set_speed_limit_rpm(uint16_t speed_rpm)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (!motor_.initialized || speed_rpm == 0U || speed_rpm > NORMAL_MAX_SPEED_RPM) {
        return false;
    }
    motor_.motion.max_speed_raw       = (int16_t)(speed_rpm * 10U);
    motor_.telemetry.target_speed_rpm = speed_rpm;
    if (motor_.homing.phase == MOTOR_HOMING_WAITING || motor_.homing.phase == MOTOR_HOMING_SEEKING) {
        motor_.homing.overall_deadline_ms = now_ms + homing_timeout_ms();
        motor_.homing.deadline_ms         = motor_.homing.overall_deadline_ms;
    }
    return true;
}

bool drv_m0603b223_motor_stop(void)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    /* 普通内收的停止保留已确认原点，与取消上电物理回零区分。 */
    if (motor_.homing.phase == MOTOR_HOMING_LIMIT_SETTLING && motor_.homing.position_retract) {
        motor_.homing.phase            = MOTOR_HOMING_DONE;
        motor_.homing.position_retract = false;
        APP_LOGI(TAG, "Zero target limit confirmation cancelled; existing origin retained");
    }
    /* 回零及恢复握手的取消都归入失能等待，普通停车不得重新使能失败电机。 */
    if (homing_phase_active(motor_.homing.phase)) {
        fail_homing("cancelled by stop");
        return true;
    }
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        APP_LOGI(TAG, "Motor stop retained: disabled pending GPIO41");
        return true;
    }
    const bool already_stopped    = !motor_.motion.moving && motor_.telemetry.speed_raw == 0;
    motor_.motion.moving          = false;
    motor_.motion.settling        = false;
    motor_.motion.settle_since_ms = 0U;
    /* 停车结束本次曲线，下一条普通定位不得继承随动减速窗口。 */
    motor_.motion.deceleration_um    = 0U;
    motor_.motion.settle_ms          = TARGET_SETTLE_MS;
    motor_.motion.seek_retract_limit = false;
    motor_.motion.creep_active       = false;
    reset_assist_tracking();
    /* 切回电流环过程中保留在途失能/使能帧，避免清空队列导致模式切换卡死。 */
    const bool is_current_switch_in_progress = motor_.control.desired_mode == MOTOR_LOOP_MODE_CURRENT &&
                                               (motor_.control.mode_switch_phase == MODE_SWITCH_DISABLING ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_DELAY ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_ENABLING ||
                                                motor_.control.mode_switch_phase == MODE_SWITCH_MODE);
    if (motor_.initialized && is_current_switch_in_progress) {
        /* 运动标志已清零，继续由在途模式切换完成失能、使能和电流环确认。 */
        motor_.motion.zero_sent = true;
        APP_LOGI(
            TAG, "Motor stop follows active current-mode switch: phase=%u",
            (unsigned int)motor_.control.mode_switch_phase);
        return true;
    }
    if (!motor_.initialized || !motor_.telemetry.motor_enabled) {
        return false;
    }
    if (motor_.comm.id_frames_pending > 0U) {
        return already_stopped;
    }
    if (already_stopped && motor_.motion.zero_sent && current_mode_ready()) {
        return true;
    }
    motor_.comm.tx.count    = 0U;
    motor_.motion.zero_sent = true;
    if (current_mode_ready()) {
        return enqueue_control(0, false);
    }
    if (!enqueue_control(0, true)) {
        return false;
    }
    request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "motion stop", now_ms);
    return true;
}

bool drv_m0603b223_motor_speed_loop_stall_stop(drv_m0603b223_speed_loop_stop_reason_t reason)
{
    const uint32_t now_ms        = (uint32_t)(esp_timer_get_time() / 1000);
    const bool     homing_active = homing_phase_active(motor_.homing.phase);
    const char    *reason_text   = speed_loop_stop_reason_text(reason);
    /* 回零遇阻统一失能，只有普通定位遇阻才立即切回电流环。 */
    if (motor_.initialized && homing_active) {
        fail_homing(reason_text);
        return true;
    }
    if (!motor_.initialized || !motor_.telemetry.motor_enabled || current_mode_ready()) {
        return false;
    }
    motor_.comm.tx.count = 0U;
    if (!stop_motion_safely()) {
        return false;
    }
    motor_.motion.zero_sent          = true;
    motor_.comm.last_zero_control_ms = now_ms;
    reset_assist_tracking();
    /* 外伸和普通方向遇阻都在此停车并切回电流环，模式确认后由手推助力接管。 */
    request_loop_mode(MOTOR_LOOP_MODE_CURRENT, reason_text, now_ms);
    APP_LOGW(
        TAG,
        "Speed-loop stall stop: reason=%s iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f "
        "position_um=%ld homing=%u",
        reason_text, motor_.telemetry.iq_current_raw, current_raw_to_ma(motor_.telemetry.iq_current_raw),
        motor_.telemetry.bus_current_raw, current_raw_to_ma(motor_.telemetry.bus_current_raw),
        (long)motor_.telemetry.position_um, (unsigned int)homing_active);
    return true;
}

bool drv_m0603b223_motor_clear_fault(void)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    /* 回零失败不能用清故障命令绕过实际限位触发及恢复初始化。 */
    if (motor_.telemetry.homing_failed) {
        APP_LOGW(TAG, "Fault clear rejected: GPIO41 homing recovery required");
        return false;
    }
    const bool feedback_online = motor_.telemetry.online && motor_.telemetry.motor_enabled;
    const bool position_ready =
        motor_.position.raw_valid && now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
    const bool control_stopped     = motor_.telemetry.control_valid && motor_.telemetry.speed_raw == 0;
    const bool hardware_fault_free = motor_.telemetry.fault_code == 0U && !motor_.homing.limit_read_failed;
    if (!motor_.initialized || motor_.motion.moving || motor_.motion.settling ||
        homing_phase_active(motor_.homing.phase)) {
        APP_LOGW(TAG, "Fault clear rejected: driver not ready or motion active");
        return false;
    }
    if (!feedback_online || !position_ready || !control_stopped || !hardware_fault_free) {
        APP_LOGW(TAG, "Fault clear rejected: feedback unsafe or hardware fault active");
        return false;
    }
    const bool restart_homing           = motor_.homing.phase == MOTOR_HOMING_FAILED || !motor_.position.origin_valid;
    const bool mode_recovery_needed     = motor_.control.mode_failed;
    motor_.motion.fault_latched         = false;
    motor_.control.mode_failed          = false;
    motor_.control.mode_failed_since_ms = now_ms;
    motor_.control.mode_retry_count     = 0U;
    motor_.control.mode_requested_ms    = now_ms;
    motor_.motion.stall_low_current_timing = false;
    motor_.motion.stall_clear_armed        = false;
    motor_.telemetry.fault_code            = 0U;
    motor_.telemetry.homing_failed         = false;
    motor_.motion.zero_sent                = false;
    motor_.comm.last_zero_control_ms       = now_ms - CONTROL_RETRY_MS;
    if (restart_homing) {
        motor_.homing.phase              = MOTOR_HOMING_NOT_STARTED;
        motor_.homing.stable_samples     = 0U;
        motor_.homing.settle_retry_count = 0U;
        motor_.motion.target_um          = 0;
        motor_.position.origin_valid     = false;
        motor_.telemetry.origin_valid    = false;
        motor_.telemetry.position_um     = -1;
    }
    APP_LOGI(TAG, "Recoverable fault cleared: restart_homing=%u", (unsigned)restart_homing);
    if (restart_homing && !drv_m0603b223_motor_start_homing()) {
        fail_homing("homing restart rejected after fault clear");
        return false;
    }
    if (mode_recovery_needed && !restart_homing) {
        request_loop_mode(MOTOR_LOOP_MODE_CURRENT, "fault clear mode recovery", now_ms);
    }
    return true;
}

bool drv_m0603b223_motor_get_telemetry(drv_m0603b223_telemetry_t *telemetry)
{
    if (!motor_.initialized || telemetry == NULL)
        return false;
    const uint32_t now_ms          = (uint32_t)(esp_timer_get_time() / 1000);
    *telemetry                     = motor_.telemetry;
    telemetry->moving              = motor_.motion.moving || motor_.motion.settling;
    telemetry->fault_latched       = motor_.motion.fault_latched;
    telemetry->mode_failed         = motor_.control.mode_failed;
    telemetry->homing_active       = homing_phase_active(motor_.homing.phase);
    telemetry->raw_position_ticks  = motor_.position.raw_ticks;
    telemetry->raw_position_valid  = motor_.position.raw_valid;
    telemetry->speed_loop_active   = speed_mode_ready();
    telemetry->current_loop_active = current_mode_ready() && !telemetry->homing_active;
    telemetry->iq_current_valid    = motor_.comm.last_iq_current_ms != 0U &&
                                  now_ms - motor_.comm.last_iq_current_ms < IQ_CURRENT_FEEDBACK_TIMEOUT_MS;
    /* 快照有效性按真实串口反馈时刻计算，避免把过期母线电流当作有效值。 */
    telemetry->bus_current_valid     = bus_current_feedback_fresh(now_ms);
    telemetry->iq_current_sampled_ms = motor_.comm.last_iq_current_ms;
    telemetry->iq_current_sequence   = motor_.comm.iq_current_sequence;
    /* 透传母线采样序号，使上层可按新帧确认母线遇阻样本。 */
    telemetry->bus_current_sequence = motor_.comm.bus_current_sequence;
    /* 使用真实位置反馈时刻，不能以读取遥测的时间伪造新鲜度。 */
    telemetry->position_sampled_ms = motor_.comm.last_position_ms;
    return true;
}

/* 通信任务主动查询模式状态，沿用周期查询的组帧和去重规则。 */
bool drv_m0603b223_motor_query_status(void)
{
    if (!motor_.initialized || motor_.comm.id_frames_pending != 0U || motor_.comm.id_write_failed) {
        APP_LOGW(TAG, "Motor status query rejected: ID setup or driver is not ready");
        return false;
    }
    const bool queued = enqueue_query(M0603B223_PROTO_CMD_QUERY_MODE);
    APP_LOGI(TAG, "Motor status query queued=%u", (unsigned int)queued);
    return queued;
}

bool drv_m0603b223_motor_set_uart_log_enabled(bool enabled)
{
    if (!motor_.initialized) {
        return false;
    }
    portENTER_CRITICAL(&s_uart_log_lock);
    s_uart_log_enabled = enabled;
    portEXIT_CRITICAL(&s_uart_log_lock);
    return true;
}

bool drv_m0603b223_motor_get_uart_log_enabled(void)
{
    return uart_log_enabled();
}

bool drv_m0603b223_motor_set_speed_pi(uint8_t segment, bool integral, uint32_t value)
{
    const m0603b223_speed_pi_config_t request = {
        .motor_id = MOTOR_ID,
        .segment  = segment,
        .integral = integral,
        .value    = value,
        .action   = M0603B223_SPEED_PI_WRITE,
    };
    if (!motor_.initialized || !motor_.control.config_sync_done || motor_.control.config_sync_failed ||
        segment >= OD2_M0603_SPEED_PI_SEGMENTS || (integral && value > UINT16_MAX)) {
        return false;
    }
    uint32_t      *target     = integral ? NULL : &motor_.config.speed_p_num[segment];
    uint16_t      *target_i   = integral ? &motor_.config.speed_i_num[segment] : NULL;
    const uint32_t previous_p = integral ? 0U : *target;
    const uint16_t previous_i = integral ? *target_i : 0U;
    if (integral) {
        *target_i = (uint16_t)value;
    } else {
        *target = value;
    }
    if (!enqueue_speed_pi_config(&request)) {
        if (integral) {
            *target_i = previous_i;
        } else {
            *target = previous_p;
        }
        return false;
    }
    const uint32_t modified_bit = integral ? UINT32_C(1) << (OD2_M0603_USER_MODIFIED_SPEED_I_BASE + segment)
                                           : UINT32_C(1) << (OD2_M0603_USER_MODIFIED_SPEED_P_BASE + segment);
    motor_.config.user_modified_mask |= modified_bit;
    motor_.tuning.active = false;
    motor_.tuning.logged = true;
    APP_LOGI(
        TAG, "Speed PI write queued: segment=%u type=%c value=%lu", (unsigned int)segment, integral ? 'I' : 'P',
        (unsigned long)value);
    return true;
}

bool drv_m0603b223_motor_reset_speed_pi(void)
{
    const bool safe_to_reset = motor_.initialized && motor_.homing.phase == MOTOR_HOMING_DONE &&
                               !motor_.motion.moving && !motor_.motion.settling && !motor_.telemetry.assist_active;
    if (!safe_to_reset) {
        return false;
    }
    od2_m0603_config_t defaults = { 0 };
    od2_m0603_config_set_defaults(&defaults);
    memcpy(motor_.config.speed_p_num, defaults.speed_p_num, sizeof(defaults.speed_p_num));
    memcpy(motor_.config.speed_i_num, defaults.speed_i_num, sizeof(defaults.speed_i_num));
    motor_.config.user_modified_mask &= OD2_M0603_USER_MODIFIED_PARAM_MASK;
    reset_config_sync_state();
    motor_.tuning.active = false;
    motor_.tuning.logged = true;
    APP_LOGI(TAG, "Speed PI reset to defaults and resync requested");
    return true;
}

bool drv_m0603b223_motor_get_config(od2_m0603_config_t *config)
{
    if (!motor_.initialized || config == NULL) {
        return false;
    }
    *config = motor_.config;
    return true;
}

bool drv_m0603b223_motor_set_config_param(od2_m0603_config_param_t param, int32_t value)
{
    if (!motor_.initialized || !od2_m0603_config_set_param(&motor_.config, param, value)) {
        return false;
    }
    APP_LOGI(TAG, "Motor config changed: param=%u value=%ld", (unsigned int)param, (long)value);
    return true;
}

bool drv_m0603b223_motor_reset_config(void)
{
    const bool safe_to_reset = motor_.initialized && motor_.homing.phase == MOTOR_HOMING_DONE &&
                               !motor_.motion.moving && !motor_.motion.settling && !motor_.telemetry.assist_active;
    if (!safe_to_reset) {
        return false;
    }
    od2_m0603_config_set_defaults(&motor_.config);
    reset_config_sync_state();
    motor_.tuning.active = false;
    motor_.tuning.logged = true;
    APP_LOGI(TAG, "Motor config reset to defaults and resync requested");
    return true;
}

bool drv_m0603b223_motor_save_config(void)
{
    const bool safe_to_save = motor_.initialized && motor_.homing.phase == MOTOR_HOMING_DONE &&
                              motor_.control.config_sync_done && !motor_.control.config_sync_failed &&
                              !motor_.motion.moving && !motor_.motion.settling && !motor_.telemetry.assist_active;
    if (!safe_to_save) {
        return false;
    }
    const esp_err_t error = od2_m0603_config_save(&motor_.config);
    if (error != ESP_OK) {
        APP_LOGE(TAG, "Motor config save failed: %s", esp_err_to_name(error));
        return false;
    }
    APP_LOGI(TAG, "Motor config saved to ESP32 NVS");
    return true;
}
