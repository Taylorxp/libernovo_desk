/**
 * @file od2_control.c
 * @brief 消费所有输入源命令并编排桌面、小桌板、TOF 和随动模块。
 */
#include "od2_control.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "od2_app_stored.h"
#include "od2_contracts.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_keyboard.h"
#include "od2_persist_jobs.h"
#include "od2_pressure_guard.h"
#include "od2_tof_service.h"
#include <stdatomic.h>

enum {
    CONTROL_TASK_STACK_BYTES              = 6144U,
    CONTROL_TASK_PRIORITY                 = 6U,
    CONTROL_TICK_MS                       = 10U,
    CONTROL_DESK_OPERATION_TIMEOUT_MS     = 65000U,
    CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS = 140000U,
    CONTROL_GEAR_TIMEOUT_MS               = 300000U,
    CONTROL_GEAR_STALL_CONFIRM_MS         = 3000U,
    CONTROL_GEAR_OVERLAP_LEAD_MS          = 200U,
    CONTROL_GEAR_VELOCITY_MIN_SAMPLE_MS   = 20U,
    CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS   = 500U,
    CONTROL_FOLLOW_RESUME_DELAY_MS        = 2000U,
    CONTROL_FOLLOW_HEARTBEAT_MS           = 1000U,
    CONTROL_COMMAND_HISTORY_SIZE          = 8U,
    /* 非随动外伸 TOF 避障：样本时效和滤波历史帧数，与随动保持一致。 */
    CONTROL_TOF_SAMPLE_MAX_AGE_MS = 200U,
    CONTROL_TOF_HISTORY_FRAMES    = 3U,
};

typedef enum gear_phase {
    GEAR_IDLE = 0,
    GEAR_KEYBOARD_FIRST,
    GEAR_DESK_MOVE,
    GEAR_KEYBOARD_LAST,
    GEAR_COMPLETE,
    GEAR_FAULT,
} gear_phase_t;

typedef struct control_operation {
    bool                     active;
    bool                     saw_motion;
    od2_command_source_t     source;
    uint32_t                 request_id;
    od2_command_type_t       command_type;
    od2_gear_action_status_t result;
    uint32_t                 os_error;
    uint32_t                 started_ms;
    uint32_t                 last_motion_ms;
    float                    target_mm;
    int32_t                  target_height_mm;
    char                     action_id[OD2_REQUEST_ID_BYTES];
} control_operation_t;

/** @brief 有界命令历史，用于同一请求标识的幂等回执。 */
typedef struct control_command_history_entry {
    bool                 used;
    od2_command_source_t source;
    uint32_t             request_id;
    uint32_t             fingerprint;
    esp_err_t            error;
    uint32_t             os_error;
    char                 action_id[OD2_REQUEST_ID_BYTES];
} control_command_history_entry_t;

/** @brief 由连续有效位置样本估计单轴运动速度。 */
typedef struct gear_velocity_tracker {
    uint32_t sampled_ms;
    float    position_mm;
    float    velocity_mm_s;
} gear_velocity_tracker_t;

/** @brief 保存一轮档位联动期间锁定的目标、判断结果和重叠进度。 */
typedef struct gear_motion_state {
    float                   keyboard_target_mm;
    bool                    keyboard_extend_required;
    bool                    keyboard_extend_started;
    bool                    desk_started;
    bool                    desk_finished;
    gear_velocity_tracker_t keyboard_velocity;
    gear_velocity_tracker_t desk_velocity;
} gear_motion_state_t;

static const char  *TAG = "od2_control";
static StaticTask_t s_task_control;
static StackType_t  s_task_stack[CONTROL_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static atomic_bool  s_started;
static atomic_bool  s_thread_exited;
/* 以下状态只由 Control 读写，worker 永不访问业务命令或设备。 */
static struct {
    bool          pending, prewrite, publish, online;
    od2_command_t command;
} persistence_;
static bool                s_motion_ready_logged;
static bool                s_pressure_protection_suppressed;
static gear_phase_t        s_gear_phase;
static uint8_t             s_gear_target;
static bool                s_gear_follow_owns_keyboard;
static gear_motion_state_t s_gear_motion;
static uint32_t            s_gear_phase_started_ms;
static uint16_t            s_gear_height_mm[OD2_GEAR_COUNT]   = { 650U, 1030U, 770U, 800U };
static float               s_gear_keyboard_mm[OD2_GEAR_COUNT] = { 0.0F, 80.0F, 160.0F, 225.0F };
static od2_app_stored_t    s_app_stored;
static control_operation_t s_desk_operation;
static control_operation_t s_keyboard_operation;
static control_operation_t s_gear_operation;
/* 保留开启请求到首轮终态，后续自动周期使用内部请求标识。 */
static control_operation_t             s_follow_operation;
static uint32_t                        s_follow_completion_sequence;
static uint8_t                         s_last_hand_saved_gear;
static uint32_t                        s_hand_gear_save_sequence;
static bool                            s_hand_child_lock;
static uint32_t                        s_follow_resume_after_ms;
static uint32_t                        s_gear_stall_since_ms;
static uint32_t                        s_last_follow_desk_sample_ms;
static uint32_t                        s_last_follow_service_ms;
static uint32_t                        s_last_follow_heartbeat_ms;
static uint32_t                        s_state_change_sequence;
static control_command_history_entry_t s_command_history[CONTROL_COMMAND_HISTORY_SIZE];
static size_t                          s_command_history_next;
static od2_command_outcome_t           s_last_command_outcome;
static uint32_t                        s_last_command_os_error;
static od2_control_snapshot_t          s_control_snapshot;
static portMUX_TYPE                    s_control_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
/* 非随动外伸 TOF 避障：三帧距离历史、触发锁存和外伸方向最小位移判定。 */
static const float s_tof_outward_min_delta_mm = 0.5F;
static bool        s_tof_obstacle_triggered;
static float       s_tof_distance_history_mm[CONTROL_TOF_HISTORY_FRAMES];
static size_t      s_tof_distance_history_count;
static uint32_t    s_tof_distance_history_sample_ms;

/** 一次 Control 续接所处理的命令和本轮单调时钟采样；同步使用，不延长命令指针寿命。 */
typedef struct control_step {
    const od2_command_t *command;
    uint32_t             now_ms;
} control_step_t;

static bool execute_command(const od2_command_t *command, bool publish);
static void after_dispatch(control_step_t step, bool publish, esp_err_t error);
static void finish_effects(control_step_t step, esp_err_t error, uint32_t os_error);
static void cancel_gear_sequence(void);
static void abandon_gear_after_replacement(od2_command_type_t replacement);
static bool is_desk_motion(od2_command_type_t type);
static bool is_tracked_desk_command(od2_command_type_t type);
static bool is_tracked_keyboard_command(od2_command_type_t type);

/* 取消路径消费随动终态，声明必须早于取消辅助函数。 */
static void prv_service_follow_outcome(void);

/* 计算命令参数指纹，用于识别同一动作标识下的重复请求与参数冲突。 */
static uint32_t prv_command_fingerprint(const od2_command_t *command)
{
    uint32_t       hash = 2166136261U;
    uint32_t       bits;
    const uint32_t values[] = {
        (uint32_t)command->type,
        (uint32_t)command->int_value,
        (uint32_t)command->bool_value,
    };

    memcpy(&bits, &command->float_value, sizeof(bits));
    for (size_t index = 0U; index < sizeof(values) / sizeof(values[0]); ++index) {
        hash = (hash ^ values[index]) * 16777619U;
    }
    hash = (hash ^ bits) * 16777619U;
    for (size_t index = 0U; command->request_text[index] != '\0'; ++index) {
        hash = (hash ^ (uint8_t)command->request_text[index]) * 16777619U;
    }
    return hash;
}

/* 查找具有相同动作标识的历史命令；只有带动作标识的请求才参与全局幂等。 */
static control_command_history_entry_t *prv_find_command_history(const od2_command_t *command)
{
    if (command->request_text[0] == '\0') {
        return NULL;
    }
    for (size_t index = 0U; index < CONTROL_COMMAND_HISTORY_SIZE; ++index) {
        control_command_history_entry_t *entry = &s_command_history[index];

        if (entry->used && entry->source == command->source && strcmp(entry->action_id, command->request_text) == 0) {
            return entry;
        }
    }
    return NULL;
}

/* 记录首次收到的命令结果，后续相同标识直接复用该结果。 */
static void prv_record_command_history(const od2_command_t *command, esp_err_t error, uint32_t os_error)
{
    control_command_history_entry_t *entry = prv_find_command_history(command);

    if (command->request_text[0] == '\0') {
        return;
    }
    if (entry != NULL && entry->fingerprint != prv_command_fingerprint(command)) {
        return;
    }
    if (entry == NULL) {
        entry                  = &s_command_history[s_command_history_next];
        s_command_history_next = (s_command_history_next + 1U) % CONTROL_COMMAND_HISTORY_SIZE;
        *entry                 = (control_command_history_entry_t){
                            .used        = true,
                            .source      = command->source,
                            .request_id  = command->request_id,
                            .fingerprint = prv_command_fingerprint(command),
                            .action_id   = { 0 },
        };
        (void)snprintf(entry->action_id, sizeof(entry->action_id), "%s", command->request_text);
    }
    entry->error    = error;
    entry->os_error = os_error;
}

/* 判断桌面服务是否已具备受理运动命令的运行时状态。 */
static bool desk_motion_ready(void)
{
    od2_desk_snapshot_t desk = { 0 };
    return od2_desk_service_snapshot(&desk) && desk.online;
}

/* 仅在随动需要运行时刷新 TOF 快照，避免关闭模式周期复制。 */
static void refresh_follow_tof_snapshot(void)
{
    od2_tof_status_t tof = { 0 };
    if (!od2_tof_service_get_status(&tof)) {
        return;
    }
    od2_follow_service_set_tof_count(tof.slot_count);
    for (size_t index = 0U; index < tof.slot_count; ++index) {
        od2_follow_service_set_tof(&tof.slots[index], index);
    }
}

/* 清除非随动 TOF 三帧中值历史，外伸方向变化或目标丢失后重新积累。 */
static void prv_reset_tof_distance_history(void)
{
    s_tof_distance_history_count     = 0U;
    s_tof_distance_history_sample_ms = 0U;
}

/* 读取新鲜 TOF 样本并做三帧中值滤波；明确近障立即返回，无有效样本返回 false。 */
static bool prv_filtered_tof_distance(float *distance_mm, bool *too_close, uint32_t now_ms)
{
    od2_tof_status_t status = { 0 };
    if (distance_mm == NULL || too_close == NULL || !od2_tof_service_get_status(&status)) {
        prv_reset_tof_distance_history();
        return false;
    }
    bool     has_sample           = false;
    bool     is_nearest_too_close = false;
    float    nearest_mm           = NAN;
    uint32_t nearest_sampled_ms   = 0U;
    /* 遍历全部已安装槽位并取最近有效距离，明确近障优先于毫米值。 */
    for (size_t index = 0U; index < status.slot_count; ++index) {
        const od2_tof_slot_t *slot = &status.slots[index];
        if (!slot->sample_present || !slot->ready || now_ms - slot->sampled_ms > CONTROL_TOF_SAMPLE_MAX_AGE_MS) {
            continue;
        }
        if (slot->too_close) {
            is_nearest_too_close = true;
            nearest_sampled_ms   = slot->sampled_ms;
            has_sample           = true;
            break;
        }
        if (slot->distance_valid && isfinite(slot->distance_mm) && (!has_sample || slot->distance_mm < nearest_mm)) {
            nearest_mm         = slot->distance_mm;
            nearest_sampled_ms = slot->sampled_ms;
            has_sample         = true;
        }
    }
    if (!has_sample) {
        prv_reset_tof_distance_history();
        return false;
    }
    if (is_nearest_too_close) {
        prv_reset_tof_distance_history();
        *too_close   = true;
        *distance_mm = 0.0F;
        return true;
    }
    /* 仅在新帧到达时推进历史，20 ms 轮询重复读到同一帧不会重复计数。 */
    if (s_tof_distance_history_count == 0U || nearest_sampled_ms != s_tof_distance_history_sample_ms) {
        if (s_tof_distance_history_count < CONTROL_TOF_HISTORY_FRAMES) {
            ++s_tof_distance_history_count;
        }
        for (size_t index = s_tof_distance_history_count - 1U; index > 0U; --index) {
            s_tof_distance_history_mm[index] = s_tof_distance_history_mm[index - 1U];
        }
        s_tof_distance_history_mm[0]     = nearest_mm;
        s_tof_distance_history_sample_ms = nearest_sampled_ms;
    }
    if (s_tof_distance_history_count < CONTROL_TOF_HISTORY_FRAMES) {
        return false;
    }
    float sorted[CONTROL_TOF_HISTORY_FRAMES];
    for (size_t index = 0U; index < CONTROL_TOF_HISTORY_FRAMES; ++index) {
        sorted[index] = s_tof_distance_history_mm[index];
    }
    for (size_t left = 0U; left + 1U < CONTROL_TOF_HISTORY_FRAMES; ++left) {
        for (size_t right = left + 1U; right < CONTROL_TOF_HISTORY_FRAMES; ++right) {
            if (sorted[right] < sorted[left]) {
                const float temporary = sorted[left];
                sorted[left]          = sorted[right];
                sorted[right]         = temporary;
            }
        }
    }
    *too_close   = false;
    *distance_mm = sorted[CONTROL_TOF_HISTORY_FRAMES / 2U];
    return true;
}

/* 档位 4 当前为保留空操作，不启动运动或修改正在执行的档位。 */
static bool is_reserved_gear_command(const od2_command_t *command)
{
    return command != NULL && (command->type == OD2_CMD_DESK_GEAR_RUN || command->type == OD2_CMD_DESK_GEAR_SAVE) &&
           command->int_value == 4;
}

/* 把已受理的配置命令映射为统一状态变化位。 */
static uint32_t prv_state_change_mask(od2_command_type_t type)
{
    switch (type) {
    case OD2_CMD_FOLLOW_SET:
        return OD2_STATE_CHANGE_FOLLOW_ENABLED;
    case OD2_CMD_FOLLOW_SAFE_DISTANCE:
        return OD2_STATE_CHANGE_FOLLOW_SAFE_DISTANCE;
    case OD2_CMD_FOLLOW_HEIGHT_DELTA:
        return OD2_STATE_CHANGE_FOLLOW_HEIGHT_DELTA;
    case OD2_CMD_KEYBOARD_SPEED:
        return OD2_STATE_CHANGE_KEYBOARD_SPEED;
    case OD2_CMD_KEYBOARD_ACCELERATION:
        return OD2_STATE_CHANGE_KEYBOARD_ACCELERATION;
    case OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
    case OD2_CMD_KEYBOARD_STALL_LEVEL:
        return OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT;
    case OD2_CMD_DESK_SPEED_LIMIT:
        return OD2_STATE_CHANGE_DESK_SPEED_LIMIT;
    case OD2_CMD_DESK_RUN_SPEED:
        return OD2_STATE_CHANGE_DESK_RUN_SPEED;
    case OD2_CMD_DESK_GEAR_SAVE:
        return OD2_STATE_CHANGE_GEAR_SETTINGS;
    default:
        return 0U;
    }
}

/* 广播已统一写入服务层的状态变化，供 BLE 和 adapter 立即刷新。 */
static void publish_state_changed(uint32_t changed_mask)
{
    if (changed_mask == 0U) {
        return;
    }
    const od2_state_changed_event_t event = {
        .changed_mask = changed_mask,
        .sequence     = ++s_state_change_sequence,
    };
    (void)od2_exchange_state(&event);
}

/* 将控制任务内的档位和速度配置复制为 BLE 可安全读取的快照。 */
static void refresh_control_snapshot(void)
{
    od2_control_snapshot_t next;

    portENTER_CRITICAL(&s_control_snapshot_lock);
    next = s_control_snapshot;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    next.keyboard_speed_rpm     = s_app_stored.keyboard_speed_rpm;
    next.desk_speed_limit       = s_app_stored.desk_speed_limit;
    next.desk_run_speed         = s_app_stored.desk_run_speed;
    next.desk_speed_limit_valid = s_app_stored.desk_speed_limit_valid;
    next.desk_run_speed_valid   = s_app_stored.desk_run_speed_valid;
    next.gear_sequence_active =
        s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT;
    next.gear_phase           = (uint8_t)s_gear_phase;
    next.gear_action.status   = s_gear_operation.active ? OD2_GEAR_ACTION_RUNNING : s_gear_operation.result;
    next.gear_action.gear     = s_gear_target;
    next.gear_action.os_error = s_gear_operation.os_error;
    next.gear_action.target_height_mm =
        s_gear_target >= 1U && s_gear_target <= OD2_GEAR_COUNT ? s_gear_height_mm[s_gear_target - 1U] : 0;
    next.gear_action.target_keyboard_mm = s_gear_motion.keyboard_target_mm;
    (void)snprintf(next.gear_action.request_id, sizeof(next.gear_action.request_id), "%s", s_gear_operation.action_id);
    memcpy(next.gear_heights_mm, s_gear_height_mm, sizeof(next.gear_heights_mm));
    memcpy(next.gear_keyboard_mm, s_gear_keyboard_mm, sizeof(next.gear_keyboard_mm));
    const control_operation_t *active = s_gear_operation.active       ? &s_gear_operation
                                        : s_desk_operation.active     ? &s_desk_operation
                                        : s_keyboard_operation.active ? &s_keyboard_operation
                                                                      : NULL;
    next.command_active               = active != NULL;
    next.active_command_type          = active != NULL ? active->command_type : OD2_CMD_NONE;
    (void)snprintf(
        next.active_command_id, sizeof(next.active_command_id), "%s", active != NULL ? active->action_id : "");
    next.last_command_outcome  = s_last_command_outcome;
    next.last_command_os_error = s_last_command_os_error;
    portENTER_CRITICAL(&s_control_snapshot_lock);
    s_control_snapshot = next;
    /* 童锁由 Control 消费最近一次手控样本，快照没有第二个写者。 */
    s_control_snapshot.hand_child_lock = s_hand_child_lock;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
}

/* 记录手控器档位保存成功，供本机数码管显示反馈。 */
static void note_hand_gear_save(uint8_t gear)
{
    portENTER_CRITICAL(&s_control_snapshot_lock);
    s_last_hand_saved_gear = gear;
    ++s_hand_gear_save_sequence;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    APP_LOGD(TAG, "Hand gear save notified gear=%u", (unsigned)gear);
}

/* 发布命令执行结果，BLE 协议层按 request_id 关联回执。 */
static void publish_result(const od2_command_t *command, esp_err_t error, uint32_t os_error)
{
    const od2_command_result_t result = {
        .source       = command->source,
        .request_id   = command->request_id,
        .command_type = command->type,
        .error        = error,
        .os_error     = os_error,
    };
    prv_record_command_history(command, error, os_error);
    s_last_command_os_error = os_error;
    if (error != ESP_OK) {
        s_last_command_outcome = OD2_COMMAND_OUTCOME_REJECTED;
    } else if (
        !is_tracked_desk_command(command->type) && !is_tracked_keyboard_command(command->type) &&
        command->type != OD2_CMD_DESK_GEAR_RUN && command->type != OD2_CMD_FOLLOW_SET) {
        s_last_command_outcome = OD2_COMMAND_OUTCOME_COMPLETED;
    } else {
        s_last_command_outcome = OD2_COMMAND_OUTCOME_NONE;
    }
    (void)od2_exchange_result(&result);
}

/* 把内部错误组合归并为稳定的命令终态。 */
static od2_command_outcome_t prv_command_outcome(esp_err_t error, uint32_t os_error)
{
    if (os_error == OD2_ERROR_CANCELED_BY_STOP) {
        return OD2_COMMAND_OUTCOME_CANCELED_BY_STOP;
    }
    if (os_error == OD2_ERROR_SUPERSEDED) {
        return OD2_COMMAND_OUTCOME_SUPERSEDED;
    }
    return error == ESP_OK ? OD2_COMMAND_OUTCOME_COMPLETED : OD2_COMMAND_OUTCOME_FAULTED;
}

/* 发布已受理动作的最终执行结果，供 adapter 关联原请求。 */
static void publish_operation_outcome(const control_operation_t *operation, esp_err_t error, uint32_t os_error)
{
    if (operation == NULL || !operation->active) {
        return;
    }
    const od2_command_outcome_t command_outcome = prv_command_outcome(error, os_error);
    od2_operation_outcome_t     outcome         = {
                    .source       = operation->source,
                    .request_id   = operation->request_id,
                    .command_type = operation->command_type,
                    .error =
            command_outcome == OD2_COMMAND_OUTCOME_CANCELED_BY_STOP || command_outcome == OD2_COMMAND_OUTCOME_SUPERSEDED
                            ? ESP_OK
                            : error,
                    .os_error = os_error,
                    .outcome  = command_outcome,
    };
    (void)snprintf(outcome.action_id, sizeof(outcome.action_id), "%s", operation->action_id);
    (void)od2_exchange_outcome(&outcome);
}

/* 结束一次动作记录并发送终态；重复调用不会重复报告。 */
static void finish_operation(control_operation_t *operation, esp_err_t error, uint32_t os_error)
{
    if (operation == NULL || !operation->active) {
        return;
    }
    const od2_command_outcome_t outcome = prv_command_outcome(error, os_error);

    publish_operation_outcome(operation, error, os_error);
    s_last_command_outcome  = outcome;
    s_last_command_os_error = os_error;
    operation->active       = false;
    operation->os_error     = os_error;
    operation->result       = outcome == OD2_COMMAND_OUTCOME_COMPLETED ? OD2_GEAR_ACTION_SUCCEEDED
                              : outcome == OD2_COMMAND_OUTCOME_CANCELED_BY_STOP || outcome == OD2_COMMAND_OUTCOME_SUPERSEDED
                                  ? OD2_GEAR_ACTION_CANCELED
                                  : OD2_GEAR_ACTION_FAILED;
    if (operation == &s_gear_operation) {
        refresh_control_snapshot();
        APP_LOGI(
            TAG, "Gear operation finished status=%u os_error=0x%08lx", (unsigned)operation->result,
            (unsigned long)os_error);
    }
}

/* 记录一条已成功下发的运动命令及其超时截止时间。 */
static void begin_operation(control_operation_t *operation, const od2_command_t *command, uint32_t now_ms)
{
    if (operation == NULL || command == NULL) {
        return;
    }
    *operation = (control_operation_t){
        .active           = true,
        .source           = command->source,
        .request_id       = command->request_id,
        .command_type     = command->type,
        .result           = OD2_GEAR_ACTION_RUNNING,
        .started_ms       = now_ms,
        .target_mm        = command->float_value,
        .target_height_mm = command->int_value,
    };
    (void)snprintf(operation->action_id, sizeof(operation->action_id), "%s", command->request_text);
    if (operation == &s_gear_operation) {
        refresh_control_snapshot();
        APP_LOGI(TAG, "Gear action started action_id=%s", operation->action_id);
    }
}

/* 消费一次随动终态；发布后保留 ON，由下一次桌高变化触发新周期。 */
static void prv_service_follow_outcome(void)
{
    od2_follow_status_t status = { 0 };
    if (!od2_follow_service_get_status(&status) || status.completion_sequence == s_follow_completion_sequence) {
        return;
    }
    s_follow_completion_sequence = status.completion_sequence;
    if (!s_follow_operation.active) {
        s_follow_operation = (control_operation_t){
            .active       = true,
            .source       = OD2_SOURCE_UNKNOWN,
            .command_type = OD2_CMD_FOLLOW_SET,
        };
    }
    APP_LOGI(
        TAG, "Follow outcome request_id=%lu sequence=%lu success=%u os_error=0x%08lx enabled=%u",
        (unsigned long)s_follow_operation.request_id, (unsigned long)status.completion_sequence,
        (unsigned)status.completion_success, (unsigned long)status.completion_os_error,
        (unsigned)status.follow_enabled);
    finish_operation(&s_follow_operation, status.completion_error, status.completion_os_error);
    /* 随动状态可由同一业务快照读取。 */
}

/* 更新随动开关，失败时保持原值。 */
static esp_err_t set_follow_flags(bool follow_enabled)
{
    const esp_err_t error = od2_follow_service_set_enabled(follow_enabled);
    if (error == ESP_OK) {
        /* 随动状态可由同一业务快照读取。 */
    }
    return error;
}

/* 从随动服务读取唯一的随动模式状态。 */
static bool prv_is_follow_enabled(void)
{
    od2_follow_status_t status = { 0 };
    return od2_follow_service_get_status(&status) && status.follow_enabled;
}

/* 取消当前自动随动周期，但保留随动模式开关状态。 */
static void cancel_follow_cycle(void)
{
    od2_follow_service_cancel_cycle();
    prv_service_follow_outcome();
    /* 等待触发时也可能被用户接管，原开启请求必须收到取消终态。 */
    finish_operation(&s_follow_operation, ESP_OK, OD2_ERROR_CANCELED_BY_STOP);
}

/* 新命令受理后结束旧随动周期；仅小桌板未被接管时停止旧随动输出。 */
static void abandon_follow_after_replacement(od2_command_type_t replacement)
{
    const bool keyboard_owned = replacement == OD2_CMD_KEYBOARD_POSITION || replacement == OD2_CMD_KEYBOARD_HOME ||
                                replacement == OD2_CMD_KEYBOARD_STOP || replacement == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
    const bool canceled_by_stop =
        replacement == OD2_CMD_DESK_STOP || replacement == OD2_CMD_DESK_EMERGENCY_STOP || keyboard_owned;

    od2_follow_service_abandon_cycle(canceled_by_stop);
    if (!keyboard_owned) {
        (void)od2_keyboard_stop_motion();
    }
    prv_service_follow_outcome();
    finish_operation(&s_follow_operation, ESP_OK, canceled_by_stop ? OD2_ERROR_CANCELED_BY_STOP : OD2_ERROR_SUPERSEDED);
}

/* 执行档位保存，保存当前桌面高度和小桌板位置。 */
static esp_err_t prepare_gear(uint8_t gear, od2_persist_request_t *request)
{
    if (gear < 1U || gear > OD2_GEAR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    od2_desk_snapshot_t     desk     = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid || !od2_keyboard_snapshot(&keyboard) ||
        !keyboard.origin_valid || keyboard.position_mm < 0.0F) {
        return ESP_ERR_INVALID_STATE;
    }
    memcpy(request->heights, s_gear_height_mm, sizeof(request->heights));
    memcpy(request->positions, s_gear_keyboard_mm, sizeof(request->positions));
    request->heights[gear - 1U]   = (uint16_t)desk.height_mm;
    request->positions[gear - 1U] = fminf(keyboard.position_mm, od2_keyboard_command_max_mm());
    return ESP_OK;
}

/* 提交小桌板普通目标；物理回零只能由显式用户命令触发。 */
static esp_err_t send_keyboard_target(float target_mm)
{
    const od2_command_t command = {
        .type        = OD2_CMD_KEYBOARD_POSITION,
        .source      = OD2_SOURCE_HAND_CONTROLLER,
        .float_value = target_mm,
    };
    return od2_keyboard_handle(&command);
}

/* 判断小桌板是否已到达普通目标或限位原点。 */
static bool keyboard_reached_target(const od2_keyboard_snapshot_t *keyboard, float target_mm)
{
    if (keyboard == NULL || keyboard->moving || keyboard->fault || !keyboard->origin_valid) {
        return false;
    }
    if (target_mm <= 0.5F) {
        /* 普通 0 mm 按位置容差完成，显式 HOME 由 GPIO41 确认；两者均等待电流环恢复。 */
        return keyboard->current_loop_active && keyboard->position_mm >= 0.0F && keyboard->position_mm <= 2.0F;
    }
    return fabsf(keyboard->position_mm - target_mm) <= 2.0F;
}

/* 判断桌面命令是否需要等待执行终态。 */
static bool is_tracked_desk_command(od2_command_type_t type)
{
    return type == OD2_CMD_DESK_UP || type == OD2_CMD_DESK_DOWN || type == OD2_CMD_DESK_HEIGHT ||
           type == OD2_CMD_DESK_MEMORY_RUN;
}

/* 判断键盘命令是否需要等待执行终态。 */
static bool is_tracked_keyboard_command(od2_command_type_t type)
{
    return type == OD2_CMD_KEYBOARD_POSITION || type == OD2_CMD_KEYBOARD_HOME;
}

/* 根据桌面反馈完成目标、故障或超时判定。 */
static void service_desk_operation(uint32_t now_ms, const od2_desk_snapshot_t *desk)
{
    if (!s_desk_operation.active || desk == NULL) {
        return;
    }
    if (desk->moving) {
        s_desk_operation.saw_motion     = true;
        s_desk_operation.last_motion_ms = now_ms;
    }
    if (now_ms - s_desk_operation.started_ms < 200U) {
        return;
    }
    if (desk->error_valid && desk->error_code != 0U) {
        finish_operation(&s_desk_operation, ESP_FAIL, OD2_ERROR_DESK_FAULT);
        return;
    }
    if (now_ms - s_desk_operation.started_ms >= CONTROL_DESK_OPERATION_TIMEOUT_MS) {
        finish_operation(&s_desk_operation, ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (desk->moving) {
        return;
    }
    bool completed = false;
    if (s_desk_operation.command_type == OD2_CMD_DESK_HEIGHT) {
        completed = desk->height_valid && abs(desk->height_mm - s_desk_operation.target_height_mm) <= 3;
    } else {
        completed = s_desk_operation.saw_motion;
    }
    if (completed) {
        finish_operation(&s_desk_operation, ESP_OK, OD2_ERROR_NONE);
    } else if (!s_desk_operation.saw_motion && now_ms - s_desk_operation.started_ms >= 3000U) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    } else if (
        s_desk_operation.saw_motion && now_ms - s_desk_operation.last_motion_ms >= 1000U &&
        s_desk_operation.command_type == OD2_CMD_DESK_HEIGHT) {
        finish_operation(&s_desk_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 根据键盘反馈完成目标、阻挡或超时判定。 */
static void service_keyboard_operation(uint32_t now_ms, const od2_keyboard_snapshot_t *keyboard)
{
    if (!s_keyboard_operation.active || keyboard == NULL) {
        return;
    }
    if (keyboard->moving) {
        s_keyboard_operation.saw_motion     = true;
        s_keyboard_operation.last_motion_ms = now_ms;
    }
    if (now_ms - s_keyboard_operation.started_ms < 200U) {
        return;
    }
    if (keyboard->outer_limit_reached) {
        finish_operation(&s_keyboard_operation, ESP_FAIL, OD2_ERROR_KEYBOARD_OUTER_STALL);
        return;
    }
    if (keyboard->fault) {
        finish_operation(&s_keyboard_operation, ESP_FAIL, OD2_ERROR_KEYBOARD_FAULT);
        return;
    }
    /* 进度等运动受阻由驱动快照上报，直接结束本次操作而不是等待超时。 */
    if (keyboard->motion_failure != OD2_KEYBOARD_MOTION_OK) {
        const bool is_outer = keyboard->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED;
        APP_LOGW(
            TAG, "Keyboard operation ended by motion failure: reason=%u outer=%u",
            (unsigned int)keyboard->motion_failure, (unsigned int)is_outer);
        finish_operation(
            &s_keyboard_operation, is_outer ? ESP_FAIL : ESP_ERR_INVALID_STATE,
            is_outer ? OD2_ERROR_KEYBOARD_OUTER_STALL : OD2_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (now_ms - s_keyboard_operation.started_ms >= CONTROL_KEYBOARD_OPERATION_TIMEOUT_MS) {
        finish_operation(&s_keyboard_operation, ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (keyboard_reached_target(keyboard, s_keyboard_operation.target_mm)) {
        /* 记录近零目标与普通定位的完成判据，便于实机核对原点确认。 */
        APP_LOGI(
            TAG, "Keyboard operation complete target_mm=%.3f position_mm=%.3f zero_limit=%u",
            (double)s_keyboard_operation.target_mm, (double)keyboard->position_mm,
            (unsigned int)(s_keyboard_operation.target_mm <= 0.5F));
        finish_operation(&s_keyboard_operation, ESP_OK, OD2_ERROR_NONE);
    } else if (!s_keyboard_operation.saw_motion && now_ms - s_keyboard_operation.started_ms >= 3000U) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    } else if (s_keyboard_operation.saw_motion && now_ms - s_keyboard_operation.last_motion_ms >= 1000U) {
        finish_operation(&s_keyboard_operation, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 切换档位阶段并记录阶段超时起点。 */
static void enter_gear_phase(gear_phase_t phase)
{
    s_gear_phase            = phase;
    s_gear_phase_started_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_gear_stall_since_ms   = 0U;
    refresh_control_snapshot();
    APP_LOGI(TAG, "Gear phase changed phase=%u", (unsigned)phase);
}

/* 清理一轮档位的运行进度，保留最近一次对上层发布的小桌板最终目标。 */
static void clear_gear_motion_state(void)
{
    const float keyboard_target_mm = s_gear_motion.keyboard_target_mm;

    memset(&s_gear_motion, 0, sizeof(s_gear_motion));
    s_gear_motion.keyboard_target_mm = keyboard_target_mm;
}

/* 使用同一采样源的两个新鲜位置样本估计当前轴运动速度。 */
static void track_gear_velocity(gear_velocity_tracker_t *tracker, uint32_t sampled_ms, float position_mm)
{
    if (tracker == NULL || sampled_ms == 0U) {
        return;
    }
    if (tracker->sampled_ms == 0U) {
        tracker->sampled_ms  = sampled_ms;
        tracker->position_mm = position_mm;
        return;
    }
    if (sampled_ms == tracker->sampled_ms) {
        return;
    }
    const uint32_t elapsed_ms = sampled_ms - tracker->sampled_ms;
    if (elapsed_ms < CONTROL_GEAR_VELOCITY_MIN_SAMPLE_MS) {
        return;
    }
    if (elapsed_ms <= CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS) {
        tracker->velocity_mm_s = fabsf(position_mm - tracker->position_mm) * 1000.0F / (float)elapsed_ms;
    } else {
        tracker->velocity_mm_s = 0.0F;
    }
    tracker->sampled_ms  = sampled_ms;
    tracker->position_mm = position_mm;
}

/* 根据连续位置速度估计到达目标的剩余时间，反馈过期时返回无估计值。 */
static uint32_t
estimate_gear_time_to_target_ms(const gear_velocity_tracker_t *tracker, float remaining_mm, uint32_t now_ms)
{
    if (tracker == NULL || remaining_mm <= 0.0F) {
        return 0U;
    }
    const int32_t sample_age_ms = (int32_t)(now_ms - tracker->sampled_ms);
    if (tracker->sampled_ms == 0U || sample_age_ms < 0 ||
        (uint32_t)sample_age_ms > CONTROL_GEAR_VELOCITY_MAX_SAMPLE_MS || tracker->velocity_mm_s < 0.05F) {
        return UINT32_MAX;
    }
    const float remaining_ms = remaining_mm * 1000.0F / tracker->velocity_mm_s;
    if (!isfinite(remaining_ms) || remaining_ms >= (float)UINT32_MAX) {
        return UINT32_MAX;
    }
    return (uint32_t)ceilf(remaining_ms);
}

/* 提交桌面档位目标，保留统一的来源和控制入口。 */
static esp_err_t send_gear_desk_target(uint16_t target_height_mm)
{
    const od2_command_t command = {
        .type      = OD2_CMD_DESK_HEIGHT,
        .source    = OD2_SOURCE_HAND_CONTROLLER,
        .int_value = target_height_mm,
    };

    return od2_desk_service_handle(&command);
}

/* 协调运动命令失败时停止未被接管的轴并立即结束本轮档位。 */
static void fail_gear_sequence(esp_err_t error, uint32_t os_error)
{
    if (!s_gear_follow_owns_keyboard) {
        (void)od2_keyboard_handle(&(od2_command_t){
            .type   = OD2_CMD_KEYBOARD_EMERGENCY_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        });
    }
    const od2_command_t stop = {
        .type   = OD2_CMD_DESK_EMERGENCY_STOP,
        .source = OD2_SOURCE_HAND_CONTROLLER,
    };
    (void)od2_desk_service_handle(&stop);
    enter_gear_phase(GEAR_FAULT);
    finish_operation(&s_gear_operation, error, os_error);
    clear_gear_motion_state();
    APP_LOGE(TAG, "Gear sequence fault index=%u", (unsigned)s_gear_target);
}

/* 非随动外伸期间用 TOF 近障保护：距离不足或明确近障时停车并上报受阻，不锁存结构上限。 */
static void prv_guard_tof_outward(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (keyboard == NULL) {
        return;
    }
    /* 仅普通定位外伸受保护；随动自带周期标识和控距逻辑，内收与回零方向放行。 */
    const bool is_outward_motion = keyboard->online && keyboard->origin_valid && keyboard->moving && !keyboard->fault &&
                                   !keyboard->homing_failed && !keyboard->outer_limit_reached &&
                                   keyboard->state != OD2_KEYBOARD_HOMING && keyboard->motion_cycle_id == 0U &&
                                   keyboard->target_mm > keyboard->position_mm + s_tof_outward_min_delta_mm;
    if (!is_outward_motion) {
        if (s_tof_obstacle_triggered) {
            s_tof_obstacle_triggered = false;
            APP_LOGI(TAG, "TOF obstacle guard rearmed");
        }
        prv_reset_tof_distance_history();
        return;
    }
    /* 同一轮外伸只停车一次，等待驱动停稳后再重新布防。 */
    if (s_tof_obstacle_triggered) {
        return;
    }
    od2_follow_status_t follow_status = { 0 };
    if (!od2_follow_service_get_status(&follow_status) || follow_status.follow_safe_distance_mm == 0U) {
        return;
    }
    float distance_mm = NAN;
    bool  too_close   = false;
    if (!prv_filtered_tof_distance(&distance_mm, &too_close, now_ms)) {
        return;
    }
    const float safe_distance_mm = (float)follow_status.follow_safe_distance_mm;
    if (!too_close && distance_mm > safe_distance_mm) {
        return;
    }
    s_tof_obstacle_triggered = true;
    (void)od2_keyboard_stop_motion();
    APP_LOGW(
        TAG, "TOF obstacle stop: distance_mm=%.1f too_close=%u safe_mm=%.0f target_mm=%.2f position_mm=%.2f",
        (double)distance_mm, (unsigned)too_close, (double)safe_distance_mm, (double)keyboard->target_mm,
        (double)keyboard->position_mm);
    /* 普通位置操作以受阻终态结束，障碍移除后新命令可继续控制外伸。 */
    if (s_keyboard_operation.active) {
        finish_operation(&s_keyboard_operation, ESP_FAIL, OD2_ERROR_TOF_OBSTACLE);
    }
    /* 档位小桌板阶段命中时复用统一故障收尾，停桌面、清档位状态并避免阶段超时后重发同一目标。 */
    if (!s_gear_follow_owns_keyboard && (s_gear_phase == GEAR_KEYBOARD_FIRST || s_gear_phase == GEAR_KEYBOARD_LAST)) {
        APP_LOGW(TAG, "Gear keyboard stage stopped by TOF obstacle index=%u", (unsigned)s_gear_target);
        fail_gear_sequence(ESP_FAIL, OD2_ERROR_TOF_OBSTACLE);
    }
}

static esp_err_t start_gear(uint8_t gear)
{
    if (gear < 1U || gear > OD2_GEAR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!prv_is_follow_enabled() && !od2_keyboard_is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    od2_desk_snapshot_t     desk     = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid) {
        return ESP_ERR_INVALID_STATE;
    }
    od2_follow_status_t follow_status = { 0 };
    if (!od2_follow_service_get_status(&follow_status)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_gear_operation.active && s_gear_target == gear) {
        APP_LOGI(TAG, "Gear already active index=%u", (unsigned int)gear);
        return ESP_OK;
    }
    const bool follow_owns_keyboard = follow_status.follow_enabled;
    if (follow_owns_keyboard) {
        const esp_err_t error = send_gear_desk_target(s_gear_height_mm[gear - 1U]);
        if (error == ESP_OK) {
            abandon_gear_after_replacement(OD2_CMD_DESK_HEIGHT);
            clear_gear_motion_state();
            s_gear_motion.keyboard_target_mm = s_gear_keyboard_mm[gear - 1U];
            s_gear_motion.desk_started       = true;
            s_gear_target                    = gear;
            s_gear_follow_owns_keyboard      = true;
            enter_gear_phase(GEAR_DESK_MOVE);
        }
        return error;
    }
    if (!od2_keyboard_snapshot(&keyboard) || !keyboard.origin_valid || keyboard.position_mm < 0.0F ||
        follow_status.follow_height_delta_mm == 0U) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint16_t target_height_mm        = s_gear_height_mm[gear - 1U];
    const uint16_t height_delta_mm         = follow_status.follow_height_delta_mm;
    const int32_t  height_difference_mm    = abs((int32_t)target_height_mm - desk.height_mm);
    const bool     retract_required        = height_difference_mm > (int32_t)height_delta_mm;
    const float    keyboard_max_mm         = od2_keyboard_command_max_mm();
    const float    keyboard_current_mm     = fminf(keyboard.position_mm, keyboard_max_mm);
    const float    gear_keyboard_target_mm = fminf(s_gear_keyboard_mm[gear - 1U], keyboard_max_mm);
    const float    keyboard_target_mm      = retract_required ? gear_keyboard_target_mm : keyboard_current_mm;
    esp_err_t      error;

    if (retract_required) {
        error = send_keyboard_target(0.0F);
        if (error == ESP_OK) {
            if (desk.moving) {
                (void)od2_desk_service_handle(&(od2_command_t){
                    .type   = OD2_CMD_DESK_STOP,
                    .source = OD2_SOURCE_HAND_CONTROLLER,
                });
            }
            abandon_gear_after_replacement(OD2_CMD_KEYBOARD_POSITION);
        }
    } else {
        error = send_gear_desk_target(target_height_mm);
        if (error == ESP_OK) {
            if (keyboard.moving) {
                (void)od2_keyboard_stop_motion();
            }
            abandon_gear_after_replacement(OD2_CMD_DESK_HEIGHT);
        }
    }
    if (error != ESP_OK) {
        return error;
    }
    clear_gear_motion_state();
    s_gear_motion.keyboard_target_mm            = keyboard_target_mm;
    s_gear_motion.keyboard_extend_required      = retract_required && keyboard_target_mm > 0.0F;
    s_gear_motion.desk_started                  = !retract_required;
    s_gear_motion.keyboard_velocity.sampled_ms  = keyboard.position_sampled_ms;
    s_gear_motion.keyboard_velocity.position_mm = keyboard.position_mm;
    s_gear_motion.desk_velocity.sampled_ms      = desk.sampled_ms;
    s_gear_motion.desk_velocity.position_mm     = (float)desk.height_mm;
    s_gear_target                               = gear;
    s_gear_follow_owns_keyboard                 = false;
    enter_gear_phase(retract_required ? GEAR_KEYBOARD_FIRST : GEAR_DESK_MOVE);
    APP_LOGI(
        TAG,
        "Gear height decision target_mm=%u current_mm=%ld delta_mm=%ld threshold_mm=%u retract=%u "
        "keyboard_target_mm=%.2f",
        (unsigned)target_height_mm, (long)desk.height_mm, (long)height_difference_mm, (unsigned)height_delta_mm,
        (unsigned)retract_required, (double)keyboard_target_mm);
    return ESP_OK;
}

/* 推进档位联动阶段，在末端预测窗口内提前启动下一轴并用真实反馈确认完成。 */
static void tick_gear(void)
{
    if (s_gear_phase == GEAR_IDLE || s_gear_phase == GEAR_COMPLETE || s_gear_phase == GEAR_FAULT) {
        return;
    }
    const uint32_t          now_ms   = (uint32_t)(esp_timer_get_time() / 1000);
    od2_desk_snapshot_t     desk     = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    (void)od2_keyboard_snapshot(&keyboard);
    const uint16_t target_height_mm = s_gear_height_mm[s_gear_target - 1U];
    if (!s_gear_follow_owns_keyboard) {
        track_gear_velocity(&s_gear_motion.keyboard_velocity, keyboard.position_sampled_ms, keyboard.position_mm);
        track_gear_velocity(&s_gear_motion.desk_velocity, desk.sampled_ms, (float)desk.height_mm);
    }
    const bool keyboard_at_zero   = keyboard_reached_target(&keyboard, 0.0F);
    const bool keyboard_at_target = keyboard_reached_target(&keyboard, s_gear_motion.keyboard_target_mm);
    const bool desk_at_target     = s_gear_motion.desk_started && !desk.moving && desk.height_valid &&
                                abs(desk.height_mm - (int32_t)target_height_mm) <= 3;
    if (desk_at_target) {
        s_gear_motion.desk_finished = true;
    }
    bool phase_reached = false;
    if (s_gear_follow_owns_keyboard) {
        phase_reached = desk_at_target;
    } else if (s_gear_phase == GEAR_KEYBOARD_FIRST) {
        phase_reached = keyboard_at_zero;
    } else if (s_gear_phase == GEAR_DESK_MOVE) {
        phase_reached = desk_at_target && !s_gear_motion.keyboard_extend_required;
    } else if (s_gear_phase == GEAR_KEYBOARD_LAST) {
        phase_reached = desk_at_target && keyboard_at_target;
    }
    if (desk.moving || (!s_gear_follow_owns_keyboard && keyboard.moving)) {
        s_gear_stall_since_ms = 0U;
    } else if (s_gear_stall_since_ms == 0U && now_ms - s_gear_phase_started_ms >= 200U) {
        s_gear_stall_since_ms = now_ms;
    }
    const bool stalled = !phase_reached && s_gear_stall_since_ms != 0U &&
                         now_ms - s_gear_stall_since_ms >= CONTROL_GEAR_STALL_CONFIRM_MS;
    const bool timed_out = s_gear_operation.active && now_ms - s_gear_operation.started_ms >= CONTROL_GEAR_TIMEOUT_MS;
    const bool keyboard_fault   = !s_gear_follow_owns_keyboard && (keyboard.fault || keyboard.outer_limit_reached);
    const bool keyboard_blocked = !s_gear_follow_owns_keyboard && keyboard.motion_failure != OD2_KEYBOARD_MOTION_OK;
    if (timed_out || keyboard_fault || keyboard_blocked || (desk.error_valid && desk.error_code != 0U) || stalled) {
        esp_err_t failure  = ESP_FAIL;
        uint32_t  os_error = OD2_ERROR_DESK_FAULT;
        if (!s_gear_follow_owns_keyboard && keyboard.outer_limit_reached) {
            os_error = OD2_ERROR_KEYBOARD_OUTER_STALL;
        } else if (!s_gear_follow_owns_keyboard && keyboard.fault) {
            os_error = OD2_ERROR_KEYBOARD_FAULT;
        } else if (keyboard_blocked) {
            os_error = keyboard.motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED ? OD2_ERROR_KEYBOARD_OUTER_STALL
                                                                                    : OD2_ERROR_POSITION_NOT_REACHED;
            APP_LOGW(
                TAG, "Gear keyboard motion failure: reason=%u os_error=0x%04lX", (unsigned int)keyboard.motion_failure,
                (unsigned long)os_error);
        } else if (timed_out) {
            failure  = ESP_ERR_TIMEOUT;
            os_error = OD2_ERROR_TIMEOUT;
        } else if (stalled) {
            os_error = OD2_ERROR_POSITION_NOT_REACHED;
        }
        fail_gear_sequence(failure, os_error);
        return;
    }
    if (s_gear_follow_owns_keyboard) {
        if (s_gear_phase == GEAR_DESK_MOVE && desk_at_target) {
            enter_gear_phase(GEAR_COMPLETE);
        }
    } else if (s_gear_phase == GEAR_KEYBOARD_FIRST) {
        const float    keyboard_remaining_mm = fmaxf(keyboard.position_mm, 0.0F);
        const uint32_t keyboard_remaining_ms =
            estimate_gear_time_to_target_ms(&s_gear_motion.keyboard_velocity, keyboard_remaining_mm, now_ms);
        const bool keyboard_near_zero =
            keyboard_remaining_mm <= 2.0F || keyboard_remaining_ms <= CONTROL_GEAR_OVERLAP_LEAD_MS;
        if (!s_gear_motion.desk_started && keyboard_near_zero) {
            if (send_gear_desk_target(target_height_mm) != ESP_OK) {
                fail_gear_sequence(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
                return;
            }
            s_gear_motion.desk_started = true;
            APP_LOGI(
                TAG, "Gear desk overlap started keyboard_mm=%.2f keyboard_eta_ms=%lu", (double)keyboard.position_mm,
                (unsigned long)keyboard_remaining_ms);
        }
        if (keyboard_at_zero) {
            if (!s_gear_motion.desk_started) {
                if (send_gear_desk_target(target_height_mm) != ESP_OK) {
                    fail_gear_sequence(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
                    return;
                }
                s_gear_motion.desk_started = true;
            }
            if (s_gear_motion.keyboard_extend_required && s_gear_motion.desk_finished) {
                if (send_keyboard_target(s_gear_motion.keyboard_target_mm) != ESP_OK) {
                    fail_gear_sequence(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
                    return;
                }
                s_gear_motion.keyboard_extend_started = true;
                enter_gear_phase(GEAR_KEYBOARD_LAST);
            } else {
                enter_gear_phase(GEAR_DESK_MOVE);
            }
        } else if (!s_gear_motion.desk_started && !keyboard.moving && now_ms - s_gear_phase_started_ms >= 1000U) {
            if (send_keyboard_target(0.0F) != ESP_OK) {
                fail_gear_sequence(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
                return;
            }
            s_gear_phase_started_ms = now_ms;
        }
    } else if (s_gear_phase == GEAR_DESK_MOVE) {
        const float    desk_remaining_mm = fabsf((float)target_height_mm - (float)desk.height_mm);
        const uint32_t desk_remaining_ms =
            estimate_gear_time_to_target_ms(&s_gear_motion.desk_velocity, desk_remaining_mm, now_ms);
        const bool desk_near_target = desk_remaining_mm <= 3.0F || desk_remaining_ms <= CONTROL_GEAR_OVERLAP_LEAD_MS;
        if (s_gear_motion.keyboard_extend_required && !s_gear_motion.keyboard_extend_started &&
            (desk_at_target || desk_near_target)) {
            if (send_keyboard_target(s_gear_motion.keyboard_target_mm) != ESP_OK) {
                fail_gear_sequence(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
                return;
            }
            s_gear_motion.keyboard_extend_started = true;
            APP_LOGI(
                TAG, "Gear keyboard extension overlap started desk_mm=%ld target_mm=%.2f desk_eta_ms=%lu",
                (long)desk.height_mm, (double)s_gear_motion.keyboard_target_mm, (unsigned long)desk_remaining_ms);
            enter_gear_phase(GEAR_KEYBOARD_LAST);
        } else if (desk_at_target && !s_gear_motion.keyboard_extend_required) {
            enter_gear_phase(GEAR_COMPLETE);
        }
    } else if (s_gear_phase == GEAR_KEYBOARD_LAST && desk_at_target && keyboard_at_target) {
        enter_gear_phase(GEAR_COMPLETE);
    }
    if (s_gear_phase == GEAR_COMPLETE) {
        finish_operation(&s_gear_operation, ESP_OK, OD2_ERROR_NONE);
        APP_LOGI(TAG, "Gear completed index=%u", (unsigned)s_gear_target);
        s_gear_follow_owns_keyboard = false;
        clear_gear_motion_state();
        enter_gear_phase(GEAR_IDLE);
    }
}

/* 停止当前档位流程，避免人工操作与后台联动争抢键盘驱动。 */
static void cancel_gear_sequence(void)
{
    finish_operation(&s_gear_operation, ESP_OK, OD2_ERROR_CANCELED_BY_STOP);
    if (s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT) {
        if (!s_gear_follow_owns_keyboard) {
            (void)od2_keyboard_handle(&(od2_command_t){
                .type   = OD2_CMD_KEYBOARD_STOP,
                .source = OD2_SOURCE_HAND_CONTROLLER,
            });
        }
        const od2_command_t stop = {
            .type   = OD2_CMD_DESK_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };
        (void)od2_desk_service_handle(&stop);
        APP_LOGW(TAG, "Gear sequence cancelled by manual command");
    }
    s_gear_follow_owns_keyboard = false;
    clear_gear_motion_state();
    enter_gear_phase(GEAR_IDLE);
}

/* 新命令受理后清理旧档位，只停止没有被新命令接管的轴。 */
static void abandon_gear_after_replacement(od2_command_type_t replacement)
{
    if (s_gear_phase == GEAR_IDLE || s_gear_phase == GEAR_COMPLETE || s_gear_phase == GEAR_FAULT) {
        return;
    }
    const bool canceled_by_stop = replacement == OD2_CMD_DESK_STOP || replacement == OD2_CMD_DESK_EMERGENCY_STOP ||
                                  replacement == OD2_CMD_KEYBOARD_STOP ||
                                  replacement == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
    finish_operation(&s_gear_operation, ESP_OK, canceled_by_stop ? OD2_ERROR_CANCELED_BY_STOP : OD2_ERROR_SUPERSEDED);
    const bool keyboard_owned = replacement == OD2_CMD_KEYBOARD_POSITION || replacement == OD2_CMD_KEYBOARD_HOME ||
                                replacement == OD2_CMD_KEYBOARD_STOP || replacement == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
    const bool desk_owned =
        is_desk_motion(replacement) || replacement == OD2_CMD_DESK_STOP || replacement == OD2_CMD_DESK_EMERGENCY_STOP;
    if (!keyboard_owned && !s_gear_follow_owns_keyboard) {
        (void)od2_keyboard_stop_motion();
    }
    if (!desk_owned) {
        const od2_command_t stop = {
            .type   = OD2_CMD_DESK_STOP,
            .source = OD2_SOURCE_HAND_CONTROLLER,
        };

        (void)od2_desk_service_handle(&stop);
    }
    s_gear_follow_owns_keyboard = false;
    clear_gear_motion_state();
    s_gear_stall_since_ms = 0U;
    enter_gear_phase(GEAR_IDLE);
}

/* 判断命令是否属于桌面运动入口。 */
static bool is_desk_motion(od2_command_type_t type)
{
    return type == OD2_CMD_DESK_UP || type == OD2_CMD_DESK_DOWN || type == OD2_CMD_DESK_HEIGHT ||
           type == OD2_CMD_DESK_MEMORY_RUN;
}

/* 判断命令是否属于桌面模块处理范围。 */
static bool is_desk_command(od2_command_type_t type)
{
    return type >= OD2_CMD_DESK_UP && type <= OD2_CMD_DESK_OBSTACLE_RETRACT;
}

/* 判断命令是否会抢占档位流程或待执行桌面动作。 */
static bool is_manual_motion(od2_command_type_t type)
{
    return is_desk_motion(type) || type == OD2_CMD_DESK_STOP || type == OD2_CMD_DESK_EMERGENCY_STOP ||
           type == OD2_CMD_KEYBOARD_POSITION || type == OD2_CMD_KEYBOARD_HOME || type == OD2_CMD_KEYBOARD_STOP ||
           type == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
}

/* 取消当前活动档位，并把最近终态档位的延迟取消按幂等成功处理。 */
static esp_err_t cancel_gear_request(const char *action_id)
{
    if (action_id == NULL || action_id[0] == '\0') {
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id != NULL ? action_id : "");
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_gear_operation.active) {
        /* 同一最近终态动作的延迟取消返回成功，避免客户端保留已停止目标。 */
        if (s_gear_operation.result != OD2_GEAR_ACTION_IDLE && strcmp(action_id, s_gear_operation.action_id) == 0) {
            APP_LOGI(
                TAG, "Gear cancel already satisfied request_id=%s status=%u", action_id,
                (unsigned)s_gear_operation.result);
            return ESP_OK;
        }
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id);
        return ESP_ERR_INVALID_STATE;
    }
    if (strcmp(action_id, s_gear_operation.action_id) != 0) {
        APP_LOGW(TAG, "Gear cancel ignored request_id=%s", action_id);
        return ESP_ERR_INVALID_STATE;
    }
    cancel_gear_sequence();
    return ESP_OK;
}

/* 转发桌面动作；通用升降联动已删除。 */
static esp_err_t execute_desk_command(const od2_command_t *command)
{
    return od2_desk_service_handle(command);
}

/* 处理持续随动模式命令。 */
static esp_err_t execute_follow_command(const od2_command_t *command)
{
    if (command->type == OD2_CMD_FOLLOW_SET) {
        if (!command->bool_value) {
            cancel_follow_cycle();
        }
        const esp_err_t error = set_follow_flags(command->bool_value);
        if (error == ESP_OK && command->bool_value) {
            abandon_gear_after_replacement(OD2_CMD_FOLLOW_SET);
        }
        APP_LOGI(
            TAG, "Follow mode changed enabled=%u request_id=%lu", (unsigned)command->bool_value,
            (unsigned long)command->request_id);
        return error;
    }
    return ESP_ERR_INVALID_ARG;
}

/* 判断命令是否改变跟随控制输出。 */
static bool is_follow_command(od2_command_type_t type)
{
    return type == OD2_CMD_FOLLOW_SET;
}

/* 分发命令到对应应用状态机。 */
static esp_err_t dispatch_command(const od2_command_t *command)
{
    if (is_desk_command(command->type)) {
        return execute_desk_command(command);
    }
    if (is_follow_command(command->type)) {
        return execute_follow_command(command);
    }
    if (command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE) {
        if (command->int_value < 0 || command->int_value > UINT8_MAX) {
            return ESP_ERR_INVALID_ARG;
        }
        return od2_follow_service_set_safe_distance((uint8_t)command->int_value);
    }
    if (command->type == OD2_CMD_FOLLOW_HEIGHT_DELTA) {
        if (command->int_value < (int32_t)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
            command->int_value > (int32_t)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
            return ESP_ERR_INVALID_ARG;
        }
        return od2_follow_service_set_height_delta((uint16_t)command->int_value);
    }
    /* 压力膜档位由保护组件自行换算偏差并写入 NVS，不进入应用参数表。 */
    /* 压力膜空载校准由保护组件在控制任务上下文推进，基准只在内存中生效。 */
    if (command->type == OD2_CMD_PRESSURE_CALIBRATE_A) {
        return od2_pressure_guard_calibrate(0U);
    }
    if (command->type == OD2_CMD_PRESSURE_CALIBRATE_B) {
        return od2_pressure_guard_calibrate(1U);
    }
    if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        return start_gear((uint8_t)command->int_value);
    }
    if (command->type == OD2_CMD_DESK_GEAR_CANCEL) {
        return cancel_gear_request(command->request_text);
    }
    switch (command->type) {
    case OD2_CMD_KEYBOARD_POSITION:
    case OD2_CMD_KEYBOARD_SPEED:
    case OD2_CMD_KEYBOARD_STOP:
    case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
    case OD2_CMD_KEYBOARD_HOME:
    case OD2_CMD_KEYBOARD_ACCELERATION:
    case OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
    case OD2_CMD_KEYBOARD_STALL_LEVEL:
    case OD2_CMD_KEYBOARD_CLEAR_FAULT:
        return od2_keyboard_handle(command);
    default:
        return ESP_ERR_NOT_SUPPORTED;
    }
}

/* 执行命令并完成状态变化、持久化、广播和统一回执。 */
static bool execute_command(const od2_command_t *command, bool publish)
{
    if (command == NULL) {
        return false;
    }
    control_command_history_entry_t *history = prv_find_command_history(command);
    if (history != NULL) {
        if (history->fingerprint != prv_command_fingerprint(command)) {
            if (publish) {
                publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_COMMAND_ID_CONFLICT);
            }
            APP_LOGW(
                TAG, "Command rejected: request id reused with different payload type=%u", (unsigned)command->type);
            return false;
        }
        if (publish) {
            publish_result(command, history->error, history->os_error);
        }
        APP_LOGI(TAG, "Duplicate command returned from history type=%u", (unsigned)command->type);
        return false;
    }
    if (command->request_text[0] != '\0') {
        prv_record_command_history(command, ESP_OK, OD2_ERROR_NONE);
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (command->type != OD2_CMD_STATE_QUERY && od2_keyboard_is_homing()) {
        if (publish) {
            publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_HOMING_IN_PROGRESS);
        }
        APP_LOGW(TAG, "Command rejected during homing calibration type=%u", (unsigned)command->type);
        return false;
    }
    const bool same_keyboard_speed =
        command->type == OD2_CMD_KEYBOARD_SPEED && command->int_value == (int32_t)s_app_stored.keyboard_speed_rpm;
    const bool same_follow_safe_distance = command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE &&
                                           command->int_value == (int32_t)s_app_stored.keyboard_follow_safe_distance_mm;
    const bool same_follow_height_delta = command->type == OD2_CMD_FOLLOW_HEIGHT_DELTA &&
                                          command->int_value == (int32_t)s_app_stored.keyboard_follow_height_delta_mm;
    const bool same_desk_speed = command->type == OD2_CMD_DESK_SPEED_LIMIT && s_app_stored.desk_speed_limit_valid &&
                                 command->int_value == (int32_t)s_app_stored.desk_speed_limit;
    const bool same_desk_run_speed = command->type == OD2_CMD_DESK_RUN_SPEED && s_app_stored.desk_run_speed_valid &&
                                     command->int_value == (int32_t)s_app_stored.desk_run_speed;
    if (same_keyboard_speed || same_follow_safe_distance || same_follow_height_delta || same_desk_speed ||
        same_desk_run_speed) {
        if (publish) {
            publish_result(command, ESP_OK, OD2_ERROR_NONE);
        }
        APP_LOGI(TAG, "Duplicate setting ignored type=%u value=%ld", (unsigned)command->type, (long)command->int_value);
        return false;
    }
    if (is_reserved_gear_command(command)) {
        control_operation_t noop = { 0 };
        begin_operation(&noop, command, now_ms);
        finish_operation(&noop, ESP_OK, OD2_ERROR_NONE);
        if (publish) {
            publish_result(command, ESP_OK, OD2_ERROR_NONE);
        }
        APP_LOGD(TAG, "Gear 4 reserved no-op");
        return false;
    }
    /* 压力膜保护进行中拒绝新的运动命令；停止命令放行并请求取消回升。 */
    if (od2_pressure_guard_blocks_command(command)) {
        if (publish) {
            publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_PRESSURE_PROTECTION);
        }
        APP_LOGW(TAG, "Command blocked by pressure protection type=%u", (unsigned)command->type);
        return false;
    }
    const bool is_guarded_motion = is_desk_motion(command->type) || command->type == OD2_CMD_DESK_GEAR_RUN ||
                                   command->type == OD2_CMD_KEYBOARD_POSITION || command->type == OD2_CMD_KEYBOARD_HOME;
    if (is_guarded_motion && !desk_motion_ready()) {
        if (publish) {
            publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_BUSY);
        }
        return false;
    }
    /* 桌面服务首次可受理时记录一次就绪日志，便于核对显示与按键同步。 */
    if (is_desk_motion(command->type) && !s_motion_ready_logged) {
        s_motion_ready_logged = true;
        APP_LOGI(TAG, "Desk motion input ready");
    }
    if (command->type == OD2_CMD_KEYBOARD_POSITION || command->type == OD2_CMD_KEYBOARD_HOME) {
        od2_keyboard_snapshot_t keyboard = { 0 };

        (void)od2_keyboard_snapshot(&keyboard);
        if (!keyboard.online || keyboard.homing_failed) {
            if (publish) {
                publish_result(
                    command, ESP_ERR_INVALID_STATE,
                    keyboard.homing_failed ? OD2_ERROR_KEYBOARD_FAULT : OD2_ERROR_KEYBOARD_NOT_HOMED);
            }
            return false;
        }
        if (command->type == OD2_CMD_KEYBOARD_POSITION && !keyboard.origin_valid) {
            if (publish) {
                publish_result(command, ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_NOT_HOMED);
            }
            return false;
        }
    }
    if (command->type == OD2_CMD_PRESSURE_LEVEL || command->type == OD2_CMD_DESK_GEAR_SAVE) {
        od2_persist_request_t request = { .type = command->type };
        esp_err_t             error   = command->type == OD2_CMD_PRESSURE_LEVEL
                                            ? od2_pressure_guard_prepare_level((uint8_t)command->int_value, &request.value)
                                            : prepare_gear((uint8_t)command->int_value, &request);
        if (error == ESP_OK && persistence_.online && od2_persist_jobs_submit(&request)) {
            persistence_.pending  = true;
            persistence_.prewrite = true;
            persistence_.publish  = publish;
            persistence_.command  = *command;
        } else {
            after_dispatch(
                (control_step_t){ .command = command, .now_ms = now_ms }, publish,
                error == ESP_OK ? ESP_ERR_INVALID_STATE : error);
        }
        return false;
    }
    const esp_err_t error = dispatch_command(command);
    after_dispatch((control_step_t){ .command = command, .now_ms = now_ms }, publish, error);
    return error == ESP_OK;
}

/** 完成设备侧受理后保留 A 的 ACK 时点；档位保存、压力等级的调用点在 durable completion 之后。 */
static void after_dispatch(control_step_t step, bool publish, esp_err_t error)
{
    const od2_command_t *command  = step.command;
    const uint32_t       now_ms   = step.now_ms;
    uint32_t             os_error = error == ESP_OK ? OD2_ERROR_NONE : OD2_ERROR_UNSUPPORTED;
    if (is_follow_command(command->type) && error != ESP_OK) {
        os_error = OD2_ERROR_BUSY;
    }
    if (publish) {
        /* 校验和异步提交完成后立即回执，后续接管、状态刷新和持久化不占用受理时延。 */
        publish_result(command, error, os_error);
    }
    if (error != ESP_OK) {
        APP_LOGW(TAG, "Command rejected type=%u error=%s", (unsigned)command->type, esp_err_to_name(error));
        if (!publish) {
            control_operation_t failed = { 0 };
            begin_operation(&failed, command, now_ms);
            finish_operation(&failed, error, os_error);
        }
        return;
    }
    if (is_manual_motion(command->type)) {
        const bool keyboard_owned = command->type == OD2_CMD_KEYBOARD_POSITION ||
                                    command->type == OD2_CMD_KEYBOARD_HOME || command->type == OD2_CMD_KEYBOARD_STOP ||
                                    command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP;
        const bool cancels_automatic_cycle = command->type == OD2_CMD_DESK_EMERGENCY_STOP || keyboard_owned;

        abandon_gear_after_replacement(command->type);
        if (cancels_automatic_cycle) {
            abandon_follow_after_replacement(command->type);
            s_follow_resume_after_ms = now_ms + CONTROL_FOLLOW_RESUME_DELAY_MS;
        }
    }
    const uint32_t finish_error =
        (command->type == OD2_CMD_DESK_STOP || command->type == OD2_CMD_DESK_EMERGENCY_STOP ||
         command->type == OD2_CMD_KEYBOARD_STOP || command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP)
            ? OD2_ERROR_CANCELED_BY_STOP
            : OD2_ERROR_SUPERSEDED;
    if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        finish_operation(&s_desk_operation, ESP_OK, OD2_ERROR_SUPERSEDED);
        finish_operation(&s_keyboard_operation, ESP_OK, OD2_ERROR_SUPERSEDED);
    }
    if (is_tracked_desk_command(command->type) || command->type == OD2_CMD_DESK_STOP ||
        command->type == OD2_CMD_DESK_EMERGENCY_STOP) {
        finish_operation(&s_desk_operation, ESP_OK, finish_error);
    }
    if (is_tracked_keyboard_command(command->type) || command->type == OD2_CMD_KEYBOARD_STOP ||
        command->type == OD2_CMD_KEYBOARD_EMERGENCY_STOP) {
        finish_operation(&s_keyboard_operation, ESP_OK, finish_error);
    }
    bool scalar = true;
    if (command->type == OD2_CMD_KEYBOARD_SPEED) {
        s_app_stored.keyboard_speed_rpm = (uint16_t)command->int_value;
    } else if (command->type == OD2_CMD_FOLLOW_SAFE_DISTANCE) {
        s_app_stored.keyboard_follow_safe_distance_mm = (uint8_t)command->int_value;
    } else if (command->type == OD2_CMD_FOLLOW_HEIGHT_DELTA) {
        s_app_stored.keyboard_follow_height_delta_mm = (uint16_t)command->int_value;
    } else if (command->type == OD2_CMD_DESK_SPEED_LIMIT) {
        s_app_stored.desk_speed_limit       = (uint8_t)command->int_value;
        s_app_stored.desk_speed_limit_valid = true;
    } else if (command->type == OD2_CMD_DESK_RUN_SPEED) {
        s_app_stored.desk_run_speed       = (uint8_t)command->int_value;
        s_app_stored.desk_run_speed_valid = true;
    } else {
        scalar = false;
    }
    if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        APP_LOGI(
            TAG, "Gear run accepted source=%u gear=%u request_id=%lu", (unsigned)command->source,
            (unsigned)command->int_value, (unsigned long)command->request_id);
        if (command->source != OD2_SOURCE_BLE_MESH) {
            const od2_mesh_gear_event_t gear_event = { .gear = (uint8_t)command->int_value };
            (void)od2_exchange_gear(&gear_event);
        }
    }
    if (scalar) {
        const od2_persist_request_t request = { .type = command->type, .value = (uint16_t)command->int_value };
        if (persistence_.online && od2_persist_jobs_submit(&request)) {
            persistence_.pending  = true;
            persistence_.prewrite = false;
            persistence_.command  = *command;
            return;
        }
        error = ESP_ERR_INVALID_STATE;
    }
    finish_effects(step, error, os_error);
}

/** 单写者消费实际结果；后台不会操作运动、保护或客户端 ACK。 */
static void finish_effects(control_step_t step, esp_err_t error, uint32_t os_error)
{
    const od2_command_t *command           = step.command;
    const uint32_t       now_ms            = step.now_ms;
    const uint32_t       state_change_mask = prv_state_change_mask(command->type);
    refresh_control_snapshot();
    if (state_change_mask != 0U) {
        publish_state_changed(state_change_mask);
    }
    if (error != ESP_OK) {
        APP_LOGW(TAG, "Command rejected type=%u error=%s", (unsigned)command->type, esp_err_to_name(error));
        prv_record_command_history(command, error, os_error);
        control_operation_t failed = { 0 };
        begin_operation(&failed, command, now_ms);
        finish_operation(&failed, error, os_error);
        return;
    }
    if (command->type == OD2_CMD_DESK_GEAR_SAVE && command->source == OD2_SOURCE_HAND_CONTROLLER) {
        note_hand_gear_save((uint8_t)command->int_value);
    }
    od2_desk_snapshot_t pressure_desk = { 0 };
    (void)od2_desk_service_snapshot(&pressure_desk);
    od2_pressure_guard_note_motion(command, &pressure_desk);
    if (is_tracked_desk_command(command->type)) {
        begin_operation(&s_desk_operation, command, now_ms);
    } else if (is_tracked_keyboard_command(command->type)) {
        begin_operation(&s_keyboard_operation, command, now_ms);
        if (command->type == OD2_CMD_KEYBOARD_HOME) {
            s_keyboard_operation.target_mm = 0.0F;
        } else {
            s_keyboard_operation.target_mm = fminf(command->float_value, od2_keyboard_command_max_mm());
        }
    } else if (command->type == OD2_CMD_DESK_GEAR_RUN) {
        begin_operation(&s_gear_operation, command, now_ms);
    } else if (command->type == OD2_CMD_FOLLOW_SET && command->bool_value) {
        /* 先发布受理结果，再等待本轮完成，不能立即成功并丢失原请求标识。 */
        finish_operation(&s_follow_operation, ESP_OK, OD2_ERROR_SUPERSEDED);
        begin_operation(&s_follow_operation, command, now_ms);
        APP_LOGI(TAG, "Follow request retained request_id=%lu", (unsigned long)command->request_id);
    } else {
        control_operation_t immediate = { 0 };
        begin_operation(&immediate, command, now_ms);
        finish_operation(&immediate, ESP_OK, OD2_ERROR_NONE);
    }
}

/* 判断控制层当前没有档位或已受理动作，供压力膜候选窗口使用。 */
static bool pressure_controls_are_idle(void)
{
    const bool gear_active = s_gear_phase != GEAR_IDLE && s_gear_phase != GEAR_COMPLETE && s_gear_phase != GEAR_FAULT;

    return !gear_active && !s_gear_operation.active && !s_desk_operation.active && !s_keyboard_operation.active;
}

/* 压力膜保护接管时取消旧运动、档位和当前随动周期，但不关闭随动模式开关。 */
static void takeover_by_pressure_protection(const od2_pressure_guard_action_t *action, uint32_t now_ms)
{
    /* 急停桌面或原生回退都会终止当前桌面动作，需结束其操作记录。 */
    if (action->stop_desk || action->retract_desk) {
        finish_operation(&s_desk_operation, ESP_OK, OD2_ERROR_CANCELED_BY_STOP);
    }
    finish_operation(&s_keyboard_operation, ESP_OK, OD2_ERROR_CANCELED_BY_STOP);
    cancel_gear_sequence();
    /* 压力保护只取消当前随动周期并重置基准，跟随模式保持开启，仅用户主动操作才关闭。 */
    cancel_follow_cycle();
    APP_LOGW(
        TAG, "Pressure protection takeover stop_desk=%u retract_desk=%u follow_enabled=%u at %lu ms",
        (unsigned)action->stop_desk, (unsigned)action->retract_desk, (unsigned)prv_is_follow_enabled(),
        (unsigned long)now_ms);
}

/* 将压力膜保护组件本拍动作转换为桌面和小桌板服务的直接调用。 */
static void apply_pressure_action(const od2_pressure_guard_action_t *action)
{
    if (action->stop_desk) {
        const od2_command_t stop = {
            .type   = OD2_CMD_DESK_EMERGENCY_STOP,
            .source = OD2_SOURCE_UNKNOWN,
        };

        (void)od2_desk_service_handle(&stop);
    }
    if (action->stop_keyboard) {
        (void)od2_keyboard_emergency_stop();
    }
    if (action->retract_desk) {
        const od2_command_t retract = {
            .type   = OD2_CMD_DESK_OBSTACLE_RETRACT,
            .source = OD2_SOURCE_UNKNOWN,
        };

        (void)od2_desk_service_handle(&retract);
    }
}

/* 仅随动周期进行时临时关闭压力膜保护，桌面停止且随动周期结束后再恢复，短按微调不关闭。 */
static void prv_sync_pressure_protection(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    od2_follow_status_t follow              = { 0 };
    const bool          follow_status_valid = od2_follow_service_get_status(&follow);
    /* 只有桌高变化触发随动周期后才关闭，未触发随动的桌面运动全程保持压力膜防撞。 */
    const bool follow_active = follow_status_valid && follow.follow_enabled && follow.cycle_active;
    bool       suppressed    = s_pressure_protection_suppressed;

    if (!suppressed) {
        suppressed = follow_active;
    } else if (!desk->moving && !(follow_status_valid && follow.cycle_active)) {
        /* 桌面已停且随动周期已结束，恢复越限保护并重新累计连续确认采样。 */
        suppressed = false;
    }
    if (suppressed == s_pressure_protection_suppressed) {
        return;
    }
    s_pressure_protection_suppressed = suppressed;
    od2_pressure_guard_set_protection_enabled(!suppressed);
    APP_LOGI(
        TAG, "Pressure protection switch suppressed=%u follow_enabled=%u cycle=%u desk_moving=%u at %lu ms",
        (unsigned)suppressed, (unsigned)(follow_status_valid && follow.follow_enabled),
        (unsigned)(follow_status_valid && follow.cycle_active), (unsigned)desk->moving, (unsigned long)now_ms);
}

/** 取走唯一完成结果，事务令牌未回收前不消费新的普通命令。 */
static void service_persistence(void)
{
    od2_persist_request_t request;
    esp_err_t             error;
    if (!persistence_.pending || !od2_persist_jobs_take(&request, &error)) {
        return;
    }
    persistence_.pending = false;
    const uint32_t now   = (uint32_t)(esp_timer_get_time() / 1000);
    if (persistence_.prewrite) {
        if (error == ESP_OK && request.type == OD2_CMD_DESK_GEAR_SAVE) {
            memcpy(s_gear_height_mm, request.heights, sizeof(request.heights));
            memcpy(s_gear_keyboard_mm, request.positions, sizeof(request.positions));
            APP_LOGI(TAG, "Gear persisted gear=%u", (unsigned)persistence_.command.int_value);
        } else if (error == ESP_OK && request.type == OD2_CMD_PRESSURE_LEVEL) {
            od2_pressure_guard_apply_saved_level(request.value);
        }
        after_dispatch(
            (control_step_t){ .command = &persistence_.command, .now_ms = now }, persistence_.publish, error);
    } else {
        finish_effects((control_step_t){ .command = &persistence_.command, .now_ms = now }, error, OD2_ERROR_NONE);
    }
}

/** 持久化等待期间只让停机超车；不跨越停机重放旧运动，未被受理的停机不会误取消旧请求。 */
static void service_input(void)
{
    if (persistence_.pending) {
        od2_command_t stop;
        if (od2_exchange_take_stop(&stop)) {
            const bool dispatched = execute_command(&stop, true);
            od2_exchange_finish_stop(dispatched);
        } else {
            vTaskDelay(pdMS_TO_TICKS(CONTROL_TICK_MS));
        }
        return;
    }
    od2_delivery_t delivery;
    if (od2_exchange_take_command(&delivery, CONTROL_TICK_MS)) {
        if (delivery.canceled && prv_find_command_history(&delivery.command) == NULL) {
            publish_result(&delivery.command, ESP_ERR_INVALID_STATE, OD2_ERROR_CANCELED_BY_STOP);
        } else {
            (void)execute_command(&delivery.command, true);
        }
    }
}

/* 控制任务消费命令、推进状态机和联动反馈。 */
static void control_task(void *context)
{
    (void)context;
    uint32_t last_resource_ms = 0U;
    while (s_started || persistence_.pending) {
        bool locked;
        if (od2_exchange_take_hand_lock(&locked)) {
            s_hand_child_lock = locked;
            refresh_control_snapshot();
        }
        service_persistence();
        if (s_started) {
            service_input();
        } else {
            vTaskDelay(1);
        }
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        od2_desk_service_tick(now_ms);
        od2_keyboard_tick(now_ms);
        od2_desk_snapshot_t     desk     = { 0 };
        od2_keyboard_snapshot_t keyboard = { 0 };
        (void)od2_desk_service_snapshot(&desk);
        (void)od2_keyboard_snapshot(&keyboard);
        /* 非随动外伸用 TOF 近障保护，命中后停车并上报受阻，不锁存外端结构极限。 */
        prv_guard_tof_outward(&keyboard, now_ms);
        /* 随动周期进行期间临时关闭压力膜越限保护，避免受力变化误触发遇阻回退。 */
        prv_sync_pressure_protection(&desk, now_ms);
        /* 压力膜每 20 ms 采样一次，并在越限时要求急停或回升。 */
        const od2_pressure_guard_view_t pressure_view = {
            .desk          = &desk,
            .keyboard      = &keyboard,
            .controls_idle = pressure_controls_are_idle(),
            .now_ms        = now_ms,
        };
        od2_pressure_guard_action_t pressure_action = { 0 };
        od2_pressure_guard_tick(&pressure_view, &pressure_action);
        if (pressure_action.takeover) {
            takeover_by_pressure_protection(&pressure_action, now_ms);
        }
        apply_pressure_action(&pressure_action);
        const bool pressure_active = pressure_action.active;
        service_desk_operation(now_ms, &desk);
        service_keyboard_operation(now_ms, &keyboard);
        const bool                       keyboard_manual_active  = s_keyboard_operation.active;
        const od2_follow_schedule_mode_t follow_schedule         = od2_follow_service_schedule_mode();
        const bool                       follow_resumed          = (int32_t)(now_ms - s_follow_resume_after_ms) >= 0;
        const bool                       immediate_follow_update = od2_follow_service_has_immediate_update();
        const bool desk_sample_changed = desk.height_valid && desk.sampled_ms != s_last_follow_desk_sample_ms;
        const bool follow_heartbeat_due =
            follow_schedule == OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE &&
            (s_last_follow_heartbeat_ms == 0U || now_ms - s_last_follow_heartbeat_ms >= CONTROL_FOLLOW_HEARTBEAT_MS);
        const bool active_follow_due =
            follow_schedule == OD2_FOLLOW_SCHEDULE_ACTIVE &&
            (s_last_follow_service_ms == 0U || now_ms - s_last_follow_service_ms >= OD2_FOLLOW_ACTIVE_TICK_MS);
        /* 压力膜保护接管期间暂停随动调度，避免与急停和回升竞争。 */
        const bool service_follow = follow_schedule != OD2_FOLLOW_SCHEDULE_OFF && !keyboard_manual_active &&
                                    !pressure_active && follow_resumed &&
                                    (immediate_follow_update ||
                                     (follow_schedule == OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE && desk_sample_changed) ||
                                     follow_heartbeat_due || active_follow_due);
        if (service_follow) {
            refresh_follow_tof_snapshot();
            s_last_follow_desk_sample_ms = desk.sampled_ms;
            s_last_follow_service_ms     = now_ms;
            s_last_follow_heartbeat_ms   = now_ms;
            od2_follow_service_update(&desk, &keyboard, now_ms);
        } else if (follow_schedule == OD2_FOLLOW_SCHEDULE_OFF) {
            s_last_follow_heartbeat_ms = 0U;
        }
        /* 取消路径与正常调度均经过同一终态消费入口。 */
        prv_service_follow_outcome();
        /* 保护事务进行中不推进档位，避免与急停竞争。 */
        if (!pressure_active) {
            tick_gear();
        }
        if (last_resource_ms == 0U || now_ms - last_resource_ms >= 30000U) {
            last_resource_ms = now_ms;
            APP_LOGD(
                TAG, "Resource heap=%lu min_heap=%lu stack_hwm=%u",
                (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)uxTaskGetStackHighWaterMark(NULL));
        }
    }
    s_thread_exited = true;
    vTaskSuspend(NULL);
}

esp_err_t od2_control_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    memset(s_command_history, 0, sizeof(s_command_history));
    s_command_history_next = 0U;
    (void)od2_app_stored_load(&s_app_stored);
    const esp_err_t pressure_error = od2_pressure_guard_start();
    if (pressure_error != ESP_OK) {
        APP_LOGW(TAG, "Pressure guard start failed: %s", esp_err_to_name(pressure_error));
    }
    (void)od2_follow_service_set_safe_distance(s_app_stored.keyboard_follow_safe_distance_mm);
    (void)od2_follow_service_set_height_delta(s_app_stored.keyboard_follow_height_delta_mm);
    memcpy(s_gear_height_mm, s_app_stored.gear_height_mm, sizeof(s_gear_height_mm));
    for (size_t index = 0U; index < OD2_GEAR_COUNT; ++index) {
        s_gear_keyboard_mm[index] = (float)s_app_stored.gear_keyboard_tenth_mm[index] / 10.0F;
    }
    s_hand_child_lock = false;
    refresh_control_snapshot();
    const od2_command_t speed_command = {
        .type      = OD2_CMD_KEYBOARD_SPEED,
        .source    = OD2_SOURCE_UNKNOWN,
        .int_value = s_app_stored.keyboard_speed_rpm,
    };
    (void)od2_keyboard_handle(&speed_command);
    if (s_app_stored.desk_speed_limit_valid) {
        const od2_command_t limit_command = {
            .type      = OD2_CMD_DESK_SPEED_LIMIT,
            .source    = OD2_SOURCE_UNKNOWN,
            .int_value = s_app_stored.desk_speed_limit,
        };
        (void)od2_desk_service_handle(&limit_command);
    }
    if (s_app_stored.desk_run_speed_valid) {
        const od2_command_t run_command = {
            .type      = OD2_CMD_DESK_RUN_SPEED,
            .source    = OD2_SOURCE_UNKNOWN,
            .int_value = s_app_stored.desk_run_speed,
        };
        (void)od2_desk_service_handle(&run_command);
    }
    persistence_.online  = od2_persist_jobs_start();
    persistence_.pending = false;
    od2_exchange_open(OD2_ENDPOINT_CONTROL, true);
    s_thread_exited                  = false;
    s_started                        = true;
    s_motion_ready_logged            = false;
    s_pressure_protection_suppressed = false;
    /* 复位非随动 TOF 避障历史和触发锁存，重复启动不继承旧状态。 */
    s_tof_obstacle_triggered = false;
    prv_reset_tof_distance_history();
    s_last_follow_heartbeat_ms        = 0U;
    s_last_follow_service_ms          = 0U;
    s_last_follow_desk_sample_ms      = 0U;
    s_follow_resume_after_ms          = 0U;
    s_follow_operation                = (control_operation_t){ 0 };
    od2_follow_status_t follow_status = { 0 };
    if (od2_follow_service_get_status(&follow_status)) {
        s_follow_completion_sequence = follow_status.completion_sequence;
    }
    APP_LOGI(TAG, "Follow outcome tracking started sequence=%lu", (unsigned long)s_follow_completion_sequence);
    s_task = xTaskCreateStatic(
        control_task, "od2_control", CONTROL_TASK_STACK_BYTES / sizeof(StackType_t), NULL, CONTROL_TASK_PRIORITY,
        s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        if (persistence_.online) {
            od2_persist_jobs_stop();
        }
        od2_exchange_open(OD2_ENDPOINT_CONTROL, false);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_control_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    od2_exchange_open(OD2_ENDPOINT_CONTROL, false);
    while (!s_thread_exited || eTaskGetState(s_task) != eSuspended) {
        vTaskDelay(1);
    }
    if (persistence_.online) {
        od2_persist_jobs_stop();
        persistence_.online = false;
    }
    vTaskDelete(s_task);
    s_task = NULL;
    od2_pressure_guard_stop();
    s_pressure_protection_suppressed = false;
    /* 停止控制组件时清除非随动 TOF 避障状态，避免下次启动误用旧样本。 */
    s_tof_obstacle_triggered = false;
    prv_reset_tof_distance_history();
    /* 任务退出后取消随动并结束未完成请求，防止重复启动继承旧请求。 */
    cancel_follow_cycle();
    od2_exchange_open(OD2_ENDPOINT_CONTROL, false);
    APP_LOGI(TAG, "Follow outcome tracking stopped");
}

bool od2_control_snapshot(od2_control_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_control_snapshot_lock);
    *snapshot = s_control_snapshot;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    return true;
}

bool od2_control_get_hand_gear_save(uint8_t *gear, uint32_t *sequence)
{
    if (gear == NULL || sequence == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_control_snapshot_lock);
    *gear     = s_last_hand_saved_gear;
    *sequence = s_hand_gear_save_sequence;
    portEXIT_CRITICAL(&s_control_snapshot_lock);
    return true;
}
