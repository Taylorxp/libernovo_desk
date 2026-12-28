/**
 * @file keyboard_service.c
 * @brief 实现小桌板驱动注册、回零、目标运动、外端锁存和统一状态机。
 */
#include "keyboard_service.h"
#include "osal_api.h"

#include "app_log.h"
#include <math.h>

enum {
    KEYBOARD_STARTUP_GUARD_MS = 0U,
};

typedef enum keyboard_app_state {
    KEYBOARD_APP_STOPPED = 0,
    KEYBOARD_APP_WAIT_READY,
    KEYBOARD_APP_HOMING,
    KEYBOARD_APP_HOME_CANCELED,
    KEYBOARD_APP_READY,
    KEYBOARD_APP_MOVING,
    KEYBOARD_APP_OUTER_LIMIT,
    KEYBOARD_APP_FAULT,
    KEYBOARD_APP_MANUAL_LIMIT_RECOVERY,
} keyboard_app_state_t;

static const char *const TAG = "keyboard_app";
/** @brief 小桌板业务运动、回零准入和取消状态；Control 单写。 */
typedef struct keyboard_motion_context {
    keyboard_app_state_t state;
    uint32_t             last_home_request_ms;
    uint32_t             startup_guard_until_ms;
    bool                 manual_limit_recovery_required;
    bool                 auto_home_suspended;
    bool                 homing_canceled; /**< 停止后禁止自动重启回零。 */
} keyboard_motion_context_t;

static keyboard_motion_context_t keyboard_motion_;
/** @brief 小桌板只读反馈投影与原快照锁。 */
typedef struct keyboard_view_context {
    keyboard_service_snapshot_t snapshot;
    osal_critical_t             snapshot_lock;
} keyboard_view_context_t;

static keyboard_view_context_t keyboard_view_ = {
    .snapshot_lock = OSAL_CRITICAL_INITIALIZER,
};
/** @brief 小桌板设备能力绑定与启动状态。 */
typedef struct keyboard_lifecycle_context {
    const keyboard_service_driver_t *driver;
    bool                             started;
} keyboard_lifecycle_context_t;

static keyboard_lifecycle_context_t keyboard_lifecycle_;

/* 用当前应用状态补齐正交公共事实，避免调用方从单一故障或运动枚举反推。 */
static void prv_fill_public_state(keyboard_service_snapshot_t *snapshot)
{
    snapshot->position_valid =
        snapshot->origin_valid && isfinite(snapshot->position_mm) && snapshot->position_mm >= 0.0F;
    if (keyboard_motion_.state == KEYBOARD_APP_WAIT_READY || keyboard_motion_.state == KEYBOARD_APP_HOMING) {
        snapshot->motion_phase = APP_KEYBOARD_MOTION_HOMING;
    } else if (snapshot->moving) {
        snapshot->motion_phase = APP_KEYBOARD_MOTION_MOVING;
    } else {
        snapshot->motion_phase = APP_KEYBOARD_MOTION_STOPPED;
    }
    if (snapshot->homing_failed) {
        snapshot->health = APP_KEYBOARD_HEALTH_HOMING_FAILED;
    } else if (snapshot->fault || snapshot->fault_latched) {
        snapshot->health = APP_KEYBOARD_HEALTH_HARDWARE_FAULT;
    } else {
        snapshot->health = APP_KEYBOARD_HEALTH_NONE;
    }
}

/* 读取驱动快照并推进应用状态机。 */
static void refresh_snapshot(uint32_t now_ms)
{
    (void)now_ms;
    keyboard_service_snapshot_t next = { 0 };
    if (keyboard_lifecycle_.driver == NULL ||
        !keyboard_lifecycle_.driver->ops->get_snapshot(keyboard_lifecycle_.driver->context, &next)) {
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        keyboard_view_.snapshot.online = false;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        return;
    }
    if (next.outer_limit_reached) {
        /* 外端锁存期间保留驱动真实位置和目标，手动推拉时上位机可持续刷新。 */
        if (keyboard_motion_.state != KEYBOARD_APP_OUTER_LIMIT) {
            APP_LOGW(
                TAG, "Keyboard outer limit active: position_mm=%.3f target_mm=%.3f", (double)next.position_mm,
                (double)next.target_mm);
        }
        keyboard_motion_.state = KEYBOARD_APP_OUTER_LIMIT;
        next.state             = APP_KEYBOARD_OUTER_LIMIT;
        prv_fill_public_state(&next);
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        keyboard_view_.snapshot = next;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        return;
    }
    if (next.fault) {
        if (next.homing_failed && !next.origin_valid) {
            /* 失能等待和限位恢复由驱动独占处理，应用不再自动清故障或重发 HOME。 */
            if (keyboard_motion_.state != KEYBOARD_APP_MANUAL_LIMIT_RECOVERY) {
                APP_LOGW(TAG, "Homing failed; driver disabled until mechanical origin recovery completes");
            }
            keyboard_motion_.state                          = KEYBOARD_APP_MANUAL_LIMIT_RECOVERY;
            keyboard_motion_.manual_limit_recovery_required = true;
        } else {
            keyboard_motion_.state = KEYBOARD_APP_FAULT;
        }
        prv_fill_public_state(&next);
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        keyboard_view_.snapshot = next;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        return;
    }
    if (next.origin_valid && next.idle_mode_verified && keyboard_motion_.manual_limit_recovery_required) {
        /* 只有设备完成机械原点及静止工作模式确认，才解除人工限位恢复门禁。 */
        keyboard_motion_.manual_limit_recovery_required = false;
        APP_LOGI(TAG, "Keyboard mechanical origin recovery completed; idle mode verified");
    }
    if (keyboard_motion_.state == KEYBOARD_APP_MANUAL_LIMIT_RECOVERY) {
        if (next.origin_valid && next.idle_mode_verified && !next.moving) {
            keyboard_motion_.state = KEYBOARD_APP_READY;
        }
        prv_fill_public_state(&next);
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        keyboard_view_.snapshot = next;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        return;
    }
    if (keyboard_motion_.homing_canceled && !next.origin_valid) {
        keyboard_motion_.state = KEYBOARD_APP_HOME_CANCELED;
        prv_fill_public_state(&next);
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        keyboard_view_.snapshot = next;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        return;
    }
    if (keyboard_motion_.homing_canceled && next.origin_valid && next.idle_mode_verified && !next.moving) {
        keyboard_motion_.homing_canceled = false;
        keyboard_motion_.state           = KEYBOARD_APP_READY;
    }
    if (keyboard_motion_.state == KEYBOARD_APP_FAULT) {
        keyboard_motion_.state = next.origin_valid ? KEYBOARD_APP_READY : KEYBOARD_APP_HOMING;
    }
    if (keyboard_motion_.state == KEYBOARD_APP_OUTER_LIMIT) {
        /* 驱动锁存解除后恢复正常状态，避免状态滞留在外端极限。 */
        keyboard_motion_.state = next.moving ? KEYBOARD_APP_MOVING : KEYBOARD_APP_READY;
        APP_LOGI(TAG, "Keyboard outer limit state cleared: moving=%u", (unsigned int)next.moving);
    }
    if (!next.origin_valid && keyboard_motion_.state != KEYBOARD_APP_HOMING &&
        keyboard_motion_.state != KEYBOARD_APP_WAIT_READY) {
        keyboard_motion_.state = KEYBOARD_APP_HOMING;
    }
    if ((keyboard_motion_.state == KEYBOARD_APP_HOMING || keyboard_motion_.state == KEYBOARD_APP_WAIT_READY) &&
        next.origin_valid && !next.moving) {
        keyboard_motion_.state = KEYBOARD_APP_READY;
    } else if (keyboard_motion_.state == KEYBOARD_APP_MOVING && !next.moving) {
        keyboard_motion_.state = KEYBOARD_APP_READY;
    } else if (keyboard_motion_.state == KEYBOARD_APP_READY && next.moving) {
        keyboard_motion_.state = KEYBOARD_APP_MOVING;
    }
    prv_fill_public_state(&next);
    osal_critical_enter(&keyboard_view_.snapshot_lock);
    keyboard_view_.snapshot = next;
    osal_critical_exit(&keyboard_view_.snapshot_lock);
}

/* 判断上电回零校准是否正在进行；等待驱动就绪也属于校准窗口。 */
bool keyboard_service_is_homing(void)
{
    return keyboard_lifecycle_.started &&
           (keyboard_motion_.state == KEYBOARD_APP_WAIT_READY || keyboard_motion_.state == KEYBOARD_APP_HOMING);
}

app_status_t keyboard_service_start(const keyboard_service_driver_t *driver)
{
    if (keyboard_lifecycle_.started) {
        return APP_OK;
    }
    if (driver == NULL || driver->ops == NULL || driver->ops->start == NULL || driver->ops->stop == NULL ||
        driver->ops->set_target_um == NULL || driver->ops->stop_motion == NULL || driver->ops->get_snapshot == NULL ||
        driver->command_max_mm <= 0.0F || driver->structural_max_mm < driver->command_max_mm) {
        return APP_ERR_INVALID_ARG;
    }
    keyboard_lifecycle_.driver     = driver;
    const app_status_t start_error = keyboard_lifecycle_.driver->ops->start(keyboard_lifecycle_.driver->context);
    if (start_error != APP_OK) {
        APP_LOGE(TAG, "Registered keyboard driver start failed: %s", app_status_name(start_error));
        keyboard_lifecycle_.driver = NULL;
        return start_error;
    }
    osal_critical_enter(&keyboard_view_.snapshot_lock);
    keyboard_view_.snapshot = (keyboard_service_snapshot_t){ .position_mm = -1.0F };
    osal_critical_exit(&keyboard_view_.snapshot_lock);
    keyboard_motion_.state                          = KEYBOARD_APP_WAIT_READY;
    keyboard_motion_.manual_limit_recovery_required = false;
    keyboard_motion_.startup_guard_until_ms =
        (uint32_t)(osal_ticks_to_ms(osal_tick_count())) + KEYBOARD_STARTUP_GUARD_MS;
    keyboard_motion_.auto_home_suspended = false;
    keyboard_motion_.homing_canceled     = false;
    keyboard_lifecycle_.started          = true;
    return APP_OK;
}

void keyboard_service_stop(void)
{
    if (!keyboard_lifecycle_.started) {
        return;
    }
    if (keyboard_lifecycle_.driver != NULL) {
        if (keyboard_lifecycle_.driver->ops->emergency_stop != NULL) {
            (void)keyboard_lifecycle_.driver->ops->emergency_stop(keyboard_lifecycle_.driver->context);
        }
        keyboard_lifecycle_.driver->ops->stop(keyboard_lifecycle_.driver->context);
    }
    osal_critical_enter(&keyboard_view_.snapshot_lock);
    keyboard_view_.snapshot.online = false;
    keyboard_view_.snapshot.moving = false;
    osal_critical_exit(&keyboard_view_.snapshot_lock);
    keyboard_motion_.homing_canceled                = false;
    keyboard_lifecycle_.started                     = false;
    keyboard_motion_.state                          = KEYBOARD_APP_STOPPED;
    keyboard_motion_.manual_limit_recovery_required = false;
    keyboard_lifecycle_.driver                      = NULL;
}

app_status_t keyboard_service_handle(const app_command_t *command)
{
    if (command == NULL || !keyboard_lifecycle_.started) {
        return APP_ERR_INVALID_STATE;
    }
    if (keyboard_service_is_homing() && !app_command_is_stop(command)) {
        APP_LOGW(TAG, "Keyboard command rejected: homing calibration in progress type=%u", (unsigned int)command->type);
        return APP_ERR_INVALID_STATE;
    }
    if (keyboard_motion_.manual_limit_recovery_required &&
        (command->type == APP_CMD_KEYBOARD_HOME || command->type == APP_CMD_KEYBOARD_POSITION ||
         command->type == APP_CMD_KEYBOARD_CLEAR_FAULT)) {
        APP_LOGW(TAG, "Keyboard command rejected: manual limit recovery required");
        return APP_ERR_INVALID_STATE;
    }
    switch (command->type) {
    case APP_CMD_KEYBOARD_STOP:
        return keyboard_service_stop_motion();
    case APP_CMD_KEYBOARD_EMERGENCY_STOP:
        return keyboard_service_emergency_stop();
    case APP_CMD_KEYBOARD_HOME:
        keyboard_motion_.last_home_request_ms = (uint32_t)(osal_ticks_to_ms(osal_tick_count()));
        {
            const app_status_t error = keyboard_lifecycle_.driver->ops->home != NULL
                                           ? keyboard_lifecycle_.driver->ops->home(keyboard_lifecycle_.driver->context)
                                           : APP_ERR_NOT_SUPPORTED;
            if (error == APP_OK) {
                keyboard_motion_.homing_canceled = false;
                keyboard_motion_.state           = KEYBOARD_APP_HOMING;
            }
            return error;
        }
    case APP_CMD_KEYBOARD_POSITION: {
        keyboard_service_snapshot_t current = { 0 };
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        current = keyboard_view_.snapshot;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        if (!current.origin_valid) {
            APP_LOGW(TAG, "Keyboard position rejected: origin not valid");
            return APP_ERR_INVALID_STATE;
        }
        if (keyboard_motion_.state == KEYBOARD_APP_MOVING && fabsf(current.target_mm - command->float_value) <= 0.01F) {
            APP_LOGI(TAG, "Keyboard position already active target_mm=%.3f", (double)command->float_value);
            return APP_OK;
        }
        /* 外端锁存期间的新位置命令允许任意方向，驱动受理后解除锁存重新控制。 */
        if (keyboard_motion_.state == KEYBOARD_APP_OUTER_LIMIT) {
            APP_LOGI(
                TAG, "Keyboard position accepted while outer limit active: target_mm=%.3f",
                (double)command->float_value);
        }
    }
        {
            const float maximum_mm = keyboard_service_command_max_mm();
            if (maximum_mm <= 0.0F) {
                return APP_ERR_INVALID_STATE;
            }
            const app_status_t error = keyboard_service_set_target_mm(fminf(command->float_value, maximum_mm));
            return error;
        }
    case APP_CMD_KEYBOARD_SPEED:
        if (command->int_value < 1 || command->int_value > (int32_t)APP_KEYBOARD_MAX_SPEED_RPM) {
            return APP_ERR_INVALID_ARG;
        }
        return keyboard_lifecycle_.driver->ops->set_speed_rpm != NULL
                   ? keyboard_lifecycle_.driver->ops->set_speed_rpm(
                         keyboard_lifecycle_.driver->context, (uint16_t)command->int_value)
                   : APP_ERR_NOT_SUPPORTED;
    case APP_CMD_KEYBOARD_ACCELERATION:
        if (command->int_value < 0 || command->int_value > (int32_t)APP_KEYBOARD_MAX_ACCELERATION_MS_PER_RPM) {
            return APP_ERR_INVALID_ARG;
        }
        {
            keyboard_service_snapshot_t current = { 0 };

            (void)keyboard_service_snapshot(&current);
            if (current.acceleration_ms_per_rpm == (uint8_t)command->int_value) {
                return APP_OK;
            }
        }
        return keyboard_lifecycle_.driver->ops->set_acceleration_ms_per_rpm != NULL
                   ? keyboard_lifecycle_.driver->ops->set_acceleration_ms_per_rpm(
                         keyboard_lifecycle_.driver->context, (uint8_t)command->int_value)
                   : APP_ERR_NOT_SUPPORTED;
    case APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
        if (command->int_value < (int32_t)APP_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MIN_RAW ||
            command->int_value > (int32_t)APP_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MAX_RAW) {
            return APP_ERR_INVALID_ARG;
        }
        {
            keyboard_service_snapshot_t current = { 0 };

            (void)keyboard_service_snapshot(&current);
            if (current.speed_loop_stall_bus_current_raw == (uint16_t)command->int_value) {
                return APP_OK;
            }
        }
        return keyboard_lifecycle_.driver->ops->set_speed_loop_stall_bus_current_raw != NULL
                   ? keyboard_lifecycle_.driver->ops->set_speed_loop_stall_bus_current_raw(
                         keyboard_lifecycle_.driver->context, (uint16_t)command->int_value)
                   : APP_ERR_NOT_SUPPORTED;
    case APP_CMD_KEYBOARD_STALL_LEVEL: {
        /* 档位只换算为母线电流遇阻阈值，复用既有 raw 阈值驱动接口与 NVS 持久化。 */
        if (command->int_value < (int32_t)APP_KEYBOARD_STALL_LEVEL_MIN ||
            command->int_value > (int32_t)APP_KEYBOARD_STALL_LEVEL_MAX) {
            return APP_ERR_INVALID_ARG;
        }
        const uint8_t  level     = (uint8_t)command->int_value;
        const uint16_t level_raw = keyboard_service_stall_level_raw(level);
        if (level_raw == 0U || keyboard_lifecycle_.driver->ops->set_speed_loop_stall_bus_current_raw == NULL) {
            return APP_ERR_NOT_SUPPORTED;
        }
        {
            keyboard_service_snapshot_t current = { 0 };

            (void)keyboard_service_snapshot(&current);
            if (current.speed_loop_stall_bus_current_raw == level_raw) {
                return APP_OK;
            }
        }
        const app_status_t level_error = keyboard_lifecycle_.driver->ops->set_speed_loop_stall_bus_current_raw(
            keyboard_lifecycle_.driver->context, level_raw);
        APP_LOGI(
            TAG, "Keyboard stall level applied: level=%u current_raw=%u result=%s", (unsigned int)level,
            (unsigned int)level_raw, app_status_name(level_error));
        return level_error;
    }
    case APP_CMD_KEYBOARD_CLEAR_FAULT:
        return keyboard_service_clear_fault();
    default:
        return APP_ERR_NOT_SUPPORTED;
    }
}

void keyboard_service_tick(uint32_t now_ms)
{
    if (!keyboard_lifecycle_.started) {
        return;
    }
    refresh_snapshot(now_ms);
    /* 原点未建立前持续请求回零，单次驱动拒绝不会锁死启动流程。 */
    if (!keyboard_motion_.auto_home_suspended && !keyboard_motion_.homing_canceled &&
        (keyboard_motion_.state == KEYBOARD_APP_WAIT_READY || keyboard_motion_.state == KEYBOARD_APP_HOMING) &&
        (int32_t)(now_ms - keyboard_motion_.startup_guard_until_ms) >= 0 &&
        now_ms - keyboard_motion_.last_home_request_ms >= 1000U) {
        keyboard_service_snapshot_t current = { 0 };
        osal_critical_enter(&keyboard_view_.snapshot_lock);
        current = keyboard_view_.snapshot;
        osal_critical_exit(&keyboard_view_.snapshot_lock);
        if (current.online && !current.fault && !current.origin_valid) {
            keyboard_motion_.last_home_request_ms = now_ms;
            if (keyboard_lifecycle_.driver->ops->home != NULL) {
                const app_status_t error = keyboard_lifecycle_.driver->ops->home(keyboard_lifecycle_.driver->context);
                if (error == APP_OK) {
                    keyboard_motion_.state = KEYBOARD_APP_HOMING;
                } else {
                    APP_LOGW(TAG, "Startup homing request rejected: %s", app_status_name(error));
                }
            }
        }
    }
}

/** @brief 控制所有者在维护期间保留反馈，但禁止自动发起回零。 */
void keyboard_service_suspend_auto_home(bool suspend)
{
    keyboard_motion_.auto_home_suspended = suspend;
}

bool keyboard_service_snapshot(keyboard_service_snapshot_t *snapshot)
{
    if (snapshot == NULL || !keyboard_lifecycle_.started) {
        return false;
    }
    osal_critical_enter(&keyboard_view_.snapshot_lock);
    *snapshot = keyboard_view_.snapshot;
    osal_critical_exit(&keyboard_view_.snapshot_lock);
    return true;
}

bool keyboard_service_is_ready(void)
{
    keyboard_service_snapshot_t current = { 0 };
    osal_critical_enter(&keyboard_view_.snapshot_lock);
    current = keyboard_view_.snapshot;
    osal_critical_exit(&keyboard_view_.snapshot_lock);
    return keyboard_lifecycle_.started && current.origin_valid &&
           (keyboard_motion_.state == KEYBOARD_APP_READY || keyboard_motion_.state == KEYBOARD_APP_MOVING ||
            keyboard_motion_.state == KEYBOARD_APP_OUTER_LIMIT);
}

const char *keyboard_service_driver_identifier(void)
{
    return keyboard_lifecycle_.driver != NULL ? keyboard_lifecycle_.driver->identifier : "";
}

float keyboard_service_command_max_mm(void)
{
    return keyboard_lifecycle_.driver != NULL ? keyboard_lifecycle_.driver->command_max_mm : 0.0F;
}

float keyboard_service_structural_max_mm(void)
{
    return keyboard_lifecycle_.driver != NULL ? keyboard_lifecycle_.driver->structural_max_mm : 0.0F;
}

app_status_t keyboard_service_set_target_mm(float target_mm)
{
    if (keyboard_motion_.homing_canceled || keyboard_service_is_homing() || keyboard_lifecycle_.driver == NULL ||
        keyboard_lifecycle_.driver->ops->set_target_um == NULL || target_mm < 0.0F ||
        keyboard_motion_.manual_limit_recovery_required) {
        return APP_ERR_INVALID_STATE;
    }
    const float        clamped_mm = fminf(target_mm, keyboard_lifecycle_.driver->command_max_mm);
    const app_status_t error      = keyboard_lifecycle_.driver->ops->set_target_um(
        keyboard_lifecycle_.driver->context, (int32_t)(clamped_mm * 1000.0F));
    if (error == APP_OK) {
        keyboard_motion_.state = KEYBOARD_APP_MOVING;
    }
    return error;
}

/* 随动请求使用驱动注册接口，正常行程限制与具体驱动型号无关。 */
app_status_t keyboard_service_set_motion(const keyboard_service_motion_request_t *request)
{
    if (!keyboard_lifecycle_.started || keyboard_motion_.homing_canceled || keyboard_service_is_homing() ||
        keyboard_lifecycle_.driver == NULL || keyboard_lifecycle_.driver->ops->set_motion == NULL ||
        keyboard_motion_.manual_limit_recovery_required) {
        return APP_ERR_INVALID_STATE;
    }
    if (request == NULL || request->cycle_id == 0U || request->target_um < 0 ||
        request->target_um > (int32_t)(keyboard_lifecycle_.driver->command_max_mm * 1000.0F) ||
        request->settle_ms == 0U) {
        APP_LOGW(TAG, "Follow motion rejected: invalid request");
        return APP_ERR_INVALID_ARG;
    }
    const app_status_t error =
        keyboard_lifecycle_.driver->ops->set_motion(keyboard_lifecycle_.driver->context, request);
    if (error == APP_OK) {
        keyboard_motion_.state = KEYBOARD_APP_MOVING;
    }
    return error;
}

/** @brief 停止提交成功后锁住自动回零；不伪造物理停止反馈。 */
static app_status_t request_motion_stop(bool emergency)
{
    if (!keyboard_lifecycle_.started || keyboard_lifecycle_.driver == NULL)
        return APP_ERR_INVALID_STATE;
    const bool         homing = keyboard_service_is_homing();
    const app_status_t error =
        emergency && keyboard_lifecycle_.driver->ops->emergency_stop != NULL
            ? keyboard_lifecycle_.driver->ops->emergency_stop(keyboard_lifecycle_.driver->context)
            : keyboard_lifecycle_.driver->ops->stop_motion(keyboard_lifecycle_.driver->context);
    if (homing && error == APP_OK) {
        keyboard_motion_.homing_canceled = true;
        keyboard_motion_.state           = KEYBOARD_APP_HOME_CANCELED;
    }
    return error;
}

app_status_t keyboard_service_stop_motion(void)
{
    return request_motion_stop(false);
}

app_status_t keyboard_service_emergency_stop(void)
{
    return request_motion_stop(true);
}

app_status_t keyboard_service_clear_fault(void)
{
    if (keyboard_service_is_homing() || keyboard_lifecycle_.driver == NULL) {
        return APP_ERR_INVALID_STATE;
    }
    return keyboard_lifecycle_.driver->ops->clear_fault != NULL
               ? keyboard_lifecycle_.driver->ops->clear_fault(keyboard_lifecycle_.driver->context)
               : APP_ERR_NOT_SUPPORTED;
}
