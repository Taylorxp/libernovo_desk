/**
 * @file od2_keyboard.c
 * @brief 实现小桌板驱动注册、回零、目标运动、外端锁存和统一状态机。
 */
#include "od2_keyboard.h"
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
    KEYBOARD_APP_READY,
    KEYBOARD_APP_MOVING,
    KEYBOARD_APP_OUTER_LIMIT,
    KEYBOARD_APP_FAULT,
    KEYBOARD_APP_MANUAL_LIMIT_RECOVERY,
} keyboard_app_state_t;

static const char                  *TAG = "keyboard_app";
static keyboard_app_state_t         s_state;
static od2_keyboard_snapshot_t      s_snapshot;
static const od2_keyboard_driver_t *s_driver;
static uint32_t                     s_last_home_request_ms;
static uint32_t                     s_startup_guard_until_ms;
static bool                         s_manual_limit_recovery_required;
static bool                         s_started;
static osal_critical_t              s_snapshot_lock = OSAL_CRITICAL_INITIALIZER;

/* 用当前应用状态补齐正交公共事实，避免调用方从单一故障或运动枚举反推。 */
static void prv_fill_public_state(od2_keyboard_snapshot_t *snapshot)
{
    snapshot->position_valid =
        snapshot->origin_valid && isfinite(snapshot->position_mm) && snapshot->position_mm >= 0.0F;
    if (s_state == KEYBOARD_APP_WAIT_READY || s_state == KEYBOARD_APP_HOMING) {
        snapshot->motion_phase = OD2_KEYBOARD_MOTION_HOMING;
    } else if (snapshot->moving) {
        snapshot->motion_phase = OD2_KEYBOARD_MOTION_MOVING;
    } else {
        snapshot->motion_phase = OD2_KEYBOARD_MOTION_STOPPED;
    }
    if (snapshot->homing_failed) {
        snapshot->health = OD2_KEYBOARD_HEALTH_HOMING_FAILED;
    } else if (snapshot->fault || snapshot->fault_latched) {
        snapshot->health = OD2_KEYBOARD_HEALTH_HARDWARE_FAULT;
    } else {
        snapshot->health = OD2_KEYBOARD_HEALTH_NONE;
    }
}

/* 读取驱动快照并推进应用状态机。 */
static void refresh_snapshot(uint32_t now_ms)
{
    (void)now_ms;
    od2_keyboard_snapshot_t next = { 0 };
    if (s_driver == NULL || !s_driver->ops->get_snapshot(s_driver->context, &next)) {
        osal_critical_enter(&s_snapshot_lock);
        s_snapshot.online = false;
        osal_critical_exit(&s_snapshot_lock);
        return;
    }
    if (next.outer_limit_reached) {
        /* 外端锁存期间保留驱动真实位置和目标，手动推拉时上位机可持续刷新。 */
        if (s_state != KEYBOARD_APP_OUTER_LIMIT) {
            APP_LOGW(
                TAG, "Keyboard outer limit active: position_mm=%.3f target_mm=%.3f", (double)next.position_mm,
                (double)next.target_mm);
        }
        s_state    = KEYBOARD_APP_OUTER_LIMIT;
        next.state = OD2_KEYBOARD_OUTER_LIMIT;
        prv_fill_public_state(&next);
        osal_critical_enter(&s_snapshot_lock);
        s_snapshot = next;
        osal_critical_exit(&s_snapshot_lock);
        return;
    }
    if (next.fault) {
        if (next.homing_failed && !next.origin_valid) {
            /* 失能等待和限位恢复由驱动独占处理，应用不再自动清故障或重发 HOME。 */
            if (s_state != KEYBOARD_APP_MANUAL_LIMIT_RECOVERY) {
                APP_LOGW(TAG, "Homing failed; driver disabled until GPIO41 recovery completes");
            }
            s_state                          = KEYBOARD_APP_MANUAL_LIMIT_RECOVERY;
            s_manual_limit_recovery_required = true;
        } else {
            s_state = KEYBOARD_APP_FAULT;
        }
        prv_fill_public_state(&next);
        osal_critical_enter(&s_snapshot_lock);
        s_snapshot = next;
        osal_critical_exit(&s_snapshot_lock);
        return;
    }
    if (next.origin_valid && next.current_loop_active && s_manual_limit_recovery_required) {
        /* 只有驱动完成机械原点及电流环确认，才解除人工限位恢复门禁。 */
        s_manual_limit_recovery_required = false;
        APP_LOGI(TAG, "Keyboard GPIO41 recovery completed; bidirectional assist ready");
    }
    if (s_state == KEYBOARD_APP_MANUAL_LIMIT_RECOVERY) {
        if (next.origin_valid && next.current_loop_active && !next.moving) {
            s_state = KEYBOARD_APP_READY;
        }
        prv_fill_public_state(&next);
        osal_critical_enter(&s_snapshot_lock);
        s_snapshot = next;
        osal_critical_exit(&s_snapshot_lock);
        return;
    }
    if (s_state == KEYBOARD_APP_FAULT) {
        s_state = next.origin_valid ? KEYBOARD_APP_READY : KEYBOARD_APP_HOMING;
    }
    if (s_state == KEYBOARD_APP_OUTER_LIMIT) {
        /* 驱动锁存解除后恢复正常状态，避免状态滞留在外端极限。 */
        s_state = next.moving ? KEYBOARD_APP_MOVING : KEYBOARD_APP_READY;
        APP_LOGI(TAG, "Keyboard outer limit state cleared: moving=%u", (unsigned int)next.moving);
    }
    if (!next.origin_valid && s_state != KEYBOARD_APP_HOMING && s_state != KEYBOARD_APP_WAIT_READY) {
        s_state = KEYBOARD_APP_HOMING;
    }
    if ((s_state == KEYBOARD_APP_HOMING || s_state == KEYBOARD_APP_WAIT_READY) && next.origin_valid && !next.moving) {
        s_state = KEYBOARD_APP_READY;
    } else if (s_state == KEYBOARD_APP_MOVING && !next.moving) {
        s_state = KEYBOARD_APP_READY;
    } else if (s_state == KEYBOARD_APP_READY && next.moving) {
        s_state = KEYBOARD_APP_MOVING;
    }
    prv_fill_public_state(&next);
    osal_critical_enter(&s_snapshot_lock);
    s_snapshot = next;
    osal_critical_exit(&s_snapshot_lock);
}

/* 判断上电回零校准是否正在进行；等待驱动就绪也属于校准窗口。 */
bool od2_keyboard_is_homing(void)
{
    return s_started && (s_state == KEYBOARD_APP_WAIT_READY || s_state == KEYBOARD_APP_HOMING);
}

od2_status_t od2_keyboard_start(const od2_keyboard_driver_t *driver)
{
    if (s_started) {
        return OD2_OK;
    }
    if (driver == NULL || driver->ops == NULL || driver->ops->start == NULL || driver->ops->stop == NULL ||
        driver->ops->set_target_um == NULL || driver->ops->stop_motion == NULL || driver->ops->get_snapshot == NULL ||
        driver->command_max_mm <= 0.0F || driver->structural_max_mm < driver->command_max_mm) {
        return OD2_ERR_INVALID_ARG;
    }
    s_driver                       = driver;
    const od2_status_t start_error = s_driver->ops->start(s_driver->context);
    if (start_error != OD2_OK) {
        APP_LOGE(TAG, "Registered keyboard driver start failed: %s", od2_status_name(start_error));
        s_driver = NULL;
        return start_error;
    }
    osal_critical_enter(&s_snapshot_lock);
    s_snapshot = (od2_keyboard_snapshot_t){ .position_mm = -1.0F };
    osal_critical_exit(&s_snapshot_lock);
    s_state                          = KEYBOARD_APP_WAIT_READY;
    s_manual_limit_recovery_required = false;
    s_startup_guard_until_ms         = (uint32_t)(osal_ticks_to_ms(osal_tick_count())) + KEYBOARD_STARTUP_GUARD_MS;
    s_started                        = true;
    return OD2_OK;
}

void od2_keyboard_stop(void)
{
    if (!s_started) {
        return;
    }
    if (s_driver != NULL) {
        if (s_driver->ops->emergency_stop != NULL) {
            (void)s_driver->ops->emergency_stop(s_driver->context);
        }
        s_driver->ops->stop(s_driver->context);
    }
    osal_critical_enter(&s_snapshot_lock);
    s_snapshot.online = false;
    s_snapshot.moving = false;
    osal_critical_exit(&s_snapshot_lock);
    s_started                        = false;
    s_state                          = KEYBOARD_APP_STOPPED;
    s_manual_limit_recovery_required = false;
    s_driver                         = NULL;
}

od2_status_t od2_keyboard_handle(const od2_command_t *command)
{
    if (command == NULL || !s_started) {
        return OD2_ERR_INVALID_STATE;
    }
    if (od2_keyboard_is_homing()) {
        APP_LOGW(TAG, "Keyboard command rejected: homing calibration in progress type=%u", (unsigned int)command->type);
        return OD2_ERR_INVALID_STATE;
    }
    if (s_manual_limit_recovery_required &&
        (command->type == OD2_CMD_KEYBOARD_HOME || command->type == OD2_CMD_KEYBOARD_POSITION ||
         command->type == OD2_CMD_KEYBOARD_CLEAR_FAULT)) {
        APP_LOGW(TAG, "Keyboard command rejected: manual limit recovery required");
        return OD2_ERR_INVALID_STATE;
    }
    switch (command->type) {
    case OD2_CMD_KEYBOARD_STOP:
        return od2_keyboard_stop_motion();
    case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
        return od2_keyboard_emergency_stop();
    case OD2_CMD_KEYBOARD_HOME:
        s_last_home_request_ms = (uint32_t)(osal_ticks_to_ms(osal_tick_count()));
        {
            const od2_status_t error =
                s_driver->ops->home != NULL ? s_driver->ops->home(s_driver->context) : OD2_ERR_NOT_SUPPORTED;
            if (error == OD2_OK) {
                s_state = KEYBOARD_APP_HOMING;
            }
            return error;
        }
    case OD2_CMD_KEYBOARD_POSITION: {
        od2_keyboard_snapshot_t current = { 0 };
        osal_critical_enter(&s_snapshot_lock);
        current = s_snapshot;
        osal_critical_exit(&s_snapshot_lock);
        if (!current.origin_valid) {
            APP_LOGW(TAG, "Keyboard position rejected: origin not valid");
            return OD2_ERR_INVALID_STATE;
        }
        if (s_state == KEYBOARD_APP_MOVING && fabsf(current.target_mm - command->float_value) <= 0.01F) {
            APP_LOGI(TAG, "Keyboard position already active target_mm=%.3f", (double)command->float_value);
            return OD2_OK;
        }
        /* 外端锁存期间的新位置命令允许任意方向，驱动受理后解除锁存重新控制。 */
        if (s_state == KEYBOARD_APP_OUTER_LIMIT) {
            APP_LOGI(
                TAG, "Keyboard position accepted while outer limit active: target_mm=%.3f",
                (double)command->float_value);
        }
    }
        {
            const float maximum_mm = od2_keyboard_command_max_mm();
            if (maximum_mm <= 0.0F) {
                return OD2_ERR_INVALID_STATE;
            }
            const od2_status_t error = od2_keyboard_set_target_mm(fminf(command->float_value, maximum_mm));
            return error;
        }
    case OD2_CMD_KEYBOARD_SPEED:
        if (command->int_value < 1 || command->int_value > (int32_t)OD2_KEYBOARD_MAX_SPEED_RPM) {
            return OD2_ERR_INVALID_ARG;
        }
        return s_driver->ops->set_speed_rpm != NULL
                   ? s_driver->ops->set_speed_rpm(s_driver->context, (uint16_t)command->int_value)
                   : OD2_ERR_NOT_SUPPORTED;
    case OD2_CMD_KEYBOARD_ACCELERATION:
        if (command->int_value < 0 || command->int_value > (int32_t)OD2_KEYBOARD_MAX_ACCELERATION_MS_PER_RPM) {
            return OD2_ERR_INVALID_ARG;
        }
        {
            od2_keyboard_snapshot_t current = { 0 };

            (void)od2_keyboard_snapshot(&current);
            if (current.acceleration_ms_per_rpm == (uint8_t)command->int_value) {
                return OD2_OK;
            }
        }
        return s_driver->ops->set_acceleration_ms_per_rpm != NULL
                   ? s_driver->ops->set_acceleration_ms_per_rpm(s_driver->context, (uint8_t)command->int_value)
                   : OD2_ERR_NOT_SUPPORTED;
    case OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT:
        if (command->int_value < (int32_t)OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MIN_RAW ||
            command->int_value > (int32_t)OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MAX_RAW) {
            return OD2_ERR_INVALID_ARG;
        }
        {
            od2_keyboard_snapshot_t current = { 0 };

            (void)od2_keyboard_snapshot(&current);
            if (current.speed_loop_stall_bus_current_raw == (uint16_t)command->int_value) {
                return OD2_OK;
            }
        }
        return s_driver->ops->set_speed_loop_stall_bus_current_raw != NULL
                   ? s_driver->ops->set_speed_loop_stall_bus_current_raw(
                         s_driver->context, (uint16_t)command->int_value)
                   : OD2_ERR_NOT_SUPPORTED;
    case OD2_CMD_KEYBOARD_STALL_LEVEL: {
        /* 档位只换算为母线电流遇阻阈值，复用既有 raw 阈值驱动接口与 NVS 持久化。 */
        if (command->int_value < (int32_t)OD2_KEYBOARD_STALL_LEVEL_MIN ||
            command->int_value > (int32_t)OD2_KEYBOARD_STALL_LEVEL_MAX) {
            return OD2_ERR_INVALID_ARG;
        }
        const uint8_t  level     = (uint8_t)command->int_value;
        const uint16_t level_raw = od2_keyboard_stall_level_raw(level);
        if (level_raw == 0U || s_driver->ops->set_speed_loop_stall_bus_current_raw == NULL) {
            return OD2_ERR_NOT_SUPPORTED;
        }
        {
            od2_keyboard_snapshot_t current = { 0 };

            (void)od2_keyboard_snapshot(&current);
            if (current.speed_loop_stall_bus_current_raw == level_raw) {
                return OD2_OK;
            }
        }
        const od2_status_t level_error =
            s_driver->ops->set_speed_loop_stall_bus_current_raw(s_driver->context, level_raw);
        APP_LOGI(
            TAG, "Keyboard stall level applied: level=%u current_raw=%u result=%s", (unsigned int)level,
            (unsigned int)level_raw, od2_status_name(level_error));
        return level_error;
    }
    case OD2_CMD_KEYBOARD_CLEAR_FAULT:
        return od2_keyboard_clear_fault();
    default:
        return OD2_ERR_NOT_SUPPORTED;
    }
}

void od2_keyboard_tick(uint32_t now_ms)
{
    if (!s_started) {
        return;
    }
    refresh_snapshot(now_ms);
    /* 原点未建立前持续请求回零，单次驱动拒绝不会锁死启动流程。 */
    if ((s_state == KEYBOARD_APP_WAIT_READY || s_state == KEYBOARD_APP_HOMING) &&
        (int32_t)(now_ms - s_startup_guard_until_ms) >= 0 && now_ms - s_last_home_request_ms >= 1000U) {
        od2_keyboard_snapshot_t current = { 0 };
        osal_critical_enter(&s_snapshot_lock);
        current = s_snapshot;
        osal_critical_exit(&s_snapshot_lock);
        if (current.online && !current.fault && !current.origin_valid) {
            s_last_home_request_ms = now_ms;
            if (s_driver->ops->home != NULL) {
                const od2_status_t error = s_driver->ops->home(s_driver->context);
                if (error == OD2_OK) {
                    s_state = KEYBOARD_APP_HOMING;
                } else {
                    APP_LOGW(TAG, "Startup homing request rejected: %s", od2_status_name(error));
                }
            }
        }
    }
}

bool od2_keyboard_snapshot(od2_keyboard_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    osal_critical_enter(&s_snapshot_lock);
    *snapshot = s_snapshot;
    osal_critical_exit(&s_snapshot_lock);
    return true;
}

bool od2_keyboard_is_ready(void)
{
    od2_keyboard_snapshot_t current = { 0 };
    osal_critical_enter(&s_snapshot_lock);
    current = s_snapshot;
    osal_critical_exit(&s_snapshot_lock);
    return s_started && current.origin_valid &&
           (s_state == KEYBOARD_APP_READY || s_state == KEYBOARD_APP_MOVING || s_state == KEYBOARD_APP_OUTER_LIMIT);
}

const char *od2_keyboard_driver_identifier(void)
{
    return s_driver != NULL ? s_driver->identifier : "";
}

float od2_keyboard_command_max_mm(void)
{
    return s_driver != NULL ? s_driver->command_max_mm : 0.0F;
}

float od2_keyboard_structural_max_mm(void)
{
    return s_driver != NULL ? s_driver->structural_max_mm : 0.0F;
}

od2_status_t od2_keyboard_set_target_mm(float target_mm)
{
    if (od2_keyboard_is_homing() || s_driver == NULL || s_driver->ops->set_target_um == NULL || target_mm < 0.0F ||
        s_manual_limit_recovery_required) {
        return OD2_ERR_INVALID_STATE;
    }
    const float        clamped_mm = fminf(target_mm, s_driver->command_max_mm);
    const od2_status_t error      = s_driver->ops->set_target_um(s_driver->context, (int32_t)(clamped_mm * 1000.0F));
    if (error == OD2_OK) {
        s_state = KEYBOARD_APP_MOVING;
    }
    return error;
}

/* 随动请求使用驱动注册接口，正常行程限制与具体驱动型号无关。 */
od2_status_t od2_keyboard_set_motion(const od2_keyboard_motion_request_t *request)
{
    if (!s_started || od2_keyboard_is_homing() || s_driver == NULL || s_driver->ops->set_motion == NULL ||
        s_manual_limit_recovery_required) {
        return OD2_ERR_INVALID_STATE;
    }
    if (request == NULL || request->cycle_id == 0U || request->target_um < 0 ||
        request->target_um > (int32_t)(s_driver->command_max_mm * 1000.0F) || request->settle_ms == 0U) {
        APP_LOGW(TAG, "Follow motion rejected: invalid request");
        return OD2_ERR_INVALID_ARG;
    }
    const od2_status_t error = s_driver->ops->set_motion(s_driver->context, request);
    if (error == OD2_OK) {
        s_state = KEYBOARD_APP_MOVING;
    }
    return error;
}

od2_status_t od2_keyboard_stop_motion(void)
{
    return !od2_keyboard_is_homing() && s_driver != NULL && s_driver->ops->stop_motion != NULL
               ? s_driver->ops->stop_motion(s_driver->context)
               : OD2_ERR_INVALID_STATE;
}

od2_status_t od2_keyboard_emergency_stop(void)
{
    if (od2_keyboard_is_homing() || s_driver == NULL) {
        return OD2_ERR_INVALID_STATE;
    }
    if (s_driver->ops->emergency_stop != NULL) {
        return s_driver->ops->emergency_stop(s_driver->context);
    }
    return od2_keyboard_stop_motion();
}

od2_status_t od2_keyboard_clear_fault(void)
{
    if (od2_keyboard_is_homing() || s_driver == NULL) {
        return OD2_ERR_INVALID_STATE;
    }
    return s_driver->ops->clear_fault != NULL ? s_driver->ops->clear_fault(s_driver->context) : OD2_ERR_NOT_SUPPORTED;
}
