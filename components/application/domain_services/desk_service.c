/**
 * @file desk_service.c
 * @brief 实现桌面手动、目标高度、停止、故障和反馈状态机。
 */
#include "desk_service.h"
#include "osal_api.h"
#include <string.h>

#include "app_log.h"
#include "app_mechanics.h"

typedef enum desk_app_state {
    DESK_APP_STOPPED = 0,
    DESK_APP_IDLE,
    DESK_APP_MANUAL_UP,
    DESK_APP_MANUAL_DOWN,
    DESK_APP_MOVE_TO_HEIGHT,
    DESK_APP_FAULT,
} desk_app_state_t;

enum {
    DESK_POST_MOTION_FAST_QUERY_MS  = 25U,
    DESK_POST_MOTION_FAST_WINDOW_MS = 500U,
    DESK_IDLE_QUERY_PERIOD_MS       = 1000U,
};

static const char *const TAG = "desk_app";
/** @brief 桌轴设备端口、启动及首次查询状态。 */
typedef struct desk_lifecycle_context {
    const desk_port_t *port;
    uint32_t           startup_query_after_ms;
    bool               startup_query_sent;
    bool               startup_query_failure_logged;
    bool               started;
} desk_lifecycle_context_t;

static desk_lifecycle_context_t desk_lifecycle_;
/** @brief 桌轴业务状态、运动和反馈刷新计时；Control 单写。 */
typedef struct desk_runtime_context {
    desk_app_state_t state;
    uint32_t         last_query_ms;
    uint32_t         motion_started_ms;
    uint32_t         manual_refresh_ms;
    uint32_t         fast_feedback_until_ms;
} desk_runtime_context_t;

static desk_runtime_context_t desk_runtime_;
/** @brief 桌轴只读反馈投影与其原快照锁。 */
typedef struct desk_view_context {
    desk_snapshot_t snapshot;
    osal_critical_t snapshot_lock;
} desk_view_context_t;

static desk_view_context_t desk_view_ = {
    .snapshot_lock = OSAL_CRITICAL_INITIALIZER,
};

/* 在锁内复制桌面快照，避免 BLE、手控器和诊断任务读到撕裂字段。 */
static desk_snapshot_t snapshot_copy(void)
{
    desk_snapshot_t snapshot;
    osal_critical_enter(&desk_view_.snapshot_lock);
    snapshot = desk_view_.snapshot;
    osal_critical_exit(&desk_view_.snapshot_lock);
    return snapshot;
}

/* 在锁内整体替换桌面快照。 */
static void snapshot_store(const desk_snapshot_t *snapshot)
{
    osal_critical_enter(&desk_view_.snapshot_lock);
    desk_view_.snapshot = *snapshot;
    osal_critical_exit(&desk_view_.snapshot_lock);
}

/* 桌面停止后短暂提高高度回读频率，供随动快速确认停稳。 */
static void begin_fast_feedback_window(uint32_t now_ms)
{
    desk_runtime_.fast_feedback_until_ms = now_ms + DESK_POST_MOTION_FAST_WINDOW_MS;
}

/* 在控制器上电保护期结束后发送首次查询，避免设备初始化期间丢帧。 */
static void send_startup_query_if_due(uint32_t now_ms)
{
    if (desk_lifecycle_.startup_query_sent || (int32_t)(now_ms - desk_lifecycle_.startup_query_after_ms) < 0) {
        return;
    }
    if (desk_runtime_.last_query_ms != 0U && now_ms - desk_runtime_.last_query_ms < DESK_IDLE_QUERY_PERIOD_MS) {
        return;
    }
    desk_runtime_.last_query_ms = now_ms;
    const bool accepted         = desk_lifecycle_.port->send(APP_DESK_OUTPUT_QUERY, 0U);
    if (accepted) {
        desk_lifecycle_.startup_query_sent = true;
        APP_LOGI(TAG, "Initial desk status query sent after startup guard");
        return;
    }
    if (!desk_lifecycle_.startup_query_failure_logged) {
        desk_lifecycle_.startup_query_failure_logged = true;
        APP_LOGW(TAG, "Initial desk status query rejected");
    }
}

/* 按设备端口规定的间隔续发手动方向命令，以满足设备通信时限。 */
static bool refresh_manual_motion(uint32_t now_ms)
{
    if (desk_runtime_.state != DESK_APP_MANUAL_UP && desk_runtime_.state != DESK_APP_MANUAL_DOWN) {
        return true;
    }
    if (now_ms - desk_runtime_.manual_refresh_ms < desk_lifecycle_.port->manual_refresh_ms) {
        return true;
    }
    const bool is_refreshed         = desk_runtime_.state == DESK_APP_MANUAL_UP
                                          ? desk_lifecycle_.port->send(APP_DESK_OUTPUT_UP, 0U)
                                          : desk_lifecycle_.port->send(APP_DESK_OUTPUT_DOWN, 0U);
    desk_runtime_.manual_refresh_ms = now_ms;
    if (is_refreshed) {
        return true;
    }
    (void)desk_lifecycle_.port->send(APP_DESK_OUTPUT_EMERGENCY_STOP, 0U);
    desk_snapshot_t next = snapshot_copy();
    next.moving          = false;
    /* 续发失败停车后同步清除上下方向标记，避免残留方向误触发压力膜保护。 */
    next.moving_down = false;
    next.moving_up   = false;
    snapshot_store(&next);
    desk_runtime_.state = DESK_APP_FAULT;
    APP_LOGE(TAG, "Manual desk command refresh failed");
    return false;
}

/* 处理一帧桌面反馈并按错误码锁存故障；错误码 0 或正常高度帧都清除故障标记。 */
static void consume_feedback(uint32_t now_ms, const desk_feedback_t *status)
{
    desk_snapshot_t next = snapshot_copy();
    if (status->error_valid) {
        const bool    previous_valid = next.error_valid;
        const uint8_t previous_code  = next.error_code;
        // 清错帧也要刷新时刻，但只有非零错误码才算当前存在故障。
        next.error_valid = status->error_code != 0U;
        next.error_code  = status->error_code;
        memcpy(next.display_fault, status->display_fault, sizeof(next.display_fault));
        next.error_sampled_ms = now_ms;
        if (next.error_valid != previous_valid || next.error_code != previous_code) {
            if (next.error_valid) {
                APP_LOGW(TAG, "Desk fault code=0x%02X", (unsigned)next.error_code);
            } else {
                APP_LOGI(TAG, "Desk fault cleared");
            }
        }
        if (next.error_valid) {
            desk_runtime_.state = DESK_APP_FAULT;
            /* 故障急停后不再认为桌面仍在运动，清除上下方向标记。 */
            next.moving_down = false;
            next.moving_up   = false;
            /* 同一故障仅首次出现或错误码变化时急停，避免每秒重复清空 RX 丢弃高度帧。 */
            if (!previous_valid || previous_code != next.error_code) {
                (void)desk_lifecycle_.port->send(APP_DESK_OUTPUT_EMERGENCY_STOP, 0U);
            }
        } else if (desk_runtime_.state == DESK_APP_FAULT) {
            // 清错帧确认控制器已无故障，退出故障态并恢复速度限制等命令入口。
            desk_runtime_.state = DESK_APP_IDLE;
        }
    } else if (status->height_valid && next.error_valid) {
        /* 协议正常状态以 0x01 高度帧回复，没有 0x00 清错码，收到高度帧即解除锁存故障。 */
        const uint8_t previous_code = next.error_code;
        next.error_valid            = false;
        next.error_code             = 0U;
        next.display_fault[0]       = '\0';
        next.error_sampled_ms       = now_ms;
        if (desk_runtime_.state == DESK_APP_FAULT) {
            desk_runtime_.state = DESK_APP_IDLE;
        }
        APP_LOGI(TAG, "Desk fault cleared by height status previous=0x%02X", (unsigned)previous_code);
    }
    if (status->height_valid) {
        next.height_valid = true;
        next.height_mm    = status->height_mm;
        next.sampled_ms   = now_ms;
    }
    if (desk_runtime_.state == DESK_APP_MOVE_TO_HEIGHT && next.height_valid && next.height_mm >= next.target_mm - 3 &&
        next.height_mm <= next.target_mm + 3) {
        desk_runtime_.state = DESK_APP_IDLE;
        next.moving         = false;
        next.moving_down    = false;
        next.moving_up      = false;
        (void)desk_lifecycle_.port->send(APP_DESK_OUTPUT_STOP, 0U);
        begin_fast_feedback_window(now_ms);
    }
    snapshot_store(&next);
}

app_status_t desk_service_start(const desk_port_t *port)
{
    if (desk_lifecycle_.started) {
        return APP_OK;
    }
    if (!port || !port->start || !port->stop || !port->send || !port->poll || port->manual_refresh_ms == 0U) {
        return APP_ERR_INVALID_ARG;
    }
    if (!port->start()) {
        return APP_FAIL;
    }
    desk_lifecycle_.port          = port;
    const desk_snapshot_t initial = { .online = true };
    snapshot_store(&initial);
    desk_runtime_.state                  = DESK_APP_IDLE;
    desk_runtime_.last_query_ms          = 0U;
    desk_runtime_.manual_refresh_ms      = 0U;
    desk_runtime_.fast_feedback_until_ms = 0U;
    desk_lifecycle_.startup_query_after_ms =
        (uint32_t)(osal_ticks_to_ms(osal_tick_count())) + desk_lifecycle_.port->startup_guard_ms;
    desk_lifecycle_.startup_query_sent           = false;
    desk_lifecycle_.startup_query_failure_logged = false;
    desk_lifecycle_.started                      = true;
    return APP_OK;
}

void desk_service_stop(void)
{
    if (!desk_lifecycle_.started) {
        return;
    }
    (void)desk_lifecycle_.port->send(APP_DESK_OUTPUT_EMERGENCY_STOP, 0U);
    desk_lifecycle_.port->stop();
    desk_snapshot_t next = snapshot_copy();
    next.online          = false;
    next.moving          = false;
    /* 停止服务时清除方向标记，避免残留运动方向状态。 */
    next.moving_down = false;
    next.moving_up   = false;
    snapshot_store(&next);
    desk_lifecycle_.started                      = false;
    desk_runtime_.state                          = DESK_APP_STOPPED;
    desk_runtime_.last_query_ms                  = 0U;
    desk_runtime_.manual_refresh_ms              = 0U;
    desk_runtime_.fast_feedback_until_ms         = 0U;
    desk_lifecycle_.startup_query_after_ms       = 0U;
    desk_lifecycle_.startup_query_sent           = false;
    desk_lifecycle_.startup_query_failure_logged = false;
}

app_status_t desk_service_handle(const app_command_t *command)
{
    if (command == NULL || !desk_lifecycle_.started) {
        return APP_ERR_INVALID_STATE;
    }
    const uint32_t  now_ms = (uint32_t)(osal_ticks_to_ms(osal_tick_count()));
    desk_snapshot_t next   = snapshot_copy();
    switch (command->type) {
    case APP_CMD_DESK_UP:
        if (command->bool_value && !desk_lifecycle_.port->send(APP_DESK_OUTPUT_UP, 0U)) {
            return APP_FAIL;
        }
        if (!command->bool_value && !desk_lifecycle_.port->send(APP_DESK_OUTPUT_STOP, 0U)) {
            return APP_FAIL;
        }
        desk_runtime_.state             = command->bool_value ? DESK_APP_MANUAL_UP : DESK_APP_IDLE;
        desk_runtime_.manual_refresh_ms = command->bool_value ? now_ms : 0U;
        next.moving                     = command->bool_value;
        /* 仅实际受理的上升命令标记方向，供压力膜上顶防撞判定；停止时两方向均清除。 */
        next.moving_down = false;
        next.moving_up   = command->bool_value;
        snapshot_store(&next);
        APP_LOGD(TAG, "Desk direction up=%u", (unsigned)command->bool_value);
        if (!command->bool_value) {
            begin_fast_feedback_window(now_ms);
        }
        return APP_OK;
    case APP_CMD_DESK_DOWN:
        if (command->bool_value && !desk_lifecycle_.port->send(APP_DESK_OUTPUT_DOWN, 0U)) {
            return APP_FAIL;
        }
        if (!command->bool_value && !desk_lifecycle_.port->send(APP_DESK_OUTPUT_STOP, 0U)) {
            return APP_FAIL;
        }
        desk_runtime_.state             = command->bool_value ? DESK_APP_MANUAL_DOWN : DESK_APP_IDLE;
        desk_runtime_.manual_refresh_ms = command->bool_value ? now_ms : 0U;
        next.moving                     = command->bool_value;
        /* 仅实际受理的下降命令标记方向，供压力膜下降防撞判定。 */
        next.moving_down = command->bool_value;
        next.moving_up   = false;
        snapshot_store(&next);
        APP_LOGD(TAG, "Desk direction down=%u", (unsigned)command->bool_value);
        if (!command->bool_value) {
            begin_fast_feedback_window(now_ms);
        }
        return APP_OK;
    case APP_CMD_DESK_STOP:
        if (!desk_lifecycle_.port->send(APP_DESK_OUTPUT_STOP, 0U)) {
            return APP_FAIL;
        }
        desk_runtime_.state             = DESK_APP_IDLE;
        desk_runtime_.manual_refresh_ms = 0U;
        next.moving                     = false;
        /* 停止输出后清除上下方向，避免压力膜重复判定。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        return APP_OK;
    case APP_CMD_DESK_EMERGENCY_STOP:
        if (!desk_lifecycle_.port->send(APP_DESK_OUTPUT_EMERGENCY_STOP, 0U)) {
            return APP_FAIL;
        }
        desk_runtime_.state             = DESK_APP_IDLE;
        desk_runtime_.manual_refresh_ms = 0U;
        next.moving                     = false;
        /* 停止输出后清除上下方向，避免压力膜重复判定。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        return APP_OK;
    case APP_CMD_DESK_HEIGHT:
        if (command->int_value < APP_DESK_HEIGHT_MIN_MM || command->int_value > APP_DESK_HEIGHT_MAX_MM) {
            return APP_ERR_INVALID_ARG;
        }
        if (!desk_lifecycle_.port->send(APP_DESK_OUTPUT_HEIGHT, (uint16_t)command->int_value)) {
            return APP_FAIL;
        }
        next.target_mm = command->int_value;
        /* 仅成功受理的绝对定高命令产生有效目标。 */
        next.target_valid = true;
        next.moving       = true;
        /* 定高方向未知，上下方向判定交给真实高度趋势。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        desk_runtime_.state             = DESK_APP_MOVE_TO_HEIGHT;
        desk_runtime_.motion_started_ms = (uint32_t)(osal_ticks_to_ms(osal_tick_count()));
        return APP_OK;
    case APP_CMD_DESK_MEMORY_RUN:
        if (command->int_value < 1 || command->int_value > 4 ||
            !desk_lifecycle_.port->send(APP_DESK_OUTPUT_MEMORY_RUN, (uint8_t)command->int_value)) {
            return APP_ERR_INVALID_ARG;
        }
        desk_runtime_.state = DESK_APP_MOVE_TO_HEIGHT;
        next.moving         = true;
        /* 记忆位运行方向未知，上下方向判定交给真实高度趋势。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        return APP_OK;
    case APP_CMD_DESK_MEMORY_SAVE:
        if (command->int_value < 1 || command->int_value > 4 ||
            !desk_lifecycle_.port->send(APP_DESK_OUTPUT_MEMORY_SAVE, (uint8_t)command->int_value)) {
            return APP_ERR_INVALID_ARG;
        }
        return APP_OK;
    case APP_CMD_DESK_SPEED_LIMIT:
        if (desk_runtime_.state != DESK_APP_IDLE) {
            return APP_ERR_INVALID_STATE;
        }
        return command->int_value >= 0 && command->int_value <= 255 &&
                       desk_lifecycle_.port->send(APP_DESK_OUTPUT_SPEED_LIMIT, (uint8_t)command->int_value)
                   ? APP_OK
                   : APP_ERR_INVALID_ARG;
    case APP_CMD_DESK_RUN_SPEED:
        return command->int_value >= 0 && command->int_value <= 255 &&
                       desk_lifecycle_.port->send(APP_DESK_OUTPUT_RUN_SPEED, (uint8_t)command->int_value)
                   ? APP_OK
                   : APP_ERR_INVALID_ARG;
    case APP_CMD_DESK_OBSTACLE_RETRACT:
        if (!desk_lifecycle_.port->send(APP_DESK_OUTPUT_OBSTACLE_RETRACT, 0U)) {
            return APP_FAIL;
        }
        /* 退出手动续发状态，避免 200 ms 方向续发打断控制器自动回退。 */
        desk_runtime_.state             = DESK_APP_IDLE;
        desk_runtime_.manual_refresh_ms = 0U;
        next.moving                     = false;
        next.moving_down                = false;
        next.moving_up                  = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        APP_LOGI(TAG, "Desk obstacle retract command accepted");
        return APP_OK;
    default:
        return APP_ERR_NOT_SUPPORTED;
    }
}

void desk_service_tick(uint32_t now_ms)
{
    if (!desk_lifecycle_.started) {
        return;
    }
    if (!refresh_manual_motion(now_ms)) {
        return;
    }
    send_startup_query_if_due(now_ms);
    const uint32_t period_ms = snapshot_copy().moving ? 200U
                                                      : ((int32_t)(now_ms - desk_runtime_.fast_feedback_until_ms) < 0
                                                             ? DESK_POST_MOTION_FAST_QUERY_MS
                                                             : DESK_IDLE_QUERY_PERIOD_MS);
    if (desk_lifecycle_.startup_query_sent && now_ms - desk_runtime_.last_query_ms >= period_ms) {
        if (desk_lifecycle_.port->send(APP_DESK_OUTPUT_QUERY, 0U)) {
            desk_runtime_.last_query_ms = now_ms;
            /* 诊断日志：仅记录 1 Hz 静止查询发送时刻，用于对齐压力膜周期下拉。 */
            if (period_ms == DESK_IDLE_QUERY_PERIOD_MS) {
                APP_LOGI(TAG, "Desk status query sent t=%lu", (unsigned long)now_ms);
            }
        }
    }
    desk_feedback_t status = { 0 };
    if (desk_lifecycle_.port->poll(&status)) {
        consume_feedback(now_ms, &status);
    }
    if (desk_runtime_.state == DESK_APP_MOVE_TO_HEIGHT && now_ms - desk_runtime_.motion_started_ms > 60000U) {
        (void)desk_lifecycle_.port->send(APP_DESK_OUTPUT_STOP, 0U);
        desk_snapshot_t next = snapshot_copy();
        next.moving          = false;
        /* 目标运动超时停车后清除方向标记。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        desk_runtime_.state = DESK_APP_FAULT;
        APP_LOGE(TAG, "Desk target motion timeout");
    }
}

bool desk_service_snapshot(desk_snapshot_t *snapshot)
{
    if (snapshot == NULL || !desk_lifecycle_.started) {
        return false;
    }
    *snapshot = snapshot_copy();
    return true;
}
