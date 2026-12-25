/**
 * @file od2_desk_service.c
 * @brief 实现桌面手动、目标高度、停止、故障和反馈状态机。
 */
#include "od2_desk_service.h"

#include "app_log.h"
#include "drv_jcb35n_desk.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_board.h"

typedef enum desk_app_state {
    DESK_APP_STOPPED = 0,
    DESK_APP_IDLE,
    DESK_APP_MANUAL_UP,
    DESK_APP_MANUAL_DOWN,
    DESK_APP_MOVE_TO_HEIGHT,
    DESK_APP_FAULT,
} desk_app_state_t;

enum {
    DESK_MANUAL_REFRESH_MS          = 200U,
    DESK_POST_MOTION_FAST_QUERY_MS  = 25U,
    DESK_POST_MOTION_FAST_WINDOW_MS = 500U,
    DESK_STARTUP_JCB35N_GUARD_MS    = 2000U,
    DESK_IDLE_QUERY_PERIOD_MS       = 1000U,
};

static const char         *TAG = "desk_app";
static desk_app_state_t    s_state;
static od2_desk_snapshot_t s_snapshot;
static uint32_t            s_last_query_ms;
static uint32_t            s_motion_started_ms;
static uint32_t            s_manual_refresh_ms;
static uint32_t            s_fast_feedback_until_ms;
static uint32_t            s_startup_query_after_ms;
static bool                s_startup_query_sent;
static bool                s_startup_query_failure_logged;
static bool                s_started;
static portMUX_TYPE        s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;

/* 在锁内复制桌面快照，避免 BLE、手控器和诊断任务读到撕裂字段。 */
static od2_desk_snapshot_t snapshot_copy(void)
{
    od2_desk_snapshot_t snapshot;
    portENTER_CRITICAL(&s_snapshot_lock);
    snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
    return snapshot;
}

/* 在锁内整体替换桌面快照。 */
static void snapshot_store(const od2_desk_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    s_snapshot = *snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

/* 桌面停止后短暂提高高度回读频率，供随动快速确认停稳。 */
static void begin_fast_feedback_window(uint32_t now_ms)
{
    s_fast_feedback_until_ms = now_ms + DESK_POST_MOTION_FAST_WINDOW_MS;
}

/* 在控制器上电保护期结束后发送首次查询，避免 JCB35N 初始化期间丢帧。 */
static void send_startup_query_if_due(uint32_t now_ms)
{
    if (s_startup_query_sent || (int32_t)(now_ms - s_startup_query_after_ms) < 0) {
        return;
    }
    if (s_last_query_ms != 0U && now_ms - s_last_query_ms < DESK_IDLE_QUERY_PERIOD_MS) {
        return;
    }
    s_last_query_ms     = now_ms;
    const bool accepted = drv_jcb35n_desk_query_sts();
    if (accepted) {
        s_startup_query_sent = true;
        APP_LOGI(TAG, "Initial JCB35N status query sent after startup guard");
        return;
    }
    if (!s_startup_query_failure_logged) {
        s_startup_query_failure_logged = true;
        APP_LOGW(TAG, "Initial JCB35N status query rejected");
    }
}

/* 每 200 ms 续发手动方向命令，避免 JCB35N 在 500 ms 内未收到命令时自动停车。 */
static bool refresh_manual_motion(uint32_t now_ms)
{
    if (s_state != DESK_APP_MANUAL_UP && s_state != DESK_APP_MANUAL_DOWN) {
        return true;
    }
    if (now_ms - s_manual_refresh_ms < DESK_MANUAL_REFRESH_MS) {
        return true;
    }
    const bool is_refreshed = s_state == DESK_APP_MANUAL_UP ? drv_jcb35n_desk_move_up() : drv_jcb35n_desk_move_down();
    s_manual_refresh_ms     = now_ms;
    if (is_refreshed) {
        return true;
    }
    (void)drv_jcb35n_desk_emergency_stop();
    od2_desk_snapshot_t next = snapshot_copy();
    next.moving              = false;
    /* 续发失败停车后同步清除上下方向标记，避免残留方向误触发压力膜保护。 */
    next.moving_down = false;
    next.moving_up   = false;
    snapshot_store(&next);
    s_state = DESK_APP_FAULT;
    APP_LOGE(TAG, "Manual desk command refresh failed");
    return false;
}

/* 处理一帧桌面反馈并按错误码锁存故障；错误码 0 或正常高度帧都清除故障标记。 */
static void consume_feedback(uint32_t now_ms, const drv_jcb35n_sts_t *status)
{
    od2_desk_snapshot_t next = snapshot_copy();
    if (status->err_valid) {
        const bool    previous_valid = next.error_valid;
        const uint8_t previous_code  = next.error_code;
        // 清错帧也要刷新时刻，但只有非零错误码才算当前存在故障。
        next.error_valid      = status->raw_err != 0U;
        next.error_code       = status->raw_err;
        next.error_sampled_ms = now_ms;
        if (next.error_valid != previous_valid || next.error_code != previous_code) {
            if (next.error_valid) {
                APP_LOGW(TAG, "Desk fault code=0x%02X", (unsigned)next.error_code);
            } else {
                APP_LOGI(TAG, "Desk fault cleared");
            }
        }
        if (next.error_valid) {
            s_state = DESK_APP_FAULT;
            /* 故障急停后不再认为桌面仍在运动，清除上下方向标记。 */
            next.moving_down = false;
            next.moving_up   = false;
            /* 同一故障仅首次出现或错误码变化时急停，避免每秒重复清空 RX 丢弃高度帧。 */
            if (!previous_valid || previous_code != next.error_code) {
                (void)drv_jcb35n_desk_emergency_stop();
            }
        } else if (s_state == DESK_APP_FAULT) {
            // 清错帧确认控制器已无故障，退出故障态并恢复速度限制等命令入口。
            s_state = DESK_APP_IDLE;
        }
    } else if (status->height_valid && next.error_valid) {
        /* 协议正常状态以 0x01 高度帧回复，没有 0x00 清错码，收到高度帧即解除锁存故障。 */
        const uint8_t previous_code = next.error_code;
        next.error_valid            = false;
        next.error_code             = 0U;
        next.error_sampled_ms       = now_ms;
        if (s_state == DESK_APP_FAULT) {
            s_state = DESK_APP_IDLE;
        }
        APP_LOGI(TAG, "Desk fault cleared by height status previous=0x%02X", (unsigned)previous_code);
    }
    if (status->height_valid) {
        next.height_valid = true;
        next.height_mm    = status->curr_height_mm;
        next.sampled_ms   = now_ms;
    }
    if (s_state == DESK_APP_MOVE_TO_HEIGHT && next.height_valid && next.height_mm >= next.target_mm - 3 &&
        next.height_mm <= next.target_mm + 3) {
        s_state          = DESK_APP_IDLE;
        next.moving      = false;
        next.moving_down = false;
        next.moving_up   = false;
        (void)drv_jcb35n_desk_stop();
        begin_fast_feedback_window(now_ms);
    }
    snapshot_store(&next);
}

esp_err_t od2_desk_service_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (!drv_jcb35n_desk_init()) {
        return ESP_FAIL;
    }
    const od2_desk_snapshot_t initial = { .online = true };
    snapshot_store(&initial);
    s_state                  = DESK_APP_IDLE;
    s_last_query_ms          = 0U;
    s_manual_refresh_ms      = 0U;
    s_fast_feedback_until_ms = 0U;
    s_startup_query_after_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) + DESK_STARTUP_JCB35N_GUARD_MS;
    s_startup_query_sent     = false;
    s_startup_query_failure_logged = false;
    s_started                      = true;
    return ESP_OK;
}

void od2_desk_service_stop(void)
{
    if (!s_started) {
        return;
    }
    (void)drv_jcb35n_desk_emergency_stop();
    drv_jcb35n_desk_deinit();
    od2_desk_snapshot_t next = snapshot_copy();
    next.online              = false;
    next.moving              = false;
    /* 停止服务时清除方向标记，避免残留运动方向状态。 */
    next.moving_down = false;
    next.moving_up   = false;
    snapshot_store(&next);
    s_started                      = false;
    s_state                        = DESK_APP_STOPPED;
    s_last_query_ms                = 0U;
    s_manual_refresh_ms            = 0U;
    s_fast_feedback_until_ms       = 0U;
    s_startup_query_after_ms       = 0U;
    s_startup_query_sent           = false;
    s_startup_query_failure_logged = false;
}

esp_err_t od2_desk_service_handle(const od2_command_t *command)
{
    if (command == NULL || !s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t      now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    od2_desk_snapshot_t next   = snapshot_copy();
    switch (command->type) {
    case OD2_CMD_DESK_UP:
        if (command->bool_value && !drv_jcb35n_desk_move_up()) {
            return ESP_FAIL;
        }
        if (!command->bool_value && !drv_jcb35n_desk_stop()) {
            return ESP_FAIL;
        }
        s_state             = command->bool_value ? DESK_APP_MANUAL_UP : DESK_APP_IDLE;
        s_manual_refresh_ms = command->bool_value ? now_ms : 0U;
        next.moving         = command->bool_value;
        /* 仅实际受理的上升命令标记方向，供压力膜上顶防撞判定；停止时两方向均清除。 */
        next.moving_down = false;
        next.moving_up   = command->bool_value;
        snapshot_store(&next);
        APP_LOGD(TAG, "Desk direction up=%u", (unsigned)command->bool_value);
        if (!command->bool_value) {
            begin_fast_feedback_window(now_ms);
        }
        return ESP_OK;
    case OD2_CMD_DESK_DOWN:
        if (command->bool_value && !drv_jcb35n_desk_move_down()) {
            return ESP_FAIL;
        }
        if (!command->bool_value && !drv_jcb35n_desk_stop()) {
            return ESP_FAIL;
        }
        s_state             = command->bool_value ? DESK_APP_MANUAL_DOWN : DESK_APP_IDLE;
        s_manual_refresh_ms = command->bool_value ? now_ms : 0U;
        next.moving         = command->bool_value;
        /* 仅实际受理的下降命令标记方向，供压力膜下降防撞判定。 */
        next.moving_down = command->bool_value;
        next.moving_up   = false;
        snapshot_store(&next);
        APP_LOGD(TAG, "Desk direction down=%u", (unsigned)command->bool_value);
        if (!command->bool_value) {
            begin_fast_feedback_window(now_ms);
        }
        return ESP_OK;
    case OD2_CMD_DESK_STOP:
        if (!drv_jcb35n_desk_stop()) {
            return ESP_FAIL;
        }
        s_state             = DESK_APP_IDLE;
        s_manual_refresh_ms = 0U;
        next.moving         = false;
        /* 停止输出后清除上下方向，避免压力膜重复判定。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        return ESP_OK;
    case OD2_CMD_DESK_EMERGENCY_STOP:
        if (!drv_jcb35n_desk_emergency_stop()) {
            return ESP_FAIL;
        }
        s_state             = DESK_APP_IDLE;
        s_manual_refresh_ms = 0U;
        next.moving         = false;
        /* 停止输出后清除上下方向，避免压力膜重复判定。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        return ESP_OK;
    case OD2_CMD_DESK_HEIGHT:
        if (command->int_value < OD2_DESK_HEIGHT_MIN_MM || command->int_value > OD2_DESK_HEIGHT_MAX_MM) {
            return ESP_ERR_INVALID_ARG;
        }
        if (!drv_jcb35n_desk_move_to_height((uint16_t)command->int_value)) {
            return ESP_FAIL;
        }
        next.target_mm = command->int_value;
        /* 仅成功受理的绝对定高命令产生有效目标。 */
        next.target_valid = true;
        next.moving       = true;
        /* 定高方向未知，上下方向判定交给真实高度趋势。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        s_state             = DESK_APP_MOVE_TO_HEIGHT;
        s_motion_started_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        return ESP_OK;
    case OD2_CMD_DESK_MEMORY_RUN:
        if (command->int_value < 1 || command->int_value > 4 ||
            !drv_jcb35n_desk_run_memory((uint8_t)command->int_value)) {
            return ESP_ERR_INVALID_ARG;
        }
        s_state     = DESK_APP_MOVE_TO_HEIGHT;
        next.moving = true;
        /* 记忆位运行方向未知，上下方向判定交给真实高度趋势。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        return ESP_OK;
    case OD2_CMD_DESK_MEMORY_SAVE:
        if (command->int_value < 1 || command->int_value > 4 ||
            !drv_jcb35n_desk_save_memory((uint8_t)command->int_value)) {
            return ESP_ERR_INVALID_ARG;
        }
        return ESP_OK;
    case OD2_CMD_DESK_SPEED_LIMIT:
        if (s_state != DESK_APP_IDLE) {
            return ESP_ERR_INVALID_STATE;
        }
        return command->int_value >= 0 && command->int_value <= 255 &&
                       drv_jcb35n_desk_set_spd_limit((uint8_t)command->int_value)
                   ? ESP_OK
                   : ESP_ERR_INVALID_ARG;
    case OD2_CMD_DESK_RUN_SPEED:
        return command->int_value >= 0 && command->int_value <= 255 &&
                       drv_jcb35n_desk_set_run_spd((uint8_t)command->int_value)
                   ? ESP_OK
                   : ESP_ERR_INVALID_ARG;
    case OD2_CMD_DESK_OBSTACLE_RETRACT:
        if (!drv_jcb35n_desk_obstacle_retract()) {
            return ESP_FAIL;
        }
        /* 退出手动续发状态，避免 200 ms 方向续发打断控制器自动回退。 */
        s_state             = DESK_APP_IDLE;
        s_manual_refresh_ms = 0U;
        next.moving         = false;
        next.moving_down    = false;
        next.moving_up      = false;
        snapshot_store(&next);
        begin_fast_feedback_window(now_ms);
        APP_LOGI(TAG, "Desk obstacle retract command accepted");
        return ESP_OK;
    default:
        return ESP_ERR_NOT_SUPPORTED;
    }
}

void od2_desk_service_tick(uint32_t now_ms)
{
    if (!s_started) {
        return;
    }
    if (!refresh_manual_motion(now_ms)) {
        return;
    }
    send_startup_query_if_due(now_ms);
    const uint32_t period_ms = snapshot_copy().moving
                                   ? 200U
                                   : ((int32_t)(now_ms - s_fast_feedback_until_ms) < 0 ? DESK_POST_MOTION_FAST_QUERY_MS
                                                                                       : DESK_IDLE_QUERY_PERIOD_MS);
    if (s_startup_query_sent && now_ms - s_last_query_ms >= period_ms) {
        if (drv_jcb35n_desk_query_sts()) {
            s_last_query_ms = now_ms;
            /* 诊断日志：仅记录 1 Hz 静止查询发送时刻，用于对齐压力膜周期下拉。 */
            if (period_ms == DESK_IDLE_QUERY_PERIOD_MS) {
                APP_LOGI(TAG, "Desk status query sent t=%lu", (unsigned long)now_ms);
            }
        }
    }
    drv_jcb35n_sts_t status = { 0 };
    if (drv_jcb35n_desk_poll_sts(&status)) {
        consume_feedback(now_ms, &status);
    }
    if (s_state == DESK_APP_MOVE_TO_HEIGHT && now_ms - s_motion_started_ms > 60000U) {
        (void)drv_jcb35n_desk_stop();
        od2_desk_snapshot_t next = snapshot_copy();
        next.moving              = false;
        /* 目标运动超时停车后清除方向标记。 */
        next.moving_down = false;
        next.moving_up   = false;
        snapshot_store(&next);
        s_state = DESK_APP_FAULT;
        APP_LOGE(TAG, "Desk target motion timeout");
    }
}

bool od2_desk_service_snapshot(od2_desk_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    *snapshot = snapshot_copy();
    return true;
}
