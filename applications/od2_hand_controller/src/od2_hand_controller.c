/**
 * @file od2_hand_controller.c
 * @brief 实现六按键消抖、方向控制、童锁、预留按键和数码管显示。
 */
#include "od2_hand_controller.h"

#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_control.h"
#include "od2_contracts.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_follow_service.h"
#include "od2_gn1650.h"
#include "sys_notify.h"

enum {
    HAND_TASK_STACK_BYTES = 3072U,
    HAND_TASK_PRIORITY = 4U,
    HAND_TICK_MS = 10U,
    HAND_DEBOUNCE_MS = 35U,
    HAND_LONG_PRESS_MS = 3000U,
    HAND_DIRECTION_REFRESH_MS = 200U,
    HAND_GEAR_LONG_PRESS_MS = 350U,
    HAND_GEAR_SAVE_FLASH_PHASE_MS = 200U,
    HAND_GEAR_SAVE_FLASH_COUNT = 3U,
    HAND_RESET_HOLD_MS = 5000U,
    HAND_FOLLOW_STATUS_DISPLAY_MS = 2000U,
    HAND_DESK_BOTTOM_HEIGHT_MM = 635,
};

static const char *TAG = "hand_ctrl";
static StaticTask_t s_task_control;
static StackType_t s_task_stack[HAND_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static bool s_started;
static uint8_t s_stable_mask;
static uint8_t s_last_raw_mask;
static uint8_t s_last_reported_mask;
static uint32_t s_raw_changed_ms;
static uint32_t s_direction_refresh_ms;
static uint32_t s_combo_started_ms;
static bool s_child_locked;
static bool s_combo_handled;
static bool s_wait_all_released;
static uint8_t s_gear_press_key;
static uint32_t s_gear_press_started_ms;
static bool s_gear_long_handled;
static uint32_t s_gear_save_sequence;
static uint32_t s_gear_save_flash_started_ms;
static uint8_t s_gear_save_display_gear;
static uint32_t s_down_at_bottom_since_ms;
static uint32_t s_reset_display_sample_ms;
static bool s_reset_display_active;
static bool s_reset_reported_for_press;
static uint32_t s_follow_display_until_ms;
static bool s_follow_display_valid;
static bool s_follow_toggle_armed;
static char s_last_display_text[4] = { ' ', ' ', ' ', '\0' };
static uint8_t s_last_decimal_point_mask;

/* 发布统一命令，所有输入源共用相同控制路径。 */
static void publish_command(const od2_command_t *source_command)
{
    if (source_command == NULL) {
        return;
    }
    od2_command_t command = *source_command;
    command.source = OD2_SOURCE_HAND_CONTROLLER;
    const sys_notify_publish_t publish = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
        .source_component = SYS_NOTIFY_COMPONENT_HAND_CONTROLLER,
        .payload = &command,
        .payload_length = sizeof(command),
    };
    (void)sys_notify_publish(&publish);
}

/* 构造并发布一条手控器命令。 */
static void publish_simple_command(od2_command_type_t type, int32_t int_value, bool bool_value)
{
    const od2_command_t command = {
        .type = type,
        .source = OD2_SOURCE_HAND_CONTROLLER,
        .int_value = int_value,
        .bool_value = bool_value,
    };
    publish_command(&command);
}

/* 按住方向键期间续发运动请求，确保控制入口就绪后无需松开再按。 */
static void refresh_direction_hold(uint32_t now_ms)
{
    if (s_child_locked || s_wait_all_released) {
        return;
    }
    const uint8_t direction_mask = (uint8_t)(s_stable_mask & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2));
    if (direction_mask != OD2_HAND_KEY_SW1 && direction_mask != OD2_HAND_KEY_SW2) {
        return;
    }
    if (s_direction_refresh_ms != 0U && now_ms - s_direction_refresh_ms < HAND_DIRECTION_REFRESH_MS) {
        return;
    }
    s_direction_refresh_ms = now_ms;
    publish_simple_command(
        direction_mask == OD2_HAND_KEY_SW1 ? OD2_CMD_DESK_UP : OD2_CMD_DESK_DOWN, 0, true);
}

/* 在保存成功后的限定时段内刷新 5-X 闪烁，结束或无反馈时返回 false。 */
static bool update_gear_save_flash(uint32_t now_ms)
{
    if (s_gear_save_display_gear == 0U) {
        return false;
    }
    const uint32_t phase =
        (now_ms - s_gear_save_flash_started_ms) / HAND_GEAR_SAVE_FLASH_PHASE_MS;
    if (phase >= HAND_GEAR_SAVE_FLASH_COUNT * 2U) {
        s_gear_save_display_gear = 0U;
        return false;
    }
    char text[4] = { ' ', ' ', ' ', '\0' };
    if ((phase & 1U) == 0U) {
        text[0] = '5';
        text[1] = '-';
        text[2] = (char)('0' + s_gear_save_display_gear);
    }
    // 档位保存反馈不点亮小数点。
    (void)od2_gn1650_display_text(text, 0U);
    return true;
}

/* 轮询控制层保存成功序号，并在新事件到达时启动三次闪烁。 */
static void poll_gear_save_result(uint32_t now_ms)
{
    uint8_t gear = 0U;
    uint32_t sequence = 0U;
    if (!od2_control_get_hand_gear_save(&gear, &sequence) || sequence == s_gear_save_sequence) {
        return;
    }
    s_gear_save_sequence = sequence;
    if (gear >= 1U && gear <= 3U) {
        s_gear_save_display_gear = gear;
        s_gear_save_flash_started_ms = now_ms;
        APP_LOGD(TAG, "Gear save display gear=%u", (unsigned)gear);
    }
}

/* 在桌高到底并持续按下降键满五秒后进入 RST；收到新高度样本即恢复桌高。 */
static void update_reset_display_state(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    if (s_reset_display_active && desk != NULL && desk->height_valid &&
        (int32_t)(desk->sampled_ms - s_reset_display_sample_ms) > 0) {
        s_reset_display_active = false;
        APP_LOGI(TAG, "Desk reset display restored by fresh height sample");
    }
    const bool down_pressed = (s_stable_mask & OD2_HAND_KEY_SW2) != 0U;
    if (!down_pressed) {
        s_down_at_bottom_since_ms = 0U;
        s_reset_reported_for_press = false;
        return;
    }
    if (desk == NULL || !desk->height_valid || desk->height_mm > HAND_DESK_BOTTOM_HEIGHT_MM) {
        s_down_at_bottom_since_ms = 0U;
        return;
    }
    if (s_down_at_bottom_since_ms == 0U) {
        s_down_at_bottom_since_ms = now_ms;
    }
    if (!s_reset_reported_for_press &&
        now_ms - s_down_at_bottom_since_ms >= HAND_RESET_HOLD_MS) {
        s_reset_reported_for_press = true;
        s_reset_display_active = true;
        s_reset_display_sample_ms = desk->sampled_ms;
        s_follow_display_valid = false;
        APP_LOGI(TAG, "Desk reset mode entered height_mm=%ld", (long)desk->height_mm);
    }
}

/* 三数码管优先显示 RST、档位保存反馈和随动状态，否则显示变精度桌高。 */
static void update_display(uint32_t now_ms)
{
    od2_desk_snapshot_t desk = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    update_reset_display_state(&desk, now_ms);
    if (s_reset_display_active) {
        (void)od2_gn1650_display_text("RST", 0U);
        return;
    }
    if (update_gear_save_flash(now_ms)) {
        return;
    }
    if (s_follow_display_valid && (int32_t)(now_ms - s_follow_display_until_ms) < 0) {
        od2_follow_status_t status = { 0 };
        const bool enabled = od2_follow_service_get_status(&status) && status.follow_enabled;
        (void)od2_gn1650_display_text(enabled ? "ON " : "OFF", 0U);
        return;
    }
    s_follow_display_valid = false;
    char text[4] = { ' ', ' ', ' ', '\0' };
    uint8_t decimal_point_mask = 0U;
    if (!desk.height_valid) {
        memcpy(text, "---", sizeof(text));
    } else if (desk.height_mm < 1000) {
        // 不足 100 cm 时保留 0.1 cm 精度，小数点叠加在第 2 位，如 755 mm 显示 75.5。
        const unsigned height_display = desk.height_mm > 0 ? (unsigned)desk.height_mm : 0U;
        (void)snprintf(text, sizeof(text), "%03u", height_display > 999U ? 999U : height_display);
        decimal_point_mask = 0x02U;
    } else {
        // 达到 100 cm 后三位无法容纳小数，退回整数厘米四舍五入显示。
        unsigned height_cm = (unsigned)((desk.height_mm + 5) / 10);
        if (height_cm > 999U) {
            height_cm = 999U;
        }
        (void)snprintf(text, sizeof(text), "%03u", height_cm);
    }
    // 仅在显示内容变化时打印，避免 10 ms 轮询刷屏。
    if (s_last_decimal_point_mask != decimal_point_mask ||
        memcmp(s_last_display_text, text, sizeof(s_last_display_text)) != 0) {
        APP_LOGD(TAG, "Display height_mm=%ld text=%s dp_mask=0x%02X", (long)desk.height_mm, text,
                 (unsigned)decimal_point_mask);
        memcpy(s_last_display_text, text, sizeof(s_last_display_text));
        s_last_decimal_point_mask = decimal_point_mask;
    }
    (void)od2_gn1650_display_text(text, decimal_point_mask);
}

/* 第一次显示当前随动状态，窗口内第二次按下切换模式。 */
static void handle_follow_press(uint32_t now_ms)
{
    if (s_reset_display_active) {
        return;
    }
    od2_follow_status_t status = { 0 };
    if (!od2_follow_service_get_status(&status)) {
        return;
    }
    if (s_follow_toggle_armed && s_follow_display_valid &&
        (int32_t)(now_ms - s_follow_display_until_ms) < 0) {
        const bool next_enabled = !status.follow_enabled;
        publish_simple_command(OD2_CMD_FOLLOW_SET, 0, next_enabled);
        s_follow_toggle_armed = false;
        APP_LOGD(TAG, "Follow toggle requested enabled=%u", (unsigned)next_enabled);
    } else {
        s_follow_toggle_armed = true;
        APP_LOGD(TAG, "Follow mode preview enabled=%u", (unsigned)status.follow_enabled);
    }
    s_follow_display_valid = true;
    s_follow_display_until_ms = now_ms + HAND_FOLLOW_STATUS_DISPLAY_MS;
}

/* 把档位按键映射为 1～3 档，其他按键返回 0。 */
static uint8_t gear_for_key(uint8_t key)
{
    if (key == OD2_HAND_KEY_SW3) {
        return 1U;
    }
    if (key == OD2_HAND_KEY_SW4) {
        return 2U;
    }
    return key == OD2_HAND_KEY_SW5 ? 3U : 0U;
}

/* 记录档位键按下时刻，松开或达到 350 ms 时再决定短按或长按。 */
static void begin_gear_press(uint8_t key, uint32_t now_ms)
{
    s_gear_press_key = key;
    s_gear_press_started_ms = now_ms;
    s_gear_long_handled = false;
    APP_LOGD(TAG, "Gear key armed gear=%u", (unsigned)gear_for_key(key));
}

/* 推进档位键短按运行和长按保存判定。 */
static void tick_gear_press(uint32_t now_ms)
{
    if (s_gear_press_key == 0U) {
        return;
    }
    if (s_child_locked) {
        s_gear_press_key = 0U;
        return;
    }
    const uint8_t gear = gear_for_key(s_gear_press_key);
    if ((s_stable_mask & s_gear_press_key) == 0U) {
        if (!s_gear_long_handled) {
            const bool is_long_press = now_ms - s_gear_press_started_ms >= HAND_GEAR_LONG_PRESS_MS;
            publish_simple_command(
                is_long_press ? OD2_CMD_DESK_GEAR_SAVE : OD2_CMD_DESK_GEAR_RUN, (int32_t)gear, true);
            APP_LOGD(TAG, "Gear release action gear=%u long=%u", (unsigned)gear, (unsigned)is_long_press);
        }
        s_gear_press_key = 0U;
        s_gear_long_handled = false;
        return;
    }
    if (s_stable_mask != s_gear_press_key) {
        s_gear_press_key = 0U;
        s_gear_long_handled = false;
        return;
    }
    if (!s_gear_long_handled && now_ms - s_gear_press_started_ms >= HAND_GEAR_LONG_PRESS_MS) {
        publish_simple_command(OD2_CMD_DESK_GEAR_SAVE, (int32_t)gear, true);
        s_gear_long_handled = true;
        APP_LOGD(TAG, "Gear long press saved gear=%u", (unsigned)gear);
    }
}

/* 按下按键时分发方向控制或预留功能；童锁期间不响应。 */
static void handle_press(uint8_t key, uint32_t now_ms)
{
    if (s_child_locked) {
        return;
    }
    APP_LOGD(TAG, "Hand key pressed mask=%u", (unsigned)key);
    if (key == OD2_HAND_KEY_SW1) {
        publish_simple_command(OD2_CMD_DESK_UP, 0, true);
        s_last_reported_mask = key;
        s_direction_refresh_ms = now_ms;
    } else if (key == OD2_HAND_KEY_SW2) {
        publish_simple_command(OD2_CMD_DESK_DOWN, 0, true);
        s_last_reported_mask = key;
        s_direction_refresh_ms = now_ms;
    } else if (key == OD2_HAND_KEY_SW3 || key == OD2_HAND_KEY_SW4 || key == OD2_HAND_KEY_SW5) {
        begin_gear_press(key, now_ms);
    } else if (key == OD2_HAND_KEY_SW6) {
        handle_follow_press(now_ms);
    } else {
        APP_LOGD(TAG, "Unsupported hand key combination mask=%u", (unsigned)key);
    }
}

/* 释放方向键时停止桌面运动，预留按键不在释放阶段处理业务。 */
static void handle_release(uint8_t key, uint32_t now_ms)
{
    (void)now_ms;
    if ((key & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2)) != 0U) {
        publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
        s_last_reported_mask = 0U;
        s_direction_refresh_ms = 0U;
    }
}

/* 处理方向冲突和升键加降键的童锁组合。 */
static void tick_gestures(uint32_t now_ms)
{
    const bool both_direction = (s_stable_mask & OD2_HAND_KEY_SW1) != 0U &&
                                (s_stable_mask & OD2_HAND_KEY_SW2) != 0U;
    if (s_wait_all_released) {
        if (s_stable_mask == 0U) {
            s_wait_all_released = false;
        } else {
            publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
            s_last_reported_mask = 0U;
            return;
        }
    }
    if (both_direction) {
        s_direction_refresh_ms = 0U;
        if (s_combo_started_ms == 0U) {
            s_combo_started_ms = now_ms;
            s_combo_handled = false;
            publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
            s_last_reported_mask = 0U;
        } else if (!s_combo_handled && now_ms - s_combo_started_ms >= HAND_LONG_PRESS_MS) {
            s_child_locked = !s_child_locked;
            s_combo_handled = true;
            s_wait_all_released = true;
            s_direction_refresh_ms = 0U;
            publish_simple_command(OD2_CMD_FOLLOW_SET, 0, false);
            publish_simple_command(OD2_CMD_KEYBOARD_STOP, 0, false);
            publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
        }
        return;
    }
    s_combo_started_ms = 0U;
    if (s_child_locked) {
        return;
    }
    if ((s_stable_mask & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2)) == OD2_HAND_KEY_SW1 &&
        (s_last_reported_mask & OD2_HAND_KEY_SW1) == 0U) {
        publish_simple_command(OD2_CMD_DESK_UP, 0, true);
        s_last_reported_mask = OD2_HAND_KEY_SW1;
        s_direction_refresh_ms = now_ms;
    } else if ((s_stable_mask & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2)) == OD2_HAND_KEY_SW2 &&
               (s_last_reported_mask & OD2_HAND_KEY_SW2) == 0U) {
        publish_simple_command(OD2_CMD_DESK_DOWN, 0, true);
        s_last_reported_mask = OD2_HAND_KEY_SW2;
        s_direction_refresh_ms = now_ms;
    }
}

/* 手控器任务完成按键采样、门限和显示刷新。 */
static void hand_task(void *context)
{
    (void)context;
    while (s_started) {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        poll_gear_save_result(now_ms);
        uint8_t raw_mask = 0U;
        (void)od2_gn1650_read_keys(&raw_mask);
        if (raw_mask != s_last_raw_mask) {
            s_last_raw_mask = raw_mask;
            s_raw_changed_ms = now_ms;
        }
        if (now_ms - s_raw_changed_ms >= HAND_DEBOUNCE_MS && raw_mask != s_stable_mask) {
            const uint8_t pressed = (uint8_t)(raw_mask & (uint8_t)~s_stable_mask);
            const uint8_t released = (uint8_t)(s_stable_mask & (uint8_t)~raw_mask);
            s_stable_mask = raw_mask;
            if (pressed != 0U) {
                handle_press(pressed, now_ms);
            }
            if (released != 0U) {
                handle_release(released, now_ms);
            }
        }
        tick_gestures(now_ms);
        refresh_direction_hold(now_ms);
        tick_gear_press(now_ms);
        update_display(now_ms);
        vTaskDelay(pdMS_TO_TICKS(HAND_TICK_MS));
    }
    vTaskSuspend(NULL);
}

esp_err_t od2_hand_controller_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    const esp_err_t display_error = od2_gn1650_start();
    if (display_error != ESP_OK) {
        return display_error;
    }
    s_started = true;
    s_gear_press_key = 0U;
    s_gear_long_handled = false;
    s_direction_refresh_ms = 0U;
    s_down_at_bottom_since_ms = 0U;
    s_reset_display_sample_ms = 0U;
    s_reset_display_active = false;
    s_reset_reported_for_press = false;
    s_follow_display_until_ms = 0U;
    s_follow_display_valid = false;
    s_follow_toggle_armed = false;
    uint8_t saved_gear = 0U;
    (void)od2_control_get_hand_gear_save(&saved_gear, &s_gear_save_sequence);
    s_gear_save_display_gear = 0U;
    s_task = xTaskCreateStatic(hand_task, "hand_ctrl", HAND_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               HAND_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        od2_gn1650_stop();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_hand_controller_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    vTaskDelete(s_task);
    s_task = NULL;
    s_gear_press_key = 0U;
    s_gear_long_handled = false;
    s_direction_refresh_ms = 0U;
    s_gear_save_display_gear = 0U;
    s_down_at_bottom_since_ms = 0U;
    s_reset_display_active = false;
    s_reset_reported_for_press = false;
    s_follow_display_valid = false;
    s_follow_toggle_armed = false;
    od2_gn1650_stop();
}
