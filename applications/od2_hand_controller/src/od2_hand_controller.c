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
#include "od2_contracts.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_gn1650.h"
#include "sys_notify.h"

enum {
    HAND_TASK_STACK_BYTES = 3072U,
    HAND_TASK_PRIORITY = 4U,
    HAND_TICK_MS = 10U,
    HAND_DEBOUNCE_MS = 35U,
    HAND_LONG_PRESS_MS = 3000U,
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
static uint32_t s_combo_started_ms;
static bool s_child_locked;
static bool s_combo_handled;
static bool s_wait_all_released;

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

/* 三数码管始终显示桌子高度厘米值，无效时显示横线。 */
static void update_display(uint32_t now_ms)
{
    (void)now_ms;
    char text[4] = { ' ', ' ', ' ', '\0' };
    od2_desk_snapshot_t desk = { 0 };
    if (!od2_desk_service_snapshot(&desk) || !desk.height_valid) {
        memcpy(text, "---", sizeof(text));
    } else {
        unsigned height_cm = (unsigned)((desk.height_mm + 5) / 10);
        if (height_cm > 999U) {
            height_cm = 999U;
        }
        (void)snprintf(text, sizeof(text), "%03u", height_cm);
    }
    (void)od2_gn1650_display_text(text);
}

/* SW3 坐姿功能预留入口。 */
static void handle_sit_press(void)
{
    /* TODO(OD2-HAND-SW3): 接入坐姿控制，完成条件为按键触发和实机动作验证通过。 */
}

/* SW4 站姿功能预留入口。 */
static void handle_stand_press(void)
{
    /* TODO(OD2-HAND-SW4): 接入站姿控制，完成条件为按键触发和实机动作验证通过。 */
}

/* SW5 跟随功能预留入口。 */
static void handle_follow_press(void)
{
    /* TODO(OD2-HAND-SW5): 接入跟随控制，完成条件为按键触发和实机动作验证通过。 */
}

/* SW6 自定义功能预留入口。 */
static void handle_custom_press(void)
{
    /* TODO(OD2-HAND-SW6): 接入自定义控制，完成条件为按键触发和实机动作验证通过。 */
}

/* 按下按键时分发方向控制或预留功能；童锁期间不响应。 */
static void handle_press(uint8_t key, uint32_t now_ms)
{
    (void)now_ms;
    if (s_child_locked) {
        return;
    }
    APP_LOGD(TAG, "Hand key pressed mask=%u", (unsigned)key);
    if (key == OD2_HAND_KEY_SW1) {
        publish_simple_command(OD2_CMD_DESK_UP, 0, true);
        s_last_reported_mask = key;
    } else if (key == OD2_HAND_KEY_SW2) {
        publish_simple_command(OD2_CMD_DESK_DOWN, 0, true);
        s_last_reported_mask = key;
    } else if ((key & (OD2_HAND_KEY_SW3 | OD2_HAND_KEY_SW4 |
                       OD2_HAND_KEY_SW5 | OD2_HAND_KEY_SW6)) != 0U) {
        APP_LOGD(TAG, "Reserved hand key pressed key=%u", (unsigned)key);
        if (key == OD2_HAND_KEY_SW3) {
            handle_sit_press();
        } else if (key == OD2_HAND_KEY_SW4) {
            handle_stand_press();
        } else if (key == OD2_HAND_KEY_SW5) {
            handle_follow_press();
        } else if (key == OD2_HAND_KEY_SW6) {
            handle_custom_press();
        }
    }
}

/* 释放方向键时停止桌面运动，预留按键不在释放阶段处理业务。 */
static void handle_release(uint8_t key, uint32_t now_ms)
{
    (void)now_ms;
    if ((key & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2)) != 0U) {
        publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
        s_last_reported_mask = 0U;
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
        if (s_combo_started_ms == 0U) {
            s_combo_started_ms = now_ms;
            s_combo_handled = false;
            publish_simple_command(OD2_CMD_DESK_STOP, 0, false);
            s_last_reported_mask = 0U;
        } else if (!s_combo_handled && now_ms - s_combo_started_ms >= HAND_LONG_PRESS_MS) {
            s_child_locked = !s_child_locked;
            s_combo_handled = true;
            s_wait_all_released = true;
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
    } else if ((s_stable_mask & (OD2_HAND_KEY_SW1 | OD2_HAND_KEY_SW2)) == OD2_HAND_KEY_SW2 &&
               (s_last_reported_mask & OD2_HAND_KEY_SW2) == 0U) {
        publish_simple_command(OD2_CMD_DESK_DOWN, 0, true);
        s_last_reported_mask = OD2_HAND_KEY_SW2;
    }
}

/* 手控器任务完成按键采样、门限和显示刷新。 */
static void hand_task(void *context)
{
    (void)context;
    while (s_started) {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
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
    od2_gn1650_stop();
}
