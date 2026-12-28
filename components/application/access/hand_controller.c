/**
 * @file hand_controller.c
 * @brief 实现六按键消抖、方向控制、童锁、预留按键和数码管显示。
 */
#include "hand_controller.h"
#include "osal_api.h"

#include <stdio.h>
#include <string.h>

#include "app_access_executor.h"
#include "app_command_contract.h"
#include "app_events.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_state_model.h"
#include "ble_access.h"

enum {
    HAND_DEBOUNCE_MS              = 35U,
    HAND_LONG_PRESS_MS            = 3000U,
    HAND_DIRECTION_REFRESH_MS     = 200U,
    HAND_GEAR_LONG_PRESS_MS       = 350U,
    HAND_GEAR_SAVE_FLASH_PHASE_MS = 200U,
    HAND_GEAR_SAVE_FLASH_COUNT    = 3U,
    // 合并 origin/main：RST 显示与随动状态显示常量保留，同时保留新键位的童锁组合掩码。
    HAND_RESET_HOLD_MS            = 5000U,
    HAND_FOLLOW_STATUS_DISPLAY_MS = 2000U,
    // 童锁 LOC 提示窗口时长，到期后自动回落桌高。
    HAND_CHILD_LOCK_DISPLAY_MS = 2000U,
    // 最近一次错误帧后故障码的短提示时长，结束后回桌高显示，不锁存故障。
    HAND_DESK_FAULT_DISPLAY_MS = 2000U,
    HAND_UNPAIR_HOLD_MS        = 2000U,
    HAND_UNPAIR_FLASH_MS       = 200U,
    HAND_UNPAIR_FLASH_PHASES   = 6U,
    HAND_DESK_BOTTOM_HEIGHT_MM = 635,
    // GN1650 只能上报同 SEG 的 KI1+KI2 组合码，业务映射为升键 SW1 与降键 SW3。
    HAND_CHILD_LOCK_CHORD_MASK = APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3,
};

/** @brief 组合键计时及童锁、释放和跟随手势互锁。 */
typedef struct hand_input_gesture {
    uint32_t combo_started_ms;
    bool     child_locked;
    bool     combo_handled;
    bool     wait_all_released;
    bool     follow_toggle_armed;
} hand_input_gesture_t;

/** @brief 手控输入端口、消抖、手势与手势互锁；快池单写。 */
typedef struct hand_input_context {
    const keypad_port_t *keypad;
    uint32_t             raw_changed_ms;
    uint32_t             direction_refresh_ms;

    hand_input_gesture_t gesture;
    uint8_t              stable_mask;
    uint8_t              last_raw_mask;
    uint8_t              last_reported_mask;
    bool                 started;
} hand_input_context_t;

static hand_input_context_t hand_input_;
static const char *const    TAG = "hand_ctrl";
/** @brief 档位手势、保存结果和显示提示状态。 */
typedef struct hand_gear_context {
    uint32_t gear_press_started_ms;
    uint32_t gear_save_sequence;
    uint32_t gear_save_flash_started_ms;
    uint8_t  gear_press_key;
    uint8_t  gear_save_display_gear;
    bool     gear_long_handled;
} hand_gear_context_t;

static hand_gear_context_t hand_gear_;
/** @brief 底部复位手势及其显示状态。 */
typedef struct hand_reset_context {
    uint32_t down_at_bottom_since_ms;
    uint32_t reset_display_sample_ms;
    bool     reset_display_active;
    bool     reset_reported_for_press;
} hand_reset_context_t;

static hand_reset_context_t hand_reset_;
/** @brief 手控显示缓存、提示期限与日志节流。 */
typedef struct hand_display_context {
    uint32_t follow_display_until_ms;
    uint32_t child_lock_display_until_ms;
    /* 手控器任务完成按键采样、门限和显示刷新。 */
    uint32_t resource_logged_ms;
    char     last_display_text[4];
    uint8_t  last_decimal_point_mask;
    uint8_t  last_fault_display_code; /**< 最近一次已打印日志的故障码，0 表示无故障。 */
    bool     follow_display_valid;
    bool     child_lock_display_active;
} hand_display_context_t;

static hand_display_context_t hand_display_ = {
    .last_display_text = { ' ', ' ', ' ', '\0' },
};
/* SW5 手势只由手控器任务推进，不在按键路径执行 BLE 编码或 NVS 操作。 */
static struct {
    uint32_t pressed_ms;
    uint32_t flash_started_ms;
    bool     armed;
    bool     handled;
    bool     flashing;
    bool     direct_cleared;
    bool     mesh_left;
} unpair_gesture_;

/* 发布统一命令，所有输入源共用相同控制路径。 */
static void publish_command(const app_command_t *source_command)
{
    if (source_command == NULL) {
        return;
    }
    app_command_t command = *source_command;
    command.source        = APP_SOURCE_HAND_CONTROLLER;
    (void)app_exchange_command(&command);
}

/* 构造并发布一条手控器命令。 */
static void publish_simple_command(app_command_type_t type, int32_t int_value, bool bool_value)
{
    const app_command_t command = {
        .type         = type,
        .source       = APP_SOURCE_HAND_CONTROLLER,
        .int_value    = int_value,
        .bool_value   = bool_value,
        .intent_flags = type == APP_CMD_DESK_GEAR_SAVE ? APP_INTENT_LOCAL_SAVE_INDICATION : 0U,
    };
    publish_command(&command);
}

/* 按住方向键期间续发运动请求，确保控制入口就绪后无需松开再按。 */
static void refresh_direction_hold(uint32_t now_ms)
{
    if (hand_input_.gesture.child_locked || hand_input_.gesture.wait_all_released) {
        return;
    }
    const uint8_t direction_mask = (uint8_t)(hand_input_.stable_mask & (APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3));
    if (direction_mask != APP_HAND_KEY_SW1 && direction_mask != APP_HAND_KEY_SW3) {
        return;
    }
    if (hand_input_.direction_refresh_ms != 0U &&
        now_ms - hand_input_.direction_refresh_ms < HAND_DIRECTION_REFRESH_MS) {
        return;
    }
    hand_input_.direction_refresh_ms = now_ms;
    publish_simple_command(direction_mask == APP_HAND_KEY_SW1 ? APP_CMD_DESK_UP : APP_CMD_DESK_DOWN, 0, true);
}

/* 在保存成功后的限定时段内刷新 5-X 闪烁，结束或无反馈时返回 false。 */
static bool update_gear_save_flash(uint32_t now_ms)
{
    if (hand_gear_.gear_save_display_gear == 0U) {
        return false;
    }
    const uint32_t phase = (now_ms - hand_gear_.gear_save_flash_started_ms) / HAND_GEAR_SAVE_FLASH_PHASE_MS;
    if (phase >= HAND_GEAR_SAVE_FLASH_COUNT * 2U) {
        hand_gear_.gear_save_display_gear = 0U;
        return false;
    }
    char text[4] = { ' ', ' ', ' ', '\0' };
    if ((phase & 1U) == 0U) {
        text[0] = '5';
        text[1] = '-';
        text[2] = (char)('0' + hand_gear_.gear_save_display_gear);
    }
    // 档位保存反馈不点亮小数点。
    (void)hand_input_.keypad->display(text, 0U);
    return true;
}

/* 轮询控制层保存成功序号，并在新事件到达时启动三次闪烁。 */
static void poll_gear_save_result(uint32_t now_ms)
{
    uint8_t  gear     = 0U;
    uint32_t sequence = 0U;
    if (!app_exchange_read_hand_save(&gear, &sequence) || sequence == hand_gear_.gear_save_sequence) {
        return;
    }
    hand_gear_.gear_save_sequence = sequence;
    if (gear >= 1U && gear <= 3U) {
        hand_gear_.gear_save_display_gear     = gear;
        hand_gear_.gear_save_flash_started_ms = now_ms;
        APP_LOGD(TAG, "Gear save display gear=%u", (unsigned)gear);
    }
}

/* 在桌高到底并持续按下降键满五秒后进入 RST；收到新高度样本即恢复桌高。 */
static void update_reset_display_state(const desk_snapshot_t *desk, uint32_t now_ms)
{
    if (hand_reset_.reset_display_active && desk != NULL && desk->height_valid &&
        (int32_t)(desk->sampled_ms - hand_reset_.reset_display_sample_ms) > 0) {
        hand_reset_.reset_display_active = false;
        APP_LOGI(TAG, "Desk reset display restored by fresh height sample");
    }
    // 新键位下降键为 SW3，这里沿用 origin/main 的到底判定逻辑但必须换成 SW3，否则 RST 永不触发。
    const bool down_pressed = (hand_input_.stable_mask & APP_HAND_KEY_SW3) != 0U;
    if (!down_pressed) {
        hand_reset_.down_at_bottom_since_ms  = 0U;
        hand_reset_.reset_reported_for_press = false;
        return;
    }
    if (desk == NULL || !desk->height_valid || desk->height_mm > HAND_DESK_BOTTOM_HEIGHT_MM) {
        hand_reset_.down_at_bottom_since_ms = 0U;
        return;
    }
    if (hand_reset_.down_at_bottom_since_ms == 0U) {
        hand_reset_.down_at_bottom_since_ms = now_ms;
    }
    if (!hand_reset_.reset_reported_for_press && now_ms - hand_reset_.down_at_bottom_since_ms >= HAND_RESET_HOLD_MS) {
        hand_reset_.reset_reported_for_press = true;
        hand_reset_.reset_display_active     = true;
        hand_reset_.reset_display_sample_ms  = desk->sampled_ms;
        hand_display_.follow_display_valid   = false;
        APP_LOGI(TAG, "Desk reset mode entered height_mm=%ld", (long)desk->height_mm);
    }
}

/* 启动童锁 LOC 提示窗口，2 秒内数码管独占显示后回落桌高。 */
static void begin_child_lock_display(uint32_t now_ms)
{
    hand_display_.child_lock_display_active   = true;
    hand_display_.child_lock_display_until_ms = now_ms + HAND_CHILD_LOCK_DISPLAY_MS;
    APP_LOGD(TAG, "Child lock display started until_ms=%lu", (unsigned long)hand_display_.child_lock_display_until_ms);
}

/* 显示优先级：清配对 bLE、童锁 LOC、RST、桌面故障短提示、档位保存反馈、随动状态，否则显示变精度桌高。 */
static void update_display(uint32_t now_ms)
{
    if (unpair_gesture_.flashing) {
        const uint32_t phase = (now_ms - unpair_gesture_.flash_started_ms) / HAND_UNPAIR_FLASH_MS;
        if (phase < HAND_UNPAIR_FLASH_PHASES) {
            (void)hand_input_.keypad->display((phase & 1U) == 0U ? "bLE" : "   ", 0U);
            return;
        }
        unpair_gesture_.flashing = false;
        APP_LOGD(TAG, "BLE unpair display finished phases=%u", (unsigned)phase);
    }
    // 童锁提示窗口：上锁成功或锁定期间任意按键触发，2 秒内独占显示 LOC，到期自动回落。
    if (hand_display_.child_lock_display_active) {
        if ((int32_t)(now_ms - hand_display_.child_lock_display_until_ms) < 0) {
            (void)hand_input_.keypad->display("LOC", 0U);
            return;
        }
        hand_display_.child_lock_display_active = false;
        APP_LOGD(TAG, "Child lock display finished");
    }
    desk_snapshot_t desk = { 0 };
    (void)app_exchange_read_desk(&desk);
    update_reset_display_state(&desk, now_ms);
    if (hand_reset_.reset_display_active) {
        (void)hand_input_.keypad->display("RST", 0U);
        return;
    }
    // 只提示桌面控制器故障；小桌板电机故障仍由 BLE/串口上报，暂不上三数码管。
    // 最近一次错误帧后固定窗口内短提示，窗口外回到桌高，不锁存故障。
    if (desk.error_valid && desk.error_code != 0U && now_ms - desk.error_sampled_ms <= HAND_DESK_FAULT_DISPLAY_MS) {
        const char *fault_text = desk.display_fault[0] != '\0' ? desk.display_fault : "ERR";
        if (hand_display_.last_fault_display_code != desk.error_code) {
            hand_display_.last_fault_display_code = desk.error_code;
            APP_LOGI(TAG, "Desk fault display code=0x%02X text=%s", (unsigned)desk.error_code, fault_text);
        }
        (void)hand_input_.keypad->display(fault_text, 0U);
        return;
    }
    if (!desk.error_valid || desk.error_code == 0U) {
        // 故障已清除时复位日志去重状态，下次同一故障仍能打印一次。
        hand_display_.last_fault_display_code = 0U;
    }
    if (update_gear_save_flash(now_ms)) {
        return;
    }
    if (hand_display_.follow_display_valid && (int32_t)(now_ms - hand_display_.follow_display_until_ms) < 0) {
        follow_service_status_t status  = { 0 };
        const bool              enabled = app_exchange_read_follow(&status) && status.follow_enabled;
        (void)hand_input_.keypad->display(enabled ? "ON " : "OFF", 0U);
        return;
    }
    hand_display_.follow_display_valid = false;
    char    text[4]                    = { ' ', ' ', ' ', '\0' };
    uint8_t decimal_point_mask         = 0U;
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
    if (hand_display_.last_decimal_point_mask != decimal_point_mask ||
        memcmp(hand_display_.last_display_text, text, sizeof(hand_display_.last_display_text)) != 0) {
        APP_LOGD(
            TAG, "Display height_mm=%ld text=%s dp_mask=0x%02X", (long)desk.height_mm, text,
            (unsigned)decimal_point_mask);
        memcpy(hand_display_.last_display_text, text, sizeof(hand_display_.last_display_text));
        hand_display_.last_decimal_point_mask = decimal_point_mask;
    }
    (void)hand_input_.keypad->display(text, decimal_point_mask);
}

/* 第一次短按松手显示当前随动状态，窗口内第二次短按松手切换模式。 */
static void handle_follow_press(uint32_t now_ms)
{
    if (hand_reset_.reset_display_active) {
        return;
    }
    follow_service_status_t status = { 0 };
    if (!app_exchange_read_follow(&status)) {
        return;
    }
    if (hand_input_.gesture.follow_toggle_armed && hand_display_.follow_display_valid &&
        (int32_t)(now_ms - hand_display_.follow_display_until_ms) < 0) {
        const bool next_enabled = !status.follow_enabled;
        publish_simple_command(APP_CMD_FOLLOW_SET, 0, next_enabled);
        hand_input_.gesture.follow_toggle_armed = false;
        APP_LOGD(TAG, "Follow toggle requested enabled=%u", (unsigned)next_enabled);
    } else {
        hand_input_.gesture.follow_toggle_armed = true;
        APP_LOGD(TAG, "Follow mode preview enabled=%u", (unsigned)status.follow_enabled);
    }
    hand_display_.follow_display_valid    = true;
    hand_display_.follow_display_until_ms = now_ms + HAND_FOLLOW_STATUS_DISPLAY_MS;
}

/* 单次长按同时提交直连清配对和 Mesh 退网，两项完成后再显示成功。 */
static void trigger_ble_clear(uint32_t now_ms)
{
    (void)now_ms;
    unpair_gesture_.handled                 = true;
    unpair_gesture_.flashing                = false;
    unpair_gesture_.direct_cleared          = false;
    unpair_gesture_.mesh_left               = false;
    hand_input_.gesture.follow_toggle_armed = false;
    hand_display_.follow_display_valid      = false;
    hand_gear_.gear_save_display_gear       = 0U;
    hand_reset_.reset_display_active        = false;
    const app_status_t direct_error         = ble_access_request_unpair();
    const app_status_t mesh_error           = ble_access_request_mesh_reset();
    unpair_gesture_.mesh_left               = mesh_error == APP_ERR_NOT_SUPPORTED;
    APP_LOGI(
        TAG, "BLE clear gesture key=SW5 direct=%s mesh=%s", app_status_name(direct_error), app_status_name(mesh_error));
}

/* 组合键取消本次 SW5 手势，避免松手后误触随动或清配对。 */
static void tick_follow_press(uint32_t now_ms)
{
    if (!unpair_gesture_.armed) {
        return;
    }
    if (hand_input_.gesture.child_locked || hand_input_.gesture.wait_all_released ||
        hand_input_.stable_mask != APP_HAND_KEY_SW5) {
        unpair_gesture_.armed = false;
        APP_LOGD(TAG, "SW5 gesture cancelled mask=%u", (unsigned)hand_input_.stable_mask);
        return;
    }
    if (!unpair_gesture_.handled && now_ms - unpair_gesture_.pressed_ms >= HAND_UNPAIR_HOLD_MS) {
        trigger_ble_clear(now_ms);
    }
}

/* 把右列档位按键 SW2/SW4/SW6 映射为 1～3 档，其他按键返回 0。 */
static uint8_t gear_for_key(uint8_t key)
{
    if (key == APP_HAND_KEY_SW2) {
        return 1U;
    }
    if (key == APP_HAND_KEY_SW4) {
        return 2U;
    }
    return key == APP_HAND_KEY_SW6 ? 3U : 0U;
}

/* 记录档位键按下时刻，松开或达到 350 ms 时再决定短按或长按。 */
static void begin_gear_press(uint8_t key, uint32_t now_ms)
{
    hand_gear_.gear_press_key        = key;
    hand_gear_.gear_press_started_ms = now_ms;
    hand_gear_.gear_long_handled     = false;
    APP_LOGD(TAG, "Gear key armed gear=%u", (unsigned)gear_for_key(key));
}

/* 推进档位键短按运行和长按保存判定。 */
static void tick_gear_press(uint32_t now_ms)
{
    if (hand_gear_.gear_press_key == 0U) {
        return;
    }
    if (hand_input_.gesture.child_locked) {
        hand_gear_.gear_press_key = 0U;
        return;
    }
    const uint8_t gear = gear_for_key(hand_gear_.gear_press_key);
    if ((hand_input_.stable_mask & hand_gear_.gear_press_key) == 0U) {
        if (!hand_gear_.gear_long_handled) {
            const bool is_long_press = now_ms - hand_gear_.gear_press_started_ms >= HAND_GEAR_LONG_PRESS_MS;
            publish_simple_command(is_long_press ? APP_CMD_DESK_GEAR_SAVE : APP_CMD_DESK_GEAR_RUN, (int32_t)gear, true);
            APP_LOGD(TAG, "Gear release action gear=%u long=%u", (unsigned)gear, (unsigned)is_long_press);
        }
        hand_gear_.gear_press_key    = 0U;
        hand_gear_.gear_long_handled = false;
        return;
    }
    if (hand_input_.stable_mask != hand_gear_.gear_press_key) {
        hand_gear_.gear_press_key    = 0U;
        hand_gear_.gear_long_handled = false;
        return;
    }
    if (!hand_gear_.gear_long_handled && now_ms - hand_gear_.gear_press_started_ms >= HAND_GEAR_LONG_PRESS_MS) {
        publish_simple_command(APP_CMD_DESK_GEAR_SAVE, (int32_t)gear, true);
        hand_gear_.gear_long_handled = true;
        APP_LOGD(TAG, "Gear long press saved gear=%u", (unsigned)gear);
    }
}

/* 把按下或释放的按键掩码转换为英文名称，供按键日志使用。 */
static const char *key_name_for_mask(uint8_t mask)
{
    switch ((unsigned)mask) {
    case APP_HAND_KEY_SW1:
        return "up";
    case APP_HAND_KEY_SW3:
        return "down";
    case APP_HAND_KEY_SW2:
        return "gear1";
    case APP_HAND_KEY_SW4:
        return "gear2";
    case APP_HAND_KEY_SW6:
        return "gear3";
    case APP_HAND_KEY_SW5:
        return "follow";
    case APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3:
        return "up+down";
    default:
        return "combination";
    }
}

/* 按下按键时分发方向控制、档位或随动；童锁和切换释放门控期间不响应。 */
static void handle_press(uint8_t key, uint32_t now_ms)
{
    const uint8_t lock_chord    = (uint8_t)HAND_CHILD_LOCK_CHORD_MASK;
    const bool    is_lock_chord = (hand_input_.stable_mask & lock_chord) == lock_chord;
    const bool    is_blocked    = hand_input_.gesture.child_locked || hand_input_.gesture.wait_all_released;
    // 每个稳定按下边沿输出一次键名，blocked 表示本次输入被童锁或切换释放门控忽略。
    APP_LOGI(
        TAG, "Key pressed key=%s mask=0x%02X blocked=%u", key_name_for_mask(key), (unsigned)key, (unsigned)is_blocked);
    if (is_blocked || is_lock_chord) {
        // 童锁期间任意按键触发 LOC 提示；仅释放门控（未锁定）时不提示，避免解锁后误显示。
        if (hand_input_.gesture.child_locked) {
            begin_child_lock_display(now_ms);
        }
        return;
    }
    if (key == APP_HAND_KEY_SW1) {
        publish_simple_command(APP_CMD_DESK_UP, 0, true);
        hand_input_.last_reported_mask   = key;
        hand_input_.direction_refresh_ms = now_ms;
    } else if (key == APP_HAND_KEY_SW3) {
        publish_simple_command(APP_CMD_DESK_DOWN, 0, true);
        hand_input_.last_reported_mask   = key;
        hand_input_.direction_refresh_ms = now_ms;
    } else if (key == APP_HAND_KEY_SW2 || key == APP_HAND_KEY_SW4 || key == APP_HAND_KEY_SW6) {
        begin_gear_press(key, now_ms);
    } else if (key == APP_HAND_KEY_SW5) {
        // 短按延后到松手，保证长按不会先改变随动模式。
        unpair_gesture_.armed      = hand_input_.stable_mask == APP_HAND_KEY_SW5;
        unpair_gesture_.handled    = false;
        unpair_gesture_.pressed_ms = now_ms;
        APP_LOGD(TAG, "SW5 gesture armed=%u", (unsigned)unpair_gesture_.armed);
    } else {
        APP_LOGD(TAG, "Unsupported hand key combination mask=%u", (unsigned)key);
    }
}

/* SW5 松手补判两秒边界；短按保留首次预览、窗口内再次短按切换。 */
static void handle_release(uint8_t key, uint32_t now_ms)
{
    if ((key & APP_HAND_KEY_SW5) != 0U && unpair_gesture_.armed) {
        if (!hand_input_.gesture.child_locked && !hand_input_.gesture.wait_all_released && !unpair_gesture_.handled &&
            hand_input_.stable_mask == 0U) {
            if (now_ms - unpair_gesture_.pressed_ms >= HAND_UNPAIR_HOLD_MS) {
                trigger_ble_clear(now_ms);
            } else {
                handle_follow_press(now_ms);
            }
        }
        unpair_gesture_.armed = false;
    }
    // 每个稳定释放边沿输出一次键名，便于确认单键和组合键的触发时序。
    APP_LOGI(TAG, "Key released key=%s mask=0x%02X", key_name_for_mask(key), (unsigned)key);
    // 被童锁或切换释放门控屏蔽的按键没有产生本机运动，释放时不得打断远程动作。
    if (hand_input_.gesture.child_locked || hand_input_.gesture.wait_all_released) {
        return;
    }
    if ((key & (APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3)) != 0U) {
        publish_simple_command(APP_CMD_DESK_STOP, 0, false);
        hand_input_.last_reported_mask   = 0U;
        hand_input_.direction_refresh_ms = 0U;
    }
}

/* 切换童锁：锁定时停止本机动作并关闭随动，解锁只停止动作，重启默认解锁。 */
static void toggle_child_lock(uint32_t now_ms)
{
    const bool is_locked                  = !hand_input_.gesture.child_locked;
    hand_input_.gesture.child_locked      = is_locked;
    hand_input_.gesture.combo_handled     = true;
    hand_input_.gesture.wait_all_released = true;
    hand_input_.last_reported_mask        = 0U;
    hand_gear_.gear_press_key             = 0U;
    hand_gear_.gear_long_handled          = false;
    // 锁定和解锁都先停止本机发起的桌面与小桌板动作。
    publish_simple_command(APP_CMD_DESK_STOP, 0, false);
    publish_simple_command(APP_CMD_KEYBOARD_STOP, 0, false);
    if (is_locked) {
        // 锁定时关闭随动，解锁后不自动恢复；升降联动入口已删除。
        publish_simple_command(APP_CMD_FOLLOW_SET, 0, false);
        // 上锁成功立即显示 LOC 提示，解锁不显示。
        begin_child_lock_display(now_ms);
    }
    app_exchange_hand_lock(is_locked);
    APP_LOGI(TAG, "Child lock %s", is_locked ? "locked" : "unlocked");
}

/* 处理方向冲突和升+降组合键（KI1+KI2）长按童锁。 */
static void tick_gestures(uint32_t now_ms)
{
    const uint8_t lock_chord    = (uint8_t)HAND_CHILD_LOCK_CHORD_MASK;
    const bool    is_lock_chord = (hand_input_.stable_mask & lock_chord) == lock_chord;
    if (hand_input_.gesture.wait_all_released) {
        // 切换后等待全部按键释放，期间只屏蔽输入，不重复下发停止命令。
        if (hand_input_.stable_mask == 0U) {
            hand_input_.gesture.wait_all_released = false;
            hand_input_.gesture.combo_started_ms  = 0U;
            hand_input_.gesture.combo_handled     = false;
        }
        return;
    }
    if (is_lock_chord) {
        hand_input_.direction_refresh_ms = 0U;
        if (hand_input_.gesture.combo_started_ms == 0U) {
            hand_input_.gesture.combo_started_ms = now_ms;
            hand_input_.gesture.combo_handled    = false;
            // 组合键优先于普通按键，先停止动作再开始 3 秒计时。
            APP_LOGI(TAG, "Child lock chord armed keys=%s", key_name_for_mask(lock_chord));
            publish_simple_command(APP_CMD_DESK_STOP, 0, false);
            publish_simple_command(APP_CMD_KEYBOARD_STOP, 0, false);
            hand_input_.last_reported_mask   = 0U;
            hand_gear_.gear_press_key        = 0U;
            hand_gear_.gear_long_handled     = false;
            hand_input_.direction_refresh_ms = 0U;
        } else if (
            !hand_input_.gesture.combo_handled && now_ms - hand_input_.gesture.combo_started_ms >= HAND_LONG_PRESS_MS) {
            toggle_child_lock(now_ms);
        }
        return;
    }
    hand_input_.gesture.combo_started_ms = 0U;
    if (hand_input_.gesture.child_locked) {
        return;
    }
    if ((hand_input_.stable_mask & (APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3)) == APP_HAND_KEY_SW1 &&
        (hand_input_.last_reported_mask & APP_HAND_KEY_SW1) == 0U) {
        publish_simple_command(APP_CMD_DESK_UP, 0, true);
        hand_input_.last_reported_mask   = APP_HAND_KEY_SW1;
        hand_input_.direction_refresh_ms = now_ms;
    } else if (
        (hand_input_.stable_mask & (APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3)) == APP_HAND_KEY_SW3 &&
        (hand_input_.last_reported_mask & APP_HAND_KEY_SW3) == 0U) {
        publish_simple_command(APP_CMD_DESK_DOWN, 0, true);
        hand_input_.last_reported_mask   = APP_HAND_KEY_SW3;
        hand_input_.direction_refresh_ms = now_ms;
    }
}

/** @brief 手控器单写者步骤；10ms 到期由快池负责，不在成员内睡眠。 */
void hand_controller_step(uint32_t now_ms)
{
    poll_gear_save_result(now_ms);
    uint8_t raw_mask = 0U;
    (void)hand_input_.keypad->read_keys(&raw_mask);
    if (raw_mask != hand_input_.last_raw_mask) {
        hand_input_.last_raw_mask  = raw_mask;
        hand_input_.raw_changed_ms = now_ms;
    }
    if (now_ms - hand_input_.raw_changed_ms >= HAND_DEBOUNCE_MS && raw_mask != hand_input_.stable_mask) {
        const uint8_t pressed   = (uint8_t)(raw_mask & (uint8_t)~hand_input_.stable_mask);
        const uint8_t released  = (uint8_t)(hand_input_.stable_mask & (uint8_t)~raw_mask);
        hand_input_.stable_mask = raw_mask;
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
    tick_follow_press(now_ms);
    /* 仅在直连绑定清理和 Mesh 退网都确认完成后开始 bLE 闪烁。 */
    if (ble_access_take_unpair_success() != 0U) {
        unpair_gesture_.direct_cleared = true;
        APP_LOGI(TAG, "BLE direct bindings cleared");
    }
    if (ble_access_take_mesh_reset_success() != 0U) {
        unpair_gesture_.mesh_left = true;
        APP_LOGI(TAG, "BLE Mesh network left");
    }
    if (unpair_gesture_.handled && !unpair_gesture_.flashing && unpair_gesture_.direct_cleared &&
        unpair_gesture_.mesh_left) {
        unpair_gesture_.direct_cleared   = false;
        unpair_gesture_.mesh_left        = false;
        unpair_gesture_.flashing         = true;
        unpair_gesture_.flash_started_ms = now_ms;
        APP_LOGI(TAG, "BLE bindings cleared; display success");
    }
    update_display(now_ms);
    /* 复用现有任务栈，调试时观察两次以上资源统计确认最深路径余量。 */
    if (now_ms - hand_display_.resource_logged_ms >= 30000U) {
        hand_display_.resource_logged_ms = now_ms;
        APP_LOGD(
            TAG, "Resources heap=%u min_heap=%u stack_hwm=%u",
            (unsigned)osal_heap_free_bytes(OSAL_HEAP_BYTE_ACCESSIBLE),
            (unsigned)osal_heap_minimum_bytes(OSAL_HEAP_BYTE_ACCESSIBLE),
            (unsigned)osal_task_stack_high_water_mark(NULL));
    }
}

app_status_t hand_controller_start(const keypad_port_t *port)
{
    if (hand_input_.started) {
        return APP_OK;
    }
    if (!port || !port->start || !port->stop || !port->read_keys || !port->display) {
        return APP_ERR_INVALID_ARG;
    }
    hand_input_.keypad               = port;
    const app_status_t display_error = hand_input_.keypad->start();
    if (display_error != APP_OK) {
        return display_error;
    }
    hand_input_.started                       = true;
    hand_gear_.gear_press_key                 = 0U;
    hand_gear_.gear_long_handled              = false;
    hand_input_.direction_refresh_ms          = 0U;
    hand_reset_.down_at_bottom_since_ms       = 0U;
    hand_reset_.reset_display_sample_ms       = 0U;
    hand_reset_.reset_display_active          = false;
    hand_reset_.reset_reported_for_press      = false;
    hand_display_.follow_display_until_ms     = 0U;
    hand_display_.follow_display_valid        = false;
    hand_input_.gesture.follow_toggle_armed   = false;
    hand_display_.child_lock_display_active   = false;
    hand_display_.child_lock_display_until_ms = 0U;
    hand_display_.last_fault_display_code     = 0U;
    // 童锁不持久化，启动和重新启动均恢复解锁并同步到控制快照。
    memset(&unpair_gesture_, 0, sizeof(unpair_gesture_));
    APP_LOGD(TAG, "SW5 gesture reset bytes=%u", (unsigned)sizeof(unpair_gesture_));
    hand_input_.gesture.child_locked      = false;
    hand_input_.gesture.wait_all_released = false;
    hand_input_.gesture.combo_started_ms  = 0U;
    hand_input_.gesture.combo_handled     = false;
    app_exchange_hand_lock(false);
    uint8_t saved_gear = 0U;
    (void)app_exchange_read_hand_save(&saved_gear, &hand_gear_.gear_save_sequence);
    hand_gear_.gear_save_display_gear = 0U;
    hand_display_.resource_logged_ms  = 0U;

    if (!app_access_work_enable(APP_ACCESS_HAND)) {
        hand_input_.started = false;
        hand_input_.keypad->stop();
        return APP_ERR_NO_MEM;
    }
    return APP_OK;
}

void hand_controller_stop(void)
{
    if (!hand_input_.started) {
        return;
    }
    app_access_work_disable(APP_ACCESS_HAND);
    hand_input_.started               = false;
    hand_gear_.gear_press_key         = 0U;
    hand_gear_.gear_long_handled      = false;
    hand_input_.direction_refresh_ms  = 0U;
    hand_gear_.gear_save_display_gear = 0U;
    // 合并 origin/main：停止时同时清理 RST/随动显示状态和本地童锁状态。
    hand_reset_.down_at_bottom_since_ms     = 0U;
    hand_reset_.reset_display_active        = false;
    hand_reset_.reset_reported_for_press    = false;
    hand_display_.follow_display_valid      = false;
    hand_input_.gesture.follow_toggle_armed = false;
    hand_display_.last_fault_display_code   = 0U;
    hand_input_.gesture.child_locked        = false;
    // 停止时清除未到期的 LOC 提示窗口，重启后重新触发。
    hand_display_.child_lock_display_active = false;
    // 停止时丢弃未完成手势和显示，重启后重新计时。
    memset(&unpair_gesture_, 0, sizeof(unpair_gesture_));
    APP_LOGD(TAG, "SW5 gesture stopped status=%u", (unsigned)hand_input_.started);
    hand_input_.gesture.wait_all_released = false;
    app_exchange_hand_lock(false);
    hand_input_.keypad->stop();
}
