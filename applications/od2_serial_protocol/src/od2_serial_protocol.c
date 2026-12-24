/**
 * @file od2_serial_protocol.c
 * @brief 在 USB Serial/JTAG 上收发 D2 二进制帧，并复用 console 的字节读取通道。
 *
 * 帧格式：`AA 55 | LEN | CMD | PAYLOAD | CRC16(小端)`，CRC 覆盖 LEN 到 PAYLOAD。
 * 文本日志走 stdout，二进制帧走 od2_serial_port 原始字节接口，避免行尾转换改写帧内容。
 */
#include "od2_serial_protocol.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_console.h"
#include "od2_contracts.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_keyboard.h"
#include "od2_pressure_guard.h"
#include "od2_serial_port.h"
#include "od2_sys_notify_bridge.h"
#include "od2_tof_service.h"
#include "sys_notify.h"

enum {
    PROTOCOL_TASK_STACK_BYTES = 4096U,
    PROTOCOL_TASK_PRIORITY = 3U,
    PROTOCOL_PERIOD_MS = 10U, /**< 状态帧周期与压力膜 10 ms 采样对齐。 */
    FRAME_MAX_BYTES = 65U,
    /* 43 字节基础状态 + 15 字节压力膜遥测（43..57）+ 1 字节桌面故障码（58），总长 59。 */
    STATE_PAYLOAD_BYTES = 59U,
    FRAME_HEADER_BYTES = 2U,
    FRAME_CRC_BYTES = 2U,
    FRAME_PREFIX_BYTES = 2U,
    FRAME_WRITE_TIMEOUT_MS = 10U,
    WRITE_ERROR_LOG_INTERVAL_US = 1000000,
};

#define FRAME_HEAD_0        0xAAU
#define FRAME_HEAD_1        0x55U
#define FRAME_CMD_STATE     0x01U
#define FRAME_CMD_COMMAND   0x10U
#define FRAME_CMD_ACK       0x81U
#define FRAME_CMD_ERROR     0x82U
#define COMMAND_ID_POSITION 0x07U
/* 0x10 设置 Iq 绝对阈值；0x11 为 Iq 突变阈值，本分支未接入，保留编号仅用于回不支持。 */
#define COMMAND_ID_COLLISION_THRESHOLD 0x10U
#define COMMAND_ID_COLLISION_DELTA 0x11U
/* 0x12 用一档/二档/三档语义设置 Iq 绝对阈值，避免上位机记忆原始值。 */
#define COMMAND_ID_STALL_LEVEL 0x12U
/* 0x13 用一档/二档/三档语义设置压力膜防撞触发偏差。 */
#define COMMAND_ID_PRESSURE_LEVEL 0x13U
/* 0x14/0x15 分别重新采集压力膜 A/B 路空载基准。 */
#define COMMAND_ID_PRESSURE_CALIBRATE_A 0x14U
#define COMMAND_ID_PRESSURE_CALIBRATE_B 0x15U

static const char *TAG = "od2_protocol";
static StaticTask_t s_task_control;
static StackType_t s_task_stack[PROTOCOL_TASK_STACK_BYTES / sizeof(StackType_t)];
static volatile TaskHandle_t s_task;
static volatile bool s_running;
static uint32_t s_sequence;
static portMUX_TYPE s_sequence_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_last_write_error_log_us;
/* 记录是否已打印过母线电流字段上线日志，避免 50 Hz 周期重复打印。 */
static bool s_bus_current_logged;
/* 记录上次上报给上位机的桌面故障码，用于变化时打印一次日志。 */
static uint8_t s_last_reported_desk_error_code;

typedef enum receive_state {
    RECEIVE_HEAD_0 = 0,
    RECEIVE_HEAD_1,
    RECEIVE_LENGTH,
    RECEIVE_BODY,
    RECEIVE_CRC_LOW,
    RECEIVE_CRC_HIGH,
} receive_state_t;

static receive_state_t s_receive_state;
static bool s_at_line_start = true;
static uint8_t s_receive_body[FRAME_MAX_BYTES];
static size_t s_receive_length;
static size_t s_receive_target;
static uint16_t s_receive_crc;

/* 计算 CRC16-CCITT-FALSE，覆盖 LEN、CMD 与 PAYLOAD。 */
static uint16_t crc16_ccitt_false(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t index = 0U; index < length; ++index) {
        crc ^= (uint16_t)data[index] << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* 小端写整数字段，避免依赖结构体对齐。 */
static void put_u16(uint8_t *buffer, size_t offset, uint16_t value)
{
    buffer[offset] = (uint8_t)(value & 0xFFU);
    buffer[offset + 1U] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *buffer, size_t offset, uint32_t value)
{
    for (size_t index = 0U; index < 4U; ++index) {
        buffer[offset + index] = (uint8_t)(value >> (8U * index));
    }
}

/* 把当前契约的浮点毫米换算为协议使用的微米整数，四舍五入避免显示抖动。 */
static int32_t millimeters_to_micrometers(float millimeters)
{
    return (int32_t)(millimeters * 1000.0F + (millimeters >= 0.0F ? 0.5F : -0.5F));
}

/* 写入失败限频告警，避免主机不读串口时每个周期都打印日志。 */
static void log_write_failure(esp_err_t error)
{
    const int64_t now_us = esp_timer_get_time();
    if (s_last_write_error_log_us != 0 &&
        now_us - s_last_write_error_log_us < (int64_t)WRITE_ERROR_LOG_INTERVAL_US) {
        return;
    }
    s_last_write_error_log_us = now_us;
    APP_LOGW(TAG, "Binary frame write failed: error=%d", (int)error);
}

/* 发送一帧；帧前补 CRLF 以保持行首同步，整帧通过二进制接口一次写出。 */
static void send_frame(uint8_t command, const uint8_t *payload, size_t payload_length)
{
    const size_t length = 1U + payload_length;
    if (length > FRAME_MAX_BYTES - FRAME_HEADER_BYTES - 1U - FRAME_CRC_BYTES) {
        return;
    }
    uint8_t line[FRAME_MAX_BYTES + FRAME_PREFIX_BYTES];
    line[0] = '\r';
    line[1] = '\n';
    line[FRAME_PREFIX_BYTES] = FRAME_HEAD_0;
    line[FRAME_PREFIX_BYTES + 1U] = FRAME_HEAD_1;
    line[FRAME_PREFIX_BYTES + 2U] = (uint8_t)length;
    line[FRAME_PREFIX_BYTES + 3U] = command;
    if (payload_length > 0U && payload != NULL) {
        memcpy(&line[FRAME_PREFIX_BYTES + 4U], payload, payload_length);
    }
    const uint16_t crc = crc16_ccitt_false(&line[FRAME_PREFIX_BYTES + 2U], 1U + length);
    line[FRAME_PREFIX_BYTES + 4U + payload_length] = (uint8_t)(crc & 0xFFU);
    line[FRAME_PREFIX_BYTES + 5U + payload_length] = (uint8_t)(crc >> 8);
    const esp_err_t result = od2_serial_port_write_binary(
        line, FRAME_PREFIX_BYTES + 6U + payload_length, pdMS_TO_TICKS(FRAME_WRITE_TIMEOUT_MS));
    if (result != ESP_OK) {
        log_write_failure(result);
    }
}

/* 回复命令已受理。 */
static void send_ack(uint8_t command_id)
{
    const uint8_t payload[2] = { command_id, 0U };
    send_frame(FRAME_CMD_ACK, payload, sizeof(payload));
}

/* 回复命令被拒绝及错误码。 */
static void send_error(uint8_t command_id, uint8_t code)
{
    const uint8_t payload[2] = { command_id, code };
    send_frame(FRAME_CMD_ERROR, payload, sizeof(payload));
}

/* 组装并发送一帧状态；所有多字节字段按小端写入。 */
static void publish_state(void)
{
    od2_desk_snapshot_t desk = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    od2_tof_status_t tof = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    (void)od2_keyboard_snapshot(&keyboard);
    (void)od2_tof_service_get_status(&tof);

    const uint8_t desk_flags = (uint8_t)((desk.online ? 0x01U : 0U) | (desk.moving ? 0x02U : 0U) |
                                         (desk.height_valid ? 0x04U : 0U) | (desk.target_valid ? 0x08U : 0U) |
                                         (desk.error_valid ? 0x10U : 0U));
    /* bit8 为电机使能，当前分支快照没有该字段，恒按未使能输出。 */
    const uint16_t keyboard_flags =
        (uint16_t)((keyboard.online ? 0x001U : 0U) | (keyboard.origin_valid ? 0x002U : 0U) |
                   (keyboard.limit_active ? 0x004U : 0U) | (keyboard.moving ? 0x008U : 0U) |
                   (keyboard.homing_failed ? 0x010U : 0U) | (keyboard.outer_limit_reached ? 0x020U : 0U) |
                   (keyboard.fault ? 0x040U : 0U) | ((keyboard.fault_code & 0x80U) != 0U ? 0x080U : 0U));
    const bool tof_present = tof.slot_count > 0U;
    const od2_tof_slot_t slot = tof_present ? tof.slots[0] : (od2_tof_slot_t){ 0 };
    const uint8_t tof_flags =
        (uint8_t)((slot.ready ? 0x01U : 0U) | (slot.sample_present ? 0x02U : 0U) |
                  (slot.distance_valid ? 0x04U : 0U) | (slot.too_close ? 0x08U : 0U) |
                  (slot.error_code != 0U ? 0x10U : 0U));
    const int32_t tof_mm = slot.distance_valid ? (int32_t)slot.distance_mm : -1;

    portENTER_CRITICAL(&s_sequence_lock);
    const uint32_t sequence = ++s_sequence;
    portEXIT_CRITICAL(&s_sequence_lock);
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    /* 当前契约速度是浮点 rpm，按协议 0.1 rpm 换算并四舍五入。 */
    const float speed_tenths = keyboard.velocity_rpm * 10.0F;

    uint8_t payload[STATE_PAYLOAD_BYTES] = { 0 };
    put_u32(payload, 0U, sequence);
    put_u32(payload, 4U, now_ms);
    put_u16(payload, 8U, (uint16_t)(int16_t)(desk.height_valid ? desk.height_mm : -1));
    put_u16(payload, 10U, (uint16_t)(int16_t)(desk.target_valid ? desk.target_mm : -1));
    payload[12] = desk_flags;
    /* 当前契约位置与速度为浮点毫米和 rpm，按协议偏移换算为微米与 0.1 rpm。 */
    put_u32(payload, 13U, (uint32_t)millimeters_to_micrometers(keyboard.position_mm));
    put_u32(payload, 17U, (uint32_t)millimeters_to_micrometers(keyboard.target_mm));
    put_u16(payload, 21U, (uint16_t)(int16_t)(speed_tenths >= 0.0F ? speed_tenths + 0.5F : speed_tenths - 0.5F));
    put_u16(payload, 23U, (uint16_t)(int16_t)keyboard.iq_current_raw);
    /* 偏移 25 复用为母线电流原始值，当前分支原 Iq 增量字段没有数据源。 */
    put_u16(payload, 25U, (uint16_t)(int16_t)keyboard.bus_current_raw);
    /* 首次收到非零母线原始值时打印一次，确认状态帧母线字段已上线。 */
    if (!s_bus_current_logged && keyboard.bus_current_raw != 0) {
        s_bus_current_logged = true;
        APP_LOGI(TAG, "State frame bus current online raw=%d", (int)keyboard.bus_current_raw);
    }
    /* 偏移 27 上报当前母线电流遇阻阈值，不再上报已停用的 Iq 阈值。 */
    put_u32(payload, 27U, (uint32_t)keyboard.speed_loop_stall_bus_current_raw);
    /* 偏移 31 的电机温度当前分支没有数据源，固定输出 0。 */
    payload[31] = 0U;
    payload[32] = keyboard.fault_code;
    put_u16(payload, 33U, keyboard_flags);
    put_u16(payload, 35U, (uint16_t)(int16_t)tof_mm);
    payload[37] = tof_flags;
    /* 偏移 38 原为保留字节，现上报遇阻档位 0～3；0 表示阈值不在档位表中。 */
    payload[38] = keyboard.speed_loop_stall_level;
    /* 偏移 39 的 Iq 突变阈值来自防撞改动，当前分支没有数据源，固定输出 0。 */
    put_u32(payload, 39U, 0U);
    /* 偏移 43..53 上报压力膜遥测：A/B 滤波值、基准、触发偏差与档位。 */
    od2_pressure_guard_snapshot_t pressure = { 0 };
    od2_pressure_guard_snapshot(&pressure);
    put_u16(payload, 43U, (uint16_t)pressure.filtered_a_raw);
    put_u16(payload, 45U, (uint16_t)pressure.filtered_b_raw);
    put_u16(payload, 47U, (uint16_t)pressure.baseline_a_raw);
    put_u16(payload, 49U, (uint16_t)pressure.baseline_b_raw);
    put_u16(payload, 51U, pressure.delta_raw);
    payload[53] = od2_pressure_level_from_delta_raw(pressure.delta_raw);
    /* 偏移 54..57 追加压力膜 A/B 原始 ADC 计数；-1 表示尚未取得或无效。 */
    put_u16(payload, 54U, (uint16_t)pressure.raw_a);
    put_u16(payload, 56U, (uint16_t)pressure.raw_b);
    /* 偏移 58 上报桌面控制器当前故障码（如 0x0E/0x0F 显示 H01），无故障固定为 0。 */
    const uint8_t desk_error_code = desk.error_valid ? desk.error_code : 0U;
    payload[58] = desk_error_code;
    if (desk_error_code != s_last_reported_desk_error_code) {
        APP_LOGI(TAG, "State frame desk fault code updated code=0x%02X", (unsigned)desk_error_code);
        s_last_reported_desk_error_code = desk_error_code;
    }
    send_frame(FRAME_CMD_STATE, payload, sizeof(payload));
}

/* 构造并发布一条控制命令；返回 false 表示系统通知不可用。 */
static bool publish_command(const od2_command_t *command)
{
    const sys_notify_publish_t publish = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
        .source_component = od2_notify_command_source(command->source),
        .payload = command,
        .payload_length = sizeof(*command),
    };
    return sys_notify_publish(&publish) == SYS_NOTIFY_RESULT_OK;
}

/* 发布命令并按结果回复。 */
static void dispatch_command(const od2_command_t *command, uint8_t command_id)
{
    if (publish_command(command)) {
        send_ack(command_id);
    } else {
        send_error(command_id, 2U);
    }
}

/* 从命令 payload 读取 32 位小端整数。 */
static bool read_i32(const uint8_t *body, size_t body_length, int32_t *value)
{
    if (body == NULL || value == NULL || body_length < 6U) {
        return false;
    }
    int32_t parsed = 0;
    memcpy(&parsed, &body[2], sizeof(parsed));
    *value = parsed;
    return true;
}

/* 从命令 payload 读取 32 位小端浮点。 */
static bool read_f32(const uint8_t *body, size_t body_length, float *value)
{
    if (body == NULL || value == NULL || body_length < 6U) {
        return false;
    }
    float parsed = 0.0F;
    memcpy(&parsed, &body[2], sizeof(parsed));
    *value = parsed;
    return true;
}

/* 处理桌面运动动作：0 stop、1 up、2 down、3 emergency_stop。 */
static void handle_desk_motion(uint8_t command_id, const uint8_t *body, size_t body_length)
{
    if (body_length < 3U) {
        send_error(command_id, 0U);
        return;
    }
    od2_command_t command = { .source = OD2_SOURCE_USB_CONSOLE };
    switch (body[2]) {
    case 1U:
        command.type = OD2_CMD_DESK_UP;
        command.bool_value = true;
        break;
    case 2U:
        command.type = OD2_CMD_DESK_DOWN;
        command.bool_value = true;
        break;
    case 0U:
        command.type = OD2_CMD_DESK_STOP;
        break;
    case 3U:
        command.type = OD2_CMD_DESK_EMERGENCY_STOP;
        break;
    default:
        send_error(command_id, 0U);
        return;
    }
    dispatch_command(&command, command_id);
}

/* 处理单个 32 位整数参数命令。 */
static void handle_int_command(uint8_t command_id, const uint8_t *body, size_t body_length,
                               od2_command_type_t type)
{
    int32_t value = 0;
    if (!read_i32(body, body_length, &value)) {
        send_error(command_id, 0U);
        return;
    }
    const od2_command_t command = {
        .type = type,
        .source = OD2_SOURCE_USB_CONSOLE,
        .int_value = value,
    };
    dispatch_command(&command, command_id);
}

/* 处理小桌板位置命令，参数为毫米浮点。 */
static void handle_keyboard_position(uint8_t command_id, const uint8_t *body, size_t body_length)
{
    float value = 0.0F;
    if (!read_f32(body, body_length, &value)) {
        send_error(command_id, 0U);
        return;
    }
    const od2_command_t command = {
        .type = OD2_CMD_KEYBOARD_POSITION,
        .source = OD2_SOURCE_USB_CONSOLE,
        .float_value = value,
    };
    dispatch_command(&command, command_id);
}

/* 处理无参数命令。 */
static void handle_empty_command(uint8_t command_id, od2_command_type_t type)
{
    const od2_command_t command = {
        .type = type,
        .source = OD2_SOURCE_USB_CONSOLE,
    };
    dispatch_command(&command, command_id);
}

/* 解析一帧完整命令帧；body[0] 为帧类型，body[1] 为命令 ID。 */
static void handle_command_frame(const uint8_t *body, size_t body_length)
{
    if (body_length < 2U || body[0] != FRAME_CMD_COMMAND) {
        send_error(0U, 3U);
        return;
    }
    const uint8_t command_id = body[1];
    switch (command_id) {
    case 0x01U:
        handle_desk_motion(command_id, body, body_length);
        break;
    case 0x02U:
        handle_int_command(command_id, body, body_length, OD2_CMD_DESK_HEIGHT);
        break;
    case 0x03U:
        handle_int_command(command_id, body, body_length, OD2_CMD_DESK_GEAR_RUN);
        break;
    case 0x04U:
        handle_int_command(command_id, body, body_length, OD2_CMD_DESK_GEAR_SAVE);
        break;
    case 0x05U:
        handle_int_command(command_id, body, body_length, OD2_CMD_DESK_SPEED_LIMIT);
        break;
    case 0x06U:
        handle_int_command(command_id, body, body_length, OD2_CMD_DESK_RUN_SPEED);
        break;
    case COMMAND_ID_POSITION:
        handle_keyboard_position(command_id, body, body_length);
        break;
    case 0x08U:
        handle_int_command(command_id, body, body_length, OD2_CMD_KEYBOARD_SPEED);
        break;
    case 0x09U:
        handle_int_command(command_id, body, body_length, OD2_CMD_KEYBOARD_ACCELERATION);
        break;
    case 0x0AU:
        handle_empty_command(command_id, OD2_CMD_KEYBOARD_STOP);
        break;
    case 0x0BU:
        handle_empty_command(command_id, OD2_CMD_KEYBOARD_EMERGENCY_STOP);
        break;
    case 0x0CU:
        handle_empty_command(command_id, OD2_CMD_KEYBOARD_HOME);
        break;
    case 0x0DU:
        handle_empty_command(command_id, OD2_CMD_KEYBOARD_CLEAR_FAULT);
        break;
    case 0x0EU:
        publish_state();
        send_ack(command_id);
        break;
    case COMMAND_ID_COLLISION_THRESHOLD:
        handle_int_command(command_id, body, body_length, OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT);
        break;
    case COMMAND_ID_COLLISION_DELTA:
        /* 本分支未接入 Iq 突变阈值，按不支持回复，避免修改电机侧契约。 */
        APP_LOGW(TAG, "Command 0x11 collision delta unsupported on this build");
        send_error(command_id, 1U);
        break;
    case COMMAND_ID_STALL_LEVEL:
        handle_int_command(command_id, body, body_length, OD2_CMD_KEYBOARD_STALL_LEVEL);
        break;
    case COMMAND_ID_PRESSURE_LEVEL:
        handle_int_command(command_id, body, body_length, OD2_CMD_PRESSURE_LEVEL);
        break;
    case COMMAND_ID_PRESSURE_CALIBRATE_A:
        handle_empty_command(command_id, OD2_CMD_PRESSURE_CALIBRATE_A);
        break;
    case COMMAND_ID_PRESSURE_CALIBRATE_B:
        handle_empty_command(command_id, OD2_CMD_PRESSURE_CALIBRATE_B);
        break;
    default:
        send_error(command_id, 1U);
        break;
    }
}

/* 接收状态机：逐字节组帧，返回 true 表示该字节已被协议消费。 */
static bool feed_byte(uint8_t byte)
{
    switch (s_receive_state) {
    case RECEIVE_HEAD_0:
        /* 只在行首把 0xAA 当候选帧头；日志正文里的 0xAA 继续进入文本行。 */
        if (byte == FRAME_HEAD_0 && s_at_line_start) {
            s_receive_state = RECEIVE_HEAD_1;
            return false;
        }
        s_at_line_start = byte == '\n';
        return false;
    case RECEIVE_HEAD_1:
        if (byte == FRAME_HEAD_1) {
            s_receive_state = RECEIVE_LENGTH;
            return true;
        }
        s_receive_state = RECEIVE_HEAD_0;
        s_at_line_start = byte == '\n';
        return false;
    case RECEIVE_LENGTH:
        if (byte == 0U || byte > FRAME_MAX_BYTES - FRAME_HEADER_BYTES - 1U - FRAME_CRC_BYTES) {
            s_receive_state = RECEIVE_HEAD_0;
            s_at_line_start = true;
            return true;
        }
        s_receive_target = byte;
        s_receive_length = 0U;
        s_receive_crc = 0U;
        s_receive_state = RECEIVE_BODY;
        return true;
    case RECEIVE_BODY:
        s_receive_body[s_receive_length++] = byte;
        if (s_receive_length >= s_receive_target) {
            s_receive_state = RECEIVE_CRC_LOW;
        }
        return true;
    case RECEIVE_CRC_LOW:
        s_receive_crc = byte;
        s_receive_state = RECEIVE_CRC_HIGH;
        return true;
    case RECEIVE_CRC_HIGH:
        s_receive_crc |= (uint16_t)byte << 8;
        s_receive_state = RECEIVE_HEAD_0;
        s_at_line_start = true;
        {
            uint8_t framed[FRAME_MAX_BYTES];
            framed[0] = (uint8_t)s_receive_target;
            memcpy(&framed[1], s_receive_body, s_receive_target);
            if (crc16_ccitt_false(framed, 1U + s_receive_target) == s_receive_crc) {
                handle_command_frame(s_receive_body, s_receive_target);
            } else {
                send_error(0U, 3U);
            }
        }
        return true;
    default:
        s_receive_state = RECEIVE_HEAD_0;
        s_at_line_start = true;
        return false;
    }
}

/* console 字节钩子：二进制帧字节不进入文本行。 */
static bool protocol_byte_handler(uint8_t byte)
{
    return feed_byte(byte);
}

/* 供 console 内置 proto 命令调用：开启或关闭协议任务。 */
static bool protocol_control(bool enabled)
{
    if (enabled) {
        return od2_serial_protocol_start() == ESP_OK;
    }
    od2_serial_protocol_stop();
    return true;
}

/* 协议主任务：固定 10 ms 输出一帧状态，停止后自删。 */
static void protocol_task(void *context)
{
    (void)context;
    while (s_running) {
        publish_state();
        vTaskDelay(pdMS_TO_TICKS(PROTOCOL_PERIOD_MS));
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t od2_serial_protocol_register(void)
{
    /* 默认关闭；把开关回调注入 console 内置 proto 命令。 */
    s_receive_state = RECEIVE_HEAD_0;
    s_at_line_start = true;
    od2_console_set_protocol_control(protocol_control);
    return ESP_OK;
}

esp_err_t od2_serial_protocol_start(void)
{
    if (s_running) {
        return ESP_OK;
    }
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_receive_state = RECEIVE_HEAD_0;
    s_at_line_start = true;
    /* 每次重新开启协议时重置母线字段上线日志标志，便于重新确认数据源。 */
    s_bus_current_logged = false;
    od2_console_set_byte_handler(protocol_byte_handler);
    s_running = true;
    s_task = xTaskCreateStatic(protocol_task, "od2_protocol",
                               PROTOCOL_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               PROTOCOL_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_running = false;
        od2_console_set_byte_handler(NULL);
        APP_LOGE(TAG, "Protocol task creation failed");
        return ESP_ERR_NO_MEM;
    }
    APP_LOGI(TAG, "Binary protocol started: period_ms=%u payload=%u",
             (unsigned int)PROTOCOL_PERIOD_MS, (unsigned int)STATE_PAYLOAD_BYTES);
    return ESP_OK;
}

void od2_serial_protocol_stop(void)
{
    if (!s_running) {
        return;
    }
    /* 先停接收，再让任务在下一个周期自行退出并删除。 */
    s_running = false;
    od2_console_set_byte_handler(NULL);
    APP_LOGI(TAG, "Binary protocol stopping");
}
