/**
 * @file m0603b223_proto.c
 * @brief M0603B_223 电机协议帧构造、CRC 校验和反馈解析。
 */

#include "m0603b223_proto.h"

#include <stddef.h>

#define M0603B223_PROTO_CRC_POLYNOMIAL 0x8CU
#define M0603B223_PROTO_SPEED_PI_SEGMENTS       8U
#define M0603B223_PROTO_SPEED_P_SELECTOR_BASE   0x50U
#define M0603B223_PROTO_SPEED_I_SELECTOR_BASE   0x51U

/** @brief 清空待构造的固定长度帧。 */
static void clear_frame(uint8_t *frame)
{
    for (uint8_t index = 0U; index < M0603B223_PROTO_FRAME_SIZE; ++index) {
        frame[index] = 0U;
    }
}

/** @brief 读取大端无符号 16 位整数。 */
static uint16_t read_u16_be(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

/** @brief 读取大端有符号 16 位整数。 */
static int16_t read_i16_be(const uint8_t *data)
{
    const uint16_t value = read_u16_be(data);
    return value <= INT16_MAX ? (int16_t)value : (int16_t)(-1 - (int32_t)(UINT16_MAX - value));
}

/** @brief 读取大端无符号 32 位整数。 */
static uint32_t read_u32_be(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24U) | ((uint32_t)data[1] << 16U) | ((uint32_t)data[2] << 8U) | data[3];
}

/** @brief 读取大端有符号 32 位整数。 */
static int32_t read_i32_be(const uint8_t *data)
{
    const uint32_t value = read_u32_be(data);
    return value <= INT32_MAX ? (int32_t)value : -1 - (int32_t)(UINT32_MAX - value);
}

/** @brief 判断反馈类型是否属于协议定义的控制反馈项。 */
static bool feedback_type_valid(uint8_t feedback_type)
{
    return feedback_type >= (uint8_t)M0603B223_PROTO_FEEDBACK_SPEED &&
           feedback_type <= (uint8_t)M0603B223_PROTO_FEEDBACK_IQ_CURRENT;
}

/** @brief 判断数值是否为协议定义的有效控制模式。 */
static bool mode_valid(uint8_t mode)
{
    return mode <= (uint8_t)M0603B223_PROTO_MODE_POSITION;
}

uint8_t m0603b223_proto_crc8_maxim(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;
    if (data == NULL) {
        return crc;
    }
    for (uint8_t index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x01U) != 0U ? (uint8_t)((crc >> 1U) ^ M0603B223_PROTO_CRC_POLYNOMIAL) : (uint8_t)(crc >> 1U);
        }
    }
    return crc;
}

bool m0603b223_proto_build_control(const m0603b223_control_request_t *request, uint8_t *frame)
{
    if (frame == NULL || request == NULL || !feedback_type_valid(request->feedback_1_type) ||
        !feedback_type_valid(request->feedback_2_type)) {
        return false;
    }
    clear_frame(frame);
    frame[0] = request->motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_CONTROL;
    frame[2] = (uint8_t)(((uint16_t)request->setpoint >> 8U) & 0xFFU);
    frame[3] = (uint8_t)((uint16_t)request->setpoint & 0xFFU);
    frame[4] = request->feedback_1_type;
    frame[5] = request->feedback_2_type;
    frame[6] = request->acceleration_ms_per_rpm;
    frame[7] = request->brake ? 0xFFU : 0U;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_query(uint8_t motor_id, m0603b223_proto_command_t command, uint8_t *frame)
{
    if (frame == NULL || (command != M0603B223_PROTO_CMD_FEEDBACK && command != M0603B223_PROTO_CMD_QUERY_MODE &&
                          command != M0603B223_PROTO_CMD_QUERY_VERSION)) {
        return false;
    }
    clear_frame(frame);
    frame[0] = motor_id;
    frame[1] = (uint8_t)command;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_set_id(uint8_t motor_id, uint8_t *frame)
{
    if (frame == NULL) {
        return false;
    }
    clear_frame(frame);
    frame[0] = 0xAAU;
    frame[1] = 0x55U;
    frame[2] = 0x53U;
    frame[3] = motor_id;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_set_mode(uint8_t motor_id, m0603b223_proto_mode_t mode, uint8_t *frame)
{
    if (frame == NULL || (mode != M0603B223_PROTO_MODE_OPEN_LOOP && mode != M0603B223_PROTO_MODE_CURRENT &&
                          mode != M0603B223_PROTO_MODE_SPEED && mode != M0603B223_PROTO_MODE_POSITION)) {
        return false;
    }
    clear_frame(frame);
    frame[0] = motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_SET_MODE;
    frame[2] = (uint8_t)mode;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_motor_action(uint8_t motor_id, m0603b223_proto_motor_action_t action, uint8_t *frame)
{
    if (frame == NULL || (action != M0603B223_PROTO_MOTOR_ENABLE && action != M0603B223_PROTO_MOTOR_DISABLE)) {
        return false;
    }
    clear_frame(frame);
    frame[0] = motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_SET_MODE;
    frame[2] = (uint8_t)action;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_speed_pi_query(const m0603b223_speed_pi_query_t *request, uint8_t *frame)
{
    if (request == NULL || frame == NULL || request->segment >= M0603B223_PROTO_SPEED_PI_SEGMENTS) {
        return false;
    }
    clear_frame(frame);
    frame[0] = request->motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_QUERY_SPEED_PI;
    frame[2] = (uint8_t)((request->integral ? M0603B223_PROTO_SPEED_I_SELECTOR_BASE
                                            : M0603B223_PROTO_SPEED_P_SELECTOR_BASE) +
                         2U * request->segment);
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

bool m0603b223_proto_build_speed_pi_config(const m0603b223_speed_pi_config_t *request, uint8_t *frame)
{
    if (request == NULL || frame == NULL) {
        return false;
    }
    clear_frame(frame);
    frame[0] = request->motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_WRITE_SPEED_PI;
    if (request->action == M0603B223_SPEED_PI_SAVE) {
        frame[2] = 0xFEU;
    } else if (request->action == M0603B223_SPEED_PI_RESET) {
        frame[2] = 0xFFU;
    } else if (request->action == M0603B223_SPEED_PI_WRITE && request->segment < M0603B223_PROTO_SPEED_PI_SEGMENTS &&
               (!request->integral || request->value <= UINT16_MAX)) {
        frame[2] = (uint8_t)((request->integral ? M0603B223_PROTO_SPEED_I_SELECTOR_BASE
                                                : M0603B223_PROTO_SPEED_P_SELECTOR_BASE) +
                             2U * request->segment);
        frame[3] = (uint8_t)((request->value >> 24U) & 0xFFU);
        frame[4] = (uint8_t)((request->value >> 16U) & 0xFFU);
        frame[5] = (uint8_t)((request->value >> 8U) & 0xFFU);
        frame[6] = (uint8_t)(request->value & 0xFFU);
    } else {
        return false;
    }
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

m0603b223_proto_parse_result_t
m0603b223_proto_parse(const uint8_t *frame, uint8_t motor_id, m0603b223_proto_telemetry_t *telemetry)
{
    if (frame == NULL || telemetry == NULL || m0603b223_proto_crc8_maxim(frame, 9U) != frame[9]) {
        return M0603B223_PROTO_PARSE_INVALID;
    }
    *telemetry         = (m0603b223_proto_telemetry_t){ 0 };
    if (frame[0] == 0xAAU && frame[1] == (uint8_t)M0603B223_PROTO_CMD_SET_ID_RESPONSE) {
        if (frame[2] != 0x53U || frame[3] != motor_id) {
            return M0603B223_PROTO_PARSE_INVALID;
        }
        telemetry->command    = frame[1];
        telemetry->fault_code = frame[8];
        return M0603B223_PROTO_PARSE_ID;
    }
    if (frame[0] != motor_id) {
        return M0603B223_PROTO_PARSE_INVALID;
    }
    telemetry->command = frame[1];
    switch (frame[1]) {
    case M0603B223_PROTO_CMD_CONTROL: {
        telemetry->feedback_1_raw = read_i16_be(&frame[2]);
        telemetry->feedback_2_raw = read_i16_be(&frame[4]);
        telemetry->acceleration_time_ms_per_rpm = frame[6];
        telemetry->temperature_c = frame[7] <= INT8_MAX ? (int8_t)frame[7] : (int8_t)(-1 - (UINT8_MAX - frame[7]));
        telemetry->fault_code    = frame[8];
        return M0603B223_PROTO_PARSE_CONTROL;
    }
    case M0603B223_PROTO_CMD_FEEDBACK:
        telemetry->revolutions  = read_i32_be(&frame[2]);
        telemetry->position_raw = read_u16_be(&frame[6]);
        telemetry->fault_code   = frame[8];
        return M0603B223_PROTO_PARSE_FEEDBACK;
    case M0603B223_PROTO_CMD_QUERY_MODE:
    case M0603B223_PROTO_CMD_SET_MODE:
        if (!mode_valid(frame[2]) && frame[2] != (uint8_t)M0603B223_PROTO_MOTOR_ENABLE &&
            frame[2] != (uint8_t)M0603B223_PROTO_MOTOR_DISABLE) {
            return M0603B223_PROTO_PARSE_INVALID;
        }
        telemetry->mode            = mode_valid(frame[2]) ? frame[2] : UINT8_MAX;
        telemetry->motor_state_raw = frame[3];
        telemetry->motor_enabled   = frame[3] == 0x01U;
        telemetry->fault_code      = frame[8];
        return M0603B223_PROTO_PARSE_MODE;
    case M0603B223_PROTO_CMD_QUERY_SPEED_PI:
        if (frame[2] < M0603B223_PROTO_SPEED_P_SELECTOR_BASE ||
            frame[2] > M0603B223_PROTO_SPEED_I_SELECTOR_BASE + 2U * (M0603B223_PROTO_SPEED_PI_SEGMENTS - 1U)) {
            return M0603B223_PROTO_PARSE_INVALID;
        }
        telemetry->speed_pi_selector = frame[2];
        telemetry->speed_pi_value    = read_u32_be(&frame[3]);
        return M0603B223_PROTO_PARSE_SPEED_PI;
    case M0603B223_PROTO_CMD_WRITE_SPEED_PI:
        if (frame[2] != 0xFEU && frame[2] != 0xFFU &&
            (frame[2] < M0603B223_PROTO_SPEED_P_SELECTOR_BASE ||
             frame[2] > M0603B223_PROTO_SPEED_I_SELECTOR_BASE +
                          2U * (M0603B223_PROTO_SPEED_PI_SEGMENTS - 1U))) {
            return M0603B223_PROTO_PARSE_INVALID;
        }
        telemetry->speed_pi_selector = frame[2];
        telemetry->speed_pi_value    = read_u32_be(&frame[3]);
        return M0603B223_PROTO_PARSE_SPEED_PI_CONFIG;
    case M0603B223_PROTO_CMD_QUERY_VERSION:
        telemetry->version_year     = frame[2];
        telemetry->version_month    = frame[3];
        telemetry->version_day      = frame[4];
        telemetry->motor_model      = frame[5];
        telemetry->software_version = frame[6];
        telemetry->hardware_version = frame[7];
        return M0603B223_PROTO_PARSE_VERSION;
    default:
        return M0603B223_PROTO_PARSE_INVALID;
    }
}
