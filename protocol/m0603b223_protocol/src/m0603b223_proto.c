/**
 * @file m0603b223_proto.c
 * @brief M0603B_223 电机协议帧构造、CRC 校验和反馈解析。
 */

#include "m0603b223_proto.h"

#include <stddef.h>

#define M0603B223_PROTO_CRC_POLYNOMIAL 0x8CU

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

/** @brief 读取大端有符号 32 位整数。 */
static int32_t read_i32_be(const uint8_t *data)
{
    const uint32_t value =
        ((uint32_t)data[0] << 24U) | ((uint32_t)data[1] << 16U) | ((uint32_t)data[2] << 8U) | data[3];
    return value <= INT32_MAX ? (int32_t)value : -1 - (int32_t)(UINT32_MAX - value);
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
    if (frame == NULL || request == NULL) {
        return false;
    }
    clear_frame(frame);
    frame[0] = request->motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_CONTROL;
    frame[2] = (uint8_t)(((uint16_t)request->setpoint >> 8U) & 0xFFU);
    frame[3] = (uint8_t)((uint16_t)request->setpoint & 0xFFU);
    frame[4] = 0x01U;
    frame[5] = 0x02U;
    frame[6] = 0U;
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
    if (frame == NULL || (mode != M0603B223_PROTO_MODE_OPEN_LOOP && mode != M0603B223_PROTO_MODE_SPEED &&
                          mode != M0603B223_PROTO_MODE_POSITION)) {
        return false;
    }
    clear_frame(frame);
    frame[0] = motor_id;
    frame[1] = (uint8_t)M0603B223_PROTO_CMD_SET_MODE;
    frame[2] = (uint8_t)mode;
    frame[9] = m0603b223_proto_crc8_maxim(frame, 9U);
    return true;
}

m0603b223_proto_parse_result_t
m0603b223_proto_parse(const uint8_t *frame, uint8_t motor_id, m0603b223_proto_telemetry_t *telemetry)
{
    if (frame == NULL || telemetry == NULL || frame[0] != motor_id ||
        m0603b223_proto_crc8_maxim(frame, 9U) != frame[9]) {
        return M0603B223_PROTO_PARSE_INVALID;
    }
    *telemetry         = (m0603b223_proto_telemetry_t){ 0 };
    telemetry->command = frame[1];
    switch (frame[1]) {
    case M0603B223_PROTO_CMD_CONTROL: {
        const uint16_t speed   = read_u16_be(&frame[2]);
        telemetry->speed_raw   = speed <= INT16_MAX ? (int16_t)speed : (int16_t)(-1 - (int32_t)(UINT16_MAX - speed));
        telemetry->current_raw = read_u16_be(&frame[4]);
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
        if (frame[2] != M0603B223_PROTO_MODE_OPEN_LOOP && frame[2] != M0603B223_PROTO_MODE_SPEED &&
            frame[2] != M0603B223_PROTO_MODE_POSITION) {
            return M0603B223_PROTO_PARSE_INVALID;
        }
        telemetry->mode = frame[2];
        return M0603B223_PROTO_PARSE_MODE;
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
