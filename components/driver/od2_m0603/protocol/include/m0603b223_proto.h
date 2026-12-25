/**
 * @file m0603b223_proto.h
 * @brief M0603B_223 电机 10 字节 UART 协议编解码。
 */

#ifndef M0603B223_PROTO_H
#define M0603B223_PROTO_H

#include <stdbool.h>
#include <stdint.h>

#define M0603B223_PROTO_FRAME_SIZE 10U

typedef enum m0603b223_proto_command {
    M0603B223_PROTO_CMD_SET_ID_RESPONSE = 0x55,
    M0603B223_PROTO_CMD_CONTROL         = 0x64,
    M0603B223_PROTO_CMD_FEEDBACK        = 0x74,
    M0603B223_PROTO_CMD_SET_MODE        = 0xA0,
    M0603B223_PROTO_CMD_WRITE_SPEED_PI  = 0xBD,
    M0603B223_PROTO_CMD_QUERY_MODE      = 0x75,
    M0603B223_PROTO_CMD_QUERY_SPEED_PI  = 0xBE,
    M0603B223_PROTO_CMD_QUERY_VERSION   = 0xFD,
} m0603b223_proto_command_t;

typedef enum m0603b223_proto_mode {
    M0603B223_PROTO_MODE_OPEN_LOOP = 0x00,
    M0603B223_PROTO_MODE_CURRENT   = 0x01,
    M0603B223_PROTO_MODE_SPEED     = 0x02,
    M0603B223_PROTO_MODE_POSITION  = 0x03,
} m0603b223_proto_mode_t;

typedef enum m0603b223_proto_motor_action {
    M0603B223_PROTO_MOTOR_ENABLE  = 0x08,
    M0603B223_PROTO_MOTOR_DISABLE = 0x09,
} m0603b223_proto_motor_action_t;

typedef enum m0603b223_proto_feedback_type {
    M0603B223_PROTO_FEEDBACK_SPEED       = 0x01,
    M0603B223_PROTO_FEEDBACK_BUS_CURRENT = 0x02,
    M0603B223_PROTO_FEEDBACK_POSITION    = 0x03,
    M0603B223_PROTO_FEEDBACK_IQ_CURRENT  = 0x04,
} m0603b223_proto_feedback_type_t;

typedef enum m0603b223_proto_parse_result {
    M0603B223_PROTO_PARSE_INVALID = 0,
    M0603B223_PROTO_PARSE_ID,
    M0603B223_PROTO_PARSE_CONTROL,
    M0603B223_PROTO_PARSE_FEEDBACK,
    M0603B223_PROTO_PARSE_MODE,
    M0603B223_PROTO_PARSE_SPEED_PI,
    M0603B223_PROTO_PARSE_SPEED_PI_CONFIG,
    M0603B223_PROTO_PARSE_VERSION,
} m0603b223_proto_parse_result_t;

typedef struct m0603b223_proto_telemetry {
    uint8_t  command;
    int16_t  feedback_1_raw;
    int16_t  feedback_2_raw;
    uint8_t  acceleration_time_ms_per_rpm;
    int8_t   temperature_c;
    uint8_t  fault_code;
    int32_t  revolutions;
    uint16_t position_raw;
    uint8_t  mode;
    uint8_t  motor_state_raw;
    bool     motor_enabled;
    uint8_t  speed_pi_selector;
    uint32_t speed_pi_value;
    uint8_t  version_year;
    uint8_t  version_month;
    uint8_t  version_day;
    uint8_t  motor_model;
    uint8_t  software_version;
    uint8_t  hardware_version;
} m0603b223_proto_telemetry_t;

/** @brief 计算 CRC-8/MAXIM，输入不含 CRC 字节。 */
uint8_t m0603b223_proto_crc8_maxim(const uint8_t *data, uint8_t length);

typedef struct m0603b223_control_request {
    uint8_t motor_id;
    int16_t setpoint;
    bool    brake;
    uint8_t feedback_1_type;
    uint8_t feedback_2_type;
    uint8_t acceleration_ms_per_rpm;
} m0603b223_control_request_t;

/** @brief 构造速度/电流/位置给定帧。 */
bool m0603b223_proto_build_control(const m0603b223_control_request_t *request, uint8_t *frame);

/** @brief 构造查询帧。 */
bool m0603b223_proto_build_query(uint8_t motor_id, m0603b223_proto_command_t command, uint8_t *frame);

/** @brief 构造电机 ID 设置帧。 */
bool m0603b223_proto_build_set_id(uint8_t motor_id, uint8_t *frame);

/** @brief 构造模式设置帧。 */
bool m0603b223_proto_build_set_mode(uint8_t motor_id, m0603b223_proto_mode_t mode, uint8_t *frame);

/** @brief 构造电机使能或失能帧。 */
bool m0603b223_proto_build_motor_action(uint8_t motor_id, m0603b223_proto_motor_action_t action, uint8_t *frame);

typedef struct m0603b223_speed_pi_query {
    uint8_t motor_id;
    uint8_t segment;
    bool    integral;
} m0603b223_speed_pi_query_t;

/** @brief 构造指定速度段 P 或 I 参数只读查询帧。 */
bool m0603b223_proto_build_speed_pi_query(const m0603b223_speed_pi_query_t *request, uint8_t *frame);

typedef enum m0603b223_speed_pi_action {
    M0603B223_SPEED_PI_WRITE = 0,
    M0603B223_SPEED_PI_SAVE,
    M0603B223_SPEED_PI_RESET,
} m0603b223_speed_pi_action_t;

typedef struct m0603b223_speed_pi_config {
    uint8_t                     motor_id;
    uint8_t                     segment;
    bool                        integral;
    uint32_t                    value;
    m0603b223_speed_pi_action_t action;
} m0603b223_speed_pi_config_t;

/** @brief 构造速度环 PI 写入、保存或恢复默认帧。 */
bool m0603b223_proto_build_speed_pi_config(const m0603b223_speed_pi_config_t *request, uint8_t *frame);

/** @brief 校验并解析一帧 10 字节反馈。 */
m0603b223_proto_parse_result_t
m0603b223_proto_parse(const uint8_t *frame, uint8_t motor_id, m0603b223_proto_telemetry_t *telemetry);

#endif /* !M0603B223_PROTO_H */
