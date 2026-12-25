/**
 * @file desk_ble_message.h
 * @brief 桌面 BLE 消息信封的基础编码和解析接口。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 借用调用方缓冲的字节切片。 */
typedef struct desk_ble_bytes {
    const uint8_t *data; /**< 字节数据。 */
    size_t         size; /**< 字节数。 */
} desk_ble_bytes_t;

/** @brief 状态中的可选整数；present 为 false 表示增量帧未包含该字段。 */
typedef struct desk_ble_optional_i32 {
    int32_t value;
    bool    present;
} desk_ble_optional_i32_t;

/** @brief 状态中的可选无符号整数；present 为 false 表示增量帧未包含该字段。 */
typedef struct desk_ble_optional_u32 {
    uint32_t value;
    bool     present;
} desk_ble_optional_u32_t;

/** @brief 状态中的可选布尔值；present 为 false 表示增量帧未包含该字段。 */
typedef struct desk_ble_optional_bool {
    bool value;
    bool present;
} desk_ble_optional_bool_t;

/** @brief 状态中的可选浮点数；用于保留档位小桌板目标的协议精度。 */
typedef struct desk_ble_optional_double {
    double value;
    bool   present;
} desk_ble_optional_double_t;

/** @brief 状态中的可选字符串，引用输入缓冲或调用方存储。 */
typedef struct desk_ble_optional_text {
    desk_ble_bytes_t value;
    bool             present;
} desk_ble_optional_text_t;

/** @brief 原生升降桌状态。 */
typedef struct desk_ble_desk_state {
    desk_ble_optional_i32_t  position_mm;
    desk_ble_optional_i32_t  target_mm;
    desk_ble_optional_u32_t  motion;
    desk_ble_optional_bool_t moving;
    desk_ble_optional_u32_t  error_code;
    desk_ble_optional_u32_t  speed_limit;
    desk_ble_optional_u32_t  run_speed;
    desk_ble_optional_u32_t  current_gear;
    desk_ble_optional_text_t state_text;
    desk_ble_optional_text_t error_text;
} desk_ble_desk_state_t;

/** @brief 原生小桌板状态；ToF 距离和错误均为可选增量字段。 */
typedef struct desk_ble_keyboard_state {
    desk_ble_optional_i32_t  position_mm;
    desk_ble_optional_u32_t  motion;
    desk_ble_optional_bool_t moving;
    desk_ble_optional_bool_t follow_origin_confirmed;
    desk_ble_optional_u32_t  follow_safe_distance_mm;
    desk_ble_optional_u32_t  target_speed_rpm;
    desk_ble_optional_text_t motor_model;
    desk_ble_optional_i32_t  distance_1_mm;
    desk_ble_optional_i32_t  distance_2_mm;
    desk_ble_optional_i32_t  distance_3_mm;
    desk_ble_optional_u32_t  error_1;
    desk_ble_optional_u32_t  error_2;
    desk_ble_optional_u32_t  error_3;
    desk_ble_optional_text_t follow_status;
    desk_ble_optional_text_t follow_start_reason;
    desk_ble_optional_text_t move_error;
} desk_ble_keyboard_state_t;

/** @brief 原生步进参数和故障状态。 */
typedef struct desk_ble_stepper_state {
    desk_ble_optional_u32_t  speed_rpm;
    desk_ble_optional_u32_t  acceleration_ms_per_rpm;
    desk_ble_optional_bool_t enabled;
    desk_ble_optional_bool_t fault;
    desk_ble_optional_u32_t  error_code;
    desk_ble_optional_text_t fault_text;
} desk_ble_stepper_state_t;

/** @brief 原生档位状态；数组切片引用输入缓冲。 */
typedef struct desk_ble_gear_state {
    desk_ble_optional_bool_t sequence_active;
    desk_ble_optional_u32_t  sequence_phase;
    desk_ble_bytes_t         gear_heights_mm;
    desk_ble_bytes_t         keyboard_positions_mm;
} desk_ble_gear_state_t;

/** @brief 原生档位关联请求状态。 */
typedef struct desk_ble_gear_action_state {
    desk_ble_optional_u32_t    protocol;
    desk_ble_optional_text_t   request_id;
    desk_ble_optional_u32_t    gear;
    desk_ble_optional_i32_t    target_height_mm;
    desk_ble_optional_double_t target_keyboard_mm;
    desk_ble_optional_text_t   status;
    desk_ble_optional_text_t   error;
    desk_ble_optional_text_t   initial_error;
} desk_ble_gear_action_state_t;

/** @brief 当前通用链路支持的消息种类。 */
typedef enum desk_ble_message_kind {
    DESK_BLE_MESSAGE_NONE                   = 0, /**< 无有效消息。 */
    DESK_BLE_MESSAGE_COMMAND                = 1, /**< 旧业务命令。 */
    DESK_BLE_MESSAGE_GET_STATE              = 2, /**< 查询状态。 */
    DESK_BLE_MESSAGE_RESPONSE               = 3, /**< 命令回执。 */
    DESK_BLE_MESSAGE_STATE                  = 4, /**< 全量状态。 */
    DESK_BLE_MESSAGE_EVENT                  = 5, /**< 设备诊断事件。 */
    DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN  = 6, /**< 开始固件更新。 */
    DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK  = 7, /**< 传输入固件分块。 */
    DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH = 8, /**< 完成并切换固件。 */
} desk_ble_message_kind_t;

/** @brief 消息字段；所有切片编码时由调用方持有，解码时引用输入缓冲。 */
typedef struct desk_ble_message {
    desk_ble_message_kind_t      kind;             /**< 消息种类。 */
    uint64_t                     message_id;       /**< 当前方向本次启动内唯一的消息标识。 */
    uint64_t                     sent_at_ms;       /**< 发送方单调时间，单位毫秒。 */
    desk_ble_bytes_t             request_id;       /**< 命令或回执的请求标识。 */
    desk_ble_bytes_t             device_id;        /**< 状态所属设备标识。 */
    desk_ble_bytes_t             boot_id;          /**< 状态所属启动标识。 */
    uint64_t                     state_seq;        /**< 状态序号或回执中的状态序号。 */
    uint64_t                     base_state_seq;   /**< 增量状态所基于的全量状态序号。 */
    uint64_t                     sampled_at_ms;    /**< 状态采样单调时间，单位毫秒。 */
    bool                         online;           /**< 设备应用层在线状态。 */
    bool                         is_delta;         /**< true 表示只携带变化字段。 */
    desk_ble_optional_text_t     model;            /**< 整桌型号。 */
    uint32_t                     result;           /**< 命令回执结果枚举。 */
    desk_ble_bytes_t             error_code;       /**< 稳定错误码。 */
    desk_ble_bytes_t             error_message;    /**< 诊断文本。 */
    desk_ble_bytes_t             legacy_object;    /**< 已编码的 LegacyObject。 */
    desk_ble_bytes_t             event_code;       /**< 机器可读事件代码。 */
    desk_ble_bytes_t             event_detail;     /**< UTF-8 事件详情。 */
    desk_ble_bytes_t             event_request_id; /**< 可选的关联请求标识。 */
    desk_ble_bytes_t             update_id;        /**< 固件更新事务标识。 */
    desk_ble_bytes_t             component;        /**< 固件更新部件。 */
    desk_ble_bytes_t             image_version;    /**< 目标镜像版本。 */
    uint32_t                     image_size_bytes; /**< 目标镜像总字节数。 */
    desk_ble_bytes_t             image_sha256;     /**< 目标镜像 SHA-256。 */
    uint32_t                     chunk_offset;     /**< 当前分块在镜像中的偏移。 */
    desk_ble_bytes_t             chunk_data;       /**< 当前分块数据。 */
    desk_ble_desk_state_t        desk;             /**< 原生升降桌状态。 */
    desk_ble_keyboard_state_t    keyboard;         /**< 原生小桌板状态。 */
    desk_ble_stepper_state_t     stepper;          /**< 原生步进参数状态。 */
    desk_ble_gear_state_t        gear;             /**< 原生档位状态。 */
    desk_ble_gear_action_state_t gear_action;      /**< 原生档位请求状态。 */
    bool                         has_native_state; /**< 是否包含任一原生状态分组。 */
} desk_ble_message_t;

/** @brief 消息编码结果。 */
typedef struct desk_ble_message_output {
    uint8_t *data;     /**< 调用方提供的缓冲。 */
    size_t   capacity; /**< 缓冲容量。 */
    size_t   size;     /**< 已编码字节数。 */
} desk_ble_message_output_t;

/** @brief 编码支持的 DeskMessage；输入切片必须在本次调用期间有效。 */
bool desk_ble_message_encode(const desk_ble_message_t *message, desk_ble_message_output_t *output);
/** @brief 解码支持的 DeskMessage；输出切片的生命周期不超过输入缓冲。 */
bool desk_ble_message_decode(const uint8_t *bytes, size_t size, desk_ble_message_t *message);

#ifdef __cplusplus
}
#endif
