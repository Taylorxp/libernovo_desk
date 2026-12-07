/**
 * @file desk_ble_message.h
 * @brief 桌面 BLE 消息信封的基础编码和解析接口。
 */
#ifndef DESK_BLE_MESSAGE_H
#define DESK_BLE_MESSAGE_H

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
    desk_ble_message_kind_t kind;             /**< 消息种类。 */
    uint64_t                message_id;       /**< 当前方向本次启动内唯一的消息标识。 */
    uint64_t                sent_at_ms;       /**< 发送方单调时间，单位毫秒。 */
    desk_ble_bytes_t        request_id;       /**< 命令或回执的请求标识。 */
    desk_ble_bytes_t        device_id;        /**< 状态所属设备标识。 */
    desk_ble_bytes_t        boot_id;          /**< 状态所属启动标识。 */
    uint64_t                state_seq;        /**< 状态序号或回执中的状态序号。 */
    uint64_t                sampled_at_ms;    /**< 状态采样单调时间，单位毫秒。 */
    bool                    online;           /**< 设备应用层在线状态。 */
    uint32_t                result;           /**< 命令回执结果枚举。 */
    desk_ble_bytes_t        error_code;       /**< 稳定错误码。 */
    desk_ble_bytes_t        error_message;    /**< 诊断文本。 */
    desk_ble_bytes_t        legacy_object;    /**< 已编码的 LegacyObject。 */
    desk_ble_bytes_t        event_code;       /**< 机器可读事件代码。 */
    desk_ble_bytes_t        event_detail;     /**< UTF-8 事件详情。 */
    desk_ble_bytes_t        event_request_id; /**< 可选的关联请求标识。 */
    desk_ble_bytes_t        update_id;        /**< 固件更新事务标识。 */
    desk_ble_bytes_t        component;        /**< 固件更新部件。 */
    desk_ble_bytes_t        image_version;    /**< 目标镜像版本。 */
    uint32_t                image_size_bytes; /**< 目标镜像总字节数。 */
    desk_ble_bytes_t        image_sha256;     /**< 目标镜像 SHA-256。 */
    uint32_t                chunk_offset;     /**< 当前分块在镜像中的偏移。 */
    desk_ble_bytes_t        chunk_data;       /**< 当前分块数据。 */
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

#endif /* DESK_BLE_MESSAGE_H */
