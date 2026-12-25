/**
 * @file desk_ble_frame.h
 * @brief 桌面 BLE Protobuf 分片编解码与有界重组接口。
 */
#ifndef DESK_BLE_FRAME_H
#define DESK_BLE_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DESK_BLE_MESSAGE_MAX_BYTES     8192U
#define DESK_BLE_FRAGMENT_MAX_BYTES    480U
#define DESK_BLE_FRAME_MAX_BYTES       509U
#define DESK_BLE_FRAGMENT_MAX_COUNT    64U
#define DESK_BLE_REASSEMBLY_TIMEOUT_MS 5000U
#define DESK_BLE_ATT_MTU_MIN_BYTES     160U
#define DESK_BLE_ATT_MTU_PREFERRED     512U

/** @brief 返回实际 ATT MTU 下的单帧值长度上限，低于协议要求时返回 0。 */
size_t desk_ble_frame_wire_limit(uint32_t att_mtu);

/** @brief 返回为帧头预留空间后的单片数据上限，低于协议要求时返回 0。 */
size_t desk_ble_frame_fragment_limit(uint32_t att_mtu);

/** @brief 一次发送的分片及其完整消息元数据。 */
typedef struct desk_ble_frame {
    uint64_t       transfer_id;    /**< 传输标识。 */
    uint32_t       fragment_index; /**< 从零开始的分片序号。 */
    uint32_t       fragment_count; /**< 分片总数。 */
    uint32_t       message_size;   /**< 完整消息的字节数。 */
    uint32_t       message_crc32c; /**< 完整消息的 CRC-32C。 */
    const uint8_t *fragment;       /**< 分片字节，生命周期由调用方管理。 */
    size_t         fragment_size;  /**< 分片字节数。 */
} desk_ble_frame_t;

/** @brief 调用方提供的编码输出缓冲。 */
typedef struct desk_ble_frame_output {
    uint8_t *bytes;    /**< 输出缓冲。 */
    size_t   capacity; /**< 缓冲容量，单位字节。 */
    size_t   size;     /**< 成功编码的字节数。 */
} desk_ble_frame_output_t;

/** @brief 单方向重组上下文，缓冲由调用方提供且不得在重组期间复用。 */
typedef struct desk_ble_reassembly {
    uint8_t *bytes;          /**< 完整消息缓冲。 */
    size_t   capacity;       /**< 缓冲容量，单位字节。 */
    size_t   size;           /**< 已收字节数。 */
    uint64_t transfer_id;    /**< 当前传输标识。 */
    uint64_t started_at_ms;  /**< 本次传输开始时的单调毫秒数。 */
    uint32_t fragment_count; /**< 当前分片总数。 */
    uint32_t next_index;     /**< 下一个预期分片序号。 */
    uint32_t message_size;   /**< 预期的完整消息字节数。 */
    uint32_t message_crc32c; /**< 预期的完整消息 CRC-32C。 */
    bool     active;         /**< 是否正在重组。 */
} desk_ble_reassembly_t;

/** @brief 重组输入；单调时间必须来自接收方本机。 */
typedef struct desk_ble_reassembly_input {
    const desk_ble_frame_t *frame;  /**< 已解码分片。 */
    uint64_t                now_ms; /**< 接收方单调时钟，单位毫秒。 */
} desk_ble_reassembly_input_t;

/** @brief 重组结果。 */
typedef enum desk_ble_reassembly_result {
    DESK_BLE_REASSEMBLY_ERROR    = -1, /**< 分片无效，当前传输已清除。 */
    DESK_BLE_REASSEMBLY_PENDING  = 0,  /**< 等待后续分片。 */
    DESK_BLE_REASSEMBLY_COMPLETE = 1,  /**< 缓冲包含通过 CRC 校验的完整消息。 */
} desk_ble_reassembly_result_t;

/** @brief 计算 Castagnoli CRC-32C，空输入使用长度零。 */
uint32_t desk_ble_crc32c(const uint8_t *bytes, size_t size);
/** @brief 将分片编码为 BLE characteristic value。 */
bool desk_ble_frame_encode(const desk_ble_frame_t *frame, desk_ble_frame_output_t *output);
/** @brief 解码 characteristic value；分片指针引用输入缓冲。 */
bool desk_ble_frame_decode(const uint8_t *bytes, size_t size, desk_ble_frame_t *frame);
/** @brief 清除当前传输并保留调用方提供的缓冲。 */
void desk_ble_reassembly_reset(desk_ble_reassembly_t *reassembly);
/** @brief 按顺序接收分片并校验长度与 CRC。 */
desk_ble_reassembly_result_t
desk_ble_reassembly_accept(desk_ble_reassembly_t *reassembly, const desk_ble_reassembly_input_t *input);

#ifdef __cplusplus
}
#endif

#endif /* !DESK_BLE_FRAME_H */
