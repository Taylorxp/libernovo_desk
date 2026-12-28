/**
 * @file ble_direct_tx.c
 * @brief 将原阻塞循环改为单写者的有界分片步骤，不跨调用保留借用的消息字段。
 */
#include "ble_direct_tx.h"
#include "app_log.h"
#include "desk_ble_frame.h"
#include "net_ble_host.h"

enum {
    TX_MESSAGE_BYTES    = 8192U,
    TX_FRAME_BYTES      = 509U,
    TX_RETRY_MS         = 5U,
    TX_RETRY_WINDOW_MS  = 100U,
    TX_FULL_INTERVAL_MS = 100U
};
static struct {
    bool     busy, paced, submitted;
    uint64_t transfer;
    size_t   size, capacity;
    uint32_t generation, crc, count, index, due, retry_deadline;
    uint8_t  message[TX_MESSAGE_BYTES], frame[TX_FRAME_BYTES];
} tx_;

/** @brief 不改变游标，检查能否接收下一条业务消息。 */
bool ble_direct_tx_busy(void)
{
    return tx_.busy;
}

/** @brief 放弃在途消息；缓冲区仍为静态所有。 */
void ble_direct_tx_reset(void)
{
    tx_.submitted = false;
    tx_.busy      = false;
}

/** @brief 先编码为独立字节串再占用游标，避免保存调用方栈或 cJSON 指针。 */
app_status_t ble_direct_tx_begin(const desk_ble_message_t *message, uint32_t generation, uint32_t now_ms)
{
    if (!message || tx_.busy || generation != net_ble_session_generation())
        return APP_ERR_INVALID_STATE;
    desk_ble_message_output_t output = { .data = tx_.message, .capacity = sizeof(tx_.message) };
    if (!desk_ble_message_encode(message, &output) || !output.size)
        return APP_ERR_INVALID_SIZE;
    const size_t capacity = desk_ble_frame_fragment_limit(net_ble_negotiated_mtu());
    if (!capacity)
        return APP_ERR_INVALID_SIZE;
    tx_.generation     = generation;
    tx_.capacity       = capacity;
    tx_.size           = output.size;
    tx_.transfer       = message->message_id;
    tx_.crc            = desk_ble_crc32c(output.data, output.size);
    tx_.count          = (uint32_t)((output.size + capacity - 1U) / capacity);
    tx_.index          = 0U;
    tx_.due            = now_ms;
    tx_.retry_deadline = now_ms + TX_RETRY_WINDOW_MS;
    tx_.paced          = message->kind == DESK_BLE_MESSAGE_STATE && !message->is_delta;
    tx_.busy           = true;
    return APP_OK;
}

/** @brief 构造游标当前一片；Host 只领取独立副本，不借用此暂存。 */
static app_status_t submit_fragment(void)
{
    const size_t            offset    = tx_.index * tx_.capacity;
    const size_t            remaining = tx_.size - offset;
    const desk_ble_frame_t  frame     = { .transfer_id    = tx_.transfer,
                                          .fragment_index = tx_.index,
                                          .fragment_count = tx_.count,
                                          .message_size   = (uint32_t)tx_.size,
                                          .message_crc32c = tx_.crc,
                                          .fragment       = tx_.message + offset,
                                          .fragment_size  = remaining > tx_.capacity ? tx_.capacity : remaining };
    desk_ble_frame_output_t encoded   = { .bytes = tx_.frame, .capacity = sizeof(tx_.frame) };
    return desk_ble_frame_encode(&frame, &encoded)
               ? net_ble_host_submit_notify(encoded.bytes, encoded.size, tx_.generation)
               : APP_FAIL;
}

/** @brief 每次最多尝试一片。提交成功仍是 WAIT；只能消费 Host 的真实 SDK 回执走到 DONE。 */
app_tx_result_t ble_direct_tx_step(uint32_t now_ms)
{
    if (!tx_.busy)
        return APP_TX_WAIT;
    app_status_t err;
    uint32_t     completed = now_ms;
    if (tx_.submitted) {
        if (!net_ble_host_take_notify(&err, &completed))
            return APP_TX_WAIT;
        tx_.submitted = false;
    } else {
        if (tx_.generation != net_ble_session_generation()) {
            ble_direct_tx_reset();
            return APP_TX_FAILED;
        }
        if ((int32_t)(now_ms - tx_.due) < 0)
            return APP_TX_WAIT;
        err = submit_fragment();
        if (err == APP_OK) {
            tx_.submitted = true;
            return APP_TX_WAIT;
        }
    }
    if (err == APP_ERR_NO_MEM && (int32_t)(completed - tx_.retry_deadline) < 0) {
        tx_.due = completed + TX_RETRY_MS;
        return APP_TX_WAIT;
    }
    if (err != APP_OK || tx_.generation != net_ble_session_generation()) {
        if (err != APP_ERR_INVALID_STATE)
            APP_LOGD("ble_direct_tx", "TX ended before completion err=%d", err);
        ble_direct_tx_reset();
        return APP_TX_FAILED;
    }
    if (++tx_.index == tx_.count) {
        ble_direct_tx_reset();
        return APP_TX_DONE;
    }
    tx_.due = completed + (tx_.paced ? TX_FULL_INTERVAL_MS : 0U);
    return APP_TX_WAIT;
}
