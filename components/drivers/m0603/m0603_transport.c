/** @file m0603_transport.c @brief 有界 UART 发送 FIFO 与接收流重同步。 */
#include "m0603_transport.h"

#include <string.h>

#include "app_log.h"
#include "bsp_tray.h"

#define FRAME_INTERVAL_MS 10U
static const char *TAG = "m0603b223";

bool m0603_tx_enqueue(motor_tx_queue_t *queue, const uint8_t *frame)
{
    if (queue->count >= TX_QUEUE_CAPACITY) {
        APP_LOGW(TAG, "UART command queue full: command=0x%02x", (unsigned int)frame[1]);
        return false;
    }
    memcpy(queue->frames[queue->count++], frame, M0603B223_PROTO_FRAME_SIZE);
    return true;
}

bool m0603_tx_contains(const motor_tx_queue_t *queue, uint8_t id, uint8_t command)
{
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == id && queue->frames[index][1] == command)
            return true;
    }
    return false;
}

bool m0603_tx_contains_action(const motor_tx_queue_t *queue, uint8_t id, uint8_t command, uint8_t action)
{
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == id && queue->frames[index][1] == command && queue->frames[index][2] == action)
            return true;
    }
    return false;
}

bool m0603_tx_replace(motor_tx_queue_t *queue, const uint8_t *frame, uint8_t id, uint8_t command)
{
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == id && queue->frames[index][1] == command) {
            memcpy(queue->frames[index], frame, M0603B223_PROTO_FRAME_SIZE);
            return true;
        }
    }
    return m0603_tx_enqueue(queue, frame);
}

void m0603_tx_remove(motor_tx_queue_t *queue, uint8_t id, uint8_t command)
{
    for (uint8_t index = 0U; index < queue->count;) {
        if (queue->frames[index][0] == id && queue->frames[index][1] == command) {
            --queue->count;
            memmove(
                queue->frames[index], queue->frames[index + 1U],
                (size_t)(queue->count - index) * sizeof(queue->frames[0]));
        } else {
            ++index;
        }
    }
}

void m0603_tx_clear(motor_tx_queue_t *queue)
{
    queue->count = 0U;
}

bool m0603_tx_take_due(motor_tx_queue_t *queue, uint32_t now_ms, uint8_t *out)
{
    if (queue->count == 0U || (queue->sent && now_ms - queue->last_send_ms < FRAME_INTERVAL_MS))
        return false;
    memcpy(out, queue->frames[0], M0603B223_PROTO_FRAME_SIZE);
    --queue->count;
    memmove(queue->frames, queue->frames + 1, (size_t)queue->count * sizeof(queue->frames[0]));
    queue->last_send_ms = now_ms;
    queue->sent         = true;
    return true;
}

void m0603_tx_complete(motor_tx_queue_t *queue, uint32_t finished_ms)
{
    queue->last_send_ms = finished_ms;
}

bool m0603_rx_read(m0603_rx_stream_t *rx, uint8_t motor_id, uint32_t now_ms, m0603_frame_fn receive)
{
    uint8_t data[32];
    size_t  received = 0U;
    if (!bsp_tray_m0603b223_read(data, sizeof(data), &received))
        return false;
    for (size_t index = 0U; index < received; ++index) {
        if (rx->size >= RX_BUFFER_CAPACITY)
            rx->size = 0U;
        rx->bytes[rx->size++] = data[index];
    }
    while (rx->size >= M0603B223_PROTO_FRAME_SIZE) {
        m0603b223_proto_telemetry_t feedback;
        if (m0603b223_proto_parse(rx->bytes, motor_id, &feedback) != M0603B223_PROTO_PARSE_INVALID) {
            receive(rx->bytes, &feedback, now_ms);
            rx->size -= M0603B223_PROTO_FRAME_SIZE;
            memmove(rx->bytes, rx->bytes + M0603B223_PROTO_FRAME_SIZE, (size_t)rx->size);
        } else {
            --rx->size;
            memmove(rx->bytes, rx->bytes + 1U, (size_t)rx->size);
        }
    }
    return true;
}
