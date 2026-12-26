/** @file m0603_transport.h @brief M0603 固定帧 FIFO、合并、发送间隔与 RX 组帧，不拥有电机控制状态。 */
#pragma once

#include "m0603b223_proto.h"

#define TX_QUEUE_CAPACITY  8U
#define RX_BUFFER_CAPACITY 64U

typedef struct motor_tx_queue {
    uint8_t  frames[TX_QUEUE_CAPACITY][M0603B223_PROTO_FRAME_SIZE];
    uint8_t  count;
    uint32_t last_send_ms;
    bool     sent;
} motor_tx_queue_t;

typedef struct m0603_rx_stream {
    uint8_t bytes[RX_BUFFER_CAPACITY];
    uint8_t size;
    bool    resyncing;   /**< 持续丢弃跨读取分片也只记一次。 */
    bool    read_failed; /**< 当前读取故障连续段，仅用于故障边沿日志。 */
} m0603_rx_stream_t;

typedef void (*m0603_frame_fn)(const uint8_t *frame, const m0603b223_proto_telemetry_t *feedback, uint32_t now_ms);
bool m0603_tx_enqueue(motor_tx_queue_t *queue, const uint8_t *frame);
bool m0603_tx_contains(const motor_tx_queue_t *queue, uint8_t id, uint8_t command);
bool m0603_tx_contains_action(const motor_tx_queue_t *queue, uint8_t id, uint8_t command, uint8_t action);
bool m0603_tx_replace(motor_tx_queue_t *queue, const uint8_t *frame, uint8_t id, uint8_t command);
void m0603_tx_remove(motor_tx_queue_t *queue, uint8_t id, uint8_t command);
void m0603_tx_clear(motor_tx_queue_t *queue);
bool m0603_tx_take_due(motor_tx_queue_t *queue, uint32_t now_ms, uint8_t *out);
void m0603_tx_complete(motor_tx_queue_t *queue, uint32_t finished_ms);
bool m0603_rx_read(m0603_rx_stream_t *rx, uint8_t motor_id, uint32_t now_ms, m0603_frame_fn receive);
