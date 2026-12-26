/**
 * @file od2_ble_tx.h
 * @brief Direct 单写者的单条消息发送游标。入槽不表示所有分片已提交。
 */
#pragma once
#include "desk_ble_message.h"
#include "od2_status.h"
typedef enum od2_tx_result {
    OD2_TX_WAIT,
    OD2_TX_DONE,
    OD2_TX_FAILED
} od2_tx_result_t;
/** @brief 在当前所有者内编码并保留消息；满时拒绝，不覆盖旧消息。 */
od2_status_t od2_ble_tx_begin(const desk_ble_message_t *message, uint32_t generation, uint32_t now_ms);
/** @brief 一个有界发送步骤；到期最多尝试一片，DONE 仅表示 SDK 已接收全部片。 */
od2_tx_result_t od2_ble_tx_step(uint32_t now_ms);
/** @brief 游标是否占用；所有接口只在快池或已排空的生命周期线程使用。 */
bool od2_ble_tx_busy(void);
/** @brief 放弃当前游标；不撤销已经交付 SDK 的分片。 */
void od2_ble_tx_reset(void);
