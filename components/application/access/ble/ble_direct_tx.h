/**
 * @file ble_direct_tx.h
 * @brief Direct 单写者的单条消息发送游标。入槽不表示所有分片已提交。
 */
#pragma once
#include "app_status.h"
#include "desk_ble_message.h"
typedef enum app_tx_result {
    APP_TX_WAIT,
    APP_TX_DONE,
    APP_TX_FAILED
} app_tx_result_t;
/** @brief 在当前所有者内编码并保留消息；满时拒绝，不覆盖旧消息。 */
app_status_t ble_direct_tx_begin(const desk_ble_message_t *message, uint32_t generation, uint32_t now_ms);
/** @brief 一个有界发送步骤；到期最多尝试一片，DONE 仅表示 SDK 已接收全部片。 */
app_tx_result_t ble_direct_tx_step(uint32_t now_ms);
/** @brief 游标是否占用；所有接口只在快池或已排空的生命周期线程使用。 */
bool ble_direct_tx_busy(void);
/** @brief 放弃当前游标；不撤销已经交付 SDK 的分片。 */
void ble_direct_tx_reset(void);
