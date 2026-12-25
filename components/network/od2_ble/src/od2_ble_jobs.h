/**
 * @file od2_ble_jobs.h
 * @brief BLE 协议任务借出唯一重组缓冲给 OTA，回收完成结果后才复用它。
 */
#ifndef OD2_BLE_JOBS_H
#define OD2_BLE_JOBS_H
#include "desk_ble_message.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t result, session;
    esp_err_t error;
    bool restart;
    char request_id[65];
} od2_ble_ota_reply_t;

bool od2_ble_jobs_start(void);
void od2_ble_jobs_stop(void);
bool od2_ble_jobs_submit(const desk_ble_message_t *message, uint32_t session);
bool od2_ble_jobs_take(od2_ble_ota_reply_t *reply);
/** GAP/Host 接入边界：取消未开始的旧代命令，已进入 SDK 的操作等待它返回。 */
void od2_ble_jobs_session_changed(uint32_t session);
void od2_ble_jobs_abort(void);
bool od2_ble_jobs_confirm(void);
#endif /* OD2_BLE_JOBS_H */
