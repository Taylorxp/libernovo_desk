/**
 * @file od2_ble_jobs.h
 * @brief BLE 协议任务借出唯一重组缓冲给 OTA，回收完成结果后才复用它。
 */
#ifndef OD2_BLE_JOBS_H
#define OD2_BLE_JOBS_H
#include "desk_ble_message.h"
#include "od2_status.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t     result, session;
    od2_status_t error;
    bool         restart;
    char         request_id[65];
} od2_ble_ota_reply_t;

/** @brief 为 OTA 绑定慢池槽并开启提交；绑定失败返回 false。 */
bool od2_ble_jobs_start(void);
/** @brief 拒绝新作业并等待已进入 SDK 的步骤返回，释放输入借用；不发送回执。 */
void od2_ble_jobs_stop(void);
/**
 * @brief 非阻塞提交当前会话的一条 OTA 消息。
 * @param message 消息结构按值复制，内部字节视图借用至 take 成功或 stop 返回。
 * @param session 接入层捕获的连接代次，必须仍是当前代。
 * @return true 表示独占槽已接收，不表示写 Flash 成功；忙、关闭或旧代返回 false。
 */
bool od2_ble_jobs_submit(const desk_ble_message_t *message, uint32_t session);
/** @brief 取回一份含原会话、请求 ID 和重启决策的完成结果，并释放独占槽。无完成返回 false。 */
bool od2_ble_jobs_take(od2_ble_ota_reply_t *reply);
/** @brief GAP/Host 接入边界：取消未开始的旧代命令，已进入 SDK 的操作等待它返回。 */
void od2_ble_jobs_session_changed(uint32_t session);
/** @brief 使排队请求失败；已进入 SDK 的请求不强制中断，后续由后台清理活跃传输。 */
void od2_ble_jobs_abort(void);
/** @brief 合并启动验证请求；true 仅表示已安排，不代表 SDK 已确认当前镜像。 */
bool od2_ble_jobs_confirm(void);
#endif /* !OD2_BLE_JOBS_H */
