/**
 * @file net_ble_unpair_state.h
 * @brief 解绑事务的私有事件和状态；调用者提供串行化，不依赖 SDK 或线程。
 */
#pragma once
#include "net_ble_unpair.h"

typedef enum app_unpair_event {
    NET_BLE_UNPAIR_PREPARED_ONLINE,
    NET_BLE_UNPAIR_PREPARED_OFFLINE,
    NET_BLE_UNPAIR_TX_SENT,
    NET_BLE_UNPAIR_TX_FAILED,
    NET_BLE_UNPAIR_DRAINED,
    NET_BLE_UNPAIR_DISCONNECTED,
    NET_BLE_UNPAIR_SYNC_WAIT,
    NET_BLE_UNPAIR_ADV_RETRY,
    NET_BLE_UNPAIR_DISCONNECT_RETRY,
    NET_BLE_UNPAIR_TERMINATING,
    NET_BLE_UNPAIR_CLEAR_RETRY,
    NET_BLE_UNPAIR_CLEARED,
} app_unpair_event_t;

typedef struct app_unpair_result {
    uint32_t           generation;
    uint32_t           now_ms;
    uint32_t           session;
    app_unpair_event_t event;
} app_unpair_result_t;

typedef struct app_unpair_owner {
    net_ble_unpair_status_t status;
    uint32_t                notice_session;
    bool                    host_work;
    bool                    first_poll;
    bool                    notice_claimed;
    bool                    success_pending;
    uint8_t                 clearing_retries;
} app_unpair_owner_t;

enum {
    NET_BLE_UNPAIR_NO_WORK     = 0,
    NET_BLE_UNPAIR_WAKE_HOST   = 1U,
    NET_BLE_UNPAIR_PROBE_DRAIN = 2U,
    NET_BLE_UNPAIR_STARTED     = 4U,
    NET_BLE_UNPAIR_SEND_NOTICE = 8U,
};

/** @brief 生命周期重置不复用旧代次；已停止的事务不产生成功提示。 */
void app_unpair_reset(app_unpair_owner_t *owner);
/** @brief 已有事务合并；空闲时创建非零的新代次。 */
void app_unpair_begin(app_unpair_owner_t *owner);
/** @brief 根据单调毫秒和缓存 MTU 返回一次有界的工作位图。 */
unsigned app_unpair_tick(app_unpair_owner_t *owner, uint32_t now_ms, bool mtu_ready);
/** @brief 只接纳与阶段、代次相符的结果，返回需在临界区外执行的工作。 */
unsigned app_unpair_report(app_unpair_owner_t *owner, const app_unpair_result_t *result);
/** @brief Host 原子领取已到期的资源操作；仅统计或 MTU 唤醒不能触发断线/删除。 */
bool app_unpair_take_host(app_unpair_owner_t *owner, net_ble_unpair_status_t *status);
/** @brief 成功表示本机记录确已删除，回报只能消费一次。 */
bool app_unpair_take_success(app_unpair_owner_t *owner);
