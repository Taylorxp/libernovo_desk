/**
 * @file od2_ble_unpair_state.h
 * @brief 解绑事务的私有事件和状态；调用者提供串行化，不依赖 SDK 或线程。
 */
#pragma once
#include "od2_ble_unpair.h"

typedef enum od2_unpair_event {
    OD2_UNPAIR_PREPARED_ONLINE,
    OD2_UNPAIR_PREPARED_OFFLINE,
    OD2_UNPAIR_TX_SENT,
    OD2_UNPAIR_TX_FAILED,
    OD2_UNPAIR_DRAINED,
    OD2_UNPAIR_DISCONNECTED,
    OD2_UNPAIR_SYNC_WAIT,
    OD2_UNPAIR_ADV_RETRY,
    OD2_UNPAIR_DISCONNECT_RETRY,
    OD2_UNPAIR_TERMINATING,
    OD2_UNPAIR_CLEAR_RETRY,
    OD2_UNPAIR_CLEARED,
} od2_unpair_event_t;

typedef struct od2_unpair_result {
    uint32_t           generation;
    uint32_t           now_ms;
    uint32_t           session;
    od2_unpair_event_t event;
} od2_unpair_result_t;

typedef struct od2_unpair_owner {
    od2_ble_unpair_status_t status;
    uint32_t                notice_session;
    bool                    host_work;
    bool                    first_poll;
    bool                    notice_claimed;
    bool                    success_pending;
} od2_unpair_owner_t;

enum {
    OD2_UNPAIR_NO_WORK     = 0,
    OD2_UNPAIR_WAKE_HOST   = 1U,
    OD2_UNPAIR_PROBE_DRAIN = 2U,
    OD2_UNPAIR_STARTED     = 4U,
    OD2_UNPAIR_SEND_NOTICE = 8U,
};

/** @brief 生命周期重置不复用旧代次；已停止的事务不产生成功提示。 */
void od2_unpair_reset(od2_unpair_owner_t *owner);
/** @brief 已有事务合并；空闲时创建非零的新代次。 */
void od2_unpair_begin(od2_unpair_owner_t *owner);
/** @brief 根据单调毫秒和缓存 MTU 返回一次有界的工作位图。 */
unsigned od2_unpair_tick(od2_unpair_owner_t *owner, uint32_t now_ms, bool mtu_ready);
/** @brief 只接纳与阶段、代次相符的结果，返回需在临界区外执行的工作。 */
unsigned od2_unpair_report(od2_unpair_owner_t *owner, const od2_unpair_result_t *result);
/** @brief Host 原子领取已到期的资源操作；仅统计或 MTU 唤醒不能触发断线/删除。 */
bool od2_unpair_take_host(od2_unpair_owner_t *owner, od2_ble_unpair_status_t *status);
/** @brief 成功表示本机记录确已删除，回报只能消费一次。 */
bool od2_unpair_take_success(od2_unpair_owner_t *owner);
