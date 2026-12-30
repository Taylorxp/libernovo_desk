/**
 * @file net_ble_unpair.c
 * @brief 单写入口的解绑状态机：通知领取、排空、删除、广播静默及诊断同源。
 */
#include "net_ble_unpair_state.h"
enum {
    UNPAIR_RETRY_MS          = 1000U,
    UNPAIR_DRAIN_MS          = 2000U,
    UNPAIR_SETTLE_MS         = 2000U,
    UNPAIR_CLEAR_MAX_RETRIES = 10U,
};

static void enter_(app_unpair_owner_t *owner, net_ble_unpair_phase_t phase, const char *reason)
{
    owner->status.phase          = phase;
    owner->status.reason         = reason;
    owner->status.deadline_ms    = 0U;
    owner->status.deadline_armed = false;
    owner->host_work             = false;
    owner->clearing_retries      = 0U;
}

static void arm_(app_unpair_owner_t *owner, uint32_t now_ms, uint32_t delay_ms)
{
    owner->status.deadline_ms    = now_ms + delay_ms;
    owner->status.deadline_armed = true;
}

static unsigned wake_(app_unpair_owner_t *owner)
{
    owner->host_work =
        owner->status.phase == NET_BLE_UNPAIR_PREPARING || owner->status.phase == NET_BLE_UNPAIR_CLEARING;
    return NET_BLE_UNPAIR_WAKE_HOST;
}

bool app_unpair_take_host(app_unpair_owner_t *owner, net_ble_unpair_status_t *status)
{
    *status            = owner->status;
    const bool pending = owner->host_work;
    owner->host_work   = false;
    return pending;
}

bool app_unpair_take_success(app_unpair_owner_t *owner)
{
    const bool pending     = owner->success_pending;
    owner->success_pending = false;
    return pending;
}

void app_unpair_reset(app_unpair_owner_t *owner)
{
    enter_(owner, NET_BLE_UNPAIR_IDLE, "host_reset");
    owner->success_pending = false;
    owner->first_poll      = false;
    owner->notice_claimed  = false;
}

void app_unpair_begin(app_unpair_owner_t *owner)
{
    if (owner->status.phase != NET_BLE_UNPAIR_IDLE)
        return;
    if (++owner->status.generation == 0U)
        ++owner->status.generation;
    enter_(owner, NET_BLE_UNPAIR_PREPARING, "prepare_host");
    owner->first_poll     = true;
    owner->notice_claimed = false;
}

unsigned app_unpair_tick(app_unpair_owner_t *owner, uint32_t now_ms, bool mtu_ready)
{
    const bool due = !owner->status.deadline_armed || (int32_t)(now_ms - owner->status.deadline_ms) >= 0;
    if (owner->status.phase == NET_BLE_UNPAIR_IDLE)
        return NET_BLE_UNPAIR_NO_WORK;
    unsigned work     = owner->first_poll ? NET_BLE_UNPAIR_STARTED : NET_BLE_UNPAIR_NO_WORK;
    owner->first_poll = false;
    switch (owner->status.phase) {
    case NET_BLE_UNPAIR_PREPARING:
        if (due) {
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case NET_BLE_UNPAIR_READY:
        if (owner->notice_claimed)
            break;
        if (mtu_ready) {
            owner->notice_claimed = true;
            enter_(owner, NET_BLE_UNPAIR_READY, "notice_tx");
            work |= NET_BLE_UNPAIR_SEND_NOTICE;
        } else if (due) {
            owner->status.reason = "wait_mtu";
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case NET_BLE_UNPAIR_DRAINING:
        if (due) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "drain_timeout");
            work |= wake_(owner);
        } else {
            work |= NET_BLE_UNPAIR_PROBE_DRAIN;
        }
        break;
    case NET_BLE_UNPAIR_CLEARING:
        if (owner->status.deadline_armed && due) {
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case NET_BLE_UNPAIR_SETTLING:
        if (!owner->status.deadline_armed) {
            arm_(owner, now_ms, UNPAIR_SETTLE_MS);
        } else if (due) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "completed");
            work |= wake_(owner);
        }
        break;
    default:
        break;
    }
    return work;
}

/* 排空之后的断连是预期进展；排空之前，同一事件必须取消且不能删密钥。 */
static unsigned clearing_result_(app_unpair_owner_t *owner, const app_unpair_result_t *result)
{
    switch (result->event) {
    case NET_BLE_UNPAIR_DISCONNECTED:
        enter_(owner, NET_BLE_UNPAIR_CLEARING, "clear_after_disconnect");
        return wake_(owner);
    case NET_BLE_UNPAIR_TERMINATING:
        enter_(owner, NET_BLE_UNPAIR_CLEARING, "wait_disconnect");
        break;
    case NET_BLE_UNPAIR_SYNC_WAIT:
    case NET_BLE_UNPAIR_DISCONNECT_RETRY:
    case NET_BLE_UNPAIR_CLEAR_RETRY:
        if (++owner->clearing_retries > UNPAIR_CLEAR_MAX_RETRIES) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "clear_timeout");
            return wake_(owner);
        }
        if (result->event == NET_BLE_UNPAIR_SYNC_WAIT)
            owner->status.reason = "wait_host_sync";
        else if (result->event == NET_BLE_UNPAIR_DISCONNECT_RETRY)
            owner->status.reason = "retry_disconnect";
        else
            owner->status.reason = "retry_bond_store";
        arm_(owner, result->now_ms, UNPAIR_RETRY_MS);
        break;
    case NET_BLE_UNPAIR_CLEARED:
        enter_(owner, NET_BLE_UNPAIR_SETTLING, "advertising_quiet");
        owner->success_pending = true;
        break;
    default:
        break;
    }
    return NET_BLE_UNPAIR_NO_WORK;
}

unsigned app_unpair_report(app_unpair_owner_t *owner, const app_unpair_result_t *result)
{
    if (result->generation != owner->status.generation)
        return NET_BLE_UNPAIR_NO_WORK;
    const net_ble_unpair_phase_t phase = owner->status.phase;
    if (phase == NET_BLE_UNPAIR_CLEARING)
        return clearing_result_(owner, result);
    switch (result->event) {
    case NET_BLE_UNPAIR_SYNC_WAIT:
    case NET_BLE_UNPAIR_ADV_RETRY:
        if (phase == NET_BLE_UNPAIR_PREPARING)
            owner->status.reason = result->event == NET_BLE_UNPAIR_SYNC_WAIT ? "wait_host_sync" : "retry_adv_stop";
        break;
    case NET_BLE_UNPAIR_PREPARED_ONLINE:
    case NET_BLE_UNPAIR_PREPARED_OFFLINE:
        if (phase != NET_BLE_UNPAIR_PREPARING)
            break;
        if (result->event == NET_BLE_UNPAIR_PREPARED_ONLINE) {
            owner->notice_session = result->session;
            enter_(owner, NET_BLE_UNPAIR_READY, "wait_notice");
            break;
        }
        enter_(owner, NET_BLE_UNPAIR_CLEARING, "clear_offline");
        return wake_(owner);
    case NET_BLE_UNPAIR_TX_SENT:
    case NET_BLE_UNPAIR_TX_FAILED:
        if (phase != NET_BLE_UNPAIR_READY || !owner->notice_claimed)
            break;
        if (result->event == NET_BLE_UNPAIR_TX_FAILED) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "notice_failed");
            return wake_(owner);
        }
        enter_(owner, NET_BLE_UNPAIR_DRAINING, "wait_drain");
        arm_(owner, result->now_ms, UNPAIR_DRAIN_MS);
        break;
    case NET_BLE_UNPAIR_DRAINED:
        if (phase != NET_BLE_UNPAIR_DRAINING)
            break;
        if ((int32_t)(result->now_ms - owner->status.deadline_ms) >= 0) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "drain_timeout");
        } else {
            enter_(owner, NET_BLE_UNPAIR_CLEARING, "disconnect_then_clear");
        }
        return wake_(owner);
    case NET_BLE_UNPAIR_DISCONNECTED:
        if (phase == NET_BLE_UNPAIR_PREPARING || phase == NET_BLE_UNPAIR_READY || phase == NET_BLE_UNPAIR_DRAINING) {
            enter_(owner, NET_BLE_UNPAIR_IDLE, "link_lost_before_drain");
            return wake_(owner);
        }
        break;
    default:
        break;
    }
    return NET_BLE_UNPAIR_NO_WORK;
}
