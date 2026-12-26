/**
 * @file od2_ble_unpair.c
 * @brief 单写入口的解绑状态机：通知领取、排空、删除、广播静默及诊断同源。
 */
#include "od2_ble_unpair_state.h"
enum {
    UNPAIR_RETRY_MS  = 1000U,
    UNPAIR_DRAIN_MS  = 2000U,
    UNPAIR_SETTLE_MS = 2000U,
};

static void enter_(od2_unpair_owner_t *owner, od2_ble_unpair_phase_t phase, const char *reason)
{
    owner->status.phase          = phase;
    owner->status.reason         = reason;
    owner->status.deadline_ms    = 0U;
    owner->status.deadline_armed = false;
    owner->host_work             = false;
}

static void arm_(od2_unpair_owner_t *owner, uint32_t now_ms, uint32_t delay_ms)
{
    owner->status.deadline_ms    = now_ms + delay_ms;
    owner->status.deadline_armed = true;
}

static unsigned wake_(od2_unpair_owner_t *owner)
{
    owner->host_work =
        owner->status.phase == OD2_BLE_UNPAIR_PREPARING || owner->status.phase == OD2_BLE_UNPAIR_CLEARING;
    return OD2_UNPAIR_WAKE_HOST;
}

bool od2_unpair_take_host(od2_unpair_owner_t *owner, od2_ble_unpair_status_t *status)
{
    *status            = owner->status;
    const bool pending = owner->host_work;
    owner->host_work   = false;
    return pending;
}

bool od2_unpair_take_success(od2_unpair_owner_t *owner)
{
    const bool pending     = owner->success_pending;
    owner->success_pending = false;
    return pending;
}

void od2_unpair_reset(od2_unpair_owner_t *owner)
{
    enter_(owner, OD2_BLE_UNPAIR_IDLE, "host_reset");
    owner->success_pending = false;
    owner->first_poll      = false;
    owner->notice_claimed  = false;
}

void od2_unpair_begin(od2_unpair_owner_t *owner)
{
    if (owner->status.phase != OD2_BLE_UNPAIR_IDLE)
        return;
    if (++owner->status.generation == 0U)
        ++owner->status.generation;
    enter_(owner, OD2_BLE_UNPAIR_PREPARING, "prepare_host");
    owner->first_poll     = true;
    owner->notice_claimed = false;
}

unsigned od2_unpair_tick(od2_unpair_owner_t *owner, uint32_t now_ms, bool mtu_ready)
{
    const bool due = !owner->status.deadline_armed || (int32_t)(now_ms - owner->status.deadline_ms) >= 0;
    if (owner->status.phase == OD2_BLE_UNPAIR_IDLE)
        return OD2_UNPAIR_NO_WORK;
    unsigned work     = owner->first_poll ? OD2_UNPAIR_STARTED : OD2_UNPAIR_NO_WORK;
    owner->first_poll = false;
    switch (owner->status.phase) {
    case OD2_BLE_UNPAIR_PREPARING:
        if (due) {
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case OD2_BLE_UNPAIR_READY:
        if (owner->notice_claimed)
            break;
        if (mtu_ready) {
            owner->notice_claimed = true;
            enter_(owner, OD2_BLE_UNPAIR_READY, "notice_tx");
            work |= OD2_UNPAIR_SEND_NOTICE;
        } else if (due) {
            owner->status.reason = "wait_mtu";
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case OD2_BLE_UNPAIR_DRAINING:
        if (due) {
            enter_(owner, OD2_BLE_UNPAIR_IDLE, "drain_timeout");
            work |= wake_(owner);
        } else {
            work |= OD2_UNPAIR_PROBE_DRAIN;
        }
        break;
    case OD2_BLE_UNPAIR_CLEARING:
        if (owner->status.deadline_armed && due) {
            arm_(owner, now_ms, UNPAIR_RETRY_MS);
            work |= wake_(owner);
        }
        break;
    case OD2_BLE_UNPAIR_SETTLING:
        if (!owner->status.deadline_armed) {
            arm_(owner, now_ms, UNPAIR_SETTLE_MS);
        } else if (due) {
            enter_(owner, OD2_BLE_UNPAIR_IDLE, "completed");
            work |= wake_(owner);
        }
        break;
    default:
        break;
    }
    return work;
}

/* 排空之后的断连是预期进展；排空之前，同一事件必须取消且不能删密钥。 */
static unsigned clearing_result_(od2_unpair_owner_t *owner, const od2_unpair_result_t *result)
{
    switch (result->event) {
    case OD2_UNPAIR_DISCONNECTED:
        enter_(owner, OD2_BLE_UNPAIR_CLEARING, "clear_after_disconnect");
        return wake_(owner);
    case OD2_UNPAIR_TERMINATING:
        enter_(owner, OD2_BLE_UNPAIR_CLEARING, "wait_disconnect");
        break;
    case OD2_UNPAIR_SYNC_WAIT:
    case OD2_UNPAIR_DISCONNECT_RETRY:
    case OD2_UNPAIR_CLEAR_RETRY:
        if (result->event == OD2_UNPAIR_SYNC_WAIT)
            owner->status.reason = "wait_host_sync";
        else if (result->event == OD2_UNPAIR_DISCONNECT_RETRY)
            owner->status.reason = "retry_disconnect";
        else
            owner->status.reason = "retry_bond_store";
        arm_(owner, result->now_ms, UNPAIR_RETRY_MS);
        break;
    case OD2_UNPAIR_CLEARED:
        enter_(owner, OD2_BLE_UNPAIR_SETTLING, "advertising_quiet");
        owner->success_pending = true;
        break;
    default:
        break;
    }
    return OD2_UNPAIR_NO_WORK;
}

unsigned od2_unpair_report(od2_unpair_owner_t *owner, const od2_unpair_result_t *result)
{
    if (result->generation != owner->status.generation)
        return OD2_UNPAIR_NO_WORK;
    const od2_ble_unpair_phase_t phase = owner->status.phase;
    if (phase == OD2_BLE_UNPAIR_CLEARING)
        return clearing_result_(owner, result);
    switch (result->event) {
    case OD2_UNPAIR_SYNC_WAIT:
    case OD2_UNPAIR_ADV_RETRY:
        if (phase == OD2_BLE_UNPAIR_PREPARING)
            owner->status.reason = result->event == OD2_UNPAIR_SYNC_WAIT ? "wait_host_sync" : "retry_adv_stop";
        break;
    case OD2_UNPAIR_PREPARED_ONLINE:
    case OD2_UNPAIR_PREPARED_OFFLINE:
        if (phase != OD2_BLE_UNPAIR_PREPARING)
            break;
        if (result->event == OD2_UNPAIR_PREPARED_ONLINE) {
            owner->notice_session = result->session;
            enter_(owner, OD2_BLE_UNPAIR_READY, "wait_notice");
            break;
        }
        enter_(owner, OD2_BLE_UNPAIR_CLEARING, "clear_offline");
        return wake_(owner);
    case OD2_UNPAIR_TX_SENT:
    case OD2_UNPAIR_TX_FAILED:
        if (phase != OD2_BLE_UNPAIR_READY || !owner->notice_claimed)
            break;
        if (result->event == OD2_UNPAIR_TX_FAILED) {
            enter_(owner, OD2_BLE_UNPAIR_IDLE, "notice_failed");
            return wake_(owner);
        }
        enter_(owner, OD2_BLE_UNPAIR_DRAINING, "wait_drain");
        arm_(owner, result->now_ms, UNPAIR_DRAIN_MS);
        break;
    case OD2_UNPAIR_DRAINED:
        if (phase != OD2_BLE_UNPAIR_DRAINING)
            break;
        if ((int32_t)(result->now_ms - owner->status.deadline_ms) >= 0) {
            enter_(owner, OD2_BLE_UNPAIR_IDLE, "drain_timeout");
        } else {
            enter_(owner, OD2_BLE_UNPAIR_CLEARING, "disconnect_then_clear");
        }
        return wake_(owner);
    case OD2_UNPAIR_DISCONNECTED:
        if (phase == OD2_BLE_UNPAIR_PREPARING || phase == OD2_BLE_UNPAIR_READY || phase == OD2_BLE_UNPAIR_DRAINING) {
            enter_(owner, OD2_BLE_UNPAIR_IDLE, "link_lost_before_drain");
            return wake_(owner);
        }
        break;
    default:
        break;
    }
    return OD2_UNPAIR_NO_WORK;
}
