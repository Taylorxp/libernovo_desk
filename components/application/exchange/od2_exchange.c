/**
 * @file od2_exchange.c
 * @brief 有界的内联消息槽，无 broker 线程、订阅注册、堆或回调扇出。
 */
#include "od2_exchange.h"
#include "od2_receipts.h"
#include "od2_trace_internal.h"

#include "app_ipc_mailbox.h"
#include "osal_api.h"
#include <string.h>

APP_IPC_MAILBOX_DEFINE(hand_lock_mailbox, bool)

static hand_lock_mailbox_t hand_lock_ = { .lock = APP_IPC_LOCK_INITIALIZER };
static struct {
    app_ipc_lock_t    lock;
    bool              open;
    bool              valid;
    od2_observation_t value;
} observation_ = { .lock = APP_IPC_LOCK_INITIALIZER };

enum {
    COMMAND_ORDINARY = 8,
    COMMAND_SLOTS    = COMMAND_ORDINARY + 4,
    DIRECT_SLOTS     = 8,
    MESH_SLOTS       = 4
};
typedef struct route {
    bool              open;
    uint8_t           head, count;
    od2_route_stats_t stats;
} route_t;
typedef struct command_slot {
    od2_command_t value;
    osal_ticks_t  tick;
    bool          canceled, candidate;
} command_slot_t;
typedef struct direct_slot {
    od2_notice_t value;
    osal_ticks_t tick;
} direct_slot_t;
typedef struct mesh_slot {
    od2_mesh_gear_event_t value;
    osal_ticks_t          tick;
} mesh_slot_t;
/** 限定容量、统计和唤醒对象统一由 Exchange 拥有；无跨模块可写状态。 */
static struct {
    route_t                   routes[OD2_ENDPOINT_COUNT];
    command_slot_t            commands[COMMAND_SLOTS];
    uint8_t                   order[COMMAND_SLOTS];
    direct_slot_t             notices[DIRECT_SLOTS];
    od2_receipt_book_t        receipts;
    od2_state_changed_event_t state_hint;
    osal_ticks_t              state_tick;
    bool                      state_pending;
    mesh_slot_t               gears[MESH_SLOTS];
    unsigned                  usage[5];
    app_ipc_lock_t            lock;
    osal_semaphore_storage_t  wake_store;
    osal_semaphore_handle_t   wake;
} bus_ = { .lock = APP_IPC_LOCK_INITIALIZER };

/* 初始化由组合根在启动任何生产者之前执行。唤醒量在整个固件生命周期内有效。 */
bool od2_exchange_start(void)
{
    if (bus_.wake == NULL) {
        for (unsigned i = 0; i < COMMAND_SLOTS; ++i) {
            bus_.order[i] = i;
        }
        bus_.wake = osal_binary_semaphore_create_static(&bus_.wake_store);
    }
    return bus_.wake != NULL;
}

void od2_exchange_open(od2_endpoint_t id, bool open)
{
    if ((unsigned)id >= OD2_ENDPOINT_COUNT) {
        return;
    }
    app_ipc_lock_enter(&bus_.lock);
    route_t *r = &bus_.routes[id];
    if (!open) {
        r->stats.discarded += r->count;
        if (id == OD2_ENDPOINT_DIRECT) {
            r->stats.discarded += od2_receipts_ready(&bus_.receipts);
            od2_receipts_discard_all(&bus_.receipts);
        }
        if (id == OD2_ENDPOINT_DIRECT && bus_.state_pending) {
            ++r->stats.discarded;
            bus_.state_pending = false;
        }
        if (id == OD2_ENDPOINT_CONTROL) {
            for (unsigned k = 0U; k < r->count; ++k) {
                const od2_command_t *command = &bus_.commands[bus_.order[(r->head + k) % COMMAND_SLOTS]].value;
                od2_trace_command(command, OD2_TRACE_PURGED, OD2_ENDPOINT_CONTROL);
                if (command->source == OD2_SOURCE_BLE_DIRECT && command->request_id) {
                    (void)od2_receipts_result(
                        &bus_.receipts, &(od2_command_result_t){ .source       = command->source,
                                                                 .request_id   = command->request_id,
                                                                 .trace_id     = command->trace_id,
                                                                 .command_type = command->type,
                                                                 .error        = OD2_ERR_INVALID_STATE,
                                                                 .os_error     = OD2_ERROR_CANCELED_BY_STOP });
                }
            }
        }
        r->head  = 0;
        r->count = 0;
        if (id == OD2_ENDPOINT_CONTROL) {
            hand_lock_mailbox_rst(&hand_lock_);
            for (unsigned i = 0; i < 5U; ++i) {
                bus_.usage[i] = 0;
            }
        }
    }
    r->open = open;
    if (id == OD2_ENDPOINT_CONTROL) {
        app_ipc_lock_enter(&observation_.lock);
        observation_.open = open;
        if (!open)
            observation_.valid = false;
        app_ipc_lock_exit(&observation_.lock);
    }
    app_ipc_lock_exit(&bus_.lock);
}

/** @brief 队尾预留；由持锁调用方写完值之后再离开临界区。 */
static int reserve(route_t *r, unsigned cap, bool quota)
{
    r->stats.offered++;
    if (!r->open) {
        r->stats.closed++;
        return -1;
    }
    if (r->count == cap || !quota) {
        r->stats.full++;
        return -1;
    }
    unsigned tail = (r->head + r->count++) % cap;
    if (r->count > r->stats.peak) {
        r->stats.peak = r->count;
    }
    return (int)tail;
}

/** @brief 在已锁定的 FIFO 记录送达、采样排队时延并推进头索引。 */
static void release(route_t *r, unsigned cap, osal_ticks_t age)
{
    r->head = (r->head + 1U) % cap;
    r->count--;
    r->stats.delivered++;
    uint32_t ms = (int32_t)age > 0 ? osal_ticks_to_ms(age) : 0U;
    if (ms > r->stats.max_wait_ms) {
        r->stats.max_wait_ms = ms;
    }
}

/** @brief 区分普通、双轴普通停机和双轴急停；松开方向按键等价于桌面停止。 */
static unsigned command_class(const od2_command_t *cmd)
{
    switch (cmd->type) {
    case OD2_CMD_DESK_EMERGENCY_STOP:
        return 1U;
    case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
        return 2U;
    case OD2_CMD_DESK_STOP:
        return 3U;
    case OD2_CMD_KEYBOARD_STOP:
        return 4U;
    case OD2_CMD_DESK_UP:
    case OD2_CMD_DESK_DOWN:
        return cmd->bool_value ? 0U : 3U;
    default:
        return 0U;
    }
}

/** @brief 持队列锁区分不准入的先决条件；不改 reserve 计数或策略。 */
static od2_admission_t admission_reason(unsigned group, bool need_receipt, bool admitted)
{
    const route_t *control = &bus_.routes[OD2_ENDPOINT_CONTROL];
    if (!control->open)
        return OD2_ADMISSION_CONTROL_CLOSED;
    if (need_receipt && !bus_.routes[OD2_ENDPOINT_DIRECT].open)
        return OD2_ADMISSION_DIRECT_CLOSED;
    if (!admitted)
        return OD2_ADMISSION_RECEIPT_UNAVAILABLE;
    if (control->count == COMMAND_SLOTS)
        return OD2_ADMISSION_QUEUE_FULL;
    /* reserve 已失败，排除上述原因后是该类的配额不足。 */
    return group ? OD2_ADMISSION_STOP_QUOTA : OD2_ADMISSION_ORDINARY_QUOTA;
}

/** @brief 分配提交编号，可选向生产者回传。 */
static uint32_t record_admission(const od2_command_t *value, od2_admission_t reason, uint32_t *trace_id)
{
    const uint32_t id = od2_trace_admission(value, reason);
    if (trace_id)
        *trace_id = id;
    return id;
}

od2_admission_t od2_exchange_submit(const od2_command_t *value, uint32_t *trace_id)
{
    if (value == NULL || bus_.wake == NULL) {
        const od2_admission_t reason = value ? OD2_ADMISSION_NOT_READY : OD2_ADMISSION_INVALID_ARGUMENT;
        (void)record_admission(value, reason, trace_id);
        return reason;
    }
    const unsigned     group = command_class(value);
    const osal_ticks_t now   = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    const bool            need_receipt = value->source == OD2_SOURCE_BLE_DIRECT && value->request_id != 0U;
    od2_receipt_record_t *receipt      = need_receipt && bus_.routes[OD2_ENDPOINT_DIRECT].open
                                             ? od2_receipts_admit(&bus_.receipts, value->request_id, group)
                                             : NULL;
    const bool            admitted     = !need_receipt || receipt != NULL;
    const int             i            = reserve(
        &bus_.routes[OD2_ENDPOINT_CONTROL], COMMAND_SLOTS,
        admitted && bus_.usage[group] < (group ? 1U : COMMAND_ORDINARY));
    const od2_admission_t reason = i >= 0 ? OD2_ADMISSION_QUEUED : admission_reason(group, need_receipt, admitted);
    /* 在队列锁释放、唤醒消费者前记录入口；追踪不决定 reserve 是否成功。 */
    const uint32_t id = record_admission(value, reason, trace_id);
    if (i < 0 && receipt)
        od2_receipts_release(receipt);
    if (i >= 0) {
        command_slot_t *slot = &bus_.commands[bus_.order[i]];
        slot->value          = *value;
        slot->value.trace_id = id;
        slot->tick           = now;
        slot->canceled       = false;
        slot->candidate      = false;
        bus_.usage[group]++;
        if (receipt) {
            receipt->trace_id     = id;
            receipt->command_type = value->type;
        }
    }
    app_ipc_lock_exit(&bus_.lock);
    if (i >= 0) {
        (void)osal_semaphore_give(bus_.wake);
    }
    return reason;
}

uint32_t od2_exchange_note_token_exhausted(const od2_command_t *value)
{
    return od2_trace_admission(value, OD2_ADMISSION_TOKEN_EXHAUSTED);
}

bool od2_exchange_command(const od2_command_t *value)
{
    return od2_exchange_submit(value, NULL) == OD2_ADMISSION_QUEUED;
}

static bool take_stop_locked(od2_command_t *stop, osal_ticks_t now, bool urgent_only);

/** @brief 非阻塞取值及停机作废标记，不调用业务回调。 */
static bool try_command(od2_delivery_t *value, bool *urgent)
{
    route_t           *r   = &bus_.routes[OD2_ENDPOINT_CONTROL];
    const osal_ticks_t now = osal_tick_count();
    bool               ok  = false;
    app_ipc_lock_enter(&bus_.lock);
    if (urgent)
        *urgent = false;
    if (urgent && take_stop_locked(&value->command, now, true)) {
        value->canceled = false;
        *urgent         = true;
        ok              = true;
    } else if (r->count) {
        command_slot_t *slot = &bus_.commands[bus_.order[r->head]];
        value->command       = slot->value;
        value->canceled      = slot->canceled;
        bus_.usage[command_class(&slot->value)]--;
        release(r, COMMAND_SLOTS, now - slot->tick);
        od2_trace_command(
            &value->command, OD2_TRACE_DEQUEUE, value->canceled ? OD2_TRACE_DEQUEUE_CANCELED : OD2_TRACE_DEQUEUE_FIFO);
        ok = true;
    }
    app_ipc_lock_exit(&bus_.lock);
    return ok;
}

bool od2_exchange_take_command(od2_delivery_t *value, uint32_t timeout_ms)
{
    if (value == NULL || bus_.wake == NULL) {
        return false;
    }
    if (try_command(value, NULL)) {
        return true;
    }
    (void)osal_semaphore_take(bus_.wake, osal_ticks_from_ms(timeout_ms));
    return try_command(value, NULL);
}

/** @copydoc od2_exchange_take_priority */
bool od2_exchange_take_priority(od2_delivery_t *value, uint32_t timeout_ms, bool *urgent)
{
    if (!value || !urgent || bus_.wake == NULL)
        return false;
    if (try_command(value, urgent))
        return true;
    (void)osal_semaphore_take(bus_.wake, osal_ticks_from_ms(timeout_ms));
    return try_command(value, urgent);
}

/** @brief 显式的新运动意图；策略只在写入期间有 STOP 超车且真实 dispatch 成功时生效。 */
static bool can_start_motion(const od2_command_t *cmd)
{
    switch (cmd->type) {
    case OD2_CMD_DESK_UP:
    case OD2_CMD_DESK_DOWN:
        return cmd->bool_value;
    case OD2_CMD_DESK_HEIGHT:
    case OD2_CMD_DESK_MEMORY_RUN:
    case OD2_CMD_DESK_OBSTACLE_RETRACT:
    case OD2_CMD_KEYBOARD_POSITION:
    case OD2_CMD_KEYBOARD_HOME:
        return true;
    case OD2_CMD_DESK_GEAR_RUN:
        return cmd->int_value != 4;
    case OD2_CMD_FOLLOW_SET:
        return cmd->bool_value;
    default:
        return false;
    }
}

/** @brief 急停仅取消同轴及双轴联动的旧启动意图，另一轴独立命令保持原顺序。 */
static bool affected_by_urgent(const od2_command_t *cmd, unsigned stop_group)
{
    if (!can_start_motion(cmd))
        return false;
    switch (cmd->type) {
    case OD2_CMD_DESK_GEAR_RUN:
    case OD2_CMD_FOLLOW_SET:
        return true;
    case OD2_CMD_KEYBOARD_POSITION:
    case OD2_CMD_KEYBOARD_HOME:
        return stop_group == 2U;
    default:
        return stop_group == 1U;
    }
}

/** @brief 持队列锁选择停止并标记被越过的旧意图；实际受理在锁外。 */
static bool take_stop_locked(od2_command_t *stop, osal_ticks_t now, bool urgent_only)
{
    route_t *r = &bus_.routes[OD2_ENDPOINT_CONTROL];
    for (unsigned k = 0U; k < r->count; k++) {
        const uint8_t   index = bus_.order[(r->head + k) % COMMAND_SLOTS];
        command_slot_t *slot  = &bus_.commands[index];
        const unsigned  group = command_class(&slot->value);
        if (group == 0U || (urgent_only && group > 2U))
            continue;
        *stop = slot->value;
        for (unsigned j = k; j > 0U; j--) {
            const uint8_t        prev    = bus_.order[(r->head + j - 1U) % COMMAND_SLOTS];
            const od2_command_t *command = &bus_.commands[prev].value;
            bus_.commands[prev].candidate =
                urgent_only ? affected_by_urgent(command, group) : can_start_motion(command);
            bus_.order[(r->head + j) % COMMAND_SLOTS] = prev;
        }
        bus_.order[r->head] = index;
        bus_.usage[group]--;
        release(r, COMMAND_SLOTS, now - slot->tick);
        od2_trace_command(stop, OD2_TRACE_DEQUEUE, urgent_only ? OD2_TRACE_DEQUEUE_URGENT : OD2_TRACE_DEQUEUE_STOP);
        return true;
    }
    return false;
}

bool od2_exchange_take_stop(od2_command_t *stop)
{
    if (!stop)
        return false;
    const osal_ticks_t now = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    const bool found = take_stop_locked(stop, now, true) || take_stop_locked(stop, now, false);
    app_ipc_lock_exit(&bus_.lock);
    return found;
}

bool od2_exchange_take_urgent(od2_command_t *stop)
{
    if (!stop)
        return false;
    const osal_ticks_t now = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    const bool found = take_stop_locked(stop, now, true);
    app_ipc_lock_exit(&bus_.lock);
    return found;
}

void od2_exchange_finish_stop(bool dispatched)
{
    app_ipc_lock_enter(&bus_.lock);
    route_t *r = &bus_.routes[OD2_ENDPOINT_CONTROL];
    for (unsigned k = 0; k < r->count; ++k) {
        command_slot_t *slot = &bus_.commands[bus_.order[(r->head + k) % COMMAND_SLOTS]];
        if (slot->candidate) {
            slot->canceled |= dispatched;
            slot->candidate = false;
        }
    }
    app_ipc_lock_exit(&bus_.lock);
}

/** @brief 将内联 notice 拷贝至 Direct 专属 FIFO，未在线或已满显式返回失败。 */
static bool send_notice(const od2_notice_t *value)
{
    const osal_ticks_t now = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    const int i = reserve(&bus_.routes[OD2_ENDPOINT_DIRECT], DIRECT_SLOTS, true);
    if (i >= 0) {
        route_t       *route = &bus_.routes[OD2_ENDPOINT_DIRECT];
        const unsigned count = route->count + od2_receipts_ready(&bus_.receipts) + (bus_.state_pending ? 1U : 0U);
        if (count > route->stats.peak)
            route->stats.peak = count;
        bus_.notices[i].value = *value;
        bus_.notices[i].tick  = now;
    }
    app_ipc_lock_exit(&bus_.lock);
    return i >= 0;
}
bool od2_exchange_result(const od2_command_result_t *value)
{
    if (value == NULL) {
        return false;
    }
    const uint32_t expected = value->terminal_expected ? OD2_TRACE_TERMINAL_EXPECTED : 0U;
    if (value->source != OD2_SOURCE_BLE_DIRECT || value->request_id == 0U) {
        /* 非直连请求无此消费者；保持其自己的回执语义。 */
        od2_trace_result(value, OD2_TRACE_CONTROL_RESULT, expected | OD2_TRACE_NO_RECEIPT);
        return true;
    }
    app_ipc_lock_enter(&bus_.lock);
    route_t *route = &bus_.routes[OD2_ENDPOINT_DIRECT];
    ++route->stats.offered;
    const bool ok = route->open && od2_receipts_result(&bus_.receipts, value);
    if (!ok)
        ++route->stats.discarded;
    od2_trace_result(value, OD2_TRACE_CONTROL_RESULT, expected | (ok ? 0U : OD2_TRACE_RECEIPT_LOST));
    const unsigned count = route->count + od2_receipts_ready(&bus_.receipts) + (bus_.state_pending ? 1U : 0U);
    if (count > route->stats.peak)
        route->stats.peak = count;
    app_ipc_lock_exit(&bus_.lock);
    return ok;
}

bool od2_exchange_outcome(const od2_operation_outcome_t *value)
{
    if (value == NULL) {
        return false;
    }
    const uint32_t outcome = (uint32_t)value->outcome;
    if (value->source != OD2_SOURCE_BLE_DIRECT || value->request_id == 0U) {
        /* 非直连请求无此消费者；保持其自己的回执语义。 */
        od2_trace_outcome(value, OD2_TRACE_TERMINAL, outcome | OD2_TRACE_NO_RECEIPT);
        return true;
    }
    app_ipc_lock_enter(&bus_.lock);
    route_t *route = &bus_.routes[OD2_ENDPOINT_DIRECT];
    ++route->stats.offered;
    const bool ok = route->open && od2_receipts_outcome(&bus_.receipts, value);
    if (!ok)
        ++route->stats.discarded;
    od2_trace_outcome(value, OD2_TRACE_TERMINAL, outcome | (ok ? 0U : OD2_TRACE_RECEIPT_LOST));
    const unsigned count = route->count + od2_receipts_ready(&bus_.receipts) + (bus_.state_pending ? 1U : 0U);
    if (count > route->stats.peak)
        route->stats.peak = count;
    app_ipc_lock_exit(&bus_.lock);
    return ok;
}

bool od2_exchange_peek_receipt(od2_notice_t *notice)
{
    if (!notice)
        return false;
    app_ipc_lock_enter(&bus_.lock);
    const bool ready = od2_receipts_peek(&bus_.receipts, notice);
    app_ipc_lock_exit(&bus_.lock);
    return ready;
}

bool od2_exchange_finish_receipt(uint32_t request_id, uint32_t trace_id, od2_notice_kind_t kind)
{
    app_ipc_lock_enter(&bus_.lock);
    const od2_receipt_identity_t identity = { .request_id = request_id, .trace_id = trace_id };
    const bool                   done     = od2_receipts_finish(&bus_.receipts, identity, kind);
    if (done)
        ++bus_.routes[OD2_ENDPOINT_DIRECT].stats.delivered;
    app_ipc_lock_exit(&bus_.lock);
    return done;
}

bool od2_exchange_drop_receipt(uint32_t request_id, uint32_t trace_id)
{
    app_ipc_lock_enter(&bus_.lock);
    const od2_receipt_identity_t identity  = { .request_id = request_id, .trace_id = trace_id };
    const bool                   discarded = od2_receipts_discard(&bus_.receipts, identity);
    app_ipc_lock_exit(&bus_.lock);
    return discarded;
}

bool od2_exchange_state(const od2_state_changed_event_t *value)
{
    if (value == NULL) {
        return false;
    }
    const osal_ticks_t now = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    route_t *route = &bus_.routes[OD2_ENDPOINT_DIRECT];
    ++route->stats.offered;
    const bool accepted = route->open;
    if (!accepted) {
        ++route->stats.closed;
    } else if (bus_.state_pending) {
        bus_.state_hint.changed_mask |= value->changed_mask;
        bus_.state_hint.sequence = value->sequence;
        ++route->stats.coalesced;
    } else {
        bus_.state_hint      = *value;
        bus_.state_tick      = now;
        bus_.state_pending   = true;
        const unsigned count = route->count + od2_receipts_ready(&bus_.receipts) + 1U;
        if (count > route->stats.peak)
            route->stats.peak = count;
    }
    app_ipc_lock_exit(&bus_.lock);
    return accepted;
}

bool od2_exchange_fault(const od2_component_fault_event_t *value)
{
    if (value == NULL) {
        return false;
    }
    return send_notice(&(od2_notice_t){ .kind = OD2_NOTICE_FAULT, .data.fault = *value });
}

bool od2_exchange_gear(const od2_mesh_gear_event_t *value)
{
    if (value == NULL) {
        return false;
    }
    const osal_ticks_t now = osal_tick_count();
    app_ipc_lock_enter(&bus_.lock);
    const int i = reserve(&bus_.routes[OD2_ENDPOINT_MESH], MESH_SLOTS, true);
    if (i >= 0) {
        bus_.gears[i].value = *value;
        bus_.gears[i].tick  = now;
    }
    app_ipc_lock_exit(&bus_.lock);
    return i >= 0;
}
bool od2_exchange_take_notice(od2_notice_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t           *r   = &bus_.routes[OD2_ENDPOINT_DIRECT];
    const osal_ticks_t now = osal_tick_count();
    bool               ok  = false;
    app_ipc_lock_enter(&bus_.lock);
    if (r->count) {
        const direct_slot_t *slot = &bus_.notices[r->head];
        *out                      = slot->value;
        release(r, DIRECT_SLOTS, now - slot->tick);
        ok = true;
    } else if (bus_.state_pending) {
        *out               = (od2_notice_t){ .kind = OD2_NOTICE_STATE, .data.state = bus_.state_hint };
        bus_.state_pending = false;
        ++r->stats.delivered;
        const osal_ticks_t age  = now - bus_.state_tick;
        const uint32_t     wait = (int32_t)age > 0 ? osal_ticks_to_ms(age) : 0U;
        if (wait > r->stats.max_wait_ms)
            r->stats.max_wait_ms = wait;
        ok = true;
    }
    app_ipc_lock_exit(&bus_.lock);
    return ok;
}

bool od2_exchange_take_gear(od2_mesh_gear_event_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t           *r   = &bus_.routes[OD2_ENDPOINT_MESH];
    const osal_ticks_t now = osal_tick_count();
    bool               ok  = false;
    app_ipc_lock_enter(&bus_.lock);
    if (r->count) {
        const mesh_slot_t *slot = &bus_.gears[r->head];
        *out                    = slot->value;
        release(r, MESH_SLOTS, now - slot->tick);
        ok = true;
    }
    app_ipc_lock_exit(&bus_.lock);
    return ok;
}

void od2_exchange_statistics(od2_endpoint_t id, od2_route_stats_t *out)
{
    if (out != NULL && (unsigned)id < OD2_ENDPOINT_COUNT) {
        app_ipc_lock_enter(&bus_.lock);
        *out = bus_.routes[id].stats;
        app_ipc_lock_exit(&bus_.lock);
    }
}

void od2_exchange_hand_lock(bool locked)
{
    hand_lock_mailbox_store(&hand_lock_, &locked);
}

bool od2_exchange_take_hand_lock(bool *locked)
{
    return hand_lock_mailbox_take(&hand_lock_, locked);
}

/** @copydoc od2_exchange_publish_view */
void od2_exchange_publish_view(const od2_observation_t *view)
{
    if (!view)
        return;
    app_ipc_lock_enter(&observation_.lock);
    if (observation_.open) {
        observation_.value = *view;
        observation_.valid = true;
    }
    app_ipc_lock_exit(&observation_.lock);
}

/** @copydoc od2_exchange_read_view */
bool od2_exchange_read_view(od2_observation_t *view)
{
    if (!view)
        return false;
    app_ipc_lock_enter(&observation_.lock);
    const bool valid = observation_.valid;
    if (valid)
        *view = observation_.value;
    app_ipc_lock_exit(&observation_.lock);
    if (!valid)
        memset(view, 0, sizeof(*view));
    return valid;
}

/** @copydoc od2_exchange_read_desk */
bool od2_exchange_read_desk(od2_desk_snapshot_t *desk)
{
    if (!desk)
        return false;
    app_ipc_lock_enter(&observation_.lock);
    const bool valid = observation_.valid && observation_.value.desk_valid;
    if (valid)
        *desk = observation_.value.desk;
    app_ipc_lock_exit(&observation_.lock);
    return valid;
}

/** @copydoc od2_exchange_read_follow */
bool od2_exchange_read_follow(od2_follow_status_t *follow)
{
    if (!follow)
        return false;
    app_ipc_lock_enter(&observation_.lock);
    const bool valid = observation_.valid && observation_.value.follow_valid;
    if (valid)
        *follow = observation_.value.follow;
    app_ipc_lock_exit(&observation_.lock);
    return valid;
}

/** @copydoc od2_exchange_read_hand_save */
bool od2_exchange_read_hand_save(uint8_t *gear, uint32_t *sequence)
{
    if (!gear || !sequence)
        return false;
    app_ipc_lock_enter(&observation_.lock);
    const bool valid = observation_.valid;
    if (valid) {
        *gear     = observation_.value.hand_saved_gear;
        *sequence = observation_.value.hand_save_sequence;
    }
    app_ipc_lock_exit(&observation_.lock);
    return valid;
}

/** @copydoc od2_exchange_keyboard_max_mm */
float od2_exchange_keyboard_max_mm(void)
{
    app_ipc_lock_enter(&observation_.lock);
    const float value = observation_.valid ? observation_.value.keyboard_max_mm : 0.0F;
    app_ipc_lock_exit(&observation_.lock);
    return value;
}
