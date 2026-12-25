/**
 * @file od2_exchange.c
 * @brief 有界的内联消息槽，无 broker 线程、订阅注册、堆或回调扇出。
 */
#include "od2_exchange.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

enum {
    COMMAND_ORDINARY = 8,
    COMMAND_SLOTS    = COMMAND_ORDINARY + 4,
    DIRECT_SLOTS     = 8,
    MESH_SLOTS       = 4
};
typedef struct {
    bool              open;
    uint8_t           head, count;
    od2_route_stats_t stats;
} route_t;
typedef struct {
    od2_command_t value;
    TickType_t    tick;
    bool          canceled, candidate;
} command_slot_t;
typedef struct {
    od2_notice_t value;
    TickType_t   tick;
} direct_slot_t;
typedef struct {
    od2_mesh_gear_event_t value;
    TickType_t            tick;
} mesh_slot_t;
/** 限定容量、统计和唤醒对象统一由 Exchange 拥有；无跨模块可写状态。 */
static struct {
    struct {
        bool value, dirty;
    } hand;
    route_t           routes[OD2_ENDPOINT_COUNT];
    command_slot_t    commands[COMMAND_SLOTS];
    uint8_t           order[COMMAND_SLOTS];
    direct_slot_t     notices[DIRECT_SLOTS];
    mesh_slot_t       gears[MESH_SLOTS];
    unsigned          usage[5];
    portMUX_TYPE      lock;
    StaticSemaphore_t wake_store;
    SemaphoreHandle_t wake;
} bus_ = { .lock = portMUX_INITIALIZER_UNLOCKED };

/* 初始化由组合根在启动任何生产者之前执行。唤醒量在整个固件生命周期内有效。 */
bool od2_exchange_start(void)
{
    if (bus_.wake == NULL) {
        for (unsigned i = 0; i < COMMAND_SLOTS; ++i) {
            bus_.order[i] = i;
        }
        bus_.wake = xSemaphoreCreateBinaryStatic(&bus_.wake_store);
    }
    return bus_.wake != NULL;
}

void od2_exchange_open(od2_endpoint_t id, bool open)
{
    if ((unsigned)id >= OD2_ENDPOINT_COUNT) {
        return;
    }
    portENTER_CRITICAL(&bus_.lock);
    route_t *r = &bus_.routes[id];
    if (!open) {
        r->stats.discarded += r->count;
        r->head  = 0;
        r->count = 0;
        if (id == OD2_ENDPOINT_CONTROL) {
            bus_.hand.dirty = false;
            for (unsigned i = 0; i < 5U; ++i) {
                bus_.usage[i] = 0;
            }
        }
    }
    r->open = open;
    portEXIT_CRITICAL(&bus_.lock);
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
static void release(route_t *r, unsigned cap, TickType_t age)
{
    r->head = (r->head + 1U) % cap;
    r->count--;
    r->stats.delivered++;
    uint32_t ms = (int32_t)age > 0 ? pdTICKS_TO_MS(age) : 0U;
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

bool od2_exchange_command(const od2_command_t *value)
{
    if (value == NULL || bus_.wake == NULL) {
        return false;
    }
    const unsigned   group = command_class(value);
    const TickType_t now   = xTaskGetTickCount();
    portENTER_CRITICAL(&bus_.lock);
    const int i =
        reserve(&bus_.routes[OD2_ENDPOINT_CONTROL], COMMAND_SLOTS, bus_.usage[group] < (group ? 1U : COMMAND_ORDINARY));
    if (i >= 0) {
        command_slot_t *slot = &bus_.commands[bus_.order[i]];
        slot->value          = *value;
        slot->tick           = now;
        slot->canceled       = false;
        slot->candidate      = false;
        bus_.usage[group]++;
    }
    portEXIT_CRITICAL(&bus_.lock);
    if (i >= 0) {
        (void)xSemaphoreGive(bus_.wake);
    }
    return i >= 0;
}

/** @brief 非阻塞取队首值及停机作废标记，不调用业务回调。 */
static bool try_command(od2_delivery_t *value)
{
    route_t         *r   = &bus_.routes[OD2_ENDPOINT_CONTROL];
    const TickType_t now = xTaskGetTickCount();
    bool             ok  = false;
    portENTER_CRITICAL(&bus_.lock);
    if (r->count) {
        command_slot_t *slot = &bus_.commands[bus_.order[r->head]];
        value->command       = slot->value;
        value->canceled      = slot->canceled;
        bus_.usage[command_class(&slot->value)]--;
        release(r, COMMAND_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return ok;
}

bool od2_exchange_take_command(od2_delivery_t *value, uint32_t timeout_ms)
{
    if (value == NULL || bus_.wake == NULL) {
        return false;
    }
    if (try_command(value)) {
        return true;
    }
    (void)xSemaphoreTake(bus_.wake, pdMS_TO_TICKS(timeout_ms));
    return try_command(value);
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

bool od2_exchange_take_stop(od2_command_t *stop)
{
    if (!stop) {
        return false;
    }
    route_t         *r     = &bus_.routes[OD2_ENDPOINT_CONTROL];
    const TickType_t now   = xTaskGetTickCount();
    bool             found = false;
    portENTER_CRITICAL(&bus_.lock);
    for (unsigned k = 0U; k < r->count; k++) {
        const uint8_t   index = bus_.order[(r->head + k) % COMMAND_SLOTS];
        command_slot_t *slot  = &bus_.commands[index];
        const unsigned  group = command_class(&slot->value);
        if (group == 0U) {
            continue;
        }
        *stop = slot->value;
        for (unsigned j = k; j > 0U; j--) {
            const uint8_t prev                        = bus_.order[(r->head + j - 1U) % COMMAND_SLOTS];
            bus_.commands[prev].candidate             = can_start_motion(&bus_.commands[prev].value);
            bus_.order[(r->head + j) % COMMAND_SLOTS] = prev;
        }
        bus_.order[r->head] = index;
        bus_.usage[group]--;
        release(r, COMMAND_SLOTS, now - slot->tick);
        found = true;
        break;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return found;
}

void od2_exchange_finish_stop(bool dispatched)
{
    portENTER_CRITICAL(&bus_.lock);
    route_t *r = &bus_.routes[OD2_ENDPOINT_CONTROL];
    for (unsigned k = 0; k < r->count; ++k) {
        command_slot_t *slot = &bus_.commands[bus_.order[(r->head + k) % COMMAND_SLOTS]];
        if (slot->candidate) {
            slot->canceled |= dispatched;
            slot->candidate = false;
        }
    }
    portEXIT_CRITICAL(&bus_.lock);
}

/** @brief 将内联 notice 拷贝至 Direct 专属 FIFO，未在线或已满显式返回失败。 */
static bool send_notice(const od2_notice_t *value)
{
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&bus_.lock);
    const int i = reserve(&bus_.routes[OD2_ENDPOINT_DIRECT], DIRECT_SLOTS, true);
    if (i >= 0) {
        bus_.notices[i].value = *value;
        bus_.notices[i].tick  = now;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return i >= 0;
}
bool od2_exchange_result(const od2_command_result_t *value)
{
    if (value == NULL) {
        return false;
    }
    if (value->source != OD2_SOURCE_BLE_DIRECT || value->request_id == 0U) {
        /* 非直连请求无此消费者；保持其自己的回执语义。 */
        return true;
    }
    return send_notice(&(od2_notice_t){ .kind = OD2_NOTICE_RESULT, .data.result = *value });
}

bool od2_exchange_outcome(const od2_operation_outcome_t *value)
{
    if (value == NULL) {
        return false;
    }
    if (value->source != OD2_SOURCE_BLE_DIRECT || value->request_id == 0U) {
        /* 非直连请求无此消费者；保持其自己的回执语义。 */
        return true;
    }
    return send_notice(&(od2_notice_t){ .kind = OD2_NOTICE_OUTCOME, .data.outcome = *value });
}

bool od2_exchange_state(const od2_state_changed_event_t *value)
{
    if (value == NULL) {
        return false;
    }
    return send_notice(&(od2_notice_t){ .kind = OD2_NOTICE_STATE, .data.state = *value });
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
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&bus_.lock);
    const int i = reserve(&bus_.routes[OD2_ENDPOINT_MESH], MESH_SLOTS, true);
    if (i >= 0) {
        bus_.gears[i].value = *value;
        bus_.gears[i].tick  = now;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return i >= 0;
}
bool od2_exchange_take_notice(od2_notice_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t         *r   = &bus_.routes[OD2_ENDPOINT_DIRECT];
    const TickType_t now = xTaskGetTickCount();
    bool             ok  = false;
    portENTER_CRITICAL(&bus_.lock);
    if (r->count) {
        const direct_slot_t *slot = &bus_.notices[r->head];
        *out                      = slot->value;
        release(r, DIRECT_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return ok;
}

bool od2_exchange_take_gear(od2_mesh_gear_event_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t         *r   = &bus_.routes[OD2_ENDPOINT_MESH];
    const TickType_t now = xTaskGetTickCount();
    bool             ok  = false;
    portENTER_CRITICAL(&bus_.lock);
    if (r->count) {
        const mesh_slot_t *slot = &bus_.gears[r->head];
        *out                    = slot->value;
        release(r, MESH_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return ok;
}

void od2_exchange_statistics(od2_endpoint_t id, od2_route_stats_t *out)
{
    if (out != NULL && (unsigned)id < OD2_ENDPOINT_COUNT) {
        portENTER_CRITICAL(&bus_.lock);
        *out = bus_.routes[id].stats;
        portEXIT_CRITICAL(&bus_.lock);
    }
}

void od2_exchange_hand_lock(bool locked)
{
    portENTER_CRITICAL(&bus_.lock);
    bus_.hand.value = locked;
    bus_.hand.dirty = true;
    portEXIT_CRITICAL(&bus_.lock);
}

bool od2_exchange_take_hand_lock(bool *locked)
{
    if (locked == NULL) {
        return false;
    }
    portENTER_CRITICAL(&bus_.lock);
    bool available = bus_.hand.dirty;
    if (available) {
        *locked         = bus_.hand.value;
        bus_.hand.dirty = false;
    }
    portEXIT_CRITICAL(&bus_.lock);
    return available;
}
