/**
 * @file od2_exchange.c
 * @brief 有界的内联消息槽，无 broker 线程、订阅注册、堆或回调扇出。
 */
#include "od2_exchange.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

enum { COMMAND_ORDINARY = 8, COMMAND_SLOTS = COMMAND_ORDINARY + 2, DIRECT_SLOTS = 8, MESH_SLOTS = 4 };
typedef struct {
    bool open;
    uint8_t head, count;
    od2_route_stats_t stats;
} route_t;
typedef struct { od2_command_t value; TickType_t tick; } command_slot_t;
typedef struct { od2_notice_t value; TickType_t tick; } direct_slot_t;
typedef struct { od2_mesh_gear_event_t value; TickType_t tick; } mesh_slot_t;
static route_t routes_[OD2_ENDPOINT_COUNT];
static command_slot_t commands_[COMMAND_SLOTS];
static direct_slot_t notices_[DIRECT_SLOTS];
static mesh_slot_t gears_[MESH_SLOTS];
static unsigned usage_[3];
static portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t wake_store_;
static SemaphoreHandle_t wake_;

/* 初始化由组合根在启动任何生产者之前执行。唤醒量在整个固件生命周期内有效。 */
bool od2_exchange_start(void)
{
    if (wake_ == NULL) {
        wake_ = xSemaphoreCreateBinaryStatic(&wake_store_);
    }
    return wake_ != NULL;
}

void od2_exchange_open(od2_endpoint_t id, bool open)
{
    if ((unsigned)id >= OD2_ENDPOINT_COUNT) {
        return;
    }
    portENTER_CRITICAL(&lock_);
    route_t *r = &routes_[id];
    if (!open) {
        r->stats.discarded += r->count;
        r->head = 0;
        r->count = 0;
        if (id == OD2_ENDPOINT_CONTROL) {
            usage_[0] = usage_[1] = usage_[2] = 0;
        }
    }
    r->open = open;
    portEXIT_CRITICAL(&lock_);
}

/* 此处所有队列操作在同一把短临界区内，仅做有界 POD 复制。 */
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

/* 给两个轴各保留一个急停准入名额。按原先后执行，以免早先的运动在急停后重放。 */
static unsigned command_class(od2_command_type_t type)
{
    if (type == OD2_CMD_DESK_EMERGENCY_STOP) {
        return 1U;
    }
    return type == OD2_CMD_KEYBOARD_EMERGENCY_STOP ? 2U : 0U;
}

bool od2_exchange_command(const od2_command_t *value)
{
    if (value == NULL || wake_ == NULL) {
        return false;
    }
    const unsigned group = command_class(value->type);
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&lock_);
    const int i = reserve(&routes_[OD2_ENDPOINT_CONTROL], COMMAND_SLOTS, usage_[group] < (group ? 1U : COMMAND_ORDINARY));
    if (i >= 0) {
        commands_[i].value = *value;
        commands_[i].tick = now;
        usage_[group]++;
    }
    portEXIT_CRITICAL(&lock_);
    if (i >= 0) {
        (void)xSemaphoreGive(wake_);
    }
    return i >= 0;
}

static bool try_command(od2_command_t *value)
{
    route_t *r = &routes_[OD2_ENDPOINT_CONTROL];
    const TickType_t now = xTaskGetTickCount();
    bool ok = false;
    portENTER_CRITICAL(&lock_);
    if (r->count) {
        command_slot_t *slot = &commands_[r->head];
        *value = slot->value;
        usage_[command_class(value->type)]--;
        release(r, COMMAND_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&lock_);
    return ok;
}

bool od2_exchange_take_command(od2_command_t *value, uint32_t timeout_ms)
{
    if (value == NULL || wake_ == NULL) {
        return false;
    }
    if (try_command(value)) {
        return true;
    }
    (void)xSemaphoreTake(wake_, pdMS_TO_TICKS(timeout_ms));
    return try_command(value);
}

static bool send_notice(const od2_notice_t *value)
{
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&lock_);
    const int i = reserve(&routes_[OD2_ENDPOINT_DIRECT], DIRECT_SLOTS, true);
    if (i >= 0) {
        notices_[i].value = *value;
        notices_[i].tick = now;
    }
    portEXIT_CRITICAL(&lock_);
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
    portENTER_CRITICAL(&lock_);
    const int i = reserve(&routes_[OD2_ENDPOINT_MESH], MESH_SLOTS, true);
    if (i >= 0) {
        gears_[i].value = *value;
        gears_[i].tick = now;
    }
    portEXIT_CRITICAL(&lock_);
    return i >= 0;
}
bool od2_exchange_take_notice(od2_notice_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t *r = &routes_[OD2_ENDPOINT_DIRECT];
    const TickType_t now = xTaskGetTickCount();
    bool ok = false;
    portENTER_CRITICAL(&lock_);
    if (r->count) {
        const direct_slot_t *slot = &notices_[r->head];
        *out = slot->value;
        release(r, DIRECT_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&lock_);
    return ok;
}

bool od2_exchange_take_gear(od2_mesh_gear_event_t *out)
{
    if (out == NULL) {
        return false;
    }
    route_t *r = &routes_[OD2_ENDPOINT_MESH];
    const TickType_t now = xTaskGetTickCount();
    bool ok = false;
    portENTER_CRITICAL(&lock_);
    if (r->count) {
        const mesh_slot_t *slot = &gears_[r->head];
        *out = slot->value;
        release(r, MESH_SLOTS, now - slot->tick);
        ok = true;
    }
    portEXIT_CRITICAL(&lock_);
    return ok;
}

void od2_exchange_statistics(od2_endpoint_t id, od2_route_stats_t *out)
{
    if (out != NULL && (unsigned)id < OD2_ENDPOINT_COUNT) {
        portENTER_CRITICAL(&lock_);
        *out = routes_[id].stats;
        portEXIT_CRITICAL(&lock_);
    }
}
