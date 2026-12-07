/**
 * @file sys_notify.c
 * @brief 使用固定资源实现组件事件发布、请求响应和定时发布。
 */
#include "sys_notify.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/task.h"

enum {
    SYS_NOTIFY_MESSAGE_SLOT_COUNT = 8,
    SYS_NOTIFY_INGRESS_QUEUE_LENGTH = 8,
    SYS_NOTIFY_SUBSCRIPTION_COUNT = 24,
    SYS_NOTIFY_TRANSACTION_COUNT = 8,
    SYS_NOTIFY_TIMER_COUNT = 8,
    SYS_NOTIFY_BROKER_TASK_STACK_BYTES = 3072,
    SYS_NOTIFY_BROKER_TASK_STACK_ELEMENT_COUNT = SYS_NOTIFY_BROKER_TASK_STACK_BYTES / sizeof(StackType_t),
    SYS_NOTIFY_BROKER_TASK_PRIORITY = 5,
    SYS_NOTIFY_BROKER_MAX_WAIT_MS = 1000,
    SYS_NOTIFY_RESOURCE_LOG_INTERVAL_MS = 30000,
    SYS_NOTIFY_INVALID_TIMER_INDEX = UINT16_MAX,
};

typedef struct {
    uint16_t slot_index;
    uint32_t generation;
} sys_notify_slot_token_t;

typedef enum {
    SYS_NOTIFY_INGRESS_MESSAGE = 0,
    SYS_NOTIFY_INGRESS_WAKE,
} sys_notify_ingress_type_t;

typedef struct {
    sys_notify_ingress_type_t type;
    sys_notify_slot_token_t token;
} sys_notify_ingress_item_t;

typedef struct {
    sys_notify_delivery_t delivery;
    sys_notify_event_key_t event_key;
    sys_notify_component_id_t source_component;
    sys_notify_component_id_t target_component;
    uint32_t transaction_id;
    bool is_response_required;
    uint32_t response_timeout_ms;
    sys_notify_response_status_t response_status;
    const void* payload;
    size_t payload_length;
    uint16_t timer_index;
    uint32_t timer_generation;
    TickType_t created_tick;
} sys_notify_slot_request_t;

typedef struct {
    bool is_allocated;
    uint16_t reference_count;
    uint32_t generation;
    sys_notify_delivery_t delivery;
    sys_notify_event_key_t event_key;
    sys_notify_component_id_t source_component;
    sys_notify_component_id_t target_component;
    uint32_t transaction_id;
    bool is_response_required;
    uint32_t response_timeout_ms;
    sys_notify_response_status_t response_status;
    size_t payload_length;
    uint16_t timer_index;
    uint32_t timer_generation;
    TickType_t created_tick;
    uint8_t payload[SYS_NOTIFY_MAX_PAYLOAD_BYTES];
} sys_notify_message_slot_t;

typedef struct {
    bool is_allocated;
    sys_notify_subscription_t subscription;
} sys_notify_subscription_slot_t;

typedef struct {
    bool is_allocated;
    bool is_response_queued;
    bool has_timed_out;
    uint32_t transaction_id;
    sys_notify_event_key_t event_key;
    sys_notify_component_id_t source_component;
    sys_notify_component_id_t target_component;
    TickType_t deadline_tick;
    sys_notify_response_callback_t response_callback;
    void* user_context;
} sys_notify_transaction_slot_t;

typedef struct {
    bool is_allocated;
    bool is_running;
    bool is_message_pending;
    uint32_t generation;
    sys_notify_event_key_t event_key;
    sys_notify_component_id_t source_component;
    sys_notify_timer_mode_t mode;
    TickType_t initial_delay_ticks;
    TickType_t period_ticks;
    TickType_t deadline_tick;
    size_t payload_length;
    uint8_t payload[SYS_NOTIFY_MAX_PAYLOAD_BYTES];
} sys_notify_timer_slot_t;

typedef struct {
    bool is_valid;
    uint16_t timer_index;
    uint32_t timer_generation;
    sys_notify_event_key_t event_key;
    sys_notify_component_id_t source_component;
    size_t payload_length;
    uint8_t payload[SYS_NOTIFY_MAX_PAYLOAD_BYTES];
} sys_notify_timer_snapshot_t;

static sys_notify_message_slot_t s_message_slots[SYS_NOTIFY_MESSAGE_SLOT_COUNT];
static sys_notify_subscription_slot_t s_subscription_slots[SYS_NOTIFY_SUBSCRIPTION_COUNT];
static sys_notify_transaction_slot_t s_transaction_slots[SYS_NOTIFY_TRANSACTION_COUNT];
static sys_notify_timer_slot_t s_timer_slots[SYS_NOTIFY_TIMER_COUNT];
static QueueHandle_t s_component_queues[SYS_NOTIFY_COMPONENT_COUNT];
static QueueHandle_t s_ingress_queue;
static StaticQueue_t s_ingress_queue_control;
static uint8_t s_ingress_queue_storage[SYS_NOTIFY_INGRESS_QUEUE_LENGTH * sizeof(sys_notify_ingress_item_t)];
static StaticTask_t s_broker_task_control;
static StackType_t s_broker_task_stack[SYS_NOTIFY_BROKER_TASK_STACK_ELEMENT_COUNT];
static TaskHandle_t s_broker_task_handle;
static sys_notify_statistics_t s_statistics;
static const char* s_tag = "sys_notify";
static portMUX_TYPE s_context_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_next_transaction_id;
static bool s_is_starting;
static bool s_is_started;

/* 判断组件标识是否可用于事件路由。 */
static bool prv_is_component_valid(sys_notify_component_id_t component_id) {
    return (component_id > SYS_NOTIFY_COMPONENT_NONE) && (component_id < SYS_NOTIFY_COMPONENT_COUNT);
}

/* 判断复合事件键是否包含有效归属组件和非零内部编号。 */
static bool prv_is_event_key_valid(sys_notify_event_key_t event_key) {
    return prv_is_component_valid(event_key.owner) && (event_key.event_id != 0U);
}

/* 判断两个复合事件键是否指向同一业务事件。 */
static bool prv_are_event_keys_equal(sys_notify_event_key_t left, sys_notify_event_key_t right) {
    return (left.owner == right.owner) && (left.event_id == right.event_id);
}

/* 判断载荷指针和长度是否满足固定消息池边界。 */
static bool prv_is_payload_valid(const void* payload, size_t payload_length, size_t maximum_length) {
    if (payload_length > maximum_length) {
        return false;
    }
    return (payload_length == 0U) || (payload != NULL);
}

/* 对无符号统计值执行饱和递增，调用方必须持有上下文锁。 */
static void prv_increment_counter_locked(uint32_t* counter) {
    if (*counter < UINT32_MAX) {
        ++(*counter);
    }
}

/* 更新无符号最高水位，调用方必须持有上下文锁。 */
static void prv_update_high_water_locked(uint32_t* high_water, uint32_t current_value) {
    if (current_value > *high_water) {
        *high_water = current_value;
    }
}

/* 在线程安全短临界区内对统计值执行饱和递增。 */
static void prv_increment_counter(uint32_t* counter) {
    portENTER_CRITICAL(&s_context_lock);
    prv_increment_counter_locked(counter);
    portEXIT_CRITICAL(&s_context_lock);
}

/* 在 ISR 短临界区内对统计值执行饱和递增。 */
static void prv_increment_counter_from_isr(uint32_t* counter) {
    portENTER_CRITICAL_ISR(&s_context_lock);
    prv_increment_counter_locked(counter);
    portEXIT_CRITICAL_ISR(&s_context_lock);
}

/* 判断当前 tick 是否已经到达包含回绕语义的截止点。 */
static bool prv_has_tick_reached(TickType_t current_tick, TickType_t deadline_tick) {
    return (BaseType_t)(current_tick - deadline_tick) >= 0;
}

/* 将毫秒转换为至少一个 tick 的定时值。 */
static TickType_t prv_milliseconds_to_ticks(uint32_t milliseconds) {
    TickType_t ticks = pdMS_TO_TICKS(milliseconds);
    if ((milliseconds > 0U) && (ticks == 0U)) {
        ticks = 1U;
    }
    return ticks;
}

/* 在消息槽最终释放时解除对应定时器的待处理标记。 */
static void prv_clear_timer_pending_locked(const sys_notify_message_slot_t* message_slot) {
    if ((message_slot->timer_index >= SYS_NOTIFY_TIMER_COUNT) ||
        (message_slot->timer_index == SYS_NOTIFY_INVALID_TIMER_INDEX)) {
        return;
    }

    sys_notify_timer_slot_t* timer_slot = &s_timer_slots[message_slot->timer_index];
    if (timer_slot->is_allocated && (timer_slot->generation == message_slot->timer_generation)) {
        timer_slot->is_message_pending = false;
    }
}

/* 申请固定消息槽并建立一项初始引用，调用方必须持有上下文锁。 */
static bool prv_acquire_message_slot_locked(const sys_notify_slot_request_t* request,
                                            sys_notify_slot_token_t* token) {
    for (size_t index = 0U; index < SYS_NOTIFY_MESSAGE_SLOT_COUNT; ++index) {
        sys_notify_message_slot_t* slot = &s_message_slots[index];
        if (slot->is_allocated) {
            continue;
        }

        ++slot->generation;
        if (slot->generation == 0U) {
            ++slot->generation;
        }
        slot->is_allocated = true;
        slot->reference_count = 1U;
        slot->delivery = request->delivery;
        slot->event_key = request->event_key;
        slot->source_component = request->source_component;
        slot->target_component = request->target_component;
        slot->transaction_id = request->transaction_id;
        slot->is_response_required = request->is_response_required;
        slot->response_timeout_ms = request->response_timeout_ms;
        slot->response_status = request->response_status;
        slot->payload_length = request->payload_length;
        slot->timer_index = request->timer_index;
        slot->timer_generation = request->timer_generation;
        slot->created_tick = request->created_tick;
        token->slot_index = (uint16_t)index;
        token->generation = slot->generation;
        return true;
    }
    return false;
}

/* 校验消息令牌并返回对应槽位，调用方必须持有上下文锁。 */
static sys_notify_message_slot_t* prv_find_message_slot_locked(const sys_notify_slot_token_t* token) {
    if ((token == NULL) || (token->slot_index >= SYS_NOTIFY_MESSAGE_SLOT_COUNT)) {
        return NULL;
    }

    sys_notify_message_slot_t* slot = &s_message_slots[token->slot_index];
    if (!slot->is_allocated || (slot->generation != token->generation) || (slot->reference_count == 0U)) {
        return NULL;
    }
    return slot;
}

/* 为订阅者队列增加一项消息槽引用。 */
static bool prv_retain_message_slot(const sys_notify_slot_token_t* token) {
    bool is_retained = false;

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_message_slot_t* slot = prv_find_message_slot_locked(token);
    if ((slot != NULL) && (slot->reference_count < UINT16_MAX)) {
        ++slot->reference_count;
        is_retained = true;
    }
    portEXIT_CRITICAL(&s_context_lock);
    return is_retained;
}

/* 释放一项消息槽引用，调用方必须持有上下文锁。 */
static bool prv_release_message_slot_locked(const sys_notify_slot_token_t* token) {
    sys_notify_message_slot_t* slot = prv_find_message_slot_locked(token);
    if (slot == NULL) {
        return false;
    }

    --slot->reference_count;
    if (slot->reference_count == 0U) {
        prv_clear_timer_pending_locked(slot);
        slot->is_allocated = false;
        slot->payload_length = 0U;
        slot->timer_index = SYS_NOTIFY_INVALID_TIMER_INDEX;
    }
    return true;
}

/* 在任务上下文释放一项消息槽引用。 */
static bool prv_release_message_slot(const sys_notify_slot_token_t* token) {
    portENTER_CRITICAL(&s_context_lock);
    const bool is_released = prv_release_message_slot_locked(token);
    portEXIT_CRITICAL(&s_context_lock);
    return is_released;
}

/* 在 ISR 上下文释放发布失败消息的初始引用。 */
static bool prv_release_message_slot_from_isr(const sys_notify_slot_token_t* token) {
    portENTER_CRITICAL_ISR(&s_context_lock);
    const bool is_released = prv_release_message_slot_locked(token);
    portEXIT_CRITICAL_ISR(&s_context_lock);
    return is_released;
}

/* 使用有效消息槽构造订阅者队列中的只读消息。 */
static bool prv_build_message(const sys_notify_slot_token_t* token, sys_notify_message_t* message) {
    bool is_valid = false;

    portENTER_CRITICAL(&s_context_lock);
    const sys_notify_message_slot_t* slot = prv_find_message_slot_locked(token);
    if ((slot != NULL) && (message != NULL)) {
        message->delivery = slot->delivery;
        message->event_key = slot->event_key;
        message->source_component = slot->source_component;
        message->target_component = slot->target_component;
        message->transaction_id = slot->transaction_id;
        message->is_response_required = slot->is_response_required;
        message->response_timeout_ms = slot->response_timeout_ms;
        message->response_status = slot->response_status;
        message->payload = slot->payload;
        message->payload_length = slot->payload_length;
        message->slot_index = token->slot_index;
        message->generation = token->generation;
        message->created_tick = slot->created_tick;
        is_valid = true;
    }
    portEXIT_CRITICAL(&s_context_lock);
    return is_valid;
}

/* 申请并填充任务上下文使用的消息槽。 */
static bool prv_create_message_slot(const sys_notify_slot_request_t* request, sys_notify_slot_token_t* token) {
    sys_notify_slot_request_t timed_request = *request;
    timed_request.created_tick = xTaskGetTickCount();

    portENTER_CRITICAL(&s_context_lock);
    const bool is_started = s_is_started;
    const bool has_slot = is_started && prv_acquire_message_slot_locked(&timed_request, token);
    portEXIT_CRITICAL(&s_context_lock);
    if (!has_slot) {
        return false;
    }

    if (request->payload_length > 0U) {
        memcpy(s_message_slots[token->slot_index].payload, request->payload, request->payload_length);
    }
    return true;
}

/* 读取组件在系统生命周期内保持有效的队列句柄。 */
static QueueHandle_t prv_get_component_queue(sys_notify_component_id_t component_id) {
    QueueHandle_t target_queue;

    portENTER_CRITICAL(&s_context_lock);
    target_queue = s_component_queues[component_id];
    portEXIT_CRITICAL(&s_context_lock);
    return target_queue;
}

/* 将消息的一项引用非阻塞投递到指定组件队列。 */
static bool prv_deliver_to_component(const sys_notify_slot_token_t* token,
                                     sys_notify_component_id_t component_id) {
    QueueHandle_t target_queue = prv_get_component_queue(component_id);
    if (target_queue == NULL) {
        prv_increment_counter(&s_statistics.unbound_drop_count);
        ESP_LOGW(s_tag, "Delivery failed: target=%u reason=unbound", (unsigned)component_id);
        return false;
    }
    if (!prv_retain_message_slot(token)) {
        prv_increment_counter(&s_statistics.no_slot_drop_count);
        ESP_LOGW(s_tag, "Delivery failed: target=%u reason=invalid_slot", (unsigned)component_id);
        return false;
    }

    sys_notify_message_t message;
    if (!prv_build_message(token, &message)) {
        (void)prv_release_message_slot(token);
        ESP_LOGW(s_tag, "Delivery failed: target=%u reason=stale_slot", (unsigned)component_id);
        return false;
    }
    if (xQueueSend(target_queue, &message, 0U) != pdPASS) {
        (void)prv_release_message_slot(token);
        prv_increment_counter(&s_statistics.subscriber_full_drop_count);
        ESP_LOGW(s_tag, "Delivery failed: owner=%u event=%u target=%u transaction=%lu reason=queue_full",
                 (unsigned)message.event_key.owner, (unsigned)message.event_key.event_id,
                 (unsigned)component_id, (unsigned long)message.transaction_id);
        return false;
    }

    portENTER_CRITICAL(&s_context_lock);
    prv_update_high_water_locked(&s_statistics.subscriber_high_water,
                                 (uint32_t)uxQueueMessagesWaiting(target_queue));
    portEXIT_CRITICAL(&s_context_lock);
    prv_increment_counter(&s_statistics.delivered_count);
    ESP_LOGD(s_tag, "Delivered owner=%u event=%u source=%u target=%u transaction=%lu",
             (unsigned)message.event_key.owner, (unsigned)message.event_key.event_id,
             (unsigned)message.source_component, (unsigned)component_id,
             (unsigned long)message.transaction_id);
    return true;
}

/* 查找指定组件对事件键注册的订阅，调用方必须持有上下文锁。 */
static sys_notify_subscription_slot_t* prv_find_subscription_locked(sys_notify_event_key_t event_key,
                                                                    sys_notify_component_id_t component_id) {
    for (size_t index = 0U; index < SYS_NOTIFY_SUBSCRIPTION_COUNT; ++index) {
        sys_notify_subscription_slot_t* slot = &s_subscription_slots[index];
        if (slot->is_allocated && (slot->subscription.subscriber_component == component_id) &&
            prv_are_event_keys_equal(slot->subscription.event_key, event_key)) {
            return slot;
        }
    }
    return NULL;
}

/* 判断指定目标组件是否已经注册对应事件处理器。 */
static bool prv_has_target_subscription(sys_notify_event_key_t event_key,
                                        sys_notify_component_id_t component_id) {
    portENTER_CRITICAL(&s_context_lock);
    const bool is_registered = prv_find_subscription_locked(event_key, component_id) != NULL;
    portEXIT_CRITICAL(&s_context_lock);
    return is_registered;
}

/* 判断任务广播是否至少存在一个已登记订阅者。 */
static bool prv_has_event_subscription(sys_notify_event_key_t event_key) {
    bool is_registered = false;

    portENTER_CRITICAL(&s_context_lock);
    for (size_t index = 0U; index < SYS_NOTIFY_SUBSCRIPTION_COUNT; ++index) {
        const sys_notify_subscription_slot_t* slot = &s_subscription_slots[index];
        if (slot->is_allocated && prv_are_event_keys_equal(slot->subscription.event_key, event_key)) {
            is_registered = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_context_lock);
    return is_registered;
}

/* 响应投递失败时恢复事务，并避免已超时事务让 Broker 零等待自旋。 */
static void prv_defer_transaction_response_locked(sys_notify_transaction_slot_t* transaction) {
    transaction->is_response_queued = false;
    if (transaction->has_timed_out) {
        transaction->deadline_tick = xTaskGetTickCount() +
                                     prv_milliseconds_to_ticks(SYS_NOTIFY_BROKER_MAX_WAIT_MS);
    }
}

/* 将点对点事务的响应投递到请求组件队列。 */
static sys_notify_result_t prv_complete_transaction(uint32_t transaction_id,
                                                    sys_notify_response_status_t status,
                                                    const sys_notify_publish_t* response_payload) {
    sys_notify_slot_request_t slot_request = {
        .delivery = SYS_NOTIFY_DELIVERY_RESPONSE,
        .response_status = status,
        .timer_index = SYS_NOTIFY_INVALID_TIMER_INDEX,
    };

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_transaction_slot_t* transaction = NULL;
    for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
        if (s_transaction_slots[index].is_allocated &&
            (s_transaction_slots[index].transaction_id == transaction_id)) {
            transaction = &s_transaction_slots[index];
            break;
        }
    }
    if ((transaction == NULL) || transaction->is_response_queued) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    transaction->is_response_queued = true;
    slot_request.event_key = transaction->event_key;
    slot_request.source_component = transaction->target_component;
    slot_request.target_component = transaction->source_component;
    slot_request.transaction_id = transaction_id;
    portEXIT_CRITICAL(&s_context_lock);

    if (response_payload != NULL) {
        slot_request.payload = response_payload->payload;
        slot_request.payload_length = response_payload->payload_length;
    }

    sys_notify_slot_token_t token;
    if (!prv_create_message_slot(&slot_request, &token)) {
        portENTER_CRITICAL(&s_context_lock);
        prv_defer_transaction_response_locked(transaction);
        portEXIT_CRITICAL(&s_context_lock);
        prv_increment_counter(&s_statistics.no_slot_drop_count);
        return SYS_NOTIFY_RESULT_NO_MESSAGE_SLOT;
    }

    sys_notify_message_t message;
    QueueHandle_t target_queue = prv_get_component_queue(slot_request.target_component);
    const bool is_message_valid = prv_build_message(&token, &message);
    if (target_queue == NULL) {
        (void)prv_release_message_slot(&token);
        portENTER_CRITICAL(&s_context_lock);
        prv_defer_transaction_response_locked(transaction);
        portEXIT_CRITICAL(&s_context_lock);
        prv_increment_counter(&s_statistics.unbound_drop_count);
        return SYS_NOTIFY_RESULT_TARGET_UNAVAILABLE;
    }
    if (!is_message_valid || (xQueueSendToFront(target_queue, &message, 0U) != pdPASS)) {
        (void)prv_release_message_slot(&token);
        portENTER_CRITICAL(&s_context_lock);
        prv_defer_transaction_response_locked(transaction);
        portEXIT_CRITICAL(&s_context_lock);
        prv_increment_counter(&s_statistics.subscriber_full_drop_count);
        return SYS_NOTIFY_RESULT_QUEUE_FULL;
    }

    portENTER_CRITICAL(&s_context_lock);
    prv_update_high_water_locked(&s_statistics.subscriber_high_water,
                                 (uint32_t)uxQueueMessagesWaiting(target_queue));
    portEXIT_CRITICAL(&s_context_lock);
    prv_increment_counter(&s_statistics.delivered_count);
    return SYS_NOTIFY_RESULT_OK;
}

/* 按运行期订阅表广播消息或投递点对点请求。 */
static void prv_dispatch_message(const sys_notify_slot_token_t* token) {
    sys_notify_message_t message;
    if (!prv_build_message(token, &message)) {
        return;
    }

    bool has_route = false;
    bool was_delivered = false;
    if (message.delivery == SYS_NOTIFY_DELIVERY_PUBLISH) {
        for (size_t index = 0U; index < SYS_NOTIFY_SUBSCRIPTION_COUNT; ++index) {
            sys_notify_component_id_t subscriber_component = SYS_NOTIFY_COMPONENT_NONE;

            portENTER_CRITICAL(&s_context_lock);
            const sys_notify_subscription_slot_t* subscription_slot = &s_subscription_slots[index];
            if (subscription_slot->is_allocated &&
                prv_are_event_keys_equal(subscription_slot->subscription.event_key, message.event_key)) {
                subscriber_component = subscription_slot->subscription.subscriber_component;
            }
            portEXIT_CRITICAL(&s_context_lock);

            if (prv_is_component_valid(subscriber_component)) {
                has_route = true;
                if (prv_deliver_to_component(token, subscriber_component)) {
                    was_delivered = true;
                }
            }
        }
    } else if (message.delivery == SYS_NOTIFY_DELIVERY_REQUEST) {
        has_route = true;
        was_delivered = prv_deliver_to_component(token, message.target_component);
    }

    if (!has_route) {
        prv_increment_counter(&s_statistics.unbound_drop_count);
    }
    if (!was_delivered && (message.delivery == SYS_NOTIFY_DELIVERY_REQUEST) &&
        message.is_response_required) {
        (void)prv_complete_transaction(message.transaction_id, SYS_NOTIFY_RESPONSE_DELIVERY_FAILED, NULL);
    }
    (void)prv_release_message_slot(token);
}

/* 将任务上下文消息提交到 Broker 入口队列。 */
static sys_notify_result_t prv_submit_message(const sys_notify_slot_request_t* slot_request) {
    sys_notify_slot_token_t token;
    if (!prv_create_message_slot(slot_request, &token)) {
        prv_increment_counter(&s_statistics.no_slot_drop_count);
        ESP_LOGW(s_tag, "Broker queue failed: owner=%u event=%u transaction=%lu reason=no_slot",
                 (unsigned)slot_request->event_key.owner, (unsigned)slot_request->event_key.event_id,
                 (unsigned long)slot_request->transaction_id);
        return s_is_started ? SYS_NOTIFY_RESULT_NO_MESSAGE_SLOT : SYS_NOTIFY_RESULT_INVALID_STATE;
    }

    const sys_notify_ingress_item_t ingress_item = {
        .type = SYS_NOTIFY_INGRESS_MESSAGE,
        .token = token,
    };
    if (xQueueSend(s_ingress_queue, &ingress_item, 0U) != pdPASS) {
        (void)prv_release_message_slot(&token);
        prv_increment_counter(&s_statistics.ingress_full_drop_count);
        ESP_LOGW(s_tag, "Broker queue failed: owner=%u event=%u transaction=%lu reason=queue_full",
                 (unsigned)slot_request->event_key.owner, (unsigned)slot_request->event_key.event_id,
                 (unsigned long)slot_request->transaction_id);
        return SYS_NOTIFY_RESULT_QUEUE_FULL;
    }

    portENTER_CRITICAL(&s_context_lock);
    prv_update_high_water_locked(&s_statistics.ingress_high_water,
                                 (uint32_t)uxQueueMessagesWaiting(s_ingress_queue));
    portEXIT_CRITICAL(&s_context_lock);
    prv_increment_counter(&s_statistics.published_count);
    ESP_LOGD(s_tag, "Broker queued delivery=%u owner=%u event=%u source=%u target=%u transaction=%lu",
             (unsigned)slot_request->delivery, (unsigned)slot_request->event_key.owner,
             (unsigned)slot_request->event_key.event_id, (unsigned)slot_request->source_component,
             (unsigned)slot_request->target_component, (unsigned long)slot_request->transaction_id);
    return SYS_NOTIFY_RESULT_OK;
}

/* 唤醒 Broker 以重新计算最近的事务或定时器截止点。 */
static void prv_wake_broker(void) {
    const sys_notify_ingress_item_t ingress_item = {
        .type = SYS_NOTIFY_INGRESS_WAKE,
    };
    (void)xQueueSend(s_ingress_queue, &ingress_item, 0U);
}

/* 处理已经到期的请求事务并向请求组件投递超时响应。 */
static void prv_process_transaction_timeouts(TickType_t current_tick) {
    for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
        uint32_t transaction_id = 0U;

        portENTER_CRITICAL(&s_context_lock);
        sys_notify_transaction_slot_t* transaction = &s_transaction_slots[index];
        if (transaction->is_allocated && !transaction->is_response_queued &&
            prv_has_tick_reached(current_tick, transaction->deadline_tick)) {
            transaction_id = transaction->transaction_id;
            if (!transaction->has_timed_out) {
                transaction->has_timed_out = true;
                prv_increment_counter_locked(&s_statistics.request_timeout_count);
            }
        }
        portEXIT_CRITICAL(&s_context_lock);

        if (transaction_id != 0U) {
            (void)prv_complete_transaction(transaction_id, SYS_NOTIFY_RESPONSE_TIMEOUT, NULL);
        }
    }
}

/* 捕获一项已到期定时器并推进其下一截止点。 */
static sys_notify_timer_snapshot_t prv_take_due_timer(size_t index, TickType_t current_tick) {
    sys_notify_timer_snapshot_t snapshot = {0};

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_timer_slot_t* timer = &s_timer_slots[index];
    if (!timer->is_allocated || !timer->is_running || !prv_has_tick_reached(current_tick, timer->deadline_tick)) {
        portEXIT_CRITICAL(&s_context_lock);
        return snapshot;
    }

    if (timer->mode == SYS_NOTIFY_TIMER_ONCE) {
        timer->is_running = false;
    } else {
        timer->deadline_tick += timer->period_ticks;
        if (prv_has_tick_reached(current_tick, timer->deadline_tick)) {
            timer->deadline_tick = current_tick + timer->period_ticks;
            prv_increment_counter_locked(&s_statistics.timer_missed_count);
        }
    }

    if (timer->is_message_pending) {
        prv_increment_counter_locked(&s_statistics.timer_missed_count);
        portEXIT_CRITICAL(&s_context_lock);
        return snapshot;
    }

    timer->is_message_pending = true;
    snapshot.is_valid = true;
    snapshot.timer_index = (uint16_t)index;
    snapshot.timer_generation = timer->generation;
    snapshot.event_key = timer->event_key;
    snapshot.source_component = timer->source_component;
    snapshot.payload_length = timer->payload_length;
    if (snapshot.payload_length > 0U) {
        memcpy(snapshot.payload, timer->payload, snapshot.payload_length);
    }
    portEXIT_CRITICAL(&s_context_lock);
    return snapshot;
}

/* 发布一项到期定时器事件并保持同一定时器最多一条消息在途。 */
static void prv_publish_due_timer(const sys_notify_timer_snapshot_t* snapshot) {
    const sys_notify_slot_request_t slot_request = {
        .delivery = SYS_NOTIFY_DELIVERY_PUBLISH,
        .event_key = snapshot->event_key,
        .source_component = snapshot->source_component,
        .payload = snapshot->payload,
        .payload_length = snapshot->payload_length,
        .timer_index = snapshot->timer_index,
        .timer_generation = snapshot->timer_generation,
    };
    sys_notify_slot_token_t token;
    if (!prv_create_message_slot(&slot_request, &token)) {
        portENTER_CRITICAL(&s_context_lock);
        sys_notify_timer_slot_t* timer = &s_timer_slots[snapshot->timer_index];
        if (timer->is_allocated && (timer->generation == snapshot->timer_generation)) {
            timer->is_message_pending = false;
        }
        prv_increment_counter_locked(&s_statistics.no_slot_drop_count);
        portEXIT_CRITICAL(&s_context_lock);
        return;
    }

    prv_increment_counter(&s_statistics.published_count);
    prv_increment_counter(&s_statistics.timer_publish_count);
    prv_dispatch_message(&token);
}

/* 处理所有已经到期的单次和循环定时发布。 */
static void prv_process_due_timers(TickType_t current_tick) {
    for (size_t index = 0U; index < SYS_NOTIFY_TIMER_COUNT; ++index) {
        const sys_notify_timer_snapshot_t snapshot = prv_take_due_timer(index, current_tick);
        if (snapshot.is_valid) {
            prv_publish_due_timer(&snapshot);
        }
    }
}

/* 计算 Broker 下一次必须醒来的等待 tick 数。 */
static TickType_t prv_get_broker_wait_ticks(TickType_t current_tick) {
    TickType_t wait_ticks = pdMS_TO_TICKS(SYS_NOTIFY_BROKER_MAX_WAIT_MS);

    portENTER_CRITICAL(&s_context_lock);
    for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
        const sys_notify_transaction_slot_t* transaction = &s_transaction_slots[index];
        if (!transaction->is_allocated || transaction->is_response_queued) {
            continue;
        }
        if (prv_has_tick_reached(current_tick, transaction->deadline_tick)) {
            wait_ticks = 0U;
            break;
        }
        const TickType_t remaining_ticks = transaction->deadline_tick - current_tick;
        if (remaining_ticks < wait_ticks) {
            wait_ticks = remaining_ticks;
        }
    }
    for (size_t index = 0U; (index < SYS_NOTIFY_TIMER_COUNT) && (wait_ticks > 0U); ++index) {
        const sys_notify_timer_slot_t* timer = &s_timer_slots[index];
        if (!timer->is_allocated || !timer->is_running) {
            continue;
        }
        if (prv_has_tick_reached(current_tick, timer->deadline_tick)) {
            wait_ticks = 0U;
            break;
        }
        const TickType_t remaining_ticks = timer->deadline_tick - current_tick;
        if (remaining_ticks < wait_ticks) {
            wait_ticks = remaining_ticks;
        }
    }
    portEXIT_CRITICAL(&s_context_lock);
    return wait_ticks;
}

/* 周期输出 Broker 栈余量、堆余量和关键拥塞统计。 */
static void prv_log_resources(void) {
    sys_notify_statistics_t statistics;
    (void)sys_notify_get_statistics(&statistics);
    ESP_LOGD(s_tag, "Resource heap=%lu min_heap=%lu stack_hwm=%u ingress=%u ingress_hwm=%lu "
                    "subscriber_hwm=%lu latency_max_ms=%lu unbound=%lu no_slot=%lu ingress_full=%lu "
                    "subscriber_full=%lu timeout=%lu timer_missed=%lu",
             (unsigned long)xPortGetFreeHeapSize(), (unsigned long)xPortGetMinimumEverFreeHeapSize(),
             (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)uxQueueMessagesWaiting(s_ingress_queue),
             (unsigned long)statistics.ingress_high_water, (unsigned long)statistics.subscriber_high_water,
             (unsigned long)statistics.maximum_processing_latency_ms,
             (unsigned long)statistics.unbound_drop_count,
             (unsigned long)statistics.no_slot_drop_count, (unsigned long)statistics.ingress_full_drop_count,
             (unsigned long)statistics.subscriber_full_drop_count,
             (unsigned long)statistics.request_timeout_count, (unsigned long)statistics.timer_missed_count);
}

/* 等待入口消息并处理事务超时和定时发布。 */
static void prv_broker_task(void* task_context) {
    (void)task_context;
    TickType_t last_resource_log_tick = xTaskGetTickCount();

    while (true) {
        TickType_t current_tick = xTaskGetTickCount();
        prv_process_transaction_timeouts(current_tick);
        prv_process_due_timers(current_tick);

        const TickType_t wait_ticks = prv_get_broker_wait_ticks(current_tick);
        sys_notify_ingress_item_t ingress_item;
        if ((xQueueReceive(s_ingress_queue, &ingress_item, wait_ticks) == pdPASS) &&
            (ingress_item.type == SYS_NOTIFY_INGRESS_MESSAGE)) {
            prv_dispatch_message(&ingress_item.token);
        }

        current_tick = xTaskGetTickCount();
        if ((current_tick - last_resource_log_tick) >= pdMS_TO_TICKS(SYS_NOTIFY_RESOURCE_LOG_INTERVAL_MS)) {
            last_resource_log_tick = current_tick;
            prv_log_resources();
        }
    }
}

/* 启动固定 Broker 资源并支持重复启动查询。 */
sys_notify_result_t sys_notify_start(void) {
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    if (s_is_started) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_OK;
    }
    if (s_is_starting) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    s_is_starting = true;
    portEXIT_CRITICAL(&s_context_lock);

    s_ingress_queue = xQueueCreateStatic(SYS_NOTIFY_INGRESS_QUEUE_LENGTH, sizeof(sys_notify_ingress_item_t),
                                         s_ingress_queue_storage, &s_ingress_queue_control);
    if (s_ingress_queue == NULL) {
        portENTER_CRITICAL(&s_context_lock);
        s_is_starting = false;
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_RESOURCE_ERROR;
    }

    s_broker_task_handle =
        xTaskCreateStatic(prv_broker_task, "sys_notify", SYS_NOTIFY_BROKER_TASK_STACK_BYTES, NULL,
                          SYS_NOTIFY_BROKER_TASK_PRIORITY, s_broker_task_stack, &s_broker_task_control);
    if (s_broker_task_handle == NULL) {
        vQueueDelete(s_ingress_queue);
        s_ingress_queue = NULL;
        portENTER_CRITICAL(&s_context_lock);
        s_is_starting = false;
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_RESOURCE_ERROR;
    }

    portENTER_CRITICAL(&s_context_lock);
    s_is_started = true;
    s_is_starting = false;
    portEXIT_CRITICAL(&s_context_lock);
    ESP_LOGI(s_tag, "Started messages=%u subscriptions=%u transactions=%u timers=%u",
             (unsigned)SYS_NOTIFY_MESSAGE_SLOT_COUNT, (unsigned)SYS_NOTIFY_SUBSCRIPTION_COUNT,
             (unsigned)SYS_NOTIFY_TRANSACTION_COUNT, (unsigned)SYS_NOTIFY_TIMER_COUNT);
    return SYS_NOTIFY_RESULT_OK;
}

/* 将组件标识绑定到组件生命周期内保持有效的消息队列。 */
sys_notify_result_t sys_notify_bind_queue(sys_notify_component_id_t component_id, QueueHandle_t target_queue) {
    if (!prv_is_component_valid(component_id) || (target_queue == NULL)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    if (!s_is_started || (s_component_queues[component_id] != NULL)) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    s_component_queues[component_id] = target_queue;
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_OK;
}

/* 注册事件键、订阅组件和组件任务回调的稳定关系。 */
sys_notify_result_t sys_notify_subscribe(const sys_notify_subscription_t* subscription) {
    if ((subscription == NULL) || !prv_is_event_key_valid(subscription->event_key) ||
        !prv_is_component_valid(subscription->subscriber_component) || (subscription->callback == NULL)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    if (!s_is_started || (s_component_queues[subscription->subscriber_component] == NULL)) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    if (prv_find_subscription_locked(subscription->event_key, subscription->subscriber_component) != NULL) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }

    for (size_t index = 0U; index < SYS_NOTIFY_SUBSCRIPTION_COUNT; ++index) {
        if (!s_subscription_slots[index].is_allocated) {
            s_subscription_slots[index].subscription = *subscription;
            s_subscription_slots[index].is_allocated = true;
            portEXIT_CRITICAL(&s_context_lock);
            return SYS_NOTIFY_RESULT_OK;
        }
    }
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_RESOURCE_ERROR;
}

/* 删除一项组件事件订阅，调用方必须保证没有相关消息在途。 */
sys_notify_result_t sys_notify_unsubscribe(sys_notify_event_key_t event_key,
                                           sys_notify_component_id_t subscriber_component) {
    if (!prv_is_event_key_valid(event_key) || !prv_is_component_valid(subscriber_component)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_subscription_slot_t* subscription =
        prv_find_subscription_locked(event_key, subscriber_component);
    if (subscription == NULL) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    memset(subscription, 0, sizeof(*subscription));
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_OK;
}

/* 解除空组件队列绑定，供组件启动失败时对称回滚。 */
sys_notify_result_t sys_notify_unbind_queue(sys_notify_component_id_t component_id, QueueHandle_t target_queue) {
    if (!prv_is_component_valid(component_id) || (target_queue == NULL)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }
    if (uxQueueMessagesWaiting(target_queue) != 0U) {
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_context_lock);
    if (s_component_queues[component_id] != target_queue) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    s_component_queues[component_id] = NULL;
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_OK;
}

/* 在任务上下文复制并广播一项组件事件。 */
sys_notify_result_t sys_notify_publish(const sys_notify_publish_t* publish) {
    if ((publish == NULL) || !prv_is_event_key_valid(publish->event_key) ||
        !prv_is_component_valid(publish->source_component) ||
        !prv_is_payload_valid(publish->payload, publish->payload_length, SYS_NOTIFY_MAX_PAYLOAD_BYTES)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    const bool is_started = s_is_started;
    portEXIT_CRITICAL(&s_context_lock);
    if (!is_started) {
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    if (!prv_has_event_subscription(publish->event_key)) {
        prv_increment_counter(&s_statistics.published_count);
        prv_increment_counter(&s_statistics.unbound_drop_count);
        return SYS_NOTIFY_RESULT_OK;
    }

    const sys_notify_slot_request_t slot_request = {
        .delivery = SYS_NOTIFY_DELIVERY_PUBLISH,
        .event_key = publish->event_key,
        .source_component = publish->source_component,
        .payload = publish->payload,
        .payload_length = publish->payload_length,
        .timer_index = SYS_NOTIFY_INVALID_TIMER_INDEX,
    };
    return prv_submit_message(&slot_request);
}

/* 在 ISR 中复制并广播一项不超过 16 字节的小型事件。 */
sys_notify_result_t sys_notify_publish_from_isr(const sys_notify_isr_publish_t* request) {
    if ((request == NULL) || !prv_is_event_key_valid(request->publish.event_key) ||
        !prv_is_component_valid(request->publish.source_component) ||
        !prv_is_payload_valid(request->publish.payload, request->publish.payload_length,
                              SYS_NOTIFY_ISR_MAX_PAYLOAD_BYTES)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (!xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    const sys_notify_slot_request_t slot_request = {
        .delivery = SYS_NOTIFY_DELIVERY_PUBLISH,
        .event_key = request->publish.event_key,
        .source_component = request->publish.source_component,
        .payload = request->publish.payload,
        .payload_length = request->publish.payload_length,
        .timer_index = SYS_NOTIFY_INVALID_TIMER_INDEX,
    };
    sys_notify_slot_token_t token;
    sys_notify_slot_request_t timed_request = slot_request;
    timed_request.created_tick = xTaskGetTickCountFromISR();
    portENTER_CRITICAL_ISR(&s_context_lock);
    const bool is_started = s_is_started;
    const bool has_slot = is_started && prv_acquire_message_slot_locked(&timed_request, &token);
    portEXIT_CRITICAL_ISR(&s_context_lock);
    if (!is_started) {
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    if (!has_slot) {
        prv_increment_counter_from_isr(&s_statistics.no_slot_drop_count);
        return SYS_NOTIFY_RESULT_NO_MESSAGE_SLOT;
    }

    if (request->publish.payload_length > 0U) {
        memcpy(s_message_slots[token.slot_index].payload, request->publish.payload, request->publish.payload_length);
    }
    const sys_notify_ingress_item_t ingress_item = {
        .type = SYS_NOTIFY_INGRESS_MESSAGE,
        .token = token,
    };
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (xQueueSendFromISR(s_ingress_queue, &ingress_item, &higher_priority_task_woken) != pdPASS) {
        (void)prv_release_message_slot_from_isr(&token);
        prv_increment_counter_from_isr(&s_statistics.ingress_full_drop_count);
        return SYS_NOTIFY_RESULT_QUEUE_FULL;
    }
    portENTER_CRITICAL_ISR(&s_context_lock);
    prv_update_high_water_locked(&s_statistics.ingress_high_water,
                                 (uint32_t)uxQueueMessagesWaitingFromISR(s_ingress_queue));
    portEXIT_CRITICAL_ISR(&s_context_lock);
    if ((request->higher_priority_task_woken != NULL) && (higher_priority_task_woken == pdTRUE)) {
        *request->higher_priority_task_woken = pdTRUE;
    }
    prv_increment_counter_from_isr(&s_statistics.published_count);
    return SYS_NOTIFY_RESULT_OK;
}

/* 分配可跨组件关联的非零本机事务编号，调用方必须持有上下文锁。 */
static uint32_t prv_allocate_transaction_id_locked(void) {
    ++s_next_transaction_id;
    if (s_next_transaction_id == 0U) {
        ++s_next_transaction_id;
    }
    return s_next_transaction_id;
}

/* 向唯一目标组件提交可选应答和超时的点对点请求。 */
sys_notify_result_t sys_notify_request(const sys_notify_request_t* request, uint32_t* transaction_id) {
    if ((request == NULL) || !prv_is_event_key_valid(request->event_key) ||
        !prv_is_component_valid(request->source_component) || !prv_is_component_valid(request->target_component) ||
        !prv_is_payload_valid(request->payload, request->payload_length, SYS_NOTIFY_MAX_PAYLOAD_BYTES)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (request->is_response_required &&
        ((request->timeout_ms == 0U) || (request->response_callback == NULL))) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }
    if (!prv_has_target_subscription(request->event_key, request->target_component)) {
        return SYS_NOTIFY_RESULT_TARGET_UNAVAILABLE;
    }

    uint32_t allocated_transaction_id = 0U;
    sys_notify_transaction_slot_t* allocated_transaction = NULL;
    if (request->is_response_required) {
        portENTER_CRITICAL(&s_context_lock);
        if (s_component_queues[request->source_component] == NULL) {
            portEXIT_CRITICAL(&s_context_lock);
            return SYS_NOTIFY_RESULT_INVALID_STATE;
        }
        for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
            if (!s_transaction_slots[index].is_allocated) {
                allocated_transaction = &s_transaction_slots[index];
                break;
            }
        }
        if (allocated_transaction == NULL) {
            portEXIT_CRITICAL(&s_context_lock);
            return SYS_NOTIFY_RESULT_NO_TRANSACTION_SLOT;
        }

        allocated_transaction_id = prv_allocate_transaction_id_locked();
        allocated_transaction->is_allocated = true;
        allocated_transaction->is_response_queued = false;
        allocated_transaction->has_timed_out = false;
        allocated_transaction->transaction_id = allocated_transaction_id;
        allocated_transaction->event_key = request->event_key;
        allocated_transaction->source_component = request->source_component;
        allocated_transaction->target_component = request->target_component;
        allocated_transaction->deadline_tick = xTaskGetTickCount() + prv_milliseconds_to_ticks(request->timeout_ms);
        allocated_transaction->response_callback = request->response_callback;
        allocated_transaction->user_context = request->user_context;
        portEXIT_CRITICAL(&s_context_lock);
    }

    const sys_notify_slot_request_t slot_request = {
        .delivery = SYS_NOTIFY_DELIVERY_REQUEST,
        .event_key = request->event_key,
        .source_component = request->source_component,
        .target_component = request->target_component,
        .transaction_id = allocated_transaction_id,
        .is_response_required = request->is_response_required,
        .response_timeout_ms = request->timeout_ms,
        .payload = request->payload,
        .payload_length = request->payload_length,
        .timer_index = SYS_NOTIFY_INVALID_TIMER_INDEX,
    };
    const sys_notify_result_t result = prv_submit_message(&slot_request);
    if ((result != SYS_NOTIFY_RESULT_OK) && (allocated_transaction != NULL)) {
        portENTER_CRITICAL(&s_context_lock);
        memset(allocated_transaction, 0, sizeof(*allocated_transaction));
        portEXIT_CRITICAL(&s_context_lock);
        return result;
    }

    if (transaction_id != NULL) {
        *transaction_id = allocated_transaction_id;
    }
    if (request->is_response_required) {
        prv_wake_broker();
    }
    return result;
}

/* 校验响应方身份并将请求结果投递回原始请求组件。 */
sys_notify_result_t sys_notify_respond(const sys_notify_respond_t* response) {
    if ((response == NULL) || !prv_is_component_valid(response->responder_component) ||
        (response->transaction_id == 0U) ||
        !prv_is_payload_valid(response->payload, response->payload_length, SYS_NOTIFY_MAX_PAYLOAD_BYTES) ||
        (response->status > SYS_NOTIFY_RESPONSE_CANCELLED)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    bool is_valid_responder = false;
    for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
        const sys_notify_transaction_slot_t* transaction = &s_transaction_slots[index];
        if (transaction->is_allocated && (transaction->transaction_id == response->transaction_id) &&
            (transaction->target_component == response->responder_component) && !transaction->has_timed_out) {
            is_valid_responder = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_context_lock);
    if (!is_valid_responder) {
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }

    const sys_notify_publish_t response_payload = {
        .payload = response->payload,
        .payload_length = response->payload_length,
    };
    return prv_complete_transaction(response->transaction_id, response->status, &response_payload);
}

/* 在组件任务中查找事件处理回调并复制其稳定注册信息。 */
static bool prv_get_event_callback(const sys_notify_message_t* message,
                                   sys_notify_component_id_t component_id,
                                   sys_notify_subscription_t* subscription) {
    portENTER_CRITICAL(&s_context_lock);
    const sys_notify_subscription_slot_t* slot = prv_find_subscription_locked(message->event_key, component_id);
    if (slot != NULL) {
        *subscription = slot->subscription;
    }
    portEXIT_CRITICAL(&s_context_lock);
    return slot != NULL;
}

/* 在请求组件任务中取出完成回调并归还事务槽位。 */
static bool prv_take_response_callback(const sys_notify_message_t* message,
                                       sys_notify_component_id_t component_id,
                                       sys_notify_transaction_slot_t* transaction_copy) {
    bool is_found = false;

    portENTER_CRITICAL(&s_context_lock);
    for (size_t index = 0U; index < SYS_NOTIFY_TRANSACTION_COUNT; ++index) {
        sys_notify_transaction_slot_t* transaction = &s_transaction_slots[index];
        if (transaction->is_allocated && transaction->is_response_queued &&
            (transaction->transaction_id == message->transaction_id) &&
            (transaction->source_component == component_id)) {
            *transaction_copy = *transaction;
            memset(transaction, 0, sizeof(*transaction));
            is_found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_context_lock);
    return is_found;
}

/* 在组件自己的任务上下文中执行事件或请求完成回调。 */
sys_notify_result_t sys_notify_process_next(sys_notify_component_id_t component_id, TickType_t timeout_ticks) {
    if (!prv_is_component_valid(component_id)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    QueueHandle_t component_queue = prv_get_component_queue(component_id);
    if (component_queue == NULL) {
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }

    sys_notify_message_t message;
    if (xQueueReceive(component_queue, &message, timeout_ticks) != pdPASS) {
        return SYS_NOTIFY_RESULT_TIMEOUT;
    }

    const uint32_t latency_ms = (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount() - message.created_tick);
    portENTER_CRITICAL(&s_context_lock);
    prv_update_high_water_locked(&s_statistics.maximum_processing_latency_ms, latency_ms);
    portEXIT_CRITICAL(&s_context_lock);

    sys_notify_result_t result = SYS_NOTIFY_RESULT_OK;
    ESP_LOGD(s_tag, "Callback begin delivery=%u owner=%u event=%u component=%u transaction=%lu latency_ms=%lu",
             (unsigned)message.delivery, (unsigned)message.event_key.owner,
             (unsigned)message.event_key.event_id, (unsigned)component_id,
             (unsigned long)message.transaction_id, (unsigned long)latency_ms);
    if (message.delivery == SYS_NOTIFY_DELIVERY_RESPONSE) {
        sys_notify_transaction_slot_t transaction;
        if (prv_take_response_callback(&message, component_id, &transaction)) {
            const sys_notify_response_t response = {
                .event_key = message.event_key,
                .transaction_id = message.transaction_id,
                .status = message.response_status,
                .payload = message.payload,
                .payload_length = message.payload_length,
            };
            transaction.response_callback(&response, transaction.user_context);
        } else {
            result = SYS_NOTIFY_RESULT_INVALID_STATE;
        }
    } else {
        sys_notify_subscription_t subscription;
        if (prv_get_event_callback(&message, component_id, &subscription)) {
            const sys_notify_event_t event = {
                .delivery = message.delivery,
                .event_key = message.event_key,
                .source_component = message.source_component,
                .target_component = message.target_component,
                .transaction_id = message.transaction_id,
                .is_response_required = message.is_response_required,
                .response_timeout_ms = message.response_timeout_ms,
                .payload = message.payload,
                .payload_length = message.payload_length,
            };
            subscription.callback(&event, subscription.user_context);
        } else {
            result = SYS_NOTIFY_RESULT_TARGET_UNAVAILABLE;
        }
    }

    const sys_notify_result_t release_result = sys_notify_message_release(&message);
    return result == SYS_NOTIFY_RESULT_OK ? release_result : result;
}

/* 查找并校验定时器句柄，调用方必须持有上下文锁。 */
static sys_notify_timer_slot_t* prv_find_timer_locked(sys_notify_timer_handle_t timer_handle) {
    if (timer_handle.slot_index >= SYS_NOTIFY_TIMER_COUNT) {
        return NULL;
    }

    sys_notify_timer_slot_t* timer = &s_timer_slots[timer_handle.slot_index];
    if (!timer->is_allocated || (timer->generation != timer_handle.generation)) {
        return NULL;
    }
    return timer;
}

/* 创建固定载荷快照的单次或循环定时发布。 */
sys_notify_result_t sys_notify_timer_create(const sys_notify_timer_config_t* config,
                                            sys_notify_timer_handle_t* timer_handle) {
    if ((config == NULL) || (timer_handle == NULL) || !prv_is_event_key_valid(config->publish.event_key) ||
        !prv_is_component_valid(config->publish.source_component) ||
        !prv_is_payload_valid(config->publish.payload, config->publish.payload_length,
                              SYS_NOTIFY_MAX_PAYLOAD_BYTES) ||
        (config->mode > SYS_NOTIFY_TIMER_PERIODIC) ||
        ((config->mode == SYS_NOTIFY_TIMER_PERIODIC) && (config->period_ms == 0U))) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    if (!s_is_started) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    for (size_t index = 0U; index < SYS_NOTIFY_TIMER_COUNT; ++index) {
        sys_notify_timer_slot_t* timer = &s_timer_slots[index];
        if (timer->is_allocated) {
            continue;
        }

        ++timer->generation;
        if (timer->generation == 0U) {
            ++timer->generation;
        }
        timer->is_allocated = true;
        timer->is_running = false;
        timer->is_message_pending = false;
        timer->event_key = config->publish.event_key;
        timer->source_component = config->publish.source_component;
        timer->mode = config->mode;
        timer->initial_delay_ticks = prv_milliseconds_to_ticks(config->initial_delay_ms);
        timer->period_ticks = prv_milliseconds_to_ticks(config->period_ms);
        timer->payload_length = config->publish.payload_length;
        if (timer->payload_length > 0U) {
            memcpy(timer->payload, config->publish.payload, timer->payload_length);
        }
        timer_handle->slot_index = (uint16_t)index;
        timer_handle->generation = timer->generation;
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_OK;
    }
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_NO_TIMER_SLOT;
}

/* 从初始延迟重新开始一项定时发布。 */
sys_notify_result_t sys_notify_timer_start(sys_notify_timer_handle_t timer_handle) {
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_timer_slot_t* timer = prv_find_timer_locked(timer_handle);
    if ((timer == NULL) || timer->is_message_pending) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    timer->deadline_tick = xTaskGetTickCount() + timer->initial_delay_ticks;
    timer->is_running = true;
    portEXIT_CRITICAL(&s_context_lock);
    prv_wake_broker();
    return SYS_NOTIFY_RESULT_OK;
}

/* 停止后续定时发布但不撤销已经进入订阅者队列的事件。 */
sys_notify_result_t sys_notify_timer_stop(sys_notify_timer_handle_t timer_handle) {
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_timer_slot_t* timer = prv_find_timer_locked(timer_handle);
    if (timer == NULL) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    timer->is_running = false;
    portEXIT_CRITICAL(&s_context_lock);
    prv_wake_broker();
    return SYS_NOTIFY_RESULT_OK;
}

/* 删除已停止且没有消息在途的定时发布槽位。 */
sys_notify_result_t sys_notify_timer_delete(sys_notify_timer_handle_t timer_handle) {
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    sys_notify_timer_slot_t* timer = prv_find_timer_locked(timer_handle);
    if (timer == NULL) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (timer->is_running || timer->is_message_pending) {
        portEXIT_CRITICAL(&s_context_lock);
        return SYS_NOTIFY_RESULT_INVALID_STATE;
    }
    timer->is_allocated = false;
    timer->payload_length = 0U;
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_OK;
}

/* 释放已处理消息并清除调用方保存的内部令牌。 */
sys_notify_result_t sys_notify_message_release(sys_notify_message_t* message) {
    if (message == NULL) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    const sys_notify_slot_token_t token = {
        .slot_index = message->slot_index,
        .generation = message->generation,
    };
    if (!prv_release_message_slot(&token)) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }

    message->payload = NULL;
    message->payload_length = 0U;
    message->slot_index = UINT16_MAX;
    message->generation = 0U;
    message->created_tick = 0U;
    return SYS_NOTIFY_RESULT_OK;
}

/* 在线程安全短临界区内复制累计统计值。 */
sys_notify_result_t sys_notify_get_statistics(sys_notify_statistics_t* statistics) {
    if (statistics == NULL) {
        return SYS_NOTIFY_RESULT_INVALID_ARGUMENT;
    }
    if (xPortInIsrContext()) {
        return SYS_NOTIFY_RESULT_INVALID_CONTEXT;
    }

    portENTER_CRITICAL(&s_context_lock);
    *statistics = s_statistics;
    portEXIT_CRITICAL(&s_context_lock);
    return SYS_NOTIFY_RESULT_OK;
}
