/**
 * @file od2_ble_protocol.c
 * @brief BLE 直连分片重组、Legacy 命令映射、状态和异步回执。
 */
#include "od2_ble_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "desk_ble_frame.h"
#include "desk_ble_identity.h"
#include "desk_ble_legacy.h"
#include "desk_ble_message.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "od2_ble_ota_internal.h"
#include "od2_contracts.h"
#include "od2_control.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_follow_service.h"
#include "od2_keyboard.h"
#include "od2_supervisor.h"
#include "od2_sys_notify_bridge.h"
#include "od2_tof_service.h"
#include "sys_notify.h"

enum {
    BLE_FRAME_LIMIT = 509U,
    BLE_MESSAGE_LIMIT = 8192U,
    BLE_RX_QUEUE_LENGTH = 4U,
    BLE_NOTIFY_QUEUE_LENGTH = 8U,
    BLE_PENDING_COUNT = 8U,
    BLE_PENDING_LIFETIME_MS = 180000U,
    BLE_NOTIFY_RETRY_TIMEOUT_MS = 100U,
    BLE_NOTIFY_RETRY_INTERVAL_MS = 5U,
    BLE_PROTOCOL_STACK_BYTES = 8192U,
    BLE_PROTOCOL_PRIORITY = 5U,
    BLE_FULL_STATE_PERIOD_MS = 3000U,
    BLE_STATE_DELTA_DEBOUNCE_MS = 200U,
    BLE_FULL_STATE_FRAGMENT_INTERVAL_MS = 100U,
    /* Host 维护和删除失败按一秒节流重试。 */
    BLE_UNPAIR_RETRY_MS = 1000U,
    BLE_UNPAIR_DRAIN_TIMEOUT_MS = 2000U,
    BLE_UNPAIR_ADVERTISING_DELAY_MS = 2000U,
};

typedef struct direct_frame_item {
    size_t length;
    uint8_t bytes[BLE_FRAME_LIMIT];
} direct_frame_item_t;

typedef struct pending_request {
    bool used;
    uint32_t hash;
    uint32_t created_ms;
    char request_id[65];
} pending_request_t;

typedef struct protobuf_writer {
    uint8_t *bytes;
    size_t capacity;
    size_t offset;
} protobuf_writer_t;

typedef struct protobuf_field {
    uint32_t number;
    const uint8_t *data;
    size_t length;
} protobuf_field_t;

typedef struct direct_command_request {
    od2_command_type_t type;
    const char *request_id;
    const char *action_id;
    int32_t int_value;
    float float_value;
    bool bool_value;
} direct_command_request_t;

static const char *TAG = "od2_ble_proto";
static StaticQueue_t s_rx_queue_control;
static uint8_t s_rx_queue_storage[BLE_RX_QUEUE_LENGTH * sizeof(direct_frame_item_t)];
static QueueHandle_t s_rx_queue;
static StaticQueue_t s_notify_queue_control;
static uint8_t s_notify_queue_storage[BLE_NOTIFY_QUEUE_LENGTH * sizeof(sys_notify_message_t)];
static QueueHandle_t s_notify_queue;
static bool s_notify_bound;
static uint8_t s_notify_subscription_mask;
static direct_frame_item_t s_task_frame;
static direct_frame_item_t s_submit_frame;
static StaticTask_t s_task_control;
static StackType_t s_task_stack[BLE_PROTOCOL_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static bool s_started;
static bool s_fragment_mtu_logged;
static desk_ble_reassembly_t s_reassembly;
static uint8_t s_reassembly_buffer[BLE_MESSAGE_LIMIT];
static uint8_t s_message_buffer[BLE_MESSAGE_LIMIT];
static uint8_t s_encoded_buffer[BLE_MESSAGE_LIMIT];
static uint8_t s_legacy_buffer[BLE_MESSAGE_LIMIT];
static uint64_t s_message_id;
static uint64_t s_state_sequence;
static uint64_t s_last_full_state_seq;
static uint32_t s_last_full_state_ms;
static uint32_t s_last_delta_eval_ms;
static cJSON *s_last_state_json;
static pending_request_t s_pending[BLE_PENDING_COUNT];
static portMUX_TYPE s_meta_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_state_send_pending;
static StaticSemaphore_t s_send_lock_storage;
static SemaphoreHandle_t s_send_lock;
static char s_device_id[65];
static char s_boot_id[17];
/* 通知和发送队列排空状态只由协议任务使用，不扩充已有任务栈。 */
static uint32_t s_unpair_due_ms;
static uint32_t s_unpair_generation;
static uint32_t s_advertising_resume_ms;
static bool s_advertising_delay_started;
static char s_unpair_request_id[48];

/** @brief 请求协议任务尽快发送一帧当前状态。 */
void od2_ble_protocol_request_state(void)
{
    portENTER_CRITICAL(&s_meta_lock);
    s_state_send_pending = true;
    portEXIT_CRITICAL(&s_meta_lock);
}

/* 生成线程安全的 BLE 消息序号。 */
static uint64_t next_message_id(void)
{
    portENTER_CRITICAL(&s_meta_lock);
    const uint64_t result = ++s_message_id;
    portEXIT_CRITICAL(&s_meta_lock);
    return result;
}

/* 编码 Protobuf varint。 */
static bool write_varint(protobuf_writer_t *writer, uint64_t value)
{
    do {
        if (writer->offset >= writer->capacity) {
            return false;
        }
        uint8_t byte = (uint8_t)(value & 0x7FU);
        value >>= 7U;
        writer->bytes[writer->offset++] = value != 0U ? (uint8_t)(byte | 0x80U) : byte;
    } while (value != 0U);
    return true;
}

/* 编码 bytes 或字符串字段。 */
static bool write_field_bytes(protobuf_writer_t *writer, const protobuf_field_t *field)
{
    return field != NULL && write_varint(writer, ((uint64_t)field->number << 3U) | 2U) &&
           write_varint(writer, field->length) &&
           writer->offset + field->length <= writer->capacity &&
           (field->length == 0U ||
            (memcpy(writer->bytes + writer->offset, field->data, field->length),
             writer->offset += field->length, true));
}

/* 编码身份 capability。 */
static bool write_capability(protobuf_writer_t *writer, uint32_t capability)
{
    return write_varint(writer, (7U << 3U) | 0U) && write_varint(writer, capability);
}

esp_err_t od2_ble_protocol_encode_identity(uint8_t *bytes, size_t capacity, size_t *length)
{
    if (bytes == NULL || length == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const esp_app_desc_t *description = esp_app_get_description();
    protobuf_writer_t writer = { .bytes = bytes, .capacity = capacity };
    const uint32_t caps[] = {
        DESK_BLE_IDENTITY_CAPABILITY_DESK_HEIGHT,
        DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_POSITION,
        DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_MOTION,
        DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_FOLLOW,
        DESK_BLE_IDENTITY_CAPABILITY_STEPPER_PARAMETERS,
        DESK_BLE_IDENTITY_CAPABILITY_STEPPER_SAFETY,
        DESK_BLE_IDENTITY_CAPABILITY_MEMORY_SAVE,
        DESK_BLE_IDENTITY_CAPABILITY_MEMORY_RUN,
        DESK_BLE_IDENTITY_CAPABILITY_GEAR_RUN,
        DESK_BLE_IDENTITY_CAPABILITY_DIAGNOSTICS,
        DESK_BLE_IDENTITY_CAPABILITY_FIRMWARE_UPDATE,
    };
    const char *version = description != NULL ? description->version : "unknown";
    const protobuf_field_t device_field = {
        .number = 3U, .data = (const uint8_t *)s_device_id, .length = strlen(s_device_id)};
    const protobuf_field_t model_field = { .number = 4U, .data = (const uint8_t *)"liber_od2", .length = 9U };
    const protobuf_field_t version_field = {
        .number = 5U, .data = (const uint8_t *)version, .length = strlen(version)};
    const protobuf_field_t hardware_field = {
        .number = 6U, .data = (const uint8_t *)"OD2_KEYBOARD", .length = 12U};
    const protobuf_field_t boot_field = {
        .number = 8U, .data = (const uint8_t *)s_boot_id, .length = strlen(s_boot_id)};
    bool ok = write_varint(&writer, (1U << 3U) | 0U) && write_varint(&writer, 1U) &&
              write_varint(&writer, (2U << 3U) | 0U) && write_varint(&writer, 2U) &&
              write_field_bytes(&writer, &device_field) && write_field_bytes(&writer, &model_field) &&
              write_field_bytes(&writer, &version_field) && write_field_bytes(&writer, &hardware_field);
    for (size_t index = 0U; ok && index < sizeof(caps) / sizeof(caps[0]); ++index) {
        ok = write_capability(&writer, caps[index]);
    }
    ok = ok && write_field_bytes(&writer, &boot_field) &&
         write_varint(&writer, (9U << 3U) | 0U) && write_varint(&writer, BLE_MESSAGE_LIMIT) &&
         write_varint(&writer, (10U << 3U) | 0U) && write_varint(&writer, DESK_BLE_ATT_MTU_MIN_BYTES);
    if (ok) {
        *length = writer.offset;
    }
    return ok ? ESP_OK : ESP_ERR_INVALID_SIZE;
}

/* FNV-1a 生成本地事务编号。 */
static uint32_t request_hash(const char *text)
{
    uint32_t hash = 2166136261U;
    while (text != NULL && *text != '\0') {
        hash ^= (uint8_t)*text++;
        hash *= 16777619U;
    }
    return hash == 0U ? 1U : hash;
}

/* 清理长时间没有终态结果的请求槽，避免 adapter 连续控制耗尽缓存。 */
static void prune_pending_requests(uint32_t now_ms)
{
    for (size_t index = 0U; index < BLE_PENDING_COUNT; ++index) {
        if (s_pending[index].used &&
            now_ms - s_pending[index].created_ms >= BLE_PENDING_LIFETIME_MS) {
            s_pending[index].used = false;
        }
    }
}

/* 保存待回执请求标识。 */
static void remember_request(const char *request_id, uint32_t hash)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_meta_lock);
    prune_pending_requests(now_ms);
    for (size_t index = 0U; index < BLE_PENDING_COUNT; ++index) {
        if (!s_pending[index].used || s_pending[index].hash == hash) {
            s_pending[index] = (pending_request_t){
                .used = true,
                .hash = hash,
                .created_ms = now_ms,
            };
            (void)strncpy(s_pending[index].request_id, request_id, sizeof(s_pending[index].request_id) - 1U);
            portEXIT_CRITICAL(&s_meta_lock);
            return;
        }
    }
    size_t oldest = 0U;
    for (size_t index = 1U; index < BLE_PENDING_COUNT; ++index) {
        if (s_pending[index].created_ms < s_pending[oldest].created_ms) {
            oldest = index;
        }
    }
    s_pending[oldest] = (pending_request_t){
        .used = true,
        .hash = hash,
        .created_ms = now_ms,
    };
    (void)strncpy(s_pending[oldest].request_id, request_id,
                  sizeof(s_pending[oldest].request_id) - 1U);
    portEXIT_CRITICAL(&s_meta_lock);
}

/* 读取事务标识但保留记录，等待异步执行终态。 */
static bool peek_request(uint32_t hash, char request_id[65])
{
    if (request_id == NULL) {
        return false;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    bool found = false;
    portENTER_CRITICAL(&s_meta_lock);
    prune_pending_requests(now_ms);
    for (size_t index = 0U; index < BLE_PENDING_COUNT; ++index) {
        if (s_pending[index].used && s_pending[index].hash == hash) {
            (void)strncpy(request_id, s_pending[index].request_id, 64U);
            request_id[64] = '\0';
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_meta_lock);
    return found;
}

/* 根据本地事务编号复制并清除协议请求标识。 */
static bool take_request(uint32_t hash, char request_id[65])
{
    if (request_id == NULL) {
        return false;
    }
    bool found = false;
    portENTER_CRITICAL(&s_meta_lock);
    for (size_t index = 0U; index < BLE_PENDING_COUNT; ++index) {
        if (s_pending[index].used && s_pending[index].hash == hash) {
            (void)strncpy(request_id, s_pending[index].request_id, 64U);
            request_id[64] = '\0';
            s_pending[index].used = false;
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_meta_lock);
    return found;
}

/* 解绑通知复用统一编码与分片发送路径。 */
static esp_err_t send_message(const desk_ble_message_t *message);
/* 解绑通知允许在维护阶段发送，其他通知由该入口统一阻断。 */
static esp_err_t send_message_control(const desk_ble_message_t *message, bool allow_during_unpair);

/* 单次发送解绑通知并等待协议栈发送队列完全排空。 */
static void tick_unpair(uint32_t now_ms)
{
    uint32_t generation = 0U;
    const od2_ble_unpair_phase_t phase = od2_ble_unpair_phase(&generation);
    if (phase == OD2_BLE_UNPAIR_IDLE) {
        s_unpair_request_id[0] = '\0';
        return;
    }
    if (generation != s_unpair_generation) {
        s_unpair_generation = generation;
        s_unpair_due_ms = now_ms;
        s_advertising_delay_started = false;
        s_unpair_request_id[0] = '\0';
        // 新代次中止旧 OTA，释放句柄与哈希上下文。
        if (od2_ble_ota_active()) {
            od2_ble_ota_reset();
        }
    }
    if (phase == OD2_BLE_UNPAIR_PREPARING && (int32_t)(now_ms - s_unpair_due_ms) >= 0) {
        od2_ble_unpair_kick(generation);
        s_unpair_due_ms = now_ms + BLE_UNPAIR_RETRY_MS;
        return;
    }
    if (phase == OD2_BLE_UNPAIR_READY) {
        if (s_unpair_request_id[0] != '\0') {
            return;
        }
        if (od2_ble_negotiated_mtu() < DESK_BLE_ATT_MTU_MIN_BYTES) {
            if ((int32_t)(now_ms - s_unpair_due_ms) >= 0) {
                od2_ble_unpair_defer(generation);
                s_unpair_due_ms = now_ms + BLE_UNPAIR_RETRY_MS;
            }
            return;
        }
        (void)snprintf(s_unpair_request_id, sizeof(s_unpair_request_id), "unpair-%lu-%llu",
                       (unsigned long)generation, (unsigned long long)next_message_id());
        const desk_ble_message_t message = {
            .kind = DESK_BLE_MESSAGE_EVENT,
            .message_id = next_message_id(),
            .sent_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
            .event_code = { (const uint8_t *)"BLE_UNPAIR_REQUEST", sizeof("BLE_UNPAIR_REQUEST") - 1U },
            .event_request_id = { (const uint8_t *)s_unpair_request_id, strlen(s_unpair_request_id) },
        };
        if (send_message_control(&message, true) != ESP_OK) {
            od2_ble_unpair_cancel(generation);
        } else {
            od2_ble_unpair_notification_sent(generation);
            s_unpair_due_ms = now_ms + BLE_UNPAIR_DRAIN_TIMEOUT_MS;
        }
        return;
    }
    if (phase == OD2_BLE_UNPAIR_DRAINING) {
        if (od2_ble_unpair_tx_idle()) {
            od2_ble_unpair_tx_drained(generation);
        } else if ((int32_t)(now_ms - s_unpair_due_ms) >= 0) {
            od2_ble_unpair_cancel(generation);
        }
        return;
    }
    if (phase == OD2_BLE_UNPAIR_SETTLING) {
        if (!s_advertising_delay_started) {
            s_advertising_delay_started = true;
            s_advertising_resume_ms = now_ms + BLE_UNPAIR_ADVERTISING_DELAY_MS;
            ESP_LOGI(TAG, "BLE advertising resume scheduled delay_ms=%u",
                     (unsigned)BLE_UNPAIR_ADVERTISING_DELAY_MS);
        } else if ((int32_t)(now_ms - s_advertising_resume_ms) >= 0) {
            s_advertising_delay_started = false;
            od2_ble_unpair_advertising_resume(generation);
        }
    }
}

/* 编码并发送一条 DeskMessage。 */
static esp_err_t send_message(const desk_ble_message_t *message)
{
    return send_message_control(message, false);
}

/* 统一控制维护期间的新发送，仅允许本轮解绑通知进入发送队列。 */
static esp_err_t send_message_control(const desk_ble_message_t *message, bool allow_during_unpair)
{
    if (message == NULL || s_send_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!allow_during_unpair && od2_ble_unpair_phase(NULL) != OD2_BLE_UNPAIR_IDLE) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_send_lock, pdMS_TO_TICKS(100U)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    desk_ble_message_output_t output = {
        .data = s_message_buffer,
        .capacity = sizeof(s_message_buffer),
    };
    if (!desk_ble_message_encode(message, &output)) {
        (void)xSemaphoreGive(s_send_lock);
        return ESP_ERR_INVALID_SIZE;
    }
    const uint32_t crc = desk_ble_crc32c(output.data, output.size);
    const size_t fragment_capacity = desk_ble_frame_fragment_limit(od2_ble_negotiated_mtu());
    if (fragment_capacity == 0U) {
        if (!s_fragment_mtu_logged) {
            s_fragment_mtu_logged = true;
            ESP_LOGE(TAG, "BLE MTU cannot carry fragment mtu=%u", (unsigned)od2_ble_negotiated_mtu());
        }
        (void)xSemaphoreGive(s_send_lock);
        return ESP_ERR_INVALID_SIZE;
    }
    s_fragment_mtu_logged = false;
    const uint32_t count = (uint32_t)((output.size + fragment_capacity - 1U) / fragment_capacity);
    const uint32_t retry_deadline_ms = (uint32_t)(esp_timer_get_time() / 1000) + BLE_NOTIFY_RETRY_TIMEOUT_MS;
    for (uint32_t index = 0U; index < count; ++index) {
        const size_t offset = (size_t)index * fragment_capacity;
        const size_t size = output.size - offset > fragment_capacity ? fragment_capacity : output.size - offset;
        const desk_ble_frame_t frame = {
            .transfer_id = message->message_id,
            .fragment_index = index,
            .fragment_count = count,
            .message_size = (uint32_t)output.size,
            .message_crc32c = crc,
            .fragment = output.data + offset,
            .fragment_size = size,
        };
        desk_ble_frame_output_t encoded = {
            .bytes = s_encoded_buffer,
            .capacity = BLE_FRAME_LIMIT,
        };
        if (!desk_ble_frame_encode(&frame, &encoded)) {
            (void)xSemaphoreGive(s_send_lock);
            return ESP_FAIL;
        }
        esp_err_t notify_result = ESP_ERR_NO_MEM;
        while (notify_result == ESP_ERR_NO_MEM) {
            notify_result = od2_ble_notify(encoded.bytes, encoded.size);
            const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if (notify_result != ESP_ERR_NO_MEM || (int32_t)(now_ms - retry_deadline_ms) >= 0) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(BLE_NOTIFY_RETRY_INTERVAL_MS));
        }
        if (notify_result != ESP_OK) {
            if (notify_result != ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "BLE message send failed kind=%u fragment=%u/%u result=%d", (unsigned)message->kind,
                         (unsigned)index, (unsigned)count, notify_result);
            }
            (void)xSemaphoreGive(s_send_lock);
            return notify_result == ESP_ERR_INVALID_STATE ? notify_result : ESP_FAIL;
        }
        // 全量状态按片发送，留出控制器排空窗口，减少连续报文拥挤。
        if (message->kind == DESK_BLE_MESSAGE_STATE && !message->is_delta && index + 1U < count) {
            vTaskDelay(pdMS_TO_TICKS(BLE_FULL_STATE_FRAGMENT_INTERVAL_MS));
        }
    }
    (void)xSemaphoreGive(s_send_lock);
    return ESP_OK;
}

/* 发送命令回执。 */
static void send_command_response(const char *request_id, uint32_t result, const char *error_code)
{
    const char *safe_error = error_code != NULL ? error_code : "";
    desk_ble_message_t message = {
        .kind = DESK_BLE_MESSAGE_RESPONSE,
        .message_id = next_message_id(),
        .sent_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .request_id = { (const uint8_t *)request_id, strlen(request_id) },
        .state_seq = s_state_sequence,
        .result = result,
        .error_code = { (const uint8_t *)safe_error, strlen(safe_error) },
    };
    (void)send_message(&message);
}
static const char *desk_motion_text(const od2_desk_snapshot_t *desk)
{
    if (desk->error_valid && desk->error_code != 0U) {
        return "emergency_stop";
    }
    return desk->moving ? "moving" : "idle";
}

/* 将小桌板快照映射为 adapter 使用的稳定运动文字。 */
static const char *keyboard_motion_text(const od2_keyboard_snapshot_t *keyboard)
{
    if (keyboard->outer_limit_reached || keyboard->fault) {
        return "emergency_stop";
    }
    if (keyboard->state == OD2_KEYBOARD_HOMING) {
        return "zero";
    }
    return keyboard->moving ? "forward" : "idle";
}

/* 将小桌板执行阶段映射为稳定文字。 */
static const char *keyboard_motion_phase_text(od2_keyboard_motion_phase_t phase)
{
    return phase == OD2_KEYBOARD_MOTION_HOMING ? "homing"
           : phase == OD2_KEYBOARD_MOTION_MOVING ? "moving"
                                                 : "stopped";
}

/* 将小桌板健康分类映射为稳定文字。 */
static const char *keyboard_health_text(od2_keyboard_health_t health)
{
    return health == OD2_KEYBOARD_HEALTH_HOMING_FAILED ? "homing_failed"
           : health == OD2_KEYBOARD_HEALTH_HARDWARE_FAULT ? "hardware_fault"
                                                          : "none";
}

/* 将命令终态映射为稳定文字。 */
static const char *command_outcome_text(od2_command_outcome_t outcome)
{
    switch (outcome) {
    case OD2_COMMAND_OUTCOME_COMPLETED:
        return "completed";
    case OD2_COMMAND_OUTCOME_CANCELED_BY_STOP:
        return "canceled_by_stop";
    case OD2_COMMAND_OUTCOME_SUPERSEDED:
        return "superseded";
    case OD2_COMMAND_OUTCOME_REJECTED:
        return "rejected";
    case OD2_COMMAND_OUTCOME_FAULTED:
        return "faulted";
    case OD2_COMMAND_OUTCOME_NONE:
    default:
        return "none";
    }
}

/* 将持续随动状态映射为 adapter 可解析的稳定文字。 */
static const char *follow_status_text(od2_follow_state_t state)
{
    switch (state) {
    case OD2_FOLLOW_PRECHECK:
        return "precheck";
    case OD2_FOLLOW_WAIT_DESK_ACTIVITY:
        return "waiting_desk_activity";
    case OD2_FOLLOW_RETRACTING:
        return "retracting";
    case OD2_FOLLOW_WAIT_DESK_STABLE:
        return "waiting_desk_stable";
    case OD2_FOLLOW_EXTENDING:
        return "extending";
    case OD2_FOLLOW_ACTIVE:
        return "active";
    case OD2_FOLLOW_STOPPING:
        return "stopping";
    case OD2_FOLLOW_FAULT:
        return "fault";
    case OD2_FOLLOW_COMPLETED:
        return "completed";
    default:
        return "idle";
    }
}

/* 将档位终态映射为 adapter 可解析文字。 */
static const char *gear_action_status_text(od2_gear_action_status_t status)
{
    switch (status) {
    case OD2_GEAR_ACTION_RUNNING:
        return "running";
    case OD2_GEAR_ACTION_SUCCEEDED:
        return "succeeded";
    case OD2_GEAR_ACTION_FAILED:
        return "failed";
    case OD2_GEAR_ACTION_CANCELED:
        return "canceled";
    default:
        return "not_started";
    }
}

/* 组装增量状态时同时保存上次已上报值、全量标志和档位数组的临时编码。 */
typedef struct state_native_builder {
    const cJSON       *current;
    const cJSON       *previous;
    desk_ble_message_t *message;
    bool               full;
    bool               changed;
    uint8_t            gear_heights[20];
    uint8_t            keyboard_positions[20];
} state_native_builder_t;

/* 有界写入 packed repeated int32。 */
typedef struct packed_i32_writer {
    uint8_t *bytes;
    size_t   capacity;
    size_t   size;
} packed_i32_writer_t;

static bool state_diff_i32(const state_native_builder_t *builder, const char *key, int32_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current)) {
        return false;
    }
    const double rounded = round(current->valuedouble);
    *value = rounded > (double)INT32_MAX ? INT32_MAX : rounded < (double)INT32_MIN ? INT32_MIN : (int32_t)rounded;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    if (!cJSON_IsNumber(previous)) {
        return true;
    }
    const double old_rounded = round(previous->valuedouble);
    const int32_t old_value =
        old_rounded > (double)INT32_MAX ? INT32_MAX : old_rounded < (double)INT32_MIN ? INT32_MIN : (int32_t)old_rounded;
    return old_value != *value;
}

static bool state_diff_u32(const state_native_builder_t *builder, const char *key, uint32_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current)) {
        return false;
    }
    const double rounded = round(current->valuedouble);
    *value = rounded <= 0.0 ? 0U : rounded >= (double)UINT32_MAX ? UINT32_MAX : (uint32_t)rounded;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    if (!cJSON_IsNumber(previous)) {
        return true;
    }
    const double old_rounded = round(previous->valuedouble);
    const uint32_t old_value =
        old_rounded <= 0.0 ? 0U : old_rounded >= (double)UINT32_MAX ? UINT32_MAX : (uint32_t)old_rounded;
    return old_value != *value;
}

static bool state_diff_bool(const state_native_builder_t *builder, const char *key, bool *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsBool(current)) {
        return false;
    }
    *value = cJSON_IsTrue(current);
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    return !cJSON_IsBool(previous) || cJSON_IsTrue(previous) != *value;
}

static bool state_diff_double(const state_native_builder_t *builder, const char *key, double *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    if (!cJSON_IsNumber(current) || !isfinite(current->valuedouble)) {
        return false;
    }
    *value = current->valuedouble;
    if (builder->full) {
        return true;
    }
    const cJSON *previous = cJSON_GetObjectItemCaseSensitive(builder->previous, key);
    return !cJSON_IsNumber(previous) || previous->valuedouble != *value;
}

static bool state_diff_text(const state_native_builder_t *builder, const char *key, desk_ble_optional_text_t *value)
{
    const cJSON *current = cJSON_GetObjectItemCaseSensitive(builder->current, key);
    const char *text = cJSON_GetStringValue(current);
    if (text == NULL) {
        return false;
    }
    value->value = (desk_ble_bytes_t){ (const uint8_t *)text, strlen(text) };
    value->present = true;
    if (builder->full) {
        return true;
    }
    const char *previous = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(builder->previous, key));
    return previous == NULL || strcmp(previous, text) != 0;
}

static bool packed_write_i32(packed_i32_writer_t *writer, int32_t value)
{
    uint32_t remaining = (uint32_t)value;
    do {
        if (writer->size >= writer->capacity) {
            return false;
        }
        uint8_t byte = (uint8_t)(remaining & 0x7fU);
        remaining >>= 7U;
        writer->bytes[writer->size++] = (uint8_t)(byte | (remaining != 0U ? 0x80U : 0U));
    } while (remaining != 0U);
    return true;
}

static uint32_t desk_motion_wire_value(const char *text)
{
    if (strcmp(text, "up") == 0) return 2U;
    if (strcmp(text, "down") == 0) return 3U;
    if (strcmp(text, "moving") == 0) return 4U;
    if (strcmp(text, "emergency_stop") == 0) return 5U;
    return 1U;
}

static uint32_t keyboard_motion_wire_value(const char *text)
{
    if (strcmp(text, "stop") == 0) return 2U;
    if (strcmp(text, "forward") == 0) return 3U;
    if (strcmp(text, "reverse") == 0) return 4U;
    if (strcmp(text, "zero") == 0) return 5U;
    if (strcmp(text, "emergency_stop") == 0) return 6U;
    return 1U;
}

static void fill_native_desk(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    int32_t value_i32;
    uint32_t value_u32;
    bool value_bool;
    desk_ble_optional_text_t text;
    if (state_diff_i32(builder, "desk_height_mm", &value_i32)) {
        message->desk.position_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed = true;
    }
    if (state_diff_i32(builder, "desk_target_height_mm", &value_i32)) {
        message->desk.target_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed = true;
    }
    if (state_diff_text(builder, "desk_motion", &text)) {
        message->desk.motion = (desk_ble_optional_u32_t){ desk_motion_wire_value((const char *)text.value.data), true };
        builder->changed = true;
    }
    if (state_diff_bool(builder, "desk_moving", &value_bool)) {
        message->desk.moving = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "desk_error_code", &value_u32)) {
        message->desk.error_code = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "desk_speed_limit", &value_u32)) {
        message->desk.speed_limit = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "desk_run_speed", &value_u32)) {
        message->desk.run_speed = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "keyboard_gear", &value_u32)) {
        message->desk.current_gear = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_text(builder, "desk_error", &text)) {
        message->desk.error_text = text;
        builder->changed = true;
    }
}

static void fill_native_keyboard(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    int32_t value_i32;
    uint32_t value_u32;
    bool value_bool;
    desk_ble_optional_text_t text;
    if (state_diff_i32(builder, "keyboard_position_mm", &value_i32)) {
        message->keyboard.position_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed = true;
    }
    if (state_diff_text(builder, "keyboard_motion", &text)) {
        message->keyboard.motion =
            (desk_ble_optional_u32_t){ keyboard_motion_wire_value((const char *)text.value.data), true };
        builder->changed = true;
    }
    if (state_diff_bool(builder, "keyboard_moving", &value_bool)) {
        message->keyboard.moving = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed = true;
    }
    if (state_diff_bool(builder, "keyboard_follow_origin_confirmed", &value_bool)) {
        message->keyboard.follow_origin_confirmed = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "keyboard_follow_safe_distance_mm", &value_u32)) {
        message->keyboard.follow_safe_distance_mm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, &value_u32)) {
        message->keyboard.target_speed_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_text(builder, "keyboard_motor_model", &text)) {
        message->keyboard.motor_model = text;
        builder->changed = true;
    }
    if (state_diff_text(builder, "keyboard_follow_status", &text)) {
        message->keyboard.follow_status = text;
        builder->changed = true;
    }
    if (state_diff_text(builder, "keyboard_move_error", &text)) {
        message->keyboard.move_error = text;
        builder->changed = true;
    }
}

static void fill_native_stepper(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    uint32_t value_u32;
    desk_ble_optional_text_t text;
    if (state_diff_u32(builder, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, &value_u32)) {
        message->stepper.speed_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "keyboard_stepper_acceleration_ms_per_rpm", &value_u32)) {
        message->stepper.acceleration_ms_per_rpm = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_text(builder, "keyboard_stepper_fault", &text)) {
        const bool fault = strcmp((const char *)text.value.data, "fault") == 0;
        message->stepper.fault = (desk_ble_optional_bool_t){ fault, true };
        message->stepper.fault_text = text;
        builder->changed = true;
    }
    if (state_diff_u32(builder, "keyboard_motor_error_code", &value_u32)) {
        message->stepper.error_code = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
}

static void fill_native_gear(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    bool value_bool;
    uint32_t value_u32;
    if (state_diff_bool(builder, "gear_sequence_active", &value_bool)) {
        message->gear.sequence_active = (desk_ble_optional_bool_t){ value_bool, true };
        builder->changed = true;
    }
    if (state_diff_u32(builder, "gear_sequence_phase", &value_u32)) {
        message->gear.sequence_phase = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    int32_t values[3] = { 0 };
    bool array_changed = builder->full;
    for (size_t index = 0U; index < 3U; ++index) {
        char field[40];
        (void)snprintf(field, sizeof(field), "desk_gear_%u_height_mm", (unsigned)(index + 1U));
        const bool changed = state_diff_i32(builder, field, &values[index]);
        array_changed = array_changed || changed;
    }
    if (array_changed) {
        packed_i32_writer_t writer = { builder->gear_heights, sizeof(builder->gear_heights), 0U };
        for (size_t index = 0U; index < 3U; ++index) {
            (void)packed_write_i32(&writer, values[index]);
        }
        message->gear.gear_heights_mm = (desk_ble_bytes_t){ builder->gear_heights, writer.size };
        builder->changed = true;
    }
    array_changed = builder->full;
    for (size_t index = 0U; index < 3U; ++index) {
        char field[48];
        (void)snprintf(field, sizeof(field), "keyboard_gear_%u_position_mm", (unsigned)(index + 1U));
        const bool changed = state_diff_i32(builder, field, &values[index]);
        array_changed = array_changed || changed;
    }
    if (array_changed) {
        packed_i32_writer_t writer = { builder->keyboard_positions, sizeof(builder->keyboard_positions), 0U };
        for (size_t index = 0U; index < 3U; ++index) {
            (void)packed_write_i32(&writer, values[index]);
        }
        message->gear.keyboard_positions_mm = (desk_ble_bytes_t){ builder->keyboard_positions, writer.size };
        builder->changed = true;
    }
}

static void fill_native_gear_action(state_native_builder_t *builder)
{
    desk_ble_message_t *message = builder->message;
    const cJSON *action = cJSON_GetObjectItemCaseSensitive(builder->current, "gear_action");
    const cJSON *previous = builder->previous != NULL
                              ? cJSON_GetObjectItemCaseSensitive(builder->previous, "gear_action")
                              : NULL;
    state_native_builder_t nested = *builder;
    nested.current = action;
    nested.previous = previous;
    int32_t value_i32;
    uint32_t value_u32;
    double value_double;
    desk_ble_optional_text_t text;
    if (action == NULL) {
        return;
    }
    if (state_diff_u32(&nested, "protocol", &value_u32)) {
        message->gear_action.protocol = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_i32(&nested, "target_height_mm", &value_i32)) {
        message->gear_action.target_height_mm = (desk_ble_optional_i32_t){ value_i32, true };
        builder->changed = true;
    }
    if (state_diff_u32(&nested, "gear", &value_u32)) {
        message->gear_action.gear = (desk_ble_optional_u32_t){ value_u32, true };
        builder->changed = true;
    }
    if (state_diff_double(&nested, "target_keyboard_mm", &value_double)) {
        message->gear_action.target_keyboard_mm = (desk_ble_optional_double_t){ value_double, true };
        builder->changed = true;
    }
    if (state_diff_text(&nested, "request_id", &text)) {
        message->gear_action.request_id = text;
        builder->changed = true;
    }
    if (state_diff_text(&nested, "status", &text)) {
        message->gear_action.status = text;
        builder->changed = true;
    }
    if (state_diff_text(&nested, "error", &text)) {
        message->gear_action.error = text;
        builder->changed = true;
    }
    if (state_diff_text(&nested, "initial_error", &text)) {
        message->gear_action.initial_error = text;
        builder->changed = true;
    }
}

static bool fill_native_state(state_native_builder_t *builder)
{
    builder->message->has_native_state = true;
    fill_native_desk(builder);
    fill_native_keyboard(builder);
    fill_native_stepper(builder);
    fill_native_gear(builder);
    fill_native_gear_action(builder);
    return true;
}

/* 组装当前状态，按 3 秒全量和 200 ms 变化增量策略发送。 */
static void send_state(bool force_full)
{
    if (!od2_ble_can_queue_state()) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    const bool full = force_full || s_last_state_json == NULL ||
                      now_ms - s_last_full_state_ms >= BLE_FULL_STATE_PERIOD_MS;
    if (!full && now_ms - s_last_delta_eval_ms < BLE_STATE_DELTA_DEBOUNCE_MS) {
        return;
    }
    od2_desk_snapshot_t desk = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    od2_follow_status_t follow = { 0 };
    od2_tof_status_t tof = { 0 };
    od2_system_snapshot_t system = { 0 };
    od2_control_snapshot_t control = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    (void)od2_keyboard_snapshot(&keyboard);
    (void)od2_follow_service_get_status(&follow);
    (void)od2_tof_service_get_status(&tof);
    (void)od2_supervisor_snapshot(&system);
    (void)od2_control_snapshot(&control);
    int32_t first_component_error = 0;
    for (size_t index = 0U; index < OD2_COMPONENT_COUNT; ++index) {
        if (system.component_error[index] != ESP_OK) {
            first_component_error = system.component_error[index];
            break;
        }
    }
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        ESP_LOGE(TAG, "State JSON allocation failed");
        return;
    }
    (void)cJSON_AddNumberToObject(root, "desk_height_mm", desk.height_mm);
    (void)cJSON_AddBoolToObject(root, "desk_moving", desk.moving);
    (void)cJSON_AddStringToObject(root, "desk_motion", desk_motion_text(&desk));
    /* 未建立目标时使用 null，区分无目标与非法高度值。 */
    if (desk.target_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_target_height_mm", desk.target_mm);
    } else {
        (void)cJSON_AddNullToObject(root, "desk_target_height_mm");
    }
    (void)cJSON_AddStringToObject(root, "desk_error",
                                  desk.error_valid && desk.error_code != 0U ? "desk fault" : "none");
    (void)cJSON_AddNumberToObject(root, "desk_error_code", desk.error_code);
    const float keyboard_max_mm = od2_keyboard_command_max_mm();
    const float keyboard_position_mm =
        keyboard_max_mm > 0.0F && keyboard.position_mm > keyboard_max_mm ? keyboard_max_mm : keyboard.position_mm;
    (void)cJSON_AddNumberToObject(root, "keyboard_position_mm", keyboard_position_mm);
    (void)cJSON_AddBoolToObject(root, "keyboard_moving", keyboard.moving);
    (void)cJSON_AddStringToObject(root, "keyboard_motion", keyboard_motion_text(&keyboard));
    (void)cJSON_AddStringToObject(root, "keyboard_motion_phase", keyboard_motion_phase_text(keyboard.motion_phase));
    (void)cJSON_AddBoolToObject(root, "keyboard_origin_valid", keyboard.origin_valid);
    (void)cJSON_AddBoolToObject(root, "keyboard_position_valid", keyboard.position_valid);
    (void)cJSON_AddStringToObject(root, "keyboard_health", keyboard_health_text(keyboard.health));
    (void)cJSON_AddBoolToObject(root, "command_active", control.command_active);
    (void)cJSON_AddNumberToObject(root, "active_command_type", control.active_command_type);
    (void)cJSON_AddStringToObject(root, "active_command_id", control.active_command_id);
    (void)cJSON_AddStringToObject(root, "last_command_outcome", command_outcome_text(control.last_command_outcome));
    // 合并 origin/main：速度环/电流环状态字段与手控器童锁字段同时上报。
    (void)cJSON_AddBoolToObject(root, "keyboard_speed_loop_active", keyboard.speed_loop_active);
    (void)cJSON_AddBoolToObject(root, "keyboard_current_loop_active", keyboard.current_loop_active);
    // 手控器童锁只限制本地按键，字段名与参考工程 od2 保持一致。
    (void)cJSON_AddBoolToObject(root, "keypad_child_lock", control.hand_child_lock);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM, control.keyboard_speed_rpm);
    (void)cJSON_AddNumberToObject(root, "keyboard_stepper_acceleration_ms_per_rpm",
                                  keyboard.acceleration_ms_per_rpm);
    if (control.desk_speed_limit_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_speed_limit", control.desk_speed_limit);
    }
    if (control.desk_run_speed_valid) {
        (void)cJSON_AddNumberToObject(root, "desk_run_speed", control.desk_run_speed);
    }
    (void)cJSON_AddStringToObject(
        root, "keyboard_move_error",
        keyboard.homing_failed ? "HOMING_FAILED" : (keyboard.fault ? "keyboard fault" : "none"));
    (void)cJSON_AddStringToObject(root, "keyboard_stepper_fault", keyboard.fault ? "fault" : "none");
    (void)cJSON_AddBoolToObject(root, "keyboard_fault_latched", keyboard.fault_latched);
    (void)cJSON_AddBoolToObject(root, "keyboard_control_mode_failed", keyboard.mode_failed);
    (void)cJSON_AddStringToObject(root, "keyboard_motor_model", od2_keyboard_driver_identifier());
    (void)cJSON_AddNumberToObject(root, "keyboard_motor_error_code", keyboard.fault_code);
    (void)cJSON_AddStringToObject(root, "keyboard_follow_status", follow_status_text(follow.state));
    (void)cJSON_AddBoolToObject(root, "keyboard_follow_enabled", follow.follow_enabled);
    (void)cJSON_AddNumberToObject(root, "keyboard_follow_safe_distance_mm",
                                  follow.follow_safe_distance_mm);
    (void)cJSON_AddNumberToObject(root, "keyboard_follow_height_delta_mm",
                                  follow.follow_height_delta_mm);
    for (size_t index = 0U; index < 3U; ++index) {
        const bool present = index < tof.slot_count;
        const float distance_mm =
            present && tof.slots[index].distance_valid ? tof.slots[index].distance_mm : -1.0F;
        const uint32_t error_code = present ? tof.slots[index].error_code : UINT16_MAX;
        char distance_field[40];
        char error_field[40];
        if (index == 0U) {
            (void)snprintf(distance_field, sizeof(distance_field), "keyboard_tof_distance_mm");
        } else {
            (void)snprintf(distance_field, sizeof(distance_field), "keyboard_tof_distance%umm",
                           (unsigned)(index + 1U));
        }
        (void)snprintf(error_field, sizeof(error_field), "keyboard_tof_%u_error_code", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, distance_field, distance_mm);
        (void)cJSON_AddNumberToObject(root, error_field, error_code);
    }
    (void)cJSON_AddBoolToObject(root, "keyboard_follow_origin_confirmed", keyboard.origin_valid);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_CURRENT_MA, keyboard.current_ma);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_RAW,
                                  keyboard.iq_current_raw);
    (void)cJSON_AddBoolToObject(root, DESK_BLE_FIELD_KEYBOARD_IQ_CURRENT_VALID,
                                keyboard.iq_current_valid);
    /* BLE 字段名沿用旧协议，数值改为当前母线电流遇阻阈值。 */
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_STALL_CURRENT_RAW,
                                  keyboard.speed_loop_stall_bus_current_raw);
    (void)cJSON_AddNumberToObject(root, DESK_BLE_FIELD_KEYBOARD_STALL_LEVEL,
                                  keyboard.speed_loop_stall_level);
    (void)cJSON_AddBoolToObject(root, DESK_BLE_FIELD_KEYBOARD_ONLINE, keyboard.online);
    (void)cJSON_AddBoolToObject(root, "keyboard_limit_active", keyboard.limit_active);
    (void)cJSON_AddBoolToObject(root, "keyboard_outer_limit_reached", keyboard.outer_limit_reached);
    (void)cJSON_AddNumberToObject(root, "component_failed_mask", system.failed_mask);
    (void)cJSON_AddNumberToObject(root, "component_error", first_component_error);
    (void)cJSON_AddBoolToObject(root, "gear_sequence_active", control.gear_sequence_active);
    (void)cJSON_AddNumberToObject(root, "gear_sequence_phase", control.gear_phase);
    (void)cJSON_AddNumberToObject(root, "keyboard_gear", control.gear_action.gear);
    for (size_t index = 0U; index < OD2_GEAR_COUNT; ++index) {
        char field[40];
        (void)snprintf(field, sizeof(field), "desk_gear_%u_height_mm", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, field, control.gear_heights_mm[index]);
        (void)snprintf(field, sizeof(field), "keyboard_gear_%u_position_mm", (unsigned)(index + 1U));
        (void)cJSON_AddNumberToObject(root, field, control.gear_keyboard_mm[index]);
    }
    cJSON *gear_action = cJSON_AddObjectToObject(root, "gear_action");
    if (gear_action != NULL) {
        (void)cJSON_AddNumberToObject(gear_action, "protocol", 1U);
        (void)cJSON_AddNumberToObject(gear_action, "gear", control.gear_action.gear);
        (void)cJSON_AddNumberToObject(gear_action, "target_height_mm", control.gear_action.target_height_mm);
        (void)cJSON_AddNumberToObject(gear_action, "target_keyboard_mm", control.gear_action.target_keyboard_mm);
        (void)cJSON_AddStringToObject(gear_action, "status", gear_action_status_text(control.gear_action.status));
        const char *gear_error = control.gear_action.status == OD2_GEAR_ACTION_FAILED
                                     ? "operation failed"
                                     : control.gear_action.status == OD2_GEAR_ACTION_CANCELED ? "operation canceled"
                                                                                              : "none";
        (void)cJSON_AddStringToObject(gear_action, "error", gear_error);
        (void)cJSON_AddStringToObject(gear_action, "initial_error", "none");
        if (control.gear_action.request_id[0] != '\0') {
            (void)cJSON_AddStringToObject(gear_action, "request_id", control.gear_action.request_id);
        }
    }
    desk_ble_message_t message = {
        .kind = DESK_BLE_MESSAGE_STATE,
        .message_id = next_message_id(),
        .sent_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .device_id = { (const uint8_t *)s_device_id, strlen(s_device_id) },
        .boot_id = { (const uint8_t *)s_boot_id, strlen(s_boot_id) },
        .sampled_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .online = true,
        .is_delta = !full,
    };
    state_native_builder_t builder = {
        .current = root,
        .previous = s_last_state_json,
        .message = &message,
        .full = full,
    };
    (void)fill_native_state(&builder);
    if (!full && !builder.changed) {
        s_last_delta_eval_ms = now_ms;
        cJSON_Delete(root);
        return;
    }
    desk_ble_legacy_output_t legacy = { .bytes = s_legacy_buffer, .capacity = sizeof(s_legacy_buffer) };
    if (full && !desk_ble_legacy_encode(root, &legacy)) {
        ESP_LOGE(TAG, "State LegacyObject encoding failed");
        cJSON_Delete(root);
        return;
    }
    message.state_seq = ++s_state_sequence;
    if (full) {
        message.legacy_object = (desk_ble_bytes_t){ s_legacy_buffer, legacy.size };
    } else {
        message.base_state_seq = s_last_full_state_seq;
    }
    if (send_message(&message) == ESP_OK) {
        cJSON *snapshot = cJSON_Duplicate(root, 1);
        if (snapshot != NULL) {
            cJSON_Delete(s_last_state_json);
            s_last_state_json = snapshot;
        }
        s_last_delta_eval_ms = now_ms;
        if (full) {
            s_last_full_state_ms = now_ms;
            s_last_full_state_seq = message.state_seq;
        }
        ESP_LOGI(TAG, "BLE state report mode=%s seq=%llu base=%llu", full ? "full" : "delta",
                 (unsigned long long)message.state_seq, (unsigned long long)message.base_state_seq);
        od2_ble_ota_confirm_running();
    }
    cJSON_Delete(root);
}

/* 发布一条直接命令并保存回执关联。 */
static esp_err_t submit_direct_command(const direct_command_request_t *request)
{
    if (request == NULL || request->request_id == NULL || request->request_id[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t hash = request_hash(request->request_id);
    od2_command_t command = {
        .type = request->type,
        .source = OD2_SOURCE_BLE_DIRECT,
        .int_value = request->int_value,
        .float_value = request->float_value,
        .bool_value = request->bool_value,
        .request_id = hash,
    };
    const char *action_id = request->action_id != NULL ? request->action_id : request->request_id;
    if (strlen(action_id) >= sizeof(command.request_text)) {
        return ESP_ERR_INVALID_SIZE;
    }
    (void)snprintf(command.request_text, sizeof(command.request_text), "%s", action_id);
    remember_request(request->request_id, hash);
    const sys_notify_publish_t publish = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND },
        .source_component = od2_notify_command_source(command.source),
        .payload = &command,
        .payload_length = sizeof(command),
    };
    const esp_err_t error = sys_notify_publish(&publish) == SYS_NOTIFY_RESULT_OK ? ESP_OK : ESP_FAIL;
    if (error != ESP_OK) {
        char discarded_request_id[65];
        (void)take_request(hash, discarded_request_id);
    }
    return error;
}

/* 严格解析桌面运动字符串，未知值不得降级为停止或运动命令。 */
static bool parse_desk_motion(const char *text, od2_command_type_t *type)
{
    if (text == NULL || type == NULL) {
        return false;
    }
    if (strcmp(text, "up") == 0) {
        *type = OD2_CMD_DESK_UP;
    } else if (strcmp(text, "down") == 0) {
        *type = OD2_CMD_DESK_DOWN;
    } else if (strcmp(text, "stop") == 0) {
        *type = OD2_CMD_DESK_STOP;
    } else if (strcmp(text, "emergency_stop") == 0) {
        *type = OD2_CMD_DESK_EMERGENCY_STOP;
    } else {
        return false;
    }
    return true;
}

/* 严格解析小桌板运动字符串，并将 zero 直接映射为物理回零。 */
static bool parse_keyboard_motion(const char *text, od2_command_type_t *type, float *target_mm)
{
    if (text == NULL || type == NULL || target_mm == NULL) {
        return false;
    }
    if (strcmp(text, "forward") == 0) {
        *type = OD2_CMD_KEYBOARD_POSITION;
        *target_mm = od2_keyboard_command_max_mm();
    } else if (strcmp(text, "reverse") == 0) {
        *type = OD2_CMD_KEYBOARD_POSITION;
        *target_mm = 1.0F;
    } else if (strcmp(text, "stop") == 0) {
        *type = OD2_CMD_KEYBOARD_STOP;
    } else if (strcmp(text, "emergency_stop") == 0) {
        *type = OD2_CMD_KEYBOARD_EMERGENCY_STOP;
    } else if (strcmp(text, "zero") == 0) {
        *type = OD2_CMD_KEYBOARD_HOME;
    } else {
        return false;
    }
    return true;
}

/* 解析当前产品支持的 LegacyObject 字段并发布统一命令。 */
static bool dispatch_legacy(const desk_ble_message_t *message)
{
    desk_ble_legacy_input_t input = {
        .bytes = message->legacy_object.data,
        .size = message->legacy_object.size,
    };
    cJSON *root = NULL;
    if (!desk_ble_legacy_decode(&input, &root) || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return false;
    }
    char request_id[65];
    const size_t request_length = message->request_id.size < sizeof(request_id) - 1U
                                      ? message->request_id.size
                                      : sizeof(request_id) - 1U;
    memcpy(request_id, message->request_id.data, request_length);
    request_id[request_length] = '\0';
    char action_id[65] = { 0 };
    const cJSON *action_id_field = cJSON_GetObjectItemCaseSensitive(root, "action_id");
    if (cJSON_IsString(action_id_field) && strlen(action_id_field->valuestring) < sizeof(action_id)) {
        (void)snprintf(action_id, sizeof(action_id), "%s", action_id_field->valuestring);
    } else if (cJSON_IsString(action_id_field)) {
        ESP_LOGW(TAG, "BLE action_id too long request_id=%s", request_id);
    }
    const cJSON *height = cJSON_GetObjectItemCaseSensitive(root, "desk_height_mm");
    const cJSON *desk_motion = cJSON_GetObjectItemCaseSensitive(root, "desk_motion");
    const cJSON *keyboard_pos = cJSON_GetObjectItemCaseSensitive(root, "keyboard_position_mm");
    const cJSON *keyboard_speed =
        cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_SPEED_RPM);
    if (!cJSON_IsNumber(keyboard_speed)) {
        keyboard_speed =
            cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_LEGACY_SPEED_RPM);
    }
    const cJSON *keyboard_motion = cJSON_GetObjectItemCaseSensitive(root, "keyboard_motion");
    const cJSON *keyboard_acceleration =
        cJSON_GetObjectItemCaseSensitive(root, "keyboard_stepper_acceleration_ms_per_rpm");
    const cJSON *keyboard_stall_current =
        cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_STALL_CURRENT_RAW);
    const cJSON *keyboard_stall_level =
        cJSON_GetObjectItemCaseSensitive(root, DESK_BLE_FIELD_KEYBOARD_STALL_LEVEL);
    const cJSON *keyboard_clear_fault =
        cJSON_GetObjectItemCaseSensitive(root, "keyboard_stepper_clear_fault");
    const cJSON *follow_start = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_start");
    const cJSON *follow_legacy = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_mode");
    const cJSON *follow_enabled = cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_enabled");
    const cJSON *follow_height_delta =
        cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_height_delta_mm");
    const cJSON *follow_safe_distance =
        cJSON_GetObjectItemCaseSensitive(root, "keyboard_follow_safe_distance_mm");
    const cJSON *desk_emergency = cJSON_GetObjectItemCaseSensitive(root, "desk_emergency_stop");
    const cJSON *desk_memory_run = cJSON_GetObjectItemCaseSensitive(root, "desk_memory_run");
    const cJSON *desk_memory_save = cJSON_GetObjectItemCaseSensitive(root, "desk_memory_save");
    const cJSON *desk_speed_limit = cJSON_GetObjectItemCaseSensitive(root, "desk_speed_limit");
    const cJSON *desk_run_speed = cJSON_GetObjectItemCaseSensitive(root, "desk_run_speed");
    const cJSON *gear_run = cJSON_GetObjectItemCaseSensitive(root, "gear_run");
    const cJSON *gear_request_id = cJSON_GetObjectItemCaseSensitive(root, "gear_request_id");
    const cJSON *gear_cancel_request_id = cJSON_GetObjectItemCaseSensitive(root, "gear_cancel_request_id");
    const cJSON *gear = cJSON_GetObjectItemCaseSensitive(root, "gear");
    const cJSON *action = cJSON_GetObjectItemCaseSensitive(root, "action");
    esp_err_t result = ESP_ERR_NOT_SUPPORTED;
    if (cJSON_IsString(keyboard_motion) && strcmp(keyboard_motion->valuestring, "query") == 0) {
        send_command_response(request_id, 1U, "");
        send_state(false);
        cJSON_Delete(root);
        return true;
    }
    if (cJSON_IsNumber(height)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_HEIGHT,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)height->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsString(desk_motion)) {
        od2_command_type_t type;
        if (parse_desk_motion(desk_motion->valuestring, &type)) {
            const direct_command_request_t command = {
                .type = type,
                .request_id = request_id,
                .action_id = action_id[0] != '\0' ? action_id : NULL,
                .bool_value = true,
            };
            result = submit_direct_command(&command);
        }
    } else if (cJSON_IsNumber(keyboard_pos)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_POSITION,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .float_value = (float)keyboard_pos->valuedouble,
            .bool_value = false,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(keyboard_speed)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_SPEED,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)keyboard_speed->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(keyboard_acceleration)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_ACCELERATION,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)keyboard_acceleration->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(keyboard_stall_current)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)keyboard_stall_current->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(keyboard_stall_level)) {
        /* 档位与 raw 阈值同帧出现时保留 raw 优先级，兼容旧上位机回写状态字段。 */
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_STALL_LEVEL,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)keyboard_stall_level->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(follow_safe_distance)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_FOLLOW_SAFE_DISTANCE,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)follow_safe_distance->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(follow_height_delta)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_FOLLOW_HEIGHT_DELTA,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)follow_height_delta->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsTrue(keyboard_clear_fault)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_KEYBOARD_CLEAR_FAULT,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsString(keyboard_motion)) {
        od2_command_type_t type;
        float target_mm = 0.0F;
        if (parse_keyboard_motion(keyboard_motion->valuestring, &type, &target_mm)) {
            const direct_command_request_t command = {
                .type = type,
                .request_id = request_id,
                .action_id = action_id[0] != '\0' ? action_id : NULL,
                .float_value = target_mm,
            };
            result = submit_direct_command(&command);
        }
    } else if (cJSON_IsBool(follow_enabled) || cJSON_IsBool(follow_legacy) ||
               cJSON_IsTrue(follow_start)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_FOLLOW_SET,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .bool_value = cJSON_IsBool(follow_enabled)
                              ? cJSON_IsTrue(follow_enabled)
                              : (cJSON_IsBool(follow_legacy) ? cJSON_IsTrue(follow_legacy) : true),
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsBool(desk_emergency) && cJSON_IsTrue(desk_emergency)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_EMERGENCY_STOP,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(desk_memory_run)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_MEMORY_RUN,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)desk_memory_run->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(desk_memory_save)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_MEMORY_SAVE,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)desk_memory_save->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(desk_speed_limit)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_SPEED_LIMIT,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)desk_speed_limit->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(desk_run_speed)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_RUN_SPEED,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)desk_run_speed->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsNumber(gear_run)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_GEAR_RUN,
            .request_id = request_id,
            .action_id = cJSON_IsString(gear_request_id) ? gear_request_id->valuestring : NULL,
            .int_value = (int32_t)gear_run->valuedouble,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsString(gear_cancel_request_id)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_GEAR_CANCEL,
            .request_id = request_id,
            .action_id = gear_cancel_request_id->valuestring,
        };
        result = submit_direct_command(&command);
    } else if (cJSON_IsString(action) && strcmp(action->valuestring, "save") == 0 && cJSON_IsNumber(gear)) {
        const direct_command_request_t command = {
            .type = OD2_CMD_DESK_GEAR_SAVE,
            .request_id = request_id,
            .action_id = action_id[0] != '\0' ? action_id : NULL,
            .int_value = (int32_t)gear->valuedouble,
        };
        result = submit_direct_command(&command);
    }
    cJSON_Delete(root);
    if (result != ESP_OK) {
        ESP_LOGW(TAG, "Unsupported BLE command request_id=%s", request_id);
        send_command_response(request_id, 4U, "UNSUPPORTED_FIELD");
        return true;
    }
    return true;
}

/* 配置状态受理后立即推送全量快照，周期广播继续作为兜底。 */
static void state_changed_callback(const sys_notify_event_t *event, void *context)
{
    (void)event;
    (void)context;
    send_state(false);
}

/* 命令结果事件把控制层结果转换成 BLE 回执。 */
static void result_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (event == NULL || event->payload == NULL || event->payload_length != sizeof(od2_command_result_t)) {
        return;
    }
    const od2_command_result_t *result = event->payload;
    if (result->source != OD2_SOURCE_BLE_DIRECT || result->request_id == 0U) {
        return;
    }
    char request_id[65] = { 0 };
    if (result->error == ESP_OK && peek_request(result->request_id, request_id)) {
        send_command_response(request_id, 1U, "");
    } else if (take_request(result->request_id, request_id)) {
        const char *error_code = result->error == ESP_OK ? "" : esp_err_to_name(result->error);
        if (result->error != ESP_OK && result->os_error == OD2_ERROR_HOMING_IN_PROGRESS) {
            error_code = "HOMING_IN_PROGRESS";
        } else if (result->error != ESP_OK && result->os_error == OD2_ERROR_COMMAND_ID_CONFLICT) {
            error_code = "COMMAND_ID_CONFLICT";
        }
        send_command_response(request_id, result->error == ESP_OK ? 1U : 3U,
                              error_code);
    }
}

/* 将已受理动作的终态失败关联回原 BLE 请求。 */
static void operation_outcome_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (event == NULL || event->payload == NULL || event->payload_length != sizeof(od2_operation_outcome_t)) {
        return;
    }
    const od2_operation_outcome_t *outcome = event->payload;
    if (outcome->source != OD2_SOURCE_BLE_DIRECT || outcome->request_id == 0U) {
        return;
    }
    char request_id[65] = { 0 };
    if (!take_request(outcome->request_id, request_id) || outcome->outcome == OD2_COMMAND_OUTCOME_NONE) {
        return;
    }
    char related_id[65] = { 0 };
    size_t action_length = 0U;
    while (action_length < sizeof(outcome->action_id) && outcome->action_id[action_length] != '\0') {
        action_length++;
    }
    const size_t related_length = action_length < sizeof(related_id) - 1U ? action_length : sizeof(related_id) - 1U;
    if (related_length != 0U) {
        memcpy(related_id, outcome->action_id, related_length);
        related_id[related_length] = '\0';
    } else {
        (void)snprintf(related_id, sizeof(related_id), "%s", request_id);
    }
    char detail[96];
    (void)snprintf(detail, sizeof(detail), "command=%u;outcome=%u;os_error=0x%08lx;esp_err=%s",
                   (unsigned)outcome->command_type, (unsigned)outcome->outcome, (unsigned long)outcome->os_error,
                   esp_err_to_name(outcome->error));
    const char *event_code = "OD2_OPERATION_FAULTED";
    if (outcome->outcome == OD2_COMMAND_OUTCOME_COMPLETED) {
        event_code = "OD2_OPERATION_COMPLETED";
    } else if (outcome->outcome == OD2_COMMAND_OUTCOME_CANCELED_BY_STOP) {
        event_code = "OD2_OPERATION_CANCELED_BY_STOP";
    } else if (outcome->outcome == OD2_COMMAND_OUTCOME_SUPERSEDED) {
        event_code = "OD2_OPERATION_SUPERSEDED";
    } else if (outcome->outcome == OD2_COMMAND_OUTCOME_REJECTED) {
        event_code = "OD2_OPERATION_REJECTED";
    }
    const desk_ble_message_t message = {
        .kind = DESK_BLE_MESSAGE_EVENT,
        .message_id = next_message_id(),
        .sent_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .event_code = { (const uint8_t *)event_code, strlen(event_code) },
        .event_detail = { (const uint8_t *)detail, strlen(detail) },
        .event_request_id = { (const uint8_t *)related_id, strlen(related_id) },
    };
    (void)send_message(&message);
    ESP_LOGW(TAG, "Operation outcome event code=%s request_id=%s", event_code, related_id);
    /* 终态事件后立即补发状态，adapter 无需等待 500 ms 周期上报。 */
    send_state(false);
}

/* 组件故障通过 DeviceEvent 上报 OS。 */
static void fault_callback(const sys_notify_event_t *event, void *context)
{
    (void)context;
    if (event == NULL || event->payload == NULL || event->payload_length != sizeof(od2_component_fault_event_t)) {
        return;
    }
    char detail[96];
    const od2_component_fault_event_t *fault = event->payload;
    (void)snprintf(detail, sizeof(detail), "component=%u;code=0x%08lx;esp_err=%s",
                   (unsigned)fault->component, (unsigned long)fault->os_error, esp_err_to_name(fault->esp_error));
    const desk_ble_message_t message = {
        .kind = DESK_BLE_MESSAGE_EVENT,
        .message_id = next_message_id(),
        .sent_at_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .event_code = { (const uint8_t *)"OD2_COMPONENT_INIT_FAILED", 25U },
        .event_detail = { (const uint8_t *)detail, strlen(detail) },
    };
    (void)send_message(&message);
}

/* 消费一个完整分片并处理重组完成后的消息。 */
static void process_frame(const direct_frame_item_t *item)
{
    desk_ble_frame_t frame = { 0 };
    if (item == NULL || !desk_ble_frame_decode(item->bytes, item->length, &frame)) {
        return;
    }
    const desk_ble_reassembly_result_t result =
        desk_ble_reassembly_accept(&s_reassembly,
                                   &(desk_ble_reassembly_input_t){
                                       .frame = &frame,
                                       .now_ms = (uint64_t)(esp_timer_get_time() / 1000),
                                   });
    if (result != DESK_BLE_REASSEMBLY_COMPLETE) {
        return;
    }
    desk_ble_message_t message = { 0 };
    if (!desk_ble_message_decode(s_reassembly.bytes, s_reassembly.size, &message)) {
        desk_ble_reassembly_reset(&s_reassembly);
        return;
    }
    const od2_ble_unpair_phase_t unpair_phase = od2_ble_unpair_phase(NULL);
    // 维护阶段只消费并丢弃完整入站帧，不再等待或应用旧 ACK。
    if (unpair_phase != OD2_BLE_UNPAIR_IDLE) {
        desk_ble_reassembly_reset(&s_reassembly);
        return;
    }
    if (message.kind == DESK_BLE_MESSAGE_GET_STATE) {
        char request_id[65] = { 0 };
        const size_t size = message.request_id.size < sizeof(request_id) - 1U ? message.request_id.size
                                                                               : sizeof(request_id) - 1U;
        if (message.request_id.data != NULL) {
            memcpy(request_id, message.request_id.data, size);
        }
        send_command_response(request_id, 1U, "");
        send_state(true);
    } else if (message.kind == DESK_BLE_MESSAGE_COMMAND) {
        (void)dispatch_legacy(&message);
    } else if (message.kind >= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN &&
               message.kind <= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) {
        uint32_t ota_result = 3U;
        esp_err_t error = ESP_ERR_NOT_SUPPORTED;
        if (message.kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN) {
            error = od2_ble_ota_begin(&message, &ota_result);
        } else if (message.kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK) {
            error = od2_ble_ota_chunk(&message, &ota_result);
        } else {
            error = od2_ble_ota_finish(&message, &ota_result);
        }
        char request_id[65];
        const size_t size = message.request_id.size < sizeof(request_id) - 1U ? message.request_id.size
                                                                               : sizeof(request_id) - 1U;
        memcpy(request_id, message.request_id.data, size);
        request_id[size] = '\0';
        send_command_response(request_id, ota_result, error == ESP_OK ? "" : esp_err_to_name(error));
        if (message.kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH && error == ESP_OK && ota_result == 1U) {
            vTaskDelay(pdMS_TO_TICKS(500U));
            esp_restart();
        }
    }
    desk_ble_reassembly_reset(&s_reassembly);
}

/* 协议任务串行重组帧、周期发状态并处理结果事件。 */
static void protocol_task(void *context)
{
    (void)context;
    uint32_t resource_logged_ms = 0U;
    while (s_started) {
        if (xQueueReceive(s_rx_queue, &s_task_frame, pdMS_TO_TICKS(20U)) == pdPASS) {
            process_frame(&s_task_frame);
        }
        (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_BLE, 0U);
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        tick_unpair(now_ms);
        /* MTU 重试复用既有协议循环与 Host 事件，不增加任务栈。 */
        od2_ble_mtu_poll(now_ms);
        od2_ble_mesh_tick(now_ms);
        bool send_pending = false;
        if (od2_ble_can_notify()) {
            portENTER_CRITICAL(&s_meta_lock);
            send_pending = s_state_send_pending;
            s_state_send_pending = false;
            portEXIT_CRITICAL(&s_meta_lock);
        }
        if (od2_ble_can_notify()) {
            send_state(send_pending);
        }
        if (now_ms - resource_logged_ms >= 30000U) {
            resource_logged_ms = now_ms;
            od2_ble_log_host_resources();
            ESP_LOGD(TAG, "Resources heap=%u min_heap=%u stack_hwm=%u",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                     (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
        }
    }
    vTaskSuspend(NULL);
}

/* 对称释放 BLE 协议组件的通知订阅和队列资源。 */
static void release_notify_resources(void)
{
    if ((s_notify_subscription_mask & 0x01U) != 0U) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND_RESULT },
            SYS_NOTIFY_COMPONENT_BLE);
    }
    if ((s_notify_subscription_mask & 0x02U) != 0U) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_SUPERVISOR, OD2_EVENT_COMPONENT_FAULT },
            SYS_NOTIFY_COMPONENT_BLE);
    }
    if ((s_notify_subscription_mask & 0x04U) != 0U) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_OPERATION_OUTCOME },
            SYS_NOTIFY_COMPONENT_BLE);
    }
    if ((s_notify_subscription_mask & 0x08U) != 0U) {
        (void)sys_notify_unsubscribe(
            (sys_notify_event_key_t){ SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_STATE_CHANGED },
            SYS_NOTIFY_COMPONENT_BLE);
    }
    s_notify_subscription_mask = 0U;
    if (s_notify_queue == NULL) {
        return;
    }
    while (uxQueueMessagesWaiting(s_notify_queue) > 0U) {
        (void)sys_notify_process_next(SYS_NOTIFY_COMPONENT_BLE, 0U);
    }
    if (s_notify_bound) {
        (void)sys_notify_unbind_queue(SYS_NOTIFY_COMPONENT_BLE, s_notify_queue);
        s_notify_bound = false;
    }
    vQueueDelete(s_notify_queue);
    s_notify_queue = NULL;
}

esp_err_t od2_ble_protocol_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    // 不继承上一次启动的解绑请求号或维护阶段。
    s_unpair_request_id[0] = '\0';
    s_unpair_due_ms = 0U;
    s_unpair_generation = 0U;
    s_advertising_resume_ms = 0U;
    s_advertising_delay_started = false;
    cJSON_Delete(s_last_state_json);
    s_last_state_json = NULL;
    s_last_full_state_seq = 0U;
    s_last_full_state_ms = 0U;
    s_last_delta_eval_ms = 0U;
    s_state_send_pending = false;
    s_rx_queue = xQueueCreateStatic(BLE_RX_QUEUE_LENGTH, sizeof(direct_frame_item_t), s_rx_queue_storage,
                                    &s_rx_queue_control);
    if (s_rx_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_reassembly = (desk_ble_reassembly_t){
        .bytes = s_reassembly_buffer,
        .capacity = sizeof(s_reassembly_buffer),
    };
    s_send_lock = xSemaphoreCreateMutexStatic(&s_send_lock_storage);
    if (s_send_lock == NULL) {
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_queue = xQueueCreateStatic(BLE_NOTIFY_QUEUE_LENGTH, sizeof(sys_notify_message_t),
                                        s_notify_queue_storage, &s_notify_queue_control);
    if (s_notify_queue == NULL) {
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    uint8_t mac[6] = { 0 };
    (void)esp_read_mac(mac, ESP_MAC_BT);
    (void)snprintf(s_device_id, sizeof(s_device_id), "liber_od2_%02X%02X%02X%02X%02X%02X",
                   (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
                   (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    (void)snprintf(s_boot_id, sizeof(s_boot_id), "%016llx",
                   (unsigned long long)(((uint64_t)esp_random() << 32U) | esp_random()));
    if (sys_notify_bind_queue(SYS_NOTIFY_COMPONENT_BLE, s_notify_queue) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_bound = true;
    const sys_notify_subscription_t result_subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_COMMAND_RESULT },
        .subscriber_component = SYS_NOTIFY_COMPONENT_BLE,
        .callback = result_callback,
    };
    const sys_notify_subscription_t fault_subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_SUPERVISOR, OD2_EVENT_COMPONENT_FAULT },
        .subscriber_component = SYS_NOTIFY_COMPONENT_BLE,
        .callback = fault_callback,
    };
    const sys_notify_subscription_t outcome_subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_OPERATION_OUTCOME },
        .subscriber_component = SYS_NOTIFY_COMPONENT_BLE,
        .callback = operation_outcome_callback,
    };
    const sys_notify_subscription_t state_subscription = {
        .event_key = { SYS_NOTIFY_COMPONENT_CONTROL, OD2_EVENT_STATE_CHANGED },
        .subscriber_component = SYS_NOTIFY_COMPONENT_BLE,
        .callback = state_changed_callback,
    };
    if (sys_notify_subscribe(&result_subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_subscription_mask |= 0x01U;
    if (sys_notify_subscribe(&fault_subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_subscription_mask |= 0x02U;
    if (sys_notify_subscribe(&outcome_subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_subscription_mask |= 0x04U;
    if (sys_notify_subscribe(&state_subscription) != SYS_NOTIFY_RESULT_OK) {
        release_notify_resources();
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_notify_subscription_mask |= 0x08U;
    s_started = true;
    s_task = xTaskCreateStatic(protocol_task, "ble_protocol", BLE_PROTOCOL_STACK_BYTES / sizeof(StackType_t), NULL,
                               BLE_PROTOCOL_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        vSemaphoreDelete(s_send_lock);
        s_send_lock = NULL;
        release_notify_resources();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_ble_protocol_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    s_state_send_pending = false;
    vTaskDelete(s_task);
    s_task = NULL;
    cJSON_Delete(s_last_state_json);
    s_last_state_json = NULL;
    s_last_full_state_seq = 0U;
    s_last_full_state_ms = 0U;
    s_last_delta_eval_ms = 0U;
    release_notify_resources();
    vQueueDelete(s_rx_queue);
    s_rx_queue = NULL;
    vSemaphoreDelete(s_send_lock);
    s_send_lock = NULL;
    od2_ble_ota_reset();
}

esp_err_t od2_ble_protocol_submit_frame(const uint8_t *frame, size_t length)
{
    if (!s_started || frame == NULL || length == 0U || length > BLE_FRAME_LIMIT) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 排空阶段接收但不处理旧 ACK，兼容仍回复旧协议的 adapter；其他维护阶段直接拒绝。 */
    const od2_ble_unpair_phase_t phase = od2_ble_unpair_phase(NULL);
    if (phase != OD2_BLE_UNPAIR_IDLE && phase != OD2_BLE_UNPAIR_DRAINING) {
        return ESP_ERR_INVALID_STATE;
    }
    /* NimBLE Host 串行调用 GATT 回调，固定暂存不会跨请求并发。 */
    s_submit_frame.length = length;
    memcpy(s_submit_frame.bytes, frame, length);
    const bool accepted = xQueueSend(s_rx_queue, &s_submit_frame, 0U) == pdPASS;
    return accepted ? ESP_OK : ESP_ERR_NO_MEM;
}
