/**
 * @file od2_ble_protocol.c
 * @brief BLE 直连分片重组、Legacy 命令映射、状态和异步回执。
 */
#include "od2_ble_internal.h"
#include "osal_api.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "cJSON.h"
#include "desk_ble_frame.h"
#include "desk_ble_identity.h"
#include "desk_ble_legacy.h"
#include "desk_ble_message.h"
#include "od2_access_executor.h"
#include "od2_ble_jobs.h"
#include "od2_ble_legacy_command.h"
#include "od2_ble_state_codec.h"
#include "od2_ble_tx.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "od2_product_limits.h"
#include "od2_supervisor.h"
#include "platform.h"
#include <stdatomic.h>

enum {
    BLE_FRAME_LIMIT                     = 509U,
    BLE_MESSAGE_LIMIT                   = 8192U,
    BLE_RX_QUEUE_LENGTH                 = 4U,
    BLE_PENDING_COUNT                   = OD2_DIRECT_RECEIPT_COUNT,
    BLE_RECEIPT_RETRY_MS                = 100U,
    BLE_NOTIFY_RETRY_TIMEOUT_MS         = 100U,
    BLE_NOTIFY_RETRY_INTERVAL_MS        = 5U,
    BLE_FULL_STATE_PERIOD_MS            = 3000U,
    BLE_STATE_DELTA_DEBOUNCE_MS         = 200U,
    BLE_FULL_STATE_FRAGMENT_INTERVAL_MS = 100U,
    /* Host 维护和删除失败按一秒节流重试。 */
    BLE_UNPAIR_RETRY_MS             = 1000U,
    BLE_UNPAIR_DRAIN_TIMEOUT_MS     = 2000U,
    BLE_UNPAIR_ADVERTISING_DELAY_MS = 2000U,
};

typedef struct direct_frame_item {
    uint32_t session;
    size_t   length;
    uint8_t  bytes[BLE_FRAME_LIMIT];
} direct_frame_item_t;

typedef struct pending_request {
    bool     used;
    uint32_t token;
    uint32_t session;
    char     request_id[65];
} pending_request_t;

typedef struct protobuf_writer {
    uint8_t *bytes;
    size_t   capacity;
    size_t   offset;
} protobuf_writer_t;

typedef struct protobuf_field {
    uint32_t       number;
    const uint8_t *data;
    size_t         length;
} protobuf_field_t;

static const char           *TAG = "od2_ble_proto";
static osal_queue_storage_t  rx_queue_control_;
static uint8_t               rx_queue_storage_[BLE_RX_QUEUE_LENGTH * sizeof(direct_frame_item_t)];
static osal_queue_handle_t   rx_queue_;
static direct_frame_item_t   task_frame_;
static direct_frame_item_t   submit_frame_;
static atomic_bool           started_;
static bool                  rx_leased_;
static uint32_t              reassembly_session_;
static unsigned              submit_active_;
static desk_ble_reassembly_t reassembly_;
static uint8_t               reassembly_buffer_[BLE_MESSAGE_LIMIT];
static uint8_t               legacy_buffer_[BLE_MESSAGE_LIMIT];
static uint64_t              message_id_;
static uint64_t              state_sequence_;
static uint64_t              last_full_state_seq_;
static uint32_t              last_full_state_ms_;
static uint32_t              last_delta_eval_ms_;
static cJSON                *last_state_json_;
static pending_request_t     pending_[BLE_PENDING_COUNT];
static uint32_t              next_request_token_;
static uint32_t              receipt_retry_ms_;
static bool                  receipt_retry_pending_;
static struct {
    uint32_t          id;
    od2_notice_kind_t kind;
    bool              final;
} after_receipt_;
static osal_critical_t meta_lock_ = OSAL_CRITICAL_INITIALIZER;
static bool            state_send_pending_;
// Direct 所有者独占：状态基线和解绑结果仅在最后一片提交后推进。
static struct {
    cJSON   *snapshot;
    uint64_t seq;
    uint32_t sampled_ms, unpair_generation;
    bool     full, unpair;
} after_tx_;
static struct {
    bool     waiting_tx, armed;
    uint32_t due;
} restart_;
static bool followup_state_, followup_full_;
static char device_id_[65];
static char boot_id_[17];
/* 通知和发送队列排空状态只由协议任务使用，不扩充已有任务栈。 */
static uint32_t unpair_due_ms_;
static uint32_t unpair_generation_;
static uint32_t advertising_resume_ms_;
static bool     advertising_delay_started_;
static char     unpair_request_id_[48];

/** @brief 请求协议任务尽快发送一帧当前状态。 */
void od2_ble_protocol_request_state(void)
{
    osal_critical_enter(&meta_lock_);
    state_send_pending_ = true;
    osal_critical_exit(&meta_lock_);
}

/* 生成线程安全的 BLE 消息序号。 */
static uint64_t next_message_id(void)
{
    osal_critical_enter(&meta_lock_);
    const uint64_t result = ++message_id_;
    osal_critical_exit(&meta_lock_);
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
           write_varint(writer, field->length) && writer->offset + field->length <= writer->capacity &&
           (field->length == 0U || (memcpy(writer->bytes + writer->offset, field->data, field->length),
                                    writer->offset += field->length, true));
}

/* 编码身份 capability。 */
static bool write_capability(protobuf_writer_t *writer, uint32_t capability)
{
    return write_varint(writer, (7U << 3U) | 0U) && write_varint(writer, capability);
}

od2_status_t od2_ble_protocol_encode_identity(uint8_t *bytes, size_t capacity, size_t *length)
{
    if (bytes == NULL || length == NULL) {
        return OD2_ERR_INVALID_ARG;
    }
    platform_fw_identity_t identity;
    const bool             identity_ready = platform_fw_identity(&identity);
    protobuf_writer_t      writer         = { .bytes = bytes, .capacity = capacity };
    const uint32_t         caps[]         = {
        DESK_BLE_IDENTITY_CAPABILITY_DESK_HEIGHT,        DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_POSITION,
        DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_MOTION,    DESK_BLE_IDENTITY_CAPABILITY_KEYBOARD_FOLLOW,
        DESK_BLE_IDENTITY_CAPABILITY_STEPPER_PARAMETERS, DESK_BLE_IDENTITY_CAPABILITY_STEPPER_SAFETY,
        DESK_BLE_IDENTITY_CAPABILITY_MEMORY_SAVE,        DESK_BLE_IDENTITY_CAPABILITY_MEMORY_RUN,
        DESK_BLE_IDENTITY_CAPABILITY_GEAR_RUN,           DESK_BLE_IDENTITY_CAPABILITY_DIAGNOSTICS,
        DESK_BLE_IDENTITY_CAPABILITY_FIRMWARE_UPDATE,
    };
    const char            *version        = identity_ready ? identity.version_str : "unknown";
    const protobuf_field_t device_field   = { .number = 3U,
                                              .data   = (const uint8_t *)device_id_,
                                              .length = strlen(device_id_) };
    const protobuf_field_t model_field    = { .number = 4U, .data = (const uint8_t *)"liber_od2", .length = 9U };
    const protobuf_field_t version_field  = { .number = 5U,
                                              .data   = (const uint8_t *)version,
                                              .length = strlen(version) };
    const protobuf_field_t hardware_field = { .number = 6U, .data = (const uint8_t *)"OD2_KEYBOARD", .length = 12U };
    const protobuf_field_t boot_field = { .number = 8U, .data = (const uint8_t *)boot_id_, .length = strlen(boot_id_) };
    bool                   ok         = write_varint(&writer, (1U << 3U) | 0U) && write_varint(&writer, 1U) &&
              write_varint(&writer, (2U << 3U) | 0U) && write_varint(&writer, 2U) &&
              write_field_bytes(&writer, &device_field) && write_field_bytes(&writer, &model_field) &&
              write_field_bytes(&writer, &version_field) && write_field_bytes(&writer, &hardware_field);
    for (size_t index = 0U; ok && index < sizeof(caps) / sizeof(caps[0]); ++index) {
        ok = write_capability(&writer, caps[index]);
    }
    ok = ok && write_field_bytes(&writer, &boot_field) && write_varint(&writer, (9U << 3U) | 0U) &&
         write_varint(&writer, BLE_MESSAGE_LIMIT) && write_varint(&writer, (10U << 3U) | 0U) &&
         write_varint(&writer, DESK_BLE_ATT_MTU_MIN_BYTES);
    if (ok) {
        *length = writer.offset;
    }
    return ok ? OD2_OK : OD2_ERR_INVALID_SIZE;
}

/** @brief 接入所有者独占关联记录；旧连接不能消费新连接的回执。 */
static void prune_pending_requests(uint32_t session)
{
    for (size_t i = 0; i < BLE_PENDING_COUNT; ++i) {
        if (pending_[i].used && pending_[i].session != session) {
            od2_exchange_drop_receipt(pending_[i].token);
            pending_[i].used = false;
        }
    }
}

/** @brief 使用本机代次编号而不是字符串哈希，无活动槽覆盖。 */
static uint32_t remember_request(const char *request_id, uint32_t session)
{
    prune_pending_requests(session);
    for (size_t i = 0; i < BLE_PENDING_COUNT; ++i) {
        if (!pending_[i].used) {
            if (++next_request_token_ == 0U)
                ++next_request_token_;
            pending_[i] = (pending_request_t){ .used = true, .token = next_request_token_, .session = session };
            (void)snprintf(pending_[i].request_id, sizeof(pending_[i].request_id), "%s", request_id);
            return next_request_token_;
        }
    }
    return 0U;
}

static pending_request_t *find_pending(uint32_t token)
{
    if (token)
        for (size_t i = 0; i < BLE_PENDING_COUNT; ++i)
            if (pending_[i].used && pending_[i].token == token)
                return &pending_[i];
    return NULL;
}

/** @brief 已离线、未准入或完整 SDK 发送成功后才回收对应请求。 */
static void forget_request(uint32_t token)
{
    pending_request_t *request = find_pending(token);
    if (request)
        request->used = false;
}

/** @brief 仅成功提交完整通知后结算；TX 失败保留 Exchange 原记录，下一轮限频重试。 */
static void finish_receipt_tx(od2_tx_result_t result, uint32_t now_ms)
{
    if (!after_receipt_.id || result == OD2_TX_WAIT)
        return;
    if (result == OD2_TX_DONE) {
        (void)od2_exchange_finish_receipt(after_receipt_.id, after_receipt_.kind);
        if (after_receipt_.final)
            forget_request(after_receipt_.id);
        receipt_retry_pending_ = false;
        receipt_retry_ms_      = now_ms;
    } else {
        receipt_retry_pending_ = true;
        receipt_retry_ms_      = now_ms + BLE_RECEIPT_RETRY_MS;
    }
    memset(&after_receipt_, 0, sizeof(after_receipt_));
}

/* 解绑通知复用统一编码与分片发送路径。 */
static od2_status_t send_message(const desk_ble_message_t *message);
/* 解绑通知允许在维护阶段发送，其他通知由该入口统一阻断。 */
static od2_status_t
send_message_control(const desk_ble_message_t *message, bool allow_during_unpair, uint32_t generation);

/* 单次发送解绑通知并等待协议栈发送队列完全排空。 */
static void tick_unpair(uint32_t now_ms)
{
    uint32_t                     generation = 0U;
    const od2_ble_unpair_phase_t phase      = od2_ble_unpair_phase(&generation);
    if (phase == OD2_BLE_UNPAIR_IDLE) {
        unpair_request_id_[0] = '\0';
        return;
    }
    if (generation != unpair_generation_) {
        unpair_generation_         = generation;
        unpair_due_ms_             = now_ms;
        advertising_delay_started_ = false;
        unpair_request_id_[0]      = '\0';
        // 新代次中止旧 OTA，释放句柄与哈希上下文。
        od2_ble_jobs_abort();
    }
    if (phase == OD2_BLE_UNPAIR_PREPARING && (int32_t)(now_ms - unpair_due_ms_) >= 0) {
        od2_ble_unpair_kick(generation);
        unpair_due_ms_ = now_ms + BLE_UNPAIR_RETRY_MS;
        return;
    }
    if (phase == OD2_BLE_UNPAIR_READY) {
        if (unpair_request_id_[0] != '\0') {
            return;
        }
        if (od2_ble_negotiated_mtu() < DESK_BLE_ATT_MTU_MIN_BYTES) {
            if ((int32_t)(now_ms - unpair_due_ms_) >= 0) {
                od2_ble_unpair_defer(generation);
                unpair_due_ms_ = now_ms + BLE_UNPAIR_RETRY_MS;
            }
            return;
        }
        (void)snprintf(
            unpair_request_id_, sizeof(unpair_request_id_), "unpair-%lu-%llu", (unsigned long)generation,
            (unsigned long long)next_message_id());
        const desk_ble_message_t message = {
            .kind             = DESK_BLE_MESSAGE_EVENT,
            .message_id       = next_message_id(),
            .sent_at_ms       = (uint64_t)(osal_now_us() / 1000),
            .event_code       = { (const uint8_t *)"BLE_UNPAIR_REQUEST", sizeof("BLE_UNPAIR_REQUEST") - 1U },
            .event_request_id = { (const uint8_t *)unpair_request_id_,   strlen(unpair_request_id_)        },
        };
        if (send_message_control(&message, true, od2_ble_session_generation()) != OD2_OK) {
            od2_ble_unpair_cancel(generation);
        } else {
            after_tx_.unpair            = true;
            after_tx_.unpair_generation = generation;
        }
        return;
    }
    if (phase == OD2_BLE_UNPAIR_DRAINING) {
        if ((int32_t)(now_ms - unpair_due_ms_) < 0) {
            od2_ble_unpair_check_drain();
        } else {
            od2_ble_unpair_cancel(generation);
        }
        return;
    }
    if (phase == OD2_BLE_UNPAIR_SETTLING) {
        if (!advertising_delay_started_) {
            advertising_delay_started_ = true;
            advertising_resume_ms_     = now_ms + BLE_UNPAIR_ADVERTISING_DELAY_MS;
            APP_LOGI(TAG, "BLE advertising resume scheduled delay_ms=%u", (unsigned)BLE_UNPAIR_ADVERTISING_DELAY_MS);
        } else if ((int32_t)(now_ms - advertising_resume_ms_) >= 0) {
            advertising_delay_started_ = false;
            od2_ble_unpair_advertising_resume(generation);
        }
    }
}

/* 编码并发送一条 DeskMessage。 */
static od2_status_t send_message(const desk_ble_message_t *message)
{
    return send_message_control(message, false, od2_ble_session_generation());
}

/* 统一控制维护期间的新发送，仅允许本轮解绑通知进入发送队列。 */
static od2_status_t
send_message_control(const desk_ble_message_t *message, bool allow_during_unpair, uint32_t generation)
{
    if (!allow_during_unpair && od2_ble_unpair_phase(NULL) != OD2_BLE_UNPAIR_IDLE) {
        return OD2_ERR_INVALID_STATE;
    }
    return od2_ble_tx_begin(message, generation, (uint32_t)(osal_now_us() / 1000));
}

/** @brief 消费最后分片的 SDK 结果；不能在仅编码或入槽后提前确认镜像、基线或解绑。 */
static void finish_tx(od2_tx_result_t result, uint32_t now_ms)
{
    if (result == OD2_TX_WAIT)
        return;
    finish_receipt_tx(result, now_ms);
    if (after_tx_.snapshot != NULL) {
        if (result == OD2_TX_DONE) {
            cJSON_Delete(last_state_json_);
            last_state_json_    = after_tx_.snapshot;
            last_delta_eval_ms_ = after_tx_.sampled_ms;
            if (after_tx_.full) {
                last_full_state_ms_  = after_tx_.sampled_ms;
                last_full_state_seq_ = after_tx_.seq;
            }
            (void)od2_ble_jobs_confirm();
        } else {
            cJSON_Delete(after_tx_.snapshot);
            // 半条消息不构成对端基线；下一次用全量修复，不合成已经送达的状态。
            od2_ble_protocol_request_state();
        }
        after_tx_.snapshot = NULL;
    }
    if (after_tx_.unpair) {
        if (result == OD2_TX_DONE) {
            od2_ble_unpair_notification_sent(after_tx_.unpair_generation);
            unpair_due_ms_ = now_ms + BLE_UNPAIR_DRAIN_TIMEOUT_MS;
        } else {
            od2_ble_unpair_cancel(after_tx_.unpair_generation);
        }
        after_tx_.unpair = false;
    }
    if (restart_.waiting_tx) {
        restart_.waiting_tx = false;
        restart_.armed      = true;
        restart_.due        = now_ms + 500U;
    }
}

/* 发送命令回执。 */
typedef struct response_view {
    const char *request_id, *error_code;
    uint32_t    result;
} response_view_t;
static od2_status_t send_response_to_session(const response_view_t *reply, uint32_t generation)
{
    const char        *request_id = reply->request_id;
    const char        *error_code = reply->error_code;
    uint32_t           result     = reply->result;
    const char        *safe_error = error_code != NULL ? error_code : "";
    desk_ble_message_t message    = {
           .kind       = DESK_BLE_MESSAGE_RESPONSE,
           .message_id = next_message_id(),
           .sent_at_ms = (uint64_t)(osal_now_us() / 1000),
           .request_id = { (const uint8_t *)request_id, strlen(request_id) },
           .state_seq  = state_sequence_,
           .result     = result,
           .error_code = { (const uint8_t *)safe_error, strlen(safe_error) },
    };
    return send_message_control(&message, false, generation);
}

static void send_command_response(const char *request_id, uint32_t result, const char *error_code)
{
    const response_view_t reply = { .request_id = request_id, .result = result, .error_code = error_code };
    send_response_to_session(&reply, reassembly_session_);
}
/* 组装当前状态，按 3 秒全量和 200 ms 变化增量策略发送。 */
static void send_state(bool force_full)
{
    if (!od2_ble_can_queue_state()) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    const bool     full =
        force_full || last_state_json_ == NULL || now_ms - last_full_state_ms_ >= BLE_FULL_STATE_PERIOD_MS;
    if (!full && now_ms - last_delta_eval_ms_ < BLE_STATE_DELTA_DEBOUNCE_MS) {
        return;
    }
    od2_observation_t observation = { 0 };
    (void)od2_exchange_read_view(&observation);
    od2_system_snapshot_t system = { 0 };
    (void)od2_supervisor_snapshot(&system);
    cJSON *root = od2_ble_state_build_json(&observation, &system);
    if (!root)
        return;
    desk_ble_message_t message = {
        .kind          = DESK_BLE_MESSAGE_STATE,
        .message_id    = next_message_id(),
        .sent_at_ms    = (uint64_t)(osal_now_us() / 1000),
        .device_id     = { (const uint8_t *)device_id_, strlen(device_id_) },
        .boot_id       = { (const uint8_t *)boot_id_,   strlen(boot_id_)   },
        .sampled_at_ms = (uint64_t)(osal_now_us() / 1000),
        .online        = true,
        .is_delta      = !full,
    };
    state_native_builder_t builder = {
        .current  = root,
        .previous = last_state_json_,
        .message  = &message,
        .full     = full,
    };
    (void)od2_ble_state_fill_native(&builder);
    if (!full && !builder.changed) {
        last_delta_eval_ms_ = now_ms;
        cJSON_Delete(root);
        return;
    }
    desk_ble_legacy_output_t legacy = { .bytes = legacy_buffer_, .capacity = sizeof(legacy_buffer_) };
    if (full && !desk_ble_legacy_encode(root, &legacy)) {
        APP_LOGE(TAG, "State LegacyObject encoding failed");
        cJSON_Delete(root);
        return;
    }
    message.state_seq = ++state_sequence_;
    if (full) {
        message.legacy_object = (desk_ble_bytes_t){ legacy_buffer_, legacy.size };
    } else {
        message.base_state_seq = last_full_state_seq_;
    }
    if (send_message(&message) == OD2_OK) {
        // 候选树转交给完成处理；编码字节已独立存储。只保留一份，不需要重复分配。
        after_tx_.snapshot   = root;
        after_tx_.seq        = message.state_seq;
        after_tx_.full       = full;
        after_tx_.sampled_ms = now_ms;
        return;
    }
    cJSON_Delete(root);
}

/* 发布一条直接命令并保存回执关联。 */
static od2_status_t submit_direct_command(const direct_command_request_t *request)
{
    if (request == NULL || request->request_id == NULL || request->request_id[0] == '\0') {
        return OD2_ERR_INVALID_ARG;
    }
    const uint32_t session = od2_ble_session_generation();
    if (session != reassembly_session_)
        return OD2_ERR_INVALID_STATE;
    od2_command_t command = {
        .type        = request->type,
        .source      = OD2_SOURCE_BLE_DIRECT,
        .int_value   = request->int_value,
        .float_value = request->float_value,
        .bool_value  = request->bool_value,
        .request_id  = 0U,
    };
    const char *action_id = request->action_id != NULL ? request->action_id : request->request_id;
    if (strlen(action_id) >= sizeof(command.request_text)) {
        return OD2_ERR_INVALID_SIZE;
    }
    (void)snprintf(command.request_text, sizeof(command.request_text), "%s", action_id);
    command.request_id = remember_request(request->request_id, session);
    if (command.request_id && od2_exchange_command(&command))
        return OD2_OK;
    forget_request(command.request_id);
    /* 停止不依赖无线回执容量；过载只表示没有可靠关联回执，仍尝试独立停止槽。 */
    if (od2_command_is_stop(&command)) {
        command.request_id = 0U;
        if (od2_exchange_command(&command))
            return OD2_ERR_NOT_FINISHED;
    }
    return OD2_ERR_NO_MEM;
}

static void schedule_legacy_state(void)
{
    followup_state_ = true;
}

static bool dispatch_legacy(const desk_ble_message_t *message)
{
    static const od2_ble_legacy_io_t io = {
        .submit          = submit_direct_command,
        .reply           = send_command_response,
        .request_state   = schedule_legacy_state,
        .keyboard_max_mm = od2_exchange_keyboard_max_mm,
    };
    return od2_ble_legacy_dispatch(message, &io);
}

/** @brief 发送已保存的受理结果，完成之前保持对应事务槽。 */
static bool result_callback(const od2_command_result_t *result)
{
    const pending_request_t *request = find_pending(result->request_id);
    if (!request || request->session != od2_ble_session_generation())
        return false;
    const char *error_code = result->error == OD2_OK ? "" : od2_status_name(result->error);
    if (result->error != OD2_OK && result->os_error == OD2_ERROR_HOMING_IN_PROGRESS)
        error_code = "HOMING_IN_PROGRESS";
    else if (result->error != OD2_OK && result->os_error == OD2_ERROR_COMMAND_ID_CONFLICT)
        error_code = "COMMAND_ID_CONFLICT";
    const response_view_t reply = { .request_id = request->request_id,
                                    .result     = result->error == OD2_OK ? 1U : 3U,
                                    .error_code = error_code };
    return send_response_to_session(&reply, request->session) == OD2_OK;
}

/* 将已受理动作的终态失败关联回原 BLE 请求。 */
static bool operation_outcome_callback(const od2_operation_outcome_t *outcome)
{
    const pending_request_t *request = find_pending(outcome->request_id);
    if (!request || request->session != od2_ble_session_generation() || outcome->outcome == OD2_COMMAND_OUTCOME_NONE)
        return false;
    const char *request_id     = request->request_id;
    char        related_id[65] = { 0 };
    size_t      action_length  = 0U;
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
    (void)snprintf(
        detail, sizeof(detail), "command=%u;outcome=%u;os_error=0x%08lx;esp_err=%s", (unsigned)outcome->command_type,
        (unsigned)outcome->outcome, (unsigned long)outcome->os_error, od2_status_name(outcome->error));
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
        .kind             = DESK_BLE_MESSAGE_EVENT,
        .message_id       = next_message_id(),
        .sent_at_ms       = (uint64_t)(osal_now_us() / 1000),
        .event_code       = { (const uint8_t *)event_code, strlen(event_code) },
        .event_detail     = { (const uint8_t *)detail,     strlen(detail)     },
        .event_request_id = { (const uint8_t *)related_id, strlen(related_id) },
    };
    if (send_message_control(&message, false, request->session) != OD2_OK)
        return false;
    APP_LOGW(TAG, "Operation outcome event code=%s request_id=%s", event_code, related_id);
    /* 终态事件后立即补发状态，adapter 无需等待 500 ms 周期上报。 */
    followup_state_ = true;
    return true;
}

/* 组件故障通过 DeviceEvent 上报 OS。 */
static void fault_callback(const od2_component_fault_event_t *fault)
{
    char detail[96];
    (void)snprintf(
        detail, sizeof(detail), "component=%u;code=0x%08lx;esp_err=%s", (unsigned)fault->component,
        (unsigned long)fault->os_error, od2_status_name(fault->esp_error));
    const desk_ble_message_t message = {
        .kind         = DESK_BLE_MESSAGE_EVENT,
        .message_id   = next_message_id(),
        .sent_at_ms   = (uint64_t)(osal_now_us() / 1000),
        .event_code   = { (const uint8_t *)"OD2_COMPONENT_INIT_FAILED", 25U            },
        .event_detail = { (const uint8_t *)detail,                      strlen(detail) },
    };
    (void)send_message(&message);
}

/* 消费一个完整分片并处理重组完成后的消息。 */
static void process_frame(const direct_frame_item_t *item)
{
    if (item == NULL || item->session != od2_ble_session_generation()) {
        return;
    }
    if (reassembly_session_ != item->session) {
        desk_ble_reassembly_reset(&reassembly_);
        reassembly_session_ = item->session;
    }
    desk_ble_frame_t frame = { 0 };
    if (!desk_ble_frame_decode(item->bytes, item->length, &frame)) {
        return;
    }
    const desk_ble_reassembly_result_t result = desk_ble_reassembly_accept(
        &reassembly_, &(desk_ble_reassembly_input_t){
                          .frame  = &frame,
                          .now_ms = (uint64_t)(osal_now_us() / 1000),
                      });
    if (result != DESK_BLE_REASSEMBLY_COMPLETE) {
        return;
    }
    desk_ble_message_t message = { 0 };
    if (!desk_ble_message_decode(reassembly_.bytes, reassembly_.size, &message)) {
        desk_ble_reassembly_reset(&reassembly_);
        return;
    }
    const od2_ble_unpair_phase_t unpair_phase = od2_ble_unpair_phase(NULL);
    // 维护阶段只消费并丢弃完整入站帧，不再等待或应用旧 ACK。
    if (unpair_phase != OD2_BLE_UNPAIR_IDLE) {
        desk_ble_reassembly_reset(&reassembly_);
        return;
    }
    if (message.kind == DESK_BLE_MESSAGE_GET_STATE) {
        char         request_id[65] = { 0 };
        const size_t size =
            message.request_id.size < sizeof(request_id) - 1U ? message.request_id.size : sizeof(request_id) - 1U;
        if (message.request_id.data != NULL) {
            memcpy(request_id, message.request_id.data, size);
        }
        send_command_response(request_id, 1U, "");
        followup_state_ = true;
        followup_full_  = true;
    } else if (message.kind == DESK_BLE_MESSAGE_COMMAND) {
        (void)dispatch_legacy(&message);
    } else if (
        message.kind >= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN &&
        message.kind <= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) {
        if (od2_ble_jobs_submit(&message, item->session)) {
            /* 解码字段借用重组区，收到后台完成通知之前禁止复用。 */
            rx_leased_ = true;
            return;
        }
        char         request_id[65] = { 0 };
        const size_t n =
            message.request_id.size < sizeof(request_id) - 1U ? message.request_id.size : sizeof(request_id) - 1U;
        if (n && message.request_id.data != NULL) {
            memcpy(request_id, message.request_id.data, n);
        }
        send_command_response(request_id, 3U, "OD2_ERR_INVALID_STATE");
    }
    desk_ble_reassembly_reset(&reassembly_);
}

/** 回收后台回复并释放借用区；仅向原连接回复，已提交的镜像仍按原策略重启。 */
static void take_ota_reply(void)
{
    od2_ble_ota_reply_t reply;
    if (!od2_ble_jobs_take(&reply)) {
        return;
    }
    rx_leased_ = false;
    desk_ble_reassembly_reset(&reassembly_);
    bool queued = false;
    if (reply.session == od2_ble_session_generation()) {
        const response_view_t response = { .request_id = reply.request_id,
                                           .result     = reply.result,
                                           .error_code = reply.error == OD2_OK ? "" : od2_status_name(reply.error) };
        queued                         = send_response_to_session(&response, reply.session) == OD2_OK;
    }
    if (reply.restart) {
        restart_.waiting_tx = queued;
        restart_.armed      = !queued;
        restart_.due        = (uint32_t)(osal_now_us() / 1000) + 500U;
    }
}

/** @brief FINISH 已切换分区才会启用此计时；停止取消应用级重启请求，不回滚 SDK 写入。 */
static void tick_restart(uint32_t now_ms)
{
    if (started_ && restart_.armed && (int32_t)(now_ms - restart_.due) >= 0) {
        restart_.armed = false;
        platform_restart();
    }
}

/** @brief 先发送有保留的受理/终态；故障和状态通知独立，不占事务容量。 */
static void poll_notice(void)
{
    prune_pending_requests(od2_ble_session_generation());
    od2_notice_t   notice;
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    if ((!receipt_retry_pending_ || (int32_t)(now_ms - receipt_retry_ms_) >= 0) && od2_exchange_peek_receipt(&notice)) {
        receipt_retry_pending_ = false;
        const bool     result  = notice.kind == OD2_NOTICE_RESULT;
        const uint32_t id      = result ? notice.data.result.request_id : notice.data.outcome.request_id;
        if (!find_pending(id)) {
            od2_exchange_drop_receipt(id);
            return;
        }
        const bool queued =
            result ? result_callback(&notice.data.result) : operation_outcome_callback(&notice.data.outcome);
        if (queued) {
            after_receipt_.id    = id;
            after_receipt_.kind  = notice.kind;
            after_receipt_.final = !result || !notice.data.result.terminal_expected;
        } else {
            receipt_retry_pending_ = true;
            receipt_retry_ms_      = now_ms + BLE_RECEIPT_RETRY_MS;
        }
        return;
    }
    if (!od2_exchange_take_notice(&notice))
        return;
    switch (notice.kind) {
    case OD2_NOTICE_STATE:
        send_state(false);
        break;
    case OD2_NOTICE_FAULT:
        fault_callback(&notice.data.fault);
        break;
    default:
        break; /* 可靠回执只能从 peek 路径领取。 */
    }
}

static uint8_t  phase_;
static uint32_t resource_logged_ms_;

/** @brief 到期时取状态请求；短时无发送资源时保留已明确请求的全量。 */
static void poll_state(void)
{
    if (!od2_ble_can_notify())
        return;
    osal_critical_enter(&meta_lock_);
    const bool requested = state_send_pending_;
    state_send_pending_  = false;
    osal_critical_exit(&meta_lock_);
    if (requested && !od2_ble_can_queue_state()) {
        od2_ble_protocol_request_state();
        return;
    }
    send_state(requested);
}

/** @brief 一轮最多接收一帧、消费一个通知并尝试一次发送；在途期间不覆盖正文。 */
void od2_ble_protocol_step(uint32_t now_ms)
{
    if (!started_)
        return;
    tick_restart(now_ms);
    if (restart_.armed)
        return;
    od2_ble_mtu_poll(now_ms);
    if (now_ms - resource_logged_ms_ >= 30000U) {
        resource_logged_ms_ = now_ms;
        od2_ble_log_host_resources();
    }
    if (!od2_ble_tx_busy()) {
        if (!rx_leased_)
            tick_unpair(now_ms);
        if (!od2_ble_tx_busy() && followup_state_) {
            if (followup_full_)
                od2_ble_protocol_request_state();
            followup_state_ = false;
            followup_full_  = false;
            poll_state();
        }
        // 保留每轮 RX → 通知 → 状态的原仲裁；跨度多轮的发送从上次相位续接。
        for (unsigned i = 0; i < 3U && !od2_ble_tx_busy() && !restart_.armed; ++i) {
            const unsigned phase = phase_;
            phase_               = (phase_ + 1U) % 3U;
            if (phase == 0U) {
                if (rx_leased_)
                    take_ota_reply();
                else if (osal_queue_receive(rx_queue_, &task_frame_, 0U))
                    process_frame(&task_frame_);
            } else if (phase == 1U)
                poll_notice();
            else
                poll_state();
        }
    }
    const od2_tx_result_t result = od2_ble_tx_step((uint32_t)(osal_now_us() / 1000));
    finish_tx(result, (uint32_t)(osal_now_us() / 1000));
}

od2_status_t od2_ble_protocol_start(void)
{
    if (started_) {
        return OD2_OK;
    }
    // 不继承上一次启动的解绑请求号或维护阶段。
    unpair_request_id_[0]      = '\0';
    unpair_due_ms_             = 0U;
    unpair_generation_         = 0U;
    advertising_resume_ms_     = 0U;
    advertising_delay_started_ = false;
    cJSON_Delete(last_state_json_);
    last_state_json_     = NULL;
    last_full_state_seq_ = 0U;
    last_full_state_ms_  = 0U;
    last_delta_eval_ms_  = 0U;
    state_send_pending_  = false;
    rx_queue_            = osal_queue_create_static(
        BLE_RX_QUEUE_LENGTH, sizeof(direct_frame_item_t), rx_queue_storage_, &rx_queue_control_);
    if (rx_queue_ == NULL) {
        return OD2_ERR_NO_MEM;
    }
    reassembly_ = (desk_ble_reassembly_t){
        .bytes    = reassembly_buffer_,
        .capacity = sizeof(reassembly_buffer_),
    };
    od2_ble_tx_reset();
    memset(pending_, 0, sizeof(pending_));
    memset(&after_receipt_, 0, sizeof(after_receipt_));
    receipt_retry_pending_ = false;
    receipt_retry_ms_      = (uint32_t)(osal_now_us() / 1000);
    memset(&after_tx_, 0, sizeof(after_tx_));
    memset(&restart_, 0, sizeof(restart_));
    followup_state_ = followup_full_ = false;
    phase_                           = 0;
    resource_logged_ms_              = 0;
    uint8_t mac[6]                   = { 0 };
    (void)platform_bt_address(mac);
    (void)snprintf(
        device_id_, sizeof(device_id_), "liber_od2_%02X%02X%02X%02X%02X%02X", (unsigned)mac[0], (unsigned)mac[1],
        (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    (void)snprintf(boot_id_, sizeof(boot_id_), "%016llx", (unsigned long long)platform_boot_nonce());
    if (!od2_ble_jobs_start()) {
        osal_queue_delete(rx_queue_);
        rx_queue_ = NULL;

        return OD2_ERR_INVALID_STATE;
    }
    rx_leased_ = false;
    od2_exchange_open(OD2_ENDPOINT_DIRECT, true);
    started_ = true;
    if (!od2_access_work_enable(OD2_ACCESS_DIRECT)) {
        started_ = false;
        osal_queue_delete(rx_queue_);
        rx_queue_ = NULL;

        od2_exchange_open(OD2_ENDPOINT_DIRECT, false);
        od2_ble_jobs_stop();
        return OD2_ERR_NO_MEM;
    }
    return OD2_OK;
}

void od2_ble_protocol_stop(void)
{
    if (!started_) {
        return;
    }
    osal_critical_enter(&meta_lock_);
    started_ = false;
    osal_critical_exit(&meta_lock_);
    od2_access_work_disable(OD2_ACCESS_DIRECT);
    /* 等待协议步骤退出以及 Host 的已准入入队写结束，才可以回收静态队列。 */
    for (;;) {
        osal_critical_enter(&meta_lock_);
        const bool no_producer = submit_active_ == 0U;
        osal_critical_exit(&meta_lock_);
        if (no_producer) {
            break;
        }
        osal_delay_ticks(1);
    }
    od2_ble_jobs_stop();
    rx_leased_          = false;
    state_send_pending_ = false;
    od2_ble_tx_reset();
    cJSON_Delete(after_tx_.snapshot);
    after_tx_.snapshot = NULL;
    restart_.armed = restart_.waiting_tx = false;
    cJSON_Delete(last_state_json_);
    last_state_json_     = NULL;
    last_full_state_seq_ = 0U;
    last_full_state_ms_  = 0U;
    last_delta_eval_ms_  = 0U;
    od2_exchange_open(OD2_ENDPOINT_DIRECT, false);
    memset(pending_, 0, sizeof(pending_));
    memset(&after_receipt_, 0, sizeof(after_receipt_));
    osal_queue_delete(rx_queue_);
    rx_queue_ = NULL;
}

od2_status_t od2_ble_protocol_submit_frame(const uint8_t *frame, size_t length)
{
    if (!started_ || frame == NULL || length == 0U || length > BLE_FRAME_LIMIT) {
        return OD2_ERR_INVALID_ARG;
    }
    /* 排空阶段接收但不处理旧 ACK，兼容仍回复旧协议的 adapter；其他维护阶段直接拒绝。 */
    const od2_ble_unpair_phase_t phase = od2_ble_unpair_phase(NULL);
    if (phase != OD2_BLE_UNPAIR_IDLE && phase != OD2_BLE_UNPAIR_DRAINING) {
        return OD2_ERR_INVALID_STATE;
    }
    /* NimBLE Host 串行调用 GATT 回调，固定暂存不会跨请求并发。 */
    osal_critical_enter(&meta_lock_);
    if (!started_) {
        osal_critical_exit(&meta_lock_);
        return OD2_ERR_INVALID_STATE;
    }
    ++submit_active_;
    osal_critical_exit(&meta_lock_);
    submit_frame_.session = od2_ble_session_generation();
    submit_frame_.length  = length;
    memcpy(submit_frame_.bytes, frame, length);
    const bool accepted = osal_queue_send(rx_queue_, &submit_frame_, 0U);
    osal_critical_enter(&meta_lock_);
    --submit_active_;
    osal_critical_exit(&meta_lock_);
    if (accepted)
        od2_access_work_kick(OD2_ACCESS_DIRECT);
    return accepted ? OD2_OK : OD2_ERR_NO_MEM;
}
