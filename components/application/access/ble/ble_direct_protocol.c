/**
 * @file ble_direct_protocol.c
 * @brief BLE 直连分片重组、Legacy 命令映射、状态和异步回执。
 */
#include "ble_access_internal.h"
#include "net_ble_unpair.h"
#include "osal_api.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_access_executor.h"
#include "app_events.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_product_limits.h"
#include "app_supervisor.h"
#include "ble_direct_legacy_command.h"
#include "ble_direct_state_codec.h"
#include "ble_direct_tx.h"
#include "ble_ota_jobs.h"
#include "cJSON.h"
#include "desk_ble_frame.h"
#include "desk_ble_identity.h"
#include "desk_ble_legacy.h"
#include "desk_ble_message.h"
#include "platform.h"
#include <stdatomic.h>

enum {
    BLE_FRAME_LIMIT                     = 509U,
    BLE_MESSAGE_LIMIT                   = 8192U,
    BLE_RX_QUEUE_LENGTH                 = 4U,
    BLE_PENDING_COUNT                   = APP_DIRECT_RECEIPT_COUNT,
    BLE_RECEIPT_RETRY_MS                = 100U,
    BLE_NOTIFY_RETRY_TIMEOUT_MS         = 100U,
    BLE_NOTIFY_RETRY_INTERVAL_MS        = 5U,
    BLE_FULL_STATE_PERIOD_MS            = 3000U,
    BLE_STATE_DELTA_DEBOUNCE_MS         = 200U,
    BLE_FULL_STATE_FRAGMENT_INTERVAL_MS = 100U,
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
    uint32_t trace_id;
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

static const char *const TAG = "ble_access_proto";
/** @brief GATT 生产者与快池消费的静态队列、帧资源及入场生命周期。 */
typedef struct direct_ingress_context {
    osal_queue_storage_t rx_queue_control;
    uint8_t              rx_queue_storage[BLE_RX_QUEUE_LENGTH * sizeof(direct_frame_item_t)];
    osal_queue_handle_t  rx_queue;
    direct_frame_item_t  task_frame;
    direct_frame_item_t  submit_frame;
    unsigned             submit_active;
    atomic_bool          started;
} direct_ingress_context_t;

static direct_ingress_context_t direct_ingress_;
/** @brief Direct 单写 RX 重组与借用缓冲，保持原 OTA 租借寿命。 */
typedef struct direct_receive_context {
    desk_ble_reassembly_t reassembly;
    uint8_t               reassembly_buffer[BLE_MESSAGE_LIMIT];
    uint8_t               legacy_buffer[BLE_MESSAGE_LIMIT];
    uint32_t              reassembly_session;
    bool                  rx_leased;
} direct_receive_context_t;

static direct_receive_context_t direct_receive_;
/** @brief Direct 关联元数据、固定身份及原 meta lock；锁范围不扩大。 */
typedef struct direct_metadata_context {
    uint64_t        message_id;
    osal_critical_t meta_lock;
    char            device_id[65];
    char            boot_id[17];
    bool            state_send_pending;
} direct_metadata_context_t;

static direct_metadata_context_t direct_metadata_ = {
    .meta_lock = OSAL_CRITICAL_INITIALIZER,
};
typedef struct direct_state_after_tx {
    cJSON   *snapshot;
    uint64_t seq;
    uint32_t sampled_ms, unpair_generation;
    bool     full, unpair;
} direct_state_after_tx_t;

typedef struct direct_state_restart {
    uint32_t due;
    bool     waiting_tx, armed;
} direct_state_restart_t;

/** @brief Direct 单写的状态投影/TX 续接、重启事务与推进位置；11 成员避免新增第三层嵌套。 */
typedef struct direct_state_context {
    uint64_t state_sequence;
    uint64_t last_full_state_seq;
    cJSON   *last_state_json;
    // Direct 所有者独占：状态基线和解绑结果仅在最后一片提交后推进。
    direct_state_after_tx_t after_tx;
    uint32_t                last_full_state_ms;
    uint32_t                last_delta_eval_ms;
    direct_state_restart_t  restart;
    uint32_t                resource_logged_ms;
    bool                    followup_state;
    bool                    followup_full;
    uint8_t                 phase;
} direct_state_context_t;

static direct_state_context_t direct_state_;
typedef struct direct_receipts_after_receipt {
    uint32_t          id;
    uint32_t          trace_id;
    app_notice_kind_t kind;
    bool              final;
} direct_receipts_after_receipt_t;

/** @brief Direct 单写请求槽、回执重试与 SDK 结算游标。 */
typedef struct direct_receipts_context {
    pending_request_t               pending[BLE_PENDING_COUNT];
    direct_receipts_after_receipt_t after_receipt;
    uint32_t                        next_request_token;
    uint32_t                        receipt_retry_ms;
    bool                            receipt_retry_pending;
} direct_receipts_context_t;

static direct_receipts_context_t direct_receipts_;
/** @brief 请求协议任务尽快发送一帧当前状态。 */
void ble_direct_protocol_request_state(void)
{
    osal_critical_enter(&direct_metadata_.meta_lock);
    direct_metadata_.state_send_pending = true;
    osal_critical_exit(&direct_metadata_.meta_lock);
}

/* 生成线程安全的 BLE 消息序号。 */
static uint64_t next_message_id(void)
{
    osal_critical_enter(&direct_metadata_.meta_lock);
    const uint64_t result = ++direct_metadata_.message_id;
    osal_critical_exit(&direct_metadata_.meta_lock);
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

app_status_t ble_direct_protocol_encode_identity(uint8_t *bytes, size_t capacity, size_t *length)
{
    if (bytes == NULL || length == NULL) {
        return APP_ERR_INVALID_ARG;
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
                                              .data   = (const uint8_t *)direct_metadata_.device_id,
                                              .length = strlen(direct_metadata_.device_id) };
    const protobuf_field_t model_field    = { .number = 4U,
                                              .data   = (const uint8_t *)DESK_BLE_IDENTITY_EXPECTED_MODEL,
                                              .length = sizeof(DESK_BLE_IDENTITY_EXPECTED_MODEL) - 1U };
    const protobuf_field_t version_field  = { .number = 5U,
                                              .data   = (const uint8_t *)version,
                                              .length = strlen(version) };
    const protobuf_field_t hardware_field = { .number = 6U,
                                              .data   = (const uint8_t *)DESK_BLE_IDENTITY_HARDWARE_REVISION,
                                              .length = sizeof(DESK_BLE_IDENTITY_HARDWARE_REVISION) - 1U };
    const protobuf_field_t boot_field     = { .number = 8U,
                                              .data   = (const uint8_t *)direct_metadata_.boot_id,
                                              .length = strlen(direct_metadata_.boot_id) };
    bool                   ok             = write_varint(&writer, (1U << 3U) | 0U) && write_varint(&writer, 1U) &&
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
    return ok ? APP_OK : APP_ERR_INVALID_SIZE;
}

/** @brief 接入所有者独占关联记录；旧连接不能消费新连接的回执。 */
static void prune_pending_requests(uint32_t session)
{
    for (size_t i = 0; i < BLE_PENDING_COUNT; ++i) {
        if (direct_receipts_.pending[i].used && direct_receipts_.pending[i].session != session) {
            (void)app_exchange_drop_receipt(direct_receipts_.pending[i].token, direct_receipts_.pending[i].trace_id);
            direct_receipts_.pending[i].used = false;
        }
    }
}

/** @brief 使用本机代次编号而不是字符串哈希，无活动槽覆盖。 */
static uint32_t remember_request(const char *request_id, uint32_t session)
{
    prune_pending_requests(session);
    for (size_t i = 0; i < BLE_PENDING_COUNT; ++i) {
        if (!direct_receipts_.pending[i].used) {
            /* 32位回绕时仍不得重复活动本机编号；最多跳过已有固定槽。 */
            bool collision;
            do {
                if (++direct_receipts_.next_request_token == 0U)
                    ++direct_receipts_.next_request_token;
                collision = false;
                for (size_t j = 0U; j < BLE_PENDING_COUNT; ++j) {
                    if (direct_receipts_.pending[j].used &&
                        direct_receipts_.pending[j].token == direct_receipts_.next_request_token) {
                        collision = true;
                        break;
                    }
                }
            } while (collision);
            direct_receipts_.pending[i] =
                (pending_request_t){ .used = true, .token = direct_receipts_.next_request_token, .session = session };
            (void)snprintf(
                direct_receipts_.pending[i].request_id, sizeof(direct_receipts_.pending[i].request_id), "%s",
                request_id);
            return direct_receipts_.next_request_token;
        }
    }
    return 0U;
}

static pending_request_t *find_pending(uint32_t token)
{
    if (token)
        for (size_t i = 0; i < BLE_PENDING_COUNT; ++i)
            if (direct_receipts_.pending[i].used && direct_receipts_.pending[i].token == token)
                return &direct_receipts_.pending[i];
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
static void finish_receipt_tx(app_tx_result_t result, uint32_t now_ms)
{
    if (!direct_receipts_.after_receipt.id || result == APP_TX_WAIT)
        return;
    if (result == APP_TX_DONE) {
        (void)app_exchange_finish_receipt(
            direct_receipts_.after_receipt.id, direct_receipts_.after_receipt.trace_id,
            direct_receipts_.after_receipt.kind);
        const pending_request_t *pending = find_pending(direct_receipts_.after_receipt.id);
        if (direct_receipts_.after_receipt.final && pending &&
            pending->trace_id == direct_receipts_.after_receipt.trace_id)
            forget_request(direct_receipts_.after_receipt.id);
        direct_receipts_.receipt_retry_pending = false;
        direct_receipts_.receipt_retry_ms      = now_ms;
    } else {
        direct_receipts_.receipt_retry_pending = true;
        direct_receipts_.receipt_retry_ms      = now_ms + BLE_RECEIPT_RETRY_MS;
    }
    memset(&direct_receipts_.after_receipt, 0, sizeof(direct_receipts_.after_receipt));
}

/* 解绑通知复用统一编码与分片发送路径。 */
static app_status_t send_message(const desk_ble_message_t *message);
/* 解绑通知允许在维护阶段发送，其他通知由该入口统一阻断。 */
static app_status_t
send_message_control(const desk_ble_message_t *message, bool allow_during_unpair, uint32_t generation);

/* 协议层只负责编码一次通知；不拥有解绑阶段、截止时刻或 Host 资源。 */
static void tick_unpair(uint32_t now_ms)
{
    const net_ble_unpair_work_t work = net_ble_unpair_poll(now_ms);
    if (work.started)
        ble_ota_jobs_abort();
    if (!work.send_notice)
        return;
    char request_id[48];
    (void)snprintf(
        request_id, sizeof(request_id), "unpair-%lu-%llu", (unsigned long)work.generation,
        (unsigned long long)next_message_id());
    const desk_ble_message_t message = {
        .kind             = DESK_BLE_MESSAGE_EVENT,
        .message_id       = next_message_id(),
        .sent_at_ms       = (uint64_t)(osal_now_us() / 1000),
        .event_code       = { (const uint8_t *)"BLE_UNPAIR_REQUEST", sizeof("BLE_UNPAIR_REQUEST") - 1U },
        .event_request_id = { (const uint8_t *)request_id,           strlen(request_id)                },
    };
    if (send_message_control(&message, true, work.notice_session) != APP_OK) {
        net_ble_unpair_notice_result(work.generation, false, now_ms);
    } else {
        direct_state_.after_tx.unpair            = true;
        direct_state_.after_tx.unpair_generation = work.generation;
    }
}

/* 编码并发送一条 DeskMessage。 */
static app_status_t send_message(const desk_ble_message_t *message)
{
    return send_message_control(message, false, net_ble_session_generation());
}

/* 统一控制维护期间的新发送，仅允许本轮解绑通知进入发送队列。 */
static app_status_t
send_message_control(const desk_ble_message_t *message, bool allow_during_unpair, uint32_t generation)
{
    if (!allow_during_unpair && net_ble_unpair_phase(NULL) != NET_BLE_UNPAIR_IDLE) {
        return APP_ERR_INVALID_STATE;
    }
    return ble_direct_tx_begin(message, generation, (uint32_t)(osal_now_us() / 1000));
}

/** @brief 消费最后分片的 SDK 结果；不能在仅编码或入槽后提前确认镜像、基线或解绑。 */
static void finish_tx(app_tx_result_t result, uint32_t now_ms)
{
    if (result == APP_TX_WAIT)
        return;
    finish_receipt_tx(result, now_ms);
    if (direct_state_.after_tx.snapshot != NULL) {
        if (result == APP_TX_DONE) {
            cJSON_Delete(direct_state_.last_state_json);
            direct_state_.last_state_json    = direct_state_.after_tx.snapshot;
            direct_state_.last_delta_eval_ms = direct_state_.after_tx.sampled_ms;
            if (direct_state_.after_tx.full) {
                direct_state_.last_full_state_ms  = direct_state_.after_tx.sampled_ms;
                direct_state_.last_full_state_seq = direct_state_.after_tx.seq;
            }
            (void)ble_ota_jobs_confirm();
        } else {
            cJSON_Delete(direct_state_.after_tx.snapshot);
            // 半条消息不构成对端基线；下一次用全量修复，不合成已经送达的状态。
            ble_direct_protocol_request_state();
        }
        direct_state_.after_tx.snapshot = NULL;
    }
    if (direct_state_.after_tx.unpair) {
        net_ble_unpair_notice_result(direct_state_.after_tx.unpair_generation, result == APP_TX_DONE, now_ms);
        direct_state_.after_tx.unpair = false;
    }
    if (direct_state_.restart.waiting_tx) {
        direct_state_.restart.waiting_tx = false;
        direct_state_.restart.armed      = true;
        direct_state_.restart.due        = now_ms + 500U;
    }
}

/* 发送命令回执。 */
typedef struct response_view {
    const char *request_id, *error_code;
    uint32_t    result;
} response_view_t;
static app_status_t send_response_to_session(const response_view_t *reply, uint32_t generation)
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
           .state_seq  = direct_state_.state_sequence,
           .result     = result,
           .error_code = { (const uint8_t *)safe_error, strlen(safe_error) },
    };
    return send_message_control(&message, false, generation);
}

static void send_command_response(const char *request_id, uint32_t result, const char *error_code)
{
    const response_view_t reply = { .request_id = request_id, .result = result, .error_code = error_code };
    send_response_to_session(&reply, direct_receive_.reassembly_session);
}
/* 组装当前状态，按 3 秒全量和 200 ms 变化增量策略发送。 */
static void send_state(bool force_full)
{
    if (!net_ble_can_queue_state()) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    const bool     full   = force_full || direct_state_.last_state_json == NULL ||
                      now_ms - direct_state_.last_full_state_ms >= BLE_FULL_STATE_PERIOD_MS;
    if (!full && now_ms - direct_state_.last_delta_eval_ms < BLE_STATE_DELTA_DEBOUNCE_MS) {
        return;
    }
    app_observation_t observation = { 0 };
    (void)app_exchange_read_view(&observation);
    app_system_snapshot_t system = { 0 };
    (void)app_supervisor_snapshot(&system);
    cJSON *root = ble_direct_state_build_json(&observation, &system);
    if (!root)
        return;
    desk_ble_message_t message = {
        .kind          = DESK_BLE_MESSAGE_STATE,
        .message_id    = next_message_id(),
        .sent_at_ms    = (uint64_t)(osal_now_us() / 1000),
        .device_id     = { (const uint8_t *)direct_metadata_.device_id, strlen(direct_metadata_.device_id) },
        .boot_id       = { (const uint8_t *)direct_metadata_.boot_id,   strlen(direct_metadata_.boot_id)   },
        .sampled_at_ms = (uint64_t)(osal_now_us() / 1000),
        .online        = true,
        .is_delta      = !full,
    };
    state_native_builder_t builder = {
        .current  = root,
        .previous = direct_state_.last_state_json,
        .message  = &message,
        .full     = full,
    };
    (void)ble_direct_state_fill_native(&builder);
    if (!full && !builder.changed) {
        direct_state_.last_delta_eval_ms = now_ms;
        cJSON_Delete(root);
        return;
    }
    desk_ble_legacy_output_t legacy = { .bytes    = direct_receive_.legacy_buffer,
                                        .capacity = sizeof(direct_receive_.legacy_buffer) };
    if (full && !desk_ble_legacy_encode(root, &legacy)) {
        APP_LOGE(TAG, "State LegacyObject encoding failed");
        cJSON_Delete(root);
        return;
    }
    message.state_seq = ++direct_state_.state_sequence;
    if (full) {
        message.legacy_object = (desk_ble_bytes_t){ direct_receive_.legacy_buffer, legacy.size };
    } else {
        message.base_state_seq = direct_state_.last_full_state_seq;
    }
    if (send_message(&message) == APP_OK) {
        // 候选树转交给完成处理；编码字节已独立存储。只保留一份，不需要重复分配。
        direct_state_.after_tx.snapshot   = root;
        direct_state_.after_tx.seq        = message.state_seq;
        direct_state_.after_tx.full       = full;
        direct_state_.after_tx.sampled_ms = now_ms;
        return;
    }
    cJSON_Delete(root);
}

/* 发布一条直接命令并保存回执关联。 */
static app_status_t submit_direct_command(const direct_command_request_t *request)
{
    if (request == NULL || request->request_id == NULL || request->request_id[0] == '\0') {
        return APP_ERR_INVALID_ARG;
    }
    const uint32_t session = net_ble_session_generation();
    if (session != direct_receive_.reassembly_session)
        return APP_ERR_INVALID_STATE;
    app_command_t command = {
        .type        = request->type,
        .source      = APP_SOURCE_BLE_DIRECT,
        .int_value   = request->int_value,
        .float_value = request->float_value,
        .bool_value  = request->bool_value,
        .request_id  = 0U,
    };
    const char *action_id = request->action_id != NULL ? request->action_id : request->request_id;
    if (strlen(action_id) >= sizeof(command.request_text)) {
        return APP_ERR_INVALID_SIZE;
    }
    (void)snprintf(command.request_text, sizeof(command.request_text), "%s", action_id);
    command.request_id = remember_request(request->request_id, session);
    if (command.request_id) {
        uint32_t trace_id = 0U;
        if (app_exchange_submit(&command, &trace_id) == APP_ADMISSION_QUEUED) {
            pending_request_t *pending = find_pending(command.request_id);
            if (pending) {
                pending->trace_id = trace_id;
                return APP_OK;
            }
            (void)app_exchange_drop_receipt(command.request_id, trace_id);
            return APP_ERR_NOT_FINISHED;
        }
        forget_request(command.request_id);
    } else {
        (void)app_exchange_note_token_exhausted(&command);
    }
    /* 停止不依赖无线回执容量；过载只表示没有可靠关联回执，仍尝试独立停止槽。 */
    if (app_command_is_stop(&command)) {
        command.request_id = 0U;
        if (app_exchange_command(&command))
            return APP_ERR_NOT_FINISHED;
    }
    return APP_ERR_NO_MEM;
}

static void schedule_legacy_state(void)
{
    direct_state_.followup_state = true;
}

static bool dispatch_legacy(const desk_ble_message_t *message)
{
    static const ble_direct_legacy_io_t io = {
        .submit          = submit_direct_command,
        .reply           = send_command_response,
        .request_state   = schedule_legacy_state,
        .keyboard_max_mm = app_exchange_keyboard_max_mm,
    };
    return ble_direct_legacy_dispatch(message, &io);
}

/** @brief 发送已保存的受理结果，完成之前保持对应事务槽。 */
static bool result_callback(const app_command_result_t *result)
{
    const pending_request_t *request = find_pending(result->request_id);
    if (!request || request->trace_id != result->trace_id || request->session != net_ble_session_generation())
        return false;
    const char *error_code = result->error == APP_OK ? "" : app_status_name(result->error);
    if (result->error != APP_OK && result->os_error == APP_ERROR_HOMING_IN_PROGRESS)
        error_code = "HOMING_IN_PROGRESS";
    else if (result->error != APP_OK && result->os_error == APP_ERROR_COMMAND_ID_CONFLICT)
        error_code = "COMMAND_ID_CONFLICT";
    const response_view_t reply = { .request_id = request->request_id,
                                    .result     = result->error == APP_OK ? 1U : 3U,
                                    .error_code = error_code };
    return send_response_to_session(&reply, request->session) == APP_OK;
}

/* 将已受理动作的终态失败关联回原 BLE 请求。 */
static bool operation_outcome_callback(const operation_outcome_t *outcome)
{
    const pending_request_t *request = find_pending(outcome->request_id);
    if (!request || request->trace_id != outcome->trace_id || request->session != net_ble_session_generation() ||
        outcome->outcome == APP_COMMAND_OUTCOME_NONE)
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
        (unsigned)outcome->outcome, (unsigned long)outcome->os_error, app_status_name(outcome->error));
    const char *event_code = "OD2_OPERATION_FAULTED";
    if (outcome->outcome == APP_COMMAND_OUTCOME_COMPLETED) {
        event_code = "OD2_OPERATION_COMPLETED";
    } else if (outcome->outcome == APP_COMMAND_OUTCOME_CANCELED_BY_STOP) {
        event_code = "OD2_OPERATION_CANCELED_BY_STOP";
    } else if (outcome->outcome == APP_COMMAND_OUTCOME_SUPERSEDED) {
        event_code = "OD2_OPERATION_SUPERSEDED";
    } else if (outcome->outcome == APP_COMMAND_OUTCOME_REJECTED) {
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
    if (send_message_control(&message, false, request->session) != APP_OK)
        return false;
    APP_LOGW(TAG, "Operation outcome event code=%s request_id=%s", event_code, related_id);
    /* 终态事件后立即补发状态，adapter 无需等待 500 ms 周期上报。 */
    direct_state_.followup_state = true;
    return true;
}

/* 组件故障通过 DeviceEvent 上报 OS。 */
static void fault_callback(const app_component_fault_event_t *fault)
{
    char detail[96];
    (void)snprintf(
        detail, sizeof(detail), "component=%u;code=0x%08lx;esp_err=%s", (unsigned)fault->component,
        (unsigned long)fault->os_error, app_status_name(fault->esp_error));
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
    if (item == NULL || item->session != net_ble_session_generation()) {
        return;
    }
    if (direct_receive_.reassembly_session != item->session) {
        desk_ble_reassembly_reset(&direct_receive_.reassembly);
        direct_receive_.reassembly_session = item->session;
    }
    desk_ble_frame_t frame = { 0 };
    if (!desk_ble_frame_decode(item->bytes, item->length, &frame)) {
        return;
    }
    const desk_ble_reassembly_result_t result = desk_ble_reassembly_accept(
        &direct_receive_.reassembly, &(desk_ble_reassembly_input_t){
                                         .frame  = &frame,
                                         .now_ms = (uint64_t)(osal_now_us() / 1000),
                                     });
    if (result != DESK_BLE_REASSEMBLY_COMPLETE) {
        return;
    }
    desk_ble_message_t message = { 0 };
    if (!desk_ble_message_decode(direct_receive_.reassembly.bytes, direct_receive_.reassembly.size, &message)) {
        desk_ble_reassembly_reset(&direct_receive_.reassembly);
        return;
    }
    const net_ble_unpair_phase_t unpair_phase = net_ble_unpair_phase(NULL);
    // 维护阶段只消费并丢弃完整入站帧，不再等待或应用旧 ACK。
    if (unpair_phase != NET_BLE_UNPAIR_IDLE) {
        desk_ble_reassembly_reset(&direct_receive_.reassembly);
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
        direct_state_.followup_state = true;
        direct_state_.followup_full  = true;
    } else if (message.kind == DESK_BLE_MESSAGE_COMMAND) {
        (void)dispatch_legacy(&message);
    } else if (
        message.kind >= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN &&
        message.kind <= DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) {
        if (ble_ota_jobs_submit(&message, item->session)) {
            /* 解码字段借用重组区，收到后台完成通知之前禁止复用。 */
            direct_receive_.rx_leased = true;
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
    desk_ble_reassembly_reset(&direct_receive_.reassembly);
}

/** 回收后台回复并释放借用区；仅向原连接回复，已提交的镜像仍按原策略重启。 */
static void take_ota_reply(void)
{
    ble_ota_reply_t reply;
    if (!ble_ota_jobs_take(&reply)) {
        return;
    }
    direct_receive_.rx_leased = false;
    desk_ble_reassembly_reset(&direct_receive_.reassembly);
    bool queued = false;
    if (reply.session == net_ble_session_generation()) {
        const response_view_t response = { .request_id = reply.request_id,
                                           .result     = reply.result,
                                           .error_code = reply.error == APP_OK ? "" : app_status_name(reply.error) };
        queued                         = send_response_to_session(&response, reply.session) == APP_OK;
    }
    if (reply.restart) {
        direct_state_.restart.waiting_tx = queued;
        direct_state_.restart.armed      = !queued;
        direct_state_.restart.due        = (uint32_t)(osal_now_us() / 1000) + 500U;
    }
}

/** @brief FINISH 已切换分区才会启用此计时；停止取消应用级重启请求，不回滚 SDK 写入。 */
static void tick_restart(uint32_t now_ms)
{
    if (direct_ingress_.started && direct_state_.restart.armed && (int32_t)(now_ms - direct_state_.restart.due) >= 0) {
        direct_state_.restart.armed = false;
        platform_restart();
    }
}

/** @brief 先发送有保留的受理/终态；故障和状态通知独立，不占事务容量。 */
static void poll_notice(void)
{
    prune_pending_requests(net_ble_session_generation());
    app_notice_t   notice;
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    if ((!direct_receipts_.receipt_retry_pending || (int32_t)(now_ms - direct_receipts_.receipt_retry_ms) >= 0) &&
        app_exchange_peek_receipt(&notice)) {
        direct_receipts_.receipt_retry_pending = false;
        const bool               result        = notice.kind == APP_NOTICE_RESULT;
        const uint32_t           id       = result ? notice.data.result.request_id : notice.data.outcome.request_id;
        const uint32_t           trace_id = result ? notice.data.result.trace_id : notice.data.outcome.trace_id;
        const pending_request_t *pending  = find_pending(id);
        if (!pending || pending->trace_id != trace_id) {
            (void)app_exchange_drop_receipt(id, trace_id);
            return;
        }
        const bool queued =
            result ? result_callback(&notice.data.result) : operation_outcome_callback(&notice.data.outcome);
        if (queued) {
            direct_receipts_.after_receipt.id       = id;
            direct_receipts_.after_receipt.trace_id = trace_id;
            direct_receipts_.after_receipt.kind     = notice.kind;
            direct_receipts_.after_receipt.final    = !result || !notice.data.result.terminal_expected;
        } else {
            direct_receipts_.receipt_retry_pending = true;
            direct_receipts_.receipt_retry_ms      = now_ms + BLE_RECEIPT_RETRY_MS;
        }
        return;
    }
    if (!app_exchange_take_notice(&notice))
        return;
    switch (notice.kind) {
    case APP_NOTICE_STATE:
        send_state(false);
        break;
    case APP_NOTICE_FAULT:
        fault_callback(&notice.data.fault);
        break;
    default:
        break; /* 可靠回执只能从 peek 路径领取。 */
    }
}

/** @brief 到期时取状态请求；短时无发送资源时保留已明确请求的全量。 */
static void poll_state(void)
{
    if (!net_ble_can_notify())
        return;
    osal_critical_enter(&direct_metadata_.meta_lock);
    const bool requested                = direct_metadata_.state_send_pending;
    direct_metadata_.state_send_pending = false;
    osal_critical_exit(&direct_metadata_.meta_lock);
    if (requested && !net_ble_can_queue_state()) {
        ble_direct_protocol_request_state();
        return;
    }
    send_state(requested);
}

/** @brief 一轮最多接收一帧、消费一个通知并尝试一次发送；在途期间不覆盖正文。 */
void ble_direct_protocol_step(uint32_t now_ms)
{
    if (!direct_ingress_.started)
        return;
    tick_restart(now_ms);
    if (direct_state_.restart.armed)
        return;
    net_ble_mtu_poll(now_ms);
    if (now_ms - direct_state_.resource_logged_ms >= 30000U) {
        direct_state_.resource_logged_ms = now_ms;
        net_ble_log_host_resources();
    }
    if (!ble_direct_tx_busy()) {
        if (!direct_receive_.rx_leased)
            tick_unpair(now_ms);
        if (!ble_direct_tx_busy() && direct_state_.followup_state) {
            if (direct_state_.followup_full)
                ble_direct_protocol_request_state();
            direct_state_.followup_state = false;
            direct_state_.followup_full  = false;
            poll_state();
        }
        // 保留每轮 RX → 通知 → 状态的原仲裁；跨度多轮的发送从上次相位续接。
        for (unsigned i = 0; i < 3U && !ble_direct_tx_busy() && !direct_state_.restart.armed; ++i) {
            const unsigned phase = direct_state_.phase;
            direct_state_.phase  = (direct_state_.phase + 1U) % 3U;
            if (phase == 0U) {
                if (direct_receive_.rx_leased)
                    take_ota_reply();
                else if (osal_queue_receive(direct_ingress_.rx_queue, &direct_ingress_.task_frame, 0U))
                    process_frame(&direct_ingress_.task_frame);
            } else if (phase == 1U)
                poll_notice();
            else
                poll_state();
        }
    }
    const app_tx_result_t result = ble_direct_tx_step((uint32_t)(osal_now_us() / 1000));
    finish_tx(result, (uint32_t)(osal_now_us() / 1000));
}

app_status_t ble_direct_protocol_start(void)
{
    if (direct_ingress_.started) {
        return APP_OK;
    }
    cJSON_Delete(direct_state_.last_state_json);
    direct_state_.last_state_json       = NULL;
    direct_state_.last_full_state_seq   = 0U;
    direct_state_.last_full_state_ms    = 0U;
    direct_state_.last_delta_eval_ms    = 0U;
    direct_metadata_.state_send_pending = false;
    direct_ingress_.rx_queue            = osal_queue_create_static(
        BLE_RX_QUEUE_LENGTH, sizeof(direct_frame_item_t), direct_ingress_.rx_queue_storage,
        &direct_ingress_.rx_queue_control);
    if (direct_ingress_.rx_queue == NULL) {
        return APP_ERR_NO_MEM;
    }
    direct_receive_.reassembly = (desk_ble_reassembly_t){
        .bytes    = direct_receive_.reassembly_buffer,
        .capacity = sizeof(direct_receive_.reassembly_buffer),
    };
    ble_direct_tx_reset();
    memset(direct_receipts_.pending, 0, sizeof(direct_receipts_.pending));
    memset(&direct_receipts_.after_receipt, 0, sizeof(direct_receipts_.after_receipt));
    direct_receipts_.receipt_retry_pending = false;
    direct_receipts_.receipt_retry_ms      = (uint32_t)(osal_now_us() / 1000);
    memset(&direct_state_.after_tx, 0, sizeof(direct_state_.after_tx));
    memset(&direct_state_.restart, 0, sizeof(direct_state_.restart));
    direct_state_.followup_state = direct_state_.followup_full = false;
    direct_state_.phase                                        = 0;
    direct_state_.resource_logged_ms                           = 0;
    uint8_t mac[6]                                             = { 0 };
    (void)platform_bt_address(mac);
    (void)snprintf(
        direct_metadata_.device_id, sizeof(direct_metadata_.device_id), DESK_BLE_IDENTITY_DEVICE_ID_FORMAT,
        (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    (void)snprintf(
        direct_metadata_.boot_id, sizeof(direct_metadata_.boot_id), "%016llx",
        (unsigned long long)platform_boot_nonce());
    if (!ble_ota_jobs_start()) {
        osal_queue_delete(direct_ingress_.rx_queue);
        direct_ingress_.rx_queue = NULL;

        return APP_ERR_INVALID_STATE;
    }
    direct_receive_.rx_leased = false;
    app_exchange_open(APP_ENDPOINT_DIRECT, true);
    direct_ingress_.started = true;
    if (!app_access_work_enable(APP_ACCESS_DIRECT)) {
        direct_ingress_.started = false;
        osal_queue_delete(direct_ingress_.rx_queue);
        direct_ingress_.rx_queue = NULL;

        app_exchange_open(APP_ENDPOINT_DIRECT, false);
        ble_ota_jobs_stop();
        return APP_ERR_NO_MEM;
    }
    return APP_OK;
}

void ble_direct_protocol_stop(void)
{
    if (!direct_ingress_.started) {
        return;
    }
    osal_critical_enter(&direct_metadata_.meta_lock);
    direct_ingress_.started = false;
    osal_critical_exit(&direct_metadata_.meta_lock);
    app_access_work_disable(APP_ACCESS_DIRECT);
    /* 等待协议步骤退出以及 Host 的已准入入队写结束，才可以回收静态队列。 */
    for (;;) {
        osal_critical_enter(&direct_metadata_.meta_lock);
        const bool no_producer = direct_ingress_.submit_active == 0U;
        osal_critical_exit(&direct_metadata_.meta_lock);
        if (no_producer) {
            break;
        }
        osal_delay_ticks(1);
    }
    ble_ota_jobs_stop();
    direct_receive_.rx_leased           = false;
    direct_metadata_.state_send_pending = false;
    ble_direct_tx_reset();
    cJSON_Delete(direct_state_.after_tx.snapshot);
    direct_state_.after_tx.snapshot = NULL;
    direct_state_.restart.armed = direct_state_.restart.waiting_tx = false;
    cJSON_Delete(direct_state_.last_state_json);
    direct_state_.last_state_json     = NULL;
    direct_state_.last_full_state_seq = 0U;
    direct_state_.last_full_state_ms  = 0U;
    direct_state_.last_delta_eval_ms  = 0U;
    app_exchange_open(APP_ENDPOINT_DIRECT, false);
    memset(direct_receipts_.pending, 0, sizeof(direct_receipts_.pending));
    memset(&direct_receipts_.after_receipt, 0, sizeof(direct_receipts_.after_receipt));
    osal_queue_delete(direct_ingress_.rx_queue);
    direct_ingress_.rx_queue = NULL;
}

app_status_t ble_direct_protocol_submit_frame(const uint8_t *frame, size_t length)
{
    if (!direct_ingress_.started || frame == NULL || length == 0U || length > BLE_FRAME_LIMIT) {
        return APP_ERR_INVALID_ARG;
    }
    /* 排空阶段接收但不处理旧 ACK，兼容仍回复旧协议的 adapter；其他维护阶段直接拒绝。 */
    const net_ble_unpair_phase_t phase = net_ble_unpair_phase(NULL);
    if (phase != NET_BLE_UNPAIR_IDLE && phase != NET_BLE_UNPAIR_DRAINING) {
        return APP_ERR_INVALID_STATE;
    }
    /* NimBLE Host 串行调用 GATT 回调，固定暂存不会跨请求并发。 */
    osal_critical_enter(&direct_metadata_.meta_lock);
    if (!direct_ingress_.started) {
        osal_critical_exit(&direct_metadata_.meta_lock);
        return APP_ERR_INVALID_STATE;
    }
    ++direct_ingress_.submit_active;
    osal_critical_exit(&direct_metadata_.meta_lock);
    direct_ingress_.submit_frame.session = net_ble_session_generation();
    direct_ingress_.submit_frame.length  = length;
    memcpy(direct_ingress_.submit_frame.bytes, frame, length);
    const bool accepted = osal_queue_send(direct_ingress_.rx_queue, &direct_ingress_.submit_frame, 0U);
    osal_critical_enter(&direct_metadata_.meta_lock);
    --direct_ingress_.submit_active;
    osal_critical_exit(&direct_metadata_.meta_lock);
    if (accepted)
        app_access_work_kick(APP_ACCESS_DIRECT);
    return accepted ? APP_OK : APP_ERR_NO_MEM;
}
