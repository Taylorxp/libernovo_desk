/**
 * @file ble_ota.c
 * @brief BLE OTA 分块写入、SHA-256 校验、分区切换和镜像确认。
 */
#include "ble_ota_internal.h"

#include <string.h>

#include "app_log.h"
#include "app_maintenance.h"
#include "app_supervisor.h"
#include "ble_ota_port.h"
#include "desk_ble_frame.h"
#include "storage_backend.h"

typedef struct ota_state {
    bool     active;
    bool     committed; /**< 已切换 boot，许可保留到重启或明确清理。 */
    uint32_t lease;
    uint32_t image_size;
    uint32_t received;
    uint8_t  expected_sha256[32];
    char     update_id[65];
    char     image_version[65];
} ota_state_t;

static const char *const TAG = "ble_ota";
static ota_state_t       ota_;

/** @brief 非阻塞等待 Control 发放许可，不能使用旧快照自行批准。 */
static app_status_t take_maintenance(void)
{
    if (ota_.lease == 0U)
        ota_.lease = app_maintenance_request();
    const app_maintenance_view_t view = app_maintenance_read();
    if (ota_.lease == 0U || ota_.lease != view.token)
        return APP_ERR_INVALID_STATE;
    if (view.phase == APP_MAINTENANCE_REQUESTED)
        return APP_ERR_NOT_FINISHED;
    return view.phase == APP_MAINTENANCE_GRANTED ? APP_OK : APP_ERR_INVALID_STATE;
}

/** @brief 每个 SDK 操作返回后及后台空闲时检查撤销；不强制中止正在执行的 SDK。 */
void ble_ota_poll(void)
{
    if (ota_.active && !app_maintenance_granted(ota_.lease))
        ble_ota_reset();
}

/**
 * @brief 记录元数据写入失败的阶段和原始错误，不改变 OTA SDK 执行结果。
 * @param confirmed true 为启动确认阶段，false 为待启动阶段。
 * @param stage 失败步骤。
 * @param error 存储返回值。
 */
static void report_metadata_error(bool confirmed, const char *stage, app_status_t error)
{
    if (error != APP_OK) {
        APP_LOGW(
            TAG, "OTA metadata %s failed at %s: error=0x%x", confirmed ? "confirm" : "pending", stage, (unsigned)error);
    }
}

/**
 * @brief 待启动时记录完整身份；新镜像确认时只更新标志，不从本次 RAM 恢复前代身份。
 * @param confirmed true 仅更新 confirmed；false 同时写当前请求的 update_id/version。
 * @note 保持历史键、类型、待启动写入顺序及尽力提交策略；元数据不是 SDK 启动分区事务。
 */
static void save_metadata(bool confirmed)
{
    storage_backend_session_t session = { 0 };
    const app_status_t        opened  = storage_backend_open(&session, "od2_ota", STORAGE_BACKEND_READ_WRITE);
    if (opened != APP_OK) {
        report_metadata_error(confirmed, "open", opened);
        return;
    }

    const app_status_t flag_error =
        storage_backend_set_u8(STORAGE_BACKEND_RECORD(&session, "confirmed"), confirmed ? 1U : 0U);
    report_metadata_error(confirmed, "confirmed", flag_error);
    if (!confirmed) {
        const app_status_t id_error =
            storage_backend_set_string(STORAGE_BACKEND_RECORD(&session, "update_id"), ota_.update_id);
        report_metadata_error(confirmed, "update_id", id_error);
        const app_status_t version_error =
            storage_backend_set_string(STORAGE_BACKEND_RECORD(&session, "version"), ota_.image_version);
        report_metadata_error(confirmed, "version", version_error);
    }
    const app_status_t commit_error = storage_backend_commit(&session);
    report_metadata_error(confirmed, "commit", commit_error);
    storage_backend_close(&session);
}

app_status_t ble_ota_begin(const desk_ble_message_t *message, uint32_t *result)
{
    if (message == NULL || result == NULL || ota_.active || ota_.committed) {
        return APP_ERR_INVALID_STATE;
    }
    if (message->component.size != 5U || memcmp(message->component.data, "esp32", 5U) != 0 ||
        message->image_sha256.size != sizeof(ota_.expected_sha256)) {
        *result = 3U;
        return APP_ERR_INVALID_STATE;
    }
    const app_status_t permit = take_maintenance();
    if (permit != APP_OK) {
        if (permit != APP_ERR_NOT_FINISHED)
            ble_ota_reset();
        *result = 3U;
        return permit;
    }
    if (ble_ota_port_prepare(message->image_size_bytes) != 0) {
        ble_ota_reset();
        return APP_ERR_INVALID_SIZE;
    }
    const uint32_t lease = ota_.lease;
    memset(&ota_, 0, sizeof(ota_));
    ota_.lease      = lease;
    ota_.image_size = message->image_size_bytes;
    memcpy(ota_.expected_sha256, message->image_sha256.data, sizeof(ota_.expected_sha256));
    const size_t update_size =
        message->update_id.size < sizeof(ota_.update_id) - 1U ? message->update_id.size : sizeof(ota_.update_id) - 1U;
    memcpy(ota_.update_id, message->update_id.data, update_size);
    const size_t version_size = message->image_version.size < sizeof(ota_.image_version) - 1U
                                    ? message->image_version.size
                                    : sizeof(ota_.image_version) - 1U;
    memcpy(ota_.image_version, message->image_version.data, version_size);
    if (!app_maintenance_granted(ota_.lease) || ble_ota_port_begin(ota_.image_size) != 0 ||
        !app_maintenance_granted(ota_.lease)) {
        ble_ota_reset();
        return APP_FAIL;
    }
    ota_.active = true;
    *result     = 1U;
    return APP_OK;
}

app_status_t ble_ota_chunk(const desk_ble_message_t *message, uint32_t *result)
{
    if (message == NULL || result == NULL || !ota_.active || message->chunk_offset != ota_.received ||
        message->chunk_data.size == 0U || message->chunk_data.size > ota_.image_size - ota_.received) {
        return APP_ERR_INVALID_ARG;
    }
    if (!app_maintenance_granted(ota_.lease)) {
        ble_ota_reset();
        return APP_ERR_INVALID_STATE;
    }
    const size_t size = message->chunk_data.size;
    if (ble_ota_port_write(message->chunk_data.data, size) != 0 || !app_maintenance_granted(ota_.lease)) {
        ble_ota_reset();
        return APP_FAIL;
    }
    ota_.received += (uint32_t)size;
    *result = 1U;
    return APP_OK;
}

app_status_t ble_ota_finish(const desk_ble_message_t *message, uint32_t *result)
{
    (void)message;
    if (ota_.committed)
        return APP_ERR_INVALID_STATE;
    uint8_t actual_sha256[32];
    if (!app_maintenance_granted(ota_.lease)) {
        ble_ota_reset();
        return APP_ERR_INVALID_STATE;
    }
    if (result == NULL || !ota_.active || ota_.received != ota_.image_size ||
        ble_ota_port_hash_finish(actual_sha256) != 0 ||
        memcmp(actual_sha256, ota_.expected_sha256, sizeof(actual_sha256)) != 0) {
        ble_ota_reset();
        return APP_ERR_INVALID_CRC;
    }
    if (!app_maintenance_granted(ota_.lease) || ble_ota_port_end() != 0 || !app_maintenance_granted(ota_.lease)) {
        ble_ota_reset();
        return APP_FAIL;
    }
    save_metadata(false);
    if (!app_maintenance_granted(ota_.lease) || ble_ota_port_set_boot() != 0) {
        ble_ota_reset();
        return APP_FAIL;
    }
    ota_.active    = false;
    ota_.committed = true;
    *result        = 1U;
    return APP_OK;
}

void ble_ota_reset(void)
{
    ble_ota_port_abort();
    app_maintenance_release(ota_.lease);
    memset(&ota_, 0, sizeof(ota_));
}

bool ble_ota_active(void)
{
    return ota_.lease != 0U && !ota_.committed;
}

/** @brief 所有路径统一检查本代启动许可及 SDK 待确认态；元数据异常不更改 SDK 确认结果。 */
void ble_ota_confirm_running(void)
{
    if (!app_supervisor_ota_boot_allowed() || !ble_ota_port_pending_verify()) {
        return;
    }
    const int error = ble_ota_port_mark_valid();
    if (error != 0) {
        APP_LOGE(TAG, "Running image confirmation failed: sdk_error=0x%x", (unsigned)error);
        return;
    }
    APP_LOGI(TAG, "Running image confirmed by OTA SDK");
    save_metadata(true);
}
