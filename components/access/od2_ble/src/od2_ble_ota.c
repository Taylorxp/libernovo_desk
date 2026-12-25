/**
 * @file od2_ble_ota.c
 * @brief BLE OTA 分块写入、SHA-256 校验、分区切换和镜像确认。
 */
#include "od2_ble_ota_internal.h"

#include <stdio.h>
#include <string.h>

#include "desk_ble_frame.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "nvs.h"
#include "od2_desk_service.h"
#include "od2_keyboard.h"
#include "psa/crypto.h"

typedef struct ota_state {
    bool                   active;
    bool                   hash_active;
    esp_ota_handle_t       handle;
    const esp_partition_t *partition;
    uint32_t               image_size;
    uint32_t               received;
    uint8_t                expected_sha256[32];
    psa_hash_operation_t   hash;
    char                   update_id[65];
    char                   image_version[65];
} ota_state_t;

static ota_state_t s_ota;

/* 检查桌面与小桌板均静止后才允许 OTA。 */
static bool motion_allows_ota(void)
{
    od2_desk_snapshot_t     desk     = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    return od2_desk_service_snapshot(&desk) && !desk.moving && od2_keyboard_snapshot(&keyboard) && !keyboard.moving;
}

/* 保存 OTA 事务元数据，供重启后诊断和镜像确认。 */
static void save_metadata(bool confirmed)
{
    nvs_handle_t handle = 0;
    if (nvs_open("od2_ota", NVS_READWRITE, &handle) == ESP_OK) {
        (void)nvs_set_u8(handle, "confirmed", confirmed ? 1U : 0U);
        (void)nvs_set_str(handle, "update_id", s_ota.update_id);
        (void)nvs_set_str(handle, "version", s_ota.image_version);
        (void)nvs_commit(handle);
        nvs_close(handle);
    }
}

esp_err_t od2_ble_ota_begin(const desk_ble_message_t *message, uint32_t *result)
{
    if (message == NULL || result == NULL || s_ota.active) {
        return ESP_ERR_INVALID_STATE;
    }
    if (message->component.size != 5U || memcmp(message->component.data, "esp32", 5U) != 0 ||
        message->image_sha256.size != sizeof(s_ota.expected_sha256) || !motion_allows_ota()) {
        *result = 3U;
        return ESP_ERR_INVALID_STATE;
    }
    const esp_partition_t *partition = esp_ota_get_next_update_partition(NULL);
    if (partition == NULL || message->image_size_bytes == 0U || message->image_size_bytes > partition->size) {
        return ESP_ERR_INVALID_SIZE;
    }
    memset(&s_ota, 0, sizeof(s_ota));
    s_ota.hash       = psa_hash_operation_init();
    s_ota.partition  = partition;
    s_ota.image_size = message->image_size_bytes;
    memcpy(s_ota.expected_sha256, message->image_sha256.data, sizeof(s_ota.expected_sha256));
    const size_t update_size =
        message->update_id.size < sizeof(s_ota.update_id) - 1U ? message->update_id.size : sizeof(s_ota.update_id) - 1U;
    memcpy(s_ota.update_id, message->update_id.data, update_size);
    const size_t version_size = message->image_version.size < sizeof(s_ota.image_version) - 1U
                                    ? message->image_version.size
                                    : sizeof(s_ota.image_version) - 1U;
    memcpy(s_ota.image_version, message->image_version.data, version_size);
    if (esp_ota_begin(partition, s_ota.image_size, &s_ota.handle) != ESP_OK || psa_crypto_init() != PSA_SUCCESS ||
        psa_hash_setup(&s_ota.hash, PSA_ALG_SHA_256) != PSA_SUCCESS) {
        od2_ble_ota_reset();
        return ESP_FAIL;
    }
    s_ota.hash_active = true;
    s_ota.active      = true;
    *result           = 1U;
    return ESP_OK;
}

esp_err_t od2_ble_ota_chunk(const desk_ble_message_t *message, uint32_t *result)
{
    if (message == NULL || result == NULL || !s_ota.active || message->chunk_offset != s_ota.received ||
        message->chunk_data.size == 0U || message->chunk_data.size > s_ota.image_size - s_ota.received) {
        return ESP_ERR_INVALID_ARG;
    }
    const size_t size = message->chunk_data.size;
    if (esp_ota_write(s_ota.handle, message->chunk_data.data, size) != ESP_OK ||
        psa_hash_update(&s_ota.hash, message->chunk_data.data, size) != PSA_SUCCESS) {
        od2_ble_ota_reset();
        return ESP_FAIL;
    }
    s_ota.received += (uint32_t)size;
    *result = 1U;
    return ESP_OK;
}

esp_err_t od2_ble_ota_finish(const desk_ble_message_t *message, uint32_t *result)
{
    (void)message;
    uint8_t actual_sha256[32];
    size_t  actual_size = 0U;
    if (result == NULL || !s_ota.active || s_ota.received != s_ota.image_size ||
        psa_hash_finish(&s_ota.hash, actual_sha256, sizeof(actual_sha256), &actual_size) != PSA_SUCCESS ||
        actual_size != sizeof(actual_sha256) ||
        memcmp(actual_sha256, s_ota.expected_sha256, sizeof(actual_sha256)) != 0) {
        od2_ble_ota_reset();
        return ESP_ERR_INVALID_CRC;
    }
    s_ota.hash_active = false;
    if (esp_ota_end(s_ota.handle) != ESP_OK) {
        od2_ble_ota_reset();
        return ESP_FAIL;
    }
    s_ota.handle = 0;
    save_metadata(false);
    if (esp_ota_set_boot_partition(s_ota.partition) != ESP_OK) {
        od2_ble_ota_reset();
        return ESP_FAIL;
    }
    s_ota.active = false;
    *result      = 1U;
    return ESP_OK;
}

void od2_ble_ota_reset(void)
{
    if (s_ota.handle != 0U) {
        (void)esp_ota_abort(s_ota.handle);
    }
    if (s_ota.hash_active) {
        (void)psa_hash_abort(&s_ota.hash);
    }
    memset(&s_ota, 0, sizeof(s_ota));
}

bool od2_ble_ota_active(void)
{
    return s_ota.active;
}

void od2_ble_ota_confirm_running(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t   state   = ESP_OTA_IMG_UNDEFINED;
    if (running != NULL && esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
            save_metadata(true);
        }
    }
}
