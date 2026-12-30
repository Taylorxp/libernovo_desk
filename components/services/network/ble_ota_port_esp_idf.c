/** @file ble_ota_port_esp_idf.c @brief BLE OTA 的 ESP-IDF OTA 分区与 PSA SHA-256 适配。 */
#include "ble_ota_port.h"

#include <string.h>

#include "esp_err.h"
#include "esp_ota_ops.h"
#include "psa/crypto.h"

#include "app_log.h"

static const char *const      TAG            = "ble_ota_port";
static esp_ota_handle_t       ota_handle_    = 0;
static const esp_partition_t *ota_partition_ = NULL;
static psa_hash_operation_t   sha256_;
static bool                   hash_active_    = false;
static bool                   ready_for_boot_ = false;

int ble_ota_port_prepare(uint32_t image_size)
{
    if (ota_handle_ != 0 || hash_active_) {
        return -1;
    }
    const esp_partition_t *partition = esp_ota_get_next_update_partition(NULL);
    if (partition == NULL || image_size == 0U || image_size > partition->size) {
        return -2;
    }
    ota_partition_  = partition;
    ready_for_boot_ = false;
    return 0;
}

int ble_ota_port_begin(uint32_t image_size)
{
    if (ota_partition_ == NULL || esp_ota_begin(ota_partition_, image_size, &ota_handle_) != ESP_OK) {
        ota_handle_     = 0;
        ota_partition_  = NULL;
        ready_for_boot_ = false;
        return -3;
    }
    sha256_ = psa_hash_operation_init();
    if (psa_crypto_init() != PSA_SUCCESS || psa_hash_setup(&sha256_, PSA_ALG_SHA_256) != PSA_SUCCESS) {
        (void)esp_ota_abort(ota_handle_);
        ota_handle_     = 0;
        ota_partition_  = NULL;
        ready_for_boot_ = false;
        return -4;
    }
    hash_active_ = true;
    return 0;
}

int ble_ota_port_write(const uint8_t *data, size_t size)
{
    if (ota_handle_ == 0 || !hash_active_ || data == NULL || size == 0U) {
        return -1;
    }
    if (esp_ota_write(ota_handle_, data, size) != ESP_OK || psa_hash_update(&sha256_, data, size) != PSA_SUCCESS) {
        return -2;
    }
    return 0;
}

int ble_ota_port_hash_finish(uint8_t out[32])
{
    size_t actual = 0U;
    if (!hash_active_ || out == NULL || psa_hash_finish(&sha256_, out, 32U, &actual) != PSA_SUCCESS || actual != 32U) {
        return -1;
    }
    hash_active_ = false;
    return 0;
}

int ble_ota_port_end(void)
{
    if (ota_handle_ == 0) {
        return -1;
    }
    const esp_err_t result = esp_ota_end(ota_handle_);
    ota_handle_            = 0;
    if (result != ESP_OK) {
        ota_partition_  = NULL;
        ready_for_boot_ = false;
        return -1;
    }
    ready_for_boot_ = true;
    return 0;
}

int ble_ota_port_set_boot(void)
{
    if (!ready_for_boot_ || ota_partition_ == NULL) {
        return -1;
    }
    const esp_err_t result = esp_ota_set_boot_partition(ota_partition_);
    ota_partition_         = NULL;
    ready_for_boot_        = false;
    return result == ESP_OK ? 0 : -1;
}

void ble_ota_port_abort(void)
{
    if (ota_handle_ != 0) {
        (void)esp_ota_abort(ota_handle_);
        ota_handle_ = 0;
    }
    if (hash_active_) {
        (void)psa_hash_abort(&sha256_);
        hash_active_ = false;
    }
    ota_partition_  = NULL;
    ready_for_boot_ = false;
}

int ble_ota_port_mark_valid(void)
{
    return esp_ota_mark_app_valid_cancel_rollback();
}

/** @copydoc ble_ota_port_pending_verify */
bool ble_ota_port_pending_verify(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        APP_LOGW(TAG, "Running image partition unavailable");
        return false;
    }
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    const esp_err_t      error = esp_ota_get_state_partition(running, &state);
    if (error == ESP_ERR_NOT_FOUND || error == ESP_ERR_NOT_SUPPORTED) {
        /* 首次烧录等路径可没有 OTA 状态记录，不作启动故障结论。 */
        APP_LOGD(TAG, "Running image OTA state unavailable: sdk_error=0x%x", (unsigned)error);
        return false;
    }
    if (error != ESP_OK) {
        APP_LOGW(TAG, "Running image OTA state query failed: sdk_error=0x%x", (unsigned)error);
        return false;
    }
    return state == ESP_OTA_IMG_PENDING_VERIFY;
}
