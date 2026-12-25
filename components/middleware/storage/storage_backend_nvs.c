/** @file storage_backend_nvs.c @brief B 会话/记录接口在 ESP-IDF 的后端；保留 OD2 原有错误值及 I/O 次序。 */
#include "nvs.h"
#include "nvs_flash.h"
#include "storage_backend.h"
_Static_assert(STORAGE_BACKEND_NOT_FOUND == ESP_ERR_NVS_NOT_FOUND, "OD2 missing record status changed");
_Static_assert(sizeof(nvs_handle_t) <= sizeof(uintptr_t), "storage handle does not fit");

static bool record_valid(const storage_backend_record_t *record)
{
    return record && record->session && record->session->opened && record->key_name;
}
od2_status_t storage_backend_start(void)
{
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* 与存量 OD2 相同：即使擦除失败也重试一次初始化，并返回该次结果。 */
        (void)nvs_flash_erase();
        result = nvs_flash_init();
    }
    return result;
}
od2_status_t
storage_backend_open(storage_backend_session_t *session, const char *namespace_name, storage_backend_access_t access)
{
    if (!session || session->opened || !namespace_name ||
        (access != STORAGE_BACKEND_READ_ONLY && access != STORAGE_BACKEND_READ_WRITE)) {
        return OD2_ERR_INVALID_ARG;
    }
    nvs_handle_t    handle;
    const esp_err_t result =
        nvs_open(namespace_name, access == STORAGE_BACKEND_READ_ONLY ? NVS_READONLY : NVS_READWRITE, &handle);
    if (result == ESP_OK) {
        session->opaque_handle = (uintptr_t)handle;
        session->opened        = true;
    }
    return result;
}
void storage_backend_close(storage_backend_session_t *session)
{
    if (session && session->opened) {
        nvs_close((nvs_handle_t)session->opaque_handle);
        *session = (storage_backend_session_t){ 0 };
    }
}
od2_status_t storage_backend_commit(const storage_backend_session_t *session)
{
    if (!session || !session->opened) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_commit((nvs_handle_t)session->opaque_handle);
}

od2_status_t storage_backend_get_blob_into(const storage_backend_record_t *record, void *data, size_t *size_bytes)
{
    if (!record_valid(record) || !data || !size_bytes) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_get_blob((nvs_handle_t)record->session->opaque_handle, record->key_name, data, size_bytes);
}

od2_status_t storage_backend_set_blob(const storage_backend_record_t *record, const void *data, size_t size_bytes)
{
    if (!record_valid(record) || !data) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_set_blob((nvs_handle_t)record->session->opaque_handle, record->key_name, data, size_bytes);
}

od2_status_t storage_backend_get_u8(const storage_backend_record_t *record, uint8_t *value)
{
    if (!record_valid(record) || !value) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_get_u8((nvs_handle_t)record->session->opaque_handle, record->key_name, value);
}

od2_status_t storage_backend_set_u8(const storage_backend_record_t *record, uint8_t value)
{
    if (!record_valid(record)) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_set_u8((nvs_handle_t)record->session->opaque_handle, record->key_name, value);
}

od2_status_t storage_backend_get_u16(const storage_backend_record_t *record, uint16_t *value)
{
    if (!record_valid(record) || !value) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_get_u16((nvs_handle_t)record->session->opaque_handle, record->key_name, value);
}

od2_status_t storage_backend_set_u16(const storage_backend_record_t *record, uint16_t value)
{
    if (!record_valid(record)) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_set_u16((nvs_handle_t)record->session->opaque_handle, record->key_name, value);
}

od2_status_t storage_backend_set_string(const storage_backend_record_t *record, const char *data)
{
    if (!record_valid(record) || !data) {
        return OD2_ERR_INVALID_ARG;
    }
    return nvs_set_str((nvs_handle_t)record->session->opaque_handle, record->key_name, data);
}
