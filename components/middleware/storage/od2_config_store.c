/**
 * @file od2_config_store.c
 * @brief 实现各配置域共用的版本和用户修改位 NVS 存储。
 */
#include "od2_config_store.h"

#include <stddef.h>
#include <string.h>

#include "storage_backend.h"

enum {
    CONFIG_STORE_MAGIC          = 0x4F443243U,
    CONFIG_STORE_FORMAT_VERSION = 1U,
};

typedef struct stored_config_metadata {
    uint32_t                    magic;
    uint16_t                    format_version;
    uint16_t                    size;
    uint32_t                    checksum;
    od2_config_store_metadata_t metadata;
} stored_config_metadata_t;

/* 计算元数据校验值，避免读取损坏或不完整配置。 */
static uint32_t metadata_checksum(const od2_config_store_metadata_t *metadata)
{
    const uint8_t *data = (const uint8_t *)metadata;
    uint32_t       hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*metadata); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

od2_status_t od2_config_store_load(const char *namespace_name, od2_config_store_metadata_t *metadata)
{
    if (namespace_name == NULL || metadata == NULL) {
        return OD2_ERR_INVALID_ARG;
    }
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, namespace_name, STORAGE_BACKEND_READ_ONLY);
    if (error != OD2_OK) {
        return error;
    }
    stored_config_metadata_t stored = { 0 };
    size_t                   length = sizeof(stored);
    error = storage_backend_get_blob_into(STORAGE_BACKEND_RECORD(&session, "config_meta"), &stored, &length);
    storage_backend_close(&session);
    if (error != OD2_OK) {
        return error;
    }
    if (length != sizeof(stored) || stored.magic != CONFIG_STORE_MAGIC ||
        stored.format_version != CONFIG_STORE_FORMAT_VERSION || stored.size != sizeof(stored.metadata) ||
        stored.checksum != metadata_checksum(&stored.metadata)) {
        return OD2_ERR_INVALID_VERSION;
    }
    *metadata = stored.metadata;
    return OD2_OK;
}

od2_status_t od2_config_store_save(const char *namespace_name, const od2_config_store_metadata_t *metadata)
{
    if (namespace_name == NULL || metadata == NULL) {
        return OD2_ERR_INVALID_ARG;
    }
    const stored_config_metadata_t stored = {
        .magic          = CONFIG_STORE_MAGIC,
        .format_version = CONFIG_STORE_FORMAT_VERSION,
        .size           = sizeof(stored.metadata),
        .checksum       = metadata_checksum(metadata),
        .metadata       = *metadata,
    };
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, namespace_name, STORAGE_BACKEND_READ_WRITE);
    if (error == OD2_OK) {
        error = storage_backend_set_blob(STORAGE_BACKEND_RECORD(&session, "config_meta"), &stored, sizeof(stored));
    }
    if (error == OD2_OK) {
        error = storage_backend_commit(&session);
    }
    storage_backend_close(&session);
    return error;
}

bool od2_config_store_is_modified(const od2_config_store_metadata_t *metadata, uint16_t bit_index)
{
    if (metadata == NULL || bit_index >= OD2_CONFIG_STORE_MASK_BITS) {
        return false;
    }
    const size_t   word = (size_t)bit_index / 32U;
    const uint32_t mask = UINT32_C(1) << (bit_index % 32U);
    return (metadata->modified_mask[word] & mask) != 0U;
}

void od2_config_store_set_modified(od2_config_store_metadata_t *metadata, uint16_t bit_index, bool modified)
{
    if (metadata == NULL || bit_index >= OD2_CONFIG_STORE_MASK_BITS) {
        return;
    }
    const size_t   word = (size_t)bit_index / 32U;
    const uint32_t mask = UINT32_C(1) << (bit_index % 32U);
    if (modified) {
        metadata->modified_mask[word] |= mask;
    } else {
        metadata->modified_mask[word] &= ~mask;
    }
}

void od2_config_store_reset(od2_config_store_metadata_t *metadata, uint16_t settings_version)
{
    if (metadata == NULL) {
        return;
    }
    memset(metadata, 0, sizeof(*metadata));
    metadata->settings_version = settings_version;
}
