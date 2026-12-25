/**
 * @file od2_ble_mesh_address.c
 * @brief 持久化并校验工厂分配给 BLE Mesh 广播的随机静态地址。
 */
#include "od2_ble_host.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "od2_status.h"
#include "storage_backend.h"

#define OD2_BLE_MESH_ADDRESS_NAMESPACE "od2_ble"
#define OD2_BLE_MESH_ADDRESS_KEY       "mesh_addr"

/* 校验地址满足 48 位随机静态类型，且 46 位随机部分不全为 0 或全为 1。 */
static bool prv_is_static_random(const uint8_t *address)
{
    if ((address[OD2_BLE_MESH_ADDRESS_LENGTH - 1U] & 0xc0U) != 0xc0U) {
        return false;
    }

    uint8_t any_one  = 0U;
    uint8_t any_zero = 0U;
    for (size_t index = 0U; index < OD2_BLE_MESH_ADDRESS_LENGTH - 1U; ++index) {
        any_one |= address[index];
        any_zero |= (uint8_t)(~address[index]);
    }
    const uint8_t random_tail = address[OD2_BLE_MESH_ADDRESS_LENGTH - 1U] & 0x3fU;
    any_one |= random_tail;
    any_zero |= (uint8_t)(~random_tail & 0x3fU);
    return any_one != 0U && any_zero != 0U;
}

/* 从独立 NVS 命名空间读取地址，并拒绝长度或类型不符合要求的记录。 */
od2_status_t od2_ble_mesh_address_load(uint8_t *address)
{
    if (address == NULL) {
        return OD2_ERR_INVALID_ARG;
    }

    storage_backend_session_t session = { 0 };
    od2_status_t error = storage_backend_open(&session, OD2_BLE_MESH_ADDRESS_NAMESPACE, STORAGE_BACKEND_READ_ONLY);
    if (error != OD2_OK) {
        return error;
    }

    uint8_t stored[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    size_t  length                              = sizeof(stored);
    error = storage_backend_get_blob_into(STORAGE_BACKEND_RECORD(&session, OD2_BLE_MESH_ADDRESS_KEY), stored, &length);
    storage_backend_close(&session);
    if (error != OD2_OK) {
        return error;
    }
    if (length != sizeof(stored)) {
        return OD2_ERR_INVALID_SIZE;
    }
    if (!prv_is_static_random(stored)) {
        return OD2_ERR_INVALID_ARG;
    }

    memcpy(address, stored, sizeof(stored));
    return OD2_OK;
}

/* 仅写入合法的随机静态地址，提交成功后才释放 NVS 句柄。 */
od2_status_t od2_ble_mesh_address_save(const uint8_t *address)
{
    if (address == NULL || !prv_is_static_random(address)) {
        return OD2_ERR_INVALID_ARG;
    }

    storage_backend_session_t session = { 0 };
    od2_status_t error = storage_backend_open(&session, OD2_BLE_MESH_ADDRESS_NAMESPACE, STORAGE_BACKEND_READ_WRITE);
    if (error != OD2_OK) {
        return error;
    }

    error = storage_backend_set_blob(
        STORAGE_BACKEND_RECORD(&session, OD2_BLE_MESH_ADDRESS_KEY), address, OD2_BLE_MESH_ADDRESS_LENGTH);
    if (error == OD2_OK) {
        error = storage_backend_commit(&session);
    }
    storage_backend_close(&session);
    return error;
}
