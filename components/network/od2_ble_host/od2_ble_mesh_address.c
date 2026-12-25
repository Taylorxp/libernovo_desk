/**
 * @file od2_ble_mesh_address.c
 * @brief 持久化并校验工厂分配给 BLE Mesh 广播的随机静态地址。
 */
#include "od2_ble_host.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "nvs.h"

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
esp_err_t od2_ble_mesh_address_load(uint8_t *address)
{
    if (address == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t    error = nvs_open(OD2_BLE_MESH_ADDRESS_NAMESPACE, NVS_READONLY, &handle);
    if (error != ESP_OK) {
        return error;
    }

    uint8_t stored[OD2_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    size_t  length                              = sizeof(stored);
    error                                       = nvs_get_blob(handle, OD2_BLE_MESH_ADDRESS_KEY, stored, &length);
    nvs_close(handle);
    if (error != ESP_OK) {
        return error;
    }
    if (length != sizeof(stored)) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (!prv_is_static_random(stored)) {
        return ESP_ERR_INVALID_ARG;
    }

    memcpy(address, stored, sizeof(stored));
    return ESP_OK;
}

/* 仅写入合法的随机静态地址，提交成功后才释放 NVS 句柄。 */
esp_err_t od2_ble_mesh_address_save(const uint8_t *address)
{
    if (address == NULL || !prv_is_static_random(address)) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t    error = nvs_open(OD2_BLE_MESH_ADDRESS_NAMESPACE, NVS_READWRITE, &handle);
    if (error != ESP_OK) {
        return error;
    }

    error = nvs_set_blob(handle, OD2_BLE_MESH_ADDRESS_KEY, address, OD2_BLE_MESH_ADDRESS_LENGTH);
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    nvs_close(handle);
    return error;
}
