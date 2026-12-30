/** @file net_ble_security.c @brief 配对、防降级和安全存储操作，Host 事件上下文调用。 */
#include "net_ble_security.h"
#include "app_log.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

enum {
    NET_BLE_CLEAR_BONDS_MAX_PASSES = 32U,
};

static const char *const TAG = "net_ble";
void                     net_ble_security_start(uint16_t connection)
{
    struct ble_gap_conn_desc description = { 0 };
    int                      status      = ble_gap_conn_find(connection, &description);
    if (status == 0 && !description.sec_state.encrypted) {
        status = ble_gap_security_initiate(connection);
    }
    APP_LOGI(
        TAG, "BLE security request conn=%u status=%d encrypted=%u", (unsigned)connection, status,
        (unsigned)description.sec_state.encrypted);
}

void net_ble_security_recover(uint16_t connection)
{
    struct ble_gap_conn_desc description   = { 0 };
    int                      delete_status = ble_gap_conn_find(connection, &description);
    if (delete_status == 0) {
        delete_status = ble_store_util_delete_peer(&description.peer_id_addr);
    }
    const int terminate_status = ble_gap_terminate(connection, BLE_ERR_AUTH_FAIL);
    APP_LOGW(
        TAG, "BLE security recovery conn=%u delete_status=%d terminate_status=%d", (unsigned)connection, delete_status,
        terminate_status);
}

int net_ble_security_clear_bonds(void)
{
    union ble_store_key   key      = { 0 };
    union ble_store_value value    = { 0 };
    ble_addr_t            prev     = { 0 };
    bool                  has_prev = false;
    unsigned              passes   = 0U;
    key.sec.peer_addr              = *BLE_ADDR_ANY;
    int status                     = ble_store_read(BLE_STORE_OBJ_TYPE_OUR_SEC, &key, &value);
    while (status == 0) {
        if (++passes > NET_BLE_CLEAR_BONDS_MAX_PASSES ||
            (has_prev && memcmp(&value.sec.peer_addr, &prev, sizeof(prev)) == 0)) {
            APP_LOGW(TAG, "BLE bond clear stopped without progress passes=%u", passes);
            return BLE_HS_EUNKNOWN;
        }
        prev     = value.sec.peer_addr;
        has_prev = true;
        status   = ble_store_util_delete_peer(&value.sec.peer_addr);
        if (status != 0) {
            return status;
        }
        status = ble_store_read(BLE_STORE_OBJ_TYPE_OUR_SEC, &key, &value);
    }
    if (status != BLE_HS_ENOENT) {
        return status;
    }
    // 清除无对应本地安全记录的残留订阅、远端安全和地址缓存。
    const int types[] = { BLE_STORE_OBJ_TYPE_PEER_SEC, BLE_STORE_OBJ_TYPE_CCCD, BLE_STORE_OBJ_TYPE_CSFC,
                          BLE_STORE_OBJ_TYPE_PEER_ADDR };
    for (size_t index = 0U; index < sizeof(types) / sizeof(types[0]); ++index) {
        status = ble_store_util_delete_all(types[index], &key);
        if (status != 0) {
            return status;
        }
    }
    return 0;
}

int net_ble_security_repeat_pairing(const struct ble_gap_repeat_pairing *pairing)
{
    struct ble_gap_conn_desc connection;
    const char              *reason = "accepted";
    int                      action = BLE_GAP_REPEAT_PAIRING_RETRY;
    int                      status = 0;
    if (pairing == NULL || !pairing->new_bonding) {
        action = BLE_GAP_REPEAT_PAIRING_IGNORE;
        reason = "new_bonding_disabled";
    } else if (
        pairing->new_key_size < pairing->cur_key_size || (pairing->cur_sc && !pairing->new_sc) ||
        (pairing->cur_authenticated && !pairing->new_authenticated)) {
        action = BLE_GAP_REPEAT_PAIRING_IGNORE;
        reason = "security_downgrade";
    } else {
        status = ble_gap_conn_find(pairing->conn_handle, &connection);
        if (status == 0) {
            status = ble_store_util_delete_peer(&connection.peer_id_addr);
        }
        if (status != 0) {
            action = BLE_GAP_REPEAT_PAIRING_IGNORE;
            reason = "bond_delete_failed";
        }
    }
    APP_LOGI(
        TAG, "BLE repeat pairing conn=%u action=%d status=%d reason=%s",
        (unsigned)(pairing != NULL ? pairing->conn_handle : 0U), action, status, reason);
    return action;
}
