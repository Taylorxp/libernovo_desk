/** @file od2_ble_advertising.c @brief 固定 Direct 广播实例和数据所有者。 */
#include "od2_ble_advertising.h"

#include <string.h>

#include "app_log.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "od2_ble_gatt.h"
#include "os/os_mbuf.h"
#include "sdkconfig.h"

enum {
    BLE_ADV_INSTANCE = 2U,
    /* 直连广播请求功率，实际生效值由控制器能力决定，单位 dBm。 */
    BLE_DIRECT_ADV_TX_POWER_DBM = 12,
#if CONFIG_APP_ENABLE_BLE_MESH
    /* 共存时以 60～100 ms 随机间隔增强直连曝光，单位为 0.625 ms。 */
    BLE_DIRECT_ADV_INTERVAL_MIN = 96U,
    BLE_DIRECT_ADV_INTERVAL_MAX = 160U,
#else
    BLE_DIRECT_ADV_INTERVAL_MIN = 0U,
    BLE_DIRECT_ADV_INTERVAL_MAX = 0U,
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
};

_Static_assert(
    BLE_ADV_INSTANCE < CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES,
    "OD2 direct advertising instance exceeds NimBLE capacity");
_Static_assert(
    BLE_ADV_INSTANCE != CONFIG_BLE_MESH_ADV_INST_ID && BLE_ADV_INSTANCE != CONFIG_BLE_MESH_PROXY_ADV_INST_ID,
    "OD2 direct advertising instance conflicts with BLE Mesh");

static const char *TAG = "od2_ble";
static bool        advertising_configured_;

/* 主广播携带完整设备名，扫描响应携带服务 UUID。 */
static int set_advertising_data(bool scan_response, const char *device_name)
{
    struct ble_hs_adv_fields fields = { 0 };
    if (scan_response) {
        fields.uuids128             = od2_ble_gatt_service_uuid();
        fields.num_uuids128         = 1U;
        fields.uuids128_is_complete = 1U;
    } else {
        fields.flags            = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
        fields.name             = (const uint8_t *)device_name;
        fields.name_len         = (uint8_t)strlen(device_name);
        fields.name_is_complete = 1U;
    }
    struct os_mbuf *data = os_msys_get_pkthdr(0, 0);
    if (data == NULL) {
        return BLE_HS_ENOMEM;
    }
    int result = ble_hs_adv_set_fields_mbuf(&fields, data);
    if (result == 0) {
        result = scan_response ? ble_gap_ext_adv_rsp_set_data(BLE_ADV_INSTANCE, data)
                               : ble_gap_ext_adv_set_data(BLE_ADV_INSTANCE, data);
    }
    if (result != 0) {
        os_mbuf_free_chain(data);
    }
    return result;
}

int od2_ble_adv_start(const char *device_name, ble_gap_event_fn *gap_event)
{
    if (ble_gap_ext_adv_active(BLE_ADV_INSTANCE)) {
        return 0;
    }
    int result = 0;
    if (!advertising_configured_) {
        int8_t                              selected_tx_power = 0;
        const struct ble_gap_ext_adv_params params            = {
                       .legacy_pdu    = 1,
                       .connectable   = 1,
                       .scannable     = 1,
                       .own_addr_type = BLE_OWN_ADDR_PUBLIC,
                       .primary_phy   = BLE_HCI_LE_PHY_1M,
                       .secondary_phy = BLE_HCI_LE_PHY_1M,
            /* 只提升直连广播发射功率，Mesh 仍使用控制器默认功率。 */
                       .tx_power = (int8_t)BLE_DIRECT_ADV_TX_POWER_DBM,
                       .itvl_min = BLE_DIRECT_ADV_INTERVAL_MIN,
                       .itvl_max = BLE_DIRECT_ADV_INTERVAL_MAX,
        };
        result = ble_gap_ext_adv_configure(BLE_ADV_INSTANCE, &params, &selected_tx_power, gap_event, NULL);
        if (result == 0) {
            APP_LOGI(
                TAG, "BLE direct advertising power requested=%d selected=%d", BLE_DIRECT_ADV_TX_POWER_DBM,
                (int)selected_tx_power);
            result = set_advertising_data(false, device_name);
        }
        if (result == 0) {
            result = set_advertising_data(true, device_name);
        }
        advertising_configured_ = result == 0;
    }
    if (result == 0) {
        result = ble_gap_ext_adv_start(BLE_ADV_INSTANCE, 0, 0);
    }
    if (result != 0 && advertising_configured_) {
        (void)ble_gap_ext_adv_remove(BLE_ADV_INSTANCE);
        advertising_configured_ = false;
    }
    if (result != 0) {
        APP_LOGW(TAG, "BLE advertising start failed result=%d", result);
    }
    return result;
}

int od2_ble_adv_stop(void)
{
    return ble_gap_ext_adv_active(BLE_ADV_INSTANCE) ? ble_gap_ext_adv_stop(BLE_ADV_INSTANCE) : 0;
}

void od2_ble_adv_reset(void)
{
    advertising_configured_ = false;
}
