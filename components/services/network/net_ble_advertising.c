/** @file net_ble_advertising.c @brief 固定 Direct 广播实例和数据所有者。 */
#include "net_ble_advertising.h"

#include <string.h>

#include "app_log.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "net_ble_gatt.h"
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

static const char *const TAG = "net_ble";
typedef enum adv_resource_state {
    ADV_IDLE,
    ADV_READY,
    ADV_CLEANUP_PENDING
} adv_resource_state_t;
static adv_resource_state_t advertising_state_;

/* 主广播携带完整设备名，扫描响应携带服务 UUID。 */
static int set_advertising_data(bool scan_response, const char *device_name)
{
    struct ble_hs_adv_fields fields = { 0 };
    if (scan_response) {
        fields.uuids128             = net_ble_gatt_service_uuid();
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
    const int result = ble_hs_adv_set_fields_mbuf(&fields, data);
    if (result != 0) {
        os_mbuf_free_chain(data);
        return result;
    }
    /* ESP-IDF 6.0.3 的两个 SDK set_data 入口在所有返回值上均消费 mbuf。 */
    return scan_response ? ble_gap_ext_adv_rsp_set_data(BLE_ADV_INSTANCE, data)
                         : ble_gap_ext_adv_set_data(BLE_ADV_INSTANCE, data);
}

/** @brief 回收真实已配置实例；失败保留状态，下次先清理，不能假装资源已释放。 */
static int remove_instance(void)
{
    const int result   = ble_gap_ext_adv_remove(BLE_ADV_INSTANCE);
    advertising_state_ = result == 0 ? ADV_IDLE : ADV_CLEANUP_PENDING;
    return result;
}

int net_ble_adv_start(const char *device_name, ble_gap_event_fn *gap_event)
{
    int result = 0;
    if (advertising_state_ == ADV_CLEANUP_PENDING && (result = remove_instance()) != 0)
        return result;
    if (ble_gap_ext_adv_active(BLE_ADV_INSTANCE))
        return 0;
    if (advertising_state_ == ADV_IDLE) {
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
            advertising_state_ = ADV_CLEANUP_PENDING; /* configure 成功即拥有实例。 */
            APP_LOGI(
                TAG, "BLE direct advertising power requested=%d selected=%d", BLE_DIRECT_ADV_TX_POWER_DBM,
                (int)selected_tx_power);
            result = set_advertising_data(false, device_name);
        }
        if (result == 0) {
            result = set_advertising_data(true, device_name);
        }
        if (result == 0)
            advertising_state_ = ADV_READY;
    }
    if (result == 0) {
        result = ble_gap_ext_adv_start(BLE_ADV_INSTANCE, 0, 0);
    }
    if (result != 0 && advertising_state_ != ADV_IDLE)
        (void)remove_instance();
    if (result != 0) {
        APP_LOGW(TAG, "BLE advertising start failed result=%d", result);
    }
    return result;
}

int net_ble_adv_stop(void)
{
    return ble_gap_ext_adv_active(BLE_ADV_INSTANCE) ? ble_gap_ext_adv_stop(BLE_ADV_INSTANCE) : 0;
}

void net_ble_adv_reset(void)
{
    advertising_state_ = ADV_IDLE;
}
