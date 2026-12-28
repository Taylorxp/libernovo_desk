/**
 * @file net_ble_host.c
 * @brief 创建唯一 NimBLE Host，注册直连 GATT 并启动 Mesh 与统一广播。
 */
#include "net_ble_host.h"
#include "net_ble_advertising.h"
#include "net_ble_gatt.h"
#include "net_ble_security.h"
#include "net_ble_session.h"
#include "net_ble_unpair_state.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "app_log.h"
#include "ble_hs_priv.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "platform.h"
#include "sdkconfig.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "desk_ble_frame.h"
#include <stdatomic.h>

void ble_store_config_init(void);
#if CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50
void bt_mesh_gatts_svcs_add(void);
#endif /* CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50 */

enum {
    BLE_HOST_SYNC_TIMEOUT_MS = 5000U,
    BLE_FRAME_LIMIT          = 509U,
    BLE_MTU_RETRY_MS         = 500U,
};

static const char *const TAG = "net_ble";
/** @brief NimBLE Host 生命周期、固定信号量资源与设备名称。 */
typedef struct host_lifecycle_context {
    /* 由组合根安装，整个固件生命周期内有效；SDK Host 不依赖业务状态实现。 */
    const net_ble_host_hooks_t *hooks;
    StaticSemaphore_t           sync_storage;
    SemaphoreHandle_t           sync_signal;
    char                        device_name[16];
    atomic_bool                 started;
    /* 生命周期入口由组合根串行调用。若 SDK 未确认停机，禁止回收/复用旧事件。 */
    bool stop_pending;
} host_lifecycle_context_t;

static host_lifecycle_context_t host_lifecycle_;
/** @brief GAP 所有者更新会话身份并在锁外告知接入层。 */
static void advance_session(uint16_t handle)
{
    host_lifecycle_.hooks->session_changed(net_ble_session_advance(handle));
}
static bool notify_exhaustion_logged_;
/** @brief 真实 MTU 缓存、连接代内探测与延时重试。 */
typedef struct host_mtu_context {
    /* MTU 延迟重试由现有维护事件推进，不新增任务或队列。 */
    uint32_t              mtu_retry_due_ms;
    atomic_uint_least16_t mtu;
    bool                  mtu_exchange_requested;
    bool                  mtu_retry_pending;
} host_mtu_context_t;

static host_mtu_context_t host_mtu_;
/** @brief Host 唤醒事件、解绑 owner 及原临界区；锁内不运行 SDK。 */
typedef struct host_maintenance_context {
    /* Host 事件串行执行断线和存储删除，临界区仅保护跨任务阶段。 */
    struct ble_npl_event unpair_event;
    portMUX_TYPE         unpair_lock;
    app_unpair_owner_t   unpair;
} host_maintenance_context_t;

static host_maintenance_context_t host_maintenance_ = {
    .unpair_lock = portMUX_INITIALIZER_UNLOCKED,
};

/* 同一静态 Host 事件承载 TX 和维护唤醒；业务负载与回执不会随唤醒合并。 */
bool net_npl_eventq_try_put(struct ble_npl_eventq *queue, struct ble_npl_event *event);
enum {
    IO_IDLE,
    IO_QUEUED,
    IO_ACTIVE,
    IO_DONE
};
static struct {
    atomic_bool open, maintenance, drain;
    atomic_int  state;
    uint32_t    generation, completed;
    size_t      length;
    esp_err_t   result;
    uint8_t     bytes[BLE_FRAME_LIMIT];
} io_;
static bool wake_host(void)
{
    return atomic_load(&io_.open) &&
           net_npl_eventq_try_put(nimble_port_get_dflt_eventq(), &host_maintenance_.unpair_event);
}
static void schedule_maintenance(void)
{
    atomic_store(&io_.maintenance, true);
    (void)wake_host();
}

/* 查询阶段时不持有 Host 锁，避免协议任务与 GAP 回调交叉阻塞。 */
net_ble_unpair_phase_t net_ble_unpair_phase(uint32_t *generation)
{
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const net_ble_unpair_phase_t phase = host_maintenance_.unpair.status.phase;
    if (generation != NULL) {
        *generation = host_maintenance_.unpair.status.generation;
    }
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    return phase;
}

void net_ble_unpair_status(net_ble_unpair_status_t *out)
{
    if (out == NULL)
        return;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    *out = host_maintenance_.unpair.status;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    if (out->reason == NULL)
        out->reason = "not_started";
}

static void reset_unpair_(void)
{
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    app_unpair_reset(&host_maintenance_.unpair);
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
}

/** @brief 在阶段锁外执行 SDK 工作；事件重复或队列暂满由既有 Host 唤醒机制处理。 */
static void apply_unpair_work_(unsigned work)
{
    if ((work & NET_BLE_UNPAIR_WAKE_HOST) != 0U)
        schedule_maintenance();
    if ((work & NET_BLE_UNPAIR_PROBE_DRAIN) != 0U) {
        atomic_store(&io_.drain, true);
        (void)wake_host();
    }
}

static void report_unpair_(uint32_t generation, app_unpair_event_t event, uint32_t now_ms)
{
    const app_unpair_result_t result = { .generation = generation,
                                         .event      = event,
                                         .now_ms     = now_ms,
                                         .session    = event == NET_BLE_UNPAIR_PREPARED_ONLINE
                                                           ? net_ble_session_generation()
                                                           : 0U };
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const unsigned work =
        host_lifecycle_.started ? app_unpair_report(&host_maintenance_.unpair, &result) : NET_BLE_UNPAIR_NO_WORK;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    apply_unpair_work_(work);
}

/**
 * @brief 断开会话与解绑请求受理共享线性化点，禁止在线请求越过断链取消变成离线清理。
 * @note 锁顺序 host_maintenance_.unpair_lock -> session_lock_；session_advance 只更新事实，不触发 hook/SDK。
 */
static net_ble_unpair_phase_t close_session_(void)
{
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const bool                   was_connected = net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE;
    const net_ble_unpair_phase_t phase         = host_maintenance_.unpair.status.phase;
    const uint32_t               session       = net_ble_session_advance(BLE_HS_CONN_HANDLE_NONE);
    unsigned                     work          = NET_BLE_UNPAIR_NO_WORK;
    if (was_connected && host_lifecycle_.started) {
        const app_unpair_result_t result = {
            .generation = host_maintenance_.unpair.status.generation,
            .event      = NET_BLE_UNPAIR_DISCONNECTED,
        };
        work = app_unpair_report(&host_maintenance_.unpair, &result);
    }
    host_mtu_.mtu                    = BLE_ATT_MTU_DFLT;
    host_mtu_.mtu_exchange_requested = false;
    host_mtu_.mtu_retry_pending      = false;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    host_lifecycle_.hooks->session_changed(session);
    apply_unpair_work_(work);
    return phase;
}

/* 用 NimBLE 连接通道实际 MTU 修正本地缓存，避免 GAP 更新事件丢失后永久停在 23。 */
static uint16_t prv_sync_negotiated_mtu(uint16_t connection)
{
    uint16_t host_mtu = BLE_ATT_MTU_DFLT;
    if (connection != BLE_HS_CONN_HANDLE_NONE) {
        host_mtu = ble_att_mtu(connection);
    }
    if (host_mtu < BLE_ATT_MTU_DFLT) {
        host_mtu = BLE_ATT_MTU_DFLT;
    }
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const uint16_t cached_mtu = host_mtu_.mtu;
    if (host_mtu > host_mtu_.mtu) {
        host_mtu_.mtu = host_mtu;
    }
    const uint16_t negotiated_mtu = host_mtu_.mtu;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    if (host_mtu > cached_mtu) {
        APP_LOGI(
            TAG, "BLE MTU synchronized conn=%u mtu=%u cached=%u", (unsigned)connection, (unsigned)negotiated_mtu,
            (unsigned)cached_mtu);
    }
    return negotiated_mtu;
}

static bool gatt_connection(uint16_t connection)
{
    return connection == net_ble_session_connection();
}

static bool gatt_subscribed(void)
{
    return net_ble_session_subscribed();
}

static app_status_t gatt_identity(uint8_t *bytes, size_t capacity, size_t *length)
{
    return host_lifecycle_.hooks->identity(bytes, capacity, length);
}

static app_status_t gatt_receive(const uint8_t *bytes, size_t length)
{
    return host_lifecycle_.hooks->receive(bytes, length);
}

static const net_ble_gatt_port_t gatt_port_ = {
    .connection_matches = gatt_connection,
    .subscribed         = gatt_subscribed,
    .mtu                = prv_sync_negotiated_mtu,
    .identity           = gatt_identity,
    .receive            = gatt_receive,
};

static int gap_event(struct ble_gap_event *event, void *argument);

/* 输出连接地址、断开原因和安全状态，便于定位重启后的自动回连差异。 */
static void prv_log_connection_state(const char *stage, const struct ble_gap_conn_desc *connection, int detail)
{
    APP_LOGI(
        TAG,
        "%s conn=%u peer_id=%02x%02x%02x%02x%02x%02x type=%u peer_ota=%02x%02x%02x%02x%02x%02x "
        "interval=%u latency=%u timeout=%u encrypted=%u authenticated=%u bonded=%u detail=%d",
        stage, (unsigned)connection->conn_handle, connection->peer_id_addr.val[5], connection->peer_id_addr.val[4],
        connection->peer_id_addr.val[3], connection->peer_id_addr.val[2], connection->peer_id_addr.val[1],
        connection->peer_id_addr.val[0], (unsigned)connection->peer_id_addr.type, connection->peer_ota_addr.val[5],
        connection->peer_ota_addr.val[4], connection->peer_ota_addr.val[3], connection->peer_ota_addr.val[2],
        connection->peer_ota_addr.val[1], connection->peer_ota_addr.val[0], (unsigned)connection->conn_itvl,
        (unsigned)connection->conn_latency, (unsigned)connection->supervision_timeout,
        (unsigned)connection->sec_state.encrypted, (unsigned)connection->sec_state.authenticated,
        (unsigned)connection->sec_state.bonded, detail);
}

/* 建链后发起配对或加密恢复，复用适配器已保存的 bond。 */

/* MTU 结果同步 Host 实际值；EALREADY 表示请求已发送，不能再次发起。 */
static int prv_on_mtu_exchange(uint16_t connection, const struct ble_gatt_error *error, uint16_t mtu, void *argument)
{
    (void)argument;
    if (connection != net_ble_session_connection()) {
        return 0;
    }
    const int status                 = error != NULL ? error->status : 0;
    host_mtu_.mtu_exchange_requested = status == BLE_HS_EALREADY;
    if (status == 0 && mtu >= DESK_BLE_ATT_MTU_MIN_BYTES) {
        portENTER_CRITICAL(&host_maintenance_.unpair_lock);
        host_mtu_.mtu               = mtu;
        host_mtu_.mtu_retry_pending = false;
        portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    } else if (status != BLE_HS_EALREADY) {
        /* 交换失败只记录结果，交回订阅或后续维护路径重新尝试。 */
        APP_LOGW(
            TAG, "BLE MTU exchange failed without retry request conn=%u status=%d mtu=%u", (unsigned)connection, status,
            (unsigned)mtu);
    }
    APP_LOGI(TAG, "BLE MTU exchange result conn=%u status=%d mtu=%u", (unsigned)connection, status, (unsigned)mtu);
    return 0;
}

/* 安全握手完成后再请求协议最小 MTU；已发送的请求不能重复发起。 */
static void prv_request_mtu_exchange(uint16_t connection)
{
    if (connection != net_ble_session_connection() ||
        prv_sync_negotiated_mtu(connection) >= DESK_BLE_ATT_MTU_MIN_BYTES || host_mtu_.mtu_exchange_requested) {
        return;
    }
    struct ble_gap_conn_desc description = { 0 };
    const int                find_status = ble_gap_conn_find(connection, &description);
    if (find_status != 0 || !description.sec_state.encrypted) {
        APP_LOGI(
            TAG, "BLE MTU exchange waiting encryption conn=%u status=%d encrypted=%u", (unsigned)connection,
            find_status, (unsigned)description.sec_state.encrypted);
        return;
    }
    const int status                 = ble_gattc_exchange_mtu(connection, prv_on_mtu_exchange, NULL);
    host_mtu_.mtu_exchange_requested = status == 0 || status == BLE_HS_EALREADY;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    host_mtu_.mtu_retry_pending = status != 0 && status != BLE_HS_EALREADY;
    if (host_mtu_.mtu_retry_pending) {
        host_mtu_.mtu_retry_due_ms = (uint32_t)(esp_timer_get_time() / 1000) + BLE_MTU_RETRY_MS;
    }
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    /* 无日志或运行时过滤也须同步协商后的缓存，不能把状态更新放在日志实参。 */
    const uint16_t negotiated_mtu = prv_sync_negotiated_mtu(connection);
    APP_LOGI(
        TAG, "BLE MTU exchange requested conn=%u status=%d mtu=%u", (unsigned)connection, status,
        (unsigned)negotiated_mtu);
}

/* 提高大状态帧的链路吞吐，避免按连接间隔逐小包积压。 */
static void prv_optimize_link(uint16_t connection)
{
    if (connection != net_ble_session_connection()) {
        return;
    }
    const int                       data_len_status = ble_gap_set_data_len(connection, 251U, 0x0848U);
    const uint8_t                   phys            = BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK;
    const int                       phy_status      = ble_gap_set_prefered_le_phy(connection, phys, phys, 0U);
    const struct ble_gap_upd_params params          = {
                 .itvl_min            = 12U,
                 .itvl_max            = 24U,
                 .latency             = 0U,
                 .supervision_timeout = 400U,
                 .min_ce_len          = 6U,
                 .max_ce_len          = 12U,
    };
    const int interval_status = ble_gap_update_params(connection, &params);
    APP_LOGI(
        TAG, "BLE link optimization conn=%u data_len_status=%d phy_status=%d interval_status=%d", (unsigned)connection,
        data_len_status, phy_status, interval_status);
}

/* 加密失败时清理失配 bond 并断开，让适配器用下一次连接重新配对。 */

/* Host owns eligibility; the specific advertising instance belongs to the advertising module. */
static int start_advertising(void)
{
    if (net_ble_unpair_phase(NULL) != NET_BLE_UNPAIR_IDLE || net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE)
        return 0;
    return net_ble_adv_start(host_lifecycle_.device_name, gap_event);
}

/** @brief Host 专属资源操作：连接存在时只请求断开，后续事件中才删除本机记录。 */
static void run_unpair_clear_(uint32_t generation)
{
    if (net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE) {
        const int status = ble_gap_terminate(net_ble_session_connection(), BLE_ERR_REM_USER_CONN_TERM);
        APP_LOGI(TAG, "BLE unpair disconnect status=%d", status);
        report_unpair_(
            generation, status == 0 ? NET_BLE_UNPAIR_TERMINATING : NET_BLE_UNPAIR_DISCONNECT_RETRY,
            (uint32_t)(esp_timer_get_time() / 1000));
        return;
    }
    const int status = net_ble_security_clear_bonds();
    APP_LOGI(TAG, "BLE unpair local clear status=%d", status);
    report_unpair_(
        generation, status == 0 ? NET_BLE_UNPAIR_CLEARED : NET_BLE_UNPAIR_CLEAR_RETRY,
        (uint32_t)(esp_timer_get_time() / 1000));
}

/* 只在 NimBLE Host 事件线程执行；断线回调完成后再删除，防止旧连接重新存入密钥。 */
static void unpair_host_event(struct ble_npl_event *event)
{
    (void)event;
    net_ble_unpair_status_t state;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const bool started   = host_lifecycle_.started;
    const bool have_work = app_unpair_take_host(&host_maintenance_.unpair, &state);
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    if (!started) {
        return;
    }
    APP_LOGD(
        TAG, "Resources heap=%u min_heap=%u stack_hwm=%u buffers_free=%d buffers_total=%d",
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
        (unsigned)uxTaskGetStackHighWaterMark(NULL), os_msys_num_free(), os_msys_count());
    const net_ble_unpair_phase_t phase = state.phase;
    APP_LOGD(
        TAG, "unpair generation=%lu phase=%u reason=%s timed=%u deadline_ms=%lu", (unsigned long)state.generation,
        (unsigned)phase, state.reason, (unsigned)state.deadline_armed, (unsigned long)state.deadline_ms);
    /* 通知之前可以补查 MTU；排空和删除后不能增加传输。 */
    if (phase == NET_BLE_UNPAIR_IDLE || phase == NET_BLE_UNPAIR_PREPARING || phase == NET_BLE_UNPAIR_READY) {
        if (net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE && host_mtu_.mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
            prv_request_mtu_exchange(net_ble_session_connection());
        }
    }
    if (phase == NET_BLE_UNPAIR_IDLE) {
        /* 发送失败或排空超时取消后恢复已停止的广播，确保用户能重新触发。 */
        (void)start_advertising();
        return;
    }
    if (!have_work)
        return;
    if (!ble_hs_synced()) {
        report_unpair_(state.generation, NET_BLE_UNPAIR_SYNC_WAIT, (uint32_t)(esp_timer_get_time() / 1000));
        APP_LOGW(TAG, "BLE unpair waiting for host sync phase=%u", (unsigned)phase);
        return;
    }
    if (phase == NET_BLE_UNPAIR_PREPARING) {
        const int status = net_ble_adv_stop();
        APP_LOGI(TAG, "BLE unpair prepared advertising_status=%d", status);
        if (status == 0) {
            const bool connected = net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE;
            report_unpair_(
                state.generation, connected ? NET_BLE_UNPAIR_PREPARED_ONLINE : NET_BLE_UNPAIR_PREPARED_OFFLINE, 0U);
        } else {
            report_unpair_(state.generation, NET_BLE_UNPAIR_ADV_RETRY, 0U);
        }
        return;
    }
    if (phase == NET_BLE_UNPAIR_CLEARING)
        run_unpair_clear_(state.generation);
}

/* 手控器仅排队请求，已有请求合并；Host 未启动时明确拒绝。 */
esp_err_t net_ble_host_request_unpair(void)
{
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const bool started = host_lifecycle_.started;
    if (started)
        app_unpair_begin(&host_maintenance_.unpair);
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    if (!started) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 仅协议任务向 Host 入队，避免两个线程同时操作同一 NPL 事件的 queued 标志。 */
    APP_LOGI(TAG, "BLE unpair request queued phase=%u", (unsigned)net_ble_unpair_phase(NULL));
    return ESP_OK;
}

net_ble_unpair_work_t net_ble_unpair_poll(uint32_t now_ms)
{
    const bool mtu_ready = net_ble_negotiated_mtu() >= DESK_BLE_ATT_MTU_MIN_BYTES;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const unsigned work       = host_lifecycle_.started ? app_unpair_tick(&host_maintenance_.unpair, now_ms, mtu_ready)
                                                        : NET_BLE_UNPAIR_NO_WORK;
    const uint32_t generation = host_maintenance_.unpair.status.generation;
    const uint32_t session    = host_maintenance_.unpair.notice_session;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    apply_unpair_work_(work);
    return (net_ble_unpair_work_t){ .generation     = generation,
                                    .notice_session = session,
                                    .started        = (work & NET_BLE_UNPAIR_STARTED) != 0U,
                                    .send_notice    = (work & NET_BLE_UNPAIR_SEND_NOTICE) != 0U };
}

void net_ble_unpair_notice_result(uint32_t generation, bool sent, uint32_t now_ms)
{
    report_unpair_(generation, sent ? NET_BLE_UNPAIR_TX_SENT : NET_BLE_UNPAIR_TX_FAILED, now_ms);
}

/* 在 Host 锁内核对 ATT、主机及控制器队列，确保断线前没有在途数据。 */
static bool host_tx_idle(void)
{
    bool           is_idle    = false;
    const uint16_t connection = net_ble_session_connection();
    ble_hs_lock();
    struct ble_hs_conn *host_connection = ble_hs_conn_find(connection);
    if (host_connection != NULL) {
        is_idle = host_connection->bhc_outstanding_pkts == 0U && STAILQ_EMPTY(&host_connection->bhc_tx_q) &&
                  STAILQ_EMPTY(&host_connection->att_tx_q) && !host_connection->client_att_busy &&
                  (host_connection->bhc_flags & BLE_HS_CONN_F_TX_FRAG) == 0U;
    }
    ble_hs_unlock();
    return is_idle;
}

/** @brief 由 Host 实时观测控制器/ATT 全部排空后回报；迟到的观测不能触发清理。 */
static void host_tx_drained(uint32_t generation)
{
    report_unpair_(generation, NET_BLE_UNPAIR_DRAINED, (uint32_t)(esp_timer_get_time() / 1000));
}

/* 手控器消费一次直连电脑密钥删除成功状态，再与 Mesh 退网结果组合提示。 */
uint32_t net_ble_host_take_unpair_success(void)
{
    bool pending = false;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    pending = app_unpair_take_success(&host_maintenance_.unpair);
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    return pending ? 1U : 0U;
}
/* 仅协议任务调用，复用 Host 事件以获得该任务自身的栈高水位。 */
/* 资源统计复用同一 Host 事件，不启动额外重试任务。 */
void net_ble_log_host_resources(void)
{
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    const bool started = host_lifecycle_.started;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    if (started) {
        schedule_maintenance();
    }
}

/* 协议任务按截止时间投递既有 Host 事件，执行 MTU 交换重试。 */
void net_ble_mtu_poll(uint32_t now_ms)
{
    bool post = false;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    if (host_lifecycle_.started && host_mtu_.mtu_retry_pending && (int32_t)(now_ms - host_mtu_.mtu_retry_due_ms) >= 0) {
        host_mtu_.mtu_retry_pending = false;
        post                        = true;
    }
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    /* 快成员只读缓存。GAP MTU 通知遗漏时，让 Host 回查一次实际连接，
     * 不在手控共享上下文中取得 ble_att_mtu 的内部锁。 */
    static uint32_t last_probe;
    if (host_lifecycle_.started && net_ble_session_subscribed() && host_mtu_.mtu < DESK_BLE_ATT_MTU_MIN_BYTES &&
        now_ms - last_probe >= BLE_MTU_RETRY_MS) {
        last_probe = now_ms;
        post       = true;
    }
    if (post) {
        schedule_maintenance();
    } else if (atomic_load(&io_.maintenance) || atomic_load(&io_.drain)) {
        (void)wake_host();
    }
}

/** @brief 清除与当前连接冲突的旧 bond，并决定是否继续新的配对流程。 */

/* 管理连接代次、MTU 和断开后的统一广播恢复。 */
static int gap_event(struct ble_gap_event *event, void *argument)
{
    (void)argument;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            const uint16_t incoming_connection     = event->connect.conn_handle;
            const int      advertising_stop_status = net_ble_adv_stop();
            /* 连接成功后立即关闭可连接广播，避免其它中心设备抢占连接。 */
            if (net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE) {
                const int terminate_status = ble_gap_terminate(incoming_connection, BLE_ERR_REM_USER_CONN_TERM);
                APP_LOGW(
                    TAG, "BLE concurrent connection rejected conn=%u active=%u adv_stop=%d terminate=%d",
                    (unsigned)incoming_connection, (unsigned)net_ble_session_connection(), advertising_stop_status,
                    terminate_status);
                break;
            }
            APP_LOGI(
                TAG, "BLE direct advertising stopped conn=%u status=%d", (unsigned)incoming_connection,
                advertising_stop_status);
            advance_session(incoming_connection);
            notify_exhaustion_logged_ = false;
            // 停广播前已经在途的新连接不进入配对，等待本轮解绑完成。
            if (net_ble_unpair_phase(NULL) != NET_BLE_UNPAIR_IDLE) {
                const int status = ble_gap_terminate(net_ble_session_connection(), BLE_ERR_REM_USER_CONN_TERM);
                APP_LOGI(TAG, "BLE unpair rejected incoming connection status=%d", status);
                break;
            }
            host_mtu_.mtu = BLE_ATT_MTU_DFLT;
            (void)net_ble_session_set_subscription(net_ble_session_connection(), false);
            host_mtu_.mtu_exchange_requested = false;
            portENTER_CRITICAL(&host_maintenance_.unpair_lock);
            host_mtu_.mtu_retry_pending = false;
            portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
            struct ble_gap_conn_desc description = { 0 };
            if (ble_gap_conn_find(net_ble_session_connection(), &description) == 0) {
                prv_log_connection_state("BLE connected", &description, 0);
            }
#if CONFIG_APP_ENABLE_BLE_MESH
            host_lifecycle_.hooks->mesh_link(true);
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
            net_ble_security_start(net_ble_session_connection());
            prv_request_mtu_exchange(net_ble_session_connection());
        } else if (ble_hs_synced()) {
            APP_LOGW(TAG, "BLE connect failed status=%d", event->connect.status);
            (void)start_advertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT: {
        const bool is_active_connection = event->disconnect.conn.conn_handle == net_ble_session_connection();
        prv_log_connection_state("BLE disconnected", &event->disconnect.conn, event->disconnect.reason);
        if (is_active_connection) {
            const net_ble_unpair_phase_t phase = close_session_();
#if CONFIG_APP_ENABLE_BLE_MESH
            host_lifecycle_.hooks->mesh_link(false);
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
            if (phase == NET_BLE_UNPAIR_IDLE && ble_hs_synced())
                (void)start_advertising();
        }
        break;
    }
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        return net_ble_security_repeat_pairing(&event->repeat_pairing);
    case BLE_GAP_EVENT_MTU:
        if (event->mtu.conn_handle == net_ble_session_connection()) {
            portENTER_CRITICAL(&host_maintenance_.unpair_lock);
            if (event->mtu.value > host_mtu_.mtu) {
                host_mtu_.mtu = event->mtu.value;
            }
            host_mtu_.mtu_exchange_requested = false;
            host_mtu_.mtu_retry_pending      = false;
            const uint16_t mtu               = host_mtu_.mtu;
            portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
            APP_LOGI(TAG, "BLE MTU updated conn=%u mtu=%u", (unsigned)net_ble_session_connection(), (unsigned)mtu);
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.conn_handle == net_ble_session_connection()) {
            if (event->enc_change.status == 0) {
                APP_LOGI(TAG, "BLE encryption established conn=%u", (unsigned)net_ble_session_connection());
                /* 加密完成后再发 MTU 请求，避免安全流程占用导致 EALREADY。 */
                prv_optimize_link(event->enc_change.conn_handle);
                prv_request_mtu_exchange(event->enc_change.conn_handle);
            } else {
                net_ble_security_recover(event->enc_change.conn_handle);
            }
        }
        break;
    case BLE_GAP_EVENT_DATA_LEN_CHG:
        if (event->data_len_chg.conn_handle == net_ble_session_connection()) {
            APP_LOGI(
                TAG, "BLE data length updated tx=%u/%u rx=%u/%u", (unsigned)event->data_len_chg.max_tx_octets,
                (unsigned)event->data_len_chg.max_tx_time, (unsigned)event->data_len_chg.max_rx_octets,
                (unsigned)event->data_len_chg.max_rx_time);
        }
        break;
    case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
        if (event->phy_updated.conn_handle == net_ble_session_connection()) {
            APP_LOGI(
                TAG, "BLE PHY updated status=%d tx=%u rx=%u", event->phy_updated.status,
                (unsigned)event->phy_updated.tx_phy, (unsigned)event->phy_updated.rx_phy);
        }
        break;
    case BLE_GAP_EVENT_CONN_UPDATE:
        if (event->conn_update.conn_handle == net_ble_session_connection()) {
            struct ble_gap_conn_desc description = { 0 };
            const int                find_status = ble_gap_conn_find(net_ble_session_connection(), &description);
            APP_LOGI(
                TAG, "BLE connection update status=%d find_status=%d interval=%u latency=%u timeout=%u",
                event->conn_update.status, find_status, (unsigned)description.conn_itvl,
                (unsigned)description.conn_latency, (unsigned)description.supervision_timeout);
        }
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.conn_handle == net_ble_session_connection() &&
            event->subscribe.attr_handle == net_ble_gatt_response_handle()) {
            (void)net_ble_session_set_subscription(event->subscribe.conn_handle, event->subscribe.cur_notify);
            const uint16_t mtu = prv_sync_negotiated_mtu(net_ble_session_connection());
            APP_LOGI(
                TAG, "BLE response subscription conn=%u enabled=%u mtu=%u", (unsigned)net_ble_session_connection(),
                (unsigned)net_ble_session_subscribed(), (unsigned)mtu);
            if (net_ble_session_subscribed()) {
                host_lifecycle_.hooks->request_state();
                prv_request_mtu_exchange(net_ble_session_connection());
            }
        }
        break;
    default:
        break;
    }
    return 0;
}

/* Host 同步后释放启动时序信号。 */
static void host_sync(void)
{
    if (host_lifecycle_.sync_signal != NULL) {
        xSemaphoreGive(host_lifecycle_.sync_signal);
    }
}

/* Host 复位时关闭旧连接并记录原因。 */
static void host_reset(int reason)
{
    (void)close_session_();
    APP_LOGW(TAG, "NimBLE Host reset reason=%d", reason);
}

static void host_task(void *argument)
{
    (void)argument;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static esp_err_t net_ble_notify(const uint8_t *bytes, size_t length, uint32_t generation)
{
    const uint16_t connection = net_ble_session_claim_connection(generation);
    if (connection == BLE_HS_CONN_HANDLE_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint16_t mtu = prv_sync_negotiated_mtu(connection);
    if (bytes == NULL || length == 0U || net_ble_session_connection() == BLE_HS_CONN_HANDLE_NONE ||
        !net_ble_session_subscribed() || mtu < DESK_BLE_ATT_MTU_MIN_BYTES || length > (size_t)(mtu - 3U)) {
        return ESP_ERR_INVALID_STATE;
    }
    struct os_mbuf *packet = ble_hs_mbuf_from_flat(bytes, (uint16_t)length);
    if (generation != net_ble_session_generation()) {
        if (packet != NULL) {
            os_mbuf_free_chain(packet);
        }
        return ESP_ERR_INVALID_STATE;
    }
    int status =
        packet != NULL ? ble_gatts_notify_custom(connection, net_ble_gatt_response_handle(), packet) : BLE_HS_ENOMEM;
    // 缓冲不足由上层在本条消息的有限预算内重试，避免把半条分片消息提交给对端。
    if (status == BLE_HS_ENOMEM) {
        if (!notify_exhaustion_logged_) {
            notify_exhaustion_logged_ = true;
            APP_LOGW(
                TAG, "BLE notify buffers exhausted length=%u mtu=%u buffers_free=%d buffers_total=%d", (unsigned)length,
                (unsigned)mtu, os_msys_num_free(), os_msys_count());
        }
        return ESP_ERR_NO_MEM;
    }
    notify_exhaustion_logged_ = false;
    if (status != 0) {
        APP_LOGW(
            TAG, "BLE notify failed status=%d length=%u mtu=%u buffers_free=%d buffers_total=%d", status,
            (unsigned)length, (unsigned)mtu, os_msys_num_free(), os_msys_count());
        return ESP_FAIL;
    }
    return ESP_OK;
}

/** @brief 单生产者提交独立帧副本。仅代表入槽，不代表 SDK 或对端确认。 */
esp_err_t net_ble_host_submit_notify(const uint8_t *bytes, size_t length, uint32_t generation)
{
    if (!atomic_load(&io_.open) || generation != net_ble_session_generation())
        return ESP_ERR_INVALID_STATE;
    if (!bytes || !length || length > sizeof(io_.bytes))
        return ESP_ERR_INVALID_SIZE;
    if (atomic_load(&io_.state) != IO_IDLE)
        return ESP_ERR_NO_MEM;
    memcpy(io_.bytes, bytes, length);
    io_.length     = length;
    io_.generation = generation;
    atomic_store(&io_.state, IO_QUEUED);
    if (!wake_host()) {
        int queued = IO_QUEUED;
        if (atomic_compare_exchange_strong(&io_.state, &queued, IO_IDLE))
            return ESP_ERR_NO_MEM;
        // 已入队的维护事件抢先领取了这一帧，不能报告失败并重发。
    }
    return ESP_OK;
}

/** @brief 唯一 Host 消费者；在 SDK 返回之后才发布结果和完成时刻。 */
static void io_host_event(struct ble_npl_event *event)
{
    if (!atomic_load(&io_.open))
        return;
    int queued = IO_QUEUED;
    if (atomic_compare_exchange_strong(&io_.state, &queued, IO_ACTIVE)) {
        io_.result    = net_ble_notify(io_.bytes, io_.length, io_.generation);
        io_.completed = (uint32_t)(esp_timer_get_time() / 1000);
        atomic_store(&io_.state, IO_DONE);
    }
    if (atomic_exchange(&io_.drain, false)) {
        uint32_t generation = 0;
        if (net_ble_unpair_phase(&generation) == NET_BLE_UNPAIR_DRAINING && host_tx_idle())
            host_tx_drained(generation);
    }
    if (atomic_exchange(&io_.maintenance, false))
        unpair_host_event(event);
}

/** @brief 只有一个直接协议所有者可领取；槽的生命周期覆盖实际 SDK 调用。 */
bool net_ble_host_take_notify(esp_err_t *result, uint32_t *completed)
{
    if (!result || !completed || atomic_load(&io_.state) != IO_DONE)
        return false;
    *result    = io_.result;
    *completed = io_.completed;
    atomic_store(&io_.state, IO_IDLE);
    return true;
}

uint16_t net_ble_negotiated_mtu(void)
{
    return atomic_load(&host_mtu_.mtu);
}

bool net_ble_can_notify(void)
{
    // 清配对维护阶段禁止周期状态和业务通知继续进入发送队列。
    if (net_ble_unpair_phase(NULL) != NET_BLE_UNPAIR_IDLE) {
        return false;
    }
    const uint16_t mtu = net_ble_negotiated_mtu();
    return net_ble_session_connection() != BLE_HS_CONN_HANDLE_NONE && net_ble_session_subscribed() &&
           mtu >= DESK_BLE_ATT_MTU_MIN_BYTES;
}

bool net_ble_can_queue_state(void)
{
    return net_ble_can_notify() && os_msys_num_free() > (int)(CONFIG_BT_NIMBLE_MSYS_2_BLOCK_COUNT + 16U);
}

const char *net_ble_device_name(void)
{
    return host_lifecycle_.device_name;
}

#if CONFIG_APP_ENABLE_BLE_MESH
/* 加载工厂 Mesh 地址并设为随机身份，再启动 Mesh；直连公共地址不受影响。 */
static esp_err_t prv_start_mesh(void)
{
    uint8_t         address[NET_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    const esp_err_t load_error                           = net_ble_mesh_address_load(address);
    if (load_error != ESP_OK) {
        APP_LOGW(TAG, "BLE Mesh disabled: factory address unavailable error=%s", esp_err_to_name(load_error));
        return load_error;
    }

    const int address_status = ble_hs_id_set_rnd(address);
    if (address_status != 0) {
        APP_LOGW(TAG, "BLE Mesh disabled: static random address set failed status=%d", address_status);
        return ESP_FAIL;
    }
    APP_LOGI(
        TAG, "BLE Mesh static random address=%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)address[5], (unsigned)address[4],
        (unsigned)address[3], (unsigned)address[2], (unsigned)address[1], (unsigned)address[0]);
    return host_lifecycle_.hooks->mesh_start();
}
#endif /* CONFIG_APP_ENABLE_BLE_MESH */

static bool stop_host_port(void)
{
    const int result = nimble_port_stop();
    if (result != 0) {
        host_lifecycle_.stop_pending = true;
        APP_LOGE(TAG, "Host stop not confirmed (%d); event retained, restart prohibited", result);
        return false;
    }
    host_lifecycle_.stop_pending = false;
    advance_session(BLE_HS_CONN_HANDLE_NONE);
    host_mtu_.mtu = BLE_ATT_MTU_DFLT;
    (void)net_ble_session_set_subscription(net_ble_session_connection(), false);
    net_ble_adv_reset();
    host_mtu_.mtu_exchange_requested = false;
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    host_mtu_.mtu_retry_pending = false;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
    ble_npl_event_deinit(&host_maintenance_.unpair_event);
    nimble_port_deinit();
    reset_unpair_();
    return true;
}

esp_err_t net_ble_host_start(const net_ble_host_hooks_t *hooks)
{
    if (!hooks || !hooks->session_changed || !hooks->identity || !hooks->receive || !hooks->request_state ||
        !hooks->direct_start || !hooks->direct_stop || !hooks->mesh_start || !hooks->mesh_stop || !hooks->mesh_status ||
        !hooks->mesh_link) {
        return ESP_ERR_INVALID_ARG;
    }
    if (host_lifecycle_.stop_pending || (host_lifecycle_.hooks && host_lifecycle_.hooks != hooks)) {
        return ESP_ERR_INVALID_STATE;
    }
    host_lifecycle_.hooks = hooks;
    if (host_lifecycle_.started) {
        return ESP_OK;
    }
    bool is_mesh_ready = false;
    // 重启不继承上次维护阶段，NPL 事件必须在 nimble_port_init 后才可初始化。
    reset_unpair_();
    uint8_t mac[6];
    if (!platform_bt_address(mac)) {
        return ESP_FAIL;
    }
    const int name_length = snprintf(
        host_lifecycle_.device_name, sizeof(host_lifecycle_.device_name), "OD_%02X%02X%02X%02X%02X%02X",
        (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    if (name_length < 0 || (size_t)name_length >= sizeof(host_lifecycle_.device_name)) {
        APP_LOGE(
            TAG, "Device name formatting failed length=%d capacity=%u", name_length,
            (unsigned)sizeof(host_lifecycle_.device_name));
        return ESP_FAIL;
    }
    host_lifecycle_.sync_signal = xSemaphoreCreateBinaryStatic(&host_lifecycle_.sync_storage);
    if (host_lifecycle_.sync_signal == NULL || nimble_port_init() != ESP_OK) {
        return ESP_FAIL;
    }
#if CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50
    bt_mesh_gatts_svcs_add();
    APP_LOGI(TAG, "BLE Mesh GATT services registered before host start");
#else
    ble_svc_gap_init();
    ble_svc_gatt_init();
#endif /* CONFIG_APP_ENABLE_BLE_MESH && CONFIG_BLE_MESH_USE_BLE_50 */
    if (ble_svc_gap_device_name_set(host_lifecycle_.device_name) != 0) {
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_att_set_preferred_mtu(512U);
    ble_hs_cfg.sync_cb           = host_sync;
    ble_hs_cfg.reset_cb          = host_reset;
    ble_hs_cfg.store_status_cb   = ble_store_util_status_rr;
    ble_hs_cfg.sm_bonding        = 1;
    ble_hs_cfg.sm_sc             = 1;
    ble_hs_cfg.sm_our_key_dist   = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    if (!net_ble_gatt_register(&gatt_port_)) {
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_npl_event_init(&host_maintenance_.unpair_event, io_host_event, NULL);
    atomic_store(&io_.maintenance, false);
    atomic_store(&io_.drain, false);
    atomic_store(&io_.state, IO_IDLE);
    atomic_store(&io_.open, true);
    if (host_lifecycle_.hooks->direct_start() != ESP_OK) {
        atomic_store(&io_.open, false);
        ble_npl_event_deinit(&host_maintenance_.unpair_event);
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_store_config_init();
    APP_LOGD(TAG, "BLE unpair state initialized event_bytes=%u", (unsigned)sizeof(host_maintenance_.unpair_event));
    nimble_port_freertos_init(host_task);
    if (xSemaphoreTake(host_lifecycle_.sync_signal, pdMS_TO_TICKS(BLE_HOST_SYNC_TIMEOUT_MS)) != pdTRUE) {
        atomic_store(&io_.open, false);
        host_lifecycle_.hooks->direct_stop();
        (void)stop_host_port();
        return ESP_ERR_TIMEOUT;
    }
#if CONFIG_APP_ENABLE_BLE_MESH
    const uint16_t  direct_preferred_mtu = ble_att_preferred_mtu();
    const esp_err_t mesh_error           = prv_start_mesh();
    host_lifecycle_.hooks->mesh_status(mesh_error);
    const int mtu_result = ble_att_set_preferred_mtu(direct_preferred_mtu);
    if (mtu_result != 0) {
        APP_LOGW(TAG, "BLE preferred MTU restore failed result=%d mtu=%u", mtu_result, (unsigned)direct_preferred_mtu);
    }
    is_mesh_ready = mesh_error == ESP_OK;
    if (!is_mesh_ready) {
        APP_LOGW(TAG, "BLE Mesh startup failed; direct GATT remains available");
    }
#else
    APP_LOGI(TAG, "BLE Mesh disabled by build configuration");
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
    if (start_advertising() != 0) {
#if CONFIG_APP_ENABLE_BLE_MESH
        host_lifecycle_.hooks->mesh_stop();
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
        atomic_store(&io_.open, false);
        host_lifecycle_.hooks->direct_stop();
        // 先等 Host 退出，再释放新增的 NPL 事件；失败回滚与正常停止保持对称。
        (void)stop_host_port();
        return ESP_FAIL;
    }
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    host_lifecycle_.started = true;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
#if CONFIG_APP_ENABLE_BLE_MESH
    APP_LOGI(TAG, "BLE started name=%s mode=%s", host_lifecycle_.device_name, is_mesh_ready ? "direct+mesh" : "direct");
#else
    APP_LOGI(TAG, "BLE started name=%s direct", host_lifecycle_.device_name);
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
    return ESP_OK;
}

void net_ble_host_stop(void)
{
    if (host_lifecycle_.stop_pending) {
        (void)stop_host_port();
        return;
    }
    if (!host_lifecycle_.started) {
        return;
    }
    // 先拒绝新手势，Host 停止后再复位维护状态。
    portENTER_CRITICAL(&host_maintenance_.unpair_lock);
    host_lifecycle_.started = false;
    portEXIT_CRITICAL(&host_maintenance_.unpair_lock);
#if CONFIG_APP_ENABLE_BLE_MESH
    host_lifecycle_.hooks->mesh_stop();
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
    atomic_store(&io_.open, false);
    host_lifecycle_.hooks->direct_stop();
    (void)stop_host_port();
}
