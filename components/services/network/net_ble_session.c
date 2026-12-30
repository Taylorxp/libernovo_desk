/** @file net_ble_session.c @brief 连接代次的单写者事实与跨线程短锁读取。 */
#include "net_ble_session.h"
#include "freertos/FreeRTOS.h"
#include "host/ble_hs.h"
static uint16_t     connection_ = BLE_HS_CONN_HANDLE_NONE;
static bool         response_subscribed_;
static portMUX_TYPE session_lock_ = portMUX_INITIALIZER_UNLOCKED;
static uint32_t     generation_;

uint32_t net_ble_session_generation(void)
{
    portENTER_CRITICAL(&session_lock_);
    const uint32_t generation = generation_;
    portEXIT_CRITICAL(&session_lock_);
    return generation;
}
uint16_t net_ble_session_connection(void)
{
    portENTER_CRITICAL(&session_lock_);
    const uint16_t connection = connection_;
    portEXIT_CRITICAL(&session_lock_);
    return connection;
}
bool net_ble_session_subscribed(void)
{
    portENTER_CRITICAL(&session_lock_);
    const bool subscribed = response_subscribed_;
    portEXIT_CRITICAL(&session_lock_);
    return subscribed;
}

uint32_t net_ble_session_advance(uint16_t connection)
{
    portENTER_CRITICAL(&session_lock_);
    connection_          = connection;
    response_subscribed_ = false;
    const uint32_t next  = ++generation_;
    portEXIT_CRITICAL(&session_lock_);
    return next;
}

bool net_ble_session_set_subscription(uint16_t connection, bool enabled)
{
    portENTER_CRITICAL(&session_lock_);
    const bool valid = connection == connection_;
    if (valid)
        response_subscribed_ = enabled && connection != BLE_HS_CONN_HANDLE_NONE;
    portEXIT_CRITICAL(&session_lock_);
    return valid;
}

uint16_t net_ble_session_claim_connection(uint32_t generation)
{
    portENTER_CRITICAL(&session_lock_);
    const uint16_t connection = generation == generation_ ? connection_ : BLE_HS_CONN_HANDLE_NONE;
    portEXIT_CRITICAL(&session_lock_);
    return connection;
}
