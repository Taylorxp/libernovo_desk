/**
 * @file od2_ble_host.h
 * @brief NimBLE/GATT/广播/工厂地址边界；Host 回调只向固定接入口提交工作。
 */
#ifndef OD2_BLE_HOST_H
#define OD2_BLE_HOST_H
#include "od2_status.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct {
    void (*session_changed)(uint32_t session);
    od2_status_t (*identity)(uint8_t *bytes, size_t capacity, size_t *length);
    od2_status_t (*receive)(const uint8_t *bytes, size_t length);
    void (*request_state)(void);
    od2_status_t (*direct_start)(void);
    void (*direct_stop)(void);
    od2_status_t (*mesh_start)(void);
    void (*mesh_stop)(void);
    void (*mesh_link)(bool connected);
    void (*mesh_status)(od2_status_t result);
} od2_ble_host_hooks_t;
od2_status_t od2_ble_host_start(const od2_ble_host_hooks_t *hooks);
void         od2_ble_host_stop(void);
od2_status_t od2_ble_host_request_unpair(void);
/** Mesh 工厂随机静态地址固定为 6 字节，按蓝牙空中传输顺序保存。 */
enum {
    OD2_BLE_MESH_ADDRESS_LENGTH = 6U,
};

od2_status_t od2_ble_host_submit_notify(const uint8_t *bytes, size_t length, uint32_t generation);
bool         od2_ble_host_take_notify(od2_status_t *result, uint32_t *completed);
uint16_t     od2_ble_negotiated_mtu(void);
bool         od2_ble_can_notify(void);
/** 周期状态仅在通知缓冲余量充足时入队，避免占满关键回执所需内存。 */
bool od2_ble_can_queue_state(void);
/** 临界区保护阶段与代次，协议任务推进通知，Host 执行断线和删除。 */
typedef enum {
    OD2_BLE_UNPAIR_IDLE,
    OD2_BLE_UNPAIR_PREPARING,
    OD2_BLE_UNPAIR_READY,
    OD2_BLE_UNPAIR_DRAINING,
    OD2_BLE_UNPAIR_CLEARING,
    OD2_BLE_UNPAIR_SETTLING,
} od2_ble_unpair_phase_t;
/** 原子读取阶段与可选代次输出，generation 可为 NULL。 */
od2_ble_unpair_phase_t od2_ble_unpair_phase(uint32_t *generation);
/** 单次通知入队后进入发送队列排空阶段。 */
void od2_ble_unpair_notification_sent(uint32_t generation);
/** 查询当前连接是否已无待发送或控制器未完成的数据包。 */
void od2_ble_unpair_check_drain(void);
/** 配对清理后的静默窗口结束后恢复直连广播。 */
void od2_ble_unpair_advertising_resume(uint32_t generation);
/** 仅协议任务投递 Host 维护事件，用于准备广播和断线删除重试。 */
void od2_ble_unpair_kick(uint32_t generation);
/** MTU 尚不足以发送时保留本轮状态，由协议任务稍后重试。 */
void od2_ble_unpair_defer(uint32_t generation);
/** 通知失败或发送队列排空超时恢复广播并保留本地密钥。 */
void od2_ble_unpair_cancel(uint32_t generation);
/** 由手控器原子消费一次本地密钥删除成功提示。 */
uint32_t od2_ble_host_take_unpair_success(void);
/** Host 维护事件同时处理准备、超时恢复和资源统计。 */
void od2_ble_log_host_resources(void);
/** 协议任务按截止时间触发已加密连接的 MTU 重试。 */
void        od2_ble_mtu_poll(uint32_t now_ms);
const char *od2_ble_device_name(void);

/**
 * @brief 从 NVS 读取并校验工厂分配的 Mesh 随机静态地址。
 * @param[out] address 接收 6 字节蓝牙地址。
 * @return 读取并校验成功返回 `OD2_OK`，缺失、长度不符或地址非法时返回对应错误。
 */
od2_status_t od2_ble_mesh_address_load(uint8_t *address);
/**
 * @brief 校验并持久化工厂分配的 Mesh 随机静态地址。
 * @param[in] address 6 字节蓝牙随机静态地址。
 * @return 写入并提交成功返回 `OD2_OK`，地址非法或 NVS 操作失败时返回对应错误。
 */
od2_status_t od2_ble_mesh_address_save(const uint8_t *address);

uint32_t od2_ble_session_generation(void);

#endif /* !OD2_BLE_HOST_H */
