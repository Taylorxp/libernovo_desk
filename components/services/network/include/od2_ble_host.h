/**
 * @file od2_ble_host.h
 * @brief NimBLE/GATT/广播/工厂地址边界；Host 回调只向固定接入口提交工作。
 */
#pragma once
#include "od2_status.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct od2_ble_host_hooks {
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
