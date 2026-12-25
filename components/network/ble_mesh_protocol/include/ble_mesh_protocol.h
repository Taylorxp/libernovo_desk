/**
 * @file ble_mesh_protocol.h
 * @brief BLE Mesh 档位 Vendor Model 的固定长度 payload 编解码接口。
 */

#ifndef BLE_MESH_PROTOCOL_H
#define BLE_MESH_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_MESH_GEAR_PAYLOAD_LEN      7U
#define BLE_MESH_GEAR_PAYLOAD_LEN_BYTE 0x07U
#define BLE_MESH_GEAR_CMD_SET          0x01U
#define BLE_MESH_GEAR_CMD_STATUS       0x02U
#define BLE_MESH_GEAR_MIN              1U
#define BLE_MESH_GEAR_MAX              4U

typedef enum ble_mesh_gear_packet_kind {
    BLE_MESH_GEAR_PACKET_SET    = BLE_MESH_GEAR_CMD_SET,
    BLE_MESH_GEAR_PACKET_STATUS = BLE_MESH_GEAR_CMD_STATUS,
} ble_mesh_gear_packet_kind_t;

typedef struct ble_mesh_gear_packet {
    ble_mesh_gear_packet_kind_t kind;
    uint32_t                    tid;
    uint8_t                     gear;
} ble_mesh_gear_packet_t;

/** @brief 判断档位是否在协议允许范围内。 */
bool ble_mesh_gear_is_valid(uint8_t gear);

/**
 * @brief 严格解析七字节档位 payload。
 * @param payload payload 缓冲区。
 * @param length 实际 payload 长度。
 * @param packet 解析结果。
 * @return 合法且成功写入 packet 时返回 true。
 */
bool ble_mesh_gear_decode(const uint8_t *payload, size_t length, ble_mesh_gear_packet_t *packet);

/**
 * @brief 编码设置或状态 payload。
 * @param kind BLE_MESH_GEAR_PACKET_SET 或 BLE_MESH_GEAR_PACKET_STATUS。
 * @param tid 32 位小端 TID。
 * @param gear 档位 1..4。
 * @param payload 输出缓冲区，容量至少 BLE_MESH_GEAR_PAYLOAD_LEN。
 * @return 参数合法时返回 true。
 */
bool ble_mesh_gear_encode(
    ble_mesh_gear_packet_kind_t kind, uint32_t tid, uint8_t gear, uint8_t *payload, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif /* !BLE_MESH_PROTOCOL_H */
