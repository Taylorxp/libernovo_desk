/**
 * @file ble_mesh_protocol.c
 * @brief BLE Mesh 档位 payload 编解码实现。
 */

#include "ble_mesh_protocol.h"

bool ble_mesh_gear_is_valid(uint8_t gear)
{
    return gear >= BLE_MESH_GEAR_MIN && gear <= BLE_MESH_GEAR_MAX;
}

bool ble_mesh_gear_decode(const uint8_t *payload, size_t length, ble_mesh_gear_packet_t *packet)
{
    if (payload == NULL || packet == NULL || length != BLE_MESH_GEAR_PAYLOAD_LEN ||
        payload[0] != BLE_MESH_GEAR_PAYLOAD_LEN_BYTE ||
        (payload[5] != BLE_MESH_GEAR_CMD_SET && payload[5] != BLE_MESH_GEAR_CMD_STATUS) ||
        !ble_mesh_gear_is_valid(payload[6])) {
        return false;
    }

    packet->tid = (uint32_t)payload[1] | ((uint32_t)payload[2] << 8U) | ((uint32_t)payload[3] << 16U) |
                  ((uint32_t)payload[4] << 24U);
    packet->kind = (payload[5] == BLE_MESH_GEAR_CMD_SET) ? BLE_MESH_GEAR_PACKET_SET : BLE_MESH_GEAR_PACKET_STATUS;
    packet->gear = payload[6];
    return true;
}

bool ble_mesh_gear_encode(
    ble_mesh_gear_packet_kind_t kind, uint32_t tid, uint8_t gear, uint8_t *payload, size_t capacity)
{
    if (payload == NULL || capacity < BLE_MESH_GEAR_PAYLOAD_LEN ||
        (kind != BLE_MESH_GEAR_PACKET_SET && kind != BLE_MESH_GEAR_PACKET_STATUS) || !ble_mesh_gear_is_valid(gear)) {
        return false;
    }

    payload[0] = BLE_MESH_GEAR_PAYLOAD_LEN_BYTE;
    payload[1] = (uint8_t)(tid & 0xffU);
    payload[2] = (uint8_t)((tid >> 8U) & 0xffU);
    payload[3] = (uint8_t)((tid >> 16U) & 0xffU);
    payload[4] = (uint8_t)((tid >> 24U) & 0xffU);
    payload[5] = (uint8_t)kind;
    payload[6] = gear;
    return true;
}
