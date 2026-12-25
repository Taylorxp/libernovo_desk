/**
 * @file mesh_uuid.c
 * @brief 使用与配网器一致的 HMAC-SHA256 规则派生 BLE Mesh Static OOB。
 */

#include "mesh_uuid.h"

#include "mesh_oob_port.h"

/* 配网器和 Node 必须使用相同派生密钥，否则会在认证阶段失败。 */
static const uint8_t s_static_oob_derivation_key[] = {
    0x8d, 0x42, 0x1f, 0x9a, 0x73, 0xc6, 0x0e, 0xb5, 0x2a, 0xf1, 0x64, 0x38, 0x97, 0xd0, 0x5b, 0xec,
    0x11, 0x7a, 0x4c, 0x86, 0xe2, 0x39, 0xaf, 0x54, 0xc8, 0x0b, 0x65, 0xd3, 0x2e, 0x90, 0xf7, 0x1d,
};

/* 使用完整 UUID 计算摘要，仅输出协议要求的十六字节 Static OOB。 */
bool od2_mesh_derive_static_oob(const uint8_t uuid[OD2_MESH_UUID_LENGTH], uint8_t oob[OD2_MESH_STATIC_OOB_LENGTH])
{
    return mesh_oob_port_compute(s_static_oob_derivation_key, sizeof(s_static_oob_derivation_key), uuid, oob);
}
