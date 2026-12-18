/**
 * @file mesh_uuid.c
 * @brief 使用与配网器一致的 HMAC-SHA256 规则派生 BLE Mesh Static OOB。
 */

#include "mesh_uuid.h"

#include <string.h>

#include "psa/crypto.h"

/* 配网器和 Node 必须使用相同派生密钥，否则会在认证阶段失败。 */
static const uint8_t s_static_oob_derivation_key[] = {
    0x8d, 0x42, 0x1f, 0x9a, 0x73, 0xc6, 0x0e, 0xb5,
    0x2a, 0xf1, 0x64, 0x38, 0x97, 0xd0, 0x5b, 0xec,
    0x11, 0x7a, 0x4c, 0x86, 0xe2, 0x39, 0xaf, 0x54,
    0xc8, 0x0b, 0x65, 0xd3, 0x2e, 0x90, 0xf7, 0x1d,
};

/* 使用完整 UUID 计算摘要，仅输出协议要求的十六字节 Static OOB。 */
bool od2_mesh_derive_static_oob(const uint8_t uuid[OD2_MESH_UUID_LENGTH],
                                uint8_t oob[OD2_MESH_STATIC_OOB_LENGTH])
{
    uint8_t digest[32];
    size_t digest_length = 0U;
    psa_key_id_t key_id = 0;
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;

    if (uuid == NULL || oob == NULL) {
        return false;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attributes, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_set_key_type(&attributes, PSA_KEY_TYPE_HMAC);
    psa_set_key_bits(&attributes, sizeof(s_static_oob_derivation_key) * 8U);

    psa_status_t status = psa_import_key(&attributes, s_static_oob_derivation_key,
                                         sizeof(s_static_oob_derivation_key), &key_id);
    psa_reset_key_attributes(&attributes);
    if (status != PSA_SUCCESS) {
        return false;
    }

    status = psa_mac_compute(key_id, PSA_ALG_HMAC(PSA_ALG_SHA_256), uuid, OD2_MESH_UUID_LENGTH,
                             digest, sizeof(digest), &digest_length);
    const psa_status_t destroy_status = psa_destroy_key(key_id);
    if (status != PSA_SUCCESS || destroy_status != PSA_SUCCESS || digest_length != sizeof(digest)) {
        return false;
    }

    memcpy(oob, digest, OD2_MESH_STATIC_OOB_LENGTH);
    return true;
}
