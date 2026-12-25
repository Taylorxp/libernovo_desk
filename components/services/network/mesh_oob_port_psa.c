/** @file mesh_oob_port_psa.c @brief 使用 PSA 的标准 HMAC 计算接口，密钥与 UUID 由产品协议提供。 */
#include "mesh_oob_port.h"
#include "psa/crypto.h"
#include <string.h>
bool mesh_oob_port_compute(const uint8_t *key, size_t key_size, const uint8_t uuid[16], uint8_t out[16])
{
    uint8_t              digest[32];
    size_t               digest_length = 0U;
    psa_key_id_t         key_id        = 0;
    psa_key_attributes_t attributes    = PSA_KEY_ATTRIBUTES_INIT;

    if (key == NULL || key_size == 0U || uuid == NULL || out == NULL) {
        return false;
    }

    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attributes, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_set_key_type(&attributes, PSA_KEY_TYPE_HMAC);
    psa_set_key_bits(&attributes, key_size * 8U);

    psa_status_t status = psa_import_key(&attributes, key, key_size, &key_id);
    psa_reset_key_attributes(&attributes);
    if (status != PSA_SUCCESS) {
        return false;
    }

    status = psa_mac_compute(key_id, PSA_ALG_HMAC(PSA_ALG_SHA_256), uuid, 16U, digest, sizeof(digest), &digest_length);
    const psa_status_t destroy_status = psa_destroy_key(key_id);
    if (status != PSA_SUCCESS || destroy_status != PSA_SUCCESS || digest_length != sizeof(digest)) {
        return false;
    }

    memcpy(out, digest, 16U);
    return true;
}
