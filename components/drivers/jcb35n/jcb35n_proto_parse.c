/**
 * @file jcb35n_proto_parse.c
 * @brief JCB35N 响应同步、校验和与原始解码。
 */

#include "jcb35n_proto.h"

#include <stddef.h>

#define JCB35N_PROTO_HEADER_FIRST    0xF2U /**< 响应帧头第一字节。 */
#define JCB35N_PROTO_HEADER_SECOND   0xF2U /**< 响应帧头第二字节。 */
#define JCB35N_PROTO_FRM_TAIL        0x7EU /**< 响应帧尾。 */
#define JCB35N_PROTO_FUNCTION_HEIGHT 0x01U /**< 高度显示功能码。 */
#define JCB35N_PROTO_FUNCTION_ERR    0x02U /**< 错误显示功能码。 */

static void decode_sts(const uint8_t *frm, uint8_t function, uint8_t payload_sz, jcb35n_proto_sts_t *sts)
{
    *sts = (jcb35n_proto_sts_t){ 0 };
    if (function == JCB35N_PROTO_FUNCTION_HEIGHT && payload_sz >= 3U) {
        sts->height_valid   = true;
        sts->curr_height_mm = (int32_t)(((uint16_t)frm[4] << 8U) | (uint16_t)frm[5]);
        sts->memory_flags   = frm[6];
    } else if (function == JCB35N_PROTO_FUNCTION_ERR && payload_sz >= 1U) {
        sts->err_valid = true;
        sts->raw_err   = frm[4];
    } else {
        sts->raw_state = function;
    }
}

jcb35n_proto_parse_res_t
jcb35n_proto_parse_resp(const uint8_t *dat, uint8_t size, uint8_t *consumed, jcb35n_proto_sts_t *sts)
{
    if (dat == NULL || consumed == NULL || sts == NULL) {
        return JCB35N_PROTO_PARSE_INCOMPLETE;
    }
    *consumed = 0U;

    uint8_t offset = 0U;
    while ((uint16_t)offset + 6U <= size) {
        if (dat[offset] == JCB35N_PROTO_HEADER_FIRST && dat[offset + 1U] == JCB35N_PROTO_HEADER_SECOND) {
            break;
        }
        ++offset;
    }
    if (offset > 0U) {
        *consumed = offset;
        return JCB35N_PROTO_PARSE_SKIPPED;
    }
    if ((uint16_t)offset + 6U > size) {
        return JCB35N_PROTO_PARSE_INCOMPLETE;
    }

    const uint8_t  function   = dat[2];
    const uint8_t  payload_sz = dat[3];
    const uint16_t frm_sz     = (uint16_t)payload_sz + 6U;
    if (frm_sz > size) {
        return JCB35N_PROTO_PARSE_INCOMPLETE;
    }
    if (dat[frm_sz - 1U] != JCB35N_PROTO_FRM_TAIL) {
        *consumed = 1U;
        return JCB35N_PROTO_PARSE_SKIPPED;
    }

    uint8_t sum = 0U;
    for (uint16_t idx = 2U; idx < frm_sz - 2U; ++idx) {
        sum = (uint8_t)(sum + dat[idx]);
    }
    *consumed = (uint8_t)frm_sz;
    if (sum != dat[frm_sz - 2U]) {
        return JCB35N_PROTO_PARSE_SKIPPED;
    }

    decode_sts(dat, function, payload_sz, sts);
    return JCB35N_PROTO_PARSE_DONE;
}
