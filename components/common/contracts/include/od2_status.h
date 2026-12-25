/** @file od2_status.h @brief OD2 公共结果；平台扩展错误按原始数值透传。 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 与既有线上/设备结果 ABI 相同，非零表示失败。 */
typedef int od2_status_t;
enum {
    OD2_OK                   = 0,
    OD2_FAIL                 = -1,
    OD2_ERR_NO_MEM           = 0x101,
    OD2_ERR_INVALID_ARG      = 0x102,
    OD2_ERR_INVALID_STATE    = 0x103,
    OD2_ERR_INVALID_SIZE     = 0x104,
    OD2_ERR_NOT_FOUND        = 0x105,
    OD2_ERR_NOT_SUPPORTED    = 0x106,
    OD2_ERR_TIMEOUT          = 0x107,
    OD2_ERR_INVALID_RESPONSE = 0x108,
    OD2_ERR_INVALID_CRC      = 0x109,
    OD2_ERR_INVALID_VERSION  = 0x10A,
    OD2_ERR_INVALID_MAC      = 0x10B,
    OD2_ERR_NOT_FINISHED     = 0x10C,
    OD2_ERR_NOT_ALLOWED      = 0x10D,
};

/** @brief 返回平台诊断文本；不可将文本用作控制判定。 */
const char *od2_status_name(od2_status_t status);

#ifdef __cplusplus
}
#endif
