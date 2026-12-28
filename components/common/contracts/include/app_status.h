/** @file app_status.h @brief OD2 公共结果；平台扩展错误按原始数值透传。 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 与既有线上/设备结果 ABI 相同，非零表示失败。 */
typedef int app_status_t;
enum {
    APP_OK                   = 0,
    APP_FAIL                 = -1,
    APP_ERR_NO_MEM           = 0x101,
    APP_ERR_INVALID_ARG      = 0x102,
    APP_ERR_INVALID_STATE    = 0x103,
    APP_ERR_INVALID_SIZE     = 0x104,
    APP_ERR_NOT_FOUND        = 0x105,
    APP_ERR_NOT_SUPPORTED    = 0x106,
    APP_ERR_TIMEOUT          = 0x107,
    APP_ERR_INVALID_RESPONSE = 0x108,
    APP_ERR_INVALID_CRC      = 0x109,
    APP_ERR_INVALID_VERSION  = 0x10A,
    APP_ERR_INVALID_MAC      = 0x10B,
    APP_ERR_NOT_FINISHED     = 0x10C,
    APP_ERR_NOT_ALLOWED      = 0x10D,
};

/** @brief 返回平台诊断文本；不可将文本用作控制判定。 */
const char *app_status_name(app_status_t status);

#ifdef __cplusplus
}
#endif
