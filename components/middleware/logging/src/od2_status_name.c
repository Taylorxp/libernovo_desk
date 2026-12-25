/** @file od2_status_name.c @brief 诊断文本使用原平台的完整错误名称表，包括未建模扩展码。 */
#include "od2_status.h"

#if defined(ESP_PLATFORM)
#include "esp_err.h"

_Static_assert((int)OD2_OK == (int)ESP_OK, "OD2 status ABI: OK");
_Static_assert((int)OD2_FAIL == (int)ESP_FAIL, "OD2 status ABI: FAIL");
_Static_assert((int)OD2_ERR_NO_MEM == (int)ESP_ERR_NO_MEM, "OD2 status ABI: ERR_NO_MEM");
_Static_assert((int)OD2_ERR_INVALID_ARG == (int)ESP_ERR_INVALID_ARG, "OD2 status ABI: ERR_INVALID_ARG");
_Static_assert((int)OD2_ERR_INVALID_STATE == (int)ESP_ERR_INVALID_STATE, "OD2 status ABI: ERR_INVALID_STATE");
_Static_assert((int)OD2_ERR_INVALID_SIZE == (int)ESP_ERR_INVALID_SIZE, "OD2 status ABI: ERR_INVALID_SIZE");
_Static_assert((int)OD2_ERR_NOT_FOUND == (int)ESP_ERR_NOT_FOUND, "OD2 status ABI: ERR_NOT_FOUND");
_Static_assert((int)OD2_ERR_NOT_SUPPORTED == (int)ESP_ERR_NOT_SUPPORTED, "OD2 status ABI: ERR_NOT_SUPPORTED");
_Static_assert((int)OD2_ERR_TIMEOUT == (int)ESP_ERR_TIMEOUT, "OD2 status ABI: ERR_TIMEOUT");
_Static_assert((int)OD2_ERR_INVALID_RESPONSE == (int)ESP_ERR_INVALID_RESPONSE, "OD2 status ABI: ERR_INVALID_RESPONSE");
_Static_assert((int)OD2_ERR_INVALID_CRC == (int)ESP_ERR_INVALID_CRC, "OD2 status ABI: ERR_INVALID_CRC");
_Static_assert((int)OD2_ERR_INVALID_VERSION == (int)ESP_ERR_INVALID_VERSION, "OD2 status ABI: ERR_INVALID_VERSION");
_Static_assert((int)OD2_ERR_INVALID_MAC == (int)ESP_ERR_INVALID_MAC, "OD2 status ABI: ERR_INVALID_MAC");
_Static_assert((int)OD2_ERR_NOT_FINISHED == (int)ESP_ERR_NOT_FINISHED, "OD2 status ABI: ERR_NOT_FINISHED");
_Static_assert((int)OD2_ERR_NOT_ALLOWED == (int)ESP_ERR_NOT_ALLOWED, "OD2 status ABI: ERR_NOT_ALLOWED");

/** @copydoc od2_status_name */
const char *od2_status_name(od2_status_t status)
{
    return esp_err_to_name(status);
}

#else
/* 主机只有通用结果，不假装具有特定 SDK 的厂商错误字典。 */
const char *od2_status_name(od2_status_t status)
{
    switch (status) {
    case OD2_OK:
        return "ESP_OK";
    case OD2_FAIL:
        return "ESP_FAIL";
    case OD2_ERR_NO_MEM:
        return "ESP_ERR_NO_MEM";
    case OD2_ERR_INVALID_ARG:
        return "ESP_ERR_INVALID_ARG";
    case OD2_ERR_INVALID_STATE:
        return "ESP_ERR_INVALID_STATE";
    case OD2_ERR_INVALID_SIZE:
        return "ESP_ERR_INVALID_SIZE";
    case OD2_ERR_NOT_FOUND:
        return "ESP_ERR_NOT_FOUND";
    case OD2_ERR_NOT_SUPPORTED:
        return "ESP_ERR_NOT_SUPPORTED";
    case OD2_ERR_TIMEOUT:
        return "ESP_ERR_TIMEOUT";
    case OD2_ERR_INVALID_RESPONSE:
        return "ESP_ERR_INVALID_RESPONSE";
    case OD2_ERR_INVALID_CRC:
        return "ESP_ERR_INVALID_CRC";
    case OD2_ERR_INVALID_VERSION:
        return "ESP_ERR_INVALID_VERSION";
    case OD2_ERR_INVALID_MAC:
        return "ESP_ERR_INVALID_MAC";
    case OD2_ERR_NOT_FINISHED:
        return "ESP_ERR_NOT_FINISHED";
    case OD2_ERR_NOT_ALLOWED:
        return "ESP_ERR_NOT_ALLOWED";
    default:
        return "UNKNOWN ERROR";
    }
}
#endif /* ESP_PLATFORM */
