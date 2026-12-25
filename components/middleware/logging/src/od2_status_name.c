/** @file od2_status_name.c @brief 诊断文本使用原平台的完整错误名称表，包括未建模扩展码。 */
#include "esp_err.h"
#include "od2_status.h"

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
