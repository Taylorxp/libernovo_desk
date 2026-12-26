/** @file od2_device_diagnostics.h @brief Device 执行边界提供只读诊断值。 */
#pragma once

#include "od2_device_diagnostic_contract.h"

/** @brief 复制已有设备快照；仅调用读取接口。 @param[out] out 诊断值，NULL 无操作。 */
void od2_device_diagnostics_read(od2_device_diagnostic_t *out);
