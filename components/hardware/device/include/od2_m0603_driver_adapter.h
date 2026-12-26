/**
 * @file od2_m0603_driver_adapter.h
 * @brief 组合根向小桌板应用提供 M0603 驱动描述。
 */
#pragma once

#include "od2_keyboard_device_contract.h"

struct osal_worker;

const od2_keyboard_driver_t *od2_m0603_driver_adapter_get(const struct osal_worker *worker);
