/**
 * @file motor_console.h
 * @brief 注册 A 的原厂电机诊断命令。
 */
#pragma once
#include "app_console_contract.h"
app_status_t m0603_device_adapter_register_console(app_console_register_fn register_command);
