/**
 * @file od2_motor_console.h
 * @brief 注册 A 的原厂电机诊断命令。
 */
#pragma once
#include "od2_console_contract.h"
od2_status_t od2_m0603_driver_adapter_register_console(od2_console_register_fn register_command);
