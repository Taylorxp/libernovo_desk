/**
 * @file hand_controller.h
 * @brief 声明手控器服务生命周期。
 */
#pragma once

#include "app_status.h"
#include "device_ports.h"

app_status_t hand_controller_start(const keypad_port_t *port);
void         hand_controller_stop(void);
