/**
 * @file od2_hand_controller.h
 * @brief 声明手控器服务生命周期。
 */
#pragma once

#include "od2_device_ports.h"
#include "od2_status.h"

od2_status_t od2_hand_controller_start(const od2_keypad_port_t *port);
void         od2_hand_controller_stop(void);
