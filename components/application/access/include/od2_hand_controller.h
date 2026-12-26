/**
 * @file od2_hand_controller.h
 * @brief 声明手控器服务生命周期。
 */
#pragma once

#include "od2_status.h"

od2_status_t od2_hand_controller_start(void);
void         od2_hand_controller_stop(void);
