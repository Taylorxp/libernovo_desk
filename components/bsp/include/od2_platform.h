/**
 * @file od2_platform.h
 * @brief 声明 OD2 板级初始化入口。
 */
#pragma once

#include "od2_board.h"

od2_platform_init_result_t od2_platform_init(void);
void                       od2_platform_tray_bridge_safe(void);
