/**
 * @file od2_platform.h
 * @brief 声明 OD2 板级初始化入口。
 */
#ifndef OD2_PLATFORM_H
#define OD2_PLATFORM_H

#include "od2_board.h"

od2_platform_init_result_t od2_platform_init(void);
void                       od2_platform_tray_bridge_safe(void);

#endif /* !OD2_PLATFORM_H */
