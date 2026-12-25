/**
 * @file app_contracts.h
 * @brief 为复用旧 M0603B223 驱动提供最小板级标定常量。
 */
#ifndef OD2_PLATFORM_APP_CONTRACTS_H
#define OD2_PLATFORM_APP_CONTRACTS_H

#include <stdint.h>

/* M0603B223 位置换算是驱动协议的一部分，数值沿用旧驱动代码。 */
#define APP_TRAY_M0603B223_STROKE_MM              230.0F
#define APP_TRAY_M0603B223_STROKE_UM              230000LL
#define APP_TRAY_M0603B223_UM_PER_REV             114000LL
#define APP_TRAY_M0603B223_POSITION_TICKS_PER_REV 32768LL

#endif /* !OD2_PLATFORM_APP_CONTRACTS_H */
