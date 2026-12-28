/**
 * @file app_mechanics.h
 * @brief OD2 产品机械范围；独立于板级引脚和设备线协议。
 */
#pragma once

/** 桌面反馈和定高命令允许的高度范围，单位毫米。 */
#define APP_DESK_HEIGHT_MIN_MM 630
#define APP_DESK_HEIGHT_MAX_MM 1221

/** 正常命令允许的最大外伸位置，单位毫米。 */
#define APP_TRAY_COMMAND_MAX_MM 225.0F
/** 结构机械极限，仅由外伸堵转分类使用，单位毫米。 */
#define APP_TRAY_STRUCTURAL_MAX_MM 230.0F
