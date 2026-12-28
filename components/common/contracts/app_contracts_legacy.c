/**
 * @file app_contracts_legacy.c
 * @brief 实现契约层中跨模块共用的纯换算函数。
 */
#include "app_product_limits.h"

/* 档位到母线电流遇阻阈值的唯一映射，档位越界时返回 0 供调用方拒绝。 */
uint16_t keyboard_service_stall_level_raw(uint8_t level)
{
    switch (level) {
    case 1U:
        return APP_KEYBOARD_STALL_LEVEL_1_RAW;
    case 2U:
        return APP_KEYBOARD_STALL_LEVEL_2_RAW;
    case 3U:
        return APP_KEYBOARD_STALL_LEVEL_3_RAW;
    case 4U:
        return APP_KEYBOARD_STALL_LEVEL_4_RAW;
    default:
        return 0U;
    }
}

/* 反查档位只用于状态上报，现场自定义的标定阈值不属于任何档位。 */
uint8_t keyboard_service_stall_level_from_raw(uint16_t current_raw)
{
    if (current_raw == APP_KEYBOARD_STALL_LEVEL_1_RAW) {
        return 1U;
    }
    if (current_raw == APP_KEYBOARD_STALL_LEVEL_2_RAW) {
        return 2U;
    }
    if (current_raw == APP_KEYBOARD_STALL_LEVEL_3_RAW) {
        return 3U;
    }
    if (current_raw == APP_KEYBOARD_STALL_LEVEL_4_RAW) {
        return 4U;
    }
    return 0U;
}

/* 压力膜档位到触发偏差的唯一映射，档位越界时返回 0 供调用方拒绝。 */
uint16_t pressure_level_delta_raw(uint8_t level)
{
    switch (level) {
    case 1U:
        return APP_PRESSURE_LEVEL_1_DELTA_RAW;
    case 2U:
        return APP_PRESSURE_LEVEL_2_DELTA_RAW;
    case 3U:
        return APP_PRESSURE_LEVEL_3_DELTA_RAW;
    default:
        return 0U;
    }
}

/* 反查压力膜档位只用于状态上报，自定义偏差不属于任何档位。 */
uint8_t pressure_level_from_delta_raw(uint16_t delta_raw)
{
    if (delta_raw == APP_PRESSURE_LEVEL_1_DELTA_RAW) {
        return 1U;
    }
    if (delta_raw == APP_PRESSURE_LEVEL_2_DELTA_RAW) {
        return 2U;
    }
    if (delta_raw == APP_PRESSURE_LEVEL_3_DELTA_RAW) {
        return 3U;
    }
    return 0U;
}
