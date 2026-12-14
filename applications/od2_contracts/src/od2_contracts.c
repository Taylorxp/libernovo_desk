/**
 * @file od2_contracts.c
 * @brief 实现契约层中跨模块共用的纯换算函数。
 */
#include "od2_contracts.h"

/* 档位到 Iq 绝对阈值的唯一映射，档位越界时返回 0 供调用方拒绝。 */
uint16_t od2_keyboard_stall_level_raw(uint8_t level)
{
    switch (level) {
    case 1U:
        return OD2_KEYBOARD_STALL_LEVEL_1_RAW;
    case 2U:
        return OD2_KEYBOARD_STALL_LEVEL_2_RAW;
    case 3U:
        return OD2_KEYBOARD_STALL_LEVEL_3_RAW;
    default:
        return 0U;
    }
}

/* 反查档位只用于状态上报，现场自定义的标定阈值不属于任何档位。 */
uint8_t od2_keyboard_stall_level_from_raw(uint16_t current_raw)
{
    if (current_raw == OD2_KEYBOARD_STALL_LEVEL_1_RAW) {
        return 1U;
    }
    if (current_raw == OD2_KEYBOARD_STALL_LEVEL_2_RAW) {
        return 2U;
    }
    if (current_raw == OD2_KEYBOARD_STALL_LEVEL_3_RAW) {
        return 3U;
    }
    return 0U;
}
