/**
 * @file app_product_limits.h
 * @brief 产品配置范围及档位换算值，不包含执行和设备状态。
 */
#pragma once

#include <stdint.h>

#define APP_GEAR_COUNT                                    4U
#define APP_KEYBOARD_DEFAULT_SPEED_RPM                    40U
#define APP_KEYBOARD_MAX_SPEED_RPM                        210U
#define APP_KEYBOARD_MAX_ACCELERATION_MS_PER_RPM          255U
#define APP_KEYBOARD_SPEED_LOOP_STALL_CURRENT_DEFAULT_RAW 1400U  /**< 速度环母线电流遇阻默认阈值，对应二档。 */
#define APP_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MIN_RAW     1U     /**< 速度环母线电流遇阻最小阈值。 */
#define APP_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MAX_RAW     32767U /**< 速度环母线电流遇阻最大阈值。 */
#define APP_KEYBOARD_STALL_LEVEL_MIN                      1U     /**< 遇阻档位下限，一档最灵敏。 */
#define APP_KEYBOARD_STALL_LEVEL_MAX                      4U     /**< 遇阻档位上限，四档最钝。 */
#define APP_KEYBOARD_STALL_LEVEL_1_RAW                    1000U  /**< 一档母线电流遇阻阈值原始值，最灵敏。 */
#define APP_KEYBOARD_STALL_LEVEL_2_RAW                    1400U  /**< 二档母线电流遇阻阈值原始值，与驱动默认值一致。 */
#define APP_KEYBOARD_STALL_LEVEL_3_RAW                    1800U  /**< 三档母线电流遇阻阈值原始值。 */
#define APP_KEYBOARD_STALL_LEVEL_4_RAW                    2200U  /**< 四档母线电流遇阻阈值原始值，最钝。 */

#define APP_PRESSURE_LEVEL_MIN         1U    /**< 压力膜防撞档位下限，一档最灵敏。 */
#define APP_PRESSURE_LEVEL_MAX         3U    /**< 压力膜防撞档位上限，三档最钝。 */
#define APP_PRESSURE_DELTA_MIN_RAW     1U    /**< 压力膜触发偏差下限，单位 ADC 计数。 */
#define APP_PRESSURE_DELTA_MAX_RAW     2000U /**< 压力膜触发偏差上限，单位 ADC 计数，沿用参考工程设计范围。 */
#define APP_PRESSURE_LEVEL_1_DELTA_RAW 200U  /**< 一档触发偏差，最灵敏；暂定值需实机标定。 */
#define APP_PRESSURE_LEVEL_2_DELTA_RAW 400U  /**< 二档触发偏差，出厂默认，与参考工程一致。 */
#define APP_PRESSURE_LEVEL_3_DELTA_RAW 800U  /**< 三档触发偏差，最钝；暂定值需实机标定。 */

#define APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM     15U
#define APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM     50U
#define APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM 30U
#define APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM      10U
#define APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM      800U
#define APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM  20U

/**
 * @brief 把遇阻档位换算为母线电流遇阻阈值原始值。
 * @param[in] level 档位，有效范围 APP_KEYBOARD_STALL_LEVEL_MIN～APP_KEYBOARD_STALL_LEVEL_MAX。
 * @return 对应档位的阈值原始值；档位越界时返回 0，调用方必须按非法参数处理。
 */
uint16_t keyboard_service_stall_level_raw(uint8_t level);

/**
 * @brief 由母线电流遇阻阈值原始值反查遇阻档位，供状态上报使用。
 * @param[in] current_raw 当前阈值原始值。
 * @return 匹配的档位；阈值不在档位表中（现场自定义标定值）时返回 0。
 */
uint8_t keyboard_service_stall_level_from_raw(uint16_t current_raw);

/**
 * @brief 把压力膜防撞档位换算为触发偏差原始值。
 * @param[in] level 档位，有效范围 APP_PRESSURE_LEVEL_MIN～APP_PRESSURE_LEVEL_MAX。
 * @return 对应档位的触发偏差；档位越界时返回 0，调用方必须按非法参数处理。
 */
uint16_t pressure_level_delta_raw(uint8_t level);

/**
 * @brief 由压力膜触发偏差原始值反查防撞档位，供状态上报使用。
 * @param[in] delta_raw 当前触发偏差原始值。
 * @return 匹配的档位；偏差不在档位表中（现场自定义标定值）时返回 0。
 */
uint8_t pressure_level_from_delta_raw(uint16_t delta_raw);
