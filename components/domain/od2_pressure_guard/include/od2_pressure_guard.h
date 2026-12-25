/**
 * @file od2_pressure_guard.h
 * @brief 声明压力膜防撞保护组件：空载基准、越限判定、急停与原生遇阻回退。
 */
#ifndef OD2_PRESSURE_GUARD_H
#define OD2_PRESSURE_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "od2_contracts.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 控制任务每拍提供给压力膜保护组件的只读系统视图。 */
typedef struct od2_pressure_guard_view {
    const od2_desk_snapshot_t *desk;         /**< 桌面快照，调用方保证在本次调用期间有效。 */
    const od2_keyboard_snapshot_t *keyboard; /**< 小桌板快照，调用方保证在本次调用期间有效。 */
    bool controls_idle;                      /**< 无档位、待执行桌面命令或已受理动作时为 true。 */
    uint32_t now_ms;                         /**< 控制任务当前单调时刻，单位 ms。 */
} od2_pressure_guard_view_t;

/** 压力膜保护组件本拍要求控制层执行的动作。 */
typedef struct od2_pressure_guard_action {
    bool takeover;        /**< 本拍首次触发，控制层需取消旧运动与随动。 */
    bool active;          /**< 保护事务仍在进行，运动命令应被拒绝。 */
    bool stop_desk;       /**< 需要输出桌面急停。 */
    bool stop_keyboard;   /**< 需要输出小桌板急停。 */
    bool retract_desk;    /**< 需要向升降控制盒发送原生遇阻回退指令（0x68）。 */
} od2_pressure_guard_action_t;

/** 压力膜遥测快照：原始值、滤波值、空载基准与触发偏差，供协议任务跨任务读取。 */
typedef struct od2_pressure_guard_snapshot {
    int16_t raw_a;          /**< A 路原始 ADC 计数，0..4095；-1 表示尚未取得或无效。 */
    int16_t raw_b;          /**< B 路原始 ADC 计数，0..4095；-1 表示尚未取得或无效。 */
    int16_t filtered_a_raw; /**< A 路滤波值，单位 ADC 计数；-1 表示尚未取得。 */
    int16_t filtered_b_raw; /**< B 路滤波值，单位 ADC 计数；-1 表示尚未取得。 */
    int16_t baseline_a_raw; /**< A 路空载基准，单位 ADC 计数；-1 表示尚未建立。 */
    int16_t baseline_b_raw; /**< B 路空载基准，单位 ADC 计数；-1 表示尚未建立。 */
    uint16_t delta_raw;     /**< 当前触发偏差；档位由 od2_pressure_level_from_delta_raw() 反查。 */
} od2_pressure_guard_snapshot_t;

/**
 * @brief 启动压力膜保护组件。
 *
 * @return 参数和编译配置有效时返回 `ESP_OK`。
 * @note 仅初始化静态状态，不创建任务、队列或动态内存。
 */
esp_err_t od2_pressure_guard_start(void);

/**
 * @brief 停止压力膜保护组件并清空基准、滤波和事务状态。
 */
void od2_pressure_guard_stop(void);

/**
 * @brief 推进一次压力膜采样、基准和保护状态机。
 *
 * @param[in] view 控制任务系统视图，非空。
 * @param[out] action 本拍动作输出，非空；无动作时全部为 false。
 * @note 只能在控制任务上下文串行调用，内部每 10 ms 实际采样一次。
 */
void od2_pressure_guard_tick(const od2_pressure_guard_view_t *view,
                             od2_pressure_guard_action_t *action);

/**
 * @brief 判断保护期间是否需要拒绝该命令。
 *
 * @param[in] command 待分发的统一命令，非空。
 * @return 保护进行中且命令会启动运动时返回 true。
 * @note 停止命令返回 false，并请求取消当前桌面回升。
 *       空闲状态下收到运动命令会清空空载候选窗口。
 */
bool od2_pressure_guard_blocks_command(const od2_command_t *command);

/**
 * @brief 记录一笔已成功受理的运动命令，用于解除对应轴的重新准入屏蔽。
 *
 * @param[in] command 已受理命令，非空。
 * @param[in] desk 当前桌面快照，可为空；为空时按方向未知保守处理。
 * @note 仅在空闲状态生效；旧动作或配置命令不会解除屏蔽。
 */
void od2_pressure_guard_note_motion(const od2_command_t *command,
                                    const od2_desk_snapshot_t *desk);

/**
 * @brief 设置压力膜越限保护开关，供跟随调桌期间临时屏蔽误触发。
 *
 * @param[in] protection_enabled true 恢复越限触发与保护动作；false 仅屏蔽触发保护。
 * @note 只能在控制任务上下文调用（与 od2_pressure_guard_tick 串行）。
 *       关闭期间采样、滤波、遥测和基准校准保持运行，已进入的保护事务继续完成。
 */
void od2_pressure_guard_set_protection_enabled(bool protection_enabled);

/**
 * @brief 按 1～3 档设置压力膜防撞触发偏差并写入 NVS。
 *
 * @param[in] level 防撞档位，有效范围 OD2_PRESSURE_LEVEL_MIN～OD2_PRESSURE_LEVEL_MAX。
 * @return 档位非法返回 ESP_ERR_INVALID_ARG；NVS 写入失败返回对应错误；
 *         成功返回 ESP_OK 并立即生效。
 * @note 只能在控制任务上下文调用（与 od2_pressure_guard_tick 串行）；
 *       NVS 保存失败时保持旧偏差不变并返回错误。
 */
esp_err_t od2_pressure_guard_prepare_level(uint8_t level, uint16_t *delta);
/** 只在原 NVS 保存成功后由 Control 应用；不在工作线程修改保护状态。 */
void od2_pressure_guard_apply_saved_level(uint16_t delta);

/**
 * @brief 重新采集单路压力膜空载基准，成功后替换旧基准（可高可低）。
 *
 * @param[in] channel_index 通道编号，0 为 A 路、1 为 B 路。
 * @return 通道非法返回 ESP_ERR_INVALID_ARG；组件未启动、保护事务进行中或该路校准
 *         已在进行时返回 ESP_ERR_INVALID_STATE；受理成功返回 ESP_OK。
 * @note 只能在控制任务上下文调用（与 od2_pressure_guard_tick 串行）。
 *       校准只在保护空闲且桌面、小桌板静止时推进，约 100 ms 完成，2 s 超时失败；
 *       校准期间遥测快照对应基准上报 -1，失败或超时保持旧基准不变。
 *       基准只在内存中生效，不写入 NVS。
 */
esp_err_t od2_pressure_guard_calibrate(uint8_t channel_index);

/**
 * @brief 读取压力膜遥测快照，供串口协议状态帧跨任务使用。
 *
 * @param[out] snapshot 非空时写入当前滤波值、基准和触发偏差。
 * @note 内部使用自旋锁拷贝，可在任意任务上下文调用。
 */
void od2_pressure_guard_snapshot(od2_pressure_guard_snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* OD2_PRESSURE_GUARD_H */
