/**
 * @file od2_pressure_guard.h
 * @brief 声明压力膜防撞保护组件：空载基准、越限判定、急停与桌面回升。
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
    bool raise_valid;     /**< raise_target_mm 有效，需要提交回升目标。 */
    int32_t raise_target_mm; /**< 桌面回升固定目标，单位 mm。 */
} od2_pressure_guard_action_t;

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
 * @note 只能在控制任务上下文串行调用，内部每 20 ms 实际采样一次。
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

#ifdef __cplusplus
}
#endif

#endif /* OD2_PRESSURE_GUARD_H */
