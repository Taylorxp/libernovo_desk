/**
 * @file app_control.h
 * @brief 单写者控制领域入口：类型化命令、周期、完成结果和输出端口。
 */
#pragma once

#include "app_events.h"
#include "app_maintenance_contract.h"
#include "app_observation.h"
#include "app_persistence_contract.h"
#include "device_ports.h"

/** 启动时从产品偏好恢复的值；无存储句柄、版本或修改位。 */
typedef struct app_control_config {
    uint16_t        keyboard_follow_height_delta_mm;
    uint16_t        gear_height_mm[APP_GEAR_COUNT];
    uint16_t        gear_keyboard_tenth_mm[APP_GEAR_COUNT];
    uint16_t        keyboard_speed_rpm;
    uint8_t         keyboard_follow_safe_distance_mm;
    uint8_t         desk_speed_limit;
    uint8_t         desk_run_speed;
    bool            desk_speed_limit_valid;
    bool            desk_run_speed_valid;
    pressure_read_t pressure_read;
    uint16_t        pressure_delta_raw;
    app_status_t    pressure_restore_error;
} app_control_config_t;

/** Tasks 注入唯一 IO 边界。所有发布与提交均复制值；不得异步借用栈。 */
typedef struct app_control_io {
    uint32_t (*now_ms)(void);
    bool (*read_tof)(tof_status_t *status);
    void (*publish_view)(const app_observation_t *view);
    bool (*result)(const app_command_result_t *result);
    bool (*outcome)(const operation_outcome_t *outcome);
    bool (*state)(const app_state_changed_event_t *state);
    bool (*gear)(const app_mesh_gear_event_t *gear);
    bool (*persist)(const app_persist_request_t *request);
} app_control_io_t;

/** @brief 恢复业务配置并完成原初始设备受理；仅在未运行的组合上下文调用。 */
bool app_control_prepare(const app_control_config_t *config, const app_control_io_t *io);
/** @brief 在执行者和持久化入口准备后使业务开始；不创建任务。 */
void app_control_activate(bool persistence_online);
/** @brief 执行者已停止且在途持久化已结算后清理业务状态。 */
void app_control_deactivate(void);
/** @brief 消费一条已交付或取消的命令；返回实际 dispatch 成功，不表示物理完成。 */
bool app_control_process(const app_command_t *command, bool canceled);
/** @brief 只有控制所有者推进领域状态机；时刻为单调毫秒。 */
void app_control_tick(uint32_t now_ms);
/** @brief 消费一笔原持久化作业的完成值。 */
void app_control_complete_persistence(const app_persist_request_t *request, app_status_t error);
/** @brief 是否有尚待结算的持久化事务。仅控制上下文。 */
bool app_control_pending(void);
/** @brief 仅 Control 查询首个不允许维护的业务/反馈条件；不获取锁或授权。 */
app_maintenance_reason_t app_control_maintenance_reason(uint32_t now_ms);
/** @brief 仅 Control 在发布维护许可之前关闭软件普通命令和自动业务执行。 */
void app_control_maintenance_set(bool active);
/** @brief 控制单写者更新手控童锁观察值。 */
void app_control_hand_lock(bool locked);
