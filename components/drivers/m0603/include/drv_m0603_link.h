/**
 * @file drv_m0603_link.h
 * @brief M0603B223 高频通信任务、最新值邮箱和遥测快照接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_status.h"
#include "drv_m0603_config.h"

/** 当前周期的失败结果，普通停止不覆盖已记录的遇阻原因。 */
typedef enum drv_m0603_motion_failure {
    DRV_M0603_MOTION_OK = 0,
    DRV_M0603_MOTION_REJECTED,
    DRV_M0603_MOTION_BLOCKED,
    DRV_M0603_MOTION_OUTER_BLOCKED,
} drv_m0603_motion_failure_t;

/** 邮箱整体复制的随动请求，不能引用调用方栈内存。 */
typedef struct drv_m0603_motion_request {
    int32_t  target_um;          /**< 绝对目标，单位 um。 */
    uint32_t deceleration_um;    /**< 距离减速窗口，单位 um。 */
    uint32_t cycle_id;           /**< 非零随动周期；遇阻后的同周期请求全部拒绝。 */
    uint16_t settle_ms;          /**< 到位连续确认时间，单位 ms。 */
    bool     seek_retract_limit; /**< 0 mm 是否实际寻找 GPIO41。 */
} drv_m0603_motion_request_t;

/** 维护诊断中的实际回零阶段，非旧协议 homing_phase 编码。 */
typedef enum drv_m0603_homing_phase {
    DRV_M0603_HOMING_NOT_STARTED = 0,
    DRV_M0603_HOMING_WAITING,
    DRV_M0603_HOMING_SEEKING,
    DRV_M0603_HOMING_LIMIT_SETTLING,
    DRV_M0603_HOMING_DONE,
    DRV_M0603_HOMING_FAILED,
    DRV_M0603_HOMING_RECOVERING,
    DRV_M0603_HOMING_UNKNOWN = 255,
} drv_m0603_homing_phase_t;

/** 最近一次通信任务发布的真实回零阶段和原因。 */
typedef struct drv_m0603_homing_diagnostic {
    drv_m0603_homing_phase_t phase;
    const char              *last_reason; /**< 只读静态生命周期字符串；未转换阶段时允许 NULL。 */
    bool                     valid;       /**< 已从已初始化的电机驱动取得快照。 */
} drv_m0603_homing_diagnostic_t;

/** M0603B223 驱动层遥测，不包含任何产品状态枚举。 */
typedef struct drv_m0603_snapshot {
    bool                          online;
    bool                          origin_valid;
    bool                          limit_active;
    bool                          moving;
    bool                          fault;
    bool                          fault_latched;
    bool                          mode_failed; /**< 目标模式握手是否失败并等待周期重试或新请求恢复。 */
    bool                          homing_failed;
    bool                          outer_limit_reached;
    bool                          iq_current_valid;    /**< Iq 反馈是否新鲜有效。 */
    bool                          bus_current_valid;   /**< 母线电流反馈是否新鲜有效。 */
    bool                          speed_loop_active;   /**< 当前是否已确认处于速度环模式。 */
    bool                          current_loop_active; /**< 是否已稳定处于电流环。 */
    bool                          homing_active;       /**< 是否处于回零流程。 */
    float                         position_mm;
    int64_t                       raw_position_ticks; /**< 未建立原点时仍可使用的连续编码器位置。 */
    bool                          raw_position_valid; /**< raw_position_ticks 是否有效。 */
    float                         target_mm;
    float                         velocity_rpm;
    uint16_t                      current_ma;
    int16_t                       iq_current_raw;                   /**< 电机反馈 Iq 电流原始值。 */
    int16_t                       bus_current_raw;                  /**< 电机反馈母线总电流原始值。 */
    uint16_t                      speed_loop_stall_bus_current_raw; /**< 当前速度环母线电流遇阻阈值。 */
    uint32_t                      iq_current_sampled_ms;            /**< Iq 反馈采样时刻，单位 ms。 */
    uint32_t                      iq_current_sequence;              /**< Iq 反馈序号，用于识别新样本。 */
    uint32_t                      bus_current_sequence;             /**< 母线电流反馈序号，用于识别新样本。 */
    uint8_t                       acceleration_ms_per_rpm;
    uint8_t                       fault_code;
    uint8_t                       homing_phase; /**< 旧原点投影：未建立=1、已建立=2，保留协议语义。 */
    uint32_t                      sampled_ms;
    uint32_t                      velocity_sampled_ms; /**< 实际速度帧时刻，停车确认不能使用过期速度。 */
    uint32_t                      position_sampled_ms; /**< 最近实际位置帧的时刻，单位 ms。 */
    uint32_t                      motion_cycle_id;     /**< 当前或最近随动周期标识。 */
    drv_m0603_motion_failure_t    motion_failure;      /**< 对应周期的持久失败结果。 */
    drv_m0603_homing_diagnostic_t homing_diagnostic;   /**< 只供维护观测，不改变旧原点投影。 */
} drv_m0603_snapshot_t;

app_status_t drv_m0603_link_prepare(void (*wake)(void));
/** @brief 一次通信推进；关闭时返回 false，不调度或创建任务。 */
bool drv_m0603_link_step(void);
void drv_m0603_link_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void         drv_m0603_link_release(void);
app_status_t drv_m0603_link_set_target_mm(float target_mm);
/**
 * @brief 把随动目标与减速参数作为同一笔请求放入邮箱。
 * @param[in] request 非空、cycle_id 非零，目标单位 um。
 * @return APP_OK 已提交；驱动拒绝和遇阻通过同周期快照返回。
 */
app_status_t drv_m0603_link_set_motion(const drv_m0603_motion_request_t *request);
app_status_t drv_m0603_link_set_speed_rpm(uint16_t speed_rpm);
app_status_t drv_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm);
app_status_t drv_m0603_link_set_speed_loop_stall_bus_current_raw(uint16_t current_raw);
app_status_t drv_m0603_link_home(void);
app_status_t drv_m0603_link_stop_motion(void);
app_status_t drv_m0603_link_emergency_stop(void);
app_status_t drv_m0603_link_clear_fault(void);
/**
 * @brief 异步请求一次模式状态查询，独立于运动命令邮箱，重复待处理请求合并。
 * @return APP_OK 表示已提交；通信任务未启动返回 APP_ERR_INVALID_STATE。
 * @note 不等待发送或回帧；驱动受理结果由通信任务日志报告。
 */
app_status_t drv_m0603_link_query_status(void);
bool         drv_m0603_link_get_snapshot(drv_m0603_snapshot_t *snapshot);
bool         drv_m0603_link_set_uart_log_enabled(bool enabled);
bool         drv_m0603_link_get_uart_log_enabled(void);
app_status_t drv_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value);
app_status_t drv_m0603_link_reset_speed_pi(void);
app_status_t drv_m0603_link_set_config_param(drv_m0603_config_param_t param, int32_t value);
app_status_t drv_m0603_link_reset_config(void);
app_status_t drv_m0603_link_save_config(void);
bool         drv_m0603_link_get_config(drv_m0603_config_t *config);

/** @brief 后台配置事务：组合层启停，慢池执行，不增加任务。 */
bool drv_m0603_link_store_start(void (*wake)(void));
void drv_m0603_link_store_stop(void);
void drv_m0603_link_store_step(uint32_t now_ms);

/** 本次开机的链路接收诊断；无逐帧日志，计数饱和，重开任务不清零。 */
typedef struct drv_m0603_rx_stats {
    uint32_t valid_frames;    /**< 协议解析器接受的完整帧。 */
    uint32_t discarded_bytes; /**< 为重新对齐丢弃的字节。 */
    uint32_t resync_events;   /**< 连续丢弃事件次数，跨读合并，接受有效帧后结束。 */
    uint32_t read_errors;     /**< UART 读取失败，不包含空读。 */
    uint32_t last_valid_ms;   /**< 最近有效帧对应轮询时刻；valid_frames 非零时有效。 */
} drv_m0603_rx_stats_t;

/** @brief 复制接收诊断，不读串口。 @param[out] out 目标快照。 */
void drv_m0603_link_rx_statistics(drv_m0603_rx_stats_t *out);
