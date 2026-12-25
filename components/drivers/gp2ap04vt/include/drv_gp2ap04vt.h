/**
 * @file drv_gp2ap04vt.h
 * @brief GP2AP04VT 设备生命周期、多槽位测距与偏移校准。
 */

#ifndef OD2_DRV_GP2AP04VT_H
#define OD2_DRV_GP2AP04VT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* driver 持有 GP2AP04VT vendor api 编排；device 层负责应用输入的有效性与策略。 */

/** 最大传感器槽位数（GP2AP04VT 菊花链最多三颗）。 */
#define DRV_GP2AP04VT_MAX_SLOTS 3U

/** 单槽测距样本（每槽实体的可见子集 + 校准态）。 */
typedef struct {
    bool     rdy;            /**< I2C 通信正常（对应源 ready 二进制实体）。 */
    bool     new_frm;        /**< 本次读取了新测距帧，帧本身仍可能无效。 */
    bool     distance_valid; /**< 本拍距离有效（status=0、10～700 mm 且通过中值滤波）。 */
    bool     too_close;      /**< 状态正常但读数低于近端量程，距离不可用于运动计算。 */
    float    distance_mm;    /**< 三点中值距离（毫米）；无效时为 NAN。 */
    uint16_t range_sts;      /**< 测距状态寄存器（调试日志同源）。 */
    uint8_t  confidence;     /**< 置信度。 */
    uint32_t xtalk;          /**< 串扰计数。 */
    int32_t  sig;            /**< 信号量。 */
    int32_t  ambient;        /**< 环境光量。 */
    float    offs_mm;        /**< 当前 offset_user 换算毫米。 */
    bool     calibrated;     /**< 偏移校准已完成或从持久化恢复。 */
    bool     calibrating;    /**< 本槽偏移校准进行中。 */
} drv_gp2ap04vt_samp_t;

/**
 * @brief 当前编译的传感器槽位数，由 `CONFIG_APP_TOF_SENSOR_COUNT` 控制。
 *
 * @return 传感器槽位数。
 */
size_t drv_gp2ap04vt_sensor_cnt(void);

/**
 * @brief init 前写入某槽的持久化偏移校准值（device 层从 NVS 恢复后调用）。
 *
 * @param slot 槽位序号（越界静默忽略）。
 * @param offs_user 厂商偏移单位；22222 哨兵值视为无效。
 * @param valid true 表示记录有效（加载成功且非哨兵值）。
 */
void drv_gp2ap04vt_set_restored_offs(size_t slot, int32_t offs_user, bool valid);

/**
 * @brief 读取单槽测距样本（校准态槽位转校准轮询，见 drv_gp2ap04vt_start_offset_calibration）。
 *
 * @param slot 槽位序号（>= sensor_count 返回 false）。
 * @param samp 出参，写入本拍样本。
 * @retval true 槽位存在且样本已写入（distance_valid 可能仍为 false）。
 * @retval false 参数为空、槽位越界或驱动未就绪。
 */
bool drv_gp2ap04vt_read_slot(size_t slot, drv_gp2ap04vt_samp_t *samp);

/**
 * @brief 读取某槽最近一次 read_slot 缓存的样本（旁路消费者入口）。
 *
 * 供 tof2uart 等调试/旁路通道取数：只读缓存，不发起 I2C 事务、
 * 不消费 data-ready flag，与 tof 任务轮询零竞争。
 *
 * @param slot 槽位序号（>= sensor_count 返回 false）。
 * @param samp 出参，写入缓存副本（首次读取前为默认值：ready=false、
 *               distance_valid=false、distance_mm=NAN）。
 * @retval true 槽位存在且缓存副本已写入。
 * @retval false 参数为空或槽位越界。
 */
bool drv_gp2ap04vt_latest_slot_samp(size_t slot, drv_gp2ap04vt_samp_t *samp);

/**
 * @brief 启动某槽 20mm 偏移校准（源组件校准按钮/串口命令入口）。
 *
 * 停止测距 → 进入校准模式；校准期间的轮询由 drv_gp2ap04vt_read_slot 同槽调用驱动。
 * 启动 IO 失败时自动恢复校准前偏移并重启测距。
 *
 * @param slot 槽位序号。
 * @retval true 校准已启动。
 * @retval false 槽位越界、驱动未就绪、该校准进行中或启动失败。
 */
bool drv_gp2ap04vt_start_offs_cal(size_t slot);

/**
 * @brief 一次性消费某槽的校准完成事件（device 层据此持久化 offset）。
 *
 * @param slot 槽位序号。
 * @param offs_user_out 完成时写入校准结果（可为 NULL）。
 * @retval true 自上次消费后该校准完成过一次。
 * @retval false 无完成事件或槽位越界。
 */
bool drv_gp2ap04vt_cal_did_done(size_t slot, int32_t *offs_user_out);

/**
 * @brief 获取 TOF 总线并初始化传感器（device id → 固件下载 → checksum →
 *        多传感器动态寻址（槽数 >1）→ 逐槽配置并启动测距）。
 *
 * @retval true 总线生命周期已获取且全部槽位测距已启动。
 * @retval false BSP 总线获取失败或芯片初始化失败（原因见日志）。
 */
bool drv_gp2ap04vt_init(void);

/**
 * @brief 幂等停止测距并释放 TOF 总线。
 */
void drv_gp2ap04vt_deinit(void);

/**
 * @brief 返回驱动是否就绪（芯片初始化成功且测距运行中）。
 *
 * @retval true 测距可用。
 * @retval false 总线未初始化或芯片初始化失败。
 */
bool drv_gp2ap04vt_is_rdy(void);

/**
 * @brief 读取一次测距结果（连续测距模式的轮询取数）。
 *
 * @param distance_mm 成功时写入三点中值距离（mm，0.1mm 分辨率输入）。
 * @retval true 取到新一帧有效测距且 distance_mm 已更新。
 * @retval false 传感器未就绪、参数为空、暂无新数据、测距无效或设备 IO 失败。
 */
bool drv_gp2ap04vt_measure_distance_mm(float *distance_mm);

#endif /* !OD2_DRV_GP2AP04VT_H */
