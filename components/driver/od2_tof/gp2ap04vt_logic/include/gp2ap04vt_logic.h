/**
 * @file gp2ap04vt_logic.h
 * @brief GP2AP04VT 多传感器/校准纯逻辑判定（零 IDF 依赖，host 可直编译）。
 *
 * 菊花链槽位寻址、量程/偏置有效性、
 * 校准轮询状态判定。全部 static inline 纯函数，不含任何全局状态。
 */

#ifndef OD2_GP2AP04VT_LOGIC_H
#define OD2_GP2AP04VT_LOGIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 最大传感器槽位（菊花链三颗）。 */
#define GP2AP04VT_LOGIC_MAX_SENSORS 3U

/** 原始距离有效范围（单位 0.1 mm）。 */
#define GP2AP04VT_LOGIC_MIN_RANGE_0P1MM 100
#define GP2AP04VT_LOGIC_MAX_RANGE_0P1MM 7000

/** 距离中值滤波窗口长度。 */
#define GP2AP04VT_LOGIC_FILT_WINDOW 3U

/** 偏移校准轮询超时（毫秒）。 */
#define GP2AP04VT_LOGIC_CAL_TOUT_MS 10000U

/** 厂商 API 的无效 offset_user 哨兵值。 */
#define GP2AP04VT_LOGIC_INVALID_OFFS 22222

/** 多传感器菊花链动态地址基准（手册 §5.3），0x29 为广播基准地址。 */
#define GP2AP04VT_LOGIC_DAISY_BASE_ADDR 0x40U

/** 校准轮询判定结果。 */
typedef enum {
    GP2AP04VT_LOGIC_CAL_WAITING = 0, /**< 继续等待。 */
    GP2AP04VT_LOGIC_CAL_DONE,        /**< 校准完成（data ready）。 */
    GP2AP04VT_LOGIC_CAL_IO_ERR,      /**< 轮询 IO 失败。 */
    GP2AP04VT_LOGIC_CAL_TOUT,        /**< 超时。 */
} gp2ap04vt_logic_cal_poll_res_t;

/** GP2AP04VT 单槽原始距离中值滤波状态。 */
typedef struct {
    int16_t values[GP2AP04VT_LOGIC_FILT_WINDOW]; /**< 最近三帧距离（单位 0.1 mm）。 */
    uint8_t nxt_idx;                             /**< 下一帧覆盖位置。 */
    bool    initialized;                         /**< 是否已经完成首帧填充。 */
} gp2ap04vt_logic_range_filt_t;

/**
 * @brief 量程读数是否有效（status 为 0 且位于 10～700 mm）。
 */
static inline bool gp2ap04vt_logic_is_valid_range(int16_t range_0p1mm, uint16_t range_sts)
{
    return range_sts == 0U && range_0p1mm >= GP2AP04VT_LOGIC_MIN_RANGE_0P1MM &&
           range_0p1mm <= GP2AP04VT_LOGIC_MAX_RANGE_0P1MM;
}

/** @brief 状态正常但读数低于近端量程时，不可视作远处无目标。 */
static inline bool gp2ap04vt_logic_is_too_close(int16_t range_0p1mm, uint16_t range_sts)
{
    return range_sts == 0U && range_0p1mm >= 0 && range_0p1mm < GP2AP04VT_LOGIC_MIN_RANGE_0P1MM;
}

/** @brief 清空单槽距离中值滤波状态。 */
static inline void gp2ap04vt_logic_range_filt_rst(gp2ap04vt_logic_range_filt_t *filt)
{
    if (filt != NULL) {
        *filt = (gp2ap04vt_logic_range_filt_t){ 0 };
    }
}

/** @brief 返回三个原始距离的中值。 */
static inline int16_t gp2ap04vt_logic_median3(int16_t first, int16_t second, int16_t third)
{
    if (first > second) {
        const int16_t swap = first;
        first              = second;
        second             = swap;
    }
    if (second > third) {
        const int16_t swap = second;
        second             = third;
        third              = swap;
    }
    if (first > second) {
        second = first;
    }
    return second;
}

/**
 * @brief 写入一帧有效距离并返回三点中值。
 *
 * 首帧复制填满窗口，避免启动后人为引入两帧无效等待；后续单帧跳变由
 * 中值抑制。越界输入不会改写滤波状态。
 */
static inline bool
gp2ap04vt_logic_range_filt_push(gp2ap04vt_logic_range_filt_t *filt, int16_t range_0p1mm, int16_t *filtered_range_0p1mm)
{
    if (filt == NULL || filtered_range_0p1mm == NULL || !gp2ap04vt_logic_is_valid_range(range_0p1mm, 0U)) {
        return false;
    }

    if (!filt->initialized) {
        for (uint8_t idx = 0U; idx < GP2AP04VT_LOGIC_FILT_WINDOW; ++idx) {
            filt->values[idx] = range_0p1mm;
        }
        filt->nxt_idx         = 0U;
        filt->initialized     = true;
        *filtered_range_0p1mm = range_0p1mm;
        return true;
    }

    if (filt->nxt_idx >= GP2AP04VT_LOGIC_FILT_WINDOW) {
        filt->nxt_idx = 0U;
    }
    filt->values[filt->nxt_idx] = range_0p1mm;
    filt->nxt_idx               = (uint8_t)((filt->nxt_idx + 1U) % GP2AP04VT_LOGIC_FILT_WINDOW);
    *filtered_range_0p1mm       = gp2ap04vt_logic_median3(filt->values[0], filt->values[1], filt->values[2]);
    return true;
}

/**
 * @brief 0.1mm 分辨率读数转毫米浮点。
 */
static inline float gp2ap04vt_logic_range_0p1mm_to_mm(int32_t range_0p1mm)
{
    return (float)range_0p1mm * 0.1f;
}

/**
 * @brief offset_user 是否为有效校准值（厂商哨兵值 22222 视为无效）。
 */
static inline bool gp2ap04vt_logic_is_valid_offs(int32_t offs_user)
{
    return offs_user != GP2AP04VT_LOGIC_INVALID_OFFS;
}

/**
 * @brief 槽位默认地址：单传感器固定 0x29；多传感器 0x40+槽位序号。
 */
static inline uint8_t gp2ap04vt_logic_default_slot_addr(uint8_t slot_idx, bool multi_sensor)
{
    if (!multi_sensor) {
        return 0x29U;
    }
    return (uint8_t)(GP2AP04VT_LOGIC_DAISY_BASE_ADDR + slot_idx);
}

/**
 * @brief 槽位地址合法性：单传感器仅接受 0x29；多传感器禁止 0x29。
 */
static inline bool gp2ap04vt_logic_is_valid_slot_addr(uint8_t addr, bool multi_sensor)
{
    if (!multi_sensor) {
        return addr == 0x29U;
    }
    return addr != 0x29U;
}

/**
 * @brief 校准轮询判定：io_failed 优先于 data_ready；满超时未 ready 判超时。
 */
static inline gp2ap04vt_logic_cal_poll_res_t
gp2ap04vt_logic_evaluate_cal_poll(uint32_t now_ms, uint32_t start_ms, bool dat_rdy, bool io_failed)
{
    if (io_failed) {
        return GP2AP04VT_LOGIC_CAL_IO_ERR;
    }
    if (dat_rdy) {
        return GP2AP04VT_LOGIC_CAL_DONE;
    }
    if ((uint32_t)(now_ms - start_ms) >= GP2AP04VT_LOGIC_CAL_TOUT_MS) {
        return GP2AP04VT_LOGIC_CAL_TOUT;
    }
    return GP2AP04VT_LOGIC_CAL_WAITING;
}

#ifdef __cplusplus
}
#endif

#endif /* !OD2_GP2AP04VT_LOGIC_H */
