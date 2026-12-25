/**
 * @file drv_gp2ap04vt_measurement.c
 * @brief GP2AP04VT 驱动：逐槽连续测距轮询取数与偏移校准状态机。
 *
 * 每拍按槽查询 data-ready flag，置位则取 range/signal 帧并清 flag；
 * range_status/confidence/xtalk/signal/ambient 随样本透出；
 * 有效距离首次出现或变化达到 1 mm 时打印，无效帧静默，IO 失败按每槽 1s 限频。
 * 校准中槽位的 read_slot 转校准轮询。
 */

#include "drv_gp2ap04vt.h"
#include "drv_gp2ap04vt_internal.h"

#include "esp_timer.h"

#include "app_log.h"
#include "gp2ap04vt_logic.h"

#include <inttypes.h>
#include <math.h>

static const char *const TAG = "drv_gp2ap04vt";

#define GP2AP04VT_WARN_INTERVAL_US      (1000 * 1000)
#define GP2AP04VT_DISTANCE_LOG_DELTA_MM 1.0F

static int64_t last_warn_us_[DRV_GP2AP04VT_MAX_SLOTS];
static float   last_logged_distance_mm_[DRV_GP2AP04VT_MAX_SLOTS];
static bool    distance_log_valid_[DRV_GP2AP04VT_MAX_SLOTS];

/* 逐槽最新样本缓存：read_slot 成功后在锁内更新，旁路消费者
 * （tof2uart 调试流）经 drv_gp2ap04vt_latest_slot_sample 零总线取数。 */
static drv_gp2ap04vt_samp_t latest_samples_[DRV_GP2AP04VT_MAX_SLOTS];

void drv_gp2ap04vt_rst_latest_samples(void)
{
    for (size_t slot = 0U; slot < DRV_GP2AP04VT_MAX_SLOTS; ++slot) {
        latest_samples_[slot] = (drv_gp2ap04vt_samp_t){
            .distance_mm = NAN,
        };
        last_logged_distance_mm_[slot] = NAN;
        distance_log_valid_[slot]      = false;
    }
}

/**
 * @brief 判断指定槽位是否达到重复告警的时间间隔。
 * @param slot 槽位索引。
 * @return 当前允许告警时返回 true。
 */
static bool warn_due_(size_t slot)
{
    const int64_t now_us = esp_timer_get_time();
    if ((now_us - last_warn_us_[slot]) < GP2AP04VT_WARN_INTERVAL_US) {
        return false;
    }
    last_warn_us_[slot] = now_us;
    return true;
}

/* 有效距离首次出现或变化达到阈值时打印。 */
static void log_distance_change_(size_t slot, float distance_mm)
{
    if (distance_log_valid_[slot] &&
        fabsf(distance_mm - last_logged_distance_mm_[slot]) < GP2AP04VT_DISTANCE_LOG_DELTA_MM) {
        return;
    }
    distance_log_valid_[slot]      = true;
    last_logged_distance_mm_[slot] = distance_mm;
    APP_LOGI(TAG, "TOF slot=%u distance=%.1f mm", (unsigned)slot, distance_mm);
}

/**
 * @brief 读取 GP2AP04VT 采样使用的单调毫秒时间。
 * @return 当前时间，单位 ms。
 */
static uint32_t now_ms_(void)
{
    return (uint32_t)((uint64_t)esp_timer_get_time() / 1000U);
}

/**
 * @brief 从槽位状态填充采样结果的公共字段。
 * @param entry 槽位状态。
 * @param samp 输出采样。
 */
static void fill_base_samp_(drv_gp2ap04vt_slot_t *entry, drv_gp2ap04vt_samp_t *samp)
{
    *samp = (drv_gp2ap04vt_samp_t){
        .distance_mm = NAN,
        .offs_mm     = gp2ap04vt_logic_range_0p1mm_to_mm(entry->dev.data.offset_0p1mm),
        .calibrated  = (entry->dev.data.sensor_status & USER_OFFSET_CALIBRATION_DONE) != 0U,
        .calibrating = entry->calibrating,
    };
}

/* 校准失败恢复：回写校准前 offset/状态并重启测距。 */
static bool restore_cal_state_(drv_gp2ap04vt_slot_t *entry)
{
    struct gp2ap04vt_sensor *dev = &entry->dev;
    dev->data.sensor_status      = entry->prev_sensor_sts;
    dev->data.offset_user        = entry->prev_offs_user;
    dev->data.offset_0p1mm       = entry->prev_offs_user * 15 / 10;
    entry->calibrating           = false;
    const bool restored          = drv_gp2ap04vt_configure_and_start_ranging(entry);
    APP_LOGI(TAG, "Offset calibration aborted, previous offset restored: ok=%d", (int)restored);
    return restored;
}

/* 校准完成：取 offset 数据并重启测距。 */
static bool finish_cal_(drv_gp2ap04vt_slot_t *entry)
{
    struct gp2ap04vt_sensor *dev = &entry->dev;
    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_get_offset_data(dev);
    if (drv_gp2ap04vt_porting_failed() || !gp2ap04vt_logic_is_valid_offs(dev->data.offset_user)) {
        APP_LOGE(TAG, "Offset calibration result is invalid");
        return false;
    }
    if (!drv_gp2ap04vt_configure_and_start_ranging(entry)) {
        return false;
    }
    entry->calibrating   = false;
    entry->cal_completed = true;
    APP_LOGI(TAG, "Offset calibration completed: offset_user=%" PRId32, dev->data.offset_user);
    return true;
}

/* 校准轮询。 */
static bool svc_cal_(drv_gp2ap04vt_slot_t *entry, drv_gp2ap04vt_samp_t *samp)
{
    struct gp2ap04vt_sensor *dev = &entry->dev;
    fill_base_samp_(entry, samp);

    drv_gp2ap04vt_porting_clear_err();
    const bool                           dat_rdy = gp2ap04vt_read_flag(dev) != 0U;
    const gp2ap04vt_logic_cal_poll_res_t res =
        gp2ap04vt_logic_evaluate_cal_poll(now_ms_(), entry->cal_started_ms, dat_rdy, drv_gp2ap04vt_porting_failed());
    if (res == GP2AP04VT_LOGIC_CAL_WAITING) {
        return true;
    }

    bool ok = false;
    if (res == GP2AP04VT_LOGIC_CAL_DONE) {
        ok = finish_cal_(entry);
    } else if (res == GP2AP04VT_LOGIC_CAL_TOUT) {
        APP_LOGE(TAG, "Offset calibration timed out after %u ms", GP2AP04VT_LOGIC_CAL_TOUT_MS);
    } else {
        APP_LOGE(TAG, "Offset calibration polling failed");
    }
    if (!ok) {
        ok = restore_cal_state_(entry);
    }

    samp->calibrating = entry->calibrating;
    samp->calibrated  = (dev->data.sensor_status & USER_OFFSET_CALIBRATION_DONE) != 0U;
    samp->offs_mm     = gp2ap04vt_logic_range_0p1mm_to_mm(dev->data.offset_0p1mm);
    samp->rdy         = ok;
    return true;
}

/**
 * @brief 启动指定 GP2AP04VT 槽位的偏移校准。
 * @param slot 槽位索引。
 * @return 校准启动成功时返回 true。
 */
static bool start_offs_cal_impl_(size_t slot)
{
    if (slot >= drv_gp2ap04vt_sensor_cnt() || !drv_gp2ap04vt_ranging_active()) {
        return false;
    }
    drv_gp2ap04vt_slot_t *entry = &drv_gp2ap04vt_slots()[slot];
    if (entry->calibrating) {
        APP_LOGW(TAG, "Offset calibration is already running on sensor %u", (unsigned)(slot + 1U));
        return false;
    }

    struct gp2ap04vt_sensor *dev = &entry->dev;
    entry->prev_offs_user        = dev->data.offset_user;
    entry->prev_sensor_sts       = dev->data.sensor_status;
    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_stop_ranging(dev);
    gp2ap04vt_perform_offset_calibration(dev);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Failed to start 20 mm offset calibration on sensor %u", (unsigned)(slot + 1U));
        return restore_cal_state_(entry);
    }

    entry->calibrating    = true;
    entry->cal_started_ms = now_ms_();
    APP_LOGI(TAG, "Started offset calibration on sensor %u; keep the target at 20 mm", (unsigned)(slot + 1U));
    return true;
}

bool drv_gp2ap04vt_start_offs_cal(size_t slot)
{
    if (slot >= drv_gp2ap04vt_sensor_cnt() || !drv_gp2ap04vt_ranging_active()) {
        return false;
    }
    drv_gp2ap04vt_porting_lock();
    const bool ok = start_offs_cal_impl_(slot);
    drv_gp2ap04vt_porting_unlock();
    return ok;
}

bool drv_gp2ap04vt_cal_did_done(size_t slot, int32_t *offs_user_out)
{
    if (slot >= drv_gp2ap04vt_sensor_cnt()) {
        return false;
    }
    drv_gp2ap04vt_porting_lock();
    drv_gp2ap04vt_slot_t *entry = &drv_gp2ap04vt_slots()[slot];
    if (!entry->cal_completed) {
        drv_gp2ap04vt_porting_unlock();
        return false;
    }
    entry->cal_completed = false;
    if (offs_user_out != NULL) {
        *offs_user_out = entry->dev.data.offset_user;
    }
    drv_gp2ap04vt_porting_unlock();
    return true;
}

/**
 * @brief 读取指定 GP2AP04VT 槽位并生成采样结果。
 * @param slot 槽位索引。
 * @param samp 输出采样。
 * @return 读取成功时返回 true。
 */
static bool read_slot_impl_(size_t slot, drv_gp2ap04vt_samp_t *samp)
{
    if (samp == NULL || slot >= drv_gp2ap04vt_sensor_cnt() || !drv_gp2ap04vt_ranging_active()) {
        return false;
    }

    drv_gp2ap04vt_slot_t    *entry = &drv_gp2ap04vt_slots()[slot];
    struct gp2ap04vt_sensor *dev   = &entry->dev;

    fill_base_samp_(entry, samp);
    if (entry->calibrating) {
        return svc_cal_(entry, samp);
    }

    drv_gp2ap04vt_porting_clear_err();
    const bool dat_rdy = gp2ap04vt_read_flag(dev) != 0U;
    if (drv_gp2ap04vt_porting_failed()) {
        distance_log_valid_[slot] = false;
        if (warn_due_(slot)) {
            APP_LOGW(TAG, "Failed to read data-ready flag at 0x%02X", dev->target_addr);
        }
        return true; /* 槽位存在，样本 ready=false。 */
    }
    samp->rdy = true;
    if (!dat_rdy) {
        return true;
    }

    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_get_range_data(dev);
    gp2ap04vt_get_signal_data(dev);
    gp2ap04vt_clear_flag(dev);
    if (drv_gp2ap04vt_porting_failed()) {
        distance_log_valid_[slot] = false;
        if (warn_due_(slot)) {
            APP_LOGW(TAG, "Failed to read or acknowledge range data at 0x%02X", dev->target_addr);
        }
        samp->rdy = false;
        return true;
    }

    samp->new_frm                    = true;
    const struct gp2ap04vt_data *dat = &dev->data;

    samp->range_sts  = dat->range_status;
    samp->confidence = dat->confidence;
    samp->xtalk      = dat->xtalk;
    samp->sig        = dat->signal;
    samp->ambient    = dat->amb;
    samp->too_close  = gp2ap04vt_logic_is_too_close(dat->range, dat->range_status);
    if (samp->too_close) {
        gp2ap04vt_logic_range_filt_rst(&entry->range_filt);
        distance_log_valid_[slot] = false;
    }

    if (dat->range_status != 0U || dat->range < 0) {
        distance_log_valid_[slot] = false;
        return true;
    }

    int16_t filtered_range_0p1mm = 0;
    if (!gp2ap04vt_logic_range_filt_push(&entry->range_filt, dat->range, &filtered_range_0p1mm)) {
        distance_log_valid_[slot] = false;
        return true;
    }

    samp->distance_valid = true;
    samp->distance_mm    = gp2ap04vt_logic_range_0p1mm_to_mm(filtered_range_0p1mm);
    log_distance_change_(slot, samp->distance_mm);
    return true;
}

bool drv_gp2ap04vt_read_slot(size_t slot, drv_gp2ap04vt_samp_t *samp)
{
    if (samp == NULL || slot >= drv_gp2ap04vt_sensor_cnt() || !drv_gp2ap04vt_ranging_active()) {
        return false;
    }
    drv_gp2ap04vt_porting_lock();
    const bool ok = read_slot_impl_(slot, samp);
    if (ok && slot < DRV_GP2AP04VT_MAX_SLOTS) {
        latest_samples_[slot] = *samp;
    }
    drv_gp2ap04vt_porting_unlock();
    return ok;
}

bool drv_gp2ap04vt_latest_slot_samp(size_t slot, drv_gp2ap04vt_samp_t *samp)
{
    if (samp == NULL || slot >= drv_gp2ap04vt_sensor_cnt()) {
        return false;
    }
    drv_gp2ap04vt_porting_lock();
    *samp = latest_samples_[slot];
    drv_gp2ap04vt_porting_unlock();
    return true;
}

bool drv_gp2ap04vt_measure_distance_mm(float *distance_mm)
{
    if (distance_mm == NULL) {
        return false;
    }
    drv_gp2ap04vt_samp_t samp = { 0 };
    if (!drv_gp2ap04vt_read_slot(0U, &samp) || !samp.distance_valid) {
        return false;
    }
    *distance_mm = samp.distance_mm;
    return true;
}
