/**
 * @file od2_tof_service.c
 * @brief 周期读取三槽 GP2AP04VT 并发布通用 TOF 快照。
 */
#include "od2_tof_service.h"
#include "osal_api.h"
#include <stdatomic.h>

#include <math.h>

#include "app_log.h"
#include "drv_gp2ap04vt.h"

static const char      *TAG   = "tof_service";
static osal_critical_t  lock_ = OSAL_CRITICAL_INITIALIZER;
static od2_tof_status_t status_;
static atomic_bool      started_;

#define TOF_SLOT_CAPACITY (sizeof(status_.slots) / sizeof(status_.slots[0]))
static od2_tof_slot_health_t health_[TOF_SLOT_CAPACITY];

static void increment(uint32_t *count)
{
    if (*count != UINT32_MAX)
        ++*count;
}

static void record_read(size_t slot, bool ok, const drv_gp2ap04vt_samp_t *sample, uint32_t now_ms)
{
    osal_critical_enter(&lock_);
    od2_tof_slot_health_t *health = &health_[slot];
    increment(&health->attempts);
    health->last_attempt_ms = now_ms;
    if (!ok)
        increment(&health->read_failures);
    else if (!sample->rdy)
        increment(&health->not_ready);
    else if (!sample->new_frm)
        increment(&health->no_new_frame);
    else {
        increment(&health->new_frames);
        health->last_frame_ms = now_ms;
        if (sample->distance_valid) {
            increment(&health->valid_ranges);
            health->last_valid_ms = now_ms;
        }
    }
    osal_critical_exit(&lock_);
}

/** @brief 单次测距采样并发布独立槽位快照；关闭时返回 false。 */
bool od2_tof_service_step(void)
{
    if (!started_)
        return false;
    od2_tof_status_t status;
    osal_critical_enter(&lock_);
    status = status_;
    osal_critical_exit(&lock_);
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    for (size_t index = 0U; index < status.slot_count; ++index) {
        drv_gp2ap04vt_samp_t sample = { 0 };
        const bool           ok     = drv_gp2ap04vt_read_slot(index, &sample);
        record_read(index, ok, &sample, now_ms);
        if (ok) {
            od2_tof_slot_t *slot = &status.slots[index];
            slot->ready          = sample.rdy;
            slot->sample_present = true;
            if (!sample.rdy) {
                slot->distance_valid = false;
                slot->too_close      = false;
                slot->error_code     = UINT16_MAX;
                slot->sampled_ms     = now_ms;
            } else if (sample.new_frm) {
                /* 同一帧被多次轮询时不递增序号，上层才能识别独立样本。 */
                slot->distance_valid = sample.distance_valid;
                slot->too_close      = sample.too_close;
                slot->distance_mm    = sample.distance_mm;
                slot->error_code     = sample.range_sts;
                slot->sampled_ms     = now_ms;
                ++slot->sample_sequence;
            }
        } else {
            status.slots[index] = (od2_tof_slot_t){
                .ready          = false,
                .sample_present = false,
                .distance_valid = false,
                .too_close      = false,
                .error_code     = UINT16_MAX,
                .sampled_ms     = now_ms,
            };
        }
    }
    osal_critical_enter(&lock_);
    status_ = status;
    osal_critical_exit(&lock_);
    return true;
}

od2_status_t od2_tof_service_prepare(void)
{
    if (started_) {
        return OD2_OK;
    }
    if (!drv_gp2ap04vt_init()) {
        APP_LOGE(TAG, "GP2AP04VT initialization failed");
        return OD2_FAIL;
    }
    const size_t slot_count = drv_gp2ap04vt_sensor_cnt();
    if (slot_count == 0U || slot_count > TOF_SLOT_CAPACITY) {
        drv_gp2ap04vt_deinit();
        return OD2_ERR_INVALID_SIZE;
    }
    osal_critical_enter(&lock_);
    status_ = (od2_tof_status_t){ .slot_count = slot_count };
    for (size_t index = 0U; index < slot_count; ++index) {
        status_.slots[index].error_code = UINT16_MAX;
        health_[index]                  = (od2_tof_slot_health_t){ 0 };
    }
    osal_critical_exit(&lock_);
    started_ = true;
    return OD2_OK;
}

void od2_tof_service_request_stop(void)
{
    if (!started_) {
        return;
    }
    started_ = false;
}

void od2_tof_service_release(void)
{
    drv_gp2ap04vt_deinit();
}

bool od2_tof_service_get_status(od2_tof_status_t *status)
{
    if (status == NULL || !started_) {
        return false;
    }
    osal_critical_enter(&lock_);
    *status = status_;
    osal_critical_exit(&lock_);
    return true;
}

bool od2_tof_service_slot_health(size_t slot, od2_tof_slot_health_t *out)
{
    if (!out)
        return false;
    osal_critical_enter(&lock_);
    const bool available = started_ && slot < status_.slot_count;
    if (available)
        *out = health_[slot];
    osal_critical_exit(&lock_);
    return available;
}
