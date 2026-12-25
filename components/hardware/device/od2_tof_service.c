/**
 * @file od2_tof_service.c
 * @brief 周期读取三槽 GP2AP04VT 并发布通用 TOF 快照。
 */
#include "od2_tof_service.h"
#include "osal_worker.h"
#include <stdatomic.h>

#include <math.h>

#include "app_log.h"
#include "drv_gp2ap04vt.h"

enum {
    /* 芯片仍按 100 Hz 测距；20 ms 轮询只降低已生成帧的取数等待。 */
    TOF_POLL_MS = 20U,
};

static const char          *TAG = "tof_service";
static const osal_worker_t *s_task;
static osal_critical_t      s_lock = OSAL_CRITICAL_INITIALIZER;
static od2_tof_status_t     s_status;
static atomic_bool          s_started;

/* 周期读取三个槽位，单槽失败只关闭该槽能力。 */
void od2_tof_service_run(void *context)
{
    (void)context;
    while (s_started) {
        od2_tof_status_t status;
        osal_critical_enter(&s_lock);
        status = s_status;
        osal_critical_exit(&s_lock);
        const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
        for (size_t index = 0U; index < status.slot_count; ++index) {
            drv_gp2ap04vt_samp_t sample = { 0 };
            if (drv_gp2ap04vt_read_slot(index, &sample)) {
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
        osal_critical_enter(&s_lock);
        s_status = status;
        osal_critical_exit(&s_lock);
        osal_delay_ticks(osal_ticks_from_ms(TOF_POLL_MS));
    }
    osal_task_suspend(NULL);
}

od2_status_t od2_tof_service_start(const osal_worker_t *worker)
{
    if (!worker || worker->entry != od2_tof_service_run || (s_task && s_task != worker))
        return OD2_ERR_INVALID_ARG;
    if (!s_task)
        s_task = worker;
    if (s_started) {
        return OD2_OK;
    }
    if (!drv_gp2ap04vt_init()) {
        APP_LOGE(TAG, "GP2AP04VT initialization failed");
        return OD2_FAIL;
    }
    const size_t slot_count = drv_gp2ap04vt_sensor_cnt();
    if (slot_count == 0U || slot_count > 3U) {
        drv_gp2ap04vt_deinit();
        return OD2_ERR_INVALID_SIZE;
    }
    osal_critical_enter(&s_lock);
    s_status = (od2_tof_status_t){ .slot_count = slot_count };
    for (size_t index = 0U; index < slot_count; ++index) {
        s_status.slots[index].error_code = UINT16_MAX;
    }
    osal_critical_exit(&s_lock);
    s_started = true;
    if (!osal_worker_start(s_task, od2_tof_service_run)) {
        s_started = false;
        drv_gp2ap04vt_deinit();
        return OD2_ERR_NO_MEM;
    }
    return OD2_OK;
}

void od2_tof_service_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    osal_worker_join(s_task);
    drv_gp2ap04vt_deinit();
}

bool od2_tof_service_get_status(od2_tof_status_t *status)
{
    if (status == NULL || !s_started) {
        return false;
    }
    osal_critical_enter(&s_lock);
    *status = s_status;
    osal_critical_exit(&s_lock);
    return true;
}
