/**
 * @file od2_tof_service.c
 * @brief 周期读取三槽 GP2AP04VT 并发布通用 TOF 快照。
 */
#include "od2_tof_service.h"

#include <math.h>

#include "app_log.h"
#include "drv_gp2ap04vt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum {
    TOF_TASK_STACK_BYTES = 4096U,
    TOF_TASK_PRIORITY    = 4U,
    /* 芯片仍按 100 Hz 测距；20 ms 轮询只降低已生成帧的取数等待。 */
    TOF_POLL_MS = 20U,
};

static const char      *TAG = "tof_service";
static StaticTask_t     s_task_control;
static StackType_t      s_task_stack[TOF_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t     s_task;
static portMUX_TYPE     s_lock = portMUX_INITIALIZER_UNLOCKED;
static od2_tof_status_t s_status;
static bool             s_started;

/* 周期读取三个槽位，单槽失败只关闭该槽能力。 */
static void tof_task(void *context)
{
    (void)context;
    while (s_started) {
        od2_tof_status_t status;
        portENTER_CRITICAL(&s_lock);
        status = s_status;
        portEXIT_CRITICAL(&s_lock);
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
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
        portENTER_CRITICAL(&s_lock);
        s_status = status;
        portEXIT_CRITICAL(&s_lock);
        vTaskDelay(pdMS_TO_TICKS(TOF_POLL_MS));
    }
    vTaskSuspend(NULL);
}

esp_err_t od2_tof_service_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (!drv_gp2ap04vt_init()) {
        APP_LOGE(TAG, "GP2AP04VT initialization failed");
        return ESP_FAIL;
    }
    const size_t slot_count = drv_gp2ap04vt_sensor_cnt();
    if (slot_count == 0U || slot_count > 3U) {
        drv_gp2ap04vt_deinit();
        return ESP_ERR_INVALID_SIZE;
    }
    portENTER_CRITICAL(&s_lock);
    s_status = (od2_tof_status_t){ .slot_count = slot_count };
    for (size_t index = 0U; index < slot_count; ++index) {
        s_status.slots[index].error_code = UINT16_MAX;
    }
    portEXIT_CRITICAL(&s_lock);
    s_started = true;
    s_task    = xTaskCreateStatic(
        tof_task, "tof_service", TOF_TASK_STACK_BYTES / sizeof(StackType_t), NULL, TOF_TASK_PRIORITY, s_task_stack,
        &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        drv_gp2ap04vt_deinit();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_tof_service_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    vTaskDelete(s_task);
    s_task = NULL;
    drv_gp2ap04vt_deinit();
}

bool od2_tof_service_get_status(od2_tof_status_t *status)
{
    if (status == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *status = s_status;
    portEXIT_CRITICAL(&s_lock);
    return true;
}
