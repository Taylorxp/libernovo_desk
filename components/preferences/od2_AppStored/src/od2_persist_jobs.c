/**
 * @file od2_persist_jobs.c
 * @brief Control 提交不可变持久化意图，后台执行一笔原 A NVS 写，再由 Control 消费结果。
 */
#include "od2_persist_jobs.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"
#include "od2_app_stored.h"
#include "od2_work_pool.h"

typedef enum {
    PERSIST_IDLE,
    PERSIST_QUEUED,
    PERSIST_WRITING,
    PERSIST_DONE
} persist_phase_t;
static struct {
    portMUX_TYPE          lock;
    bool                  open;
    persist_phase_t       phase;
    od2_persist_request_t request;
    esp_err_t             result;
} runtime_ = { .lock = portMUX_INITIALIZER_UNLOCKED };

esp_err_t od2_pressure_pref_read(uint16_t *delta)
{
    if (!delta) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_press", NVS_READONLY, &handle);
    if (error == ESP_OK) {
        error = nvs_get_u16(handle, "delta", delta);
        nvs_close(handle);
    }
    return error;
}

/** @brief 按 A 原有 U16 键提交压力阈值；保留打开、写入或提交阶段的首个错误。 */
static esp_err_t write_pressure(uint16_t delta)
{
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_press", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u16(handle, "delta", delta);
        if (error == ESP_OK) {
            error = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    return error;
}

/** @brief 将七类写入路由给各自的存储实现；不在工作线程修改控制域配置。 */
static esp_err_t write_request(const od2_persist_request_t *r)
{
    switch (r->type) {
    case OD2_CMD_KEYBOARD_SPEED:
        return od2_app_stored_save_speed(r->value);
    case OD2_CMD_FOLLOW_SAFE_DISTANCE:
        return od2_app_stored_save_follow_safe_distance((uint8_t)r->value);
    case OD2_CMD_FOLLOW_HEIGHT_DELTA:
        return od2_app_stored_save_follow_height_delta(r->value);
    case OD2_CMD_DESK_SPEED_LIMIT:
        return od2_app_stored_save_desk_speed_limit((uint8_t)r->value);
    case OD2_CMD_DESK_RUN_SPEED:
        return od2_app_stored_save_desk_run_speed((uint8_t)r->value);
    case OD2_CMD_DESK_GEAR_SAVE:
        return od2_app_stored_save_gears(r->heights, r->positions);
    case OD2_CMD_PRESSURE_LEVEL:
        return write_pressure(r->value);
    default:
        return ESP_ERR_NOT_SUPPORTED;
    }
}

/** @brief 此槽唯一的 NVS 写执行者；未消费结果前生产者不能改写 request。 */
static void work_step(uint32_t now_ms)
{
    (void)now_ms;
    portENTER_CRITICAL(&runtime_.lock);
    bool claimed = runtime_.phase == PERSIST_QUEUED;
    if (claimed) {
        runtime_.phase = PERSIST_WRITING;
    }
    portEXIT_CRITICAL(&runtime_.lock);
    if (claimed) {
        const esp_err_t result = write_request(&runtime_.request);
        portENTER_CRITICAL(&runtime_.lock);
        runtime_.result = result;
        runtime_.phase  = PERSIST_DONE;
        portEXIT_CRITICAL(&runtime_.lock);
    }
}

bool od2_persist_jobs_start(void)
{
    if (!od2_work_pool_bind(OD2_WORK_PREFS, work_step)) {
        return false;
    }
    portENTER_CRITICAL(&runtime_.lock);
    runtime_.open = true;
    portEXIT_CRITICAL(&runtime_.lock);
    return true;
}

void od2_persist_jobs_stop(void)
{
    /* 生命周期调用者先停生产并收完已受理事务的完成结果。 */
    portENTER_CRITICAL(&runtime_.lock);
    runtime_.open = false;
    portEXIT_CRITICAL(&runtime_.lock);
    od2_work_pool_unbind(OD2_WORK_PREFS);
    portENTER_CRITICAL(&runtime_.lock);
    configASSERT(runtime_.phase == PERSIST_IDLE);
    portEXIT_CRITICAL(&runtime_.lock);
}

bool od2_persist_jobs_submit(const od2_persist_request_t *request)
{
    if (!request) {
        return false;
    }
    portENTER_CRITICAL(&runtime_.lock);
    const bool ok = runtime_.open && runtime_.phase == PERSIST_IDLE;
    if (ok) {
        runtime_.request = *request;
        runtime_.phase   = PERSIST_QUEUED;
    }
    portEXIT_CRITICAL(&runtime_.lock);
    if (ok) {
        od2_work_pool_kick();
    }
    return ok;
}

bool od2_persist_jobs_take(od2_persist_request_t *request, esp_err_t *result)
{
    if (!request || !result) {
        return false;
    }
    portENTER_CRITICAL(&runtime_.lock);
    const bool done = runtime_.phase == PERSIST_DONE;
    if (done) {
        *request       = runtime_.request;
        *result        = runtime_.result;
        runtime_.phase = PERSIST_IDLE;
    }
    portEXIT_CRITICAL(&runtime_.lock);
    return done;
}
