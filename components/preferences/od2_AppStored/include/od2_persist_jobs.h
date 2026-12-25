/**
 * @file od2_persist_jobs.h
 * @brief 一个不可覆盖的持久化请求，内联持有齿位对或标量，后台只返回存储结果。
 */
#ifndef OD2_PERSIST_JOBS_H
#define OD2_PERSIST_JOBS_H
#include "od2_contracts.h"

typedef struct {
    od2_command_type_t type;
    uint16_t value;
    uint16_t heights[OD2_GEAR_COUNT];
    float positions[OD2_GEAR_COUNT];
} od2_persist_request_t;

bool od2_persist_jobs_start(void);
void od2_persist_jobs_stop(void);
bool od2_persist_jobs_submit(const od2_persist_request_t *request);
bool od2_persist_jobs_take(od2_persist_request_t *request, esp_err_t *result);
esp_err_t od2_pressure_pref_read(uint16_t *delta);
#endif /* OD2_PERSIST_JOBS_H */
