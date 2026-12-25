/**
 * @file od2_tof_service.h
 * @brief 声明三槽 TOF 周期采样服务。
 */
#ifndef OD2_TOF_SERVICE_H
#define OD2_TOF_SERVICE_H

#include <stdbool.h>
#include <stddef.h>

#include "od2_contracts.h"
#include "od2_status.h"

struct osal_worker;

/** 当前实际安装的 TOF 槽位状态。 */
typedef struct od2_tof_status {
    size_t         slot_count;
    od2_tof_slot_t slots[3];
} od2_tof_status_t;

od2_status_t od2_tof_service_start(const struct osal_worker *worker);
/** @brief 产品任务表的执行入口。 @param context 未使用；只能由调度器调用。 */
void od2_tof_service_run(void *context);
void od2_tof_service_stop(void);
bool od2_tof_service_get_status(od2_tof_status_t *status);

#endif /* !OD2_TOF_SERVICE_H */
