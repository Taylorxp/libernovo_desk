/**
 * @file od2_work_pool.h
 * @brief 静态后台执行器：固定成员、顺序轮转，不拥有业务数据。
 */
#ifndef OD2_WORK_POOL_H
#define OD2_WORK_POOL_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { OD2_WORK_OTA, OD2_WORK_MESH, OD2_WORK_PREFS, OD2_WORK_COUNT } od2_work_slot_t;
typedef void (*od2_work_step_t)(uint32_t now_ms);
typedef struct { uint32_t calls, max_step_us, max_gap_ms; } od2_work_stats_t;

bool od2_work_pool_start(void);
bool od2_work_pool_bind(od2_work_slot_t slot, od2_work_step_t step);
/** 只从生命周期管理线程调用，返回后不再有该成员回调持有资源。 */
void od2_work_pool_unbind(od2_work_slot_t slot);
void od2_work_pool_kick(void);
void od2_work_pool_statistics(od2_work_slot_t slot, od2_work_stats_t *stats);
#endif /* OD2_WORK_POOL_H */
