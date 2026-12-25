/**
 * @file od2_persist_jobs.h
 * @brief 一个不可覆盖的持久化请求，内联持有齿位对或标量，后台只返回存储结果。
 */
#ifndef OD2_PERSIST_JOBS_H
#define OD2_PERSIST_JOBS_H
#include "od2_contracts.h"
#include "od2_status.h"

typedef struct {
    od2_command_type_t type;
    uint16_t           value;
    uint16_t           heights[OD2_GEAR_COUNT];
    float              positions[OD2_GEAR_COUNT];
} od2_persist_request_t;

/** @brief 将唯一写入步骤绑定到慢池；尚未启动执行器或绑定失败返回 false。 */
bool od2_persist_jobs_start(void);
/** @brief 生命周期所有者先停止提交并取回所有结果，再解绑；此接口不丢弃已受理写入。 */
void od2_persist_jobs_stop(void);
/** @brief 按值复制标量或成对档位表；关闭或上笔结果未取回时返回 false，绝不覆盖旧值。 */
bool od2_persist_jobs_submit(const od2_persist_request_t *request);
/**
 * @brief 由控制所有者取回后台写入结果，再决定业务回执及是否应用配置。
 * @param[out] request 先前提交的不可变值副本，与 result 对应。
 * @param[out] result 后端的实际返回码，不表示外设动作完成。
 * @return true 表示已交付一笔并释放槽；无完成或输出为空返回 false。
 */
bool od2_persist_jobs_take(od2_persist_request_t *request, od2_status_t *result);
/** @brief 只读恢复 A 的 od2_press/delta 原始 U16；不隐式初始化、迁移或修补存储。 */
od2_status_t od2_pressure_pref_read(uint16_t *delta);
#endif /* !OD2_PERSIST_JOBS_H */
