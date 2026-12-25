/**
 * @file od2_desk_service.h
 * @brief 声明升降桌应用状态机接口。
 */
#ifndef OD2_DESK_SERVICE_H
#define OD2_DESK_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "od2_contracts.h"
#include "od2_status.h"

od2_status_t od2_desk_service_start(void);
void         od2_desk_service_stop(void);
od2_status_t od2_desk_service_handle(const od2_command_t *command);
void         od2_desk_service_tick(uint32_t now_ms);
bool         od2_desk_service_snapshot(od2_desk_snapshot_t *snapshot);

#endif /* !OD2_DESK_SERVICE_H */
