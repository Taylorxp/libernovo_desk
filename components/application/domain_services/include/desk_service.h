/**
 * @file desk_service.h
 * @brief 声明升降桌应用状态机接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_state_model.h"
#include "app_status.h"
#include "device_ports.h"

app_status_t desk_service_start(const desk_port_t *port);
void         desk_service_stop(void);
app_status_t desk_service_handle(const app_command_t *command);
void         desk_service_tick(uint32_t now_ms);
bool         desk_service_snapshot(desk_snapshot_t *snapshot);
