/**
 * @file app_persistence_contract.h
 * @brief 一笔不可覆盖的持久化意图；不依赖存储后端与执行器。
 */
#pragma once
#include "app_command_contract.h"
#include "app_product_limits.h"

typedef struct app_persist_request {
    app_command_type_t type;
    uint16_t           value;
    uint16_t           heights[APP_GEAR_COUNT];
    float              positions[APP_GEAR_COUNT];
} app_persist_request_t;
