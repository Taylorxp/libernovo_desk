/**
 * @file od2_persistence_contract.h
 * @brief 一笔不可覆盖的持久化意图；不依赖存储后端与执行器。
 */
#pragma once
#include "od2_command_contract.h"
#include "od2_product_limits.h"

typedef struct od2_persist_request {
    od2_command_type_t type;
    uint16_t           value;
    uint16_t           heights[OD2_GEAR_COUNT];
    float              positions[OD2_GEAR_COUNT];
} od2_persist_request_t;
