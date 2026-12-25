/**
 * @file od2_exchange.h
 * @brief OD2 固定路由：生产者只复制消息，控制、直连和 Mesh 各自消费。
 */
#ifndef OD2_EXCHANGE_H
#define OD2_EXCHANGE_H

#include "od2_events.h"

typedef enum {
    OD2_ENDPOINT_CONTROL,
    OD2_ENDPOINT_DIRECT,
    OD2_ENDPOINT_MESH,
    OD2_ENDPOINT_COUNT
} od2_endpoint_t;

typedef enum {
    OD2_NOTICE_RESULT,
    OD2_NOTICE_OUTCOME,
    OD2_NOTICE_STATE,
    OD2_NOTICE_FAULT
} od2_notice_kind_t;

typedef struct {
    od2_notice_kind_t kind;
    union {
        od2_command_result_t result;
        od2_operation_outcome_t outcome;
        od2_state_changed_event_t state;
        od2_component_fault_event_t fault;
    } data;
} od2_notice_t;

/** 统计按路由区分满/未上线；水位指消息个数，不是栈字节。 */
typedef struct {
    uint32_t offered, delivered, full, closed, discarded, peak, max_wait_ms;
} od2_route_stats_t;

bool od2_exchange_start(void);
void od2_exchange_open(od2_endpoint_t endpoint, bool open);
bool od2_exchange_command(const od2_command_t *command);
typedef struct {
    od2_command_t command;
    bool canceled;
} od2_delivery_t;
bool od2_exchange_take_command(od2_delivery_t *delivery, uint32_t timeout_ms);
/** 仅 Control 等待配置写时使用；dispatch 成败必须随后交给 finish_stop。 */
bool od2_exchange_take_stop(od2_command_t *stop);
void od2_exchange_finish_stop(bool dispatched);
bool od2_exchange_result(const od2_command_result_t *result);
bool od2_exchange_outcome(const od2_operation_outcome_t *outcome);
bool od2_exchange_state(const od2_state_changed_event_t *state);
bool od2_exchange_fault(const od2_component_fault_event_t *fault);
bool od2_exchange_take_notice(od2_notice_t *notice);
bool od2_exchange_gear(const od2_mesh_gear_event_t *gear);
bool od2_exchange_take_gear(od2_mesh_gear_event_t *gear);
void od2_exchange_statistics(od2_endpoint_t endpoint, od2_route_stats_t *out);

#endif /* OD2_EXCHANGE_H */
