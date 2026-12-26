/** @file m0603_config_sync.h @brief M0603 速度环 PI 参数同步状态及有界确认。 */
#pragma once
#include "m0603b223_proto.h"
#include "od2_m0603_config.h"

typedef struct motor_config_sync {
    uint8_t  config_index;
    uint8_t  config_retry_count;
    uint32_t last_config_command_ms;
    bool     config_command_pending;
    bool     config_sync_done;
    bool     config_sync_failed;
} motor_config_sync_t;
typedef struct m0603_config_sync_context {
    motor_config_sync_t      *state;
    const od2_m0603_config_t *config;
    uint8_t                   motor_id;
    bool (*send)(const m0603b223_speed_pi_config_t *request);
    bool (*stop)(void);
    bool uart_log_enabled;
} m0603_config_sync_context_t;

void m0603_config_sync_reset(motor_config_sync_t *state);
void m0603_config_sync_step(const m0603_config_sync_context_t *context, uint32_t now_ms);
void m0603_config_sync_accept(motor_config_sync_t *state, uint8_t selector);
