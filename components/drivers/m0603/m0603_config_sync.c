/** @file m0603_config_sync.c @brief 参数逐项写入/确认独立于模式和运动。 */
#include "m0603_config_sync.h"
#include "app_log.h"
#include <stddef.h>

#define SPEED_PI_CONFIG_RETRY_MS  200U
#define SPEED_PI_CONFIG_RETRY_MAX 3U
#define SPEED_PI_SELECTOR_BASE    0x50U
static const char *const TAG = "m0603b223";
static bool              elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void get_config_selector(uint8_t index, uint8_t *segment, bool *integral)
{
    if (segment != NULL) {
        *segment = (uint8_t)(index / 2U);
    }
    if (integral != NULL) {
        *integral = (index & 0x01U) != 0U;
    }
}

void m0603_config_sync_reset(motor_config_sync_t *state)
{
    state->config_index           = 0U;
    state->config_retry_count     = 0U;
    state->config_command_pending = false;
    state->config_sync_done       = false;
    state->config_sync_failed     = false;
}

void m0603_config_sync_step(const m0603_config_sync_context_t *context, uint32_t now_ms)
{
    motor_config_sync_t *state = context->state;
    if (state->config_sync_done || state->config_sync_failed) {
        return;
    }
    if (state->config_index >= DRV_M0603_SPEED_PI_SEGMENTS * 2U) {
        state->config_sync_done = true;
        APP_LOGI(TAG, "Motor parameter table applied");
        return;
    }
    if (state->config_command_pending && !elapsed(now_ms, state->last_config_command_ms + SPEED_PI_CONFIG_RETRY_MS)) {
        return;
    }
    if (state->config_retry_count >= SPEED_PI_CONFIG_RETRY_MAX) {
        state->config_sync_failed = true;
        (void)context->stop();
        APP_LOGE(TAG, "Motor parameter sync failed: index=%u", (unsigned int)state->config_index);
        return;
    }
    uint8_t segment  = 0U;
    bool    integral = false;
    get_config_selector(state->config_index, &segment, &integral);
    const m0603b223_speed_pi_config_t request = {
        .motor_id = context->motor_id,
        .segment  = segment,
        .integral = integral,
        .value    = integral ? context->config->speed_i_num[segment] : context->config->speed_p_num[segment],
        .action   = M0603B223_SPEED_PI_WRITE,
    };
    if (!context->send(&request)) {
        return;
    }
    state->config_command_pending = true;
    state->last_config_command_ms = now_ms;
    ++state->config_retry_count;
    if (context->uart_log_enabled) {
        APP_LOGI(
            TAG, "Motor parameter send: index=%u segment=%u type=%c retry=%u", (unsigned int)state->config_index,
            (unsigned int)segment, integral ? 'I' : 'P', (unsigned int)state->config_retry_count);
    }
}
void m0603_config_sync_accept(motor_config_sync_t *state, uint8_t selector)
{
    if (!state->config_sync_done && state->config_command_pending &&
        selector == (uint8_t)(SPEED_PI_SELECTOR_BASE + state->config_index)) {
        ++state->config_index;
        state->config_retry_count     = 0U;
        state->config_command_pending = false;
    }
}
