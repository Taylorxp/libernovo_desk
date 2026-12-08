/**
 * @file od2_follow_service.h
 * @brief 声明距离跟随和升降联动状态机接口。
 */
#ifndef OD2_FOLLOW_SERVICE_H
#define OD2_FOLLOW_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "od2_contracts.h"

/** 跟随与升降联动的完整运行状态。 */
typedef struct od2_follow_status {
    od2_follow_state_t state;
    bool follow_enabled;
    bool coordination_enabled;
    uint8_t follow_safe_distance_mm;
    bool completion_success;
    uint32_t completion_sequence;
    esp_err_t completion_error;
    uint32_t completion_os_error;
} od2_follow_status_t;

esp_err_t od2_follow_service_start(void);
void od2_follow_service_stop(void);
esp_err_t od2_follow_service_set_enabled(bool follow_enabled, bool coordination_enabled);
esp_err_t od2_follow_service_set_safe_distance(uint8_t distance_mm);
void od2_follow_service_set_tof_count(size_t count);
void od2_follow_service_set_tof(const od2_tof_slot_t *slot, size_t index);
void od2_follow_service_update(const od2_desk_snapshot_t *desk,
                               const od2_keyboard_snapshot_t *keyboard,
                               uint32_t now_ms);
bool od2_follow_service_get_state(od2_follow_state_t *state);
bool od2_follow_service_get_status(od2_follow_status_t *status);

#endif /* OD2_FOLLOW_SERVICE_H */
