/** @file od2_diagnostic_console.c @brief USB 人机诊断，显示快照有效性、时间和分阶段证据。 */
#include "od2_diagnostic_console.h"
#include "od2_trace_console.h"

#include <stdio.h>
#include <string.h>

#include "od2_ble_unpair.h"
#include "od2_control_diagnostic_console.h"
#include "od2_exchange.h"
#include "od2_product_limits.h"
#include "od2_supervisor.h"
#include "osal_api.h"

static void (*timing_)(void);
static od2_device_diag_read_t device_read_;

void od2_diagnostic_console_bind(void (*timing)(void), od2_device_diag_read_t device_read)
{
    timing_      = timing;
    device_read_ = device_read;
}

/** @brief 输出有效样本年龄；无有效事实时显示 unavailable。@param age_ms 单调时刻差，已按回绕计算。 */
static void print_age(const char *name, bool valid, uint32_t age_ms)
{
    if (valid)
        printf(" %s=%lu", name, (unsigned long)age_ms);
    else
        printf(" %s=unavailable", name);
}

/** @brief 输出桌轴状态与字段年龄，不把无效默认值当作实际高度。 */
static void print_desk(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    printf("desk: valid=1 online=%u moving=%u height_valid=%u", desk->online, desk->moving, desk->height_valid);
    if (desk->height_valid)
        printf(" height=%ldmm", (long)desk->height_mm);
    else
        printf(" height=unavailable");
    printf(" target_valid=%u", desk->target_valid);
    if (desk->target_valid)
        printf(" target=%ldmm", (long)desk->target_mm);
    else
        printf(" target=unavailable");
    printf(" error_valid=%u", desk->error_valid);
    if (desk->error_valid)
        printf(" err=0x%02x", desk->error_code);
    else
        printf(" err=unavailable");
    print_age("height_age_ms", desk->height_valid, now_ms - desk->sampled_ms);
    print_age("error_age_ms", desk->error_valid, now_ms - desk->error_sampled_ms);
    if (!desk->online)
        printf(" source=last-known");
    printf("\r\n");
}

/** @brief 小桌板健康枚举的诊断名称。 */
static const char *keyboard_health_name(od2_keyboard_health_t health)
{
    switch (health) {
    case OD2_KEYBOARD_HEALTH_NONE:
        return "none";
    case OD2_KEYBOARD_HEALTH_HOMING_FAILED:
        return "homing-failed";
    case OD2_KEYBOARD_HEALTH_HARDWARE_FAULT:
        return "hardware-fault";
    default:
        return "unknown";
    }
}

/** @brief 小桌板运动失败事实的诊断名称。 */
static const char *keyboard_motion_failure_name(od2_keyboard_motion_failure_t failure)
{
    switch (failure) {
    case OD2_KEYBOARD_MOTION_OK:
        return "none";
    case OD2_KEYBOARD_MOTION_REJECTED:
        return "rejected";
    case OD2_KEYBOARD_MOTION_BLOCKED:
        return "blocked";
    case OD2_KEYBOARD_MOTION_OUTER_BLOCKED:
        return "outer-blocked";
    default:
        return "unknown";
    }
}

/** @brief 输出小桌板业务事实与原始诊断；模式确认不是实际零速证明。
 * @param keyboard 已发布的小桌板快照；非空且快照有效。
 * @param now_ms 单调毫秒，用于计算字段年龄。
 */
static void print_keyboard(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    printf(
        "keyboard: valid=1 online=%u moving=%u origin=%u limit=%u outer_limit=%u position_valid=%u", keyboard->online,
        keyboard->moving, keyboard->origin_valid, keyboard->limit_active, keyboard->outer_limit_reached,
        keyboard->position_valid);
    if (keyboard->position_valid)
        printf(" position=%.1fmm", (double)keyboard->position_mm);
    else
        printf(" position=unavailable");
    if (keyboard->origin_valid)
        printf(" target=%.1fmm", (double)keyboard->target_mm);
    else
        printf(" target=unavailable");
    if (keyboard->velocity_sampled_ms != 0U)
        printf(" velocity=%.1frpm", (double)keyboard->velocity_rpm);
    else
        printf(" velocity=unavailable");
    const bool bus_valid = keyboard->online && keyboard->bus_current_valid;
    printf(" bus_current_valid=%u", (unsigned)bus_valid);
    if (bus_valid)
        printf(" current=%umA current_kind=bus", keyboard->current_ma);
    else
        printf(" current=unavailable");

    printf(
        " speed_loop=%u current_loop=%u idle_mode_verified=%u fault=0x%02x\r\n", keyboard->speed_loop_active,
        keyboard->current_loop_active, keyboard->idle_mode_verified, keyboard->fault_code);
    printf("keyboard.freshness:");
    print_age("view_sample_age_ms", keyboard->online, now_ms - keyboard->sampled_ms);
    print_age("position_age_ms", keyboard->position_sampled_ms != 0U, now_ms - keyboard->position_sampled_ms);
    print_age("velocity_age_ms", keyboard->velocity_sampled_ms != 0U, now_ms - keyboard->velocity_sampled_ms);
    print_age("iq_age_ms", keyboard->iq_current_valid, now_ms - keyboard->iq_current_sampled_ms);
    printf("\r\n");
    printf("keyboard_protection:");
    if (keyboard->iq_current_valid)
        printf(" iq_raw=%d", keyboard->iq_current_raw);
    else
        printf(" iq_raw=unavailable");
    printf(
        " iq_valid=%u stall_bus_current_raw=%u stall_level=%u fault_latched=%u mode_failed=%u homing_failed=%u "
        "health=%u motion_phase=%u motion_failure=%u health_reason=%s motion_failure_reason=%s\r\n",
        keyboard->iq_current_valid, keyboard->speed_loop_stall_bus_current_raw,
        (unsigned)keyboard->speed_loop_stall_level, keyboard->fault_latched, keyboard->mode_failed,
        keyboard->homing_failed, (unsigned)keyboard->health, (unsigned)keyboard->motion_phase,
        (unsigned)keyboard->motion_failure, keyboard_health_name(keyboard->health),
        keyboard_motion_failure_name(keyboard->motion_failure));
}

/** @brief 保留原压力遥测字段，未准备的数据不显示为零。 */
static void print_pressure(const od2_pressure_guard_snapshot_t *pressure)
{
    if (pressure->delta_raw == 0U) {
        printf("pressure_protection: valid=0\r\n");
        return;
    }
    printf(
        "pressure_protection: raw_a=%d raw_b=%d filtered_a=%d filtered_b=%d base_a=%d base_b=%d delta=%u level=%u\r\n"
        "      ",
        pressure->raw_a, pressure->raw_b, pressure->filtered_a_raw, pressure->filtered_b_raw, pressure->baseline_a_raw,
        pressure->baseline_b_raw, (unsigned)pressure->delta_raw,
        (unsigned)od2_pressure_level_from_delta_raw(pressure->delta_raw));
}

/** @brief 展示一次实际业务发布；失效时不访问设备值。 */
static void print_observation(bool fault_detail)
{
    od2_observation_t observation;
    if (!od2_exchange_read_view(&observation)) {
        printf("observation: valid=0\r\n");
        return;
    }
    const uint32_t now_ms = osal_now_ms();
    printf(
        "observation: valid=1 published_ms=%lu age_ms=%lu\r\n", (unsigned long)observation.published_ms,
        (unsigned long)(now_ms - observation.published_ms));
    if (observation.desk_valid)
        print_desk(&observation.desk, now_ms);
    else
        printf("desk: valid=0\r\n");
    printf("keypad: child_lock=%u\r\n", (unsigned)observation.control.hand_child_lock);
    if (observation.keyboard_valid)
        print_keyboard(&observation.keyboard, now_ms);
    else
        printf("keyboard: valid=0\r\n");
    print_pressure(&observation.pressure);
    if (fault_detail)
        od2_diagnostic_print_pressure(&observation.pressure.diagnostic);
    if (observation.follow_valid)
        printf(
            "follow: state=%u enabled=%u delta=%umm cycle=%u\r\n", (unsigned)observation.follow.state,
            observation.follow.follow_enabled, (unsigned)observation.follow.follow_height_delta_mm,
            observation.follow.cycle_active);
    else
        printf("follow: valid=0\r\n");
    printf(
        "gear: active=%u phase=%u status=%u target=%u\r\n", observation.control.gear_sequence_active,
        observation.control.gear_phase, (unsigned)observation.control.gear_action.status,
        observation.control.gear_action.gear);
}

/** @brief 仅打印现有路由观察值；计数的根因不由显示层推断。 */
static void print_routes(void)
{
    static const char *const routes[] = { "control", "direct", "mesh" };
    for (unsigned i = 0U; i < OD2_ENDPOINT_COUNT; ++i) {
        od2_route_stats_t route;
        od2_exchange_statistics((od2_endpoint_t)i, &route);
        printf(
            "exchange.%s: offered=%lu delivered=%lu full=%lu closed=%lu purged=%lu peak=%lu max_wait_ms=%lu "
            "coalesced=%lu\r\n",
            routes[i], (unsigned long)route.offered, (unsigned long)route.delivered, (unsigned long)route.full,
            (unsigned long)route.closed, (unsigned long)route.discarded, (unsigned long)route.peak,
            (unsigned long)route.max_wait_ms, (unsigned long)route.coalesced);
    }
}

/** @brief 任务/执行池统计加 OSAL 堆及当前 USB 栈余量。 */
static void print_timing(void)
{
    if (timing_)
        timing_();
    printf(
        "resource: heap=%lu min_heap=%lu stack_free=%u internal_heap=%lu internal_min_heap=%lu\r\n",
        (unsigned long)osal_heap_free_bytes(OSAL_HEAP_DEFAULT),
        (unsigned long)osal_heap_minimum_bytes(OSAL_HEAP_DEFAULT), (unsigned)osal_task_stack_high_water_mark(NULL),
        (unsigned long)osal_heap_free_bytes(OSAL_HEAP_INTERNAL),
        (unsigned long)osal_heap_minimum_bytes(OSAL_HEAP_INTERNAL));
}

/** @brief 查看真实启动步骤的首错/末错和当前状态，未尝试不显示假成功。 */
static void print_boot(void)
{
    for (unsigned i = 0U; i < OD2_BOOT_STEP_COUNT; ++i) {
        const od2_boot_step_t step = (od2_boot_step_t)i;
        od2_boot_step_view_t  view;
        if (!od2_supervisor_step_snapshot(step, &view))
            continue;
        printf("boot.%s: attempts=%lu", od2_supervisor_step_name(step), (unsigned long)view.attempts);
        if (view.attempts == 0U) {
            printf(" state=not-attempted\r\n");
            continue;
        }
        printf(
            " current_error=%s(%d) updated_ms=%lu", od2_status_name(view.current_error), view.current_error,
            (unsigned long)view.updated_ms);
        if (view.first_error != OD2_OK)
            printf(
                " first_error=%s(%d) first_error_ms=%lu last_error=%s(%d) last_error_ms=%lu\r\n",
                od2_status_name(view.first_error), view.first_error, (unsigned long)view.first_error_ms,
                od2_status_name(view.last_error), view.last_error, (unsigned long)view.last_error_ms);
        else
            printf(" first_error=none last_error=none\r\n");
    }
}

/** @brief TOF 每槽数据和采样健康独立展示，不触发新的读取。 */
static void print_tof_slot(size_t slot, const od2_device_diagnostic_t *device, uint32_t now_ms)
{
    const od2_tof_slot_t             *sample = &device->tof.slots[slot];
    const od2_diag_tof_slot_health_t *health = &device->tof_health[slot];
    printf(
        "tof.%u: ready=%u sample_present=%u distance_valid=%u too_close=%u", (unsigned)slot, sample->ready,
        sample->sample_present, sample->distance_valid, sample->too_close);
    if (sample->distance_valid && sample->sample_present)
        printf(" distance_mm=%.1f", (double)sample->distance_mm);
    else
        printf(" distance_mm=unavailable");
    if (sample->sample_present)
        printf(" error=0x%04x sequence=%lu", sample->error_code, (unsigned long)sample->sample_sequence);
    else
        printf(" error=unavailable sequence=unavailable");
    print_age("sample_age_ms", sample->sample_present, now_ms - sample->sampled_ms);
    printf("\r\n");
    if (!health->health_valid) {
        printf("tof.%u.health: available=0\r\n", (unsigned)slot);
        return;
    }
    printf(
        "tof.%u.health: attempts=%lu read_failures=%lu not_ready=%lu no_new_frame=%lu new_frames=%lu valid_ranges=%lu",
        (unsigned)slot, (unsigned long)health->attempts, (unsigned long)health->read_failures,
        (unsigned long)health->not_ready, (unsigned long)health->no_new_frame, (unsigned long)health->new_frames,
        (unsigned long)health->valid_ranges);
    print_age("last_attempt_age_ms", health->attempts != 0U, now_ms - health->last_attempt_ms);
    print_age("last_frame_age_ms", health->new_frames != 0U, now_ms - health->last_frame_ms);
    print_age("last_valid_age_ms", health->valid_ranges != 0U, now_ms - health->last_valid_ms);
    printf("\r\n");
}

/** @brief 调用注入的设备诊断接口；各快照采集时间不假定相同。 */
static void print_device_fault(void)
{
    if (!device_read_)
        return;
    od2_device_diagnostic_t device;
    device_read_(&device);
    const uint32_t now_ms = osal_now_ms();
    if (device.homing_available)
        printf(
            "tray.homing: available=1 phase=%s last_reason=%s sample_age_ms=%lu\r\n", device.homing_phase,
            device.homing_reason, (unsigned long)(now_ms - device.homing_sampled_ms));
    else
        printf("tray.homing: available=0\r\n");
    printf(
        "tray.rx: valid_frames=%lu discarded_bytes=%lu resync_events=%lu read_errors=%lu",
        (unsigned long)device.tray_valid_frames, (unsigned long)device.tray_discarded_bytes,
        (unsigned long)device.tray_resync_events, (unsigned long)device.tray_read_errors);
    print_age("last_valid_age_ms", device.tray_valid_frames != 0U, now_ms - device.tray_last_valid_ms);
    printf("\r\n");
    if (!device.tof_available || device.tof.slot_count > sizeof(device.tof_health) / sizeof(device.tof_health[0])) {
        printf("tof: available=0\r\n");
        return;
    }
    printf("tof: available=1 slots=%u\r\n", (unsigned)device.tof.slot_count);
    for (size_t slot = 0U; slot < device.tof.slot_count; ++slot)
        print_tof_slot(slot, &device, now_ms);
}

/** @brief 核对会话维护事务只读状态，不主动解绑或重启广播。 */
static void print_unpair(void)
{
    od2_ble_unpair_status_t status;
    od2_ble_unpair_status(&status);
    printf(
        "ble.unpair: phase=%u generation=%lu reason=%s deadline_armed=%u", (unsigned)status.phase,
        (unsigned long)status.generation, status.reason ? status.reason : "unavailable", status.deadline_armed);
    if (status.deadline_armed)
        printf(" deadline_ms=%lu", (unsigned long)status.deadline_ms);
    printf("\r\n");
}

void od2_diagnostic_handle_status(char *line)
{
    (void)line;
    print_observation(false);
    od2_system_snapshot_t system;
    if (od2_supervisor_snapshot(&system))
        printf("components: ready=0x%04x failed=0x%04x\r\n", system.initialized_mask, system.failed_mask);
    else
        printf("components: valid=0\r\n");
    print_routes();
    print_timing();
    fflush(stdout);
}

void od2_diagnostic_handle_diag(char *line)
{
    char      command[16] = { 0 };
    char      extra[2];
    const int fields = line ? sscanf(line, "%*s %15s %1s", command, extra) : 0;
    if (fields != 1) {
        printf("usage: diag boot|timing|fault|trace|config\r\n");
        return;
    }
    if (!strcmp(command, "boot")) {
        print_boot();
    } else if (!strcmp(command, "timing")) {
        print_timing();
    } else if (!strcmp(command, "fault")) {
        print_observation(true);
        print_device_fault();
        print_unpair();
        od2_diagnostic_print_maintenance();
    } else if (!strcmp(command, "trace")) {
        od2_diagnostic_print_trace();
    } else if (!strcmp(command, "config")) {
        od2_diagnostic_print_config();
    } else {
        printf("usage: diag boot|timing|fault|trace|config\r\n");
    }
    fflush(stdout);
}
