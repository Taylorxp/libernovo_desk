/**
 * @file drv_gp2ap04vt_init.c
 * @brief GP2AP04VT 驱动：总线生命周期、多传感器菊花链初始化与校准槽簿记。
 *
 * 初始化序列：槽 0 在广播地址完成 device id（0x3F）→
 * 固件下载 → checksum 校验；槽数 >1 时进入菊花链寻址模式逐槽分配动态地址
 * （0x40 起，chain 脚门控）；随后逐槽配置寄存器并启动连续测距。
 */

#include "drv_gp2ap04vt.h"
#include "drv_gp2ap04vt_internal.h"

#include "gp2ap04vt_firmware.h"
#include "gp2ap04vt_logic.h"

#include "app_log.h"
#include "bsp_tof.h"

#include <inttypes.h>
#include <string.h>

static const char *const TAG = "drv_gp2ap04vt";

/* 传感器数量来自 features.cmake，允许在 1..3 之间匹配实际硬件拓扑。 */
#ifndef CONFIG_APP_TOF_SENSOR_COUNT
#define CONFIG_APP_TOF_SENSOR_COUNT 1
#endif /* !CONFIG_APP_TOF_SENSOR_COUNT */
#define GP2AP04VT_SENSOR_CNT ((size_t)CONFIG_APP_TOF_SENSOR_COUNT)

static drv_gp2ap04vt_slot_t slots_[DRV_GP2AP04VT_MAX_SLOTS];
static bool                 ranging_;

size_t drv_gp2ap04vt_sensor_cnt(void)
{
    return GP2AP04VT_SENSOR_CNT;
}

drv_gp2ap04vt_slot_t *drv_gp2ap04vt_slots(void)
{
    return slots_;
}

bool drv_gp2ap04vt_ranging_active(void)
{
    return ranging_;
}

void drv_gp2ap04vt_set_ranging_active(bool active)
{
    ranging_ = active;
}

void drv_gp2ap04vt_set_restored_offs(size_t slot, int32_t offs_user, bool valid)
{
    if (slot >= GP2AP04VT_SENSOR_CNT) {
        return;
    }
    slots_[slot].restored_valid     = valid;
    slots_[slot].restored_offs_user = offs_user;
}

/**
 * @brief 将 GP2AP04VT I2C 操作枚举转换为日志名称。
 * @param operation I2C 操作类型。
 * @return 操作名称常量；未知值返回 `"unknown"`。
 */
static const char *operation_name_(drv_gp2ap04vt_i2c_operation_t operation)
{
    switch (operation) {
    case DRV_GP2AP04VT_OP_READ:
        return "read";
    case DRV_GP2AP04VT_OP_WRITE:
        return "write";
    default:
        return "none";
    }
}

/* 失败分支的补充诊断：锁存的首个失败事务（方向/寄存器/长度/重试）与
 * 此前成功事务数，用于区分页写、内部 checksum 读等具体失败位置。 */
static void log_i2c_failure_(const char *stage)
{
    const drv_gp2ap04vt_i2c_err_t *err = drv_gp2ap04vt_porting_last_err();
    APP_LOGE(
        TAG, "I2C failure in %s: op=%s reg=0x%02X len=%u attempts=%u ok=%" PRIu32, stage,
        operation_name_(err->operation), err->reg, err->len, err->attempts, err->ok_transactions);
}

bool drv_gp2ap04vt_configure_and_start_ranging(drv_gp2ap04vt_slot_t *slot)
{
    struct gp2ap04vt_sensor *dev = &slot->dev;
    gp2ap04vt_logic_range_filt_rst(&slot->range_filt);
    dev->data.mode = MODE_SENSOR_OFF;
    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_init_sensor(dev);
    if (dev->data.offset_user != 0) {
        gp2ap04vt_set_offset_data(dev);
    }
    gp2ap04vt_start_ranging(dev);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Sensor configuration or ranging start failed at address 0x%02X", dev->target_addr);
        log_i2c_failure_("sensor config");
        return false;
    }
    return true;
}

/* 器件 ID、固件下载与 checksum 都通过槽 0 在共享基准地址上广播完成，
 * 多颗传感器同时接收同一固件。 */
static bool initialize_devs_broadcast_(void)
{
    drv_gp2ap04vt_porting_clear_err();
    const uint8_t dev_id = gp2ap04vt_get_device_id(&slots_[0].dev);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Device id read failed (i2c error)");
        log_i2c_failure_("device id read");
        return false;
    }
    if (dev_id != DEVICE_ID) {
        APP_LOGE(TAG, "Device id mismatch: expected=0x%02X actual=0x%02X", DEVICE_ID, dev_id);
        return false;
    }

    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_write_firmware(&slots_[0].dev);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Firmware download failed");
        log_i2c_failure_("firmware download");
        return false;
    }

    drv_gp2ap04vt_porting_clear_err();
    const uint16_t chksum = gp2ap04vt_read_checksum(&slots_[0].dev);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Firmware checksum read failed (i2c error)");
        log_i2c_failure_("checksum read");
        return false;
    }
    if (chksum != FIRMWARE_CHECKSUM) {
        APP_LOGE(TAG, "Firmware checksum mismatch: expected=0x%04X actual=0x%04X", FIRMWARE_CHECKSUM, chksum);
        return false;
    }
    APP_LOGI(TAG, "Device ID and firmware checksum verified");
    return true;
}

/* 动态地址写入逐字对齐手册 §5.3：走 0x29 广播（vendor api 内部切
 * target_addr），由各传感器 GPIO0 门控；
 * set_gpio1 走已分配地址逐颗使能。 */
static bool assign_daisy_chain_addresses_(void)
{
    if (!bsp_tof_chain_set(false)) {
        APP_LOGE(TAG, "Failed to drive chain pin low");
        return false;
    }
    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_set_multiple_sensors_dc(&slots_[0].dev, DYNAMIC_ADDRESS_SETTING_MODE);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Failed to enter daisy chain address mode");
        log_i2c_failure_("daisy chain mode");
        return false;
    }

    if (!bsp_tof_chain_set(true)) {
        APP_LOGE(TAG, "Failed to drive chain pin high");
        return false;
    }
    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_set_dynamic_address(&slots_[0].dev, gp2ap04vt_logic_default_slot_addr(0U, true));
    if (!bsp_tof_chain_set(false)) {
        APP_LOGE(TAG, "Failed to drive chain pin low");
        return false;
    }
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Failed to address sensor 1");
        log_i2c_failure_("dynamic address 1");
        return false;
    }

    for (size_t idx = 1U; idx < GP2AP04VT_SENSOR_CNT; ++idx) {
        drv_gp2ap04vt_porting_clear_err();
        gp2ap04vt_set_gpio1(&slots_[idx - 1U].dev, 1U);
        gp2ap04vt_set_dynamic_address(&slots_[idx].dev, gp2ap04vt_logic_default_slot_addr((uint8_t)idx, true));
        gp2ap04vt_set_gpio1(&slots_[idx - 1U].dev, 0U);
        if (drv_gp2ap04vt_porting_failed()) {
            APP_LOGE(TAG, "Failed to address sensor %u", (unsigned)(idx + 1U));
            log_i2c_failure_("dynamic address");
            return false;
        }
    }

    drv_gp2ap04vt_porting_clear_err();
    gp2ap04vt_set_multiple_sensors_dc(&slots_[0].dev, NORMAL_MODE);
    if (drv_gp2ap04vt_porting_failed()) {
        APP_LOGE(TAG, "Failed to leave daisy chain address mode");
        log_i2c_failure_("normal mode");
        return false;
    }
    APP_LOGI(TAG, "Daisy chain addresses assigned");
    return true;
}

/**
 * @brief 初始化 GP2AP04VT 多槽位状态和硬件资源。
 * @return 初始化成功时返回 true。
 */
static bool initialize_slots_(void)
{
    for (size_t idx = 0U; idx < GP2AP04VT_SENSOR_CNT; ++idx) {
        drv_gp2ap04vt_slot_t *slot = &slots_[idx];
        memset(&slot->dev, 0, sizeof(slot->dev));
        slot->dev.target_addr        = bsp_tof_broadcast_addr(); /* 广播基准（board_cfg.h 单一来源） */
        slot->dev.data.sensor_status = NOT_CALIBRATED;
        slot->dev.data.offset_user   = 0;
        slot->dev.data.offset_0p1mm  = 0;
        slot->dev.data.xtalk_user    = 0;
        slot->dev.data.mode          = MODE_SENSOR_OFF;

        /* 持久化偏移恢复。 */
        if (slot->restored_valid && gp2ap04vt_logic_is_valid_offs(slot->restored_offs_user)) {
            slot->dev.data.sensor_status = USER_OFFSET_CALIBRATION_DONE;
            slot->dev.data.offset_user   = slot->restored_offs_user;
            slot->dev.data.offset_0p1mm  = slot->restored_offs_user * 15 / 10;
            APP_LOGI(TAG, "Sensor %u restored offset_user=%" PRId32, (unsigned)(idx + 1U), slot->restored_offs_user);
        }
    }
    ranging_ = false;

    if (!bsp_tof_init()) {
        APP_LOGE(TAG, "Bsp_tof_init failed");
        return false;
    }
    if (!initialize_devs_broadcast_()) {
        bsp_tof_deinit();
        return false;
    }

    if (GP2AP04VT_SENSOR_CNT > 1U && !assign_daisy_chain_addresses_()) {
        bsp_tof_deinit();
        return false;
    }

    for (size_t idx = 0U; idx < GP2AP04VT_SENSOR_CNT; ++idx) {
        if (!drv_gp2ap04vt_configure_and_start_ranging(&slots_[idx])) {
            bsp_tof_deinit();
            return false;
        }
    }
    return true;
}

bool drv_gp2ap04vt_init(void)
{
    /* 互斥锁先于任何跨任务入口创建（init 处于启动早期单线程阶段）；
     * 槽位数与逻辑组件上限编译期耦合，防两侧独立漂移。 */
    _Static_assert(DRV_GP2AP04VT_MAX_SLOTS == GP2AP04VT_LOGIC_MAX_SENSORS, "slot count diverged from logic");
    if (!drv_gp2ap04vt_porting_mutex_create())
        return false;
    drv_gp2ap04vt_rst_latest_samples();

    if (!initialize_slots_()) {
        return false;
    }

    ranging_ = true;
    APP_LOGI(TAG, "Ranging started on %u sensor(s)", (unsigned)GP2AP04VT_SENSOR_CNT);
    return true;
}

void drv_gp2ap04vt_deinit(void)
{
    if (!ranging_) {
        return;
    }
    for (size_t idx = 0U; idx < GP2AP04VT_SENSOR_CNT; ++idx) {
        drv_gp2ap04vt_porting_clear_err();
        gp2ap04vt_stop_ranging(&slots_[idx].dev);
        slots_[idx].calibrating   = false;
        slots_[idx].cal_completed = false;
    }
    ranging_ = false;
    bsp_tof_deinit();
}

bool drv_gp2ap04vt_is_rdy(void)
{
    return ranging_;
}
