/**
 * @file keypad_device.c
 * @brief GN1650 扫描与显示设备适配；手控业务只依赖逻辑按键。
 */
#include "device_adapters.h"

#include "drv_gn1650.h"

static const keypad_port_t port_ = {
    .start     = drv_gn1650_start,
    .stop      = drv_gn1650_stop,
    .read_keys = drv_gn1650_read_keys,
    .display   = drv_gn1650_display_text,
};

/** @copydoc keypad_device */
const keypad_port_t *keypad_device(void)
{
    return &port_;
}
