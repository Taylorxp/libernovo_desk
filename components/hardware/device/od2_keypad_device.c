/**
 * @file od2_keypad_device.c
 * @brief GN1650 扫描与显示设备适配；手控业务只依赖逻辑按键。
 */
#include "od2_device_adapters.h"

#include "od2_gn1650.h"

static const od2_keypad_port_t port_ = {
    .start     = od2_gn1650_start,
    .stop      = od2_gn1650_stop,
    .read_keys = od2_gn1650_read_keys,
    .display   = od2_gn1650_display_text,
};

/** @copydoc od2_keypad_device */
const od2_keypad_port_t *od2_keypad_device(void)
{
    return &port_;
}
