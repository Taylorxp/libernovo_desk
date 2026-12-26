/**
 * @file od2_pressure_device.c
 * @brief 双路压力膜设备采样适配，保留无效和饱和语义。
 */
#include "od2_device_adapters.h"

#include "bsp_pressure_film.h"

_Static_assert((unsigned)OD2_PRESSURE_CHANNEL_A_MASK == (unsigned)BSP_PRESSURE_FILM_CHANNEL_A_MASK, "A mask ABI");
_Static_assert((unsigned)OD2_PRESSURE_CHANNEL_B_MASK == (unsigned)BSP_PRESSURE_FILM_CHANNEL_B_MASK, "B mask ABI");

/** @copydoc od2_pressure_device_read */
bool od2_pressure_device_read(od2_pressure_sample_t *sample)
{
    if (!sample)
        return false;
    bsp_pressure_film_sample_t raw   = { .raw_a = -1, .raw_b = -1 };
    const bool                 valid = bsp_pressure_film_read(&raw);
    *sample                          = (od2_pressure_sample_t){
                                 .raw_a          = raw.raw_a,
                                 .raw_b          = raw.raw_b,
                                 .valid_mask     = raw.valid_mask,
                                 .saturated_mask = raw.saturated_mask,
    };
    return valid;
}
