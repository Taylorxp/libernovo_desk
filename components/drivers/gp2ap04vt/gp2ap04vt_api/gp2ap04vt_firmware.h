#ifndef _GP2AP04VT_FIRMWARE_H_
#define _GP2AP04VT_FIRMWARE_H_

#include "gp2ap04vt_api.h"

/**
 * @brief Write firmware to gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_write_firmware(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Write firmware to gp2ap04vt sensor for linux.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @param fw_data fw data pointer. 
 * @param size fw size. 
 */
void gp2ap04vt_write_firmware_linux(struct gp2ap04vt_sensor *pdev, unsigned char *fw_data, unsigned int size);

#ifndef __KERNEL__ 
#define FIRMWARE_CHECKSUM 0x2460
#endif

#ifdef __KERNEL__ 
#define FIRMWARE_CHECKSUM 0x38DA
#endif

#endif


