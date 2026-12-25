/**
 * @file bsp_tof.h
 * @brief GP2AP04VT I2C1 原始字节接口。
 */
#ifndef OD2_PLATFORM_BSP_TOF_H
#define OD2_PLATFORM_BSP_TOF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 一次 TOF write-read 事务，地址和读写缓冲均由调用方持有。 */
typedef struct bsp_tof_transaction {
    uint8_t        address;
    const uint8_t *write_data;
    size_t         write_size;
    uint8_t       *read_data;
    size_t         read_size;
} bsp_tof_transaction_t;

bool    bsp_tof_init(void);
void    bsp_tof_deinit(void);
bool    bsp_tof_write(const uint8_t *data, size_t size);
bool    bsp_tof_write_addr(uint8_t address, const uint8_t *data, size_t size);
bool    bsp_tof_transaction(const bsp_tof_transaction_t *transaction);
uint8_t bsp_tof_broadcast_addr(void);
bool    bsp_tof_chain_set(bool high);

#endif /* !OD2_PLATFORM_BSP_TOF_H */
