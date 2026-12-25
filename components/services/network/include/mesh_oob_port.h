/** @file mesh_oob_port.h @brief Mesh Static OOB 的可替换后端。 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/** @brief 按产品提供的密钥对完整 UUID 计算 Static OOB；输出十六字节，失败返回 false。 */
bool mesh_oob_port_compute(const uint8_t *key, size_t key_size, const uint8_t uuid[16], uint8_t out[16]);
