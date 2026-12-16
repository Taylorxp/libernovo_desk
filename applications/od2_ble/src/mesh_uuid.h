/**
 * @file mesh_uuid.h
 * @brief 定义 OD2 BLE Mesh 设备 UUID 和 Static OOB 派生接口。
 */

#ifndef OD2_BLE_MESH_UUID_H
#define OD2_BLE_MESH_UUID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OD2_MESH_UUID_PREFIX_LENGTH 2U
#define OD2_MESH_UUID_LENGTH        16U
#define OD2_MESH_STATIC_OOB_LENGTH  16U

/**
 * @brief 从完整设备 UUID 派生与配网器一致的十六字节 Static OOB。
 *
 * @param[in] uuid 完整十六字节设备 UUID。
 * @param[out] oob 完整十六字节 Static OOB 输出缓冲区。
 * @return 派生并复制成功返回 true，密码运算失败返回 false。
 */
bool od2_mesh_derive_static_oob(const uint8_t uuid[OD2_MESH_UUID_LENGTH],
                                uint8_t oob[OD2_MESH_STATIC_OOB_LENGTH]);

#ifdef __cplusplus
}
#endif

#endif /* OD2_BLE_MESH_UUID_H */
