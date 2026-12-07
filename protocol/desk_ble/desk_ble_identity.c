/**
 * @file desk_ble_identity.c
 * @brief 桌面 BLE DeviceIdentity 的有界 Protobuf 解码与校验实现。
 */
#include "desk_ble_identity.h"

#include <string.h>

typedef struct desk_ble_identity_reader {
    const uint8_t *bytes;
    size_t         size;
    size_t         position;
} desk_ble_identity_reader_t;

typedef struct desk_ble_identity_slice {
    const uint8_t *bytes;
    size_t         size;
} desk_ble_identity_slice_t;

/** @brief 读取并校验规范形式的 Protobuf varint。 */
static bool read_varint(desk_ble_identity_reader_t *reader, uint64_t *value)
{
    uint64_t result     = 0U;
    size_t   byte_count = 0U;

    if (reader == NULL || value == NULL) {
        return false;
    }
    while (byte_count < 10U) {
        uint8_t  byte;
        uint64_t part;
        if (reader->position >= reader->size) {
            return false;
        }
        byte = reader->bytes[reader->position++];
        part = (uint64_t)(byte & 0x7fU);
        if (byte_count == 9U && (byte & 0xfeU) != 0U) {
            return false;
        }
        result |= part << (byte_count * 7U);
        byte_count++;
        if ((byte & 0x80U) == 0U) {
            if ((byte_count > 1U && part == 0U) || (byte_count == 2U && result < 0x80U) ||
                (byte_count == 3U && result < 0x4000U) || (byte_count == 4U && result < 0x200000U) ||
                (byte_count == 5U && result < 0x10000000U) || (byte_count == 6U && result < 0x800000000U) ||
                (byte_count == 7U && result < 0x40000000000U) || (byte_count == 8U && result < 0x2000000000000U) ||
                (byte_count == 9U && result < 0x100000000000000U) ||
                (byte_count == 10U && result < 0x8000000000000000U)) {
                return false;
            }
            *value = result;
            return true;
        }
    }
    return false;
}

/** @brief 读取一个长度分隔字段并保证长度不越过输入边界。 */
static bool read_slice(desk_ble_identity_reader_t *reader, desk_ble_identity_slice_t *slice)
{
    uint64_t length;
    size_t   remaining;

    if (!read_varint(reader, &length) || length > SIZE_MAX) {
        return false;
    }
    remaining = reader->size - reader->position;
    if ((size_t)length > remaining) {
        return false;
    }
    slice->bytes = reader->bytes + reader->position;
    slice->size  = (size_t)length;
    reader->position += slice->size;
    return true;
}

/** @brief 校验 UTF-8 字节序列并拒绝会破坏 C 字符串语义的零字节。 */
static bool valid_utf8(const uint8_t *bytes, size_t size)
{
    size_t index = 0U;
    while (index < size) {
        uint8_t  first = bytes[index++];
        size_t   continuation_count;
        uint32_t codepoint;
        if (first == 0U || first < 0x80U) {
            if (first == 0U) {
                return false;
            }
            continue;
        }
        if (first >= 0xc2U && first <= 0xdfU) {
            continuation_count = 1U;
            codepoint          = first & 0x1fU;
        } else if (first >= 0xe0U && first <= 0xefU) {
            continuation_count = 2U;
            codepoint          = first & 0x0fU;
        } else if (first >= 0xf0U && first <= 0xf4U) {
            continuation_count = 3U;
            codepoint          = first & 0x07U;
        } else {
            return false;
        }
        if (size - index < continuation_count) {
            return false;
        }
        while (continuation_count-- > 0U) {
            uint8_t continuation = bytes[index++];
            if ((continuation & 0xc0U) != 0x80U) {
                return false;
            }
            codepoint = (codepoint << 6U) | (continuation & 0x3fU);
        }
        if ((codepoint >= 0xd800U && codepoint <= 0xdfffU) || codepoint > 0x10ffffU || (codepoint <= 0x7fU) ||
            (codepoint <= 0x7ffU && first >= 0xe0U) || (codepoint <= 0xffffU && first >= 0xf0U)) {
            return false;
        }
    }
    return true;
}

/** @brief 复制并校验一个有界身份字符串。 */
static bool copy_string(desk_ble_identity_slice_t slice, char *destination, size_t *destination_size)
{
    if (slice.size > DESK_BLE_IDENTITY_MAX_STRING_BYTES || !valid_utf8(slice.bytes, slice.size)) {
        return false;
    }
    memcpy(destination, slice.bytes, slice.size);
    destination[slice.size] = '\0';
    *destination_size       = slice.size;
    return true;
}

/** @brief 校验设备 ID 的稳定 ASCII 格式。 */
static bool valid_device_id(const desk_ble_identity_t *identity)
{
    size_t index;
    if (identity->device_id_size == 0U) {
        return false;
    }
    for (index = 0U; index < identity->device_id_size; index++) {
        char value = identity->device_id[index];
        if (!((value >= 'a' && value <= 'z') || (value >= 'A' && value <= 'Z') || (value >= '0' && value <= '9') ||
              value == '.' || value == '_' || value == '-')) {
            return false;
        }
    }
    return true;
}

/** @brief 判断能力枚举值是否属于当前主版本定义。 */
static bool known_capability(uint64_t capability)
{
    return capability >= DESK_BLE_IDENTITY_CAPABILITY_DESK_HEIGHT &&
           capability <= DESK_BLE_IDENTITY_CAPABILITY_FIRMWARE_UPDATE;
}

/** @brief 追加一个能力并拒绝重复的已知能力。 */
static bool append_capability(desk_ble_identity_t *identity, uint64_t capability)
{
    size_t index;
    if (!known_capability(capability)) {
        return true;
    }
    if (identity->capability_count >= DESK_BLE_IDENTITY_MAX_CAPABILITIES) {
        return false;
    }
    for (index = 0U; index < identity->capability_count; index++) {
        if (identity->capabilities[index] == (uint32_t)capability) {
            return false;
        }
    }
    identity->capabilities[identity->capability_count++] = (uint32_t)capability;
    return true;
}

/** @brief 跳过协议允许的未知 Protobuf 字段。 */
static bool skip_unknown_field(desk_ble_identity_reader_t *reader, uint32_t wire_type)
{
    uint64_t                  value;
    desk_ble_identity_slice_t slice;
    size_t                    fixed_size;
    if (wire_type == 0U) {
        return read_varint(reader, &value);
    }
    if (wire_type == 1U || wire_type == 5U) {
        fixed_size = wire_type == 1U ? 8U : 4U;
        if (reader->size - reader->position < fixed_size) {
            return false;
        }
        reader->position += fixed_size;
        return true;
    }
    if (wire_type == 2U) {
        return read_slice(reader, &slice);
    }
    return false;
}

/** @brief 解码并追加 packed 能力字段中的所有枚举值。 */
static bool decode_packed_capabilities(desk_ble_identity_slice_t slice, desk_ble_identity_t *identity)
{
    desk_ble_identity_reader_t reader = { slice.bytes, slice.size, 0U };
    uint64_t                   capability;
    while (reader.position < reader.size) {
        if (!read_varint(&reader, &capability) || !append_capability(identity, capability)) {
            return false;
        }
    }
    return true;
}

/** @brief 校验完成后的身份字段和协议边界。 */
static bool validate_identity(const desk_ble_identity_t *identity, const bool *seen)
{
    if (!seen[0] || !seen[2] || !seen[3] || !seen[7] || !seen[8] || !seen[9] ||
        identity->protocol_major != DESK_BLE_IDENTITY_PROTOCOL_MAJOR || !valid_device_id(identity) ||
        strcmp(identity->model, DESK_BLE_IDENTITY_EXPECTED_MODEL) != 0 || identity->boot_id_size == 0U ||
        identity->max_message_bytes != DESK_BLE_IDENTITY_MAX_MESSAGE_BYTES ||
        identity->minimum_att_mtu != DESK_BLE_IDENTITY_MINIMUM_ATT_MTU) {
        return false;
    }
    return true;
}

/** @brief 解码并校验一个 DeviceIdentity。 */
bool desk_ble_identity_decode(const uint8_t *bytes, size_t size, desk_ble_identity_t *identity)
{
    desk_ble_identity_reader_t reader;
    bool                       seen[10] = { false };
    if (bytes == NULL || identity == NULL) {
        return false;
    }
    memset(identity, 0, sizeof(*identity));
    if (size == 0U || size > DESK_BLE_IDENTITY_MAX_BYTES) {
        return false;
    }
    reader.bytes    = bytes;
    reader.size     = size;
    reader.position = 0U;
    while (reader.position < reader.size) {
        uint64_t                  key;
        uint64_t                  value;
        uint32_t                  field_number;
        uint32_t                  wire_type;
        desk_ble_identity_slice_t slice;
        if (!read_varint(&reader, &key) || key > UINT32_MAX) {
            return false;
        }
        field_number = (uint32_t)(key >> 3U);
        wire_type    = (uint32_t)(key & 7U);
        if (field_number == 0U) {
            return false;
        }
        if (field_number == 7U) {
            if (wire_type == 0U) {
                if (!read_varint(&reader, &value) || !append_capability(identity, value)) {
                    return false;
                }
            } else if (wire_type == 2U) {
                if (!read_slice(&reader, &slice) || !decode_packed_capabilities(slice, identity)) {
                    return false;
                }
            } else {
                return false;
            }
            continue;
        }
        if (field_number >= 1U && field_number <= 10U) {
            if (seen[field_number - 1U]) {
                return false;
            }
            seen[field_number - 1U] = true;
        }
        switch (field_number) {
        case 1U:
            if (wire_type != 0U || !read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            identity->protocol_major = (uint32_t)value;
            break;
        case 2U:
            if (wire_type != 0U || !read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            identity->protocol_minor = (uint32_t)value;
            break;
        case 3U:
            if (wire_type != 2U || !read_slice(&reader, &slice) ||
                !copy_string(slice, identity->device_id, &identity->device_id_size)) {
                return false;
            }
            break;
        case 4U:
            if (wire_type != 2U || !read_slice(&reader, &slice) ||
                !copy_string(slice, identity->model, &identity->model_size)) {
                return false;
            }
            break;
        case 5U:
            if (wire_type != 2U || !read_slice(&reader, &slice) ||
                !copy_string(slice, identity->firmware_version, &identity->firmware_version_size)) {
                return false;
            }
            break;
        case 6U:
            if (wire_type != 2U || !read_slice(&reader, &slice) ||
                !copy_string(slice, identity->hardware_revision, &identity->hardware_revision_size)) {
                return false;
            }
            break;
        case 8U:
            if (wire_type != 2U || !read_slice(&reader, &slice) ||
                !copy_string(slice, identity->boot_id, &identity->boot_id_size)) {
                return false;
            }
            break;
        case 9U:
            if (wire_type != 0U || !read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            identity->max_message_bytes = (uint32_t)value;
            break;
        case 10U:
            if (wire_type != 0U || !read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            identity->minimum_att_mtu = (uint32_t)value;
            break;
        default:
            if (!skip_unknown_field(&reader, wire_type)) {
                return false;
            }
            break;
        }
    }
    return validate_identity(identity, seen);
}

/** @brief 在已校验能力集合中查找指定能力。 */
bool desk_ble_identity_has_capability(const desk_ble_identity_t *identity, uint32_t capability)
{
    size_t index;
    if (identity == NULL || !known_capability(capability)) {
        return false;
    }
    for (index = 0U; index < identity->capability_count; index++) {
        if (identity->capabilities[index] == capability) {
            return true;
        }
    }
    return false;
}
