/**
 * @file desk_ble_frame.c
 * @brief 桌面 BLE Protobuf 帧和分片重组的无动态内存实现。
 */
#include "desk_ble_frame.h"

#include <string.h>

/** @brief 有界读写游标。 */
typedef struct desk_ble_cursor {
    uint8_t *bytes;    /**< 缓冲地址。 */
    size_t   size;     /**< 缓冲长度。 */
    size_t   position; /**< 当前偏移。 */
} desk_ble_cursor_t;

/** @brief 编码一个 protobuf varint。 */
static bool write_varint(desk_ble_cursor_t *cursor, uint64_t value)
{
    do {
        uint8_t byte = (uint8_t)(value & 0x7fU);
        value >>= 7U;
        if (cursor->position >= cursor->size) {
            return false;
        }
        cursor->bytes[cursor->position++] = (uint8_t)(byte | (value != 0U ? 0x80U : 0U));
    } while (value != 0U);
    return true;
}

/** @brief 解码一个 protobuf varint，拒绝溢出和截断。 */
static bool read_varint(const uint8_t *bytes, desk_ble_cursor_t *cursor, uint64_t *value)
{
    uint64_t     result = 0U;
    unsigned int shift;

    for (shift = 0U; shift < 70U; shift += 7U) {
        uint8_t byte;
        if (cursor->position >= cursor->size) {
            return false;
        }
        byte = bytes[cursor->position++];
        if (shift == 63U && (byte & 0xfeU) != 0U) {
            return false;
        }
        result |= (uint64_t)(byte & 0x7fU) << shift;
        if ((byte & 0x80U) == 0U) {
            *value = result;
            return true;
        }
    }
    return false;
}

/** @brief 校验帧的固定边界。 */
static bool valid_frame(const desk_ble_frame_t *frame)
{
    return frame != NULL && frame->fragment != NULL && frame->fragment_size > 0U &&
           frame->fragment_size <= DESK_BLE_FRAGMENT_MAX_BYTES && frame->fragment_count > 0U &&
           frame->fragment_count <= DESK_BLE_FRAGMENT_MAX_COUNT && frame->fragment_index < frame->fragment_count &&
           frame->message_size > 0U && frame->message_size <= DESK_BLE_MESSAGE_MAX_BYTES &&
           frame->fragment_size <= frame->message_size;
}

uint32_t desk_ble_crc32c(const uint8_t *bytes, size_t size)
{
    uint32_t     crc = UINT32_C(0xffffffff);
    size_t       index;
    unsigned int bit;

    if (bytes == NULL && size != 0U) {
        return 0U;
    }
    for (index = 0U; index < size; ++index) {
        crc ^= bytes[index];
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc >> 1U) ^ ((crc & 1U) != 0U ? UINT32_C(0x82f63b78) : 0U);
        }
    }
    return crc ^ UINT32_C(0xffffffff);
}

/*
 * 将 ATT MTU 换算为 characteristic value 上限。
 */
size_t desk_ble_frame_wire_limit(uint32_t att_mtu)
{
    if (att_mtu < DESK_BLE_ATT_MTU_MIN_BYTES) {
        return 0U;
    }
    const uint32_t value_bytes = att_mtu - 3U;

    return value_bytes < DESK_BLE_FRAME_MAX_BYTES ? value_bytes : DESK_BLE_FRAME_MAX_BYTES;
}

/*
 * 为帧头预留最大开销，返回可放入当前单帧的分片数据上限。
 */
size_t desk_ble_frame_fragment_limit(uint32_t att_mtu)
{
    const size_t value_bytes          = desk_ble_frame_wire_limit(att_mtu);
    const size_t frame_overhead_bytes = DESK_BLE_FRAME_MAX_BYTES - DESK_BLE_FRAGMENT_MAX_BYTES;

    return value_bytes > frame_overhead_bytes ? value_bytes - frame_overhead_bytes : 0U;
}

bool desk_ble_frame_encode(const desk_ble_frame_t *frame, desk_ble_frame_output_t *output)
{
    desk_ble_cursor_t cursor;
    unsigned int      shift;

    if (output == NULL || output->bytes == NULL) {
        return false;
    }
    output->size = 0U;
    if (!valid_frame(frame)) {
        return false;
    }
    cursor.bytes    = output->bytes;
    cursor.size     = output->capacity < DESK_BLE_FRAME_MAX_BYTES ? output->capacity : DESK_BLE_FRAME_MAX_BYTES;
    cursor.position = 0U;
    if (!write_varint(&cursor, 8U) || !write_varint(&cursor, 1U) || !write_varint(&cursor, 16U) ||
        !write_varint(&cursor, frame->transfer_id) || !write_varint(&cursor, 24U) ||
        !write_varint(&cursor, frame->fragment_index) || !write_varint(&cursor, 32U) ||
        !write_varint(&cursor, frame->fragment_count) || !write_varint(&cursor, 40U) ||
        !write_varint(&cursor, frame->message_size) || !write_varint(&cursor, 53U) ||
        cursor.size - cursor.position < 4U) {
        return false;
    }
    for (shift = 0U; shift < 32U; shift += 8U) {
        cursor.bytes[cursor.position++] = (uint8_t)(frame->message_crc32c >> shift);
    }
    if (!write_varint(&cursor, 58U) || !write_varint(&cursor, frame->fragment_size) ||
        cursor.size - cursor.position < frame->fragment_size) {
        return false;
    }
    memcpy(cursor.bytes + cursor.position, frame->fragment, frame->fragment_size);
    output->size = cursor.position + frame->fragment_size;
    return true;
}

/** @brief 跳过未识别的 protobuf 字段。 */
static bool skip_field(const uint8_t *bytes, desk_ble_cursor_t *cursor, uint32_t wire_type)
{
    uint64_t length;
    if (wire_type == 0U) {
        return read_varint(bytes, cursor, &length);
    }
    if (wire_type == 1U) {
        length = 8U;
    } else if (wire_type == 5U) {
        length = 4U;
    } else if (wire_type != 2U || !read_varint(bytes, cursor, &length)) {
        return false;
    }
    if (length > cursor->size - cursor->position) {
        return false;
    }
    cursor->position += (size_t)length;
    return true;
}

/** @brief 解析一个已知字段并记录 presence，禁止重复字段。 */
static bool read_field(const uint8_t *bytes, desk_ble_cursor_t *cursor, desk_ble_frame_t *frame)
{
    uint32_t seen    = 0U;
    uint64_t version = 0U;

    while (cursor->position < cursor->size) {
        uint64_t key;
        uint64_t value;
        uint32_t number;
        uint32_t wire;
        if (!read_varint(bytes, cursor, &key) || key == 0U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        wire   = (uint32_t)(key & 7U);
        if (number > 7U) {
            if (!skip_field(bytes, cursor, wire)) {
                return false;
            }
            continue;
        }
        if (number == 0U || (seen & (1U << number)) != 0U) {
            return false;
        }
        seen |= 1U << number;
        if (number == 6U) {
            if (wire != 5U || cursor->size - cursor->position < 4U) {
                return false;
            }
            frame->message_crc32c = (uint32_t)bytes[cursor->position] | ((uint32_t)bytes[cursor->position + 1U] << 8U) |
                                    ((uint32_t)bytes[cursor->position + 2U] << 16U) |
                                    ((uint32_t)bytes[cursor->position + 3U] << 24U);
            cursor->position += 4U;
        } else if (number == 7U) {
            if (wire != 2U || !read_varint(bytes, cursor, &value) || value > cursor->size - cursor->position) {
                return false;
            }
            frame->fragment      = bytes + cursor->position;
            frame->fragment_size = (size_t)value;
            cursor->position += (size_t)value;
        } else {
            if (wire != 0U || !read_varint(bytes, cursor, &value) || (number != 2U && value > UINT32_MAX)) {
                return false;
            }
            switch (number) {
            case 1U:
                version = value;
                break;
            case 2U:
                frame->transfer_id = value;
                break;
            case 3U:
                frame->fragment_index = (uint32_t)value;
                break;
            case 4U:
                frame->fragment_count = (uint32_t)value;
                break;
            case 5U:
                frame->message_size = (uint32_t)value;
                break;
            default:
                return false;
            }
        }
    }
    return version == 1U && (seen & 0xb2U) == 0xb2U && valid_frame(frame);
}

bool desk_ble_frame_decode(const uint8_t *bytes, size_t size, desk_ble_frame_t *frame)
{
    desk_ble_cursor_t cursor = { NULL, size, 0U };
    if (bytes == NULL || frame == NULL || size == 0U || size > DESK_BLE_FRAME_MAX_BYTES) {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    return read_field(bytes, &cursor, frame);
}

void desk_ble_reassembly_reset(desk_ble_reassembly_t *reassembly)
{
    if (reassembly != NULL) {
        reassembly->active     = false;
        reassembly->size       = 0U;
        reassembly->next_index = 0U;
    }
}

desk_ble_reassembly_result_t
desk_ble_reassembly_accept(desk_ble_reassembly_t *reassembly, const desk_ble_reassembly_input_t *input)
{
    const desk_ble_frame_t *frame;
    if (reassembly == NULL || input == NULL || reassembly->bytes == NULL || !valid_frame(input->frame)) {
        desk_ble_reassembly_reset(reassembly);
        return DESK_BLE_REASSEMBLY_ERROR;
    }
    frame = input->frame;
    if (reassembly->active && (input->now_ms < reassembly->started_at_ms ||
                               input->now_ms - reassembly->started_at_ms >= DESK_BLE_REASSEMBLY_TIMEOUT_MS ||
                               frame->transfer_id != reassembly->transfer_id)) {
        desk_ble_reassembly_reset(reassembly);
    }
    if (!reassembly->active) {
        if (frame->fragment_index != 0U || frame->message_size > reassembly->capacity) {
            return DESK_BLE_REASSEMBLY_ERROR;
        }
        reassembly->transfer_id    = frame->transfer_id;
        reassembly->fragment_count = frame->fragment_count;
        reassembly->message_size   = frame->message_size;
        reassembly->message_crc32c = frame->message_crc32c;
        reassembly->started_at_ms  = input->now_ms;
        reassembly->active         = true;
    }
    if (frame->fragment_index != reassembly->next_index || frame->fragment_count != reassembly->fragment_count ||
        frame->message_size != reassembly->message_size || frame->message_crc32c != reassembly->message_crc32c ||
        frame->fragment_size > reassembly->message_size - reassembly->size) {
        desk_ble_reassembly_reset(reassembly);
        return DESK_BLE_REASSEMBLY_ERROR;
    }
    memcpy(reassembly->bytes + reassembly->size, frame->fragment, frame->fragment_size);
    reassembly->size += frame->fragment_size;
    ++reassembly->next_index;
    if (reassembly->next_index != reassembly->fragment_count) {
        return DESK_BLE_REASSEMBLY_PENDING;
    }
    if (reassembly->size != reassembly->message_size ||
        desk_ble_crc32c(reassembly->bytes, reassembly->size) != reassembly->message_crc32c) {
        desk_ble_reassembly_reset(reassembly);
        return DESK_BLE_REASSEMBLY_ERROR;
    }
    reassembly->active = false;
    return DESK_BLE_REASSEMBLY_COMPLETE;
}
