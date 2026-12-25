/**
 * @file desk_ble_legacy.c
 * @brief 在现有 cJSON 业务对象和 Protobuf LegacyObject 之间做有界转换。
 */
#include "desk_ble_legacy.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#define DESK_BLE_LEGACY_MAX_DEPTH         4U
#define DESK_BLE_LEGACY_MAX_FIELDS        192U
#define DESK_BLE_LEGACY_MAX_ITEMS         64U
#define DESK_BLE_LEGACY_MAX_KEY_BYTES     96U
#define DESK_BLE_LEGACY_MAX_STRING_BYTES  512U
#define DESK_BLE_LEGACY_MAX_MESSAGE_BYTES 8192U
#define DESK_BLE_LEGACY_EXACT_INTEGER     9007199254740991.0

/** @brief 编码游标，递归只保存有限长度的临时变量。 */
typedef struct legacy_writer {
    uint8_t *bytes;    /**< 调用方缓冲。 */
    size_t   capacity; /**< 缓冲容量。 */
    size_t   size;     /**< 已写入长度。 */
} legacy_writer_t;

/** @brief 解码区间，始终包含在最初的输入缓冲内。 */
typedef struct legacy_reader {
    const uint8_t *bytes;    /**< 子消息起始地址。 */
    size_t         size;     /**< 子消息长度。 */
    size_t         position; /**< 当前偏移。 */
} legacy_reader_t;

/** @brief 嵌套值解析状态，字符串缓冲由最外层统一持有。 */
typedef struct legacy_decode_context {
    desk_ble_legacy_input_t *input; /**< 输入与字符串缓冲。 */
    unsigned                 depth; /**< 当前对象或数组的嵌套深度。 */
} legacy_decode_context_t;

/** @brief 将一个 varint 写入有界缓冲。 */
static bool write_varint(legacy_writer_t *writer, uint64_t value)
{
    do {
        uint8_t byte = (uint8_t)(value & 0x7fU);
        value >>= 7U;
        if (writer->size >= writer->capacity) {
            return false;
        }
        writer->bytes[writer->size++] = (uint8_t)(byte | (value != 0U ? 0x80U : 0U));
    } while (value != 0U);
    return true;
}

/** @brief 写入 length-delimited 字段的字节。 */
static bool write_bytes(legacy_writer_t *writer, uint32_t tag, const uint8_t *bytes, size_t size)
{
    if ((bytes == NULL && size != 0U) || !write_varint(writer, tag) || !write_varint(writer, size) ||
        size > writer->capacity - writer->size) {
        return false;
    }
    if (size != 0U) {
        memcpy(writer->bytes + writer->size, bytes, size);
        writer->size += size;
    }
    return true;
}

/** @brief 为长度不预先已知的嵌套消息预留一个字节。 */
static bool begin_message(legacy_writer_t *writer, uint32_t tag, size_t *length_offset)
{
    if (!write_varint(writer, tag) || writer->size == writer->capacity) {
        return false;
    }
    *length_offset = writer->size++;
    return true;
}

/** @brief 回填长度，必要时右移消息以容纳变长长度。 */
static bool end_message(legacy_writer_t *writer, size_t length_offset)
{
    uint8_t         encoded[5];
    legacy_writer_t length_writer = { encoded, sizeof(encoded), 0U };
    size_t          payload_size;
    size_t          shift;

    if (length_offset >= writer->size) {
        return false;
    }
    payload_size = writer->size - length_offset - 1U;
    if (!write_varint(&length_writer, payload_size)) {
        return false;
    }
    shift = length_writer.size - 1U;
    if (shift > writer->capacity - writer->size) {
        return false;
    }
    memmove(writer->bytes + length_offset + length_writer.size, writer->bytes + length_offset + 1U, payload_size);
    memcpy(writer->bytes + length_offset, encoded, length_writer.size);
    writer->size += shift;
    return true;
}

/** @brief 限长读取文本；超长或空指针返回失败。 */
static bool bounded_length(const char *text, size_t limit, size_t *size)
{
    size_t index;
    if (text == NULL) {
        return false;
    }
    for (index = 0U; index <= limit; ++index) {
        if (text[index] == '\0') {
            *size = index;
            return true;
        }
    }
    return false;
}

/** @brief 验证 UTF-8，拒绝过长形式、代理项和越界码点。 */
static bool valid_utf8(const uint8_t *bytes, size_t size)
{
    size_t index = 0U;
    while (index < size) {
        uint32_t      codepoint;
        uint32_t      minimum;
        unsigned      continuation;
        const uint8_t first = bytes[index++];
        if (first < 0x80U) {
            continue;
        }
        if (first >= 0xc2U && first <= 0xdfU) {
            codepoint    = first & 0x1fU;
            minimum      = 0x80U;
            continuation = 1U;
        } else if (first >= 0xe0U && first <= 0xefU) {
            codepoint    = first & 0x0fU;
            minimum      = 0x800U;
            continuation = 2U;
        } else if (first >= 0xf0U && first <= 0xf4U) {
            codepoint    = first & 0x07U;
            minimum      = 0x10000U;
            continuation = 3U;
        } else {
            return false;
        }
        if (continuation > size - index) {
            return false;
        }
        while (continuation-- > 0U) {
            const uint8_t byte = bytes[index++];
            if ((byte & 0xc0U) != 0x80U) {
                return false;
            }
            codepoint = (codepoint << 6U) | (byte & 0x3fU);
        }
        if (codepoint < minimum || codepoint > 0x10ffffU || (codepoint >= 0xd800U && codepoint <= 0xdfffU)) {
            return false;
        }
    }
    return true;
}

static bool write_value(legacy_writer_t *writer, const cJSON *value, unsigned depth);

/** @brief 编码一个对象中的全部有名字段。 */
static bool write_object(legacy_writer_t *writer, const cJSON *object, unsigned depth)
{
    const cJSON *item;
    size_t       count = 0U;
    if (depth > DESK_BLE_LEGACY_MAX_DEPTH || !cJSON_IsObject(object)) {
        return false;
    }
    cJSON_ArrayForEach(item, object)
    {
        size_t       key_size;
        size_t       field_offset;
        size_t       value_offset;
        const cJSON *previous;
        if (++count > DESK_BLE_LEGACY_MAX_FIELDS ||
            !bounded_length(item->string, DESK_BLE_LEGACY_MAX_KEY_BYTES, &key_size) || key_size == 0U ||
            !valid_utf8((const uint8_t *)item->string, key_size)) {
            return false;
        }
        for (previous = object->child; previous != item; previous = previous->next) {
            if (previous->string != NULL && strcmp(previous->string, item->string) == 0) {
                return false;
            }
        }
        if (!begin_message(writer, 10U, &field_offset) ||
            !write_bytes(writer, 10U, (const uint8_t *)item->string, key_size) ||
            !begin_message(writer, 18U, &value_offset) || !write_value(writer, item, depth) ||
            !end_message(writer, value_offset) || !end_message(writer, field_offset)) {
            return false;
        }
    }
    return true;
}

/** @brief 编码一个数组中的全部值。 */
static bool write_array(legacy_writer_t *writer, const cJSON *array, unsigned depth)
{
    const cJSON *item;
    size_t       count = 0U;
    if (depth > DESK_BLE_LEGACY_MAX_DEPTH || !cJSON_IsArray(array)) {
        return false;
    }
    cJSON_ArrayForEach(item, array)
    {
        size_t offset;
        if (++count > DESK_BLE_LEGACY_MAX_ITEMS || !begin_message(writer, 10U, &offset) ||
            !write_value(writer, item, depth) || !end_message(writer, offset)) {
            return false;
        }
    }
    return true;
}

/** @brief 根据 JSON 类型编码一个 LegacyValue。 */
static bool write_value(legacy_writer_t *writer, const cJSON *value, unsigned depth)
{
    size_t   size;
    size_t   offset;
    uint64_t bits;
    unsigned shift;

    if (cJSON_IsBool(value)) {
        return write_varint(writer, 8U) && write_varint(writer, cJSON_IsTrue(value) ? 1U : 0U);
    }
    if (cJSON_IsNull(value)) {
        return write_varint(writer, 56U) && write_varint(writer, 1U);
    }
    if (cJSON_IsString(value)) {
        return bounded_length(value->valuestring, DESK_BLE_LEGACY_MAX_STRING_BYTES, &size) &&
               valid_utf8((const uint8_t *)value->valuestring, size) &&
               write_bytes(writer, 34U, (const uint8_t *)value->valuestring, size);
    }
    if (cJSON_IsNumber(value)) {
        const double number = value->valuedouble;
        if (!isfinite(number)) {
            return false;
        }
        if (number >= -DESK_BLE_LEGACY_EXACT_INTEGER && number <= DESK_BLE_LEGACY_EXACT_INTEGER &&
            trunc(number) == number) {
            const int64_t  integer = (int64_t)number;
            const uint64_t zigzag  = integer < 0 ? ((uint64_t)(-(integer + 1)) * 2U + 1U) : (uint64_t)integer * 2U;
            return write_varint(writer, 16U) && write_varint(writer, zigzag);
        }
        if (sizeof(number) != sizeof(bits) || !write_varint(writer, 25U) || writer->capacity - writer->size < 8U) {
            return false;
        }
        memcpy(&bits, &number, sizeof(bits));
        for (shift = 0U; shift < 64U; shift += 8U) {
            writer->bytes[writer->size++] = (uint8_t)(bits >> shift);
        }
        return true;
    }
    if (cJSON_IsObject(value)) {
        return depth < DESK_BLE_LEGACY_MAX_DEPTH && begin_message(writer, 42U, &offset) &&
               write_object(writer, value, depth + 1U) && end_message(writer, offset);
    }
    if (cJSON_IsArray(value)) {
        return depth < DESK_BLE_LEGACY_MAX_DEPTH && begin_message(writer, 50U, &offset) &&
               write_array(writer, value, depth + 1U) && end_message(writer, offset);
    }
    return false;
}

bool desk_ble_legacy_encode(const cJSON *object, desk_ble_legacy_output_t *output)
{
    legacy_writer_t writer;
    if (output == NULL || output->bytes == NULL) {
        return false;
    }
    output->size = 0U;
    writer.bytes = output->bytes;
    writer.capacity =
        output->capacity < DESK_BLE_LEGACY_MAX_MESSAGE_BYTES ? output->capacity : DESK_BLE_LEGACY_MAX_MESSAGE_BYTES;
    writer.size = 0U;
    if (!write_object(&writer, object, 1U)) {
        return false;
    }
    output->size = writer.size;
    return true;
}

/** @brief 读取并校验 protobuf varint。 */
static bool read_varint(legacy_reader_t *reader, uint64_t *value)
{
    uint64_t result = 0U;
    unsigned shift;
    for (shift = 0U; shift < 70U; shift += 7U) {
        uint8_t byte;
        if (reader->position >= reader->size) {
            return false;
        }
        byte = reader->bytes[reader->position++];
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

/** @brief 读取一个 length-delimited 字段并创建不会越界的子游标。 */
static bool read_message(legacy_reader_t *reader, legacy_reader_t *child)
{
    uint64_t length;
    if (!read_varint(reader, &length) || length > reader->size - reader->position) {
        return false;
    }
    child->bytes    = reader->bytes + reader->position;
    child->size     = (size_t)length;
    child->position = 0U;
    reader->position += (size_t)length;
    return true;
}

/** @brief 跳过当前版本不识别的 protobuf 字段。 */
static bool skip_field(legacy_reader_t *reader, uint32_t wire)
{
    uint64_t        value;
    legacy_reader_t child;
    if (wire == 0U) {
        return read_varint(reader, &value);
    }
    if (wire == 2U) {
        return read_message(reader, &child);
    }
    if (wire == 1U && reader->size - reader->position >= 8U) {
        reader->position += 8U;
        return true;
    }
    if (wire == 5U && reader->size - reader->position >= 4U) {
        reader->position += 4U;
        return true;
    }
    return false;
}

static cJSON *read_value(legacy_decode_context_t *context, legacy_reader_t *reader);

/** @brief 解析一个对象字段，拒绝重复键和缺失字段。 */
static bool read_object_field(legacy_decode_context_t *context, legacy_reader_t *reader, cJSON *object)
{
    legacy_reader_t name      = { 0 };
    legacy_reader_t value     = { 0 };
    bool            has_name  = false;
    bool            has_value = false;
    cJSON          *child;
    while (reader->position < reader->size) {
        uint64_t key;
        if (!read_varint(reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        if (key == 10U && !has_name) {
            has_name = read_message(reader, &name);
            if (!has_name) {
                return false;
            }
        } else if (key == 18U && !has_value) {
            has_value = read_message(reader, &value);
            if (!has_value) {
                return false;
            }
        } else if ((key >> 3U) == 1U || (key >> 3U) == 2U || !skip_field(reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    if (!has_name || !has_value || name.size == 0U || name.size > DESK_BLE_LEGACY_MAX_KEY_BYTES ||
        memchr(name.bytes, '\0', name.size) != NULL || !valid_utf8(name.bytes, name.size)) {
        return false;
    }
    child = read_value(context, &value);
    if (child == NULL) {
        return false;
    }
    memcpy(context->input->scratch, name.bytes, name.size);
    context->input->scratch[name.size] = '\0';
    if (cJSON_GetObjectItemCaseSensitive(object, context->input->scratch) != NULL ||
        !cJSON_AddItemToObject(object, context->input->scratch, child)) {
        cJSON_Delete(child);
        return false;
    }
    return true;
}

/** @brief 解析 LegacyObject 或 LegacyArray。 */
static cJSON *read_container(legacy_decode_context_t *context, legacy_reader_t *reader, bool is_object)
{
    cJSON *container = is_object ? cJSON_CreateObject() : cJSON_CreateArray();
    size_t count     = 0U;
    if (container == NULL || context->depth >= DESK_BLE_LEGACY_MAX_DEPTH) {
        cJSON_Delete(container);
        return NULL;
    }
    ++context->depth;
    while (reader->position < reader->size) {
        uint64_t        key;
        legacy_reader_t child;
        cJSON          *item;
        if (!read_varint(reader, &key) || key < 8U || key > UINT32_MAX) {
            goto error;
        }
        if (key != 10U) {
            if ((key >> 3U) == 1U || !skip_field(reader, (uint32_t)(key & 7U))) {
                goto error;
            }
            continue;
        }
        if (++count > (is_object ? DESK_BLE_LEGACY_MAX_FIELDS : DESK_BLE_LEGACY_MAX_ITEMS) ||
            !read_message(reader, &child)) {
            goto error;
        }
        if (is_object) {
            if (!read_object_field(context, &child, container)) {
                goto error;
            }
        } else {
            item = read_value(context, &child);
            if (item == NULL) {
                goto error;
            }
            if (!cJSON_AddItemToArray(container, item)) {
                cJSON_Delete(item);
                goto error;
            }
        }
    }
    --context->depth;
    return container;
error:
    --context->depth;
    cJSON_Delete(container);
    return NULL;
}

/** @brief 解码一个 LegacyValue，拒绝多种 oneof 值和未知单独值。 */
static cJSON *read_value(legacy_decode_context_t *context, legacy_reader_t *reader)
{
    cJSON *result    = NULL;
    bool   has_value = false;
    while (reader->position < reader->size) {
        uint64_t        key;
        uint64_t        number;
        legacy_reader_t child;
        if (!read_varint(reader, &key) || key < 8U || key > UINT32_MAX) {
            goto error;
        }
        if ((key >> 3U) > 7U) {
            if (!skip_field(reader, (uint32_t)(key & 7U))) {
                goto error;
            }
            continue;
        }
        if (has_value) {
            goto error;
        }
        has_value = true;
        if (key == 8U || key == 16U || key == 56U) {
            if (!read_varint(reader, &number)) {
                goto error;
            }
            if (key == 16U) {
                const int64_t integer = (int64_t)(number >> 1U) ^ -(int64_t)(number & 1U);
                if ((double)integer < -DESK_BLE_LEGACY_EXACT_INTEGER ||
                    (double)integer > DESK_BLE_LEGACY_EXACT_INTEGER) {
                    goto error;
                }
                result = cJSON_CreateNumber((double)integer);
            } else if (number <= 1U && (key != 56U || number == 1U)) {
                result = key == 56U ? cJSON_CreateNull() : cJSON_CreateBool(number != 0U);
            }
        } else if (key == 25U && reader->size - reader->position >= 8U) {
            uint64_t bits = 0U;
            double   number_value;
            unsigned shift;
            for (shift = 0U; shift < 64U; shift += 8U) {
                bits |= (uint64_t)reader->bytes[reader->position++] << shift;
            }
            if (sizeof(number_value) != sizeof(bits)) {
                goto error;
            }
            memcpy(&number_value, &bits, sizeof(bits));
            if (isfinite(number_value)) {
                result = cJSON_CreateNumber(number_value);
            }
        } else if (
            key == 34U && read_message(reader, &child) && child.size <= DESK_BLE_LEGACY_MAX_STRING_BYTES &&
            memchr(child.bytes, '\0', child.size) == NULL && valid_utf8(child.bytes, child.size)) {
            memcpy(context->input->scratch, child.bytes, child.size);
            context->input->scratch[child.size] = '\0';
            result                              = cJSON_CreateString(context->input->scratch);
        } else if ((key == 42U || key == 50U) && read_message(reader, &child)) {
            result = read_container(context, &child, key == 42U);
        }
        if (result == NULL) {
            goto error;
        }
    }
    return result;
error:
    cJSON_Delete(result);
    return NULL;
}

bool desk_ble_legacy_decode(desk_ble_legacy_input_t *input, cJSON **object)
{
    legacy_reader_t         reader;
    legacy_decode_context_t context;
    if (input == NULL || object == NULL || (input->bytes == NULL && input->size != 0U) ||
        input->size > DESK_BLE_LEGACY_MAX_MESSAGE_BYTES) {
        return false;
    }
    *object         = NULL;
    reader.bytes    = input->bytes;
    reader.size     = input->size;
    reader.position = 0U;
    context.input   = input;
    context.depth   = 0U;
    *object         = read_container(&context, &reader, true);
    return *object != NULL;
}
