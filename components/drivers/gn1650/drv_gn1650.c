/**
 * @file drv_gn1650.c
 * @brief 使用 GPIO5/6 实现 GN1650 两线协议、三数码管和六按键扫描。
 */
#include "drv_gn1650.h"

#include <string.h>

#include "app_log.h"

#include "bsp_keypad.h"

enum {
    GN1650_SYSTEM_COMMAND   = 0x48U,
    GN1650_READ_KEY_COMMAND = 0x49U,
    GN1650_DISPLAY_OFF      = 0x00U,
    GN1650_DISPLAY_ON       = 0x11U,
    GN1650_RESET_DELAY_MS   = 60U,
    GN1650_SETUP_DELAY_US   = 5U,
    GN1650_PHASE_DELAY_US   = 10U,
    GN1650_DIGIT_COUNT      = 4U,
};

static const char *const TAG = "gn1650";
/** @brief 手控器驱动的启动、显示缓存与读键诊断计数。 */
typedef struct gn1650_context {
    uint32_t read_failure_count;
    uint32_t unknown_key_count;
    char     display_text[3];
    uint8_t  decimal_point_mask;
    bool     started;
    bool     display_valid;
} gn1650_context_t;

static gn1650_context_t gn1650_context_;

/* 产生两线协议起始条件。 */
static void bus_start(void)
{
    bsp_keypad_dio(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    bsp_keypad_clk(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    bsp_keypad_dio(false);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
}

/* 产生两线协议停止条件并释放数据线。 */
static void bus_stop(void)
{
    bsp_keypad_clk(false);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    bsp_keypad_dio(false);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    bsp_keypad_clk(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    bsp_keypad_dio(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
}

/* 主机在时钟低电平期间准备数据，并在第 9 个时钟检查低有效 ACK。 */
static bool write_byte(uint8_t value)
{
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        const bool high = (value & (0x80U >> bit)) != 0U;
        bsp_keypad_clk(false);
        bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
        bsp_keypad_dio(high);
        bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
        bsp_keypad_clk(true);
        bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    }
    bsp_keypad_clk(false);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    bsp_keypad_dio(true);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    bsp_keypad_clk(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    const bool acknowledged = !bsp_keypad_dio_high();
    bsp_keypad_clk(false);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    return acknowledged;
}

/* 主机从 GN1650 读取一个字节，最后发送 NACK。 */
static uint8_t read_byte(void)
{
    uint8_t value = 0U;
    bsp_keypad_dio(true);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        bsp_keypad_clk(true);
        bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
        value = (uint8_t)((value << 1U) | (bsp_keypad_dio_high() ? 1U : 0U));
        bsp_keypad_clk(false);
        bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    }
    bsp_keypad_clk(true);
    bsp_keypad_delay_us(GN1650_PHASE_DELAY_US);
    bsp_keypad_clk(false);
    bsp_keypad_delay_us(GN1650_SETUP_DELAY_US);
    return value;
}

/* 写入一条已由 GN1650 应答的两字节命令。 */
static bool write_command(uint8_t command, uint8_t value)
{
    bus_start();
    const bool acknowledged = write_byte(command) && write_byte(value);
    bus_stop();
    return acknowledged;
}

/* 返回指定位的显示 RAM 地址。 */
static uint8_t digit_command(uint8_t index)
{
    return (uint8_t)(0x68U + 2U * index);
}

/* 按旧工程时序初始化总线、清四位 RAM 并打开显示。 */
app_status_t drv_gn1650_start(void)
{
    if (gn1650_context_.started) {
        return APP_OK;
    }
    if (!bsp_keypad_init()) {
        APP_LOGE(TAG, "GPIO initialization failed");
        return APP_FAIL;
    }
    bsp_keypad_reset_delay_ms(GN1650_RESET_DELAY_MS);
    bool initialized = write_command(GN1650_SYSTEM_COMMAND, GN1650_DISPLAY_OFF);
    for (uint8_t index = 0U; initialized && index < GN1650_DIGIT_COUNT; ++index) {
        initialized = write_command(digit_command(index), 0U);
    }
    initialized = initialized && write_command(GN1650_SYSTEM_COMMAND, GN1650_DISPLAY_ON);
    if (!initialized) {
        APP_LOGE(TAG, "Display initialization failed");
        (void)write_command(GN1650_SYSTEM_COMMAND, GN1650_DISPLAY_OFF);
        bsp_keypad_deinit();
        return APP_FAIL;
    }
    gn1650_context_.started       = true;
    gn1650_context_.display_valid = true;
    memcpy(gn1650_context_.display_text, "   ", sizeof(gn1650_context_.display_text));
    gn1650_context_.decimal_point_mask = 0U;
    gn1650_context_.read_failure_count = 0U;
    gn1650_context_.unknown_key_count  = 0U;
    APP_LOGI(TAG, "Keypad initialized");
    return APP_OK;
}

/* 关闭显示并释放两线 GPIO。 */
void drv_gn1650_stop(void)
{
    if (gn1650_context_.started) {
        (void)write_command(GN1650_SYSTEM_COMMAND, GN1650_DISPLAY_OFF);
    }
    gn1650_context_.started       = false;
    gn1650_context_.display_valid = false;
    bsp_keypad_deinit();
}

/* 把字符转换为共阴数码管段码。 */
static uint8_t segment_for(char value)
{
    switch (value) {
    case '0':
        return 0x3FU;
    case '1':
        return 0x06U;
    case '2':
        return 0x5BU;
    case '3':
        return 0x4FU;
    case '4':
        return 0x66U;
    case '5':
        return 0x6DU;
    case '6':
        return 0x7DU;
    case '7':
        return 0x07U;
    case '8':
        return 0x7FU;
    case '9':
        return 0x6FU;
    case 'A':
        return 0x77U;
    case 'C':
        return 0x39U;
    case 'E':
        return 0x79U;
    case 'F':
        return 0x71U;
    case 'G':
        return 0x3DU;
    case 'H':
        return 0x76U;
    case 'L':
        return 0x38U;
    // 小写 b 使用七段字形，供清配对时显示 bLE；显示日志复用调用入口。
    case 'b':
        return 0x7cU;
    case 'N':
        return 0x54U;
    case 'O':
        return 0x3FU;
    case 'P':
        return 0x73U;
    case 'R':
        return 0x50U;
    case 'S':
        return 0x6DU;
    case 'T':
        return 0x78U;
    case 'U':
        return 0x3EU;
    case '-':
        return 0x40U;
    case ' ':
        return 0x00U;
    default:
        return 0x00U;
    }
}

/* 在段码上叠加小数点段 bit7，供指定位点亮小数点。 */
static uint8_t digit_segment_with_point(char value, bool is_decimal_point)
{
    uint8_t segment = segment_for(value);
    if (is_decimal_point) {
        segment |= 0x80U;
    }
    return segment;
}

/* 写入三位显示和固定为零的第四位 RAM，并按掩码点亮小数点。 */
app_status_t drv_gn1650_display_text(const char text[3], uint8_t decimal_point_mask)
{
    if (!gn1650_context_.started || text == NULL) {
        return APP_ERR_INVALID_STATE;
    }
    const uint8_t point_mask = (uint8_t)(decimal_point_mask & 0x07U);
    // 缓存同时比较文本和小数点掩码，避免小数点变化被去重逻辑吞掉。
    if (gn1650_context_.display_valid && gn1650_context_.decimal_point_mask == point_mask &&
        memcmp(gn1650_context_.display_text, text, sizeof(gn1650_context_.display_text)) == 0) {
        return APP_OK;
    }
    gn1650_context_.display_valid = false;
    // 先按掩码生成三位段码，第四位 RAM 保持 0，DIG4 只作按键公共基线。
    const uint8_t segments[3] = {
        digit_segment_with_point(text[0], (point_mask & 0x01U) != 0U),
        digit_segment_with_point(text[1], (point_mask & 0x02U) != 0U),
        digit_segment_with_point(text[2], (point_mask & 0x04U) != 0U),
    };
    bool written = write_command(digit_command(0U), segments[0]) && write_command(digit_command(1U), segments[1]) &&
                   write_command(digit_command(2U), segments[2]) && write_command(digit_command(3U), 0U);
    written = written && write_command(GN1650_SYSTEM_COMMAND, GN1650_DISPLAY_ON);
    if (written) {
        memcpy(gn1650_context_.display_text, text, sizeof(gn1650_context_.display_text));
        gn1650_context_.decimal_point_mask = point_mask;
        gn1650_context_.display_valid      = true;
        // 仅在画面实际变化时输出调试日志，缓存命中不会打印。
        APP_LOGD(TAG, "Display frame=%c%c%c dp_mask=0x%02X", text[0], text[1], text[2], (unsigned)point_mask);
    } else {
        APP_LOGE(TAG, "Display write failed");
    }
    return written ? APP_OK : APP_FAIL;
}

/* 按原理图把 KI1～KI6 原始码映射为 SW1、SW3、SW5、SW2、SW4、SW6；bit6=0 表示全部释放。 */
app_status_t drv_gn1650_read_keys(uint8_t *pressed_mask)
{
    if (!gn1650_context_.started || pressed_mask == NULL) {
        return APP_ERR_INVALID_STATE;
    }
    *pressed_mask = 0U;
    bus_start();
    const bool    acknowledged = write_byte(GN1650_READ_KEY_COMMAND);
    const uint8_t key_data     = read_byte();
    bus_stop();
    if (!acknowledged) {
        ++gn1650_context_.read_failure_count;
        if (gn1650_context_.read_failure_count == 1U || gn1650_context_.read_failure_count % 100U == 0U) {
            APP_LOGW(TAG, "Key read failed: count=%lu", (unsigned long)gn1650_context_.read_failure_count);
        }
        return APP_FAIL;
    }
    if ((key_data & 0x40U) == 0U) {
        return APP_OK;
    }
    switch (key_data) {
    case 0x47U:
        *pressed_mask = APP_HAND_KEY_SW1;
        break;
    case 0x5FU:
        *pressed_mask = APP_HAND_KEY_SW2;
        break;
    case 0x4FU:
        *pressed_mask = APP_HAND_KEY_SW3;
        break;
    case 0x67U:
        *pressed_mask = APP_HAND_KEY_SW4;
        break;
    case 0x57U:
        *pressed_mask = APP_HAND_KEY_SW5;
        break;
    case 0x6FU:
        *pressed_mask = APP_HAND_KEY_SW6;
        break;
    case 0x7FU:
        *pressed_mask = APP_HAND_KEY_SW1 | APP_HAND_KEY_SW3;
        break;
    default:
        ++gn1650_context_.unknown_key_count;
        if (gn1650_context_.unknown_key_count == 1U || gn1650_context_.unknown_key_count % 100U == 0U) {
            APP_LOGW(
                TAG, "Unknown key code: raw=0x%02X count=%lu", (unsigned)key_data,
                (unsigned long)gn1650_context_.unknown_key_count);
        }
        return APP_ERR_INVALID_RESPONSE;
    }
    return APP_OK;
}
