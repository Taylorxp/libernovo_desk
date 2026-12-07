/**
 * @file od2_gn1650.c
 * @brief 使用 GPIO5/6 实现 GN1650 两线协议、三数码管和六按键扫描。
 */
#include "od2_gn1650.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "od2_board.h"

enum {
    GN1650_COMMAND_SYSTEM = 0x48,
    GN1650_COMMAND_KEY = 0x49,
    GN1650_ADDRESS_DIGIT1 = 0x68,
    GN1650_ADDRESS_DIGIT2 = 0x6A,
    GN1650_ADDRESS_DIGIT3 = 0x6C,
    GN1650_DISPLAY_OFF = 0x00,
    GN1650_DISPLAY_ON_LEVEL7 = 0x71,
    GN1650_POWER_ON_WAIT_US = 10000,
};

static bool s_started;

/* 时钟高电平期间 DIO 保持，低电平期间准备下一位。 */
static void clock_pulse(void)
{
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
    esp_rom_delay_us(2U);
}

/* 产生两线协议起始条件。 */
static void bus_start(void)
{
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 0);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
}

/* 产生两线协议停止条件。 */
static void bus_stop(void)
{
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 0);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    esp_rom_delay_us(2U);
}

/* 主机在 CLK 低电平期间准备数据，并在第 9 个时钟检查低有效 ACK。 */
static bool write_byte(uint8_t value)
{
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        (void)gpio_set_level(OD2_HAND_DIO_GPIO, (value & 0x80U) != 0U ? 1 : 0);
        value <<= 1U;
        clock_pulse();
    }
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    esp_rom_delay_us(2U);
    const bool acknowledged = gpio_get_level(OD2_HAND_DIO_GPIO) == 0;
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
    esp_rom_delay_us(2U);
    return acknowledged;
}

/* 主机从 GN1650 读取一个字节，最后一个字节发送 NACK。 */
static uint8_t read_byte(bool acknowledge)
{
    uint8_t value = 0U;
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
        esp_rom_delay_us(2U);
        value = (uint8_t)((value << 1U) | (gpio_get_level(OD2_HAND_DIO_GPIO) != 0 ? 1U : 0U));
        (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
        esp_rom_delay_us(2U);
    }
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, acknowledge ? 0 : 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 0);
    esp_rom_delay_us(2U);
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    return value;
}

/* 写入地址、命令和数据组成的发送帧，任一 ACK 失败即结束本次事务。 */
static bool write_frame(const uint8_t *bytes, size_t size)
{
    if (bytes == NULL || size == 0U) {
        return false;
    }
    bus_start();
    bool acknowledged = true;
    for (size_t index = 0U; index < size; ++index) {
        acknowledged = write_byte(bytes[index]) && acknowledged;
    }
    bus_stop();
    return acknowledged;
}

/* 写入一条 8 位显示寄存器地址和段码。 */
static bool write_display_register(uint8_t address, uint8_t segment)
{
    const uint8_t bytes[] = { address, segment };
    return write_frame(bytes, sizeof(bytes));
}

/* 写入系统命令和第二个命令字节，符合 GN1650 的 16 位指令格式。 */
static bool write_system_command(uint8_t command)
{
    const uint8_t bytes[] = { GN1650_COMMAND_SYSTEM, command };
    return write_frame(bytes, sizeof(bytes));
}

/* 把字符转换为共阴数码管段码。 */
static uint8_t segment_for(char value)
{
    switch (value) {
    case '0': return 0x3FU;
    case '1': return 0x06U;
    case '2': return 0x5BU;
    case '3': return 0x4FU;
    case '4': return 0x66U;
    case '5': return 0x6DU;
    case '6': return 0x7DU;
    case '7': return 0x07U;
    case '8': return 0x7FU;
    case '9': return 0x6FU;
    case 'A': return 0x77U;
    case 'C': return 0x39U;
    case 'E': return 0x79U;
    case 'F': return 0x71U;
    case 'G': return 0x3DU;
    case 'H': return 0x76U;
    case 'L': return 0x38U;
    case 'O': return 0x3FU;
    case 'P': return 0x73U;
    case 'S': return 0x6DU;
    case 'U': return 0x3EU;
    case '-': return 0x40U;
    case ' ': return 0x00U;
    default: return 0x00U;
    }
}

esp_err_t od2_gn1650_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << OD2_HAND_CLK_GPIO) | (1ULL << OD2_HAND_DIO_GPIO),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&config) != ESP_OK) {
        return ESP_FAIL;
    }
    (void)gpio_set_level(OD2_HAND_CLK_GPIO, 1);
    (void)gpio_set_level(OD2_HAND_DIO_GPIO, 1);
    esp_rom_delay_us(GN1650_POWER_ON_WAIT_US);
    if (!write_display_register(GN1650_ADDRESS_DIGIT1, 0U) ||
        !write_display_register(GN1650_ADDRESS_DIGIT2, 0U) ||
        !write_display_register(GN1650_ADDRESS_DIGIT3, 0U) ||
        !write_system_command(GN1650_DISPLAY_ON_LEVEL7)) {
        return ESP_FAIL;
    }
    s_started = true;
    return ESP_OK;
}

void od2_gn1650_stop(void)
{
    if (s_started) {
        (void)write_system_command(GN1650_DISPLAY_OFF);
    }
    s_started = false;
}

esp_err_t od2_gn1650_display_text(const char text[3])
{
    if (!s_started || text == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return write_display_register(GN1650_ADDRESS_DIGIT1, segment_for(text[0])) &&
                   write_display_register(GN1650_ADDRESS_DIGIT2, segment_for(text[1])) &&
                   write_display_register(GN1650_ADDRESS_DIGIT3, segment_for(text[2]))
               ? ESP_OK
               : ESP_FAIL;
}

esp_err_t od2_gn1650_read_keys(uint8_t *pressed_mask)
{
    if (!s_started || pressed_mask == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    bus_start();
    const bool command_acknowledged = write_byte(GN1650_COMMAND_KEY);
    const uint8_t key_data = read_byte(false);
    bus_stop();
    if (!command_acknowledged) {
        return ESP_FAIL;
    }
    switch (key_data) {
    case 0x44U: *pressed_mask = OD2_HAND_KEY_SW1; break;
    case 0x45U: *pressed_mask = OD2_HAND_KEY_SW1; break;
    case 0x4CU: *pressed_mask = OD2_HAND_KEY_SW3; break;
    case 0x4DU: *pressed_mask = OD2_HAND_KEY_SW3; break;
    case 0x54U: *pressed_mask = OD2_HAND_KEY_SW5; break;
    case 0x55U: *pressed_mask = OD2_HAND_KEY_SW5; break;
    case 0x5CU: *pressed_mask = OD2_HAND_KEY_SW2; break;
    case 0x5DU: *pressed_mask = OD2_HAND_KEY_SW2; break;
    case 0x64U: *pressed_mask = OD2_HAND_KEY_SW4; break;
    case 0x65U: *pressed_mask = OD2_HAND_KEY_SW4; break;
    case 0x6CU: *pressed_mask = OD2_HAND_KEY_SW6; break;
    case 0x6DU: *pressed_mask = OD2_HAND_KEY_SW6; break;
    case 0x2EU: *pressed_mask = OD2_HAND_KEY_NONE; break;
    default: *pressed_mask = OD2_HAND_KEY_NONE; break;
    }
    return ESP_OK;
}
