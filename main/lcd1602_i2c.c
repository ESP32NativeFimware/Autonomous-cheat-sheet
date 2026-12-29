#include "lcd1602_i2c.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

#define I2C_PORT        I2C_NUM_0
#define LCD_ADDR        0x27
#define SDA_PIN         GPIO_NUM_21
#define SCL_PIN         GPIO_NUM_22

#define LCD_RS          0x01
#define LCD_RW          0x02
#define LCD_EN          0x04
#define LCD_BACKLIGHT   0x08

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

static void pcf_write(uint8_t val)
{
    i2c_master_transmit(s_dev, &val, 1, 100);
}

static void lcd_pulse_enable(uint8_t data)
{
    pcf_write(data | LCD_EN);
    vTaskDelay(pdMS_TO_TICKS(1));
    pcf_write(data & ~LCD_EN);
    vTaskDelay(pdMS_TO_TICKS(1));
}

static void lcd_write_byte(uint8_t val, uint8_t mode)
{
    uint8_t high = mode | (val & 0xF0) | LCD_BACKLIGHT;
    lcd_pulse_enable(high);

    uint8_t low = mode | ((val << 4) & 0xF0) | LCD_BACKLIGHT;
    lcd_pulse_enable(low);
}

static void lcd_cmd(uint8_t cmd)  { lcd_write_byte(cmd, 0); }
static void lcd_data(uint8_t data) { lcd_write_byte(data, LCD_RS); }

esp_err_t lcd1602_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = LCD_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev));

    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t init_seq[] = { 0x33, 0x32, 0x28, 0x0C, 0x06 };
    for (int i = 0; i < sizeof(init_seq); i++) {
        lcd_cmd(init_seq[i]);
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));

    return ESP_OK;
}

void lcd1602_clear(void)
{
    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));
}

void lcd1602_set_cursor(uint8_t row, uint8_t col)
{
    uint8_t addr = (row == 0) ? 0x80 : 0xC0;
    lcd_cmd(addr | col);
    vTaskDelay(pdMS_TO_TICKS(2));
}

void lcd1602_print(const char *str)
{
    while (*str) {
        lcd_data((uint8_t)*str++);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}