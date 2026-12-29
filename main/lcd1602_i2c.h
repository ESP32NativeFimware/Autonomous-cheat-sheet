#pragma once
#include <stdint.h>
#include "esp_err.h"

esp_err_t lcd1602_init(void);
void lcd1602_clear(void);
void lcd1602_set_cursor(uint8_t row, uint8_t col);
void lcd1602_print(const char *str);