#pragma once
#include <Arduino.h>
using gpio_num_t = int;
constexpr gpio_num_t GPIO_NUM_12 = 12, GPIO_NUM_11 = 11;
constexpr int GPIO_MODE_OUTPUT = 1;
esp_err_t gpio_set_level(gpio_num_t, uint32_t);
esp_err_t gpio_set_direction(gpio_num_t, int);
esp_err_t gpio_hold_en(gpio_num_t);
esp_err_t gpio_hold_dis(gpio_num_t);
