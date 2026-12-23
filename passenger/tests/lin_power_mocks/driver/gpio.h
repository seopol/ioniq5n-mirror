#pragma once
#include <Arduino.h>

enum gpio_num_t { GPIO_NUM_9 = 9, GPIO_NUM_10 = 10 };
constexpr int GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2;
constexpr int GPIO_PULLUP_ENABLE = 1, GPIO_PULLDOWN_DISABLE = 0;
constexpr int GPIO_INTR_DISABLE = 0;
struct gpio_config_t {
    uint64_t pin_bit_mask = 0;
    int mode = 0, pull_up_en = 0, pull_down_en = 0, intr_type = 0;
};
inline esp_err_t gpio_set_level(gpio_num_t pin, int level) {
    assert(pin == GPIO_NUM_9);
    if (mockFailure == 10) return -1;
    mockSlpLevel = level;
    if (level == 0) mockLastSleepUs = mockNowUs;
    return ESP_OK;
}
inline esp_err_t gpio_set_direction(gpio_num_t pin, int mode) {
    assert(pin == GPIO_NUM_9 && mode == GPIO_MODE_OUTPUT && mockSlpLevel == 1);
    return mockFailure == 11 ? -1 : ESP_OK;
}
inline int gpio_get_level(gpio_num_t pin) {
    assert(pin == GPIO_NUM_10);
    return mockRxdLevel;
}
inline esp_err_t gpio_config(const gpio_config_t *config) {
    assert(config->pin_bit_mask == (1ULL << GPIO_NUM_10));
    assert(config->mode == GPIO_MODE_INPUT && config->intr_type == GPIO_INTR_DISABLE);
    assert(config->pull_up_en == GPIO_PULLUP_ENABLE && config->pull_down_en == GPIO_PULLDOWN_DISABLE);
    return mockFailure == 1 ? -1 : ESP_OK;
}
