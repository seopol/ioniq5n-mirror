#pragma once
#include <Arduino.h>

enum pcnt_unit_t { PCNT_UNIT_0 };
enum pcnt_channel_t { PCNT_CHANNEL_0, PCNT_CHANNEL_1 };
enum pcnt_count_mode_t { PCNT_COUNT_DIS, PCNT_COUNT_INC };
enum pcnt_ctrl_mode_t { PCNT_MODE_KEEP };
constexpr int PCNT_PIN_NOT_USED = -1;
struct pcnt_config_t {
    int pulse_gpio_num, ctrl_gpio_num;
    pcnt_ctrl_mode_t lctrl_mode, hctrl_mode;
    pcnt_count_mode_t pos_mode, neg_mode;
    int16_t counter_h_lim, counter_l_lim;
    pcnt_unit_t unit;
    pcnt_channel_t channel;
};
inline int16_t mockLinCount = 0;
inline bool mockCounterRunning = false, mockCounterReadFails = false;
inline unsigned mockCounterClears = 0, mockCounterReads = 0;
inline void (*mockBeforeCounterRead)() = nullptr;

inline void mockLinEdges(unsigned count = 1) {
    if (mockCounterRunning) mockLinCount = static_cast<int16_t>(
        (static_cast<unsigned>(mockLinCount) + count) % 32767U);
}
inline esp_err_t pcnt_unit_config(const pcnt_config_t *c) {
    assert(c->unit == PCNT_UNIT_0 && c->channel == PCNT_CHANNEL_0);
    assert(c->pulse_gpio_num == 10 && c->ctrl_gpio_num == PCNT_PIN_NOT_USED);
    assert(c->lctrl_mode == PCNT_MODE_KEEP && c->hctrl_mode == PCNT_MODE_KEEP);
    assert(c->pos_mode == PCNT_COUNT_DIS && c->neg_mode == PCNT_COUNT_INC);
    assert(c->counter_h_lim == 32767 && c->counter_l_lim == -32768);
    return mockFailure == 2 ? -1 : ESP_OK;
}
inline esp_err_t pcnt_counter_pause(pcnt_unit_t unit) {
    assert(unit == PCNT_UNIT_0);
    if (mockFailure == 3) return -1;
    mockCounterRunning = false;
    return ESP_OK;
}
inline esp_err_t pcnt_intr_disable(pcnt_unit_t unit) {
    assert(unit == PCNT_UNIT_0);
    return mockFailure == 4 ? -1 : ESP_OK;
}
inline esp_err_t pcnt_set_mode(pcnt_unit_t unit, pcnt_channel_t channel,
                              pcnt_count_mode_t positive, pcnt_count_mode_t negative,
                              pcnt_ctrl_mode_t low, pcnt_ctrl_mode_t high) {
    assert(unit == PCNT_UNIT_0 && channel == PCNT_CHANNEL_1);
    assert(positive == PCNT_COUNT_DIS && negative == PCNT_COUNT_DIS);
    assert(low == PCNT_MODE_KEEP && high == PCNT_MODE_KEEP);
    return mockFailure == 5 ? -1 : ESP_OK;
}
inline esp_err_t pcnt_counter_clear(pcnt_unit_t unit) {
    assert(unit == PCNT_UNIT_0);
    if (mockFailure == 6) return -1;
    mockLinCount = 0; ++mockCounterClears;
    return ESP_OK;
}
inline esp_err_t pcnt_get_counter_value(pcnt_unit_t unit, int16_t *value) {
    assert(unit == PCNT_UNIT_0);
    ++mockCounterReads;
    if (mockBeforeCounterRead) mockBeforeCounterRead();
    if (mockFailure == 7 || mockCounterReadFails) return -1;
    *value = mockLinCount;
    return ESP_OK;
}
inline esp_err_t pcnt_counter_resume(pcnt_unit_t unit) {
    assert(unit == PCNT_UNIT_0);
    if (mockFailure == 8) return -1;
    mockCounterRunning = true;
    return ESP_OK;
}
