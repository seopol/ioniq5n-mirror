#include "lin_power.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/pcnt.h>
#include <esp_timer.h>

#include "debug_log.h"

namespace {
// 배선과 무활동 기준은 이곳에서 설정합니다.
constexpr gpio_num_t LIN_RX_PIN = GPIO_NUM_10;
constexpr gpio_num_t LIN_SLEEP_PIN = GPIO_NUM_9;
constexpr int64_t LIN_IDLE_TIMEOUT_US = 5LL * 1000000; // LIN 통신 무활동 시간 설정(5초)
constexpr uint32_t CHECK_PERIOD_MS = 500; // 카운트 비교와 슬립 조건 확인 주기(ms)
constexpr pcnt_unit_t LIN_PCNT_UNIT = PCNT_UNIT_0;
constexpr int16_t LIN_PCNT_HIGH_LIMIT = 32767;

// RF 태스크(Core 0)와 분리하고 ADC 태스크(우선순위 5)보다 낮게 실행합니다.
constexpr BaseType_t POWER_TASK_CORE = 1;
constexpr UBaseType_t POWER_TASK_PRIORITY = 2;
constexpr uint32_t POWER_TASK_STACK = 2048;

portMUX_TYPE powerCutMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t powerTask = nullptr;
int16_t previousLinCount = 0;
int64_t lastActivityUs = 0;
bool powerCutRequested = false;

bool recordLinActivity() {
    int16_t currentCount = 0;
    if (pcnt_get_counter_value(LIN_PCNT_UNIT, &currentCount) != ESP_OK) {
        // 읽기 실패를 무신호로 해석하지 않고 이번 차단 판단을 보류합니다.
        return false;
    }

    if (currentCount != previousLinCount) {
        lastActivityUs = esp_timer_get_time();
    }
    // 상한 도달 시 하드웨어가 0으로 돌아가므로 차이의 크기 대신 변화만 봅니다.
    previousLinCount = currentCount;
    return true;
}

bool requestSleepIfIdle() {
    if (powerCutRequested ||
        esp_timer_get_time() - lastActivityUs < LIN_IDLE_TIMEOUT_US) {
        return false;
    }

    // 차단 직전 카운트를 다시 읽고 출력 변경까지의 짧은 구간을 보호합니다.
    portENTER_CRITICAL(&powerCutMux);
    const bool countValid = recordLinActivity();
    const bool idleExpired =
        esp_timer_get_time() - lastActivityUs >= LIN_IDLE_TIMEOUT_US;
    if (!countValid || !idleExpired) {
        portEXIT_CRITICAL(&powerCutMux);
        return false;
    }

    powerCutRequested = true;
    gpio_set_level(LIN_SLEEP_PIN, 0);
    portEXIT_CRITICAL(&powerCutMux);
    return true;
}

bool resumeIfWakeRequested() {
    // Sleep의 RXD는 풀업으로 HIGH이며, 웨이크업 후 Standby에서는 LOW를 유지합니다.
    // 차단 중 벅의 잔류 전원으로 ESP32가 재부팅되지 않은 경우도 복귀시킵니다.
    if (!powerCutRequested || gpio_get_level(LIN_RX_PIN) != 0) {
        return false;
    }

    // Normal 복귀를 요청하고, 이 시점부터 무활동 5초를 새로 관찰합니다.
    gpio_set_level(LIN_SLEEP_PIN, 1);
    lastActivityUs = esp_timer_get_time();
    powerCutRequested = false;
    return true;
}

void monitorLinPower(void *) {
    for (;;) {
        const bool countValid = recordLinActivity();
        if (resumeIfWakeRequested()) {
            LOG_LN("LIN wake request: SLP_N HIGH, monitoring resumed");
        } else if (countValid && requestSleepIfIdle()) {
            // 실제 회로에서는 곧 전원이 꺼지므로 이 로그가 도착하지 않을 수 있습니다.
            LOG_LN("LIN idle 5s: SLP_N LOW, buck power-off requested");
        }
        // 전원이 남아 있으면 LOW를 유지하면서 RXD의 웨이크업 표시를 확인합니다.
        // 평상시 펄스는 PCNT가 세고, 기존 태스크가 이 주기로 변화만 확인합니다.
        vTaskDelay(pdMS_TO_TICKS(CHECK_PERIOD_MS));
    }
}
} // 내부 구현

bool linPowerBegin() {
    if (powerTask != nullptr) return true;

    // 통신·LED 초기화보다 먼저 트랜시버와 벅 전원을 유지합니다.
    if (gpio_set_level(LIN_SLEEP_PIN, 1) != ESP_OK ||
        gpio_set_direction(LIN_SLEEP_PIN, GPIO_MODE_OUTPUT) != ESP_OK) {
        return false;
    }

    gpio_config_t rxConfig{};
    rxConfig.pin_bit_mask = 1ULL << LIN_RX_PIN;
    rxConfig.mode = GPIO_MODE_INPUT;
    rxConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    rxConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    rxConfig.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&rxConfig) != ESP_OK) return false;

    // 제어 핀 없이 RXD 입력의 하강 에지만 셉니다. PCNT 인터럽트도 사용하지 않습니다.
    pcnt_config_t counterConfig{};
    counterConfig.pulse_gpio_num = LIN_RX_PIN;
    counterConfig.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    counterConfig.lctrl_mode = PCNT_MODE_KEEP;
    counterConfig.hctrl_mode = PCNT_MODE_KEEP;
    counterConfig.pos_mode = PCNT_COUNT_DIS;
    counterConfig.neg_mode = PCNT_COUNT_INC;
    counterConfig.counter_h_lim = LIN_PCNT_HIGH_LIMIT;
    counterConfig.counter_l_lim = -32768;
    counterConfig.unit = LIN_PCNT_UNIT;
    counterConfig.channel = PCNT_CHANNEL_0;
    if (pcnt_unit_config(&counterConfig) != ESP_OK ||
        pcnt_counter_pause(LIN_PCNT_UNIT) != ESP_OK ||
        pcnt_intr_disable(LIN_PCNT_UNIT) != ESP_OK ||
        pcnt_set_mode(LIN_PCNT_UNIT, PCNT_CHANNEL_1, PCNT_COUNT_DIS,
                      PCNT_COUNT_DIS, PCNT_MODE_KEEP, PCNT_MODE_KEEP) != ESP_OK) {
        return false;
    }

    // 초기화할 때만 비우고 기준값을 저장합니다. 운용 중에는 비우지 않습니다.
    if (pcnt_counter_clear(LIN_PCNT_UNIT) != ESP_OK ||
        pcnt_get_counter_value(LIN_PCNT_UNIT, &previousLinCount) != ESP_OK) {
        return false;
    }

    // 첫 펄스가 오지 않아도 감시 시작부터 5초 동안 관찰합니다.
    // 소프트웨어 재부팅 때도 새로 시작하며 RTC나 Flash에 저장하지 않습니다.
    lastActivityUs = esp_timer_get_time();
    powerCutRequested = false;
    if (pcnt_counter_resume(LIN_PCNT_UNIT) != ESP_OK) return false;

    if (xTaskCreatePinnedToCore(monitorLinPower, "linPower", POWER_TASK_STACK,
                               nullptr, POWER_TASK_PRIORITY, &powerTask,
                               POWER_TASK_CORE) != pdPASS) {
        pcnt_counter_pause(LIN_PCNT_UNIT);
        return false;
    }
    return true;
}

void linPowerWaitBeforeRestart() {
    if (powerTask == nullptr) return;

    // AP·센서 초기화가 계속 실패해도 무활동 5초를 확인할 기회를 줍니다.
    // 정상 RF 운용의 재초기화·재부팅 경로에서는 호출하지 않습니다.
    const uint32_t waitMs = static_cast<uint32_t>(
        (LIN_IDLE_TIMEOUT_US + 999) / 1000) + CHECK_PERIOD_MS;
    vTaskDelay(pdMS_TO_TICKS(waitMs));
}
