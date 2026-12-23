#include "passenger_mirror_sensors.h"
#include "slave_radio.h"
#include <algorithm>
#include <esp_timer.h>

namespace passenger_adc {
constexpr uint8_t ADC_SAMPLES_PER_UPDATE = 7;        // 채널별 중앙값 측정 횟수
constexpr uint32_t ADC_INTER_SAMPLE_DELAY_US = 200;  // 수평·수직 한 쌍 측정 뒤 대기, us
static_assert(ADC_SAMPLES_PER_UPDATE > 0 && ADC_SAMPLES_PER_UPDATE % 2U == 1U,
              "ADC median requires a positive odd sample count");
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t task = nullptr;
PassengerMirrorSensorSnapshot state{};
PassengerAdcSample latest{};
uint32_t requestedToken = 0;

void readSensorsMedian(uint16_t &horizontalMv, uint16_t &verticalMv) {
  uint16_t horizontal[ADC_SAMPLES_PER_UPDATE]{};
  uint16_t vertical[ADC_SAMPLES_PER_UPDATE]{};

  for (uint8_t i = 0; i < ADC_SAMPLES_PER_UPDATE; ++i) {
    horizontal[i] =
        static_cast<uint16_t>(analogReadMilliVolts(RIGHT_HORIZONTAL_SENSOR_PIN));
    vertical[i] =
        static_cast<uint16_t>(analogReadMilliVolts(RIGHT_VERTICAL_SENSOR_PIN));
    delayMicroseconds(ADC_INTER_SAMPLE_DELAY_US);
  }

  // 각 축을 전압 크기순으로 정렬하고 7개 중 4번째 값을 선택한다.
  std::sort(horizontal, horizontal + ADC_SAMPLES_PER_UPDATE);
  std::sort(vertical, vertical + ADC_SAMPLES_PER_UPDATE);
  horizontalMv = horizontal[ADC_SAMPLES_PER_UPDATE / 2U];
  verticalMv = vertical[ADC_SAMPLES_PER_UPDATE / 2U];
}

void measure() {
  portENTER_CRITICAL(&mux);
  const uint32_t token = requestedToken;
  portEXIT_CRITICAL(&mux);
  uint16_t h = 0, v = 0;
  const int64_t started = esp_timer_get_time();
  readSensorsMedian(h, v);
  const uint32_t duration = static_cast<uint32_t>(esp_timer_get_time() - started);
  portENTER_CRITICAL(&mux);
  latest = {h, v, 3, ++state.sensorSequence, token, started};
  state.horizontalMv = h; state.verticalMv = v;
  state.lastMeasurementDurationUs = duration;
  if (duration > static_cast<uint32_t>(state.transmitPeriodMs) * 1000U) ++state.measurementOverrunCount;
  portEXIT_CRITICAL(&mux);
  slave_radio::sampleReady();
}
void adcTask(void *) {
  for (;;) { ulTaskNotifyTake(pdTRUE, portMAX_DELAY); measure(); }
}
}  // passenger_adc 네임스페이스 끝

bool passengerMirrorSensorsBegin() {
  using namespace passenger_adc;
  if (task) return true;
  analogReadResolution(12);
  analogSetPinAttenuation(RIGHT_HORIZONTAL_SENSOR_PIN, ADC_11db);
  analogSetPinAttenuation(RIGHT_VERTICAL_SENSOR_PIN, ADC_11db);
  state.transmitPeriodMs = MIRROR_SENSOR_IDLE_PERIOD_MS;
  if (xTaskCreatePinnedToCore(adcTask, "passengerAdc", 4096, nullptr, 5, &task, 1) != pdPASS) return false;
  return slave_radio::begin();
}
void passengerMirrorSensorsRequestSample(uint32_t token) {
  portENTER_CRITICAL(&passenger_adc::mux);
  passenger_adc::requestedToken = token;
  portEXIT_CRITICAL(&passenger_adc::mux);
  if (passenger_adc::task) xTaskNotifyGive(passenger_adc::task);
}
PassengerAdcSample passengerMirrorSensorsLatestSample() {
  portENTER_CRITICAL(&passenger_adc::mux);
  const PassengerAdcSample value = passenger_adc::latest;
  portEXIT_CRITICAL(&passenger_adc::mux);
  return value;
}
PassengerMirrorSensorSnapshot passengerMirrorSensorsGetSnapshot() {
  portENTER_CRITICAL(&passenger_adc::mux);
  PassengerMirrorSensorSnapshot snapshot = passenger_adc::state;
  portEXIT_CRITICAL(&passenger_adc::mux);
  slave_radio::fillSnapshot(snapshot);
  return snapshot;
}
void passengerMirrorSensorsSetPeriod(uint16_t periodMs) {
  portENTER_CRITICAL(&passenger_adc::mux);
  passenger_adc::state.transmitPeriodMs = periodMs;
  portEXIT_CRITICAL(&passenger_adc::mux);
}
