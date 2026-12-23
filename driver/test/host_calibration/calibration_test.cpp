// 실측 제어기 원본을 실행하고 센서/시리얼/하드웨어 입출력만 대체한다.
#include <iostream>
#include <stdexcept>
#include "../../src/calibration_monitor.cpp"

namespace {
uint32_t clockMs = 1000;
MirrorSensorSnapshot sensorInput{};

void check(bool condition, const char *description) {
  if (!condition) throw std::runtime_error(description);
}
#define CHECK(value) check((value), #value)

void reset(TestKind test) {
  clockMs = 1000;
  g_state = MonitorState::Idle;
  g_test = test;
  g_txState = TxState{};
  g_requestedLeftTargetMv = 1500;
  g_requestedRightTargetMv = 1500;
  g_timer = timerBegin(0, 80, true);
  sensorInput = MirrorSensorSnapshot{};
  sensorInput.mode = MirrorSensorMode::Active;
  sensorInput.leftHorizontalValid = sensorInput.leftVerticalValid = true;
  sensorInput.rightHorizontalValid = sensorInput.rightVerticalValid = true;
  const uint16_t initial = commandIncreasesSensorVoltage(test) ? 1400 : 1600;
  sensorInput.leftHorizontalPositionSensorMv = initial;
  sensorInput.leftVerticalPositionSensorMv = initial;
  sensorInput.rightHorizontalPositionSensorMv = initial;
  sensorInput.rightVerticalPositionSensorMv = initial;
  startRunning(sensorInput);
  Serial.output.clear();
}

void sample(uint16_t left, uint16_t right, uint32_t time) {
  clockMs = time;
  sensorInput.leftHorizontalPositionSensorMv = left;
  sensorInput.leftVerticalPositionSensorMv = left;
  sensorInput.rightHorizontalPositionSensorMv = right;
  sensorInput.rightVerticalPositionSensorMv = right;
  ++sensorInput.leftSampleCount;
  ++sensorInput.rightPacketCount;
  calibrationMonitorService();
}

uint16_t stopCount() {
  uint16_t result = 0;
  for (uint16_t index = 0; index < g_eventCount; ++index) {
    if (g_events[index].type == EventType::Stop) ++result;
  }
  return result;
}

void testFirstSampleAndLatch(TestKind direction) {
  reset(direction);
  const bool increasing = commandIncreasesSensorVoltage(direction);
  const uint16_t initial = increasing ? 1400 : 1600;
  const uint16_t tolerance = isVertical(direction)
                                 ? MOVE_TOLERANCE_VERTICAL_MV
                                 : MOVE_TOLERANCE_HORIZONTAL_MV;
  const uint16_t boundary = increasing ? 1500 - tolerance : 1500 + tolerance;

  sample(increasing ? boundary - 1 : boundary + 1, initial, 1020);
  CHECK(!g_leftAxis.stopped && g_txState.leftEnabled);
  sample(boundary, initial, 1040);
  CHECK(g_leftAxis.stopped && !g_txState.leftEnabled);
  CHECK(g_leftAxis.stopMs == 1040 && g_leftAxis.stopMv == boundary);
  CHECK(!g_rightAxis.stopped && g_txState.rightEnabled);
  CHECK(stopCount() == 1);
  CHECK(g_events[g_eventCount - 1].type == EventType::Stop);
  CHECK(g_events[g_eventCount - 1].side == EventSide::Left);
  CHECK(g_events[g_eventCount - 1].timestampMs == 1040);
  CHECK(eventRelevantValue(g_events[g_eventCount - 1], true) == boundary);

  // 관측값이 목표의 양쪽으로 변해도 STOP 시각/전압과 송신 차단을 유지한다.
  sample(increasing ? 1600 : 1400, initial, 1060);
  sample(initial, boundary, 1080);
  CHECK(g_leftAxis.stopMs == 1040 && g_leftAxis.stopMv == boundary);
  CHECK(!g_txState.leftEnabled && !g_txState.rightEnabled);
  CHECK(g_rightAxis.stopped && g_rightAxis.stopMs == 1080);
  CHECK(stopCount() == 2);
  CHECK(Serial.output.empty());

  sample(initial, initial, 1040 + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_leftAxis.tailComplete && !g_rightAxis.tailComplete);
  CHECK(g_leftAxis.finalMs == 1040 + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_leftAxis.finalMv == initial);
  sample(initial, initial, 1080 + CALIBRATION_STOP_TAIL_MS - 5);
  CHECK(g_state == MonitorState::Running);
  sample(increasing ? 1700 : 1300, initial, 1080 + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_state == MonitorState::Finishing);
  CHECK(g_rightAxis.tailComplete && g_leftAxis.finalMv == initial);
  CHECK(!g_txState.timerRunning);
  calibrationMonitorService();
  CHECK(g_state == MonitorState::Idle);
  CHECK(Serial.output.find("COMPLETE") != std::string::npos);
}

void testSkippedTarget(TestKind direction) {
  reset(direction);
  const bool increasing = commandIncreasesSensorVoltage(direction);
  const uint16_t passed = increasing ? 1600 : 1400;
  sample(passed, passed, 1020);
  CHECK(g_leftAxis.stopped && g_rightAxis.stopped);
  CHECK(g_leftAxis.stopMv == passed && g_leftAxis.stopMs == 1020);
  CHECK(!g_txState.leftEnabled && !g_txState.rightEnabled);
  CHECK(stopCount() == 2);
}

void testFreshnessAndErrors() {
  reset(TestKind::Down);
  // 이미 확인했거나 유효하지 않은 샘플로는 STOP을 기록하지 않는다.
  updateAxisLocked(g_leftAxis, true, true,
                   g_leftAxis.lastSampleCount, 1500, 15, 1005);
  updateAxisLocked(g_leftAxis, true, false,
                   g_leftAxis.lastSampleCount + 1, 1500, 15, 1010);
  CHECK(!g_leftAxis.stopped && stopCount() == 0);
  sensorInput.rightVerticalValid = false;
  clockMs = 1020;
  calibrationMonitorService();
  CHECK(g_finishReason == FinishReason::SensorInvalid);
  CHECK(!g_txState.timerRunning && !g_txState.leftEnabled && !g_txState.rightEnabled);

  reset(TestKind::Down);
  calibrationMonitorHandleCommand("ABORT");
  CHECK(g_finishReason == FinishReason::Aborted);
  CHECK(!g_txState.timerRunning && !g_txState.leftEnabled && !g_txState.rightEnabled);

  reset(TestKind::Down);
  sample(1600, 1600, 1000 + CONTROL_MAX_ACTIVE_TIME_MS + 1);
  CHECK(g_finishReason == FinishReason::ControlTimeout);
  CHECK(!g_txState.timerRunning);

  // 양쪽 STOP 후 1.5초 관찰은 기존 12초 제어시간을 넘겨도 계속한다.
  reset(TestKind::Down);
  const uint32_t lateStop = 1000 + CONTROL_MAX_ACTIVE_TIME_MS - 20;
  sample(1500, 1500, lateStop);
  sample(1490, 1490, lateStop + CALIBRATION_STOP_TAIL_MS - 1);
  CHECK(g_state == MonitorState::Running);
  sample(1490, 1490, lateStop + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_state == MonitorState::Finishing);
  CHECK(g_finishReason == FinishReason::Complete);
}

void testIndependentTailWindows() {
  reset(TestKind::Down);
  sample(1500, 1600, 1100);
  sample(1480, 1600, 1100 + CALIBRATION_STOP_TAIL_MS - 5);
  CHECK(!g_leftAxis.tailComplete);
  sample(1470, 1600, 1100 + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_leftAxis.tailComplete && g_leftAxis.finalMv == 1470);
  CHECK(!g_rightAxis.stopped);
  // 왼쪽 관찰이 끝난 뒤 오른쪽이 STOP해도 왼쪽 결과는 고정돼야 한다.
  sample(1200, 1500, 3100);
  sample(1100, 1490, 3150);
  CHECK(g_leftAxis.finalMs == 2600 && g_leftAxis.finalMv == 1470);
  CHECK(!g_rightAxis.tailComplete);
  sample(1000, 1460, 3100 + CALIBRATION_STOP_TAIL_MS);
  CHECK(g_state == MonitorState::Finishing);
  CHECK(g_rightAxis.finalMs == 4600 && g_rightAxis.finalMv == 1460);

  unsigned leftTailEnds = 0;
  unsigned rightTailEnds = 0;
  for (uint16_t index = 0; index < g_eventCount; ++index) {
    const CalibrationEvent &event = g_events[index];
    if (event.type == EventType::Sensor && event.side == EventSide::Left) {
      CHECK(event.timestampMs < g_leftAxis.finalMs);
    }
    if (event.type == EventType::TailEnd) {
      if (event.side == EventSide::Left) {
        ++leftTailEnds;
        CHECK(event.timestampMs == 2600 && eventRelevantValue(event, true) == 1470);
      } else {
        ++rightTailEnds;
        CHECK(event.timestampMs == 4600 && eventRelevantValue(event, false) == 1460);
      }
    }
  }
  CHECK(leftTailEnds == 1 && rightTailEnds == 1);
  // 상대편의 후속 전압은 먼저 끝난 미러의 안정화시간에도 포함하지 않는다.
  g_testEndedMs = clockMs;
  sortEventsByTime();
  const TailResult leftTail = calculateTail(g_leftAxis, true);
  CHECK(leftTail.stopTailMs == CALIBRATION_STOP_TAIL_MS);
  CHECK(!leftTail.observationComplete);
  calibrationMonitorService();
  CHECK(Serial.output.find("FINAL_MV\t1470\t1460") != std::string::npos);
  CHECK(Serial.output.find("RESIDUAL_MV\t-30\t-40") != std::string::npos);
}

void testMaximumDurationBuffer() {
  reset(TestKind::Down);
  const uint32_t lastStop = 1000 + CONTROL_MAX_ACTIVE_TIME_MS;
  uint32_t nextTx = 1000 + MIRROR_TX_SLOT_INTERVAL_MS;
  unsigned txCount = 0;
  for (uint32_t time = 1005;
       time <= lastStop + CALIBRATION_STOP_TAIL_MS;
       time += CALIBRATION_SERVICE_PERIOD_MS) {
    if (time >= nextTx && time < lastStop) {
      appendEventLocked(EventType::Tx, time,
                        txCount++ % 2 ? EventSide::Right : EventSide::Left);
      nextTx += MIRROR_TX_SLOT_INTERVAL_MS;
    }
    sample(time < lastStop ? 1600 : 1500,
           time < lastStop ? 1600 : 1500, time);
  }
  CHECK(g_state == MonitorState::Finishing);
  CHECK(g_finishReason == FinishReason::Complete && !g_eventOverflow);
  calibrationMonitorService();
  CHECK(g_eventCount <= CALIBRATION_DIRECTIONAL_EVENT_BUDGET);
  CHECK(g_eventCount < CALIBRATION_EVENT_CAPACITY);
  std::cout << "Buffer: " << g_eventCount << '/' << CALIBRATION_EVENT_CAPACITY
            << " events, " << sizeof(g_events) << " bytes\n";
}
}  // namespace

uint32_t millis() { return clockMs; }
void mirrorSensorsService() {}
MirrorSensorSnapshot mirrorSensorsGetSnapshot() { return sensorInput; }
bool mirrorSensorsSetMode(MirrorSensorMode mode) {
  sensorInput.mode = mode;
  return true;
}
esp_err_t mirrorSendMoveCommand(MirrorMoveCommand, TickType_t) { return ESP_OK; }

int main() {
  try {
    for (TestKind direction : {TestKind::Down, TestKind::Up,
                               TestKind::Left, TestKind::Right}) {
      testFirstSampleAndLatch(direction);
      testSkippedTarget(direction);
    }
    testFreshnessAndErrors();
    testIndependentTailWindows();
    testMaximumDurationBuffer();
    std::cout << "PASS: calibration first-sample STOP, all directions, overshoot, "
                 "independent 1500ms tails/final values, buffer capacity, "
                 "invalid samples, abort and timeout\n";
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
