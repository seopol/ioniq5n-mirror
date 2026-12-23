#include "../storage/fault_log.h"
#include "mirror_control.h"

#include "lead_stop_learning.h"

#include <driver/twai.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "../web/ap_ota.h"
#include "../communication/can_bus.h"
#include "../system/debug_log.h"
#include "mirror_can_commands.h"
#include "../mirror_config.h"
#include "mirror_direction.h"
#include "../storage/mirror_tuning.h"
#include "../storage/mirror_position_storage.h"
#include "../sensors/mirror_sensors.h"
#include "../calibration/auto_tune_hooks.h"
#include <esp_timer.h>

MirrorTargetProfile g_mirrorTargetProfile{
    false, 0, 0, 0, 0, 0, 0, 0, 0,
};

namespace {

portMUX_TYPE g_mirrorControlMux = portMUX_INITIALIZER_UNLOCKED;
hw_timer_t *g_mirrorHardwareTimer = nullptr;
TaskHandle_t g_mirrorTxTaskHandle = nullptr;
TaskHandle_t g_mirrorControlTaskHandle = nullptr;

struct SharedControlState {
  bool automationEnabled = false;
  bool timerRunning = false;
  MirrorRequestedPose requestedPose = MirrorRequestedPose::None;
  MirrorControlStage stage = MirrorControlStage::Idle;

  bool leftFrameEnabled = false;
  bool rightFrameEnabled = false;
  MirrorMoveCommand leftCommand = MirrorMoveCommand::LeftMirrorUp;
  MirrorMoveCommand rightCommand = MirrorMoveCommand::RightMirrorUp;

  bool sideCorrection[2]{};
  uint32_t sideCorrectionTxMs[2]{};
  bool correctionMode = false;
  bool correctionInFlight = false;
  bool autoTunePair = false;
  bool nextAutoTuneLeft = true;
  uint8_t leftFramesRemaining = 0;
  uint8_t rightFramesRemaining = 0;
  uint32_t correctionFailures = 0;
  uint8_t failedSide = 0, failedCommand = 0;
  esp_err_t failedTxResult = ESP_OK;
  uint32_t lastCorrectionTxMs = 0;
  uint32_t timerGeneration = 0;
  uint32_t busEpoch = 0;
  uint32_t trackingFrames[2]{};
  uint32_t sampleAtTx[2]{};
  uint32_t sentFrameCount = 0;
  bool movementTxSucceeded = false;
  uint32_t skippedSlotCount = 0;
  uint32_t droppedFrameCount = 0;
};

SharedControlState g_controlState{};
MirrorPositionMemory g_profileMemories[MIRROR_PROFILE_COUNT]{};
// Normal 대기/R 프로필 선택에서 바뀐다. 수동 조정과 Normal 복귀 중에는 고정한다.
MirrorProfileId g_activeProfile = MirrorProfileId::Profile1;

MirrorPositionMemory &positionMemory() {
  return g_profileMemories[static_cast<uint8_t>(g_activeProfile)];
}

MirrorProfileId profileFromSwitch(uint8_t position) {
  if (position == MIRROR_SWITCH_DRIVER_AUTO)
    return MirrorProfileId::Profile1;
  if (position == MIRROR_SWITCH_PASSENGER)
    return MirrorProfileId::Profile2;
  return MirrorProfileId::None;
}

struct AxisProgress {
  MirrorControlStage stage = MirrorControlStage::VerticalMove;
  int64_t settleAfterUs = 0;
  bool correcting = false;
  uint32_t observedTx = 0;
  uint16_t minMv = 0, maxMv = 0;
  uint8_t unchangedFrames = 0;
  bool limitReached = false;
  bool movementLimited = false;
  bool initialized = false;
  bool initialTrackingSkipped = false;
  bool increasing = false;
  bool learningEligible = false;
  bool done = false;
  bool sendEnabled = false;
  uint32_t lastSampleCount = UINT32_MAX;
  MirrorMoveCommand command = MirrorMoveCommand::LeftMirrorUp;
};

struct StageTargets {
  uint16_t leftVerticalMv;
  uint16_t leftHorizontalMv;
  uint16_t rightVerticalMv;
  uint16_t rightHorizontalMv;
};

// 두 전압값 사이의 절대 차이를 mV 단위로 계산한다.
// unsigned 정수끼리 바로 빼서 값이 언더플로되는 것을 막기 위해 큰 값을 먼저 찾는다.
// 목표 도달 판정과 안정화 후 재보정 판정에서 공통으로 사용한다.
uint16_t voltageDifference(uint16_t first, uint16_t second) {
  return first >= second ? static_cast<uint16_t>(first - second)
                         : static_cast<uint16_t>(second - first);
}

// NVS 위치 세트를 기존 상하/횡방향 제어기가 사용하는 목표 구조로 변환한다.
// 저장 구조는 H,V 순서이고 제어 구조는 V,H 이름을 사용하므로 명시적으로 옮긴다.
StageTargets targetsFromPosition(const MirrorPositionSet &position) {
  StageTargets targets{};
  targets.leftVerticalMv = position.leftVerticalMv;
  targets.leftHorizontalMv = position.leftHorizontalMv;
  targets.rightVerticalMv = position.rightVerticalMv;
  targets.rightHorizontalMv = position.rightHorizontalMv;
  return targets;
}

// 최신 센서 스냅샷의 네 위치값을 NVS 저장 단위로 복사한다.
MirrorPositionSet positionFromSensors(const MirrorSensorSnapshot &sensors) {
  MirrorPositionSet position{};
  position.leftHorizontalMv = sensors.leftHorizontalPositionSensorMv;
  position.leftVerticalMv = sensors.leftVerticalPositionSensorMv;
  position.rightHorizontalMv = sensors.rightHorizontalPositionSensorMv;
  position.rightVerticalMv = sensors.rightVerticalPositionSensorMv;
  return position;
}

// 네 센서가 모두 최신 유효값을 갖고 있는지 확인한다.
// 사용자 목표는 네 축을 한 세트로 저장하므로 하나라도 무효이면 저장하지 않는다.
bool allPositionSensorsValid(const MirrorSensorSnapshot &sensors) {
  return sensors.leftHorizontalValid && sensors.leftVerticalValid && sensors.rightHorizontalValid &&
         sensors.rightVerticalValid;
}

// 최초 추종을 생략할 수 있는 정확한 네 축 목표 일치 여부다.
bool positionAtTarget(const MirrorPositionSet &current, const MirrorPositionSet &target) {
  return current.leftHorizontalMv == target.leftHorizontalMv &&
         current.leftVerticalMv == target.leftVerticalMv &&
         current.rightHorizontalMv == target.rightHorizontalMv &&
         current.rightVerticalMv == target.rightVerticalMv;
}

// NVS에서 읽은 normal/reverse 위치를 기존 공개 프로필 변수에도 반영한다.
// 기존 코드와 설정 화면에서 같은 변수명을 계속 사용할 수 있도록 유지하는 호환 계층이다.
void syncPublicTargetProfile() {
  g_mirrorTargetProfile = MirrorTargetProfile{};
  if (positionMemory().normalValid) {
    g_mirrorTargetProfile.leftUpVerticalMv = positionMemory().normal.leftVerticalMv;
    g_mirrorTargetProfile.leftUpHorizontalMv = positionMemory().normal.leftHorizontalMv;
    g_mirrorTargetProfile.rightUpVerticalMv = positionMemory().normal.rightVerticalMv;
    g_mirrorTargetProfile.rightUpHorizontalMv = positionMemory().normal.rightHorizontalMv;
  }
  if (positionMemory().reverseValid) {
    g_mirrorTargetProfile.leftDownVerticalMv = positionMemory().reverse.leftVerticalMv;
    g_mirrorTargetProfile.leftDownHorizontalMv = positionMemory().reverse.leftHorizontalMv;
    g_mirrorTargetProfile.rightDownVerticalMv = positionMemory().reverse.rightVerticalMv;
    g_mirrorTargetProfile.rightDownHorizontalMv = positionMemory().reverse.rightHorizontalMv;
  }
  g_mirrorTargetProfile.configured = positionMemory().normalValid && positionMemory().reverseValid;
}

// 상하 센서의 현재값과 목표값을 비교해 이번에 보낼 상/하 명령을 선택한다.
// leftMirror=true이면 운전석 명령, false이면 조수석 명령을 반환한다.
// 미러별 명령/전압 방향은 mirror_config.h의 설정을 공통 함수로 적용한다.
MirrorMoveCommand verticalCommand(bool leftMirror, uint16_t currentMv, uint16_t targetMv) {
  return mirrorCommandForVoltageDirection(leftMirror, true, currentMv < targetMv);
}

// 횡방향 센서값과 목표값을 비교해 좌/우 명령을 선택한다.
// 수직과 동일하게 미러별 실제 전압 방향을 적용한다.
// 이 함수는 명령 방향만 고르며 실제 CAN 송신은 고우선순위 송신 태스크가 담당한다.
MirrorMoveCommand horizontalCommand(bool leftMirror, uint16_t currentMv, uint16_t targetMv) {
  return mirrorCommandForVoltageDirection(leftMirror, false, currentMv < targetMv);
}

// 한 축의 진행상태를 새 제어 단계에서 사용할 초기상태로 되돌린다.
// lastSampleCount를 UINT32_MAX로 설정해 다음 센서값을 반드시 새로운 샘플로 처리한다.
// 상하 단계 시작, 횡방향 단계 시작, 안정화 후 재보정 시작 때 호출한다.
void resetAxisProgress(AxisProgress &progress) {
  progress = AxisProgress{};
}

int64_t leadStopThreshold(uint16_t target, bool increasing, const LeadStopOffset &advance,
                          int32_t learnedMv = 0) {
  const int64_t effective =
      static_cast<int64_t>(increasing ? advance.increasingMv : advance.decreasingMv) + learnedMv;
  return static_cast<int64_t>(target) + (increasing ? -effective : effective);
}

// 첫 새 유효 샘플로 이동 방향과 명령을 고정한다. 선행 정지 기준 도달/통과 시
// 송신을 차단하고 완료를 래치한다. 정지 후 추가 추종은 하지 않는다.
void updateAxisProgress(AxisProgress &progress, bool sensorValid, uint32_t sampleCount,
                        uint16_t currentMv, uint16_t targetMv, MirrorMoveCommand command) {
  if (progress.limitReached)
    return;
  const bool left =
      command == MirrorMoveCommand::LeftMirrorUp || command == MirrorMoveCommand::LeftMirrorDown ||
      command == MirrorMoveCommand::LeftMirrorLeft || command == MirrorMoveCommand::LeftMirrorRight;
  const unsigned side = left ? 0 : 1;
  portENTER_CRITICAL(&g_mirrorControlMux);
  const uint32_t frames = g_controlState.trackingFrames[side];
  const uint32_t sampleAtTx = g_controlState.sampleAtTx[side];
  portEXIT_CRITICAL(&g_mirrorControlMux);
  if (!sensorValid) {
    progress.done = false;
    progress.sendEnabled = false;
    progress.unchangedFrames = 0;
    progress.observedTx = frames;
    progress.lastSampleCount = sampleCount;
    progress.minMv = UINT16_MAX;
    return;
  }

  if (sampleCount == progress.lastSampleCount)
    return;
  if (!progress.initialized || progress.minMv == UINT16_MAX || frames - progress.observedTx > 1) {
    progress.minMv = progress.maxMv = currentMv;
    progress.unchangedFrames = 0;
    progress.observedTx = frames;
  } else {
    if (currentMv < progress.minMv)
      progress.minMv = currentMv;
    if (currentMv > progress.maxMv)
      progress.maxMv = currentMv;
    if (progress.maxMv - progress.minMv >= AXIS_LIMIT_CHANGE_MV) {
      progress.minMv = progress.maxMv = currentMv;
      progress.unchangedFrames = 0;
      progress.observedTx = frames;
    } else if (!progress.done && frames != progress.observedTx &&
               static_cast<int32_t>(sampleCount - sampleAtTx) > 0) {
      progress.observedTx = frames;
      if (++progress.unchangedFrames == AXIS_LIMIT_FRAMES) {
        progress.limitReached = progress.done = true;
        progress.sendEnabled = progress.learningEligible = false;
        return;
      }
    }
  }
  progress.lastSampleCount = sampleCount;

  if (progress.initialTrackingSkipped) {
    progress.done = true;
    progress.sendEnabled = false;
    return;
  }
  if (progress.done)
    return;
  if (!progress.initialized) {
    progress.initialized = true;
    // 선행 정지량과 학습 보정값을 적용하기 전에 축마다 한 번만 판정한다.
    if (voltageDifference(currentMv, targetMv) <= mirrorTuning().initialSkipMv) {
      progress.initialTrackingSkipped = true;
      progress.done = true;
      progress.sendEnabled = false;
      progress.learningEligible = false;
      return;
    }
    progress.increasing = targetMv > currentMv;
    progress.learningEligible = targetMv != currentMv;
    // 음수 보정으로 정지 기준이 원래 목표 너머여도 최초 방향을 유지한다.
    // 방향 재판정은 최초 추종이 끝난 뒤 단발 보정 단계에서만 수행한다.
    progress.command = command;
  }
  const bool vertical =
      command == MirrorMoveCommand::LeftMirrorUp || command == MirrorMoveCommand::LeftMirrorDown ||
      command == MirrorMoveCommand::RightMirrorUp || command == MirrorMoveCommand::RightMirrorDown;
  const auto &advance = mirrorTuning().leadStop[left ? 0 : 1][vertical ? 1 : 0];
  const int64_t stopMv =
      leadStopThreshold(targetMv, progress.increasing, advance,
                        leadStopLearningAdjustment(left, vertical, progress.increasing));
  if (progress.increasing ? currentMv >= stopMv : currentMv <= stopMv) {
    progress.done = true;
    progress.sendEnabled = false;
    return;
  }
  progress.sendEnabled = true;
}

// 레버값으로 판단한 자동화 활성 여부를 공유 상태에 안전하게 기록한다.
// 제어 태스크가 쓰고 loop()의 디버그 상태 조회 함수가 읽으므로 portMUX로 보호한다.
void publishAutomationEnabled(bool enabled) {
  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.automationEnabled = enabled;
  portEXIT_CRITICAL(&g_mirrorControlMux);
}

// 안정화 대기처럼 CAN 프레임을 보내면 안 되는 단계로 상태를 전환한다.
// 하드웨어 타이머는 계속 동작하지만 좌우 송신 허용값을 모두 false로 만들어
// 기존 140ms 슬롯의 위상을 바꾸지 않은 채 빈 슬롯으로 통과시킨다.
void publishNoFrameStage(MirrorControlStage stage) {
  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.stage = stage;
  g_controlState.leftFrameEnabled = false;
  g_controlState.rightFrameEnabled = false;
  portEXIT_CRITICAL(&g_mirrorControlMux);
}

// 미러 제어 타이머가 정지 상태일 때만 카운터를 0으로 초기화하고 시작한다.
// 이미 동작 중이면 아무것도 하지 않으므로 기어가 R에서 D/P/N으로 바뀌어도
// 타이머를 재시작하지 않고 기존 좌우 교대 위상을 그대로 유지할 수 있다.
void startTimerIfStopped() {
  bool startTimer = false;
  portENTER_CRITICAL(&g_mirrorControlMux);
  if (!g_controlState.timerRunning) {
    g_controlState.timerRunning = true;
    g_controlState.timerGeneration++;
    startTimer = true;
  }
  portEXIT_CRITICAL(&g_mirrorControlMux);

  if (startTimer && g_mirrorHardwareTimer) {
    timerWrite(g_mirrorHardwareTimer, 0);
    timerAlarmEnable(g_mirrorHardwareTimer);
  }
}

// 모든 미러 프레임 송신을 차단하고 하드웨어 타이머 알람을 정지한다.
// 자동화 비활성, 알 수 없는 기어, 전체 목표 완료, 시간초과 오류에서 사용한다.
// 먼저 공유 상태의 송신 허용값을 false로 내리므로 정지와 동시에 남은 알림이
// 송신 태스크에 도착하더라도 새로운 미러 프레임은 만들어지지 않는다.
void stopTimerAndSetStage(MirrorControlStage stage) {
  bool stopTimer = false;
  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.stage = stage;
  g_controlState.requestedPose = MirrorRequestedPose::None;
  g_controlState.leftFrameEnabled = false;
  g_controlState.rightFrameEnabled = false;
  if (g_controlState.timerRunning) {
    g_controlState.timerRunning = false;
    stopTimer = true;
  }
  portEXIT_CRITICAL(&g_mirrorControlMux);

  if (stopTimer && g_mirrorHardwareTimer) {
    timerAlarmDisable(g_mirrorHardwareTimer);
  }
}

// 새로운 하향 또는 상향 복원 동작을 상하 조절 단계부터 시작한다.
// 좌우 미러의 목표 도달 기록을 초기화하고 requestedPose와 stage를 게시한다.
// 타이머가 이미 실행 중이면 유지하고, 정지 중일 때만 새 송신 시퀀스를 시작한다.
void beginMovement(MirrorRequestedPose pose, AxisProgress &left, AxisProgress &right,
                   LeadStopLearningBatch &learningBatch) {
  learningBatch = LeadStopLearningBatch{};
  const auto bus = canBusGetSnapshot().recovery;
  portENTER_CRITICAL(&g_mirrorControlMux);
  learningBatch.initialDroppedFrames = g_controlState.droppedFrameCount;
  g_controlState.movementTxSucceeded = false;
  g_controlState.busEpoch = bus.epoch;
  g_controlState.correctionFailures = 0;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  resetAxisProgress(left);
  resetAxisProgress(right);

  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.correctionMode = false;
  g_controlState.autoTunePair = false;
  g_controlState.leftFramesRemaining = 0;
  g_controlState.rightFramesRemaining = 0;
  g_controlState.sideCorrection[0] = g_controlState.sideCorrection[1] = false;
  ++g_controlState.timerGeneration;
  g_controlState.trackingFrames[0] = g_controlState.trackingFrames[1] = 0;
  g_controlState.requestedPose = pose;
  g_controlState.stage = MirrorControlStage::VerticalMove;
  g_controlState.leftFrameEnabled = false;
  g_controlState.rightFrameEnabled = false;
  portEXIT_CRITICAL(&g_mirrorControlMux);

  // 이미 하향/복원 동작 중 기어가 바뀐 경우 타이머를 재시작하지 않는다.
  // 따라서 기존 슬롯 위상과 운전석/보조석 교대 순서가 그대로 유지된다.
  startTimerIfStopped();
}

// 140ms 하드웨어 타이머 인터럽트 서비스 루틴(ISR)이다.
// ISR 안에서는 TWAI 드라이버나 로그처럼 시간이 걸리는 기능을 호출하지 않는다.
// 고우선순위 mirrorTxTask에 알림 한 개만 전달하고 즉시 종료하며, 필요할 때만
// portYIELD_FROM_ISR로 송신 태스크가 바로 실행될 기회를 준다.
void IRAM_ATTR onMirrorHardwareTimer() {
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  if (g_mirrorTxTaskHandle) {
    vTaskNotifyGiveFromISR(g_mirrorTxTaskHandle, &higherPriorityTaskWoken);
  }
  if (higherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

// 하드웨어 타이머 알림을 받아 실제 미러 CAN 프레임을 전송하는 전용 태스크다.
// 운전석부터 좌우에 한 슬롯씩 교대로 배정한다. 기본 65ms 슬롯에서 미러별 주기는 130ms다.
//
// 태스크 지연으로 타이머 알림이 여러 개 쌓이면 그 수만큼 연속 송신하지 않고
// 지나간 슬롯을 폐기한 뒤 가장 최근 슬롯만 한 번 처리한다. 이 규칙과 TWAI의
// 1개 송신 큐 제한이 CAN 버스에 프레임이 몰려 나가는 것을 방지한다.
// 현재 타이머 슬롯 하나를 처리한다. TX 태스크와 호스트 모의시험에서 이 코드를 공유한다.
void transmitMirrorSlot(const SharedControlState &state, bool leftSlot) {
  if (!autoTuneControlService()) {
    const auto bus = canBusGetSnapshot().recovery;
    if (bus.offline || bus.epoch != state.busEpoch)
      return; // The control task must inspect fresh positions after any outage.
    const auto feedback = mirrorSensorsGetSnapshot();
    if (leftSlot ? !feedback.leftHorizontalValid || !feedback.leftVerticalValid
                 : !feedback.rightHorizontalValid || !feedback.rightVerticalValid)
      return;
  }
  portENTER_CRITICAL(&g_mirrorControlMux);
  const bool currentEnabled =
      leftSlot ? g_controlState.leftFrameEnabled : g_controlState.rightFrameEnabled;
  const unsigned txSide = leftSlot ? 0 : 1;
  const bool correction = state.sideCorrection[txSide];
  bool permitted = !g_controlState.correctionFailures &&
                   correction == g_controlState.sideCorrection[txSide] &&
                   (leftSlot ? state.leftCommand == g_controlState.leftCommand
                             : state.rightCommand == g_controlState.rightCommand) &&
                   g_controlState.timerRunning && currentEnabled &&
                   g_controlState.stage == state.stage &&
                   g_controlState.timerGeneration == state.timerGeneration;
  if (permitted && state.autoTunePair)
    permitted = g_controlState.autoTunePair && leftSlot == g_controlState.nextAutoTuneLeft;
  if (permitted && correction) {
    uint8_t &remaining =
        leftSlot ? g_controlState.leftFramesRemaining : g_controlState.rightFramesRemaining;
    permitted = remaining > 0;
    if (permitted) {
      g_controlState.correctionInFlight = true;
      --remaining;
      if (!remaining) {
        if (leftSlot)
          g_controlState.leftFrameEnabled = false;
        else
          g_controlState.rightFrameEnabled = false;
      }
    }
  }
  portEXIT_CRITICAL(&g_mirrorControlMux);
  if (!permitted)
    return;
  const MirrorMoveCommand command = leftSlot ? state.leftCommand : state.rightCommand;
  const esp_err_t result = mirrorSendMoveCommand(command, 0);
  if (autoTuneTxSink())
    autoTuneTxSink()(command, result, esp_timer_get_time());
  const uint32_t transmittedMs = millis();

  const auto afterTx = mirrorSensorsGetSnapshot();
  portENTER_CRITICAL(&g_mirrorControlMux);
  const bool sameMove = state.timerGeneration == g_controlState.timerGeneration;
  if (correction) {
    g_controlState.correctionInFlight = false;
    if (state.timerGeneration == g_controlState.timerGeneration)
      g_controlState.sideCorrectionTxMs[txSide] = g_controlState.lastCorrectionTxMs = transmittedMs;
  }
  if (result == ESP_OK) {
    g_controlState.sentFrameCount++;
    if (sameMove)
      g_controlState.movementTxSucceeded = true;
    if (sameMove && state.autoTunePair)
      g_controlState.nextAutoTuneLeft = !leftSlot;
    if (!correction && sameMove) {
      const unsigned side = leftSlot ? 0 : 1;
      ++g_controlState.trackingFrames[side];
      g_controlState.sampleAtTx[side] =
          leftSlot ? afterTx.leftSampleCount : afterTx.rightPacketCount;
    }
  } else {
    // TX 큐가 밀렸거나 BUS-OFF이면 해당 슬롯을 버리고 다음 슬롯을 기다린다.
    g_controlState.droppedFrameCount++;
    if (correction && sameMove) {
      if (!g_controlState.correctionFailures) {
        g_controlState.failedSide = leftSlot ? 1 : 2;
        g_controlState.failedCommand = static_cast<uint8_t>(command);
        g_controlState.failedTxResult = result;
      }
      ++g_controlState.correctionFailures;
    }
  }
  portEXIT_CRITICAL(&g_mirrorControlMux);
}

void mirrorTxTask(void *parameter) {
  (void)parameter;
  uint32_t localTimerGeneration = UINT32_MAX;
  uint32_t slotNumber = 0;

  for (;;) {
    const uint32_t elapsedSlots = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    SharedControlState state{};
    portENTER_CRITICAL(&g_mirrorControlMux);
    state = g_controlState;
    portEXIT_CRITICAL(&g_mirrorControlMux);

    if (state.timerGeneration != localTimerGeneration) {
      localTimerGeneration = state.timerGeneration;
      slotNumber = 0;
    }

    // 태스크가 지연되어 알림이 여러 개 누적되어도 프레임을 연속 송신하지 않는다.
    // 지나간 슬롯은 버리고 가장 최근 슬롯 한 개만 처리한다.
    slotNumber += elapsedSlots;
    if (elapsedSlots > 1) {
      portENTER_CRITICAL(&g_mirrorControlMux);
      g_controlState.skippedSlotCount += elapsedSlots - 1U;
      portEXIT_CRITICAL(&g_mirrorControlMux);
    }

    if (!state.timerRunning || slotNumber == 0) {
      continue;
    }

    const bool leftSlot =
        state.autoTunePair ? state.nextAutoTuneLeft : ((slotNumber - 1U) & 1U) == 0;
    const bool frameEnabled = leftSlot ? state.leftFrameEnabled : state.rightFrameEnabled;
    if (!frameEnabled) {
      // 먼저 목표에 도달한 미러의 슬롯은 다른 미러가 대신 사용하지 않는다.
      continue;
    }

    transmitMirrorSlot(state, leftSlot);
  }
}

// 고정 단발 보정의 경계값은 100 -> 0, 200 -> 1, >200 -> 2이다.
uint8_t correctionFrames(uint16_t current, uint16_t target) {
  const auto error = voltageDifference(current, target);
  return error > mirrorTuning().twoFrameMv ? 2 : error > mirrorTuning().noCorrectionMv ? 1 : 0;
}

// 반대쪽 미러가 교대 슬롯에서 독립적으로 동작하는 동안 이쪽 미러를 진행한다.
bool advanceMirror(bool left, AxisProgress &axis, const MirrorSensorSnapshot &s,
                   const StageTargets &targets, LeadStopLearningBatch &learning) {
  using Stage = MirrorControlStage;
  if (axis.stage == Stage::Complete)
    return true;
  const bool vertical = axis.stage == Stage::VerticalMove || axis.stage == Stage::VerticalSettle;
  const bool moving = axis.stage == Stage::VerticalMove || axis.stage == Stage::HorizontalMove;
  const uint16_t current =
      left ? (vertical ? s.leftVerticalPositionSensorMv : s.leftHorizontalPositionSensorMv)
           : (vertical ? s.rightVerticalPositionSensorMv : s.rightHorizontalPositionSensorMv);
  const uint16_t target = left ? (vertical ? targets.leftVerticalMv : targets.leftHorizontalMv)
                               : (vertical ? targets.rightVerticalMv : targets.rightHorizontalMv);
  const auto command =
      vertical ? verticalCommand(left, current, target) : horizontalCommand(left, current, target);
  const unsigned side = left ? 0 : 1;
  auto &enabled = left ? g_controlState.leftFrameEnabled : g_controlState.rightFrameEnabled;
  auto &txCommand = left ? g_controlState.leftCommand : g_controlState.rightCommand;
  auto &remaining = left ? g_controlState.leftFramesRemaining : g_controlState.rightFramesRemaining;
  if (moving) {
    const bool valid = left ? (vertical ? s.leftVerticalValid : s.leftHorizontalValid)
                            : (vertical ? s.rightVerticalValid : s.rightHorizontalValid);
    updateAxisProgress(axis, valid, left ? s.leftSampleCount : s.rightPacketCount, current, target,
                       command);
    portENTER_CRITICAL(&g_mirrorControlMux);
    txCommand = axis.command;
    enabled = axis.sendEnabled && !axis.done;
    g_controlState.sideCorrection[side] = false;
    portEXIT_CRITICAL(&g_mirrorControlMux);
    if (axis.done) {
      axis.stage = vertical ? Stage::VerticalSettle : Stage::HorizontalSettle;
      axis.settleAfterUs = esp_timer_get_time() + mirrorTuning().initialSettleMs * 1000LL;
    }
    return true;
  }
  if (esp_timer_get_time() < axis.settleAfterUs)
    return true;
  if (!allPositionSensorsValid(s))
    return false;
  if (!axis.correcting) {
    if ((left ? s.leftActiveSampleUs : s.rightActiveSampleUs) < axis.settleAfterUs)
      return true;
    if (axis.learningEligible)
      leadStopLearningObserve(learning, left, vertical, axis.increasing, current, target);
    portENTER_CRITICAL(&g_mirrorControlMux);
    remaining = axis.limitReached ? 0 : correctionFrames(current, target);
    enabled = remaining != 0;
    txCommand = command;
    g_controlState.sideCorrection[side] = true;
    g_controlState.sideCorrectionTxMs[side] = 0;
    portEXIT_CRITICAL(&g_mirrorControlMux);
    axis.correcting = true;
    return true;
  }
  portENTER_CRITICAL(&g_mirrorControlMux);
  const uint32_t last = g_controlState.sideCorrectionTxMs[side];
  const bool done = !remaining && !g_controlState.correctionInFlight &&
                    !g_controlState.correctionFailures &&
                    (!last || millis() - last >= mirrorTuning().correctionSettleMs);
  if (done)
    g_controlState.sideCorrection[side] = false;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  if (done) {
    const bool limited = axis.movementLimited || axis.limitReached;
    resetAxisProgress(axis);
    axis.movementLimited = limited;
    axis.stage = vertical ? Stage::HorizontalMove : Stage::Complete;
  }
  return true;
}

enum class ControlOperation : uint8_t {
  None = 0,
  ReverseMove,  // 저장된 reverse 위치로 자동 하향
  NormalReturn, // 사용자 저장 Normal로 복귀
  NormalMove,   // 부팅/프로필 전환: 사용자 목표는 유지하고 Normal 추종
};

enum class ControlFaultCause : uint8_t {
  Other = 0,
  RightCommunication,
};

enum class ApTriggerTarget : uint8_t {
  None = 0,
  Driver,
  Passenger,
};

struct ApTriggerState {
  bool initialized = false;
  bool endpointKnown = false;
  bool windowActive = false;
  uint8_t currentRawPosition = 0;
  uint8_t lastEndpoint = 0;
  uint8_t validPositionCount = 0;
  uint32_t windowStartedMs = 0;
};

struct NormalManualAdjustmentState {
  bool active = false;
  MirrorProfileId profile = MirrorProfileId::None;
  uint32_t lastInputMs = 0;
};

struct ProfileSelectionGuard {
  // 조정 종료 당시 레버 위치의 반복 CAN 프레임을 프로필 변경으로 소급 적용하지
  // 않는다. 종료 후 실제로 다른 위치가 수신되면 다시 프로필 판정을 허용한다.
  bool profileSwitchRearmRequired = false;
  uint8_t switchPositionAtExit = 0;
};

bool isManualDirectionCommand(uint8_t value) {
  switch (value) {
    case MIRROR_COMMAND_LEFT_UP:
    case MIRROR_COMMAND_LEFT_DOWN:
    case MIRROR_COMMAND_LEFT_LEFT:
    case MIRROR_COMMAND_LEFT_RIGHT:
    case MIRROR_COMMAND_RIGHT_UP:
    case MIRROR_COMMAND_RIGHT_DOWN:
    case MIRROR_COMMAND_RIGHT_LEFT:
    case MIRROR_COMMAND_RIGHT_RIGHT:
      return true;
    default:
      return false;
  }
}

bool isApTriggerEndpoint(uint8_t switchPosition) {
  return switchPosition == MIRROR_SWITCH_DRIVER_AUTO || switchPosition == MIRROR_SWITCH_PASSENGER;
}

struct RecoveryApGesture {
  uint8_t lastEndpoint = 0;
  uint8_t toggles = 0;
  uint32_t startedMs = 0;

  bool update(bool eligible, uint8_t position, uint32_t nowMs) {
    if (!eligible) {
      *this = {};
      return false;
    }
    if (toggles && nowMs - startedMs >= AP_TRIGGER_WINDOW_MS)
      toggles = 0;
    if (!isApTriggerEndpoint(position) || position == lastEndpoint)
      return false;
    const bool hasPreviousEndpoint = isApTriggerEndpoint(lastEndpoint);
    lastEndpoint = position;
    if (!hasPreviousEndpoint)
      return false;
    if (!toggles)
      startedMs = nowMs;
    return ++toggles >= AP_RECOVERY_TOGGLE_COUNT;
  }
};

void resetApTriggerState(ApTriggerState &state, bool switchValid, uint8_t switchPosition) {
  state = ApTriggerState{};
  if (!switchValid) {
    return;
  }
  state.initialized = true;
  state.currentRawPosition = switchPosition;
  if (isApTriggerEndpoint(switchPosition)) {
    state.endpointKnown = true;
    state.lastEndpoint = switchPosition;
  }
}

// P 상태에서만 8초 조작 창을 관리한다. 같은 CAN 값의 반복 수신과 이동 중
// 중립은 세지 않으며, 창이 끝나는 순간 실제 레버가 중립이면 요청을 취소한다.
ApTriggerTarget serviceApTrigger(ApTriggerState &state, bool gearIsPark, bool switchValid,
                                 bool newSwitchFrame, uint8_t switchPosition, uint32_t nowMs) {
  if (!gearIsPark) {
    resetApTriggerState(state, switchValid, switchPosition);
    return ApTriggerTarget::None;
  }

  if (!state.initialized) {
    resetApTriggerState(state, switchValid, switchPosition);
    return ApTriggerTarget::None;
  }

  if (newSwitchFrame) {
    state.currentRawPosition = switchPosition;

    // 최초 상태와 좌우 이동 중의 중립은 모두 카운트하지 않는다. 최초 끝 위치는
    // 중립을 통과해도 보존하며, 판정 시 currentRawPosition이 중립이면 취소한다.
    if (isApTriggerEndpoint(switchPosition)) {
      if (!state.windowActive) {
        if (state.endpointKnown && switchPosition == state.lastEndpoint) {
          return ApTriggerTarget::None;
        }
        state.windowActive = true;
        state.windowStartedMs = nowMs;
        if (state.endpointKnown) {
          // 기존 고정 끝 위치와 첫 반대쪽 위치를 모두 유효 카운트에 포함한다.
          state.validPositionCount = 2;
        } else {
          state.validPositionCount = 1;
        }
        state.endpointKnown = true;
        state.lastEndpoint = switchPosition;
      } else if (switchPosition != state.lastEndpoint) {
        if (state.validPositionCount < UINT8_MAX) {
          state.validPositionCount++;
        }
        state.lastEndpoint = switchPosition;
      }
    }
  }

  if (!state.windowActive || nowMs - state.windowStartedMs < AP_TRIGGER_WINDOW_MS) {
    return ApTriggerTarget::None;
  }

  ApTriggerTarget target = ApTriggerTarget::None;
  if (state.validPositionCount >= AP_TRIGGER_VALID_POSITION_COUNT) {
    if (state.currentRawPosition == MIRROR_SWITCH_DRIVER_AUTO) {
      target = ApTriggerTarget::Driver;
    } else if (state.currentRawPosition == MIRROR_SWITCH_PASSENGER) {
      target = ApTriggerTarget::Passenger;
    }
  }

  resetApTriggerState(state, switchValid, state.currentRawPosition);
  return target;
}

// 명시적 사용자 조정 완료 시 네 축 전체를 정확히 저장한다.
bool saveUserNormalPosition(const MirrorPositionSet &current) {
  if (!mirrorPositionStorageSaveNormal(g_activeProfile, current)) {
    LOG_LN("normal position save failed");
    return false;
  }
  positionMemory().normal = current;
  positionMemory().normalValid = true;
  syncPublicTargetProfile();
  LOG("normal position saved: LH=%u LV=%u RH=%u RV=%u", current.leftHorizontalMv,
      current.leftVerticalMv, current.rightHorizontalMv, current.rightVerticalMv);
  return true;
}

// 확인된 R 수동 조정의 네 축을 저장한다.
bool saveUserReversePosition(const MirrorPositionSet &current) {
  if (!mirrorPositionStorageSaveReverse(g_activeProfile, current)) {
    LOG_LN("reverse position save failed");
    return false;
  }
  positionMemory().reverse = current;
  positionMemory().reverseValid = true;
  syncPublicTargetProfile();
  LOG("reverse position saved: LH=%u LV=%u RH=%u RV=%u", current.leftHorizontalMv,
      current.leftVerticalMv, current.rightHorizontalMv, current.rightVerticalMv);
  return true;
}

// 수신한 기어 바이트를 미러가 가야 할 위치로 변환한다.
// R(0x07)은 하향, P(0x00)/D(0x05)/N(0x06)은 상향 복원이다.
// 아직 기어를 받지 않았거나 정의되지 않은 값이면 None을 반환해 송신을 막는다.
MirrorRequestedPose requestedPoseFromGear(const CanRxSnapshot &canState) {
  if (!canState.gearValid) {
    return MirrorRequestedPose::None;
  }
  if (canState.gearState == GEAR_STATE_REVERSE) {
    return MirrorRequestedPose::Down;
  }
  if (canState.gearState == GEAR_STATE_PARK || canState.gearState == GEAR_STATE_DRIVE ||
      canState.gearState == GEAR_STATE_NEUTRAL) {
    return MirrorRequestedPose::Up;
  }
  return MirrorRequestedPose::None;
}

// 기어, 레버, 네 개 위치센서를 계속 감시하며 전체 미러 제어 상태를 진행한다.
// 20ms마다 실행되지만 CAN 송신 시각을 직접 만들지는 않고, 다음 타이머 슬롯에서
// 사용할 명령과 송신 여부만 계산한다.
//
// 주요 상태 흐름:
//   VerticalMove -> VerticalSettle -> HorizontalMove -> HorizontalSettle -> Complete
//
// 부팅과 R 진입에서는 현재 기어/프로필의 저장 목표를 선택한다.
// R 해제에서는 명시적 사용자 조정만 저장한 뒤 Normal로 복귀한다.
// R에서 중앙을 선택하면 Normal로 복귀한다. 복귀 중에도 P1/P2 선택을 반영한다.
// 완료 후 방향키는 현재 프로필의 수동 조정이다. 이동/보정/준비 중 방향키는 양쪽 작업을
// 취소하고 Idle로 전환한다. 사용자 중단은 실제 R/비R 전환 또는 새 레버 선택으로 해제한다.
// 전체 동작시간이 제한을 넘으면 Fault로 종료하여 센서/통신 이상 시 무한 구동을 막는다.
void mirrorControlTask(void *parameter) {
  (void)parameter;
  TickType_t nextWakeTime = xTaskGetTickCount();

  // automationEnabled는 레버가 현재 요청하는 다음 세션의 활성 상태다.
  // automationSessionLocked가 true이면 현재 세션은 레버 변경과 관계없이 계속된다.
  bool automationEnabled = false;
  bool automationSessionLocked = false;
  bool userStopped = false;
  bool userStopWasReverse = false;
  bool gearSuspended = false;
  MirrorSensorMode modeBeforeUnknownGear = MirrorSensorMode::Idle;
  bool lastSwitchPositionValid = false;
  uint8_t lastSwitchPosition = 0;
  bool gearInitialized = false;
  MirrorProfileId requestedProfile = MirrorProfileId::None;
  bool startupSyncPending = true;
  bool normalSyncRequested = false;
  // 현재 실행 중 R 해제에 따른 Normal 이동 요청. 재부팅 시 항상 false.
  bool normalReturnRequested = false;
  bool centerSelectionPending = false;
  bool returningToP1FromCenter = false;
  const auto returnMemory = [&]() -> const MirrorPositionMemory & {
    return returningToP1FromCenter
               ? g_profileMemories[static_cast<uint8_t>(MirrorProfileId::Profile1)]
               : positionMemory();
  };
  bool normalLearningAllowed = false;

  bool previousGearWasReverse = false;
  bool waitingForReverseSensors = false;
  bool reverseStartRequested = false;
  bool reverseAutoCompleted = false;
  uint32_t reverseLastInputMs = 0;
  bool awaitingSaveSample = false;
  uint32_t saveLeftCount = 0, saveRightCount = 0, saveWaitMs = 0;
  bool reverseManualAdjustment = false;
  bool reverseSavePending = false;
  MirrorProfileId reverseSaveProfile = MirrorProfileId::None;
  bool operationFaulted = false;
  bool profileSaveBlocked = false;
  bool verifyStoredTarget = false;
  struct Recovery {
    bool waiting = false, retryUsed = false, waitingForSamples = false;
    uint32_t startedMs = 0, left = 0, right = 0, gearMs = 0;
    int64_t sampleAfterUs = 0;
  } recovery;
  constexpr uint32_t recoveryTimeoutMs = 1000;
  uint32_t loggedBusEpoch = 0, loggedBusEnd = 0, lastBusLogMs = 0;
  bool activeModeFailedForCurrentSession = false;
  bool rightCommunicationRecoveryArmed = false;
  bool rightCommunicationRecoveryRetryUsed = false;
  bool rightCommunicationInterruptedDuringOperation = false;
  bool reverseGearTimeoutLatched = false;
  bool reverseExitTriggeredByTimeout = false;
  bool driverApModeRequested = false;
  bool passengerApRequestInFlight = false;
  uint32_t lastSwitchRxCount = 0;
  uint32_t lastMirrorRxCount = 0;
  uint32_t reverseEntryLeftSampleCount = 0;
  uint32_t reverseEntryRightPacketCount = 0;
  uint32_t activeAckLeftSampleCount = 0;
  uint32_t activeAckRightPacketCount = 0;
  uint32_t rightPacketCountAtCommunicationFault = 0;
  uint32_t operationStartedMs = 0;
  ControlOperation activeOperation = ControlOperation::None;
  // 미정의 기어로 실제 이동이 중단된 경우에만 보관한다. 복구 시 현재 위치에서 재계산한다.
  ControlOperation interruptedOperation = ControlOperation::None;
  // 기어 수신 중단으로 시간이 초과되면 Fault 복구와 별개로 새 유효 기어값을 기다린다.
  ControlOperation gearTimeoutOperation = ControlOperation::None;
  bool gearRecoveryLearningBlocked = false;
  MirrorControlStage stage = MirrorControlStage::Idle;
  MirrorPositionSet activeTargetPosition{};
  StageTargets activeTargets{};
  AxisProgress leftProgress{};
  AxisProgress rightProgress{};
  LeadStopLearningBatch learningBatch{};
  ApTriggerState apTriggerState{};
  RecoveryApGesture recoveryApGesture{};
  ApTriggerTarget reservedApTarget = ApTriggerTarget::None;
  uint32_t apReservedMs = 0;
  uint8_t apReservedSwitch = 0;
  NormalManualAdjustmentState normalManualAdjustment{};
  ProfileSelectionGuard profileSelectionGuard{};

  MirrorSensorMode sensorMode = MirrorSensorMode::Idle;
  bool waitingForActiveModeAck = false;
  bool waitingForFreshActiveSensors = false;
  bool sensorPreparationTimerRunning = false;
  uint32_t sensorPreparationStartedMs = 0;

  // 센서 모드가 실제로 바뀔 때만 운전석 태스크를 깨우고 조수석 주기 협상을
  // 시작한다. Active는 ACK 제한 횟수 소진 시 현재 세션의 Fault가 되며,
  // Idle은 센서 모듈이 ACK를 받을 때까지 저속 재시도를 계속한다.
  const auto setSensorMode = [&](MirrorSensorMode requestedMode) {
    if (sensorMode == requestedMode) {
      return;
    }
    sensorMode = requestedMode;
    waitingForActiveModeAck = requestedMode == MirrorSensorMode::Active;
    waitingForFreshActiveSensors = false;
    sensorPreparationTimerRunning = requestedMode == MirrorSensorMode::Active;
    if (sensorPreparationTimerRunning) {
      sensorPreparationStartedMs = millis();
    }
    mirrorSensorsSetMode(requestedMode);
  };

  const auto prepareFreshActiveSamples = [&](const MirrorSensorSnapshot &sensors, uint32_t nowMs) {
    setSensorMode(MirrorSensorMode::Active);
    if (!waitingForActiveModeAck) {
      waitingForFreshActiveSensors = true;
      activeAckLeftSampleCount = sensors.leftSampleCount;
      activeAckRightPacketCount = sensors.rightPacketCount;
    }
    sensorPreparationTimerRunning = true;
    sensorPreparationStartedMs = nowMs;
  };

  // 자동 하향이 승인된 순간부터 원위치 복귀 완료까지 현재 세션을 잠근다.
  // 중앙에서 세션을 유지한다. 수동 조정 전에는 프로필 목표를 바꿀 수 있다.
  const auto lockAutomationSession = [&]() {
    if (!automationSessionLocked) {
      automationSessionLocked = true;
      setSensorMode(MirrorSensorMode::Active);
      publishAutomationEnabled(true);
      LOG_LN("automation session locked");
    }
  };

  // Normal 복귀를 마치거나 복귀할 목표가 없으면 세션 잠금을 해제한다.
  const auto unlockAutomationSession = [&]() {
    if (automationSessionLocked) {
      automationSessionLocked = false;
      publishAutomationEnabled(automationEnabled);
      LOG_LN("automation session unlocked");
    }
  };

  // 현재 세션이 잠겨 있으면 레버의 최신 위치보다 세션 계속 수행을 우선한다.
  const auto isAutomationEffective = [&]() {
    return !userStopped && (automationSessionLocked || automationEnabled);
  };

  // 새 목표/사용자 중단에서 이전 축 진행, 보정 예산과 학습을 이어 쓰지 않는다.
  const auto discardMovement = [&]() {
    stopTimerAndSetStage(MirrorControlStage::Idle);
    activeOperation = ControlOperation::None;
    interruptedOperation = ControlOperation::None;
    gearTimeoutOperation = ControlOperation::None;
    stage = MirrorControlStage::Idle;
    learningBatch.valid = false;
    portENTER_CRITICAL(&g_mirrorControlMux);
    g_controlState.correctionMode = false;
    g_controlState.leftFramesRemaining = 0;
    g_controlState.rightFramesRemaining = 0;
    g_controlState.correctionFailures = 0;
    g_controlState.lastCorrectionTxMs = 0;
    portEXIT_CRITICAL(&g_mirrorControlMux);
  };

  // 수동 조정용 레버의 종료 위치는 반복 수신되어도 프로필 선택으로 재사용하지 않는다.
  const auto finishManualMirrorSelection = [&](const CanRxSnapshot &canState) {
    profileSelectionGuard.switchPositionAtExit = canState.mirrorSwitchState;
    const bool exitAtNeutral =
        canState.mirrorSwitchValid && canState.mirrorSwitchState == MIRROR_SWITCH_NEUTRAL;
    profileSelectionGuard.profileSwitchRearmRequired = canState.mirrorSwitchValid && !exitAtNeutral;
    requestedProfile = exitAtNeutral ? MirrorProfileId::None : g_activeProfile;
    automationEnabled = !exitAtNeutral;
    publishAutomationEnabled(isAutomationEffective());
    resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
  };

  const auto endNormalManualAdjustment = [&](const CanRxSnapshot &canState, const char *reason) {
    (void)reason;
    if (!normalManualAdjustment.active)
      return;
    normalManualAdjustment.active = false;
    normalManualAdjustment.profile = MirrorProfileId::None;
    normalManualAdjustment.lastInputMs = 0;
    finishManualMirrorSelection(canState);
    LOG_LN(reason);
  };

  // 오류 뒤의 긴급 수동 조정은 위치 설정이 아니다. 기어 변경이나 통신 복구로
  // Fault가 해제되어도 실제 자동 이동을 정상 완료하기 전에는 저장을 열지 않는다.
  const auto blockProfileSave = [&]() {
    profileSaveBlocked = true;
    normalManualAdjustment = {};
    reverseManualAdjustment = false;
    awaitingSaveSample = false;
  };

  const auto completeTargetSync = [&]() {
    startupSyncPending = false;
    gearRecoveryLearningBlocked = false;
  };

  // 어느 단계에서든 Fault가 확정되면 모터 프레임과 Active 센서 모드를 함께
  // 종료한다. 통신 복구 후에는 현재 기어의 저장 목표를 한 번 재시도한다.
  uint8_t eventGear = 0xff;
  const auto faultEvent = [&](fault_log::Reason reason, bool remote) {
    return fault_log::Event{millis(),
                            reason,
                            eventGear,
                            static_cast<uint8_t>(g_activeProfile),
                            static_cast<uint8_t>(stage),
                            lastSwitchPosition,
                            static_cast<uint8_t>(remote),
                            {}};
  };
  uint8_t failedSide = 0, failedCommand = 0;
  esp_err_t failedTxResult = ESP_OK;
  const auto enterFaultAndRequestIdle = [&](fault_log::Reason reason, const char *message,
                                            ControlFaultCause cause, uint32_t rightPacketCount) {
    const bool newlyFaulted = !operationFaulted;
    auto event = faultEvent(reason, cause == ControlFaultCause::RightCommunication);
    verifyStoredTarget = reason == fault_log::Reason::ManualSave ||
                         reason == fault_log::Reason::ReverseSave;
    const bool txFailure = reason == fault_log::Reason::CorrectionTx ||
                           reason == fault_log::Reason::CorrectionRetryFailed;
    if (txFailure) {
      event.txDetail[0] = failedSide;
      event.txDetail[1] = failedCommand;
    }
    (void)message;
    if (reverseSavePending) {
      // 저장 준비가 실패한 경우 저장 없이 복귀를 자동 재시도하지 않는다.
      reverseSavePending = false;
      normalReturnRequested = false;
      normalSyncRequested = false;
      startupSyncPending = false;
    }
    learningBatch.valid = false;
    interruptedOperation = ControlOperation::None;
    gearTimeoutOperation = ControlOperation::None;
    gearRecoveryLearningBlocked = false;
    stopTimerAndSetStage(MirrorControlStage::Fault);
    activeOperation = ControlOperation::None;
    stage = MirrorControlStage::Fault;
    blockProfileSave();
    operationFaulted = true;
    rightCommunicationRecoveryArmed =
        cause == ControlFaultCause::RightCommunication && !rightCommunicationRecoveryRetryUsed;
    rightPacketCountAtCommunicationFault = rightPacketCount;
    rightCommunicationInterruptedDuringOperation = false;
    waitingForReverseSensors = false;

    reverseStartRequested = false;
    waitingForActiveModeAck = false;
    waitingForFreshActiveSensors = false;
    sensorPreparationTimerRunning = false;
    unlockAutomationSession();
    setSensorMode(MirrorSensorMode::Idle);
    if (newlyFaulted && !fault_log::append(event, txFailure ? failedTxResult : 0)) {
      LOG_LN("fault log write failed");
    }
    LOG_LN(message);
  };

  const auto enterDriverApMode = [&](bool recovery) {
    reverseSavePending = false;
    learningBatch.valid = false;
    interruptedOperation = ControlOperation::None;
    gearTimeoutOperation = ControlOperation::None;
    gearRecoveryLearningBlocked = false;
    stopTimerAndSetStage(MirrorControlStage::Idle);
    activeOperation = ControlOperation::None;
    stage = MirrorControlStage::Idle;
    operationFaulted = false;
    rightCommunicationRecoveryArmed = false;
    rightCommunicationRecoveryRetryUsed = false;
    rightCommunicationInterruptedDuringOperation = false;
    waitingForReverseSensors = false;

    reverseStartRequested = false;
    waitingForActiveModeAck = false;
    waitingForFreshActiveSensors = false;
    sensorPreparationTimerRunning = false;
    automationSessionLocked = false;
    publishAutomationEnabled(false);
    setSensorMode(MirrorSensorMode::Idle);
    mirrorSensorsSetCommunicationRecoveryEnabled(false);
    driverApModeRequested = true;
    if (recovery)
      requestStartRecoveryApMode();
    else
      requestStartApMode();
    LOG_LN("driver AP mode requested by mirror switch gesture");
  };

  for (;;) {
    // ESP-NOW 송신 자체는 비차단이며 여기서는 ACK가 오지 않은 모드 요청의
    // 재전송 시각만 관리한다.
    if (!driverApModeRequested) {
      mirrorSensorsService();
    }
    const CanRxSnapshot canState = canBusGetSnapshot();
    eventGear = canState.gearValid ? canState.gearState : 0xff;
    // Only this task writes the history. Coalesce bursts without losing the epoch
    // used for motion safety. Preserve the existing v2 NVS record layout.
    const auto &bus = canState.recovery;
    if (bus.epoch != loggedBusEpoch && (!loggedBusEpoch || millis() - lastBusLogMs >= 1000)) {
      auto event = faultEvent(fault_log::Reason::BusOff, false);
      event.uptimeMs = bus.startedMs;
      const uint32_t count = bus.epoch - loggedBusEpoch;
      event.txDetail[0] = static_cast<uint8_t>(count > 255 ? 255 : count);
      event.txDetail[1] = static_cast<uint8_t>(bus.txFailures > 255 ? 255 : bus.txFailures);
      fault_log::append(event, static_cast<int32_t>((uint32_t(bus.txErrors) << 16) | bus.rxErrors));
      loggedBusEpoch = bus.epoch;
      lastBusLogMs = millis();
    }
    if (bus.finishedEpoch == loggedBusEpoch && bus.finishedEpoch != loggedBusEnd) {
      auto event = faultEvent(bus.result == ESP_OK ? fault_log::Reason::BusRecovered
                                                   : fault_log::Reason::BusRecoveryFailed, false);
      event.uptimeMs = bus.finishedMs;
      fault_log::append(event, bus.result == ESP_OK ? int32_t(bus.finishedMs - bus.startedMs)
                                                    : bus.result);
      loggedBusEnd = bus.finishedEpoch;
    }
    const MirrorSensorSnapshot sensors = mirrorSensorsGetSnapshot();
    // 스냅샷을 먼저 복사한 뒤 현재 시각을 읽는다. 반대 순서이면 수신 태스크가
    // 갱신한 gearLastMs가 nowMs보다 늦어 unsigned 차이가 큰 값으로 바뀔 수 있다.
    const uint32_t nowMs = millis();
    const MirrorRequestedPose receivedGearPose = requestedPoseFromGear(canState);
    const bool receivedGearIsReverse = receivedGearPose == MirrorRequestedPose::Down;
    const bool receivedGearIsNonReverse = receivedGearPose == MirrorRequestedPose::Up;
    if (autoTuneControlService()) {
      autoTuneControlService()(canState, sensors, esp_timer_get_time());
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }
    if (!normalReturnRequested)
      returningToP1FromCenter = false;
    bool automationJustEnabled = false;
    bool automationJustDisabled = false;
    bool newSwitchFrame = false;
    bool switchMoved = false;
    bool newProfileAction = false;
    bool newManualDirectionFrame = false;

    // 0x401의 전체 프레임 카운터로 새 프레임만 소비한다. 자동 이동 중 수신된
    // 방향키 값도 여기서 소비되므로 이동 완료 뒤 과거 입력으로 재사용되지 않는다.
    if (canState.mirrorValid && canState.mirrorRxCount != lastMirrorRxCount) {
      lastMirrorRxCount = canState.mirrorRxCount;
      newManualDirectionFrame = isManualDirectionCommand(canState.mirrorState);
    }

    if (passengerApRequestInFlight) {
      const PassengerApRequestStatus apStatus = mirrorSensorsGetPassengerApRequestStatus();
      if (apStatus == PassengerApRequestStatus::Acknowledged ||
          apStatus == PassengerApRequestStatus::Failed) {
        LOG_LN(apStatus == PassengerApRequestStatus::Acknowledged
                   ? "passenger AP request acknowledged"
                   : "passenger AP request failed after retries");
        mirrorSensorsClearPassengerApRequestStatus();
        passengerApRequestInFlight = false;
        resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
      }
    }

    if (driverApModeRequested) {
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }

    const bool freshGearFrame =
        canState.gearValid && nowMs - canState.gearLastMs <= REVERSE_GEAR_STALE_TIMEOUT_MS;
    if (recoveryApGesture.update(freshGearFrame && canState.gearState == GEAR_STATE_NEUTRAL &&
                                     canState.mirrorSwitchValid && !newManualDirectionFrame,
                                 canState.mirrorSwitchState, nowMs)) {
      enterDriverApMode(true);
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }

    // Active는 조수석이 같은 sequence와 20ms 적용값으로 ACK한 뒤에만 준비된다.
    // ACK를 관찰한 시점의 카운터를 기준으로 좌우 모두 새 샘플이 한 번 이상
    // 들어와야 위치 저장이나 모터 명령을 허용한다. 패킷 sequence의 연속성은
    // 요구하지 않으므로 중간 센서 프레임 한두 개가 유실되어도 문제없다.
    if (waitingForActiveModeAck && receivedGearPose != MirrorRequestedPose::None &&
        sensors.mode == MirrorSensorMode::Active) {
      if (sensors.rightModeCommandAcknowledged &&
          sensors.rightCommandAckPeriodMs == MIRROR_SENSOR_ACTIVE_PERIOD_MS) {
        waitingForActiveModeAck = false;
        waitingForFreshActiveSensors = true;
        activeAckLeftSampleCount = sensors.leftSampleCount;
        activeAckRightPacketCount = sensors.rightPacketCount;
        LOG("active sensor ACK accepted: sequence=%lu",
            static_cast<unsigned long>(sensors.rightCommandAckSequence));
      } else if (sensors.rightModeCommandFailed) {
        // 제한 횟수 안에 ACK가 없으면 이번 세션에서는 늦게 자동 동작하지 않는다.
        // 상대 보드가 Active 명령만 받고 ACK를 잃었을 가능성도 있으므로 즉시
        // Idle로 전환하고 RAM 세션 정보는 유지한다.
        waitingForActiveModeAck = false;
        waitingForFreshActiveSensors = false;
        activeModeFailedForCurrentSession = true;
        enterFaultAndRequestIdle(fault_log::Reason::ActiveAck,
                                 "active sensor ACK timeout - automation blocked for session",
                                 ControlFaultCause::RightCommunication, sensors.rightPacketCount);
      }
    }

    if (waitingForFreshActiveSensors && sensors.mode == MirrorSensorMode::Active &&
        allPositionSensorsValid(sensors) && sensors.leftSampleCount != activeAckLeftSampleCount &&
        sensors.rightPacketCount != activeAckRightPacketCount) {
      waitingForFreshActiveSensors = false;
      LOG_LN("fresh active sensor samples ready");
    }

    // 레버 상태는 0x01/0x02/0x03만 별도 저장되므로 미러 구동 명령과 섞이지 않는다.
    if (canState.mirrorSwitchValid && canState.mirrorSwitchRxCount != lastSwitchRxCount) {
      lastSwitchRxCount = canState.mirrorSwitchRxCount;
      newSwitchFrame = true;
      switchMoved = lastSwitchPositionValid && canState.mirrorSwitchState != lastSwitchPosition;
      lastSwitchPosition = canState.mirrorSwitchState;
      lastSwitchPositionValid = true;
      bool acceptProfileSelection = !normalManualAdjustment.active && !reverseManualAdjustment;
      if (acceptProfileSelection && profileSelectionGuard.profileSwitchRearmRequired) {
        if (canState.mirrorSwitchState == profileSelectionGuard.switchPositionAtExit) {
          acceptProfileSelection = false;
        } else {
          profileSelectionGuard.profileSwitchRearmRequired = false;
        }
      }

      if (acceptProfileSelection) {
        requestedProfile = profileFromSwitch(canState.mirrorSwitchState);
        newProfileAction = switchMoved && requestedProfile != MirrorProfileId::None;
        const bool enabled = requestedProfile != MirrorProfileId::None;
        automationJustEnabled = enabled && !automationEnabled;
        automationJustDisabled = !enabled && automationEnabled;
        if (switchMoved)
          centerSelectionPending = !enabled && automationSessionLocked;
        automationEnabled = enabled;
        publishAutomationEnabled(isAutomationEffective());
      }
    }

    // 잠긴 후진 세션의 중앙 선택은 아래에서 Normal 복귀로 처리한다.
    if (!automationSessionLocked && automationJustDisabled &&
        activeOperation != ControlOperation::None) {
      stopTimerAndSetStage(MirrorControlStage::Idle);
      activeOperation = ControlOperation::None;
      stage = MirrorControlStage::Idle;
    }
    if (!automationSessionLocked && automationJustDisabled && !normalReturnRequested) {
      sensorPreparationTimerRunning = false;
      setSensorMode(MirrorSensorMode::Idle);
    }

    // 실제 P/N/D를 받으면 이전 R timeout 잠금을 해제한다. timeout 뒤 늦게 도착한
    // R 프레임만으로 같은 세션의 하향이 다시 시작되지 않도록, 실제 비-R 값을
    // 확인할 때까지 timeout 상태를 유지한다.
    if (receivedGearIsNonReverse) {
      reverseGearTimeoutLatched = false;
      reverseExitTriggeredByTimeout = false;
    }

    if (!userStopped && !gearSuspended && receivedGearIsReverse && !reverseGearTimeoutLatched &&
        nowMs - canState.gearLastMs > REVERSE_GEAR_STALE_TIMEOUT_MS) {
      reverseGearTimeoutLatched = true;
      reverseExitTriggeredByTimeout = true;
      LOG_LN("R gear update timeout - starting mirror restore");
    }

    const bool gearIsReverse = receivedGearIsReverse && !reverseGearTimeoutLatched;
    const bool gearIsNonReverse =
        receivedGearIsNonReverse || (receivedGearIsReverse && reverseGearTimeoutLatched);
    const bool gearKnown = gearIsReverse || gearIsNonReverse;

    // A deliberate endpoint change is a new request, even directly after
    // emergency manual input. Repeated frames and center cannot clear a fault.
    if ((operationFaulted || activeModeFailedForCurrentSession) && newProfileAction &&
        gearInitialized && freshGearFrame && gearKnown && !reverseGearTimeoutLatched &&
        !newManualDirectionFrame && !passengerApRequestInFlight && !driverApModeRequested &&
        !bus.offline && canBusReadyForRetry()) {
      const auto &target = g_profileMemories[static_cast<unsigned>(requestedProfile)];
      bool valid = gearIsReverse ? target.reverseValid : target.normalValid;
      if (valid && verifyStoredTarget) {
        MirrorPositionMemory stored{};
        valid = mirrorPositionStorageLoad(requestedProfile, stored) &&
                (gearIsReverse ? stored.reverseValid && positionAtTarget(stored.reverse, target.reverse)
                               : stored.normalValid && positionAtTarget(stored.normal, target.normal));
      }
      if (valid) {
        discardMovement();
        operationFaulted = activeModeFailedForCurrentSession = false;
        rightCommunicationRecoveryArmed = rightCommunicationRecoveryRetryUsed = false;
        rightCommunicationInterruptedDuringOperation = false;
        gearRecoveryLearningBlocked = gearSuspended = false;
        startupSyncPending = normalReturnRequested = reverseSavePending = false;
        centerSelectionPending = returningToP1FromCenter = false;
        reverseAutoCompleted = reverseStartRequested = false;
        normalLearningAllowed = false;
        g_activeProfile = requestedProfile;
        syncPublicTargetProfile();
        previousGearWasReverse = gearIsReverse;
        normalSyncRequested = !gearIsReverse;
        waitingForReverseSensors = gearIsReverse;
        if (gearIsReverse) {
          reverseEntryLeftSampleCount = sensors.leftSampleCount;
          reverseEntryRightPacketCount = sensors.rightPacketCount;
          lockAutomationSession();
        } else {
          unlockAutomationSession();
        }
        prepareFreshActiveSamples(sensors, nowMs);
        fault_log::append(faultEvent(fault_log::Reason::LeverRetry, false));
        newProfileAction = automationJustEnabled = false;
      }
    }

    // 완료 전 방향키는 위치 저장이 아닌 작업 취소다. 준비 대기도 취소해 지연 시작을 막는다.
    const bool automaticWorkPending =
        activeOperation != ControlOperation::None || reverseSavePending ||
        interruptedOperation != ControlOperation::None ||
        ((waitingForReverseSensors || reverseStartRequested) && positionMemory().reverseValid) ||
        ((normalReturnRequested || (!receivedGearIsReverse && normalSyncRequested)) &&
         positionMemory().normalValid);
    if (!userStopped && newManualDirectionFrame && automaticWorkPending &&
        !normalManualAdjustment.active && !reverseManualAdjustment && !operationFaulted &&
        !activeModeFailedForCurrentSession) {
      discardMovement();
      userStopped = true;
      reverseGearTimeoutLatched = false;
      reverseExitTriggeredByTimeout = false;
      userStopWasReverse =
          receivedGearIsReverse || (!receivedGearIsNonReverse && previousGearWasReverse);
      waitingForReverseSensors = false;
      reverseStartRequested = false;
      reverseAutoCompleted = false;
      reverseSavePending = false;
      normalReturnRequested = false;
      normalSyncRequested = false;
      startupSyncPending = false;
      normalLearningAllowed = false;
      gearRecoveryLearningBlocked = false;
      rightCommunicationRecoveryArmed = false;
      rightCommunicationRecoveryRetryUsed = false;
      rightCommunicationInterruptedDuringOperation = false;
      profileSelectionGuard.profileSwitchRearmRequired = false;
      reservedApTarget = ApTriggerTarget::None;
      resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
      setSensorMode(MirrorSensorMode::Idle);
      publishAutomationEnabled(false);
      LOG_LN("manual direction cancelled automatic movement - waiting for user action");
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }

    if (userStopped) {
      // 반복 프레임/미정의 기어/통신 복구/시간초과로는 재개하지 않는다.
      const bool actualGearChanged = freshGearFrame &&
                                     (receivedGearIsReverse || receivedGearIsNonReverse) &&
                                     receivedGearIsReverse != userStopWasReverse;
      if (newManualDirectionFrame || !freshGearFrame ||
          (!receivedGearIsReverse && !receivedGearIsNonReverse) ||
          (!actualGearChanged && !newProfileAction)) {
        vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
        continue;
      }
      userStopped = false;
      previousGearWasReverse = receivedGearIsReverse;
      reverseGearTimeoutLatched = false;
      reverseExitTriggeredByTimeout = false;
      if (newProfileAction) {
        g_activeProfile = requestedProfile;
        syncPublicTargetProfile();
      }
      publishAutomationEnabled(isAutomationEffective());
      if (isAutomationEffective()) {
        if (receivedGearIsReverse) {
          lockAutomationSession();
          waitingForReverseSensors = true;
          reverseEntryLeftSampleCount = sensors.leftSampleCount;
          reverseEntryRightPacketCount = sensors.rightPacketCount;
        } else {
          normalReturnRequested = automationSessionLocked && positionMemory().normalValid;
          normalSyncRequested = !normalReturnRequested;
          if (!normalReturnRequested)
            unlockAutomationSession();
        }
        setSensorMode(MirrorSensorMode::Active);
      } else {
        unlockAutomationSession();
      }
      LOG_LN("new gear/lever action - preparing saved target after user stop");
    }

    // 모터 타이머가 일시 정지해도 원래 이동 기한은 유지한다.
    // 늦게 도착한 유효 프레임으로 만료된 동작이 재개되지 않도록 재개 전에 확인한다.
    const ControlOperation pausedOperation =
        interruptedOperation != ControlOperation::None
            ? interruptedOperation
            : (!gearKnown ? activeOperation : ControlOperation::None);
    if (pausedOperation != ControlOperation::None &&
        nowMs - operationStartedMs >= CONTROL_MAX_ACTIVE_TIME_MS) {
      const bool newlyFaulted = !operationFaulted;
      const auto event = faultEvent(fault_log::Reason::GearTimeout, false);
      gearTimeoutOperation = pausedOperation;
      interruptedOperation = ControlOperation::None;
      learningBatch.valid = false;
      stopTimerAndSetStage(MirrorControlStage::Idle);
      activeOperation = ControlOperation::None;
      stage = MirrorControlStage::Idle;
      blockProfileSave();
      operationFaulted = true; // 유효한 기어값을 확인할 때까지 일반 요청을 차단한다.
      rightCommunicationRecoveryArmed = false;
      rightCommunicationInterruptedDuringOperation = false;
      waitingForReverseSensors = false;
      reverseStartRequested = false;
      reverseManualAdjustment = false;
      normalLearningAllowed = false;
      setSensorMode(MirrorSensorMode::Idle);
      if (newlyFaulted && !fault_log::append(event)) {
        LOG_LN("fault log write failed");
      }
      LOG_LN("unknown gear movement timeout - Idle until valid gear returns");
    }

    if (gearTimeoutOperation != ControlOperation::None && gearKnown && freshGearFrame) {
      const ControlOperation expiredOperation = gearTimeoutOperation;
      gearTimeoutOperation = ControlOperation::None;
      operationFaulted = false;
      activeModeFailedForCurrentSession = false;
      // Normal 복귀를 마칠 때까지 후진 세션 잠금과 해당 프로필을 유지한다.
      if (isAutomationEffective()) {
        gearRecoveryLearningBlocked = true;
        reverseAutoCompleted = false;
        if (gearIsReverse && !(expiredOperation == ControlOperation::NormalReturn &&
                               normalReturnRequested && !automationEnabled)) {
          normalSyncRequested = false;
          normalReturnRequested = false;
          lockAutomationSession();
          waitingForReverseSensors = true;
          reverseEntryLeftSampleCount = sensors.leftSampleCount;
          reverseEntryRightPacketCount = sensors.rightPacketCount;
        } else {
          normalReturnRequested =
              automationSessionLocked || expiredOperation != ControlOperation::NormalMove;
          normalSyncRequested = !normalReturnRequested;
        }
        // 이전 샘플, 축 이동 방향, 남은 보정 프레임은 재사용하지 않는다.
        setSensorMode(MirrorSensorMode::Active);
        LOG_LN("valid gear after timeout - preparing a fresh target movement");
      }
    }

    // 미정의/미수신 기어에서는 완료/준비/수동 설정 중에도 Active를 유지하지 않는다.
    // 앞의 이동 제한 검사는 계속 수행하되, 아래의 Active 요청/학습/복구는 실행하지 않는다.
    if (!gearKnown || (gearSuspended && !freshGearFrame)) {
      if (!gearSuspended) {
        gearSuspended = true;
        modeBeforeUnknownGear = sensorMode;
        // 보정 예산을 정리하기 전에 송신 허용부터 차단한다.
        stopTimerAndSetStage(activeOperation != ControlOperation::None ? MirrorControlStage::Idle
                                                                       : stage);
        if (activeOperation != ControlOperation::None) {
          interruptedOperation = activeOperation;
          activeOperation = ControlOperation::None;
          stage = MirrorControlStage::Idle;
          gearRecoveryLearningBlocked = true;
          portENTER_CRITICAL(&g_mirrorControlMux);
          g_controlState.correctionMode = false;
          g_controlState.leftFramesRemaining = 0;
          g_controlState.rightFramesRemaining = 0;
          g_controlState.correctionFailures = 0;
          g_controlState.lastCorrectionTxMs = 0;
          portEXIT_CRITICAL(&g_mirrorControlMux);
        }
        learningBatch.valid = false;
        if (reverseSavePending && !normalReturnRequested) {
          modeBeforeUnknownGear = MirrorSensorMode::Idle;
          unlockAutomationSession();
          normalLearningAllowed = !normalSyncRequested;
        }
        reverseSavePending = false;
        if (normalManualAdjustment.active) {
          endNormalManualAdjustment(canState, "unknown gear cancelled Normal manual adjustment");
        }
        if (reverseManualAdjustment) {
          // 불확실한 위치는 저장하지 않고 조정용 레버를 프로필 변경에 재사용하지 않는다.
          finishManualMirrorSelection(canState);
          reverseManualAdjustment = false;
        }
        reservedApTarget = ApTriggerTarget::None;
        resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
        setSensorMode(MirrorSensorMode::Idle);
        LOG_LN("unknown gear - motor stopped and sensors requested Idle");
      }
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }
    if (gearSuspended) {
      gearSuspended = false;
      if (modeBeforeUnknownGear == MirrorSensorMode::Active && isAutomationEffective() &&
          !operationFaulted && !activeModeFailedForCurrentSession) {
        setSensorMode(MirrorSensorMode::Active);
      }
      LOG_LN("fresh valid gear restored - preparing required sensor mode");
    }

    // 순정 방향키는 그대로 동작한다. 고장 중 수동 개입 시 통신 복구로
    // 이전 목표를 재시도해 운전자가 맞춘 위치를 다시 바꾸지 않는다.
    if (operationFaulted && newManualDirectionFrame)
      rightCommunicationRecoveryArmed = false;

    if (!normalManualAdjustment.active && !reverseManualAdjustment)
      awaitingSaveSample = false;
    if (normalManualAdjustment.active &&
        (!freshGearFrame || !gearIsNonReverse || operationFaulted || driverApModeRequested)) {
      endNormalManualAdjustment(canState, "Normal manual adjustment cancelled");
    }

    // 첫 실제 방향키 프레임이 Normal Idle 조건에서 들어온 순간 프로필을 고정한다.
    // 레버 프레임이나 자동 이동 중 수신한 구동 명령은 이 조건을 통과하지 않는다.
    if (!profileSaveBlocked && !normalManualAdjustment.active && newManualDirectionFrame &&
        gearInitialized &&
        gearIsNonReverse && freshGearFrame && canState.mirrorSwitchValid &&
        isApTriggerEndpoint(canState.mirrorSwitchState) && automationEnabled &&
        requestedProfile == g_activeProfile && !automationSessionLocked && !normalReturnRequested &&
        !reverseSavePending && !startupSyncPending && !normalSyncRequested &&
        normalLearningAllowed && !operationFaulted && !activeModeFailedForCurrentSession &&
        activeOperation == ControlOperation::None && !waitingForReverseSensors &&
        !passengerApRequestInFlight && allPositionSensorsValid(sensors)) {
      normalManualAdjustment.active = true;
      normalManualAdjustment.profile = g_activeProfile;
      normalManualAdjustment.lastInputMs = nowMs;
      profileSelectionGuard.profileSwitchRearmRequired = false;
      resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
      LOG("P%u Normal manual adjustment started", static_cast<unsigned>(g_activeProfile) + 1U);
    } else if (normalManualAdjustment.active && (newManualDirectionFrame || switchMoved)) {
      awaitingSaveSample = false;
      normalManualAdjustment.lastInputMs = nowMs;
    }

    if (!profileSaveBlocked && gearIsReverse && freshGearFrame && newManualDirectionFrame &&
        automationSessionLocked &&
        activeOperation == ControlOperation::None && !normalReturnRequested &&
        !waitingForReverseSensors && !reverseStartRequested && !waitingForActiveModeAck &&
        !waitingForFreshActiveSensors && !operationFaulted && !activeModeFailedForCurrentSession &&
        (reverseAutoCompleted || !positionMemory().reverseValid) &&
        allPositionSensorsValid(sensors)) {
      reverseManualAdjustment = true;
      reverseLastInputMs = nowMs;
      awaitingSaveSample = false;
    }
    if (reverseManualAdjustment && (switchMoved || newManualDirectionFrame)) {
      reverseLastInputMs = nowMs;
      awaitingSaveSample = false;
    }
    if (reverseManualAdjustment && (!freshGearFrame || !gearKnown || operationFaulted)) {
      finishManualMirrorSelection(canState);
      reverseManualAdjustment = false;
    }

    const bool apGearIsPark = freshGearFrame && canState.gearState == GEAR_STATE_PARK;
    bool apReservationCancelled = false;
    if (reservedApTarget != ApTriggerTarget::None &&
        (!apGearIsPark || !canState.mirrorSwitchValid ||
         canState.mirrorSwitchState != apReservedSwitch || newManualDirectionFrame ||
         normalManualAdjustment.active ||
         (reservedApTarget != ApTriggerTarget::Driver &&
          (operationFaulted || activeModeFailedForCurrentSession)) ||
         nowMs - apReservedMs >= AP_ENTRY_IDLE_WAIT_TIMEOUT_MS)) {
      reservedApTarget = ApTriggerTarget::None;
      apReservationCancelled = true;
      resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
      LOG_LN("AP reservation cancelled");
    }

    if (!passengerApRequestInFlight && !normalManualAdjustment.active &&
        reservedApTarget == ApTriggerTarget::None && !apReservationCancelled) {
      const ApTriggerTarget apTarget =
          serviceApTrigger(apTriggerState, apGearIsPark, canState.mirrorSwitchValid, newSwitchFrame,
                           canState.mirrorSwitchState, nowMs);
      if (apTarget != ApTriggerTarget::None && !newManualDirectionFrame &&
          (apTarget == ApTriggerTarget::Driver ||
           (!operationFaulted && !activeModeFailedForCurrentSession))) {
        // 8초 판정 시점의 레버 위치로 대상을 확정하고 이후 레버 위치는 반영하지 않는다.
        reservedApTarget = apTarget;
        apReservedMs = nowMs;
        apReservedSwitch = canState.mirrorSwitchState;
        LOG_LN("AP target reserved - waiting for normal Idle");
      }
    }

    if (reservedApTarget != ApTriggerTarget::None) {
      // 프로필 이동, 보정, 안정화는 기존 동작을 유지한다.
      // 고장으로 정지한 제어기는 상대 보드의 ACK나 목표 위치 동기화 완료를 기다리지 않고
      // 자체 점검용 AP에 진입할 수 있다. 보조석 AP에는 기존 진입 조건을 적용한다.
      const bool driverFaultEntry = reservedApTarget == ApTriggerTarget::Driver &&
                                    (operationFaulted || activeModeFailedForCurrentSession) &&
                                    activeOperation == ControlOperation::None;
      const bool apEntryIdle =
          (stage == MirrorControlStage::Idle || stage == MirrorControlStage::Complete) &&
          sensorMode == MirrorSensorMode::Idle && activeOperation == ControlOperation::None &&
          interruptedOperation == ControlOperation::None && !startupSyncPending &&
          !normalSyncRequested && !normalReturnRequested && !reverseSavePending &&
          !automationSessionLocked && !operationFaulted && !waitingForReverseSensors &&
          !reverseStartRequested && !waitingForActiveModeAck && !waitingForFreshActiveSensors &&
          !sensorPreparationTimerRunning && requestedProfile == g_activeProfile;
      const bool apEntryReady = apEntryIdle || driverFaultEntry;
      const ApTriggerTarget apTarget = apEntryReady ? reservedApTarget : ApTriggerTarget::None;
      if (apEntryReady) {
        reservedApTarget = ApTriggerTarget::None;
        resetApTriggerState(apTriggerState, canState.mirrorSwitchValid, canState.mirrorSwitchState);
      }
      if (apTarget == ApTriggerTarget::Driver) {
        enterDriverApMode(false);
        vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
        continue;
      }
      if (apTarget == ApTriggerTarget::Passenger) {
        mirrorSensorsClearPassengerApRequestStatus();
        mirrorSensorsRequestPassengerApMode();
        passengerApRequestInFlight =
            mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Pending;
        LOG_LN("passenger AP mode requested by mirror switch gesture");
      }
    }

    // R의 이동/준비에만 Active가 필요하다. 완료/수동 조정은 잠금을 유지하며 Idle로 대기한다.
    if (gearInitialized && gearIsReverse && isAutomationEffective() &&
        (waitingForReverseSensors || reverseStartRequested ||
         activeOperation == ControlOperation::ReverseMove ||
         interruptedOperation == ControlOperation::ReverseMove) &&
        !activeModeFailedForCurrentSession && !operationFaulted) {
      setSensorMode(MirrorSensorMode::Active);
    }

    // 중앙 또는 미확정 입력에서는 부팅 동기화를 시작하지 않는다. 저장값 없는
    // 프로필도 현재 센서값이나 다른 프로필 값을 부팅 목표로 저장하지 않는다.
    if (!gearInitialized && gearKnown && freshGearFrame && canState.mirrorSwitchValid &&
        automationEnabled) {
      gearInitialized = true;
      previousGearWasReverse = gearIsReverse;
      g_activeProfile = requestedProfile;
      syncPublicTargetProfile();
      LOG("startup target sync: profile=%u gear=0x%02X",
          static_cast<unsigned>(g_activeProfile) + 1U, canState.gearState);
      if (gearIsReverse) {
        lockAutomationSession();
        waitingForReverseSensors = true;
        reverseEntryLeftSampleCount = sensors.leftSampleCount;
        reverseEntryRightPacketCount = sensors.rightPacketCount;
      } else {
        normalSyncRequested = true;
        setSensorMode(MirrorSensorMode::Active);
      }
    } else if (gearInitialized && gearKnown && gearIsReverse != previousGearWasReverse) {
      operationFaulted = false;
      rightCommunicationRecoveryArmed = false;
      rightCommunicationRecoveryRetryUsed = false;
      rightCommunicationInterruptedDuringOperation = false;

      if (gearIsReverse && !(normalReturnRequested && !automationEnabled)) {
        if (automationEnabled && requestedProfile != MirrorProfileId::None &&
            requestedProfile != g_activeProfile) {
          g_activeProfile = requestedProfile;
          syncPublicTargetProfile();
          normalSyncRequested = false;
        }
        reverseSavePending = false;
        activeModeFailedForCurrentSession = false;
        reverseExitTriggeredByTimeout = false;
        // 비-R -> R: 진행 중 복귀를 중단하되 RAM 세션은 유지한다.
        if (activeOperation != ControlOperation::None) {
          stopTimerAndSetStage(MirrorControlStage::Idle);
          activeOperation = ControlOperation::None;
          stage = MirrorControlStage::Idle;
        }

        reverseAutoCompleted = false;
        reverseManualAdjustment = false;

        // R 진입 순간 자동화가 켜져 있으면 이 R 세션 전체를 즉시 잠근다.
        // 레버 프레임을 아직 못 받았다면 기존처럼 새 프레임을 기다린다.
        if (automationEnabled) {
          lockAutomationSession();
        }

        normalReturnRequested = false;
        if (isAutomationEffective()) {
          waitingForReverseSensors = true;
          reverseEntryLeftSampleCount = sensors.leftSampleCount;
          reverseEntryRightPacketCount = sensors.rightPacketCount;
        }
        if (waitingForReverseSensors || reverseStartRequested) {
          sensorPreparationTimerRunning = true;
          sensorPreparationStartedMs = nowMs;
        }
      } else if (gearIsNonReverse) {
        // R 해제는 하향 세션과 별개의 복귀 단계다. 하향 준비 중 Active ACK가
        // 실패했더라도 현재 Normal 이동 요청의 Active 협상을 새로 시도한다.
        activeModeFailedForCurrentSession = false;
        // R -> P/D/N edge: 하향 프레임을 먼저 차단한 뒤 새 센서 샘플로 reverse 저장을 판단한다.
        if (activeOperation == ControlOperation::ReverseMove) {
          stopTimerAndSetStage(MirrorControlStage::Idle);
          activeOperation = ControlOperation::None;
          stage = MirrorControlStage::Idle;
        }
        waitingForReverseSensors = false;

        reverseStartRequested = false;
        // Idle의 마지막 샘플을 저장하지 않는다. Active 준비 후 새 네 축 값을 저장한다.
        if (reverseManualAdjustment && !reverseExitTriggeredByTimeout && receivedGearIsNonReverse &&
            freshGearFrame) {
          finishManualMirrorSelection(canState);
          reverseSavePending = true;
          reverseSaveProfile = g_activeProfile;
        }
        reverseManualAdjustment = false;

        normalReturnRequested =
            !operationFaulted && isAutomationEffective() && returnMemory().normalValid;
        if (normalReturnRequested || reverseSavePending) {
          setSensorMode(MirrorSensorMode::Active);
          sensorPreparationTimerRunning = true;
          sensorPreparationStartedMs = nowMs;
        }

        // R 진입 직후 세션 준비 전에 빠져나온 경우 복귀 세션이 없다.
        // 이때 잠금을 남겨 두면 다음 레버 변경까지 무시되므로 즉시 해제한다.
        if (!normalReturnRequested && !reverseSavePending) {
          unlockAutomationSession();
          setSensorMode(MirrorSensorMode::Idle);
          if (startupSyncPending)
            normalSyncRequested = true;
          if (!normalSyncRequested)
            normalLearningAllowed = true;
        }
      }

      previousGearWasReverse = gearIsReverse;
    }

    // R에서 중앙을 선택하면 P1의 Normal로 복귀한 뒤 자동화를 끈다.
    if (gearInitialized && gearIsReverse && freshGearFrame && centerSelectionPending &&
        !automationEnabled && automationSessionLocked && !reverseManualAdjustment &&
        !normalReturnRequested) {
      centerSelectionPending = false;
      const bool wasLowering =
          activeOperation == ControlOperation::ReverseMove ||
          interruptedOperation == ControlOperation::ReverseMove || reverseAutoCompleted ||
          ((waitingForReverseSensors || reverseStartRequested) && positionMemory().reverseValid);
      discardMovement();
      waitingForReverseSensors = false;
      reverseStartRequested = false;
      reverseAutoCompleted = false;
      normalSyncRequested = false;
      normalLearningAllowed = false;
      returningToP1FromCenter = wasLowering;
      normalReturnRequested = wasLowering && returnMemory().normalValid;
      if (normalReturnRequested) {
        prepareFreshActiveSamples(sensors, nowMs);
      } else {
        unlockAutomationSession();
        setSensorMode(MirrorSensorMode::Idle);
      }
    }

    // R에서 실제 P1/P2 레버 이동은 즉시 새 Reverse 목표로 전환한다.
    // 완료 후 방향키로 시작한 조정 중에는 레버가 수동 미러 선택용이다.
    if (gearInitialized && gearIsReverse && freshGearFrame && newProfileAction &&
        automationEnabled && !reverseManualAdjustment && !operationFaulted &&
        !activeModeFailedForCurrentSession &&
        (requestedProfile != g_activeProfile || normalReturnRequested ||
         !automationSessionLocked)) {
      discardMovement();
      g_activeProfile = requestedProfile;
      syncPublicTargetProfile();
      normalReturnRequested = false;
      normalSyncRequested = false;
      normalLearningAllowed = false;
      gearRecoveryLearningBlocked = false;
      reverseAutoCompleted = false;
      reverseStartRequested = false;
      rightCommunicationRecoveryArmed = false;
      rightCommunicationRecoveryRetryUsed = false;
      rightCommunicationInterruptedDuringOperation = false;
      lockAutomationSession();
      setSensorMode(MirrorSensorMode::Active);
      waitingForReverseSensors = true;
      reverseEntryLeftSampleCount = sensors.leftSampleCount;
      reverseEntryRightPacketCount = sensors.rightPacketCount;
      sensorPreparationTimerRunning = true;
      sensorPreparationStartedMs = nowMs;
      LOG("reverse profile selected: P%u", static_cast<unsigned>(g_activeProfile) + 1U);
    }

    // R 해제 직전 조정값은 새 Active ACK/양쪽 새 샘플 뒤, 복귀 프레임 전에 저장한다.
    if (reverseSavePending && receivedGearIsNonReverse && freshGearFrame && !operationFaulted &&
        !activeModeFailedForCurrentSession && sensorMode == MirrorSensorMode::Active &&
        sensors.mode == MirrorSensorMode::Active && !waitingForActiveModeAck &&
        !waitingForFreshActiveSensors && allPositionSensorsValid(sensors)) {
      if (reverseSaveProfile != g_activeProfile ||
          !saveUserReversePosition(positionFromSensors(sensors))) {
        enterFaultAndRequestIdle(fault_log::Reason::ReverseSave,
                                 "Reverse manual adjustment save failed", ControlFaultCause::Other,
                                 sensors.rightPacketCount);
      } else {
        reverseSavePending = false;
        if (!normalReturnRequested) {
          unlockAutomationSession();
          setSensorMode(MirrorSensorMode::Idle);
          normalLearningAllowed = !normalSyncRequested;
        }
      }
    }

    // Normal 이동이나 복귀 중에도 새 프로필을 적용한다. 후진 위치 저장이
    // 대기 중이면 저장을 먼저 마친 뒤 새 Normal을 적용한다.
    if (gearInitialized && receivedGearIsNonReverse && freshGearFrame && automationEnabled &&
        !normalManualAdjustment.active && !reverseManualAdjustment && !reverseSavePending &&
        !operationFaulted && (!gearRecoveryLearningBlocked || newProfileAction) &&
        requestedProfile != g_activeProfile) {
      discardMovement();
      g_activeProfile = requestedProfile;
      syncPublicTargetProfile();
      returningToP1FromCenter = false;
      normalReturnRequested = normalReturnRequested && positionMemory().normalValid;
      normalSyncRequested = !normalReturnRequested;
      if (!normalReturnRequested)
        unlockAutomationSession();
      normalLearningAllowed = false;
      gearRecoveryLearningBlocked = false;

      activeModeFailedForCurrentSession = false;
      rightCommunicationRecoveryArmed = false;
      rightCommunicationRecoveryRetryUsed = false;
      rightCommunicationInterruptedDuringOperation = false;
      // 이미 Active를 확인했다면 재협상 없이 두 센서의 다음 샘플을 기다린다.
      prepareFreshActiveSamples(sensors, nowMs);
      LOG("normal profile selected: P%u", static_cast<unsigned>(g_activeProfile) + 1U);
    }

    // 입력이 없는 대기 구간이 끝나면 갱신이 느린 Idle 데이터까지 포함해 양쪽 값을 확보한다.
    const bool normalDue =
        normalManualAdjustment.active &&
        nowMs - normalManualAdjustment.lastInputMs >= NORMAL_MANUAL_ADJUST_IDLE_TIMEOUT_MS;
    const bool reverseDue = reverseManualAdjustment && gearIsReverse &&
                            nowMs - reverseLastInputMs >= NORMAL_MANUAL_ADJUST_IDLE_TIMEOUT_MS;
    if (normalDue || reverseDue) {
      if (!awaitingSaveSample) {
        awaitingSaveSample = true;
        saveLeftCount = sensors.leftSampleCount;
        saveRightCount = sensors.rightPacketCount;
        saveWaitMs = nowMs;
      } else {
        const uint32_t maxAge = MIRROR_SENSOR_IDLE_PERIOD_MS + CONTROL_TASK_PERIOD_MS;
        const bool ready =
            allPositionSensorsValid(sensors) && nowMs - sensors.leftLastMs <= maxAge &&
            nowMs - sensors.rightLastMs <= maxAge && sensors.leftSampleCount != saveLeftCount &&
            sensors.rightPacketCount != saveRightCount;
        if (ready || nowMs - saveWaitMs >= SENSOR_PREPARATION_TIMEOUT_MS) {
          const auto current = positionFromSensors(sensors);
          const bool saved =
              ready && (normalDue ? normalManualAdjustment.profile == g_activeProfile &&
                                        saveUserNormalPosition(current)
                                  : saveUserReversePosition(current));
          if (normalDue)
            endNormalManualAdjustment(canState, "Normal adjustment finished");
          else {
            finishManualMirrorSelection(canState);
            reverseManualAdjustment = false;
            if (saved)
              reverseAutoCompleted = true;
          }
          awaitingSaveSample = false;
          if (saved)
            completeTargetSync();
          else
            enterFaultAndRequestIdle(fault_log::Reason::ManualSave, "manual save failed",
                                     ControlFaultCause::Other, sensors.rightPacketCount);
        }
      }
    }

    if (gearInitialized && normalSyncRequested && gearIsNonReverse && automationEnabled &&
        !operationFaulted && !activeModeFailedForCurrentSession) {
      setSensorMode(MirrorSensorMode::Active);
    }

    // 보조석 통신 문제로 Fault가 난 뒤 새 센서 패킷이 실제로 도착하면 현재
    // 기어의 기존 목표를 한 번만 다시 추종하거나 목표가 없으면 수동 설정을 준비한다.
    // ACK만으로는 센서 스트림 복구를
    // 보장할 수 없으므로 packetCount 증가와 두 센서 valid를 모두 요구한다.
    // 기존 양쪽 제어기를 재사용하므로 이미 목표에 도착한 미러에는 프레임이
    // 나가지 않고, 뒤처진 미러만 현재 위치에서 움직인다.
    const bool freshRightSensorAfterCommunicationFault =
        rightCommunicationRecoveryArmed && operationFaulted &&
        !rightCommunicationRecoveryRetryUsed &&
        sensors.rightPacketCount != rightPacketCountAtCommunicationFault &&
        sensors.rightHorizontalValid && sensors.rightVerticalValid;

    if (freshRightSensorAfterCommunicationFault &&
        (gearIsReverse || normalReturnRequested || normalSyncRequested)) {
      if (gearIsReverse && freshGearFrame && automationEnabled && normalReturnRequested) {
        g_activeProfile = requestedProfile;
        syncPublicTargetProfile();
        normalReturnRequested = false;
      }
      const bool canResumeReverse = receivedGearIsReverse && !reverseGearTimeoutLatched &&
                                    automationEnabled && !normalReturnRequested &&
                                    positionMemory().reverseValid;
      const bool canResumeRestore =
          returnMemory().normalValid &&
          ((normalReturnRequested && (receivedGearIsNonReverse ||
                                      (gearIsReverse && freshGearFrame && !automationEnabled))) ||
           (receivedGearIsNonReverse && normalSyncRequested && automationEnabled));
      // 최초 설정 시 목표값이 없어도 센서 준비 상태를 복구할 수 있다.
      // 수동 입력을 받기 전에 기존 ACK 및 새 샘플 확인 조건을 적용한다.
      const bool canPrepareReverseSetup = freshGearFrame && automationEnabled &&
                                          receivedGearIsReverse && !reverseGearTimeoutLatched &&
                                          !positionMemory().reverseValid;
      const bool canPrepareNormalSetup = freshGearFrame && automationEnabled &&
                                         receivedGearIsNonReverse && normalSyncRequested &&
                                         !positionMemory().normalValid;

      if (canResumeReverse || canResumeRestore || canPrepareReverseSetup || canPrepareNormalSetup) {
        operationFaulted = false;
        activeModeFailedForCurrentSession = false;
        rightCommunicationRecoveryArmed = false;
        rightCommunicationRecoveryRetryUsed = true;
        rightCommunicationInterruptedDuringOperation = false;

        // Fault에서 풀렸던 세션을 다시 잠그면 Active ACK와 새 Active 센서값을
        // 확인한 뒤 아래의 기존 하향/복귀 분기가 그대로 실행된다.
        if (normalReturnRequested || canResumeReverse || canPrepareReverseSetup) {
          lockAutomationSession();
        } else {
          setSensorMode(MirrorSensorMode::Active);
        }
        if (canPrepareReverseSetup) {
          waitingForReverseSensors = true;
          reverseEntryLeftSampleCount = sensors.leftSampleCount;
          reverseEntryRightPacketCount = sensors.rightPacketCount;
          LOG_LN("right communication recovered - preparing manual Reverse setup");
        } else if (canResumeReverse) {
          reverseStartRequested = true;
          LOG_LN("right communication recovered - retrying reverse target");
        } else if (canPrepareNormalSetup) {
          LOG_LN("right communication recovered - preparing manual Normal setup");
        } else {
          LOG_LN("right communication recovered - retrying saved Normal");
        }
      }
    }

    // 같은 기어 방향은 새 Active ACK/양쪽 새 샘플 뒤 현재 위치에서 다시 판단한다.
    // 완료 상태는 interruptedOperation을 만들지 않으므로 같은 R 복구로 재하향하지 않는다.
    if (interruptedOperation != ControlOperation::None) {
      const bool sameDirection =
          interruptedOperation == ControlOperation::ReverseMove
              ? gearIsReverse
              : gearIsNonReverse || (interruptedOperation == ControlOperation::NormalReturn &&
                                     normalReturnRequested && gearIsReverse && !automationEnabled);
      if (!sameDirection) {
        interruptedOperation = ControlOperation::None;
      } else if (freshGearFrame && activeOperation == ControlOperation::None &&
                 isAutomationEffective() && !operationFaulted &&
                 !activeModeFailedForCurrentSession && !driverApModeRequested &&
                 sensorMode == MirrorSensorMode::Active &&
                 sensors.mode == MirrorSensorMode::Active && !waitingForActiveModeAck &&
                 !waitingForFreshActiveSensors && allPositionSensorsValid(sensors)) {
        activeOperation = interruptedOperation;
        interruptedOperation = ControlOperation::None;
        stage = MirrorControlStage::VerticalMove;
        sensorPreparationTimerRunning = false;
        beginMovement(activeOperation == ControlOperation::ReverseMove ? MirrorRequestedPose::Down
                                                                       : MirrorRequestedPose::Up,
                      leftProgress, rightProgress, learningBatch);
        LOG_LN("valid gear and fresh sensors - recalculating interrupted target movement");
      }
    }

    // R 진입 후 양쪽의 새 Active 샘플을 확인한 뒤 RAM 세션을 준비한다.
    // 이 경로는 사용자 목표나 플래시를 기록하지 않는다.
    const bool freshReverseSamples = !waitingForActiveModeAck && !waitingForFreshActiveSensors &&
                                     allPositionSensorsValid(sensors) &&
                                     sensors.leftSampleCount != reverseEntryLeftSampleCount &&
                                     sensors.rightPacketCount != reverseEntryRightPacketCount;

    if (waitingForReverseSensors) {
      if (gearIsNonReverse || (canState.mirrorSwitchValid && !isAutomationEffective())) {
        waitingForReverseSensors = false;

      } else if (isAutomationEffective() && freshReverseSamples) {
        reverseEntryLeftSampleCount = sensors.leftSampleCount;
        reverseEntryRightPacketCount = sensors.rightPacketCount;
        // R 진입 당시 레버 정보가 늦게 도착한 경우 이 시점에서 세션을 잠근다.
        lockAutomationSession();

        waitingForReverseSensors = false;
        sensorPreparationTimerRunning = false;
        reverseStartRequested = positionMemory().reverseValid;
        if (!reverseStartRequested) {
          startupSyncPending = false;
          stage = MirrorControlStage::Idle;
          stopTimerAndSetStage(stage);
          setSensorMode(MirrorSensorMode::Idle);
        }
        // reverse가 아직 없으면 자동으로 움직이지 않는다. 사용자가 R 상태에서
        // 수동 조정 완료 또는 R 해제 때 최초 Reverse 목표로 저장한다.
      }
    }

    // R에서 AUTO를 다시 켠 경우 현재 프로필의 저장 Reverse를 추종한다.
    // 정상 하향 완료 후 수동 조정 중에는 세션이 잠겨 있으므로 이 분기에 들어오지 않는다.
    if (!operationFaulted && !automationSessionLocked && automationJustEnabled && gearIsReverse &&
        !activeModeFailedForCurrentSession && positionMemory().reverseValid) {
      lockAutomationSession();
      reverseStartRequested = true;
      operationFaulted = false;
    }

    // 저장된 reverse 목표가 있고 R 상태라면 하향 동작을 시작한다.
    if (reverseStartRequested && isAutomationEffective() && gearIsReverse &&
        !waitingForActiveModeAck && !waitingForFreshActiveSensors &&
        !activeModeFailedForCurrentSession && positionMemory().reverseValid &&
        allPositionSensorsValid(sensors) && activeOperation == ControlOperation::None &&
        !operationFaulted) {
      reverseStartRequested = false;
      sensorPreparationTimerRunning = false;
      activeOperation = ControlOperation::ReverseMove;
      activeTargetPosition = positionMemory().reverse;
      activeTargets = targetsFromPosition(activeTargetPosition);
      stage = MirrorControlStage::VerticalMove;
      recovery = {};
      operationStartedMs = nowMs;
      rightCommunicationInterruptedDuringOperation = false;
      beginMovement(MirrorRequestedPose::Down, leftProgress, rightProgress, learningBatch);
    }

    // Normal 이동 재시도에서는 작업 프로필을 잠그고 새 Active 센서를 준비한다.
    if (!automationSessionLocked && automationEnabled && gearIsNonReverse && !operationFaulted &&
        !activeModeFailedForCurrentSession && normalReturnRequested && returnMemory().normalValid) {
      lockAutomationSession();
    }

    // R 해제 또는 R에서 중앙을 선택해 요청한 Normal 위치로 이동한다.
    // Normal 목표 동기화는 아래 별도 요청 분기로 실행한다.
    if (isAutomationEffective() &&
        (gearIsNonReverse || (gearIsReverse && freshGearFrame && !automationEnabled)) &&
        (!startupSyncPending || freshGearFrame) && !waitingForActiveModeAck &&
        !waitingForFreshActiveSensors && !activeModeFailedForCurrentSession &&
        normalReturnRequested && !reverseSavePending && returnMemory().normalValid &&
        activeOperation == ControlOperation::None && !operationFaulted &&
        allPositionSensorsValid(sensors)) {
      const MirrorPositionSet current = positionFromSensors(sensors);
      if (positionAtTarget(current, returnMemory().normal)) {
        normalReturnRequested = false;
        sensorPreparationTimerRunning = false;
        stage = MirrorControlStage::Complete;
        publishNoFrameStage(stage);
        unlockAutomationSession();
        setSensorMode(MirrorSensorMode::Idle);
        normalLearningAllowed = !normalSyncRequested;
        completeTargetSync();
      } else {
        sensorPreparationTimerRunning = false;
        activeOperation = ControlOperation::NormalReturn;
        activeTargetPosition = returnMemory().normal;
        activeTargets = targetsFromPosition(activeTargetPosition);
        stage = MirrorControlStage::VerticalMove;
        recovery = {};
        operationStartedMs = nowMs;
        rightCommunicationInterruptedDuringOperation = false;
        beginMovement(MirrorRequestedPose::Up, leftProgress, rightProgress, learningBatch);
        LOG_LN("original mirror position restore started");
      }
    }

    // 부팅/프로필 전환은 Normal을 불러오는 작업이며 학습 함수는 호출하지 않는다.
    // 목표가 없는 프로필은 제자리에서 수동 설정을 허용하고 다음 실제 R 세션의
    // 사용자 방향키 조정과 5초 완료를 기다린다.
    if (gearInitialized && normalSyncRequested && receivedGearIsNonReverse && freshGearFrame &&
        automationEnabled && sensorMode == MirrorSensorMode::Active &&
        sensors.mode == MirrorSensorMode::Active && !normalReturnRequested && !reverseSavePending &&
        !operationFaulted && !waitingForActiveModeAck && !waitingForFreshActiveSensors &&
        !activeModeFailedForCurrentSession && activeOperation == ControlOperation::None &&
        allPositionSensorsValid(sensors)) {
      if (!positionMemory().normalValid) {
        stage = MirrorControlStage::Idle;
        stopTimerAndSetStage(stage);
        normalSyncRequested = false;
        startupSyncPending = false;
        normalLearningAllowed = true;
        sensorPreparationTimerRunning = false;
        setSensorMode(MirrorSensorMode::Idle);
        LOG_LN("Normal target unavailable - manual setup before next R session");
      } else {
        normalLearningAllowed = false;
        sensorPreparationTimerRunning = false;
        if (positionAtTarget(positionFromSensors(sensors), positionMemory().normal)) {
          completeTargetSync();
          normalSyncRequested = false;
          normalLearningAllowed = true;
          stage = MirrorControlStage::Complete;
          publishNoFrameStage(stage);
          setSensorMode(MirrorSensorMode::Idle);
        } else {
          activeOperation = ControlOperation::NormalMove;
          activeTargetPosition = positionMemory().normal;
          activeTargets = targetsFromPosition(activeTargetPosition);
          stage = MirrorControlStage::VerticalMove;
          recovery = {};
          operationStartedMs = nowMs;
          rightCommunicationInterruptedDuringOperation = false;
          beginMovement(MirrorRequestedPose::Up, leftProgress, rightProgress, learningBatch);
          LOG_LN("Normal target synchronization started");
        }
      }
    }

    // 미저장 Reverse 설정과 완료 후 수동 조정은 500ms Idle 센서로 처리한다.
    if (gearIsReverse && automationSessionLocked &&
        (reverseAutoCompleted || !positionMemory().reverseValid) && !waitingForReverseSensors &&
        !normalReturnRequested && !reverseStartRequested &&
        activeOperation == ControlOperation::None && !waitingForActiveModeAck &&
        !waitingForFreshActiveSensors && allPositionSensorsValid(sensors)) {
      sensorPreparationTimerRunning = false;
      setSensorMode(MirrorSensorMode::Idle);
    }

    // 이번 루프의 setSensorMode()에서 준비 시작 시각이 새로 기록될 수 있으므로
    // 루프 앞부분의 nowMs 대신 시작 시각 설정 이후의 현재 시각으로 검사한다.
    if (activeOperation != ControlOperation::None) {
      portENTER_CRITICAL(&g_mirrorControlMux);
      const bool txError = g_controlState.droppedFrameCount != learningBatch.initialDroppedFrames;
      portEXIT_CRITICAL(&g_mirrorControlMux);
      if (gearRecoveryLearningBlocked || !allPositionSensorsValid(sensors) || !gearKnown ||
          !freshGearFrame || txError) {
        learningBatch.valid = false;
      }
    }
    const uint32_t timeoutCheckMs = millis();
    const bool rightCommunicationStale = timeoutCheckMs - sensors.rightLastMs >
                                         static_cast<uint32_t>(MIRROR_SENSOR_ACTIVE_PERIOD_MS) *
                                             RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER;
    // 운전석 센서가 유효하고 보조석 수신이 끊긴 경우에만 통신 복구를 허용한다.
    // 새 패킷의 센서값이 무효이거나 운전석 센서가 무효이면 Other로 분류한다.
    const ControlFaultCause invalidSettleSensorCause =
        sensors.leftHorizontalValid && sensors.leftVerticalValid && rightCommunicationStale
            ? ControlFaultCause::RightCommunication
            : ControlFaultCause::Other;
    if (activeOperation != ControlOperation::None && rightCommunicationStale) {
      rightCommunicationInterruptedDuringOperation = true;
    }

    if (sensorPreparationTimerRunning && activeOperation == ControlOperation::None &&
        timeoutCheckMs - sensorPreparationStartedMs > SENSOR_PREPARATION_TIMEOUT_MS) {
      bool rightPacketMissing = rightCommunicationStale;
      auto reason = fault_log::Reason::Preparation;
      if (waitingForActiveModeAck) {
        rightPacketMissing = true;
        reason = fault_log::Reason::PreparationAckTimeout;
      } else if (waitingForFreshActiveSensors) {
        rightPacketMissing =
            rightCommunicationStale || sensors.rightPacketCount == activeAckRightPacketCount;
        if (rightPacketMissing)
          reason = fault_log::Reason::PreparationSampleTimeout;
      } else if (waitingForReverseSensors) {
        rightPacketMissing =
            rightCommunicationStale || sensors.rightPacketCount == reverseEntryRightPacketCount;
        if (rightPacketMissing)
          reason = fault_log::Reason::ReverseSampleTimeout;
      }
      enterFaultAndRequestIdle(reason, "sensor preparation timeout",
                               rightPacketMissing ? ControlFaultCause::RightCommunication
                                                  : ControlFaultCause::Other,
                               sensors.rightPacketCount);
    }

    if (activeOperation != ControlOperation::None &&
        (stage != MirrorControlStage::Complete || recovery.waiting) &&
        stage != MirrorControlStage::Fault &&
        timeoutCheckMs - operationStartedMs > CONTROL_MAX_ACTIVE_TIME_MS) {
      enterFaultAndRequestIdle(fault_log::Reason::MovementTimeout, "mirror control timeout",
                               rightCommunicationInterruptedDuringOperation
                                   ? ControlFaultCause::RightCommunication
                                   : ControlFaultCause::Other,
                               sensors.rightPacketCount);
    }

    portENTER_CRITICAL(&g_mirrorControlMux);
    const bool correctionFailed = g_controlState.correctionFailures != 0;
    if (correctionFailed) {
      failedSide = g_controlState.failedSide;
      failedCommand = g_controlState.failedCommand;
      failedTxResult = g_controlState.failedTxResult;
      g_controlState.leftFrameEnabled = false;
      g_controlState.rightFrameEnabled = false;
    }
    g_controlState.correctionFailures = 0;
    const bool outage = bus.epoch != g_controlState.busEpoch;
    const bool inFlight = g_controlState.correctionInFlight;
    const bool leftPending = g_controlState.leftFramesRemaining != 0;
    const bool rightPending = g_controlState.rightFramesRemaining != 0;
    portEXIT_CRITICAL(&g_mirrorControlMux);
    if (activeOperation != ControlOperation::None) {
      // A BUS-OFF that began and ended between two slots must still invalidate
      // learning. Do not replay a stale pulse, even on the other mirror.
      if (correctionFailed || outage || bus.offline) {
        learningBatch.valid = false;
        stopTimerAndSetStage(stage);
        if (!recovery.waiting) {
          recovery.waiting = true;
          recovery.startedMs = timeoutCheckMs;
        }
        recovery.waitingForSamples = false;
        if (!inFlight) {
          const bool redoLeft = leftPending || (correctionFailed && failedSide == 1);
          const bool redoRight = rightPending || (correctionFailed && failedSide == 2);
          if (redoLeft || redoRight) {
            if (recovery.retryUsed) {
              enterFaultAndRequestIdle(correctionFailed ? fault_log::Reason::CorrectionRetryFailed
                                                        : fault_log::Reason::CorrectionTimeout,
                                       "correction retry exhausted", ControlFaultCause::Other,
                                       sensors.rightPacketCount);
            } else {
              recovery.retryUsed = true;
              if (correctionFailed) {
                auto event = faultEvent(fault_log::Reason::CorrectionTx, false);
                event.txDetail[0] = failedSide;
                event.txDetail[1] = failedCommand;
                fault_log::append(event, failedTxResult);
              }
              if (redoLeft)
                leftProgress.correcting = false;
              if (redoRight)
                rightProgress.correcting = false;
            }
          }
          portENTER_CRITICAL(&g_mirrorControlMux);
          g_controlState.busEpoch = bus.epoch;
          g_controlState.leftFramesRemaining = g_controlState.rightFramesRemaining = 0;
          g_controlState.sideCorrection[0] = g_controlState.sideCorrection[1] = false;
          portEXIT_CRITICAL(&g_mirrorControlMux);
        }
      }
      if (recovery.waiting && activeOperation != ControlOperation::None) {
        const uint32_t elapsed = millis() - recovery.startedMs;
        if (elapsed >= recoveryTimeoutMs) {
          enterFaultAndRequestIdle(recovery.retryUsed ? fault_log::Reason::CorrectionTimeout
                                                     : fault_log::Reason::BusTimeout,
                                   "CAN recovery timeout", ControlFaultCause::Other,
                                   sensors.rightPacketCount);
        } else if (bus.offline || inFlight || !canBusReadyForRetry()) {
          recovery.waitingForSamples = false;
        } else if (!recovery.waitingForSamples) {
          recovery.waitingForSamples = true;
          recovery.left = sensors.leftSampleCount;
          recovery.right = sensors.rightPacketCount;
          recovery.gearMs = canState.gearLastMs;
          recovery.sampleAfterUs = esp_timer_get_time() + mirrorTuning().correctionSettleMs * 1000LL;
        } else if (freshGearFrame && canState.gearLastMs != recovery.gearMs &&
                   gearKnown && !reverseGearTimeoutLatched && isAutomationEffective() &&
                   sensors.mode == MirrorSensorMode::Active && allPositionSensorsValid(sensors) &&
                   sensors.leftSampleCount != recovery.left && sensors.rightPacketCount != recovery.right &&
                   sensors.leftActiveSampleUs >= recovery.sampleAfterUs &&
                   sensors.rightActiveSampleUs >= recovery.sampleAfterUs) {
          // Continue the same axes and original 12 s deadline. advanceMirror
          // recomputes direction and 0/1/2 pulses from the new measurements.
          recovery.waiting = false;
          portENTER_CRITICAL(&g_mirrorControlMux);
          g_controlState.requestedPose = activeOperation == ControlOperation::ReverseMove
                                             ? MirrorRequestedPose::Down : MirrorRequestedPose::Up;
          portEXIT_CRITICAL(&g_mirrorControlMux);
          startTimerIfStopped();
        }
        if (recovery.waiting) {
          vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
          continue;
        }
      }
    }

    if (activeOperation == ControlOperation::None) {
      vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
      continue;
    }

    if (!advanceMirror(true, leftProgress, sensors, activeTargets, learningBatch) ||
        !advanceMirror(false, rightProgress, sensors, activeTargets, learningBatch)) {
      enterFaultAndRequestIdle(fault_log::Reason::InvalidSensor, "invalid sensor before correction",
                               invalidSettleSensorCause, sensors.rightPacketCount);
    } else {
      stage = leftProgress.stage < rightProgress.stage ? leftProgress.stage : rightProgress.stage;
      portENTER_CRITICAL(&g_mirrorControlMux);
      g_controlState.stage = stage;
      g_controlState.correctionMode = leftProgress.correcting || rightProgress.correcting;
      portEXIT_CRITICAL(&g_mirrorControlMux);
      if (stage == MirrorControlStage::Complete) {
        const ControlOperation completedOperation = activeOperation;
        // 무송신 완료, 축 정체, 송신 오류는 저장 잠금을 해제할 근거가 아니다.
        portENTER_CRITICAL(&g_mirrorControlMux);
        const uint32_t movementEpoch = g_controlState.busEpoch;
        const bool cleanTx = g_controlState.movementTxSucceeded &&
                             g_controlState.droppedFrameCount == learningBatch.initialDroppedFrames;
        portEXIT_CRITICAL(&g_mirrorControlMux);
        const auto finalBus = canBusGetSnapshot().recovery;
        if (finalBus.offline || movementEpoch != finalBus.epoch) {
          learningBatch.valid = false;
          vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
          continue;
        }
        if (!cleanTx)
          learningBatch.valid = false;
        if (cleanTx && !leftProgress.movementLimited && !rightProgress.movementLimited &&
            freshGearFrame && allPositionSensorsValid(sensors))
          profileSaveBlocked = false;
        stage = MirrorControlStage::Complete;
        stopTimerAndSetStage(stage);
        activeOperation = ControlOperation::None;
        if (recovery.retryUsed)
          fault_log::append(faultEvent(fault_log::Reason::CorrectionRecovered, false));
        if (!leadStopLearningCommit(learningBatch)) {
          LOG_LN("learning save failed - unchanged items retained, mirror move complete");
        }

        completeTargetSync();
        if (completedOperation == ControlOperation::ReverseMove) {
          reverseAutoCompleted = true;
          setSensorMode(MirrorSensorMode::Idle);
        } else if (completedOperation == ControlOperation::NormalReturn) {
          normalReturnRequested = false;
          unlockAutomationSession();
          setSensorMode(MirrorSensorMode::Idle);
          normalLearningAllowed = !normalSyncRequested;
        } else if (completedOperation == ControlOperation::NormalMove) {
          normalSyncRequested = false;
          normalLearningAllowed = true;
          setSensorMode(MirrorSensorMode::Idle);
        }
      }
    }

    vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
  }
}

} // namespace

// 자동설정에서도 같은 타이머와 정해진 송신 프레임 수를 사용한다.
bool mirrorAutoTuneTxPending() {
  portENTER_CRITICAL(&g_mirrorControlMux);
  const bool pending = g_controlState.correctionInFlight;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  return pending;
}

void mirrorAutoTuneStop() {
  stopTimerAndSetStage(MirrorControlStage::Idle);
}

void mirrorAutoTuneDrive(MirrorMoveCommand command, uint8_t frames) {
  const bool left =
      command == MirrorMoveCommand::LeftMirrorUp || command == MirrorMoveCommand::LeftMirrorDown ||
      command == MirrorMoveCommand::LeftMirrorLeft || command == MirrorMoveCommand::LeftMirrorRight;
  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.stage = MirrorControlStage::Idle;
  g_controlState.correctionMode = true;
  g_controlState.autoTunePair = false;
  g_controlState.leftCommand = g_controlState.rightCommand = command;
  g_controlState.leftFramesRemaining = left ? frames : 0;
  g_controlState.rightFramesRemaining = left ? 0 : frames;
  g_controlState.sideCorrection[left ? 0 : 1] = true;
  g_controlState.leftFrameEnabled = left && frames;
  g_controlState.rightFrameEnabled = !left && frames;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  startTimerIfStopped();
}

void mirrorAutoTuneDrivePair(MirrorMoveCommand leftCommand, MirrorMoveCommand rightCommand,
                             uint8_t leftFrames, uint8_t rightFrames, bool firstLeft) {
  portENTER_CRITICAL(&g_mirrorControlMux);
  g_controlState.stage = MirrorControlStage::Idle;
  g_controlState.correctionMode = true;
  g_controlState.autoTunePair = true;
  g_controlState.nextAutoTuneLeft = firstLeft;
  g_controlState.leftCommand = leftCommand;
  g_controlState.rightCommand = rightCommand;
  g_controlState.leftFramesRemaining = leftFrames;
  g_controlState.rightFramesRemaining = rightFrames;
  g_controlState.sideCorrection[0] = g_controlState.sideCorrection[1] = true;
  g_controlState.leftFrameEnabled = leftFrames != 0;
  g_controlState.rightFrameEnabled = rightFrames != 0;
  ++g_controlState.timerGeneration;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  startTimerIfStopped();
}

// 미러 위치제어 모듈을 한 번 초기화한다.
// 1us 해상도의 하드웨어 타이머를 만들고 자동재장전 알람을 설정한 뒤,
// CAN 송신 전용 태스크와 상태제어 태스크를 Core 1에 생성한다.
// 타이머 알람은 여기서 설정만 하며 조건이 맞을 때 시작된다.
bool mirrorControlBegin() {
  if (g_mirrorControlTaskHandle || g_mirrorTxTaskHandle) {
    return true;
  }

  if (!autoTuneControlService()) {
    if (!leadStopLearningBegin()) {
      LOG_LN("learning unavailable - using configured base lead-stop values only");
    }

    // 부팅 시 NVS 목표를 먼저 읽는다. 현재 센서값으로 저장값을 덮어쓰지 않는다.
    for (uint8_t index = 0; index < MIRROR_PROFILE_COUNT; ++index) {
      if (!mirrorPositionStorageLoad(static_cast<MirrorProfileId>(index),
                                     g_profileMemories[index])) {
        LOG_LN("mirror profile NVS load failed");
        return false;
      }
    }
    syncPublicTargetProfile();
  } // 자동설정으로 부팅하면 위치를 읽거나 저장하지 않고 학습 보정값도 적용하지 않는다.

  // 예전 프로젝트와 동일하게 80MHz / 80 = 1MHz, 즉 타이머 1카운트=1us다.
  g_mirrorHardwareTimer = timerBegin(MIRROR_HARDWARE_TIMER_NUMBER, 80, true);
  if (!g_mirrorHardwareTimer) {
    LOG_LN("mirror hardware timer creation failed");
    return false;
  }
  timerAttachInterrupt(g_mirrorHardwareTimer, &onMirrorHardwareTimer, true);
  timerAlarmWrite(g_mirrorHardwareTimer, mirrorTuning().slotMs * 1000ULL, true);

  BaseType_t taskResult =
      xTaskCreatePinnedToCore(mirrorTxTask, "mirrorTx", MIRROR_TX_TASK_STACK, nullptr,
                              MIRROR_TX_TASK_PRIORITY, &g_mirrorTxTaskHandle, MIRROR_TASK_CORE);
  if (taskResult != pdPASS) {
    LOG_LN("mirror TX task creation failed");
    timerDetachInterrupt(g_mirrorHardwareTimer);
    timerEnd(g_mirrorHardwareTimer);
    g_mirrorHardwareTimer = nullptr;
    return false;
  }

  taskResult = xTaskCreatePinnedToCore(
      mirrorControlTask, "mirrorControl", MIRROR_CONTROL_TASK_STACK, nullptr,
      MIRROR_CONTROL_TASK_PRIORITY, &g_mirrorControlTaskHandle, MIRROR_TASK_CORE);
  if (taskResult != pdPASS) {
    LOG_LN("mirror control task creation failed");
    vTaskDelete(g_mirrorTxTaskHandle);
    g_mirrorTxTaskHandle = nullptr;
    timerDetachInterrupt(g_mirrorHardwareTimer);
    timerEnd(g_mirrorHardwareTimer);
    g_mirrorHardwareTimer = nullptr;
    return false;
  }

  LOG("mirror controller ready: slot=%lums, each mirror=%lums",
      static_cast<unsigned long>(mirrorTuning().slotMs),
      static_cast<unsigned long>(mirrorTuning().slotMs * 2U));
  return true;
}

// 다른 태스크가 디버깅 또는 상태표시에 사용할 수 있도록 공유 제어상태의 복사본을 반환한다.
// 구조체를 복사하는 짧은 순간만 portMUX를 잠그므로 송신 타이밍에 주는 영향을 최소화한다.
MirrorControlSnapshot mirrorControlGetSnapshot() {
  MirrorControlSnapshot snapshot{};
  portENTER_CRITICAL(&g_mirrorControlMux);
  snapshot.automationEnabled = g_controlState.automationEnabled;
  snapshot.timerRunning = g_controlState.timerRunning;
  snapshot.requestedPose = g_controlState.requestedPose;
  snapshot.stage = g_controlState.stage;
  snapshot.leftFrameEnabled = g_controlState.leftFrameEnabled;
  snapshot.rightFrameEnabled = g_controlState.rightFrameEnabled;
  snapshot.sentFrameCount = g_controlState.sentFrameCount;
  snapshot.skippedSlotCount = g_controlState.skippedSlotCount;
  snapshot.droppedFrameCount = g_controlState.droppedFrameCount;
  portEXIT_CRITICAL(&g_mirrorControlMux);
  return snapshot;
}
