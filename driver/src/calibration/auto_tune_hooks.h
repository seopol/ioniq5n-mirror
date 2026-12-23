#pragma once
#include <stdint.h>
enum class MirrorMoveCommand : uint8_t;
struct CanRxSnapshot;
struct MirrorSensorSnapshot;
// 데이터 생성 태스크를 시작하기 전에 부팅 시 한 번만 등록한다. 일반 동작 중에는 널 포인터이다.
using AutoTuneSampleSink = void (*)(bool, uint16_t, uint16_t, int64_t);
using AutoTuneTxSink = void (*)(MirrorMoveCommand, int, int64_t);
using AutoTuneControlService = void (*)(const CanRxSnapshot &, const MirrorSensorSnapshot &,
                                        int64_t);

inline AutoTuneSampleSink &autoTuneSampleSink() {
  static AutoTuneSampleSink p = nullptr;
  return p;
}

inline AutoTuneTxSink &autoTuneTxSink() {
  static AutoTuneTxSink p = nullptr;
  return p;
}

inline AutoTuneControlService &autoTuneControlService() {
  static AutoTuneControlService p = nullptr;
  return p;
}

// 연결 재시도를 포함한 양쪽 미러 동시 시험 구간 내내 true를 반환한다.
bool autoTunePassengerTrialActive();
// 제어 태스크용 API는 기존 프레임 수 제한 CAN 송신 코드와 함께 구현한다.
void mirrorAutoTuneDrive(MirrorMoveCommand command, uint8_t frames);
// 호출자는 다음 쌍을 설정하기 전에 이전 연속 송신을 중지하고 완료 처리를 마친다.
void mirrorAutoTuneDrivePair(MirrorMoveCommand leftCommand, MirrorMoveCommand rightCommand,
                             uint8_t leftFrames, uint8_t rightFrames, bool firstLeft);
void mirrorAutoTuneStop();
bool mirrorAutoTuneTxPending();
