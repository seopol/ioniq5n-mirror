#pragma once

#include "mirror_can_commands.h"

// ADC 측정값, 저장 목표값, 학습값은 모두 원래 전압 기준으로 유지한다.
// 물리적 이동 명령과 전압 증감 방향의 대응 관계만 달라진다.
constexpr bool mirrorPositiveCommandIncreasesVoltage(bool left, bool vertical) {
  return left ? (vertical ? LEFT_UP_COMMAND_INCREASES_VOLTAGE
                          : LEFT_RIGHT_COMMAND_INCREASES_VOLTAGE)
              : (vertical ? RIGHT_UP_COMMAND_INCREASES_VOLTAGE
                          : RIGHT_RIGHT_COMMAND_INCREASES_VOLTAGE);
}

constexpr MirrorMoveCommand mirrorCommandForVoltageDirection(
    bool left, bool vertical, bool increasing) {
  const bool positive =
      increasing == mirrorPositiveCommandIncreasesVoltage(left, vertical);
  if (vertical) {
    return left ? (positive ? MirrorMoveCommand::LeftMirrorUp : MirrorMoveCommand::LeftMirrorDown)
                : (positive ? MirrorMoveCommand::RightMirrorUp : MirrorMoveCommand::RightMirrorDown);
  }
  return left ? (positive ? MirrorMoveCommand::LeftMirrorRight : MirrorMoveCommand::LeftMirrorLeft)
              : (positive ? MirrorMoveCommand::RightMirrorRight : MirrorMoveCommand::RightMirrorLeft);
}

constexpr bool mirrorCommandIncreasesVoltage(MirrorMoveCommand command) {
  switch (command) {
    case MirrorMoveCommand::LeftMirrorUp: return mirrorPositiveCommandIncreasesVoltage(true, true);
    case MirrorMoveCommand::LeftMirrorDown: return !mirrorPositiveCommandIncreasesVoltage(true, true);
    case MirrorMoveCommand::LeftMirrorRight: return mirrorPositiveCommandIncreasesVoltage(true, false);
    case MirrorMoveCommand::LeftMirrorLeft: return !mirrorPositiveCommandIncreasesVoltage(true, false);
    case MirrorMoveCommand::RightMirrorUp: return mirrorPositiveCommandIncreasesVoltage(false, true);
    case MirrorMoveCommand::RightMirrorDown: return !mirrorPositiveCommandIncreasesVoltage(false, true);
    case MirrorMoveCommand::RightMirrorRight: return mirrorPositiveCommandIncreasesVoltage(false, false);
    case MirrorMoveCommand::RightMirrorLeft: return !mirrorPositiveCommandIncreasesVoltage(false, false);
  }
  return false;
}
