#pragma once

#include <Arduino.h>
#include <driver/twai.h>

#include "../mirror_config.h"

// ============================================================================
// 좌·우 미러를 움직이는 CAN 명령
// ============================================================================
// 각 값은 표준 ID 0x401 프레임의 data[3]에 들어가는 실제 명령값이다.
// enum class를 사용해 다른 숫자를 실수로 명령 함수에 넣는 것을 줄인다.
enum class MirrorMoveCommand : uint8_t {
  LeftMirrorUp = MIRROR_COMMAND_LEFT_UP,
  LeftMirrorDown = MIRROR_COMMAND_LEFT_DOWN,
  LeftMirrorLeft = MIRROR_COMMAND_LEFT_LEFT,
  LeftMirrorRight = MIRROR_COMMAND_LEFT_RIGHT,

  RightMirrorUp = MIRROR_COMMAND_RIGHT_UP,
  RightMirrorDown = MIRROR_COMMAND_RIGHT_DOWN,
  RightMirrorLeft = MIRROR_COMMAND_RIGHT_LEFT,
  RightMirrorRight = MIRROR_COMMAND_RIGHT_RIGHT,
};

// 선택한 미러 동작을 표준 ID 0x401, DLC 8의 TWAI 프레임으로 만든다.
// 성공하면 frame에 완성된 프레임을 저장하고 true를 반환한다.
bool mirrorBuildMoveFrame(MirrorMoveCommand command,
                          twai_message_t &frame);

// 프레임을 만든 뒤 공통 CAN 송신 함수를 통해 즉시 송신 큐에 넣는다.
// 기본 waitTicks=0은 송신 큐가 가득 찼을 때 기다리지 않는 설정이다.
// 향후 하드웨어 타이머가 깨우는 CAN 송신 전용 태스크에서 사용할 수 있다.
esp_err_t mirrorSendMoveCommand(MirrorMoveCommand command,
                                TickType_t waitTicks = 0);
