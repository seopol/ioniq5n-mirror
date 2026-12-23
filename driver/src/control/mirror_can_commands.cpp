#include "mirror_can_commands.h"

#include <string.h>

#include "../communication/can_bus.h"
#include "../system/debug_log.h"

namespace {

// enum을 강제로 잘못 변환해서 전달한 경우에도 임의 CAN 명령을 보내지 않는다.
bool isKnownCommand(MirrorMoveCommand command) {
  switch (command) {
    case MirrorMoveCommand::LeftMirrorUp:
    case MirrorMoveCommand::LeftMirrorDown:
    case MirrorMoveCommand::LeftMirrorLeft:
    case MirrorMoveCommand::LeftMirrorRight:
    case MirrorMoveCommand::RightMirrorUp:
    case MirrorMoveCommand::RightMirrorDown:
    case MirrorMoveCommand::RightMirrorLeft:
    case MirrorMoveCommand::RightMirrorRight:
      return true;
  }

  return false;
}

}  // namespace

bool mirrorBuildMoveFrame(MirrorMoveCommand command,
                          twai_message_t &frame) {
  if (!isKnownCommand(command)) {
    return false;
  }

  // 구조체 전체를 먼저 0으로 초기화하면 표준 데이터 프레임이 된다.
  // extd=0: 표준 11비트 ID, rtr=0: 데이터 프레임
  memset(&frame, 0, sizeof(frame));
  frame.identifier = CAN_ID_MIRROR_STD;
  frame.data_length_code = MIRROR_FRAME_DLC;
  frame.data[MIRROR_COMMAND_BYTE_INDEX] = static_cast<uint8_t>(command);
  frame.data[MIRROR_FIXED_BYTE_INDEX] = MIRROR_FIXED_BYTE_VALUE;
  return true;
}

esp_err_t mirrorSendMoveCommand(MirrorMoveCommand command,
                                TickType_t waitTicks) {
  twai_message_t frame{};
  if (!mirrorBuildMoveFrame(command, frame)) {
    LOG("invalid mirror command: 0x%02X", static_cast<uint8_t>(command));
    return ESP_ERR_INVALID_ARG;
  }

  const esp_err_t result = canBusTransmit(frame, waitTicks);
  if (result != ESP_OK) {
    LOG("mirror TX failed: command=0x%02X error=%d",
        static_cast<uint8_t>(command), result);
  }
  return result;
}
