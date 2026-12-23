#pragma once
#include "mirror_sync_protocol.h"

// 로컬 제어 API용 이름이다. 모든 무선 패킷은 위의 프로토콜 v2를 사용한다.
enum class MirrorSensorCommand : uint8_t { SetTransmitPeriod = 1, EnterApMode = 2 };
constexpr uint8_t MIRROR_SENSOR_HORIZONTAL_VALID = MIRROR_SYNC_VALID_H;
constexpr uint8_t MIRROR_SENSOR_VERTICAL_VALID = MIRROR_SYNC_VALID_V;
