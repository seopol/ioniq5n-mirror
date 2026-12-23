#pragma once
#include <Arduino.h>
#include "mirror_sync_protocol.h"
struct PassengerMirrorSensorSnapshot;

namespace slave_radio {
bool begin();
// 외부에 알리는 정상 연결 상태는 예약된 무선 절전 중에도 유지한다.
// 최초 연결은 CommitAck 송신이 성공적으로 완료된 뒤 확정한다.
bool isOnline();
void sampleReady();
void fillSnapshot(PassengerMirrorSensorSnapshot &snapshot);
bool handleCommand(const char *line);
}
