#pragma once
#include <stddef.h>
#include <stdint.h>
#include "mirror_sync_protocol.h"

namespace sniffer {
struct SensorSample {
  uint16_t horizontalMv = 0;
  uint16_t verticalMv = 0;
  uint8_t validMask = 0;
  MirrorSyncMode mode = MirrorSyncMode::Idle;
  uint32_t sessionId = 0;
  uint32_t bootId = 0;
  uint32_t sequence = 0;
};

// An 802.11 management frame beginning at Frame Control, WITHOUT its four-byte FCS.
// Only the configured sender's unencrypted ESP-NOW SampleAck/Sensor is accepted.
bool decodePassengerFrame(const uint8_t *frame, size_t length,
                          const uint8_t passengerMac[6], SensorSample &sample);

class SampleTracker {
 public:
  // Equal voltages with a NEW sequence are accepted. Retries/older samples are not.
  bool accept(const SensorSample &sample);

 private:
  bool known_ = false;
  uint32_t session_ = 0;
  uint32_t boot_ = 0;
  uint32_t sequence_ = 0;
};
}  // namespace sniffer
