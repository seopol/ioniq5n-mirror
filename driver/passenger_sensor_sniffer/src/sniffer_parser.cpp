#include "sniffer_parser.h"
#include <cstring>

namespace sniffer {
namespace {
constexpr uint8_t ESPRESSIF_OUI[3] = {0x18, 0xFE, 0x34};

bool decodePayload(const uint8_t *bytes, size_t length, SensorSample &out) {
  if (length < sizeof(MirrorSyncHeader)) return false;
  MirrorSyncHeader header{};
  std::memcpy(&header, bytes, sizeof(header));
  if (header.magic != MIRROR_SYNC_MAGIC || header.protocolVersion != MIRROR_SYNC_VERSION ||
      !header.sessionId || !header.sequence || !header.configVersion ||
      (header.flags & ~MIRROR_SYNC_FLAGS)) return false;

  SensorSample sample{};
  sample.sessionId = header.sessionId;
  sample.mode = header.mode;
  if (header.messageType == MirrorSyncType::SampleAck) {
    if (length != sizeof(MirrorSyncSampleAck) ||
        (header.mode != MirrorSyncMode::Idle && header.mode != MirrorSyncMode::Active)) return false;
    MirrorSyncSampleAck packet{};
    std::memcpy(&packet, bytes, sizeof(packet));
    sample.horizontalMv = packet.horizontalMv;
    sample.verticalMv = packet.verticalMv;
    sample.validMask = packet.validMask;
    sample.bootId = packet.slaveBootId;
    sample.sequence = packet.sampleSequence;
  } else if (header.messageType == MirrorSyncType::Sensor) {
    if (length != sizeof(MirrorSyncSensor) || header.mode != MirrorSyncMode::Active ||
        header.flags) return false;
    MirrorSyncSensor packet{};
    std::memcpy(&packet, bytes, sizeof(packet));
    if (packet.appliedSequence != header.sequence ||
        packet.reserved[0] || packet.reserved[1] || packet.reserved[2]) return false;
    sample.horizontalMv = packet.horizontalMv;
    sample.verticalMv = packet.verticalMv;
    sample.validMask = packet.validMask;
    sample.bootId = packet.slaveBootId;
    sample.sequence = packet.sampleSequence;
  } else {
    return false;
  }
  if (!sample.bootId || (sample.validMask & ~(MIRROR_SYNC_VALID_H | MIRROR_SYNC_VALID_V))) return false;
  // Preserve even 0mV/out-of-range readings: diagnosing them is this tool's purpose.
  out = sample;
  return true;
}
}  // namespace

bool decodePassengerFrame(const uint8_t *frame, size_t length,
                          const uint8_t passengerMac[6], SensorSample &sample) {
  constexpr size_t MAC_HEADER_SIZE = 24;
  constexpr size_t ACTION_PREFIX_SIZE = 8; // Category + OUI + Random Value.
  if (!frame || !passengerMac || length < MAC_HEADER_SIZE + ACTION_PREFIX_SIZE + 2) return false;
  const uint16_t control = static_cast<uint16_t>(frame[0]) |
      static_cast<uint16_t>(static_cast<uint16_t>(frame[1]) << 8);
  // ESP-NOW uses a normal 24-byte Action header: no DS, fragments, encryption, HT Control.
  if ((control & 0x00FFU) != 0x00D0U || (control & 0xC700U) || (frame[22] & 0x0FU)) return false;
  if (std::memcmp(frame + 10, passengerMac, 6) != 0) return false;
  if (frame[24] != 127 || std::memcmp(frame + 25, ESPRESSIF_OUI, 3) != 0) return false;

  size_t offset = MAC_HEADER_SIZE + ACTION_PREFIX_SIZE;
  while (offset + 2 <= length) {
    const uint8_t elementId = frame[offset];
    const size_t elementLength = frame[offset + 1];
    if (elementLength > length - offset - 2) return false;
    const uint8_t *element = frame + offset + 2;
    // Installed Arduino 2.0.17 boards use ESP-NOW vendor IE version 1.
    // This is distinct from the mirror application's protocol version 2.
    if (elementId == 221 && elementLength >= 5 &&
        std::memcmp(element, ESPRESSIF_OUI, 3) == 0 && element[3] == 4 &&
        (element[4] & 0x0FU) == 1) {
      return decodePayload(element + 5, elementLength - 5, sample);
    }
    offset += elementLength + 2;
  }
  return false;
}

bool SampleTracker::accept(const SensorSample &sample) {
  if (known_ && sample.sessionId == session_ && sample.bootId == boot_) {
    const uint32_t advance = sample.sequence - sequence_;
    if (!advance || advance >= 0x80000000U) return false;
  }
  known_ = true;
  session_ = sample.sessionId;
  boot_ = sample.bootId;
  sequence_ = sample.sequence;
  return true;
}
}  // namespace sniffer
