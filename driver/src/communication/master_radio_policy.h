#pragma once
#include "mirror_sync_protocol.h"

constexpr bool masterRadioSequenceNewer(uint32_t value, uint32_t previous) {
  return static_cast<int32_t>(value - previous) > 0;
}

constexpr int64_t masterRadioLatestDue(int64_t next, int64_t now, int64_t period) {
  return now <= next ? next : next + ((now - next) / period) * period;
}

constexpr int64_t masterRadioNextSlot(int64_t epoch, int64_t now, int64_t period) {
  return now < epoch ? epoch : epoch + ((now - epoch) / period + 1) * period;
}

constexpr bool masterRadioHeaderMatches(const MirrorSyncHeader &h, MirrorSyncType type,
                                        uint32_t session, uint32_t sequence, MirrorSyncMode mode,
                                        uint16_t config, uint8_t flags) {
  return h.magic == MIRROR_SYNC_MAGIC && h.protocolVersion == MIRROR_SYNC_VERSION &&
         h.messageType == type && h.sessionId == session && h.sequence == sequence &&
         h.mode == mode && h.configVersion == config && h.flags == flags;
}

constexpr bool masterRadioCommitMatches(const MirrorSyncCommitAck &ack,
                                        const MirrorSyncRequest &sync, uint32_t bootId) {
  return masterRadioHeaderMatches(ack.header, MirrorSyncType::CommitAck, sync.header.sessionId,
                                  sync.header.sequence, sync.header.mode, sync.header.configVersion,
                                  sync.header.flags) &&
         ack.slaveBootId == bootId && bootId && ack.cycle == sync.cycle &&
         ack.appliedSequence == sync.header.sequence && ack.appliedCycle == sync.effectiveCycle &&
         ack.appliedConfig == sync.header.configVersion && ack.appliedMode == sync.header.mode &&
         ack.reserved == 0;
}

constexpr bool masterRadioMayRelease(bool held, bool txPending, bool transaction,
                                     bool requestPending, bool externalHold, bool idleConfirmed,
                                     bool recovery) {
  return held && !txPending && !transaction && !requestPending && !externalHold && idleConfirmed &&
         !recovery;
}

struct MasterClockEstimate {
  int64_t offsetUs;
  int64_t rttUs;
  bool valid;
};

constexpr bool masterRadioTransactionConfirmed(bool commitEnqueued, bool commitAck,
                                               bool txPending) {
  return commitEnqueued && commitAck && !txPending;
}

constexpr MasterClockEstimate masterRadioFilterClock(MasterClockEstimate value, bool stable,
                                                     int64_t previousOffset, int64_t minRtt,
                                                     int64_t outlier, int64_t rttMargin,
                                                     int64_t maxStep) {
  if (!value.valid || !stable)
    return value;
  const int64_t delta = value.offsetUs - previousOffset;
  if (delta > outlier || delta < -outlier || value.rttUs > minRtt + rttMargin)
    return {0, value.rttUs, false};
  return {previousOffset + (delta > maxStep    ? maxStep
                            : delta < -maxStep ? -maxStep
                                               : delta),
          value.rttUs, true};
}

// C++14 constexpr를 사용해 정적 테스트에서도 같은 계산을 검증한다.
constexpr MasterClockEstimate masterRadioEstimateClock(int64_t t1, uint64_t t2, uint64_t t3,
                                                       int64_t t4, int64_t maxRttUs) {
  constexpr uint64_t limit = 0x1FFFFFFFFFFFFFULL;
  if (t1 < 0 || t4 < t1 || t2 > limit || t3 > limit || t3 < t2)
    return {0, 0, false};
  const int64_t process = static_cast<int64_t>(t3 - t2);
  const int64_t rtt = (t4 - t1) - process;
  if (rtt < 0 || rtt > maxRttUs)
    return {0, rtt, false};
  return {(static_cast<int64_t>(t2) - t1 + static_cast<int64_t>(t3) - t4) / 2, rtt, true};
}
