#pragma once
#include "mirror_sync_protocol.h"
constexpr bool slaveSequenceNewer(uint32_t value, uint32_t old) {
  return static_cast<int32_t>(value - old) > 0;
}
constexpr bool slaveSameHeader(const MirrorSyncHeader &a, const MirrorSyncHeader &b) {
  return a.sessionId == b.sessionId && a.sequence == b.sequence &&
      a.configVersion == b.configVersion && a.mode == b.mode && a.flags == b.flags;
}
constexpr bool slaveSameSync(const MirrorSyncRequest &a, const MirrorSyncRequest &b) {
  return slaveSameHeader(a.header, b.header) && a.cycle == b.cycle &&
      a.effectiveCycle == b.effectiveCycle && a.idlePeriodMs == b.idlePeriodMs &&
      a.activePeriodMs == b.activePeriodMs && a.slaveLeadUs == b.slaveLeadUs &&
      a.nextWakeUs == b.nextWakeUs && a.priorCommitSequence == b.priorCommitSequence &&
      a.priorCommitCycle == b.priorCommitCycle;
}
constexpr bool slaveMaySleep(bool held, bool idle, bool installed, bool txPending,
                             bool ackRequired, bool waitingCommit, bool sampleQueued) {
  return held && idle && installed && !txPending && !ackRequired && !waitingCommit && !sampleQueued;
}
constexpr bool slaveCommitMatches(const MirrorSyncCommit &c, const MirrorSyncRequest &s, uint32_t sample) {
  return slaveSameHeader(c.header, s.header) && c.cycle == s.cycle &&
      c.effectiveCycle == s.effectiveCycle && c.nextWakeUs == s.nextWakeUs &&
      c.sampleSequence == sample;
}
