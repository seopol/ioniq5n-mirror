#include "../src/communication/master_radio_policy.h"

static_assert(masterRadioLatestDue(500000, 500080, 500000) == 500000, "No cumulative drift");
static_assert(masterRadioLatestDue(500000, 2100000, 500000) == 2000000, "Coalesce missed slots");
static_assert(masterRadioNextSlot(1000000, 1499000, 500000) == 1500000, "Next agreed slot");
static_assert(masterRadioNextSlot(1000000, 1500000, 500000) == 2000000, "No replay at boundary");
static_assert(masterRadioNextSlot(9000000000LL, 9000000123LL, 500000) == 9000500000LL, "64-bit clock");
static_assert(!masterRadioTransactionConfirmed(true, false, false), "MAC success is not Commit applied");
static_assert(!masterRadioTransactionConfirmed(true, true, true), "Do not sleep before send completion");
static_assert(!masterRadioTransactionConfirmed(false, true, false), "Unsolicited CommitAck cannot confirm");
static_assert(masterRadioTransactionConfirmed(true, true, false), "Commit applied and send drained");
static_assert(masterRadioMayRelease(true, false, false, false, false, true, false), "Confirmed Idle releases");
static_assert(!masterRadioMayRelease(false, false, false, false, false, true, false), "No unmatched release");
static_assert(!masterRadioMayRelease(true, true, false, false, false, true, false), "Pending TX");
static_assert(!masterRadioMayRelease(true, false, true, false, false, true, false), "Pending transaction");
static_assert(!masterRadioMayRelease(true, false, false, true, false, true, false), "Active request wins");
static_assert(!masterRadioMayRelease(true, false, false, false, true, true, false), "External hold");
static_assert(!masterRadioMayRelease(true, false, false, false, false, false, false), "Active stays awake");
static_assert(!masterRadioMayRelease(true, false, false, false, false, true, true), "Recovery stays awake");
static_assert(masterRadioSequenceNewer(0, 0xFFFFFFFFU), "Sequence wrap");
static_assert(!masterRadioSequenceNewer(11, 12), "Previous sample is stale");
static_assert(!masterRadioSequenceNewer(12, 12), "Duplicate sample is stale");
constexpr MirrorSyncRequest sync = {
  {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Sync, 123, 7, 1, MirrorSyncMode::Active, 1},
  4, 5, 500, 20, 3000, 0, 1000, 500000, 6, 4
};
constexpr MirrorSyncCommitAck good = {
  {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::CommitAck, 123, 7, 1, MirrorSyncMode::Active, 1},
  4, 42, 7, 5, 1, MirrorSyncMode::Active, 0
};
static_assert(masterRadioCommitMatches(good, sync, 42), "Exact application confirmation");
constexpr bool invalidCommit(unsigned what) {
  auto ack = good;
  if (what == 0) ack.header.sessionId++;
  if (what == 1) ack.header.sequence--;
  if (what == 2) ack.header.configVersion++;
  if (what == 3) ack.header.mode = MirrorSyncMode::Idle;
  if (what == 4) ack.header.flags = 0;
  if (what == 5) ack.slaveBootId++;
  if (what == 6) ack.appliedSequence--;
  if (what == 7) ack.appliedCycle--;
  if (what == 8) ack.appliedConfig++;
  if (what == 9) ack.appliedMode = MirrorSyncMode::Idle;
  if (what == 10) ack.header.protocolVersion--;
  if (what == 11) ack.cycle--;
  return !masterRadioCommitMatches(ack, sync, 42);
}
static_assert(invalidCommit(0) && invalidCommit(1) && invalidCommit(2) && invalidCommit(3), "Session/sequence/config/mode gate");
static_assert(invalidCommit(4) && invalidCommit(5) && invalidCommit(6) && invalidCommit(7), "Flags/boot/applied sequence/cycle gate");
static_assert(invalidCommit(8) && invalidCommit(9) && invalidCommit(10) && invalidCommit(11), "Applied config/mode/version/cycle gate");
constexpr auto clockSample = masterRadioEstimateClock(1000, 201150, 201250, 1400, 20000);
static_assert(clockSample.valid && clockSample.offsetUs == 200000 && clockSample.rttUs == 300, "Independent-clock NTP calculation");
static_assert(!masterRadioEstimateClock(1000, 201250, 201150, 1400, 20000).valid, "Bad Slave timestamp ordering");
static_assert(!masterRadioEstimateClock(1000, 201150, 201250, 50000, 20000).valid, "Delayed sample cannot shift schedule");
static_assert(!masterRadioEstimateClock(1000, UINT64_MAX, UINT64_MAX, 1400, 20000).valid, "Overflow input rejected");
static_assert(masterRadioFilterClock({201000, 300, true}, true, 200000, 300, 3000, 3000, 500).offsetUs == 200500, "Bound offset correction");
static_assert(!masterRadioFilterClock({210000, 300, true}, true, 200000, 300, 3000, 3000, 500).valid, "Offset outlier rejected");
static_assert(!masterRadioFilterClock({200100, 5000, true}, true, 200000, 300, 3000, 3000, 500).valid, "RTT outlier rejected");
static_assert(masterRadioFilterClock({210000, 300, true}, false, 200000, 300, 3000, 3000, 500).offsetUs == 210000, "Recovery may establish a fresh clock epoch");
