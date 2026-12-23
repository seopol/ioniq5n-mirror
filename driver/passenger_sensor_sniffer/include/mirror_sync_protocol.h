#pragma once
#include <stddef.h>
#include <stdint.h>

// Single shared wire contract for the new Master and the forthcoming Slave.
// Little-endian packed integers, microsecond timestamps, no pointers/bools.
constexpr uint16_t MIRROR_SYNC_MAGIC = 0x5359;
constexpr uint8_t MIRROR_SYNC_VERSION = 2;
constexpr uint8_t MIRROR_SYNC_TRANSITION = 1U << 0;
constexpr uint8_t MIRROR_SYNC_RECOVERY = 1U << 1;
constexpr uint8_t MIRROR_SYNC_FLAGS = MIRROR_SYNC_TRANSITION | MIRROR_SYNC_RECOVERY;
constexpr uint8_t MIRROR_SYNC_VALID_H = 1U << 0;
constexpr uint8_t MIRROR_SYNC_VALID_V = 1U << 1;

enum class MirrorSyncType : uint8_t {
  Sync = 1, SampleAck = 2, Commit = 3, CommitAck = 4, Sensor = 5, Resync = 6
};
enum class MirrorSyncMode : uint8_t { Idle = 0, Active = 1, Recovery = 2, Ap = 3 };

struct __attribute__((packed)) MirrorSyncHeader {
  uint16_t magic;
  uint8_t protocolVersion;
  MirrorSyncType messageType;
  uint32_t sessionId;
  uint32_t sequence;
  uint16_t configVersion;
  MirrorSyncMode mode;
  uint8_t flags;
};

struct __attribute__((packed)) MirrorSyncRequest {
  MirrorSyncHeader header;
  uint32_t cycle;
  uint32_t effectiveCycle;  // First IDLE slot; current cycle for immediate ACTIVE/AP.
  uint16_t idlePeriodMs;
  uint16_t activePeriodMs;
  uint16_t slaveLeadUs;
  uint16_t reserved;
  uint64_t masterTxUs;     // API enqueue timestamp; NOT physical on-air time.
  uint64_t nextWakeUs;     // Master clock. Translate to Slave clock before use.
  uint32_t priorCommitSequence;
  uint32_t priorCommitCycle;
};

struct __attribute__((packed)) MirrorSyncSampleAck {
  MirrorSyncHeader header;  // Echo session, sequence, config, mode and flags.
  uint32_t cycle;
  uint32_t slaveBootId;     // Fresh nonzero random ID on every Slave boot.
  uint32_t sampleSequence;  // Cached ADC sample identity for duplicate SYNC.
  uint32_t appliedSequence;
  uint32_t appliedCycle;
  uint16_t appliedConfig;
  MirrorSyncMode appliedMode;
  uint8_t validMask;
  uint16_t horizontalMv;
  uint16_t verticalMv;
  uint64_t slaveReceiveUs;
  uint64_t slaveSendUs;
  uint64_t echoedMasterTxUs; // Echo the particular SYNC attempt being answered.
};

struct __attribute__((packed)) MirrorSyncCommit {
  MirrorSyncHeader header;
  uint32_t cycle;
  uint32_t effectiveCycle;
  uint64_t nextWakeUs;
  uint64_t masterTxUs;
  int64_t slaveMinusMasterUs; // Four-timestamp offset estimate, NOT absolute truth.
  uint32_t roundTripUs;      // Upper-bound input for Slave guard/filter policy.
  uint32_t sampleSequence;
};

struct __attribute__((packed)) MirrorSyncCommitAck {
  MirrorSyncHeader header;
  uint32_t cycle;
  uint32_t slaveBootId;
  uint32_t appliedSequence;
  uint32_t appliedCycle;
  uint16_t appliedConfig;
  MirrorSyncMode appliedMode;
  uint8_t reserved;
};

struct __attribute__((packed)) MirrorSyncSensor {
  MirrorSyncHeader header;  // ACTIVE only; sequence = applied Commit sequence.
  uint32_t cycle;
  uint32_t slaveBootId;
  uint32_t sampleSequence;
  uint32_t appliedSequence;
  uint16_t horizontalMv;
  uint16_t verticalMv;
  uint8_t validMask;
  uint8_t reserved[3];
  uint64_t sampleAtUs;      // Slave-local clock; do not compare directly to Master.
};

struct __attribute__((packed)) MirrorSyncResync {
  MirrorSyncHeader header;  // mode=RECOVERY, session=last known session or 0.
  uint32_t slaveBootId;
  uint32_t appliedSequence;
  uint32_t appliedCycle;
  uint16_t appliedConfig;
  MirrorSyncMode appliedMode;
  uint8_t reason;
  uint64_t slaveNowUs;
};

constexpr size_t MIRROR_SYNC_MAX_PACKET = sizeof(MirrorSyncSampleAck);
static_assert(sizeof(MirrorSyncHeader) == 16, "Wire header size");
static_assert(sizeof(MirrorSyncRequest) == 56, "Wire SYNC size");
static_assert(sizeof(MirrorSyncSampleAck) == 68, "Wire SampleAck size");
static_assert(sizeof(MirrorSyncCommit) == 56, "Wire Commit size");
static_assert(sizeof(MirrorSyncCommitAck) == 36, "Wire CommitAck size");
static_assert(sizeof(MirrorSyncSensor) == 48, "Wire ACTIVE Sensor size");
static_assert(sizeof(MirrorSyncResync) == 40, "Wire Resync size");
static_assert(MIRROR_SYNC_MAX_PACKET <= 250, "ESP-NOW payload limit");
static_assert(offsetof(MirrorSyncRequest, masterTxUs) == 32, "SYNC timestamp offset");
