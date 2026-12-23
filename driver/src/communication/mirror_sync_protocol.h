#pragma once
#include <stddef.h>
#include <stdint.h>

// 새 Master와 향후 Slave가 공유하는 단일 패킷 규격.
// 리틀 엔디언으로 패킹한 정수와 마이크로초 단위 시각을 사용하며 포인터와 bool은 제외한다.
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
  uint32_t effectiveCycle;  // 첫 IDLE 슬롯이며 즉시 ACTIVE/AP로 전환할 때는 현재 회차이다.
  uint16_t idlePeriodMs;
  uint16_t activePeriodMs;
  uint16_t slaveLeadUs;
  uint16_t reserved;
  uint64_t masterTxUs;     // API 큐에 등록한 시각으로 실제 무선 송신 시각과 다르다.
  uint64_t nextWakeUs;     // Master 시계 기준이다. 사용 전에 Slave 시계 기준으로 변환한다.
  uint32_t priorCommitSequence;
  uint32_t priorCommitCycle;
};

struct __attribute__((packed)) MirrorSyncSampleAck {
  MirrorSyncHeader header;  // session, sequence, config, mode, flags를 그대로 회신한다.
  uint32_t cycle;
  uint32_t slaveBootId;     // Slave가 부팅할 때마다 0이 아닌 무작위 ID를 새로 생성한다.
  uint32_t sampleSequence;  // 중복 SYNC에 응답하기 위해 보관한 ADC 샘플 식별 정보.
  uint32_t appliedSequence;
  uint32_t appliedCycle;
  uint16_t appliedConfig;
  MirrorSyncMode appliedMode;
  uint8_t validMask;
  uint16_t horizontalMv;
  uint16_t verticalMv;
  uint64_t slaveReceiveUs;
  uint64_t slaveSendUs;
  uint64_t echoedMasterTxUs; // 응답 대상인 SYNC 시도의 식별 정보를 그대로 회신한다.
};

struct __attribute__((packed)) MirrorSyncCommit {
  MirrorSyncHeader header;
  uint32_t cycle;
  uint32_t effectiveCycle;
  uint64_t nextWakeUs;
  uint64_t masterTxUs;
  int64_t slaveMinusMasterUs; // 네 개의 시각으로 추정한 시계 차이이며 정확한 참값은 아니다.
  uint32_t roundTripUs;       // Slave의 기상 여유 시간과 필터 정책에 사용하는 상한값.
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
  MirrorSyncHeader header;  // ACTIVE 전용이며 sequence는 적용된 Commit의 시퀀스 번호이다.
  uint32_t cycle;
  uint32_t slaveBootId;
  uint32_t sampleSequence;
  uint32_t appliedSequence;
  uint16_t horizontalMv;
  uint16_t verticalMv;
  uint8_t validMask;
  uint8_t reserved[3];
  uint64_t sampleAtUs;      // Slave 자체 시계 기준이므로 Master 시각과 직접 비교하지 않는다.
};

struct __attribute__((packed)) MirrorSyncResync {
  MirrorSyncHeader header;  // mode=RECOVERY, session은 마지막으로 확인한 세션 또는 0이다.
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
