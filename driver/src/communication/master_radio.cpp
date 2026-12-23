#include "master_radio.h"

#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <string.h>

#include "master_radio_config.h"
#include "master_radio_policy.h"
#include "../sensors/mirror_sensors.h"
#include "../calibration/auto_tune_hooks.h"

static_assert(SENSOR_PREPARATION_TIMEOUT_MS * 1000LL > MASTER_MODE_REQUEST_TIMEOUT_US,
              "Radio transition timeout must precede control preparation timeout");
static_assert(WIFI_STA_DISCONNECTED_PM_ENABLED,
              "Disconnected Wi-Fi PM must be enabled at initialization");

namespace {
constexpr uint32_t EV_REQUEST = 1, EV_SLOT = 2, EV_RX = 4, EV_TX = 8, EV_DEADLINE = 16;
constexpr int64_t NEVER = INT64_MAX / 2;
enum class Phase : uint8_t { None, Sample, Commit };
enum class Reason : uint8_t {
  Boot,
  Request,
  Complete,
  Timeout,
  PeerRestart,
  QueueError,
  TxLost,
  Transport,
  RfError,
  ActiveSilence,
  Resync
};

struct Request {
  MirrorSensorCommand command = MirrorSensorCommand::SetTransmitPeriod;
  uint16_t period = MIRROR_SENSOR_IDLE_PERIOD_MS;
  uint32_t id = 0;
  uint32_t generation = 0;
  int64_t atUs = 0;
};

struct RxEvent {
  int64_t atUs;
  uint16_t length;
  uint8_t bytes[MIRROR_SYNC_MAX_PACKET];
};

struct Trace {
  uint32_t sequence = 0, cycle = 0;
  int64_t plannedUs = 0, taskUs = 0, acquireStartUs = 0, acquireEndUs = 0;
  int64_t syncUs = 0, sampleUs = 0, commitUs = 0, commitAckUs = 0;
  int64_t completeUs = 0, releaseStartUs = 0, releaseEndUs = 0, nextWakeUs = 0;
  uint8_t syncAttempts = 0, commitAttempts = 0, outcome = 0;
};

struct Status {
  MirrorSyncMode state = MirrorSyncMode::Recovery, desired = MirrorSyncMode::Idle;
  Reason reason = Reason::Boot;
  Phase phase = Phase::None;
  uint32_t session = 0, cycle = 0, sequence = 0, bootId = 0, applied = 0;
  bool online = false, held = false, txPending = false, syncOk = false, sampleOk = false;
  bool commitOk = false, commitAckOk = false, clockValid = false;
  int acquireResult = ESP_OK, releaseResult = ESP_OK;
  uint32_t successful = 0, failed = 0, cancelled = 0, consecutive = 0;
  uint32_t retries = 0, recoveries = 0, reinitializations = 0, txErrors = 0;
  uint32_t queueErrors = 0, timerErrors = 0, missedSlots = 0, rejected = 0;
  uint32_t mismatch = 0, wakeCount = 0;
  uint32_t clockOutliers = 0;
  uint32_t searchWindows = 0;
  bool searchOpen = false;
  int64_t nextSearchUs = 0;
  uint64_t wakeDelaySumUs = 0, wakeDelayMaxUs = 0;
  int64_t offsetUs = 0, rttUs = 0, maxRttUs = 0;
  int64_t acquireStartUs = 0, acquireEndUs = 0, releaseStartUs = 0, releaseEndUs = 0;
};

struct Transaction {
  Phase phase = Phase::None;
  MirrorSyncRequest sync{};
  MirrorSyncSampleAck sample{};
  MasterClockEstimate clock{0, 0, false};
  int64_t startedUs = 0, deadlineUs = 0, retryUs = 0, sampleReceiveUs = 0;
  int64_t syncAttemptsUs[MASTER_MAX_PHASE_ATTEMPTS]{};
  uint8_t syncAttempts = 0, commitAttempts = 0;
  bool commitEnqueued = false, commitAck = false;
};

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t g_task = nullptr;
QueueHandle_t g_rx = nullptr;
SemaphoreHandle_t g_localApReady = nullptr;
bool g_localApRequested = false, g_localApSuspended = false, g_localApOk = false;
esp_timer_handle_t g_slotTimer = nullptr, g_deadlineTimer = nullptr;
Request g_mailbox{};
bool g_recoveryAllowed = true, g_overflow = false, g_txEvent = false, g_txSuccess = false;
uint32_t g_queueErrors = 0, g_timerMissed = 0;
int64_t g_nextDueUs = 0, g_dueUs = 0;
Status g_status{};
Trace g_records[MASTER_RADIO_TRACE_LENGTH]{};
uint32_t g_recordCount = 0;

// 이하 상태는 radioTask가 전담하며 Wi-Fi 콜백에서는 변경하지 않는다.
Request g_request{};
Request g_resumeRequest{};
int64_t g_peerApUntilUs = 0;
Transaction g_txn{};
Status g_stats{};
Trace g_trace{};
MirrorSyncMode g_state = MirrorSyncMode::Recovery;
MirrorSyncMode g_confirmedMode = MirrorSyncMode::Recovery;
uint32_t g_session = 0, g_wireSequence = 0, g_slaveBoot = 0;
uint32_t g_appliedSequence = 0, g_appliedCycle = 0, g_lastSampleSequence = 0;
uint64_t g_lastSampleAtUs = 0;
bool g_sampleKnown = false, g_confirmed = false, g_pendingRequest = false;
bool g_requestFailed = false, g_uncertain = true, g_held = false, g_transportReady = false;
bool g_txPending = false, g_reinitialized = false, g_apComplete = false;
MirrorSyncType g_inFlightType = MirrorSyncType::Sync;
int64_t g_epochUs = 0, g_lastServedSlot = 0, g_inFlightUs = 0;
int64_t g_agreedNextWakeUs = 0, g_lastObservedSlot = 0;
int64_t g_lastPeerUs = 0, g_watchdogUs = 0, g_lastSensorUs = 0;
int64_t g_actionUs = 0, g_drainUntilUs = 0;
int64_t g_idleAckHoldUntilUs = 0; // 무선 태스크가 대기 없이 RF 활성 상태를 유지한다.
int64_t g_minRttUs = MASTER_MAX_SYNC_RTT_US;
bool g_searchOpen = false;
int64_t g_searchEndUs = 0, g_nextSearchUs = 0;
uint8_t g_consecutive = 0;

MirrorSyncMode desiredMode() {
  return g_request.command == MirrorSensorCommand::EnterApMode ? MirrorSyncMode::Ap
         : g_request.period == MIRROR_SENSOR_ACTIVE_PERIOD_MS  ? MirrorSyncMode::Active
                                                               : MirrorSyncMode::Idle;
}

void notify(uint32_t bits) {
  if (g_task)
    xTaskNotify(g_task, bits, eSetBits);
}

void slotCallback(void *) {
  const int64_t nowUs = esp_timer_get_time();
  portENTER_CRITICAL(&g_mux);
  const int64_t due = masterRadioLatestDue(g_nextDueUs, nowUs, MASTER_IDLE_PERIOD_US);
  g_timerMissed += static_cast<uint32_t>((due - g_nextDueUs) / MASTER_IDLE_PERIOD_US);
  g_dueUs = due;
  g_nextDueUs = due + MASTER_IDLE_PERIOD_US;
  portEXIT_CRITICAL(&g_mux);
  notify(EV_SLOT);
}

void deadlineCallback(void *) {
  notify(EV_DEADLINE);
}

void publishStatus() {
  // 정상 연결이 확인된 세션은 예정된 RF 절전 중에도 온라인 상태를 유지한다.
  g_stats.online =
      g_transportReady && g_confirmed && !g_uncertain &&
      (g_confirmedMode == MirrorSyncMode::Idle || g_confirmedMode == MirrorSyncMode::Active);
  g_stats.state = g_state;
  g_stats.desired = desiredMode();
  g_stats.phase = g_txn.phase;
  g_stats.session = g_session;
  g_stats.bootId = g_slaveBoot;
  g_stats.sequence = g_wireSequence;
  g_stats.applied = g_appliedSequence;
  g_stats.held = g_held;
  g_stats.txPending = g_txPending;
  g_stats.searchOpen = g_state == MirrorSyncMode::Recovery && g_searchOpen;
  g_stats.nextSearchUs = g_nextSearchUs;
  g_stats.consecutive = g_consecutive;
  portENTER_CRITICAL(&g_mux);
  g_stats.queueErrors = g_queueErrors;
  g_stats.missedSlots += g_timerMissed;
  g_timerMissed = 0;
  g_status = g_stats;
  portEXIT_CRITICAL(&g_mux);
}

void saveTrace(uint8_t outcome) {
  g_trace.outcome = outcome; // 1=확인 완료, 2=시간 초과/오류, 3=새 요청으로 대체됨.
  g_trace.completeUs = esp_timer_get_time();
  g_trace.syncAttempts = g_txn.syncAttempts;
  g_trace.commitAttempts = g_txn.commitAttempts;
  portENTER_CRITICAL(&g_mux);
  g_records[g_recordCount % MASTER_RADIO_TRACE_LENGTH] = g_trace;
  ++g_recordCount;
  portEXIT_CRITICAL(&g_mux);
}

void openSearchWindow(int64_t startUs) {
  g_searchOpen = true;
  g_searchEndUs = startUs + MASTER_SEARCH_WINDOW_US;
  g_nextSearchUs = startUs + MASTER_SEARCH_PERIOD_US;
  ++g_stats.searchWindows;
}

void recovery(Reason reason) {
  if (g_state != MirrorSyncMode::Recovery || !g_searchEndUs)
    openSearchWindow(esp_timer_get_time());
  if (g_state != MirrorSyncMode::Recovery)
    ++g_stats.recoveries;
  g_state = MirrorSyncMode::Recovery;
  g_stats.reason = reason;
  g_uncertain = true;
  g_confirmed = false;
  g_apComplete = false; // Slave 복구 비콘을 받으면 AP 협상도 다시 시작한다.
  g_stats.clockValid = false;
  g_pendingRequest = true;
  if (g_txn.phase == Phase::None)
    g_actionUs = g_searchOpen ? esp_timer_get_time() + MASTER_RECOVERY_GAP_US : g_nextSearchUs;
  mirrorSensorsRadioInvalidate();
}

bool acquire() {
  if (g_held)
    return true;
  g_stats.acquireStartUs = g_trace.acquireStartUs = esp_timer_get_time();
  const esp_err_t result = esp_wifi_force_wakeup_acquire();
  g_stats.acquireEndUs = g_trace.acquireEndUs = esp_timer_get_time();
  g_stats.acquireResult = result;
  if (result == ESP_OK)
    g_held = true;
  else
    recovery(Reason::RfError);
  return result == ESP_OK;
}

void release() {
  if (esp_timer_get_time() < g_idleAckHoldUntilUs)
    return;
  portENTER_CRITICAL(&g_mux);
  const bool newerRequest = g_mailbox.generation != g_request.generation;
  const bool externalHold = !g_recoveryAllowed;
  portEXIT_CRITICAL(&g_mux);
  const bool searchSleep = g_state == MirrorSyncMode::Recovery && !g_searchOpen;
  if (!masterRadioMayRelease(g_held, g_txPending, g_txn.phase != Phase::None,
                             newerRequest || (g_pendingRequest && !searchSleep), externalHold,
                             (g_confirmed && g_confirmedMode == MirrorSyncMode::Idle) ||
                                 searchSleep,
                             (g_state == MirrorSyncMode::Recovery || g_uncertain) && !searchSleep))
    return;
  g_stats.releaseStartUs = g_trace.releaseStartUs = esp_timer_get_time();
  const esp_err_t result = esp_wifi_force_wakeup_release();
  g_stats.releaseEndUs = g_trace.releaseEndUs = esp_timer_get_time();
  g_stats.releaseResult = result;
  if (result == ESP_OK)
    g_held = false;
  else
    recovery(Reason::RfError);
}

void cancelTransaction() {
  if (g_txn.phase == Phase::None)
    return;
  if (g_txn.commitEnqueued)
    recovery(Reason::Request); // 상대 보드가 이미 적용했을 수 있다.
  ++g_stats.cancelled;
  saveTrace(3);
  g_txn = Transaction{};
}

void peerAlive(int64_t atUs) {
  g_lastPeerUs = g_watchdogUs = atUs;
  g_reinitialized = false;
}

void reject() {
  ++g_stats.rejected;
  mirrorSensorsRadioRejected();
}

void startTransaction(int64_t plannedUs, int64_t taskUs) {
  if (g_txPending || g_txn.phase != Phase::None || !g_request.generation)
    return;
  g_trace = Trace{};
  g_trace.plannedUs = plannedUs;
  g_trace.taskUs = taskUs;
  if (g_stats.acquireStartUs >= plannedUs) {
    g_trace.acquireStartUs = g_stats.acquireStartUs;
    g_trace.acquireEndUs = g_stats.acquireEndUs;
  }
  if (!acquire()) {
    g_actionUs = taskUs + MASTER_RECOVERY_GAP_US;
    return;
  }
  g_txn = Transaction{};
  g_txn.phase = Phase::Sample;
  g_txn.startedUs = esp_timer_get_time();
  g_txn.deadlineUs = g_txn.startedUs + MASTER_CYCLE_BUDGET_US;
  g_txn.retryUs = g_txn.startedUs;
  ++g_wireSequence;
  if (!g_wireSequence) {
    // uint32가 순환해도 같은 세션 안에서 시퀀스 번호를 재사용하지 않는다.
    const uint32_t previous = g_session;
    do {
      g_session = esp_random();
    } while (!g_session || g_session == previous);
    g_wireSequence = 1;
    g_slaveBoot = 0;
    recovery(Reason::Transport);
  }
  const int64_t nextWake = masterRadioNextSlot(g_epochUs, g_txn.startedUs + MASTER_CYCLE_BUDGET_US,
                                               MASTER_IDLE_PERIOD_US);
  const uint32_t nextCycle = static_cast<uint32_t>((nextWake - g_epochUs) / MASTER_IDLE_PERIOD_US);
  uint8_t flags = (!g_confirmed || g_confirmedMode != desiredMode()) ? MIRROR_SYNC_TRANSITION : 0;
  if (g_state == MirrorSyncMode::Recovery)
    flags |= MIRROR_SYNC_RECOVERY;
  g_txn.sync.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION,   MirrorSyncType::Sync, g_session,
                       g_wireSequence,    MASTER_CONFIG_VERSION, desiredMode(),        flags};
  g_txn.sync.cycle = static_cast<uint32_t>((g_txn.startedUs - g_epochUs) / MASTER_IDLE_PERIOD_US);
  g_txn.sync.effectiveCycle = desiredMode() == MirrorSyncMode::Idle ? nextCycle : g_txn.sync.cycle;
  g_txn.sync.idlePeriodMs = MIRROR_SENSOR_IDLE_PERIOD_MS;
  g_txn.sync.activePeriodMs = MIRROR_SENSOR_ACTIVE_PERIOD_MS;
  g_txn.sync.slaveLeadUs = MASTER_SLAVE_LEAD_US;
  g_txn.sync.nextWakeUs = nextWake;
  g_txn.sync.priorCommitSequence = g_appliedSequence;
  g_txn.sync.priorCommitCycle = g_appliedCycle;
  g_trace.sequence = g_wireSequence;
  g_trace.cycle = g_stats.cycle = g_txn.sync.cycle;
  g_trace.nextWakeUs = nextWake;
  g_stats.syncOk = g_stats.sampleOk = g_stats.commitOk = g_stats.commitAckOk = false;
  g_actionUs = NEVER;
}

void sendPhase(int64_t nowUs) {
  if (!g_transportReady || g_txPending || g_txn.phase == Phase::None || nowUs < g_txn.retryUs ||
      nowUs >= g_txn.deadlineUs)
    return;
  const uint8_t attempts = g_txn.phase == Phase::Sample ? g_txn.syncAttempts : g_txn.commitAttempts;
  if (attempts >= MASTER_MAX_PHASE_ATTEMPTS)
    return;
  MirrorSyncCommit commit{};
  const uint8_t *bytes = nullptr;
  size_t length = 0;
  if (g_txn.phase == Phase::Sample) {
    g_txn.sync.masterTxUs = nowUs;
    g_txn.syncAttemptsUs[g_txn.syncAttempts++] = nowUs;
    bytes = reinterpret_cast<const uint8_t *>(&g_txn.sync);
    length = sizeof(g_txn.sync);
    g_inFlightType = MirrorSyncType::Sync;
    if (!g_trace.syncUs)
      g_trace.syncUs = nowUs;
  } else {
    commit.header = g_txn.sync.header;
    commit.header.messageType = MirrorSyncType::Commit;
    commit.cycle = g_txn.sync.cycle;
    commit.effectiveCycle = g_txn.sync.effectiveCycle;
    commit.nextWakeUs = g_txn.sync.nextWakeUs;
    commit.masterTxUs = nowUs;
    commit.slaveMinusMasterUs = g_txn.clock.offsetUs;
    commit.roundTripUs = static_cast<uint32_t>(g_txn.clock.rttUs);
    commit.sampleSequence = g_txn.sample.sampleSequence;
    ++g_txn.commitAttempts;
    bytes = reinterpret_cast<const uint8_t *>(&commit);
    length = sizeof(commit);
    g_inFlightType = MirrorSyncType::Commit;
    if (!g_trace.commitUs)
      g_trace.commitUs = nowUs;
  }
  g_txPending = true; // 콜백이 먼저 실행될 수 있으므로 API 호출 전에 처리한다.
  g_inFlightUs = nowUs;
  const esp_err_t result = esp_now_send(RIGHT_SENSOR_NODE_MAC, bytes, length);
  if (result != ESP_OK) {
    g_txPending = false;
    ++g_stats.txErrors;
  } else if (g_txn.phase == Phase::Commit)
    g_txn.commitEnqueued = true;
  if (g_txn.phase == Phase::Sample)
    mirrorSensorsRadioAttempt(g_request.command, g_request.id, result);
  if (attempts)
    ++g_stats.retries;
  g_txn.retryUs = nowUs + MASTER_REPLY_WAIT_US;
}

void completeTransaction() {
  g_confirmed = true;
  g_confirmedMode = g_txn.sync.header.mode;
  g_appliedSequence = g_txn.sync.header.sequence;
  g_appliedCycle = g_txn.sync.effectiveCycle;
  g_agreedNextWakeUs = static_cast<int64_t>(g_txn.sync.nextWakeUs);
  g_state = g_confirmedMode == MirrorSyncMode::Idle ? MirrorSyncMode::Idle : MirrorSyncMode::Active;
  g_uncertain = false;
  g_consecutive = 0;
  ++g_stats.successful;
  g_stats.reason = Reason::Complete;
  g_stats.commitAckOk = true;
  g_apComplete = g_confirmedMode == MirrorSyncMode::Ap;
  if (g_apComplete)
    g_peerApUntilUs = esp_timer_get_time() + MASTER_AP_HANDOFF_US;
  if (g_pendingRequest && !g_requestFailed) {
    mirrorSensorsRadioApplied(g_request.command, g_request.id, g_request.period);
  }
  g_pendingRequest = false;
  g_lastSampleSequence = g_txn.sample.sampleSequence;
  g_sampleKnown = true;
  g_lastSampleAtUs = g_txn.sample.slaveSendUs;
  if (!g_apComplete) {
    mirrorSensorsRadioSample(g_txn.sample.horizontalMv, g_txn.sample.verticalMv,
                             g_txn.sample.validMask, g_txn.sample.sampleSequence,
                             g_txn.sampleReceiveUs);
    g_lastSensorUs = g_txn.sampleReceiveUs;
  }
  if (!g_stats.clockValid || g_txn.clock.rttUs < g_minRttUs)
    g_minRttUs = g_txn.clock.rttUs;
  g_stats.clockValid = g_txn.clock.valid;
  g_stats.offsetUs = g_txn.clock.offsetUs;
  g_stats.rttUs = g_txn.clock.rttUs;
  if (g_txn.clock.rttUs > g_stats.maxRttUs)
    g_stats.maxRttUs = g_txn.clock.rttUs;
  // RF 활성 유지를 해제한 뒤 추적 기록을 남길 때까지 트랜잭션 카운터를 유지한다.
  g_txn.phase = Phase::None;
  // 상대 보드가 CommitAck 송신 처리를 마칠 수 있도록 RF를 활성 상태로 둔다.
  if (g_confirmedMode == MirrorSyncMode::Idle)
    g_idleAckHoldUntilUs = esp_timer_get_time() + MASTER_IDLE_ACK_HOLD_US;
  release();
  saveTrace(1);
  g_actionUs =
      g_state == MirrorSyncMode::Recovery ? esp_timer_get_time() + MASTER_RECOVERY_GAP_US : NEVER;
}

void failTransaction(Reason reason) {
  if (g_txn.phase == Phase::None)
    return;
  ++g_stats.failed;
  if (g_consecutive != UINT8_MAX)
    ++g_consecutive;
  const bool ambiguous = g_txn.commitEnqueued;
  g_txn.phase = Phase::None;
  g_stats.reason = reason;
  if (ambiguous || g_consecutive >= MASTER_FAILURES_TO_RECOVERY ||
      desiredMode() != MirrorSyncMode::Idle || g_txPending)
    recovery(reason);
  release();
  saveTrace(2);
  g_actionUs =
      g_state == MirrorSyncMode::Recovery ? esp_timer_get_time() + MASTER_RECOVERY_GAP_US : NEVER;
}

void consumeSample(const MirrorSyncSampleAck &ack, int64_t receivedUs) {
  if (g_txn.phase != Phase::Sample || receivedUs < g_txn.startedUs ||
      !masterRadioHeaderMatches(ack.header, MirrorSyncType::SampleAck, g_session,
                                g_txn.sync.header.sequence, g_txn.sync.header.mode,
                                MASTER_CONFIG_VERSION, g_txn.sync.header.flags) ||
      ack.cycle != g_txn.sync.cycle || !ack.slaveBootId || (ack.validMask & ~3U)) {
    reject();
    return;
  }
  bool echoed = false;
  for (uint8_t i = 0; i < g_txn.syncAttempts; ++i) {
    if (ack.echoedMasterTxUs == static_cast<uint64_t>(g_txn.syncAttemptsUs[i]))
      echoed = true;
  }
  const MasterClockEstimate estimate =
      masterRadioEstimateClock(static_cast<int64_t>(ack.echoedMasterTxUs), ack.slaveReceiveUs,
                               ack.slaveSendUs, receivedUs, MASTER_MAX_SYNC_RTT_US);
  const MasterClockEstimate clock = masterRadioFilterClock(
      estimate,
      g_stats.clockValid && ack.slaveBootId == g_slaveBoot && g_state != MirrorSyncMode::Recovery,
      g_stats.offsetUs, g_minRttUs, MASTER_OFFSET_OUTLIER_US, MASTER_RTT_OUTLIER_MARGIN_US,
      MASTER_OFFSET_STEP_LIMIT_US);
  if (estimate.valid && !clock.valid)
    ++g_stats.clockOutliers;
  if (!echoed || !clock.valid) {
    reject();
    return;
  }
  if (g_slaveBoot && ack.slaveBootId != g_slaveBoot && g_state != MirrorSyncMode::Recovery) {
    cancelTransaction();
    recovery(Reason::PeerRestart);
    g_actionUs = receivedUs;
    return;
  }
  if (ack.slaveBootId != g_slaveBoot) {
    g_slaveBoot = ack.slaveBootId;
    g_sampleKnown = false;
  }
  if (g_sampleKnown && !masterRadioSequenceNewer(ack.sampleSequence, g_lastSampleSequence)) {
    reject();
    return;
  }
  if (g_confirmed &&
      (ack.appliedSequence != g_appliedSequence || ack.appliedConfig != MASTER_CONFIG_VERSION ||
       ack.appliedMode != g_confirmedMode))
    ++g_stats.mismatch;
  peerAlive(receivedUs);
  g_txn.sample = ack;
  g_txn.sampleReceiveUs = receivedUs;
  g_txn.clock = clock;
  g_txn.phase = Phase::Commit;
  g_txn.retryUs = receivedUs;
  g_trace.sampleUs = receivedUs;
  g_stats.sampleOk = true;
}

void consumeCommitAck(const MirrorSyncCommitAck &ack, int64_t receivedUs) {
  if (g_txn.phase != Phase::Commit || !g_txn.commitEnqueued || receivedUs < g_trace.commitUs ||
      !masterRadioCommitMatches(ack, g_txn.sync, g_slaveBoot)) {
    reject();
    return;
  }
  peerAlive(receivedUs);
  g_txn.commitAck = true;
  g_trace.commitAckUs = receivedUs;
}

void consumeSensor(const MirrorSyncSensor &packet, int64_t receivedUs) {
  if (!g_confirmed || g_pendingRequest || g_uncertain ||
      g_confirmedMode != MirrorSyncMode::Active ||
      !masterRadioHeaderMatches(packet.header, MirrorSyncType::Sensor, g_session, g_appliedSequence,
                                MirrorSyncMode::Active, MASTER_CONFIG_VERSION, 0) ||
      packet.appliedSequence != g_appliedSequence || packet.slaveBootId != g_slaveBoot ||
      (g_sampleKnown && !masterRadioSequenceNewer(packet.sampleSequence, g_lastSampleSequence)) ||
      packet.reserved[0] || packet.reserved[1] || packet.reserved[2] || (packet.validMask & ~3U) ||
      packet.sampleAtUs > 0x1FFFFFFFFFFFFFULL ||
      (g_sampleKnown && packet.sampleAtUs < g_lastSampleAtUs)) {
    reject();
    return;
  }
  const int64_t predictedSampleUs = static_cast<int64_t>(packet.sampleAtUs) - g_stats.offsetUs;
  const int64_t age = receivedUs - predictedSampleUs;
  const int64_t maximumAgeUs =
      autoTuneControlService()
          ? AUTO_TUNE_RIGHT_MAX_AGE_US
          : MIRROR_SENSOR_ACTIVE_PERIOD_MS * RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER * 1000LL;
  if (age < -MASTER_MAX_SYNC_RTT_US || age > maximumAgeUs) {
    reject();
    return;
  }
  g_lastSampleSequence = packet.sampleSequence;
  g_lastSampleAtUs = packet.sampleAtUs;
  g_sampleKnown = true;
  g_lastSensorUs = receivedUs;
  peerAlive(receivedUs);
  mirrorSensorsRadioSample(packet.horizontalMv, packet.verticalMv, packet.validMask,
                           packet.sampleSequence, receivedUs, predictedSampleUs);
  if (autoTuneSampleSink() && packet.validMask == 3)
    autoTuneSampleSink()(false, packet.horizontalMv, packet.verticalMv, predictedSampleUs);
}

void resumeNormalRequest(int64_t nowUs);

void consumeResync(const MirrorSyncResync &packet, int64_t receivedUs) {
  if (!packet.slaveBootId || packet.header.mode != MirrorSyncMode::Recovery ||
      packet.header.flags ||
      (packet.header.sessionId != 0 && packet.header.sessionId != g_session)) {
    reject();
    return;
  }
  // 복구 중인 트랜잭션이 반복 수신된 비콘 때문에 계속 취소되지 않도록 한다.
  if (g_peerApUntilUs && packet.slaveBootId != g_slaveBoot) {
    resumeNormalRequest(receivedUs); // 재부팅 후 이미 적용한 AP 명령을 다시 실행하지 않는다.
    return;
  }
  if (g_state == MirrorSyncMode::Recovery && g_txn.phase != Phase::None)
    return;
  cancelTransaction();
  recovery(Reason::Resync);
  g_actionUs = receivedUs;
}

void consumeEvents() {
  portENTER_CRITICAL(&g_mux);
  const bool tx = g_txEvent, success = g_txSuccess, overflow = g_overflow;
  g_txEvent = false;
  g_overflow = false;
  portEXIT_CRITICAL(&g_mux);
  if (tx && g_txPending) {
    g_txPending = false;
    if (!success)
      ++g_stats.txErrors;
    if (g_inFlightType == MirrorSyncType::Sync)
      g_stats.syncOk |= success;
    else
      g_stats.commitOk |= success;
  }
  if (overflow) {
    cancelTransaction();
    recovery(Reason::QueueError);
    g_actionUs = esp_timer_get_time();
    acquire();
  }
  // 콜백이 몰려도 시간 제한을 처리할 수 있도록 큐 용량만큼만 처리한다.
  RxEvent event{};
  for (uint8_t n = 0; n < MASTER_RADIO_RX_QUEUE_LENGTH && xQueueReceive(g_rx, &event, 0) == pdTRUE;
       ++n) {
    MirrorSyncHeader header{};
    memcpy(&header, event.bytes, sizeof(header));
    if (header.messageType == MirrorSyncType::SampleAck) {
      MirrorSyncSampleAck packet{};
      memcpy(&packet, event.bytes, sizeof(packet));
      consumeSample(packet, event.atUs);
    } else if (header.messageType == MirrorSyncType::CommitAck) {
      MirrorSyncCommitAck packet{};
      memcpy(&packet, event.bytes, sizeof(packet));
      consumeCommitAck(packet, event.atUs);
    } else if (header.messageType == MirrorSyncType::Sensor) {
      MirrorSyncSensor packet{};
      memcpy(&packet, event.bytes, sizeof(packet));
      consumeSensor(packet, event.atUs);
    } else {
      MirrorSyncResync packet{};
      memcpy(&packet, event.bytes, sizeof(packet));
      consumeResync(packet, event.atUs);
    }
  }
}

void resetTransport(int64_t nowUs, Reason reason = Reason::Transport) {
  const bool alreadyReinitialized = g_reinitialized;
  if (g_txn.phase != Phase::None)
    failTransaction(reason);
  recovery(reason);
  acquire();
  g_transportReady = mirrorSensorsRadioReinitialize();
  ++g_stats.reinitializations;
  g_txPending = false;
  xQueueReset(g_rx);
  portENTER_CRITICAL(&g_mux);
  g_txEvent = false;
  portEXIT_CRITICAL(&g_mux);
  g_reinitialized = true;
  if (!alreadyReinitialized)
    g_watchdogUs = nowUs;
  g_drainUntilUs = esp_timer_get_time() + MASTER_REPLY_WAIT_US;
  g_actionUs = g_drainUntilUs + (g_transportReady ? 0 : MASTER_TX_CALLBACK_TIMEOUT_US);
}

void resumeNormalRequest(int64_t nowUs) {
  cancelTransaction();
  const uint32_t generation = g_request.generation;
  g_request = g_resumeRequest;
  g_request.generation = generation; // 처리가 끝난 AP 요청을 메일박스에서 다시 가져오지 않는다.
  g_request.atUs = nowUs;
  g_requestFailed = false;
  g_peerApUntilUs = 0;
  recovery(Reason::Request);
}

void adoptRequest(int64_t taskUs, bool slotAvailable, int64_t dueUs) {
  portENTER_CRITICAL(&g_mux);
  const Request request = g_mailbox;
  portEXIT_CRITICAL(&g_mux);
  if (request.generation == g_request.generation)
    return;
  cancelTransaction();
  if (request.command == MirrorSensorCommand::EnterApMode &&
      g_request.command != MirrorSensorCommand::EnterApMode)
    g_resumeRequest = g_request;
  g_peerApUntilUs = 0;
  g_request = request;
  g_pendingRequest = true;
  g_requestFailed = false;
  g_apComplete = false;
  g_consecutive = 0;
  g_stats.reason = Reason::Request;
  // 명시적인 새 요청에는 즉시 제한된 시간 동안 탐색 기회를 준다.
  if (g_state == MirrorSyncMode::Recovery)
    openSearchWindow(taskUs);
  acquire(); // 절전 중인 Slave와 다음 슬롯에만 통신할 수 있어도 즉시 실행한다.
  if (g_confirmed && g_confirmedMode == MirrorSyncMode::Idle && !g_uncertain &&
      g_state != MirrorSyncMode::Recovery) {
    const int64_t knownWindow = g_agreedNextWakeUs > taskUs
                                    ? g_agreedNextWakeUs
                                    : masterRadioNextSlot(g_epochUs, taskUs, MASTER_IDLE_PERIOD_US);
    g_actionUs = slotAvailable && dueUs >= g_agreedNextWakeUs ? dueUs : knownWindow;
  } else
    g_actionUs = taskUs;
}

void enforceRequestDeadline(int64_t nowUs) {
  if (!g_pendingRequest || g_requestFailed || desiredMode() == MirrorSyncMode::Idle)
    return;
  const int64_t budget = desiredMode() == MirrorSyncMode::Ap ? MASTER_AP_REQUEST_TIMEOUT_US
                                                             : MASTER_MODE_REQUEST_TIMEOUT_US;
  if (nowUs - g_request.atUs >= budget) {
    g_requestFailed = true;
    mirrorSensorsRadioFailed(g_request.command, g_request.id);
    if (g_request.command == MirrorSensorCommand::EnterApMode)
      resumeNormalRequest(nowUs);
    else
      recovery(Reason::Timeout);
  }
}

void armDeadline(int64_t nowUs, bool watchdog) {
  esp_timer_stop(g_deadlineTimer);
  int64_t next = NEVER;
  if (!g_transportReady)
    next = g_actionUs;
  else if (g_txn.phase != Phase::None) {
    next = g_txn.deadlineUs;
    const uint8_t attempts =
        g_txn.phase == Phase::Sample ? g_txn.syncAttempts : g_txn.commitAttempts;
    if (!g_txPending && attempts < MASTER_MAX_PHASE_ATTEMPTS && g_txn.retryUs < next)
      next = g_txn.retryUs;
  } else if (!g_txPending && !g_apComplete && g_request.generation)
    next = g_actionUs;
  if (g_txPending && g_inFlightUs + MASTER_TX_CALLBACK_TIMEOUT_US < next)
    next = g_inFlightUs + MASTER_TX_CALLBACK_TIMEOUT_US;
  if (g_drainUntilUs > nowUs && g_drainUntilUs < next)
    next = g_drainUntilUs;
  if (g_held && g_idleAckHoldUntilUs > nowUs && g_idleAckHoldUntilUs < next)
    next = g_idleAckHoldUntilUs;
  if (g_apComplete && g_peerApUntilUs && g_peerApUntilUs < next)
    next = g_peerApUntilUs;
  if (g_state == MirrorSyncMode::Recovery) {
    const int64_t searchDue =
        g_searchOpen && nowUs < g_searchEndUs ? g_searchEndUs : g_nextSearchUs;
    if (searchDue < next)
      next = searchDue;
  }
  if (g_pendingRequest && !g_requestFailed && desiredMode() != MirrorSyncMode::Idle) {
    const int64_t end =
        g_request.atUs + (desiredMode() == MirrorSyncMode::Ap ? MASTER_AP_REQUEST_TIMEOUT_US
                                                              : MASTER_MODE_REQUEST_TIMEOUT_US);
    if (end < next)
      next = end;
  }
  if (watchdog && !g_apComplete) {
    const int64_t end =
        g_watchdogUs + (g_reinitialized ? MASTER_TRANSPORT_REBOOT_US : MASTER_TRANSPORT_REINIT_US);
    if (end < next)
      next = end;
    if (g_confirmed && g_confirmedMode == MirrorSyncMode::Active && !g_uncertain &&
        g_lastSensorUs + MASTER_ACTIVE_SILENCE_US < next)
      next = g_lastSensorUs + MASTER_ACTIVE_SILENCE_US;
  }
  if (next == NEVER)
    return;
  if (esp_timer_start_once(g_deadlineTimer, next > nowUs ? next - nowUs : 1) != ESP_OK) {
    ++g_stats.timerErrors;
    recovery(Reason::RfError);
    acquire();
    g_actionUs = nowUs + MASTER_RECOVERY_GAP_US;
  }
}

void serviceSearch(int64_t nowUs) {
  if (g_state != MirrorSyncMode::Recovery)
    return;
  if (!g_searchEndUs) {
    openSearchWindow(nowUs);
    g_actionUs = nowUs;
  }
  if (g_searchOpen && nowUs >= g_searchEndUs) {
    g_searchOpen = false;
    // SampleAck가 없으면 이번 탐색을 종료한다. 이미 Commit 단계에 진입했다면
    // 기존의 처리 기한과 미완료 TX의 완료 대기 조건을 유지한다.
    if (g_txn.phase == Phase::Sample)
      failTransaction(Reason::Timeout);
  }
  if (!g_searchOpen && nowUs >= g_nextSearchUs) {
    openSearchWindow(nowUs); // 태스크가 늦게 실행돼도 정해진 길이의 송신 구간을 한 번 온전히 확보한다.
    g_actionUs = nowUs;
  }
  if (!g_searchOpen && g_txn.phase == Phase::None)
    g_actionUs = g_nextSearchUs;
}

bool serviceLocalAp(int64_t nowUs) {
  portENTER_CRITICAL(&g_mux);
  const bool requested = g_localApRequested, suspended = g_localApSuspended;
  const bool tx = g_txEvent;
  if (requested)
    g_txEvent = false;
  portEXIT_CRITICAL(&g_mux);
  if (!requested)
    return false;
  if (suspended)
    return true;
  esp_timer_stop(g_slotTimer);
  cancelTransaction();
  if (tx)
    g_txPending = false;
  if (g_txPending && nowUs - g_inFlightUs < MASTER_TX_CALLBACK_TIMEOUT_US) {
    esp_timer_stop(g_deadlineTimer);
    if (esp_timer_start_once(g_deadlineTimer,
                             g_inFlightUs + MASTER_TX_CALLBACK_TIMEOUT_US - nowUs) == ESP_OK)
      return true;
    // 타이머 오류로 AP 요청이 무한 대기하지 않도록 한다. 초기화를 해제하면 기존 TX가 취소된다.
    ++g_stats.timerErrors;
  }
  esp_timer_stop(g_deadlineTimer);
  const bool awake = acquire();
  const esp_err_t result = esp_now_deinit(); // AP 시작 전에 처리하며 WiFi.mode(STA)는 호출하지 않는다.
  g_transportReady = false;
  g_txPending = false;
  g_pendingRequest = false;
  g_searchOpen = false;
  g_actionUs = NEVER;
  g_state = MirrorSyncMode::Ap;
  xQueueReset(g_rx);
  portENTER_CRITICAL(&g_mux);
  g_txEvent = g_overflow = false;
  g_localApOk = awake && (result == ESP_OK || result == ESP_ERR_ESPNOW_NOT_INIT);
  g_localApSuspended = true;
  portEXIT_CRITICAL(&g_mux);
  xSemaphoreGive(g_localApReady);
  return true;
}

void processEvents(uint32_t events, int64_t taskUs) {
  if (serviceLocalAp(taskUs)) {
    publishStatus();
    return;
  }
  portENTER_CRITICAL(&g_mux);
  const int64_t dueUs = g_dueUs;
  const bool watchdog = g_recoveryAllowed;
  portEXIT_CRITICAL(&g_mux);
  const bool slotAvailable = (events & EV_SLOT) && dueUs > g_lastServedSlot && taskUs >= dueUs &&
                             taskUs - dueUs < MASTER_CYCLE_BUDGET_US;
  if ((events & EV_SLOT) && dueUs > g_lastObservedSlot) {
    g_lastObservedSlot = dueUs;
    if (g_state == MirrorSyncMode::Idle && dueUs >= g_agreedNextWakeUs && taskUs >= dueUs) {
      const uint64_t delay = taskUs - dueUs;
      ++g_stats.wakeCount;
      g_stats.wakeDelaySumUs += delay;
      if (delay > g_stats.wakeDelayMaxUs)
        g_stats.wakeDelayMaxUs = delay;
      if (delay >= MASTER_CYCLE_BUDGET_US)
        ++g_stats.missedSlots;
    }
  }
  adoptRequest(taskUs, slotAvailable, dueUs); // 항상 Idle/RX 이벤트보다 먼저 처리한다.
  if (slotAvailable && dueUs >= g_agreedNextWakeUs && g_state == MirrorSyncMode::Idle &&
      !g_pendingRequest && g_txn.phase == Phase::None && !g_txPending) {
    g_actionUs = dueUs;
  } else if ((events & EV_SLOT) && g_txn.phase != Phase::None)
    ++g_stats.missedSlots;
  if (g_actionUs <= taskUs && g_state == MirrorSyncMode::Idle && g_transportReady && !g_txPending &&
      g_txn.phase == Phase::None && taskUs >= g_drainUntilUs) {
    const int64_t planned = g_actionUs;
    g_lastServedSlot = planned;
    startTransaction(planned, taskUs); // RX 큐 처리 전에 RF를 활성화한다.
  }
  consumeEvents();
  int64_t nowUs = esp_timer_get_time();
  if (g_apComplete && g_peerApUntilUs && nowUs >= g_peerApUntilUs)
    resumeNormalRequest(nowUs);
  serviceSearch(nowUs);
  enforceRequestDeadline(nowUs);
  if (g_txPending && nowUs - g_inFlightUs >= MASTER_TX_CALLBACK_TIMEOUT_US) {
    resetTransport(nowUs, Reason::TxLost);
  } else if (watchdog && !g_apComplete &&
             nowUs - g_watchdogUs >=
                 (g_reinitialized ? MASTER_TRANSPORT_REBOOT_US : MASTER_TRANSPORT_REINIT_US)) {
    if (g_reinitialized)
      esp_restart();
    resetTransport(nowUs);
  } else if (!g_transportReady && nowUs >= g_actionUs)
    resetTransport(nowUs);
  if (watchdog && g_confirmed && g_confirmedMode == MirrorSyncMode::Active && !g_uncertain &&
      !g_apComplete && nowUs - g_lastSensorUs >= MASTER_ACTIVE_SILENCE_US) {
    cancelTransaction();
    recovery(Reason::ActiveSilence);
    g_actionUs = nowUs;
  }
  nowUs = esp_timer_get_time();
  if (nowUs >= g_drainUntilUs && g_transportReady) {
    if (g_txn.phase == Phase::Commit &&
        masterRadioTransactionConfirmed(g_txn.commitEnqueued, g_txn.commitAck, g_txPending))
      completeTransaction();
    else if (g_txn.phase != Phase::None && nowUs >= g_txn.deadlineUs)
      failTransaction(Reason::Timeout);
    if (g_txn.phase == Phase::None && !g_txPending && !g_apComplete &&
        (g_state != MirrorSyncMode::Recovery || g_searchOpen) && g_request.generation &&
        nowUs >= g_actionUs) {
      const int64_t planned = g_actionUs;
      if (g_state == MirrorSyncMode::Idle)
        g_lastServedSlot = planned;
      startTransaction(planned, taskUs);
    }
    sendPhase(esp_timer_get_time());
    release();
  }
  if (!watchdog && g_transportReady)
    acquire(); // 로컬 AP 또는 외부 요청에 따른 활성 유지.
  // 위의 복구, 초기화, 요청 처리 중 같은 실행 주기 안에서도 상태가 바뀔 수 있다.
  serviceSearch(esp_timer_get_time());
  release();
  publishStatus();
  armDeadline(esp_timer_get_time(), watchdog);
}

void radioTask(void *) {
  g_session = esp_random();
  if (!g_session)
    g_session = 1;
  g_watchdogUs = g_lastPeerUs = esp_timer_get_time();
  uint32_t events = 0;
  for (;;) {
    xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);
    processEvents(events, esp_timer_get_time());
  }
}
} // namespace

bool masterRadioIsOnline() {
  portENTER_CRITICAL(&g_mux);
  const bool online = g_status.online;
  portEXIT_CRITICAL(&g_mux);
  return online;
}

esp_err_t masterRadioConfigureTransport() {
  esp_err_t result = esp_now_set_wake_window(0);
  if (result == ESP_OK)
    result = esp_wifi_set_connectionless_wake_interval(MASTER_BASE_WAKE_INTERVAL_MS);
  return result;
}

bool masterRadioBegin(bool transportReady) {
  if (g_task)
    return true;
  g_transportReady = transportReady;
  g_localApReady = xSemaphoreCreateBinary();
  if (!g_localApReady)
    return false;
  g_rx = xQueueCreate(MASTER_RADIO_RX_QUEUE_LENGTH, sizeof(RxEvent));
  if (!g_rx) {
    vSemaphoreDelete(g_localApReady);
    g_localApReady = nullptr;
    return false;
  }
  esp_timer_create_args_t args{};
  args.dispatch_method = ESP_TIMER_TASK;
  args.callback = slotCallback;
  args.name = "mirrorSlot";
  args.skip_unhandled_events = true;
  if (esp_timer_create(&args, &g_slotTimer) != ESP_OK)
    goto failed;
  args.callback = deadlineCallback;
  args.name = "mirrorDeadline";
  if (esp_timer_create(&args, &g_deadlineTimer) != ESP_OK)
    goto failed;
  g_epochUs = esp_timer_get_time();
  g_nextDueUs = g_epochUs + MASTER_IDLE_PERIOD_US;
  if (esp_timer_start_periodic(g_slotTimer, MASTER_IDLE_PERIOD_US) != ESP_OK)
    goto failed;
  if (xTaskCreatePinnedToCore(radioTask, "masterRadio", MASTER_RADIO_TASK_STACK, nullptr,
                              MASTER_RADIO_TASK_PRIORITY, &g_task,
                              MASTER_RADIO_TASK_CORE) != pdPASS)
    goto failed;
  notify(EV_REQUEST);
#if USE_DEBUG_LOG
  Serial.println("MASTER: synchronized RF protocol v2; Slave v2 required; RF_STATUS / RF_TRACE");
#endif
  return true;
failed:
  if (g_slotTimer) {
    esp_timer_stop(g_slotTimer);
    esp_timer_delete(g_slotTimer);
    g_slotTimer = nullptr;
  }
  if (g_deadlineTimer) {
    esp_timer_delete(g_deadlineTimer);
    g_deadlineTimer = nullptr;
  }
  vQueueDelete(g_rx);
  g_rx = nullptr;
  vSemaphoreDelete(g_localApReady);
  g_localApReady = nullptr;
  return false;
}

esp_err_t masterRadioRequest(MirrorSensorCommand command, uint16_t periodMs, uint32_t requestId) {
  if (!g_task)
    return ESP_ERR_INVALID_STATE;
  if (command != MirrorSensorCommand::EnterApMode && periodMs != MIRROR_SENSOR_IDLE_PERIOD_MS &&
      periodMs != MIRROR_SENSOR_ACTIVE_PERIOD_MS)
    return ESP_ERR_INVALID_ARG;
  portENTER_CRITICAL(&g_mux);
  if (g_localApRequested) {
    portEXIT_CRITICAL(&g_mux);
    return ESP_ERR_INVALID_STATE;
  }
  const Request superseded = g_mailbox;
  g_mailbox.command = command;
  g_mailbox.period = periodMs;
  g_mailbox.id = requestId;
  g_mailbox.atUs = esp_timer_get_time();
  if (++g_mailbox.generation == 0)
    ++g_mailbox.generation;
  portEXIT_CRITICAL(&g_mux);
  // AP는 일회성 요청이므로 radioTask가 가져가기 전에 다른 요청으로 대체돼도
  // 로컬 Pending 상태를 해제한다. 연동 함수 호출 중에는 g_mux를 잡고 있지 않는다.
  if (superseded.generation && superseded.command == MirrorSensorCommand::EnterApMode &&
      (command != superseded.command || requestId != superseded.id)) {
    mirrorSensorsRadioFailed(superseded.command, superseded.id);
  }
  notify(EV_REQUEST);
  return ESP_OK;
}

void masterRadioOnReceive(const uint8_t *mac, const uint8_t *data, int length) {
  portENTER_CRITICAL(&g_mux);
  const bool localAp = g_localApRequested;
  portEXIT_CRITICAL(&g_mux);
  if (localAp)
    return;
  const int64_t atUs = esp_timer_get_time();
  if (!g_task || !mac || !data || memcmp(mac, RIGHT_SENSOR_NODE_MAC, 6) != 0 ||
      length < static_cast<int>(sizeof(MirrorSyncHeader)) ||
      length > static_cast<int>(MIRROR_SYNC_MAX_PACKET))
    return;
  MirrorSyncHeader h{};
  memcpy(&h, data, sizeof(h));
  if (h.magic != MIRROR_SYNC_MAGIC || h.protocolVersion != MIRROR_SYNC_VERSION)
    return;
  size_t expected = h.messageType == MirrorSyncType::SampleAck   ? sizeof(MirrorSyncSampleAck)
                    : h.messageType == MirrorSyncType::CommitAck ? sizeof(MirrorSyncCommitAck)
                    : h.messageType == MirrorSyncType::Sensor    ? sizeof(MirrorSyncSensor)
                    : h.messageType == MirrorSyncType::Resync    ? sizeof(MirrorSyncResync)
                                                                 : 0;
  if (static_cast<size_t>(length) != expected || !expected)
    return;
  RxEvent event{};
  event.atUs = atUs;
  event.length = length;
  memcpy(event.bytes, data, length);
  if (xQueueSend(g_rx, &event, 0) != pdTRUE) {
    portENTER_CRITICAL(&g_mux);
    g_overflow = true;
    ++g_queueErrors;
    portEXIT_CRITICAL(&g_mux);
  }
  notify(EV_RX);
}

void masterRadioOnSent(const uint8_t *mac, esp_now_send_status_t status) {
  if (!g_task || !mac || memcmp(mac, RIGHT_SENSOR_NODE_MAC, 6) != 0)
    return;
  portENTER_CRITICAL(&g_mux);
  if (g_localApSuspended) {
    portEXIT_CRITICAL(&g_mux);
    return;
  }
  g_txEvent = true;
  g_txSuccess = status == ESP_NOW_SEND_SUCCESS;
  portEXIT_CRITICAL(&g_mux);
  notify(EV_TX);
}

void masterRadioSetRecoveryEnabled(bool enabled) {
  portENTER_CRITICAL(&g_mux);
  g_recoveryAllowed = enabled;
  portEXIT_CRITICAL(&g_mux);
  notify(EV_REQUEST);
}

bool masterRadioPrepareLocalAp(uint32_t timeoutMs) {
  if (!g_task || !g_localApReady)
    return false;
  portENTER_CRITICAL(&g_mux);
  const bool ready = g_localApSuspended, ok = g_localApOk;
  g_localApRequested = true;
  g_recoveryAllowed = false;
  portEXIT_CRITICAL(&g_mux);
  if (ready)
    return ok;
  notify(EV_REQUEST);
  if (xSemaphoreTake(g_localApReady, pdMS_TO_TICKS(timeoutMs)) != pdTRUE)
    return false;
  portENTER_CRITICAL(&g_mux);
  const bool result = g_localApOk;
  portEXIT_CRITICAL(&g_mux);
  return result;
}

bool masterRadioHandleCommand(const char *line) {
  char command[16]{}, extra[2]{};
  if (sscanf(line, "%15s %1s", command, extra) != 1)
    return false;
  for (char *p = command; *p; ++p)
    if (*p >= 'a' && *p <= 'z')
      *p -= 'a' - 'A';
  if (strcmp(command, "RF_STATUS") == 0) {
    portENTER_CRITICAL(&g_mux);
    const Status s = g_status;
    portEXIT_CRITICAL(&g_mux);
    Serial.printf(
        "RF v=%u state=%u desired=%u phase=%u reason=%u session=%08lX cycle=%lu seq=%lu applied=%lu slave_boot=%08lX held=%u tx=%u acquire=%d release=%d\n",
        MIRROR_SYNC_VERSION, (unsigned)s.state, (unsigned)s.desired, (unsigned)s.phase,
        (unsigned)s.reason, (unsigned long)s.session, (unsigned long)s.cycle,
        (unsigned long)s.sequence, (unsigned long)s.applied, (unsigned long)s.bootId, s.held,
        s.txPending, s.acquireResult, s.releaseResult);
    Serial.printf(
        "RF success=%lu fail=%lu cancelled=%lu consecutive=%lu retries=%lu recovery=%lu reinit=%lu tx_error=%lu queue_error=%lu timer_error=%lu missed=%lu rejected=%lu mismatch=%lu sync_mac=%u sample=%u commit_mac=%u commit_ack=%u temp_C=%.1f\n",
        (unsigned long)s.successful, (unsigned long)s.failed, (unsigned long)s.cancelled,
        (unsigned long)s.consecutive, (unsigned long)s.retries, (unsigned long)s.recoveries,
        (unsigned long)s.reinitializations, (unsigned long)s.txErrors, (unsigned long)s.queueErrors,
        (unsigned long)s.timerErrors, (unsigned long)s.missedSlots, (unsigned long)s.rejected,
        (unsigned long)s.mismatch, s.syncOk, s.sampleOk, s.commitOk, s.commitAckOk,
        temperatureRead());
    Serial.printf(
        "RF clock_valid=%u slave_minus_master_us=%lld rtt_us=%lld rtt_max_us=%lld clock_outlier=%lu wake_n=%lu task_delay_avg_us=%llu task_delay_max_us=%llu rf_ready=UNMEASURED\n",
        s.clockValid, (long long)s.offsetUs, (long long)s.rttUs, (long long)s.maxRttUs,
        (unsigned long)s.clockOutliers, (unsigned long)s.wakeCount,
        (unsigned long long)(s.wakeCount ? s.wakeDelaySumUs / s.wakeCount : 0),
        (unsigned long long)s.wakeDelayMaxUs);
    Serial.printf(
        "RF acquire_start_us=%lld acquire_end_us=%lld release_start_us=%lld release_end_us=%lld\n",
        (long long)s.acquireStartUs, (long long)s.acquireEndUs, (long long)s.releaseStartUs,
        (long long)s.releaseEndUs);
    Serial.printf(
        "RF search_window=%u search_windows=%lu next_search_us=%lld search_period_us=%lld search_on_us=%lld\n",
        s.searchOpen, (unsigned long)s.searchWindows, (long long)s.nextSearchUs,
        (long long)MASTER_SEARCH_PERIOD_US, (long long)MASTER_SEARCH_WINDOW_US);
    Serial.println(
        "RF clocks: all local trace times are Master esp_timer us; offset/RTT are estimates. Modes: 0=IDLE 1=ACTIVE 2=RECOVERY 3=AP.");
    return true;
  }
  if (strcmp(command, "RF_TRACE") != 0)
    return false;
  portENTER_CRITICAL(&g_mux);
  const uint32_t end = g_recordCount;
  portEXIT_CRITICAL(&g_mux);
  const uint32_t start = end > MASTER_RADIO_TRACE_LENGTH ? end - MASTER_RADIO_TRACE_LENGTH : 0;
  Serial.println(
      "SEQ\tCYCLE\tPLANNED_US\tTASK_US\tACQ_START_US\tACQ_END_US\tSYNC_US\tSAMPLE_ACK_US\tCOMMIT_US\tCOMMIT_ACK_US\tCOMPLETE_US\tREL_START_US\tREL_END_US\tNEXT_WAKE_US\tSYNC_N\tCOMMIT_N\tOUTCOME");
  for (uint32_t i = start; i < end; ++i) {
    Trace t{};
    portENTER_CRITICAL(&g_mux);
    const bool present = g_recordCount - i <= MASTER_RADIO_TRACE_LENGTH;
    if (present)
      t = g_records[i % MASTER_RADIO_TRACE_LENGTH];
    portEXIT_CRITICAL(&g_mux);
    if (!present)
      continue;
    Serial.printf(
        "%lu\t%lu\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%u\t%u\t%u\n",
        (unsigned long)t.sequence, (unsigned long)t.cycle, (long long)t.plannedUs,
        (long long)t.taskUs, (long long)t.acquireStartUs, (long long)t.acquireEndUs,
        (long long)t.syncUs, (long long)t.sampleUs, (long long)t.commitUs, (long long)t.commitAckUs,
        (long long)t.completeUs, (long long)t.releaseStartUs, (long long)t.releaseEndUs,
        (long long)t.nextWakeUs, t.syncAttempts, t.commitAttempts, t.outcome);
  }
  return true;
}
