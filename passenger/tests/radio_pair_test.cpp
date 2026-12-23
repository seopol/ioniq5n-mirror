// 운전석과 보조석의 실제 상태 머신을 사용하고, 독립된 시계와 무선 통신, ADC, 타이머는
// 같은 조건에서 결과를 재현할 수 있도록 모의 구현한다. FreeRTOS와 전파의 물리적 특성은 모사하지 않는다.
#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/queue.h>
#include <WiFi.h>
#include <algorithm>
#include <cstdlib>

namespace master_side {
#include MASTER_SOURCE
void mirrorSensorsRadioAttempt(MirrorSensorCommand, uint32_t, esp_err_t) {}
void mirrorSensorsRadioFailed(MirrorSensorCommand, uint32_t) { ++mockFailed; }
void mirrorSensorsRadioApplied(MirrorSensorCommand, uint32_t, uint16_t) { ++mockApplied; }
void mirrorSensorsRadioSample(uint16_t, uint16_t, uint8_t, uint32_t, int64_t, int64_t) { ++mockSamples; }
void mirrorSensorsRadioInvalidate() { ++mockInvalidates; }
void mirrorSensorsRadioRejected() {}
bool mirrorSensorsRadioReinitialize() { ++mockReinits; return true; }
}
#include "../src/slave_radio.cpp"
namespace m = master_side;
namespace s = slave_radio;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "FAIL line %d at %lld: %s\n", __LINE__, (long long)mockNowUs, #x); std::exit(1); } } while (0)
static constexpr uint8_t masterMacAddress[6] = {2,0,0,0,1,1};
static constexpr uint8_t slaveMacAddress[6] = {2,0,0,0,2,1};
struct AdcEvent { uint32_t token; int64_t due, at; unsigned generation; bool done = false; };
static std::vector<AdcEvent> adcs;
static PassengerAdcSample latestAdc{};
static uint32_t sampleSequence = 0, adcMeasurements = 0;
static uint16_t appliedSensorPeriod = MIRROR_SENSOR_IDLE_PERIOD_MS;
static uint32_t ackSuccessSequence = 0, ackSuccessSession = 0;
static unsigned slaveReleases = 0, apStarts = 0;
static int dropType = 0, dropCount = 0, duplicateType = 0;
static int missingCallbackSide = -1;
static int missingCallbackType = 0, failingCallbackType = 0;
static int64_t extraAckCallbackUs = 0;
static bool powered[2] = {true, true};
static int64_t rfOnUs[2] = {0, 0};
void passengerMirrorSensorsRequestSample(uint32_t token) {
  adcs.push_back({token, mockNowUs + 300, mockNowUs + mockClockOffset[1], mockGeneration[1], false});
}
PassengerAdcSample passengerMirrorSensorsLatestSample() { return latestAdc; }
void passengerMirrorSensorsSetPeriod(uint16_t period) { appliedSensorPeriod = period; }
void requestStartApMode() { ++apStarts; }

static void released(int side) {
  if (side == 1) {
    ++slaveReleases;
    CHECK(!s::pendingTx && !s::ackDrain && !s::ackNeeded);
    if (s::state == MirrorSyncMode::Recovery) { CHECK(!s::searchOpen && !s::waitCommit); return; }
    CHECK(s::appliedValid && s::appliedCommit.header.sequence == ackSuccessSequence);
    CHECK(s::appliedCommit.header.sessionId == ackSuccessSession);
  }
}
static void pumpTasks() {
  for (unsigned n = 0; n < 100; ++n) {
    if (!mockEvents[0] && !mockEvents[1]) return;
    for (int side = 0; side < 2; ++side) {
      const uint32_t bits = mockEvents[side]; mockEvents[side] = 0;
      if (!powered[side]) continue;
      if (!bits) continue;
      mockSide = side;
      if (side == 0) m::processEvents(bits, esp_timer_get_time());
      else s::processEvents(bits, esp_timer_get_time());
    }
  }
  CHECK(false); // 이벤트를 기다리는 동안 반복 검사로 CPU를 점유하지 않고 대기해야 한다.
}
static void runFor(int64_t duration) {
  const int64_t end = mockNowUs + duration;
  unsigned iterations = 0;
  pumpTasks();
  while (mockNowUs < end) {
    CHECK(++iterations < 100000);
    int64_t next = end;
    for (const auto *t : mockTimers) if (powered[t->side] && t->active && !t->deleted) next = std::min(next, t->due);
    for (const auto &f : mockFrames) {
      if (!f.delivered) next = std::min(next, f.deliverUs);
      if (!f.done) next = std::min(next, f.doneUs);
    }
    for (const auto &a : adcs) if (!a.done) next = std::min(next, a.due);
    CHECK(next >= mockNowUs);
    for (int side = 0; side < 2; ++side) if (powered[side] && mockWakeRefs[side]) rfOnUs[side] += next - mockNowUs;
    mockNowUs = next;
    for (auto *t : mockTimers) if (powered[t->side] && t->active && !t->deleted && t->due <= mockNowUs) {
      if (t->period) t->due += t->period; else t->active = false;
      mockSide = t->side; t->args.callback(t->args.arg);
    }
    for (auto &a : adcs) if (!a.done && a.due <= mockNowUs) {
      a.done = true;
      if (!powered[1] || a.generation != mockGeneration[1]) continue;
      latestAdc = {1500, 1600, 3, ++sampleSequence, a.token, a.at}; ++adcMeasurements;
      mockSide = 1; s::sampleReady();
    }
    for (auto &f : mockFrames) {
      if (!f.delivered && f.deliverUs <= mockNowUs) {
        f.delivered = true;
        if (!powered[f.side] || f.generation != mockGeneration[f.side]) continue;
        const int receiver = 1 - f.side;
        f.success = powered[receiver] && (receiver == 0 ? m::g_held : s::held);
        const int type = f.bytes[3];
        bool drop = false;
        if (type == dropType && dropCount) { --dropCount; drop = true; }
        if (f.success && !drop) {
          mockSide = receiver;
          if (receiver == 0) m::masterRadioOnReceive(slaveMacAddress, f.bytes.data(), static_cast<int>(f.bytes.size()));
          else s::onReceive(masterMacAddress, f.bytes.data(), static_cast<int>(f.bytes.size()));
          if (duplicateType == type && receiver == 1) {
            s::onReceive(masterMacAddress, f.bytes.data(), static_cast<int>(f.bytes.size())); duplicateType = 0;
          }
        }
      }
      if (!f.done && f.doneUs <= mockNowUs) {
        // 무선 패킷 전달과 별개로 CommitAck 송신 완료 통지만 지연시킨다.
        if (f.side == 1 && f.bytes[3] == 4 && extraAckCallbackUs) {
          f.doneUs += extraAckCallbackUs; extraAckCallbackUs = 0; continue;
        }
        f.done = true;
        if (!powered[f.side] || f.generation != mockGeneration[f.side]) continue;
        if (missingCallbackSide == f.side && (!missingCallbackType || missingCallbackType == f.bytes[3])) {
          missingCallbackSide = -1; continue;
        }
        if (f.side == 1 && failingCallbackType == f.bytes[3]) { f.success = false; failingCallbackType = 0; }
        mockSide = f.side;
        if (f.side == 0) m::masterRadioOnSent(f.destination, f.success ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
        else {
          if (f.bytes[3] == 4 && f.success) {
            MirrorSyncHeader h{}; memcpy(&h, f.bytes.data(), sizeof(h));
            ackSuccessSequence = h.sequence; ackSuccessSession = h.sessionId;
          }
          s::onSent(f.destination, f.success ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
        }
      }
    }
    pumpTasks();
  }
}
static void init() {
  mockOnRelease = released;
  mockSide = 0; CHECK(m::masterRadioBegin(true));
  m::g_session = 0x12345678; m::g_watchdogUs = m::g_lastPeerUs = esp_timer_get_time();
  CHECK(m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 500, 1) == ESP_OK);
  mockSide = 1; CHECK(s::begin()); s::bootId = 42; s::watchdogUs = esp_timer_get_time(); s::acquire();
}
static void healthy() {
  runFor(1200000);
  runFor(10000); // 깨어난 직후가 아니라 주기 경계에서 통신을 마친 뒤 상태를 확인한다.
  // 복구 중에도 정해진 탐색 구간 사이에는 절전 상태로 들어간다.
  if (!m::g_confirmed || s::state != MirrorSyncMode::Idle ||
      m::g_stats.successful < 2 || s::stats.complete < 2) runFor(2500000);
  if (!m::g_confirmed) std::fprintf(stderr, "DEBUG m state=%u phase=%u on=%d end=%lld next=%lld action=%lld success=%u fail=%u rejected=%u; s state=%u on=%d wait=%d pending=%d ack=%d next=%lld deadline=%lld success=%u rejected=%u\n",
      unsigned(m::g_state), unsigned(m::g_txn.phase), m::g_searchOpen, (long long)m::g_searchEndUs,
      (long long)m::g_nextSearchUs, (long long)m::g_actionUs, m::g_stats.successful, m::g_stats.failed, m::g_stats.rejected,
      unsigned(s::state), s::searchOpen, s::waitCommit, s::pendingTx, s::ackDrain,
      (long long)s::nextSearchUs, (long long)s::commitDeadlineUs, s::stats.complete, s::stats.rejected);
  CHECK(m::g_confirmed && m::g_confirmedMode == m::MirrorSyncMode::Idle);
  CHECK(s::state == MirrorSyncMode::Idle && !s::ackDrain);
  CHECK(!m::g_held && !s::held && slaveReleases >= 2);
  CHECK(m::g_stats.successful >= 2 && s::stats.complete >= 2);
  CHECK(s::isOnline()); // 정상적인 Idle 절전 중에는 연결 끊김으로 표시되지 않아야 한다.
  for (uint32_t i = 0; i < s::traceCount && i < SLAVE_TRACE_LENGTH; ++i) {
    const auto &t = s::traces[i];
    if (t.outcome == 1 && t.planned < t.syncRx) CHECK(t.task == t.planned);
  }
}
static void activeIdle() {
  healthy();
  mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 20, 2);
  runFor(700000);
  CHECK(m::g_confirmedMode == m::MirrorSyncMode::Active && s::state == MirrorSyncMode::Active);
  CHECK(m::g_held && s::held && mockSamples > 8);
  CHECK(s::isOnline());
  mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 500, 3);
  runFor(700000); CHECK(!m::g_held && !s::held && s::state == MirrorSyncMode::Idle);
}
static void apMode(bool loseCallback) {
  healthy();
  if (loseCallback) { missingCallbackSide = 1; missingCallbackType = 4; }
  mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::EnterApMode, 0, 2);
  runFor(loseCallback ? 1500000 : 900000);
  CHECK(m::g_apComplete && s::apStarted && apStarts == 1);
  CHECK(!s::ackDrain && !s::pendingTx);
  CHECK(!s::isOnline()); // AP 모드의 초록색 표시가 다른 상태 표시보다 우선한다.
}
static void rebootMaster(bool prepare = true) {
  if (prepare) healthy();
  ++mockGeneration[0]; mockEvents[0] = 0; mockWakeRefs[0] = 0;
  mockClockOffset[0] = 1000 - mockNowUs; mockSide = 0;
  m::g_mailbox = m::Request{}; m::g_request = m::Request{}; m::g_txn = m::Transaction{};
  m::g_confirmed = m::g_held = m::g_txPending = m::g_sampleKnown = m::g_pendingRequest = false;
  m::g_uncertain = true; m::g_requestFailed = m::g_reinitialized = m::g_apComplete = false;
  m::g_state = m::g_confirmedMode = m::MirrorSyncMode::Recovery;
  m::g_session = 0x87654321; m::g_wireSequence = m::g_slaveBoot = m::g_appliedSequence = m::g_appliedCycle = 0;
  m::g_epochUs = esp_timer_get_time(); m::g_actionUs = 0;
  m::g_peerApUntilUs = 0; m::g_resumeRequest = m::Request{};
  m::g_searchOpen = false; m::g_searchEndUs = m::g_nextSearchUs = 0;
  m::g_lastServedSlot = m::g_lastObservedSlot = m::g_agreedNextWakeUs = m::g_drainUntilUs = 0;
  m::g_watchdogUs = esp_timer_get_time(); m::g_txEvent = false; m::g_stats.clockValid = false;
  xQueueReset(m::g_rx); esp_timer_stop(m::g_deadlineTimer);
  m::g_nextDueUs = m::g_epochUs + m::MASTER_IDLE_PERIOD_US; m::g_dueUs = 0;
  esp_timer_stop(m::g_slotTimer);
  esp_timer_start_periodic(m::g_slotTimer, m::MASTER_IDLE_PERIOD_US);
  m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 500, 1);
}
static void rebootSlave(bool prepare = true) {
  if (prepare) healthy();
  ++mockGeneration[1]; mockEvents[1] = 0; mockWakeRefs[1] = 0;
  mockClockOffset[1] = 1000 - mockNowUs; mockSide = 1;
  s::state = MirrorSyncMode::Recovery; s::session = s::highestSequence = 0; s::bootId = 99;
  s::known = s::appliedValid = s::syncValid = s::sampleValid = s::waitCommit = false;
  s::sampleQueued = s::sensorQueued = s::ackNeeded = s::ackDrain = s::ackCounted = false;
  s::held = s::pendingTx = s::clockValid = s::watchdogArmed = s::reinitialized = s::apStarted = false;
  s::normalSessionConfirmed = false; s::published.online = false;
  s::waitingAdc = 0; s::adcPurpose = s::AdcPurpose::None;
  s::appliedCommit = MirrorSyncCommit{}; s::sync = MirrorSyncRequest{};
  s::nextResyncUs = s::nextAdcUs = esp_timer_get_time(); s::drainUntilUs = 0;
  s::commitDeadlineUs = s::ackDeadlineUs = s::windowEndUs = s::NEVER;
  s::listening = false; s::txEvent = false; s::armedWakeUs = 0;
  s::searchOpen = false; s::searchEndUs = 0; s::nextSearchUs = esp_timer_get_time();
  s::apTransportStopped = false;
  s::watchdogArmed = true; s::watchdogUs = esp_timer_get_time();
  std::fill(std::begin(s::retired), std::end(s::retired), 0U);
  sampleSequence = 0; xQueueReset(s::queue);
  esp_timer_stop(s::wakeTimer); esp_timer_stop(s::deadlineTimer); s::acquire(); s::sampleReady();
  mockEvents[1] |= s::DEADLINE;
}
static void slaveWatchdog() {
  const int64_t first = s::watchdogUs + SLAVE_REINIT_US - mockClockOffset[1];
  runFor(first - mockNowUs - 1); CHECK(s::stats.reinit == 0);
  runFor(1); CHECK(s::stats.reinit == 1 && s::reinitialized);
  const int64_t second = s::watchdogUs + SLAVE_REBOOT_US - mockClockOffset[1];
  runFor(second - mockNowUs - 1); CHECK(s::stats.reinit == 1);
  bool rebooted = false;
  try { runFor(1); } catch (const std::runtime_error &e) {
    rebooted = mockSide == 1 && !std::strcmp(e.what(), "restart");
  }
  CHECK(rebooted && mockNowUs == second);
  std::printf("Slave watchdog: reinit at 20s, reboot after further 20s\n");
}
int main(int argc, char **argv) {
  CHECK(argc == 2);
  const char *name = argv[1];
  if (!strcmp(name, "negative_clock")) mockClockOffset[1] = -500000;
  if (!strcmp(name, "duplicate_sync")) duplicateType = 1;
  if (!strcmp(name, "drop_sync")) { dropType = 1; dropCount = 1; }
  if (!strcmp(name, "drop_sample")) { dropType = 2; dropCount = 1; }
  if (!strcmp(name, "drop_commit")) { dropType = 3; dropCount = 1; }
  if (!strcmp(name, "drop_commit_ack")) { dropType = 4; dropCount = 1; }
  if (!strcmp(name, "ack_callback_delay")) extraAckCallbackUs = 20000;
  if (!strcmp(name, "led_session")) extraAckCallbackUs = 20000;
  if (!strcmp(name, "ack_callback_missing")) { missingCallbackSide = 1; missingCallbackType = 4; }
  if (!strcmp(name, "ack_callback_failure")) failingCallbackType = 4;
  init();
  if (!strcmp(name, "snapshot_period_idle") || !strcmp(name, "snapshot_period_active")) {
    healthy(); mockSide = 1;
    const bool active = !strcmp(name, "snapshot_period_active");
    auto request = s::sync;
    request.header.sequence++; request.header.flags = MIRROR_SYNC_TRANSITION;
    request.header.mode = active ? MirrorSyncMode::Active : MirrorSyncMode::Idle;
    request.idlePeriodMs = 1000; request.activePeriodMs = 10;
    request.effectiveCycle = request.cycle + (active ? 0 : 1);
    request.masterTxUs = mockNowUs; request.nextWakeUs = mockNowUs + 500000;
    s::consumeSync(request, masterMacAddress, esp_timer_get_time());
    runFor(1000); mockSide = 1; CHECK(s::sampleValid && !s::pendingTx);
    MirrorSyncCommit commit{};
    commit.header = request.header; commit.header.messageType = MirrorSyncType::Commit;
    commit.cycle = request.cycle; commit.effectiveCycle = request.effectiveCycle;
    commit.nextWakeUs = request.nextWakeUs; commit.masterTxUs = mockNowUs;
    commit.slaveMinusMasterUs = mockClockOffset[1]; commit.roundTripUs = 200;
    commit.sampleSequence = s::sample.sequence;
    s::consumeCommit(commit, esp_timer_get_time()); s::publish();
    CHECK(s::state == request.header.mode && s::appliedCommit.header.sequence == request.header.sequence);
    PassengerMirrorSensorSnapshot snapshot{}; s::fillSnapshot(snapshot);
    CHECK(appliedSensorPeriod == (active ? 10 : 1000));
    CHECK(snapshot.transmitPeriodMs == appliedSensorPeriod);
    s::recovery(); s::publish(); s::fillSnapshot(snapshot);
    CHECK(snapshot.transmitPeriodMs == SLAVE_RECOVERY_PERIOD_US / 1000);
  }
  else if (!strcmp(name, "recovery_commit_idle") || !strcmp(name, "recovery_commit_active") || !strcmp(name, "recovery_commit_ap")) {
    healthy(); mockSide=1;
    const auto mode=!strcmp(name,"recovery_commit_ap") ? MirrorSyncMode::Ap
        : !strcmp(name,"recovery_commit_active") ? MirrorSyncMode::Active : MirrorSyncMode::Idle;
    auto request=s::sync;
    request.header.sequence++; request.header.mode=mode; request.header.flags=MIRROR_SYNC_TRANSITION;
    request.effectiveCycle=request.cycle+(mode==MirrorSyncMode::Idle ? 1 : 0);
    request.masterTxUs=mockNowUs; request.nextWakeUs=mockNowUs+500000;
    s::consumeSync(request,masterMacAddress,esp_timer_get_time());
    runFor(1000); mockSide=1; CHECK(s::sampleValid && !s::pendingTx);
    MirrorSyncCommit c{}; c.header=request.header; c.header.messageType=MirrorSyncType::Commit;
    c.cycle=request.cycle; c.effectiveCycle=request.effectiveCycle; c.nextWakeUs=request.nextWakeUs;
    c.masterTxUs=mockNowUs; c.slaveMinusMasterUs=mockClockOffset[1];
    c.roundTripUs=200; c.sampleSequence=s::sample.sequence;
    s::consumeCommit(c,esp_timer_get_time()); CHECK(s::state==mode && s::ackDrain);
    s::recovery(); const auto rejects=s::stats.rejected;
    s::consumeCommit(c,esp_timer_get_time());
    CHECK(s::state==MirrorSyncMode::Recovery && !s::ackDrain && !s::ackNeeded && !s::clockValid);
    CHECK(s::stats.rejected==rejects+1 && !s::apStarted);
    const auto sends=mockSends.size(); s::processEvents(s::DEADLINE,esp_timer_get_time());
    CHECK(mockSends.size()==sends+1 && mockSends.back()[3]==static_cast<uint8_t>(MirrorSyncType::Resync));
    healthy(); CHECK(!s::apStarted && s::state==MirrorSyncMode::Idle);
  }
  else if (!strcmp(name, "normal_duplicate_commit")) {
    healthy(); mockSide=1;
    s::consumeCommit(s::appliedCommit,esp_timer_get_time());
    CHECK(s::state==MirrorSyncMode::Idle && s::clockValid && s::ackDrain && s::ackNeeded);
    s::sendReady(esp_timer_get_time()); CHECK(s::pendingTx && s::txType==MirrorSyncType::CommitAck);
    s::onSent(masterMacAddress,ESP_NOW_SEND_SUCCESS); s::consumeTx();
    CHECK(!s::pendingTx && !s::ackDrain && s::normalSessionConfirmed);
  }
  else if (!strcmp(name, "late_ack_fail") || !strcmp(name, "late_ack_success")) {
    healthy();
    const auto failures = s::stats.fail, completed = s::stats.complete;
    const bool failCallback = !strcmp(name, "late_ack_fail");
    extraAckCallbackUs = 40000;
    if (failCallback) failingCallbackType = 4;
    const int64_t slot = m::g_agreedNextWakeUs;
    runFor(slot - mockNowUs + 35000);
    CHECK(s::state == MirrorSyncMode::Recovery && s::pendingTx);
    CHECK(!s::ackDrain && !s::ackNeeded && !s::normalSessionConfirmed);
    CHECK(s::stats.fail == failures + 1 && s::stats.complete == completed);
    runFor(10000);
    CHECK(!s::pendingTx && !s::ackDrain && !s::ackNeeded && !s::normalSessionConfirmed);
    CHECK(s::stats.fail == failures + 1 && s::stats.complete == completed);
    healthy(); CHECK(s::isOnline());
  }
  else if (!strcmp(name, "late_ack_after_recovery_duplicate")) {
    healthy(); mockSide = 1;
    MirrorSyncCommitAck ack{}; ack.header = s::appliedCommit.header;
    ack.header.messageType = MirrorSyncType::CommitAck;
    s::ackDrain = true;
    CHECK(s::send(&ack, sizeof(ack), MirrorSyncType::CommitAck, ack.header.sequence, masterMacAddress));
    const auto completed = s::stats.complete;
    s::recovery();
    s::consumeCommit(s::appliedCommit, esp_timer_get_time());
    CHECK(!s::ackDrain && !s::ackNeeded && s::txAckGeneration != s::ackGeneration);
    s::onSent(masterMacAddress, ESP_NOW_SEND_SUCCESS); s::consumeTx();
    CHECK(!s::pendingTx && !s::ackDrain && !s::ackNeeded);
    CHECK(s::stats.complete == completed && !s::normalSessionConfirmed);
  }
  else if (!strcmp(name, "led_session")) {
    CHECK(!s::isOnline());
    runFor(2000);
    CHECK(s::appliedValid && s::ackDrain && !s::isOnline());
    runFor(25000);
    CHECK(s::isOnline() && !s::held);
    const int64_t nextSlot = m::g_agreedNextWakeUs;
    extraAckCallbackUs = 20000;
    runFor(nextSlot - mockNowUs + 2000);
    CHECK(s::ackDrain && s::isOnline()); // 정상적으로 통신할 때마다 LED가 깜빡이지 않아야 한다.
    runFor(25000); CHECK(s::isOnline() && !s::held);
    mockSide = 1; s::recovery(); s::publish(); mockEvents[1] |= s::DEADLINE;
    CHECK(!s::isOnline()); healthy(); CHECK(s::isOnline());
    powered[0] = false; runFor(2000000);
    CHECK(s::state == MirrorSyncMode::Recovery && !s::isOnline());
    powered[0] = true; rebootMaster(false); healthy(); CHECK(s::isOnline());
  }
  else if (!strcmp(name, "late_search_wakeup")) {
    powered[0] = false; s::nextSearchUs -= 7000;
    runFor(1000);
    CHECK(s::held && s::searchEndUs >= mockNowUs + mockClockOffset[1] + SLAVE_SEARCH_WINDOW_US - 1000);
    runFor(SLAVE_SEARCH_WINDOW_US); CHECK(!s::held && rfOnUs[1] == SLAVE_SEARCH_WINDOW_US);
  }
  else if (!strncmp(name, "phase_", 6)) {
    s::nextSearchUs += std::strtoll(name + 6, nullptr, 10);
    runFor(3100000);
    CHECK(m::g_confirmed && s::state == MirrorSyncMode::Idle);
  }
  else if (!strcmp(name, "slave_boot_watchdog")) {
    powered[0] = false;
    slaveWatchdog();
    CHECK(s::state == MirrorSyncMode::Recovery && rfOnUs[1] < 2900000);
    CHECK(mockApplied == 0 && s::stats.complete == 0);
    powered[0] = true; rebootMaster(false); rebootSlave(false); healthy();
  }
  else if (!strcmp(name, "master_alone")) {
    powered[1] = false;
    runFor(35000000);
    CHECK(!m::g_confirmed && m::g_stats.reinitializations == 1);
    CHECK(rfOnUs[0] <= 9200000 && mockApplied == 0);
    powered[1] = true; rebootSlave(false); healthy();
    std::printf("Master-alone RF-on <=26.3%% over 35s; late Slave connected\n");
  }
  else if (!strcmp(name, "slave_disconnect_watchdog")) {
    activeIdle();
    mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 20, 4);
    runFor(700000); CHECK(s::state == MirrorSyncMode::Active);
    powered[0] = false; const int64_t before = rfOnUs[1];
    runFor(1000000); // 전원을 끄는 시점에 이미 완료 처리 중인 프레임은 마저 처리한다.
    slaveWatchdog();
    CHECK(s::state == MirrorSyncMode::Recovery && rfOnUs[1] - before < 3100000);
    powered[0] = true; rebootMaster(false); rebootSlave(false); healthy();
  }
  else if (!strcmp(name, "slave_off_after_idle")) {
    healthy(); const unsigned applied = mockApplied, invalidated = mockInvalidates;
    powered[1] = false; runFor(8000000);
    CHECK(m::g_state == m::MirrorSyncMode::Recovery && !m::g_confirmed);
    CHECK(mockApplied == applied && mockInvalidates > invalidated);
    powered[1] = true; rebootSlave(false); healthy();
  }
  else if (!strcmp(name, "active_offline_request")) {
    healthy(); powered[1] = false;
    mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod, 20, 2);
    const unsigned applied = mockApplied; runFor(4000000);
    CHECK(mockFailed == 1 && mockApplied == applied && !m::g_confirmed);
    CHECK(m::g_requestFailed && m::g_state == m::MirrorSyncMode::Recovery);
  }
  else if (!strcmp(name, "ack_cross_search_window")) {
    s::nextSearchUs += 25100; extraAckCallbackUs = 29000;
    runFor(100000);
    CHECK(m::g_confirmed && s::stats.complete == 1 && !s::held);
    CHECK(s::trace.ackDone > s::searchEndUs && s::trace.releaseStart >= s::trace.ackDone);
  }
  else if (!strcmp(name, "prolonged_commit_loss_power")) {
    dropType = 3; dropCount = 100000; runFor(10000000);
    CHECK(!m::g_confirmed && s::stats.complete == 0 && mockApplied == 0);
    CHECK(rfOnUs[0] < 3000000 && rfOnUs[1] < 4000000);
    dropCount = 0; healthy();
  }
  else if (!strcmp(name, "active_idle")) activeIdle();
  else if (!strcmp(name, "ap")) apMode(false);
  else if (!strcmp(name, "ap_ack_callback_missing")) apMode(true);
  else if (!strcmp(name, "ap_slave_reboot")) {
    apMode(false); rebootSlave(false); runFor(4000000);
    CHECK(m::g_confirmed && m::g_confirmedMode == m::MirrorSyncMode::Idle);
    CHECK(s::state == MirrorSyncMode::Idle && !s::apStarted && apStarts == 1);
    CHECK(!m::g_apComplete && m::g_request.command == m::MirrorSensorCommand::SetTransmitPeriod);
  }
  else if (!strcmp(name, "ap_failed_request")) {
    healthy(); dropType = 4; dropCount = 100000;
    mockSide = 0; m::masterRadioRequest(m::MirrorSensorCommand::EnterApMode, 0, 2);
    runFor(9000000);
    CHECK(mockFailed == 1 && m::g_request.command == m::MirrorSensorCommand::SetTransmitPeriod);
    dropCount = 0; rebootSlave(false); runFor(4000000);
    CHECK(m::g_confirmed && s::state == MirrorSyncMode::Idle && !s::apStarted && apStarts == 1);
  }
  else if (!strcmp(name, "ap_master_watchdog")) {
    apMode(false);
    const int64_t first = m::g_watchdogUs + m::MASTER_TRANSPORT_REINIT_US;
    runFor(first - mockNowUs - 1); CHECK(m::g_stats.reinitializations == 0);
    runFor(1); CHECK(m::g_stats.reinitializations == 1 && !m::g_apComplete);
    CHECK(s::apStarted && s::apTransportStopped && s::queue->entries.empty());
    CHECK(!s::wakeTimer->active && !s::deadlineTimer->active && s::stats.reinit == 0);
    const int64_t second = m::g_watchdogUs + m::MASTER_TRANSPORT_REBOOT_US;
    runFor(second - mockNowUs - 1);
    bool restarted = false;
    try { runFor(1); } catch (const std::runtime_error &e) {
      restarted = mockSide == 0 && !std::strcmp(e.what(), "restart");
    }
    CHECK(restarted);
  }
  else if (!strcmp(name, "master_restart")) { rebootMaster(); healthy(); CHECK(s::session == m::g_session); }
  else if (!strcmp(name, "slave_restart")) { rebootSlave(); healthy(); CHECK(m::g_slaveBoot == 99); }
  else if (!strcmp(name, "three_cycles_lost")) {
    healthy(); dropType = 1; dropCount = 18; runFor(2300000);
    CHECK(m::g_stats.recoveries > 0 && s::stats.recoveries > 0);
    CHECK(m::g_confirmed && s::state == MirrorSyncMode::Idle);
  }
  else if (!strcmp(name, "prolonged_commit_loss")) {
    dropType = 3; dropCount = 1000; runFor(300000);
    CHECK(!m::g_confirmed && m::g_held && mockApplied == 0 && s::stats.complete == 0);
    dropCount = 0; healthy();
  }
  else healthy();
  CHECK(mockWakeRefs[0] >= 0 && mockWakeRefs[0] <= 1 && mockWakeRefs[1] >= 0 && mockWakeRefs[1] <= 1);
  std::printf("PASS %s master_ok=%lu slave_ok=%lu slave_release=%u\n", name,
      (unsigned long)m::g_stats.successful, (unsigned long)s::stats.complete, slaveReleases);
}

