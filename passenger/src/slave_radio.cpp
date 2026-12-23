#include "slave_radio.h"
#include "slave_radio_config.h"
#include "slave_radio_policy.h"
#include "passenger_mirror_sensors.h"
#include "ap_ota.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/queue.h>
#include <string.h>

static_assert(WIFI_STA_DISCONNECTED_PM_ENABLED, "Disconnected PM must be enabled");
namespace slave_radio {
namespace {
constexpr uint32_t RX = 1, TX = 2, ADC = 4, WAKE = 8, DEADLINE = 16;
constexpr int64_t NEVER = INT64_MAX / 2;
constexpr uint8_t BROADCAST[6] = {255,255,255,255,255,255};
struct Receive { int64_t atUs; uint8_t mac[6]; uint16_t length; uint8_t bytes[MIRROR_SYNC_MAX_PACKET]; };
struct Status {
  MirrorSyncMode mode = MirrorSyncMode::Recovery;
  uint16_t transmitPeriodMs = MIRROR_SENSOR_IDLE_PERIOD_MS;
  uint32_t session = 0, bootId = 0, sequence = 0, cycle = 0;
  uint32_t sync = 0, commit = 0, complete = 0, fail = 0, retries = 0;
  uint32_t rejected = 0, recoveries = 0, reinit = 0, txFail = 0, sent = 0, ack = 0, ackFail = 0;
  uint32_t queueErrors = 0, timerErrors = 0, missed = 0, wakeN = 0;
  uint32_t searchWindows = 0;
  bool searchOpen = false;
  int64_t nextSearch = 0;
  uint64_t wakeSum = 0, wakeMax = 0;
  int64_t offset = 0, nextWake = 0, lastCommunication = 0;
  uint32_t guard = 0;
  bool held = false, pendingTx = false, waitCommit = false, ackDrain = false;
  bool online = false, known = false, reinitialized = false, watchdog = false;
  int acquireResult = 0, releaseResult = 0;
};
struct Trace {
  uint32_t sequence = 0, cycle = 0;
  int64_t planned = 0, task = 0, acqStart = 0, acqEnd = 0, syncRx = 0;
  int64_t sampleTx = 0, commitRx = 0, ackTx = 0, ackDone = 0;
  int64_t releaseStart = 0, releaseEnd = 0, nextWake = 0;
  uint8_t outcome = 0;
};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t task = nullptr;
QueueHandle_t queue = nullptr;
esp_timer_handle_t wakeTimer = nullptr, deadlineTimer = nullptr;
bool txEvent = false, txSuccess = false, overflow = false;
bool apTransportStopped = false;  // 콜백 처리를 제어하는 공유 변수로, mux로 보호한다.
uint8_t expectedTxMac[6]{};
uint32_t queueErrors = 0;
Status published{};
Trace traces[SLAVE_TRACE_LENGTH]{};
uint32_t traceCount = 0;

// 담당 태스크에서만 변경하는 상태다. ADC와 Wi-Fi 콜백은 결과와 이벤트만 전달한다.
Status stats{};
Trace trace{};
MirrorSyncMode state = MirrorSyncMode::Recovery;
MirrorSyncRequest sync{};
MirrorSyncCommit appliedCommit{};
PassengerAdcSample sample{};
uint8_t masterMac[6]{};
bool known = false, transportReady = false, held = false, pendingTx = false;
bool syncValid = false, sampleValid = false, waitCommit = false, sampleQueued = false;
bool appliedValid = false, ackNeeded = false, ackDrain = false, ackCounted = false;
bool listening = false, clockValid = false, reinitialized = false, watchdogArmed = false;
bool apStarted = false;
bool normalSessionConfirmed = false; // 표시 전용으로, 정상적인 Idle 통신 중에는 유지한다.
bool searchOpen = false;
int64_t nextSearchUs = 0, searchEndUs = 0;
uint32_t session = 0, bootId = 0, highestSequence = 0;
uint32_t retired[SLAVE_RETIRED_SESSIONS]{}, retiredIndex = 0;
uint32_t adcToken = 0, waitingAdc = 0;
enum class AdcPurpose : uint8_t { None, Sync, Sensor, Background };
AdcPurpose adcPurpose = AdcPurpose::None;
PassengerAdcSample sensorSample{};
bool sensorQueued = false;
MirrorSyncType txType = MirrorSyncType::Resync;
uint32_t txSession = 0, txSequence = 0;
uint32_t ackGeneration = 0, txAckGeneration = 0;
uint8_t activeFailures = 0, misses = 0;
int64_t syncReceivedUs = 0, commitDeadlineUs = NEVER, ackDeadlineUs = NEVER, ackRetryUs = 0;
int64_t inFlightUs = 0, watchdogUs = 0, nextResyncUs = 0, drainUntilUs = 0;
int64_t nextAdcUs = 0, nextMasterUs = 0, nextLocalSlotUs = 0, nextWakeUs = 0;
int64_t windowEndUs = NEVER, armedWakeUs = 0, apAtUs = NEVER;
int64_t offsetUs = 0, uncertaintyUs = 0;
uint32_t nextCycle = 0;
uint16_t idleMs = 500, activeMs = 20, leadUs = 3000;
uint32_t guardUs = 3000;

void notify(uint32_t bits) { if (task) xTaskNotify(task, bits, eSetBits); }
void wakeCallback(void *) { notify(WAKE); }
void deadlineCallback(void *) { notify(DEADLINE); }
void saveTrace(uint8_t outcome) {
  trace.outcome = outcome;
  portENTER_CRITICAL(&mux);
  traces[traceCount++ % SLAVE_TRACE_LENGTH] = trace;
  portEXIT_CRITICAL(&mux);
}
void publish() {
  stats.online = normalSessionConfirmed && transportReady && known && appliedValid && clockValid &&
      (state == MirrorSyncMode::Idle || state == MirrorSyncMode::Active);
  stats.mode = state; stats.session = session; stats.bootId = bootId;
  stats.transmitPeriodMs = state == MirrorSyncMode::Active ? activeMs
      : state == MirrorSyncMode::Recovery ? SLAVE_RECOVERY_PERIOD_US / 1000 : idleMs;
  stats.sequence = appliedValid ? appliedCommit.header.sequence : 0;
  stats.cycle = nextCycle; stats.held = held; stats.pendingTx = pendingTx;
  stats.waitCommit = waitCommit; stats.ackDrain = ackDrain; stats.known = known;
  stats.offset = offsetUs; stats.guard = guardUs; stats.nextWake = nextWakeUs;
  stats.reinitialized = reinitialized;
  stats.watchdog = watchdogArmed && state != MirrorSyncMode::Ap;
  stats.searchOpen = state == MirrorSyncMode::Recovery && searchOpen;
  stats.nextSearch = nextSearchUs;
  portENTER_CRITICAL(&mux);
  stats.queueErrors = queueErrors;
  published = stats;
  
  portEXIT_CRITICAL(&mux);
}
void recovery() {
  ++ackGeneration; // 기존 송신 완료 콜백을 받을 수 있도록 유지하면서 이전 ACK 작업을 종료한다.
  normalSessionConfirmed = false;
  if (state != MirrorSyncMode::Recovery || !nextSearchUs) {
    nextSearchUs = esp_timer_get_time(); searchEndUs = 0; searchOpen = false;
  }
  if (state != MirrorSyncMode::Recovery) ++stats.recoveries;
  state = MirrorSyncMode::Recovery;
  listening = false; waitCommit = false; sampleQueued = false; sensorQueued = false;
  // 동기화 실패 후 남은 ACK 작업 때문에 무선부가 계속 켜져 있지 않도록 한다.
  // 이미 대기열에 넣은 프레임은 pendingTx로 추적하며 콜백 또는 시간 초과 시 정리한다.
  ackNeeded = ackDrain = false;
  clockValid = false;
  commitDeadlineUs = NEVER;
  nextResyncUs = esp_timer_get_time();
  nextAdcUs = nextResyncUs + SLAVE_RECOVERY_PERIOD_US;
  esp_timer_stop(wakeTimer); armedWakeUs = 0;
}
bool acquire() {
  if (held) return true;
  trace.acqStart = esp_timer_get_time();
  const esp_err_t result = esp_wifi_force_wakeup_acquire();
  trace.acqEnd = esp_timer_get_time(); stats.acquireResult = result;
  if (result == ESP_OK) held = true;
  else recovery();
  return result == ESP_OK;
}
void release() {
  const bool searchSleep = state == MirrorSyncMode::Recovery && !searchOpen;
  if (!slaveMaySleep(held, state == MirrorSyncMode::Idle || searchSleep,
      (appliedValid && clockValid) || searchSleep,
      pendingTx, ackDrain || ackNeeded, waitCommit, sampleQueued)) return;
  trace.releaseStart = esp_timer_get_time();
  const esp_err_t result = esp_wifi_force_wakeup_release();
  trace.releaseEnd = esp_timer_get_time(); stats.releaseResult = result;
  if (result == ESP_OK) held = false;
  else recovery();
}
void reject() { ++stats.rejected; }
void alive(int64_t atUs) {
  watchdogArmed = true; watchdogUs = stats.lastCommunication = atUs; reinitialized = false;
}
bool addPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, mac, 6); peer.channel = ESPNOW_CHANNEL; peer.ifidx = WIFI_IF_STA;
  return esp_now_add_peer(&peer) == ESP_OK;
}
void onReceive(const uint8_t *mac, const uint8_t *data, int length) {
  portENTER_CRITICAL(&mux); const bool stopped = apTransportStopped; portEXIT_CRITICAL(&mux);
  if (stopped) return;
  const int64_t atUs = esp_timer_get_time();
  if (!task || !mac || !data || (mac[0] & 1) || length != static_cast<int>(sizeof(MirrorSyncRequest))) return;
  MirrorSyncHeader h{}; memcpy(&h, data, sizeof(h));
  if (h.magic != MIRROR_SYNC_MAGIC || h.protocolVersion != MIRROR_SYNC_VERSION ||
      (h.messageType != MirrorSyncType::Sync && h.messageType != MirrorSyncType::Commit)) return;
  Receive rx{}; rx.atUs = atUs; rx.length = length;
  memcpy(rx.mac, mac, 6); memcpy(rx.bytes, data, length);
  if (xQueueSend(queue, &rx, 0) != pdTRUE) {
    portENTER_CRITICAL(&mux); overflow = true; ++queueErrors; portEXIT_CRITICAL(&mux);
  }
  notify(RX);
}
void onSent(const uint8_t *mac, esp_now_send_status_t result) {
  if (!task || !mac) return;
  portENTER_CRITICAL(&mux);
  if (apTransportStopped) { portEXIT_CRITICAL(&mux); return; }
  if (memcmp(mac, expectedTxMac, 6) == 0) { txEvent = true; txSuccess = result == ESP_NOW_SEND_SUCCESS; }
  portEXIT_CRITICAL(&mux);
  notify(TX);
}
bool initializeTransport() {
  if (!WiFi.mode(WIFI_STA)) return false;
  WiFi.disconnect();
  if (esp_wifi_set_mac(WIFI_IF_STA, PASSENGER_SENSOR_STA_MAC) != ESP_OK ||
      esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK || esp_now_init() != ESP_OK) return false;
  esp_err_t result = esp_now_register_recv_cb(onReceive);
  if (result == ESP_OK) result = esp_now_register_send_cb(onSent);
  if (result == ESP_OK) result = esp_now_set_wake_window(0);
  if (result == ESP_OK) result = esp_wifi_set_connectionless_wake_interval(10000);
  if (result != ESP_OK || !addPeer(BROADCAST) || (known && !addPeer(masterMac))) {
    esp_now_deinit(); return false;
  }
  return true;
}
void requestAdc(AdcPurpose purpose) {
  if (++adcToken == 0) ++adcToken;
  waitingAdc = adcToken; adcPurpose = purpose;
  passengerMirrorSensorsRequestSample(waitingAdc);
}
bool retiredSession(uint32_t value) {
  for (uint32_t old : retired) if (old && old == value) return true;
  return false;
}
bool validSync(const MirrorSyncRequest &s) {
  const uint32_t delta = s.effectiveCycle - s.cycle;
  return s.header.sessionId && s.header.sequence && s.header.configVersion &&
      !(s.header.flags & ~MIRROR_SYNC_FLAGS) && !s.reserved &&
      (s.header.mode == MirrorSyncMode::Idle || s.header.mode == MirrorSyncMode::Active || s.header.mode == MirrorSyncMode::Ap) &&
      s.idlePeriodMs >= 100 && s.idlePeriodMs <= 5000 && s.activePeriodMs >= 5 && s.activePeriodMs <= 100 &&
      s.activePeriodMs < s.idlePeriodMs && s.slaveLeadUs >= 1000 && s.slaveLeadUs <= SLAVE_MAX_GUARD_US &&
      s.masterTxUs <= 0x1FFFFFFFFFFFFFULL && s.nextWakeUs <= 0x1FFFFFFFFFFFFFULL && s.nextWakeUs > s.masterTxUs &&
      s.nextWakeUs - s.masterTxUs <= s.idlePeriodMs * 2000ULL + SLAVE_TRANSACTION_US &&
      (s.header.mode == MirrorSyncMode::Idle ? delta >= 1 && delta <= 2 : delta == 0);
}
void consumeSync(const MirrorSyncRequest &s, const uint8_t *mac, int64_t atUs) {
  if (!validSync(s) || (known && memcmp(mac, masterMac, 6)) || retiredSession(s.header.sessionId)) { reject(); return; }
  if (!known) {
    if (!addPeer(mac)) { recovery(); return; }
    memcpy(masterMac, mac, 6); known = true;
  }
  if (s.header.sessionId != session) {
    if (session) retired[retiredIndex++ % SLAVE_RETIRED_SESSIONS] = session;
    session = s.header.sessionId; highestSequence = 0;
    syncValid = sampleValid = false; waitingAdc = 0; adcPurpose = AdcPurpose::None;
    ackNeeded = false; ackDrain = false;
    recovery();
  }
  if (syncValid && s.header.sequence == highestSequence) {
    if (!slaveSameSync(s, sync)) { reject(); return; }
    // 시간 초과 후 복구할 때는 제한 시간이 있는 동기화 절차를 다시 시작한다.
    // waitCommit이 거짓인 채로 저장된 SampleAck를 무한히 재전송하지 않도록 한다.
    if (state == MirrorSyncMode::Recovery && !waitCommit) {
      waitCommit = true; commitDeadlineUs = atUs + SLAVE_TRANSACTION_US;
      ackNeeded = ackDrain = false;
    }
    sync.masterTxUs = s.masterTxUs; syncReceivedUs = atUs;
    if (sampleValid) sampleQueued = true; // 저장된 ADC 측정값을 재사용하고 시각 정보는 갱신한다.
    alive(atUs); acquire(); return;
  }
  if (highestSequence && !slaveSequenceNewer(s.header.sequence, highestSequence)) { reject(); return; }
  if (!(s.header.flags & MIRROR_SYNC_TRANSITION) && state != MirrorSyncMode::Recovery &&
      (!appliedValid || appliedCommit.header.mode != s.header.mode || appliedCommit.header.configVersion != s.header.configVersion ||
       idleMs != s.idlePeriodMs || activeMs != s.activePeriodMs)) { reject(); return; }
  if (syncValid && waitCommit) { ++stats.fail; saveTrace(3); }
  sync = s; highestSequence = s.header.sequence; syncReceivedUs = atUs;
  syncValid = waitCommit = true; sampleValid = sampleQueued = false;
  sensorQueued = false; ackNeeded = false;
  commitDeadlineUs = atUs + SLAVE_TRANSACTION_US;
  const Trace wakeTrace = trace;
  trace = Trace{}; trace.sequence = s.header.sequence; trace.cycle = s.cycle;
  trace.syncRx = atUs; trace.task = esp_timer_get_time(); trace.planned = listening ? nextWakeUs : trace.task;
  if (listening) {
    trace.task = wakeTrace.task;
    trace.acqStart = wakeTrace.acqStart; trace.acqEnd = wakeTrace.acqEnd;
  }
  ++stats.sync; alive(atUs); acquire(); requestAdc(AdcPurpose::Sync);
}
bool installClock(const MirrorSyncCommit &c, int64_t atUs) {
  if (c.roundTripUs > 20000 || c.slaveMinusMasterUs > 0x1FFFFFFFFFFFFFLL ||
      c.slaveMinusMasterUs < -0x1FFFFFFFFFFFFFLL || c.masterTxUs > 0x1FFFFFFFFFFFFFULL) return false;
  const int64_t localSlot = static_cast<int64_t>(c.nextWakeUs) + c.slaveMinusMasterUs;
  const int64_t coarseOffset = syncReceivedUs - static_cast<int64_t>(sync.masterTxUs);
  const int64_t offsetError = c.slaveMinusMasterUs - coarseOffset;
  if (offsetError > 25000 || offsetError < -25000 ||
      localSlot - atUs > sync.idlePeriodMs * 2000LL + SLAVE_TRANSACTION_US) return false;
  const int64_t uncertainty = c.roundTripUs / 2 + 500;
  const uint64_t guard = static_cast<uint64_t>(sync.slaveLeadUs) + uncertainty;
  if (guard > SLAVE_MAX_GUARD_US || localSlot - static_cast<int64_t>(guard) <= atUs + 100) return false;
  const int64_t delta = c.slaveMinusMasterUs - offsetUs;
  if (clockValid && !(c.header.flags & MIRROR_SYNC_RECOVERY) && (delta > 3000 || delta < -3000)) return false;
  offsetUs = c.slaveMinusMasterUs; uncertaintyUs = uncertainty; guardUs = static_cast<uint32_t>(guard);
  idleMs = sync.idlePeriodMs; activeMs = sync.activePeriodMs; leadUs = sync.slaveLeadUs;
  nextMasterUs = c.nextWakeUs; nextLocalSlotUs = localSlot;
  nextWakeUs = localSlot - guardUs; nextCycle = sync.effectiveCycle;
  clockValid = true; return true;
}
void consumeCommit(const MirrorSyncCommit &c, int64_t atUs) {
  if (!syncValid || !sampleValid || !slaveCommitMatches(c, sync, sample.sequence)) { reject(); return; }
  const bool duplicate = appliedValid && slaveSameHeader(c.header, appliedCommit.header);
  if (duplicate) {
    // 통신 일정을 과거로 되돌리거나 이미 처리한 요청을 두 번 적용하지 않는다.
    if (c.nextWakeUs != appliedCommit.nextWakeUs || c.effectiveCycle != appliedCommit.effectiveCycle ||
        c.sampleSequence != appliedCommit.sampleSequence || c.slaveMinusMasterUs != appliedCommit.slaveMinusMasterUs ||
        c.roundTripUs != appliedCommit.roundTripUs) { reject(); return; }
    if (state == MirrorSyncMode::Recovery) {
      // 저장된 Commit은 이전 기록이므로 현재 모드와 시각의 동기화 여부를 보장하지 않는다.
      // 정해진 시간 동안만 탐색하고 Resync로 새 동기화를 요청한다.
      reject(); recovery(); return;
    }
    if (!ackDrain) ++ackGeneration; // 중복 요청으로도 새 ACK 교환을 시작할 수 있다.
    ackNeeded = ackDrain = true; ackRetryUs = atUs;
    ackDeadlineUs = atUs + SLAVE_TRANSACTION_US; acquire(); alive(atUs); return;
  }
  if (!waitCommit || atUs > commitDeadlineUs || !installClock(c, atUs)) {
    reject(); recovery(); acquire(); return;
  }
  appliedCommit = c; appliedValid = true;
  state = c.header.mode; waitCommit = false; listening = false;
  commitDeadlineUs = windowEndUs = NEVER;
  ++ackGeneration;
  ackNeeded = ackDrain = true; ackCounted = false;
  ackRetryUs = atUs; ackDeadlineUs = atUs + SLAVE_TRANSACTION_US;
  trace.commitRx = atUs; trace.nextWake = nextWakeUs;
  ++stats.commit; misses = activeFailures = 0;
  passengerMirrorSensorsSetPeriod(state == MirrorSyncMode::Active ? activeMs : idleMs);
  nextAdcUs = state == MirrorSyncMode::Active ? atUs : NEVER;
  alive(atUs);
}
void consumeAdc() {
  const PassengerAdcSample value = passengerMirrorSensorsLatestSample();
  if (!waitingAdc || value.token != waitingAdc) return;
  waitingAdc = 0;
  if (adcPurpose == AdcPurpose::Sync && syncValid && waitCommit) {
    sample = value; sampleValid = sampleQueued = true;
  } else if (adcPurpose == AdcPurpose::Sensor && state == MirrorSyncMode::Active && !waitCommit && !ackDrain) {
    sensorSample = value; sensorQueued = true;
  }
  adcPurpose = AdcPurpose::None;
}
bool send(const void *packet, size_t length, MirrorSyncType type, uint32_t seq, const uint8_t *destination) {
  if (pendingTx || !transportReady || !acquire()) return false;
  portENTER_CRITICAL(&mux); memcpy(expectedTxMac, destination, 6); portEXIT_CRITICAL(&mux);
  pendingTx = true; inFlightUs = esp_timer_get_time();
  txType = type; txSession = session; txSequence = seq;
  txAckGeneration = ackGeneration;
  const esp_err_t result = esp_now_send(destination, static_cast<const uint8_t *>(packet), length);
  if (result != ESP_OK) { pendingTx = false; ++stats.txFail; return false; }
  ++stats.sent; return true;
}
void sendReady(int64_t nowUs) {
  if (pendingTx || !transportReady || apStarted || nowUs < drainUntilUs) return;
  if (ackNeeded && appliedValid && nowUs >= ackRetryUs) {
    MirrorSyncCommitAck ack{};
    ack.header = appliedCommit.header; ack.header.messageType = MirrorSyncType::CommitAck;
    ack.cycle = appliedCommit.cycle; ack.slaveBootId = bootId;
    ack.appliedSequence = appliedCommit.header.sequence; ack.appliedCycle = appliedCommit.effectiveCycle;
    ack.appliedConfig = appliedCommit.header.configVersion; ack.appliedMode = appliedCommit.header.mode;
    if (send(&ack, sizeof(ack), MirrorSyncType::CommitAck, ack.header.sequence, masterMac)) {
      ackNeeded = false; trace.ackTx = nowUs;
    } else { ackRetryUs = nowUs + SLAVE_RETRY_US; ++stats.ackFail; }
  } else if (sampleQueued && sampleValid) {
    MirrorSyncSampleAck ack{};
    ack.header = sync.header; ack.header.messageType = MirrorSyncType::SampleAck;
    ack.cycle = sync.cycle; ack.slaveBootId = bootId; ack.sampleSequence = sample.sequence;
    ack.appliedSequence = appliedValid ? appliedCommit.header.sequence : 0;
    ack.appliedCycle = appliedValid ? appliedCommit.effectiveCycle : 0;
    ack.appliedConfig = appliedValid ? appliedCommit.header.configVersion : 0;
    ack.appliedMode = appliedValid ? appliedCommit.header.mode : MirrorSyncMode::Recovery;
    ack.validMask = sample.validMask; ack.horizontalMv = sample.horizontalMv; ack.verticalMv = sample.verticalMv;
    ack.slaveReceiveUs = syncReceivedUs; ack.slaveSendUs = esp_timer_get_time(); ack.echoedMasterTxUs = sync.masterTxUs;
    if (send(&ack, sizeof(ack), MirrorSyncType::SampleAck, ack.header.sequence, masterMac)) {
      sampleQueued = false; trace.sampleTx = nowUs;
    } else { sampleQueued = false; ++stats.ackFail; } // 운전석에서 같은 Sync를 다시 보낸다.
  } else if (sensorQueued && state == MirrorSyncMode::Active && !waitCommit && !ackDrain) {
    MirrorSyncSensor packet{};
    packet.header = appliedCommit.header; packet.header.messageType = MirrorSyncType::Sensor; packet.header.flags = 0;
    packet.cycle = appliedCommit.cycle; packet.slaveBootId = bootId;
    packet.sampleSequence = sensorSample.sequence; packet.appliedSequence = appliedCommit.header.sequence;
    packet.horizontalMv = sensorSample.horizontalMv; packet.verticalMv = sensorSample.verticalMv;
    packet.validMask = sensorSample.validMask; packet.sampleAtUs = sensorSample.atUs;
    send(&packet, sizeof(packet), MirrorSyncType::Sensor, packet.header.sequence, masterMac);
    sensorQueued = false;
  } else if (state == MirrorSyncMode::Recovery && searchOpen && known &&
             !waitCommit && !ackDrain && nowUs >= nextResyncUs) {
    MirrorSyncResync packet{};
    packet.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Resync,
        session, 0, 0, MirrorSyncMode::Recovery, 0};
    packet.slaveBootId = bootId;
    packet.appliedSequence = appliedValid ? appliedCommit.header.sequence : 0;
    packet.appliedCycle = appliedValid ? appliedCommit.effectiveCycle : 0;
    packet.appliedConfig = appliedValid ? appliedCommit.header.configVersion : 0;
    packet.appliedMode = appliedValid ? appliedCommit.header.mode : MirrorSyncMode::Recovery;
    packet.reason = 1; packet.slaveNowUs = nowUs;
    send(&packet, sizeof(packet), MirrorSyncType::Resync, 0, known ? masterMac : BROADCAST);
    nextResyncUs = nowUs + SLAVE_RECOVERY_PERIOD_US;
  }
}
void consumeTx() {
  portENTER_CRITICAL(&mux);
  const bool event = txEvent, success = txSuccess; txEvent = false;
  portEXIT_CRITICAL(&mux);
  if (!event || !pendingTx) return;
  pendingTx = false;
  if (!success) ++stats.txFail;
  if (txType == MirrorSyncType::CommitAck && appliedValid &&
      txSession == appliedCommit.header.sessionId && txSequence == appliedCommit.header.sequence) {
    if (!ackDrain || txAckGeneration != ackGeneration) {
      // 이전 작업의 콜백은 pendingTx만 정리하며 ACK 작업을 다시 시작하거나 완료로 처리하지 않는다.
      if (!success) ++stats.ackFail;
      return;
    }
    if (success) {
      ++stats.ack; alive(esp_timer_get_time());
      if (!ackNeeded) {
        normalSessionConfirmed = state == MirrorSyncMode::Idle || state == MirrorSyncMode::Active;
        ackDrain = false; trace.ackDone = esp_timer_get_time();
        if (!ackCounted) { ++stats.complete; ackCounted = true; }
        if (state == MirrorSyncMode::Ap) apAtUs = esp_timer_get_time() + SLAVE_AP_SETTLE_US;
        else if (state == MirrorSyncMode::Active) nextAdcUs = esp_timer_get_time();
      }
    } else { ++stats.ackFail; ackNeeded = ackDrain = true; ackRetryUs = esp_timer_get_time() + SLAVE_RETRY_US; ++stats.retries; }
  } else if (success && known && txType != MirrorSyncType::Resync) {
    if (txType == MirrorSyncType::SampleAck) ++stats.ack;
    if (txSession == session) alive(esp_timer_get_time());
    activeFailures = 0;
  } else if (!success && txType == MirrorSyncType::Sensor && state == MirrorSyncMode::Active) {
    if (++activeFailures >= 3) recovery();
  }
}
void scheduleWake() {
  if (state != MirrorSyncMode::Idle || !clockValid || ackDrain || waitCommit) return;
  if (armedWakeUs == nextWakeUs) return;
  esp_timer_stop(wakeTimer);
  const int64_t now = esp_timer_get_time();
  if (esp_timer_start_once(wakeTimer, nextWakeUs > now ? nextWakeUs - now : 1) != ESP_OK) {
    // 예약 실패는 RF 처리와 watchdog의 다음 실행을 보장할 수 없는 인프라 오류다.
    ++stats.timerErrors;
    esp_restart();
    return;
  }
  armedWakeUs = nextWakeUs;
}
void idleMiss(int64_t nowUs) {
  ++stats.fail; if (misses != UINT8_MAX) ++misses;
  do {
    nextMasterUs += idleMs * 1000LL; ++nextCycle;
    nextLocalSlotUs = nextMasterUs + offsetUs; nextWakeUs = nextLocalSlotUs - guardUs;
    if (nextWakeUs <= nowUs) { ++stats.missed; if (misses != UINT8_MAX) ++misses; }
  } while (nextWakeUs <= nowUs);
  listening = false; windowEndUs = NEVER; armedWakeUs = 0;
  if (misses >= 3) recovery();
  else { scheduleWake(); release(); }
  saveTrace(2);
}
void resetTransport(int64_t nowUs) {
  const bool wasReinitialized = reinitialized;
  recovery(); acquire(); esp_now_deinit();
  transportReady = initializeTransport(); ++stats.reinit;
  pendingTx = false;
  portENTER_CRITICAL(&mux); txEvent = false; portEXIT_CRITICAL(&mux);
  xQueueReset(queue);
  // 콜백이 오지 않으면 ACK 송신이 완료된 것으로 처리하지 않는다.
  ackNeeded = ackDrain = false;
  reinitialized = true;
  if (!wasReinitialized) watchdogUs = nowUs;
  drainUntilUs = esp_timer_get_time() + SLAVE_RETRY_US;
  nextResyncUs = drainUntilUs + (transportReady ? 0 : SLAVE_TX_TIMEOUT_US);
}
void armDeadline(int64_t nowUs) {
  esp_timer_stop(deadlineTimer);
  int64_t next = NEVER;
  if (!transportReady) next = nextResyncUs;
  if (waitCommit && commitDeadlineUs < next) next = commitDeadlineUs;
  if (ackDrain && ackDeadlineUs < next) next = ackDeadlineUs;
  if (ackNeeded && !pendingTx && ackRetryUs < next) next = ackRetryUs;
  if (listening && !waitCommit && !ackDrain && windowEndUs < next) next = windowEndUs;
  if (state == MirrorSyncMode::Active && !waitCommit && !ackDrain && nextAdcUs < next) next = nextAdcUs;
  if (state == MirrorSyncMode::Recovery) {
    const int64_t searchDue = searchOpen && nowUs < searchEndUs ? searchEndUs : nextSearchUs;
    if (searchDue < next) next = searchDue;
    if (!waitCommit && !ackDrain && !waitingAdc && nextAdcUs < next) next = nextAdcUs;
  }
  if (pendingTx && inFlightUs + SLAVE_TX_TIMEOUT_US < next) next = inFlightUs + SLAVE_TX_TIMEOUT_US;
  if (drainUntilUs > nowUs && drainUntilUs < next) next = drainUntilUs;
  if (state == MirrorSyncMode::Ap && !waitCommit && !ackDrain && !pendingTx && apAtUs < next) next = apAtUs;
  if (watchdogArmed && state != MirrorSyncMode::Ap) {
    const int64_t end = watchdogUs + (reinitialized ? SLAVE_REBOOT_US : SLAVE_REINIT_US);
    if (end < next) next = end;
  }
  if (next != NEVER && esp_timer_start_once(deadlineTimer, next > nowUs ? next - nowUs : 1) != ESP_OK) {
    ++stats.timerErrors;
    esp_restart();
  }
}
void serviceSearch(int64_t nowUs) {
  if (state != MirrorSyncMode::Recovery) return;
  if (searchOpen && nowUs >= searchEndUs) searchOpen = false;
  if (!searchOpen && nowUs >= nextSearchUs) {
    // 이미 지난 수신 구간은 건너뛰어 밀린 작업이 한꺼번에 실행되지 않도록 한다.
    nextSearchUs += ((nowUs - nextSearchUs) / SLAVE_RECOVERY_PERIOD_US) * SLAVE_RECOVERY_PERIOD_US;
    nextSearchUs += SLAVE_RECOVERY_PERIOD_US;
    searchOpen = true;
    ++stats.searchWindows; acquire();
    // 타이머 처리가 늦어져도 API가 반환된 뒤부터 수신 시간을 온전히 확보한다.
    // 다음 슬롯이 너무 가까우면 건너뛰어 무선부가 연달아 깨어나는 것을 막는다.
    searchEndUs = esp_timer_get_time() + SLAVE_SEARCH_WINDOW_US;
    if (nextSearchUs <= searchEndUs) nextSearchUs += SLAVE_RECOVERY_PERIOD_US;
    // 운전석이 CommitAck를 받았지만 보조석이 송신 완료 콜백을 놓친 경우에도
    // 등록된 상대에게 Resync를 보내 다시 협의할 수 있다. 이때 수신 시간은 늘리지 않는다.
    nextResyncUs = nowUs;
  }
  if (searchOpen || waitCommit || ackDrain) acquire();
  else release();
}
void processEvents(uint32_t events, int64_t taskUs) {
  if (apStarted) return;
  if ((events & WAKE) && state == MirrorSyncMode::Idle && clockValid && taskUs >= nextWakeUs) {
    trace = Trace{}; trace.planned = nextWakeUs; trace.task = taskUs;
    const uint64_t late = taskUs - nextWakeUs;
    ++stats.wakeN; stats.wakeSum += late; if (late > stats.wakeMax) stats.wakeMax = late;
    acquire(); listening = true; armedWakeUs = 0;
    windowEndUs = nextLocalSlotUs + SLAVE_TRANSACTION_US + uncertaintyUs;
  }
  consumeTx();
  portENTER_CRITICAL(&mux); const bool dropped = overflow; overflow = false; portEXIT_CRITICAL(&mux);
  if (dropped) { ++stats.fail; recovery(); acquire(); }
  Receive rx{};
  for (uint8_t n = 0; n < SLAVE_RX_QUEUE_LENGTH && xQueueReceive(queue, &rx, 0) == pdTRUE; ++n) {
    MirrorSyncHeader h{}; memcpy(&h, rx.bytes, sizeof(h));
    if (known && memcmp(rx.mac, masterMac, 6)) { reject(); continue; }
    if (h.messageType == MirrorSyncType::Sync) {
      MirrorSyncRequest packet{}; memcpy(&packet, rx.bytes, sizeof(packet)); consumeSync(packet, rx.mac, rx.atUs);
    } else {
      MirrorSyncCommit packet{}; memcpy(&packet, rx.bytes, sizeof(packet)); consumeCommit(packet, rx.atUs);
    }
  }
  if (events & ADC) consumeAdc();
  const int64_t nowUs = esp_timer_get_time();
  if (pendingTx && nowUs - inFlightUs >= SLAVE_TX_TIMEOUT_US) resetTransport(nowUs);
  else if (watchdogArmed && state != MirrorSyncMode::Ap &&
      nowUs - watchdogUs >= (reinitialized ? SLAVE_REBOOT_US : SLAVE_REINIT_US)) {
    if (reinitialized) esp_restart();
    resetTransport(nowUs);
  } else if (!transportReady && nowUs >= nextResyncUs) resetTransport(nowUs);
  if ((waitCommit && nowUs >= commitDeadlineUs) || (ackDrain && nowUs >= ackDeadlineUs)) {
    ++stats.fail; saveTrace(2); ackNeeded = ackDrain = false; recovery(); acquire();
  }
  if (listening && !waitCommit && !ackDrain && nowUs >= windowEndUs) idleMiss(nowUs);
  serviceSearch(nowUs);
  if (nowUs >= drainUntilUs && transportReady) {
    if (state == MirrorSyncMode::Active && !waitCommit && !ackDrain && nowUs >= nextAdcUs) {
      if (!waitingAdc) requestAdc(AdcPurpose::Sensor); else ++stats.missed;
      do { nextAdcUs += activeMs * 1000LL; } while (nextAdcUs <= nowUs);
    } else if (state == MirrorSyncMode::Recovery && !waitCommit && !ackDrain && !waitingAdc && nowUs >= nextAdcUs) {
      requestAdc(AdcPurpose::Background); nextAdcUs = nowUs + SLAVE_RECOVERY_PERIOD_US;
    }
    sendReady(nowUs);
    if (state == MirrorSyncMode::Idle && !ackDrain && !waitCommit && !listening) {
      scheduleWake(); release();
      if (trace.ackDone && trace.outcome != 1) saveTrace(1);
    }
    serviceSearch(esp_timer_get_time());
    if (state == MirrorSyncMode::Ap && !waitCommit && !ackDrain && !pendingTx && nowUs >= apAtUs) {
      portENTER_CRITICAL(&mux); apTransportStopped = true; portEXIT_CRITICAL(&mux);
      const esp_err_t result = esp_now_deinit();
      if (result != ESP_OK && result != ESP_ERR_ESPNOW_NOT_INIT) {
        portENTER_CRITICAL(&mux); apTransportStopped = false; portEXIT_CRITICAL(&mux);
        ++stats.fail; recovery(); acquire(); publish(); armDeadline(esp_timer_get_time()); return;
      }
      transportReady = false; xQueueReset(queue);
      apStarted = true; esp_timer_stop(wakeTimer); esp_timer_stop(deadlineTimer);
      requestStartApMode(); publish(); return;
    }
  }
  publish(); armDeadline(esp_timer_get_time());
}
void rfTask(void *) {
  bootId = esp_random(); if (!bootId) bootId = 1;
  watchdogUs = esp_timer_get_time(); acquire();
  uint32_t events = 0;
  for (;;) { xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY); processEvents(events, esp_timer_get_time()); }
}
}  // 익명 네임스페이스 끝

bool isOnline() {
  portENTER_CRITICAL(&mux);
  const bool online = published.online;
  portEXIT_CRITICAL(&mux);
  return online;
}

bool begin() {
  if (task) return true;
  queue = xQueueCreate(SLAVE_RX_QUEUE_LENGTH, sizeof(Receive));
  if (!queue) return false;
  esp_timer_create_args_t args{}; args.dispatch_method = ESP_TIMER_TASK;
  args.callback = wakeCallback; args.name = "slaveWake";
  if (esp_timer_create(&args, &wakeTimer) != ESP_OK) goto failed;
  args.callback = deadlineCallback; args.name = "slaveDeadline";
  if (esp_timer_create(&args, &deadlineTimer) != ESP_OK) goto failed;
  transportReady = initializeTransport();
  nextSearchUs = esp_timer_get_time();
  // 최초 부팅부터 운전석과 같은 복구 기준을 적용한다. 상대가 20초간 응답하지 않으면
  // 무선부를 재초기화하고 20초 더 지나면 재부팅한다. 그동안에도 자체 주기로 수신을 계속한다.
  watchdogUs = nextSearchUs; watchdogArmed = true;
  if (xTaskCreatePinnedToCore(rfTask, "slaveRadio", SLAVE_RF_STACK, nullptr, SLAVE_RF_PRIORITY, &task, SLAVE_RF_CORE) != pdPASS) goto failed;
  notify(DEADLINE);
  Serial.println("SLAVE: synchronized RF protocol v2; RF_STATUS / RF_TRACE");
  return true;
failed:
  if (wakeTimer) { esp_timer_delete(wakeTimer); wakeTimer = nullptr; }
  if (deadlineTimer) { esp_timer_delete(deadlineTimer); deadlineTimer = nullptr; }
  vQueueDelete(queue); queue = nullptr; return false;
}
void sampleReady() { notify(ADC); }
void fillSnapshot(PassengerMirrorSensorSnapshot &s) {
  portENTER_CRITICAL(&mux); const Status d = published; portEXIT_CRITICAL(&mux);
  s.transmitPeriodMs = d.transmitPeriodMs;
  s.masterKnown = d.known; s.sentPacketCount = d.sent; s.sendFailureCount = d.txFail;
  s.receivedCommandCount = d.sync + d.commit; s.rejectedCommandCount = d.rejected; s.droppedCommandCount = d.queueErrors;
  s.sentAckCount = d.ack; s.ackFailureCount = d.ackFail;
  s.communicationWatchdogArmed = d.watchdog;
  s.waitingAfterEspNowReinit = d.reinitialized; s.espNowReinitCount = d.reinit;
  s.lastMasterCommunicationMs = static_cast<uint32_t>(d.lastCommunication / 1000);
}
bool handleCommand(const char *line) {
  char command[16]{}, extra[2]{};
  if (sscanf(line, "%15s %1s", command, extra) != 1) return false;
  for (char *p = command; *p; ++p) if (*p >= 'a' && *p <= 'z') *p -= 'a' - 'A';
  if (!strcmp(command, "RF_STATUS")) {
    portENTER_CRITICAL(&mux); const Status s = published; portEXIT_CRITICAL(&mux);
    Serial.printf("SLAVE v=2 mode=%u session=%08lX boot=%08lX applied_seq=%lu cycle=%lu held=%u tx=%u wait_commit=%u ack_drain=%u acquire=%d release=%d\n",
        (unsigned)s.mode, (unsigned long)s.session, (unsigned long)s.bootId, (unsigned long)s.sequence,
        (unsigned long)s.cycle, s.held, s.pendingTx, s.waitCommit, s.ackDrain, s.acquireResult, s.releaseResult);
    Serial.printf("SLAVE sync=%lu commit=%lu complete=%lu fail=%lu retry=%lu recovery=%lu reinit=%lu tx_fail=%lu queue_error=%lu timer_error=%lu rejected=%lu missed=%lu wake_n=%lu wake_avg_us=%llu wake_max_us=%llu offset_us=%lld guard_us=%lu next_wake_us=%lld temp_C=%.1f rf_ready=UNMEASURED\n",
        (unsigned long)s.sync, (unsigned long)s.commit, (unsigned long)s.complete, (unsigned long)s.fail,
        (unsigned long)s.retries, (unsigned long)s.recoveries, (unsigned long)s.reinit, (unsigned long)s.txFail,
        (unsigned long)s.queueErrors, (unsigned long)s.timerErrors, (unsigned long)s.rejected, (unsigned long)s.missed,
        (unsigned long)s.wakeN, (unsigned long long)(s.wakeN ? s.wakeSum / s.wakeN : 0),
        (unsigned long long)s.wakeMax, (long long)s.offset, (unsigned long)s.guard, (long long)s.nextWake, temperatureRead());
    Serial.printf("SLAVE search_window=%u search_windows=%lu next_search_us=%lld search_period_us=%lld search_on_us=%lld\n",
        s.searchOpen, (unsigned long)s.searchWindows, (long long)s.nextSearch,
        (long long)SLAVE_RECOVERY_PERIOD_US, (long long)SLAVE_SEARCH_WINDOW_US);
    Serial.println("Slave TRACE timestamps use Slave-local esp_timer us, not Master time."); return true;
  }
  if (strcmp(command, "RF_TRACE")) return false;
  portENTER_CRITICAL(&mux); const uint32_t end = traceCount; portEXIT_CRITICAL(&mux);
  const uint32_t start = end > SLAVE_TRACE_LENGTH ? end - SLAVE_TRACE_LENGTH : 0;
  Serial.println("SEQ\tCYCLE\tPLANNED\tTASK\tACQ_START\tACQ_END\tSYNC_RX\tSAMPLE_TX\tCOMMIT_RX\tACK_TX\tACK_TX_DONE\tREL_START\tREL_END\tNEXT_WAKE\tOUTCOME");
  for (uint32_t i = start; i < end; ++i) {
    portENTER_CRITICAL(&mux); const bool present = traceCount - i <= SLAVE_TRACE_LENGTH;
    const Trace t = traces[i % SLAVE_TRACE_LENGTH]; portEXIT_CRITICAL(&mux);
    if (!present) continue;
    Serial.printf("%lu\t%lu\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%lld\t%u\n",
        (unsigned long)t.sequence, (unsigned long)t.cycle, (long long)t.planned, (long long)t.task,
        (long long)t.acqStart, (long long)t.acqEnd, (long long)t.syncRx, (long long)t.sampleTx,
        (long long)t.commitRx, (long long)t.ackTx, (long long)t.ackDone,
        (long long)t.releaseStart, (long long)t.releaseEnd, (long long)t.nextWake, t.outcome);
  }
  return true;
}
}  // slave_radio 네임스페이스 끝
