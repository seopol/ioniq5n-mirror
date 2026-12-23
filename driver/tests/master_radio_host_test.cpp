// Compile the ACTUAL owner-task state machine with deterministic hardware mocks.
// Each scenario is run in a fresh process so production static initialization is used.
#include "../src/communication/master_radio.cpp"
#include <cstdlib>
bool autoTunePassengerTrialActive() { return false; }

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

void mirrorSensorsRadioAttempt(MirrorSensorCommand, uint32_t, esp_err_t) {}
void mirrorSensorsRadioFailed(MirrorSensorCommand, uint32_t) { ++mockFailed; }
void mirrorSensorsRadioApplied(MirrorSensorCommand, uint32_t, uint16_t) { ++mockApplied; }
void mirrorSensorsRadioSample(uint16_t, uint16_t, uint8_t, uint32_t, int64_t, int64_t) { ++mockSamples; }
void mirrorSensorsRadioInvalidate() { ++mockInvalidates; }
void mirrorSensorsRadioRejected() {}
bool mirrorSensorsRadioReinitialize() { ++mockReinits; return mockInitOk; }

static void step(uint32_t events = EV_DEADLINE) { processEvents(events, mockNowUs); }
static void init() {
  CHECK(masterRadioBegin(true));
  g_session = 0x12345678;
  g_watchdogUs = g_lastPeerUs = mockNowUs;
  CHECK(masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 500, 1) == ESP_OK);
  step(EV_REQUEST);
  CHECK(g_txn.phase == Phase::Sample && g_txPending);
}
static void txDone(bool success = true) {
  masterRadioOnSent(RIGHT_SENSOR_NODE_MAC, success ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
  step(EV_TX);
}
template<class T> static void receive(const T &packet) {
  masterRadioOnReceive(RIGHT_SENSOR_NODE_MAC, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
  step(EV_RX);
}
static MirrorSyncSampleAck sample(uint32_t boot = 42) {
  MirrorSyncSampleAck ack{};
  ack.header = g_txn.sync.header;
  ack.header.messageType = MirrorSyncType::SampleAck;
  ack.cycle = g_txn.sync.cycle;
  ack.slaveBootId = boot;
  ack.sampleSequence = g_lastSampleSequence + 1;
  ack.appliedSequence = g_appliedSequence;
  ack.appliedCycle = g_appliedCycle;
  ack.appliedConfig = MASTER_CONFIG_VERSION;
  ack.appliedMode = g_confirmedMode;
  ack.validMask = 3;
  ack.horizontalMv = 1500; ack.verticalMv = 1600;
  ack.echoedMasterTxUs = g_txn.sync.masterTxUs;
  ack.slaveReceiveUs = ack.echoedMasterTxUs + 200000 + 150;
  ack.slaveSendUs = ack.slaveReceiveUs + 100;
  return ack;
}
static MirrorSyncCommitAck committed() {
  MirrorSyncCommitAck ack{};
  ack.header = g_txn.sync.header;
  ack.header.messageType = MirrorSyncType::CommitAck;
  ack.cycle = g_txn.sync.cycle;
  ack.slaveBootId = g_slaveBoot;
  ack.appliedSequence = g_txn.sync.header.sequence;
  ack.appliedCycle = g_txn.sync.effectiveCycle;
  ack.appliedConfig = MASTER_CONFIG_VERSION;
  ack.appliedMode = g_txn.sync.header.mode;
  return ack;
}
static void throughSample(uint32_t boot = 42) {
  CHECK(g_txn.phase == Phase::Sample);
  const auto ack = sample(boot);
  const int64_t receiveUs = static_cast<int64_t>(ack.echoedMasterTxUs) + 400;
  txDone();
  mockNowUs = receiveUs;
  receive(ack);
  CHECK(g_txn.phase == Phase::Commit && g_txPending && g_txn.commitEnqueued);
}
static void finish(uint32_t boot = 42) {
  throughSample(boot);
  const auto ack = committed();
  mockNowUs += 300;
  receive(ack);  // Application ACK is deliberately BEFORE MAC completion.
  CHECK(g_txPending && g_txn.phase == Phase::Commit);
  txDone();
  CHECK(g_txn.phase == Phase::None && g_confirmed);
}
static void slot() {
  mockNowUs = masterRadioNextSlot(g_epochUs, mockNowUs, MASTER_IDLE_PERIOD_US);
  g_dueUs = mockNowUs;
  step(EV_SLOT);
}
static void happy() {
  init();
  CHECK(mockAcquires == 1 && mockApplied == 0);
  finish();
  CHECK(mockApplied == 1 && mockSamples == 1 && mockReleases == 1 && !g_held);
  slot();
  CHECK(g_txn.sync.header.flags == 0 && g_txn.sync.header.messageType == MirrorSyncType::Sync);
  CHECK(g_txn.sync.header.sequence == 2 && mockAcquires == 2);
  finish();
  CHECK(mockApplied == 1 && mockSamples == 2 && mockReleases == 2);
}
static void active() {
  init(); finish();
  mockNowUs += 120000;
  const size_t before = mockSends.size();
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 2); step(EV_REQUEST);
  CHECK(g_held && mockAcquires == 2 && mockSends.size() == before && mockApplied == 1);
  CHECK(g_actionUs == masterRadioNextSlot(g_epochUs, mockNowUs, MASTER_IDLE_PERIOD_US));
  slot();
  CHECK(g_txn.sync.header.mode == MirrorSyncMode::Active);
  finish();
  CHECK(g_state == MirrorSyncMode::Active && g_held && mockApplied == 2 && mockReleases == 1);
  MirrorSyncSensor sensor{};
  sensor.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Sensor,
      g_session, g_appliedSequence, MASTER_CONFIG_VERSION, MirrorSyncMode::Active, 0};
  sensor.slaveBootId = g_slaveBoot;
  sensor.appliedSequence = g_appliedSequence;
  sensor.sampleSequence = g_lastSampleSequence + 1;
  sensor.validMask = 3;
  mockNowUs += 20000;
  sensor.sampleAtUs = mockNowUs + g_stats.offsetUs - 200;
  receive(sensor);
  CHECK(mockSamples == 3);
  receive(sensor); CHECK(mockSamples == 3);  // Duplicate cannot advance control samples.
  const size_t activeSends = mockSends.size();
  mockNowUs += 1000; step(EV_SLOT);
  CHECK(mockSends.size() == activeSends); // No repeated ACTIVE command.
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 500, 3); step(EV_REQUEST);
  CHECK(g_txn.phase == Phase::Sample && g_txn.sync.header.mode == MirrorSyncMode::Idle);
  finish();
  CHECK(!g_held && mockApplied == 3 && mockReleases == 2);
}
static void stale() {
  init();
  auto ack = sample(); txDone(); mockNowUs += 400;
  --ack.header.sessionId; receive(ack);
  CHECK(g_txn.phase == Phase::Sample && !g_stats.sampleOk);
  ++ack.header.sessionId; --ack.header.sequence; receive(ack);
  CHECK(g_txn.phase == Phase::Sample && mockApplied == 0);
  ++ack.header.sequence; receive(ack);
  CHECK(g_txn.phase == Phase::Commit);
  auto commit = committed();
  --commit.appliedCycle; receive(commit);
  CHECK(!g_txn.commitAck && mockApplied == 0);
  ++commit.appliedCycle; receive(commit);
  CHECK(g_txn.commitAck && mockApplied == 0); txDone(); CHECK(mockApplied == 1);
}
static void commitLoss() {
  init(); finish(); slot(); throughSample(); txDone();
  const unsigned applied = mockApplied;
  mockNowUs = g_txn.deadlineUs; step();
  CHECK(g_state == MirrorSyncMode::Recovery && g_held && g_uncertain);
  CHECK(mockApplied == applied && !g_confirmed);
  const size_t before = mockSends.size();
  mockNowUs = g_actionUs; step(); CHECK(mockSends.size() == before + 1);
  CHECK(g_txn.sync.header.flags & MIRROR_SYNC_RECOVERY);
  finish(); CHECK(g_state == MirrorSyncMode::Idle && !g_held);
}
static void threeLosses() {
  init(); finish();
  for (int i = 0; i < 3; ++i) {
    slot(); txDone(); mockNowUs = g_txn.deadlineUs; step();
    CHECK(g_stats.failed == static_cast<unsigned>(i + 1));
    if (i < 2) CHECK(g_state == MirrorSyncMode::Idle && !g_held);
  }
  CHECK(g_state == MirrorSyncMode::Recovery && g_held);
}
static void restart() {
  init(); finish();
  MirrorSyncResync beacon{};
  beacon.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Resync,
      0, 0, 0, MirrorSyncMode::Recovery, 0};
  beacon.slaveBootId = 99;
  mockNowUs += 100000; receive(beacon);
  CHECK(g_state == MirrorSyncMode::Recovery && g_held && g_txn.phase == Phase::Sample);
  finish(99); CHECK(g_slaveBoot == 99 && !g_held);
}
static void txLost() {
  init(); const unsigned acquired = mockAcquires;
  mockNowUs = g_inFlightUs + MASTER_TX_CALLBACK_TIMEOUT_US; step();
  CHECK(mockReinits == 1 && !g_txPending && g_held && mockAcquires == acquired);
  const size_t before = mockSends.size(); step(); CHECK(mockSends.size() == before);
  mockNowUs = g_drainUntilUs; step(); CHECK(mockSends.size() == before + 1);
}
static void overflow() {
  init(); auto ack = sample(); mockNowUs += 400;
  for (unsigned i = 0; i < MASTER_RADIO_RX_QUEUE_LENGTH + 2; ++i) {
    masterRadioOnReceive(RIGHT_SENSOR_NODE_MAC, reinterpret_cast<const uint8_t *>(&ack), sizeof(ack));
  }
  step(EV_RX); CHECK(g_state == MirrorSyncMode::Recovery && g_held && g_queueErrors == 2);
  CHECK(mockApplied == 0 && g_txPending); // Do not send over the outstanding old send.
}
static void preempt() {
  init(); finish(); slot(); throughSample();
  const auto oldAck = committed(); const size_t before = mockSends.size();
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 2); step(EV_REQUEST | EV_SLOT);
  CHECK(g_state == MirrorSyncMode::Recovery && g_held && mockSends.size() == before);
  receive(oldAck); CHECK(mockApplied == 1);
  txDone(); CHECK(g_txn.phase == Phase::Sample && g_txn.sync.header.mode == MirrorSyncMode::Active);
  CHECK(mockApplied == 1); finish(); CHECK(mockApplied == 2 && g_held);
}
static void transportFailure() {
  init(); mockInitOk = false; resetTransport(mockNowUs);
  const int64_t since = g_watchdogUs;
  mockNowUs += 100000; resetTransport(mockNowUs); CHECK(g_watchdogUs == since);
}
static void overlap() {
  init();
  const int64_t open = g_epochUs + 317123;
  const int64_t close = open + MASTER_CYCLE_BUDGET_US;
  bool met = false;
  for (unsigned n = 0; n < 200; ++n) {
    if (g_txPending) {
      if (g_inFlightType == MirrorSyncType::Sync && mockNowUs >= open && mockNowUs < close) {
        CHECK(mockNowUs - open <= MASTER_RECOVERY_GAP_US + MASTER_REPLY_WAIT_US);
        finish(); met = true; break;
      }
      txDone(false);  // The sleeping Slave did not receive this attempt.
    }
    mockNowUs += static_cast<int64_t>(g_deadlineTimer->delay);
    step();
  }
  CHECK(met && g_confirmed && !g_held);
}
static void coincident() {
  init(); finish();
  mockNowUs = g_dueUs = masterRadioNextSlot(g_epochUs, mockNowUs, MASTER_IDLE_PERIOD_US);
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 2);
  step(EV_SLOT | EV_REQUEST);
  CHECK(g_txn.phase == Phase::Sample && g_txn.sync.header.mode == MirrorSyncMode::Active);
  const size_t sent = mockSends.size();
  step(EV_SLOT); CHECK(mockSends.size() == sent && g_txPending);
  finish(); CHECK(g_held && mockApplied == 2);
}
static void retryCommit() {
  init(); throughSample();
  const auto before = committed();
  const uint64_t next = g_txn.sync.nextWakeUs;
  txDone(false);
  mockNowUs = g_txn.retryUs; step();
  CHECK(g_txn.commitAttempts == 2 && g_txn.sync.nextWakeUs == next);
  CHECK(g_txn.sync.header.sequence == before.header.sequence);
  receive(before); CHECK(mockApplied == 0); txDone(false);
  // Application confirmation is stronger than a negative MAC delivery report,
  // but only AFTER the outstanding send has actually completed.
  CHECK(mockApplied == 1 && !g_held && g_stats.successful == 1);
}
static void nearBoundary() {
  init(); finish();
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 2); step(EV_REQUEST);
  slot(); finish();
  mockNowUs = g_epochUs + 999000;
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 500, 3); step(EV_REQUEST);
  finish();
  CHECK(g_agreedNextWakeUs == g_epochUs + 1500000);
  const size_t before = mockSends.size();
  mockNowUs += 100;
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 4); step(EV_REQUEST);
  CHECK(g_actionUs == g_agreedNextWakeUs); // Not the unagreed intervening grid slot.
  mockNowUs = g_dueUs = g_epochUs + 1000000; step(EV_SLOT);
  CHECK(mockSends.size() == before);
  mockNowUs = g_dueUs = g_agreedNextWakeUs; step(EV_SLOT);
  CHECK(g_txn.phase == Phase::Sample); finish(); CHECK(g_held);
}
static void missedJitter() {
  init(); finish(); const size_t before = mockSends.size();
  g_dueUs = g_epochUs + MASTER_IDLE_PERIOD_US;
  mockNowUs = g_dueUs + 50000; step(EV_SLOT);
  CHECK(mockSends.size() == before && g_stats.missedSlots == 1);
  CHECK(g_stats.wakeDelayMaxUs == 50000 && g_stats.wakeCount == 1);
}
static void apMode() {
  init(); finish();
  masterRadioRequest(MirrorSensorCommand::EnterApMode, 0, 2); step(EV_REQUEST);
  slot(); finish();
  CHECK(g_apComplete && g_confirmedMode == MirrorSyncMode::Ap && g_held && mockApplied == 2);
  const size_t before = mockSends.size();
  mockNowUs += MASTER_TRANSPORT_REINIT_US + 1; step(EV_SLOT);
  CHECK(mockReinits == 1 && mockSends.size() == before);
  CHECK(!g_apComplete && g_request.command == MirrorSensorCommand::SetTransmitPeriod);
}
static void modeDeadline() {
  init(); finish();
  masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, 20, 2); step(EV_REQUEST);
  const int64_t issued = g_request.atUs;
  slot();
  mockNowUs = issued + MASTER_MODE_REQUEST_TIMEOUT_US; step();
  CHECK(mockFailed == 1 && g_requestFailed && mockApplied == 1);
  step(); CHECK(mockFailed == 1 && mockApplied == 1);
}
static void apRecovery() {
  init(); finish();
  masterRadioRequest(MirrorSensorCommand::EnterApMode, 0, 2); step(EV_REQUEST);
  slot(); finish(); CHECK(g_apComplete);
  MirrorSyncResync beacon{};
  beacon.header = {MIRROR_SYNC_MAGIC, MIRROR_SYNC_VERSION, MirrorSyncType::Resync,
      g_session, 0, 0, MirrorSyncMode::Recovery, 0};
  beacon.slaveBootId = g_slaveBoot;
  mockNowUs += 100; receive(beacon);
  CHECK(!g_apComplete && g_state == MirrorSyncMode::Recovery);
  CHECK(g_txn.phase == Phase::Sample && g_txn.sync.header.mode == MirrorSyncMode::Ap);
}
static void searchSleep() {
  init(); txDone(false);
  mockNowUs = g_searchEndUs; step();
  CHECK(!g_searchOpen && !g_held && !g_txPending && g_txn.phase == Phase::None);
  const size_t sent = mockSends.size();
  mockNowUs = g_nextSearchUs - 1; step(); CHECK(mockSends.size() == sent && !g_held);
  mockNowUs = g_nextSearchUs; step();
  CHECK(g_searchOpen && g_held && g_txPending && mockSends.size() == sent + 1);
}
static void watchdogTimes() {
  init(); finish();
  mockNowUs = g_watchdogUs + MASTER_TRANSPORT_REINIT_US - 1; step(); CHECK(mockReinits == 0);
  ++mockNowUs; step(); CHECK(mockReinits == 1 && g_reinitialized);
  CHECK(g_state == MirrorSyncMode::Recovery && mockInvalidates > 0);
  mockNowUs = g_watchdogUs + MASTER_TRANSPORT_REBOOT_US - 1; step();
  // Drain the probe begun one microsecond before the reboot boundary.
  if (g_txPending) txDone(false);
  ++mockNowUs;
  bool restarted = false;
  try { step(); } catch (const std::runtime_error &e) { restarted = !std::strcmp(e.what(), "restart"); }
  CHECK(restarted);
}
int main(int argc, char **argv) {
  CHECK(argc == 2);
  const char *s = argv[1];
  if (!strcmp(s, "happy")) happy(); else if (!strcmp(s, "active")) active();
  else if (!strcmp(s, "stale")) stale(); else if (!strcmp(s, "commit_loss")) commitLoss();
  else if (!strcmp(s, "three_losses")) threeLosses(); else if (!strcmp(s, "slave_restart")) restart();
  else if (!strcmp(s, "tx_lost")) txLost(); else if (!strcmp(s, "overflow")) overflow();
  else if (!strcmp(s, "preempt")) preempt(); else if (!strcmp(s, "transport_failure")) transportFailure();
  else if (!strcmp(s, "overlap")) overlap(); else if (!strcmp(s, "coincident")) coincident();
  else if (!strcmp(s, "retry_commit")) retryCommit();
  else if (!strcmp(s, "near_boundary")) nearBoundary(); else if (!strcmp(s, "missed_jitter")) missedJitter();
  else if (!strcmp(s, "ap")) apMode(); else if (!strcmp(s, "mode_deadline")) modeDeadline();
  else if (!strcmp(s, "ap_recovery")) apRecovery();
  else if (!strcmp(s, "search_sleep")) searchSleep();
  else if (!strcmp(s, "watchdog_times")) watchdogTimes();
  else CHECK(false);
  std::printf("PASS %s\n", s);
}
