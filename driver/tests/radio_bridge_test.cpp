// Actual production RF owner + actual sensor bridge. Only hardware is mocked.
#include "../src/communication/master_radio.cpp"
#include "../src/sensors/mirror_sensors.cpp"
#include <cstdlib>
bool autoTunePassengerTrialActive() { return false; }
static void tuningService(const CanRxSnapshot &,const MirrorSensorSnapshot &,int64_t) {}
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)
static void step(uint32_t event = EV_DEADLINE) { processEvents(event, mockNowUs); }
static void txDone() {
  masterRadioOnSent(RIGHT_SENSOR_NODE_MAC, ESP_NOW_SEND_SUCCESS); step(EV_TX);
}
template<class T> static void receive(const T &packet) {
  masterRadioOnReceive(RIGHT_SENSOR_NODE_MAC,reinterpret_cast<const uint8_t *>(&packet),sizeof(packet)); step(EV_RX);
}
static void init() {
  CHECK(!masterRadioIsOnline());
  CHECK(mirrorSensorsBegin()); g_session = 0x12345678;
  g_watchdogUs = g_lastPeerUs = mockNowUs; step(EV_REQUEST);
  CHECK(g_txPending && !mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
  CHECK(!masterRadioIsOnline());
}
static void slot() {
  mockNowUs = masterRadioNextSlot(g_epochUs,mockNowUs,MASTER_IDLE_PERIOD_US);
  g_dueUs = mockNowUs; step(EV_SLOT);
}
static void finish() {
  CHECK(g_txn.phase == Phase::Sample);
  MirrorSyncSampleAck ack{};
  ack.header = g_txn.sync.header; ack.header.messageType = MirrorSyncType::SampleAck;
  ack.cycle = g_txn.sync.cycle; ack.slaveBootId = 42; ack.sampleSequence = g_lastSampleSequence + 1;
  ack.appliedSequence = g_appliedSequence; ack.appliedCycle = g_appliedCycle;
  ack.appliedConfig = MASTER_CONFIG_VERSION; ack.appliedMode = g_confirmedMode;
  ack.validMask = 3; ack.horizontalMv = 1500; ack.verticalMv = 1600;
  ack.echoedMasterTxUs = g_txn.sync.masterTxUs;
  ack.slaveReceiveUs = ack.echoedMasterTxUs + 200150; ack.slaveSendUs = ack.slaveReceiveUs + 100;
  txDone(); mockNowUs = static_cast<int64_t>(ack.echoedMasterTxUs) + 400; receive(ack);
  CHECK(g_txn.phase == Phase::Commit);
  MirrorSyncCommitAck commit{};
  commit.header = g_txn.sync.header; commit.header.messageType = MirrorSyncType::CommitAck;
  commit.cycle = g_txn.sync.cycle; commit.slaveBootId = 42;
  commit.appliedSequence = g_txn.sync.header.sequence; commit.appliedCycle = g_txn.sync.effectiveCycle;
  commit.appliedConfig = MASTER_CONFIG_VERSION; commit.appliedMode = g_txn.sync.header.mode;
  const auto before = mirrorSensorsGetSnapshot();
  mockNowUs += 300; receive(commit);
  CHECK(mirrorSensorsGetSnapshot().rightPacketCount == before.rightPacketCount);
  txDone(); CHECK(g_confirmed && !g_txPending);
  CHECK(masterRadioIsOnline() == (g_confirmedMode == MirrorSyncMode::Idle ||
                                 g_confirmedMode == MirrorSyncMode::Active));
}
int main(int argc,char **argv) {
  CHECK(argc == 2); const char *name = argv[1];
  (void)mockApplied; (void)mockSamples; (void)mockInvalidates; (void)mockFailed;
  init(); finish();
  if (!std::strcmp(name,"tuning_sample_identity") || !std::strcmp(name,"tuning_radio_delay")) {
    const bool delayed=!std::strcmp(name,"tuning_radio_delay");
    if(delayed)autoTuneControlService()=tuningService;
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Active));
    step(EV_REQUEST);slot();finish();
    CHECK(mirrorSensorsGetSnapshot().rightActiveSampleUs==0);
    MirrorSyncSensor packet{};
    packet.header={MIRROR_SYNC_MAGIC,MIRROR_SYNC_VERSION,MirrorSyncType::Sensor,
        g_session,g_appliedSequence,MASTER_CONFIG_VERSION,MirrorSyncMode::Active,0};
    packet.slaveBootId=g_slaveBoot;packet.appliedSequence=g_appliedSequence;
    packet.sampleSequence=g_lastSampleSequence+1;packet.validMask=3;
    packet.horizontalMv=1420;packet.verticalMv=1830;
    mockNowUs+=400000;
    const int64_t sampleUs=mockNowUs-(delayed?160000:0);
    packet.sampleAtUs=sampleUs+g_stats.offsetUs;
    receive(packet);
    const auto observed=mirrorSensorsGetSnapshot();
    CHECK(observed.rightActiveSampleUs==sampleUs && observed.rightSequence==packet.sampleSequence &&
          observed.rightHorizontalPositionSensorMv==1420 && observed.rightVerticalPositionSensorMv==1830);
    if(delayed) {
      mockNowUs+=160000;
      CHECK(mirrorSensorsGetSnapshot().rightHorizontalValid);
      autoTuneControlService()=nullptr;
      CHECK(!mirrorSensorsGetSnapshot().rightHorizontalValid);
      packet.sampleSequence++;
      packet.sampleAtUs=mockNowUs+g_stats.offsetUs-160000;
      const unsigned received=g_mirrorSensorState.rightPacketCount;
      receive(packet);
      CHECK(g_mirrorSensorState.rightPacketCount==received);
      autoTuneControlService()=tuningService;
      receive(packet);
      CHECK(g_mirrorSensorState.rightPacketCount==received+1);
      mockNowUs+=400000;packet.sampleSequence++;
      packet.sampleAtUs=mockNowUs+g_stats.offsetUs-320000;
      receive(packet);
      CHECK(g_mirrorSensorState.rightPacketCount==received+1);
    }
    return 0;
  }
  const auto idle = mirrorSensorsGetSnapshot();
  CHECK(idle.rightModeCommandAcknowledged && idle.rightCommandAckSequence == idle.rightCommandSequence);
  CHECK(idle.rightHorizontalValid && idle.rightVerticalValid && idle.rightPacketCount == 1 && !g_held);
  CHECK(masterRadioIsOnline()); // RF asleep between Idle exchanges is still online.
  if (!std::strcmp(name,"idle_active")) {
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Active));
    auto value = mirrorSensorsGetSnapshot();
    CHECK(!value.leftHorizontalValid && !value.rightHorizontalValid && !value.rightModeCommandAcknowledged);
    step(EV_REQUEST); CHECK(!mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
    slot(); finish(); value = mirrorSensorsGetSnapshot();
    CHECK(value.rightModeCommandAcknowledged && value.rightCommandAckPeriodMs == 20 && g_held);
    CHECK(value.rightPacketCount == 2 && !value.leftHorizontalValid);
    // The controller must still wait for a new local sample and further sensor data.
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Idle)); step(EV_REQUEST); finish(); CHECK(!g_held);
  } else if (!std::strcmp(name,"failed_request")) {
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Active)); step(EV_REQUEST); slot();
    mockNowUs = g_request.atUs + MASTER_MODE_REQUEST_TIMEOUT_US; step();
    auto value = mirrorSensorsGetSnapshot(); CHECK(value.rightModeCommandFailed && !value.rightModeCommandAcknowledged);
    mirrorSensorsRadioApplied(MirrorSensorCommand::SetTransmitPeriod,value.rightCommandSequence,20);
    CHECK(!mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Idle));
    const auto latest = mirrorSensorsGetSnapshot();
    mirrorSensorsRadioApplied(MirrorSensorCommand::SetTransmitPeriod,value.rightCommandSequence,20);
    CHECK(!mirrorSensorsGetSnapshot().rightModeCommandAcknowledged && latest.rightCommandSequence != value.rightCommandSequence);
  } else if (!std::strcmp(name,"passenger_ap")) {
    CHECK(mirrorSensorsRequestPassengerApMode()); CHECK(!mirrorSensorsRequestPassengerApMode());
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Pending);
    step(EV_REQUEST); slot(); finish();
    CHECK(g_apComplete && mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Acknowledged);
    CHECK(mirrorSensorsGetSnapshot().rightPacketCount == idle.rightPacketCount);
    mirrorSensorsClearPassengerApRequestStatus(); CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Idle);
  } else if (!std::strcmp(name,"ap_cancel_before_active") || !std::strcmp(name,"ap_cancel_before_idle") ||
             !std::strcmp(name,"ap_cancel_after_active") || !std::strcmp(name,"ap_cancel_after_idle")) {
    CHECK(mirrorSensorsRequestPassengerApMode());
    const uint32_t oldApId = g_apSequence;
    if (std::strstr(name,"after")) {
      step(EV_REQUEST); CHECK(g_request.command == MirrorSensorCommand::EnterApMode);
    }
    const auto nextMode = std::strstr(name,"active") ? MirrorSensorMode::Active : MirrorSensorMode::Idle;
    CHECK(mirrorSensorsSetMode(nextMode));
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Failed);
    step(EV_REQUEST); slot(); finish();
    CHECK(mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
    CHECK(g_request.command == MirrorSensorCommand::SetTransmitPeriod);
    mirrorSensorsClearPassengerApRequestStatus();
    CHECK(mirrorSensorsRequestPassengerApMode());
    CHECK(g_apSequence != oldApId);
    mirrorSensorsRadioApplied(MirrorSensorCommand::EnterApMode,oldApId,0);
    mirrorSensorsRadioFailed(MirrorSensorCommand::EnterApMode,oldApId);
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Pending);
    step(EV_REQUEST);
    if (g_txn.phase == Phase::None) slot();
    finish();
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Acknowledged);
  } else if (!std::strcmp(name,"ap_cancel_inflight")) {
    CHECK(mirrorSensorsRequestPassengerApMode()); step(EV_REQUEST); slot();
    CHECK(g_txPending && g_txn.phase == Phase::Sample);
    const size_t sent = mockSends.size();
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Active)); step(EV_REQUEST);
    CHECK(g_txPending && mockSends.size() == sent);
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Failed);
    txDone(); slot(); finish();
    CHECK(mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
  } else if (!std::strcmp(name,"ap_cancel_late_commit_ack")) {
    CHECK(mirrorSensorsRequestPassengerApMode()); step(EV_REQUEST); slot();
    MirrorSyncSampleAck sample{};
    sample.header = g_txn.sync.header; sample.header.messageType = MirrorSyncType::SampleAck;
    sample.cycle = g_txn.sync.cycle; sample.slaveBootId = 42;
    sample.sampleSequence = g_lastSampleSequence + 1;
    sample.appliedSequence = g_appliedSequence; sample.appliedCycle = g_appliedCycle;
    sample.appliedConfig = MASTER_CONFIG_VERSION; sample.appliedMode = g_confirmedMode;
    sample.validMask = 3; sample.horizontalMv = 1500; sample.verticalMv = 1600;
    sample.echoedMasterTxUs = g_txn.sync.masterTxUs;
    sample.slaveReceiveUs = sample.echoedMasterTxUs + 200150;
    sample.slaveSendUs = sample.slaveReceiveUs + 100;
    txDone(); mockNowUs = static_cast<int64_t>(sample.echoedMasterTxUs) + 400; receive(sample);
    CHECK(g_txn.phase == Phase::Commit && g_txn.commitEnqueued && g_txPending);
    MirrorSyncCommitAck oldAck{};
    oldAck.header = g_txn.sync.header; oldAck.header.messageType = MirrorSyncType::CommitAck;
    oldAck.cycle = g_txn.sync.cycle; oldAck.slaveBootId = 42;
    oldAck.appliedSequence = g_txn.sync.header.sequence; oldAck.appliedCycle = g_txn.sync.effectiveCycle;
    oldAck.appliedConfig = MASTER_CONFIG_VERSION; oldAck.appliedMode = MirrorSyncMode::Ap;
    const size_t sent = mockSends.size();
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Active)); step(EV_REQUEST);
    receive(oldAck);
    CHECK(g_txPending && mockSends.size() == sent);
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Failed);
    CHECK(!mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
    txDone();
    if (g_txn.phase == Phase::None) { mockNowUs += MASTER_RECOVERY_GAP_US; step(); }
    finish();
    CHECK(mirrorSensorsGetSnapshot().rightModeCommandAcknowledged);
  } else if (!std::strcmp(name,"ap_completed_ack_preserved") || !std::strcmp(name,"ap_completed_clear_preserved")) {
    CHECK(mirrorSensorsRequestPassengerApMode()); step(EV_REQUEST); slot(); finish();
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == PassengerApRequestStatus::Acknowledged);
    if (std::strstr(name,"clear")) mirrorSensorsClearPassengerApRequestStatus();
    const auto previous = mirrorSensorsGetPassengerApRequestStatus();
    CHECK(mirrorSensorsSetMode(MirrorSensorMode::Idle));
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == previous);
    step(EV_REQUEST);
    CHECK(mirrorSensorsGetPassengerApRequestStatus() == previous);
  } else if (!std::strcmp(name,"driver_ap_hold")) {
    mirrorSensorsSetCommunicationRecoveryEnabled(false); step(EV_REQUEST); CHECK(g_held && !g_recoveryAllowed);
    mockOnSemaphoreWait = []() { step(EV_REQUEST); };
    CHECK(masterRadioPrepareLocalAp(MASTER_LOCAL_AP_PREPARE_TIMEOUT_MS));
    CHECK(g_localApSuspended && !g_transportReady && !g_slotTimer->active && !g_deadlineTimer->active);
    CHECK(!masterRadioIsOnline());
    WiFi.mode(WIFI_AP_STA);
    const size_t sent = mockSends.size();
    mockNowUs += 45000000; step();
    CHECK(g_held && mirrorSensorsGetSnapshot().espNowReinitializationCount == 0);
    CHECK(WiFi.selectedMode == WIFI_AP_STA && mockSends.size() == sent);
    CHECK(masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod,20,99) == ESP_ERR_INVALID_STATE);
  } else if (!std::strcmp(name,"driver_ap_lost_tx")) {
    slot(); CHECK(g_txPending);
    mockOnSemaphoreWait = []() {
      step(EV_REQUEST); CHECK(!g_localApSuspended && g_txPending);
      mockNowUs = g_inFlightUs + MASTER_TX_CALLBACK_TIMEOUT_US; step();
    };
    CHECK(masterRadioPrepareLocalAp(MASTER_LOCAL_AP_PREPARE_TIMEOUT_MS));
    CHECK(!g_txPending && g_localApSuspended && g_stats.reinitializations == 0);
    WiFi.mode(WIFI_AP_STA); const size_t sent = mockSends.size();
    masterRadioOnSent(RIGHT_SENSOR_NODE_MAC,ESP_NOW_SEND_SUCCESS);
    g_overflow = true; mockNowUs += 50000000; step(EV_TX|EV_RX|EV_SLOT);
    CHECK(WiFi.selectedMode == WIFI_AP_STA && mockSends.size() == sent && !g_deadlineTimer->active);
  } else if (!std::strcmp(name,"driver_ap_drain_tx")) {
    slot(); const int64_t started = mockNowUs; CHECK(g_txPending);
    mockOnSemaphoreWait = []() { step(EV_REQUEST); mockNowUs += 1000; txDone(); };
    CHECK(masterRadioPrepareLocalAp(MASTER_LOCAL_AP_PREPARE_TIMEOUT_MS));
    CHECK(g_localApSuspended && mockNowUs - started < MASTER_TX_CALLBACK_TIMEOUT_US);
  } else if (!std::strcmp(name,"driver_ap_prepare_timeout")) {
    CHECK(!masterRadioPrepareLocalAp(1));
    CHECK(!g_localApSuspended && WiFi.selectedMode == WIFI_STA);
  } else if (!std::strcmp(name,"stale")) {
    mockNowUs += 2501000;
    const auto stale = mirrorSensorsGetSnapshot(); CHECK(!stale.rightHorizontalValid && !stale.rightVerticalValid);
    const unsigned before = mockReinits; mirrorSensorsService(); CHECK(mockReinits == before);
  } else if (!std::strcmp(name,"recovery")) {
    MirrorSyncResync packet{}; packet.header = {MIRROR_SYNC_MAGIC,MIRROR_SYNC_VERSION,MirrorSyncType::Resync,0,0,0,MirrorSyncMode::Recovery,0};
    packet.slaveBootId = 42; mockNowUs += 1000; receive(packet);
    const auto invalid = mirrorSensorsGetSnapshot();
    CHECK(!invalid.rightHorizontalValid && !invalid.rightModeCommandAcknowledged);
    CHECK(!masterRadioIsOnline());
    finish(); CHECK(mirrorSensorsGetSnapshot().rightModeCommandAcknowledged && !g_held);
  } else CHECK(false);
  std::printf("PASS bridge %s\n",name);
}
