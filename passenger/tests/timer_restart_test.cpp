// 양쪽의 실제 무선 통신 코드를 재사용하고 타이머, 무선 장치, ADC와 RTOS 서비스만 대체한다.
#define main existingRadioPairTests
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "radio_pair_test.cpp"
#pragma GCC diagnostic pop
#undef main

int main(int argc,char **argv) {
  CHECK(argc == 2);
  const char *name = argv[1];
  init();
  const bool recovery = !std::strcmp(name,"deadline_recovery_no_events");
  const bool wake = !std::strcmp(name,"wake_idle");
  const bool active = !std::strcmp(name,"deadline_active") || !std::strcmp(name,"active_65s");
  const bool pending = !std::strcmp(name,"deadline_pending_tx");
  const bool apWait = !std::strcmp(name,"deadline_ap_wait");
  CHECK(recovery || wake || active || pending || apWait || !std::strcmp(name,"deadline_idle"));
  if (!recovery) healthy();
  if (active) {
    mockSide = 0;
    CHECK(m::masterRadioRequest(m::MirrorSensorCommand::SetTransmitPeriod,20,2) == ESP_OK);
    runFor(700000);
    CHECK(s::state == MirrorSyncMode::Active && m::g_confirmedMode == m::MirrorSyncMode::Active);
  }
  if (!std::strcmp(name,"active_65s")) {
    runFor(65000000);
    CHECK(s::state == MirrorSyncMode::Active && s::held && s::stats.timerErrors == 0);
    CHECK(m::g_confirmedMode == m::MirrorSyncMode::Active);
    std::puts("PASS continuous Active 65s: no 40s timeout or forced Idle");
    return 0;
  }
  mockSide = 1;
  if (recovery) {
    powered[0] = false;mockEvents[0] = mockEvents[1] = 0;
    CHECK(!s::pendingTx && !s::waitingAdc);
  }
  if (wake) {
    CHECK(s::state == MirrorSyncMode::Idle && s::clockValid);
    s::armedWakeUs = 0; // 실제 기상 스케줄러에서 다음 유효한 Idle 기상 시각을 구한다.
  }
  if (pending) {
    CHECK(!s::pendingTx);
    s::acquire();
    CHECK(s::send(&s::appliedCommit,sizeof(s::appliedCommit),MirrorSyncType::Commit,
                  s::appliedCommit.header.sequence,masterMacAddress));
    CHECK(s::pendingTx);
  }
  if (apWait) {
    // 실제 AP 요청을 전달하고 보조석의 100ms AP 전환 대기가 끝나기 전에 멈춘다.
    mockSide = 0;
    CHECK(m::masterRadioRequest(m::MirrorSensorCommand::EnterApMode,0,2) == ESP_OK);
    runFor(50000);mockSide = 1;
    // 절전 중인 상대가 요청을 받으려면 다음 500ms 주기에 깨어날 때까지 기다려야 할 수 있다.
    for (unsigned n = 0;s::state != MirrorSyncMode::Ap && n < 600;++n) runFor(1000);
    CHECK(s::state == MirrorSyncMode::Ap && !s::apStarted);
  }
  const auto failureAt = mockNowUs;
  const auto previousErrors = s::stats.timerErrors;
  mockFailStartOnceTimer = wake ? s::wakeTimer : s::deadlineTimer;
  bool restarted = false;
  try {
    if (wake) s::scheduleWake();
    else s::armDeadline(esp_timer_get_time());
  } catch (const std::runtime_error &e) {
    restarted = mockSide == 1 && !std::strcmp(e.what(),"restart");
  }
  CHECK(restarted);
  CHECK(mockNowUs == failureAt); // 다음 이벤트나 재시도 반복문, 감시 타이머의 대기 시간이 필요하지 않다.
  CHECK(mockFailStartOnceTimer == nullptr);
  CHECK(s::stats.timerErrors == previousErrors+1);
  std::printf("PASS fatal timer scheduling error %s: immediate Slave restart\n",name);
  return 0;
}
