// Actual profile controller with simulated CAN slots, sensors, and NVS.
#define main existingProfileTests
#define PROFILE_TEST_PRECISE_SLOTS
#include "profiles_test.cpp"
#undef main

using Reason = fault_log::Reason;
unsigned logs(Reason reason) {
  fault_log::History h{};
  CHECK(fault_log::load(h));
  unsigned n = 0;
  for (unsigned i = 0; i < h.count; ++i)
    if (h.entries[i].reason == reason) ++n;
  return n;
}
void offline() {
  auto &b = canInput.recovery;
  ++b.epoch;
  b.offline = true;
  b.startedMs = clockMs;
}
void recovered() {
  auto &b = canInput.recovery;
  b.offline = false;
  b.finishedMs = clockMs;
  b.finishedEpoch = b.epoch;
}
int main() {
 try {
  unsigned cases = 0;
  for (bool reverse : {false,true}) {
    for (bool emergency : {false,true}) {
      for (bool same : {false,true}) {
        reset("real lever edge recovers Fault without a five-second edit delay");
        if (reverse) gear(GEAR_STATE_REVERSE);
        else actual = p1Reverse;
        failTransmit = true;
        run(27000,[&](uint32_t t) {
          if (t == 14000) {
            CHECK(g_controlState.stage == MirrorControlStage::Fault);
            failTransmit = false;
            actual.leftVerticalMv += 50;
            if (emergency) manual(MirrorMoveCommand::LeftMirrorUp);
          }
          if (t == 14100) lever(MIRROR_SWITCH_DRIVER_AUTO);
          if (t == 14200 && same) lever(MIRROR_SWITCH_NEUTRAL);
          if (t == 14300) {
            CHECK(g_controlState.stage == MirrorControlStage::Fault);
            CHECK(g_controlState.sentFrameCount == 0);
            lever(same ? MIRROR_SWITCH_DRIVER_AUTO : MIRROR_SWITCH_PASSENGER);
          }
          if (t == 16100) CHECK(g_controlState.sentFrameCount > 0);
        });
        CHECK(logs(Reason::LeverRetry) == 1);
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        CHECK(near(actual, reverse ? (same ? p1Reverse : p2Reverse)
                                   : (same ? p1Normal : p2Normal)));
        checkStoredTargets(); noTargetWrites(); ++cases;
      }
    }
  }
  enum Test { Retry, NoPulse, Opposite, Repeat, Stale, LostGear, BusDuring, OffTimeout,
              UserStop, FastBus, MidCorrection, NextProfile };
  for (int mode = Retry; mode <= NextProfile; ++mode) {
    reset("correction recovery");
    scenario += std::to_string(mode);
    actual.leftVerticalMv -= 300;
    uint32_t when = 0, before = 0;
    bool injected = false;
    run(9000,[&](uint32_t t) {
      if (!injected && g_controlState.stage == MirrorControlStage::VerticalSettle &&
          !g_controlState.correctionMode) {
        injected = true;
        actual.leftVerticalMv = p1Normal.leftVerticalMv - 100;
        failTransmit = mode != FastBus && mode != MidCorrection;
      }
      if (injected && !when && (g_controlState.droppedFrameCount ||
          (mode == FastBus && g_controlState.leftFramesRemaining == 2) ||
          (mode == MidCorrection && g_controlState.leftFramesRemaining == 1))) {
        before = g_controlState.sentFrameCount;
        when = t;
        failTransmit = mode == Repeat;
        if (mode == Stale) rightStream = false;
        if (mode == LostGear) refreshGear = false;
        if (mode == NoPulse) actual = p1Normal;
        if (mode == MidCorrection) actual.leftVerticalMv = p1Normal.leftVerticalMv - 20;
        if (mode == Opposite) actual.leftVerticalMv = p1Normal.leftVerticalMv + 20;
        if (mode == BusDuring || mode == OffTimeout || mode == FastBus || mode == MidCorrection)
          offline();
        if (mode == FastBus) recovered();
      }
      if (!when) return;
      if (t == when + 20 && mode == UserStop) manual(MirrorMoveCommand::LeftMirrorDown);
      if (t == when + 20 && mode == NextProfile) lever(MIRROR_SWITCH_PASSENGER);
      if (t == when + 300 && (mode == BusDuring || mode == MidCorrection)) {
        CHECK(g_controlState.sentFrameCount == before);
        recovered();
      }
    });
    CHECK(when);
    noTargetWrites();
    if (mode == Repeat || mode == Stale || mode == LostGear || mode == OffTimeout) {
      CHECK(g_controlState.stage == MirrorControlStage::Fault);
      CHECK(logs(Reason::CorrectionTx) == 1);
      CHECK(logs(Reason::CorrectionRetryFailed) == (mode == Repeat ? 1u : 0u));
      if (mode == Repeat) CHECK(g_controlState.droppedFrameCount == 2);
      else CHECK(logs(Reason::CorrectionTimeout) == 1);
    } else if (mode == UserStop || mode == NextProfile) {
      CHECK(logs(Reason::CorrectionRecovered) == 0);
      if (mode == UserStop) CHECK(g_controlState.sentFrameCount == before);
      else CHECK(near(actual,p2Normal));
    } else {
      CHECK(g_controlState.stage == MirrorControlStage::Complete);
      CHECK(logs(Reason::CorrectionRecovered) == 1);
      // The fake actuator takes fixed 50 mV steps, even for a 20 mV residual.
      CHECK(actual.leftVerticalMv == p1Normal.leftVerticalMv +
            (mode == Opposite ? -30 : mode == MidCorrection ? 30 : 0));
      CHECK(g_controlState.sentFrameCount - before ==
            (mode == NoPulse ? 0u : mode == Opposite || mode == MidCorrection ? 1u : 2u));
    }
    if (mode == BusDuring || mode == FastBus || mode == MidCorrection) {
      CHECK(logs(Reason::BusOff) == 1 && logs(Reason::BusRecovered) == 1);
    }
    ++cases;
  }
  for (int mode = 0; mode < 4; ++mode) {
    reset("tracking survives isolated TX error or recovered bus");
    gear(GEAR_STATE_REVERSE);
    run(9000,[&](uint32_t t) {
      if (t == 400) {
        if (mode == 0) failTransmit = true;
        else offline();
        if (mode == 1) recovered();
      }
      if (g_controlState.droppedFrameCount) failTransmit = false;
      if (mode == 2 && t == 700) recovered();
    });
    CHECK(logs(Reason::BusOff) == (mode == 0 ? 0u : 1u));
    if (mode == 3) {
      CHECK(logs(Reason::BusTimeout) == 1);
      CHECK(g_controlState.stage == MirrorControlStage::Fault);
    } else {
      CHECK(g_controlState.stage == MirrorControlStage::Complete);
      CHECK(near(actual, p1Reverse));
      CHECK(logs(Reason::CorrectionRecovered) == 0);
    }
    noTargetWrites(); ++cases;
  }
  for (int mode = 0; mode < 4; ++mode) {
    reset("fault retry requires healthy CAN, saved position, gear and fresh samples");
    if (mode == 1) FakeNvs::data["mirrorPos2"].erase("normal");
    actual = p1Reverse;
    failTransmit = true;
    run(23000,[&](uint32_t t) {
      if (t == 14000) {
        CHECK(g_controlState.stage == MirrorControlStage::Fault);
        failTransmit = false;
        if (mode == 0) offline();
        if (mode == 2) rightStream = false;
        if (mode == 3) refreshGear = false;
      }
      if (t == 20000) lever(MIRROR_SWITCH_PASSENGER);
      if (mode == 0 && t == 20200) recovered();
    });
    CHECK(g_controlState.sentFrameCount == 0);
    CHECK(logs(Reason::LeverRetry) == (mode == 2 ? 1u : 0u));
    noTargetWrites(); ++cases;
  }
  reset("multiple BUS-OFF incidents in one second are grouped");
  run(4000, [](uint32_t t) {
    if (t == 1000 || t == 1100 || t == 1200) { offline(); recovered(); }
  });
  CHECK(logs(Reason::BusOff) == 2 && logs(Reason::BusRecovered) == 2);
  noTargetWrites(); ++cases;
  reset("TWAI restart failure does not issue a motor command");
  run(3000, [](uint32_t t) {
    if (t == 1000) {
      offline();
      canInput.recovery.result = -1;
      canInput.recovery.finishedEpoch = canInput.recovery.epoch;
      canInput.recovery.finishedMs = clockMs;
    }
  });
  CHECK(logs(Reason::BusRecoveryFailed) == 1 && logs(Reason::BusRecovered) == 0);
  CHECK(g_controlState.sentFrameCount == 0);
  noTargetWrites(); ++cases;
  for (bool outage : {false,true}) {
    reset("a recovered bus between slots must invalidate learning");
    CHECK(leadStopLearningSaveEnabledSetting(true));
    actual.leftVerticalMv -= 300;
    bool injected = false;
    run(8000,[&](uint32_t) {
      if (!injected && g_controlState.stage == MirrorControlStage::VerticalSettle &&
          !g_controlState.correctionMode) {
        injected = true;
        actual.leftVerticalMv += 100;
        if (outage) { offline(); recovered(); }
      }
    });
    CHECK(injected && g_controlState.stage == MirrorControlStage::Complete);
    CHECK(g_controlState.droppedFrameCount == 0);
    CHECK(FakeNvs::data["mirrorLead"].count("lvi") == (outage ? 0u : 1u));
    ++cases;
  }
  reset("the original movement deadline includes the recovery window");
  failTransmit = true;
  actual = p1Reverse;
  run(15000,[](uint32_t t) {
    if (t == 11600) offline();
    if (t == 12200) recovered();
  });
  CHECK(logs(Reason::MovementTimeout) == 1);
  CHECK(g_controlState.stage == MirrorControlStage::Fault);
  noTargetWrites(); ++cases;
  reset("two mirrors share one correction retry");
  actual.leftVerticalMv -= 300;
  actual.rightVerticalMv -= 300;
  bool forced = false;
  run(8000,[&](uint32_t) {
    if (!forced && g_controlState.stage == MirrorControlStage::VerticalSettle) {
      actual.leftVerticalMv = p1Normal.leftVerticalMv - 100;
      actual.rightVerticalMv = p1Normal.rightVerticalMv - 100;
      forced = failTransmit = true;
    }
    if (g_controlState.droppedFrameCount == 1) {
      // Remove the first side's residual and keep the opposite correction failing.
      if (g_controlState.failedSide == 1) actual.leftVerticalMv = p1Normal.leftVerticalMv;
      else actual.rightVerticalMv = p1Normal.rightVerticalMv;
    }
  });
  CHECK(logs(Reason::CorrectionTx) == 1 && logs(Reason::CorrectionRetryFailed) == 1);
  CHECK(g_controlState.droppedFrameCount == 2);
  CHECK(g_controlState.stage == MirrorControlStage::Fault);
  noTargetWrites(); ++cases;

  reset("lever recovery permits only a fresh edit after motion completes");
  actual = p1Reverse;
  failTransmit = true;
  MirrorPositionSet edited{};
  run(32000,[&](uint32_t t) {
    if (t == 14000) {
      CHECK(g_controlState.stage == MirrorControlStage::Fault);
      failTransmit = false;
      actual.leftVerticalMv += 50;
      manual(MirrorMoveCommand::LeftMirrorUp);
    }
    if (t == 14100) lever(MIRROR_SWITCH_PASSENGER);
    if (t == 25000) {
      noTargetWrites();
      CHECK(g_controlState.stage == MirrorControlStage::Complete);
      actual.rightVerticalMv -= 50;
      edited = actual;
      manual(MirrorMoveCommand::RightMirrorUp);
    }
  });
  CHECK(equal(g_profileMemories[1].normal, edited));
  CHECK(equal(g_profileMemories[0].normal, p1Normal));
  CHECK(std::count(FakeNvs::writes.begin(), FakeNvs::writes.end(), "mirrorPos2:normal") == 1);
  ++cases;
  std::cout << "PASS CAN and lever recovery: " << cases << " scenarios\n";
 } catch (const std::exception &e) { std::cerr << e.what() << "\n"; return 1; }
}
