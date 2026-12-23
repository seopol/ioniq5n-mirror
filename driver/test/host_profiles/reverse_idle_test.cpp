// Compile the real controller, including storage and finite-slot transmission.
#define main existingProfileTests
#include "profiles_test.cpp"
#undef main

namespace {
unsigned cases = 0;
uint8_t leverFor(MirrorProfileId id) {
  return id == MirrorProfileId::Profile1 ? MIRROR_SWITCH_DRIVER_AUTO : MIRROR_SWITCH_PASSENGER;
}
MirrorPositionSet normalFor(MirrorProfileId id) {
  return id == MirrorProfileId::Profile1 ? p1Normal : p2Normal;
}
MirrorPositionSet reverseFor(MirrorProfileId id) {
  return id == MirrorProfileId::Profile1 ? p1Reverse : p2Reverse;
}
const char *nameFor(MirrorProfileId id) {return id == MirrorProfileId::Profile1 ? "mirrorPos" : "mirrorPos2";}
MirrorPositionSet adjustedFor(MirrorProfileId id) {
  auto value = reverseFor(id);
  value.leftHorizontalMv += 7;value.leftVerticalMv += 11;
  value.rightHorizontalMv += 13;value.rightVerticalMv += 17;
  return value;
}
void idleWithoutMotion(uint32_t frames) {
  CHECK(sensorInput.mode == MirrorSensorMode::Idle);
  CHECK(!g_controlState.timerRunning);
  CHECK(!g_controlState.leftFrameEnabled && !g_controlState.rightFrameEnabled);
  CHECK(g_controlState.sentFrameCount == frames);
}
}

int main() {
 try {
  for (auto profile : {MirrorProfileId::Profile1,MirrorProfileId::Profile2}) {
    const auto other = profile == MirrorProfileId::Profile1 ? MirrorProfileId::Profile2 : MirrorProfileId::Profile1;
    for (bool bootInR : {false,true}) {
      reset("R completion and manual adjustment remain Idle without periodic Active reactivation");
      lever(leverFor(profile));actual = normalFor(profile);
      if (bootInR) gear(GEAR_STATE_REVERSE);
      uint32_t frames = 0,sequence = 0;
      run(60000,[&](uint32_t t) {
        if (!bootInR && t == 2000) gear(GEAR_STATE_REVERSE);
        if (t == 7000) {
          CHECK(g_controlState.stage == MirrorControlStage::Complete);
          frames = g_controlState.sentFrameCount;sequence = sensorInput.rightCommandSequence;
        }
        if (t >= 7000) {idleWithoutMotion(frames);CHECK(sensorInput.rightCommandSequence == sequence);}
        if (t == 10000) {actual = adjustedFor(profile);manual(MirrorMoveCommand::LeftMirrorUp);}
        if (t == 10040) lever(leverFor(other));
        if (t == 15000) rightStream = false;
        if (t == 20000) rightStream = true;
      });
      CHECK(g_activeProfile == profile);
      CHECK(equal(positionMemory().reverse,adjustedFor(profile)));
      CHECK(FakeNvs::writes.size()==1 &&
            FakeNvs::writes[0]==std::string(nameFor(profile))+":reverse");
      ++cases;
    }

    for (uint8_t exitGear : {GEAR_STATE_DRIVE,GEAR_STATE_PARK,GEAR_STATE_NEUTRAL}) {
      for (uint8_t endingLever : {leverFor(profile),leverFor(other),MIRROR_SWITCH_NEUTRAL}) {
        reset("R manual save waits for fresh Active samples before any Normal return frame");
        lever(leverFor(profile));actual = normalFor(profile);gear(GEAR_STATE_REVERSE);
        const auto fine = adjustedFor(profile);
        uint32_t frames = 0;
        bool observedReturn = false;
        run(18000,[&](uint32_t t) {
          if (t == 6000) {CHECK(sensorInput.mode == MirrorSensorMode::Idle);frames = g_controlState.sentFrameCount;}
          // No Idle sample occurs between this adjustment and the gear edge.
          if (t == 6100) {actual = fine;manual(MirrorMoveCommand::RightMirrorUp);activeAckDelayMs = 500;}
          if (t == 6140) lever(endingLever);
          if (t == 6200) {
            CHECK(sensorInput.rightVerticalPositionSensorMv != fine.rightVerticalMv);
            gear(exitGear);
          }
          if (t > 6200 && t <= 6700) {
            CHECK(g_controlState.sentFrameCount == frames && !g_controlState.timerRunning);
            CHECK(equal(positionMemory().reverse,reverseFor(profile)));
          }
          if (t == 6800) CHECK(equal(positionMemory().reverse,fine));
          if (g_controlState.sentFrameCount > frames && t > 6200) {
            CHECK(equal(g_profileMemories[static_cast<unsigned>(profile)].reverse,fine));
            observedReturn = true;
          }
        });
        CHECK(observedReturn && g_activeProfile == profile && near(actual,normalFor(profile)));
        CHECK(equal(g_profileMemories[static_cast<unsigned>(other)].reverse,reverseFor(other)));
        CHECK(sensorInput.mode == MirrorSensorMode::Idle);
        const std::string key = std::string(nameFor(profile))+":reverse";
        CHECK(FakeNvs::writes.size() == 1 && FakeNvs::writes[0] == key);++cases;
      }
    }

    reset("R profile switch wakes sensors and waits for ACK before sending to the other target");
    lever(leverFor(profile));actual = normalFor(profile);gear(GEAR_STATE_REVERSE);
    uint32_t frames = 0;
    run(18000,[&](uint32_t t) {
      if (t == 6000) {frames = g_controlState.sentFrameCount;activeAckDelayMs = 500;lever(leverFor(other));}
      if (t > 6000 && t <= 6500) CHECK(g_controlState.sentFrameCount == frames);
    });
    CHECK(g_activeProfile == other && near(actual,reverseFor(other)));
    CHECK(sensorInput.mode == MirrorSensorMode::Idle);noTargetWrites();++cases;

    reset("Normal return without manual adjustment waits for Active and never writes Reverse");
    lever(leverFor(profile));actual = normalFor(profile);gear(GEAR_STATE_REVERSE);
    run(14000,[&](uint32_t t) {
      if (t == 6000) {frames = g_controlState.sentFrameCount;activeAckDelayMs = 500;gear(GEAR_STATE_DRIVE);}
      if (t > 6000 && t <= 6500) CHECK(g_controlState.sentFrameCount == frames);
    });
    CHECK(near(actual,normalFor(profile)) && sensorInput.mode == MirrorSensorMode::Idle);
    checkStoredTargets();noTargetWrites();++cases;

    for (bool hasNormal : {false,true}) {
      reset("empty Reverse setup is Idle and first save works even without a Normal target");
      lever(leverFor(profile));actual = normalFor(profile);gear(GEAR_STATE_REVERSE);
      FakeNvs::data[nameFor(profile)].erase("reverse");
      if (!hasNormal) FakeNvs::data[nameFor(profile)].erase("normal");
      const auto fine = adjustedFor(profile);
      run(25000,[&](uint32_t t) {
        if (t == 6000) idleWithoutMotion(0);
        if (t == 6100) {actual = fine;manual(MirrorMoveCommand::LeftMirrorDown);activeAckDelayMs = 500;}
        if (t == 6200) gear(GEAR_STATE_DRIVE);
        if (t > 6200 && t <= 6700) CHECK(!positionMemory().reverseValid && !g_controlState.timerRunning);
        if (t == 6800) CHECK(positionMemory().reverseValid && equal(positionMemory().reverse,fine));
      });
      CHECK(sensorInput.mode == MirrorSensorMode::Idle);
      CHECK(hasNormal ? near(actual,normalFor(profile)) : equal(actual,fine));
      CHECK(FakeNvs::writes.size() == 1);++cases;
    }
  }

  for (int cancel = 0;cancel < 6;++cancel) {
    reset("pending Reverse save cancellation or failure cannot write stale data or start a return");
    scenario += " case="+std::to_string(cancel);gear(GEAR_STATE_REVERSE);
    uint32_t frames = 0;
    run(22000,[&](uint32_t t) {
      if (t == 6000) frames = g_controlState.sentFrameCount;
      if (t == 6100) {actual = adjustedFor(MirrorProfileId::Profile1);manual(MirrorMoveCommand::LeftMirrorUp);activeAckDelayMs = 500;}
      if (t == 6200) gear(GEAR_STATE_DRIVE);
      if (t == 6400) {
        if (cancel == 0) gear(0xFF);
        if (cancel == 1) gear(GEAR_STATE_REVERSE);
        if (cancel == 2) manual(MirrorMoveCommand::RightMirrorDown);
        if (cancel == 3) FakeNvs::failKey = "mirrorPos:reverse";
        if (cancel == 4) acceptActive = false;
        if (cancel == 5) rightStream = false;
      }
      if (cancel == 0 && t == 8000) gear(GEAR_STATE_DRIVE);
      if (cancel >= 2 && t > 6400) CHECK(g_controlState.sentFrameCount == frames);
    });
    CHECK(equal(positionMemory().reverse,p1Reverse));noTargetWrites();
    CHECK(sensorInput.mode == MirrorSensorMode::Idle);
    if (cancel >= 3) CHECK(g_controlState.stage == MirrorControlStage::Fault);
    if (cancel == 0) CHECK(near(actual,p1Normal));
    if (cancel == 1) CHECK(near(actual,p1Reverse));++cases;
  }

  reset("lever action during pending save cannot change the save owner");
  gear(GEAR_STATE_REVERSE);
  run(22000,[](uint32_t t) {
    if (t == 6100) {actual = adjustedFor(MirrorProfileId::Profile1);manual(MirrorMoveCommand::LeftMirrorUp);activeAckDelayMs = 500;}
    if (t == 6200) gear(GEAR_STATE_DRIVE);
    if (t == 6400) lever(MIRROR_SWITCH_PASSENGER);
    if (t > 6400 && g_controlState.timerRunning) {
      CHECK(g_activeProfile == MirrorProfileId::Profile2);
      CHECK(equal(g_profileMemories[0].reverse,adjustedFor(MirrorProfileId::Profile1)));
    }
    if (t == 6800) {
      CHECK(equal(g_profileMemories[0].reverse,adjustedFor(MirrorProfileId::Profile1)));
      CHECK(equal(g_profileMemories[1].reverse,p2Reverse));
    }
  });
  CHECK(g_activeProfile == MirrorProfileId::Profile2 && near(actual,p2Normal));++cases;

  reset("R timeout from Idle does not save manual adjustment");
  gear(GEAR_STATE_REVERSE);
  run(22000,[](uint32_t t) {
    if (t == 6100) {actual = adjustedFor(MirrorProfileId::Profile1);manual(MirrorMoveCommand::LeftMirrorUp);refreshGear = false;}
  });
  CHECK(near(actual,p1Normal) && sensorInput.mode == MirrorSensorMode::Idle);noTargetWrites();++cases;

  reset("unknown gear cancels pending Reverse save without blocking initial Normal setup");
  FakeNvs::data["mirrorPos"].erase("normal");gear(GEAR_STATE_REVERSE);
  MirrorPositionSet firstNormal{};
  run(20000,[&](uint32_t t) {
    if (t == 6100) {actual = adjustedFor(MirrorProfileId::Profile1);manual(MirrorMoveCommand::LeftMirrorUp);activeAckDelayMs = 500;}
    if (t == 6200) gear(GEAR_STATE_DRIVE);
    if (t == 6400) gear(0xFF);
    if (t == 8000) gear(GEAR_STATE_DRIVE);
    if (t == 9000) {actual.leftVerticalMv += 30;firstNormal = actual;manual(MirrorMoveCommand::LeftMirrorUp);}
  });
  CHECK(positionMemory().normalValid && equal(positionMemory().normal,firstNormal));
  CHECK(equal(positionMemory().reverse,p1Reverse));
  CHECK(FakeNvs::writes.size() == 1 && FakeNvs::writes[0] == "mirrorPos:normal");++cases;

  std::cout << "PASS Reverse-complete Idle and fresh save before return: " << cases << " scenarios\n";
  return 0;
 } catch (const std::exception &e) {std::cerr << e.what() << '\n';return 1;}
}
