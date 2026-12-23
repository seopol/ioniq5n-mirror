// Production controller/storage/learning with deterministic hardware-only mocks.
#define main existingProfileTests
#include "profiles_test.cpp"
#undef main

namespace {
unsigned cases = 0;
uint8_t profileSwitch(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? MIRROR_SWITCH_DRIVER_AUTO : MIRROR_SWITCH_PASSENGER;
}
MirrorPositionSet normalPosition(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? p1Normal : p2Normal;
}
MirrorPositionSet reversePosition(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? p1Reverse : p2Reverse;
}
void stoppedInIdle(uint32_t frames) {
  CHECK(sensorInput.mode == MirrorSensorMode::Idle);
  CHECK(!g_controlState.timerRunning);
  CHECK(!g_controlState.leftFrameEnabled && !g_controlState.rightFrameEnabled);
  CHECK(g_controlState.sentFrameCount == frames);
}
bool atMovementPhase(int phase, bool &injected) {
  const bool vertical = phase < 4;
  const auto settle = vertical ? MirrorControlStage::VerticalSettle : MirrorControlStage::HorizontalSettle;
  if (phase % 4 >= 2 && !injected && g_controlState.stage == settle && !g_controlState.correctionMode) {
    if (vertical) { actual.leftVerticalMv += 250;actual.rightVerticalMv -= 250; }
    else { actual.leftHorizontalMv += 250;actual.rightHorizontalMv -= 250; }
    injected = true;
  }
  switch (phase % 4) {
    case 0: return g_controlState.stage == (vertical ? MirrorControlStage::VerticalMove : MirrorControlStage::HorizontalMove);
    case 1: return g_controlState.stage == settle && !g_controlState.correctionMode;
    case 2: return g_controlState.stage == settle && g_controlState.correctionMode &&
                   (g_controlState.leftFramesRemaining || g_controlState.rightFramesRemaining);
    default: return g_controlState.stage == settle && g_controlState.correctionMode &&
                    g_controlState.lastCorrectionTxMs && !g_controlState.leftFramesRemaining &&
                    !g_controlState.rightFramesRemaining;
  }
}
}

int main() {
 try {
  for (auto profile : {MirrorProfileId::Profile1,MirrorProfileId::Profile2}) {
    // Long undefined periods in every movement/settle/correction phase, followed
    // by a fresh handshake. The original 12s budget can expire while RF is Idle.
    for (int operation = 0;operation < 3;++operation) {
      for (int phase = 0;phase < 8;++phase) {
        reset("unknown gear requests Idle throughout movement and fresh recovery");
        scenario += " op="+std::to_string(operation)+" phase="+std::to_string(phase);
        lever(profileSwitch(profile));actual = normalPosition(profile);
        if (operation == 0) gear(GEAR_STATE_REVERSE);
        if (operation == 2) actual = reversePosition(profile);
        bool suspended = false,injected = false;
        uint32_t suspendAt = 0,frames = 0,idleSequence = 0;
        run(85000,[&](uint32_t t) {
          if (operation == 1 && t == 2000) gear(GEAR_STATE_REVERSE);
          if (operation == 1 && t == 7000) gear(GEAR_STATE_DRIVE);
          if (!suspended && t >= 200 && (operation != 1 || t > 7000) && atMovementPhase(phase,injected)) {
            suspended = true;suspendAt = t;frames = g_controlState.sentFrameCount;gear(0xFF);
          }
          if (!suspended) return;
          if (t == suspendAt+20) { stoppedInIdle(frames);idleSequence = sensorInput.rightCommandSequence; }
          if (t > suspendAt+20 && t <= suspendAt+60000) {
            stoppedInIdle(frames);CHECK(g_activeProfile == profile);
            CHECK(sensorInput.rightCommandSequence == idleSequence); // No repeated mode requests.
          }
          if (t == suspendAt+60000) {
            acceptActive = false;leftStream = false;
            gear(operation == 0 ? GEAR_STATE_REVERSE : GEAR_STATE_DRIVE);
          }
          if (t > suspendAt+60000 && t <= suspendAt+60500) {
            CHECK(!g_controlState.timerRunning && g_controlState.sentFrameCount == frames);
          }
          if (t == suspendAt+60300) acceptActive = true;
          if (t == suspendAt+60500) leftStream = true;
        });
        CHECK(suspended && near(actual,operation == 0 ? reversePosition(profile) : normalPosition(profile)));
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        CHECK(sensorInput.mode == MirrorSensorMode::Idle);
        noTargetWrites();++cases;
      }
    }

    for (bool missingReverse : {false,true}) {
      reset("R complete or empty Reverse waits in Idle for 60s of undefined gear");
      lever(profileSwitch(profile));actual = normalPosition(profile);gear(GEAR_STATE_REVERSE);
      if (missingReverse) FakeNvs::data[profile == MirrorProfileId::Profile1 ? "mirrorPos" : "mirrorPos2"].erase("reverse");
      uint32_t frames = 0;
      MirrorPositionSet heldPosition{};
      run(85000,[&](uint32_t t) {
        if (t == 5000) {
          actual.leftVerticalMv += 17;heldPosition = actual;
          frames = g_controlState.sentFrameCount;gear(0xFF);
        }
        if (t >= 5020 && t <= 65000) stoppedInIdle(frames);
        if (t == 65000) gear(GEAR_STATE_REVERSE);
        if (t >= 65000) CHECK(g_controlState.sentFrameCount == frames);
      });
      CHECK(equal(actual,heldPosition));CHECK(sensorInput.mode == MirrorSensorMode::Idle);
      CHECK(g_controlState.stage != MirrorControlStage::Fault);noTargetWrites();++cases;
    }

    for (bool missingReverse : {false,true}) {
      reset("undefined gear during R preparation cannot keep Active or consume pending start");
      lever(profileSwitch(profile));actual = normalPosition(profile);gear(GEAR_STATE_REVERSE);
      if (missingReverse) FakeNvs::data[profile == MirrorProfileId::Profile1 ? "mirrorPos" : "mirrorPos2"].erase("reverse");
      run(85000,[&](uint32_t t) {
        if (t == 20) gear(0xFF);
        if (t >= 40 && t <= 65000) stoppedInIdle(0);
        if (t == 65000) gear(GEAR_STATE_REVERSE);
      });
      CHECK(sensorInput.mode == MirrorSensorMode::Idle);
      CHECK(missingReverse ? g_controlState.sentFrameCount == 0 : near(actual,reversePosition(profile)));
      CHECK(g_controlState.stage != MirrorControlStage::Fault);noTargetWrites();++cases;
    }

    for (bool oppositeGear : {false,true}) {
      reset("completed R sensor resume never repeats descent but opposite gear returns Normal");
      lever(profileSwitch(profile));actual = normalPosition(profile);gear(GEAR_STATE_REVERSE);
      uint32_t frames = 0;
      run(18000,[&](uint32_t t) {
        if (t == 5000) {frames = g_controlState.sentFrameCount;gear(0xFF);}
        if (t >= 5020 && t <= 6000) stoppedInIdle(frames);
        if (t == 6000) gear(oppositeGear ? GEAR_STATE_NEUTRAL : GEAR_STATE_REVERSE);
        if (!oppositeGear && t >= 6000) CHECK(g_controlState.sentFrameCount == frames);
      });
      CHECK(near(actual,oppositeGear ? normalPosition(profile) : reversePosition(profile)));
      noTargetWrites();++cases;
    }
  }

  reset("short interruption recalculates movement direction after position changed while Idle");
  gear(GEAR_STATE_REVERSE);
  run(12000,[](uint32_t t) {
    if (t == 400) gear(0xFF);
    if (t == 600) actual.leftVerticalMv = p1Reverse.leftVerticalMv-300;
    if (t == 1000) gear(GEAR_STATE_REVERSE);
  });
  CHECK(near(actual,p1Reverse));noTargetWrites();++cases;

  reset("user cancellation is not released by undefined then same valid gear");
  gear(GEAR_STATE_REVERSE);uint32_t frames = 0;
  run(60000,[&](uint32_t t) {
    if (t == 400) manual(MirrorMoveCommand::LeftMirrorUp);
    if (t == 420) frames = g_controlState.sentFrameCount;
    if (t == 1000) gear(0xFF);
    if (t == 2000) gear(GEAR_STATE_REVERSE);
    if (t >= 420) stoppedInIdle(frames);
  });
  noTargetWrites();++cases;

  reset("undefined gear in Normal Idle never starts movement or delayed manual save");
  run(20000,[](uint32_t t) {
    if (t == 2000) gear(0xFF);
    if (t == 3000) manual(MirrorMoveCommand::LeftMirrorUp);
    if (t == 6000) gear(GEAR_STATE_DRIVE);
    if (t > 2000) stoppedInIdle(0);
  });
  noTargetWrites();++cases;

  reset("unknown during Normal manual adjustment cancels save");
  run(18000,[](uint32_t t) {
    if (t == 2000) {actual.leftVerticalMv += 20;manual(MirrorMoveCommand::LeftMirrorUp);}
    if (t == 2500) gear(0xFF);
    if (t == 8000) gear(GEAR_STATE_DRIVE);
  });
  checkStoredTargets();noTargetWrites();++cases;

  reset("unknown during R manual adjustment prevents uncertain saving and keeps profile owner");
  gear(GEAR_STATE_REVERSE);
  run(20000,[](uint32_t t) {
    if (t == 5000) {actual.rightVerticalMv += 20;manual(MirrorMoveCommand::RightMirrorUp);}
    if (t == 5040) lever(MIRROR_SWITCH_PASSENGER);
    if (t == 5200) gear(0xFF);
    if (t == 8000) gear(GEAR_STATE_REVERSE);
    if (t == 12000) {CHECK(g_activeProfile == MirrorProfileId::Profile1);gear(GEAR_STATE_DRIVE);}
  });
  CHECK(g_activeProfile == MirrorProfileId::Profile1 && near(actual,p1Normal));noTargetWrites();++cases;

  reset("stale recognized gear cannot wake sensors after an unknown gear");
  gear(GEAR_STATE_REVERSE);frames = 0;
  run(14000,[&](uint32_t t) {
    if (t == 5000) {frames = g_controlState.sentFrameCount;gear(0xFF);}
    if (t == 6000) {refreshGear = false;canInput.gearState = GEAR_STATE_REVERSE;canInput.gearLastMs = clockMs-6000;}
    if (t >= 5020 && t <= 10000) stoppedInIdle(frames);
    if (t == 10000) {refreshGear = true;gear(GEAR_STATE_REVERSE);}
  });
  CHECK(g_controlState.sentFrameCount == frames && sensorInput.mode == MirrorSensorMode::Idle);
  noTargetWrites();++cases;

  reset("return after completed R still faults to Idle when new Active ACK fails");
  gear(GEAR_STATE_REVERSE);
  run(12000,[](uint32_t t) {
    if (t == 5000) gear(0xFF);
    if (t == 6000) {acceptActive = false;gear(GEAR_STATE_DRIVE);}
  });
  CHECK(g_controlState.stage == MirrorControlStage::Fault && sensorInput.mode == MirrorSensorMode::Idle);
  noTargetWrites();++cases;

  reset("unknown gear takes priority over an expiring Active preparation ACK");
  gear(GEAR_STATE_REVERSE);acceptActive = false;
  run(10000,[](uint32_t t) {
    if (t == 1000) gear(0xFF);
    if (t >= 1020 && t <= 3000) stoppedInIdle(0);
    if (t == 3000) {acceptActive = true;gear(GEAR_STATE_REVERSE);}
  });
  CHECK(near(actual,p1Reverse) && g_controlState.stage == MirrorControlStage::Complete);
  noTargetWrites();++cases;

  std::cout << "PASS undefined-gear Idle lifecycle: " << cases << " scenarios\n";
  return 0;
 } catch (const std::exception &e) {std::cerr << e.what() << '\n';return 1;}
}
