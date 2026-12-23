// Reuse the production controller's CAN/sensor/motor/NVS host fixture.
#define main existingProfileTests
#include "profiles_test.cpp"
#undef main

namespace {
unsigned cases = 0;
uint8_t switchFor(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? MIRROR_SWITCH_DRIVER_AUTO
                                             : MIRROR_SWITCH_PASSENGER;
}
MirrorPositionSet normalFor(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? p1Normal : p2Normal;
}
MirrorPositionSet reverseFor(MirrorProfileId profile) {
  return profile == MirrorProfileId::Profile1 ? p1Reverse : p2Reverse;
}
void checkStopped(uint32_t frames) {
  CHECK(g_controlState.stage == MirrorControlStage::Idle);
  CHECK(!g_controlState.timerRunning);
  CHECK(!g_controlState.leftFrameEnabled && !g_controlState.rightFrameEnabled);
  CHECK(!g_controlState.automationEnabled);
  CHECK(sensorInput.mode == MirrorSensorMode::Idle);
  CHECK(g_controlState.sentFrameCount == frames);
  CHECK(g_controlState.leftFramesRemaining == 0 && g_controlState.rightFramesRemaining == 0);
}

// Exercise both axes, initial settling, pending correction frames and the final
// post-correction wait separately. Motor positions deliberately require correction.
bool atPhase(int phase, bool &injected) {
  const bool vertical = phase < 4;
  const auto settle = vertical ? MirrorControlStage::VerticalSettle
                               : MirrorControlStage::HorizontalSettle;
  if ((phase % 4) >= 2 && !injected && g_controlState.stage == settle &&
      !g_controlState.correctionMode) {
    if (vertical) { actual.leftVerticalMv += 250; actual.rightVerticalMv -= 250; }
    else { actual.leftHorizontalMv += 250; actual.rightHorizontalMv -= 250; }
    injected = true;
  }
  if (phase == 8) return g_controlState.stage == MirrorControlStage::Complete;
  switch (phase % 4) {
    case 0: return g_controlState.stage == (vertical ? MirrorControlStage::VerticalMove
                                                    : MirrorControlStage::HorizontalMove);
    case 1: return g_controlState.stage == settle && !g_controlState.correctionMode;
    case 2: return g_controlState.stage == settle && g_controlState.correctionMode &&
                   (g_controlState.leftFramesRemaining || g_controlState.rightFramesRemaining);
    default: return g_controlState.stage == settle && g_controlState.correctionMode &&
                    g_controlState.lastCorrectionTxMs != 0 &&
                    !g_controlState.leftFramesRemaining && !g_controlState.rightFramesRemaining;
  }
}
}

int main() {
 try {
  for (auto from : {MirrorProfileId::Profile1, MirrorProfileId::Profile2}) {
    const auto to = from == MirrorProfileId::Profile1 ? MirrorProfileId::Profile2
                                                     : MirrorProfileId::Profile1;
    for (int phase = 0; phase <= 8; ++phase) {
      reset("R profile retarget from every movement/settling/correction/complete phase");
      scenario += " phase=" + std::to_string(phase);
      gear(GEAR_STATE_REVERSE); lever(switchFor(from)); actual = normalFor(from);
      bool switched = false, injected = false;
      uint32_t changedAt = 0;
      run(18000,[&](uint32_t t) {
        if (!switched && t >= 200 && atPhase(phase,injected)) {
          lever(switchFor(to)); switched = true; changedAt = t;
        }
        if (switched && t == changedAt + 20) CHECK(g_activeProfile == to);
      });
      CHECK(switched && g_activeProfile == to);
      CHECK(g_controlState.stage == MirrorControlStage::Complete);
      CHECK(near(actual,reverseFor(to)));checkStoredTargets();noTargetWrites();++cases;
    }

    for (bool returning : {false,true}) {
      for (int phase = 0; phase < 8; ++phase) {
        reset("Normal profile retarget from movement, settling or correction");
        scenario += " return=" + std::to_string(returning) + " phase=" + std::to_string(phase);
        lever(switchFor(from));actual = returning ? normalFor(from) : reverseFor(from);
        if (returning) gear(GEAR_STATE_REVERSE);
        bool switched = false, injected = false;
        uint32_t changedAt = 0;
        run(21000,[&](uint32_t t) {
          if (returning && t == 6000) gear(GEAR_STATE_DRIVE);
          if (!switched && t > (returning ? 6000U : 0U) && atPhase(phase,injected)) {
            lever(switchFor(to));
            leftStream = false;
            switched = true;
            changedAt = t;
          }
          if (switched && t >= changedAt + 20 && t <= changedAt + 80) {
            CHECK(g_activeProfile == to);
            CHECK(!g_controlState.timerRunning);
            CHECK(!g_controlState.leftFramesRemaining && !g_controlState.rightFramesRemaining);
          }
          if (switched && t == changedAt + 80) leftStream = true;
        });
        CHECK(switched && g_activeProfile == to);
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        CHECK(near(actual,normalFor(to)));checkStoredTargets();noTargetWrites();++cases;
      }
    }

    // Cancellation at every phase of Reverse, NormalReturn and startup NormalMove.
    for (int operation = 0; operation < 3; ++operation) {
      for (int phase = 0; phase < 8; ++phase) {
        reset("manual cancellation of both mirrors holds through repeated input and timeout");
        scenario += " op=" + std::to_string(operation) + " phase=" + std::to_string(phase);
        lever(switchFor(from)); actual = normalFor(from);
        if (operation == 0) gear(GEAR_STATE_REVERSE);
        if (operation == 2) actual = reverseFor(from);
        // Enable learning to verify that a cancelled batch never reaches NVS.
        CHECK(leadStopLearningSaveEnabledSetting(true));
        bool cancelled = false, injected = false;
        uint32_t stoppedAt = 0, stoppedFrames = 0;
        run(24000,[&](uint32_t t) {
          if (operation == 1 && t == 2000) gear(GEAR_STATE_REVERSE);
          if (operation == 1 && t == 7000) gear(GEAR_STATE_DRIVE);
          if (!cancelled && (operation != 1 || t > 7000) && t >= 200 && atPhase(phase,injected)) {
            manual(MirrorMoveCommand::LeftMirrorUp); cancelled = true; stoppedAt = t;
          }
          if (cancelled && t == stoppedAt + 20) {
            stoppedFrames = g_controlState.sentFrameCount;
            checkStopped(stoppedFrames);
          }
          if (cancelled && t > stoppedAt + 20) {
            checkStopped(stoppedFrames);
            // Repeated lever frames are not actions; held buttons must not start learning.
            if (t % 200 == 0) lever(switchFor(from));
            if (t % 200 == 40) manual(MirrorMoveCommand::RightMirrorDown);
          }
        });
        CHECK(cancelled);checkStopped(stoppedFrames);checkStoredTargets();noTargetWrites();
        CHECK(FakeNvs::data.count("mirrorLead") == 0);++cases;
      }
    }

    for (bool inReverse : {false,true}) {
      for (int action = 0; action < 3; ++action) {
        reset("user stop resumes on opposite gear, another profile, or center and same profile");
        lever(switchFor(from));actual = inReverse ? normalFor(from) : reverseFor(from);
        gear(inReverse ? GEAR_STATE_REVERSE : GEAR_STATE_DRIVE);
        uint32_t stoppedFrames = 0;
        run(18000,[&](uint32_t t) {
          if (t == 400) manual(MirrorMoveCommand::RightMirrorUp);
          if (t == 420) { stoppedFrames = g_controlState.sentFrameCount;checkStopped(stoppedFrames); }
          if (t == 1000) { checkStopped(stoppedFrames);gear(0xFF); }
          if (t == 1200) gear(inReverse ? GEAR_STATE_REVERSE : GEAR_STATE_PARK);
          if (t == 1800) checkStopped(stoppedFrames); // P/D/N and unknown recovery are no action.
          if (t == 2000) {
            if (action == 0) gear(inReverse ? GEAR_STATE_NEUTRAL : GEAR_STATE_REVERSE);
            else if (action == 1) lever(switchFor(to));
            else lever(MIRROR_SWITCH_NEUTRAL);
          }
          if (action == 2 && t == 2040) { checkStopped(stoppedFrames);lever(switchFor(from)); }
        });
        const auto expectedProfile = action == 1 ? to : from;
        CHECK(g_activeProfile == expectedProfile);
        CHECK(near(actual,(action == 0 ? !inReverse : inReverse)
                          ? reverseFor(expectedProfile) : normalFor(expectedProfile)));
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        checkStoredTargets();noTargetWrites();++cases;
      }
    }

    reset("completed R manual adjustment pins its profile before subsequent lever selection");
    lever(switchFor(from));actual = normalFor(from);gear(GEAR_STATE_REVERSE);
    MirrorPositionSet adjusted{};
    run(18000,[&](uint32_t t) {
      if (t == 5000) {
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        actual.rightVerticalMv += 15;adjusted = actual;
        manual(MirrorMoveCommand::RightMirrorUp);
      }
      if (t == 5040) lever(switchFor(to));
      if (t == 7000) { CHECK(g_activeProfile == from);CHECK(equal(actual,adjusted));gear(GEAR_STATE_DRIVE); }
    });
    CHECK(g_activeProfile == from && near(actual,normalFor(from)));
    CHECK(equal(g_profileMemories[static_cast<unsigned>(from)].reverse,adjusted));++cases;
  }

  reset("R center starts a Normal return and a subsequent P2 selection lowers to P2");
  gear(GEAR_STATE_REVERSE);
  run(20000,[](uint32_t t) {
    if (t == 400) lever(MIRROR_SWITCH_NEUTRAL);
    if (t == 520) CHECK(g_controlState.requestedPose == MirrorRequestedPose::Up);
    if (t == 1000) lever(MIRROR_SWITCH_PASSENGER);
    if (t == 1020) CHECK(g_activeProfile == MirrorProfileId::Profile2);
    if (t == 12000) { CHECK(near(actual,p2Reverse));gear(GEAR_STATE_DRIVE); }
  });
  CHECK(g_activeProfile == MirrorProfileId::Profile2 && near(actual,p2Normal));noTargetWrites();++cases;

  for (auto from : {MirrorProfileId::Profile1, MirrorProfileId::Profile2}) {
    const auto other = from == MirrorProfileId::Profile1 ? MirrorProfileId::Profile2
                                                         : MirrorProfileId::Profile1;
    for (bool completed : {false,true}) {
      for (auto next : {MirrorProfileId::None, from, other}) {
        reset("R neutral restores the last profile and accepts the next actual lever action");
        gear(GEAR_STATE_REVERSE);lever(switchFor(from));actual=normalFor(from);
        const uint32_t neutralAt=completed ? 6000 : 1200;
        bool restoring=false;
        run(20000,[&](uint32_t t) {
          if (t == neutralAt) {
            if (completed) CHECK(g_controlState.stage == MirrorControlStage::Complete);
            lever(MIRROR_SWITCH_NEUTRAL);
          }
          if (t > neutralAt && g_controlState.requestedPose == MirrorRequestedPose::Up) {
            if (!restoring && next != MirrorProfileId::None) lever(switchFor(next));
            restoring=true;
          }
          if (next == MirrorProfileId::None && t == 14000) {
            CHECK(near(actual,p1Normal));
            CHECK(!g_controlState.automationEnabled && !g_controlState.timerRunning);
            CHECK(sensorInput.mode == MirrorSensorMode::Idle);
            gear(GEAR_STATE_DRIVE);
          }
        });
        CHECK(restoring);
        CHECK(g_activeProfile == (next == MirrorProfileId::None ? from : next));
        CHECK(near(actual,next == MirrorProfileId::None ? p1Normal : reverseFor(next)));
        CHECK(g_controlState.automationEnabled == (next != MirrorProfileId::None));
        checkStoredTargets();noTargetWrites();++cases;
      }
    }
  }

  reset("R center uses P1 Normal after a quick P1-center-P2 switch");
  gear(GEAR_STATE_REVERSE);
  run(18000,[](uint32_t t) {
    if (t==1200) lever(MIRROR_SWITCH_NEUTRAL);
    if (t==1220) lever(MIRROR_SWITCH_PASSENGER);
    if (t==1600) {
      CHECK(g_activeProfile==MirrorProfileId::Profile2);
      CHECK(g_controlState.requestedPose==MirrorRequestedPose::Down);
      lever(MIRROR_SWITCH_NEUTRAL);
    }
  });
  CHECK(g_activeProfile==MirrorProfileId::Profile2 && near(actual,p1Normal));
  CHECK(!g_controlState.automationEnabled && sensorInput.mode==MirrorSensorMode::Idle);
  checkStoredTargets();noTargetWrites();++cases;

  reset("R neutral with no Normal target stops the descent");
  FakeNvs::data["mirrorPos"].erase("normal");
  gear(GEAR_STATE_REVERSE);
  uint32_t stoppedAtCenter=0;
  run(10000,[&](uint32_t t) {
    if (t==1200) lever(MIRROR_SWITCH_NEUTRAL);
    if (t==1220) stoppedAtCenter=g_controlState.sentFrameCount;
  });
  CHECK(g_controlState.sentFrameCount==stoppedAtCenter && !g_controlState.timerRunning);
  CHECK(!g_controlState.automationEnabled && sensorInput.mode==MirrorSensorMode::Idle);
  noTargetWrites();++cases;

  reset("selecting a missing Reverse target stops the old profile without inventing a target");
  FakeNvs::data["mirrorPos2"].erase("reverse");gear(GEAR_STATE_REVERSE);
  uint32_t missingFrames = 0;
  run(6000,[&](uint32_t t) {
    if (t == 400) lever(MIRROR_SWITCH_PASSENGER);
    if (t == 420) missingFrames = g_controlState.sentFrameCount;
  });
  CHECK(g_activeProfile == MirrorProfileId::Profile2 && !positionMemory().reverseValid);
  CHECK(!g_controlState.timerRunning && g_controlState.sentFrameCount == missingFrames);
  noTargetWrites();++cases;

  reset("user stop cannot be released by R timeout or delayed same-gear recovery");
  gear(GEAR_STATE_REVERSE);uint32_t stoppedFrames = 0;
  run(16000,[&](uint32_t t) {
    if (t == 400) manual(MirrorMoveCommand::LeftMirrorDown);
    if (t == 420) { stoppedFrames = g_controlState.sentFrameCount;refreshGear = false; }
    if (t > 420) checkStopped(stoppedFrames);
    if (t == 9000) { refreshGear = true;gear(GEAR_STATE_REVERSE); }
  });
  noTargetWrites();++cases;

  reset("rearming after a user stop still waits for a new Active ACK");
  gear(GEAR_STATE_REVERSE);
  run(5000,[](uint32_t t) {
    if (t == 400) manual(MirrorMoveCommand::LeftMirrorDown);
    if (t == 1000) { acceptActive = false;lever(MIRROR_SWITCH_PASSENGER); }
    if (t == 1040) CHECK(!g_controlState.timerRunning);
  });
  CHECK(g_controlState.stage == MirrorControlStage::Fault);
  CHECK(sensorInput.mode == MirrorSensorMode::Idle);noTargetWrites();++cases;

  reset("R user stop retains its Normal return even after selecting center");
  gear(GEAR_STATE_REVERSE);
  run(10000,[](uint32_t t) {
    if (t == 400) manual(MirrorMoveCommand::LeftMirrorUp);
    if (t == 1000) lever(MIRROR_SWITCH_NEUTRAL);
    if (t == 2000) { CHECK(sensorInput.mode == MirrorSensorMode::Idle);gear(GEAR_STATE_DRIVE); }
  });
  CHECK(near(actual,p1Normal));CHECK(!g_controlState.automationEnabled);noTargetWrites();++cases;

  reset("manual cancellation during Active preparation prevents a delayed motor start");
  gear(GEAR_STATE_REVERSE);acceptActive = false;
  run(5000,[](uint32_t t) {
    if (t == 200) manual(MirrorMoveCommand::LeftMirrorUp);
    if (t == 1000) { acceptActive = true;rightStream = false; }
    if (t == 2000) rightStream = true;
    if (t >= 220) checkStopped(0);
  });
  noTargetWrites();++cases;

  for (bool switchInsteadOfStop : {false,true}) {
    reset("incomplete movement discards already observed lead-stop learning");
    CHECK(leadStopLearningSaveEnabledSetting(true));gear(GEAR_STATE_REVERSE);
    bool injected = false, acted = false;
    run(18000,[&](uint32_t t) {
      if (!injected && g_controlState.stage == MirrorControlStage::VerticalSettle &&
          !g_controlState.correctionMode) {
        actual.leftVerticalMv -= 600;injected = true;
      }
      if (injected && !acted && g_controlState.stage == MirrorControlStage::HorizontalMove) {
        if (switchInsteadOfStop) lever(MIRROR_SWITCH_PASSENGER);
        else manual(MirrorMoveCommand::LeftMirrorUp);
        acted = true;
      }
      if (!switchInsteadOfStop && acted && t > 10000) CHECK(sensorInput.mode == MirrorSensorMode::Idle);
    });
    CHECK(injected && acted);CHECK(FakeNvs::data.count("mirrorLead") == 0);
    if (switchInsteadOfStop) CHECK(near(actual,p2Reverse));
    noTargetWrites();++cases;
  }

  for (bool expireOldMove : {false,true}) {
    reset("fresh R profile action replaces a gear-interrupted or recovering movement");
    gear(GEAR_STATE_REVERSE);
    const uint32_t recoverAt = expireOldMove ? 14000 : 1200;
    run(recoverAt+16000,[&](uint32_t t) {
      if (t == 400) gear(0xFF);
      if (t == recoverAt) gear(GEAR_STATE_REVERSE);
      const uint32_t selectAt = recoverAt + (expireOldMove ? 100 : 0);
      if (t == selectAt) lever(MIRROR_SWITCH_PASSENGER);
      if (t == selectAt+20) CHECK(g_activeProfile == MirrorProfileId::Profile2);
    });
    CHECK(near(actual,p2Reverse));noTargetWrites();++cases;
  }

  std::cout << "PASS R profile/actions: " << cases << " scenarios\n";
  return 0;
 } catch (const std::exception &e) { std::cerr << e.what() << '\n';return 1; }
}
