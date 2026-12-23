// Run the real control and storage paths with simulated CAN, sensors and NVS.
#define main existingProfileTests
#define PROFILE_TEST_PRECISE_SLOTS
#include "profiles_test.cpp"
#undef main

int main() {
 try {
  unsigned cases = 0;
  // Change profiles while driving, force a TX timeout and adjust both mirrors.
  for (bool p2 : {false, true}) {
    for (unsigned parkAt : {16000u, 21000u}) {
      reset("emergency adjustment after profile switch must not overwrite Normal");
      if (!p2) { lever(MIRROR_SWITCH_PASSENGER); actual = p2Normal; }
      run(23000, [&](uint32_t t) {
        if (t == 1000) {
          failTransmit = true;
          lever(p2 ? MIRROR_SWITCH_PASSENGER : MIRROR_SWITCH_DRIVER_AUTO);
        }
        if (t == 14000) {
          CHECK(g_controlState.stage == MirrorControlStage::Fault);
          failTransmit = false;
          actual.leftVerticalMv += 100;
          manual(MirrorMoveCommand::LeftMirrorUp);
        }
        if (t == 14200) lever(p2 ? MIRROR_SWITCH_DRIVER_AUTO : MIRROR_SWITCH_PASSENGER);
        if (t == 14400) {
          actual.rightHorizontalMv += 100;
          manual(MirrorMoveCommand::RightMirrorLeft);
        }
        if (t == parkAt) gear(GEAR_STATE_PARK);
      });
      checkStoredTargets();
      noTargetWrites();
      ++cases;
    }
    for (bool earlyExit : {false, true}) {
      reset("emergency adjustment in Reverse must not save on timer or gear exit");
      if (p2) { lever(MIRROR_SWITCH_PASSENGER); actual = p2Normal; }
      gear(GEAR_STATE_REVERSE);
      failTransmit = true;
      run(30000, [&](uint32_t t) {
        if (t == 14000) {
          CHECK(g_controlState.stage == MirrorControlStage::Fault);
          failTransmit = false;
          actual.leftVerticalMv += 100;
          manual(MirrorMoveCommand::LeftMirrorUp);
        }
        if (t == (earlyExit ? 14500u : 21000u)) gear(GEAR_STATE_DRIVE);
      });
      checkStoredTargets();
      noTargetWrites();
      CHECK(near(actual, p2 ? p2Normal : p1Normal));
      ++cases;
    }
  }

  for (bool reverse : {false, true}) {
    reset("only a fresh edit after successful automatic movement can save");
    failTransmit = true;
    if (reverse) actual = p1Reverse;
    else gear(GEAR_STATE_REVERSE);
    MirrorPositionSet edited{};
    run(30000, [&](uint32_t t) {
      if (t == 14000) {
        CHECK(g_controlState.stage == MirrorControlStage::Fault);
        failTransmit = false;
        actual.leftVerticalMv += 100;
        manual(MirrorMoveCommand::LeftMirrorUp);
      }
      if (t == 15000) gear(reverse ? GEAR_STATE_REVERSE : GEAR_STATE_DRIVE);
      if (t == 23000) {
        noTargetWrites();
        checkStoredTargets();
        CHECK(g_controlState.sentFrameCount > 0);
        CHECK(near(actual, reverse ? p1Reverse : p1Normal));
        actual.leftVerticalMv += 100;
        edited = actual;
        manual(MirrorMoveCommand::LeftMirrorUp);
      }
    });
    CHECK(equal(reverse ? positionMemory().reverse : positionMemory().normal, edited));
    const char *key = reverse ? "mirrorPos:reverse" : "mirrorPos:normal";
    CHECK(std::count(FakeNvs::writes.begin(), FakeNvs::writes.end(), key) == 1);
    ++cases;
  }

  for (bool stall : {false, true}) {
    reset("no-frame completion or a travel limit cannot release the fault guard");
    actual = p1Reverse;
    failTransmit = true;
    run(31000, [&](uint32_t t) {
      if (t == 14000) {
        CHECK(g_controlState.stage == MirrorControlStage::Fault);
        failTransmit = false;
        if (stall) { actual = p1Normal; moveMotors = false; }
        gear(GEAR_STATE_REVERSE);
      }
      if (t == 23000) {
        CHECK(g_controlState.stage == MirrorControlStage::Complete);
        CHECK((g_controlState.sentFrameCount > 0) == stall);
        actual.leftVerticalMv += 100;
        manual(MirrorMoveCommand::LeftMirrorUp);
      }
    });
    checkStoredTargets();
    noTargetWrites();
    ++cases;
  }
  for(bool reverse : {false,true}) {
    reset("user stop remains separate from manual target editing");
    gear(reverse?GEAR_STATE_REVERSE:GEAR_STATE_DRIVE);
    actual=reverse?p1Normal:p1Reverse;
    run(14000,[](uint32_t t) {
      if(t==500 || t==1500 || t==2500) {
        actual.leftVerticalMv+=10;manual(MirrorMoveCommand::LeftMirrorUp);
      }
    });
    noTargetWrites();++cases;
  }
  for(bool reverse : {false,true}) {
    reset("failed move cannot save with a missing sensor");
    gear(reverse?GEAR_STATE_REVERSE:GEAR_STATE_DRIVE);
    actual=reverse?p1Normal:p1Reverse;failTransmit=true;
    run(31000,[](uint32_t t){
      if(t==14000) {leftStream=false;failTransmit=false;manual(MirrorMoveCommand::LeftMirrorUp);}
    });
    noTargetWrites();CHECK(g_controlState.stage==MirrorControlStage::Fault);++cases;
  }
  for(bool center : {false,true}) {
    reset("failed move cannot start manual editing at center or with expired gear");
    actual=p1Reverse;failTransmit=true;
    run(23000,[&](uint32_t t) {
      if(t==14000) {
        CHECK(g_controlState.stage==MirrorControlStage::Fault);
        if(center) lever(MIRROR_SWITCH_NEUTRAL);
        else {
          refreshGear=false;
          canInput.gearLastMs=clockMs-REVERSE_GEAR_STALE_TIMEOUT_MS-1;
        }
        manual(MirrorMoveCommand::LeftMirrorUp);
      }
    });
    noTargetWrites();++cases;
  }
  for (bool reverse : {false, true}) {
    for (bool fault : {false, true}) {
      reset("clean first setup is allowed, failed Active preparation protects empty targets");
      FakeNvs::data.clear();
      if (reverse) gear(GEAR_STATE_REVERSE);
      if (fault) { acceptActive = false; rightStream = false; }
      run(16000, [&](uint32_t t) {
        if (fault && t == 1500) {
          CHECK(g_controlState.stage == MirrorControlStage::Fault);
          manual(MirrorMoveCommand::LeftMirrorUp);
        }
        if (t == 3000) { acceptActive = true; rightStream = true; }
        if (t == 8000) {
          actual.leftVerticalMv += 100;
          manual(MirrorMoveCommand::LeftMirrorUp);
        }
      });
      if (fault) noTargetWrites();
      CHECK((reverse ? positionMemory().reverseValid : positionMemory().normalValid) == !fault);
      ++cases;
    }
  }
  std::cout << "PASS profile protection: " << cases << " scenarios\n";
 } catch (const std::exception &e) { std::cerr << e.what() << "\n"; return 1; }
}
