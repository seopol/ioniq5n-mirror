#pragma once
#include <stdint.h>
// Hardware adapters for tests that exercise the consolidated implementation
// without running its trial engine. The engine test provides its own adapters.
int64_t autoClockUs=1000000;
bool autoBusOk=true;
inline float temperatureRead(){return 25;}
#include "../../src/storage/mirror_tuning.cpp"
#include "../../src/storage/mirror_position_storage.cpp"
#include "../../src/calibration/auto_tune.cpp"
bool mirrorSensorsSetMode(MirrorSensorMode){return true;}
bool mirrorAutoTuneTxPending(){return false;}
void mirrorAutoTuneStop(){}
void mirrorAutoTuneDrive(MirrorMoveCommand,uint8_t){}
void mirrorAutoTuneDrivePair(MirrorMoveCommand,MirrorMoveCommand,uint8_t,uint8_t,bool){}
