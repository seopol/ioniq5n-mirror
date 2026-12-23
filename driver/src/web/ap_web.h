#pragma once
#include <Arduino.h>
class WebServer;

// AP 담당 태스크가 실행 상태를 제공하고 이 모듈은 화면 표시와 저장만 담당한다.
void mirrorWebSendRoot(WebServer &server, uint32_t remainingSeconds);
void mirrorWebSendUpdateResult(WebServer &server, bool ok, uint32_t firmwareBytes);
void mirrorWebSendRestart(WebServer &server);
void mirrorWebSaveLearning(WebServer &server);
void mirrorWebRestoreDefaults(WebServer &server);
void mirrorWebResetLearning(WebServer &server);
void mirrorWebResetPositions(WebServer &server);

String mirrorTuningWebForm();
void mirrorTuningWebSave(WebServer &server);
String mirrorLearningCriteriaWebForm(bool saved);
void mirrorLearningCriteriaWebSave(WebServer &server);
String autoTuneWebForm(bool saved, bool showDetails = false);
void mirrorWebSendFaultLog(WebServer &server);
void autoTuneWebSendDetails(WebServer &server);
void autoTuneWebSave(WebServer &server);
