#pragma once

// setup() 맨 앞에서 호출합니다. 전원 유지와 LIN 감시를 시작하며,
// 감시 태스크까지 준비되지 않으면 false를 반환합니다.
bool linPowerBegin();

// 초기화 실패 후 재부팅하기 전에 호출합니다. LIN 감시가 준비되어 있으면
// 무활동 차단을 확인할 시간을 주고, 준비되지 않았으면 즉시 반환합니다.
void linPowerWaitBeforeRestart();
