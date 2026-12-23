#pragma once

// setup() 초기에 내장 RGB LED를 초기화하고 빨간색을 표시한다.
void statusLedBegin();

// AP 태스크에서 초록색 표시를 요청한다. 실제 LED 출력은 loop()가 담당한다.
// AP 상태는 재부팅까지 유지하며 연결 상태보다 우선한다.
void statusLedShowApMode();

// loop()에서만 호출한다. 색이 바뀔 때만 NeoPixel 출력을 수행한다.
// radioOnline은 정상 세션 연결 여부이며 주기적인 RF 절전 여부가 아니다.
void statusLedService(bool radioOnline);
