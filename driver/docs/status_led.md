# 운전석 보드 상태 LED

[프로젝트 홈](../../README.md) · [운전석 제어기](../README.md) · [자동 캘리브레이션](auto_tune.md) · [웹 설정](web_tuning.md) · [AP 진입](ap_entry_reservation.md)

제작 및 시운전 과정에서 부팅, 무선 통신 연결, AP 모드 진입 여부를 쉽게 확인할 수 있도록 ESP32-S3 ZERO 보드의 **내장 RGB LED(NeoPixel)**를 상태 표시등으로 사용합니다. 별도의 LED나 추가 배선은 필요하지 않습니다.

| 색 | 의미 |
| :---: | --- |
| 빨강 | 초기 부팅, 정상 세션 미확인, 통신 복구/두절 |
| 파랑 | 보조석과 정상 IDLE/ACTIVE 세션이 확인된 상태 |
| 초록 | 운전석 일반 AP 또는 복구 AP가 시작된 상태. 재부팅까지 최우선 유지 |

`setup()` 시작에서 빨강을 표시한다. 이후 `main.cpp::loop()`가 100ms마다
`masterRadioIsOnline()`의 게시된 상태를 읽어 `statusLedService()`에 전달한다.
이전 색과 같으면 NeoPixel 설정/출력 함수를 호출하지 않는다.

RF 태스크는 기존 상태 게시 시 연결 여부 boolean만 계산한다. 정상 IDLE의
500ms 절전 구간에서는 파랑을 유지하며 RF acquire/release마다 색을 바꾸지 않는다.
통신 두절 표시는 RF 태스크의 기존 RECOVERY 판정에 따르며 새 timeout을 추가하지 않는다.
센서 전압 유효 여부와 통신 연결 상태는 별개다.

AP 태스크의 `statusLedShowApMode()`는 mutex로 보호된 AP 플래그만 설정한다.
NeoPixel 출력은 초기화와 loop 단일 경로에서만 수행한다. 통신 콜백/타이머 ISR/
RF·CAN 태스크에서는 LED를 출력하지 않는다. AP 전환 후 초록 표시는 정상 스케줄링에서
최대 약 한 loop 주기 지연될 수 있다.

호스트 검사는 연결/두절/재연결, 반복 호출 시 출력 생략, AP 우선순위 및 초기화 순서를
확인한다. 실제 RMT 출력 시간과 RF 지터 영향은 실보드 측정 대상이다.
