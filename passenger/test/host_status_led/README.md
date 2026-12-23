# 상태 LED 호스트 검사

실제 status_led.cpp를 사용하고 NeoPixel 출력과 FreeRTOS critical section만 대체한다.
tests/run_radio_pair.py가 이 검사를 함께 빌드·실행한다.

- normal: 빨강→파랑→빨강→파랑→초록, 동일 상태 1000회 호출 시 추가 출력 없음.
- early_ap: 초기화 전 AP 요청을 잃지 않고 초기 빨강 후 초록 표시.
- ap_from_red: 파랑을 거치지 않아도 AP 초록 표시.
- AP 플래그 설정은 직접 LED를 출력하지 않고, 이후 연결 값이 달라져도 초록 유지.
- 중복 begin 호출이 현재 표시를 덮어쓰지 않음.

radio_pair_test의 led_session 사례는 실제 RF 게시 상태를 검사한다. 최초 CommitAck
송신 완료 전에는 offline, 완료된 IDLE은 RF 절전과 다음 정상 교환 중에도 online이며,
RECOVERY와 보조석 AP는 offline이다. 단절과 재연결 후 상태 복귀도 확인한다.
호스트 검사는 실제 RMT 지연·실제 RF 타이밍을 측정하지 않는다.
