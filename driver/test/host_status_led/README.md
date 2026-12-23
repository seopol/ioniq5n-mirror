# 상태 LED 호스트 검사

실제 status_led.cpp를 사용하고 NeoPixel 출력과 FreeRTOS critical section만 대체한다.
tests/run_integration.py가 이 검사를 함께 빌드·실행한다.

- normal: 빨강→파랑→빨강→파랑→초록, 동일 상태 1000회 호출 시 추가 출력 없음.
- early_ap: 초기화 전 AP 요청을 잃지 않고 초기 빨강 후 초록 표시.
- ap_from_red: 파랑을 거치지 않아도 AP 초록 표시.
- AP 플래그 설정은 직접 LED를 출력하지 않고, 이후 연결 값이 달라져도 초록 유지.
- 중복 begin 호출이 현재 표시를 덮어쓰지 않음.

radio_bridge_test는 실제 RF 게시 상태를 검사하여, 초기 협상은 offline,
완료된 IDLE은 RF 절전 중에도 online, RECOVERY와 운전석 AP 인계 완료는 offline임을 확인한다.
호스트 검사는 실제 RMT 지연·실제 RF 타이밍을 측정하지 않는다.
