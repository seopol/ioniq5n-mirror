# 선행 정지 학습 PC 검증

실제 `src/control/lead_stop_learning.cpp`를 실행하며 Preferences/NVS만 모의한다.

```powershell
g++ -std=c++17 -Wall -Wextra -Itest/host_profiles/stubs test/host_learning/learning_test.cpp -o .pio/learning_test.exe
& .pio/learning_test.exe
```

Zig에서는 `g++` 대신 `zig c++`를 사용한다.

연속 횟수의 재부팅 간 보존, 8개 항목 격리, 500mV 초과 경계, 3회/10mV 누적,
반대 결과 첫 1회, 정상 범위 초기화, 동일 상태 무기록, 중단된 batch 폐기,
데이터/설정 저장 실패, 재부팅 후 설정 적용, OFF에서 학습 NVS 무접근,
OFF/ON 사이 데이터 보존 및 레코드 형식 오류를 검사한다.

제어기와 실제 슬롯 송신 경로의 회귀/학습 연동 시험은
`test/host_profiles/profiles_test.cpp`에서 수행한다.

실물 AP 웹화면, RF 통신, 모터 및 실제 플래시 전원 차단은 검증 범위 밖이다.
