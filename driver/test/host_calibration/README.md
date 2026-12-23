# 실측 제어기 PC 검증

`calibration_test.cpp`는 실제 `src/calibration_monitor.cpp`를 포함한다. 시각,
센서 입력, 시리얼 출력, 하드웨어 타이머/FreeRTOS만 호스트 스텁으로 대체한다.

```powershell
g++ -std=c++17 -Itest/host_calibration/stubs -Itest/host_profiles/stubs test/host_calibration/calibration_test.cpp -o .pio/calibration_test.exe
& .pio/calibration_test.exe
```

네 방향의 첫 새 유효 샘플 정지, 허용범위 경계, 샘플 사이 목표 통과,
좌우 독립 정지, STOP 뒤 재송신 금지, STOP 이벤트 시각/전압, 각각 1,500ms 관찰과
독립 최종값 고정, 최대 시험시간 버퍼 용량, 샘플 중복/무효, 센서 오류, ABORT,
제어 타임아웃을 검증한다.
실제 CAN 송신 태스크의 스케줄링, RF 지연, 실제 모터 관성은 이 시험 범위에 포함하지 않는다.
