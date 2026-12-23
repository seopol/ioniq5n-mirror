# 변경 이력 · Changelog

[한국어](#ko) · [English](#en)

<a id="ko"></a>

## v1.0.0 — 최초 공개 버전

- **미러 위치 제어** — P1과 P2에 각각 평상시와 후진 위치를 저장합니다. 운전석 ESP32-S3가 양쪽 위치센서 값을 읽고 순정 미러 모듈에 CAN 명령을 교대로 보냅니다.
- **자동 설정과 보정** — 자동 캘리브레이션과 방향별 선행 정지 학습을 지원합니다. AP 모드의 웹 화면에서 설정값을 확인하고 조정할 수 있습니다.
- **보조석 모듈** — ESP-NOW로 센서 측정값을 전송하고 도어 스피커 무드등의 LIN 활동에 따라 전원을 관리합니다.
- **제작과 검증** — 한영 설치 안내, 실차 핀맵, 회로도, 시연 영상, 선택 사항인 보조석 센서 수신 도구와 테스트를 포함합니다.

<a id="en"></a>

## v1.0.0 — Initial public release

- **Mirror positioning** — P1 and P2 each store separate driving and reverse positions. The driver-side ESP32-S3 uses feedback from both mirrors and alternates CAN commands to the factory mirror module.
- **Calibration and tuning** — Automatic calibration and adaptive stopping compensate for travel after each command ends. The AP web interface lets users review and adjust tuning values.
- **Passenger-side module** — The module sends sensor readings over ESP-NOW and manages power based on LIN activity from the door speaker ambient lighting.
- **Build and verification** — Includes Korean and English installation guides, vehicle pinouts, schematics, a demonstration video, an optional passenger-side sensor monitor, and tests.
