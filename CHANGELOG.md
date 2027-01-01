# 변경 이력 · Changelog

[한국어](#ko) · [English](#en)

<a id="ko"></a>

## 2027-01-01 — 기술 문서 전면 개편

- 프로젝트 구성, 실차 적용 차량 및 설치 범위를 명확히 설명하고 운전석·보조석의 역할을 구분했습니다.
- 운전석·보조석 전체 배선 연결도를 한글·영문 SVG와 고해상도 PNG로 추가했습니다. 모바일에서도 확대하여 확인할 수 있습니다.
- 실물 액추에이터 핀맵, 순정 커넥터 보존, 센서 배선 및 펌웨어 교정 방법을 보강했습니다.
- 위치센서 피드백 제어, 하드웨어 타이머 기반 CAN 교대 송신, ESP-NOW 예약 통신 및 LIN 연동 전원 관리의 설계와 작동 원리를 정리했습니다.
- 프로필 사용법, 설치·시운전, 자동 캘리브레이션, 웹 설정 및 문제 해결 안내를 개선했습니다.
- 한글·영문 설명서를 동기화하고 모바일 가독성을 개선했습니다.

**이번 변경은 문서와 이미지에 한정되며 펌웨어는 변경하지 않았습니다.**

## v1.0.0 — 최초 공개 버전

- **미러 위치 제어** — P1과 P2에 각각 평상시와 후진 위치를 저장합니다. 운전석 ESP32-S3가 양쪽 위치센서 값을 읽고 순정 미러 모듈에 CAN 명령을 교대로 보냅니다.
- **자동 설정과 보정** — 자동 캘리브레이션과 방향별 선행 정지 학습을 지원합니다. AP 모드의 웹 화면에서 설정값을 확인하고 조정할 수 있습니다.
- **보조석 모듈** — ESP-NOW로 센서 측정값을 전송하고 도어 스피커 무드등의 LIN 활동에 따라 전원을 관리합니다.
- **제작과 검증** — 한영 설치 안내, 실차 핀맵, 회로도, 시연 영상, 선택 사항인 보조석 센서 수신 도구와 테스트를 포함합니다.

<a id="en"></a>

## 2027-01-01 — Technical documentation revision

- Clarified the project structure, tested vehicle, installation scope and the roles of the driver controller and passenger sensor transmitter.
- Added complete driver and passenger wiring diagrams in Korean and English, with SVG originals and high-resolution PNGs for mobile zooming.
- Expanded actuator pinouts, preservation of the original connector, sensor wiring and firmware correction instructions.
- Clarified position-feedback control, hardware-timed alternating CAN transmission, scheduled ESP-NOW communication and LIN-controlled power management.
- Improved the profile, installation, commissioning, automatic calibration, web tuning and troubleshooting guides.
- Synchronized the Korean and English documentation and improved mobile readability.

**This update changes documentation and images only. The firmware is unchanged.**

## v1.0.0 — Initial public release

- **Mirror positioning** — P1 and P2 each store separate driving and reverse positions. The driver-side ESP32-S3 uses feedback from both mirrors and alternates CAN commands to the factory mirror module.
- **Calibration and tuning** — Automatic calibration and adaptive stopping compensate for travel after each command ends. The AP web interface lets users review and adjust tuning values.
- **Passenger-side module** — The module sends sensor readings over ESP-NOW and manages power based on LIN activity from the door speaker ambient lighting.
- **Build and verification** — Includes Korean and English installation guides, vehicle pinouts, schematics, a demonstration video, an optional passenger-side sensor monitor, and tests.
