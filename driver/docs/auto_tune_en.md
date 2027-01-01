# Automatic mirror calibration

[한국어](auto_tune.md) · [Driver controller](../README_EN.md) · [Web tuning](web_tuning_en.md)

The driver ESP32 reads both mirrors’ position sensors and sends CAN direction commands. Each factory door module drives its own mirror. Automatic calibration (**자동설정** on the web page) measures how far the mirrors travel after the last command and how long they take to settle. It sets [control parameters](web_tuning_en.md) separately from the positions saved in each profile.

## Before starting

1. Park safely and keep the selector in Park. Both boards need power and the passenger LIN circuit must remain active throughout the test.
2. Use the factory controls to place both mirrors near the middle of their horizontal and vertical travel. Your normal driving view may be close to a stop. The system does not find the center automatically.
3. [Enter the driver AP in Park](../README_EN.md#7-web-settings-and-ota-updates), join `5N-DriverMirror-OTA` and open [settings](http://192.168.4.1). The recovery AP in Neutral cannot schedule calibration.
4. Select **Run auto setup at next boot (다음 부팅에 자동설정 실행)**, **Apply schedule (예약 적용)** and **Restart now (지금 재부팅)**. Leave the mirror selector and direction pad alone. The test flag `TEMP_BOOT_DRIVER_AP` takes precedence over scheduled calibration.
5. Short pauses between measurements are normal. The controller records the result and restarts after success or failure. A restart without movement or before all 12 segments finish can indicate an interrupted test.
6. Reconnect to the driver AP in Park. Open **Schedule / last result (예약 / 마지막 결과)** in [settings](http://192.168.4.1) to check the outcome and any failure reason. Review the [detailed log](http://192.168.4.1/auto-tune/details) if needed. You can adjust the stored results in [web tuning](web_tuning_en.md). Save and restart to apply changes.

## Measurement sequence

Both mirrors move in the same direction during each segment. The controller alternates sides and sends five frames per mirror. A 65 ms slot gives each mirror a nominal interval of 130 ms.

| Segments | Directions | First side |
| --- | --- | --- |
| 1–2 | Down → up | Driver |
| 3–4 | Down → up | Passenger |
| 5–6 | Down → up | Driver |
| 7–8 | Left → right | Passenger |
| 9–10 | Left → right | Driver |
| 11–12 | Left → right | Passenger |

A complete run yields **24 measurements and 120 frames**. The earlier 20-segment, 88-frame sequential test and single-pulse analysis apply only to older logs.

The controller observes the baseline for 1.5 s before transmission and normally watches for another 1.5 s after the last frame. It checks stability over the final 0.6 s. An unstable baseline may be measured again. If post-movement samples are insufficient or unstable, it extends observation in 0.5 s steps up to 2.5 s without sending more commands.

## How measurements become settings

Let `x` be the sum of direction-adjusted voltage changes across all 24 measurements divided by 120, in mV per frame. Use full precision for the calculation and round each final result to the nearest integer.

- **Lead stop offsets** — Interpolate the voltage at each mirror’s last transmission. Count only subsequent travel in the commanded direction, treating negative values as zero. Average three observations for each combination of side, axis and voltage direction to get eight offsets.
- **Settling delay** — Average all 24 times from final transmission to settling, round to milliseconds, then add 20 ms once.
- **Skip initial movement** — `1.8 × x`.
- **Skip correction, overshoot and undershoot thresholds** — `0.5 × x` each.
- **One-frame correction limit** — `1.5 × x`.
- **Learning step** — `0.25 × x`.

The slot interval, post-correction delay and consecutive observation count stay unchanged. For example, if `x = 25`, the initial threshold is 45 mV, the correction and learning thresholds are 13 mV each, the one-frame limit is 38 mV and the learning step is 6 mV.

## If calibration fails to start or stops early

- The controller waits up to 30 s for a fresh Park signal and valid switch state. After confirming Park it distinguishes a brief gap in Park messages from actually receiving another gear. Changing gear, moving the selector or pressing the direction pad interrupts the test.
- Check the passenger Active response and both axes on each mirror. Maximum sample age is 100 ms on the driver side and 300 ms on the passenger side. Check [LIN power](../README_EN.md#lin-test) if the passenger stops responding.
- The test range is 100–3100 mV. Repeated out-of-range readings or unusually large or small movements warrant a check of starting position and travel limits. For a direction mismatch, test the axes manually. By default, moving up or right raises the corresponding driver voltage and lowers the passenger voltage.
- Other causes include failed or out-of-order CAN transmissions, unstable samples, a failed chip temperature reading, a chip temperature of 90 °C or more, or exceeding the 360 s limit. Resolve the cause before rescheduling.

## Saving and interrupted power

Before starting, the controller clears the reservation and records the running state and `Alternating` mode in `mirrorAuto/state`. It keeps progress separate from active settings. It writes new values to `mirrorTune/values` only after all measurements and range checks pass. A new learning generation keeps earlier adjustments separate. Profile positions stay intact.

After a restart, a `Running` record becomes `Interrupted` without an automatic rerun. For `Committing`, the controller checks that the learning generation advanced by one and the saved values match the candidate values. If a storage error appears, check the active tuning values as well.

[Test definitions](../src/calibration/auto_tune.h) · [Measurement and recovery](../src/calibration/auto_tune.cpp) · [Storage](../src/storage/mirror_tuning.cpp) · [Web display](../src/web/ap_web.cpp)
