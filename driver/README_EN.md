# IONIQ 5 N Side Mirror Position Control — Driver Controller

[한국어](README.md) · **English** · [Project home](../README_EN.md) · [Passenger sensor transmitter](../passenger/README_EN.md) · [Pinouts](../driver/hardware_en.md)

The driver controller uses the factory selector and gear position to choose the target for each mirror. It stores both driving and reversing positions for each profile and checks actual travel while sending CAN direction commands to the factory door modules.

The driver mirror’s position sensors connect directly to this board. A separate [passenger sensor transmitter](../passenger/README_EN.md) reads the horizontal and vertical sensors in the opposite door and sends the readings over ESP-NOW. This lets one controller manage both mirrors without running sensor wires across the car.

[Build and setup](#before-you-build) · [Save mirror positions](#saving-and-changing-mirror-positions-by-profile)

<details>
<summary>Table of contents</summary>

- [System architecture](#1-system-architecture)
- [Features](#features)
- [Why I built it](#why-i-built-it)
- [Two profiles on the factory selector](#2-two-profiles-on-the-factory-selector)
- [Before you build](#before-you-build)
- [Position feedback and motor control](#3-position-feedback-and-motor-control)
- [Scheduled low-power ESP-NOW communication](#4-scheduled-low-power-esp-now-communication)
- [Passenger power and LIN activity](#5-passenger-power-and-lin-activity)
- [Automatic calibration and diagnostics](#6-automatic-calibration-and-diagnostics)
- [Web settings and OTA updates](#7-web-settings-and-ota-updates)
- [Safety controls and fault handling](#8-safety-controls-and-fault-handling)
- [Firmware layout](#9-firmware-layout)
- [Hardware and compatibility](#10-hardware-and-compatibility)
- [Troubleshooting](#11-troubleshooting)
- [PC regression tests](#12-pc-regression-tests)

</details>

## 1. System architecture

[![CAN motor control and sensor feedback from both doors](docs/mirror-system_en.svg)](docs/mirror-system_en.svg)

Each sensor connects to the ESP32 in its own door. The driver controller compares both measured positions with their targets. Each factory door module processes the direction commands for its own mirror and drives its motors.

| Module | Responsibility |
| --- | --- |
| Driver ESP32-S3 | CAN, local ADC, both mirrors’ control loops, profiles, learning, radio scheduling and web settings |
| Passenger sensor transmitter | Passenger ADC, ESP-NOW feedback and power management |
| Factory mirror control modules | Each drives the motors on its own side in response to CAN commands. |

The status indicator is the **WS2812 RGB LED built into the ESP32-S3 Zero**. It lets you check startup, the wireless link and AP mode during assembly and testing without wiring an external LED.

## Features

| Feature | How it works |
| --- | --- |
| Automatic reverse tilt | Select Reverse to recall the reverse view and shift out to return to the driving view. |
| Two profiles | Each stores a normal and a reverse view for both mirrors. |
| Four axes | Each mirror has separate horizontal and vertical feedback. |
| Alternating CAN commands | Hardware timing gives each side a turn without sending both commands together. |
| Predictive stopping | The controller stops sending early, waits for settling, then corrects residual error. |
| Calibration and learning | Measured travel sets the initial parameters. Repeated errors adjust the stop point by direction. |
| Scheduled ESP-NOW | Both boards agree on communication times to limit radio use and heat. |
| Passenger power | Ambient-light LIN activity controls shutdown and wake-up. |
| Web interface | Tune movement, inspect events, review calibration and update firmware over Wi-Fi. |
| OEM-compatible harnesses | Plug-in Y-harnesses minimize changes to the vehicle wiring. |

## Why I built it

In my IONIQ 5 N, it was difficult to see the rear wheels and parking lines while reversing. In a narrow garage, on a sharply curved ramp or beside a curb, I also wanted to see the wheels while moving forward. A second profile gives me that view without losing my usual driving position.

I first built the automatic tilt feature using the original actuators and controlling how long the motors ran. It worked well at first, but each time the mirrors returned to their driving position, a small error could remain. Over repeated cycles, those errors added up and my usual view gradually shifted.

Without position feedback, I had no way to measure the remaining error. Adjusting the motor run times or learning better timing alone couldn’t reliably prevent that drift. I redesigned the system around closed-loop control so it could measure each mirror’s actual position and correct the difference from the stored target.

I fitted OEM position-sensing actuators **87612F2000** on the driver side and **87622F2000** on the passenger side. Both fitted this car without machining. Each actuator has four sensor pins (supply, ground and two signals) and four motor terminals. Bridge the two motor commons to retain the factory three-wire drive. The [pinout tables](hardware_en.md) show the different bridge positions on each side.

On each return, the controller compares the measured mirror position with the stored target. Small stopping errors do not accumulate over repeated returns to the same target. The design keeps the factory switches and motor electronics, allows the two mirrors to move independently and limits extra wiring, standby power and heat inside the doors.

## 2. Two profiles on the factory selector

| Selector position | Function |
| --- | --- |
| Driver side | Select Profile 1 (P1) |
| Center | Disable automatic control |
| Passenger side | Select Profile 2 (P2) |

Each profile stores horizontal and vertical positions for both mirrors as a set, with separate `Normal` and `Reverse` targets. For example, keep P1 for everyday driving and parking. Set P2 Normal slightly lower for a view of the rear wheels in narrow passages.

[![Normal and reverse targets, including the center-selector return path](../docs/mirror-profiles_en.svg)](../docs/mirror-profiles_en.svg)

### Saving and changing mirror positions by profile

**Once automatic movement has finished, the first press of the adjustment pad locks in the profile you are editing.** While editing, moving the selector changes which mirror the pad controls. Both mirrors are saved to the same profile.

| View | Gear when editing starts | Start on the left (P1) | Start on the right (P2) |
| :---: | :---: | :---: | :---: |
| Driving | P, N or D | P1 Normal | P2 Normal |
| Reversing | R | P1 Reverse | P2 Reverse |

**The driving view is saved even while driving in D.** A temporary adjustment can therefore overwrite your saved view. For initial setup or adjustments to both mirrors, park safely first.

#### Save or update a driving view

1. **Select a profile.** Move the selector left for P1 or right for P2. Wait for automatic movement to finish, then use the pad to adjust that mirror. Pressing the pad during a move only stops the move.
2. **Adjust both mirrors.** The first pad input locks in the profile you are editing. Switch sides as often as needed. Each pad input or selector movement restarts the five-second timer.
3. **Wait five seconds after the last input.** The controller saves both axes of both mirrors to the selected profile regardless of where you leave the selector. There is no Save button.

> [!IMPORTANT]
> **The current profile stays active even if you finish on the opposite side.**
>
> The profile updates only when you move the selector again after saving.

**Finishing in the center saves the positions but disables automatic tilt in Reverse.** Select left or right to turn it back on.

When the driver board restarts, it reads the current selector position to determine which profile to use.

#### Save a reversing view

1. Hold the brake to keep the vehicle stationary. **In Reverse**, select the desired profile, left for P1 or right for P2.
2. Wait for any automatic tilt to finish before pressing the pad. Adjust both mirrors as above, then stay in Reverse for five seconds after the last input. Only the selected profile’s **reversing view** is updated.
3. Return to Park and check that the driving view for the same profile is restored.

Editing a reversing view can only begin in R. If you shift to P, N or D before the five seconds expire, the controller checks fresh readings from both mirrors and saves the reversing view before restoring the driving view. Loss of the Reverse signal alone does not trigger a save.

> [!IMPORTANT]
> **If a fault stops movement, select a profile again.** Select the opposite side to recall the other profile, or move through center and back to retry the same one. No gear change or five-second wait is required.
>
> Manual adjustments made during a fault are not saved. **Moving the selector can start automatic movement immediately after a manual adjustment.** Only new edits made after a successful automatic move to a saved position can be saved.

### Manual adjustment and return behavior

- Switching profiles in Reverse selects the new profile’s reverse view. Outside Reverse it selects the normal view.
- After an automatic move finishes, pressing the adjustment pad locks the current profile for editing. Use the selector to choose which mirror to adjust. After five seconds without further input, the controller checks for fresh samples and saves the positions. It also saves adjustments made just before leaving Reverse, before starting the return move.
- Moving the selector to center during or after automatic tilt in Reverse can return the mirrors to **P1 Normal** if that target is valid, then disable automatic control.
- Pressing the pad during an automatic move or return interrupts it. A new gear change or profile selection is required to resume automatic movement.

Profiles persist in nonvolatile storage (NVS) across power cycles.

## Before you build

Flash each board with its own project. If the passenger board shuts down on a 12 V bench supply, check [how it behaves without LIN](#lin-test).

| What you need | Where to find it |
| --- | --- |
| Driver controller | [Firmware](src/main.cpp) and [settings](src/mirror_config.h) |
| Passenger sensor transmitter | [Firmware and installation](../passenger/README_EN.md) |
| Parts, harness wiring and actuator pinouts | [English](hardware_en.md) · [한국어](hardware_ko.md) |
| Driver controller wiring diagram | [English PNG](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_en.png) · [SVG](driver_wiring_en.svg) · [한국어](driver_wiring_ko.svg) |
| Driver schematic | [English](driver_schematic_en.svg) · [한국어](driver_schematic_ko.svg) |
| Passenger sensor transmitter wiring diagram | [English PNG](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png) · [SVG](passenger_wiring_en.svg) · [한국어](passenger_wiring_ko.svg) |
| Passenger schematic | [English](passenger_schematic_en.svg) · [한국어](passenger_schematic_ko.svg) |

The optional [passenger sensor sniffer](passenger_sensor_sniffer/README_EN.md) runs on a spare board for checking sensor wiring and direction. Flash the **passenger module firmware** to the board installed in the passenger door.

### Verified build environment

The default [driver](platformio.ini) and [passenger](../passenger/platformio.ini) configurations pin the platform, Arduino core and NeoPixel versions listed below. PlatformIO package `3.20017.241212` provides Arduino core 2.0.17.

| Component | Verified configuration |
| --- | --- |
| Physical board | ESP32-S3 ZERO · 4 MB flash |
| PlatformIO environment | `esp32-s3-devkitc-1` with PSRAM support enabled |
| PlatformIO Espressif 32 | 7.0.1 |
| Arduino core for ESP32 | 2.0.17 |
| Adafruit NeoPixel | 1.15.5 |

Run both commands from the repository root to build without connecting a board. The first build requires internet access to download the packages.

```sh
pio run -d driver
pio run -d passenger
```

### Configure both boards and upload over USB

1. Install PlatformIO IDE in VS Code. Open the `driver` and `passenger` folders separately, each at its own `platformio.ini`.
2. The build uses ESP32-S3 ZERO boards. Both projects use the Arduino framework and PlatformIO’s `esp32-s3-devkitc-1` environment. The [driver configuration](platformio.ini) assumes 4 MB flash and enables PSRAM support. Check your board’s memory and pinout.
3. Match the settings below. The passenger board applies its configured station MAC at boot. Copy those six bytes in the same order to the driver’s peer setting. Use a different passenger address for each pair if several systems operate nearby.
4. Connect one board at a time for automatic port detection. With multiple devices connected, uncomment `upload_port` and specify each board’s actual port.

- **Passenger board** — Check `PASSENGER_SENSOR_STA_MAC` in [passenger_mirror_sensors.h](../passenger/src/passenger_mirror_sensors.h).
- **Driver board** — Copy the same six bytes into `RIGHT_SENSOR_NODE_MAC` in [mirror_config.h](src/mirror_config.h).
- **Radio channel** — Set `ESPNOW_CHANNEL` identically on both boards. Both default to `1`.
- **Wi-Fi access** — Set each board’s network name and password with `AP_OTA_SSID` and `AP_OTA_PASSWORD`.

> [!IMPORTANT]
> Replace the example access point passwords before installation and keep your own passwords out of commits.

Run these commands in each project’s PlatformIO terminal.

```powershell
pio run
pio run --target upload
pio device monitor --baud 115200
```

For serial diagnostics, add `-DUSE_DEBUG_LOG=1` to the relevant project’s `build_flags` and upload again. For subsequent OTA updates, select `.pio/build/esp32-s3-devkitc-1/firmware.bin` from the correct project. **Both files have the same name.** Check the parent folder before uploading.

### First checks in the car

Keep the vehicle stationary and the trim off. With power disconnected, check both sides of D01 against the [hardware guide](hardware_en.md). Pins 8 and 7 carry sensor power and ground. Pins 6 and 5 carry horizontal and vertical signals. You can choose the order within each pair as long as the functions match across the connector.

1. **Manual control.** Use the factory pad to move one axis at a time. Check movement and sensor response. Horizontal/vertical use GPIO5/6 on the driver side and GPIO6/5 on the passenger side. Check `H` and `V` in the passenger debug log.
2. **Radio link.** With LIN active and both boards in normal operation, check for blue LEDs ([status guide in Korean](docs/status_led.md)) on both boards. Blue confirms communication. Check movement separately.
3. **Driver settings.** [Center both mirrors](#calibration-start). In Park, move the selector driver → passenger → driver → passenger → driver within eight seconds. Hold it on the driver side until the window ends. When the LED turns green, join `5N-DriverMirror-OTA` or your configured SSID. Stay connected even without internet access and open **http://192.168.4.1** in a browser.
4. **Calibration.** Leave room for both mirrors to move. Check **Run auto setup at next boot** (다음 부팅에 자동설정 실행), select **Apply schedule** (예약 적용), then **Restart now** (지금 재부팅). Stay in Park and leave the controls alone during the test. Reconnect to the driver AP to review the results.
5. **Save and recall.** Return to normal operation and select P1. After movement stops, adjust the driving view and wait at least five seconds after the last input. With the car secured against movement, select Reverse and set the reverse view the same way. Shift out of Reverse and verify the driving view returns. Repeat for P2.
6. **Shutdown and wake-up.** Disconnect USB. Check [LIN-controlled power](#lin-test) and verify that the radio link returns after wake-up.

## 3. Position feedback and motor control

### Why stop sending commands before the target?

**The sensor tells us where the mirror is. The controller needs to predict where it will stop if commands end now.**

A position servo can accept a target angle and handle the movement internally. Here the ESP32 stores a target sensor voltage in millivolts and sends direction commands to the factory door module. The factory electronics determine how the motor runs. The ESP32 cannot vary motor voltage or PWM duty directly, slow the motor near the target or apply electrical braking on demand.

CAN delivery and factory processing can introduce delays. In the car, the mirror continued to move after the final command. Waiting for the target voltage before stopping can cause overshoot. Reversing for every small error can then make the mirror hunt back and forth.

### Measuring position

The driver ADC takes seven readings per channel and uses the median. Passenger readings arrive over ESP-NOW. The controller checks validity and freshness as well as voltage.

[![Position feedback from the actuator to the controller](../docs/position-loop_en.svg)](../docs/position-loop_en.svg)

### Lead stop and final correction

Suppose the target is 1,500 mV. If the voltage is rising and usually rises another 40 mV after commands stop, stop sending at **1,460 mV**. Approaching from above with 30 mV of expected travel, stop at **1,530 mV**. Both moves are judged against the same 1,500 mV target. These values illustrate the principle.

Calibration establishes the initial offset for each direction and a settling time. The controller adds any learned adjustment to the directional offset.

**The design goal is for each axis to settle within tolerance on the first move.** Learning refines when the controller stops sending commands on subsequent moves.

Final correction is a secondary step for improving accuracy. The controller briefly drives the motor only if the remaining error exceeds the tolerance after the mirror and sensor have settled. Neither learning nor correction changes the saved target.

Each axis follows five steps.

1. **Approach.** Drive toward the target unless the initial error is already small.
2. **Lead stop.** Stop sending as soon as the measured voltage reaches or crosses the predicted cutoff.
3. **Settle.** Allow the motor and sensor to settle, then wait for a fresh sample.
4. **Correct.** Ignore small errors inside the deadband. For larger errors, send one or two frames according to the remaining distance.
5. **Finish.** After any correction and wait, advance to the next axis or finish the move.

The mirrors share CAN slots but advance independently. One side can begin horizontal movement while the other is still completing its vertical move.

### Alternating CAN transmission with a hardware timer

The controller sends CAN commands corresponding to presses on the factory direction pad. Each door module handles commands for its own mirror. A hardware timer schedules CAN transmission separately from the task that checks position.

By default, the control task updates every 20 ms. The timer alternates sides every **65 ms**, giving each mirror a transmission opportunity every **130 ms**. When one mirror reaches its target, its slots stay empty. The other mirror continues at the same interval.

[![Alternating CAN slots every 65 ms](../docs/can-slots_en.svg)](../docs/can-slots_en.svg)

Consistent spacing gives both sides equal access while each axis progresses independently. It also helps keep travel measurements, lead stop estimates and automatic calibration consistent. I chose the interval after comparing speed and smoothness in the car. Recalibrate after changing it.

The transmit queue holds one frame by default. If several timer notifications accumulate, the task handles only the most recent slot. If an earlier frame is still pending, it skips the current slot. These checks prevent a burst of stale commands. Bus arbitration and traffic can still affect the actual transmission time.

### Adaptive lead stop learning

Repeated overshoot in the same direction moves the cutoff earlier. Repeated undershoot moves it later. The controller tracks **eight independent cases** across two mirrors, two axes and two voltage directions. P1 and P2 share these adjustments. The controller saves learning results from successfully completed moves to NVS.

| Parameter | Compiled default |
| --- | ---: |
| Control task interval | 20 ms |
| Alternating CAN slot | 65 ms |
| Nominal opportunity per mirror | 130 ms |
| Skip initial approach within | 32 mV |
| Lead stop per direction | 32 mV |
| Final correction deadband | 9 mV |
| Threshold between one and two frames | 27 mV |
| Initial settling time | 195 ms |
| Wait after correction | 20 ms |
| Overshoot and undershoot thresholds for learning | 9 mV each |
| Consecutive outcomes required | 3 |
| Learning step | 4 mV |

Valid tuning values stored in NVS by calibration or the web interface take precedence over these defaults. These numbers do not guarantee a particular positioning accuracy.

## 4. Scheduled low-power ESP-NOW communication

Sending fewer readings saves little radio time if the receiver must listen continuously. A synchronization protocol over ESP-NOW lets both boards agree on the next mode and exchange time before they sleep.

| Mode | Driver behavior | Default timing |
| --- | --- | --- |
| Idle | Exchange a clock update and sensor sample | Every 500 ms |
| Active | Receive a stream of position readings | Every 20 ms |
| Recovery | Search for the passenger and restore synchronization | 500 ms search window starting every 2.5 s |
| AP | Hand over to settings or firmware update mode | On request |

### Four-step synchronization

[![Scheduled exchange between the driver and passenger boards](../docs/espnow-sync_en.svg)](../docs/espnow-sync_en.svg)

The boards boot independently. Four timestamps let the driver estimate round-trip delay and the difference between clocks. The protocol filters outliers and checks the session ID, sequence number, configuration version and peer boot ID to reject stale or mismatched data.

In Idle, the driver budgets 30 ms per exchange and allows 3 ms after the last response. The shared protocol requests a default 3 ms early wake-up on the passenger side. Once communication is confirmed and no requests or transmissions are pending, the board releases the forced Wi-Fi wake lock.

### Radio power saving with ESP-NOW initialized

Both boards keep ESP-NOW initialized during normal scheduled operation. The radio can sleep by default. The protocol wakes it for an agreed exchange or a control event.

- `esp_now_set_wake_window(0)`  
  Sets the periodic receive window to zero.
- `esp_wifi_force_wakeup_acquire()`  
  Keeps the Wi-Fi radio awake while communication is needed.
- `esp_wifi_force_wakeup_release()`  
  Allows sleep again once messages, replies and pending work are complete.

In Idle the radio wakes for scheduled exchanges. In Active it stays awake for position control. The boards retain peer registration and session state, avoiding repeated initialization. Prolonged loss of contact can still trigger reinitialization during recovery.

### Heat inside sealed enclosures

I compared the ESP32’s internal temperature readings in the same sealed enclosure. The chip ran noticeably cooler with scheduled wake-ups than with continuous reception. The 30 ms exchange budget is 6% of the 500 ms Idle interval. That figure describes the schedule. Actual radio time also depends on early wake-up, reply margins and retries.

A reverse or profile request wakes the driver radio immediately. The passenger may switch to Active at the next scheduled exchange. **The 20 ms Active interval measures time between readings**, so the first movement after selecting Reverse may take longer.

A link failure starts Recovery. Prolonged loss can trigger radio reinitialization and a reboot.

Source files include the [packet definitions](src/communication/mirror_sync_protocol.h), [driver radio](src/communication/master_radio.cpp), [timing configuration](src/communication/master_radio_config.h) and [radio policy](src/communication/master_radio_policy.h).

## 5. Passenger power and LIN activity

The driver board switches on and off with vehicle power. The passenger door provided only constant battery power. On my car, I switched off vehicle power, locked the doors and moved the smart key well away. I also took the phone used as a digital key far enough away for Bluetooth to disconnect. Under those conditions, LIN pulses from the passenger door speaker’s ambient light stopped within about three minutes.

An [OEM-compatible Y-harness](hardware_en.md) taps the passenger door speaker’s ambient-light connector D51. Pin 1 supplies constant battery power, pin 2 carries LIN and pin 3 is ground. The factory connection stays intact.

Putting the ESP32 to sleep would leave the external converter powered. Instead, the LIN transceiver controls the external supply. The ESP32 hardware pulse counter (PCNT) tracks bus activity without a CPU interrupt for every pulse. The module neither decodes nor sends LIN messages.

[![LIN activity controls the passenger buck converter](../docs/lin-power_en.svg)](../docs/lin-power_en.svg)

<a id="lin-test"></a>

### If the passenger board switches off just after boot

At boot, [lin_power.cpp](../passenger/src/lin_power.cpp) holds the supply on and checks RXD on GPIO10 every 500 ms. After five seconds without a new count, it reads the counter again. Only a successful read with no new activity allows SLP_N on GPIO9 to go low. The INH output and PhotoMOS switch then cut power to the buck converter.

| Test condition | Expected result and next check |
| --- | --- |
| 12 V at the power circuit, LIN disconnected | The board may boot and switch off after about five seconds. Repeated rebooting warrants a separate supply and wake-signal check. |
| ESP32 powered over USB | USB may keep the board alive after a sleep request. Use it for logging, then disconnect it to test actual shutdown. |
| Board switches off despite active vehicle LIN | Trace D51 pin 2 → TJA1021 LIN → RXD → GPIO10 on the [schematic](passenger_schematic_en.svg). Check the RXD pull-up to 3.3 V. If SLP_N stays high, check the converter input and 5 V output. |
| Vehicle LIN stops and resumes | With USB disconnected, check that the converter output turns off, then returns with LIN traffic. With the driver powered, look for blue LEDs after reconnection. |

The timer runs from the **last observed LIN activity**, or from the start of monitoring if no pulse arrives. Continued traffic after vehicle shutdown delays power-off. ESP-NOW disconnection alone does not trigger it. If power drops immediately, the final log line may never reach the monitor.

## 6. Automatic calibration and diagnostics

Automatic calibration measures mirror travel and settling time to set control parameters for this car. The web interface calls this **Auto setup (자동설정)**.


<a id="calibration-start"></a>

### Center both mirrors before starting

> [!IMPORTANT]
> Use the factory adjustment pad to move each mirror near the middle of its horizontal and vertical travel. On the test car, calibration succeeded more often from this position than from the usual driving view.

Your preferred rear view may leave little travel in one direction. If the mechanism reaches its limit during a test, the controller may measure too little movement.

1. Look at the glass relative to the housing opening. Aim for roughly parallel surfaces.
2. Compare how deeply the top and bottom edges sit inside the housing. If one is noticeably deeper, reduce the tilt.
3. Repeat for the left and right edges, then check the other mirror independently.

The housing is only a visual guide. The goal is **room to move in all four directions**. Restore your driving view on both sides before driving.

### Adjusting the CAN transmission interval

The default slot is **65 ms**. Slots alternate between the two mirrors, so each mirror gets a transmission opportunity every **130 ms (65 ms × 2)**. That interval stays the same with only one mirror moving. This setting produced the fastest mirror movement in repeated tests on the developer’s vehicle.

The best interval may vary slightly with the vehicle and operating conditions. If movement is uneven or slow, start at 65 ms and increase the slot duration in small steps to find the fastest setting that still gives consistent movement. **We recommend avoiding slot durations of 50 ms or less.**

Calibration uses the selected slot duration and does not search for the best interval. Changing the interval can affect travel per frame and how far the mirror moves after commands stop. **We recommend running calibration again after changing the slot duration.**

### What happens during calibration

Keep the vehicle stationary in Park and allow room for both mirrors to move in all directions. Leave the selector and direction buttons untouched during the test.

1. In Park, use the driver web interface to schedule calibration for the next boot.
2. The routine moves both mirrors down, up, left and right three times per direction.
3. In each segment, the controller alternates five CAN frames per mirror in the same direction. The run covers 12 segments, 24 individual results and 120 frames.
4. Actual transmission times and sensor samples determine travel, lead stop and settling time.
5. Only a validated run replaces the previous settings. On failure, the controller keeps the existing values and records the result and cause.
6. The driver board records the outcome and **reboots automatically** whether the run succeeds or fails partway through.

#### Which settings does calibration save?

These examples illustrate the calculations. The saved values depend on measurements from your vehicle.

| Example measurement | Setting saved |
| --- | --- |
| After the last upward command, the driver’s mirror sensor voltage changes by another 40, 45 and 50 mV over three runs. | The average gives a **45 mV** lead stop for that direction. The controller stops sending commands 45 mV short of the target to allow for continued travel. |
| The mean settling time across all 24 results is 270 ms. | Adding a 20 ms margin gives a **290 ms** wait before checking the remaining error after the initial move. |
| Average travel is 25 mV per frame. | After rounding, the correction deadband is **13 mV** (25 × 0.5) and the learning step is **6 mV** (25 × 0.25). |

#### How do I know whether calibration succeeded?

Brief pauses are normal while the controller takes measurements and waits for the mirrors to settle. If the board reboots **without any test movement or before all 12 segments finish**, the run may have failed. A successful run also ends with a reboot.

After the reboot, select Park and reopen the [driver settings AP](#7-web-settings-and-ota-updates). On the [web page](http://192.168.4.1), check **예약 / 마지막 결과** (Schedule / Last result) for the outcome and any reported cause of failure. You can also adjust the automatically saved values manually in the web interface. Save your changes and reboot to apply them.

See [auto_tune.cpp](src/calibration/auto_tune.cpp), [mirror_tuning.cpp](src/storage/mirror_tuning.cpp) and the [detailed calibration guide](docs/auto_tune_en.md).

## 7. Web settings and OTA updates

The Wi-Fi access points let you service the installed boards without removing the trim. In Park, alternate the selector between its two ends. The controller requires at least five end positions within eight seconds, counting the initial position. Repeated reports of one end and passes through center do not count.

Hold the selector at the desired end until the window closes. The final position selects the driver or passenger AP. Center cancels the request.

### Connect from a phone or laptop

You can view settings without a firmware file. For an OTA update, save the correct project’s `.pio/build/esp32-s3-devkitc-1/firmware.bin` on your phone or laptop before switching Wi-Fi networks.

**Default Wi-Fi networks**

- **Driver · Park** — Settings, diagnostics and updates  
  `5N-DriverMirror-OTA`
- **Passenger · Park** — Passenger firmware updates  
  `5N-PassengerMirror-OTA`
- **Driver recovery · Neutral** — Firmware recovery only  
  `5N-DriverMirror-Recovery`

1. When the target LED turns green, open Wi-Fi settings and select the corresponding network. If you changed the SSID, use your configured name.
2. Enter that board’s `AP_OTA_PASSWORD`. **Stay connected even if your device reports no internet access.**
3. Type **http://192.168.4.1** directly into the browser address bar. All three modes use HTTP. If the page does not open, find the gateway or router address in the connected network’s details and enter it after `http://`.
4. Review the settings or choose the update file. **Both builds have the same filename.** Match the connected SSID to the build folder (`driver` or `passenger`) before uploading. Keep the board powered until it restarts.

### Driver settings

See [Web tuning](docs/web_tuning_en.md) for parameter ranges, learning thresholds and reset options.

The driver page lets you:

- Schedule calibration and inspect individual results.
- Adjust lead stop, movement and settling parameters or restore defaults.
- Enable or disable learning, change thresholds, inspect offsets and reset them.
- Reset both axes of both mirrors to 1.2 V for the normal and reverse positions in P1 and P2. Erasing the driver board’s entire default NVS partition is a separate action.
- Review the ten most recent operating events.
- Upload firmware and restart the board.

Saved tuning and learning settings take effect after restart. The AP has a default five-minute automatic restart timer. Change the example password before installation. For a minimal upload page, see [Recovery AP](#recovery-ap).

<a id="8-fault-handling-and-communication-safeguards"></a>

## 8. Safety controls and fault handling

The driver ESP32 reads the position sensors and sends CAN commands to the factory mirror controller. Here, **stop** means the ESP32 stops sending the relevant commands. The factory controller still supplies motor power, so the mirror may travel slightly after the last command.

### Axis travel limits and the movement timeout

- **One axis stops moving.** The controller checks for a fresh sensor reading after each transmitted tracking command. If the voltage span (maximum minus minimum) stays **below 15 mV for four consecutive checks**, the controller stops sending commands for that axis, skips further correction and excludes that axis from learning for this move. A span of 15 mV or more resets the count.
- **The whole move takes too long.** If an automatic move **exceeds 12 seconds**, the controller stops automatic movement, enters a fault state and requests Idle mode for the sensors. The limit covers both axes, settling periods and corrections combined.

For example, if the mirror reaches its lower travel limit, horizontal movement can continue without repeated downward commands. The voltage check alone cannot distinguish a mechanical end stop from an obstruction or a sensor fault. If an axis repeatedly stops mid-travel, check whether its sensor voltage changes as expected during manual adjustment.

### CAN transmission faults and recovery

- **During initial movement**, a missed transmission skips that slot. Bus-off pauses commands. Once CAN is running again, the controller checks a fresh gear message and new readings from both mirrors before continuing toward the original target.
- **During correction**, a failed transmission pauses both mirrors. The controller allows up to one second for recovery and fresh readings. It discards pending pulses and recalculates the direction and pulse count (0, 1 or 2) from the remaining error. Both mirrors and both axes share **one correction retry per automatic move**.
- Recovery counts toward the original **12-second limit**. A recovery timeout or another failed correction stops the move. Moves affected by a transmission failure or bus-off are excluded from learning. Bus-off during automatic calibration aborts the test.
- The **driver AP fault history** shows bus-off events and outcomes, correction failures, completed moves after reassessment and selector retries. It retains the latest ten entries and groups bursts of bus-off events. CAN return code `-1` alone does not establish that bus-off occurred.

Reselecting a profile requires a saved target, a running CAN controller and valid gear data. Motion waits for fresh readings from both mirrors. Center alone and repeated messages for an unchanged selector position do not trigger a retry.

### How the controller responds

| Condition | Response | Purpose |
| --- | --- | --- |
| Preparing to move | Wait for Active mode acknowledgment and fresh readings from both mirrors. Enter a fault state if sensor preparation exceeds 10 seconds. | Avoid starting from stale positions or waiting indefinitely. |
| Stale or invalid sensor data | Block commands or interrupt control, depending on the movement phase. | Avoid driving toward a target using unreliable feedback. |
| More than 5 seconds since the last Reverse update while reversing | Treat Reverse as expired and attempt to restore the saved normal position. Skip saving any pending manual reverse adjustment. | Avoid staying in reverse mode or overwriting a position after signal loss. |
| Manual direction input during a move | Cancel the current automatic move and pending corrections. | Give the driver control. |
| Passenger communication recovers | Allow one retry for the fault only after a new packet contains valid readings for both axes and the gear and target conditions permit it. | Prevent repeated movement triggered by reconnection alone. |
| CAN fault or planned reboot | Block transmission in abnormal bus states and attempt bus-off recovery. Hold CAN TX HIGH during a planned restart. | Reduce unintended transmissions. |
| Significant control fault | Record the event in nonvolatile storage (NVS). | Preserve diagnostic information across restarts. |

These defaults apply to normal automatic movement. [Automatic calibration](docs/auto_tune_en.md) uses separate stop conditions. These software safeguards do not establish automotive functional safety certification or cover every electrical or mechanical failure.

[Thresholds](src/mirror_config.h) · [Control and recovery logic](src/control/mirror_control.cpp)

## 9. Firmware layout

This Arduino project runs on an ESP32-S3. Review the pin assignments, passenger MAC, channel and AP settings before installing.

| Source | Responsibility |
| --- | --- |
| [main.cpp](src/main.cpp) | Startup and FreeRTOS tasks |
| [mirror_config.h](src/mirror_config.h) | Hardware, communication and control defaults |
| [mirror_control.cpp](src/control/mirror_control.cpp) | Independent movement and profile state |
| [lead_stop_learning.cpp](src/control/lead_stop_learning.cpp) | Directional stop adjustments |
| [can_bus.cpp](src/communication/can_bus.cpp) | TWAI at 500 kbit/s and bus recovery |
| [master_radio.cpp](src/communication/master_radio.cpp) | Modes, clock synchronization and scheduling |
| [mirror_sensors.cpp](src/sensors/mirror_sensors.cpp) | Local ADC and remote sensor data |
| [auto_tune.cpp](src/calibration/auto_tune.cpp) | Calibration runs and analysis |
| [mirror_position_storage.cpp](src/storage/mirror_position_storage.cpp) | Profile storage in NVS |
| [ap_web.cpp](src/web/ap_web.cpp) | Settings and diagnostics |
| [ap_ota.cpp](src/web/ap_ota.cpp) | Wi-Fi AP and OTA services |

## 10. Hardware and compatibility

[Mirror removal and sensor wiring](../docs/installation_en.md)

This personal IONIQ 5 N build uses position-sensing actuators on both sides, a board in each door, a CAN transceiver, DC-DC converters and the passenger LIN power circuit. Check the [parts list and wiring guide](hardware_en.md) before ordering.

### OEM-compatible Y-harnesses

Plug-in harnesses preserve the vehicle-side wiring and simplify removal. Inside the mirrors, actuator replacement still requires additional sensor wiring through the moving parts and soldering. Route the wires so adjustment and folding cannot pinch them.

Other vehicles and model years have not been verified. Confirm connector orientation, pin assignments, voltage direction, power and communication on the actual vehicle. Test shutdown and recovery before relying on the installation.

## 11. Troubleshooting

| Symptom | Check first |
| --- | --- |
| Passenger LED goes out | Check USB power and converter output using the [LIN tests](#lin-test). |
| LED stays red | Confirm normal operation on both boards, matching passenger MAC settings, channel and protocol version. |
| No AP appears | In Park, alternate the selector and hold the desired end until the eight-second window closes. Center cancels. See [AP timing notes in Korean](docs/ap_entry_reservation.md). |
| Passenger update page missing | Finish on the passenger side, wait for green, then connect to `5N-PassengerMirror-OTA`. |
| Calibration will not start | Apply the schedule and reboot. Check Park, both sensor links and `TEMP_BOOT_DRIVER_AP = false`. |
| Calibration fails in one direction | Check for a nearby end stop. [Recenter both mirrors](#calibration-start) and retry. |
| Only automatic passenger movement goes the wrong way | [Check the passenger axes and voltage directions](#passenger-feedback). |
| Movement stops early or return error is large | Read the event log and calibration results. Check both axes manually before changing [tuning settings](docs/web_tuning_en.md). |

<a id="passenger-feedback"></a>

### Passenger mirror moves the wrong way under automatic control

If the factory pad also moves the mirror incorrectly, check the [motor pinout](hardware_en.md), the three OEM wires and the passenger M2–M3 common bridge first. If manual operation works but automatic control moves away from the target, **stop the automatic test** and check feedback.

#### 1. Check sensor pins and supply

Disconnect power. Check which side of the connector you are viewing and read the molded numbers. The documented passenger pinout is **7 for 3.3 V, 1 for ground, 5 for horizontal and 3 for vertical**. Correct supply wiring before testing. Do not swap power leads just because the voltage rises instead of falling.

#### 2. Compare manual movement with wireless readings

The [passenger sensor sniffer](passenger_sensor_sniffer/README_EN.md) was used on the test car to check both axes without removing the trim or changing installed firmware.

1. On a spare ESP32-S3, match `PASSENGER_MAC` and `WIFI_CHANNEL` to the passenger address and channel. Flash the sniffer.
2. Keep both vehicle boards in normal radio mode. At 115200 baud, verify that `seq` changes.
3. With the vehicle stationary, move the passenger mirror one axis at a time. First identify which value changes. Then compare the direction with the firmware’s expectations.

| Factory pad | Horizontal H (GPIO6) | Vertical V (GPIO5) |
| :---: | :---: | :---: |
| Up ↑ | Nearly steady | Falls |
| Down ↓ | Nearly steady | Rises |
| Left ← | Rises | Nearly steady |
| Right → | Falls | Nearly steady |

#### 3. Correct the mapping or direction

On this car the passenger sensor supply polarity and axis connections differed from the planned layout. I checked the readings and corrected the input mapping and voltage directions in firmware.

**Horizontal movement changes V and vertical movement changes H**

Check the signal wiring. You can correct the mapping in the [passenger configuration](../passenger/src/passenger_mirror_sensors.h) using `RIGHT_HORIZONTAL_SENSOR_PIN` and `RIGHT_VERTICAL_SENSOR_PIN`.

**The axes match but a voltage changes in the opposite direction**

In the [driver configuration](src/mirror_config.h), change only the affected direction.

- If V rises when moving up, set `RIGHT_UP_COMMAND_INCREASES_VOLTAGE` to `true`.
- If H rises when moving right, set `RIGHT_RIGHT_COMMAND_INCREASES_VOLTAGE` to `true`.

Both flags default to `false`. Leave each one false if voltage falls in the corresponding positive direction. Reflash the board whose settings changed, recheck all four directions, review saved positions and learned adjustments, recalibrate and verify recall.

## 12. PC regression tests

On Windows, install Python 3 and Zig 0.13.0. Run from the driver folder, substituting your compiler path. You can omit the compiler option if Zig is on your PATH.

```powershell
python tests/run_integration.py --compiler "C:\zig\zig.exe"
```

Append `--slave ../passenger` for paired checks. The [runner](tests/run_integration.py) compares the complete protocol headers byte for byte. Even comments or line endings can stop the paired tests. Compare `driver/src/communication/mirror_sync_protocol.h` with `passenger/src/mirror_sync_protocol.h`.

Host tests exercise logic and simulated communication. Verify actual mirror travel, LIN shutdown and wake-up in the vehicle.

<a id="recovery-ap"></a>

<details>
<summary>Driver firmware recovery mode (Recovery AP in Neutral)</summary>

Use this if the normal settings page will not open or loading diagnostics repeatedly fails. This minimal page supports **driver firmware upload only**.

| Gesture | Park (P) · normal AP | Neutral (N) · Recovery AP |
| --- | --- | --- |
| Count | At least five end positions including the first | Five actual changes of side, excluding the starting position |
| Timing | Select the target when eight seconds expire | Request entry immediately on the fifth change, before eight seconds have elapsed from the first change |
| Target | Either board, based on final position | Driver only, regardless of final position |

1. Stop on level ground and apply the parking brake. Keep the brake pedal depressed when selecting Neutral.
2. Use only the mirror selector. Move **left → right → left → right → left → right**. The first left is the starting position. Each arrow counts once. Passing center or selecting the same side again adds nothing.
3. Join `5N-DriverMirror-Recovery` with the normal driver AP password. If customized, check `AP_RECOVERY_SSID` and `AP_OTA_PASSWORD` in [mirror_config.h](src/mirror_config.h).
4. Stay connected even if the device reports no internet access. Open **http://192.168.4.1** in a browser. If necessary, use the Wi-Fi gateway address over HTTP.
5. Choose the known-good **driver** `firmware.bin` saved on your phone or laptop (the passenger file has the same name) and select **Upload** (업로드). Keep the controller powered through upload and restart.

Recovery still requires firmware that boots and reads gear and selector messages. If the controller repeatedly restarts or cannot enter Recovery AP, flash it over USB.

</details>
