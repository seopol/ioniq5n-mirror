# IONIQ 5 N Side Mirror Position Control — Passenger Sensor Transmitter

[한국어](README.md) · **English** · [Project home](../README_EN.md) · [Driver controller](../driver/README_EN.md) · [Pinouts](../driver/hardware_en.md)

This board measures the passenger mirror’s horizontal and vertical positions and sends them to the driver controller over ESP-NOW. During movement, each report includes the time measurement began, so the controller can account for the age of the reading.

**Flash this project to the passenger board.** Each mirror needs a position-sensing actuator. Measuring the passenger mirror locally keeps all four sensor wires inside that door. The [driver controller](../driver/README_EN.md) uses the readings to decide which CAN direction command to send.

> [!IMPORTANT]
> Replace the example `AP_OTA_PASSWORD` in [passenger_mirror_sensors.h](src/passenger_mirror_sensors.h) before installation. Keep your password out of commits.

[Passenger wiring diagram (PNG)](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png) · [Original SVG](../driver/passenger_wiring_en.svg) · [Passenger schematic](passenger_schematic_en.svg) · [Parts and pinouts](../driver/hardware_en.md) · [Build and upload](#build)

<details>
<summary>Table of contents</summary>

- [Why a separate board?](#why-a-separate-board)
- [Features](#features)
- [System architecture](#1-system-architecture)
- [Measuring mirror position](#2-measuring-mirror-position)
- [Scheduled ESP-NOW communication](#3-scheduled-esp-now-communication)
- [Power control using ambient-light LIN activity](#4-power-control-using-ambient-light-lin-activity)
- [Status LED and diagnostics](#5-status-led-and-diagnostics)
- [Updating the passenger firmware over Wi-Fi](#6-updating-the-passenger-firmware-over-wi-fi)
- [Firmware layout](#7-firmware-layout)
- [Hardware and build environment](#8-hardware-and-build-environment)

</details>

## Why a separate board?

Measuring the passenger actuator inside its own door avoids running extra analog sensor wires across the car. The enclosure sits behind the door trim, where heat can build up. Both boards agree on their next exchange so the radio can sleep between sessions. When the parked car’s ambient-light LIN bus goes quiet, a separate circuit cuts power to the passenger board.

## Features

| Function | Implementation |
| --- | --- |
| Position measurement | Median of seven readings per axis |
| Feedback | Two voltages and a sample number, plus the acquisition start time in Active |
| Scheduled radio | 500 ms exchanges in Idle and 20 ms updates in Active |
| Recovery | Periodic listening windows when synchronization is lost |
| Power | LIN-controlled shutdown and hardware wake-up |
| Service | RGB status LED and over-the-air (OTA) updates with the door trim in place |

## 1. System architecture

[![Passenger mirror drive, position feedback and LIN monitoring](../docs/passenger-system_en.svg)](../docs/passenger-system_en.svg)

The driver controller issues CAN commands and the OEM mirror module drives the motor. The passenger ESP32-S3 only measures position and reports it to the driver. The OEM module receives no sensor feedback. The LIN input is used solely to detect activity for power management.

## 2. Measuring mirror position

This build uses OEM passenger actuator **87622F2000**. Four of its eight pins drive the motors. The other four provide sensor power, ground and the horizontal and vertical signals.

A separate FreeRTOS task handles the ADC so radio timing and measurement timing can be managed independently.

1. When the radio task requests a reading, the ADC task records the start time.
2. It reads horizontal and vertical voltages as a pair, collecting seven pairs at 200 µs intervals.
3. It sorts each axis separately and selects the fourth value. This limits the effect of brief spikes.
4. It saves both medians in millivolts with the start time and sequence number, then notifies the radio task.

During movement the voltage can change while a packet is in transit. The timestamp lets the driver distinguish when a position was measured from when the packet arrived.

## 3. Scheduled ESP-NOW communication

The driver selects the operating mode. The passenger module follows the schedule agreed by both boards.

| Mode | Passenger behavior | Default timing |
| --- | --- | --- |
| Recovery | Listen for the driver at startup or after losing synchronization | 20 ms every 500 ms |
| Idle | Wake for a sample exchange and agree on the next session | Every 500 ms |
| Active | Stream fresh readings for position control | Every 20 ms |
| AP | Start the passenger OTA access point at the driver’s request | On demand |

### Four-step synchronization

[![Sync, SampleAck, Commit and CommitAck](../docs/espnow-sync_en.svg)](../docs/espnow-sync_en.svg)

Each board has its own clock. The passenger module uses the offset and round-trip delay estimates in `Commit` to convert the driver’s schedule into local timer values. It wakes the radio a little early, adjusting the margin for timing uncertainty.

`SampleAck` carries the sensor values, sample sequence number and receive/transmit timestamps used for clock synchronization. In Active mode, `Sensor` packets include the ADC measurement start time (`sampleAtUs`). The boards do not repeat the four-step exchange for every Active sample.

### Heat inside the door

Knowing when to listen lets the passenger board release the forced Wi-Fi wake lock after handling transmissions and replies. LIN monitoring continues independently.

I compared readings from the ESP32’s internal temperature sensor in the same sealed enclosure. With scheduled communication the chip ran considerably cooler than with continuous reception. The 30 ms exchange budget occupies 6% of a 500 ms Idle period. Early wake-up, processing and retries affect the actual radio time.

### Switching to Active and recovering the link

After reverse is selected, the switch to Active may wait for the next scheduled exchange. **20 ms is the reporting interval once Active begins.** It does not specify how quickly the mirror starts moving.

Without synchronization, the board uses its own timer to listen for a driver request. In Recovery, 20 ms is the listening window. After a previously working link stops responding for an extended period, the board can reinitialize ESP-NOW and reboot. Losing the radio link alone does not cut board power.

## 4. Power control using ambient-light LIN activity

Only an always-on supply was available for this module in the passenger door. To limit battery drain while parked, the circuit disconnects the buck converter as well as the ESP32.

On my car, I switched off vehicle power, locked the doors and moved the smart key well away. I also took the phone used as a digital key far enough away for Bluetooth to disconnect. Under those conditions, LIN pulses from the passenger door speaker’s ambient light stopped within about three minutes. The D51 Y-harness taps pin 1 for battery power, pin 2 for LIN and pin 3 for ground.

**The three minutes describe the car’s behavior under those conditions.** The firmware measures **five seconds from the last LIN activity**, independently of the door locks. A wireless link can drop while the car is in use, so ESP-NOW link status does not determine shutdown.

[![LIN activity, power switching and wake-up](../docs/lin-power_en.svg)](../docs/lin-power_en.svg)

- **At startup**, the firmware holds power on and starts monitoring LIN before initializing the radio and ADC. The hardware pulse counter (PCNT) counts falling edges on RXD at GPIO10. A low-priority task checks the count every 500 ms without interrupting the CPU for every pulse. The board neither decodes nor transmits LIN messages.
- **After five seconds without activity**, the firmware checks the counter again. If the read succeeds and the count is unchanged, it drives SLP_N low on GPIO9. The transceiver’s INH output and the PhotoMOS switch control power to the buck converter. A new pulse or a failed counter read defers shutdown.
- **When traffic resumes**, hardware wake-up restores the supply and the ESP32 boots. If USB or residual power kept the board running, the firmware watches RXD for the wake indication and resumes monitoring.

With 12 V but no LIN, a board that boots may turn off about five seconds later. Disconnect USB to test actual power removal. See the [bench and vehicle checks](../driver/README_EN.md#lin-test) and the [pin-level schematic](passenger_schematic_en.svg).

## 5. Status LED and diagnostics

The status indicator is the **WS2812 RGB LED built into the ESP32-S3 Zero**. It lets you check startup, the wireless link and AP mode during assembly and testing without wiring an external LED.

| LED | State | What to check |
| :---: | --- | --- |
| 🔴 Red | Starting, waiting or recovering | If persistent, check driver power, the passenger MAC settings and both channels. |
| 🔵 Blue | Synchronized in Idle or Active | Stays blue during normal scheduled sleep. |
| 🟢 Green | Passenger OTA access point active | Connect to the passenger Wi-Fi network to update. |

Blue appears after the first completed `CommitAck` transmission. The driver decides whether a mirror has reached its target.

Open the serial monitor at **115200 baud**. Send one command per line with LF or CRLF.

| Command | Output |
| --- | --- |
| `RF_STATUS` | Mode, synchronization successes and failures, retries, recoveries, wake latency and chip temperature |
| `RF_TRACE` | Up to 32 recent radio events |

Wake latency measures the time from the scheduled wake-up to task execution. It does not measure when the radio was ready to transmit or receive.

To check wiring over USB, add `-DUSE_DEBUG_LOG=1` to `build_flags` in [platformio.ini](platformio.ini), rebuild and upload. Move each axis manually and watch the `H` and `V` readings printed once per second. Alternatively, use the [wireless sniffer](../driver/passenger_sensor_sniffer/README_EN.md).

## 6. Updating the passenger firmware over Wi-Fi

The access point normally stays off. The driver detects the selector gesture and requests that the passenger board start it.

1. Build the passenger project and save `.pio/build/esp32-s3-devkitc-1/firmware.bin` on your phone or laptop before switching networks. Check that it came from the `passenger` folder. The driver build has the same filename.
2. In Park, alternate the mirror selector between both ends. Count at least five end positions in eight seconds, including the first. Hold it on the **passenger side** until the window ends.
3. Once the passenger LED turns green, join `5N-PassengerMirror-OTA` using the configured `AP_OTA_PASSWORD`.
4. Stay connected even if your device reports no internet access. Type **http://192.168.4.1** into the browser address bar. If the page does not open, find the gateway or router address in the Wi-Fi details and enter it after `http://`.
5. Select and upload the **passenger** `firmware.bin`.
6. After the automatic restart, check that the board reconnects and turns blue.

> **LIN power management remains active during OTA.** Keep the module powered throughout the update. With no upload in progress, the AP normally reboots after five minutes. Uploads have separate inactivity and overall request timeouts. These timers cannot keep the supply on.

## 7. Firmware layout

| File | Responsibility |
| --- | --- |
| [main.cpp](src/main.cpp) | Start LIN monitoring first, update the LED and handle serial commands |
| [passenger_mirror_sensors.h](src/passenger_mirror_sensors.h) | Pins, channel, station MAC and OTA settings |
| [passenger_mirror_sensors.cpp](src/passenger_mirror_sensors.cpp) | ADC sampling and per-axis medians |
| [mirror_sync_protocol.h](src/mirror_sync_protocol.h) | Shared packet formats and modes |
| [slave_radio.cpp](src/slave_radio.cpp) | Synchronization, telemetry and recovery |
| [lin_power.cpp](src/lin_power.cpp) | Detect activity and request power-off |
| [status_led.cpp](src/status_led.cpp) | Link and AP indication |
| [ap_ota.cpp](src/ap_ota.cpp) | Wi-Fi AP, web upload and restart |

<a id="build"></a>

## 8. Hardware and build environment

[Mirror removal and sensor wiring](../docs/installation_en.md)

The [PlatformIO configuration](platformio.ini) uses the ESP32-S3 DevKitC-1 definition, Arduino, 4 MB flash and PSRAM support.

Both boards pin the Espressif 32, Arduino core and NeoPixel versions listed in the [verified build environment](../driver/README_EN.md#verified-build-environment).

| Passenger ESP32-S3 | Connection | Direction |
| --- | --- | --- |
| GPIO6 | Horizontal sensor (H) | Analog input |
| GPIO5 | Vertical sensor (V) | Analog input |
| GPIO10 | LIN RXD | Input |
| GPIO9 | LIN SLP_N | Output |
| GPIO21 | Onboard NeoPixel RGB LED | Output |

### Match the driver configuration

- **Passenger board** — At startup, `PASSENGER_SENSOR_STA_MAC` sets the station address. This build uses `02:00:00:00:02:01`.
- **Driver board** — Enter that same address in `RIGHT_SENSOR_NODE_MAC` in the [driver configuration](../driver/src/mirror_config.h).
- **Radio channel** — Match `ESPNOW_CHANNEL` on both boards. The default is `1`.

Keep packet definitions and the protocol version identical on both boards.

### First build and USB upload

Open this folder in PlatformIO. If auto-detection picks the wrong board, specify its `upload_port`. Run these commands from the passenger folder.

```powershell
pio run
pio run --target upload
pio device monitor --baud 115200
```

Before refitting the door trim, check the radio link, voltage changes on both axes and access to the passenger AP. Disconnect USB before testing power-off and LIN wake-up.

This is a personal IONIQ 5 N installation. For other vehicles or model years, verify the connector pinout, signal behavior and external power circuit independently.
