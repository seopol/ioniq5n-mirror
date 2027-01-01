# IONIQ 5 N Side Mirror Position Control

[한국어](README.md) · **English** · [Changelog](CHANGELOG.md#en)

[Project setup](#which-project-do-i-need) · [Wiring diagrams](#wiring-diagrams) · [How it works](#how-it-works) · [In-car demo](#in-car-demonstration) · [Compatibility](#vehicle-compatibility) · [User guides](#user-guide-shortcuts) · [Installation scope](#installation-scope) · [First installation](#first-installation) · [Hardware](#hardware-references)

I built this system for an IONIQ 5 N without factory mirror memory. The original mirror selector lets you choose between two profiles. Each stores a driving view and a reversing view for both mirrors.

The factory switches and motor drive circuits stay in place. Position sensors let the controller check where each mirror actually stops.

## Which project do I need?

Install one ESP32-S3 inside each front door. **Each board runs its own firmware.** Open the folders separately in PlatformIO.

| Folder | What it does |
| --- | --- |
| [driver](driver/README_EN.md) | Driver controller · Controls both mirrors, stores profiles, runs calibration and hosts the settings and recovery pages. |
| [passenger](passenger/README_EN.md) | Passenger sensor transmitter · Sends position readings over ESP-NOW and uses ambient-light LIN activity to manage power. |

[![Mirror commands and position feedback between the two doors](driver/docs/mirror-system_en.svg)](driver/docs/mirror-system_en.svg)

**Optional [passenger sensor diagnostic tool](driver/passenger_sensor_sniffer/README_EN.md)**

If the passenger mirror moves in an unexpected direction after installation, use a spare ESP32-S3 to view its sensor readings and check the wiring and direction settings. You can skip this step if the mirror works as expected.

## Wiring diagrams

Select a title or preview to open the full-resolution PNG. Click to zoom on a computer or pinch to zoom and drag on a phone.

| **[View the driver controller wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_en.png)** | **[View the passenger sensor transmitter wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png)** |
| :---: | :---: |
| [![Driver controller wiring diagram](driver/driver_wiring_en.svg)](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_en.png) | [![Passenger sensor transmitter wiring diagram](driver/passenger_wiring_en.svg)](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png) |
| [Original SVG](driver/driver_wiring_en.svg) | [Original SVG](driver/passenger_wiring_en.svg) |

## How it works

Move the selector toward the driver’s door for **Profile 1 (P1)** or toward the passenger door for **Profile 2 (P2)**. Center it to turn off automatic control. Each profile stores separate driving and reversing positions for both mirrors.

For example, use Profile 1 for everyday driving. Set the driving view in Profile 2 a little lower so you can see the rear wheels as you drive forward. On a tight spiral ramp in an older underground garage, this makes it easier to judge the gap between a rear wheel and the curb.

The driver controller reads its own mirror’s sensors directly and receives the passenger readings wirelessly. It compares both positions with their targets and sends direction commands over CAN. Each door’s factory module drives its own mirror.

**The target can change while the mirrors are moving.** When a gear or profile change calls for a different view, the controller starts tracking the new target from the current position without waiting for the previous move to finish.

## Key technologies and design features

- **Closed-loop position control** — The original actuators on this car had no position sensors. I replaced both with position-sensing actuators and retained the factory motor circuits. The driver ESP32 compares each axis voltage with its stored target and adjusts CAN direction commands to reduce return errors over repeated cycles.
- **Hardware-timed alternating CAN transmission** — A hardware timer schedules each side in turn, independently of position calculations. This keeps commands from piling up and preserves the same interval per mirror even when only one is moving.
- **Adaptive lead stop learning and automatic calibration** — The controller stops sending commands before the mirror reaches its target to account for the OEM module’s response delay and the travel that continues after the last command. Calibration measures how early to stop in each direction. The controller refines those offsets using the stopping errors it observes over repeated moves.
- **Clock synchronization and low-power scheduling over ESP-NOW** — A custom protocol lets the two ESP32 boards account for the difference between their clocks and agree on the next exchange time. Keeping the radios awake only when needed reduces power consumption and heat buildup inside the sealed enclosures. In a sealed enclosure, readings from the ESP32’s internal temperature sensor were substantially lower than with continuous radio reception.
- **LIN-controlled power** — Only constant battery power was available in the passenger door. A hardware pulse counter monitors the factory speaker lighting circuit. When LIN activity stops, an external circuit cuts power to the buck converter and restores it when traffic resumes. After shutdown, the meter I used displayed zero standby current.
- **Manual override and recovery** — Manual input takes priority. The controller stops sending movement commands if sensor data becomes invalid. After CAN or wireless communication recovers, it checks the current gear and sensor readings before resuming or retrying a move under the [recovery rules](driver/README_EN.md#8-safety-controls-and-fault-handling).
- **Web settings and over-the-air updates** — Use the factory selector to enter access point (AP) mode. From a phone or laptop, adjust settings, schedule calibration, review results and check the event log. Both boards support wireless firmware updates with the door trim in place.
- **OEM-compatible Y-harnesses** — Plug-in harnesses tap power and signals between the factory connectors. This minimizes changes to the vehicle wiring and makes servicing the modules or restoring the original wiring easier.

## In-car demonstration

**Daily use** — I use this version in my car. ESP-NOW and CAN communication, profile changes, reverse tilt and repeated returns have all worked reliably in daily use.

https://github.com/user-attachments/assets/68f6cbd0-5181-44f2-9ed0-e0444786dafa

> **Demo note** — I increased the horizontal travel beyond my usual setting so you can clearly see both horizontal and vertical movement. You can adjust and save the normal and reverse positions separately.

[Download the demo (MP4 · 21 s, silent)](docs/media/ioniq5n-mirror-auto-tilt-demo.mp4)

## Vehicle compatibility

I installed and tested this system on a **2025 IONIQ 5 N**. Other model years of the same generation may also work if their door electronics and CAN messages match.

The standard IONIQ 5 from model year 2025 appears to use a similar arrangement with separate door controllers. It may work as built or require adjustments to the CAN frames in the firmware. I have tested only the vehicle listed above.

## User guide shortcuts

- [Save and change mirror positions by profile](driver/README_EN.md#saving-and-changing-mirror-positions-by-profile)
- [Run automatic calibration](driver/README_EN.md#6-automatic-calibration-and-diagnostics)
- [Enter AP mode and update the firmware](driver/README_EN.md#7-web-settings-and-ota-updates)
- [Safety controls and fault handling](driver/README_EN.md#8-safety-controls-and-fault-handling)
- [Troubleshooting and diagnostics](driver/README_EN.md#11-troubleshooting)

## Installation scope

Remove both front door trim panels and mirror assemblies, then fit position-sensing actuators. Plug-in Y-harnesses tap power and signals **without cutting the vehicle-side wiring**.

Inside each mirror, retain the three-pin plug and solder branches from the three motor wires to the new eight-pin connector leads. Run four sensor wires to the board in the same door. ESP-NOW links the doors wirelessly.

## First installation

1. Check the [parts list and pinouts](driver/hardware_en.md). Pay particular attention to the viewing direction and the motor common terminals that must be bridged on each side.
2. Follow the [Mirror removal and sensor wiring](docs/installation_en.md) guide to replace the actuators and route the sensor wires through the folding pivots.
3. Follow the [driver setup guide](driver/README_EN.md#configure-both-boards-and-upload-over-usb). Both projects must reference the same passenger station MAC address and radio channel. Replace the example Wi-Fi passwords before installation. Keep your personal passwords out of commits.
4. Build and upload each project to its own board. Follow the [first checks in the car](driver/README_EN.md#first-checks-in-the-car) before refitting the door trim.
5. Start with both mirrors [near the middle of their travel](driver/README_EN.md#calibration-start) so they have room to move in all four directions during calibration.
6. With the car safely parked, run [automatic calibration](driver/README_EN.md#6-automatic-calibration-and-diagnostics) and review the results.
7. [Save both views for each profile](driver/README_EN.md#saving-and-changing-mirror-positions-by-profile), then check automatic movement and return.

Before bench testing the passenger module, review the [LIN and power supply checks](driver/README_EN.md#lin-test).

## Hardware references

| Document | English | 한국어 |
| --- | --- | --- |
| Mirror disassembly and wiring | [Installation](docs/installation_en.md) | [설치 안내](docs/installation_ko.md) |
| Parts, harnesses and pinouts | [Hardware guide](driver/hardware_en.md) | [제작 문서](driver/hardware_ko.md) |
| Driver controller wiring diagram | [Driver wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_en.png) | [운전석 연결도](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_ko.png) |
| Passenger sensor transmitter wiring diagram | [Passenger wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png) | [보조석 연결도](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_ko.png) |
| Driver controller schematic | [Schematic](driver/driver_schematic_en.svg) | [회로도](driver/driver_schematic_ko.svg) |
| Passenger module schematic | [Schematic](passenger/passenger_schematic_en.svg) | [회로도](passenger/passenger_schematic_ko.svg) |

This is a personal DIY build for one IONIQ 5 N. Compatibility with other vehicles and model years has not been verified. The system has no automotive safety certification.

## Copyright and terms of use

Copyright © 2026 seopol · [Original repository](https://github.com/seopol/ioniq5n-mirror) · [Full terms](LICENSE)

Personal, noncommercial use and personal DIY builds and modifications are permitted. When redistributing original or modified versions for noncommercial purposes, include the terms and credit the original author, project title and original repository URL. Keep all existing copyright notices visible.

**Commercial use, including manufacturing or selling products, requires prior permission from the copyright holder.** The project is provided without warranty. Liability is limited to the extent permitted by applicable law.
