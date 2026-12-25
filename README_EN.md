# IONIQ 5 N – Automatic Reverse Mirror Tilt & Position Memory

[한국어](README.md) · **English** · [Changelog](CHANGELOG.md#en)

[In-car demonstration](#in-car-demonstration) · [First installation](#first-installation) · [User guide shortcuts](#user-guide-shortcuts) · [Which project do I need?](#which-project-do-i-need) · [Hardware references](#hardware-references)

A DIY side mirror retrofit for the Hyundai IONIQ 5 N that adds automatic reverse mirror tilt (mirror dip) and position memory. The system uses the factory mirror selector and reverse gear to move both mirrors to saved positions. The driver-side controller sends direction commands over CAN to the factory mirror module, using position sensor feedback from both actuators for precise return to saved positions.

## In-car demonstration

https://github.com/user-attachments/assets/e658d20d-c736-4db8-bc49-999fe01c94b4

> **Demo note** — I increased the horizontal travel beyond my usual setting so you can clearly see both horizontal and vertical movement. You can adjust and save the normal and reverse positions separately.

[View or download the original video (MP4 · 21 s, silent)](docs/media/ioniq5n-mirror-auto-tilt-demo.mp4)

## User guide shortcuts

- [Save and change mirror positions by profile](driver/README_EN.md#saving-and-changing-mirror-positions-by-profile)
- [Run automatic calibration](driver/README_EN.md#6-automatic-calibration-and-diagnostics)
- [Enter AP mode and update the firmware](driver/README_EN.md#7-web-settings-and-ota-updates)
- [Safety controls and fault handling](driver/README_EN.md#8-safety-controls-and-fault-handling)
- [Troubleshooting and diagnostics](driver/README_EN.md#11-troubleshooting)

## Key technologies and design features

- **Closed-loop position control** — The driver-side ESP32 compares the measured sensor voltages from both mirrors with their saved targets to reduce return-position errors over repeated cycles. The OEM mirror control module drives the motors in response to CAN direction commands and receives no position feedback.
- **Hardware-timed CAN transmission** — A hardware timer assigns evenly spaced transmission slots to the two mirrors in turn. This reduces the chance that the OEM module will miss commands arriving in bursts and gives both mirrors a consistent drive cadence.
- **Adaptive lead stop learning and automatic calibration** — The controller stops sending commands before the mirror reaches its target to account for the OEM module’s response delay and the travel that continues after the last command. Calibration measures how early to stop in each direction. The controller refines those offsets using the stopping errors it observes over repeated moves.
- **Clock synchronization and low-power scheduling over ESP-NOW** — A custom protocol lets the two ESP32 boards account for the difference between their clocks and agree on the next exchange time. Keeping the radios awake only when needed reduces power consumption and heat buildup inside the sealed enclosures.
- **LIN-based power management** — A hardware pulse counter monitors LIN traffic on the factory door speaker’s ambient-light circuit. After a period of inactivity, an external circuit cuts power to the passenger module. New LIN activity restores power.
- **OEM-compatible Y-harnesses** — Plug-in harnesses tap power and signals between the factory connectors. This minimizes changes to the vehicle wiring and makes servicing the modules or restoring the original wiring easier.

## Which project do I need?

Open each folder separately in PlatformIO. The first two run in the car. The third is an optional diagnostic tool.

| Folder | What it does |
| --- | --- |
| [driver](driver/README_EN.md) | Controls both mirrors, stores profiles, runs calibration and hosts the settings and recovery pages. |
| [passenger](passenger/README_EN.md) | Sends position readings over ESP-NOW and uses ambient-light LIN activity to manage power. |
| [driver/passenger_sensor_sniffer](driver/passenger_sensor_sniffer/README_EN.md) | Displays passenger sensor readings on a PC using a third ESP32-S3 in receive-only mode. |

## First installation

1. Check the [parts list and pinouts](driver/hardware_en.md). Pay particular attention to the viewing direction and the motor common terminals that must be bridged on each side.
2. Follow the [Mirror removal and sensor wiring](docs/installation_en.md) guide to replace the actuators and route the sensor wires through the folding pivots.
3. Follow the [driver setup guide](driver/README_EN.md). Both projects must reference the same passenger station MAC address and radio channel. Replace the example Wi-Fi passwords before installation. Keep your personal passwords out of commits.
4. Build and upload each project to its own board. Check manual movement and sensor response before refitting the door trim.
5. Start with both mirrors [near the middle of their travel](driver/README_EN.md#calibration-start) so they have room to move in all four directions during calibration.

> **Why does the passenger board switch off?** Only an always-on supply was available at the passenger door on this build. In vehicle tests, the door speaker’s ambient-light LIN traffic stopped within two minutes of switching off and locking the car. To reduce battery drain, the module requests power-off after five seconds without LIN activity. New traffic wakes it. See the [bench and vehicle checks](driver/README_EN.md#lin-test).

## Hardware references

| Document | English | 한국어 |
| --- | --- | --- |
| Mirror disassembly and wiring | [Installation](docs/installation_en.md) | [설치 안내](docs/installation_ko.md) |
| Parts, harnesses and pinouts | [Hardware guide](driver/hardware_en.md) | [제작 문서](driver/hardware_ko.md) |
| Driver controller | [Schematic](driver/driver_schematic_en.svg) | [회로도](driver/driver_schematic_ko.svg) |
| Passenger module | [Schematic](passenger/passenger_schematic_en.svg) | [회로도](passenger/passenger_schematic_ko.svg) |

This is a personal DIY build for one IONIQ 5 N. Compatibility with other vehicles and model years has not been verified. The system has no automotive safety certification.

## Copyright and terms of use

Copyright © 2026 seopol · [Original repository](https://github.com/seopol/ioniq5n-mirror) · [Full terms](LICENSE)

Personal, noncommercial use and personal DIY builds and modifications are permitted. When redistributing original or modified versions for noncommercial purposes, include the terms and credit the original author, project title and original repository URL. Keep all existing copyright notices visible.

**Commercial use, including manufacturing or selling products, requires prior permission from the copyright holder.** The project is provided without warranty. Liability is limited to the extent permitted by applicable law.
