# Hardware and pinouts — IONIQ 5 N side mirror position control

[한국어](hardware_ko.md) · **English** · [Project home](../README_EN.md)

This document combines the bill of materials, OEM-style Y harnesses and position-sensing mirror actuator wiring used in the driver controller and passenger sensor transmitter. See the [driver](README_EN.md) and [passenger](../passenger/README_EN.md) guides for operation and firmware architecture.

- [Driver module wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/driver_wiring_en.png) · [Original SVG](driver_wiring_en.svg)
- [Driver controller schematic](driver_schematic_en.svg)
- [Passenger sensor transmitter wiring diagram](https://github.com/seopol/ioniq5n-mirror/raw/refs/heads/main/driver/passenger_wiring_en.png) · [Original SVG](passenger_wiring_en.svg)
- [Passenger sensor transmitter schematic](passenger_schematic_en.svg)
- [Mirror removal and sensor wiring](../docs/installation_en.md)

Both boards were hand-built prototypes tested in this vehicle. No custom PCB was developed.

[Bill of materials (BOM)](#1-bill-of-materials-bom) · [Vehicle-side Y harnesses](#2-vehicle-side-y-harnesses) · [Position-sensing mirror actuator pinouts](#3-position-sensing-mirror-actuator-pinouts) · [Scope](#4-scope)

## 1. Bill of materials (BOM)

Quantities are for **one complete vehicle installation, including both modules**. Purchase links are provided primarily for connectors, the CAN/LIN hardware and the adapter board. Common components may be sourced by specification. Seller-listed part numbers are search references; listings and purchase options may change.

### Common components

| Component | Specification / part number | Qty | Notes |
| --- | --- | ---: | --- |
| MCU board | ESP32-S3 ZERO | 2 | One per side |
| DC-DC buck converter | Vehicle 12 V supply to 5 V | 2 | Module power |
| Fuse and holder | 500 mA | 2 | One per module supply branch |
| Resistor | 1 kΩ | 4 | Series resistors for horizontal and vertical ADC inputs; two per module |
| Capacitor | 100 nF (0.1 µF) | 4 | ADC input-to-ground filters; two per module |
| Wire, terminals, insulation and enclosures | — | As needed | Harness fabrication and door installation |

### Actuators and connectors

| Component | Specification / part number | Qty | Purchase reference |
| --- | --- | ---: | --- |
| Driver mirror actuator with integrated position sensors | Hyundai OEM `87612F2000` | 1 | OEM parts supplier |
| Passenger mirror actuator with integrated position sensors | Hyundai OEM `87622F2000` | 1 | OEM parts supplier |
| 8-pin actuator connector | `9-965382-2`, `965383-1` (seller listing) | 2 sets | [AliExpress](https://ko.aliexpress.com/item/1005013010173287.html) |
| Driver mirror switch Y harness connector | 16-pin, `1473410-1`, `1318386-1`, `1473796-1` (seller listing) | 1 male + 1 female | [AliExpress](https://ko.aliexpress.com/item/1005011802374680.html) |
| Passenger ambient-light Y harness connector | 3-pin, `1718346-1`, `1-968700-1`, `1355620-1` (seller listing) | 1 male + 1 female | [AliExpress](https://ko.aliexpress.com/item/1005008873324022.html) |

The 8-pin actuator connector was purchased as the `1set` option containing eight terminals and a locking piece. Both mating connector housings and the necessary terminals are also required for each Y harness.

### Driver-only components

| Component | Specification / part number | Qty | Purchase reference |
| --- | --- | ---: | --- |
| CAN transceiver module | 5708 CAN Pal, based on `TJA1051T/3` | 1 | [AliExpress](https://ko.aliexpress.com/item/1005010321181518.html) |

The installed module accepts a 3.3 V supply and internally boosts it to 5 V. Its added 120 Ω termination is OFF, and SLNT is connected to GND. Alternative CAN transceiver modules require separate validation.

### Passenger-only components

| Component | Specification / part number | Qty | Purchase reference / purpose |
| --- | --- | ---: | --- |
| LIN transceiver | NXP `TJA1021BT/0Z` (SO8) | 1 | [DeviceMart](https://www.devicemart.co.kr/goods/view?no=15912992) |
| Adapter board | SOIC-8 to DIP adapter board, 1.27 mm pitch (F249) | 1 | [DeviceMart](https://www.devicemart.co.kr/goods/view?no=24191) |
| PhotoMOS relay | `TLP222A` | 1 | Buck converter power control |
| Resistor | 2 kΩ | 1 | Between INH and the PhotoMOS input LED |
| Resistor | 4.7 kΩ | 1 | LIN RXD pull-up to 3.3 V |
| Capacitor | 100 nF (0.1 µF) | 1 | LIN transceiver VBAT decoupling |

The F249 adapter converts the 1.27 mm SOIC-8 lead pitch to 2.54 mm connection holes. The pin-1 dot on the actual TJA1021 used was not clearly visible, so a magnified photo of the package bevel was compared with the datasheet to identify orientation. Do not determine pin 1 solely from a generic product image or a bevel.

Datasheets: [TJA1021](https://www.nxp.com/docs/en/data-sheet/TJA1021.pdf), [TJA1051](https://www.nxp.com/docs/en/data-sheet/TJA1051.pdf).

## 2. Vehicle-side Y harnesses

Compatible mating connectors retain the original OEM connections while branching the signals required by the add-on modules. Original terminals are passed through to their corresponding positions; the signals listed below are branched. Confirm actual vehicle pin numbering and power conditions before wiring.

### Driver — D01, 16-pin driver door module (mirror switch)

- OEM connector identification: `MG655666-2` / `KET_025_16F`
- Y harness connector: the 16-pin male and female connectors listed in the BOM

| OEM pin | Vehicle circuit | Controller connection |
| :---: | --- | --- |
| 1 | PDC fuse module 7 supply | OEM passthrough only (not branched) |
| 9 | PDC fuse module 8 supply | Controller power circuit via 500 mA fuse |
| 11 | B1-CAN High | CAN transceiver CANH |
| 12 | B1-CAN Low | CAN transceiver CANL |
| 16 | GND | Common GND |

The driver board follows vehicle power. On this car I tapped **D01 pin 9**.

Four additional position sensor wires (3.3 V, GND, horizontal signal and vertical signal) were routed to the driver controller using terminals inserted into unused cavities of the OEM connector. D01 **pins 8 and 7 carry sensor power**, and **pins 6 and 5 carry sensor signals**. Choose either order within each pair. Before applying power, verify that 3.3 V, GND, H and V each match on both sides of the connector. This allows the door trim to be removed in the original manner, without disconnecting a separate sensor connector.

<img src="../docs/images/driver-switch-connector.webp" width="440" alt="D01 mirror switch connector with added sensor wires">

*D01 mirror switch connector with added sensor wires*

<img src="../docs/images/driver-t-harness.webp" width="440" alt="Driver-side branch harness for power, CAN and sensor wiring">

*Driver-side branch harness for power, CAN and sensor wiring*

### Passenger — D51, 3-pin door speaker ambient lamp

- OEM connector identification: `0-1743164-2` / `AMP_MQS(UNSEAL)_03F`
- Y harness connector: the 3-pin male and female connectors listed in the BOM

| OEM pin | Vehicle circuit | Transmitter connection |
| :---: | --- | --- |
| 1 | PDC fuse module 1 supply (constant battery supply) | Power circuit via 500 mA fuse |
| 2 | Ambient lamp LIN | LIN transceiver LIN |
| 3 | GND | Common GND |

The passenger module uses a constant battery supply. LIN activity detection and wake-up are linked to its external power-control circuit. See the passenger schematic for the detailed connections.

<img src="../docs/images/passenger-lin-power-harness.webp" width="440" alt="D51 ambient-light harness for power, LIN and ground">

*D51 ambient-light harness for power, LIN and ground*

## 3. Position-sensing mirror actuator pinouts

**Match the actuator to the table**

1. Lay the actuator **mirror mounting face down** and look at it from above.
2. Orient it so the **stamped numbers are above the connector opening**. The four terminals nearest the markings form the top (sensor) row. The four directly below form the motor row.
3. Read the table for your side from left to right. Looking at the plug from the wire side can reverse the order.

<img src="../docs/images/actuator-pin-markings.webp" width="600" alt="Stamped numbers above the actuator connector opening">

*① Eight-pin plug · ② Actuator · ③ Stamped pin numbers above the socket. Use the markings inside the yellow box to orient the actuator.*

**1, 3, 5 and 7** are stamped sensor pin numbers. On both sides, the outer two terminals in the top row carry power (3.3 V and GND) and the inner two carry position signals.

> [!TIP]
> **Find M1 using the stamped numbers.** M1 sits directly below sensor pin **1 on the driver side** and sensor pin **7 on the passenger side**. On both sides, read the bottom row from left to right as **M1 → M2 → M3 → M4**. The motor terminals are unmarked. This project uses M1–M4 to identify their positions.

> [!IMPORTANT]
> **OEM 1, 2 and 3** identify terminals on the door-to-mirror connector (D12 on the driver side). Complete the [GSW diagram and continuity checks](#required-check-before-connecting-the-motor-wires) before wiring.

🟧 The orange markers identify the motor common terminals to bridge on each side.

### Driver-side actuator (8 pins)

| Row | Far left | Inner left | Inner right | Far right |
| --- | :---: | :---: | :---: | :---: |
| **Top · Sensor** | **1**<br>GND | **3**<br>Vertical (V) | **5**<br>Horizontal (H) | **7**<br>VCC (3.3 V) |
| **Bottom · Motor** | **M1**<br>Vertical motor<br>← OEM **1** | 🟧 **M2**<br>**Vertical COM**<br>← OEM **2** | **M3**<br>Horizontal motor<br>← OEM **3** | 🟧 **M4**<br>**Horizontal COM**<br>← OEM **2** |

> [!IMPORTANT]
> **COMM bridge · M2–M4**
>
> **Join both COM terminals, then connect the pair to OEM wire 2.**

### Passenger-side actuator (8 pins)

| Row | Far left | Inner left | Inner right | Far right |
| --- | :---: | :---: | :---: | :---: |
| **Top · Sensor** | **7**<br>VCC (3.3 V) | **5**<br>Horizontal (H) | **3**<br>Vertical (V) | **1**<br>GND |
| **Bottom · Motor** | **M1**<br>Vertical motor<br>← OEM **3** | 🟧 **M2**<br>**Vertical COM**<br>← OEM **2** | 🟧 **M3**<br>**Horizontal COM**<br>← OEM **2** | **M4**<br>Horizontal motor<br>← OEM **1** |

> [!IMPORTANT]
> **COMM bridge · M2–M3**
>
> **Join both COM terminals, then connect the pair to OEM wire 2.**

> [!NOTE]
> **Passenger sensor wiring and firmware correction**
>
> On my car the sensor supply polarity and horizontal and vertical connections differed from the original plan. I checked the readings and corrected the input mapping and voltage directions in firmware. The mirror now operates normally. I did not record the exact final pin assignment, so use the table above as your wiring reference.
>
> **Keep the sensor supply terminals separate from the signal outputs.** Verify pin 7 (3.3 V) and pin 1 (GND) before applying power. Once power and signal wires are correctly grouped, you can correct swapped axes or reversed voltage directions in firmware without reopening the mirror.
>
> If needed, use the [passenger sensor sniffer](passenger_sensor_sniffer/README_EN.md) while moving one axis at a time with the factory controls. Follow the [firmware correction guide](README_EN.md#passenger-feedback).

### Required check before connecting the motor wires

> [!WARNING]
> **OEM 1, 2 and 3 refer to the terminals of the outside mirror unit connector (D12 on the driver side)** that you unplug between the door and the mirror when removing the assembly. Do not count positions from the left on the original three-pin actuator plug or use the numbers on the D01 mirror switch connector or the new eight-pin actuator.

Identify all three motor wires **before cutting any wires or removing the original connector from the harness**.

1. Consult both the wiring diagram and the connector view in Hyundai’s Global Service Way (GSW) for the vehicle’s model year, equipment and side being serviced.
2. Check whether the drawing shows the mating face or the wire-entry side. Match the latch and housing to the actual connector. Record the locations and functions (VER, COMM, HOR) of terminals 1, 2 and 3.
3. Follow the vehicle service procedure to isolate power. Unplug both the door-to-mirror connector and the original three-pin actuator plug. Verify that the wires under test are de-energized.
4. Use a multimeter in continuity mode to trace each of terminals 1, 2 and 3 on the **mirror-side harness** to the original three-pin actuator plug. Label each wire with its OEM terminal number and function.
5. Compare the labels with the motor terminals in the bottom row of the corresponding table above. Wire colors and photos alone are insufficient. **Proceed only if the diagram, continuity checks and table agree.**

The two tables document the vehicle and actuators used for this build.

I kept the original three-pin connector for future use. About 4 cm behind it, I soldered branches onto the three motor wires and ran roughly 8 cm of wire from each splice to the new eight-pin connector. I also added four position sensor wires to the new connector. The vehicle-side Y-harnesses plug into the OEM connectors. The work inside each mirror requires soldering and sensor wiring.

<img src="../docs/images/original-3pin-motor-connector.webp" width="440" alt="Original three-pin motor connector after actuator removal">

*Original three-pin motor connector after actuator removal*

<img src="../docs/images/8pin-position-sensing-actuator.webp" width="440" alt="Eight-pin connector and position-sensing actuator">

*Eight-pin connector and position-sensing actuator*

### Sensor wiring to MCU GPIOs

| Connection | Driver ESP32-S3 | Passenger ESP32-S3 |
| :---: | :---: | :---: |
| Sensor supply (marked 7) | 3.3 V | 3.3 V |
| Sensor ground (marked 1) | GND | GND |
| Horizontal signal (marked 5) | GPIO5 | GPIO6 |
| Vertical signal (marked 3) | GPIO6 | GPIO5 |

Each axis uses a 1 kΩ series resistor and 100 nF filter as shown in the schematics. Note that the ADC GPIO assignments differ between the driver and passenger modules.

## 4. Scope

This document records a personal DIY hardware installation. It does not certify compatibility with other vehicles, model years, trims or actuators, nor does it constitute automotive electrical or functional safety certification. Verify the actual vehicle and actuator pins and voltages, power-off and recovery behavior, wiring insulation and mechanical clearance before installation.
