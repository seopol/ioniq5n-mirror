# Mirror disassembly and sensor wiring

[한국어](installation_ko.md) · **English** · [Project home](../README_EN.md) · [Pinouts](../driver/hardware_en.md)

The factory mirror module still drives the motors. Each ESP32 reads the position of the mirror on its own door, so the four new wires from each mirror stay on that side of the car.

Review the [parts list, pinouts and build photos](../driver/hardware_en.md) first. These notes describe one vehicle. Follow the service information for your model year when disconnecting power and removing trim.

[Lower cover of the triangular mirror base](#lower-cover-of-the-triangular-mirror-base) · [Replacing the actuator](#replacing-the-actuator) · [Routing four sensor wires through the folding pivot](#routing-four-sensor-wires-through-the-folding-pivot) · [Inline connectors for servicing the mirrors and door trim](#inline-connectors-for-servicing-the-mirrors-and-door-trim) · [Door connections and checks before refitting the trim](#door-connections-and-checks-before-refitting-the-trim)

## Lower cover of the triangular mirror base

Find the photo of the lower cover being removed in [this external repair post (Korean)](https://blog.naver.com/8272cck/223229527973). Look for the thin flat-blade screwdriver on the right side of the photo.

This blog is provided as a reference to help readers familiarize themselves with the IONIQ 5 side mirror assembly before starting work. It appears to be operated by a specialist side mirror repair shop. Neither the shop nor the blog is affiliated with this project.

Twisting the blade just under the exposed edge can leave visible dents. On this car, I checked the wiring and retainers, slid the blade far enough through the opening shown to reach the inside of the cover, then gently levered it upward. Stop and check the retainers if you cannot see where the tip rests or the cover resists.

## Replacing the actuator

Record the side and wire orientation before disconnecting the original three-pin motor connector. Apart from the connector, the position-sensing actuators used on this car are identical in external shape to the original motor-only actuators, so they fit easily without mechanical modification. The vehicle-side harnesses plug into the factory connectors. I kept the original three-pin connector for future use. About 4 cm behind it, I soldered branches onto the three motor wires and ran roughly 8 cm of wire from each splice to the new eight-pin connector. I also added four position sensor wires to the new connector. See the [actuator pinouts](../driver/hardware_en.md#3-position-sensing-mirror-actuator-pinouts).

The common terminals differ between sides. Check the viewing direction and the correct row in the [pinout table](../driver/hardware_en.md). The circled numbers in the photos identify parts only.

## Routing four sensor wires through the folding pivot

Bundle the wires together **only where they pass through the vertical pivot**. A separate round bundle can ride over the factory loom and create a bulge that catches inside the narrow passage. Laying the wires side by side spreads them around the loom.

![Four wires laid flat, curved around the factory loom and protected with an outer tape wrap](pivot-wiring_en.svg)

*Conceptual cross-section. Dimensions and pin order are not shown.*

1. Remove the factory cloth and foam tape along the pivot section. Leave the wire insulation intact.
2. Lay four 0.3 mm² sensor wires side by side without twisting or crossing them.
3. Hold them together with thin insulating tape to form a flat ribbon.
4. Run the ribbon lengthwise along the factory loom. Curve it across its width to follow the loom’s circumference.
5. Check the entire section for crossed wires and local bulges.
6. Wrap the combined loom in Tesa automotive harness tape to protect it against abrasion.
7. Feed the finished loom through the vertical pivot. Outside the pivot, the sensor wires can run separately.
8. Before reassembly, check the full folding and unfolding travel for tension, pinching, chafing and increased resistance.
9. **Leave enough slack and clearance wherever the harness moves as the mirror folds and unfolds.** Route the harness so it moves freely without rubbing against the walls of the passage. **Over time, repeated rubbing and strain can break a conductor or wear through the insulation, causing an open circuit or a short circuit.**

## Inline connectors for servicing the mirrors and door trim

### Removing either mirror

On each side, consider fitting a four-pin inline connector **about 15 cm along the sensor wires from the mirror assembly** toward the door. Unplugging it lets you take the mirror to a workbench while leaving the sensor wiring in the door. Secure the connector within reach outside the folding pivot and leave enough slack to avoid tension.

### Removing the door trim

- **Driver side.** I routed all four sensor wires through vacant cavities in the factory D01 connector. Unplugging D01 as usual also disconnects the sensor wires.
- **Passenger side.** I kept the sensor wires separate from the factory connector. With this arrangement, I recommend **a second four-pin connector between the door and the trim panel**, in addition to the one near the mirror. Place it within reach as soon as you pull the panel slightly away from the door. You can then remove the panel without disturbing the mirror wiring.

The driver-side approach would also work on the passenger side. At the time of the build, the matching parts cost about KRW 40,000 for a pack of ten, so I skipped that option.

## Door connections and checks before refitting the trim

On the driver side, you can choose the order within each D01 pair. Before applying power, check that 3.3 V, GND, horizontal and vertical each match across the connector. On the passenger side, D51 supplies power and the LIN signal. Connect the sensor wires to the passenger board.

1. Follow the [first checks in the car](../driver/README_EN.md#first-checks-in-the-car) before refitting the trim.
2. Check [passenger sensor axes and voltage trends](../driver/README_EN.md#passenger-feedback) with the manual controls before testing automatic movement.
3. Disconnect USB power for the [power-off and wake-up checks](../driver/README_EN.md#lin-test).
