# Passenger sensor sniffer

[한국어](README.md) · **English** · [Project home](../../README_EN.md) · [Pinouts](../../driver/hardware_en.md) · [Sensor calibration](../README_EN.md#passenger-feedback)

**This tool is optional.** Use it if the passenger mirror responds correctly to the factory adjustment pad but moves the wrong way under automatic control or fails to return to a saved position.

Move the mirror one axis at a time. Watch which reading changes and whether it rises or falls. If horizontal and vertical are swapped, check the signal wires or GPIO assignments. If only the direction is reversed, check the [expected readings and firmware settings](../README_EN.md#passenger-feedback).

> The readings alone cannot establish supply polarity. If you suspect a wiring error, disconnect power and compare the actual 3.3 V and ground connections with the [actuator pinout](../hardware_en.md).

A spare ESP32-S3 SuperMini connected to your PC over USB listens to readings the passenger module sends to the driver controller. Leave both installed boards on their existing firmware.

## Getting started

1. Open this `passenger_sensor_sniffer` folder as a separate PlatformIO project in VS Code. Check the [radio settings](#radio-settings) first.
2. Connect the spare board to the PC with a USB data cable. It needs no connection to the vehicle wiring.
3. Select `esp32-s3-supermini` and run **Upload**. If several serial devices are connected, set `upload_port` and `monitor_port` in [platformio.ini](platformio.ini).
4. Open **Monitor** at **115200 baud**.
5. Power up the vehicle and leave both installed boards in normal radio operation. Exit the driver OTA access point first, as it suspends ESP-NOW.
6. Use the factory adjustment pad to move the passenger mirror left, right, up and down. Check the readings after each movement.

If the port does not appear on the first upload, hold **BOOT** while plugging in USB, release it and retry. After uploading, press **RESET** if needed and reopen the monitor on the newly enumerated port.

## Reading the output

```text
Passenger mirror sensor sniffer - RX ONLY
Channel=1  Passenger=02:00:00:00:02:01
IDLE    H=1.800V  V=1.650V  seq=123
```

| Field | Meaning | What to look for |
| --- | --- | --- |
| `IDLE` | Standby | A reading about every half second. |
| `ACTIVE` | Fast sensor updates | The display refreshes up to 10 times per second. |
| `H` | Horizontal | Changes with left/right movement. The passenger board reads GPIO6. |
| `V` | Vertical | Changes with up/down movement. The passenger board reads GPIO5. |
| `seq` | Sample sequence number | A new number means a fresh measurement arrived, even when the voltage stayed the same. |

`H=1.800V` means the horizontal sensor reads 1.800 volts. In `V=1.650V`, the first **V** means **vertical** and the last **V** means **volts**.

The monitor updates a single line in place. Use a terminal at least 80 columns wide. Errors and waiting messages appear on separate lines. To log one line per displayed sample with the receive time and integer millivolts, set `UPDATE_IN_PLACE` to `false` in [sniffer_config.h](include/sniffer_config.h) and rebuild.

- `[INVALID]` means the sender flagged that axis as invalid. The raw millivolt value is still shown.
- `[WAIT]` means no fresh sample was observed for three seconds. The display does not repeat stale readings as new data.

The sniffer preserves zero and unusually high readings. A valid flag alone cannot prove that a sensor is healthy. The sniffer can also miss a frame that the driver board received.

## Radio settings

All three configurations refer to **one passenger station MAC** and share a channel. This build uses `02:00:00:00:02:01` on channel `1`.

- **[Passenger sensor transmitter](../../passenger/src/passenger_mirror_sensors.h)** — `PASSENGER_SENSOR_STA_MAC` sets its own station address at startup. Set the channel with `ESPNOW_CHANNEL`.
- **[Driver controller](../src/mirror_config.h)** — `RIGHT_SENSOR_NODE_MAC` identifies the passenger board. Set the channel with `ESPNOW_CHANNEL`.
- **[Sniffer](include/sniffer_config.h)** — `PASSENGER_MAC` filters frames by sender. Set the channel with `WIFI_CHANNEL`.

Leave the driver and sniffer boards’ own MAC addresses unchanged. For an existing installation, copy the passenger address and channel into the sniffer configuration and flash only the spare board.

### Reception and compatibility

- The application uses protocol v2. This is separate from the ESP-NOW frame version used by Arduino 2.0.17.
- The parser extracts readings from `MirrorSyncSampleAck` in Idle and `MirrorSyncSensor` in Active. AP handoff messages are excluded.
- Keep [mirror_sync_protocol.h](include/mirror_sync_protocol.h) aligned with the installed boards if their packet layout changes.
- The project uses the `esp32-s3-devkitc-1` board definition, a 4 MB partition layout and native USB CDC. It needs neither external PSRAM nor a particular LED pin.

The sniffer uses promiscuous reception in `WIFI_MODE_NULL`. It does not initialize ESP-NOW, pair, transmit, join or scan Wi-Fi networks, or change its MAC. The callback passes decoded values to the main loop for USB output.

## Validation and limitations

The builder verified reception and checked both axes and voltage directions on an IONIQ 5 N. The sniffer displays the ADC medians transmitted by the passenger board. It has no direct electrical connection to the sensors.

Run the host parser tests with:

```powershell
python test/run_host_tests.py --compiler C:/path/to/zig.exe
```

The tests cover Idle and Active field offsets, unicast frames, axis separation, zero readings, invalid lengths and senders, duplicate samples and sequence wraparound.

See Espressif’s [ESP-NOW frame format](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/network/esp_now.html) and [ESP32-S3 sniffer mode](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32s3/api-guides/wifi.html#wi-fi-sniffer-mode).
