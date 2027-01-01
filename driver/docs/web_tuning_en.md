# Driver web tuning

[한국어](web_tuning.md) · [Driver controller](../README_EN.md) · [Automatic calibration](auto_tune_en.md)

[Enter the driver AP in Park](../README_EN.md#7-web-settings-and-ota-updates), connect to `5N-DriverMirror-OTA` and open [settings](http://192.168.4.1). The recovery AP in Neutral handles firmware uploads only.

## Saving and applying settings

Movement settings contain three timings, eight directional lead stop offsets and three movement thresholds. Learning settings contain the overshoot and undershoot thresholds, consecutive observation count and step size. Saving one group preserves the other. Restart after saving.

At boot, valid values in `mirrorTune/values` take precedence over the defaults. The current format is version 3. When reading versions 1 or 2, the controller preserves existing fields and supplies defaults for missing ones. The initial movement threshold defaults to **32 mV**. [Automatic calibration](auto_tune_en.md) can change it based on measured travel.

## Defaults and allowed ranges

| Parameter | Default | Range |
| --- | --- | --- |
| Alternating CAN slot | 65 ms | 21–500 ms |
| Settling after initial movement | 195 ms | 1–2000 ms |
| Wait after correction | 20 ms | 1–1000 ms |
| Lead stop offsets by side, axis and voltage direction | 32 mV each | 0–1500 mV |
| Skip initial movement | 32 mV | 0–3100 mV |
| Skip correction | 9 mV | 0–3099 mV |
| One-frame correction limit | 27 mV | 1–3100 mV |
| Overshoot and undershoot thresholds | 9 mV each | 0–3100 mV |
| Consecutive observations | 3 | 1–255 |
| Learning step | 4 mV | 1–1000 mV |

The correction skip threshold must be below the one-frame limit. In milliseconds, the timings must satisfy `2 × settling delay + 2 × post-correction delay + 8 × slot interval < 12000`.

## CAN timing

The default slot is **65 ms**. Slots alternate between the two mirrors, so each mirror gets a transmission opportunity every **130 ms (65 ms × 2)**. A single moving mirror keeps the same interval. This setting produced the fastest mirror movement in repeated tests on the developer’s vehicle.

The best interval may vary slightly with the vehicle and operating conditions. If movement is uneven or slow, start at 65 ms and increase the slot duration in small steps to find the fastest setting that still gives consistent movement. **We recommend avoiding slot durations of 50 ms or less.**

Calibration uses the selected slot duration and does not search for the best interval. Changing the interval can affect travel per frame and how far the mirror moves after commands stop. **We recommend running calibration again after changing the slot duration.**

## Interpreting the controls

The goal is to land within tolerance on the first movement of each axis. Learning adjusts when the next movement stops. Final correction addresses any remaining error after settling.

- **Initial movement** — Skip it when the absolute starting error is at or below the threshold. A threshold of zero skips only an exact match.
- **Final correction** — With default settings, an absolute error up to 9 mV needs no correction. Above 9 through 27 mV, send one frame. Above 27 mV, send two.
- **Lead stop learning** — Enabled by default. Repeated errors beyond the corresponding threshold in the same direction adjust the offset. Overshoot increases the offset to stop earlier. Undershoot reduces it.

## Reset options

- **Restore tuning defaults** resets movement and learning parameters.
- **Reset learning** clears learned adjustments and consecutive counts, preserving the enable flag, tuning and saved positions.
- **Reset saved positions** sets both axes on both mirrors to 1.2 V for the driving and reverse views of P1 and P2. This voltage may differ from the mechanical center.
- **Erase driver NVS** clears the entire default NVS partition on the driver board and restarts it. To clear positions alone, use the previous option.

[Web page](../src/web/ap_web.cpp) · [AP requests](../src/web/ap_ota.cpp) · [Defaults and validation](../src/storage/mirror_tuning.cpp) · [Control settings](../src/mirror_config.h)
