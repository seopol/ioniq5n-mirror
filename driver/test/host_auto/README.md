# Automatic mirror calibration host checks

Run `python test/host_auto/run_tests.py --compiler <zig.exe>` from the project root.
The runner compiles sequentially with C++17 and `-Wall -Wextra -Werror`.
Add `--regression` to include the existing profile, AP reservation, learning and tuning suites.
`check_page.py` with the same argument calls the production `mirrorWebSendRoot` renderer
and checks forms, tuning inputs, anchors and the mobile viewport. Generated artifacts
are kept in `.pio/host-auto`.

These tests execute production analysis, storage, learning generation, calibration
engine, AP form and CAN-slot/controller code with hardware/NVS stubs. They check
the complete successful trial sequence and cancellation/fault paths. They do not
measure actual RF/ADC latency, motor response, flash reliability or mobile rendering.
See `docs/auto_tune.md` for implementation and board validation.

The production analysis, storage and engine now live in `src/calibration/auto_tune.cpp`.
`fixture.h` supplies no-op hardware adapters for analysis/storage/web-only tests;
`engine_test.cpp` supplies its own simulated motor and sensor adapters. No test-only
preprocessor branches were added to the production implementation.

All web rendering and settings handlers now live in `src/web/ap_web.cpp`.
Web/tuning tests include this same consolidated source; the HTML check no longer
extracts function bodies from `ap_ota.cpp`.
