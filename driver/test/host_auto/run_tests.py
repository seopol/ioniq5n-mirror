"""Sequential host checks of production sources; hardware/flash are replaced only.

Example: python test/host_auto/run_tests.py --compiler C:/tools/zig.exe
"""
import argparse
import os
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--compiler", required=True, help="zig.exe or a native C++ compiler")
parser.add_argument("--regression", action="store_true", help="also run the existing profile/AP/learning/tuning suites")
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
output = root / ".pio" / "host-auto"
output.mkdir(parents=True, exist_ok=True)
os.environ.setdefault("ZIG_GLOBAL_CACHE_DIR",str(root / ".pio/zig-global-cache"))
os.environ.setdefault("ZIG_LOCAL_CACHE_DIR",str(root / ".pio/zig-local-cache"))
compiler = Path(args.compiler)
command = [str(compiler)] + (["c++"] if compiler.stem == "zig" else [])
common = ["-std=c++17", "-Wall", "-Wextra", "-Werror"]
profiles = root / "test/host_profiles/stubs"
web = root / "test/host_tuning/stubs"
auto = root / "test/host_auto/stubs"
suites = [
    ("candidate", [auto, profiles], [[]]),
    ("analysis", [auto, profiles], [[]]),
    ("single_pulse", [auto, profiles], [[]]),
    ("storage", [auto, profiles], [[]]),
    ("web", [web, auto, profiles], [[]]),
    ("control", [profiles], [[]]),
    ("engine", [auto, profiles], [[case] for case in (
        "inactive", "success", "success140", "success500", "asymmetric", "pre_retry", "pre_fail",
        "post_retry", "post_fail", "sensor_invalid", "range_recovers", "range_no_packet", "range_same_seq",
        "sync_sample", "first_tx_failure", "right_tx_failure", "delayed_radio", "slow_storage", "pending_tx",
        "gear_late", "gear_gap", "gear_missing", "backlash", "park_cancel", "user_cancel", "bus_failure", "fast_bus_recovery",
        "hot", "tx_failure", "radio_loss", "radio_retry", "no_motion", "right_no_motion", "storage_failure",
        "late_failure", "boundary_failure", "pending_cancel", "right_post_radio_loss", "sample_retry", "terminal_retry")]),
]
for name, includes, cases in suites:
    exe = output / (name + (".exe" if os.name == "nt" else ""))
    flags = ["-DPROFILE_TEST_PRECISE_SLOTS"] if name == "control" else []
    subprocess.run(command + common + flags + ["-I" + str(p) for p in includes] +
                   [str(root / f"test/host_auto/{name}_test.cpp"), "-o", str(exe)],
                   check=True, cwd=root)
    for case in cases:
        subprocess.run([str(exe)] + case, check=True, cwd=root)
print("PASS automatic-calibration host suites (sequential)")
if args.regression:
    for source, includes in (
        ("host_profiles/profiles_test.cpp", [profiles]),
        ("host_profiles/r_actions_test.cpp", [profiles]),
        ("host_profiles/failure_manual_test.cpp", [profiles]),
        ("host_profiles/can_recovery_test.cpp", [profiles]),
        ("host_profiles/unknown_gear_idle_test.cpp", [profiles]),
        ("host_profiles/reverse_idle_test.cpp", [profiles]),
        ("host_profiles/ap_reservation_test.cpp", [profiles]),
        ("host_learning/learning_test.cpp", [profiles]),
        ("host_tuning/tuning_test.cpp", [web, auto, profiles]),
    ):
        exe = output / (Path(source).stem + (".exe" if os.name == "nt" else ""))
        # The older AP fixture intentionally keeps unused profile helper functions.
        legacy_flags = ["-Wno-unused-function"] if source.startswith("host_profiles/ap_") else []
        if source.endswith(("r_actions_test.cpp", "unknown_gear_idle_test.cpp")):
            legacy_flags.append("-DPROFILE_TEST_PRECISE_SLOTS")
        subprocess.run(command + common + legacy_flags + ["-I" + str(p) for p in includes] +
                       [str(root / "test" / source), "-o", str(exe)], check=True, cwd=root)
        cases = ([case] for case in (
            "recovery_ap", "recovery_leave_n", "recovery_stale_n", "recovery_window",
            "idle_driver", "idle_passenger", "passenger_limit", "wait_driver", "wait_passenger",
            "stale_park", "cancel_gear", "cancel_switch", "cancel_direction",
            "cancel_stale_gear", "cancel_timeout", "cancel_prepare", "cancel_control_fault",
            "offline_driver", "offline_passenger", "fault_wait_driver",
            "fault_cancel_gear_driver", "fault_cancel_direction_driver", "offline_no_positions_driver"
        )) if source.startswith("host_profiles/ap_") else [[]]
        for case in cases:
            subprocess.run([str(exe)] + case, check=True, cwd=root)
    print("PASS existing control/AP/learning/tuning regressions (sequential)")
