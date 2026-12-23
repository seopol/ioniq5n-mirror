"""Run actual CAN startup/shutdown code; mock only GPIO, TWAI, and RTOS adapters."""
import argparse
import os
from pathlib import Path
import re
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('--compiler', required=True, type=Path)
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
output = root / '.pio/host-restart'
output.mkdir(parents=True, exist_ok=True)
compiler = args.compiler.resolve()
command = [str(compiler)] + (['c++'] if compiler.stem == 'zig' else [])
environment = dict(os.environ,
                   ZIG_GLOBAL_CACHE_DIR=str(root / '.pio/zig-global-cache'),
                   ZIG_LOCAL_CACHE_DIR=str(root / '.pio/zig-local-cache'))
exe = output / ('restart_test.exe' if os.name == 'nt' else 'restart_test')
subprocess.run(command + ['-std=c++14', '-Wall', '-Wextra', '-Werror',
    '-I' + str(root / 'test/host_restart/stubs'),
    str(root / 'test/host_restart/restart_test.cpp'), '-o', str(exe)],
    cwd=root, env=environment, check=True)
cases = ('normal', 'normal_traffic', 'running', 'bus_off', 'recovering', 'stopped', 'before_driver',
         'blocked_receivers', 'inflight', 'inflight_wrap', 'concurrent_tx', 'warm_boot', 'shutdown_hold_failure',
         'registration_failure', 'hold_failure', 'install_failure',
         'rx_create_failure', 'alert_create_failure', 'start_failure', 'release_failure')
for case in cases:
    subprocess.run([str(exe), case], cwd=root, check=True, timeout=10)

# Every application restart still uses esp_restart (Arduino ESP.restart wraps it).
# The early setup registration therefore covers all these call sites.
expected = {'ap_ota.cpp': 5, 'master_radio.cpp': 1, 'auto_tune.cpp': 1}
found = {}
for path in (root / 'src').rglob('*.cpp'):
    calls = re.findall(r'\b(?:esp_restart|ESP\.restart)\s*\(', path.read_text(encoding='utf-8-sig'))
    if calls:
        found[path.name] = len(calls)
assert found == expected, f'Review changed restart paths: {found}'
assert 'canBusPrepareTxPin()' in (root / 'src/main.cpp').read_text(encoding='utf-8-sig')
print(f'PASS {len(cases)} restart scenarios; all {sum(found.values())} application restart calls covered')
