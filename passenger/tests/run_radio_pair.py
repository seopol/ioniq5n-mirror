"""독립된 시계와 무선 통신을 모의 구현해 운전석과 보조석의 실제 통신 코드를 실행한다."""
import argparse
import os
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('--master', type=Path, required=True)
parser.add_argument('--compiler', type=Path, help='Optional zig.exe path')
parser.add_argument('--radio-only', action='store_true', help='Run RF pair and timer checks only; skip peripheral fixtures.')
args = parser.parse_args()
master = args.master.resolve()
root = Path(__file__).resolve().parent.parent
compiler = args.compiler or master / '.pio/host-tools/ziglang/zig.exe'
if not compiler.is_file():
    compiler = root / '.pio/host-tools/ziglang/zig.exe'
if not compiler.is_file():
    compiler = master / '.pio/host-test-tools/ziglang/zig.exe'
if not compiler.is_file():
    raise SystemExit('Prepare ziglang==0.13.0 in .pio/host-tools first.')
compiler = compiler.resolve()
env = dict(os.environ)
env['ZIG_GLOBAL_CACHE_DIR'] = str(root / '.pio/zig-global-cache')
env['ZIG_LOCAL_CACHE_DIR'] = str(root / '.pio/zig-local-cache')
exe = root / '.pio/radio_pair_test.exe'
exe.parent.mkdir(exist_ok=True)
if not args.radio_only:
    startup_exe = root / '.pio/startup_failure_test.exe'
    subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-variable', '-Itests/mocks', '-Isrc',
                    'tests/startup_failure_test.cpp', '-o', str(startup_exe)],
                   cwd=root, env=env, check=True)
    for failure in ('0', '1', '2', '3'):
        subprocess.run([str(startup_exe), failure], cwd=root, check=True)
    lin_exe = root / '.pio/lin_power_test.exe'
    subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-Itests/lin_power_mocks', '-Isrc', 'tests/lin_power_test.cpp',
                    '-o', str(lin_exe)], cwd=root, env=env, check=True)
    for case in ('idle_boundary', 'edge_extends', 'pending_edge', 'restart_fresh',
                 'long_uptime', 'task_loop', 'task_activity', 'idempotent',
                 'counter_wrap', 'read_fail', 'wake_while_powered',
                 'no_false_wake', 'retry_wait', 'retry_without_monitor',
                 *('init_fail_' + str(n) for n in range(1, 12))):
        subprocess.run([str(lin_exe), case], cwd=root, check=True)
    ota_exe = root / '.pio/ap_ota_test.exe'
    subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-Itests/ap_ota_mocks', '-Isrc', 'tests/ap_ota_test.cpp',
                    '-o', str(ota_exe)], cwd=root, env=env, check=True)
    for case in ('idle', 'stalled_request', 'stalled_upload', 'empty_chunks',
                 'total_timeout', 'progressing', 'aborted', 'write_fail', 'clock_wrap',
                 'timer_create_fail', 'timer_start_fail', 'task_create_fail'):
        subprocess.run([str(ota_exe), case], cwd=root, check=True)
    led_exe = root / '.pio/status_led_test.exe'
    subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-Itest/host_status_led/stubs', '-Isrc',
                    'test/host_status_led/status_led_test.cpp', '-o', str(led_exe)],
                   cwd=root, env=env, check=True)
    for case in ('normal', 'early_ap', 'ap_from_red'):
        subprocess.run([str(led_exe), case], cwd=root, check=True)
subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                '-Itests/mocks', '-I' + str(master / 'src'), '-Isrc',
                '-DMASTER_SOURCE="' + (master / 'src/communication/master_radio.cpp').as_posix() + '"',
                'tests/radio_pair_test.cpp', '-o', str(exe)], cwd=root, env=env, check=True)
for case in ('normal', 'snapshot_period_idle', 'snapshot_period_active', 'recovery_commit_idle', 'recovery_commit_active', 'recovery_commit_ap', 'normal_duplicate_commit', 'led_session', 'late_ack_fail', 'late_ack_success', 'late_ack_after_recovery_duplicate', 'active_idle', 'duplicate_sync', 'negative_clock',
             'drop_sync', 'drop_sample', 'drop_commit', 'drop_commit_ack',
             'ack_callback_delay', 'master_restart', 'slave_restart',
             'ack_callback_missing', 'ack_callback_failure', 'three_cycles_lost', 'prolonged_commit_loss',
             'ap', 'ap_ack_callback_missing', 'slave_boot_watchdog', 'master_alone',
             'ap_slave_reboot', 'ap_failed_request', 'ap_master_watchdog',
             'slave_disconnect_watchdog', 'slave_off_after_idle', 'active_offline_request',
             'ack_cross_search_window', 'prolonged_commit_loss_power', 'late_search_wakeup',
             *('phase_' + str(p) for p in range(0, 500000, 25000)),
             'phase_495000', 'phase_499000'):
    subprocess.run([str(exe), case], cwd=root, check=True)

timer_exe = root / '.pio/timer_restart_test.exe'
subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                '-Itests/mocks', '-I' + str(master / 'src'), '-Isrc',
                '-DMASTER_SOURCE="' + (master / 'src/communication/master_radio.cpp').as_posix() + '"',
                'tests/timer_restart_test.cpp', '-o', str(timer_exe)],
               cwd=root, env=env, check=True)
for case in ('deadline_recovery_no_events', 'deadline_idle', 'deadline_active',
             'deadline_pending_tx', 'deadline_ap_wait', 'wake_idle', 'active_65s'):
    subprocess.run([str(timer_exe), case], cwd=root, check=True)
print('PASS RF pair, timer checks and selected peripheral regressions')
