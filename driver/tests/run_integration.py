"""Run production controller regressions and actual v2 owner/bridge actors."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--compiler', type=Path, help='zig.exe path (ziglang 0.13.0)')
p.add_argument('--slave', type=Path, help='Existing Slave project, used read-only for pair checks')
a = p.parse_args()
root = Path(__file__).resolve().parent.parent
compiler = a.compiler or root / '.pio/host-tools/ziglang/zig.exe'
if not compiler.is_file():
    compiler = Path(shutil.which('zig') or '')
if not compiler.is_file():
    p.error('Provide --compiler path/to/zig.exe')
compiler = compiler.resolve()
env = dict(os.environ, ZIG_GLOBAL_CACHE_DIR=str(root / '.pio/zig-global-cache'),
           ZIG_LOCAL_CACHE_DIR=str(root / '.pio/zig-local-cache'))
(root / '.pio').mkdir(exist_ok=True)

def build(source, name, includes, defines=()):
    exe = root / '.pio' / (name + '.exe')
    subprocess.run([str(compiler), 'c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    *('-I' + str(i) for i in includes), *defines, source, '-o', str(exe)],
                   cwd=root, env=env, check=True)
    return exe

def run(exe, *args):
    subprocess.run([str(exe), *args], cwd=root, check=True)

subprocess.run([str(compiler), 'c++', '-std=c++14', '-Wall', '-Wextra', '-Werror',
                '-Isrc', '-c', 'tests/master_radio_policy_test.cpp', '-o', str(root / '.pio/radio_policy.o')],
               cwd=root, env=env, check=True)

for name in ('profiles', 'learning'):
    run(build('test/host_' + name + '/' + name + '_test.cpp', name,
              ['test/host_profiles/stubs']))

exe = build('test/host_status_led/status_led_test.cpp', 'status_led',
            ['test/host_status_led/stubs', 'test/host_profiles/stubs', 'src'])
for name in ('normal', 'early_ap', 'ap_from_red'):
    run(exe, name)

exe = build('tests/master_radio_host_test.cpp', 'master_radio_host', ['tests/mocks', 'src'])
for name in ('happy', 'active', 'stale', 'commit_loss', 'three_losses', 'slave_restart',
             'tx_lost', 'overflow', 'preempt', 'transport_failure', 'overlap', 'coincident',
             'retry_commit', 'near_boundary', 'missed_jitter', 'ap', 'mode_deadline', 'ap_recovery',
             'search_sleep', 'watchdog_times'):
    run(exe, name)

exe = build('tests/radio_bridge_test.cpp', 'radio_bridge', ['tests/mocks', 'src'])
for name in ('tuning_sample_identity', 'tuning_radio_delay', 'idle_active', 'failed_request', 'passenger_ap', 'driver_ap_hold', 'stale', 'recovery',
             'driver_ap_lost_tx', 'driver_ap_drain_tx', 'driver_ap_prepare_timeout',
             'ap_cancel_before_active', 'ap_cancel_before_idle',
             'ap_cancel_after_active', 'ap_cancel_after_idle',
             'ap_cancel_inflight', 'ap_cancel_late_commit_ack',
             'ap_completed_ack_preserved', 'ap_completed_clear_preserved'):
    run(exe, name)

if a.slave:
    slave = a.slave.resolve()
    assert (root / 'src/communication/mirror_sync_protocol.h').read_bytes() == (slave / 'src/mirror_sync_protocol.h').read_bytes()
    exe = build('tests/radio_pair_test.cpp', 'radio_pair', ['tests/pair_mocks', 'src', slave / 'src'],
                ['-DMASTER_SOURCE="' + (root / 'src/communication/master_radio.cpp').as_posix() + '"',
                 '-DSLAVE_SOURCE="' + (slave / 'src/slave_radio.cpp').as_posix() + '"'])
    for name in ('normal', 'active_idle', 'duplicate_sync', 'negative_clock',
                 'drop_sync', 'drop_sample', 'drop_commit', 'drop_commit_ack',
                 'ack_callback_delay', 'master_restart', 'slave_restart',
                 'ack_callback_missing', 'ack_callback_failure', 'three_cycles_lost',
                 'prolonged_commit_loss', 'ap', 'ap_ack_callback_missing', 'slave_boot_watchdog',
                 'ap_slave_reboot', 'ap_failed_request', 'ap_master_watchdog',
                 'master_alone', 'slave_disconnect_watchdog', 'slave_off_after_idle',
                 'active_offline_request', 'ack_cross_search_window', 'prolonged_commit_loss_power',
                 'late_search_wakeup', *('phase_' + str(v) for v in range(0, 500000, 25000)),
                 'phase_495000', 'phase_499000'):
        run(exe, name)
