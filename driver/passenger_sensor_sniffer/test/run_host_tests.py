"""Compile and run the production decoder with a native C++ compiler (or zig.exe)."""
import argparse
import os
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('--compiler', required=True, type=Path)
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
output = root / '.pio/host-tests'
output.mkdir(parents=True, exist_ok=True)
compiler = args.compiler.resolve()
command = [str(compiler)] + (['c++'] if compiler.stem == 'zig' else [])
exe = output / ('parser_test.exe' if os.name == 'nt' else 'parser_test')
environment = dict(os.environ,
                   ZIG_GLOBAL_CACHE_DIR=str(root / '.pio/zig-global-cache'),
                   ZIG_LOCAL_CACHE_DIR=str(root / '.pio/zig-local-cache'))
subprocess.run(command + ['-std=c++14','-Wall','-Wextra','-Werror',
    '-I'+str(root/'include'), str(root/'test/host/parser_test.cpp'),
    str(root/'src/sniffer_parser.cpp'), '-o', str(exe)],
    cwd=root, env=environment, check=True)
subprocess.run([str(exe)], cwd=root, check=True)
