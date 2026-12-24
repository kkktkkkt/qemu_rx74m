#!/usr/bin/env python3
#
# Build the RX74M Protect Zone test firmware and run it.
#
# SPDX-License-Identifier: GPL-2.0-or-later

import argparse
import pathlib
import re
import subprocess
import sys
import tempfile
import threading

HERE = pathlib.Path(__file__).resolve().parent
EXE = '.exe' if sys.platform == 'win32' else ''

parser = argparse.ArgumentParser()
parser.add_argument('--qemu', default=str(HERE / '../../build' /
                                          f'qemu-system-rx{EXE}'))
parser.add_argument('--gcc', default='rx-elf-gcc')
parser.add_argument('--timeout', type=float, default=60)
args = parser.parse_args()

with tempfile.TemporaryDirectory() as tmp:
    elf = pathlib.Path(tmp) / 'test.elf'
    subprocess.run([args.gcc, '-misa=v3', '-mdfpu', '-m64bit-doubles',
                    '-mlittle-endian-data', '-mprotect-zone', '-O1', '-Wall',
                    '-ffreestanding', '-nostartfiles', '-T',
                    str(HERE / 'link.ld'), '-o', str(elf),
                    str(HERE / 'start.S'), str(HERE / 'test.c')], check=True)
    qemu = subprocess.Popen([args.qemu, '-M', 'rx74m', '-icount', 'shift=1',
                             '-display', 'none', '-monitor', 'none',
                             '-serial', 'stdio', '-kernel', str(elf)],
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                            text=True)
    timer = threading.Timer(args.timeout, qemu.kill)
    timer.start()
    result = None
    for line in qemu.stdout:
        print(line, end='')
        result = re.match(r'DONE pass=(\w+) fail=(\w+)', line)
        if result:
            break
    timer.cancel()
    qemu.kill()
    qemu.wait()

if not result:
    sys.exit('FAIL: the firmware did not finish')
print(f'{int(result[1], 16)} checks passed, {int(result[2], 16)} failed')
sys.exit(int(result[2], 16) != 0 or int(result[1], 16) == 0)
