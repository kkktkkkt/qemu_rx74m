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

# Each firmware is one line: its name and its additional sources
FIRMWARE = {
    'test': ['test.c'],
    'entry': ['entry.S', 'entry.c'],
    'regs': ['regs.c'],
}


def run(name, tmp):
    """Return the passed and the failed checks, or None."""
    elf = pathlib.Path(tmp) / f'{name}.elf'
    subprocess.run([args.gcc, '-misa=v3', '-mdfpu', '-m64bit-doubles',
                    '-mlittle-endian-data', '-mprotect-zone', '-O1', '-Wall',
                    '-ffreestanding', '-nostartfiles', '-T',
                    str(HERE / 'link.ld'), '-o', str(elf),
                    str(HERE / 'start.S')] +
                   [str(HERE / src) for src in FIRMWARE[name]], check=True)
    with subprocess.Popen([args.qemu, '-M', 'rx74m', '-icount', 'shift=1',
                           '-display', 'none', '-monitor', 'none',
                           '-serial', 'stdio', '-kernel', str(elf)],
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          text=True, errors='replace') as qemu:
        timer = threading.Timer(args.timeout, qemu.kill)
        timer.start()
        try:
            for line in qemu.stdout:
                print(line, end='')
                result = re.search(r'DONE pass=(\w+) fail=(\w+)', line)
                if result:
                    return int(result[1], 16), int(result[2], 16)
        finally:
            timer.cancel()
            qemu.kill()
    print(f'FAIL: the firmware "{name}" did not finish')
    return None


with tempfile.TemporaryDirectory() as workdir:
    results = [run(firmware, workdir) for firmware in FIRMWARE]

passed = sum(r[0] for r in results if r)
failed = sum(r[1] for r in results if r)
print(f'{passed} checks passed, {failed} failed')
sys.exit(failed != 0 or not all(r and r[0] for r in results))
