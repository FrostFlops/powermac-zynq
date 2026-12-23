#!/usr/bin/env python3
"""Build, test and upload the ADB adapter firmware (Arduino Uno, ATmega328P).

    python mac_adb/build.py build                 both firmwares -> mac_adb/out/*.hex
    python mac_adb/build.py test                  tests on the PC: protocol, the Zynq program in simulated time (MSVC), PC side
    python mac_adb/build.py upload adb_uno [--port COM5]      program the adapter Uno (optiboot, avrdude)
    python mac_adb/build.py upload adb_tester --port COM6     program a second Uno as ADB host tester
    python mac_adb/build.py upload adb_tester_mega --port COM6    the same on an Arduino Mega 2560
    python mac_adb/build.py ports                 list the serial ports that look like an Arduino

Uses the AVR compiler and avrdude that the Arduino IDE installed under %LOCALAPPDATA%\\Arduino15, and Visual
Studio's cl.exe for the PC test. Output goes to mac_adb/out.
Prints one JSON document; exit code 0 = ok, 3 = a tool failed, 4 = a test failed, 5 = something not found.
Part of the ACZ7015 repository, GPL-3.0.
"""
import argparse
import concurrent.futures
import glob
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
FW = os.path.join(HERE, 'fw')
COMMON = ['adb_dec.c']
TARGETS = {                     # name: (MCU, sources)
    'adb_uno': ('atmega328p', ['main_uno.c', 'adb_dec.c', 'adb_dev.c']),
    'adb_tester': ('atmega328p', ['main_tester.c', 'adb_dec.c']),
    'adb_tester_mega': ('atmega2560', ['main_tester.c', 'adb_dec.c']),
}
LIMITS = {'atmega328p': (32256, 1800), 'atmega2560': (253952, 7600)}     # flash minus bootloader, RAM
# USB ids of Uno-type boards (genuine 16U2, CH340 and FTDI clones). 1A86:55D4 is the ACZ7015's own UART.
ARDUINO_IDS = {(0x2341, None), (0x2A03, None), (0x1A86, 0x7523), (0x0403, 0x6001)}


class Fail(Exception):
    def __init__(self, code, msg, **extra):
        super().__init__(msg)
        self.code, self.extra = code, extra


def out_dir():
    d = os.path.join(HERE, 'out')
    os.makedirs(d, exist_ok=True)
    return d


def arduino_tool(name, exe):
    base = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Arduino15', 'packages', 'arduino', 'tools', name)
    hits = sorted(glob.glob(os.path.join(base, '*', 'bin', exe)))
    if not hits:
        raise Fail(5, '%s not found under %s (install the Arduino AVR boards in the Arduino IDE)' % (exe, base))
    return hits[-1]


def run(cmd, **kw):
    p = subprocess.run(cmd, capture_output=True, text=True, **kw)
    return p.returncode, (p.stdout or '') + (p.stderr or '')


def build(_args):
    gcc = arduino_tool('avr-gcc', 'avr-gcc.exe')
    size = os.path.join(os.path.dirname(gcc), 'avr-size.exe')
    objcopy = os.path.join(os.path.dirname(gcc), 'avr-objcopy.exe')
    d = out_dir()
    result = {}
    for name, (mcu, srcs) in TARGETS.items():
        elf, hexf = os.path.join(d, name + '.elf'), os.path.join(d, name + '.hex')
        rc, log = run([gcc, '-mmcu=' + mcu, '-DF_CPU=16000000UL', '-Os', '-std=gnu99', '-Wall', '-Wextra',
                       '-Werror', '-o', elf] + [os.path.join(FW, s) for s in srcs])
        if rc:
            raise Fail(3, 'avr-gcc failed for %s' % name, log=log)
        rc, log2 = run([objcopy, '-O', 'ihex', '-R', '.eeprom', elf, hexf])
        if rc:
            raise Fail(3, 'objcopy failed', log=log2)
        _, sz = run([size, '-A', elf])
        text = sum(int(l.split()[1]) for l in sz.splitlines() if l.startswith(('.text', '.data')))
        ram = sum(int(l.split()[1]) for l in sz.splitlines() if l.startswith(('.data', '.bss')))
        if text > LIMITS[mcu][0] or ram > LIMITS[mcu][1]:
            raise Fail(4, '%s too big: %d bytes flash, %d bytes RAM' % (name, text, ram))
        result[name] = {'hex': hexf, 'flash_bytes': text, 'ram_bytes': ram}
    return {'ok': True, 'built': result}


def vcvars():
    vswhere = os.path.join(os.environ.get('ProgramFiles(x86)', r'C:\Program Files (x86)'),
                           'Microsoft Visual Studio', 'Installer', 'vswhere.exe')
    if not os.path.exists(vswhere):
        raise Fail(5, 'Visual Studio (vswhere.exe) not found: the PC test needs cl.exe')
    rc, path = run([vswhere, '-latest', '-products', '*', '-property', 'installationPath'])
    bat = os.path.join(path.strip(), 'VC', 'Auxiliary', 'Build', 'vcvars64.bat')
    if rc or not os.path.exists(bat):
        raise Fail(5, 'vcvars64.bat not found (install the C++ workload)')
    return bat


def compile_and_run(name, sources, sentinel, defines=''):
    """One PC test program: build it with cl, run it, return its last line."""
    d = os.path.join(out_dir(), 'test', name)
    os.makedirs(d, exist_ok=True)
    exe = os.path.join(d, name + '.exe')
    if os.path.exists(exe):
        os.unlink(exe)
    script = '@echo off\r\ncall "%s" >nul\r\ncl /nologo /W4 /WX /O2 %s /Fe:"%s" %s\r\n' % (
        vcvars(), defines, exe, ' '.join('"%s"' % s for s in sources))
    with tempfile.NamedTemporaryFile('w', suffix='.bat', delete=False, dir=d) as f:
        f.write(script)
        bat = f.name
    try:
        rc, log = run(['cmd', '/c', bat], cwd=d)
    finally:
        os.unlink(bat)
    if rc or not os.path.exists(exe):
        raise Fail(3, 'cl failed for %s' % name, log=log)
    try:
        rc, log = run([exe], cwd=d, timeout=120)
    except subprocess.TimeoutExpired:
        raise Fail(4, '%s did not finish in 120 s' % name)
    lines = log.strip().splitlines()
    if rc or not lines or not lines[-1].startswith(sentinel):
        raise Fail(4, '%s failed' % name, log=log[-6000:])
    return lines[-1]


def host_test():
    try:
        rc, log = run([sys.executable, os.path.join(HERE, 'test', 'test_host.py')], timeout=120)
    except subprocess.TimeoutExpired:
        raise Fail(4, 'PC-side test did not finish in 120 s')
    lines = log.strip().splitlines()
    if rc or not lines or not lines[-1].startswith('ACZ_ADB_HOST_PASS'):
        raise Fail(4, 'PC-side test failed', log=log)
    return lines[-1]


def vga_test():
    try:
        rc, log = run([sys.executable, os.path.join(HERE, 'test', 'test_vga.py')], timeout=240)
    except subprocess.TimeoutExpired:
        raise Fail(4, 'VGA decoder test did not finish in 240 s')
    lines = log.strip().splitlines()
    if rc or not lines or not lines[-1].startswith('ACZ_VGA_TEST_PASS'):
        raise Fail(4, 'VGA decoder test failed', log=log)
    return lines[-1]


def test(_args):
    fw = lambda *names: [os.path.join(FW, n) for n in names]
    jobs = [
        lambda: compile_and_run('test_adb', [os.path.join(HERE, 'test', 'test_adb.c')] + fw('adb_dec.c', 'adb_dev.c'),
                                'ACZ_ADB_TEST_PASS'),
        lambda: compile_and_run('test_zynq', [os.path.join(HERE, 'test', 'test_zynq.c')]
                                + fw('adb_zynq.c', 'adb_dec.c', 'adb_dev.c')
                                + [os.path.join(HERE, '..', 'designs', 'osrx_boot', 'src', 'temp_guard.c')],
                                'ACZ_ADB_ZYNQ_PASS', '/DADB_SIM /I"%s"' % FW),
        host_test,
        vga_test,
    ]
    with concurrent.futures.ThreadPoolExecutor(len(jobs)) as pool:       # independent of each other
        futures = [pool.submit(j) for j in jobs]
        return {'ok': True, 'result': [f.result() for f in futures]}


def arduino_ports():
    from serial.tools import list_ports
    found = []
    for p in list_ports.comports():
        if p.vid is None:
            continue
        if (p.vid, p.pid) in ARDUINO_IDS or (p.vid, None) in ARDUINO_IDS:
            found.append({'port': p.device, 'usb': '%04X:%04X' % (p.vid, p.pid), 'desc': p.description})
    return found


def ports(_args):
    return {'ok': True, 'ports': arduino_ports()}


def upload(args):
    hexf = os.path.join(out_dir(), args.target + '.hex')
    if not os.path.exists(hexf):
        raise Fail(5, '%s not built yet: run build first' % hexf)
    port = args.port
    if not port:
        cands = arduino_ports()
        if len(cands) != 1:
            raise Fail(2, 'give --port: %d Arduino-like ports found' % len(cands), ports=cands)
        port = cands[0]['port']
    avrdude = arduino_tool('avrdude', 'avrdude.exe')
    conf = os.path.join(os.path.dirname(os.path.dirname(avrdude)), 'etc', 'avrdude.conf')
    mcu = TARGETS[args.target][0]
    programmer = 'wiring' if mcu == 'atmega2560' else 'arduino'    # Mega: stk500v2 bootloader
    cmd = [avrdude, '-p', mcu, '-c', programmer, '-P', port, '-b', str(args.baud), '-D',
           '-U', 'flash:w:%s:i' % hexf]
    if os.path.exists(conf):
        cmd[1:1] = ['-C', conf]
    rc, log = run(cmd)
    if rc:
        raise Fail(3, 'avrdude failed (wrong port, or an old-bootloader Uno: try --baud 57600)', log=log[-2000:])
    return {'ok': True, 'uploaded': args.target, 'port': port}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('build')
    sub.add_parser('test')
    sub.add_parser('ports')
    u = sub.add_parser('upload')
    u.add_argument('target', choices=sorted(TARGETS))
    u.add_argument('--port')
    u.add_argument('--baud', type=int, default=115200)
    args = ap.parse_args()
    try:
        res = {'build': build, 'test': test, 'ports': ports, 'upload': upload}[args.cmd](args)
        code = 0
    except Fail as e:
        res = {'ok': False, 'error': str(e)}
        res.update(e.extra)
        code = e.code
    print(json.dumps(res, indent=1))
    sys.exit(code)


if __name__ == '__main__':
    main()
