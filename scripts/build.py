#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Builds BE211BluetoothDiag.kext. Run by .github/workflows/build.yml on macOS.
# Expects: deps/MacKernelSDK, deps/BE201Bluetooth, fw/ (filled by the workflow).
from pathlib import Path
import hashlib, json, plistlib, shutil, subprocess

root = Path(__file__).resolve().parents[1]
sdk = root / 'deps/MacKernelSDK'
transport = root / 'deps/BE201Bluetooth/src/transport'
fw = root / 'fw'
gen = root / 'build/gen'
gen.mkdir(parents=True, exist_ok=True)

# linux-firmware af1629cc577b2c04e16fffe5b930ae9a6a0b0a83 (gitlab.com/kernel-firmware/linux-firmware)
expected = {
    'ibt-00a0-01a1-iml.sfi': ('btIML', 63180, '48c1f0008ddfedd2a2f2fc9f8dba4bbac88099dbaf4f3412aad9180731c6a5f2'),
    'ibt-00a0-01a1-pci.sfi': ('btOP', 1123640, 'ae80625cf7a3b112e056d7ce2fa92b08e69347c1c3ecfe773dbb24736ff9befe'),
    'ibt-00a0-01a1-pci.ddc': ('btDDC', 15, 'a2df9880d1895220e9bfbb86b2e2358419c56856b5dcc2d6300713969dfd0744'),
}
header = '#pragma once\n#include <stdint.h>\n'
manifest = {}
for name, (symbol, size, digest) in expected.items():
    data = (fw / name).read_bytes()
    assert len(data) == size and hashlib.sha256(data).hexdigest() == digest, f'firmware mismatch: {name}'
    manifest[name] = {'bytes': size, 'sha256': digest}
    header += f'static const uint8_t {symbol}[] = {{\n' + ','.join(str(x) for x in data) + '\n};\n'
(gen / 'firmware.hpp').write_text(header)

# Copy only the transport headers we use, so nothing else from BE201Bluetooth is built.
inc = root / 'build/include'
inc.mkdir(parents=True, exist_ok=True)
for h in ['dma', 'layout', 'irq', 'rom', 'startup-idle', 'firmware-plan', 'hci', 'packets',
          'gp0', 'wire', 'boot-queues', 'irq-route-policy']:
    shutil.copy(transport / f'{h}.hpp', inc / f'{h}.hpp')

name = 'BE211BluetoothDiag'
bundle = root / f'build/Release/{name}.kext'
shutil.rmtree(bundle, ignore_errors=True)
contents = bundle / 'Contents'
(contents / 'MacOS').mkdir(parents=True)
flags = ['xcrun', 'clang++', '-target', 'x86_64-apple-macos13.0', '-std=c++14', '-mkernel', '-fapple-kext',
         '-fno-exceptions', '-fno-rtti', '-fno-stack-protector', '-fno-stack-check', '-mno-red-zone',
         '-fno-use-cxa-atexit', '-fno-common', '-fno-asynchronous-unwind-tables', '-nostdinc', '-nostdinc++',
         '-O2', '-Wall', '-Wno-unused-parameter', '-DKERNEL', '-DKERNEL_PRIVATE',
         # Rename the IRQ helper class so it can never clash with BE201Bluetooth's kext.
         '-DBTPCIIRQ=BE211DiagPCIIRQ',
         '-I' + str(gen), '-I' + str(inc), '-I' + str(sdk / 'Headers')]
objects = []
for src in ['BE211BluetoothDiag.cpp', 'kmod.cpp']:
    obj = root / 'build' / (src + '.o')
    subprocess.run(flags + ['-c', str(root / 'src' / src), '-o', str(obj)], check=True)
    objects.append(str(obj))
subprocess.run(['xcrun', 'ld', '-arch', 'x86_64', '-kext', '-undefined', 'dynamic_lookup',
                '-platform_version', 'macos', '13.0', '13.0', '-o', str(contents / 'MacOS' / name)]
               + objects + [str(sdk / 'Library/x86_64/libkmod.a')], check=True)

info = {
    'CFBundleDevelopmentRegion': 'en',
    'CFBundleIdentifier': 'com.k.BE211BluetoothDiag',
    'CFBundleExecutable': name, 'CFBundleName': name, 'CFBundleInfoDictionaryVersion': '6.0',
    'CFBundlePackageType': 'KEXT', 'CFBundleVersion': '0.1.0', 'CFBundleShortVersionString': '0.1.0',
    'OSBundleRequired': 'Root',
    'OSBundleLibraries': {
        'com.apple.iokit.IOPCIFamily': '2.9', 'com.apple.iokit.IOSerialFamily': '1.0.4', 'com.apple.kpi.iokit': '12.0.0', 'com.apple.kpi.libkern': '12.0.0',
        'com.apple.kpi.mach': '12.0.0', 'com.apple.kpi.unsupported': '12.0.0'},
    'IOKitPersonalities': {name: {
        'CFBundleIdentifier': 'com.k.BE211BluetoothDiag', 'IOClass': name,
        'IOProviderClass': 'IOPCIDevice', 'IOPCIMatch': '0xe4768086', 'IOMatchCategory': name}},
}
(contents / 'Info.plist').write_bytes(plistlib.dumps(info, sort_keys=False))
res = contents / 'Resources'
res.mkdir()
shutil.copy(fw / 'LICENSE.intel', res / 'LICENSE.intel')
shutil.copy(root / 'deps/BE201Bluetooth/LICENSE', res / 'LICENSE.GPL-2.0')
(res / 'firmware-manifest.json').write_text(json.dumps(
    {'linux-firmware': 'af1629cc577b2c04e16fffe5b930ae9a6a0b0a83', 'files': manifest}, indent=2))
print('built', bundle)

# be211ctl: the user-space test tool for live mode (boot-arg be211bt_stage=4).
tool = root / 'build/Release/be211ctl'
subprocess.run(['xcrun', 'clang++', '-target', 'x86_64-apple-macos13.0', '-std=c++17', '-O2', '-Wall',
                str(root / 'src/be211ctl.cpp'), '-framework', 'IOKit', '-framework', 'CoreFoundation',
                '-o', str(tool)], check=True)
print('built', tool)
