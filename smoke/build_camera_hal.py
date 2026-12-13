#!/usr/bin/env python3
"""Build & ad-hoc sign H10ISP.mediacapture (iPadOS 17.7.11 FigCapture plugin) on Linux,
and write its Mach-O CDHash to /mnt/e/Gaokun3-Rootfs/cam-hal/trust.json."""
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

SRC_BOARD = Path('/mnt/x/Gaokun3-UniXNU/UniXNU-gaokun3')
SDK_ROOT = Path('/mnt/e/Gaokun3-Rootfs/sdk/iPhoneOS16.5.sdk')
RCODESIGN = Path('/mnt/e/Gaokun3-Rootfs/tools/rcodesign')
OUT_DIR = Path('/mnt/e/Gaokun3-Rootfs/cam-hal')

ENV = dict(
    os.environ,
    PATH='/opt/unixnu-linux/CommandLineTools/usr/bin:/opt/unixnu-linux/llvm/bin:/usr/bin:/bin:' + os.environ.get('PATH', ''),
    LC_ALL='C',
)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    obj = OUT_DIR / 'GaokunMediaCapture.o'
    exe = OUT_DIR / 'H10ISP.mediacapture'

    subprocess.run([
        '/opt/unixnu-linux/llvm/bin/clang',
        '-target', 'arm64-apple-ios17.0',
        '-isysroot', str(SDK_ROOT),
        '-I', str(SRC_BOARD / 'drivers/GaokunR3Support'),
        '-O2', '-g0', '-fblocks',
        '-Wall', '-Wextra', '-Werror',
        '-Wno-unknown-warning-option', '-Wno-unused-but-set-global',
        '-fvisibility=hidden',
        '-c', str(SRC_BOARD / 'hal/GaokunMediaCapture.c'),
        '-o', str(obj),
    ], env=ENV, check=True)

    subprocess.run([
        '/usr/bin/ld64.lld',
        '-arch', 'arm64',
        '-platform_version', 'ios', '17.0', '17.0',
        '-dylib',
        '-install_name', '/System/Library/MediaCapture/H10ISP.mediacapture',
        '-syslibroot', str(SDK_ROOT),
        '-F', str(SDK_ROOT / 'System/Library/Frameworks'),
        '-L', str(SDK_ROOT / 'usr/lib'),
        '-framework', 'CoreFoundation',
        '-framework', 'CoreMedia',
        '-framework', 'CoreVideo',
        '-framework', 'CoreGraphics',
        '-framework', 'VideoToolbox',
        '-framework', 'IOSurface',
        '-framework', 'IOKit',
        '-lobjc',
        '-lSystem',
        '-undefined', 'dynamic_lookup',
        str(obj),
        '-o', str(exe),
    ], env=ENV, check=True)
    print(f'Compiled {exe} ({exe.stat().st_size} bytes)')

    os.chmod(RCODESIGN, 0o755)
    subprocess.run([
        str(RCODESIGN), 'sign',
        '--digest', 'sha256',
        '--binary-identifier', 'com.apple.MediaCapture.H10ISP',
        str(exe),
    ], check=True)

    info = subprocess.check_output([str(RCODESIGN), 'print-signature-info', str(exe)], text=True)
    m_cd = re.search(r'slot:\s*CodeDirectory\s*\(0\).*?sha256:\s*([0-9a-fA-F]{64})', info, re.S)
    if not m_cd:
        print(info[:2500])
        raise SystemExit('Could not parse CodeDirectory sha256 from rcodesign print-signature-info!')
    cdhash40 = m_cd.group(1).lower()[:40]
    (OUT_DIR / 'trust.json').write_text(json.dumps({'cdhash': cdhash40}, indent=2) + '\n')
    print(f'Signed {exe} ({exe.stat().st_size} bytes), CDHash={cdhash40}')


if __name__ == '__main__':
    main()
