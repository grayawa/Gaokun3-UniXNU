#!/usr/bin/env python3
"""Build & ad-hoc sign ShengAudio.driver (iPadOS 17.7.11 AudioServerPlugIn) on Linux,
and pack it into an NGPUADD2 blob for XNU's native_gpu_addon_install() + trust.json CDHash."""
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

SRC_BOARD = Path('/mnt/x/Gaokun3-UniXNU/UniXNU-gaokun3')
SDK_ROOT = Path('/mnt/e/Gaokun3-Rootfs/sdk/iPhoneOS16.5.sdk')
CA_INC = Path('/mnt/e/Gaokun3-Rootfs/sdk')
RCODESIGN = Path('/mnt/e/Gaokun3-Rootfs/tools/rcodesign')
OUT_DIR = Path('/mnt/e/Gaokun3-Rootfs/audio-hal')

ENV = dict(
    os.environ,
    PATH='/opt/unixnu-linux/CommandLineTools/usr/bin:/opt/unixnu-linux/llvm/bin:/usr/bin:/bin:' + os.environ.get('PATH', ''),
    LC_ALL='C',
)

def pad8(data: bytes) -> bytes:
    return data + bytes(-len(data) % 8)

def pack_ngpuadd2(files, dst: Path):
    """files: list of (rel_path, mode, raw_bytes)"""
    chunks = []
    for rel, mode, raw in files:
        name_b = rel.encode('utf-8') + b'\x00'
        packed = zlib.compress(raw, 9)
        chunks.append(struct.pack('<IIQQ', len(name_b), mode, len(raw), len(packed)))
        chunks.append(pad8(name_b))
        chunks.append(pad8(packed))
    body = b''.join(chunks)
    total = 24 + len(body)
    hdr = b'NGPUADD2' + struct.pack('<IIQ', len(files), 0, total)
    dst.write_bytes(hdr + body)
    return total

def main():
    bundle = OUT_DIR / 'ShengAudio.driver'
    shutil.rmtree(bundle, ignore_errors=True)
    bundle.mkdir(parents=True, exist_ok=True)
    exe = bundle / 'ShengAudio'

    # 1. Compile ShengAudioPlugIn.c -> arm64-apple-ios17.0 object file
    obj = OUT_DIR / 'ShengAudioPlugIn.o'
    subprocess.run([
        '/opt/unixnu-linux/llvm/bin/clang',
        '-target', 'arm64-apple-ios17.0',
        '-isysroot', str(SDK_ROOT),
        '-I', str(CA_INC),
        '-I', str(SRC_BOARD / 'drivers/GaokunR3Support'),
        '-O2', '-g0',
        '-Wall', '-Wextra', '-Werror',
        '-Wno-unknown-warning-option', '-Wno-unused-but-set-global',
        '-DkAudioObjectPropertyElementMain=kAudioObjectPropertyElementMaster',
        '-fvisibility=hidden',
        '-c', str(SRC_BOARD / 'hal/ShengAudioPlugIn.c'),
        '-o', str(obj),
    ], env=ENV, check=True)

    # 2. Link arm64 iOS 17 bundle with ld64.lld (native TBD v4 + 4K page-aligned segments!)
    subprocess.run([
        '/usr/bin/ld64.lld',
        '-arch', 'arm64',
        '-platform_version', 'ios', '17.0', '17.0',
        '-bundle',
        '-syslibroot', str(SDK_ROOT),
        '-F', str(SDK_ROOT / 'System/Library/Frameworks'),
        '-L', str(SDK_ROOT / 'usr/lib'),
        '-framework', 'CoreFoundation',
        '-framework', 'IOKit',
        '-lSystem',
        str(obj),
        '-o', str(exe),
    ], env=ENV, check=True)
    shutil.copy2(SRC_BOARD / 'hal/Info.plist', bundle / 'Info.plist')
    print(f'Compiled {exe} ({exe.stat().st_size} bytes)')

    # Sign ad-hoc with rcodesign (SHA-256, 4 KiB pages, identifier org.unixnu.sheng.audio)
    os.chmod(RCODESIGN, 0o755)
    subprocess.run([
        str(RCODESIGN), 'sign',
        '--digest', 'sha256',
        '--binary-identifier', 'org.unixnu.sheng.audio',
        str(exe),
    ], check=True)

    info = subprocess.check_output([str(RCODESIGN), 'print-signature-info', str(exe)], text=True)
    # Extract CodeDirectory (0) sha256 digest -> first 20 bytes (40 hex) is the Apple CDHash
    m_cd = re.search(r'slot:\s*CodeDirectory\s*\(0\).*?sha256:\s*([0-9a-fA-F]{64})', info, re.S)
    if not m_cd:
        print(info[:2500])
        raise SystemExit('Could not parse CodeDirectory sha256 from rcodesign print-signature-info!')
    cdhash40 = m_cd.group(1).lower()[:40]
    (OUT_DIR / 'trust.json').write_text(json.dumps({'cdhash': cdhash40}, indent=2) + '\n')

    # Pack into NGPUADD2 blob (audio/ShengAudio.driver/{ShengAudio,Info.plist})
    blob_path = OUT_DIR / 'ShengAudio.ngpuadd2'
    total = pack_ngpuadd2([
        ('audio/ShengAudio.driver/ShengAudio', 0o755, exe.read_bytes()),
        ('audio/ShengAudio.driver/Info.plist', 0o644, (bundle / 'Info.plist').read_bytes()),
    ], blob_path)
    print(f'Packed {blob_path} ({total} bytes), CDHash={cdhash40}')

if __name__ == '__main__':
    main()
