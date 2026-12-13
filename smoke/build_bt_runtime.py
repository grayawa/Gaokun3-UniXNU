#!/usr/bin/env python3
"""Build & ad-hoc sign Stage 2b Bluetooth userspace runtime for Gaokun3 (iPadOS 17.7.11 21H461):
1) Extracts stock 21H461 /usr/sbin/bluetoothd and /System/Library/xpc/* from E:\\Gaokun3-Rootfs\\userdata-root.img
2) Compiles & ad-hoc signs BlueTool (arm64 iOS 17.0) from E:\\Gaokun3-Rootfs\\qca-bluetooth\\userland\\BlueTool.c
3) Patches & re-signs 21H461 bluetoothd with its exact stock entitlements (XML + DER, 4 KiB pages)
4) Builds & detached-signs binary1 launchd.plist (.sig) replacing com.apple.BlueTool & bluetoothd exec paths
5) Packs combined NGPUADD2 runtime blob (audio HAL + bt-bin + bt-xpc) and writes trust.json with all 4 CDHashes
"""
import hashlib
import json
import os
import plistlib
import re
import shlex
import shutil
import struct
import subprocess
import zlib
from pathlib import Path

SRC_ROOT = Path('/mnt/x/Gaokun3-UniXNU')
SDK_ROOT = Path('/mnt/e/Gaokun3-Rootfs/sdk/iPhoneOS16.5.sdk')
RCODESIGN = Path('/mnt/e/Gaokun3-Rootfs/tools/rcodesign')
QBT_ROOT = Path('/mnt/e/Gaokun3-Rootfs/qca-bluetooth')
ATH12K_WIFI = Path('/mnt/e/Gaokun3-Rootfs/ath12k-wifi')
WIFI_FW_DIR = Path('/mnt/e/Gaokun3-Rootfs/wifi-fw')
ROOTFS_IMG = Path('/mnt/e/Gaokun3-Rootfs/userdata-root.img')
AUDIO_DIR = Path('/mnt/e/Gaokun3-Rootfs/audio-hal')
CAM_DIR = Path('/mnt/e/Gaokun3-Rootfs/cam-hal')
OUT_DIR = Path('/mnt/e/Gaokun3-Rootfs/bt-runtime')

APFS_CONTAINER_BASE = 0x104400
STOCK_BLUETOOTHD_SHA256 = '3f1e4493ea6a76976625f7af58a8f330c0c90d82d9020b11110b4f3f5b758df4'

# 21H461 /usr/sbin/bluetoothd (arm64, SHA-256 above) patches matching UniXNU-gts7xlwifi
BLUETOOTHD_PATCHES = {
    'optional-0c5b': ((0x18410C, (0xAA1303E1,), (0xAA1F03E1,)),),
    'unsupported-628': ((0x23E260, (0xAA0103F3, 0xAA0003F4, 0xF0003828, 0xD503201F),
                         (0x7109D03F, 0x9A8103F3, 0xF0003828, 0xAA0003F4)),),
    'legacy-le-only': ((0x183B0C, (0x36280128,), (0x14000009,)),),
    'public-scan-address': ((0x68004, (0x385D83A9,), (0x52800009,)),
                            (0x78AD8, (0x385A03A8,), (0x52800008,))),
}

XPC_SHIM_HEADER = """#ifndef _GAOKUN_XPC_SHIM_H_
#define _GAOKUN_XPC_SHIM_H_
#include <dispatch/dispatch.h>
#include <stdint.h>

typedef void *xpc_object_t;
typedef xpc_object_t xpc_connection_t;
typedef const struct _xpc_type_s *xpc_type_t;
typedef void (^xpc_handler_t)(xpc_object_t);

extern const struct _xpc_type_s _xpc_type_dictionary;
extern const struct _xpc_type_s _xpc_type_connection;
#define XPC_TYPE_DICTIONARY (&_xpc_type_dictionary)
#define XPC_TYPE_CONNECTION (&_xpc_type_connection)
#define XPC_CONNECTION_MACH_SERVICE_LISTENER (1ULL << 0)

xpc_type_t xpc_get_type(xpc_object_t object);
xpc_object_t xpc_dictionary_create_reply(xpc_object_t original);
const char *xpc_dictionary_get_string(xpc_object_t xdict, const char *key);
xpc_object_t xpc_dictionary_get_value(xpc_object_t xdict, const char *key);
void xpc_dictionary_set_int64(xpc_object_t xdict, const char *key, int64_t value);
void xpc_dictionary_set_string(xpc_object_t xdict, const char *key, const char *value);
xpc_connection_t xpc_dictionary_get_remote_connection(xpc_object_t xdict);
void xpc_connection_send_message(xpc_connection_t connection, xpc_object_t message);
void xpc_connection_set_event_handler(xpc_connection_t connection, xpc_handler_t handler);
void xpc_connection_set_target_queue(xpc_connection_t connection, dispatch_queue_t targetq);
void xpc_connection_resume(xpc_connection_t connection);
void xpc_release(xpc_object_t object);
#endif
"""

ENV = dict(
    os.environ,
    PATH='/opt/unixnu-linux/CommandLineTools/usr/bin:/opt/unixnu-linux/llvm/bin:/usr/bin:/bin:' + os.environ.get('PATH', ''),
    LC_ALL='C',
)


def extract_stock_21h461_files(stock_dir: Path):
    """Extract and cache stock /usr/sbin/bluetoothd and /System/Library/xpc/* from SHNGROOT APFS."""
    needed = {
        '/usr/sbin/bluetoothd': 'bluetoothd',
        '/System/Library/xpc/launchd.plist': 'launchd.plist',
        '/System/Library/xpc/extensions.plist': 'extensions.plist',
        '/System/Library/xpc/extensions.plist.sig': 'extensions.plist.sig',
        '/System/Library/xpc/foreground_user_endpoints.plist': 'foreground_user_endpoints.plist',
    }
    bt_cache = stock_dir / 'bluetoothd'
    if all((stock_dir / name).is_file() for name in needed.values()):
        if hashlib.sha256(bt_cache.read_bytes()).hexdigest() == STOCK_BLUETOOTHD_SHA256:
            return

    stock_dir.mkdir(parents=True, exist_ok=True)
    with ROOTFS_IMG.open('rb') as f:
        def rd(pa: int, n: int = 4096) -> bytes:
            f.seek(APFS_CONTAINER_BASE + pa * 4096)
            return f.read(n)

        nxsb = rd(0)
        assert nxsb[32:36] == b'NXSB', 'Unexpected APFS container header'
        assert struct.unpack_from('<I', nxsb, 36)[0] == 4096

        def btree_iter(rp: int):
            def walk(pa: int):
                blk = rd(pa)
                fl, lv, nk = struct.unpack_from('<HHI', blk, 32)
                to, tl = struct.unpack_from('<HH', blk, 40)
                kb = 56 + to + tl
                ve = 4096 - (40 if (fl & 1) else 0)
                fx = bool(fl & 4)
                for i in range(nk):
                    if fx:
                        ko, vo = struct.unpack_from('<HH', blk, 56 + to + i * 4)
                        k, v = blk[kb + ko:], blk[ve - vo:]
                    else:
                        ko, kl, vo, vl = struct.unpack_from('<HHHH', blk, 56 + to + i * 8)
                        k, v = blk[kb + ko:kb + ko + kl], blk[ve - vo:ve - vo + vl]
                    if lv > 0:
                        yield from walk(struct.unpack_from('<Q', v, 0)[0])
                    else:
                        yield k, v
            yield from walk(rp)

        def load_omap(p: int):
            om = rd(p)
            m = {}
            for k, v in btree_iter(struct.unpack_from('<Q', om, 48)[0]):
                oid, xid = struct.unpack_from('<QQ', k, 0)
                _, _, pa = struct.unpack_from('<IIQ', v, 0)
                if oid not in m or xid > m[oid][0]:
                    m[oid] = (xid, pa)
            return lambda oid: m[oid][1]

        nx_omap = load_omap(struct.unpack_from('<Q', nxsb, 160)[0])
        apsb = rd(nx_omap(struct.unpack_from('<Q', nxsb, 184)[0]))
        assert apsb[32:36] == b'APSB', 'Unexpected APFS volume header'
        vol_omap = load_omap(struct.unpack_from('<Q', apsb, 128)[0])
        root_pa = vol_omap(struct.unpack_from('<Q', apsb, 136)[0])

        def scan(toid: int):
            out = []
            def walk(pa: int):
                blk = rd(pa)
                fl, lv, nk = struct.unpack_from('<HHI', blk, 32)
                to, tl = struct.unpack_from('<HH', blk, 40)
                kb = 56 + to + tl
                ve = 4096 - (40 if (fl & 1) else 0)
                fx = bool(fl & 4)
                ents = []
                for i in range(nk):
                    if fx:
                        ko, vo = struct.unpack_from('<HH', blk, 56 + to + i * 4)
                        k, v = blk[kb + ko:kb + ko + 16], blk[ve - vo:ve - vo + 16]
                    else:
                        ko, kl, vo, vl = struct.unpack_from('<HHHH', blk, 56 + to + i * 8)
                        k, v = blk[kb + ko:kb + ko + kl], blk[ve - vo:ve - vo + vl]
                    h = struct.unpack_from('<Q', k, 0)[0]
                    ents.append((h & ((1 << 60) - 1), h >> 60, k, v))
                if lv > 0:
                    for idx, (o, _, _, v) in enumerate(ents):
                        nxt = ents[idx + 1][0] if idx + 1 < len(ents) else (1 << 60)
                        if o <= toid <= nxt:
                            walk(vol_omap(struct.unpack_from('<Q', v, 0)[0]))
                else:
                    for o, t, k, v in ents:
                        if o == toid:
                            out.append((t, k, v))
            walk(root_pa)
            return out

        def list_dir(d: int):
            return {
                k[12:12 + (struct.unpack_from('<I', k, 8)[0] & 0x3FF)].rstrip(b'\x00').decode():
                struct.unpack_from('<Q', v, 0)[0]
                for t, k, v in scan(d) if t == 9
            }

        def resolve(path: str) -> int:
            oid = 2
            for part in path.strip('/').split('/'):
                oid = list_dir(oid)[part]
            return oid

        def read_apfs_file(oid: int) -> bytes:
            sz = 0
            exts = []
            decmp = None
            rsrc = None
            for t, k, v in scan(oid):
                if t == 3 and len(v) > 92:
                    c, _ = struct.unpack_from('<HH', v, 92)
                    off = 96 + c * 4
                    for i in range(c):
                        xt, _, xl = struct.unpack_from('<BBH', v, 96 + i * 4)
                        if xt == 8:
                            sz = struct.unpack_from('<Q', v, off)[0]
                        off += (xl + 7) & ~7
                elif t == 8:
                    lf, pa = struct.unpack_from('<QQ', v, 0)
                    exts.append((struct.unpack_from('<Q', k, 8)[0], lf & ((1 << 56) - 1), pa))
                elif t == 4:
                    nl = struct.unpack_from('<H', k, 8)[0]
                    xn = k[10:10 + nl].rstrip(b'\x00').decode(errors='replace')
                    xf, xl = struct.unpack_from('<HH', v, 0)
                    if xn == 'com.apple.decmpfs' and (xf & 2):
                        decmp = v[4:4 + xl]
                    elif xn == 'com.apple.ResourceFork' and (xf & 1):
                        rsrc = struct.unpack_from('<QQ', v, 4)
            if decmp:
                magic, ct, usz = struct.unpack_from('<4sIQ', decmp, 0)
                assert magic == b'fpmc', f'Unexpected decmpfs magic {magic!r}'
                if ct == 3:
                    return (decmp[16:] if decmp[16] == 0xFF else zlib.decompress(decmp[16:]))[:usz]
                if ct == 9 and decmp[16] == 0xCC:
                    return decmp[17:17 + usz]
                if ct == 4 and rsrc:
                    re_exts = sorted(
                        (struct.unpack_from('<Q', k, 8)[0],
                         struct.unpack_from('<QQ', v, 0)[0] & ((1 << 56) - 1),
                         struct.unpack_from('<QQ', v, 0)[1])
                        for t, k, v in scan(rsrc[0]) if t == 8
                    )
                    rb = bytearray()
                    for _, el, pa in re_exts:
                        rb.extend(rd(pa, el))
                    rb = bytes(rb[:rsrc[1]])
                    doff = struct.unpack_from('>I', rb, 0)[0]
                    dlen = struct.unpack_from('>I', rb, doff)[0]
                    bd = rb[doff + 4:doff + 4 + dlen]
                    nc = struct.unpack_from('<I', bd, 0)[0]
                    out = bytearray()
                    for i in range(nc):
                        co, cl = struct.unpack_from('<II', bd, 4 + i * 8)
                        ch = bd[co:co + cl]
                        out.extend(ch[1:] if ch[0] == 0xFF else zlib.decompress(ch))
                    return bytes(out[:usz])
                raise RuntimeError(f'Unsupported decmpfs type {ct}')
            exts.sort()
            buf = bytearray()
            for logical, el, pa in exts:
                if len(buf) < logical:
                    buf.extend(bytes(logical - len(buf)))
                buf.extend(bytes(el) if pa == 0 else rd(pa, el))
            return bytes(buf[:sz] if sz else buf)

        for apfs_path, out_name in needed.items():
            data = read_apfs_file(resolve(apfs_path))
            (stock_dir / out_name).write_bytes(data)
            print(f'Extracted {apfs_path} -> {out_name} ({len(data)} bytes)')

    got = hashlib.sha256(bt_cache.read_bytes()).hexdigest()
    assert got == STOCK_BLUETOOTHD_SHA256, f'bluetoothd SHA-256 mismatch: {got}'


def extract_macho_code_signature(data: bytes) -> bytes:
    ncmds = struct.unpack_from('<I', data, 16)[0]
    off = 32
    for _ in range(ncmds):
        cmd, csz = struct.unpack_from('<II', data, off)
        if cmd == 0x1D:
            doff, dsz = struct.unpack_from('<II', data, off + 8)
            return data[doff:doff + dsz]
        off += csz
    raise SystemExit('Missing LC_CODE_SIGNATURE')


def verify_macho_signature(path: Path, need_entitlements: bool) -> str:
    raw = path.read_bytes()
    cs = extract_macho_code_signature(raw)
    magic, _, cnt = struct.unpack_from('>III', cs, 0)
    assert magic == 0xFADE0CC0, f'{path.name}: bad SuperBlob magic {magic:#x}'
    slots = {}
    for i in range(cnt):
        st, so = struct.unpack_from('>II', cs, 12 + i * 8)
        bm, bl = struct.unpack_from('>II', cs, so)
        slots[st] = (bm, cs[so:so + bl])
    assert 0x0 in slots and slots[0x0][0] == 0xFADE0C02, f'{path.name}: missing CodeDirectory'
    cd = slots[0x0][1]
    _, _, ver, fl, _, _, _, _, _, hsz, htype, _, pshift = struct.unpack_from('>9I4B', cd, 0)
    assert ver >= 0x20400, f'{path.name}: unexpected CD version {ver:#x}'
    assert fl == 0x2, f'{path.name}: expected ADHOC flag 0x2, got {fl:#x}'
    assert hsz == 32 and htype == 2, f'{path.name}: expected SHA-256 CodeDirectory'
    assert pshift == 12, f'{path.name}: expected 4 KiB pages (pageShift=12), got {pshift}'
    assert 0x5 in slots and slots[0x5][0] == 0xFADE7171, f'{path.name}: missing XML entitlements (0xfade7171)'
    if need_entitlements:
        assert 0x7 in slots and slots[0x7][0] == 0xFADE7172, f'{path.name}: missing DER entitlements (0xfade7172)'
    cdhash = hashlib.sha256(cd).hexdigest()[:40]
    info = subprocess.check_output([str(RCODESIGN), 'print-signature-info', str(path)], text=True)
    m_cd = re.search(r'slot:\s*CodeDirectory\s*\(0\).*?sha256:\s*([0-9a-fA-F]{64})', info, re.S)
    assert m_cd and m_cd.group(1).lower()[:40] == cdhash, f'{path.name}: CDHash mismatch'
    return cdhash


def build_bluetool(inc_dir: Path, bin_dir: Path) -> str:
    (inc_dir / 'xpc').mkdir(parents=True, exist_ok=True)
    (inc_dir / 'xpc/xpc.h').write_text(XPC_SHIM_HEADER)

    src = (QBT_ROOT / 'userland/BlueTool.c').read_text()
    anchor = '    logger=os_log_create("org.unixnu.bluetooth","BlueTool");\n'
    assert src.count(anchor) == 1, 'Unexpected BlueTool.c logger anchor'
    src = src.replace(anchor, anchor + '    os_log(logger,"start, controller state %d",state());\n')
    gen_c = OUT_DIR / 'BlueTool-gaokun3.c'
    gen_c.write_text('/* Generated from QcaBluetooth userland/BlueTool.c (with startup ping). */\n' + src)

    obj = OUT_DIR / 'BlueTool.o'
    exe = bin_dir / 'BlueTool'
    subprocess.run([
        '/opt/unixnu-linux/llvm/bin/clang',
        '-target', 'arm64-apple-ios17.0',
        '-isysroot', str(SDK_ROOT),
        '-I', str(inc_dir),
        '-O2', '-g0',
        '-Wall', '-Wextra', '-Werror',
        '-fblocks', '-fstack-protector-strong',
        '-c', str(gen_c), '-o', str(obj),
    ], env=ENV, check=True)
    subprocess.run([
        '/usr/bin/ld64.lld',
        '-arch', 'arm64',
        '-platform_version', 'ios', '17.0', '17.0',
        '-syslibroot', str(SDK_ROOT),
        '-L', str(SDK_ROOT / 'usr/lib'),
        '-lSystem',
        str(obj), '-o', str(exe),
    ], env=ENV, check=True)
    exe.chmod(0o755)

    ent_plist = OUT_DIR / 'bluetool.entitlements.plist'
    ent_plist.write_bytes(plistlib.dumps({'com.apple.private.security.no-container': True}))
    os.chmod(RCODESIGN, 0o755)
    subprocess.run([
        str(RCODESIGN), 'sign',
        '--digest', 'sha256',
        '--binary-identifier', 'org.unixnu.bluetooth.BlueTool',
        '--entitlements-xml-file', str(ent_plist),
        str(exe),
    ], check=True)
    cdhash = verify_macho_signature(exe, need_entitlements=True)
    print(f'Built & signed {exe} ({exe.stat().st_size} bytes), CDHash={cdhash}')
    return cdhash


def build_bluetoothd(stock_bt: Path, bin_dir: Path) -> str:
    stock_bytes = stock_bt.read_bytes()
    assert hashlib.sha256(stock_bytes).hexdigest() == STOCK_BLUETOOTHD_SHA256

    # Extract stock XML entitlements (0xfade7171)
    cs = extract_macho_code_signature(stock_bytes)
    _, _, cnt = struct.unpack_from('>III', cs, 0)
    ent_xml = None
    for i in range(cnt):
        st, so = struct.unpack_from('>II', cs, 12 + i * 8)
        bm, bl = struct.unpack_from('>II', cs, so)
        if st == 0x5 and bm == 0xFADE7171:
            ent_xml = cs[so + 8:so + bl]
            break
    assert ent_xml and ent_xml.lstrip().startswith(b'<?xml'), 'Could not extract bluetoothd entitlements'
    ent_plist = OUT_DIR / 'bluetoothd.entitlements.plist'
    ent_plist.write_bytes(ent_xml)

    # Apply verified 21H461 patches
    data = bytearray(stock_bytes)
    for name, ops in BLUETOOTHD_PATCHES.items():
        for offset, orig_words, new_words in ops:
            fmt = f'<{len(orig_words)}I'
            got = struct.unpack_from(fmt, data, offset)
            assert got == orig_words, f'bluetoothd patch {name}@{offset:#x}: got {[hex(x) for x in got]} != {[hex(x) for x in orig_words]}'
            struct.pack_into(fmt, data, offset, *new_words)

    exe = bin_dir / 'bluetoothd'
    exe.write_bytes(bytes(data))
    exe.chmod(0o755)
    subprocess.run([
        str(RCODESIGN), 'sign',
        '--digest', 'sha256',
        '--binary-identifier', 'com.apple.bluetoothd',
        '--entitlements-xml-file', str(ent_plist),
        str(exe),
    ], check=True)
    cdhash = verify_macho_signature(exe, need_entitlements=True)
    print(f'Patched & re-signed {exe} ({exe.stat().st_size} bytes), CDHash={cdhash}')
    return cdhash


def build_wpa_supplicant(wifi_bin_dir: Path) -> str:
    wpa_upstream = ATH12K_WIFI / 'out/wpa-src'
    assert (wpa_upstream / 'wpa_supplicant/Makefile').is_file(), f'Missing wpa_supplicant Makefile at {wpa_upstream}'

    wpa_stage = Path('/var/tmp/unixnu-ext4/wpa-src-patched')
    shutil.rmtree(wpa_stage, ignore_errors=True)
    wpa_stage.mkdir(parents=True, exist_ok=True)
    for item in wpa_upstream.iterdir():
        if item.name not in ('src', 'wpa_supplicant'):
            (wpa_stage / item.name).symlink_to(item)
    (wpa_stage / 'src').mkdir()
    for item in (wpa_upstream / 'src').iterdir():
        if item.name != 'drivers':
            (wpa_stage / 'src' / item.name).symlink_to(item)
    (wpa_stage / 'src/drivers').mkdir()
    for item in (wpa_upstream / 'src/drivers').iterdir():
        if item.name not in ('driver_sheng.c', 'nw_supplicant_frontend.c'):
            (wpa_stage / 'src/drivers' / item.name).symlink_to(item)
    (wpa_stage / 'wpa_supplicant').mkdir()
    for item in (wpa_upstream / 'wpa_supplicant').iterdir():
        if item.name != 'wpa_supplicant':
            (wpa_stage / 'wpa_supplicant' / item.name).symlink_to(item)

    sheng_c = (ATH12K_WIFI / 'userspace/driver_sheng.c').read_text()
    for old, new in [
        (
            '  int closing, failed, drain_scheduled;\n',
            '  int closing, failed, drain_scheduled, scan_pending;\n',
        ),
        (
            '  // The hint belongs to this first scan only; retries use upstream\'s search.\n'
            '  driver->join_frequency = 0;\n',
            '',
        ),
        (
            '      nw_control_put(&b, NW_CONTROL_ATTR_IE, parameters->extra_ies, parameters->extra_ies_len))\n'
            '    return sheng_invalid(&b);\n'
            '  return sheng_rpc(driver, &b, &reply);\n',
            '      nw_control_put(&b, NW_CONTROL_ATTR_IE, parameters->extra_ies, parameters->extra_ies_len))\n'
            '    return sheng_invalid(&b);\n'
            '  int result = sheng_rpc(driver, &b, &reply);\n'
            '  if (!result) {\n'
            '    // The hint belongs to this first scan only; retries use upstream\'s search.\n'
            '    driver->join_frequency = 0;\n'
            '    driver->scan_pending = 1;\n'
            '  }\n'
            '  return result;\n',
        ),
        (
            '    if (view->header.generation < driver->generation) return;\n'
            '    driver->generation = view->header.generation;\n'
            '    nw_control_client_generation(driver->client, driver->generation);\n',
            '    if (view->header.generation < driver->generation) return;\n'
            '    int generation_changed = view->header.generation > driver->generation;\n'
            '    driver->generation = view->header.generation;\n'
            '    nw_control_client_generation(driver->client, driver->generation);\n'
            '    if (generation_changed) {\n'
            '      os_memset(driver->bssid, 0, ETH_ALEN);\n'
            '      if (driver->scan_pending) {\n'
            '        driver->scan_pending = 0;\n'
            '        union wpa_event_data aborted;\n'
            '        os_memset(&aborted, 0, sizeof(aborted));\n'
            '        aborted.scan_info.aborted = 1;\n'
            '        wpa_supplicant_event(driver->context, EVENT_SCAN_RESULTS, &aborted);\n'
            '      }\n'
            '    }\n',
        ),
        (
            '  case NW_CONTROL_SCAN_DONE:\n'
            '    event.scan_info.aborted = view->header.status != NW_CONTROL_OK;\n',
            '  case NW_CONTROL_SCAN_DONE:\n'
            '    driver->scan_pending = 0;\n'
            '    event.scan_info.aborted = view->header.status != NW_CONTROL_OK;\n',
        ),
    ]:
        assert sheng_c.count(old) == 1, f'driver_sheng.c patch mismatch: {old[:60]!r}'
        sheng_c = sheng_c.replace(old, new)
    (wpa_stage / 'src/drivers/driver_sheng.c').write_text(sheng_c)

    fe_c = (ATH12K_WIFI / 'userspace/nw_supplicant_frontend.c').read_text()
    for old, new in [
        (
            '  case NW_CONTROL_DISCONNECT_REQUEST: result = fixed_command(supplicant, "DISCONNECT"); break;\n',
            '  case NW_CONTROL_DISCONNECT_REQUEST:\n'
            '    result = fixed_command(supplicant, "DISCONNECT");\n'
            '    if (fixed_command(supplicant, "REMOVE_NETWORK all")) result = -1;\n'
            '    break;\n',
        ),
        (
            '  case NW_CONTROL_POWER_REQUEST: {\n'
            '    uint32_t state;\n'
            '    if (!nw_control_get_u32(event, NW_CONTROL_ATTR_OPERSTATE, &state))\n'
            '      // Radio power does not select a network. Settings/wifid owns selection.\n'
            '      result = fixed_command(supplicant, "DISCONNECT");\n'
            '    break;\n'
            '  }\n',
            '  case NW_CONTROL_POWER_REQUEST: {\n'
            '    uint32_t state;\n'
            '    if (!nw_control_get_u32(event, NW_CONTROL_ATTR_OPERSTATE, &state)) {\n'
            '      // Radio power does not select a network. Settings/wifid owns selection.\n'
            '      result = fixed_command(supplicant, "DISCONNECT");\n'
            '      if (fixed_command(supplicant, "REMOVE_NETWORK all")) result = -1;\n'
            '    }\n'
            '    break;\n'
            '  }\n',
        ),
    ]:
        assert fe_c.count(old) == 1, f'nw_supplicant_frontend.c patch mismatch: {old[:60]!r}'
        fe_c = fe_c.replace(old, new)
    (wpa_stage / 'src/drivers/nw_supplicant_frontend.c').write_text(fe_c)

    wpa_src = wpa_stage / 'wpa_supplicant'
    build_out = Path('/var/tmp/unixnu-ext4/wpa-ios17')
    shutil.rmtree(build_out, ignore_errors=True)
    build_out.mkdir(parents=True, exist_ok=True)
    cflags = [
        '-target', 'arm64-apple-ios17.0',
        '-isysroot', str(SDK_ROOT),
        '-O2', '-g0', '-Wall', '-MMD',
        '-Werror=implicit-function-declaration',
        '-fstack-protector-strong',
        '-I' + str(ATH12K_WIFI / 'include'),
        '-I' + str(ATH12K_WIFI / 'userspace'),
        '-I' + str(wpa_src),
    ]
    ldflags = [
        '-target', 'arm64-apple-ios17.0',
        '-isysroot', str(SDK_ROOT),
        '-fuse-ld=/usr/bin/ld64.lld',
        '-Wl,-platform_version,ios,17.0,17.0',
        '-L' + str(SDK_ROOT / 'usr/lib'),
    ]
    (wpa_src / 'wpa_supplicant').unlink(missing_ok=True)
    cmd = [
        'make', f'-j{os.cpu_count() or 8}', 'wpa_supplicant',
        'CC=/opt/unixnu-linux/llvm/bin/clang',
        f'BUILDDIR={build_out}',
        f'EXTRA_CFLAGS={shlex.join(cflags)}',
        f'LDFLAGS={shlex.join(ldflags)}',
    ]
    subprocess.run(cmd, cwd=wpa_src, env=ENV, check=True)
    built_bin = build_out / 'wpa_supplicant'
    if not built_bin.is_file():
        built_bin = wpa_src / 'wpa_supplicant'
    assert built_bin.is_file(), 'wpa_supplicant output binary not found'

    exe = wifi_bin_dir / 'unixnu-wpa_supplicant'
    shutil.copy2(built_bin, exe)
    exe.chmod(0o755)
    ent_plist = OUT_DIR / 'wpa_supplicant.entitlements.plist'
    ent_plist.write_bytes(plistlib.dumps({'com.apple.private.security.no-container': True}))
    os.chmod(RCODESIGN, 0o755)
    subprocess.run([
        str(RCODESIGN), 'sign',
        '--digest', 'sha256',
        '--binary-identifier', 'org.unixnu.wifi.supplicant',
        '--entitlements-xml-file', str(ent_plist),
        str(exe),
    ], check=True)
    cdhash = verify_macho_signature(exe, need_entitlements=True)
    print(f'Built & signed {exe} ({exe.stat().st_size} bytes), CDHash={cdhash}')
    return cdhash


def detached_sign_launchd_cache(cache_path: Path, ident: str) -> str:
    """Create 4 KiB SHA-256 ad-hoc SuperBlob matching Apple codesign --detached."""
    data = cache_path.read_bytes()
    req_blob = struct.pack('>III', 0xFADE0C01, 12, 0)
    cms_blob = struct.pack('>II', 0xFADE0B01, 8)
    ident_bytes = ident.encode('utf-8') + b'\x00'

    # 88-byte v0x20400 CodeDirectory header (up to end_withExecSeg)
    hdr_size = 88
    n_special = 2
    n_code = (len(data) + 4095) // 4096
    hsz = 32
    ident_off = hdr_size
    hash_off = ident_off + len(ident_bytes) + n_special * hsz
    cd_len = hash_off + n_code * hsz

    header = struct.pack(
        '>9I4B4IQ3Q',
        0xFADE0C02,  # magic
        cd_len,      # length
        0x20400,     # version
        0x2,         # CS_ADHOC
        hash_off,    # hashOffset
        ident_off,   # identOffset
        n_special,   # nSpecialSlots
        n_code,      # nCodeSlots
        len(data),   # codeLimit
        hsz,         # hashSize
        2,           # kSecCodeSignatureHashSHA256
        0,           # platform
        12,          # log2(4096)
        0,           # spare2
        0,           # scatterOffset
        0,           # teamOffset
        0,           # spare3
        0,           # codeLimit64 (0 when < 4 GiB)
        0, 0, 0,     # execSegBase, execSegLimit, execSegFlags
    )
    assert len(header) == hdr_size

    # Special slot -2 = requirements hash; -1 = zero (no Info.plist)
    special_hashes = hashlib.sha256(req_blob).digest() + bytes(32)
    code_hashes = b''.join(
        hashlib.sha256(data[i:i + 4096]).digest()
        for i in range(0, len(data), 4096)
    )
    cd_blob = header + ident_bytes + special_hashes + code_hashes
    assert len(cd_blob) == cd_len

    # SuperBlob header (12 bytes) + 3 BlobIndex entries (24 bytes)
    sb_hdr_len = 12 + 3 * 8
    cd_off = sb_hdr_len
    req_off = cd_off + len(cd_blob)
    cms_off = req_off + len(req_blob)
    total_len = cms_off + len(cms_blob)

    superblob = (
        struct.pack('>III', 0xFADE0CC0, total_len, 3)
        + struct.pack('>II', 0x0, cd_off)
        + struct.pack('>II', 0x2, req_off)
        + struct.pack('>II', 0x10000, cms_off)
        + cd_blob + req_blob + cms_blob
    )
    cache_path.with_suffix('.plist.sig').write_bytes(superblob)
    cdhash = hashlib.sha256(cd_blob).hexdigest()[:40]
    print(f'Detached-signed {cache_path.name} ({len(data)} bytes, {n_code} pages), CDHash={cdhash}')
    return cdhash


def build_launchd_cache(stock_dir: Path, xpc_dir: Path) -> str:
    orig_raw = (stock_dir / 'launchd.plist').read_bytes()
    merged = plistlib.loads(orig_raw)
    assert merged.get('VersionNumber') == 7, f"Unexpected launchd cache version {merged.get('VersionNumber')}"
    jobs = merged['LaunchDaemons']

    stock_job_key = '/System/Library/LaunchDaemons/com.apple.BlueTool.plist'
    daemon_key = '/System/Library/LaunchDaemons/com.apple.bluetoothd.plist'
    owner_key = '/System/Library/LaunchDaemons/org.unixnu.bluetooth.bluetool.plist'
    wifi_key = '/System/Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist'
    assert stock_job_key in jobs and jobs[stock_job_key].get('MachServices', {}).get('com.apple.BlueTool') is True
    assert daemon_key in jobs

    del jobs[stock_job_key]
    jobs[owner_key] = {
        'Label': 'org.unixnu.bluetooth.bluetool',
        'ProgramArguments': ['/private/var/ngpu/bt-bin/BlueTool', '-R'],
        'MachServices': {'com.apple.BlueTool': True},
        'UserName': 'root',
        'RunAtLoad': True,
        'KeepAlive': True,
        'ThrottleInterval': 3,
        'ProcessType': 'Interactive',
    }
    jobs[daemon_key]['ProgramArguments'] = ['/private/var/ngpu/bt-bin/bluetoothd'] + list(
        jobs[daemon_key].get('ProgramArguments', ['/usr/sbin/bluetoothd'])[1:]
    )
    jobs[daemon_key].pop('Program', None)

    jobs[wifi_key] = {
        'Label': 'org.unixnu.wifi.supplicant',
        'ProgramArguments': [
            '/private/var/ngpu/wifi-bin/unixnu-wpa_supplicant',
            '-Dsheng', '-ien0', '-c/private/var/ngpu/etc/wifi/wpa_supplicant.conf', '-q',
        ],
        'RunAtLoad': True,
        'KeepAlive': True,
        'ThrottleInterval': 3,
        'UserName': 'root',
        'Umask': 0o77,
        'ProcessType': 'Interactive',
        'StandardOutPath': '/var/log/unixnu-wifi.log',
        'StandardErrorPath': '/var/log/unixnu-wifi.log',
    }

    # Guard: every untouched LaunchDaemon remains byte/dict identical, and exactly 1 job vends com.apple.BlueTool
    orig_cmp = plistlib.loads(orig_raw)
    new_cmp = plistlib.loads(plistlib.dumps(merged, fmt=plistlib.FMT_BINARY))
    for k in (stock_job_key, owner_key, daemon_key, wifi_key):
        orig_cmp['LaunchDaemons'].pop(k, None)
        new_cmp['LaunchDaemons'].pop(k, None)
    assert orig_cmp == new_cmp, 'Unexpected edit outside BlueTool / bluetoothd / wifi.supplicant in launchd.plist'
    assert sum(1 for j in jobs.values() if 'com.apple.BlueTool' in j.get('MachServices', {})) == 1

    cache_bytes = plistlib.dumps(merged, fmt=plistlib.FMT_BINARY)
    assert plistlib.loads(cache_bytes) == merged, 'binary1 plist round-trip mismatch'

    cache_path = xpc_dir / 'launchd.plist'
    cache_path.write_bytes(cache_bytes)
    for extra in ('extensions.plist', 'extensions.plist.sig', 'foreground_user_endpoints.plist'):
        (xpc_dir / extra).write_bytes((stock_dir / extra).read_bytes())

    return detached_sign_launchd_cache(cache_path, 'org.unixnu.bluetooth.launchd-cache')


def pad8(data: bytes) -> bytes:
    return data + bytes(-len(data) % 8)


def pack_ngpuadd2(entries, dst: Path) -> int:
    chunks = []
    for rel, mode, raw in entries:
        name_b = rel.encode('utf-8') + b'\x00'
        packed = zlib.compress(raw, 9)
        chunks.append(struct.pack('<IIQQ', len(name_b), mode, len(raw), len(packed)))
        chunks.append(pad8(name_b))
        chunks.append(pad8(packed))
    body = b''.join(chunks)
    total = 24 + len(body)
    dst.write_bytes(b'NGPUADD2' + struct.pack('<IIQ', len(entries), 0, total) + body)
    return total


def main():
    stock_dir = OUT_DIR / 'stock'
    inc_dir = OUT_DIR / 'inc'
    bin_dir = OUT_DIR / 'bin'
    wifi_bin_dir = OUT_DIR / 'wifi-bin'
    xpc_dir = OUT_DIR / 'xpc'
    bin_dir.mkdir(parents=True, exist_ok=True)
    wifi_bin_dir.mkdir(parents=True, exist_ok=True)
    xpc_dir.mkdir(parents=True, exist_ok=True)

    extract_stock_21h461_files(stock_dir)
    bluetool_cdhash = build_bluetool(inc_dir, bin_dir)
    bluetoothd_cdhash = build_bluetoothd(stock_dir / 'bluetoothd', bin_dir)
    supplicant_cdhash = build_wpa_supplicant(wifi_bin_dir)
    cache_cdhash = build_launchd_cache(stock_dir, xpc_dir)

    audio_cdhash = json.loads((AUDIO_DIR / 'trust.json').read_text())['cdhash'].lower()
    audio_bin = (AUDIO_DIR / 'ShengAudio.driver/ShengAudio').read_bytes()
    audio_plist = (AUDIO_DIR / 'ShengAudio.driver/Info.plist').read_bytes()
    cam_cdhash = json.loads((CAM_DIR / 'trust.json').read_text())['cdhash'].lower()
    cam_bin = (CAM_DIR / 'H10ISP.mediacapture').read_bytes()

    for fn in ('amss.bin', 'm3.bin', 'board-2.bin', 'regdb.bin'):
        assert (WIFI_FW_DIR / fn).is_file(), f'Missing WCN6855 firmware {WIFI_FW_DIR / fn}'

    entries = [
        ('audio/ShengAudio.driver/ShengAudio', 0o755, audio_bin),
        ('audio/ShengAudio.driver/Info.plist', 0o644, audio_plist),
        ('cam/H10ISP.mediacapture', 0o755, cam_bin),
        ('bt-bin/BlueTool', 0o755, (bin_dir / 'BlueTool').read_bytes()),
        ('bt-bin/bluetoothd', 0o755, (bin_dir / 'bluetoothd').read_bytes()),
        ('bt-xpc/launchd.plist', 0o644, (xpc_dir / 'launchd.plist').read_bytes()),
        ('bt-xpc/launchd.plist.sig', 0o644, (xpc_dir / 'launchd.plist.sig').read_bytes()),
        ('bt-xpc/extensions.plist', 0o644, (xpc_dir / 'extensions.plist').read_bytes()),
        ('bt-xpc/extensions.plist.sig', 0o644, (xpc_dir / 'extensions.plist.sig').read_bytes()),
        ('bt-xpc/foreground_user_endpoints.plist', 0o644, (xpc_dir / 'foreground_user_endpoints.plist').read_bytes()),
        ('wifi-bin/unixnu-wpa_supplicant', 0o755, (wifi_bin_dir / 'unixnu-wpa_supplicant').read_bytes()),
        ('etc/wifi/wpa_supplicant.conf', 0o600, b'ctrl_interface=/var/run/wpa_supplicant\nap_scan=1\n'),
        ('wifi-fw/amss.bin', 0o644, (WIFI_FW_DIR / 'amss.bin').read_bytes()),
        ('wifi-fw/m3.bin', 0o644, (WIFI_FW_DIR / 'm3.bin').read_bytes()),
        ('wifi-fw/board-2.bin', 0o644, (WIFI_FW_DIR / 'board-2.bin').read_bytes()),
        ('wifi-fw/regdb.bin', 0o644, (WIFI_FW_DIR / 'regdb.bin').read_bytes()),
    ]
    addon_path = OUT_DIR / 'gaokun-runtime.ngpuadd2'
    total = pack_ngpuadd2(entries, addon_path)

    cdhashes = sorted({audio_cdhash, cam_cdhash, bluetool_cdhash, bluetoothd_cdhash, supplicant_cdhash, cache_cdhash})
    assert len(cdhashes) == 6
    trust = {
        'cdhashes': cdhashes,
        'components': {
            'audio': audio_cdhash,
            'camera': cam_cdhash,
            'bluetool': bluetool_cdhash,
            'bluetoothd': bluetoothd_cdhash,
            'wpa_supplicant': supplicant_cdhash,
            'launchd_cache': cache_cdhash,
        },
        'addon_bytes': total,
    }
    (OUT_DIR / 'trust.json').write_text(json.dumps(trust, indent=2) + '\n')
    print(f'Packed {addon_path} ({total} bytes), 6 CDHashes={cdhashes}')


if __name__ == '__main__':
    main()
