#!/usr/bin/env python3
"""Build R3 archives on Linux:
1) libGaokunRamRoot.a (GaokunRamRoot + NativeRamBlock + IOBlockStorageDevice bindings)
2) libNativeLegacyDisplay.late.a (NativeLegacyDisplay + NativeKeyStoreEvents + GaokunR3Probes + IOMobileGraphicsFamily bindings)
"""
import hashlib, json, os, shutil, struct, subprocess, sys
from pathlib import Path

TREE = Path('/var/tmp/unixnu-ext4/UniXNU/out/gaokun3/ipados-17.7.11-21H461/gaokun3/tree')
SRC_UNIXNU = Path('/mnt/x/Gaokun3-UniXNU/UniXNU')
SRC_BOARD = Path('/var/tmp/unixnu-ext4/UniXNU-gaokun3')
R2_KERNEL = Path('/mnt/e/Gaokun3-Rootfs/r2/xnu_gaokun3.macho')
R1_PLAN = Path('/mnt/e/Gaokun3-Rootfs/r1/xnu_gaokun3.json')
STORAGE_BIND_S = Path('/mnt/e/Gaokun3-Rootfs/storage-abi/io-block-storage-bindings.S')

sys.path.insert(0, str(SRC_UNIXNU / 'kits/XnuPrelink'))
from native_prelink import macho, backed_offset, exports

ENV = dict(
    os.environ,
    PATH='/opt/unixnu-linux/CommandLineTools/usr/bin:/opt/unixnu-linux/bin:/opt/unixnu-linux/llvm/bin:' + os.environ.get('PATH', ''),
    LC_ALL='C',
    UNIXNU_SDKROOT=str(TREE / '.cache/fakeroot'),
    UNIXNU_SDK_VERSION='17.0',
    UNIXNU_PLATFORM_PATH=str(TREE / '.cache/fakeroot/Platforms/iPhoneOS.platform'),
    CROSS_CLANG='/opt/unixnu-linux/llvm/bin/clang',
    DARWIN_TRIPLE='arm64-apple-ios17.0',
    CROSS_EXTRA_FLAGS='-mllvm -disable-atexit-based-global-dtor-lowering',
    CCC_OVERRIDE_OPTIONS='# +-Wno-missing-designated-field-initializers +-Wno-unused-but-set-global',
)

LLVM_OBJCOPY = shutil.which('llvm-objcopy', path=ENV['PATH'])
assert LLVM_OBJCOPY, 'llvm-objcopy not found'
print(f'Using llvm-objcopy: {LLVM_OBJCOPY}')

RECORD = json.loads((TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
BSD_RECORD = json.loads((TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/bsd_init.o.json').read_text().strip().rstrip(','))

def compile_with_record(rec, src: Path, dst: Path, extra_flags=()):
    cmd, i, args = [], 0, rec['arguments']
    while i < len(args):
        v = args[i]
        if v == rec['file']:
            cmd.append(str(src))
        elif v == '-o':
            cmd += ['-o', str(dst)]; i += 1
        elif v in ('-MF', '-MJ'):
            i += 1
        elif v == '-Xclang' and args[i+1].startswith('-W'):
            i += 1
        elif not v.startswith('-W') and v not in ('-MD', '-MP'):
            cmd.append(v)
        i += 1
    cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
            '-Wno-c99-designator', '-Wno-reorder-init-list',
            '-Wno-deprecated-enum-enum-conversion', '-Wno-unnecessary-virtual-specifier',
            '-I', str(TREE / '.cache/xnu-work/osfmk'),
            *extra_flags]
    r = subprocess.run(cmd, cwd=rec['directory'], env=ENV, capture_output=True, text=True)
    if r.returncode:
        print(f'FAILED compiling {src}:')
        print(r.stdout + r.stderr)
        raise SystemExit(1)
    print(f'  OK {src.name} -> {dst.name}')

def compile_cpp(src: Path, dst: Path, extra_flags=()):
    compile_with_record(RECORD, src, dst, extra_flags)

def compile_c_bsd(src: Path, dst: Path, extra_flags=()):
    compile_with_record(BSD_RECORD, src, dst, extra_flags)

# ==============================================================================
# Load R2_KERNEL reference image for prelinked ABI verification
# ==============================================================================
blob = R2_KERNEL.read_bytes()
image = macho(blob)
names = {n: v for v, group in exports(blob, image).items() for n in group}

def read(va, n):
    at = backed_offset(image['segments'], va, n, len(blob))
    return blob[at:at + n]

# ==============================================================================
# PART 1: libGaokunRamRoot.a (GaokunRamRoot + NativeRamBlock + GaokunWatchdogPolicy + storage bindings)
# ==============================================================================
print('=== [A] Building libGaokunRamRoot.a (GaokunRamRoot + NativeRamBlock + GaokunWatchdogPolicy) ===')
ram_out = Path('/mnt/e/Gaokun3-Rootfs/gaokun-ram-root')
ram_out.mkdir(parents=True, exist_ok=True)
storage_inc = ['-I', str(TREE / 'build/storage-abi/include')]

# Verify IOStorage::gMetaClass in R2_KERNEL and emit io-storage-bindings.S
iostor_vptr = 0xfffffff005cb7db0 + 16
iostor = struct.unpack('<180Q', read(iostor_vptr, 180 * 8))
assert iostor[168] == 0xfffffff00497da20 and iostor[169] == 0xfffffff00497da34, 'IOStorage vtable mismatch'
gm_pc = iostor[7]
gm_adrp, gm_add, gm_ret = struct.unpack('<3I', read(gm_pc, 12))
assert (gm_adrp & 0x9f00001f) == 0x90000000 and (gm_add & 0xffc003ff) == 0x91000000 and gm_ret == 0xd65f03c0
gm_imm = ((gm_adrp >> 5 & 0x7ffff) << 2) | (gm_adrp >> 29 & 3)
if gm_imm & 0x100000: gm_imm -= 0x200000
iostor_meta = (gm_pc & ~4095) + (gm_imm << 12) + ((gm_add >> 10) & 4095)
assert iostor_meta == 0xfffffff006add360, f'unexpected IOStorage::gMetaClass {iostor_meta:#x}'
print(f'  Verified IOStorage vtable at {iostor_vptr:#x}, gMetaClass={iostor_meta:#x}')

iostor_bind_s = ram_out / 'io-storage-bindings.S'
iostor_bind_o = ram_out / 'io-storage-bindings.o'
iostor_bind_s.write_text(f'.globl __ZN9IOStorage10gMetaClassE\n.set __ZN9IOStorage10gMetaClassE, {iostor_meta:#x}\n')
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(iostor_bind_s), '-o', str(iostor_bind_o)], env=ENV, check=True)

compile_cpp(SRC_BOARD / 'drivers/GaokunRamRoot/GaokunRamRoot.cpp', ram_out / 'GaokunRamRoot.o', storage_inc)
compile_cpp(SRC_UNIXNU / 'drivers/RamBlock/NativeRamBlock.cpp', ram_out / 'NativeRamBlock.o',
            [*storage_inc, '-I', str(SRC_UNIXNU / 'drivers/RamBlock')])
compile_c_bsd(SRC_BOARD / 'drivers/GaokunR3Support/GaokunWatchdogPolicy.c', ram_out / 'GaokunWatchdogPolicy.o')

bind_o = ram_out / 'io-block-storage-bindings.o'
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(STORAGE_BIND_S), '-o', str(bind_o)], env=ENV, check=True)
lib_ram = ram_out / 'libGaokunRamRoot.a'
lib_ram.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', str(lib_ram),
                str(ram_out / 'GaokunRamRoot.o'),
                str(ram_out / 'NativeRamBlock.o'),
                str(ram_out / 'GaokunWatchdogPolicy.o'),
                str(bind_o),
                str(iostor_bind_o)], env=ENV, check=True)
print(f'Built {lib_ram} ({lib_ram.stat().st_size} bytes)')

# ==============================================================================
# PART 2: libNativeLegacyDisplay.late.a (GopFramebuffer + AppleKeyStoreState)
# ==============================================================================
print('=== [B] Auditing IOMobileGraphicsFamily & building libNativeLegacyDisplay.late.a ===')
disp_out = TREE / 'build/native-legacy-display'
disp_out.mkdir(parents=True, exist_ok=True)

def vptr(pc):
    a, b, c = struct.unpack('<3I', read(pc, 12))
    assert a & 0x9f00001f == 0x90000008 and b & 0xffc003ff == 0x91000108 and c == 0x91004108
    imm = ((a >> 5) & 0x7ffff) * 4 + ((a >> 29) & 3)
    if imm & (1 << 20): imm -= 1 << 21
    return (pc & ~4095) + (imm << 12) + ((b >> 10) & 4095) + 16

legacy_vptr = vptr(0xfffffff0057865d8)
legacy = struct.unpack('<358Q', read(legacy_vptr, 358 * 8))
pure = [i for i, va in enumerate(legacy) if va == names['___cxa_pure_virtual']]
assert pure == [211, 213, 245, 246, 306, 307, 337, 338, 345], f'unexpected pure slots: {pure}'
print(f'  Verified IOMobileFramebufferLegacy vtable at {legacy_vptr:#x} (358 slots, 9 pure)')

# Generate OriginalLegacyFramebufferABI.h (exact iOS 17.7.11 layout)
header = '''// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];};
static constexpr unsigned kLegacyVsyncClients=5592;
static constexpr unsigned kRequestRect0=17,kRequestRect1=81,kRequestMasks=792,kRequestOptions=804,kRequestDims=816,kRequestSurfaces=2624;
#define NATIVE_LEGACY_LEAVES(LEAF) LEAF(211) LEAF(245) LEAF(246) LEAF(306) LEAF(307) LEAF(338) LEAF(345)
class IOMobileFramebufferLegacy : public IOService {
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[0x18a0-sizeof(IOService)];
public:
 void installBootDimensions(uint32_t width,uint32_t height) {
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5808)=width;
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5812)=height;
 }
 const OriginalLegacySwapRequest *pendingSwapRequest() const {
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+5480,sizeof(request));return request;
 }
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+5472,8);memcpy(&head,self+5480,8);memcpy(&tail,self+5488,8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+2960,8);memcpy(&previous,bytes+2968,8);
  if(previous!=self+5480)return false;
  if(next) {
   const void *link=self+5480;
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+2968,&link,8);
  } else if(tail!=bytes+2960)return false;
  memcpy(self+5472,&request,8);
  if(next) {memcpy(self+5480,&next,8);}
  else {const void *empty=nullptr,*emptyTail=self+5480;memcpy(self+5480,&empty,8);memcpy(self+5488,&emptyTail,8);}
  return true;
 }
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
for i in range(168, 358):
    if i == 184: header += ' virtual bool isMainDisplay();\n'
    elif i == 188: header += ' virtual IOReturn getDotPitch(uint32_t *);\n'
    elif i == 213: header += ' virtual IOReturn supportedFrameInfo(uint32_t,uint32_t *,char *,uint32_t *)=0;\n'
    elif i == 249: header += ' virtual void getDisplayDimensions(uint32_t *,uint32_t *);\n'
    elif i == 290: header += ' virtual void kickSwapQueue();\n'
    elif i == 296: header += ' virtual bool validateSwap(const OriginalLegacySwapRequest *);\n'
    elif i == 295: header += ' virtual void completeCurrentSwap();\n'
    elif i == 337: header += ' virtual IOReturn collectCompletionReports(uint32_t,void *,uint32_t *,uint32_t)=0;\n'
    elif i == 288: header += ' virtual bool startHardware();\n'
    elif i == 354: header += ' virtual int applyStateRequest(OriginalLegacyStateRequest *,bool);\n'
    elif i == 301: header += ' virtual bool getRefreshAttributes(uint64_t *,bool);\n'
    elif i in pure: header += f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n'
    else: header += f' virtual __attribute__((deprecated("Unclassified ABI"))) void opaque{i}();\n'
header += '};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)==0x18a0,"Actual original instance extent");\n'
(disp_out / 'OriginalLegacyFramebufferABI.h').write_text(header)

legacy_o = disp_out / 'NativeLegacyDisplay.o'
compile_cpp(SRC_UNIXNU / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp', legacy_o,
            ['-I', str(disp_out), '-I', str(SRC_UNIXNU / 'drivers/GopFramebuffer')])

# Inspect compiled NativeLegacyDisplay.o vtable and generate bindings
raw = legacy_o.read_bytes()
limg = macho(raw)
st = next(p for c, p, _ in limg['commands'] if c == 2)
sy, count, strings, _ = struct.unpack_from('<4I', raw, st + 8)
symbols = []
for i in range(count):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', raw, sy + i * 16)
    symbols.append((raw[strings + ix:raw.index(b'\0', strings + ix)].decode(), va, kind))
vtable = next(va for name, va, _ in symbols if name == '__ZTV19NativeLegacyDisplay')
relocs = {}
for seg in limg['segments']:
    for sec in seg['sections']:
        if sec['va'] <= vtable < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', raw, sec['command_offset'] + 56)
            for i in range(rc):
                off, bits = struct.unpack_from('<2I', raw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    relocs[sec['va'] + off] = symbols[bits & 0xffffff][0]
compiled = [relocs.get(vtable + 16 + i * 8) for i in range(358)]
assert all(compiled), 'missing slot in NativeLegacyDisplay vtable'

bindings = {
    '__ZN25IOMobileFramebufferLegacyC2EPK11OSMetaClass': 0xfffffff0057865cc,
    '__ZN25IOMobileFramebufferLegacyD2Ev': 0xfffffff005786618,
    '__ZN25IOMobileFramebufferLegacy10gMetaClassE': 0xfffffff006b35940,
    '__ZTV25IOMobileFramebufferLegacy': legacy_vptr - 16,
}
for i, name in enumerate(compiled):
    if '25IOMobileFramebufferLegacy' in name:
        bindings[name] = legacy[i]
for name, address, field, wide in [
    ('descriptor', 0xfffffff004b9ead0, 48, True), ('width', 0xfffffff004b9ebbc, 88, True),
    ('height', 0xfffffff004b9ebc4, 96, True), ('stride', 0xfffffff004b9ebd4, 104, True),
    ('allocation', 0xfffffff004b9ebfc, 144, True), ('format', 0xfffffff004b9ebac, 128, False),
    ('planes', 0xfffffff004b9ebf4, 152, False),
]:
    expected = (0xf9400000 if wide else 0xb9400000) | ((field // (8 if wide else 4)) << 10)
    assert read(address, 8) == struct.pack('<2I', expected, 0xd65f03c0), f'IOSurface getter mismatch: {name}'
    bindings['_native_legacy_surface_' + name] = address

assert read(0xfffffff005796720, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0831ff8')
assert read(0xfffffff00579ebb8, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0031ff8')
bindings['_native_legacy_vsync_notify'] = 0xfffffff005796720
bindings['_native_legacy_set_refresh_properties'] = 0xfffffff00579ebb8

asm = disp_out / 'original-bindings.S'
asm.write_text(''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(bindings.items())))
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(asm), '-o', str(disp_out / 'original-bindings.o')], env=ENV, check=True)

# Strip __mod_init_func & globalize static init for late registration
legacy_late = disp_out / 'NativeLegacyDisplay.late.o'
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp',
                str(legacy_o), str(legacy_late)], env=ENV, check=True)

# Compile AppleKeyStoreState (NativeKeyStoreEvents.cpp) & stage late init
aks_o = disp_out / 'NativeKeyStoreEvents.o'
aks_late = disp_out / 'NativeKeyStoreEvents.late.o'
compile_cpp(SRC_UNIXNU / 'drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp', aks_o)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_NativeKeyStoreEvents.cpp',
                str(aks_o), str(aks_late)], env=ENV, check=True)

# Compile GaokunR3Probes.cpp
probes_o = disp_out / 'GaokunR3Probes.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunR3Probes.cpp', probes_o)

# ==============================================================================
# PART 3: NativeHidInput (IOHIDDevice) + GaokunI2cTouch (GENI i2c4 0x4f)
# ==============================================================================
print('=== [C] Auditing IOHIDFamily & building NativeHidInput + GaokunI2cTouch ===')
hid_out = disp_out / 'hid'
hid_out.mkdir(parents=True, exist_ok=True)

hid_vptr = 0xfffffff005d045c0
hid_methods = struct.unpack('<207Q', read(hid_vptr, 207 * 8))
hid_base = struct.unpack('<168Q', read(names['__ZTV9IOService'] + 16, 168 * 8))
hid_changed = [i for i in range(168) if hid_methods[i] != hid_base[i]]
assert hid_changed == [0, 1, 7, 12, 14, 21, 23, 76, 81, 82, 86, 87, 91, 92, 93, 101, 132, 140], f'unexpected hid overrides: {hid_changed}'
assert [i for i, a in enumerate(hid_methods) if a == names['___cxa_pure_virtual']] == [180], 'unexpected pure hid slot'
assert read(0xfffffff004ad94f8, 0x20) == bytes.fromhex('fd7bbfa9fd0300912bd90094489100f008011791080000f9fd7bc1a8c0035fd6')
assert hid_methods[181] == 0xfffffff004add0c4
print(f'  Verified IOHIDDevice vtable at {hid_vptr:#x} (207 slots, handleReport={hid_methods[181]:#x})')

hid_header = '''// Generated from the qualified original image; opaque private storage only.
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
class IOHIDDevice : public IOService {
 OSDeclareAbstractStructors(IOHIDDevice)
 unsigned char originalPrivate[0xd0-sizeof(IOService)];
public:
 using IOService::setProperty;
 IOReturn Dispatch(IORPC) override;
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 bool setProperty(const OSSymbol *,OSObject *) override;
 bool willTerminate(IOService *,IOOptionBits) override;
 IOReturn configureReport(IOReportChannelList *,IOReportConfigureAction,void *,void *) override;
 IOReturn updateReport(IOReportChannelList *,IOReportUpdateAction,void *,void *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 IOReturn message(UInt32,IOService *,void *) override;
 IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **) override;
'''
for i in range(168, 207):
    if i == 171: hid_header += ' virtual OSString *newTransportString() const;\n'
    elif i == 173: hid_header += ' virtual OSString *newProductString() const;\n'
    elif i == 180: hid_header += ' virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const=0;\n'
    elif i == 181: hid_header += ' virtual IOReturn handleReport(IOMemoryDescriptor *,unsigned,IOOptionBits);\n'
    else: hid_header += f' virtual __attribute__((deprecated("Unqualified ABI"))) void opaque{i}();\n'
hid_header += '};\nstatic_assert(sizeof(IOHIDDevice)==0xd0,"Original device instance size");\n'
(hid_out / 'OriginalHidDeviceABI.h').write_text(hid_header)

hid_o = hid_out / 'NativeHidInput.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/NativeHidInput.cpp', hid_o, ['-I', str(hid_out)])

hraw = hid_o.read_bytes()
himg = macho(hraw)
hst = next(p for c, p, _ in himg['commands'] if c == 2)
hsy, hcount, hstrings, _ = struct.unpack_from('<4I', hraw, hst + 8)
hsymbols = []
for i in range(hcount):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', hraw, hsy + i * 16)
    hsymbols.append((hraw[hstrings + ix:hraw.index(b'\0', hstrings + ix)].decode(), va, kind))
hvt = next(va for name, va, _ in hsymbols if name == '__ZTV14NativeHidInput')
hrelocs = {}
for seg in himg['segments']:
    for sec in seg['sections']:
        if sec['va'] <= hvt < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', hraw, sec['command_offset'] + 56)
            for i in range(rc):
                off, bits = struct.unpack_from('<2I', hraw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    hrelocs[sec['va'] + off] = hsymbols[bits & 0xffffff][0]
hcompiled = [hrelocs.get(hvt + 16 + i * 8) for i in range(207)]
assert all(hcompiled), 'missing slot in NativeHidInput vtable'

hbindings = {
    '__ZN11IOHIDDeviceC2EPK11OSMetaClass': 0xfffffff004ad94f8,
    '__ZN11IOHIDDeviceD2Ev': 0xfffffff004ad9518,
    '__ZN11IOHIDDevice10gMetaClassE': 0xfffffff006ae6fa0,
    '__ZTV11IOHIDDevice': hid_vptr - 16,
}
for i, name in enumerate(hcompiled):
    if '11IOHIDDevice' in name:
        hbindings[name] = hid_methods[i]
for vt_name in ('__ZTV19GaokunSmartCoverHid', '__ZTV20GaokunOrientationHid'):
    vt_va = next((va for name, va, _ in hsymbols if name == vt_name), None)
    if vt_va is not None:
        for i in range(207):
            nm = hrelocs.get(vt_va + 16 + i * 8)
            if nm and '11IOHIDDevice' in nm:
                hbindings[nm] = hid_methods[i]

hasm = hid_out / 'hid-original-bindings.S'
hasm.write_text(''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(hbindings.items())))
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(hasm), '-o', str(hid_out / 'hid-original-bindings.o')], env=ENV, check=True)

hid_late = hid_out / 'NativeHidInput.late.o'
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_NativeHidInput.cpp',
                str(hid_o), str(hid_late)], env=ENV, check=True)

touch_o = hid_out / 'GaokunI2cTouch.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunI2cTouch.cpp', touch_o)

# ==============================================================================
# PART 3b: GaokunAlsService (IOHIDEventService 21H461 ABI + SLPI TCS3701 ALS)
# ==============================================================================
print('=== [C2] Auditing IOHIDEventService & building GaokunAls ===')
esvc_vptr = 0xfffffff005d05e10
esvc_methods = struct.unpack('<219Q', read(esvc_vptr, 219 * 8))
esvc_changed = [i for i in range(168) if esvc_methods[i] != hid_base[i]]
assert esvc_changed == [0, 1, 7, 12, 14, 21, 44, 86, 87, 89, 91, 92, 93, 101, 132, 140], f'unexpected esvc overrides: {esvc_changed}'
assert [i for i, a in enumerate(esvc_methods) if a == names['___cxa_pure_virtual']] == [], 'unexpected pure esvc slot'
assert read(0xfffffff004aeaff4, 0x10) == bytes.fromhex('fd7bbfa9fd0300916c920094c89000d0')
assert esvc_methods[168] == 0xfffffff004aed0c8
assert esvc_methods[198] == 0xfffffff004aee85c
assert esvc_methods[199] == 0xfffffff004aeea58
assert esvc_methods[200] == 0xfffffff004aeeafc
assert esvc_methods[201] == 0xfffffff004aeeba0
assert read(0xfffffff004afba78, 0x10) == bytes.fromhex('fc6fbaa9fa6701a9f85f02a9f65703a9')
print(f'  Verified IOHIDEventService vtable at {esvc_vptr:#x} (219 slots, 0 pure, dispatchEvent={esvc_methods[198]:#x})')

esvc_header = '''// Generated from the qualified original image; opaque private storage only.
#pragma once
#include <IOKit/IOService.h>
class IOHIDEventService : public IOService {
 OSDeclareAbstractStructors(IOHIDEventService)
 unsigned char originalPrivate[0xc8-sizeof(IOService)];
public:
 using IOService::setProperty;
 IOReturn Dispatch(IORPC) override;
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *properties) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 void close(IOService *forClient, IOOptionBits options=0) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 IOReturn message(UInt32,IOService *,void *) override;
 IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **) override;
'''
esvc_named = {
    168: ' virtual bool handleStart(IOService *provider);\n',
    169: ' virtual void handleStop(IOService *provider);\n',
    198: ' virtual void dispatchEvent(OSObject *event, IOOptionBits options=0);\n',
    199: ' virtual UInt32 getPrimaryUsagePage();\n',
    200: ' virtual UInt32 getPrimaryUsage();\n',
    201: ' virtual OSObject *copyEvent(UInt32 type, OSObject *matching, IOOptionBits options);\n',
}
for i in range(168, 219):
    esvc_header += esvc_named.get(i, f' virtual __attribute__((deprecated("Unqualified ABI"))) void opaque{i}();\n')
esvc_header += '''};
static_assert(sizeof(IOHIDEventService)==0xc8,"Original event service instance size");
extern "C" OSObject *gaokun_hid_als_event(uint64_t timeStamp, uint32_t level, uint32_t ch0, uint32_t ch1, uint32_t ch2, uint32_t ch3, IOOptionBits options);
'''
(hid_out / 'OriginalHidEventServiceABI.h').write_text(esvc_header)

als_o = hid_out / 'GaokunAls.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunAls.cpp', als_o, ['-I', str(hid_out)])

araw = als_o.read_bytes()
aimg = macho(araw)
ast = next(p for c, p, _ in aimg['commands'] if c == 2)
asy, acount, astrings, _ = struct.unpack_from('<4I', araw, ast + 8)
asymbols = []
for i in range(acount):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', araw, asy + i * 16)
    asymbols.append((araw[astrings + ix:araw.index(b'\0', astrings + ix)].decode(), va, kind))
avt = next(va for name, va, _ in asymbols if name == '__ZTV16GaokunAlsService')
arelocs = {}
for seg in aimg['segments']:
    for sec in seg['sections']:
        if sec['va'] <= avt < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', araw, sec['command_offset'] + 56)
            for i in range(rc):
                off, bits = struct.unpack_from('<2I', araw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    arelocs[sec['va'] + off] = asymbols[bits & 0xffffff][0]
acompiled = [arelocs.get(avt + 16 + i * 8) for i in range(219)]
assert all(acompiled), 'missing slot in GaokunAlsService vtable'

als_bindings = {
    '__ZN17IOHIDEventServiceC2EPK11OSMetaClass': 0xfffffff004aeaff4,
    '__ZN17IOHIDEventServiceD2Ev': 0xfffffff004aeb034,
    '__ZN17IOHIDEventService10gMetaClassE': 0xfffffff006ae7090,
    '__ZTV17IOHIDEventService': esvc_vptr - 16,
    '_gaokun_hid_als_event': 0xfffffff004afba78,
}
for i, name in enumerate(acompiled):
    if '17IOHIDEventService' in name:
        als_bindings[name] = esvc_methods[i]

als_asm = hid_out / 'als-original-bindings.S'
als_asm.write_text(''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(als_bindings.items())))
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(als_asm), '-o', str(hid_out / 'als-original-bindings.o')], env=ENV, check=True)

als_late = hid_out / 'GaokunAls.late.o'
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunAls.cpp',
                str(als_o), str(als_late)], env=ENV, check=True)

# ==============================================================================
# PART 4: GaokunUsbXhci (AppleUSBXHCI 21H461 ABI + SC8280XP DWC3 host controllers)
# ==============================================================================
print('=== [D] Auditing AppleUSBXHCI (21H461) & building GaokunUsbXhci ===')
usb_out = disp_out / 'usb'
usb_out.mkdir(parents=True, exist_ok=True)

kc_blob = Path('/mnt/e/Gaokun3-Rootfs/ipsw/21H461/kernelcache.decompressed').read_bytes()
kc_img = macho(kc_blob)
SLIDE = -0x1000000
def kc_read(va, n):
    at = backed_offset(kc_img['segments'], va, n, len(kc_blob))
    return kc_blob[at:at + n]

xhci_orig_vptr = 0xfffffff006dd4d48
xhci_orig_methods = struct.unpack('<299Q', kc_read(xhci_orig_vptr, 299 * 8))
# Verify key instruction signatures in AppleUSBXHCI
assert kc_read(0xfffffff005e1d5ac, 24) == bytes.fromhex('08f0109108fddf081f0100726800805200019f1ac0035fd6')  # slot 188 getDesiredPowerState
assert xhci_orig_methods[188] == 0xfffffff005e1d5ac
assert xhci_orig_methods[229] == 0xfffffff005ec0cd4
assert xhci_orig_methods[290] == 0xfffffff005ecf41c
assert xhci_orig_methods[291] == 0xfffffff005ecf424
assert xhci_orig_methods[292] == 0xfffffff005ecf42c
assert xhci_orig_methods[293] == 0xfffffff005ecf438
assert kc_read(0xfffffff005ebdb40, 12) == bytes.fromhex('fd7bbfa9fd03009121d20094')  # AppleUSBXHCI::C2
print(f'  Verified AppleUSBXHCI vtable at {xhci_orig_vptr+SLIDE:#x} (299 slots, size=0xe48)')

xhci_header = '''// Generated from verified iPadOS 17.7.11 (21H461) AppleUSBXHCI ABI; opaque private storage only.
#pragma once
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
class AppleUSBXHCI : public IOService {
 OSDeclareAbstractStructors(AppleUSBXHCI)
 unsigned char originalPrivate[0xe48 - sizeof(IOService)];
public:
 void free() override;
 bool init(OSDictionary *properties = nullptr) override;
 IOReturn setProperties(OSObject *) override;
 bool didTerminate(IOService *, IOOptionBits, bool *) override;
 void systemWillShutdown(IOOptionBits) override;
 void registerService(IOOptionBits options = 0) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool open(IOService *, IOOptionBits = 0, void * = nullptr) override;
 void close(IOService *, IOOptionBits = 0) override;
 bool handleOpen(IOService *, IOOptionBits, void *) override;
 void handleClose(IOService *, IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool terminate(IOOptionBits = 0) override;
 bool matchPropertyTable(OSDictionary *, SInt32 *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn message(UInt32, IOService *, void *) override;
 IOReturn messageClients(UInt32, void * = nullptr, vm_size_t = 0) override;
 void PMstop() override;
 IOReturn setPowerState(unsigned long, IOService *) override;
 unsigned long maxCapabilityForDomainState(IOPMPowerFlags) override;
 IOReturn powerStateDidChangeTo(IOPMPowerFlags, unsigned long, IOService *) override;
'''
for i in range(168, 299):
    if i == 188: xhci_header += ' virtual uint32_t getDesiredPowerState();\n'
    elif i == 229: xhci_header += ' virtual IOBufferMemoryDescriptor *createIOBuffer(IOOptionBits, mach_vm_size_t);\n'
    elif i == 290: xhci_header += ' virtual uint32_t readRegister32(void *, uint32_t);\n'
    elif i == 291: xhci_header += ' virtual uint64_t readRegister64(void *, uint32_t);\n'
    elif i == 292: xhci_header += ' virtual void writeRegister32(void *, uint32_t, uint32_t);\n'
    elif i == 293: xhci_header += ' virtual void writeRegister64(void *, uint32_t, uint64_t);\n'
    else: xhci_header += f' virtual __attribute__((deprecated("Unqualified ABI"))) void opaque{i}();\n'
xhci_header += '};\nstatic_assert(sizeof(AppleUSBXHCI)==0xe48,"AppleUSBXHCI 21H461 instance size");\n'
(usb_out / 'OriginalUsbXhciABI.h').write_text(xhci_header)

usb_o = usb_out / 'GaokunUsbXhci.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunUsbXhci.cpp', usb_o, ['-I', str(usb_out)])

uraw = usb_o.read_bytes()
uimg = macho(uraw)
ust = next(p for c, p, _ in uimg['commands'] if c == 2)
usy, ucount, ustrings, _ = struct.unpack_from('<4I', uraw, ust + 8)
usymbols = []
for i in range(ucount):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', uraw, usy + i * 16)
    usymbols.append((uraw[ustrings + ix:uraw.index(b'\0', ustrings + ix)].decode(), va, kind))
uvt = next(va for name, va, _ in usymbols if name == '__ZTV10GaokunXhci')
urelocs = {}
for seg in uimg['segments']:
    for sec in seg['sections']:
        if sec['va'] <= uvt < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', uraw, sec['command_offset'] + 56)
            for i in range(rc):
                off, bits = struct.unpack_from('<2I', uraw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    urelocs[sec['va'] + off] = usymbols[bits & 0xffffff][0]
ucompiled = [urelocs.get(uvt + 16 + i * 8) for i in range(299)]
assert all(ucompiled), 'missing slot in GaokunXhci vtable'

ubindings = {
    '__ZN12AppleUSBXHCIC2EPK11OSMetaClass': 0xfffffff005ebdb40 + SLIDE,
    '__ZN12AppleUSBXHCID2Ev': 0xfffffff005ebdb80 + SLIDE,
    '__ZN12AppleUSBXHCI10gMetaClassE': 0xfffffff007af5468 + SLIDE,
    '__ZTV12AppleUSBXHCI': (xhci_orig_vptr - 16) + SLIDE,
    '__ZN12AppleUSBXHCI14createIOBufferEjy': xhci_orig_methods[229] + SLIDE,
}
for i, name in enumerate(ucompiled):
    if '12AppleUSBXHCI' in name:
        ubindings[name] = xhci_orig_methods[i] + SLIDE

uasm = usb_out / 'xhci-original-bindings.S'
uasm.write_text(''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(ubindings.items())))
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(uasm), '-o', str(usb_out / 'xhci-original-bindings.o')], env=ENV, check=True)

usb_late = usb_out / 'GaokunUsbXhci.late.o'
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunUsbXhci.cpp',
                str(usb_o), str(usb_late)], env=ENV, check=True)

# ==============================================================================
# PART 5: Stage R5 Daily-Use Drivers (Buttons, RTC, EPSS CPUFreq, Huawei EC Battery)
# ==============================================================================
print('=== [E] Building Stage R5 drivers (Buttons, RTC, EPSS, Huawei EC Battery) ===')
r5_out = disp_out / 'r5'
r5_out.mkdir(parents=True, exist_ok=True)
r5_inc = ['-I', str(SRC_BOARD / 'drivers/GaokunR3Support')]

btn_o = r5_out / 'GaokunButtons.o'
rtc_o = r5_out / 'GaokunRtc.o'
epss_o = r5_out / 'GaokunCpuFreq.o'
ec_o = r5_out / 'GaokunEcBattery.o'
ec_late = r5_out / 'GaokunEcBattery.late.o'

compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunButtons.cpp', btn_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunRtc.cpp', rtc_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunCpuFreq.cpp', epss_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunEcBattery.cpp', ec_o, r5_inc)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunEcBattery.cpp',
                str(ec_o), str(ec_late)], env=ENV, check=True)

bl_o = r5_out / 'GaokunBacklight.o'
bl_late = r5_out / 'GaokunBacklight.late.o'
bt_o = r5_out / 'GaokunBluetooth.o'
wifi_o = r5_out / 'GaokunWifi.o'
hud_o = r5_out / 'GaokunCrashHud.o'
pwr_o = r5_out / 'GaokunPower.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunBacklight.cpp', bl_o, r5_inc)

# Stage R12b: QcaBluetooth (qbt_core, qbt_geni, qbt_linux_wcn6855, btqca, qbt_transport) + embedded WCN6855 FW
qbt_root = Path('/mnt/e/Gaokun3-Rootfs/qca-bluetooth')
bt_fw_dir = Path('/mnt/e/Gaokun3-Rootfs/bt-fw')
bt_tlv = bt_fw_dir / 'hpbtfw21.tlv'
bt_nvm = bt_fw_dir / 'hpnv21g.bin'
assert bt_tlv.is_file() and bt_nvm.is_file(), f'Missing WCN6855 BT firmware in {bt_fw_dir}'
assert (qbt_root / 'out/linux/btqca.c').is_file(), f'Missing QcaBluetooth in {qbt_root}'

bt_fw_s = r5_out / 'GaokunBtFw.S'
bt_fw_o = r5_out / 'GaokunBtFw.o'
bt_fw_s.write_text(
    '.section __DATA,__const\n'
    '.p2align 4\n'
    '.globl _gaokun_bt_fw_tlv\n'
    '_gaokun_bt_fw_tlv:\n'
    f'.incbin "{bt_tlv}"\n'
    '.p2align 2\n'
    '.globl _gaokun_bt_fw_tlv_len\n'
    '_gaokun_bt_fw_tlv_len:\n'
    f'.long {bt_tlv.stat().st_size}\n'
    '.p2align 4\n'
    '.globl _gaokun_bt_fw_nvm\n'
    '_gaokun_bt_fw_nvm:\n'
    f'.incbin "{bt_nvm}"\n'
    '.p2align 2\n'
    '.globl _gaokun_bt_fw_nvm_len\n'
    '_gaokun_bt_fw_nvm_len:\n'
    f'.long {bt_nvm.stat().st_size}\n'
)
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(bt_fw_s), '-o', str(bt_fw_o)], env=ENV, check=True)

qbt_linux_src = (qbt_root / 'src/qbt_linux.c').read_text()
assert qbt_linux_src.count('QCA_WCN7850') == 2, 'qbt_linux.c WCN7850 count changed'
qbt_wcn6855_c = r5_out / 'qbt_linux_wcn6855.c'
qbt_wcn6855_c.write_text(qbt_linux_src.replace('QCA_WCN7850', 'QCA_WCN6855'))

qbt_inc = [
    '-I', str(qbt_root / 'include'),
    '-I', str(qbt_root / 'src'),
    '-I', str(qbt_root / 'shim'),
    '-I', str(qbt_root / 'out/linux'),
]
qbt_c_flags = qbt_inc + ['-Wno-unused-parameter', '-Wno-sign-compare', '-Wno-missing-field-initializers', '-mgeneral-regs-only']
qbt_objs = []
for qbt_src in (
    qbt_root / 'src/qbt_core.c',
    qbt_root / 'src/qbt_geni.c',
    qbt_wcn6855_c,
    qbt_root / 'out/linux/btqca.c',
    qbt_root / 'src/qbt_transport.c',
):
    qbt_obj = r5_out / f'qbt-{qbt_src.stem}.o'
    compile_c_bsd(qbt_src, qbt_obj, qbt_c_flags)
    qbt_objs.append(str(qbt_obj))

compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunBluetooth.cpp', bt_o,
            r5_inc + ['-I', str(qbt_root / 'include'), '-I', str(qbt_root / 'src')])
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunWifi.cpp', wifi_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunCrashHud.cpp', hud_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunPower.cpp', pwr_o, r5_inc)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunBacklight.cpp',
                str(bl_o), str(bl_late)], env=ENV, check=True)

# Stage R7.2a: SLPI PIL/PAS + SMEM + IPCC + GLINK-SMEM (embedded LZ4 qcslpi8280.mbn)
slpi_mbn = Path('/mnt/e/Gaokun3-Rootfs/slpi-fw/scss/qcslpi8280.mbn')
slpi_lz4 = r5_out / 'qcslpi8280.lz4'
if not slpi_lz4.exists() or slpi_lz4.stat().st_mtime < slpi_mbn.stat().st_mtime:
    subprocess.run(['lz4', '-9', '-B4', '--no-frame-crc', '-f', str(slpi_mbn), str(slpi_lz4)], check=True)
slpi_fw_s = r5_out / 'GaokunSlpiFw.S'
slpi_fw_o = r5_out / 'GaokunSlpiFw.o'
slpi_fw_s.write_text(
    '.section __DATA,__const\n'
    '.p2align 4\n'
    '.globl _gaokun_slpi_fw_lz4\n'
    '_gaokun_slpi_fw_lz4:\n'
    f'.incbin "{slpi_lz4}"\n'
    '.p2align 2\n'
    '.globl _gaokun_slpi_fw_lz4_len\n'
    '_gaokun_slpi_fw_lz4_len:\n'
    f'.long {slpi_lz4.stat().st_size}\n'
    '.globl _gaokun_slpi_fw_raw_len\n'
    '_gaokun_slpi_fw_raw_len:\n'
    f'.long {slpi_mbn.stat().st_size}\n'
)
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(slpi_fw_s), '-o', str(slpi_fw_o)], env=ENV, check=True)

# Stage R7.2b: Embedded read-only SLPI FastRPC apps_std VFS (~55 KiB: RSCS.bin + sns_reg_config + 26 JSONs + socinfo + empty registry)
slpi_cfg_dir = Path('/mnt/e/Gaokun3-Rootfs/slpi-fw/sensors-cfg')
slpi_rscs = Path('/mnt/e/Gaokun3-Rootfs/slpi-fw/scss/RSCS.bin')
vfs_entries = []
vfs_entries.append(('/usr/lib/qcom/adsp/RSCS.bin', slpi_rscs.read_bytes()))
vfs_entries.append(('/vendor/etc/sensors/sns_reg_config', (slpi_cfg_dir / 'sns_reg_config').read_bytes().replace(b'\r\n', b'\n')))
for jp in sorted(slpi_cfg_dir.glob('*.json')):
    vfs_entries.append((f'/vendor/etc/sensors/config/{jp.name}', jp.read_bytes().replace(b'\r\n', b'\n')))
for sf in ('hw_platform', 'platform_subtype', 'platform_subtype_id', 'platform_version', 'soc_id', 'revision'):
    vfs_entries.append((f'/sys/devices/soc0/{sf}', (slpi_cfg_dir / sf).read_bytes().replace(b'\r\n', b'\n')))
# In hexagonrpcd rpcd_builder.c, /persist/sensors/registry/registry is the DIRECTORY
# mapped to <root>/sensors/registry/, containing the 0-byte empty file "registry"!
vfs_entries.append(('/persist/sensors/registry/registry/registry', b''))

vfs_c = r5_out / 'GaokunSlpiVfs.c'
vfs_o = r5_out / 'GaokunSlpiVfs.o'
lines = ['#include <stdint.h>\n', 'typedef struct { const char *path; const uint8_t *data; uint32_t size; } GaokunSlpiVfsFile;\n']
for idx, (vpath, vdata) in enumerate(vfs_entries):
    if vdata:
        hex_bytes = ','.join(str(b) for b in vdata)
        lines.append(f'static const uint8_t vfs_d_{idx}[] = {{{hex_bytes}}};\n')
    else:
        lines.append(f'static const uint8_t vfs_d_{idx}[1] = {{0}};\n')
lines.append('const GaokunSlpiVfsFile gaokun_slpi_vfs_files[] = {\n')
for idx, (vpath, vdata) in enumerate(vfs_entries):
    lines.append(f'  {{"{vpath}", vfs_d_{idx}, {len(vdata)}u}},\n')
lines.append('};\n')
lines.append(f'const uint32_t gaokun_slpi_vfs_count = {len(vfs_entries)}u;\n')
vfs_c.write_text(''.join(lines))
compile_c_bsd(vfs_c, vfs_o)

slpi_o = r5_out / 'GaokunSlpi.o'
qbus_o = r5_out / 'GaokunQcomBus.o'
adsp_o = r5_out / 'GaokunAdsp.o'
cam_o = r5_out / 'GaokunCamera.o'
nvme_o = r5_out / 'GaokunNvme.late.o'
nvme_media = r5_out / 'GaokunNvmeMedia.o'
compile_c_bsd(SRC_BOARD / 'drivers/GaokunR3Support/GaokunNvmeMedia.c', nvme_media)
nvme_raw = r5_out / 'GaokunNvme.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunNvme.cpp', nvme_raw, r5_inc + storage_inc)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunNvme.cpp',
                str(nvme_raw), str(nvme_o)], env=ENV, check=True)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunQcomBus.cpp', qbus_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunSlpi.cpp', slpi_o, r5_inc)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunCamera.cpp', cam_o, r5_inc)

# Stage R8.1: ADSP PIL/PAS + SMEM/SMP2P/IPCC + GLINK + QRTR + GPR (embedded LZ4 qcadsp8280.mbn)
adsp_mbn = Path('/mnt/e/Gaokun3-Rootfs/slpi-fw/adsp/qcadsp8280.mbn')
adsp_lz4 = r5_out / 'qcadsp8280.lz4'
if not adsp_lz4.exists() or adsp_lz4.stat().st_mtime < adsp_mbn.stat().st_mtime:
    subprocess.run(['lz4', '-9', '-B4', '--no-frame-crc', '-f', str(adsp_mbn), str(adsp_lz4)], check=True)
adsp_fw_s = r5_out / 'GaokunAdspFw.S'
adsp_fw_o = r5_out / 'GaokunAdspFw.o'
adsp_fw_s.write_text(
    '.section __DATA,__const\n'
    '.p2align 4\n'
    '.globl _gaokun_adsp_fw_lz4\n'
    '_gaokun_adsp_fw_lz4:\n'
    f'.incbin "{adsp_lz4}"\n'
    '.p2align 2\n'
    '.globl _gaokun_adsp_fw_lz4_len\n'
    '_gaokun_adsp_fw_lz4_len:\n'
    f'.long {adsp_lz4.stat().st_size}\n'
    '.globl _gaokun_adsp_fw_raw_len\n'
    '_gaokun_adsp_fw_raw_len:\n'
    f'.long {adsp_mbn.stat().st_size}\n'
)
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(adsp_fw_s), '-o', str(adsp_fw_o)], env=ENV, check=True)
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunAdsp.cpp', adsp_o, r5_inc)
audio_o = r5_out / 'GaokunAudio.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunAudio.cpp', audio_o, r5_inc)

# Stage R8.3: ShengAudioService (IOKit user client for CoreAudio HAL) + embedded ShengAudio.driver NGPUADD2 blob
audio_svc_o = r5_out / 'ShengAudioService.o'
audio_svc_late = r5_out / 'ShengAudioService.late.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/ShengAudioService.cpp', audio_svc_o, r5_inc)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_ShengAudioService.cpp',
                str(audio_svc_o), str(audio_svc_late)], env=ENV, check=True)

# Stage R20: GaokunCameraService (AppleH10CamIn IOKit service for H10ISP.mediacapture)
cam_svc_o = r5_out / 'GaokunCameraService.o'
cam_svc_late = r5_out / 'GaokunCameraService.late.o'
compile_cpp(SRC_BOARD / 'drivers/GaokunR3Support/GaokunCameraService.cpp', cam_svc_o, r5_inc)
subprocess.run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
                '--globalize-symbol=__GLOBAL__sub_I_GaokunCameraService.cpp',
                str(cam_svc_o), str(cam_svc_late)], env=ENV, check=True)

rt_blob = Path('/mnt/e/Gaokun3-Rootfs/bt-runtime/gaokun-runtime.ngpuadd2')
audio_hal_blob = rt_blob if rt_blob.is_file() else Path('/mnt/e/Gaokun3-Rootfs/audio-hal/ShengAudio.ngpuadd2')
audio_hal_s = r5_out / 'GaokunAudioHal.S'
audio_hal_o = r5_out / 'GaokunAudioHal.o'
audio_hal_s.write_text(
    '.section __DATA,__const\n'
    '.p2align 4\n'
    '.globl _gaokun_audio_hal_addon_data\n'
    '_gaokun_audio_hal_addon_data:\n'
    f'.incbin "{audio_hal_blob}"\n'
    '.p2align 2\n'
    '.globl _gaokun_audio_hal_addon_len\n'
    '_gaokun_audio_hal_addon_len:\n'
    f'.long {audio_hal_blob.stat().st_size}\n'
)
subprocess.run(['xcrun', 'clang', '-target', 'arm64-apple-ios17.0', '-Werror', '-Wno-incompatible-sysroot',
                '-c', str(audio_hal_s), '-o', str(audio_hal_o)], env=ENV, check=True)

qcom_objs = []
qcom_inc = ['-I', str(SRC_BOARD / 'drivers/GaokunR3Support/qcom')]
for qname in ('QcomSmem.c', 'QcomSmp2p.c', 'QcomQmp.c', 'QcomRpmh.c', 'QcomMdt.c', 'QcomGlink.c', 'QcomQrtr.c', 'QcomGpr.c', 'QcomAudioReach.c'):
    qo = r5_out / qname.replace('.c', '.o')
    compile_c_bsd(SRC_BOARD / 'drivers/GaokunR3Support/qcom' / qname, qo, qcom_inc)
    qcom_objs.append(str(qo))

archive = disp_out / 'libNativeLegacyDisplay.late.a'
archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', str(archive),
                str(legacy_late), str(disp_out / 'original-bindings.o'),
                str(aks_late), str(probes_o),
                str(hid_late), str(hid_out / 'hid-original-bindings.o'),
                str(als_late), str(hid_out / 'als-original-bindings.o'),
                str(touch_o),
                str(usb_late), str(usb_out / 'xhci-original-bindings.o'),
                str(btn_o), str(rtc_o), str(epss_o), str(ec_late), str(bl_late), str(bt_o), str(wifi_o), str(bt_fw_o), *qbt_objs, str(hud_o), str(pwr_o),
                str(qbus_o), str(slpi_o), str(slpi_fw_o), str(vfs_o),
                str(adsp_o), str(adsp_fw_o), str(audio_o), str(cam_o), str(cam_svc_late), str(nvme_o), str(nvme_media),
                str(audio_svc_late), str(audio_hal_o), *qcom_objs], env=ENV, check=True)

# Write build-report.json expected by build-xnu-4k-baseline.sh:687
arch_sha = hashlib.sha256(archive.read_bytes()).hexdigest()
(disp_out / 'build-report.json').write_text(json.dumps({
    'archive_sha256': arch_sha,
    'source_sha256': {},
}, indent=2) + '\n')
print(f'Built {archive} ({archive.stat().st_size} bytes, sha256={arch_sha[:12]})')
