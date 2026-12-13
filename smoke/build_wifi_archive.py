#!/usr/bin/env python3
"""Build Gaokun3 Wi-Fi archive (/mnt/e/Gaokun3-Rootfs/gaokun-wifi/libGaokunWifi.a):
- Linux v7.0.14 ath11k (PCI/MHI/QMI, WCN6855 hw2.1, calibration variant NTM_TW220 in board-2.bin)
- Ath12kWifi mainline cfg80211/mac80211/MHI/QMI/QRTR/crypto runtime
- GaokunAth11k.c, GaokunWifiVfs.c, GaokunWifiStack.cpp, GaokunWifiNet.late.o
"""
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SRC_UNIXNU = Path('/mnt/x/Gaokun3-UniXNU/UniXNU')
SRC_BOARD = Path('/var/tmp/unixnu-ext4/UniXNU-gaokun3')
if not (SRC_BOARD / 'drivers/GaokunWifi/GaokunAth11k.c').is_file():
    SRC_BOARD = Path('/mnt/x/Gaokun3-UniXNU/UniXNU-gaokun3')

TREE = Path('/var/tmp/unixnu-ext4/UniXNU/out/gaokun3/ipados-17.7.11-21H461/gaokun3/tree')
MODULE = Path('/mnt/e/Gaokun3-Rootfs/ath12k-wifi')
LINUX = MODULE / 'deps/linux'
ATH11K = LINUX / 'drivers/net/wireless/ath/ath11k'
PACKAGE = SRC_BOARD / 'drivers/GaokunWifi'
COMPAT = PACKAGE / 'ath11k-compat'

OUT = Path('/mnt/e/Gaokun3-Rootfs/gaokun-wifi')
WORK = Path('/var/tmp/unixnu-ext4/gaokun-wifi-work')
RAW = WORK / 'raw'

LLVM_BIN = Path('/opt/unixnu-linux/llvm/bin')
CLANG = str(LLVM_BIN / 'clang')

sys.path.insert(0, str(SRC_UNIXNU / 'scripts'))
from kernel_target import TRIPLE, check_object  # noqa: E402

ENV = dict(
    os.environ,
    PATH='/opt/unixnu-linux/CommandLineTools/usr/bin:/opt/unixnu-linux/bin:/opt/unixnu-linux/llvm/bin:/usr/bin:/bin:' + os.environ.get('PATH', ''),
    LC_ALL='C',
    UNIXNU_SDKROOT=str(TREE / '.cache/fakeroot'),
    UNIXNU_SDK_VERSION='17.0',
    UNIXNU_PLATFORM_PATH=str(TREE / '.cache/fakeroot/Platforms/iPhoneOS.platform'),
    CROSS_CLANG=CLANG,
    DARWIN_TRIPLE='arm64-apple-ios17.0',
    CROSS_EXTRA_FLAGS='-mllvm -disable-atexit-based-global-dtor-lowering',
    CCC_OVERRIDE_OPTIONS='# +-Wno-missing-designated-field-initializers +-Wno-unused-but-set-global',
)

LLVM_NM = shutil.which('llvm-nm', path=ENV['PATH'])
LLVM_OBJCOPY = shutil.which('llvm-objcopy', path=ENV['PATH'])
LLVM_OBJDUMP = shutil.which('llvm-objdump', path=ENV['PATH'])
LLVM_AR = shutil.which('llvm-ar', path=ENV['PATH'])
assert all((LLVM_NM, LLVM_OBJCOPY, LLVM_OBJDUMP, LLVM_AR)), 'missing llvm binutils in PATH'


def require(value, message):
    if not value:
        raise SystemExit('build_wifi_archive: ' + message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(cmd, **kw):
    return subprocess.run([str(c) for c in cmd], check=True, env=ENV, **kw)


def main():
    require((ATH11K / 'pci.c').is_file(), f'{ATH11K}/pci.c missing (run Ath12kWifi fetch-sources.sh)')
    require((MODULE / 'out/mhi-src/boot.c').is_file(), f'{MODULE}/out/mhi-src/boot.c missing (run Ath12kWifi prepare.sh)')
    require((TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').is_file(),
            'TREE build artifacts missing (run unixnu build kernel first)')

    OUT.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    RAW.mkdir(parents=True, exist_ok=True)

    # ---- Prepare patched ath11k-src on fast ext4 WORK ----
    GEN = WORK / 'ath11k-src'
    if GEN.exists():
        shutil.rmtree(GEN)
    GEN.mkdir()
    for f in sorted(ATH11K.iterdir()):
        if f.suffix in ('.c', '.h') and f.name != 'trace.h':
            (GEN / f.name).symlink_to(f)
    (WORK / 'spectral_common.h').unlink(missing_ok=True)
    (WORK / 'spectral_common.h').symlink_to(ATH11K.parent / 'spectral_common.h')
    traces = sorted({t for f in ATH11K.glob('*.[ch]') for t in re.findall(r'\btrace_ath11k_[a-z0-9_]+', f.read_text())})
    (GEN / 'trace.h').write_text(
        '#ifndef GAOKUN_ATH11K_TRACE_H\n#define GAOKUN_ATH11K_TRACE_H\n'
        + ''.join(f'#define {t}(...) ' + ('0' if t.endswith('_enabled') else '((void)0)') + '\n' for t in traces)
        + '#endif\n'
    )

    patches = []

    def patch(name, edits):
        target = GEN / name
        text = (ATH11K / name).read_text()
        for old, new, count in edits:
            require(text.count(old) == count, f'{name}: text differs at {old[:60]!r} ({text.count(old)} != {count})')
            text = text.replace(old, new)
        target.unlink()
        target.write_text(text)
        patches.append({'file': name, 'edits': len(edits)})

    GK_FMT = '\t{ va_list gkc; char gkb[224]; va_copy(gkc, args); vsnprintf(gkb, sizeof gkb, fmt, gkc); va_end(gkc);\n\t  %s }\n'
    patch('debug.c', [
        ('\tdev_info(ab->dev, "%pV", &vaf);\n', GK_FMT % 'dev_info(ab->dev, "%s", gkb);', 1),
        ('\tdev_err(ab->dev, "%pV", &vaf);\n', GK_FMT % 'dev_err(ab->dev, "%s", gkb);', 1),
        ('\tdev_warn_ratelimited(ab->dev, "%pV", &vaf);\n', GK_FMT % 'dev_warn(ab->dev, "%s", gkb);', 1),
        ('\tif (ath11k_debug_mask & mask)\n\t\tdev_printk(KERN_DEBUG, ab->dev, "%s %pV", ath11k_dbg_str(mask), &vaf);\n',
         '\t{ extern volatile unsigned int nw_wifi_gaokun_dbg;\n\t  if ((ath11k_debug_mask | nw_wifi_gaokun_dbg) & mask)\n'
         + GK_FMT % 'dev_printk(KERN_DEBUG, ab->dev, "%s %s", ath11k_dbg_str(mask), gkb);' + '\t}\n', 1),
    ])
    patch('core.h', [('unsigned long jiffies;', 'unsigned long bp_jiffies;', 1)])
    patch('dp_rx.c', [('bp_stats->jiffies', 'bp_stats->bp_jiffies', 1)])
    # Keep standard board-2.bin parsing and supply calibration variant NTM_TW220 for WCN6855 on gaokun3
    patch('core.c', [(
        '\tif (with_variant && ab->qmi.target.bdf_ext[0] != \'\\0\')\n'
        '\t\tscnprintf(variant, sizeof(variant), ",variant=%s",\n'
        '\t\t\t  ab->qmi.target.bdf_ext);',
        '\tif (with_variant) {\n'
        '\t\tconst char *ext = ab->qmi.target.bdf_ext[0] != \'\\0\' ? ab->qmi.target.bdf_ext : "NTM_TW220";\n'
        '\t\tscnprintf(variant, sizeof(variant), ",variant=%s", ext);\n'
        '\t}', 1)])
    patch('mhi.c', [(
        '\tmhi_ctrl->rddm_size = RDDM_DUMP_SIZE;\n',
        '\t{ extern volatile int nw_wifi_gaokun_quirks; mhi_ctrl->rddm_size = (nw_wifi_gaokun_quirks & 16) ? 0 : RDDM_DUMP_SIZE; }\n', 1)])
    patch('pci.c', [
        ('\tclear_bit(ATH11K_FLAG_DEVICE_INIT_DONE, &ab->dev_flags);\n\tath11k_pci_sw_reset(ab_pci->ab, true);\n',
         '\tclear_bit(ATH11K_FLAG_DEVICE_INIT_DONE, &ab->dev_flags);\n'
         '\t{ extern volatile int nw_wifi_gaokun_quirks; if (!(nw_wifi_gaokun_quirks & 1)) ath11k_pci_sw_reset(ab_pci->ab, true); }\n', 1),
        ('\tval &= ~QFPROM_PWR_CTRL_VDD4BLOW_MASK;\n',
         '\tval &= ~(QFPROM_PWR_CTRL_VDD4BLOW_MASK | 0x1);\n', 1),
        ('module_exit(ath11k_pci_exit);\n',
         'module_exit(ath11k_pci_exit);\n\n'
         'int gaokun_ath11k_pci_init(void);\nvoid gaokun_ath11k_pci_exit(void);\n'
         'int gaokun_ath11k_pci_init(void) { return ath11k_pci_init(); }\n'
         'void gaokun_ath11k_pci_exit(void) { ath11k_pci_exit(); }\n', 1)])
    patch('mac.c', [
        ('#include "mac.h"\n', '#include "mac.h"\nvoid nw_board_mac(u8 *a);\n', 1),
        ('\t\t\tar->mac_addr[4] += i;\n\t\t}\n',
         '\t\t\tar->mac_addr[4] += i;\n\t\t}\n\t\tif (!is_valid_ether_addr(ar->mac_addr) ||\n'
         '\t\t    (!ar->mac_addr[0] && ar->mac_addr[1] == 0x03 && ar->mac_addr[2] == 0x7f)) {\n'
         '\t\t\tnw_board_mac(ar->mac_addr);\n\t\t\tar->mac_addr[4] += i;\n\t\t}\n', 1),
        ('\tif (test_bit(WMI_TLV_SERVICE_11D_OFFLOAD, ar->ab->wmi_ab.svc_map)) {\n'
         '\t\ttimeout = 5 * HZ;\n\n'
         '\t\tif (ar->supports_6ghz)\n'
         '\t\t\ttimeout += 5 * HZ;\n'
         '\t}\n',
         '\tif (test_bit(WMI_TLV_SERVICE_11D_OFFLOAD, ar->ab->wmi_ab.svc_map)) {\n'
         '\t\ttimeout = (arg->num_chan && arg->num_chan <= 4) ? (3 * HZ) : (5 * HZ);\n\n'
         '\t\tif (ar->supports_6ghz && !(arg->num_chan && arg->num_chan <= 4))\n'
         '\t\t\ttimeout += 5 * HZ;\n'
         '\t}\n', 1),
        ('\tif (ar->state_11d == ATH11K_11D_PREPARING &&\n'
         '\t    test_bit(WMI_TLV_SERVICE_SUPPORT_11D_FOR_HOST_SCAN,\n'
         '\t\t     ar->ab->wmi_ab.svc_map))\n'
         '\t\tath11k_mac_11d_scan_start(ar, arvif->vdev_id);\n',
         '\tif (req->n_channels && req->n_channels <= 4) {\n'
         '\t\tif (ar->state_11d != ATH11K_11D_IDLE)\n'
         '\t\t\tath11k_mac_11d_scan_stop(ar);\n'
         '\t} else if (ar->state_11d == ATH11K_11D_PREPARING &&\n'
         '\t\t   test_bit(WMI_TLV_SERVICE_SUPPORT_11D_FOR_HOST_SCAN,\n'
         '\t\t\t    ar->ab->wmi_ab.svc_map)) {\n'
         '\t\tath11k_mac_11d_scan_start(ar, arvif->vdev_id);\n'
         '\t}\n', 1),
        ('\t} else {\n\t\tscan_timeout = arg->max_scan_time;\n\t}\n',
         '\t} else {\n'
         '\t\tif (arg->num_chan && arg->num_chan <= 4 && arg->max_scan_time > 2500)\n'
         '\t\t\targ->max_scan_time = 2500;\n'
         '\t\tscan_timeout = arg->max_scan_time;\n\t}\n', 1),
        ('\tif (ar->state_11d == ATH11K_11D_PREPARING)\n'
         '\t\tath11k_mac_11d_scan_start(ar, arvif->vdev_id);\n',
         '\tif (ar->state_11d == ATH11K_11D_PREPARING && !(req->n_channels && req->n_channels <= 4))\n'
         '\t\tath11k_mac_11d_scan_start(ar, arvif->vdev_id);\n', 1),
        ('\tcancel_delayed_work_sync(&ar->scan.timeout);\n'
         '\tcancel_work_sync(&ar->channel_update_work);\n'
         '\tcancel_work_sync(&ar->regd_update_work);\n'
         '\tcancel_work_sync(&ar->ab->update_11d_work);\n\n'
         '\tif (ar->state_11d == ATH11K_11D_PREPARING) {\n'
         '\t\tar->state_11d = ATH11K_11D_IDLE;\n'
         '\t\tcomplete(&ar->completed_11d_scan);\n'
         '\t}\n',
         '\tif (ar->state_11d != ATH11K_11D_IDLE) {\n'
         '\t\tar->state_11d = ATH11K_11D_IDLE;\n'
         '\t\tcomplete(&ar->completed_11d_scan);\n'
         '\t}\n\n'
         '\tcancel_delayed_work_sync(&ar->scan.timeout);\n'
         '\tcancel_work_sync(&ar->channel_update_work);\n'
         '\tcancel_work_sync(&ar->regd_update_work);\n'
         '\tcancel_work_sync(&ar->ab->update_11d_work);\n', 1),
        ('\t\tif (test_bit(WMI_TLV_SERVICE_11D_OFFLOAD, ab->wmi_ab.svc_map)) {\n'
         '\t\t\treinit_completion(&ar->completed_11d_scan);\n'
         '\t\t\tar->state_11d = ATH11K_11D_PREPARING;\n'
         '\t\t}\n',
         '\t\t{\n'
         '\t\t\tstatic bool gaokun_11d_armed;\n'
         '\t\t\tif (!gaokun_11d_armed && test_bit(WMI_TLV_SERVICE_11D_OFFLOAD, ab->wmi_ab.svc_map)) {\n'
         '\t\t\t\tgaokun_11d_armed = true;\n'
         '\t\t\t\treinit_completion(&ar->completed_11d_scan);\n'
         '\t\t\t\tar->state_11d = ATH11K_11D_PREPARING;\n'
         '\t\t\t}\n'
         '\t\t}\n', 1)])
    patch('reg.c', [
        ('\t\tif (ar->state_11d != ATH11K_11D_IDLE) {\n'
         '\t\t\tleft = wait_for_completion_timeout(&ar->completed_11d_scan,\n'
         '\t\t\t\t\t\t\t   ATH11K_SCAN_TIMEOUT_HZ);\n'
         '\t\t\tif (!left) {\n'
         '\t\t\t\tath11k_dbg(ar->ab, ATH11K_DBG_REG,\n'
         '\t\t\t\t\t   "failed to receive 11d scan complete: timed out\\n");\n'
         '\t\t\t\tar->state_11d = ATH11K_11D_IDLE;\n'
         '\t\t\t}\n',
         '\t\tif (ar->state_11d != ATH11K_11D_IDLE) {\n'
         '\t\t\tleft = wait_for_completion_timeout(&ar->completed_11d_scan,\n'
         '\t\t\t\t\t\t\t   msecs_to_jiffies(200));\n'
         '\t\t\tif (!left) {\n'
         '\t\t\t\tath11k_dbg(ar->ab, ATH11K_DBG_REG,\n'
         '\t\t\t\t\t   "failed to receive 11d scan complete: timed out\\n");\n'
         '\t\t\t\tath11k_mac_11d_scan_stop(ar);\n'
         '\t\t\t\tar->state_11d = ATH11K_11D_IDLE;\n'
         '\t\t\t}\n', 1),
        ('\t\tif ((ar->scan.state == ATH11K_SCAN_STARTING ||\n'
         '\t\t     ar->scan.state == ATH11K_SCAN_RUNNING)) {\n'
         '\t\t\tleft = wait_for_completion_timeout(&ar->scan.completed,\n'
         '\t\t\t\t\t\t\t   ATH11K_SCAN_TIMEOUT_HZ);\n',
         '\t\tif ((ar->scan.state == ATH11K_SCAN_STARTING ||\n'
         '\t\t     ar->scan.state == ATH11K_SCAN_RUNNING)) {\n'
         '\t\t\tleft = wait_for_completion_timeout(&ar->scan.completed,\n'
         '\t\t\t\t\t\t\t   msecs_to_jiffies(2500));\n', 1)])
    patch('htc.c', [(
        '\t\tath11k_warn(ab, "ctl_resp never came in (%d)\\n", status);\n',
        '\t\tath11k_warn(ab, "ctl_resp never came in (%d)\\n", status);\n'
        '\t\t{ extern void gaokun_htc_dump(struct ath11k_base *); gaokun_htc_dump(ab); }\n', 1)])

    # MHI boot.c: bhi anchor & pre_load gate
    MHI_BOOT = WORK / 'mhi-src/boot.c'
    MHI_BOOT.parent.mkdir(exist_ok=True)
    boot = (MODULE / 'out/mhi-src/boot.c').read_text()
    mark = '\tfw_load_type = mhi_fw_load_type_get(mhi_cntrl);\n'
    require(boot.count(mark) == 1, 'MHI boot.c: fw_load_type_get mark differs')
    boot = boot.replace(mark, '\t{ extern volatile int nw_wifi_bhi_next; nw_wifi_bhi_next = 1; }\n' + mark)
    hook = '\t{ extern void nw_mhi_pre_load(struct mhi_controller *); nw_mhi_pre_load(mhi_cntrl); }\n'
    require(boot.count(hook) == 1, 'MHI boot.c: nw_mhi_pre_load hook differs')
    boot = boot.replace(hook,
                        '\t{ extern void nw_mhi_pre_load(struct mhi_controller *); extern volatile int nw_wifi_gaokun_quirks;\n'
                        '\t  if (!(nw_wifi_gaokun_quirks & 2)) nw_mhi_pre_load(mhi_cntrl); }\n')
    MHI_BOOT.write_text(boot)

    # QRTR name service: answer remote HELLO even after host broadcast HELLO
    NW_QRTR = WORK / 'nw-src/nw_qrtr.c'
    NW_QRTR.parent.mkdir(exist_ok=True)
    qrtr_c = (MODULE / 'src/nw_qrtr.c').read_text()
    for old, new in [
        ('static int g_hello_sent;\n', 'static int g_hello_sent;\nstatic int g_hello_answered;\n'),
        ('    if (src_node != LOCAL_NODE && !g_hello_sent) { g_hello_sent = 1; send_remote(',
         '    if (src_node != LOCAL_NODE && (!g_hello_sent || !g_hello_answered)) { g_hello_sent = 1; g_hello_answered = 1;\n'
         '      lx_log(6, "qrtr: HELLO from node %u answered", src_node); send_remote('),
        ('  g_xmit = 0; g_hello_sent = 0;\n', '  g_xmit = 0; g_hello_sent = 0; g_hello_answered = 0;\n'),
        ('  g_xmit = xmit; g_ctx = ctx; g_hello_sent = xmit != 0;\n',
         '  g_xmit = xmit; g_ctx = ctx; g_hello_sent = xmit != 0; g_hello_answered = 0;\n'),
    ]:
        require(qrtr_c.count(old) == 1, f'nw_qrtr.c: text differs at {old[:50]!r}')
        qrtr_c = qrtr_c.replace(old, new)
    NW_QRTR.write_text(qrtr_c)

    # Control port: avoid redundant vdev close/open reset when interface is already running and idle
    NW_CTRL = WORK / 'nw-src/nw_cfg80211_control.c'
    ctrl_c = (MODULE / 'src/nw_cfg80211_control.c').read_text()
    ctrl_old = (
        'int nw_cfg80211_begin_attempt(void) {\n'
        '  if (!owner || !primary) return -ENOTCONN;\n'
        '  if (!radio_enabled) return -ERFKILL;\n'
        '  rtnl_lock(); dev_close(primary); generation++; snapshot_free();\n'
        '  int result = dev_open(primary, NULL); rtnl_unlock();\n'
        '  return result;\n'
        '}\n'
    )
    ctrl_new = (
        'int nw_cfg80211_begin_attempt(void) {\n'
        '  if (!owner || !primary) return -ENOTCONN;\n'
        '  if (!radio_enabled) return -ERFKILL;\n'
        '  struct wireless_dev *wdev = primary->ieee80211_ptr;\n'
        '  struct cfg80211_registered_device *rdev = wiphy_to_rdev(wdev->wiphy);\n'
        '  rtnl_lock();\n'
        '  if (netif_running(primary) && !wdev->connected && !wdev->conn_owner_nlportid &&\n'
        '      !rdev->scan_req && !rdev->scan_msg) {\n'
        '    generation++; snapshot_free();\n'
        '    rtnl_unlock();\n'
        '    return 0;\n'
        '  }\n'
        '  dev_close(primary); generation++; snapshot_free();\n'
        '  int result = dev_open(primary, NULL); rtnl_unlock();\n'
        '  return result;\n'
        '}\n'
    )
    require(ctrl_c.count(ctrl_old) == 1, 'nw_cfg80211_control.c: begin_attempt differs')
    NW_CTRL.write_text(ctrl_c.replace(ctrl_old, ctrl_new))

    # ---- Compile C module objects (ath11k + Ath12kWifi runtime + GaokunAth11k.c) ----
    resource = subprocess.run([CLANG, '-print-resource-dir'], check=True, capture_output=True, text=True).stdout.strip() + '/include'
    flags = [
        '-target', TRIPLE, '-mkernel', '-O2', '-g0', '-ffreestanding', '-fno-builtin', '-fno-common',
        '-fno-strict-aliasing', '-fwrapv', '-fno-stack-protector', '-Wno-incompatible-pointer-types', '-Wno-error',
        '-fno-delete-null-pointer-checks', '-mgeneral-regs-only', '-momit-leaf-frame-pointer', '-std=gnu11', '-w',
        '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1', '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0',
        '-DCONFIG_MAC80211_RC_DEFAULT=""', '-DCONFIG_ATH11K_PCI=1',
        '-nostdinc', '-isystem', str(MODULE / 'shim/libc'), '-isystem', resource, '-include', 'lx_pci.h',
        '-I', str(COMPAT), '-I', str(MODULE / 'shim/include'), '-I', str(MODULE / 'include'),
        '-I', str(MODULE / 'out/pinned'), '-I', str(MODULE / 'src'), '-I', str(MODULE / 'out'),
    ]
    ath11k_tree = ['-DCONFIG_ATH11K_DEBUG=1', '-include', 'GaokunAth11kCompat.h', '-I', str(GEN), '-I', str(ATH11K.parent)]
    trees = {
        'mhi': ['-I', str(MODULE / 'out/mhi-src')],
        'qmi': ['-I', str(MODULE / 'out/os-src')],
        'mac80211': ['-I', str(MODULE / 'out/mac80211')],
        'cfg80211': ['-I', str(MODULE / 'out/cfg80211')],
        'crypto': ['-I', str(MODULE / 'shim/crypto'), '-I', str(MODULE / 'out/crypto')],
    }
    trees['generated'] = trees['cfg80211']

    REPLACED = {'src/nw_wifi.c', 'src/nw_debug.c'}
    jobs = []
    for line in (MODULE / 'tools/sources.txt').read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        tree, _, name = line.partition(':') if ':' in line else ('', '', line)
        if tree == 'ath12k' or line in REPLACED:
            continue
        if tree == 'mhi':
            src = MHI_BOOT if name == 'boot.c' else (MODULE / 'out/mhi-src' / name)
        elif tree == 'qmi':
            src = MODULE / 'out/os-src' / name
        elif tree in ('mac80211', 'cfg80211', 'crypto'):
            src = MODULE / 'out' / tree / name
        elif tree == 'generated':
            src = MODULE / 'out' / name
        else:
            if name == 'src/nw_qrtr.c':
                src = NW_QRTR
            elif name == 'src/nw_cfg80211_control.c':
                src = NW_CTRL
            else:
                src = MODULE / name
        obj = WORK / ((tree + '_' if tree else '') + src.stem + '.o')
        extra = trees.get(tree, [])
        if name.startswith('src/') and not extra:
            extra = ath11k_tree
        if name.startswith('src/nw_cfg80211_'):
            extra = trees['cfg80211']
        if name == 'src/nw_fils.c':
            extra = trees['mac80211']
        if name == 'src/nw_crypto_mac80211.c':
            extra = trees['crypto'] + trees['mac80211']
        if tree == 'crypto' and name == 'aes-siv.c':
            extra = [*extra, '-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
        jobs.append((src, obj, extra))

    ATH11K_OBJECTS = 'core hal hal_tx hal_rx wmi mac reg htc qmi dp dp_tx dp_rx debug ce peer dbring hw pcic fw p2p mhi pci'.split()
    jobs += [(GEN / (n + '.c'), WORK / ('ath11k_' + n + '.o'), ath11k_tree) for n in ATH11K_OBJECTS]
    jobs.append((PACKAGE / 'GaokunAth11k.c', WORK / 'GaokunAth11k.o', ath11k_tree))

    obj_names = [o.name for _, o, _ in jobs]
    require(len(obj_names) == len(set(obj_names)), 'duplicate object name in jobs')

    def compile_mod(job):
        src, obj, extra = job
        raw_obj = RAW / obj.name
        deps = raw_obj.with_suffix('.d')
        identity = raw_obj.with_suffix('.inputs.json')
        command = [CLANG, '-c', *extra, *flags, '-MD', '-MF', str(deps), str(src), '-o', str(raw_obj)]
        if raw_obj.exists() and identity.exists():
            rec = json.loads(identity.read_text())
            if rec.get('command') == command and rec.get('object_sha256') == sha(raw_obj) and all(
                    Path(p).is_file() and sha(p) == d for p, d in rec.get('dependencies', {}).items()):
                return None
        r = subprocess.run(command, capture_output=True, text=True, env=ENV)
        if r.returncode:
            return f'{src}\n{r.stderr}'
        headers = shlex.split(deps.read_text().replace('\\\n', '').partition(':')[2])
        identity.write_text(json.dumps({
            'command': command, 'object_sha256': sha(raw_obj),
            'dependencies': {str(Path(p).absolute()): sha(p) for p in headers},
        }, sort_keys=True) + '\n')
        return None

    print(f'=== Compiling {len(jobs)} ath11k + runtime objects ===')
    with ThreadPoolExecutor(os.cpu_count() or 8) as pool:
        failures = [f for f in pool.map(compile_mod, jobs) if f]
    if failures:
        (OUT / 'compile-errors.txt').write_text('\n\n'.join(failures))
        for f in failures[:6]:
            sys.stderr.write(f[:4000] + '\n')
        raise SystemExit(f'build_wifi_archive: {len(failures)} module sources failed (see {OUT}/compile-errors.txt)')

    # Namespace all module symbols except _nw_wifi_* to _gaokunw*
    module_objects = [o for _, o, _ in jobs]
    defined, undefined = set(), set()
    for o in module_objects:
        out = subprocess.run([LLVM_NM, '-g', str(RAW / o.name)], check=True, capture_output=True, text=True).stdout
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[-2] in ('T', 'D', 'B', 'C', 'S', 'R', 'W'):
                defined.add(parts[-1])
            elif len(parts) == 2 and parts[0] == 'U':
                undefined.add(parts[1])

    kept = sorted(n for n in defined if n.startswith('_nw_wifi_'))
    mapping = WORK / 'rename.txt'
    mapping.write_text(''.join(f'{n} _gaokunw{n}\n' for n in sorted(defined) if n not in kept))
    for o in module_objects:
        shutil.copyfile(RAW / o.name, o)
        run([LLVM_OBJCOPY, f'--redefine-syms={mapping}', str(o)])
        check_object(o.read_bytes(), o.name)

    ALLOWED = {
        '_bzero', '_memcmp', '_memcpy', '_memmove', '_memset', '_snprintf', '_sscanf',
        '_strchr', '_strcmp', '_strlen', '_strncmp', '_strncpy', '_strtoul', '_vsnprintf',
    }
    bad_imports = sorted((undefined - defined) - ALLOWED)
    require(not bad_imports, 'module imports not provided by XNU: ' + ' '.join(bad_imports))

    # ---- Compile board objects (NOT renamed) ----
    record = json.loads((TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    bsd_record = json.loads((TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/bsd_init.o.json').read_text().strip().rstrip(','))

    def compile_board_rec(rec, source, obj, extra=()):
        cmd, suppressions, i = [], [], 0
        args = rec['arguments']
        while i < len(args):
            v = args[i]
            if v == rec['file']:
                cmd.append(str(source))
            elif v == '-o':
                cmd += ['-o', str(obj)]
                i += 1
            elif v in ('-MF', '-MJ'):
                i += 1
            elif v == '-Xclang' and args[i + 1].startswith('-W'):
                i += 1
            elif v.startswith('-Wno-'):
                suppressions.append(v)
            elif not v.startswith(('-W', '-DXNU_BOOT_PROGRESS=')) and v not in ('-MD', '-MP'):
                cmd.append(v)
            i += 1
        cmd += [
            '-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
            '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
            '-Wno-unnecessary-virtual-specifier', '-Wno-missing-designated-field-initializers',
            '-I', str(rec['directory']), '-I', str(TREE / '.cache/xnu-work/osfmk'),
            *suppressions, *extra,
        ]
        r = subprocess.run(cmd, cwd=rec['directory'], env=ENV, capture_output=True, text=True)
        if r.returncode:
            sys.stderr.write((r.stdout + r.stderr)[:12000])
            raise SystemExit(f'build_wifi_archive: {source.name} failed')
        print(f'  OK {source.name} -> {obj.name}')

    vfs_o = WORK / 'GaokunWifiVfs.o'
    stack_o = WORK / 'GaokunWifiStack.o'
    net_o = WORK / 'GaokunWifiNet.o'
    net_late_o = WORK / 'GaokunWifiNet.late.o'

    print('=== Compiling board Wi-Fi objects ===')
    compile_board_rec(bsd_record, PACKAGE / 'GaokunWifiVfs.c', vfs_o)
    compile_board_rec(record, PACKAGE / 'GaokunWifiStack.cpp', stack_o, ['-I', str(MODULE / 'include')])
    compile_board_rec(record, PACKAGE / 'GaokunWifiNet.cpp', net_o, ['-I', str(MODULE / 'include')])
    run([LLVM_OBJCOPY, '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_GaokunWifiNet.cpp', str(net_o), str(net_late_o)])

    board_objects = [vfs_o, stack_o, net_late_o]
    for o in board_objects:
        check_object(o.read_bytes(), o.name)
    for o in [*module_objects, *board_objects]:
        sections = subprocess.run([LLVM_OBJDUMP, '--section-headers', str(o)], check=True, capture_output=True, text=True, env=ENV).stdout
        require('__mod_init_func' not in sections, f'{o.name} unexpectedly contains __mod_init_func')

    archive = OUT / 'libGaokunWifi.a'
    archive.unlink(missing_ok=True)
    run([LLVM_AR, 'rcs', str(archive), *module_objects, *board_objects])
    (OUT / 'build-report.json').write_text(json.dumps({
        'driver': 'Linux v7.0.14 ath11k (WCN6855 hw2.1, NTM_TW220)',
        'archive': str(archive),
        'archive_sha256': sha(archive),
        'module_objects': len(module_objects),
        'board_objects': len(board_objects),
        'kept_symbols': kept,
        'renamed_symbols': len(defined) - len(kept),
        'imports': sorted(undefined - defined),
        'patches': patches,
    }, indent=2) + '\n')
    print(f'Built {archive} ({archive.stat().st_size} bytes, {len(module_objects)}+{len(board_objects)} objs, kept={len(kept)})')


if __name__ == '__main__':
    main()
