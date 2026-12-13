// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunUsbXhci.cpp: SC8280XP DWC3 xHCI Host Driver behind Apple's AppleUSBXHCI stack
// Supports Huawei MateBook E Go (gaokun3):
//   - usb2 (0x0A400000, SPI 133, SID 0x800): Multi-Port Host (magnetic keyboard cover / hub)
//   - usb0 (0x0A600000, SPI 803, SID 0x820): USB-C Port 0
//   - usb1 (0x0A800000, SPI 810, SID 0x860): USB-C Port 1

#include "OriginalUsbXhciABI.h"
#include "GaokunSpmi.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern volatile uint32_t native_legacy_transfer_calls;
extern volatile uint32_t gaokun_ram_root_ready;
extern volatile uint32_t gaokun_ram_root_windows;
extern volatile uint64_t gaokun_ram_root_reads;
extern volatile uint64_t gaokun_ram_root_read_bytes;
extern IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                  uint32_t *readback, uint64_t *router);
extern IOReturn armcpu_spi_mask(uint32_t intid, bool masked);
extern uintptr_t phystokv(uint64_t pa);
extern void gaokun_usb_static_init(void) __asm__("__GLOBAL__sub_I_GaokunUsbXhci.cpp");
void gaokun_usb_diag_print(int sec);
void gaokun_smartcover_ensure_started(void);
void gaokun_smartcover_submit_tp(const uint8_t frame29[29]);
uint32_t gaokun_ec_is_lid_open(void);
void gaokun_orientation_set(uint8_t usage, bool userManual);
void gaokun_orientation_set_docked(bool docked);
void gaokun_crash_hud_toggle(void);
}

class GaokunXhciNub;

namespace {

static inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

struct Region {
  IOMemoryMap *map = nullptr;
  volatile uint32_t *va = nullptr;
};

static bool mapRegion(Region &r, uint64_t pa, uint64_t bytes) {
  IODeviceMemory *d = IODeviceMemory::withRange(pa, bytes);
  r.map = d ? d->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  OSSafeReleaseNULL(d);
  r.va = r.map ? reinterpret_cast<volatile uint32_t *>(r.map->getVirtualAddress()) : nullptr;
  return r.va != nullptr;
}

static inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {
  uint32_t v = base[off >> 2];
  __asm__ volatile("dsb ld" ::: "memory");
  return v;
}

struct UsbCtrlCfg {
  const char *name;
  uint64_t coreBase;
  uint32_t irqIntid;
  uint16_t smmuSid;
  uint32_t gdscOff;
  uint32_t masterClkOff;
  uint32_t busNum;
};

static constexpr UsbCtrlCfg kCtrls[3] = {
    {"usb2-mp", 0x0A400000ULL, 133U + 32U, 0x800U, 0xAB004U, 0xAB010U, 3U},
    {"usb0-c0", 0x0A600000ULL, 803U + 32U, 0x820U, 0x0F004U, 0x0F010U, 1U},
    {"usb1-c1", 0x0A800000ULL, 810U + 32U, 0x860U, 0x10004U, 0x10010U, 2U},
};

static constexpr uint64_t kGccBase  = 0x00100000ULL;
static constexpr uint64_t kGccSize  = 0x000B0000ULL;
static constexpr uint64_t kSmmuBase = 0x15000000ULL;
static constexpr uint64_t kSmmuSize = 0x00100000ULL; // Full 1 MiB from sc8280xp.dtsi

struct XhciErrRec {
  uint8_t ring = 0;
  uint8_t ty = 0;
  uint8_t cc = 0;
  uint8_t sl = 0;
  uint8_t ep = 0;
  uint32_t rem = 0;
  uint32_t t0 = 0, t3 = 0;
  uint32_t sw0 = 0, sw1 = 0, sw2 = 0, sw3 = 0;
  uint32_t ew0 = 0, ew1 = 0;
  uint64_t d0 = 0;
};

struct MpInRec {
  uint8_t ep = 0;
  uint8_t cc = 0;
  uint16_t len = 0;
  uint32_t rem = 0;
  uint64_t trbPa = 0;
  uint8_t data[16] = {};
};
static MpInRec g_mpInLog[8];
static volatile uint32_t g_mpInCount = 0;

struct MpEp0Rec {
  uint64_t setupPa = 0;
  uint32_t w0 = 0, w1 = 0;
  uint8_t cc = 0;
};
static MpEp0Rec g_mpEp0Log[24];
static volatile uint32_t g_mpEp0Count = 0;

struct CtrlState {
  bool active = false;
  bool started = false;
  uint32_t gdsc = 0;
  uint32_t mclk = 0;
  uint32_t hcsparams1 = 0;
  uint32_t gsnpsid = 0;
  uint32_t gctl = 0;
  uint32_t portMask = 0;
  uint32_t capLen = 0x20;
  uint32_t rtsOff = 0x440;
  uint32_t dbOff = 0x480;
  uint32_t hcc1 = 0;
  uint32_t qscGen = 0, qscHs = 0, qscSs = 0;
  uint32_t uefiCmd = 0;
  uint32_t uefiSts = 0;
  uint64_t uefiDcbaap = 0;
  int smmuResult = 0; // 0=not tried, 1=mapped new, 2=already mapped, 3=passthrough, -1=err/locked
  volatile uint32_t irqs = 0;
  volatile uint32_t kicks = 0;
  volatile uint32_t regIrqs = 0;
  uint8_t regSrcLog[12] = {};
  uint32_t regSrcCount = 0;
  uint32_t lastErIdx[3] = {};
  uint32_t errTotal = 0;
  XhciErrRec errRing[6];
  uint32_t mpPhyTrace[4][4] = {}; // [p][0=preCm0, 1=midCm0, 2=postCm0, 3=midCfg0]
  uint32_t rpmhVer = 0, rpmhL10dAddr = 0, rpmhL8cAddr = 0, rpmhL2dAddr = 0;
  int rpmhL10dRc = -9, rpmhL8cRc = -9, rpmhL2dRc = -9;
  uint32_t rpmhDiag[3][3] = {}; // [0=l10d,1=l8c,2=l2d][0=is,1=cs0,2=cs2]
  uintptr_t dbBaseVa = 0;
  ::GaokunXhciNub *nub = nullptr;
  Region xhciMap;
  Region peekMap;
};

static CtrlState g_ctrl[3];
static Region g_smmu;
static IOBufferMemoryDescriptor *g_smmuTable = nullptr;
static IOBufferMemoryDescriptor *g_smmuL2 = nullptr;
static int g_smmuBank = -1;
static uint32_t g_smmuPageSize = 4096;
static uint32_t g_smmuPages = 0;
static uint32_t g_smmuBanks = 0;
static uint32_t g_smmuGroups = 0;
static uint32_t g_smmuIdr0 = 0, g_smmuIdr1 = 0, g_smmuIdr2 = 0, g_smmuCr0 = 0, g_smmuGfsr = 0, g_smmuGfsynr1 = 0;
static uint32_t g_smmuValidSmrs = 0;
static uint32_t g_smmuCbOff = 0;
static uint32_t g_smmuOrigS2cr[3] = {};
static int g_usbMode = 0;
static int g_usbResReady = 0;
static int g_usbUseWc = 0;
static int g_usb32Bit = 0;
static int g_usbVerbose = 0;
static int g_usbProbe = 0;
static int g_xhciLoad = -1;
static int g_hidLoad = -1;

// Live IOUSBHostHIDDevice vtable hook:
// - slot 181 (handleReport): raw packet telemetry when gaokun-usb-probe=1
// - slot 182 (getReport): HID_QUIRK_NO_INIT_REPORTS guard for Huawei 12d1:10b8
//   (12d1:10b8 firmware stalls/mutes if backboardd sends USB GET_REPORT on EP0!)
struct HookedHidDev {
  IORegistryEntry *obj = nullptr;
  uintptr_t *origVt = nullptr;
  uintptr_t origHandleReport = 0;
  uintptr_t origGetReport = 0;
  uint16_t vid = 0;
  uint16_t pid = 0;
  uint32_t usagePage = 0;
  uint32_t usage = 0;
  volatile bool retired = false;
  volatile uint32_t reports = 0;
  volatile uint32_t inReports = 0;
  volatile uint32_t getReportBlocked = 0;
  volatile uint32_t lastType = 0;
  volatile uint32_t lastLen = 0;
  uint8_t lastData[8] = {};
};
static HookedHidDev g_hookedHid[16];
static volatile unsigned g_hookedHidCount = 0;
static volatile uint32_t g_mpPortResumes = 0;

// g_usbProbe-only IOHIDEventDriver::dispatchEvent (vt[198]) spy for 12d1:10b8 to distinguish
// USB raw packet reception vs IOHIDEventDriver event emission (type 3=Keyboard, 11=Digitizer, 17=Pointer).
static IORegistryEntry *g_kbEvDrv = nullptr;
static uintptr_t g_kbEvOrigDispatch = 0;
static volatile uint32_t g_kbEvKbd = 0, g_kbEvDig = 0, g_kbEvPtr = 0, g_kbEvOther = 0;
static volatile uint32_t g_kbEvPrintCnt = 0;

static void hookedKbDispatchEvent(IOService *self, OSObject *event, IOOptionBits options) {
  if (event) {
    uintptr_t *evt = *reinterpret_cast<uintptr_t **>(event);
    uint32_t ty = (evt && evt[18]) ? reinterpret_cast<uint32_t (*)(void *, IOOptionBits)>(evt[18])(event, 0) : 0u;
    if (ty == 3u) g_kbEvKbd = g_kbEvKbd + 1u;
    else if (ty == 11u) g_kbEvDig = g_kbEvDig + 1u;
    else if (ty == 17u) g_kbEvPtr = g_kbEvPtr + 1u;
    else g_kbEvOther = g_kbEvOther + 1u;
    if (g_usbProbe && ty != 11u) {
      uint32_t pc = g_kbEvPrintCnt + 1u;
      g_kbEvPrintCnt = pc;
      if (pc <= 30u) {
        int32_t up = 0, us = 0, dn = 0;
        if (ty == 3u && evt[23]) {
          auto getI = reinterpret_cast<int32_t (*)(void *, uint32_t, IOOptionBits)>(evt[23]);
          up = getI(event, 0x30000u, 0); // kIOHIDEventFieldKeyboardUsagePage
          us = getI(event, 0x30001u, 0); // kIOHIDEventFieldKeyboardUsage
          dn = getI(event, 0x30002u, 0); // kIOHIDEventFieldKeyboardDown
        }
        printf("[KB-EV #%u] ty=%u up=0x%x us=0x%x dn=%d\n", pc, ty, (unsigned)up, (unsigned)us, dn);
      }
    }
  }
  if (g_kbEvOrigDispatch) {
    reinterpret_cast<void (*)(IOService *, OSObject *, IOOptionBits)>(g_kbEvOrigDispatch)(self, event, options);
  }
}

static void maybeHookKbEventDriver(IORegistryEntry *hidDev) {
  if (!g_usbProbe || !hidDev || g_kbEvDrv) return;
  auto findDrv = [](auto &self, IORegistryEntry *p, unsigned d) -> IORegistryEntry * {
    if (!p || !d) return nullptr;
    OSIterator *it = p->getChildIterator(gIOServicePlane);
    if (!it) return nullptr;
    IORegistryEntry *found = nullptr;
    while (OSObject *c = it->getNextObject()) {
      IORegistryEntry *e = OSDynamicCast(IORegistryEntry, c);
      if (!e) continue;
      if (e->metaCast("IOHIDEventDriver")) { found = e; break; }
      if ((found = self(self, e, d - 1u))) break;
    }
    it->release();
    return found;
  };
  IORegistryEntry *drv = findDrv(findDrv, hidDev, 4u);
  if (!drv) return;
  constexpr unsigned kSlots = 256u;
  constexpr unsigned kDispatch = 198u;
  uintptr_t *origVt = *reinterpret_cast<uintptr_t **>(drv);
  uintptr_t *copyVt = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
  if (!origVt || !copyVt) return;
  memcpy(copyVt, origVt, kSlots * sizeof(uintptr_t));
  drv->retain();
  g_kbEvOrigDispatch = copyVt[kDispatch];
  copyVt[kDispatch] = reinterpret_cast<uintptr_t>(&hookedKbDispatchEvent);
  __asm__ volatile("dmb ish" ::: "memory");
  *reinterpret_cast<uintptr_t **>(drv) = copyVt;
  g_kbEvDrv = drv;
  printf("[USB-PROBE] Hooked 12d1:10b8 IOHIDEventDriver::dispatchEvent (orig=0x%lx)\n", (unsigned long)g_kbEvOrigDispatch);
}

static IOReturn hookedUsbGetReport(IOService *self, IOMemoryDescriptor *report, unsigned reportType, IOOptionBits options) {
  HookedHidDev *slot = nullptr;
  unsigned cnt = g_hookedHidCount;
  for (unsigned i = 0; i < cnt; ++i) {
    if (g_hookedHid[i].obj == self) { slot = &g_hookedHid[i]; break; }
  }
  if (slot && slot->vid == 0x12d1u && slot->pid == 0x10b8u) {
    slot->getReportBlocked = slot->getReportBlocked + 1u;
    uint8_t repId = (uint8_t)(options & 0xffu);
    // Synthesize safe Precision Touchpad Feature responses so backboardd never sends USB GET_REPORT on EP0!
    if (reportType == 2u /*kIOHIDReportTypeFeature*/ && report) {
      uint8_t synth[2] = {repId, 0x00u};
      bool ok = false;
      if (repId == 0x0au) { synth[1] = 0x03u; ok = true; }      // InputMode = Precision Touchpad (3)
      else if (repId == 0x0bu) { synth[1] = 0x03u; ok = true; } // Surface + Button switch = ON (3)
      else if (repId == 0x08u) { synth[1] = 0x05u; ok = true; } // ContactCountMax = 5
      if (ok) {
        IOByteCount len = report->getLength();
        IOByteCount wr = len < 2u ? len : 2u;
        if (wr > 0u) report->writeBytes(0, synth, wr);
        return kIOReturnSuccess;
      }
    }
    return kIOReturnUnsupported;
  }
  if (slot && slot->origGetReport) {
    return reinterpret_cast<IOReturn (*)(IOService *, IOMemoryDescriptor *, unsigned, IOOptionBits)>(
        slot->origGetReport)(self, report, reportType, options);
  }
  return kIOReturnUnsupported;
}

static IOReturn hookedUsbHandleReport(IOService *self, IOMemoryDescriptor *report, unsigned reportType, IOOptionBits options) {
  HookedHidDev *slot = nullptr;
  unsigned cnt = g_hookedHidCount;
  for (unsigned i = 0; i < cnt; ++i) {
    if (g_hookedHid[i].obj == self) { slot = &g_hookedHid[i]; break; }
  }
  const bool isHuaweiKbIf2 = (slot && slot->vid == 0x12d1u && slot->pid == 0x10b8u &&
                              slot->usagePage != 0xff0au);
  if (slot && report) {
    uint8_t buf[64] = {};
    IOByteCount len = report->getLength();
    IOByteCount rd = len < sizeof(buf) ? len : sizeof(buf);
    if (rd > 0) report->readBytes(0, buf, rd);
    if (g_usbProbe) {
      uint32_t n = slot->reports + 1;
      slot->reports = n;
      if (reportType == 0u) slot->inReports = slot->inReports + 1u;
      slot->lastType = reportType;
      slot->lastLen = (uint32_t)len;
      for (unsigned b = 0; b < 8; ++b) slot->lastData[b] = buf[b];
      if (n <= 40 || len != 29u || (n % 50) == 0) {
        printf("[USB-HID-RAW #%u] %04x:%04x up=%x:%x type=%u len=%llu data=%02x %02x %02x %02x %02x %02x %02x %02x\n",
               n, slot->vid, slot->pid, slot->usagePage, slot->usage, reportType, (unsigned long long)len,
               buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);
      }
    }
    // Huawei 12d1:10b8 if2 Boot-Protocol (Proto=0) -> Report-Protocol (Proto=1) normalizer + SmartCover trackpad router:
    //   - len==8:  8-byte Boot Keyboard report -> prepend Report ID 0x02 (9 bytes) and pass to if2 (typing + CapsLock LED)
    //   - len==29 / len==58 / (len==30 && buf[0]==0x07): route TouchPad frames directly to GaokunSmartCoverHid
    //     (which exposes Physical Finger collections + Unit 0x11 cm SurfaceDimensions for iPadOS SmartCoverServiceFilter!)
    if (isHuaweiKbIf2 && reportType == 0u && slot->origHandleReport) {
      if (gaokun_ec_is_lid_open() == 0u) {
        return kIOReturnSuccess;
      }
      using HandleFn = IOReturn (*)(IOService *, IOMemoryDescriptor *, unsigned, IOOptionBits);
      HandleFn origFn = reinterpret_cast<HandleFn>(slot->origHandleReport);
      // Intercept Ctrl+Alt+Arrows (UIDeviceOrientation: Up=1 Portrait, Down=2 UpsideDown, Left=3 LandscapeLeft, Right=4 LandscapeRight)
      if (len == 8u || (len == 9u && buf[0] == 0x02u)) {
        const uint8_t *kb = (len == 8u) ? buf : (buf + 1);
        const uint8_t mods = kb[0];
        static uint8_t s_lastOrientKey = 0;
        uint8_t arrow = 0;
        if ((mods & 0x11u) && (mods & 0x44u)) {
          for (unsigned k = 2u; k < 8u; ++k) {
            if (kb[k] >= 0x4fu && kb[k] <= 0x52u) { arrow = kb[k]; break; }
          }
        }
        if (arrow != 0u) {
          if (arrow != s_lastOrientKey) {
            s_lastOrientKey = arrow;
            uint8_t orient = 1u;
            if (arrow == 0x52u) orient = 1u;      // Up    -> UIDeviceOrientationPortrait (0x65)
            else if (arrow == 0x51u) orient = 2u; // Down  -> UIDeviceOrientationPortraitUpsideDown (0x66)
            else if (arrow == 0x50u) orient = 3u; // Left  -> UIDeviceOrientationLandscapeLeft (0x67)
            else if (arrow == 0x4fu) orient = 4u; // Right -> UIDeviceOrientationLandscapeRight (0x68)
            gaokun_orientation_set(orient, true);
          }
          return kIOReturnSuccess;
        }
        s_lastOrientKey = 0;
        static uint8_t s_lastHudKey = 0;
        bool hudD = false;
        if ((mods & 0x11u) && (mods & 0x44u)) {
          for (unsigned k = 2u; k < 8u; ++k) {
            if (kb[k] == 0x07u) { hudD = true; break; }
          }
        }
        if (hudD) {
          if (!s_lastHudKey) {
            s_lastHudKey = 1;
            gaokun_crash_hud_toggle();
          }
          return kIOReturnSuccess;
        }
        s_lastHudKey = 0;
      }
      if (len == 8u) {
        uint8_t kb9[9];
        kb9[0] = 0x02u; // Report ID 2: Keyboard (Usage Page 1:6)
        memcpy(kb9 + 1, buf, 8u);
        IOBufferMemoryDescriptor *wrapped = IOBufferMemoryDescriptor::withBytes(kb9, sizeof(kb9), kIODirectionNone);
        IOReturn rc = wrapped ? origFn(self, wrapped, reportType, options) : kIOReturnNoMemory;
        OSSafeReleaseNULL(wrapped);
        return rc;
      }
      if (len == 29u || len == 58u) {
        unsigned frames = (len == 58u) ? 2u : 1u;
        for (unsigned k = 0; k < frames; ++k) {
          gaokun_smartcover_submit_tp(buf + k * 29u);
        }
        return kIOReturnSuccess;
      }
      if (len == 30u && buf[0] == 0x07u) {
        gaokun_smartcover_submit_tp(buf + 1);
        return kIOReturnSuccess;
      }
    }
  }
  if (slot && slot->origHandleReport) {
    return reinterpret_cast<IOReturn (*)(IOService *, IOMemoryDescriptor *, unsigned, IOOptionBits)>(
        slot->origHandleReport)(self, report, reportType, options);
  }
  return kIOReturnError;
}

static uint32_t propU32(IORegistryEntry *e, const char *key, uint32_t defVal = 0xffffffffu);

static void maybeHookUsbHidDevice(IORegistryEntry *hidDev, uint16_t vid, uint16_t pid) {
  const bool isHuaweiKb = (vid == 0x12d1u && pid == 0x10b8u);
  if ((!g_usbProbe && !isHuaweiKb) || !hidDev || g_hookedHidCount >= 16) return;
  IOService *sv = OSDynamicCast(IOService, hidDev);
  if (!sv || sv->isInactive()) return;
  unsigned cnt = g_hookedHidCount;
  for (unsigned i = 0; i < cnt; ++i) {
    if (g_hookedHid[i].obj == hidDev) return;
  }
  constexpr unsigned kHandleReportSlot = 181;
  constexpr unsigned kGetReportSlot = 182;
  constexpr unsigned kCopySlots = 224;
  uintptr_t *origVt = *reinterpret_cast<uintptr_t **>(hidDev);
  uintptr_t *copyVt = static_cast<uintptr_t *>(IOMalloc(kCopySlots * sizeof(uintptr_t)));
  if (!origVt || !copyVt) return;
  memcpy(copyVt, origVt, kCopySlots * sizeof(uintptr_t));
  hidDev->retain(); // Prevent UAF if USB disconnect terminates the old IOUSBHostHIDDevice!
  unsigned idx = cnt;
  g_hookedHid[idx].obj = hidDev;
  g_hookedHid[idx].origVt = origVt;
  g_hookedHid[idx].origHandleReport = copyVt[kHandleReportSlot];
  g_hookedHid[idx].origGetReport = copyVt[kGetReportSlot];
  g_hookedHid[idx].vid = vid;
  g_hookedHid[idx].pid = pid;
  g_hookedHid[idx].usagePage = propU32(hidDev, "PrimaryUsagePage", 0);
  g_hookedHid[idx].usage = propU32(hidDev, "PrimaryUsage", 0);
  g_hookedHid[idx].retired = false;
  g_hookedHid[idx].reports = 0;
  g_hookedHid[idx].inReports = 0;
  g_hookedHid[idx].getReportBlocked = 0;
  __asm__ volatile("dmb ish" ::: "memory");
  g_hookedHidCount = idx + 1;
  if (g_usbProbe || isHuaweiKb) {
    copyVt[kHandleReportSlot] = reinterpret_cast<uintptr_t>(&hookedUsbHandleReport);
  }
  if (isHuaweiKb) {
    copyVt[kGetReportSlot] = reinterpret_cast<uintptr_t>(&hookedUsbGetReport);
  }
  __asm__ volatile("dmb ish" ::: "memory");
  *reinterpret_cast<uintptr_t **>(hidDev) = copyVt;
  if (g_usbProbe) {
    printf("[USB-PROBE] Hooked IOUSBHostHIDDevice for %04x:%04x up=%x:%x (hr=0x%lx gr=0x%lx)\n",
           vid, pid, g_hookedHid[idx].usagePage, g_hookedHid[idx].usage,
           (unsigned long)g_hookedHid[idx].origHandleReport, (unsigned long)g_hookedHid[idx].origGetReport);
  }
}

static uint32_t propU32(IORegistryEntry *e, const char *key, uint32_t defVal) {
  if (!e) return defVal;
  OSObject *o = e->copyProperty(key);
  uint32_t r = defVal;
  if (OSNumber *n = OSDynamicCast(OSNumber, o)) r = n->unsigned32BitValue();
  OSSafeReleaseNULL(o);
  return r;
}

static void dumpHidChain(IORegistryEntry *entry, unsigned depth, uint16_t vid, uint16_t pid, char *out, size_t cap, size_t &pos) {
  if (!entry || depth > 5) return;
  OSIterator *it = entry->getChildIterator(gIOServicePlane);
  if (!it) return;
  while (OSObject *c = it->getNextObject()) {
    IORegistryEntry *ce = OSDynamicCast(IORegistryEntry, c);
    if (!ce) continue;
    const char *cname = ce->getMetaClass() ? ce->getMetaClass()->getClassName() : "?";
    if (ce->metaCast("IOUSBHostHIDDevice")) {
      maybeHookUsbHidDevice(ce, vid, pid);
    }
    if (pos + 24 < cap) {
      int n = snprintf(out + pos, cap - pos, "->%s", cname);
      if (n > 0) pos += (size_t)n;
    }
    dumpHidChain(ce, depth + 1, vid, pid, out, cap, pos);
  }
  it->release();
}
struct WrLog { uint32_t off, val, post; };
static WrLog g_wrLog[24];
static volatile uint32_t g_wrLogCount = 0;
static uint8_t g_mpDb1Log[24] = {};
static volatile uint32_t g_mpDb1Count = 0;

static bool probeSmmuInfo() {
  if (!g_smmu.va && !mapRegion(g_smmu, kSmmuBase, kSmmuSize)) return false;
  g_smmuCr0 = rd32(g_smmu.va, 0x00);
  g_smmuIdr0 = rd32(g_smmu.va, 0x20);
  g_smmuIdr1 = rd32(g_smmu.va, 0x24);
  g_smmuIdr2 = rd32(g_smmu.va, 0x28);
  g_smmuGfsr = rd32(g_smmu.va, 0x48);
  g_smmuGfsynr1 = rd32(g_smmu.va, 0x54);
  g_smmuPageSize = (g_smmuIdr1 & (1u << 31)) ? 65536u : 4096u;
  g_smmuPages = 1u << (((g_smmuIdr1 >> 28) & 7u) + 1u);
  g_smmuBanks = g_smmuIdr1 & 0xffu;
  g_smmuGroups = g_smmuIdr0 & 0xffu;
  if (g_smmuGroups > 128) g_smmuGroups = 128;
  uint32_t valid = 0;
  for (uint32_t i = 0; i < g_smmuGroups; ++i) {
    uint32_t smr = rd32(g_smmu.va, 0x800 + 4 * i);
    if (smr & 0x80000000u) {
      ++valid;
      uint16_t id = (uint16_t)(smr & 0x7fffu);
      uint16_t mask = (uint16_t)((smr >> 16) & 0x7fffu);
      uint32_t s2cr = rd32(g_smmu.va, 0xc00 + 4 * i);
      if (((id ^ 0x800u) & ~mask) == 0) g_smmuOrigS2cr[0] = s2cr;
      if (((id ^ 0x820u) & ~mask) == 0) g_smmuOrigS2cr[1] = s2cr;
      if (((id ^ 0x860u) & ~mask) == 0) g_smmuOrigS2cr[2] = s2cr;
      if (((id ^ 0x800u) & ~mask) == 0 || ((id ^ 0x820u) & ~mask) == 0 || ((id ^ 0x860u) & ~mask) == 0) {
        printf("GaokunUSB: SMMU USB SMR[%u]=0x%x S2CR=0x%x\n", i, smr, s2cr);
      }
    }
  }
  g_smmuValidSmrs = valid;
  printf("GaokunUSB: SMMU cr0=0x%x idr0=0x%x idr1=0x%x idr2=0x%x pg=%u pages=%u banks=%u grps=%u valid=%u gfsr=0x%x\n",
         g_smmuCr0, g_smmuIdr0, g_smmuIdr1, g_smmuIdr2, g_smmuPageSize, g_smmuPages, g_smmuBanks,
         g_smmuGroups, g_smmuValidSmrs, g_smmuGfsr);
  return true;
}

// Setup one shared Stage-1 identity context bank on apps_smmu (0x15000000)
// supporting BOTH 4 KiB and 64 KiB ARM MMU-500 page geometries, covering 0..64 GiB.
static int ensureSmmuCoherentBank() {
  if (g_smmuBank >= 0) return g_smmuBank;
  if (!probeSmmuInfo()) return -1;

  const uint32_t pg = g_smmuPageSize;
  const uint32_t pages = g_smmuPages;
  const uint32_t banks = g_smmuBanks;
  const uint32_t groups = g_smmuGroups;
  const uint64_t totalNeed = (uint64_t)(pages + banks) * pg;
  if (!groups || banks < 2 || banks > 128 || totalNeed > kSmmuSize) {
    printf("GaokunUSB: SMMU geometry unsupported (pg=%u pages=%u banks=%u need=0x%llx)\n",
           pg, pages, banks, totalNeed);
    return -1;
  }

  uint64_t used[2] = {};
  for (uint32_t i = 0; i < groups; ++i) {
    uint32_t smr = rd32(g_smmu.va, 0x800 + 4 * i);
    if (!(smr & 0x80000000u)) continue;
    uint32_t s2cr = rd32(g_smmu.va, 0xc00 + 4 * i);
    if (((s2cr >> 16) & 3u) == 0) {
      uint32_t b = s2cr & 127u;
      used[b / 64] |= 1ull << (b % 64);
    }
  }

  // Scan top-down for an unused non-secure context bank (avoiding TZ/EL2 low banks)
  int bank = -1;
  for (int b = (int)banks - 2; b >= 0; --b) {
    if ((used[b / 64] >> (b % 64)) & 1u) continue;
    uint32_t cbOff = (pages + (uint32_t)b) * pg;
    if (rd32(g_smmu.va, cbOff) & 1u) continue;
    bank = b;
    break;
  }
  if (bank < 0) {
    printf("GaokunUSB: SMMU no free context bank (banks=%u)\n", banks);
    return -1;
  }

  g_smmuTable = IOBufferMemoryDescriptor::withOptions(
      (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, 4096, 4096);
  if (!g_smmuTable || g_smmuTable->prepare() != kIOReturnSuccess) return -1;
  uint64_t *table = static_cast<uint64_t *>(g_smmuTable->getBytesNoCopy());
  bzero(table, 4096);
  // Identity map 2 GiB .. 64 GiB (1 GiB L1 blocks: AF=1, SH=ISH(3), AP=EL0/EL1 RW(1), AttrIndx=0, Block(1))
  // Matches UniXNU QcomDwc3.cpp: Normal Write-Back Inner Shareable provides hardware DMA coherence for AppleUSBXHCI.
  for (uint64_t i = 2; i < 64; ++i) {
    table[i] = (i << 30) | (1ull << 10) | (3ull << 8) | (1ull << 6) | 1ull;
  }
  for (uintptr_t at = reinterpret_cast<uintptr_t>(table); at < reinterpret_cast<uintptr_t>(table) + 4096; at += 64) {
    __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
  }
  barrier();

  const uint64_t tablePa = g_smmuTable->getPhysicalSegment(0, nullptr, 0);
  const uint32_t oas = (g_smmuIdr2 >> 4) & 0xfu;
  // ARM SMMUv2 GR1 is at offset = pageSize; exact encoding matches UniXNU QcomDwc3.cpp
  const uint32_t gr1 = pg;
  const uint32_t cbOff = (pages + (uint32_t)bank) * pg;
  volatile uint32_t *cb = g_smmu.va + cbOff / 4;
  cb[0x00 / 4] = 0;                                                              // Ensure disabled first
  barrier();
  g_smmu.va[(gr1 + 0x800 + 4 * (uint32_t)bank) / 4] = 1u;                        // CBA2R: AArch64
  g_smmu.va[(gr1 + 0x000 + 4 * (uint32_t)bank) / 4] = 0x1f300u;                  // CBAR: S1 + S2 bypass
  barrier();
  cb[0x10 / 4] = (7u << 15) | oas;                                               // TCR2: SEP=7, PASize=IDR2.OAS (36-bit on SC8280XP)
  cb[0x30 / 4] = 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23);         // TCR: T0SZ=28 (64G), WBWA ISH walks, 4K, EPD1=1
  cb[0x20 / 4] = (uint32_t)tablePa;                                              // TTBR0 (ASID=0)
  cb[0x24 / 4] = (uint32_t)(tablePa >> 32);
  cb[0x28 / 4] = 0;
  cb[0x2c / 4] = 0;
  // Attr0 = 0xFF (Normal Write-Back RA/WA, coherent with CPU cache) by default; 0x44 (NC) only if gaokun-usb-wc=1
  cb[0x38 / 4] = g_usbUseWc ? 0x0000ff44u : 0x000000ffu;                         // MAIR0
  cb[0x3c / 4] = 0;
  barrier();
  cb[0x610 / 4] = 0;                                                             // TLBIASID (ASID=0)
  cb[0x7f0 / 4] = 0;                                                             // TLBSYNC
  barrier();
  for (int t = 0; t < 1000 && (cb[0x7f4 / 4] & 1u); ++t) IODelay(10);
  cb[0x58 / 4] = cb[0x58 / 4];                                                   // Clear FSR
  cb[0x00 / 4] = 0x1027u;                                                        // SCTLR: M|TRE|AFE|CFRE|ASIDPNE
  barrier();

  if (!(cb[0x00 / 4] & 1u)) {
    printf("GaokunUSB: SMMU bank %d SCTLR readback=0x%x (locked?)\n", bank, cb[0x00 / 4]);
    return -1;
  }
  g_smmuBank = bank;
  g_smmuCbOff = cbOff;
  printf("GaokunUSB: SMMU bank=%d pa=0x%llx oas=%u tcr=0x%x tcr2=0x%x mair=0x%x sctlr=0x%x OK\n",
         bank, tablePa, oas, cb[0x30 / 4], cb[0x10 / 4], cb[0x38 / 4], cb[0x00 / 4]);
  return bank;
}

static int mapSmmuSid(uint16_t sid) {
  if (!g_smmu.va && !mapRegion(g_smmu, kSmmuBase, kSmmuSize)) return -1;
  uint32_t groups = rd32(g_smmu.va, 0x20) & 0xffu;
  if (groups > 128) groups = 128;

  int matchSlot = -1;
  int freeSlot = -1;
  for (uint32_t i = 0; i < groups; ++i) {
    uint32_t smr = rd32(g_smmu.va, 0x800 + 4 * i);
    if (!(smr & 0x80000000u)) {
      if (freeSlot < 0) freeSlot = (int)i;
      continue;
    }
    if (((smr ^ sid) & 0x7fffu & ~((smr >> 16) & 0x7fffu)) == 0) {
      uint32_t s2cr = rd32(g_smmu.va, 0xc00 + 4 * i);
      printf("GaokunUSB: SID 0x%x existing SMR[%u]=0x%x S2CR=0x%x\n", sid, i, smr, s2cr);
      if ((smr & 0x7fffu) == sid && ((smr >> 16) & 0x7fffu) == 0) {
        matchSlot = (int)i;
        break;
      }
      return 4; // masked SMR skipped (NOT rebound!)
    }
  }
  int slot = (matchSlot >= 0) ? matchSlot : freeSlot;
  if (slot < 0) return -1;
  int bank = ensureSmmuCoherentBank();
  if (bank < 0) return -1;

  g_smmu.va[(0xc00 + 4 * (uint32_t)slot) / 4] = (uint32_t)bank;
  barrier();
  if (matchSlot < 0) {
    g_smmu.va[(0x800 + 4 * (uint32_t)slot) / 4] = 0x80000000u | sid;
    barrier();
  }

  uint32_t rbS2 = g_smmu.va[(0xc00 + 4 * (uint32_t)slot) / 4];
  uint32_t rbSmr = g_smmu.va[(0x800 + 4 * (uint32_t)slot) / 4];
  if ((rbS2 & 0xffu) == (uint32_t)bank && (rbSmr & 0x80007fffu) == (0x80000000u | sid)) {
    printf("GaokunUSB: SID 0x%x -> SMR[%d] bank %d %s OK\n", sid, slot, bank, matchSlot >= 0 ? "(rebound)" : "(new)");
    return matchSlot >= 0 ? 2 : 1;
  }
  printf("GaokunUSB: SID 0x%x SMR write mismatch (0x%x / 0x%x)\n", sid, rbSmr, rbS2);
  return -1;
}

} // anonymous namespace

extern "C" int gaokun_smmu_map_sid(uint16_t sid) { return mapSmmuSid(sid); }

extern "C" int gaokun_smmu_map_sid_masked(uint16_t sid, uint16_t mask) {
  if (!g_smmu.va && !mapRegion(g_smmu, kSmmuBase, kSmmuSize)) return -1;
  uint32_t groups = rd32(g_smmu.va, 0x20) & 0xffu;
  if (groups > 128u) groups = 128u;
  int bank = ensureSmmuCoherentBank();
  if (bank < 0) return -1;

  const uint16_t sidNorm = sid & 0x7fffu;
  const uint16_t maskNorm = mask & 0x7fffu;
  int freeSlot = -1;
  for (uint32_t i = 0; i < groups; ++i) {
    uint32_t smr = rd32(g_smmu.va, 0x800 + 4 * i);
    if (!(smr & 0x80000000u)) {
      if (freeSlot < 0) freeSlot = (int)i;
      continue;
    }
    uint32_t existingSid = smr & 0x7fffu;
    uint32_t existingMask = (smr >> 16) & 0x7fffu;
    if (((sidNorm ^ existingSid) & ~(existingMask | maskNorm) & 0x7fffu) == 0u) {
      uint32_t s2cr = rd32(g_smmu.va, 0xc00 + 4 * i);
      if (existingSid == sidNorm && existingMask == maskNorm && (s2cr & 0x300ffu) == (uint32_t)bank) {
        return 2;
      }
      return -4;
    }
  }
  if (freeSlot < 0) return -1;

  const uint32_t wantSmr = 0x80000000u | (static_cast<uint32_t>(maskNorm) << 16) | sidNorm;
  g_smmu.va[(0xc00 + 4 * (uint32_t)freeSlot) / 4] = (uint32_t)bank;
  barrier();
  g_smmu.va[(0x800 + 4 * (uint32_t)freeSlot) / 4] = wantSmr;
  barrier();

  uint32_t rbS2 = g_smmu.va[(0xc00 + 4 * (uint32_t)freeSlot) / 4];
  uint32_t rbSmr = g_smmu.va[(0x800 + 4 * (uint32_t)freeSlot) / 4];
  if ((rbS2 & 0x300ffu) == (uint32_t)bank && rbSmr == wantSmr) {
    printf("GaokunUSB: SID 0x%x/0x%x -> SMR[%d] bank %d OK\n", sidNorm, maskNorm, freeSlot, bank);
    return 1;
  }
  g_smmu.va[(0x800 + 4 * (uint32_t)freeSlot) / 4] = 0;
  barrier();
  return -2;
}

extern "C" void gaokun_smmu_read_faults(uint32_t *outGfsr, uint32_t *outCbFsr) {
  if (outGfsr) *outGfsr = g_smmu.va ? rd32(g_smmu.va, 0x48) : 0xffffffffu;
  if (outCbFsr) {
    *outCbFsr = (g_smmu.va && g_smmuBank >= 0) ? rd32(g_smmu.va, g_smmuCbOff + 0x58u) : 0xffffffffu;
  }
}

// Map a physically contiguous kernel buffer (at any 64-bit PA) at a 32-bit IOVA (< 1 GiB)
// inside our shared Stage-1 coherent SMMU bank (table[0] is unused by USB 2 GiB..64 GiB identity map).
// Supports multiple independent 2 MiB-aligned 32-bit IOVA slots (e.g. 0x10000000 SLPI, 0x10200000 ADSP).
static IOBufferMemoryDescriptor *g_smmuL3Pool[16] = {};
static uint32_t g_smmuL3Idx[16] = {};
static uint32_t g_smmuL3Count = 0;

static int mapIova32L3(uint32_t iova32, uint64_t linearPa, const uint64_t *pagePas, uint32_t pageCount) {
  if ((iova32 & 0x1fffffu) != 0u || iova32 >= 0x40000000u || !pageCount || pageCount > 512u) {
    return -22;
  }
  if (pagePas) {
    for (uint32_t k = 0; k < pageCount; ++k) {
      if (!pagePas[k] || (pagePas[k] & 0xfffULL) != 0ULL) return -22;
    }
  } else if (!linearPa || (linearPa & 0xfffULL) != 0ULL) {
    return -22;
  }

  int bank = ensureSmmuCoherentBank();
  if (bank < 0 || !g_smmuTable) return -1;
  if (!g_smmuL2) {
    g_smmuL2 = IOBufferMemoryDescriptor::withOptions(
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, 4096, 4096);
    if (!g_smmuL2 || g_smmuL2->prepare() != kIOReturnSuccess) return -12;
    bzero(g_smmuL2->getBytesNoCopy(), 4096);
  }
  uint32_t l2Idx = (iova32 >> 21) & 0x1ffu;
  IOBufferMemoryDescriptor *l3Desc = nullptr;
  for (uint32_t i = 0; i < g_smmuL3Count; ++i) {
    if (g_smmuL3Idx[i] == l2Idx) { l3Desc = g_smmuL3Pool[i]; break; }
  }
  if (!l3Desc) {
    if (g_smmuL3Count >= 16u) return -12;
    l3Desc = IOBufferMemoryDescriptor::withOptions(
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, 4096, 4096);
    if (!l3Desc || l3Desc->prepare() != kIOReturnSuccess) return -12;
    bzero(l3Desc->getBytesNoCopy(), 4096);
    g_smmuL3Idx[g_smmuL3Count] = l2Idx;
    g_smmuL3Pool[g_smmuL3Count] = l3Desc;
    g_smmuL3Count++;
  }
  uint64_t *l1 = static_cast<uint64_t *>(g_smmuTable->getBytesNoCopy());
  uint64_t *l2 = static_cast<uint64_t *>(g_smmuL2->getBytesNoCopy());
  uint64_t *l3 = static_cast<uint64_t *>(l3Desc->getBytesNoCopy());
  uint64_t l2Pa = g_smmuL2->getPhysicalSegment(0, nullptr, 0);
  uint64_t l3Pa = l3Desc->getPhysicalSegment(0, nullptr, 0);

  for (uint32_t k = 0; k < pageCount; ++k) {
    const uint64_t pagePa = pagePas ? pagePas[k] : (linearPa + static_cast<uint64_t>(k) * 4096ULL);
    // L3 4 KiB page descriptor: AF=1(bit10), SH=ISH(3<<8), AP=RW(1<<6), AttrIndx=0(WBWA), Page(0x3)
    l3[k] = (pagePa & ~0xfffULL) | (1ULL << 10) | (3ULL << 8) | (1ULL << 6) | 0x3ULL;
  }
  l2[l2Idx] = (l3Pa & ~0xfffULL) | 0x3ULL;
  l1[0] = (l2Pa & ~0xfffULL) | 0x3ULL;

  auto flushPage = [](const void *p) {
    uintptr_t base = reinterpret_cast<uintptr_t>(p);
    for (uintptr_t a = base; a < base + 4096u; a += 64u) {
      __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
  };
  flushPage(l3);
  flushPage(l2);
  flushPage(l1);
  barrier();

  volatile uint32_t *cb = g_smmu.va + g_smmuCbOff / 4;
  cb[0x610 / 4] = 0; // TLBIASID (ASID=0)
  cb[0x7f0 / 4] = 0; // TLBSYNC
  barrier();
  for (int t = 0; t < 1000 && (cb[0x7f4 / 4] & 1u); ++t) IODelay(10);
  printf("GaokunUSB: SMMU IOVA 0x%x -> %u pages (%s) bank=%d OK\n",
         iova32, pageCount, pagePas ? "sg" : "linear", bank);
  return 0;
}

extern "C" int gaokun_smmu_map_iova32(uint32_t iova32, uint64_t pa, uint32_t size) {
  if (!size || size > 0x200000u) return -22;
  return mapIova32L3(iova32, pa, nullptr, (size + 4095u) >> 12);
}

extern "C" int gaokun_smmu_map_iova32_pages(uint32_t iova32, const uint64_t *pagePas, uint32_t pageCount) {
  if (!pagePas) return -22;
  return mapIova32L3(iova32, 0ULL, pagePas, pageCount);
}

// Per-controller provider nub for AppleUSBXHCI.
// Supports multiple interrupt slots (sources 0..3) and synchronized software kicks when
// SC8280XP DWC3 Interrupter 1 / Interrupter 2 sets IMAN.IP=1 without asserting the single GIC SPI!
class GaokunXhciNub : public IOService {
  OSDeclareDefaultStructors(GaokunXhciNub)
  static constexpr unsigned kMaxSlots = 8;
  struct IrqSlot {
    bool used = false;
    bool enabled = false;
    int source = 0;
    IOInterruptAction action = nullptr;
    OSObject *target = nullptr;
    void *refcon = nullptr;
  };
  uint32_t irqIntid = 0;
  unsigned ctrlIdx = 0;
  IrqSlot slots[kMaxSlots];
  IOSimpleLock *irqLock = nullptr;
  volatile uint8_t inDispatch = 0;
  bool attached = false;

  // Snapshot enabled slots under irqLock, then invoke ONLY the exact interrupter(s) whose hardware
  // IMAN[source].IP (bit 0) is actually 1! (21H461 AppleUSBXHCI ALWAYS uses IM0..IM2 even if only
  // source 0 is exposed, and filterPrimaryInterrupt/filterSecondaryInterrupt unconditionally return true!)
  void dispatchAllSafe() {
    if (!irqLock) return;
    if (__atomic_test_and_set(&inDispatch, __ATOMIC_ACQUIRE)) return;
    CtrlState &st = g_ctrl[ctrlIdx];
    volatile uint32_t *va = st.peekMap.va;
    uint32_t ro = st.rtsOff;
    uint32_t pendingMask = 0;
    if (va && ro + 0xA0 <= 0xD000) {
      if (rd32(va, ro + 0x20) & 1u) pendingMask |= (1u << 0);
      if (rd32(va, ro + 0x40) & 1u) pendingMask |= (1u << 1);
      if (rd32(va, ro + 0x60) & 1u) pendingMask |= (1u << 2);
      if (rd32(va, ro + 0x80) & 1u) pendingMask |= (1u << 3);
    } else {
      pendingMask = 1u;
    }
    IrqSlot snap[kMaxSlots];
    unsigned count = 0;
    IOSimpleLockLock(irqLock);
    unsigned totalUsed = 0;
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (slots[i].used) ++totalUsed;
    }
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (!slots[i].used || !slots[i].enabled || !slots[i].action) continue;
      int src = slots[i].source;
      bool fire = (totalUsed == 1) ? (pendingMask != 0) : (((pendingMask >> src) & 1u) != 0);
      if (fire) snap[count++] = slots[i];
    }
    IOSimpleLockUnlock(irqLock);
    for (unsigned i = 0; i < count; ++i) {
      snap[i].action(snap[i].target, snap[i].refcon, this, snap[i].source);
    }
    __atomic_clear(&inDispatch, __ATOMIC_RELEASE);
  }

  bool src0EnabledLocked() const {
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (slots[i].used && slots[i].source == 0 && slots[i].enabled) return true;
    }
    return false;
  }

  bool anySecondaryEnabledLocked() const {
    unsigned total = 0;
    bool sec = false;
    bool s0 = false;
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (!slots[i].used) continue;
      ++total;
      if (slots[i].enabled) {
        if (slots[i].source == 0) s0 = true;
        else sec = true;
      }
    }
    return (total == 1) ? s0 : sec;
  }

  static void primaryIrq(void *ctx) {
    GaokunXhciNub *self = static_cast<GaokunXhciNub *>(ctx);
    if (!self) return;
    g_ctrl[self->ctrlIdx].irqs = g_ctrl[self->ctrlIdx].irqs + 1;
    self->dispatchAllSafe();
  }

public:
  void configure(unsigned idx, uint32_t intid) {
    ctrlIdx = idx;
    irqIntid = intid;
    if (!irqLock) irqLock = IOSimpleLockAlloc();
  }

  // Called from imWatcherThread when IM1.IP or IM2.IP is set (DWC3 only wires IM0 to the single GIC SPI!)
  void kickFromWatcher() {
    if (!irqLock) return;
    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    IOSimpleLockLock(irqLock);
    bool en = anySecondaryEnabledLocked();
    IOSimpleLockUnlock(irqLock);
    if (en) {
      g_ctrl[ctrlIdx].kicks = g_ctrl[ctrlIdx].kicks + 1;
      dispatchAllSafe();
    }
    ml_set_interrupts_enabled(prev);
  }

  IOReturn getInterruptType(int source, int *type) override {
    if (source < 0 || source > 3 || !type) return kIOReturnNoInterrupt;
    *type = kIOInterruptTypeLevel;
    return kIOReturnSuccess;
  }

  IOReturn registerInterrupt(int source, OSObject *owner, IOInterruptAction handler, void *context) override {
    if (source < 0 || source > 3 || !handler) return kIOReturnNoInterrupt;
    if (!irqLock) irqLock = IOSimpleLockAlloc();
    if (!irqLock) return kIOReturnNoMemory;

    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    IOSimpleLockLock(irqLock);
    int freeIdx = -1;
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (!slots[i].used) { freeIdx = (int)i; break; }
    }
    if (freeIdx < 0) {
      IOSimpleLockUnlock(irqLock);
      ml_set_interrupts_enabled(prev);
      return kIOReturnNoResources;
    }
    slots[freeIdx].used = true;
    slots[freeIdx].enabled = false;
    slots[freeIdx].source = source;
    slots[freeIdx].action = handler;
    slots[freeIdx].target = owner;
    slots[freeIdx].refcon = context;
    bool needAttach = !attached;
    g_ctrl[ctrlIdx].regIrqs = g_ctrl[ctrlIdx].regIrqs + 1;
    if (g_ctrl[ctrlIdx].regSrcCount < 12u) {
      g_ctrl[ctrlIdx].regSrcLog[g_ctrl[ctrlIdx].regSrcCount++] = (uint8_t)source;
    }
    IOSimpleLockUnlock(irqLock);
    ml_set_interrupts_enabled(prev);

    printf("GaokunUSB: %s registerInterrupt(src=%d) -> slot=%d (total=%u)\n",
           kCtrls[ctrlIdx].name, source, freeIdx, g_ctrl[ctrlIdx].regIrqs);

    if (needAttach) {
      if (armcpu_spi_attach(irqIntid, false, primaryIrq, this, nullptr, nullptr) != kIOReturnSuccess) {
        prev = ml_set_interrupts_enabled(FALSE);
        IOSimpleLockLock(irqLock);
        slots[freeIdx] = IrqSlot{};
        IOSimpleLockUnlock(irqLock);
        ml_set_interrupts_enabled(prev);
        return kIOReturnNoResources;
      }
      attached = true;
      armcpu_spi_mask(irqIntid, true);
    }
    return kIOReturnSuccess;
  }

  IOReturn unregisterInterrupt(int source) override {
    if (source < 0 || source > 3 || !irqLock) return kIOReturnNoInterrupt;
    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    IOSimpleLockLock(irqLock);
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (slots[i].used && slots[i].source == source) slots[i] = IrqSlot{};
    }
    bool s0En = src0EnabledLocked();
    IOSimpleLockUnlock(irqLock);
    ml_set_interrupts_enabled(prev);
    if (attached && !s0En) armcpu_spi_mask(irqIntid, true);
    return kIOReturnSuccess;
  }

  IOReturn enableInterrupt(int source) override {
    if (source < 0 || source > 3 || !irqLock) return kIOReturnNoInterrupt;
    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    IOSimpleLockLock(irqLock);
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (slots[i].used && slots[i].source == source) slots[i].enabled = true;
    }
    bool s0En = src0EnabledLocked();
    IOSimpleLockUnlock(irqLock);
    ml_set_interrupts_enabled(prev);
    if (attached && source == 0 && s0En) armcpu_spi_mask(irqIntid, false);
    return kIOReturnSuccess;
  }

  IOReturn disableInterrupt(int source) override {
    if (source < 0 || source > 3 || !irqLock) return kIOReturnNoInterrupt;
    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    IOSimpleLockLock(irqLock);
    for (unsigned i = 0; i < kMaxSlots; ++i) {
      if (slots[i].used && slots[i].source == source) slots[i].enabled = false;
    }
    bool s0En = src0EnabledLocked();
    IOSimpleLockUnlock(irqLock);
    ml_set_interrupts_enabled(prev);
    // Immediately mask the level-triggered GIC SPI when source 0 is disabled so IM0 never storms!
    if (attached && source == 0 && !s0En) armcpu_spi_mask(irqIntid, true);
    return kIOReturnSuccess;
  }

  void free() override {
    if (irqLock) { IOSimpleLockFree(irqLock); irqLock = nullptr; }
    IOService::free();
  }
};
OSDefineMetaClassAndStructors(GaokunXhciNub, IOService)

// Minimal AppleUSBXHCI subclass for Qualcomm DWC3 host controllers
class GaokunXhci : public AppleUSBXHCI {
  OSDeclareDefaultStructors(GaokunXhci)
  unsigned ctrlIdx = 2;
public:
  void setCtrlIdx(unsigned idx) { ctrlIdx = idx; }
  // Keep controller in kPowerStateOn (3) while ports are idle
  uint32_t getDesiredPowerState() override { return 3; }
  // Optional Write-Combine & <4GiB DMA buffer allocation for non-coherent SC8280XP DWC3
  IOBufferMemoryDescriptor *createIOBuffer(IOOptionBits options, mach_vm_size_t capacity) override {
    if (g_usbUseWc) {
      options = (options & ~kIOMapCacheMask) | kIOMapWriteCombineCache;
    }
    if (g_usb32Bit) {
      size_t allocSz = (capacity + 4095u) & ~4095ull;
      IOOptionBits opts = options | kIODirectionInOut | kIOMemoryPhysicallyContiguous;
      IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
          kernel_task, opts, allocSz, 0xFFFFF000ULL);
      if (buf) {
        if (buf->prepare(kIODirectionInOut) != kIOReturnSuccess) {
          buf->release();
          return nullptr;
        }
        buf->setLength(capacity);
      }
      return buf;
    }
    return AppleUSBXHCI::createIOBuffer(options, capacity);
  }
  uint32_t readRegister32(void *base, uint32_t offset) override {
    volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
    uint32_t val = *at;
    __asm__ volatile("dsb ld" ::: "memory");
    return val;
  }
  void writeRegister32(void *base, uint32_t offset, uint32_t value) override {
    volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
    uintptr_t bva = reinterpret_cast<uintptr_t>(base);
    uint32_t pageOff = (uint32_t)(reinterpret_cast<uintptr_t>(at) & 0xfffu);
    uint32_t preP0 = 0;
    // Capture exact Doorbell base VA on the first Command Ring Doorbell write (DB[0] = 0 on page-aligned base).
    // Works regardless of whether XNU mapped xhciVa on a 4K or 16K virtual boundary!
    if (ctrlIdx < 3u && g_ctrl[ctrlIdx].dbBaseVa == 0 && (bva & 0xfffu) == 0u && offset == 0u && value == 0u) {
      g_ctrl[ctrlIdx].dbBaseVa = bva;
    }
    // Before ringing any Device Slot Doorbell (DB[1..63]), ensure any U3-suspended USB2 port is cleanly
    // resumed to U0 WITHOUT touching RW1CS PED (bit 1)!
    if (ctrlIdx < 3u && g_ctrl[ctrlIdx].peekMap.va &&
        ((g_ctrl[ctrlIdx].dbBaseVa != 0 && bva == g_ctrl[ctrlIdx].dbBaseVa) ||
         (g_ctrl[ctrlIdx].dbBaseVa == 0 && (bva & 0xfffu) == 0u && offset <= 0x1cu)) &&
        offset >= 4u && offset <= 0xfcu && (offset & 3u) == 0u && value != 0u) {
      CtrlState &st = g_ctrl[ctrlIdx];
      uint32_t maxP = (st.hcsparams1 >> 24) & 0xffu;
      if (maxP > 6u) maxP = 6u;
      for (uint32_t p = 0; p < maxP; ++p) {
        uint32_t pOff = st.capLen + 0x400u + 0x10u * p;
        uint32_t ps = rd32(st.peekMap.va, pOff);
        if (p == 0) preP0 = ps;
        // CCS=1, PED=1, PLS==3 (U3 suspended) on USB 2.0/1.x ports (Speed 1..3) -> host-initiated resume
        // Preserve ONLY PP(9), PIC(15:14), WCE/WDE/WOE(27:25) = 0x0e00c200; write 0 to PED(1)/PR(4)/RW1C(23:17)!
        uint32_t pSpd = (ps >> 10) & 0xfu;
        if (pSpd >= 1u && pSpd <= 3u && (ps & 0x1e3u) == 0x63u) {
          volatile uint32_t *psc = st.peekMap.va + (pOff >> 2);
          uint32_t keep = ps & 0x0e00c200u;
          *psc = keep | (1u << 16) | (15u << 5); // LWS=1, PLS=15 (Resume)
          barrier();
          IODelay(20000);
          *psc = keep | (1u << 16) | (0u << 5);  // LWS=1, PLS=0 (U0)
          barrier();
          IODelay(2000);
          if (p == 0) preP0 = rd32(st.peekMap.va, pOff);
        }
      }
    }
    *at = value;
    barrier();
    if (ctrlIdx == 0u && ((pageOff == (g_ctrl[0].dbOff + 4u)) || (g_ctrl[0].dbBaseVa && bva == g_ctrl[0].dbBaseVa && offset == 4u))) {
      uint32_t idx = __atomic_fetch_add(&g_mpDb1Count, 1u, __ATOMIC_RELAXED);
      g_mpDb1Log[idx % 24u] = (uint8_t)(value & 0xffu);
    }
    if (ctrlIdx == 2u && pageOff == 0x004u && value == 1u) {
      uint32_t idx = __atomic_fetch_add(&g_wrLogCount, 1u, __ATOMIC_RELAXED);
      if (idx < 24u) {
        g_wrLog[idx].off = pageOff;
        g_wrLog[idx].val = value;
        g_wrLog[idx].post = preP0;
      }
    }
  }
  // Synopsys DWC3 write-64-hi-lo-quirk (confirmed in gaokun3/kernel dwc3/host.c & UniXNU QcomDwc3.cpp):
  // HIGH 32 bits FIRST, LOW 32 bits SECOND!
  uint64_t readRegister64(void *base, uint32_t offset) override {
    volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
    const uint64_t lo = at[0];
    __asm__ volatile("dsb ld" ::: "memory");
    const uint64_t hi = at[1];
    __asm__ volatile("dsb ld" ::: "memory");
    return lo | (hi << 32);
  }
  void writeRegister64(void *base, uint32_t offset, uint64_t value) override {
    volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
    at[1] = (uint32_t)(value >> 32);
    barrier();
    at[0] = (uint32_t)value;
    barrier();
  }
};
OSDefineMetaClassAndStructors(GaokunXhci, AppleUSBXHCI)

class GaokunXhciNub;

namespace {

// SC8280XP DWC3 only routes xHCI Interrupter 0 (IM0) to the single GIC SPI (133/803/810), while
// AppleUSBXHCI routes all Transfer Events to Interrupter 1 (IM1) and Periodic/Isoch to Interrupter 2 (IM2).
// Watch IM1/IM2/IM3 every 2 ms and immediately kick the nub's synchronized interrupt dispatcher whenever
// IM1.IP, IM2.IP, or IM3.IP is pending. When g_usbProbe != 0, also trace failed EV0/EV1/EV2 TRBs in real time!
static void scanEventRingErrors(unsigned ctrlIdx) {
  CtrlState &st = g_ctrl[ctrlIdx];
  if (!st.peekMap.va) return;
  auto validPa = [](uint64_t pa) -> bool {
    return pa >= 0x80000000ULL && pa < 0x800000000ULL && (pa & 0xfULL) == 0;
  };
  volatile uint32_t *v = st.peekMap.va;
  uint32_t ro = st.rtsOff, cl = st.capLen;
  if (ro + 0x80 > 0xD000 || cl + 0x38 > 0xD000) return;
  uint64_t dcba = (uint64_t)rd32(v, cl + 0x30) | ((uint64_t)rd32(v, cl + 0x34) << 32);
  const uint64_t *dc = validPa(dcba) ? reinterpret_cast<const uint64_t *>(phystokv(dcba)) : nullptr;
  unsigned stride = (st.hcc1 & 4u) ? 16u : 8u;

  for (unsigned ring = 0; ring < 3u; ++ring) {
    uint64_t erstba = (uint64_t)rd32(v, ro + 0x30u + 0x20u * ring) |
                      ((uint64_t)rd32(v, ro + 0x34u + 0x20u * ring) << 32);
    uint64_t erdp = ((uint64_t)rd32(v, ro + 0x38u + 0x20u * ring) |
                     ((uint64_t)rd32(v, ro + 0x3cu + 0x20u * ring) << 32)) & ~0xfULL;
    if (!validPa(erstba) || !validPa(erdp)) continue;
    const uint64_t *erst = reinterpret_cast<const uint64_t *>(phystokv(erstba));
    uint64_t evBase = erst[0];
    uint32_t evSz = (uint32_t)(erst[1] & 0xffffu);
    if (!validPa(evBase) || evSz < 16u || evSz > 4096u) continue;
    if (erdp < evBase || erdp >= evBase + (uint64_t)evSz * 16ULL) continue;
    uint32_t curIdx = (uint32_t)((erdp - evBase) >> 4);
    uint32_t prev = st.lastErIdx[ring];
    if (curIdx == prev) continue;
    const uint32_t *ev = reinterpret_cast<const uint32_t *>(phystokv(evBase));
    uint32_t steps = 0;
    while (prev != curIdx && steps < 128u) {
      uint64_t trbPtr = (uint64_t)ev[prev * 4 + 0] | ((uint64_t)ev[prev * 4 + 1] << 32);
      uint32_t stw = ev[prev * 4 + 2];
      uint32_t cw = ev[prev * 4 + 3];
      uint32_t ty = (cw >> 10) & 0x3fu;
      uint32_t cc = (stw >> 24) & 0xffu;
      uint32_t rem = stw & 0xffffffu;
      uint32_t sl = (cw >> 24) & 0xffu;
      uint32_t ep = (cw >> 16) & 0x1fu;
      // Record every failed Command (ty==33 && cc!=1) or Transfer Event (ty==32 && cc!=1 && cc!=13),
      // PLUS every AddressDevice/EnableSlot command on slots >= 5 (so we see Slot 5 TT/Speed context!)
      bool isFail = (ty == 33u && cc != 1u) || (ty == 32u && cc != 1u && cc != 13u);
      bool isNewSlot = (ty == 33u && sl >= 5u && validPa(trbPtr));
      uint32_t t0 = 0, t1 = 0, t2 = 0, t3 = 0;
      uint64_t d0 = 0;
      if (validPa(trbPtr)) {
        const uint32_t *t = reinterpret_cast<const uint32_t *>(phystokv(trbPtr));
        t0 = t[0]; t1 = t[1]; t2 = t[2]; t3 = t[3];
        if (ty == 32u) {
          // Record the FIRST 24 chronological EP0 SETUP packets on usb2-mp SLOT1 (deduplicated by setup TRB PA)
          if (ctrlIdx == 0u && sl == 1u && ep == 1u && g_mpEp0Count < 24u) {
            for (uint64_t back = 16ULL; back <= 32ULL; back += 16ULL) {
              if (trbPtr < back || !validPa(trbPtr - back)) continue;
              const uint32_t *stTrb = reinterpret_cast<const uint32_t *>(phystokv(trbPtr - back));
              if (((stTrb[3] >> 10) & 0x3fu) == 2u) {
                uint64_t spa = trbPtr - back;
                uint32_t curCnt = g_mpEp0Count;
                bool dup = false;
                for (uint32_t j = 0; j < curCnt; ++j) {
                  if (g_mpEp0Log[j].setupPa == spa) { dup = true; break; }
                }
                if (!dup && curCnt < 24u) {
                  g_mpEp0Log[curCnt].setupPa = spa;
                  g_mpEp0Log[curCnt].w0 = stTrb[0];
                  g_mpEp0Log[curCnt].w1 = stTrb[1];
                  g_mpEp0Log[curCnt].cc = (uint8_t)cc;
                  __asm__ volatile("dmb ish" ::: "memory");
                  g_mpEp0Count = curCnt + 1u;
                }
                break;
              }
            }
          }
          uint64_t bufPa = (uint64_t)t0 | ((uint64_t)t1 << 32);
          if (validPa(bufPa)) {
            const uint8_t *bp = reinterpret_cast<const uint8_t *>(phystokv(bufPa));
            d0 = *reinterpret_cast<const uint64_t *>(bp);
            // Capture FULL 16-byte DMA payload of every usb2-mp EP1 IN (d3) or EP3 IN (d7) completion!
            if (ctrlIdx == 0u && sl == 1u && (ep == 3u || ep == 7u)) {
              uint32_t idx = __atomic_fetch_add(&g_mpInCount, 1u, __ATOMIC_RELAXED) % 8u;
              MpInRec &mr = g_mpInLog[idx];
              mr.ep = (uint8_t)ep;
              mr.cc = (uint8_t)cc;
              mr.len = (uint16_t)(t2 & 0x1ffffu);
              mr.rem = rem;
              mr.trbPa = trbPtr;
              for (unsigned b = 0; b < 16u; ++b) mr.data[b] = bp[b];
            }
          }
        }
      }
      uint32_t cmdTy = (t3 >> 10) & 0x3fu;
      if (isFail || (isNewSlot && (cmdTy == 11u || cmdTy == 12u))) {
        XhciErrRec &rec = st.errRing[st.errTotal % 6u];
        rec.ring = (uint8_t)ring;
        rec.ty = (uint8_t)ty;
        rec.cc = (uint8_t)cc;
        rec.sl = (uint8_t)sl;
        rec.ep = (uint8_t)(ty == 33u ? cmdTy : ep);
        rec.rem = rem;
        rec.t0 = t0;
        rec.t3 = t3;
        rec.d0 = d0;
        rec.sw0 = rec.sw1 = rec.sw2 = rec.sw3 = rec.ew0 = rec.ew1 = 0;
        if (dc && sl >= 1u && sl <= 32u && validPa(dc[sl])) {
          const uint32_t *ctx = reinterpret_cast<const uint32_t *>(phystokv(dc[sl]));
          rec.sw0 = ctx[0]; rec.sw1 = ctx[1]; rec.sw2 = ctx[2]; rec.sw3 = ctx[3];
          const uint32_t *epc = ctx + ((ty == 32u && ep) ? ep : 1u) * stride;
          rec.ew0 = epc[0]; rec.ew1 = epc[1];
        }
        // For failed AddressDevice (cmdTy==11), Output Context is still 0; decode the Input Context instead!
        if (ty == 33u && cmdTy == 11u && rec.sw0 == 0u && rec.sw1 == 0u) {
          uint64_t icPa = (uint64_t)t0 | ((uint64_t)t1 << 32);
          if (validPa(icPa)) {
            const uint32_t *ic = reinterpret_cast<const uint32_t *>(phystokv(icPa));
            rec.d0 = (uint64_t)ic[0] | ((uint64_t)ic[1] << 32); // DropFlags | AddFlags<<32
            const uint32_t *sc = ic + stride;
            const uint32_t *ec = ic + 2u * stride;
            rec.sw0 = sc[0]; rec.sw1 = sc[1]; rec.sw2 = sc[2]; rec.sw3 = sc[3];
            rec.ew0 = ec[0]; rec.ew1 = ec[1];
          }
        }
        ++st.errTotal;
      }
      prev = (prev + 1u) % evSz;
      ++steps;
    }
    st.lastErIdx[ring] = curIdx;
  }
}

static void stripDriverKitHidPersonalities() {
  if (!gIOCatalogue) return;
  static const char *kDkKeys[][2] = {
      {"IOUserClass", "AppleUserUSBHostHIDDevice"},
      {"IOUserClass", "IOUserHIDEventDriver"},
      {"IOUserClass", "AppleUserHIDEventDriver"},
      {"IOUserServerName", "com.apple.driverkit.AppleUserHIDDrivers"},
      {"CFBundleIdentifier", "com.apple.driverkit.AppleUserHIDDrivers"},
      {"CFBundleIdentifierKernel", "com.apple.driverkit.AppleUserHIDDrivers"},
      {"IOClass", "AppleUserUSBHostHIDDevice"},
      {"IOClass", "IOUserHIDEventDriver"},
  };
  for (unsigned k = 0; k < sizeof(kDkKeys) / sizeof(kDkKeys[0]); ++k) {
    OSDictionary *m = OSDictionary::withCapacity(1);
    OSString *v = OSString::withCString(kDkKeys[k][1]);
    if (m && v) {
      m->setObject(kDkKeys[k][0], v);
      gIOCatalogue->removeDrivers(m, false);
    }
    OSSafeReleaseNULL(v);
    OSSafeReleaseNULL(m);
  }
}

// Minimal SC8280XP RPMh cmd-db (0x80860000) + apps_rsc drv-2 (0x18220000) Active-Only VRM regulator enabler.
// Used to power vreg_l8c (PM8350C LDO8, 1.8V) & vreg_l2d (PM8350D LDO2, 3.072V) exclusively powering usb_2_hsphy2/3!
static uint32_t cmdDbLookupAddr(const char *resName) {
  Region db = {};
  if (!mapRegion(db, 0x80860000ULL, 0x20000)) return 0;
  const uint8_t *base = reinterpret_cast<const uint8_t *>(const_cast<const uint32_t *>(db.va));
  // Verify cmd_db magic {0xdb, 0x30, 0x03, 0x0c} at offset 4
  uint32_t magic = rd32(db.va, 4);
  uint32_t found = 0;
  if (magic == 0x0c0330dbu) {
    char query[8] = {};
    for (unsigned i = 0; i < 8 && resName[i]; ++i) query[i] = resName[i];
    const uint8_t *dataBase = base + 0x90; // 4(ver)+4(magic)+8*16(rsc_hdr)+4(csum)+4(rsvd) = 0x90
    for (unsigned s = 0; s < 8; ++s) {
      uint32_t hOff = 8u + s * 16u;
      uint32_t w0 = rd32(db.va, hOff);
      uint32_t w1 = rd32(db.va, hOff + 4u);
      uint16_t slvId = (uint16_t)(w0 & 0xffffu);
      uint16_t hdrOff = (uint16_t)(w0 >> 16);
      uint16_t cnt = (uint16_t)(w1 >> 16);
      if (!slvId) break;
      for (unsigned j = 0; j < cnt && j < 512u; ++j) {
        const uint8_t *ent = dataBase + hdrOff + j * 24u;
        bool eq = true;
        for (unsigned k = 0; k < 8; ++k) {
          if (ent[k] != (uint8_t)query[k]) { eq = false; break; }
        }
        if (eq) {
          found = (uint32_t)ent[16] | ((uint32_t)ent[17] << 8) |
                  ((uint32_t)ent[18] << 16) | ((uint32_t)ent[19] << 24);
          break;
        }
      }
      if (found) break;
    }
  }
  db.map->release();
  return found;
}

static int rpmhVrmEnableRail(uint32_t vrmAddr, uint32_t mv, uint32_t mode, uint32_t &outVer, uint32_t outDiag[3]) {
  if (!vrmAddr) return -1;
  Region rsc = {};
  if (!mapRegion(rsc, 0x18220000ULL, 0x10000)) return -2; // apps_rsc drv-2
  uint32_t rscId = rd32(rsc.va, 0x00);
  uint32_t major = (rscId >> 16) & 0xffu;
  uint32_t minor = (rscId >> 8) & 0xffu;
  outVer = (major << 8) | minor;

  // Register offsets from Linux rpmh-rsc.c (ver 2.7 vs ver 3.0)
  const uint32_t tcsBase  = 0xd00u; // Active TCS 0
  const uint32_t cmdOff   = (major >= 3u) ? 24u   : 20u;
  const uint32_t waitOff  = (major >= 3u) ? 0x20u : 0x10u;
  const uint32_t ctrlOff  = (major >= 3u) ? 0x24u : 0x14u;
  const uint32_t enOff    = (major >= 3u) ? 0x2cu : 0x1cu;
  const uint32_t msgOff   = (major >= 3u) ? 0x34u : 0x30u;
  const uint32_t addrOff  = (major >= 3u) ? 0x38u : 0x34u;
  const uint32_t dataOff  = (major >= 3u) ? 0x3cu : 0x38u;
  const uint32_t cstsOff  = (major >= 3u) ? 0x40u : 0x3cu;

  auto wrSync = [&](uint32_t off, uint32_t val) {
    rsc.va[(tcsBase + off) >> 2] = val;
    barrier();
    for (unsigned t = 0; t < 2000u; ++t) {
      if (rd32(rsc.va, tcsBase + off) == val) return;
      IODelay(1);
    }
  };

  // Enable TCS 0 IRQ reporting (exact Linux rpmh_rsc_probe line 1145)
  uint32_t irqEn = rd32(rsc.va, tcsBase + 0x00u);
  rsc.va[(tcsBase + 0x00u) >> 2] = irqEn | 1u;
  barrier();

  // Clear previous AMC trigger/enable on TCS 0
  uint32_t ctrl = rd32(rsc.va, tcsBase + ctrlOff);
  ctrl &= ~(1u << 24);
  wrSync(ctrlOff, ctrl);
  ctrl &= ~(1u << 16);
  wrSync(ctrlOff, ctrl);
  wrSync(enOff, 0u);
  rsc.va[(tcsBase + 0x08u) >> 2] = 1u; // IRQ_CLEAR bit 0
  barrier();

  // Program 3 VRM Active-Only write commands: Voltage (mV), Mode (HPM=7), Enable (1)
  const uint32_t addrs[3] = {vrmAddr + 0x0u, vrmAddr + 0x8u, vrmAddr + 0x4u};
  const uint32_t datas[3] = {mv, mode, 1u};
  const uint32_t msgid = 8u | (1u << 8) | (1u << 16); // LEN=8 | RESP_REQ | WRITE
  for (unsigned j = 0; j < 3u; ++j) {
    rsc.va[(tcsBase + msgOff  + cmdOff * j) >> 2] = msgid;
    rsc.va[(tcsBase + addrOff + cmdOff * j) >> 2] = addrs[j];
    rsc.va[(tcsBase + dataOff + cmdOff * j) >> 2] = datas[j];
  }
  rsc.va[(tcsBase + waitOff) >> 2] = 0x7u;
  rsc.va[(tcsBase + enOff) >> 2] = 0x7u;
  barrier();

  // Trigger TCS 0 AMC transfer
  wrSync(ctrlOff, (1u << 16));
  rsc.va[(tcsBase + ctrlOff) >> 2] = (1u << 16) | (1u << 24);
  barrier();

  // Wait for TRUE hardware completion: IRQ_STATUS bit 0 OR all 3 CMD_STATUS.COMPL (bit 16)
  int rc = -3;
  uint32_t is = 0, cs0 = 0, cs2 = 0;
  for (unsigned t = 0; t < 10000u; ++t) {
    is  = rd32(rsc.va, tcsBase + 0x04u);
    cs0 = rd32(rsc.va, tcsBase + cstsOff);
    cs2 = rd32(rsc.va, tcsBase + cstsOff + cmdOff * 2u);
    if ((is & 1u) || ((cs0 & (1u << 16)) && (cs2 & (1u << 16)))) { rc = 0; break; }
    IODelay(2);
  }
  outDiag[0] = is;
  outDiag[1] = cs0;
  outDiag[2] = cs2;

  // Cleanly untrigger TCS 0 and clear status
  ctrl = rd32(rsc.va, tcsBase + ctrlOff);
  ctrl &= ~(1u << 24);
  wrSync(ctrlOff, ctrl);
  ctrl &= ~(1u << 16);
  wrSync(ctrlOff, ctrl);
  wrSync(enOff, 0u);
  rsc.va[(tcsBase + 0x08u) >> 2] = 1u;
  barrier();

  rsc.map->release();
  return rc;
}

static void imWatcherThread(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-usb-im");
  auto getNowNs = []() -> uint64_t {
    uint64_t absNow = 0, nowNs = 0;
    clock_get_uptime(&absNow);
    absolutetime_to_nanoseconds(absNow, &nowNs);
    return nowNs;
  };
  const uint64_t startNs = getNowNs();
  uint64_t lastMpResumeNs = startNs;
  uint64_t lastScanNs = startNs;
  uint32_t stripMask = 0;
  uint32_t idlePolls = 0;
  uint32_t burstKicks = 0;
  for (;;) {
    bool kicked = false;
    const uint64_t nowNs = getNowNs();
    const uint64_t elapsedSec = (nowNs - startNs) / 1000000000ULL;
    // Periodically strip DriverKit HID Dext personalities in case userspace launchd/kextd injects them late
    static constexpr uint64_t kStripTimesSec[4] = {5ULL, 15ULL, 30ULL, 60ULL};
    for (unsigned s = 0; s < 4u; ++s) {
      if (!(stripMask & (1u << s)) && elapsedSec >= kStripTimesSec[s]) {
        stripMask |= (1u << s);
        stripDriverKitHidPersonalities();
      }
    }
    const bool doMpResume = (nowNs - lastMpResumeNs) >= 250000000ULL;
    if (doMpResume) lastMpResumeNs = nowNs;
    const bool doErrScan = g_usbProbe && ((nowNs - lastScanNs) >= 16000000ULL);
    if (doErrScan) lastScanNs = nowNs;

    for (unsigned i = 0; i < 3; ++i) {
      CtrlState &st = g_ctrl[i];
      if (!st.started || !st.nub || !st.peekMap.va) continue;
      uint32_t ro = st.rtsOff;
      if (ro + 0xA0 > 0xD000) continue;
      uint32_t im0 = rd32(st.peekMap.va, ro + 0x20);
      uint32_t im1 = rd32(st.peekMap.va, ro + 0x40);
      uint32_t im2 = rd32(st.peekMap.va, ro + 0x60);
      uint32_t im3 = rd32(st.peekMap.va, ro + 0x80);
      if ((i == 0u && ((im0 & 3u) == 3u)) || ((im1 & 3u) == 3u) || ((im2 & 3u) == 3u) || ((im3 & 3u) == 3u)) {
        st.nub->kickFromWatcher();
        kicked = true;
      }
      // Keep usb2-mp Port 2 (Huawei 12d1:10b8 keyboard cover) out of U3 idle suspend in GUI mode
      if (i == 0u && doMpResume && st.capLen + 0x430u <= 0xD000u) {
        uint32_t pOff = st.capLen + 0x420u;
        uint32_t ps = rd32(st.peekMap.va, pOff);
        if ((ps & 0x1e3u) == 0x63u) { // CCS=1, PED=1, PLS==3 (U3)
          volatile uint32_t *psc = st.peekMap.va + (pOff >> 2);
          uint32_t keep = ps & 0x0e00c200u;
          *psc = keep | (1u << 16) | (15u << 5); // Resume
          barrier();
          IOSleep(20);
          *psc = keep | (1u << 16) | (0u << 5);  // U0
          barrier();
          g_mpPortResumes = g_mpPortResumes + 1u;
        }
      }
      if (doErrScan) {
        scanEventRingErrors(i);
      }
    }
    if (kicked) {
      idlePolls = 0;
      ++burstKicks;
      if ((burstKicks & 127u) == 0u) {
        IOSleep(1);
      } else {
        IODelay(15);
      }
    } else if (idlePolls < 40u) {
      ++idlePolls;
      IODelay(15);
    } else {
      burstKicks = 0;
      IOSleep(2);
    }
  }
}

static void usbWorker(void *, wait_result_t) {
  unsigned usbRoot = 0;
  PE_parse_boot_argn("gaokun-usb-root", &usbRoot, sizeof(usbRoot));
  if (usbRoot == 0) {
    // Wait until root mount & GUI scanout are running (or 12s max for console-only mode)
    // so USB host bring-up never races with APFS root mount or IOSurface/GaokunFB.
    for (int i = 0; i < 24; ++i) {
      IOSleep(500);
      if (native_legacy_transfer_calls >= 1) {
        IOSleep(2000);
        break;
      }
    }
  }

  Region gcc = {};
  if (!mapRegion(gcc, kGccBase, kGccSize)) {
    printf("GaokunUSB: GCC map failed\n");
    thread_terminate(current_thread());
    return;
  }

  // Step 1: Safe hardware inspection of all 3 SC8280XP DWC3 controllers
  unsigned activeCount = 0;
  for (unsigned i = 0; i < 3; ++i) {
    const UsbCtrlCfg &c = kCtrls[i];
    CtrlState &st = g_ctrl[i];
    st.gdsc = rd32(gcc.va, c.gdscOff);
    st.mclk = rd32(gcc.va, c.masterClkOff);
    bool powered = (st.gdsc & 0x80000000u) != 0;
    bool clocked = (st.mclk & 0x80000000u) == 0;
    if (!powered || !clocked) {
      printf("GaokunUSB: %s OFF (gdsc=0x%x mclk=0x%x)\n", c.name, st.gdsc, st.mclk);
      continue;
    }
    if (!mapRegion(st.xhciMap, c.coreBase, 0xD000)) {
      printf("GaokunUSB: %s MMIO map failed\n", c.name);
      continue;
    }
    st.active = true;
    ++activeCount;
    uint32_t cap = rd32(st.xhciMap.va, 0x0);
    st.hcsparams1 = rd32(st.xhciMap.va, 0x4);
    uint32_t hccparams1 = rd32(st.xhciMap.va, 0x10);
    uint32_t dboff = rd32(st.xhciMap.va, 0x14) & ~0x3u;
    uint32_t rtsoff = rd32(st.xhciMap.va, 0x18) & ~0x1fu;
    st.gsnpsid = rd32(st.xhciMap.va, 0xC120);
    st.gctl = rd32(st.xhciMap.va, 0xC110);
    uint32_t capLen = cap & 0xffu;
    uint32_t usbcmd = rd32(st.xhciMap.va, capLen + 0x00u);
    uint32_t usbsts = rd32(st.xhciMap.va, capLen + 0x04u);
    uint64_t crcr = (uint64_t)rd32(st.xhciMap.va, capLen + 0x18u) |
                    ((uint64_t)rd32(st.xhciMap.va, capLen + 0x1cu) << 32);
    uint64_t dcbaap = (uint64_t)rd32(st.xhciMap.va, capLen + 0x30u) |
                      ((uint64_t)rd32(st.xhciMap.va, capLen + 0x34u) << 32);
    uint32_t iman0 = rd32(st.xhciMap.va, rtsoff + 0x20u);
    uint64_t erstba0 = (uint64_t)rd32(st.xhciMap.va, rtsoff + 0x30u) |
                       ((uint64_t)rd32(st.xhciMap.va, rtsoff + 0x34u) << 32);
    uint32_t maxPorts = (st.hcsparams1 >> 24) & 0xffu;
    if (maxPorts > 16) maxPorts = 16;
    uint32_t pmask = 0;
    for (uint32_t p = 0; p < maxPorts; ++p) {
      uint32_t portsc = rd32(st.xhciMap.va, capLen + 0x400u + 0x10u * p);
      if (portsc & 1u) pmask |= (1u << p);
    }
    st.portMask = pmask;
    st.capLen = capLen;
    st.rtsOff = rtsoff;
    st.dbOff = dboff;
    st.hcc1 = hccparams1;
    st.uefiCmd = usbcmd;
    st.uefiSts = usbsts;
    st.uefiDcbaap = dcbaap;
    Region qsc = {};
    if (mapRegion(qsc, c.coreBase + 0xF8800ULL, 0x400)) {
      st.qscGen = rd32(qsc.va, 0x08);
      st.qscHs = rd32(qsc.va, 0x10);
      st.qscSs = rd32(qsc.va, 0x30);
      qsc.map->release();
    }
    printf("GaokunUSB: %s ACTIVE id=0x%x gctl=0x%x ports=%u conn=0x%x cmd=0x%x sts=0x%x\n",
           c.name, st.gsnpsid, st.gctl, maxPorts, pmask, usbcmd, usbsts);
    printf("GaokunUSB: %s UEFI dcbaap=0x%llx crcr=0x%llx erstba=0x%llx iman=0x%x hcc1=0x%x db=0x%x rts=0x%x\n",
           c.name, dcbaap, crcr, erstba0, iman0, hccparams1, dboff, rtsoff);
  }
  if (gcc.map) gcc.map->release();

  unsigned smmuRo = 0;
  PE_parse_boot_argn("gaokun-usb-smmu-ro", &smmuRo, sizeof(smmuRo));
  if (smmuRo == 1) {
    probeSmmuInfo();
  }

  if (g_usbMode < 2 || activeCount == 0) {
    for (unsigned i = 0; i < 3; ++i) {
      if (g_ctrl[i].xhciMap.map) {
        g_ctrl[i].xhciMap.map->release();
        g_ctrl[i].xhciMap.map = nullptr;
        g_ctrl[i].xhciMap.va = nullptr;
      }
    }
    printf("GaokunUSB: probe-only done (mode=%d active=%u)\n", g_usbMode, activeCount);
    thread_terminate(current_thread());
    return;
  }

  // Step 2: Publish GaokunUSBReady to start AppleUSBHostResources, then load USB Host kexts
  (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOUSBHostFamily");
  IOService::publishResource("GaokunUSBReady");
  if (OSDictionary *rm = IOService::serviceMatching("AppleUSBHostResources")) {
    IOService *res = IOService::waitForMatchingService(rm, 10000000000ULL);
    g_usbResReady = (res != nullptr) ? 1 : 0;
    OSSafeReleaseNULL(res);
    rm->release();
  }
  g_xhciLoad = (int)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI");
  (void)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBHub");
  (void)OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBHostCompositeDevice");
  g_hidLoad = (int)OSKext::loadKextWithIdentifier(
      "com.apple.driver.usb.IOUSBHostHIDDevice", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  (void)OSKext::loadKextWithIdentifier(
      "com.apple.driver.usb.IOUSBHostHIDDeviceSafeBoot", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  OSReturn scsiArchLoad = OSKext::loadKextWithIdentifier(
      "com.apple.iokit.IOSCSIArchitectureModelFamily", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  OSReturn scsiBlockLoad = OSKext::loadKextWithIdentifier(
      "com.apple.iokit.IOSCSIBlockCommandsDevice", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  OSReturn usbMscLoad = OSKext::loadKextWithIdentifier(
      "com.apple.iokit.IOUSBMassStorageDriver", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  (void)OSKext::loadKextWithIdentifier(
      "com.apple.driver.AppleUSBMassStorageInterfaceNub", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  // IONetworkingFamily (pulled in by usb.cdc.ecm) is intentionally excluded because GaokunWifiNet
  // provides IONetworkStack/IONetworkInterface/IO80211Interface for 21H461 Wi-Fi.
  // 21H461 IOUSBHostHIDDevice's stock personalities carry IOMatchDefer=true and only match Boot Keyboard (1/1),
  // while rootfs DriverKit Dext (com.apple.driverkit.AppleUserHIDDrivers) steals HID interfaces with a higher
  // IOProbeScore and then hangs forever because driverkitd is inactive in lite=1 mode!
  // Strip DriverKit HID Dext personalities and register high-priority (1,000,000) in-kernel personalities for
  // ALL USB HID interfaces (generic + Boot Keyboard + Boot Mouse) and IOHIDEventDriver!
  if (gIOCatalogue) {
    stripDriverKitHidPersonalities();
    OSArray *arr = OSArray::withCapacity(4);
    OSString *beh = OSString::withCString("");
    auto addUsbHidPers = [&](bool hasSub, uint32_t subCls, uint32_t proto) {
      OSDictionary *p = OSDictionary::withCapacity(9);
      OSString *prov = OSString::withCString("IOUSBHostInterface");
      OSString *cls = OSString::withCString("IOUSBHostHIDDevice");
      OSString *bid = OSString::withCString("com.apple.driver.usb.IOUSBHostHIDDevice");
      OSNumber *icls = OSNumber::withNumber(3ULL, 32);
      OSNumber *score = OSNumber::withNumber(1000000ULL, 32);
      if (arr && p && prov && cls && bid && beh && icls && score) {
        p->setObject("IOProviderClass", prov);
        p->setObject("IOClass", cls);
        p->setObject("CFBundleIdentifier", bid);
        p->setObject("HIDDefaultBehavior", beh);
        p->setObject("bInterfaceClass", icls);
        if (hasSub) {
          OSNumber *sc = OSNumber::withNumber(subCls, 32);
          OSNumber *pr = OSNumber::withNumber(proto, 32);
          if (sc) p->setObject("bInterfaceSubClass", sc);
          if (pr) p->setObject("bInterfaceProtocol", pr);
          OSSafeReleaseNULL(pr);
          OSSafeReleaseNULL(sc);
        }
        p->setObject("IOProbeScore", score);
        arr->setObject(p);
      }
      OSSafeReleaseNULL(score);
      OSSafeReleaseNULL(icls);
      OSSafeReleaseNULL(bid);
      OSSafeReleaseNULL(cls);
      OSSafeReleaseNULL(prov);
      OSSafeReleaseNULL(p);
    };
    addUsbHidPers(false, 0, 0); // Generic USB HID (bInterfaceClass=3)
    addUsbHidPers(true, 1, 1);  // USB Boot Keyboard (3/1/1)
    addUsbHidPers(true, 1, 2);  // USB Boot Mouse (3/1/2)

    // 2) IOHIDInterface (Keyboard / Mouse / Consumer) -> IOHIDEventDriver (no IOMatchDefer)
    OSDictionary *ep = OSDictionary::withCapacity(6);
    OSString *eprov = OSString::withCString("IOHIDInterface");
    OSString *ecls = OSString::withCString("IOHIDEventDriver");
    OSString *ebid = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSNumber *escore = OSNumber::withNumber(1000000ULL, 32);
    OSArray *pairs = OSArray::withCapacity(6);
    static const uint32_t kPairs[6][2] = {{0x1, 0x6}, {0x1, 0x7}, {0x1, 0x2}, {0x1, 0x1}, {0xc, 0x1}, {0xd, 0x5}};
    if (pairs) {
      for (unsigned k = 0; k < 6; ++k) {
        OSDictionary *d = OSDictionary::withCapacity(2);
        OSNumber *pg = OSNumber::withNumber(kPairs[k][0], 32);
        OSNumber *us = OSNumber::withNumber(kPairs[k][1], 32);
        if (d && pg && us) {
          d->setObject("DeviceUsagePage", pg);
          d->setObject("DeviceUsage", us);
          pairs->setObject(d);
        }
        OSSafeReleaseNULL(us);
        OSSafeReleaseNULL(pg);
        OSSafeReleaseNULL(d);
      }
    }
    if (arr && ep && eprov && ecls && ebid && beh && escore && pairs) {
      ep->setObject("IOProviderClass", eprov);
      ep->setObject("IOClass", ecls);
      ep->setObject("CFBundleIdentifier", ebid);
      ep->setObject("HIDDefaultBehavior", beh);
      ep->setObject("DeviceUsagePairs", pairs);
      ep->setObject("IOProbeScore", escore);
      arr->setObject(ep);
    }
    OSSafeReleaseNULL(pairs);
    OSSafeReleaseNULL(escore);
    OSSafeReleaseNULL(ebid);
    OSSafeReleaseNULL(ecls);
    OSSafeReleaseNULL(eprov);
    OSSafeReleaseNULL(ep);
    OSSafeReleaseNULL(beh);
    if (arr && arr->getCount() > 0) {
      gIOCatalogue->addDrivers(arr, true);
    }
    OSSafeReleaseNULL(arr);
  }
  printf("GaokunUSB: kexts loaded res=%d xhci=0x%x usbhid=0x%x scsi=(0x%x,0x%x) msc=0x%x\n",
         g_usbResReady, g_xhciLoad, g_hidLoad, scsiArchLoad, scsiBlockLoad, usbMscLoad);
  if (g_xhciLoad != kOSReturnSuccess && g_xhciLoad != kOSKextReturnStartStopError) {
    thread_terminate(current_thread());
    return;
  }

  // Step 3: Late-register GaokunXhciNub & GaokunXhci metaclasses
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) {
    printf("GaokunUSB: preModLoad failed\n");
    thread_terminate(current_thread());
    return;
  }
  gaokun_usb_static_init();
  int postErr = OSMetaClass::postModLoad(handle);
  if (postErr) {
    printf("GaokunUSB: postModLoad failed (%d)\n", postErr);
    thread_terminate(current_thread());
    return;
  }
  printf("GaokunUSB: metaclasses registered\n");
  IOSleep(150);

  unsigned trySmmu = 0;
  PE_parse_boot_argn("gaokun-usb-smmu", &trySmmu, sizeof(trySmmu));
  unsigned ctrlMask = 7;
  PE_parse_boot_argn("gaokun-usb-mask", &ctrlMask, sizeof(ctrlMask));
  unsigned useWc = 0;
  PE_parse_boot_argn("gaokun-usb-wc", &useWc, sizeof(useWc));
  g_usbUseWc = (int)useWc;
  unsigned use32 = 0;
  PE_parse_boot_argn("gaokun-usb-32bit", &use32, sizeof(use32));
  g_usb32Bit = (int)use32;
  printf("GaokunUSB: config mask=0x%x wc=%d bit32=%d smmu=%u\n", ctrlMask, g_usbUseWc, g_usb32Bit, trySmmu);

  // Launch IM1/IM2 watcher BEFORE controller bring-up so IM1 completions work from the very first enumeration
  if (ctrlMask & 7u) {
    thread_t wth = nullptr;
    if (kernel_thread_start(imWatcherThread, nullptr, &wth) == KERN_SUCCESS) {
      thread_deallocate(wth);
    }
  }

  // Step 4: Bring up AppleUSBXHCI on selected UEFI-active host controllers
  for (unsigned i = 0; i < 3; ++i) {
    const UsbCtrlCfg &c = kCtrls[i];
    CtrlState &st = g_ctrl[i];
    if (!st.active) continue;
    if (!(ctrlMask & (1u << i))) {
      if (st.xhciMap.map) {
        st.xhciMap.map->release();
        st.xhciMap.map = nullptr;
        st.xhciMap.va = nullptr;
      }
      continue;
    }

    // On SC8280XP WoA, EL2 Qualcomm Hypervisor XPU-protects apps_smmu (0x15000000)
    // and already leaves UEFI USB controllers DMA-accessible; touching 0x15000000
    // triggers an immediate EL2 hardware reset! Only touch SMMU if explicitly requested.
    if (trySmmu == 1) {
      st.smmuResult = mapSmmuSid(c.smmuSid);
    } else {
      st.smmuResult = 3; // UEFI/EL2 passthrough
    }

    // Ensure DWC3 host mode (PRTCAPDIR=1) without disturbing UEFI-configured SC8280XP QUSB2/QMP PHYs
    volatile uint32_t *gctl = st.xhciMap.va + (0xC110 / 4);
    uint32_t g = *gctl;
    if (((g >> 12) & 3u) != 1u) {
      *gctl = (g & ~(3u << 12)) | (1u << 12);
      barrier();
    }
    // Enable DWC3_GUCTL1_RESUME_OPMODE_HS_HOST (bit 10) for clean U3/L2 host resume (dwc3-core.c)
    volatile uint32_t *guctl1 = st.xhciMap.va + (0xC11C / 4);
    uint32_t gu1 = *guctl1;
    if ((gu1 & (1u << 10)) == 0u) {
      *guctl1 = gu1 | (1u << 10);
      barrier();
    }
    // For usb2-mp (0x0A400000, Huawei magnetic keyboard cover 12d1:10b8):
    // UEFI leaves all 4 SNPS 5nm HS PHYs (0x088E7000..0x088EA000) in analog power-down (SIDDQ=1, cm0=0x0c),
    // GUSB2PHYCFG[0..3] with SUSPHY/ENBLSLPM set, and QSCRATCH UTMI_OTG_VBUS_VALID=0!
    // Wake all 4 HS PHYs using the exact Linux phy-qcom-snps-femto-v2.c + dwc3-qcom.c sequence!
    if (i == 0u) {
      // 1) Enable usb_2_hsphy0..3 supplies per Linux sc8280xp-huawei-gaokun3.dts:
      // hsphy2/3: vreg_l10d (0.912V vdda-pll), vreg_l8c (1.8V vdda18), vreg_l2d (3.072V vdda33)
      // hsphy0/1: vreg_l1b (0.912V), vreg_l8d (0.912V), vreg_l1c (1.8V), vreg_l7d (3.072V)
      st.rpmhL10dAddr = cmdDbLookupAddr("ldod10");
      st.rpmhL8cAddr = cmdDbLookupAddr("ldoc8");
      st.rpmhL2dAddr = cmdDbLookupAddr("ldod2");
      if (st.rpmhL10dAddr) st.rpmhL10dRc = rpmhVrmEnableRail(st.rpmhL10dAddr, 912u,  7u, st.rpmhVer, st.rpmhDiag[0]);
      if (st.rpmhL8cAddr)  st.rpmhL8cRc  = rpmhVrmEnableRail(st.rpmhL8cAddr,  1800u, 7u, st.rpmhVer, st.rpmhDiag[1]);
      if (st.rpmhL2dAddr)  st.rpmhL2dRc  = rpmhVrmEnableRail(st.rpmhL2dAddr,  3072u, 7u, st.rpmhVer, st.rpmhDiag[2]);
      static const struct { const char *name; uint32_t mv; } kAuxRails[4] = {
          {"ldob1", 912u}, {"ldod8", 912u}, {"ldoc1", 1800u}, {"ldod7", 3072u},
      };
      for (unsigned r = 0; r < 4u; ++r) {
        uint32_t ra = cmdDbLookupAddr(kAuxRails[r].name);
        if (ra) { uint32_t tmp[3] = {}; (void)rpmhVrmEnableRail(ra, kAuxRails[r].mv, 7u, st.rpmhVer, tmp); }
      }
      printf("GaokunUSB: usb2-mp RPMh v%u.%u ldod10=0x%x(%d) ldoc8=0x%x(%d) ldod2=0x%x(%d)\n",
             st.rpmhVer >> 8, st.rpmhVer & 0xffu,
             st.rpmhL10dAddr, st.rpmhL10dRc, st.rpmhL8cAddr, st.rpmhL8cRc, st.rpmhL2dAddr, st.rpmhL2dRc);
      IOSleep(10);

      Region gccMp = {};
      bool hasGccMp = mapRegion(gccMp, kGccBase, kGccSize);
      if (hasGccMp) {
        // 2) Exact Linux dwc3-qcom.c dwc3_qcom_probe(): pulse GCC_USB30_MP_BCR (0xab000)
        gccMp.va[0xab000u >> 2] = rd32(gccMp.va, 0xab000u) | 1u;
        barrier();
        IODelay(200);
        gccMp.va[0xab000u >> 2] = rd32(gccMp.va, 0xab000u) & ~1u;
        barrier();
        IODelay(100);
        // Enable USB30_MP branch clocks + GCC_USB2_HS0..3_CLKREF_CLK (0x8c044..0x8c050) per Linux gcc-sc8280xp.c
        static const uint32_t kMpBranches[9] = {
            0xab010u, 0xab018u, 0xab01cu, 0xab084u, 0xab088u,
            0x8c044u, 0x8c048u, 0x8c04cu, 0x8c050u,
        };
        for (unsigned k = 0; k < 9u; ++k) {
          uint32_t v = rd32(gccMp.va, kMpBranches[k]);
          if ((v & 1u) == 0u) {
            gccMp.va[kMpBranches[k] >> 2] = v | 1u;
            barrier();
          }
          for (unsigned t = 0; t < 200u && (rd32(gccMp.va, kMpBranches[k]) & 0x80000000u); ++t) IODelay(5);
        }
        gccMp.va[0xab060u >> 2] = 2u; // gcc_usb3_mp_phy_pipe_0_clk_src -> P_BI_TCXO
        gccMp.va[0xab068u >> 2] = 2u; // gcc_usb3_mp_phy_pipe_1_clk_src -> P_BI_TCXO
        barrier();
        IODelay(50);
      }

      // 3) Exact UEFI UsbConfigDxe QSCRATCH UTMI fallback clock + Port 0..3 wake/IRQ enable
      Region qsc = {};
      if (mapRegion(qsc, c.coreBase + 0xF8800ULL, 0x400)) {
        qsc.va[0x08 >> 2] = rd32(qsc.va, 0x08) | (1u << 8); // PIPE_UTMI_CLK_DIS
        barrier();
        IODelay(200);
        qsc.va[0x08 >> 2] = rd32(qsc.va, 0x08) | (1u << 0) | (1u << 3); // PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW
        barrier();
        qsc.va[0x08 >> 2] = rd32(qsc.va, 0x08) & ~(1u << 9);
        barrier();
        IODelay(200);
        qsc.va[0x08 >> 2] = rd32(qsc.va, 0x08) & ~(1u << 8); // clear PIPE_UTMI_CLK_DIS
        barrier();
        qsc.va[0x08 >> 2] = rd32(qsc.va, 0x08) | (1u << 24); // SS PHY 1 PIPE_UTMI_CLK_SEL
        barrier();
        IODelay(50);
        // Exact live UEFI Port 0..3 QSCRATCH wake/IRQ enable (0x20 = 0xF000, P0..3 mask = 0x1028)
        static const uint32_t kPwrEv[4][3] = {
            {0x058u, 0x05cu, 0x024u}, {0x1dcu, 0x1e0u, 0x1f0u},
            {0x228u, 0x22cu, 0x230u}, {0x238u, 0x23cu, 0x240u},
        };
        for (unsigned p = 0; p < 4u; ++p) {
          qsc.va[kPwrEv[p][0] >> 2] = rd32(qsc.va, kPwrEv[p][0]);
          qsc.va[kPwrEv[p][1] >> 2] = rd32(qsc.va, kPwrEv[p][1]) | 0x1028u;
          qsc.va[kPwrEv[p][2] >> 2] = rd32(qsc.va, kPwrEv[p][2]);
          qsc.va[0x020u >> 2] = rd32(qsc.va, 0x020u) | (1u << (12u + p));
          barrier();
        }
        st.qscGen = rd32(qsc.va, 0x08);
        st.qscHs = rd32(qsc.va, 0x10);
        st.qscSs = rd32(qsc.va, 0x30);
        qsc.map->release();
      }

      auto phyWrMask = [](volatile uint32_t *va, uint32_t off, uint32_t mask, uint32_t val) {
        uint32_t r = rd32(va, off) & 0xffu;
        r = (r & ~mask) | (val & mask);
        va[off >> 2] = r;
        barrier();
        (void)rd32(va, off);
      };
      // 4) Hold GCTL.CORESOFTRESET + GUSB2PHYCFG[0..3].PHYSOFTRST + GUSB3PIPECTL[0..1].PHYSOFTRST during PHY init
      st.xhciMap.va[0xC110u >> 2] = rd32(st.xhciMap.va, 0xC110u) | (1u << 11);
      barrier();
      for (unsigned p = 0; p < 4u; ++p) {
        volatile uint32_t *u2p = st.xhciMap.va + ((0xC200u + 4u * p) >> 2);
        uint32_t v = (*u2p) & ~((1u << 6) | (1u << 8) | (1u << 3) | (0xfu << 10));
        *u2p = v | (9u << 10) | (1u << 31); // 8-bit UTMI, USBTRDTIM=9, PHYSOFTRST=1
        barrier();
      }
      for (unsigned p = 0; p < 2u; ++p) {
        volatile uint32_t *u3p = st.xhciMap.va + ((0xC2C0u + 4u * p) >> 2);
        *u3p = ((*u3p) & ~(1u << 17)) | (1u << 31); // SUSPHY=0, PHYSOFTRST=1
        barrier();
      }
      IODelay(100);
      // 5) Assert + deassert GCC_QUSB2PHY_HS0..3_MP_BCR (0x12008..0x12014) and init SNPS 5nm HS PHYs
      unsigned woken = 0;
      for (unsigned p = 0; p < 4u; ++p) {
        if (hasGccMp) {
          uint32_t bcrOff = 0x12008u + 4u * p;
          gccMp.va[bcrOff >> 2] = rd32(gccMp.va, bcrOff) | 1u;
          barrier();
          IODelay(150);
          gccMp.va[bcrOff >> 2] = rd32(gccMp.va, bcrOff) & ~1u;
          barrier();
          IODelay(50);
        }
        Region pm = {};
        if (mapRegion(pm, 0x088E7000ULL + (uint64_t)p * 0x1000ULL, 0x400)) {
          uint32_t preCm0 = rd32(pm.va, 0x54) & 0xffu;
          phyWrMask(pm.va, 0x94, 0x02u, 0x02u); // CFG0: UTMI_PHY_CMN_CTRL_OVERRIDE_EN=1
          phyWrMask(pm.va, 0x50, 0x02u, 0x02u); // UTMI_CTRL5: POR=1
          IODelay(20);
          phyWrMask(pm.va, 0x54, 0x70u, 0x00u); // CTRL_COMMON0: FSEL=0 (19.2 MHz)
          phyWrMask(pm.va, 0x58, 0x20u, 0x20u); // CTRL_COMMON1: PLLBTUNE=1
          phyWrMask(pm.va, 0xa0, 0x03u, 0x02u); // REFCLK_CTRL: REFCLK_SEL_DEFAULT=2
          phyWrMask(pm.va, 0x58, 0x10u, 0x10u); // CTRL_COMMON1: VBUSVLDEXTSEL0=1
          phyWrMask(pm.va, 0x60, 0x01u, 0x01u); // CTRL1: VBUSVLDEXT0=1
          phyWrMask(pm.va, 0x5c, 0x01u, 0x01u); // CTRL_COMMON2: VREGBYPASS=1
          phyWrMask(pm.va, 0x50, 0x01u, 0x00u); // UTMI_CTRL5: clear bit 0
          phyWrMask(pm.va, 0x84, 0x50u, 0x00u); // clear bits 4,6
          phyWrMask(pm.va, 0x54, 0x03u, 0x00u); // clear bits 1:0
          phyWrMask(pm.va, 0x80, 0xffu, 0x00u); // clear 0x80
          // Apply ONLY the 4 official SNPS 5nm PARAMETER_OVERRIDE_X0..X3 (0x6C..0x78) from live UEFI!
          phyWrMask(pm.va, 0x6c, 0xffu, 0x63u); // PARAMETER_OVERRIDE_X0
          phyWrMask(pm.va, 0x70, 0xffu, 0xc7u); // PARAMETER_OVERRIDE_X1
          phyWrMask(pm.va, 0x74, 0xffu, 0x17u); // PARAMETER_OVERRIDE_X2
          phyWrMask(pm.va, 0x78, 0xffu, 0x03u); // PARAMETER_OVERRIDE_X3
          phyWrMask(pm.va, 0x64, 0x0cu, 0x0cu); // CTRL2: USB2_SUSPEND_N_SEL | USB2_SUSPEND_N
          phyWrMask(pm.va, 0x3c, 0x01u, 0x01u); // UTMI_CTRL0: SLEEPM=1
          phyWrMask(pm.va, 0x54, 0x0cu, 0x08u); // CTRL_COMMON0: RETENABLEN=1, SIDDQ=0 (WAKE!)
          IODelay(20);
          uint32_t midCm0 = rd32(pm.va, 0x54) & 0xffu;
          uint32_t midCfg0 = rd32(pm.va, 0x94) & 0xffu;
          phyWrMask(pm.va, 0x50, 0x02u, 0x00u); // UTMI_CTRL5: POR=0
          IODelay(20);
          phyWrMask(pm.va, 0x64, 0x08u, 0x00u); // CTRL2: USB2_SUSPEND_N_SEL=0
          phyWrMask(pm.va, 0x94, 0x02u, 0x00u); // CFG0: UTMI_PHY_CMN_CTRL_OVERRIDE_EN=0
          uint32_t postCm0 = rd32(pm.va, 0x54) & 0xffu;
          st.mpPhyTrace[p][0] = preCm0;
          st.mpPhyTrace[p][1] = midCm0;
          st.mpPhyTrace[p][2] = postCm0;
          st.mpPhyTrace[p][3] = midCfg0;
          if ((postCm0 & 0x04u) == 0u) ++woken;
          pm.map->release();
        }
      }
      if (hasGccMp) gccMp.map->release();
      IODelay(100);
      // 6) Release PHYSOFTRST on USB2 & USB3 PHYs, wait 50ms, then release GCTL.CORESOFTRESET
      for (unsigned p = 0; p < 4u; ++p) {
        volatile uint32_t *u2p = st.xhciMap.va + ((0xC200u + 4u * p) >> 2);
        *u2p = (*u2p) & ~((1u << 31) | (1u << 6) | (1u << 8));
        barrier();
      }
      for (unsigned p = 0; p < 2u; ++p) {
        volatile uint32_t *u3p = st.xhciMap.va + ((0xC2C0u + 4u * p) >> 2);
        *u3p = (*u3p) & ~((1u << 31) | (1u << 17));
        barrier();
      }
      IOSleep(50);
      uint32_t gPost = rd32(st.xhciMap.va, 0xC110u);
      gPost &= ~((1u << 11) | (3u << 4) | (3u << 12)); // clear CORESOFTRESET, SCALEDOWN, PRTCAPDIR
      gPost |= (1u << 12) | 0x5u; // PRTCAPDIR=HOST, DSBLCLKGTNG | U2RSTECN (exact match with working usb1-c1!)
      st.xhciMap.va[0xC110u >> 2] = gPost;
      barrier();
      // 7) Restore ALL exact live-UEFI DWC3 Core bus/threshold/timing registers wiped by GCC_USB30_MP_BCR!
      st.xhciMap.va[0xC100u >> 2] = 0x2222000eu; // GSBUSCFG0: AXI cache/coherency attrs (0x2222) + INCR4/8/16!
      st.xhciMap.va[0xC104u >> 2] = 0x00007f00u; // GSBUSCFG1: AXI burst pipeline limit (exact live UEFI!)
      st.xhciMap.va[0xC108u >> 2] = 0x00000000u; // GTXTHRCFG
      st.xhciMap.va[0xC10Cu >> 2] = 0x00d00000u; // GRXTHRCFG: RX burst threshold (exact live UEFI!)
      st.xhciMap.va[0xC12Cu >> 2] = 0x0d014802u; // GUCTL (19.2MHz REFCLKPER=52ns)
      st.xhciMap.va[0xC11Cu >> 2] = 0x81601808u; // GUCTL1 (exact live UEFI: 0x81601808!)
      st.xhciMap.va[0xC60Cu >> 2] = rd32(st.xhciMap.va, 0xC60Cu) | (1u << 16); // GUCTL3: USB20_RETRY_DISABLE (0x1560C)
      st.xhciMap.va[0xC630u >> 2] = 0x8c80c8a0u; // GFLADJ (exact live UEFI!)
      barrier();
      // 8) Exact Linux dwc3_host_init(): power off all Root Hub ports before xHCI start to avoid VBUS glitch
      for (unsigned p = 0; p < 6u; ++p) {
        uint32_t pOff = st.capLen + 0x400u + 0x10u * p;
        uint32_t ps = rd32(st.xhciMap.va, pOff);
        st.xhciMap.va[pOff >> 2] = ps & ~((1u << 9) | (1u << 1) | 0x00fe0000u);
        barrier();
      }
      printf("GaokunUSB: usb2-mp Linux-aligned woke %u/4 HS PHYs qsc=(%x,%x,%x) gsb=(%x,%x,%x) gctl=%x\n",
             woken, st.qscGen, st.qscHs, st.qscSs,
             rd32(st.xhciMap.va, 0xC100u), rd32(st.xhciMap.va, 0xC104u), rd32(st.xhciMap.va, 0xC10Cu),
             rd32(st.xhciMap.va, 0xC110u));
      IOSleep(50);
    }
    if (st.xhciMap.map) {
      st.xhciMap.map->release();
      st.xhciMap.map = nullptr;
      st.xhciMap.va = nullptr;
    }

    printf("GaokunUSB: starting %s (base=0x%llx irq=%u)...\n", c.name, c.coreBase, c.irqIntid);
    IOSleep(100);

    GaokunXhciNub *nub = OSTypeAlloc(GaokunXhciNub);
    IODeviceMemory *range = IODeviceMemory::withRange(c.coreBase, 0x8000);
    const OSObject *rangeObj = range;
    OSArray *ranges = range ? OSArray::withObjects(&rangeObj, 1) : nullptr;
    OSData *busData = OSData::withBytes(&c.busNum, 4);
    const uint32_t portLimitMa = 1500U;
    const uint32_t ctrlSupplyMw = 15000U; // 15 W bus power pool (mW, verified in 21H461 AppleUSBHostController!)
    OSData *portPwr = OSData::withBytes(&portLimitMa, sizeof(portLimitMa));
    OSData *ctrlPwr = OSData::withBytes(&ctrlSupplyMw, sizeof(ctrlSupplyMw));
    bool ok = false;
    if (nub && nub->init() && ranges && busData) {
      nub->configure(i, c.irqIntid);
      nub->setDeviceMemory(ranges);
      nub->setName(c.name);
      nub->setProperty("bus-number", busData);
      if (portPwr) {
        nub->setProperty("usb-port-current-wake-limit", portPwr);
        nub->setProperty("usb-port-current-sleep-limit", portPwr);
      }
      if (ctrlPwr) {
        nub->setProperty("usb-controller-wake-pwr-supply", ctrlPwr);
        nub->setProperty("usb-controller-sleep-pwr-supply", ctrlPwr);
      }
      nub->setProperty("kUSBWakePortCurrentLimit", (unsigned long long)portLimitMa, 32);
      nub->setProperty("kUSBSleepPortCurrentLimit", (unsigned long long)portLimitMa, 32);
      nub->setProperty("kUSBWakePowerSupply", (unsigned long long)ctrlSupplyMw, 32);
      nub->setProperty("kUSBSleepPowerSupply", (unsigned long long)ctrlSupplyMw, 32);
      if (i == 0u) {
        nub->setProperty("kUSBRemoteWakeOverride", kOSBooleanFalse);
        nub->setProperty("kUSBHostDevicePropertyRemoteWakeOverride", kOSBooleanFalse);
      }
      if (nub->attach(IOService::getPlatform())) {
        nub->registerService();
        GaokunXhci *host = OSTypeAlloc(GaokunXhci);
        if (host && host->init() && host->attach(nub)) {
          // Set OSNumber power budget directly on AppleUSBXHCI so AppleUSBHostPort::initBusCurrent
          // immediately sees 1500 mA per port & 15000 mW pool without needing gIODTPlane lookup!
          host->setProperty("kUSBWakePortCurrentLimit", (unsigned long long)portLimitMa, 32);
          host->setProperty("kUSBSleepPortCurrentLimit", (unsigned long long)portLimitMa, 32);
          host->setProperty("kUSBWakePowerSupply", (unsigned long long)ctrlSupplyMw, 32);
          host->setProperty("kUSBSleepPowerSupply", (unsigned long long)ctrlSupplyMw, 32);
          if (i == 0u) {
            host->setProperty("kUSBRemoteWakeOverride", kOSBooleanFalse);
            host->setProperty("kUSBHostDevicePropertyRemoteWakeOverride", kOSBooleanFalse);
          }
          host->setCtrlIdx(i);
          (void)mapRegion(st.peekMap, c.coreBase, 0xD000);
          ok = host->start(nub);
          if (!ok) {
            host->detach(nub);
          }
          // Keep GUSB2PHYCFG[0..3].SUSPHY(6)=0 & ENBLSLPM(8)=0 (0x102400) on usb2-mp, matching usb0-c0/usb1-c1
          // and Linux dis_u2_susphy/dis_enblslpm quirks when QSCRATCH PIPE_UTMI_CLK_SEL=1 sources PIPE from UTMI;
          // setting SUSPHY before ports enable lets DWC3 gate utmi_clk and freeze MFINDEX.
        }
        OSSafeReleaseNULL(host);
      }
    }
    if (ok) {
      st.nub = nub;
      __asm__ volatile("dmb ish" ::: "memory");
      st.started = true;
    } else {
      st.started = false;
      if (st.peekMap.map) {
        st.peekMap.map->release();
        st.peekMap.map = nullptr;
        st.peekMap.va = nullptr;
      }
    }
    printf("GaokunUSB: %s AppleUSBXHCI start=%d smmu=%d irq=%u regIrqs=%u\n",
           c.name, ok ? 1 : 0, st.smmuResult, c.irqIntid, st.regIrqs);
    OSSafeReleaseNULL(ctrlPwr);
    OSSafeReleaseNULL(portPwr);
    OSSafeReleaseNULL(busData);
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(range);
    if (!ok && nub) {
      nub->terminate(kIOServiceSynchronous);
      nub->release();
    }
  }

  // Launch Huawei 12d1:10b8 magnetic keyboard cover + precision touchpad activator & hotplug/remote-wake guard
  if (g_ctrl[0].started) {
    auto kbAct = [](void *, wait_result_t) {
      thread_set_thread_name(current_thread(), "gaokun-kb-act");
      struct __attribute__((packed)) UsbDevReq {
        uint8_t bmRequestType;
        uint8_t bRequest;
        uint16_t wValue;
        uint16_t wIndex;
        uint16_t wLength;
      };
      using DevReqFn = IOReturn (*)(void *, UsbDevReq &, void *, void *, uint32_t);
      auto devReq = [](IOService *iface, UsbDevReq req, void *buf) -> IOReturn {
        if (!iface || iface->isInactive()) return kIOReturnBadArgument;
        uintptr_t *vt = *reinterpret_cast<uintptr_t **>(iface);
        if (!vt || !vt[179]) return kIOReturnUnsupported;
        return reinterpret_cast<DevReqFn>(vt[179])(iface, req, buf, nullptr, 3000u);
      };
      auto callSetIdle = [](IOService *hid, uint16_t ms) -> IOReturn {
        if (!hid || hid->isInactive()) return kIOReturnBadArgument;
        uintptr_t *vt = *reinterpret_cast<uintptr_t **>(hid);
        if (!vt || !vt[217]) return kIOReturnUnsupported;
        return reinterpret_cast<IOReturn (*)(void *, uint16_t)>(vt[217])(hid, ms);
      };
      // Scan all IOUSBHostHIDDevice instances for 12d1:10b8 (IOHIDDevice uses "VendorID"/"ProductID",
      // whereas IOUSBHostDevice/Interface use "idVendor"/"idProduct"!) and also walk directly from if2/if0
      // so the HID_QUIRK_NO_INIT_REPORTS getReport guard, Proto=0->Proto=1 Report-ID normalizer, and
      // SmartCoverServiceFilter properties ALWAYS install in Option 1 GUI!
      auto hookAll10b8Hid = [&](IOService *if2, IOService *if0, IOService *&outKbHid, IOService *&outAuxHid) {
        auto considerHid = [&](IOService *sv, bool forceKb) {
          if (!sv || sv->isInactive()) return;
          maybeHookUsbHidDevice(sv, 0x12d1u, 0x10b8u);
          sv->setProperty("kUSBHIDDeviceIdlePolicy", 0ULL, 32);
          uint32_t up = propU32(sv, "PrimaryUsagePage", 0);
          uint32_t us = propU32(sv, "PrimaryUsage", 0);
          if ((forceKb || (up == 1u && us == 6u)) && !outKbHid) {
            sv->retain();
            outKbHid = sv;
          } else if (!(forceKb || (up == 1u && us == 6u)) && !outAuxHid) {
            sv->retain();
            outAuxHid = sv;
          }
        };
        auto scanChildren = [&](IOService *iface, bool isIf2) {
          if (!iface || iface->isInactive()) return;
          if (OSIterator *cit = iface->getChildIterator(gIOServicePlane)) {
            while (OSObject *co = cit->getNextObject()) {
              IOService *cs = OSDynamicCast(IOService, co);
              if (cs && cs->metaCast("IOUSBHostHIDDevice")) {
                considerHid(cs, isIf2);
              }
            }
            cit->release();
          }
        };
        scanChildren(if2, true);
        scanChildren(if0, false);
        if (!outKbHid) {
          if (OSDictionary *hm = IOService::serviceMatching("IOUSBHostHIDDevice")) {
            if (OSIterator *hit = IOService::getMatchingServices(hm)) {
              while (OSObject *ho = hit->getNextObject()) {
                IOService *sv = OSDynamicCast(IOService, ho);
                if (!sv || sv->isInactive()) continue;
                uint16_t vid = (uint16_t)(propU32(sv, "VendorID", propU32(sv, "idVendor", 0)) & 0xffffu);
                uint16_t pid = (uint16_t)(propU32(sv, "ProductID", propU32(sv, "idProduct", 0)) & 0xffffu);
                if (vid != 0x12d1u || pid != 0x10b8u) continue;
                considerHid(sv, false);
              }
              hit->release();
            }
            hm->release();
          }
        }
      };
      // Locate 12d1:10b8 if2 (Keyboard+Touchpad) and if0 directly by IOUSBHostInterface so activation
      // succeeds regardless of whether IOUSBHostHIDDevice or DriverKit attached above the interface.
      auto find10b8Ifaces = [&](IOService *&outIf2, IOService *&outIf0) {
        if (OSDictionary *im = IOService::serviceMatching("IOUSBHostInterface")) {
          if (OSIterator *iit = IOService::getMatchingServices(im)) {
            while (OSObject *io = iit->getNextObject()) {
              IOService *sv = OSDynamicCast(IOService, io);
              if (!sv || sv->isInactive()) continue;
              uint16_t vid = (uint16_t)(propU32(sv, "idVendor", 0) & 0xffffu);
              uint16_t pid = (uint16_t)(propU32(sv, "idProduct", 0) & 0xffffu);
              if (vid != 0x12d1u || pid != 0x10b8u) continue;
              uint32_t inum = propU32(sv, "bInterfaceNumber", 99);
              if (inum == 2u && !outIf2) { sv->retain(); outIf2 = sv; }
              else if (inum == 0u && !outIf0) { sv->retain(); outIf0 = sv; }
            }
            iit->release();
          }
          im->release();
        }
      };
      auto applyWakeSequence = [&](IOService *if2, IOService *if0, IOService *kbHid, IOService *auxHid, bool ledPulse) {
        if (!if2 || if2->isInactive()) return;
        gaokun_smartcover_ensure_started();
        if (IOService *dev = if2->getProvider()) {
          dev->setProperty("kUSBRemoteWakeOverride", kOSBooleanFalse);
          dev->setProperty("kUSBHostDevicePropertyRemoteWakeOverride", kOSBooleanFalse);
        }
        uint8_t inputModeId = 0x0au;
        uint8_t switchId = 0x0bu;
        if (kbHid) {
          OSObject *rdo = kbHid->copyProperty("ReportDescriptor");
          if (OSData *rdd = OSDynamicCast(OSData, rdo)) {
            const uint8_t *p = static_cast<const uint8_t *>(rdd->getBytesNoCopy());
            uint32_t len = rdd->getLength();
            uint32_t curPage = 0, curId = 0;
            for (uint32_t off = 0; p && off < len; ) {
              uint8_t b0 = p[off];
              uint32_t sz = (b0 & 3u) == 3u ? 4u : (b0 & 3u);
              if (b0 == 0xfe) { if (off + 2 >= len) break; off += 3u + p[off + 1]; continue; }
              if (off + 1u + sz > len) break;
              uint32_t val = 0;
              for (uint32_t k = 0; k < sz; ++k) val |= ((uint32_t)p[off + 1u + k]) << (8u * k);
              uint8_t tag = b0 & 0xfcu;
              if (tag == 0x04) curPage = val;
              else if (tag == 0x84) curId = val;
              else if (tag == 0x08) {
                if (curPage == 0x0du && val == 0x52u && curId) inputModeId = (uint8_t)curId;
                if (curPage == 0x0du && val == 0x57u && curId) switchId = (uint8_t)curId;
              }
              off += 1u + sz;
            }
          }
          OSSafeReleaseNULL(rdo);
        }

        // 1) Clear DEVICE_REMOTE_WAKEUP (XNU sets it on enumeration/suspend, silencing 12d1:10b8 EP reports)
        uint8_t stBefore[4] = {}, stAfter[4] = {}, protoB[4] = {};
        IOReturn rc0 = devReq(if2, {0x80u, 0x00u, 0x0000u, 0x0000u, 2u}, stBefore);
        IOReturn rClrRw = devReq(if2, {0x00u, 0x01u, 0x0001u, 0x0000u, 0u}, nullptr);
        IOReturn rc2 = devReq(if2, {0x80u, 0x00u, 0x0000u, 0x0000u, 2u}, stAfter);
        IOReturn rSetPro = devReq(if2, {0x21u, 0x0bu, 0x0001u, 0x0002u, 0u}, nullptr);
        IOReturn rc4 = devReq(if2, {0xa1u, 0x03u, 0x0000u, 0x0002u, 1u}, protoB);
        if (g_usbProbe) {
          printf("[HUAWEI-KB] Step1 DevSts=%02x%02x(0x%x) ClrRW=0x%x After=%02x%02x(0x%x) SetPro1=0x%x Proto=%u(0x%x)\n",
                 stBefore[0], stBefore[1], (unsigned)rc0, (unsigned)rClrRw,
                 stAfter[0], stAfter[1], (unsigned)rc2, (unsigned)rSetPro, protoB[0], (unsigned)rc4);
        }

        // 2) Set Idle=0 on both if0 & if2, plus Feature InputMode=3 (Precision Touchpad) & Switch=3 on if2.
        IOSleep(250);
        if (if0 && !if0->isInactive()) (void)devReq(if0, {0x21u, 0x0au, 0x0000u, 0x0000u, 0u}, nullptr);
        if (auxHid && !auxHid->isInactive()) (void)callSetIdle(auxHid, 0u);
        IOReturn rIdle = devReq(if2, {0x21u, 0x0au, 0x0000u, 0x0002u, 0u}, nullptr);
        if (kbHid && !kbHid->isInactive()) (void)callSetIdle(kbHid, 0u);
        uint8_t modeBuf[2] = {inputModeId, 0x03u};
        uint8_t swBuf[2] = {switchId, 0x03u};
        IOReturn rMode = devReq(if2, {0x21u, 0x09u, (uint16_t)(0x0300u | inputModeId), 0x0002u, 2u}, modeBuf);
        IOReturn rSw = devReq(if2, {0x21u, 0x09u, (uint16_t)(0x0300u | switchId), 0x0002u, 2u}, swBuf);
        if (ledPulse) {
          uint8_t ledOff[2] = {0x02u, 0x00u};
          (void)devReq(if2, {0x21u, 0x09u, 0x0202u, 0x0002u, 2u}, ledOff);
        }
        printf("GaokunUSB: 12d1:10b8 ready (st=%02x->%02x clrRW=0x%x pro=%u(0x%x) idle=0x%x mode(%02x)=0x%x sw(%02x)=0x%x hid=%d)\n",
               stBefore[0], stAfter[0], (unsigned)rClrRw, protoB[0], (unsigned)rSetPro, (unsigned)rIdle,
               inputModeId, (unsigned)rMode, switchId, (unsigned)rSw, kbHid ? 1 : 0);
      };

      // Persistent lightweight watcher: installs getReport/handleReport hooks immediately, starts
      // GaokunSmartCoverHid, activates 12d1:10b8 on initial attach + hotplug + U3 resume!
      IOService *activeIf2 = nullptr;
      uint32_t lastResumes = g_mpPortResumes;
      for (;;) {
        IOService *if2 = nullptr, *if0 = nullptr;
        IOService *kbHid = nullptr, *auxHid = nullptr;
        find10b8Ifaces(if2, if0);
        hookAll10b8Hid(if2, if0, kbHid, auxHid);

        if (if2 && if2 != activeIf2) {
          for (unsigned w = 0; w < 150u; ++w) {
            OSSafeReleaseNULL(kbHid);
            OSSafeReleaseNULL(auxHid);
            hookAll10b8Hid(if2, if0, kbHid, auxHid);
            if (if2->isInactive() || (if2->isOpen() && kbHid && w >= 40u)) break;
            IOSleep(20);
          }
          if (!if2->isInactive()) {
            IOSleep(800);
            OSSafeReleaseNULL(kbHid);
            OSSafeReleaseNULL(auxHid);
            hookAll10b8Hid(if2, if0, kbHid, auxHid);
            applyWakeSequence(if2, if0, kbHid, auxHid, true);
            gaokun_orientation_set_docked(true);
            OSSafeReleaseNULL(activeIf2);
            if2->retain();
            activeIf2 = if2;
            lastResumes = g_mpPortResumes;
          }
        } else if (!if2 && activeIf2) {
          gaokun_orientation_set_docked(false);
          OSSafeReleaseNULL(activeIf2);
        } else if (if2 && if2 == activeIf2) {
          gaokun_smartcover_ensure_started();
          uint32_t curResumes = g_mpPortResumes;
          if (curResumes != lastResumes) {
            lastResumes = curResumes;
            applyWakeSequence(if2, if0, kbHid, auxHid, false);
          }
        }

        OSSafeReleaseNULL(auxHid);
        OSSafeReleaseNULL(kbHid);
        OSSafeReleaseNULL(if0);
        OSSafeReleaseNULL(if2);
        IOSleep(activeIf2 ? 2000 : 20);
      }
    };
    thread_t kth = nullptr;
    if (kernel_thread_start(kbAct, nullptr, &kth) == KERN_SUCCESS) {
      thread_deallocate(kth);
    }
  }

  IOSleep(3000);
  gaokun_usb_diag_print(3);

  thread_terminate(current_thread());
}

static volatile uint32_t g_usbProbeStarted = 0;

} // anonymous namespace

extern "C" void gaokun_usb_probe(void) {
  if (__atomic_exchange_n(&g_usbProbeStarted, 1, __ATOMIC_ACQ_REL) != 0) return;
  unsigned mode = 0;
  if (!PE_parse_boot_argn("gaokun-usb", &mode, sizeof(mode)) || !mode) {
    unsigned usbRoot = 0;
    if (PE_parse_boot_argn("gaokun-usb-root", &usbRoot, sizeof(usbRoot)) && usbRoot == 1) {
      mode = 2;
    } else {
      return;
    }
  }
  g_usbMode = (int)mode;
  unsigned verb = 0;
  PE_parse_boot_argn("gaokun-usb-verbose", &verb, sizeof(verb));
  g_usbVerbose = (int)verb;
  unsigned prb = 0;
  PE_parse_boot_argn("gaokun-usb-probe", &prb, sizeof(prb));
  g_usbProbe = (int)prb;
  thread_t th = nullptr;
  if (kernel_thread_start(usbWorker, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}

extern "C" void gaokun_usb_diag_print(int sec) {
  if (!g_usbMode) return;
  // Count enumerated IOUSBHostDevice instances and collect up to 4 VID:PIDs
  uint32_t devCount = 0;
  char devs[96] = "none";
  size_t pos = 0;
  OSDictionary *match = IOService::serviceMatching("IOUSBHostDevice");
  OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
  while (OSObject *obj = it ? it->getNextObject() : nullptr) {
    ++devCount;
    IORegistryEntry *e = OSDynamicCast(IORegistryEntry, obj);
    OSNumber *vid = e ? OSDynamicCast(OSNumber, e->getProperty("idVendor")) : nullptr;
    OSNumber *pid = e ? OSDynamicCast(OSNumber, e->getProperty("idProduct")) : nullptr;
    if (vid && pid && devCount <= 4 && pos + 12 < sizeof(devs)) {
      int n = snprintf(devs + pos, sizeof(devs) - pos, "%s%04x:%04x",
                       pos ? "," : "", vid->unsigned32BitValue() & 0xffffu, pid->unsigned32BitValue() & 0xffffu);
      if (n > 0) pos += (size_t)n;
    }
  }
  OSSafeReleaseNULL(it);
  OSSafeReleaseNULL(match);

  uint32_t ifCount = 0, hidCount = 0, evCount = 0;
  if (OSDictionary *im = IOService::serviceMatching("IOUSBHostInterface")) {
    if (OSIterator *iit = IOService::getMatchingServices(im)) {
      while (iit->getNextObject()) ++ifCount;
      iit->release();
    }
    im->release();
  }
  if (OSDictionary *hm = IOService::serviceMatching("IOUSBHostHIDDevice")) {
    if (OSIterator *hit = IOService::getMatchingServices(hm)) {
      while (hit->getNextObject()) ++hidCount;
      hit->release();
    }
    hm->release();
  }
  if (OSDictionary *em = IOService::serviceMatching("IOHIDEventDriver")) {
    if (OSIterator *eit = IOService::getMatchingServices(em)) {
      while (eit->getNextObject()) ++evCount;
      eit->release();
    }
    em->release();
  }

  printf("[GAOKUN-DIAG +%ds] USB(m=%d r=%d): u2(s=%d r=%u q=%u k=%u) u0(s=%d r=%u q=%u k=%u) u1(s=%d r=%u q=%u k=%u) devs=%u[%s] if=%u hid=%u ev=%u\n",
         sec, g_usbMode, g_usbResReady,
         g_ctrl[0].started ? 1 : 0, g_ctrl[0].regIrqs, g_ctrl[0].irqs, g_ctrl[0].kicks,
         g_ctrl[1].started ? 1 : 0, g_ctrl[1].regIrqs, g_ctrl[1].irqs, g_ctrl[1].kicks,
         g_ctrl[2].started ? 1 : 0, g_ctrl[2].regIrqs, g_ctrl[2].irqs, g_ctrl[2].kicks,
         devCount, devs, ifCount, hidCount, evCount);
  {
    uint32_t mediaCount = 0;
    char mbuf[128] = "none";
    size_t mpos = 0;
    if (OSDictionary *mm = IOService::serviceMatching("IOMedia")) {
      if (OSIterator *mit = IOService::getMatchingServices(mm)) {
        while (OSObject *mo = mit->getNextObject()) {
          ++mediaCount;
          IORegistryEntry *me = OSDynamicCast(IORegistryEntry, mo);
          if (me && mediaCount <= 4 && mpos + 24 < sizeof(mbuf)) {
            OSString *bsd = OSDynamicCast(OSString, me->getProperty(kIOBSDNameKey));
            OSNumber *sz = OSDynamicCast(OSNumber, me->getProperty("Size"));
            uint64_t mib = sz ? (sz->unsigned64BitValue() >> 20) : 0ULL;
            const char *bn = (bsd && bsd->getLength()) ? bsd->getCStringNoCopy() : "?";
            int n = snprintf(mbuf + mpos, sizeof(mbuf) - mpos, "%s%s(%lluM)", mpos ? "," : "", bn, mib);
            if (n > 0) mpos += (size_t)n;
          }
        }
        mit->release();
      }
      mm->release();
    }
    printf("[GAOKUN-DIAG +%ds] STORAGE: root(ready=%u win=%u rd=%llu bytes=%llu) media=%u[%s]\n",
           sec, gaokun_ram_root_ready, gaokun_ram_root_windows,
           gaokun_ram_root_reads, gaokun_ram_root_read_bytes, mediaCount, mbuf);
  }
  if (g_usbProbe) {
    // Layer 1: Dump every IOUSBHostDevice + its interfaces + attached HID driver chain (and hook handleReport!)
    if (OSDictionary *dm = IOService::serviceMatching("IOUSBHostDevice")) {
      if (OSIterator *dit = IOService::getMatchingServices(dm)) {
        while (OSObject *dobj = dit->getNextObject()) {
          IORegistryEntry *dev = OSDynamicCast(IORegistryEntry, dobj);
          if (!dev) continue;
          uint16_t vid = (uint16_t)(propU32(dev, "idVendor", 0) & 0xffffu);
          uint16_t pid = (uint16_t)(propU32(dev, "idProduct", 0) & 0xffffu);
          uint32_t cfg = propU32(dev, "kUSBCurrentConfiguration", 99);
          uint32_t curAlloc = propU32(dev, "kUSBBusCurrentAllocation", 0);
          uint32_t spd = propU32(dev, "USBSpeed", 99);
          uint32_t addr = propU32(dev, "USB Address", 0);
          char chain[220];
          size_t cpos = 0;
          chain[0] = '\0';
          if (OSIterator *cit = dev->getChildIterator(gIOServicePlane)) {
            while (OSObject *co = cit->getNextObject()) {
              IORegistryEntry *ce = OSDynamicCast(IORegistryEntry, co);
              if (!ce) continue;
              if (ce->metaCast("IOUSBHostInterface")) {
                uint32_t inum = propU32(ce, "bInterfaceNumber", 99);
                uint32_t ic = propU32(ce, "bInterfaceClass", 99);
                uint32_t isc = propU32(ce, "bInterfaceSubClass", 99);
                uint32_t ip = propU32(ce, "bInterfaceProtocol", 99);
                if (cpos + 32 < sizeof(chain)) {
                  int n = snprintf(chain + cpos, sizeof(chain) - cpos, " [if%u:%u/%u/%u", inum, ic, isc, ip);
                  if (n > 0) cpos += (size_t)n;
                }
                dumpHidChain(ce, 0, vid, pid, chain, sizeof(chain), cpos);
                if (cpos + 2 < sizeof(chain)) chain[cpos++] = ']';
                chain[cpos] = '\0';
              }
            }
            cit->release();
          }
          printf("[USB-PROBE +%ds] DEV %04x:%04x addr=%u spd=%u cfg=%u mA=%u%s\n",
                 sec, vid, pid, addr, spd, cfg, curAlloc, chain[0] ? chain : " (no-if)");
        }
        dit->release();
      }
      dm->release();
    }
    // Print report counts + latest raw payload + open/descriptor summary of hooked USB HID devices
    unsigned hCnt = g_hookedHidCount;
    for (unsigned i = 0; i < hCnt; ++i) {
      HookedHidDev &h = g_hookedHid[i];
      if (h.retired || !h.obj) continue;
      IOService *sv = OSDynamicCast(IOService, h.obj);
      if (!sv || sv->isInactive()) continue;
      int isOp = -1;
      uint32_t maxIn = 0, rdescLen = 0;
      char rdSum[140] = "";
      {
        isOp = sv->isOpen() ? 1 : 0;
        maxIn = propU32(sv, "MaxInputReportSize", 0);
        OSObject *rdo = sv->copyProperty("ReportDescriptor");
        if (OSData *rdd = OSDynamicCast(OSData, rdo)) {
          rdescLen = rdd->getLength();
          const uint8_t *p = static_cast<const uint8_t *>(rdd->getBytesNoCopy());
          size_t sp = 0;
          for (uint32_t off = 0; p && off < rdescLen && sp + 12 < sizeof(rdSum); ) {
            uint8_t b0 = p[off];
            uint32_t sz = (b0 & 3u) == 3u ? 4u : (b0 & 3u);
            if (b0 == 0xfe) { if (off + 2 >= rdescLen) break; off += 3u + p[off + 1]; continue; }
            if (off + 1u + sz > rdescLen) break;
            uint32_t val = 0;
            for (uint32_t k = 0; k < sz; ++k) val |= ((uint32_t)p[off + 1u + k]) << (8u * k);
            uint8_t tag = b0 & 0xfcu;
            int n = 0;
            if (tag == 0x04) n = snprintf(rdSum + sp, sizeof(rdSum) - sp, "%sP%x", sp ? " " : "", val);
            else if (tag == 0x08 && (off + 1u + sz < rdescLen) && (p[off + 1u + sz] & 0xfcu) == 0xa0)
              n = snprintf(rdSum + sp, sizeof(rdSum) - sp, ":%x", val);
            else if (tag == 0x84) n = snprintf(rdSum + sp, sizeof(rdSum) - sp, " id=%x", val);
            if (n > 0) sp += (size_t)n;
            off += 1u + sz;
          }
        }
        OSSafeReleaseNULL(rdo);
      }
      printf("[USB-PROBE +%ds] HOOKED %04x:%04x up=%x:%x op=%d maxIn=%u rd=%u[%s] cnt=%u(in=%u) grBlk=%u ev=(k=%u,d=%u,p=%u,o=%u) last(t=%u,l=%u)=%02x%02x%02x%02x%02x%02x%02x%02x\n",
             sec, h.vid, h.pid, h.usagePage, h.usage, isOp, maxIn, rdescLen, rdSum[0] ? rdSum : "-",
             h.reports, h.inReports, h.getReportBlocked, g_kbEvKbd, g_kbEvDig, g_kbEvPtr, g_kbEvOther,
             h.lastType, h.lastLen,
             h.lastData[0], h.lastData[1], h.lastData[2], h.lastData[3],
             h.lastData[4], h.lastData[5], h.lastData[6], h.lastData[7]);
      if (h.vid == 0x12d1u && h.pid == 0x10b8u && h.usagePage == 1u && h.usage == 6u) {
        maybeHookKbEventDriver(sv);
        // Dump exact 679-byte ReportDescriptor once at +20s so we can craft byte-perfect SmartCover descriptor!
        static bool s_rdescDumped = false;
        if (!s_rdescDumped && sec >= 20) {
          OSObject *rdo2 = sv->copyProperty("ReportDescriptor");
          if (OSData *rdd2 = OSDynamicCast(OSData, rdo2)) {
            s_rdescDumped = true;
            const uint8_t *rp = static_cast<const uint8_t *>(rdd2->getBytesNoCopy());
            uint32_t rlen = rdd2->getLength();
            printf("[RDESC len=%u]\n", rlen);
            for (uint32_t off = 0; off < rlen; off += 32u) {
              char hex[110];
              size_t hp = 0;
              hex[0] = '\0';
              for (uint32_t k = 0; k < 32u && off + k < rlen && hp + 3 < sizeof(hex); ++k) {
                int n = snprintf(hex + hp, sizeof(hex) - hp, "%02x", rp[off + k]);
                if (n > 0) hp += (size_t)n;
              }
              printf("[RDESC %03u] %s\n", off, hex);
            }
          }
          OSSafeReleaseNULL(rdo2);
        }
      }
    }
    // Layer 3: Inspect Interrupter 0/1/2 (IM0, IM1, IM2) and active Slot EP states on active controllers
    auto validPa = [](uint64_t pa) -> bool {
      return pa >= 0x80000000ULL && pa < 0x800000000ULL && (pa & 0xfULL) == 0;
    };
    for (unsigned i = 0; i < 3; ++i) {
      if (!g_ctrl[i].started || !g_ctrl[i].peekMap.va) continue;
      volatile uint32_t *v = g_ctrl[i].peekMap.va;
      uint32_t cl = g_ctrl[i].capLen, ro = g_ctrl[i].rtsOff;
      if (cl + 0x420 > 0xD000 || ro + 0x80 > 0xD000) continue;
      uint32_t im0 = rd32(v, ro + 0x20), im1 = rd32(v, ro + 0x40), im2 = rd32(v, ro + 0x60), im3 = rd32(v, ro + 0x80);
      uint64_t er0 = (uint64_t)rd32(v, ro + 0x38) | ((uint64_t)rd32(v, ro + 0x3c) << 32);
      uint64_t er1 = (uint64_t)rd32(v, ro + 0x58) | ((uint64_t)rd32(v, ro + 0x5c) << 32);
      uint64_t er2 = (uint64_t)rd32(v, ro + 0x78) | ((uint64_t)rd32(v, ro + 0x7c) << 32);
      uint32_t p0 = rd32(v, cl + 0x400), p1 = rd32(v, cl + 0x410);
      if (i == 0u || g_ctrl[i].irqs > 2 || (p0 & 1u) || (p1 & 1u)) {
        char sbuf[40];
        size_t spos = 0;
        sbuf[0] = '\0';
        for (uint32_t k = 0; k < g_ctrl[i].regSrcCount && spos + 4 < sizeof(sbuf); ++k) {
          int n = snprintf(sbuf + spos, sizeof(sbuf) - spos, "%s%u", k ? "," : "", g_ctrl[i].regSrcLog[k]);
          if (n > 0) spos += (size_t)n;
        }
        uint32_t dCmd = rd32(v, cl + 0x00), dSts = rd32(v, cl + 0x04);
        uint32_t dGctl = rd32(v, 0xC110), dGu1 = rd32(v, 0xC11C), dGu = rd32(v, 0xC12C);
        uint32_t dGu2 = rd32(v, 0xC19C), dGu3 = rd32(v, 0xC60C), dGfl = rd32(v, 0xC630), dU2p = rd32(v, 0xC200);
        if (i == 0u) {
          uint32_t p2 = rd32(v, cl + 0x420), p3 = rd32(v, cl + 0x430);
          uint32_t p4 = rd32(v, cl + 0x440), p5 = rd32(v, cl + 0x450);
          uint32_t u2p1 = rd32(v, 0xC204), u2p2 = rd32(v, 0xC208), u2p3 = rd32(v, 0xC20C);
          // Count AppleUSB20XHCIPort / AppleUSB30XHCIPort instances registered in IORegistry
          uint32_t p20Cnt = 0, p30Cnt = 0;
          if (OSDictionary *m20 = IOService::serviceMatching("AppleUSB20XHCIPort")) {
            if (OSIterator *it20 = IOService::getMatchingServices(m20)) {
              while (it20->getNextObject()) ++p20Cnt;
              it20->release();
            }
            m20->release();
          }
          if (OSDictionary *m30 = IOService::serviceMatching("AppleUSB30XHCIPort")) {
            if (OSIterator *it30 = IOService::getMatchingServices(m30)) {
              while (it30->getNextObject()) ++p30Cnt;
              it30->release();
            }
            m30->release();
          }
          // Inspect usb2-mp xECP Supported Protocol entries + first 4 EV0 TRBs
          uint32_t xecpOff = (g_ctrl[i].hcc1 >> 16) << 2;
          uint32_t ec0 = (xecpOff && xecpOff + 0x20 <= 0xD000) ? rd32(v, xecpOff) : 0;
          uint32_t ec2 = (xecpOff && xecpOff + 0x20 <= 0xD000) ? rd32(v, xecpOff + 8) : 0;
          uint32_t nxt = ((ec0 >> 8) & 0xffu) << 2;
          uint32_t ecN0 = (nxt && xecpOff + nxt + 0x10 <= 0xD000) ? rd32(v, xecpOff + nxt) : 0;
          uint32_t ecN2 = (nxt && xecpOff + nxt + 0x10 <= 0xD000) ? rd32(v, xecpOff + nxt + 8) : 0;
          char dbbuf[80];
          size_t dbp = 0;
          dbbuf[0] = '\0';
          uint32_t dbTot = g_mpDb1Count;
          uint32_t dbCnt = dbTot < 16u ? dbTot : 16u;
          for (uint32_t k = 0; k < dbCnt && dbp + 4 < sizeof(dbbuf); ++k) {
            uint32_t idx = (dbTot - dbCnt + k) % 24u;
            int n = snprintf(dbbuf + dbp, sizeof(dbbuf) - dbp, "%s%u", dbp ? "," : "", g_mpDb1Log[idx]);
            if (n > 0) dbp += (size_t)n;
          }
          uint32_t mf1 = rd32(v, ro + 0x00u);
          IODelay(2000);
          uint32_t mf2 = rd32(v, ro + 0x00u);
          printf("[USB-PROBE +%ds] %s smmu=%d(b%d) cmd=%x sts=%x MF=(%x->%x) IM=(%x,%x,%x,%x) ER=(%llx,%llx,%llx) DB1(%u)=[%s]\n",
                 sec, kCtrls[i].name, g_ctrl[i].smmuResult, g_smmuBank, dCmd, dSts, mf1, mf2, im0, im1, im2, im3, er0, er1, er2,
                 dbTot, dbbuf[0] ? dbbuf : "-");
          (void)ec0; (void)ec2; (void)ecN0; (void)ecN2;
          printf("[USB-PROBE +%ds] %s DWC3 gctl=%x gu1=%x gu=%x gu2=%x gu3=%x gfl=%x p20=%u p30=%u\n",
                 sec, kCtrls[i].name, dGctl, dGu1, dGu, dGu2, dGu3, dGfl, p20Cnt, p30Cnt);
          printf("[USB-PROBE +%ds] %s P=(%x,%x,%x,%x,%x,%x) u2p=(%x,%x,%x,%x)\n",
                 sec, kCtrls[i].name, p0, p1, p2, p3, p4, p5, dU2p, u2p1, u2p2, u2p3);
          if (sec <= 30 || dbTot == 0u) {
            uint64_t erst0 = (uint64_t)rd32(v, ro + 0x30u) | ((uint64_t)rd32(v, ro + 0x34u) << 32);
            uint32_t crcrLo = rd32(v, cl + 0x18u);
            uint64_t er0Ptr = er0 & ~0xfULL;
            if (validPa(erst0) && validPa(er0Ptr)) {
              const uint64_t *e0 = reinterpret_cast<const uint64_t *>(phystokv(erst0));
              uint64_t ev0Base = e0[0];
              uint32_t ev0Sz = (uint32_t)(e0[1] & 0xffffu);
              if (validPa(ev0Base) && ev0Sz >= 16u && ev0Sz <= 4096u &&
                  er0Ptr >= ev0Base && er0Ptr < ev0Base + (uint64_t)ev0Sz * 16ULL) {
                uint32_t cur = (uint32_t)((er0Ptr - ev0Base) >> 4);
                const uint32_t *ev = reinterpret_cast<const uint32_t *>(phystokv(ev0Base));
                uint32_t cnt = cur < 8u ? cur : 8u;
                char e0buf[160];
                size_t e0pos = 0;
                e0buf[0] = '\0';
                for (uint32_t k = 0; k < cnt && e0pos + 20 < sizeof(e0buf); ++k) {
                  uint32_t ty = (ev[k * 4 + 3] >> 10) & 0x3fu;
                  uint32_t cc = (ev[k * 4 + 2] >> 24) & 0xffu;
                  uint32_t slId = (ev[k * 4 + 3] >> 24) & 0xffu;
                  uint32_t epId = (ev[k * 4 + 3] >> 16) & 0x1fu;
                  uint32_t p0b = (ev[k * 4 + 0] >> 24) & 0xffu;
                  int n = snprintf(e0buf + e0pos, sizeof(e0buf) - e0pos, "%s%u:%u@%u.%u(%u)",
                                   e0pos ? " " : "", ty, cc, slId, epId, p0b);
                  if (n > 0) e0pos += (size_t)n;
                }
                printf("[USB-PROBE +%ds] usb2-mp ER0(cur=%u crcr=%x): %s\n",
                       sec, cur, crcrLo, e0pos ? e0buf : "empty");
              }
            }
          }
        } else {
          printf("[USB-PROBE +%ds] %s IM=(%x,%x,%x,%x) src=[%s] ER=(%llx,%llx,%llx) P=(%x,%x)\n",
                 sec, kCtrls[i].name, im0, im1, im2, im3, sbuf, er0, er1, er2, p0, p1);
          printf("[USB-PROBE +%ds] %s DWC3 gctl=%x gu1=%x gu=%x gu2=%x gu3=%x gfl=%x u2p=%x\n",
                 sec, kCtrls[i].name, dGctl, dGu1, dGu, dGu2, dGu3, dGfl, dU2p);
        }
        uint64_t dcba = (uint64_t)rd32(v, cl + 0x30) | ((uint64_t)rd32(v, cl + 0x34) << 32);
        if (validPa(dcba)) {
          const uint64_t *dc = reinterpret_cast<const uint64_t *>(phystokv(dcba));
          unsigned stride = (g_ctrl[i].hcc1 & 4u) ? 16u : 8u;
          for (unsigned sl = 1; sl <= 8; ++sl) {
            uint64_t spa = dc[sl];
            if (!validPa(spa)) continue;
            const uint32_t *ctx = reinterpret_cast<const uint32_t *>(phystokv(spa));
            uint32_t slSt = ctx[3] >> 27;
            uint32_t slAddr = ctx[3] & 0xffu;
            uint32_t ep0St = ctx[stride] & 7u;
            // Scan ALL DCI 2..31 for active endpoints (including EP6 OUT d12 etc.)
            char epbuf[180];
            size_t epos = 0;
            epbuf[0] = '\0';
            for (unsigned dci = 2; dci <= 31; ++dci) {
              const uint32_t *ep = ctx + dci * stride;
              uint32_t est = ep[0] & 7u;
              uint32_t etype = (ep[1] >> 3) & 7u;
              if (est || etype) {
                uint64_t deq = (uint64_t)ep[2] | ((uint64_t)ep[3] << 32);
                int n = snprintf(epbuf + epos, sizeof(epbuf) - epos, " d%u(t=%u,s=%u,dq=%llx)",
                                 dci, etype, est, deq & 0xffffULL);
                if (n > 0 && epos + (size_t)n < sizeof(epbuf)) epos += (size_t)n;
              }
            }
            printf("[USB-PROBE +%ds] %s SLOT%u addr=%u st=%u w=(%x,%x,%x) ep0=%u%s\n",
                   sec, kCtrls[i].name, sl, slAddr, slSt, ctx[0], ctx[1], ctx[2], ep0St, epbuf);
            if (i == 0u && sl == 1u) {
              static const unsigned kDcis[2] = {3u, 7u};
              for (unsigned di = 0; di < 2u; ++di) {
                unsigned dci = kDcis[di];
                const uint32_t *ep = ctx + dci * stride;
                uint64_t dq = ((uint64_t)ep[2] | ((uint64_t)ep[3] << 32)) & ~0xfULL;
                uint32_t t2 = 0, t3 = 0, n2 = 0, n3 = 0, n2b = 0, n3b = 0;
                uint64_t t01 = 0, nb0 = 0;
                uint64_t nextPa = 0, npa = 0;
                if (validPa(dq)) {
                  const uint32_t *trb = reinterpret_cast<const uint32_t *>(phystokv(dq));
                  t01 = (uint64_t)trb[0] | ((uint64_t)trb[1] << 32);
                  t2 = trb[2]; t3 = trb[3];
                  // Follow Link TRB (type==6) OR inspect next TRB at dq+16
                  nextPa = (((t3 >> 10) & 0x3fu) == 6u && validPa(t01)) ? t01 : (dq + 16ULL);
                  if (validPa(nextPa)) {
                    const uint32_t *nt = reinterpret_cast<const uint32_t *>(phystokv(nextPa));
                    n2 = nt[2]; n3 = nt[3];
                    n2b = nt[6]; n3b = nt[7];
                    npa = (uint64_t)nt[0] | ((uint64_t)nt[1] << 32);
                    if (validPa(npa)) nb0 = *reinterpret_cast<const uint64_t *>(phystokv(npa));
                  }
                }
                printf("[USB-PROBE +%ds] usb2-mp S1.d%u ep=(%x,%x,%x,%x) dq=%llx->%llx t0=(%x,%x) nxt=(%x,%x|%x,%x) bpa=%llx nb=%llx\n",
                       sec, dci, ep[0], ep[1], ep[4], ep[5], dq, nextPa, t2, t3, n2, n3, n2b, n3b, npa, nb0);
              }
              // Print captured full 16-byte DMA payloads of usb2-mp EP1 IN (d3) / EP3 IN (d7) completions
              uint32_t inTot = g_mpInCount;
              if (inTot > 0u) {
                uint32_t inCnt = inTot < 4u ? inTot : 4u;
                for (uint32_t k = 0; k < inCnt; ++k) {
                  const MpInRec &mr = g_mpInLog[(inTot - inCnt + k) % 8u];
                  printf("[USB-MP-IN #%u] d%u cc=%u len=%u rem=%u trb=%llx data=%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
                         inTot - inCnt + k + 1u, mr.ep, mr.cc, mr.len, mr.rem, mr.trbPa,
                         mr.data[0], mr.data[1], mr.data[2], mr.data[3], mr.data[4], mr.data[5], mr.data[6], mr.data[7],
                         mr.data[8], mr.data[9], mr.data[10], mr.data[11], mr.data[12], mr.data[13], mr.data[14], mr.data[15]);
                }
              }
              // Dump last 12 events in active Transfer Event Ring (ER1 if multi-IM, else ER0 in single-IM0 mode!)
              uint64_t erst1 = (uint64_t)rd32(v, ro + 0x50u) | ((uint64_t)rd32(v, ro + 0x54u) << 32);
              uint64_t erst0 = (uint64_t)rd32(v, ro + 0x30u) | ((uint64_t)rd32(v, ro + 0x34u) << 32);
              bool useEr1 = validPa(erst1) && validPa(er1 & ~0xfULL);
              uint64_t useErst = useEr1 ? erst1 : erst0;
              uint64_t useErPtr = (useEr1 ? er1 : er0) & ~0xfULL;
              if (validPa(useErst)) {
                const uint64_t *e1 = reinterpret_cast<const uint64_t *>(phystokv(useErst));
                uint64_t ev1Base = e1[0];
                uint32_t ev1Sz = (uint32_t)(e1[1] & 0xffffu);
                uint64_t er1Ptr = useErPtr;
                if (validPa(ev1Base) && ev1Sz >= 16u && ev1Sz <= 4096u &&
                    er1Ptr >= ev1Base && er1Ptr < ev1Base + (uint64_t)ev1Sz * 16ULL) {
                  uint32_t cur = (uint32_t)((er1Ptr - ev1Base) >> 4);
                  const uint32_t *ev = reinterpret_cast<const uint32_t *>(phystokv(ev1Base));
                  uint32_t cnt = cur < 12u ? cur : 12u;
                  uint32_t start = (cur + ev1Sz - cnt) % ev1Sz;
                  char ebuf[180];
                  size_t ep2 = 0;
                  ebuf[0] = '\0';
                  for (uint32_t k = 0; k < cnt && ep2 + 18 < sizeof(ebuf); ++k) {
                    uint32_t idx = (start + k) % ev1Sz;
                    uint32_t stw = ev[idx * 4 + 2], cw = ev[idx * 4 + 3];
                    uint32_t ty = (cw >> 10) & 0x3fu;
                    uint32_t cc = (stw >> 24) & 0xffu;
                    uint32_t rem = stw & 0xffffffu;
                    uint32_t slId = (cw >> 24) & 0xffu;
                    uint32_t epId = (cw >> 16) & 0x1fu;
                    int n = snprintf(ebuf + ep2, sizeof(ebuf) - ep2, "%s%u:%u@%u.%u(%u)",
                                     ep2 ? " " : "", ty, cc, slId, epId, rem);
                    if (n > 0) ep2 += (size_t)n;
                  }
                  printf("[USB-PROBE +%ds] usb2-mp ER%u(cur=%u): %s\n", sec, useEr1 ? 1u : 0u, cur, ep2 ? ebuf : "empty");
                  // Also decode the actual EP0 SETUP packets & EP4 OUT (d8) payloads referenced by ER1!
                  char sbuf2[200], obuf2[160];
                  size_t sp2 = 0, op2 = 0;
                  sbuf2[0] = '\0'; obuf2[0] = '\0';
                  uint32_t allCnt = cur < 32u ? cur : 32u;
                  uint32_t allStart = (cur + ev1Sz - allCnt) % ev1Sz;
                  for (uint32_t k = 0; k < allCnt; ++k) {
                    uint32_t idx = (allStart + k) % ev1Sz;
                    uint64_t tpa = (uint64_t)ev[idx * 4 + 0] | ((uint64_t)ev[idx * 4 + 1] << 32);
                    uint32_t cw = ev[idx * 4 + 3];
                    uint32_t epId = (cw >> 16) & 0x1fu;
                    if (!validPa(tpa)) continue;
                    if (epId == 1u && sp2 + 20 < sizeof(sbuf2)) {
                      // Walk back 1..2 TRBs from Status Stage (type=4) to find Setup Stage TRB (type=2)
                      for (uint64_t back = 16ULL; back <= 32ULL; back += 16ULL) {
                        if (tpa < back || !validPa(tpa - back)) continue;
                        const uint32_t *stTrb = reinterpret_cast<const uint32_t *>(phystokv(tpa - back));
                        if (((stTrb[3] >> 10) & 0x3fu) == 2u) {
                          int n = snprintf(sbuf2 + sp2, sizeof(sbuf2) - sp2, "%s%08x:%08x",
                                           sp2 ? " " : "", stTrb[0], stTrb[1]);
                          if (n > 0) sp2 += (size_t)n;
                          break;
                        }
                      }
                    } else if ((epId == 8u || epId == 3u) && op2 + 24 < sizeof(obuf2)) {
                      const uint32_t *nt = reinterpret_cast<const uint32_t *>(phystokv(tpa));
                      uint64_t bpa = (uint64_t)nt[0] | ((uint64_t)nt[1] << 32);
                      uint32_t blen = nt[2] & 0x1ffffu;
                      if (validPa(bpa)) {
                        const uint8_t *bp = reinterpret_cast<const uint8_t *>(phystokv(bpa));
                        int n = snprintf(obuf2 + op2, sizeof(obuf2) - op2, "%sd%u(%u):%02x%02x%02x%02x%02x%02x",
                                         op2 ? " " : "", epId, blen, bp[0], bp[1], bp[2], bp[3], bp[4], bp[5]);
                        if (n > 0) op2 += (size_t)n;
                      }
                    }
                  }
                  if (sbuf2[0]) printf("[USB-PROBE +%ds] usb2-mp EP0-SETUP: %s\n", sec, sbuf2);
                  if (obuf2[0]) printf("[USB-PROBE +%ds] usb2-mp D3/D8-DATA: %s\n", sec, obuf2);
                  uint32_t e0Cnt = g_mpEp0Count;
                  if (e0Cnt > 0u) {
                    char a0[240] = "", a1[240] = "";
                    size_t p0 = 0, p1 = 0;
                    for (uint32_t k = 0; k < e0Cnt && k < 24u; ++k) {
                      char *dst = (k < 12u) ? a0 : a1;
                      size_t &dp = (k < 12u) ? p0 : p1;
                      if (dp + 22 < 240u) {
                        int n = snprintf(dst + dp, 240u - dp, "%s%08x:%08x",
                                         dp ? " " : "", g_mpEp0Log[k].w0, g_mpEp0Log[k].w1);
                        if (n > 0) dp += (size_t)n;
                      }
                    }
                    printf("[USB-PROBE +%ds] usb2-mp EP0-ALL(%u)[0..11]: %s\n", sec, e0Cnt, a0);
                    if (a1[0]) printf("[USB-PROBE +%ds] usb2-mp EP0-ALL(%u)[12..23]: %s\n", sec, e0Cnt, a1);
                  }
                }
              }
            }
          }
        }
        // Always dump the most recent 6 failed TRBs / Slot>=5 AddressDevice events from the ring buffer
        uint32_t etot = g_ctrl[i].errTotal;
        uint32_t ecnt = etot < 6u ? etot : 6u;
        for (uint32_t k = 0; k < ecnt; ++k) {
          uint32_t idx = (etot - ecnt + k) % 6u;
          const XhciErrRec &r = g_ctrl[i].errRing[idx];
          printf("[XHCI-ERR #%u] %s EV%u ty=%u cc=%u sl=%u ep=%u rem=%u t3=%x SL=(%x,%x,%x,%x) EP=(%x,%x) d0=%llx\n",
                 etot - ecnt + k + 1u, kCtrls[i].name, r.ring, r.ty, r.cc, r.sl, r.ep, r.rem,
                 r.t3, r.sw0, r.sw1, r.sw2, r.sw3, r.ew0, r.ew1, r.d0);
        }
      }
    }
    // Read-only usb2-mp PHY / GCC / QSCRATCH / SPMI LDO snapshot — ONLY capture AFTER usb2-mp has started!
    static bool s_mpProbed = false;
    static uint32_t s_clkRef[4] = {}, s_bcr[4] = {}, s_mpClk[2] = {}, s_gpio26[2] = {};
    static uint32_t s_gccMp[9] = {}, s_gccU1[7] = {};
    static uint32_t s_phyExt[2][8] = {}; // [0=u1-ref, 1=mp-h2]: 40,5c,6c,70,74,78,94,a0
    static uint32_t s_ldoSnap[5][4] = {}; // [l6d,l8c,l2d,l1c,l13c]: [apid,type,st1,en]
    static char s_qscHi[160] = "", s_qscU1[160] = "";
    if (!s_mpProbed && g_ctrl[0].started) {
      s_mpProbed = true;
      Region qm = {};
      if (mapRegion(qm, 0x0A4F8800ULL, 0x400)) {
        size_t qp = 0;
        for (uint32_t off = 0x1c0u; off < 0x260u && qp + 16 < sizeof(s_qscHi); off += 4u) {
          uint32_t val = rd32(qm.va, off);
          if (val) {
            int n = snprintf(s_qscHi + qp, sizeof(s_qscHi) - qp, "%s%x=%x", qp ? " " : "", off, val);
            if (n > 0) qp += (size_t)n;
          }
        }
        qm.map->release();
      }
      Region qu1 = {};
      if (mapRegion(qu1, 0x0A8F8800ULL, 0x400)) {
        size_t qp = 0;
        for (uint32_t off = 0; off < 0x90u && qp + 16 < sizeof(s_qscU1); off += 4u) {
          uint32_t val = rd32(qu1.va, off);
          if (val) {
            int n = snprintf(s_qscU1 + qp, sizeof(s_qscU1) - qp, "%s%x=%x", qp ? " " : "", off, val);
            if (n > 0) qp += (size_t)n;
          }
        }
        qu1.map->release();
      }
      Region gcc = {};
      if (mapRegion(gcc, kGccBase, kGccSize)) {
        for (unsigned k = 0; k < 4; ++k) {
          s_clkRef[k] = rd32(gcc.va, 0x8c044u + 4u * k);
          s_bcr[k] = rd32(gcc.va, 0x12008u + 4u * k);
        }
        s_mpClk[0] = rd32(gcc.va, 0xab018u); // sleep_clk
        s_mpClk[1] = rd32(gcc.va, 0xab01cu); // mock_utmi_clk
        static const uint32_t kMpOff[9] = {0xab010u, 0xab020u, 0xab024u, 0xab038u, 0xab03cu, 0xab050u, 0xab060u, 0xab084u, 0xab088u};
        static const uint32_t kU1Off[7] = {0x10010u, 0x10020u, 0x10024u, 0x10038u, 0x1003cu, 0x10050u, 0x10084u};
        for (unsigned k = 0; k < 9; ++k) s_gccMp[k] = rd32(gcc.va, kMpOff[k]);
        for (unsigned k = 0; k < 7; ++k) s_gccU1[k] = rd32(gcc.va, kU1Off[k]);
        gcc.map->release();
      }
      Region tlmm = {};
      if (mapRegion(tlmm, 0x0F100000ULL + 26ULL * 0x1000ULL, 0x1000)) {
        s_gpio26[0] = rd32(tlmm.va, 0x00);
        s_gpio26[1] = rd32(tlmm.va, 0x04);
        tlmm.map->release();
      }
      static const uint64_t kExtPa[2] = {0x08902000ULL, 0x088E9000ULL};
      static const uint32_t kExtOff[8] = {0x40u, 0x5cu, 0x6cu, 0x70u, 0x74u, 0x78u, 0x94u, 0xa0u};
      for (unsigned p = 0; p < 2; ++p) {
        Region pm = {};
        if (mapRegion(pm, kExtPa[p], 0x400)) {
          for (unsigned k = 0; k < 8; ++k) s_phyExt[p][k] = rd32(pm.va, kExtOff[k]) & 0xffu;
          pm.map->release();
        }
      }
      // Read actual PMIC LDO status over SPMI Observer for usb_2_hsphy2 rails (l6d,l8c,l2d) & usb_1_hsphy refs (l1c,l13c)
      static const uint32_t kLdoPpid[5] = {0x345u, 0x247u, 0x341u, 0x240u, 0x24cu};
      for (unsigned k = 0; k < 5; ++k) {
        int ap = gaokun_spmi::findApid(kLdoPpid[k]);
        s_ldoSnap[k][0] = (ap >= 0) ? (uint32_t)ap : 0xffffu;
        if (ap >= 0) {
          uint8_t b = 0;
          if (gaokun_spmi::readObs8(ap, 0x04, &b) == 0) s_ldoSnap[k][1] = b;
          if (gaokun_spmi::readObs8(ap, 0x08, &b) == 0) s_ldoSnap[k][2] = b;
          if (gaokun_spmi::readObs8(ap, 0x46, &b) == 0) s_ldoSnap[k][3] = b;
        }
      }
    }
    if (sec <= 30) {
      printf("[USB2-MP +%ds] RPMH v%u.%u l10d=%x(%d:%x,%x,%x) l8c=%x(%d:%x,%x,%x) l2d=%x(%d:%x,%x,%x) clkRef=(%x,%x,%x,%x)\n",
             sec, g_ctrl[0].rpmhVer >> 8, g_ctrl[0].rpmhVer & 0xffu,
             g_ctrl[0].rpmhL10dAddr, g_ctrl[0].rpmhL10dRc, g_ctrl[0].rpmhDiag[0][0], g_ctrl[0].rpmhDiag[0][1], g_ctrl[0].rpmhDiag[0][2],
             g_ctrl[0].rpmhL8cAddr, g_ctrl[0].rpmhL8cRc, g_ctrl[0].rpmhDiag[1][0], g_ctrl[0].rpmhDiag[1][1], g_ctrl[0].rpmhDiag[1][2],
             g_ctrl[0].rpmhL2dAddr, g_ctrl[0].rpmhL2dRc, g_ctrl[0].rpmhDiag[2][0], g_ctrl[0].rpmhDiag[2][1], g_ctrl[0].rpmhDiag[2][2],
             s_clkRef[0], s_clkRef[1], s_clkRef[2], s_clkRef[3]);
      printf("[USB2-MP +%ds] QSC-MP=(8:%x,10:%x,30:%x) GCC-MP=(%x,%x,%x,%x,%x,%x,%x,%x,%x)\n",
             sec, g_ctrl[0].qscGen, g_ctrl[0].qscHs, g_ctrl[0].qscSs,
             s_gccMp[0], s_gccMp[1], s_gccMp[2], s_gccMp[3], s_gccMp[4], s_gccMp[5], s_gccMp[6], s_gccMp[7], s_gccMp[8]);
    }
    (void)s_ldoSnap; (void)s_phyExt; (void)s_gccU1; (void)s_qscHi; (void)s_qscU1;
    (void)s_clkRef; (void)s_bcr; (void)s_mpClk; (void)s_gpio26;
  }
  if (!g_usbVerbose) return;
  if (g_smmuIdr0 || g_smmuIdr1) {
    uint32_t gfsr = g_smmu.va ? rd32(g_smmu.va, 0x48) : g_smmuGfsr;
    uint32_t synr1 = g_smmu.va ? rd32(g_smmu.va, 0x54) : g_smmuGfsynr1;
    uint32_t cbfsr = (g_smmu.va && g_smmuCbOff) ? rd32(g_smmu.va, g_smmuCbOff + 0x58) : 0;
    uint64_t cbfar = (g_smmu.va && g_smmuCbOff)
        ? ((uint64_t)rd32(g_smmu.va, g_smmuCbOff + 0x60) | ((uint64_t)rd32(g_smmu.va, g_smmuCbOff + 0x64) << 32))
        : 0;
    printf("[GAOKUN-DIAG +%ds] SMMU: idr2=0x%x b=%d/%u origS2=(%x,%x,%x) gfsr=0x%x synr1=0x%x cbfsr=0x%x cbfar=0x%llx\n",
           sec, g_smmuIdr2, g_smmuBank, g_smmuBanks,
           g_smmuOrigS2cr[0], g_smmuOrigS2cr[1], g_smmuOrigS2cr[2], gfsr, synr1, cbfsr, cbfar);
    // Also inspect original UEFI bank 6 SCTLR/TTBR0/FSR if present
    if (g_smmu.va && g_smmuPages) {
      uint32_t b6Off = (g_smmuPages + 6u) * g_smmuPageSize;
      uint32_t b6Sctlr = rd32(g_smmu.va, b6Off + 0x00);
      uint32_t b6Fsr = rd32(g_smmu.va, b6Off + 0x58);
      uint64_t b6Ttbr0 = (uint64_t)rd32(g_smmu.va, b6Off + 0x20) | ((uint64_t)rd32(g_smmu.va, b6Off + 0x24) << 32);
      printf("[GAOKUN-DIAG +%ds] SMMU-B6: sctlr=0x%x ttbr0=0x%llx fsr=0x%x\n", sec, b6Sctlr, b6Ttbr0, b6Fsr);
    }
  }
  for (unsigned i = 0; i < 3; ++i) {
    if (g_ctrl[i].started && g_ctrl[i].peekMap.va) {
      volatile uint32_t *v = g_ctrl[i].peekMap.va;
      uint32_t cl = g_ctrl[i].capLen, ro = g_ctrl[i].rtsOff;
      if (cl + 0x420 > 0xD000 || ro + 0x60 > 0xD000) continue;
      uint32_t cmd = rd32(v, cl + 0x00), sts = rd32(v, cl + 0x04);
      uint64_t crcr = (uint64_t)rd32(v, cl + 0x18) | ((uint64_t)rd32(v, cl + 0x1c) << 32);
      uint64_t dcba = (uint64_t)rd32(v, cl + 0x30) | ((uint64_t)rd32(v, cl + 0x34) << 32);
      uint32_t iman = rd32(v, ro + 0x20);
      uint64_t erstba = (uint64_t)rd32(v, ro + 0x30) | ((uint64_t)rd32(v, ro + 0x34) << 32);
      uint64_t erdp = (uint64_t)rd32(v, ro + 0x38) | ((uint64_t)rd32(v, ro + 0x3c) << 32);
      uint32_t iman1 = rd32(v, ro + 0x40);
      uint64_t erstba1 = (uint64_t)rd32(v, ro + 0x50) | ((uint64_t)rd32(v, ro + 0x54) << 32);
      uint64_t erdp1 = (uint64_t)rd32(v, ro + 0x58) | ((uint64_t)rd32(v, ro + 0x5c) << 32);
      uint32_t p0 = rd32(v, cl + 0x400), p1 = rd32(v, cl + 0x410);
      if (i == 0) {
        uint32_t p2 = rd32(v, cl + 0x420), p3 = rd32(v, cl + 0x430), p4 = rd32(v, cl + 0x440), p5 = rd32(v, cl + 0x450);
        printf("[GAOKUN-DIAG +%ds] %s LIVE(hcs1=%x): cmd=%x sts=%x dcba=%llx im0=%x er0=%llx p=(%x,%x,%x,%x,%x,%x)\n",
               sec, kCtrls[i].name, g_ctrl[i].hcsparams1, cmd, sts, dcba, iman, erdp, p0, p1, p2, p3, p4, p5);
      } else {
        printf("[GAOKUN-DIAG +%ds] %s LIVE(hcs1=%x): cmd=%x sts=%x dcba=%llx im0=%x er0=%llx im1=%x er1=%llx p=(%x,%x)\n",
               sec, kCtrls[i].name, g_ctrl[i].hcsparams1, cmd, sts, dcba, iman, erdp, iman1, erdp1, p0, p1);
      }
      // Dump recent Event Ring 0 & 1 TRBs and Slot 1 Device Context
      auto validPa = [](uint64_t pa) -> bool {
        return pa >= 0x80000000ULL && pa < 0x800000000ULL && (pa & 0xfULL) == 0;
      };
      auto dumpEv = [&](const char *tag, uint64_t eba) {
        if (!validPa(eba)) return;
        const uint64_t *erst = reinterpret_cast<const uint64_t *>(phystokv(eba));
        uint64_t evBase = erst[0];
        if (!validPa(evBase)) return;
        const uint32_t *ev = reinterpret_cast<const uint32_t *>(phystokv(evBase));
        char ebuf[160];
        size_t ep = 0;
        ebuf[0] = '\0';
        for (unsigned k = 0; k < 12 && ep + 14 < sizeof(ebuf); ++k) {
          uint32_t stw = ev[k * 4 + 2], cw = ev[k * 4 + 3];
          uint32_t ty = (cw >> 10) & 0x3fu;
          if (!ty) break;
          uint32_t cc = (stw >> 24) & 0xffu;
          uint32_t sl = (cw >> 24) & 0xffu;
          uint32_t id = (cw >> 16) & 0x1fu;
          int n = snprintf(ebuf + ep, sizeof(ebuf) - ep, "%s%u:%u@%u.%u", ep ? " " : "", ty, cc, sl, id);
          if (n > 0) ep += (size_t)n;
        }
        printf("[GAOKUN-DIAG +%ds] %s %s: %s\n", sec, kCtrls[i].name, tag, ep ? ebuf : "empty");
      };
      dumpEv("EV0", erstba);
      dumpEv("EV1", erstba1);
      if (i == 2 && g_wrLogCount > 0) {
        uint32_t cnt = g_wrLogCount < 24u ? g_wrLogCount : 24u;
        char wbuf[200];
        size_t wp = 0;
        wbuf[0] = '\0';
        for (unsigned k = 0; k < cnt && wp + 22 < sizeof(wbuf); ++k) {
          int n = snprintf(wbuf + wp, sizeof(wbuf) - wp, "%s%x=%x/%x", wp ? " " : "",
                           g_wrLog[k].off, g_wrLog[k].val, g_wrLog[k].post);
          if (n > 0) wp += (size_t)n;
        }
        printf("[GAOKUN-DIAG +%ds] usb1-c1 WR(%u): %s\n", sec, g_wrLogCount, wbuf);
      }
      if (validPa(dcba)) {
        const uint64_t *dc = reinterpret_cast<const uint64_t *>(phystokv(dcba));
        uint64_t s1 = dc[1];
        if (validPa(s1)) {
          const uint32_t *ctx = reinterpret_cast<const uint32_t *>(phystokv(s1));
          unsigned stride = (g_ctrl[i].hcc1 & 4u) ? 16u : 8u; // 64B vs 32B context
          const uint32_t *ep0 = ctx + stride;
          uint64_t deqRaw = (uint64_t)ep0[2] | ((uint64_t)ep0[3] << 32);
          uint64_t deq = deqRaw & ~0xfULL;
          printf("[GAOKUN-DIAG +%ds] %s S1(pa=%llx): sl=(%x,%x,%x,%x) ep0=(%x,%x,deq=%llx)\n",
                 sec, kCtrls[i].name, s1, ctx[0], ctx[1], ctx[2], ctx[3], ep0[0], ep0[1], deqRaw);
          if (validPa(deq)) {
            const uint32_t *trb = reinterpret_cast<const uint32_t *>(phystokv(deq));
            uint64_t dpa = (uint64_t)trb[4] | ((uint64_t)trb[5] << 32);
            uint64_t dbuf0 = validPa(dpa) ? *reinterpret_cast<const uint64_t *>(phystokv(dpa)) : 0ULL;
            printf("[GAOKUN-DIAG +%ds] %s TRB0=(%x,%x,%x,%x) TRB1=(%x,%x,%x,%x) TRB2=(%x,%x,%x,%x) d0=%llx\n",
                   sec, kCtrls[i].name, trb[0], trb[1], trb[2], trb[3],
                   trb[4], trb[5], trb[6], trb[7], trb[8], trb[9], trb[10], trb[11], dbuf0);
          }
        }
      }
      (void)crcr;
    }
  }
}
