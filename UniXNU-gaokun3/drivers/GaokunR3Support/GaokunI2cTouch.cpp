// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunI2cTouch.cpp:
// 1) NativeHidInput (IOHIDDevice) probe + auto-Home unlock + digitizer usage pair guard
// 2) Qualcomm SC8280XP GENI I2C4 (0x00990000) Microsoft I2C-HID touchscreen (0x4f, GPIO 175) driver

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void native_hid_static_init(void) __asm__("__GLOBAL__sub_I_NativeHidInput.cpp");
extern "C" IOService *native_hid_input_allocate(void);
extern "C" IOService *native_hid_touch_allocate(void);
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" volatile uint32_t native_legacy_transfer_calls;
extern "C" volatile uint32_t native_touch_edge_stats[4];
extern "C" void gaokun_usb_diag_print(int);
extern "C" void gaokun_buttons_diag_print(int);
extern "C" void gaokun_rtc_diag_print(int);
extern "C" void gaokun_epss_diag_print(int);
extern "C" void gaokun_ec_diag_print(int);
extern "C" void gaokun_orientation_ensure_started(void);
extern "C" void gaokun_orientation_diag_print(int);
extern "C" void gaokun_slpi_diag_print(int);
extern "C" void gaokun_adsp_diag_print(int);
extern "C" void gaokun_audio_diag_print(int);
extern "C" void gaokun_backlight_diag_print(int);
extern "C" void gaokun_als_diag_print(int);
extern "C" uint32_t gaokun_bl_is_off(void);
extern "C" uint32_t gaokun_ec_is_lid_open(void);

// ============================================================================
// PART 1: NativeHidInput Probe & Seqlock Bridge
// ============================================================================
extern "C" {
volatile uint32_t native_touch_seq = 0;
volatile uint32_t native_touch_count = 0;
volatile uint32_t native_touch_hid_reports = 0;
volatile int native_touch_xs[12] = {};
volatile int native_touch_ys[12] = {};
volatile int native_touch_ids[12] = {};

static void (*g_touch_sink)(void *) = nullptr;
static void *g_touch_sink_ctx = nullptr;

void native_touch_set_sink(void (*fn)(void *), void *ctx) {
  g_touch_sink_ctx = ctx;
  __asm__ volatile("dmb ish" ::: "memory");
  g_touch_sink = fn;
}

volatile uint32_t native_hid_stage = 0, native_hid_resource_found = 0;
volatile int native_hid_load_status = -1, native_hid_matching_load_status = -1;
volatile int native_hid_input_meta_status = -1;
volatile uint64_t native_hid_input_object = 0;
volatile uint32_t native_hid_input_events[8] = {};
volatile int native_hid_input_results[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
volatile uint32_t native_hid_input_command = 0;

static unsigned g_auto_configured = 0, g_auto_first = 0, g_auto_count = 1, g_auto_interval = 20, g_auto_sent = 0;
static uint64_t g_auto_next = 0, g_auto_freq = 0;

static uint64_t counterNow(void) {
  uint64_t v;
  __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(v));
  return v;
}

bool native_hid_input_requested(void) {
  if (native_legacy_transfer_calls < 1) return false;
  if (!g_auto_configured) {
    g_auto_configured = 1;
    g_auto_first = 0;
    g_auto_count = 1;
    g_auto_interval = 20;
    PE_parse_boot_argn("offline-hid-auto-home", &g_auto_first, sizeof(g_auto_first));
    PE_parse_boot_argn("offline-hid-auto-home-count", &g_auto_count, sizeof(g_auto_count));
    PE_parse_boot_argn("offline-hid-auto-home-interval", &g_auto_interval, sizeof(g_auto_interval));
    if (g_auto_count > 16) g_auto_count = 16;
    if (g_auto_interval < 5) g_auto_interval = 5;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(g_auto_freq));
    if (g_auto_first && g_auto_freq) {
      g_auto_next = counterNow() + (uint64_t)g_auto_first * g_auto_freq;
    }
  }
  if (g_auto_first && g_auto_freq && g_auto_sent < g_auto_count && counterNow() >= g_auto_next) {
    ++g_auto_sent;
    g_auto_next += (uint64_t)g_auto_interval * g_auto_freq;
    return true;
  }
  if (native_hid_input_command != 1) return false;
  native_hid_input_command = 0;
  return true;
}

static IORegistryEntry *findEventDriver(IORegistryEntry *parent, unsigned depth) {
  if (!depth) return nullptr;
  OSIterator *it = parent->getChildIterator(gIOServicePlane);
  if (!it) return nullptr;
  IORegistryEntry *found = nullptr;
  while (OSObject *child = it->getNextObject()) {
    IORegistryEntry *entry = OSDynamicCast(IORegistryEntry, child);
    if (!entry) continue;
    if (entry->metaCast("IOHIDEventDriver")) { found = entry; break; }
    if ((found = findEventDriver(entry, depth - 1))) break;
  }
  it->release();
  return found;
}

static bool hasDigitizerPair(IORegistryEntry *driver) {
  OSObject *pageVal = driver->copyProperty("PrimaryUsagePage");
  OSObject *usageVal = driver->copyProperty("PrimaryUsage");
  OSNumber *page = OSDynamicCast(OSNumber, pageVal);
  OSNumber *usage = OSDynamicCast(OSNumber, usageVal);
  bool paired = page && usage && page->unsigned32BitValue() == 0x0d && usage->unsigned32BitValue() == 4;
  OSSafeReleaseNULL(usageVal);
  OSSafeReleaseNULL(pageVal);
  return paired;
}

static void publishDigitizer(IORegistryEntry *driver) {
  driver->setProperty("Built-In", kOSBooleanTrue);
  driver->setProperty("DisplayIntegrated", kOSBooleanTrue);
  driver->setProperty("PrimaryUsagePage", (unsigned long long)0x0d, 32);
  driver->setProperty("PrimaryUsage", (unsigned long long)4, 32);
  if (IORegistryEntry *iface = driver->getParentEntry(gIOServicePlane)) {
    iface->setProperty("Built-In", kOSBooleanTrue);
    iface->setProperty("DisplayIntegrated", kOSBooleanTrue);
    iface->setProperty("PrimaryUsagePage", (unsigned long long)0x0d, 32);
    iface->setProperty("PrimaryUsage", (unsigned long long)4, 32);
  }
}

static void digitizerPairGuard(void *context, wait_result_t) {
  IORegistryEntry *device = static_cast<IORegistryEntry *>(context);
  unsigned stopAt = 180000;
  for (unsigned ms = 0; ms < stopAt; ms += 4) {
    if (IORegistryEntry *driver = findEventDriver(device, 4)) {
      if (device->getProperty("Built-In") && !hasDigitizerPair(driver)) {
        publishDigitizer(driver);
      }
      IOService *svc = OSDynamicCast(IOService, driver);
      if (stopAt == 180000 && svc && (svc->getState() & kIOServiceRegisteredState) && ms + 10000 < stopAt) {
        stopAt = ms + 10000;
      }
    }
    IOSleep(4);
  }
}

void native_hid_live_checkpoint(IOService *device) {
  if (IORegistryEntry *driver = findEventDriver(device, 4)) {
    static IORegistryEntry *publishedFor = nullptr;
    if (device->getProperty("Built-In") && (publishedFor != driver || !hasDigitizerPair(driver))) {
      publishedFor = driver;
      publishDigitizer(driver);
    }
  }
}

void native_hid_input_observed(unsigned event, int result) {
  if (event < 8) {
    native_hid_input_events[event] = native_hid_input_events[event] + 1;
    native_hid_input_results[event] = result;
  }
}

void native_hid_input_probe(void) {
  unsigned enabled = 0;
  if (!PE_parse_boot_argn("offline-hid-input", &enabled, sizeof(enabled)) || enabled != 1) return;
  if (native_hid_stage) return;
  native_hid_stage = 1;
  native_hid_load_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
  if (!native_hid_load_status) {
    native_hid_matching_load_status = OSKext::loadKextWithIdentifier(
        "com.apple.iokit.IOHIDEventDriver", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
    (void)OSKext::loadKextWithIdentifier(
        "com.apple.iokit.IOHIDEventDriverSafeBoot", true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
  }
  native_hid_stage = 2;
  const OSSymbol *sym = OSSymbol::withCString("IOHIDDevice");
  const OSMetaClass *meta = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
  uint32_t devSize = meta ? meta->getClassSize() : 0;
  OSSafeReleaseNULL(sym);

  if (native_hid_load_status == 0) {
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    native_hid_resource_found = resource != nullptr;
    unsigned sendHome = 0;
    PE_parse_boot_argn("offline-hid-home", &sendHome, sizeof(sendHome));
    if (resource && sendHome == 1 && devSize == 208) {
      void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
      if (handle) {
        native_hid_static_init();
        native_hid_input_meta_status = OSMetaClass::postModLoad(handle);
        if (!native_hid_input_meta_status) {
          IOService *device = native_hid_input_allocate();
          native_hid_input_object = (uintptr_t)device;
          bool valid = device && device->metaCast("IOHIDDevice") && device->init();
          bool attached = valid && device->attach(resource);
          bool started = attached && device->start(resource);
          if (!started) {
            if (attached) device->detach(resource);
            OSSafeReleaseNULL(device);
            native_hid_input_object = 0;
            printf("GaokunHID: NativeHidInput FAILED start (valid=%d att=%d)\n", valid ? 1 : 0, attached ? 1 : 0);
          } else {
            thread_t guard = nullptr;
            if (kernel_thread_start(digitizerPairGuard, device, &guard) == KERN_SUCCESS) thread_deallocate(guard);
            printf("GaokunHID: NativeHidInput PUBLISHED! (IOHIDDevice size=%u)\n", devSize);
            gaokun_orientation_ensure_started();
          }
        }
      }
    } else {
      printf("GaokunHID: skipped (res=%u home=%u devSize=%u)\n",
             native_hid_resource_found, sendHome, devSize);
    }
    OSSafeReleaseNULL(resource);
    OSSafeReleaseNULL(match);
  } else {
    printf("GaokunHID: IOHIDFamily load failed (%d)\n", native_hid_load_status);
  }
  native_hid_stage = 3;
}
} // extern "C"

// ============================================================================
// PART 2: Qualcomm SC8280XP GENI I2C4 (0x00990000) + I2C-HID Touch (0x4f)
// ============================================================================
namespace {

static constexpr uint64_t kGccBase      = 0x00100000ULL;
static constexpr uint64_t kGccSize      = 0x00060000ULL;
static constexpr uint32_t kGccGpll0Mode = 0x00000U;
static constexpr uint32_t kGccGpll0Vote = 0x52028U;
static constexpr uint32_t kGccQup0Vote  = 0x52008U;
static constexpr uint32_t kGccQup0Bits  = (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (1u << 14);
static constexpr uint32_t kGccQup0Halts[5] = {0x17004U, 0x17008U, 0x1700cU, 0x17014U, 0x17604U};

static constexpr uint64_t kTlmmBase     = 0x0F100000ULL;
static constexpr uint64_t kTlmmSize     = 0x000C0000ULL; // covers GPIO 0..191 (0x00000..0xBF000)
static constexpr uint32_t kTouchIntGpio = 175;
static constexpr uint32_t kTouchRstGpio = 99;

static constexpr uint64_t kI2c4Base     = 0x00990000ULL;
static constexpr uint64_t kI2c4Size     = 0x00004000ULL;
static constexpr uint8_t  kTouchAddr    = 0x4F;
static constexpr uint16_t kHidDescReg   = 0x0001;

// GENI SE registers
static constexpr uint32_t GENI_FORCE_DEFAULT_REG   = 0x020;
static constexpr uint32_t GENI_OUTPUT_CTRL         = 0x024;
static constexpr uint32_t SE_GENI_CGC_CTRL         = 0x028;
static constexpr uint32_t SE_GENI_STATUS           = 0x040;
static constexpr uint32_t GENI_SER_M_CLK_CFG       = 0x048;
static constexpr uint32_t GENI_IF_DISABLE_RO       = 0x064;
static constexpr uint32_t GENI_FW_REVISION_RO      = 0x068;
static constexpr uint32_t SE_GENI_CLK_SEL          = 0x07c;
static constexpr uint32_t SE_GENI_DMA_MODE_EN      = 0x258;
static constexpr uint32_t SE_GENI_TX_PACKING_CFG0  = 0x260;
static constexpr uint32_t SE_GENI_TX_PACKING_CFG1  = 0x264;
static constexpr uint32_t SE_I2C_TX_TRANS_LEN      = 0x26c;
static constexpr uint32_t SE_I2C_RX_TRANS_LEN      = 0x270;
static constexpr uint32_t SE_I2C_SCL_COUNTERS      = 0x278;
static constexpr uint32_t SE_GENI_RX_PACKING_CFG0  = 0x284;
static constexpr uint32_t SE_GENI_RX_PACKING_CFG1  = 0x288;
static constexpr uint32_t SE_GENI_M_CMD0           = 0x600;
static constexpr uint32_t SE_GENI_M_CMD_CTRL_REG   = 0x604;
static constexpr uint32_t SE_GENI_M_IRQ_STATUS     = 0x610;
static constexpr uint32_t SE_GENI_M_IRQ_EN         = 0x614;
static constexpr uint32_t SE_GENI_M_IRQ_CLEAR      = 0x618;
static constexpr uint32_t SE_GENI_S_IRQ_CLEAR      = 0x648;
static constexpr uint32_t SE_GENI_TX_FIFOn         = 0x700;
static constexpr uint32_t SE_GENI_RX_FIFOn         = 0x780;
static constexpr uint32_t SE_GENI_TX_FIFO_STATUS   = 0x800;
static constexpr uint32_t SE_GENI_RX_FIFO_STATUS   = 0x804;
static constexpr uint32_t SE_GENI_TX_WATERMARK_REG = 0x80c;
static constexpr uint32_t SE_GENI_RX_WATERMARK_REG = 0x810;
static constexpr uint32_t SE_GENI_RX_RFR_WM_REG    = 0x814;
static constexpr uint32_t SE_DMA_TX_IRQ_CLR        = 0xc44;
static constexpr uint32_t SE_DMA_RX_IRQ_CLR        = 0xd44;
static constexpr uint32_t SE_GSI_EVENT_EN          = 0xe18;
static constexpr uint32_t SE_IRQ_EN                = 0xe1c;
static constexpr uint32_t SE_HW_PARAM_0            = 0xe24;
static constexpr uint32_t SE_DMA_GENERAL_CFG       = 0xe30;

static constexpr uint32_t M_CMD_DONE       = (1u << 0);
static constexpr uint32_t M_CMD_OVERRUN    = (1u << 1);
static constexpr uint32_t M_ILLEGAL_CMD    = (1u << 2);
static constexpr uint32_t M_CMD_FAILURE    = (1u << 3);
static constexpr uint32_t M_CMD_CANCEL_DN  = (1u << 4);
static constexpr uint32_t M_CMD_ABORT_DN   = (1u << 5);
static constexpr uint32_t M_GP_IRQ_1       = (1u << 6);  // NACK
static constexpr uint32_t M_GP_IRQ_3       = (1u << 8);  // BUS_PROTO
static constexpr uint32_t M_GP_IRQ_4       = (1u << 9);  // ARB_LOST
static constexpr uint32_t M_RX_FIFO_WM     = (1u << 26);
static constexpr uint32_t M_RX_FIFO_LAST   = (1u << 27);
static constexpr uint32_t M_TX_FIFO_WM     = (1u << 30);
static constexpr uint32_t M_I2C_ERR_MASK   = M_CMD_OVERRUN | M_ILLEGAL_CMD | M_CMD_FAILURE | M_GP_IRQ_1 | M_GP_IRQ_3 | M_GP_IRQ_4;

static constexpr uint32_t I2C_OP_WRITE     = 1u;
static constexpr uint32_t I2C_OP_READ      = 2u;
static constexpr uint32_t I2C_STOP_STRETCH = (1u << 2);

struct GeniI2c {
  IOMemoryMap *gccMap = nullptr;
  IOMemoryMap *tlmmMap = nullptr;
  IOMemoryMap *seMap = nullptr;
  volatile uint32_t *gcc = nullptr;
  volatile uint32_t *tlmm = nullptr;
  volatile uint32_t *se = nullptr;
  uint32_t txFifoDepth = 16;

  static inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {
    uint32_t v = base[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
  }
  static inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st" ::: "memory");
    base[off >> 2] = v;
  }

  static IOMemoryMap *mapPhys(uint64_t addr, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(addr, size);
    if (!mem) return nullptr;
    IOMemoryMap *m = mem->map(kIOMapInhibitCache);
    mem->release();
    return m;
  }

  bool intLow() const {
    return (rd32(tlmm, kTouchIntGpio * 0x1000U + 0x4U) & 1u) == 0;
  }

  bool enableClocks(char *errBuf, size_t errCap) {
    // Vote GPLL0 first (feeds QUPv3 DFS levels) and wait for lock
    wr32(gcc, kGccGpll0Vote, rd32(gcc, kGccGpll0Vote) | 1u);
    for (int t = 0; t < 2000; ++t) {
      if (rd32(gcc, kGccGpll0Mode) & (1u << 31)) break;
      IODelay(10);
    }
    uint32_t cur = rd32(gcc, kGccQup0Vote);
    wr32(gcc, kGccQup0Vote, cur | kGccQup0Bits);
    for (int i = 0; i < 5; ++i) {
      bool ok = false;
      // Branches 0,1 (m_ahb, s_ahb) have hardware clock gating (HW_CTL bit 1):
      // when bit 1 is set, CLK_OFF stays 1 while idle and hardware wakes on access.
      bool allowHwcg = (i == 0 || i == 1);
      for (int t = 0; t < 1000; ++t) {
        uint32_t v = rd32(gcc, kGccQup0Halts[i]);
        if ((v & (1u << 31)) == 0 || (allowHwcg && (v & 2u))) { ok = true; break; }
        IODelay(10);
      }
      if (!ok) {
        uint32_t v = rd32(gcc, kGccQup0Halts[i]);
        snprintf(errBuf, errCap, "GCC halt[%d](0x%x)=0x%x vote=0x%x",
                 i, kGccQup0Halts[i], v, rd32(gcc, kGccQup0Vote));
        printf("GaokunTouch: %s\n", errBuf);
        return false;
      }
    }
    return true;
  }

  void configPacking8x4() {
    // 4 bytes packed per 32-bit FIFO word, MSB-first inside each byte (exact geni_se_config_packing(8,4,true,true,true))
    uint32_t cfg[4];
    for (uint32_t i = 0; i < 4; ++i) {
      uint32_t start = i * 8 + 7;
      cfg[i] = (start << 5) | (1u << 4) | (7u << 1);
    }
    cfg[3] |= 1u; // STOP
    uint32_t cfg0 = cfg[0] | (cfg[1] << 10);
    uint32_t cfg1 = cfg[2] | (cfg[3] << 10);
    wr32(se, SE_GENI_TX_PACKING_CFG0, cfg0);
    wr32(se, SE_GENI_TX_PACKING_CFG1, cfg1);
    wr32(se, SE_GENI_RX_PACKING_CFG0, cfg0);
    wr32(se, SE_GENI_RX_PACKING_CFG1, cfg1);
  }

  void cancelAbort() {
    wr32(se, SE_GENI_M_CMD_CTRL_REG, (1u << 2)); // CANCEL
    for (int t = 0; t < 2000; ++t) {
      uint32_t st = rd32(se, SE_GENI_M_IRQ_STATUS);
      if (st & (M_CMD_CANCEL_DN | M_CMD_DONE)) break;
      IODelay(10);
    }
    if (rd32(se, SE_GENI_STATUS) & 1u) {
      wr32(se, SE_GENI_M_CMD_CTRL_REG, (1u << 1)); // ABORT
      for (int t = 0; t < 2000; ++t) {
        if (rd32(se, SE_GENI_M_IRQ_STATUS) & M_CMD_ABORT_DN) break;
        IODelay(10);
      }
    }
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
  }

  bool init(char *errBuf, size_t errCap) {
    gccMap = mapPhys(kGccBase, kGccSize);
    tlmmMap = mapPhys(kTlmmBase, kTlmmSize);
    seMap = mapPhys(kI2c4Base, kI2c4Size);
    if (!gccMap || !tlmmMap || !seMap) {
      snprintf(errBuf, errCap, "MMIO map failed");
      printf("GaokunTouch: %s\n", errBuf);
      return false;
    }
    gcc = reinterpret_cast<volatile uint32_t *>(gccMap->getVirtualAddress());
    tlmm = reinterpret_cast<volatile uint32_t *>(tlmmMap->getVirtualAddress());
    se = reinterpret_cast<volatile uint32_t *>(seMap->getVirtualAddress());

    if (!enableClocks(errBuf, errCap)) return false;

    uint32_t fw = rd32(se, GENI_FW_REVISION_RO);
    uint32_t proto = (fw >> 8) & 0xff;
    uint32_t ifDis = rd32(se, GENI_IF_DISABLE_RO);
    uint32_t hwp0 = rd32(se, SE_HW_PARAM_0);
    uint32_t intIo = rd32(tlmm, kTouchIntGpio * 0x1000U + 0x4U);
    uint32_t rstIo = rd32(tlmm, kTouchRstGpio * 0x1000U + 0x4U);
    txFifoDepth = (hwp0 >> 16) & 0x3fu;
    if (txFifoDepth < 4) txFifoDepth = 16;

    printf("GaokunTouch: i2c4 fw=0x%x proto=%u ifDis=0x%x fifo=%u int175=%u rst99=%u\n",
           fw, proto, ifDis, txFifoDepth, intIo & 1u, rstIo & 1u);

    if (proto != 3) {
      snprintf(errBuf, errCap, "i2c4 bad proto=%u fw=0x%x ifDis=0x%x", proto, fw, ifDis);
      printf("GaokunTouch: %s\n", errBuf);
      return false;
    }

    // Ensure GPIO 171/172 are muxed to qup4 (func=1) if firmware left them as GPIO
    static const uint32_t i2cPins[2] = {171u, 172u};
    for (unsigned p = 0; p < 2; ++p) {
      uint32_t pin = i2cPins[p];
      uint32_t ctl = rd32(tlmm, pin * 0x1000U);
      if (((ctl >> 2) & 0xfu) != 1u) {
        wr32(tlmm, pin * 0x1000U, (1u << 2) | (7u << 6)); // func=qup4(1), 16mA, no-pull
      }
    }

    // Put SE into polled FIFO mode
    wr32(se, SE_GSI_EVENT_EN, 0);
    wr32(se, SE_IRQ_EN, 0);
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(se, SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
    wr32(se, SE_DMA_TX_IRQ_CLR, 0xffffffffu);
    wr32(se, SE_DMA_RX_IRQ_CLR, 0xffffffffu);
    wr32(se, SE_GENI_CGC_CTRL, rd32(se, SE_GENI_CGC_CTRL) | 0x7fu);
    wr32(se, SE_DMA_GENERAL_CFG, rd32(se, SE_DMA_GENERAL_CFG) | 0x0fu);
    wr32(se, GENI_OUTPUT_CTRL, 0x7fu);
    wr32(se, GENI_FORCE_DEFAULT_REG, 1u);
    wr32(se, 0x254U, 0); // SE_GENI_BYTE_GRAN = 0
    wr32(se, SE_GENI_DMA_MODE_EN, rd32(se, SE_GENI_DMA_MODE_EN) & ~1u);
    wr32(se, SE_GENI_RX_WATERMARK_REG, txFifoDepth > 3 ? txFifoDepth - 3 : 1);
    wr32(se, SE_GENI_RX_RFR_WM_REG, txFifoDepth > 2 ? txFifoDepth - 2 : 2);
    wr32(se, SE_GENI_M_IRQ_EN, M_CMD_DONE | M_I2C_ERR_MASK | M_RX_FIFO_WM | M_RX_FIFO_LAST | M_TX_FIFO_WM);
    configPacking8x4();

    // Configure 400 kHz at 19.2 MHz if UEFI didn't already set SCL counters
    uint32_t clkCfg = rd32(se, GENI_SER_M_CLK_CFG);
    uint32_t sclCnt = rd32(se, SE_I2C_SCL_COUNTERS);
    if ((clkCfg & 1u) == 0 || sclCnt == 0) {
      wr32(se, SE_GENI_CLK_SEL, 0);
      wr32(se, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
      wr32(se, SE_I2C_SCL_COUNTERS, (5u << 20) | (11u << 10) | 22u);
    }
    return true;
  }

  int xferWrite(uint8_t addr, const uint8_t *buf, uint32_t len, bool stretch) {
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(se, SE_I2C_TX_TRANS_LEN, len);
    uint32_t param = ((uint32_t)(addr & 0x7fu) << 9) | (stretch ? I2C_STOP_STRETCH : 0u);
    wr32(se, SE_GENI_M_CMD0, (I2C_OP_WRITE << 27) | param);

    uint32_t sent = 0;
    for (uint32_t iter = 0; iter < 50000; ++iter) {
      uint32_t st = rd32(se, SE_GENI_M_IRQ_STATUS);
      if (st & M_I2C_ERR_MASK) {
        wr32(se, SE_GENI_TX_WATERMARK_REG, 0);
        cancelAbort();
        return -(int)(st & M_I2C_ERR_MASK);
      }
      while (sent < len) {
        uint32_t txfs = rd32(se, SE_GENI_TX_FIFO_STATUS) & 0x0fffffffu;
        if (txfs >= txFifoDepth - 1) break;
        uint32_t w = 0;
        for (uint32_t b = 0; b < 4 && sent < len; ++b) {
          w |= (uint32_t)buf[sent++] << (8 * b);
        }
        wr32(se, SE_GENI_TX_FIFOn, w);
      }
      if (st & M_CMD_DONE) {
        wr32(se, SE_GENI_M_IRQ_CLEAR, st);
        return 0;
      }
      IODelay(5);
    }
    cancelAbort();
    return -110;
  }

  int xferRead(uint8_t addr, uint8_t *buf, uint32_t len) {
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(se, SE_I2C_RX_TRANS_LEN, len);
    uint32_t param = ((uint32_t)(addr & 0x7fu) << 9);
    wr32(se, SE_GENI_M_CMD0, (I2C_OP_READ << 27) | param);

    uint32_t got = 0;
    for (uint32_t iter = 0; iter < 50000; ++iter) {
      uint32_t st = rd32(se, SE_GENI_M_IRQ_STATUS);
      if (st & M_I2C_ERR_MASK) {
        cancelAbort();
        return -(int)(st & M_I2C_ERR_MASK);
      }
      uint32_t rxfs = rd32(se, SE_GENI_RX_FIFO_STATUS);
      uint32_t wc = rxfs & 0x01ffffffu;
      for (uint32_t j = 0; j < wc && got < len; ++j) {
        uint32_t w = rd32(se, SE_GENI_RX_FIFOn);
        for (uint32_t b = 0; b < 4 && got < len; ++b) {
          buf[got++] = (uint8_t)(w & 0xffu);
          w >>= 8;
        }
      }
      if (st & (M_RX_FIFO_WM | M_RX_FIFO_LAST)) {
        wr32(se, SE_GENI_M_IRQ_CLEAR, st & (M_RX_FIFO_WM | M_RX_FIFO_LAST));
      }
      if (st & M_CMD_DONE) {
        // Drain any trailing FIFO words
        rxfs = rd32(se, SE_GENI_RX_FIFO_STATUS);
        wc = rxfs & 0x01ffffffu;
        for (uint32_t j = 0; j < wc && got < len; ++j) {
          uint32_t w = rd32(se, SE_GENI_RX_FIFOn);
          for (uint32_t b = 0; b < 4 && got < len; ++b) {
            buf[got++] = (uint8_t)(w & 0xffu);
            w >>= 8;
          }
        }
        wr32(se, SE_GENI_M_IRQ_CLEAR, st);
        return (got == len) ? 0 : -5;
      }
      IODelay(5);
    }
    cancelAbort();
    return -110;
  }

  int writeRead(uint8_t addr, const uint8_t *wbuf, uint32_t wlen, uint8_t *rbuf, uint32_t rlen) {
    int r = xferWrite(addr, wbuf, wlen, true);
    if (r) return r;
    return xferRead(addr, rbuf, rlen);
  }
};

// ============================================================================
// Minimal HID Digitizer Report Descriptor Parser
// ============================================================================
struct BitField {
  uint16_t bitOff = 0;
  uint8_t bitSize = 0;
  bool valid = false;
  uint32_t maxVal = 0;
};

struct FingerSlot {
  BitField tip;
  BitField conf;
  BitField id;
  BitField x;
  BitField y;
};

struct TouchLayout {
  bool valid = false;
  uint8_t reportId = 0;
  uint32_t slotCount = 0;
  FingerSlot slots[10];
  BitField contactCount;
  uint32_t reportBytes = 0;
};

static uint32_t extractBits(const uint8_t *data, uint32_t byteLen, const BitField &f) {
  if (!f.valid || f.bitSize == 0 || f.bitSize > 32) return 0;
  uint32_t val = 0;
  for (uint8_t i = 0; i < f.bitSize; ++i) {
    uint32_t pos = f.bitOff + i;
    uint32_t byteIdx = pos >> 3;
    if (byteIdx >= byteLen) break;
    if ((data[byteIdx] >> (pos & 7)) & 1u) {
      val |= (1u << i);
    }
  }
  return val;
}

static bool parseTouchReportDescriptor(const uint8_t *desc, uint32_t len, TouchLayout &out) {
  out = TouchLayout{};
  uint32_t usagePage = 0, logicalMax = 0, repSize = 0, repCount = 0;
  uint8_t curReportId = 0;
  uint32_t bitOffByReport[256] = {};

  uint32_t localUsages[32] = {};
  uint32_t localUsageCount = 0;
  uint32_t localUsageMin = 0, localUsageMax = 0;
  bool hasUsageRange = false;

  int depth = 0;
  int touchAppDepth = -1;
  int fingerDepth = -1;
  int curSlot = -1;
  uint8_t touchReportId = 0;

  uint32_t i = 0;
  while (i < len) {
    uint8_t b0 = desc[i++];
    if (b0 == 0xFE) { // Long item
      if (i + 2 > len) break;
      uint8_t dsz = desc[i];
      i += 2 + dsz;
      continue;
    }
    uint8_t sizeCode = b0 & 3u;
    uint32_t dsz = (sizeCode == 3) ? 4u : sizeCode;
    if (i + dsz > len) break;
    uint32_t uval = 0;
    for (uint32_t k = 0; k < dsz; ++k) uval |= (uint32_t)desc[i + k] << (8 * k);
    i += dsz;

    uint8_t type = (b0 >> 2) & 3u;
    uint8_t tag = (b0 >> 4) & 0xfu;

    if (type == 1) { // Global
      switch (tag) {
        case 0x0: usagePage = uval; break;
        case 0x2: logicalMax = uval; break;
        case 0x7: repSize = uval; break;
        case 0x8: curReportId = (uint8_t)uval; break;
        case 0x9: repCount = uval; break;
        default: break;
      }
    } else if (type == 2) { // Local
      switch (tag) {
        case 0x0:
          if (localUsageCount < 32) {
            uint32_t full = (dsz == 4) ? uval : ((usagePage << 16) | (uval & 0xffffu));
            localUsages[localUsageCount++] = full;
          }
          break;
        case 0x1: localUsageMin = uval; hasUsageRange = true; break;
        case 0x2: localUsageMax = uval; hasUsageRange = true; break;
        default: break;
      }
    } else if (type == 0) { // Main
      if (tag == 0xA) { // Collection
        ++depth;
        uint32_t u0 = localUsageCount ? localUsages[0] : 0;
        if (touchAppDepth < 0 && u0 == 0x000D0004u) { // Digitizer: Touch Screen
          touchAppDepth = depth;
        } else if (touchAppDepth > 0 && fingerDepth < 0 && u0 == 0x000D0022u) { // Digitizer: Finger
          fingerDepth = depth;
          if (out.slotCount < 10) curSlot = (int)out.slotCount++;
          else curSlot = -1;
        }
      } else if (tag == 0xC) { // End Collection
        if (depth == fingerDepth) { fingerDepth = -1; curSlot = -1; }
        if (depth == touchAppDepth) { touchAppDepth = -1; }
        if (depth > 0) --depth;
      } else if (tag == 0x8) { // Input
        uint32_t &bitPos = bitOffByReport[curReportId];
        bool isConst = (uval & 1u) != 0;
        if (touchAppDepth > 0 && !isConst) {
          for (uint32_t idx = 0; idx < repCount; ++idx) {
            uint32_t usage = 0;
            if (localUsageCount > 0) {
              usage = localUsages[idx < localUsageCount ? idx : localUsageCount - 1];
            } else if (hasUsageRange) {
              uint32_t u = localUsageMin + idx;
              if (u > localUsageMax) u = localUsageMax;
              usage = (usagePage << 16) | (u & 0xffffu);
            }
            BitField bf;
            bf.bitOff = (uint16_t)(bitPos + idx * repSize);
            bf.bitSize = (uint8_t)repSize;
            bf.valid = true;
            bf.maxVal = logicalMax;
            if (curSlot >= 0) {
              if (!touchReportId && curReportId) touchReportId = curReportId;
              if (curReportId == touchReportId) {
                if (usage == 0x000D0042u && !out.slots[curSlot].tip.valid) out.slots[curSlot].tip = bf;
                else if (usage == 0x000D0047u && !out.slots[curSlot].conf.valid) out.slots[curSlot].conf = bf;
                else if (usage == 0x000D0051u && !out.slots[curSlot].id.valid) out.slots[curSlot].id = bf;
                else if (usage == 0x00010030u && !out.slots[curSlot].x.valid) out.slots[curSlot].x = bf;
                else if (usage == 0x00010031u && !out.slots[curSlot].y.valid) out.slots[curSlot].y = bf;
              }
            } else if (usage == 0x000D0054u && curReportId == touchReportId && !out.contactCount.valid) {
              out.contactCount = bf;
            }
          }
        }
        bitPos += repSize * repCount;
      }
      localUsageCount = 0;
      hasUsageRange = false;
    }
  }

  // Keep only slots that have tip + x + y
  uint32_t validSlots = 0;
  for (uint32_t s = 0; s < out.slotCount; ++s) {
    if (out.slots[s].tip.valid && out.slots[s].x.valid && out.slots[s].y.valid) {
      if (validSlots != s) out.slots[validSlots] = out.slots[s];
      ++validSlots;
    }
  }
  out.slotCount = validSlots;
  out.reportId = touchReportId;
  out.reportBytes = (bitOffByReport[touchReportId] + 7) / 8 + (touchReportId ? 1 : 0);
  out.valid = (validSlots > 0 && out.slots[0].x.maxVal > 0 && out.slots[0].y.maxVal > 0);
  return out.valid;
}

struct I2cHidDesc {
  uint16_t wHIDDescLength;
  uint16_t bcdVersion;
  uint16_t wReportDescLength;
  uint16_t wReportDescRegister;
  uint16_t wInputRegister;
  uint16_t wMaxInputLength;
  uint16_t wOutputRegister;
  uint16_t wMaxOutputLength;
  uint16_t wCommandRegister;
  uint16_t wDataRegister;
  uint16_t wVendorID;
  uint16_t wProductID;
  uint16_t wVersionID;
  uint32_t reserved;
} __attribute__((packed));

static GeniI2c g_i2c;
static I2cHidDesc g_hidDesc;
static TouchLayout g_layout;
static uint32_t g_touchRot = 0;
static char g_touch_diag[256] = "not-run";
static volatile uint32_t g_touch_pkts = 0;

static void delayedDiagThread(void *, wait_result_t) {
  for (int i = 0; i < 15; ++i) {
    IOSleep(10000);
    int sec = (i + 1) * 10;
    IOService *dev = reinterpret_cast<IOService *>((uintptr_t)native_hid_input_object);
    bool hasDrv = dev ? (findEventDriver(dev, 4) != nullptr) : false;
    printf("[GAOKUN-DIAG +%ds] HID: st=%u load=%d drvLoad=%d res=%u obj=%d hasDrv=%d ev=(%u,%u,%u,%u,%u,%u,%u) res4=%d res5=%d res6=%d auto=%u\n",
           sec, native_hid_stage, native_hid_load_status, native_hid_matching_load_status,
           native_hid_resource_found, dev ? 1 : 0, hasDrv ? 1 : 0,
           native_hid_input_events[0], native_hid_input_events[1], native_hid_input_events[2],
           native_hid_input_events[3], native_hid_input_events[4], native_hid_input_events[5],
           native_hid_input_events[6], native_hid_input_results[4], native_hid_input_results[5],
           native_hid_input_results[6], g_auto_sent);
    printf("[GAOKUN-DIAG +%ds] TOUCH: %s pkts=%u hidRep=%u intLow=%d edge=(%u,%u,%u,%u)\n",
           sec, g_touch_diag, g_touch_pkts, native_touch_hid_reports,
           g_i2c.tlmm ? (g_i2c.intLow() ? 1 : 0) : -1,
           native_touch_edge_stats[0], native_touch_edge_stats[1],
           native_touch_edge_stats[2], native_touch_edge_stats[3]);
    gaokun_usb_diag_print(sec);
    gaokun_buttons_diag_print(sec);
    gaokun_rtc_diag_print(sec);
    gaokun_epss_diag_print(sec);
    gaokun_ec_diag_print(sec);
    gaokun_orientation_diag_print(sec);
    gaokun_slpi_diag_print(sec);
    gaokun_adsp_diag_print(sec);
    gaokun_audio_diag_print(sec);
    gaokun_backlight_diag_print(sec);
    gaokun_als_diag_print(sec);
  }
}

static void publishFingers(int count, const int *ids, const int *xs, const int *ys) {
  uint32_t s = native_touch_seq;
  native_touch_seq = s + 1; // odd = writing
  __asm__ volatile("dmb ish" ::: "memory");
  native_touch_count = (uint32_t)count;
  for (int i = 0; i < count && i < 10; ++i) {
    native_touch_ids[i] = ids[i];
    native_touch_xs[i] = xs[i];
    native_touch_ys[i] = ys[i];
  }
  __asm__ volatile("dmb ish" ::: "memory");
  native_touch_seq = s + 2; // even = committed
  __asm__ volatile("dmb ish" ::: "memory");
  void (*fn)(void *) = g_touch_sink;
  if (fn) fn(g_touch_sink_ctx);
}

static void touchPollThread(void *, wait_result_t) {
  uint8_t pkt[256];
  uint32_t readLen = g_hidDesc.wMaxInputLength;
  if (readLen < 8) readLen = 64;
  if (readLen > sizeof(pkt)) readLen = sizeof(pkt);

  // Hybrid multi-packet accumulator
  int accIds[10], accXs[10], accYs[10];
  int accCount = 0;
  int expectedTotal = 0;
  uint32_t seenSlots = 0;
  uint32_t pktLogged = 0;

  for (;;) {
    if (gaokun_ec_is_lid_open() == 0U) {
      if (native_touch_count != 0U) {
        publishFingers(0, nullptr, nullptr, nullptr);
      }
      if (g_i2c.intLow()) {
        (void)g_i2c.xferRead(kTouchAddr, pkt, readLen);
      }
      accCount = 0;
      expectedTotal = 0;
      seenSlots = 0;
      IOSleep(50);
      continue;
    }
    if (!g_i2c.intLow()) {
      IOSleep(gaokun_bl_is_off() ? 20 : 4);
      continue;
    }
    int r = g_i2c.xferRead(kTouchAddr, pkt, readLen);
    if (r != 0) {
      IOSleep(10);
      continue;
    }
    uint16_t plen = (uint16_t)pkt[0] | ((uint16_t)pkt[1] << 8);
    if (plen < 3 || plen > readLen) {
      IOSleep(2);
      continue;
    }
    const uint8_t *payload = pkt + 2;
    uint32_t payloadLen = plen - 2;
    if (g_layout.reportId != 0) {
      if (payload[0] != g_layout.reportId) continue;
      payload += 1;
      payloadLen -= 1;
    }

    uint32_t cc = g_layout.contactCount.valid ? extractBits(payload, payloadLen, g_layout.contactCount) : 0;
    if (cc > 0) {
      accCount = 0;
      seenSlots = 0;
      expectedTotal = (int)cc;
    } else if (expectedTotal == 0) {
      accCount = 0;
      seenSlots = 0;
    }

    uint32_t slotsToCheck = g_layout.slotCount;
    seenSlots += slotsToCheck;
    for (uint32_t s = 0; s < slotsToCheck; ++s) {
      const FingerSlot &fs = g_layout.slots[s];
      uint32_t tip = extractBits(payload, payloadLen, fs.tip);
      uint32_t conf = fs.conf.valid ? extractBits(payload, payloadLen, fs.conf) : 1u;
      if (!tip || !conf) continue;
      uint32_t fid = fs.id.valid ? extractBits(payload, payloadLen, fs.id) : s;
      uint32_t rx = extractBits(payload, payloadLen, fs.x);
      uint32_t ry = extractBits(payload, payloadLen, fs.y);
      if (rx > fs.x.maxVal) rx = fs.x.maxVal;
      if (ry > fs.y.maxVal) ry = fs.y.maxVal;

      // Map to NativeHidInput expected range: X in [0..30480), Y in [0..20320)
      int nx = 0, ny = 0;
      if (g_touchRot == 0) {
        nx = (int)((uint64_t)rx * 30479ULL / fs.x.maxVal);
        ny = (int)((uint64_t)ry * 20319ULL / fs.y.maxVal);
      } else if (g_touchRot == 1) {
        nx = (int)((uint64_t)(fs.y.maxVal - ry) * 30479ULL / fs.y.maxVal);
        ny = (int)((uint64_t)rx * 20319ULL / fs.x.maxVal);
      } else if (g_touchRot == 2) {
        nx = (int)((uint64_t)(fs.x.maxVal - rx) * 30479ULL / fs.x.maxVal);
        ny = (int)((uint64_t)(fs.y.maxVal - ry) * 20319ULL / fs.y.maxVal);
      } else {
        nx = (int)((uint64_t)ry * 30479ULL / fs.y.maxVal);
        ny = (int)((uint64_t)(fs.x.maxVal - rx) * 20319ULL / fs.x.maxVal);
      }

      if (accCount < 10) {
        accIds[accCount] = (int)fid;
        accXs[accCount] = nx;
        accYs[accCount] = ny;
        ++accCount;
      }
    }

    if (expectedTotal == 0 || seenSlots >= (uint32_t)expectedTotal) {
      g_touch_pkts = g_touch_pkts + 1;
      if (pktLogged < 4) {
        ++pktLogged;
        printf("GaokunTouch: report #%u fingers=%d (cc=%u)\n", pktLogged, accCount, cc);
      }
      publishFingers(accCount, accIds, accXs, accYs);
      accCount = 0;
      seenSlots = 0;
      expectedTotal = 0;
    }
    IOSleep(1);
  }
}

} // anonymous namespace

extern "C" void gaokun_i2c_touch_probe(void) {
  unsigned diagLog = 0;
  PE_parse_boot_argn("gaokun-touch-log", &diagLog, sizeof(diagLog));
  if (diagLog == 1) {
    thread_t dth = nullptr;
    if (kernel_thread_start(delayedDiagThread, nullptr, &dth) == KERN_SUCCESS) thread_deallocate(dth);
  }

  unsigned enabled = 0;
  if (!PE_parse_boot_argn("gaokun-touch", &enabled, sizeof(enabled)) || enabled != 1) return;
  PE_parse_boot_argn("touch-rot", &g_touchRot, sizeof(g_touchRot));
  g_touchRot &= 3u;

  if (!g_i2c.init(g_touch_diag, sizeof(g_touch_diag))) {
    return;
  }

  uint32_t fw = g_i2c.rd32(g_i2c.se, GENI_FW_REVISION_RO);
  uint32_t ifDis = g_i2c.rd32(g_i2c.se, GENI_IF_DISABLE_RO);
  uint32_t g171 = g_i2c.rd32(g_i2c.tlmm, 171 * 0x1000U);
  uint32_t g172 = g_i2c.rd32(g_i2c.tlmm, 172 * 0x1000U);
  uint32_t g175 = g_i2c.rd32(g_i2c.tlmm, 175 * 0x1000U + 4U);
  uint32_t g99  = g_i2c.rd32(g_i2c.tlmm, 99  * 0x1000U + 4U);

  // Read 30-byte Microsoft I2C-HID descriptor from reg 0x0001
  uint8_t regBuf[2] = {(uint8_t)(kHidDescReg & 0xff), (uint8_t)(kHidDescReg >> 8)};
  int r = g_i2c.writeRead(kTouchAddr, regBuf, 2, reinterpret_cast<uint8_t *>(&g_hidDesc), sizeof(g_hidDesc));
  if (r != 0 || g_hidDesc.wHIDDescLength != 30) {
    // Fallback: try 100 kHz SCL timing (19.2 MHz: div=7, high=10, low=12, cycle=26)
    g_i2c.wr32(g_i2c.se, SE_GENI_CLK_SEL, 0);
    g_i2c.wr32(g_i2c.se, GENI_SER_M_CLK_CFG, (7u << 4) | 1u);
    g_i2c.wr32(g_i2c.se, SE_I2C_SCL_COUNTERS, (10u << 20) | (12u << 10) | 26u);
    r = g_i2c.writeRead(kTouchAddr, regBuf, 2, reinterpret_cast<uint8_t *>(&g_hidDesc), sizeof(g_hidDesc));
  }
  if (r != 0 || g_hidDesc.wHIDDescLength != 30) {
    snprintf(g_touch_diag, sizeof(g_touch_diag),
             "descFail r=%d len=%u fw=0x%x ifDis=0x%x g171=0x%x g172=0x%x int175=%u rst99=%u",
             r, g_hidDesc.wHIDDescLength, fw, ifDis, g171, g172, g175 & 1u, g99 & 1u);
    printf("GaokunTouch: %s\n", g_touch_diag);
    return;
  }
  printf("GaokunTouch: I2C-HID 0x4f VID=%04x PID=%04x ver=%04x rdescLen=%u maxIn=%u cmdReg=0x%x\n",
         g_hidDesc.wVendorID, g_hidDesc.wProductID, g_hidDesc.bcdVersion,
         g_hidDesc.wReportDescLength, g_hidDesc.wMaxInputLength, g_hidDesc.wCommandRegister);

  // Send SET_POWER(ON) then RESET
  uint8_t pwrOn[4] = {
      (uint8_t)(g_hidDesc.wCommandRegister & 0xff), (uint8_t)(g_hidDesc.wCommandRegister >> 8),
      0x00, 0x08 // OPCODE_SET_POWER(0x08), ON(0x00)
  };
  g_i2c.xferWrite(kTouchAddr, pwrOn, 4, false);
  IOSleep(5);

  uint8_t rstCmd[4] = {
      (uint8_t)(g_hidDesc.wCommandRegister & 0xff), (uint8_t)(g_hidDesc.wCommandRegister >> 8),
      0x00, 0x01 // OPCODE_RESET(0x01)
  };
  g_i2c.xferWrite(kTouchAddr, rstCmd, 4, false);
  for (int t = 0; t < 200; ++t) {
    if (g_i2c.intLow()) {
      uint8_t ack[2] = {};
      g_i2c.xferRead(kTouchAddr, ack, 2);
      break;
    }
    IOSleep(1);
  }

  // Fetch HID Report Descriptor
  uint32_t rlen = g_hidDesc.wReportDescLength;
  if (rlen == 0 || rlen > 2048) {
    snprintf(g_touch_diag, sizeof(g_touch_diag), "bad rdescLen=%u vid=%04x pid=%04x", rlen, g_hidDesc.wVendorID, g_hidDesc.wProductID);
    printf("GaokunTouch: %s\n", g_touch_diag);
    return;
  }
  uint8_t *rdesc = static_cast<uint8_t *>(IOMalloc(rlen));
  if (!rdesc) return;
  uint8_t rreg[2] = {(uint8_t)(g_hidDesc.wReportDescRegister & 0xff), (uint8_t)(g_hidDesc.wReportDescRegister >> 8)};
  r = g_i2c.writeRead(kTouchAddr, rreg, 2, rdesc, rlen);
  if (r != 0) {
    snprintf(g_touch_diag, sizeof(g_touch_diag), "rdescReadFail r=%d len=%u vid=%04x pid=%04x", r, rlen, g_hidDesc.wVendorID, g_hidDesc.wProductID);
    printf("GaokunTouch: %s\n", g_touch_diag);
    IOFree(rdesc, rlen);
    return;
  }

  bool ok = parseTouchReportDescriptor(rdesc, rlen, g_layout);
  IOFree(rdesc, rlen);
  if (!ok) {
    snprintf(g_touch_diag, sizeof(g_touch_diag), "rdescParseFail len=%u vid=%04x pid=%04x", rlen, g_hidDesc.wVendorID, g_hidDesc.wProductID);
    printf("GaokunTouch: %s\n", g_touch_diag);
    return;
  }
  snprintf(g_touch_diag, sizeof(g_touch_diag),
           "READY vid=%04x pid=%04x rid=%u slots=%u xmax=%u ymax=%u cc=%d",
           g_hidDesc.wVendorID, g_hidDesc.wProductID, g_layout.reportId, g_layout.slotCount,
           g_layout.slots[0].x.maxVal, g_layout.slots[0].y.maxVal,
           g_layout.contactCount.valid ? 1 : 0);
  printf("GaokunTouch: %s\n", g_touch_diag);

  thread_t th = nullptr;
  if (kernel_thread_start(touchPollThread, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}
