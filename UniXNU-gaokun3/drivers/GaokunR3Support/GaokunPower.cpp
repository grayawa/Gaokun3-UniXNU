#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSData.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern int cpu_number(void);
extern int ml_get_boot_cpu_number(void);
extern int ml_get_max_cpu_number(void);
extern kern_return_t cpu_xcall(int cpu_number, void (*func)(void *), void *param);
extern void gaokun_hud_emergency_banner(const char *msg);
extern const char *debugger_panic_str;
extern uintptr_t debugger_panic_caller;
extern char *debug_buf_base;
extern char *debug_buf_ptr;
extern const char *gaokun_volume_lookup_status(void);
extern const char *gaokun_data_media_status(void);
extern volatile int native_owner_cache_stage;
extern volatile int native_owner_cache_status;
extern volatile int native_owner_cache_mount_status;
extern volatile int native_owner_cache_root_recheck;
extern char native_owner_cache_device_path[64];
extern volatile int native_owner_data_status;
extern volatile int native_owner_data_stage;
extern volatile uint32_t native_data_persist_state;
extern volatile uint32_t native_data_persist_header;
extern volatile uint32_t native_ram_block_ready;
extern volatile uint64_t native_ram_block_bytes;
extern volatile uint64_t native_ram_block_reads;
extern volatile uint64_t native_ram_block_failures;
extern char native_owner_data_device_path[64];
}

namespace {

constexpr uint64_t kPsciVersion      = 0x84000000ULL;
constexpr uint64_t kPsciCpuOff       = 0x84000002ULL;
constexpr uint64_t kPsciSystemOff    = 0x84000008ULL;
constexpr uint64_t kPsciSystemReset  = 0x84000009ULL;
constexpr uint64_t kPsciFeatures     = 0x8400000aULL;
constexpr uint64_t kPsciSystemReset2 = 0x84000012ULL;

uint32_t gPsciVersion   = 0;
bool     gUseHvc        = false;
int32_t  gFeatOff       = -1;
int32_t  gFeatReset     = -1;
int32_t  gFeatReset2    = -1;
uint32_t gInstalled     = 0;

volatile uint32_t gCalls           = 0;
int32_t           gCallTypes[4]    = {-1, -1, -1, -1};
int32_t           gCallCpus[4]     = {-1, -1, -1, -1};
volatile uint32_t gOffSent         = 0;
volatile uint32_t gOffReached      = 0;
volatile uint32_t gOffFailed       = 0;
volatile int64_t  gOffFailRc       = 0;
volatile int32_t  gBootCpu         = 0;
volatile int32_t  gMaxCpu          = 0;
volatile int32_t  gBootXcallKr     = 0;
volatile uint32_t gPendingRestart  = 0;
volatile uint32_t gCallerGoingOff  = 0;
volatile int32_t  gFinalExecCpu    = -1;
volatile int64_t  gFinalRc         = 0;
volatile int64_t  gFinalRst2Rc     = 0;

uint32_t gXcallCookie = 1;

static int64_t psciCall(bool useHvc, uint64_t fn,
                        uint64_t a0 = 0, uint64_t a1 = 0, uint64_t a2 = 0) {
  register uint64_t x0 __asm__("x0") = fn;
  register uint64_t x1 __asm__("x1") = a0;
  register uint64_t x2 __asm__("x2") = a1;
  register uint64_t x3 __asm__("x3") = a2;
  if (useHvc) {
    __asm__ volatile("hvc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory");
  } else {
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory");
  }
  return static_cast<int64_t>(x0);
}

static uint64_t readCntFreq(void) {
  uint64_t freq = 0;
  __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
  return freq ? freq : 19200000ULL;
}

static uint64_t readCntVct(void) {
  uint64_t val = 0;
  __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(val));
  return val;
}

static void spinWaitUsec(uint32_t usec) {
  const uint64_t freq = readCntFreq();
  const uint64_t ticks = (freq * usec) / 1000000ULL;
  const uint64_t start = readCntVct();
  while ((readCntVct() - start) < ticks) {
    __asm__ volatile("yield" ::: "memory");
  }
}

static void disableLocalTimerAndGic(void) {
  __asm__ volatile("msr daifset, #0xf" ::: "memory");
  const uint64_t timerMask = 2ULL;  // ENABLE=0, IMASK=1
  const uint64_t zero = 0ULL;
  __asm__ volatile("msr cntv_ctl_el0, %0" : : "r"(timerMask) : "memory");
  __asm__ volatile("msr icc_igrpen1_el1, %0" : : "r"(zero) : "memory");
  __asm__ volatile("dsb sy; isb" ::: "memory");
}

static void secondaryCpuOff(void *param) {
  (void)param;
  disableLocalTimerAndGic();
  __atomic_add_fetch(&gOffReached, 1u, __ATOMIC_ACQ_REL);
  int64_t rc = psciCall(gUseHvc, kPsciCpuOff, 0, 0, 0);
  __atomic_store_n(&gOffFailRc, rc, __ATOMIC_RELEASE);
  __atomic_add_fetch(&gOffFailed, 1u, __ATOMIC_ACQ_REL);
  for (;;) {
    __asm__ volatile("wfi" ::: "memory");
  }
}

static void executeFinalPsci(bool isRestart) {
  __atomic_store_n(&gFinalExecCpu, cpu_number(), __ATOMIC_RELEASE);
  disableLocalTimerAndGic();

  int64_t rc = 0;
  if (!isRestart) {
    rc = psciCall(gUseHvc, kPsciSystemOff, 0, 0, 0);
    __atomic_store_n(&gFinalRc, rc, __ATOMIC_RELEASE);
  } else {
    rc = psciCall(gUseHvc, kPsciSystemReset, 0, 0, 0);
    __atomic_store_n(&gFinalRc, rc, __ATOMIC_RELEASE);
    if (gFeatReset2 >= 0) {
      int64_t rc2 = psciCall(gUseHvc, kPsciSystemReset2, 0, 0, 0);
      __atomic_store_n(&gFinalRst2Rc, rc2, __ATOMIC_RELEASE);
    }
  }

  char banner[160];
  snprintf(banner, sizeof(banner),
           "PWR %s FAIL rc=%lld r2=%lld cpu=%d off=%u/%u f=%u",
           isRestart ? "RST" : "OFF",
           static_cast<long long>(rc),
           static_cast<long long>(gFinalRst2Rc),
           cpu_number(),
           __atomic_load_n(&gOffReached, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gOffSent, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gOffFailed, __ATOMIC_ACQUIRE));
  gaokun_hud_emergency_banner(banner);
}

static void bootCpuFinalXcall(void *param) {
  (void)param;
  const bool isRestart = (__atomic_load_n(&gPendingRestart, __ATOMIC_ACQUIRE) != 0u);
  const uint32_t expected = __atomic_load_n(&gOffSent, __ATOMIC_ACQUIRE);
  for (uint32_t ms = 0; ms < 150u; ++ms) {
    if (__atomic_load_n(&gCallerGoingOff, __ATOMIC_ACQUIRE) != 0u &&
        __atomic_load_n(&gOffReached, __ATOMIC_ACQUIRE) >= expected) {
      break;
    }
    spinWaitUsec(1000u);
  }
  spinWaitUsec(2000u);
  executeFinalPsci(isRestart);
  for (;;) {
    __asm__ volatile("wfi" ::: "memory");
  }
}

static void stopSecondariesAndRunOnBootCpu(bool isRestart) {
  const int curCpu = cpu_number();
  const int bootCpu = ml_get_boot_cpu_number();
  int maxCpu = ml_get_max_cpu_number();
  if (maxCpu < 0 || maxCpu > 31) {
    maxCpu = 7;
  }

  __atomic_store_n(&gBootCpu, bootCpu, __ATOMIC_RELEASE);
  __atomic_store_n(&gMaxCpu, maxCpu, __ATOMIC_RELEASE);

  uint32_t sent = 0;
  for (int c = 0; c <= maxCpu; ++c) {
    if (c == curCpu || c == bootCpu) {
      continue;
    }
    if (cpu_xcall(c, secondaryCpuOff, &gXcallCookie) == KERN_SUCCESS) {
      ++sent;
    }
  }
  __atomic_store_n(&gOffSent, sent, __ATOMIC_RELEASE);

  for (uint32_t ms = 0; ms < 250u; ++ms) {
    if (__atomic_load_n(&gOffReached, __ATOMIC_ACQUIRE) >= sent) {
      break;
    }
    spinWaitUsec(1000u);
  }

  if (curCpu == bootCpu) {
    executeFinalPsci(isRestart);
    return;
  }

  __atomic_store_n(&gPendingRestart, isRestart ? 1u : 0u, __ATOMIC_RELEASE);
  __atomic_store_n(&gCallerGoingOff, 0u, __ATOMIC_RELEASE);
  kern_return_t kr = cpu_xcall(bootCpu, bootCpuFinalXcall, &gXcallCookie);
  __atomic_store_n(&gBootXcallKr, kr, __ATOMIC_RELEASE);

  if (kr == KERN_SUCCESS) {
    disableLocalTimerAndGic();
    __atomic_store_n(&gCallerGoingOff, 1u, __ATOMIC_RELEASE);
    int64_t rc = psciCall(gUseHvc, kPsciCpuOff, 0, 0, 0);
    __atomic_store_n(&gOffFailRc, rc, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gOffFailed, 1u, __ATOMIC_ACQ_REL);
    for (;;) {
      __asm__ volatile("wfi" ::: "memory");
    }
  }

  executeFinalPsci(isRestart);
}

static void detectPsciConduit(void) {
  bool dtHvc = false;
  IORegistryEntry *psciNode = IORegistryEntry::fromPath("/psci", gIODTPlane);
  if (psciNode) {
    OSData *method = OSDynamicCast(OSData, psciNode->getProperty("method"));
    if (method && method->getLength() >= 3) {
      const char *s = static_cast<const char *>(method->getBytesNoCopy());
      if (s && strncmp(s, "hvc", 3) == 0) {
        dtHvc = true;
      }
    }
    psciNode->release();
  }

  gUseHvc = dtHvc;
  int64_t ver = psciCall(gUseHvc, kPsciVersion);
  gPsciVersion = (ver > 0) ? static_cast<uint32_t>(ver) : 0u;
  gFeatOff     = static_cast<int32_t>(psciCall(gUseHvc, kPsciFeatures, kPsciSystemOff));
  gFeatReset   = static_cast<int32_t>(psciCall(gUseHvc, kPsciFeatures, kPsciSystemReset));
  gFeatReset2  = static_cast<int32_t>(psciCall(gUseHvc, kPsciFeatures, kPsciSystemReset2));
}

static void snapshotPanicBanner(unsigned int type) {
  char banner[160];
  if (native_owner_data_status > 0) {
    if (!native_owner_data_stage) {
      snprintf(banner, sizeof(banner), "R35 %s err=%d %s st=%u reads=%llu fail=%llu",
               native_owner_data_device_path[0] ? "FOUND" : "NO-DATA",
               native_owner_data_status, gaokun_data_media_status(), native_data_persist_state,
               (unsigned long long)native_ram_block_reads, (unsigned long long)native_ram_block_failures);
      gaokun_hud_emergency_banner(banner);
      return;
    }
    snprintf(banner, sizeof(banner),
             "R35 Data err=%d stage=%d st=%u hdr=%u ready=%u MiB=%llu reads=%llu fail=%llu dev=%.32s",
             native_owner_data_status, native_owner_data_stage, native_data_persist_state,
             native_data_persist_header, native_ram_block_ready,
             (unsigned long long)(native_ram_block_bytes >> 20),
             (unsigned long long)native_ram_block_reads, (unsigned long long)native_ram_block_failures,
             native_owner_data_device_path);
    gaokun_hud_emergency_banner(banner);
    return;
  }
  // Keep the actual mount result visible even if the right edge is clipped.
  if (native_owner_cache_status > 0) {
    snprintf(banner, sizeof(banner), "R35 SystemOS err=%d stage=%d mount=%d vol=%s root=%d dev=%.63s",
             native_owner_cache_status, native_owner_cache_stage, native_owner_cache_mount_status,
             gaokun_volume_lookup_status(), native_owner_cache_root_recheck, native_owner_cache_device_path);
    gaokun_hud_emergency_banner(banner);
    return;
  }

  char text[97];
  size_t out = 0;

  if (debug_buf_base && debug_buf_ptr && debug_buf_ptr > debug_buf_base) {
    const char *p = debug_buf_base;
    while (p < debug_buf_ptr &&
           (*p == '\r' || *p == '\n' || *p == ' ' || *p == '\t')) {
      ++p;
    }
    while (p < debug_buf_ptr && out + 1 < sizeof(text)) {
      const char ch = *p++;
      if (ch == '\r' || ch == '\n' || ch == '\0') {
        break;
      }
      if (ch >= 0x20 && ch <= 0x7e) {
        text[out++] = ch;
      }
    }
  }

  if (out == 0 && debugger_panic_str) {
    const char *p = debugger_panic_str;
    while (*p != '\0' && out + 1 < sizeof(text)) {
      const char ch = *p++;
      if (ch == '\r' || ch == '\n') {
        break;
      }
      if (ch >= 0x20 && ch <= 0x7e) {
        text[out++] = ch;
      }
    }
  }

  if (out == 0) {
    strlcpy(text, "unknown", sizeof(text));
  } else {
    text[out] = '\0';
  }

  snprintf(banner, sizeof(banner),
           "PANIC(t=%u @0x%llx): %s",
           type,
           static_cast<unsigned long long>(debugger_panic_caller),
           text);
  gaokun_hud_emergency_banner(banner);
}

static int gaokunHaltRestart(unsigned int type) {
  const uint32_t idx = __atomic_fetch_add(&gCalls, 1u, __ATOMIC_ACQ_REL);
  if (idx < 4u) {
    gCallTypes[idx] = static_cast<int32_t>(type);
    gCallCpus[idx]  = cpu_number();
  }

  switch (type) {
    case kPEPanicSync:
    case kPEPagingOff:
    case kPEPanicDiagnosticsInProgress:
      return 0;

    case kPEPanicBegin:
    case kPEPanicDiagnosticsDone:
      snapshotPanicBanner(type);
      return 0;

    case kPEHaltCPU:
    case kPEUPSDelayHaltCPU:
      stopSecondariesAndRunOnBootCpu(false);
      return -1;

    case kPERestartCPU:
      stopSecondariesAndRunOnBootCpu(true);
      return -1;

    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
      executeFinalPsci(true);
      return -1;

    default:
      return 0;
  }
}

}  // namespace

extern "C" void gaokun_power_probe(void) {
  if (__atomic_exchange_n(&gInstalled, 1u, __ATOMIC_ACQ_REL) != 0u) {
    return;
  }
  detectPsciConduit();
  PE_halt_restart = gaokunHaltRestart;
  IOLog("GaokunPower: PSCI %u.%u (%s) off=%d rst=%d rst2=%d cb=%p\n",
        (gPsciVersion >> 16) & 0xffffu,
        gPsciVersion & 0xffffu,
        gUseHvc ? "hvc" : "smc",
        gFeatOff,
        gFeatReset,
        gFeatReset2,
        reinterpret_cast<void *>(gaokunHaltRestart));
}

extern "C" void gaokun_power_get_hud_detail(char *buf, size_t bufLen) {
  if (!buf || bufLen == 0) {
    return;
  }
  const uint32_t calls = __atomic_load_n(&gCalls, __ATOMIC_ACQUIRE);
  if (calls == 0u) {
    snprintf(buf, bufLen,
             "psci=%u.%u(%s) off=%d rst=%d rst2=%d cb=%u c=0",
             (gPsciVersion >> 16) & 0xffffu,
             gPsciVersion & 0xffffu,
             gUseHvc ? "hvc" : "smc",
             gFeatOff,
             gFeatReset,
             gFeatReset2,
             gInstalled);
    return;
  }
  snprintf(buf, bufLen,
           "c=%u(%d,%d)@%d off=%u/%u b=%d x=%d rc=%lld",
           calls,
           gCallTypes[0],
           (calls > 1u) ? gCallTypes[1] : -1,
           gCallCpus[0],
           __atomic_load_n(&gOffReached, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gOffSent, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gBootCpu, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gBootXcallKr, __ATOMIC_ACQUIRE),
           static_cast<long long>(__atomic_load_n(&gFinalRc, __ATOMIC_ACQUIRE)));
}
