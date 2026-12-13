// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunCpuFreq.cpp: SC8280XP EPSS CPU & L3 frequency scaling for Huawei MateBook E Go (gaokun3).
// Hardware (verified from gaokun3/kernel sc8280xp.dtsi):
//   - epss_l3:  0x18590000 (size 0x1000), REG_ENABLE=0x0, LUT=0x100, VOTE=0x90
//   - domain 0: 0x18591000 (size 0x1000), 4x Cortex-A78C (CPUs 0..3)
//   - domain 1: 0x18592000 (size 0x1000), 4x Cortex-X1C  (CPUs 4..7)
// Boot-arg `gaokun-epss=<mode>`:
//   0 = off
//   1 = read-only probe & log LUT min/max/current MHz
//   2 = static vote to highest non-turbo (or `gaokun-epss-cap=<MHz>`) on d0, d1, L3
//   3 = touch/frame-aware dynamic scaling (boost to max on touch or GUI frame, idle at ~50% LUT)

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" {
extern volatile uint32_t native_touch_hid_reports;
extern volatile uint32_t native_legacy_transfer_calls;
extern uint32_t gaokun_bl_is_off(void);
}

namespace {

static constexpr uint64_t kL3Base         = 0x18590000ULL;
static constexpr uint64_t kDomainBase[2]  = {0x18591000ULL, 0x18592000ULL};
static constexpr unsigned kDomainCpus[2]  = {4U, 4U};
static constexpr uint64_t kWinSize        = 0x1000ULL;

static constexpr uint32_t kRegEnable      = 0x000U;
static constexpr uint32_t kRegDomainState = 0x020U;
static constexpr uint32_t kRegL3Vote      = 0x090U;
static constexpr uint32_t kRegDcvsCtrl    = 0x0B0U;
static constexpr uint32_t kRegFreqLut     = 0x100U;
static constexpr uint32_t kRegPerfState   = 0x320U;

static constexpr unsigned kMaxLut         = 40U;
static constexpr uint32_t kXoKHz          = 19200U;
static constexpr uint32_t kGpllHalfKHz    = 300000U;

struct EpssDomain {
  IOMemoryMap *map = nullptr;
  volatile uint32_t *va = nullptr;
  unsigned count = 0;
  uint8_t lutIdx[kMaxLut] = {};
  uint32_t lutKHz[kMaxLut] = {};
  int votedIdx = -1;
  uint32_t votedKHz = 0;
  uint32_t preKHz = 0;
  unsigned idleSlot = 0;
  unsigned hiSlot = 0;
};

enum PowerState : uint32_t {
  kStateOff   = 0U,
  kStateIdle  = 1U,
  kStateBoost = 2U,
};

static EpssDomain g_dom[2];
static EpssDomain g_l3;
static unsigned g_epssMode = 0;
static uint32_t g_epssCapKHz = 0;
static volatile int g_epssStage = 0;
static volatile uint32_t g_epssBoosts = 0;
static volatile uint32_t g_epssState = kStateBoost;

static inline uint32_t rd32(volatile uint32_t *base, uint32_t reg) {
  uint32_t v = base[reg >> 2];
  __asm__ volatile("dsb ld" ::: "memory");
  return v;
}

static inline void wr32(volatile uint32_t *base, uint32_t reg, uint32_t val) {
  __asm__ volatile("dsb st" ::: "memory");
  base[reg >> 2] = val;
  __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t lutKHz(uint32_t row) {
  return (row >> 30) ? (kXoKHz * (row & 0xffU)) : kGpllHalfKHz;
}

static bool mapWin(EpssDomain &d, uint64_t pa) {
  IODeviceMemory *m = IODeviceMemory::withRange(pa, kWinSize);
  d.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  if (m) m->release();
  d.va = d.map ? reinterpret_cast<volatile uint32_t *>(d.map->getVirtualAddress()) : nullptr;
  return d.va != nullptr;
}

static void parseLut(EpssDomain &d, bool skipTurbo) {
  d.count = 0;
  uint32_t prev = 0;
  for (unsigned i = 0; i < kMaxLut; ++i) {
    uint32_t row = rd32(d.va, kRegFreqLut + i * 4U);
    uint32_t khz = lutKHz(row);
    if (i > 0 && khz == prev) break;
    prev = khz;
    if (skipTurbo && (((row >> 16) & 7U) == 1U)) continue;
    if (g_epssCapKHz && khz > g_epssCapKHz) continue;
    unsigned at = d.count;
    while (at > 0 && d.lutKHz[at - 1] > khz) {
      d.lutKHz[at] = d.lutKHz[at - 1];
      d.lutIdx[at] = d.lutIdx[at - 1];
      --at;
    }
    d.lutKHz[at] = khz;
    d.lutIdx[at] = (uint8_t)i;
    ++d.count;
  }
  if (d.count > 0) {
    d.hiSlot = d.count - 1;
    // Choose an idle slot around ~50% of max MHz (fanless tablet stays cool while responsive)
    uint32_t halfKHz = d.lutKHz[d.hiSlot] / 2U;
    d.idleSlot = 0;
    for (unsigned i = 0; i < d.count; ++i) {
      d.idleSlot = i;
      if (d.lutKHz[i] >= halfKHz) break;
    }
  }
}

static void setDomainSlot(unsigned idx, unsigned slot) {
  EpssDomain &d = g_dom[idx];
  if (!d.va || slot >= d.count) return;
  uint32_t level = d.lutIdx[slot];
  if (d.votedIdx == (int)level) return;
  wr32(d.va, kRegPerfState, level);
  if (rd32(d.va, kRegDcvsCtrl) & 1U) {
    for (unsigned c = 1; c < kDomainCpus[idx]; ++c) {
      wr32(d.va, kRegPerfState + c * 4U, level);
    }
  }
  d.votedIdx = (int)level;
  d.votedKHz = d.lutKHz[slot];
}

static void setL3Slot(unsigned slot) {
  if (!g_l3.va || slot >= g_l3.count) return;
  uint32_t level = g_l3.lutIdx[slot];
  if (g_l3.votedIdx == (int)level) return;
  wr32(g_l3.va, kRegL3Vote, level);
  g_l3.votedIdx = (int)level;
  g_l3.votedKHz = g_l3.lutKHz[slot];
}

static void epssWorker(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-epss");
  // Wait briefly for secondary CPUs to finish PSCI bring-up so Domain 1 is enabled
  IOSleep(2500);

  if (!mapWin(g_dom[0], kDomainBase[0]) || !mapWin(g_dom[1], kDomainBase[1]) || !mapWin(g_l3, kL3Base)) {
    g_epssStage = -1;
    printf("GaokunEPSS: MMIO map failed\n");
    thread_terminate(current_thread());
    return;
  }

  for (unsigned i = 0; i < 2; ++i) {
    if (rd32(g_dom[i].va, kRegEnable) & 1U) {
      g_dom[i].preKHz = (rd32(g_dom[i].va, kRegDomainState) & 0xffU) * kXoKHz;
      parseLut(g_dom[i], true);
    }
  }
  if (rd32(g_l3.va, kRegEnable) & 1U) {
    parseLut(g_l3, false);
  }

  printf("GaokunEPSS: mode=%u d0(en=%u lut=%u %u..%uMHz pre=%uMHz) d1(en=%u lut=%u %u..%uMHz pre=%uMHz) L3(en=%u lut=%u %u..%uMHz)\n",
         g_epssMode,
         rd32(g_dom[0].va, kRegEnable) & 1U, g_dom[0].count,
         g_dom[0].count ? g_dom[0].lutKHz[0] / 1000 : 0,
         g_dom[0].count ? g_dom[0].lutKHz[g_dom[0].hiSlot] / 1000 : 0,
         g_dom[0].preKHz / 1000,
         rd32(g_dom[1].va, kRegEnable) & 1U, g_dom[1].count,
         g_dom[1].count ? g_dom[1].lutKHz[0] / 1000 : 0,
         g_dom[1].count ? g_dom[1].lutKHz[g_dom[1].hiSlot] / 1000 : 0,
         g_dom[1].preKHz / 1000,
         rd32(g_l3.va, kRegEnable) & 1U, g_l3.count,
         g_l3.count ? g_l3.lutKHz[0] / 1000 : 0,
         g_l3.count ? g_l3.lutKHz[g_l3.hiSlot] / 1000 : 0);

  g_epssStage = 2;
  if (g_epssMode == 1) {
    thread_terminate(current_thread());
    return;
  }

  // Initial boost for smooth boot
  for (unsigned i = 0; i < 2; ++i) {
    if (g_dom[i].count) setDomainSlot(i, g_dom[i].hiSlot);
  }
  if (g_l3.count) setL3Slot(g_l3.hiSlot);
  g_epssStage = 3;

  if (g_epssMode == 2) {
    // Re-check once after 5s in case Domain 1 came online late
    IOSleep(5000);
    for (unsigned i = 0; i < 2; ++i) {
      if (!g_dom[i].count && (rd32(g_dom[i].va, kRegEnable) & 1U)) {
        g_dom[i].preKHz = (rd32(g_dom[i].va, kRegDomainState) & 0xffU) * kXoKHz;
        parseLut(g_dom[i], true);
        if (g_dom[i].count) setDomainSlot(i, g_dom[i].hiSlot);
      }
    }
    thread_terminate(current_thread());
    return;
  }

  // Mode 3: Smart touch/frame dynamic scaling (boost 2s on touch or GUI frame, idle at ~50% LUT)
  uint64_t boostSpan = 0;
  nanoseconds_to_absolutetime(2000ULL * 1000000ULL, &boostSpan);
  uint64_t boostUntil = mach_absolute_time() + boostSpan * 5; // stay boosted for first 10s of GUI boot
  uint32_t lastTouch = native_touch_hid_reports;
  uint32_t lastFrame = native_legacy_transfer_calls;
  uint32_t curState = kStateBoost;

  for (;;) {
    IOSleep(curState == kStateOff ? 120U : 40U);
    // Late domain discovery if cluster woke up after boot
    for (unsigned i = 0; i < 2; ++i) {
      if (!g_dom[i].count && (rd32(g_dom[i].va, kRegEnable) & 1U)) {
        g_dom[i].preKHz = (rd32(g_dom[i].va, kRegDomainState) & 0xffU) * kXoKHz;
        parseLut(g_dom[i], true);
      }
    }
    const bool screenOff = (gaokun_bl_is_off() != 0U);
    uint64_t now = mach_absolute_time();
    uint32_t curTouch = native_touch_hid_reports;
    uint32_t curFrame = native_legacy_transfer_calls;
    uint32_t wantState = kStateIdle;
    if (screenOff) {
      lastTouch = curTouch;
      lastFrame = curFrame;
      wantState = kStateOff;
    } else {
      if (curState == kStateOff) {
        lastTouch = curTouch;
        lastFrame = curFrame;
        boostUntil = now + boostSpan;
        g_epssBoosts = g_epssBoosts + 1U;
      } else if (curTouch != lastTouch || curFrame != lastFrame) {
        lastTouch = curTouch;
        lastFrame = curFrame;
        if (curState != kStateBoost) g_epssBoosts = g_epssBoosts + 1U;
        boostUntil = now + boostSpan;
      }
      wantState = (now < boostUntil) ? kStateBoost : kStateIdle;
    }
    if (wantState != curState) {
      curState = wantState;
      __atomic_store_n(&g_epssState, curState, __ATOMIC_RELEASE);
      for (unsigned i = 0; i < 2; ++i) {
        if (g_dom[i].count) {
          const unsigned slot = (curState == kStateOff) ? 0U
                              : ((curState == kStateBoost) ? g_dom[i].hiSlot : g_dom[i].idleSlot);
          setDomainSlot(i, slot);
        }
      }
      if (g_l3.count) {
        const unsigned slot = (curState == kStateOff) ? 0U
                            : ((curState == kStateBoost) ? g_l3.hiSlot : g_l3.idleSlot);
        setL3Slot(slot);
      }
    }
  }
}

} // namespace

extern "C" {

void gaokun_epss_probe(void) {
  unsigned mode = 0, capMHz = 0;
  if (!PE_parse_boot_argn("gaokun-epss", &mode, sizeof(mode)) || !mode) return;
  PE_parse_boot_argn("gaokun-epss-cap", &capMHz, sizeof(capMHz));
  g_epssMode = mode;
  g_epssCapKHz = capMHz * 1000U;
  if (g_epssStage != 0) return;
  g_epssStage = 1;
  thread_t th = nullptr;
  if (kernel_thread_start(epssWorker, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}

void gaokun_epss_diag_print(int sec) {
  if (!g_epssMode) return;
  uint32_t c0 = g_dom[0].va ? (rd32(g_dom[0].va, kRegDomainState) & 0xffU) * kXoKHz / 1000 : 0;
  uint32_t c1 = g_dom[1].va ? (rd32(g_dom[1].va, kRegDomainState) & 0xffU) * kXoKHz / 1000 : 0;
  printf("[GAOKUN-DIAG +%ds] EPSS(m=%u st=%d): d0=%u/%uMHz d1=%u/%uMHz L3=%uMHz boosts=%u\n",
         sec, g_epssMode, g_epssStage,
         c0, g_dom[0].votedKHz / 1000, c1, g_dom[1].votedKHz / 1000,
         g_l3.votedKHz / 1000, g_epssBoosts);
}

void gaokun_epss_get_hud_stats(uint32_t *d0MHz, uint32_t *d1MHz,
                               uint32_t *l3MHz, uint32_t *state) {
  if (d0MHz) *d0MHz = g_dom[0].votedKHz / 1000U;
  if (d1MHz) *d1MHz = g_dom[1].votedKHz / 1000U;
  if (l3MHz) *l3MHz = g_l3.votedKHz / 1000U;
  if (state) *state = __atomic_load_n(&g_epssState, __ATOMIC_ACQUIRE);
}

} // extern "C"
