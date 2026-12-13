// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunRtc.cpp: Qualcomm PMK8280 RTC wall-clock reader for ArmDTPlatform on MateBook E Go (gaokun3).
// Boot-arg gated (`gaokun-rtc=1`). Read-only via SPMI PMIC Arbiter v5 observer channel.
// Hardware (from gaokun3/kernel sc8280xp-pmics.dtsi & sc8280xp-huawei-gaokun3.dts):
//   - pmk8280_rtc:    SID 0, periph 0x61 (PPID 0x061), ctrl=0x46 (bit 7 running), read=0x48..0x4B (u32 LE sec)
//   - pmk8280_sdam_6: SID 0, periph 0x85 (PPID 0x085), rtc-offset@bc = 0xBC..0xBF (u32 LE offset)
// Registers with ArmDTPlatform::armdt_platform_clock_register() in a static initializer so
// XNU's early IOKitInitializeTime() receives the real wall-clock time at boot!

#include "GaokunSpmi.h"
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>

extern "C" void armdt_platform_clock_register(int (*read)(uint64_t *seconds), void (*set)(uint64_t seconds))
    __attribute__((weak_import));

namespace {

static constexpr uint32_t kRtcPpid    = 0x061U;
static constexpr uint32_t kSdam6Ppid  = 0x085U;
static constexpr uint8_t  kRtcCtrl    = 0x46U;
static constexpr uint8_t  kRtcRunning = 0x80U;
static constexpr uint8_t  kRtcRead    = 0x48U;
static constexpr uint8_t  kOffsetCell = 0xBCU;

static constexpr uint64_t kEarliestValid = 1704067200ULL; // 2024-01-01 00:00 UTC
static constexpr uint64_t kLatestValid   = 2208988800ULL; // 2040-01-01 00:00 UTC

static volatile uint32_t g_rtcEnabled = 0;
static volatile int g_rtcRc = -1;
static volatile int g_rtcApid = -1;
static volatile int g_sdamApid = -1;
static volatile uint32_t g_rtcCounter = 0;
static volatile uint32_t g_rtcOffset = 0;
static volatile uint64_t g_rtcEpoch = 0;
static volatile uint32_t g_memOffset = 0;

static int readCounter(int rtcApid, uint32_t *out) {
  uint32_t ctrl = 0;
  int rc = gaokun_spmi::readObsStable(rtcApid, kRtcCtrl, 1, &ctrl);
  if (rc) return rc;
  if (!(ctrl & kRtcRunning)) return 6; // stopped
  uint32_t prev = 0, next = 0;
  rc = gaokun_spmi::readObs(rtcApid, kRtcRead, 4, &prev);
  for (unsigned i = 1; !rc && i < 4; ++i) {
    rc = gaokun_spmi::readObs(rtcApid, kRtcRead, 4, &next);
    if (rc) break;
    if (next - prev <= 1U) {
      *out = next;
      return 0;
    }
    prev = next;
  }
  return rc ? rc : 3;
}

static int gaokunClockRead(uint64_t *seconds) {
  unsigned en = 0;
  PE_parse_boot_argn("gaokun-rtc", &en, sizeof(en));
  g_rtcEnabled = en;
  if (!en || !seconds) return 1;

  if (!gaokun_spmi::ensureInit()) {
    g_rtcRc = 10;
    return 1;
  }
  int rtcApid = gaokun_spmi::findApid(kRtcPpid);
  int sdamApid = gaokun_spmi::findApid(kSdam6Ppid);
  g_rtcApid = rtcApid;
  g_sdamApid = sdamApid;
  if (rtcApid < 0) {
    g_rtcRc = 11;
    return 1;
  }

  uint32_t counter = 0;
  int rc = readCounter(rtcApid, &counter);
  g_rtcCounter = counter;
  if (rc) {
    g_rtcRc = rc;
    return 1;
  }

  uint32_t cell = 0;
  if (g_memOffset) {
    cell = g_memOffset;
  } else if (sdamApid >= 0) {
    (void)gaokun_spmi::readObsStable(sdamApid, kOffsetCell, 4, &cell);
  }
  g_rtcOffset = cell;

  uint64_t candidate = 0;
  uint64_t sum = (uint64_t)counter + (uint64_t)cell;
  if (cell != 0 && sum >= kEarliestValid && sum <= kLatestValid) {
    candidate = sum;
  } else if ((uint64_t)counter >= kEarliestValid && (uint64_t)counter <= kLatestValid) {
    candidate = (uint64_t)counter;
  }

  if (candidate == 0) {
    g_rtcRc = 4; // empty or out of range; let ArmDTPlatform fall back to build date
    return 1;
  }

  g_rtcEpoch = candidate;
  g_rtcRc = 0;
  *seconds = candidate;
  return 0;
}

static void gaokunClockSet(uint64_t seconds) {
  unsigned en = 0;
  PE_parse_boot_argn("gaokun-rtc", &en, sizeof(en));
  if (!en || seconds < kEarliestValid || seconds > UINT32_MAX) return;
  if (g_rtcApid >= 0) {
    uint32_t counter = 0;
    if (readCounter(g_rtcApid, &counter) == 0 && seconds > counter) {
      g_memOffset = (uint32_t)(seconds - counter);
    }
  }
}

struct GaokunRtcReg {
  GaokunRtcReg() {
    if (&armdt_platform_clock_register) {
      armdt_platform_clock_register(gaokunClockRead, gaokunClockSet);
    }
  }
} g_rtcReg;

} // namespace

extern "C" void gaokun_rtc_diag_print(int sec) {
  if (!g_rtcEnabled) return;
  printf("[GAOKUN-DIAG +%ds] RTC: rc=%d rtcApid=%d sdamApid=%d cnt=%u off=%u epoch=%llu\n",
         sec, g_rtcRc, g_rtcApid, g_sdamApid, g_rtcCounter, g_rtcOffset, g_rtcEpoch);
}
