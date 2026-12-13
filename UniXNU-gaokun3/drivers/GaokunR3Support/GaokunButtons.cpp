// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunButtons.cpp: Huawei MateBook E Go (gaokun3) physical Power / Vol+ / Vol- buttons.
// Boot-arg gated (`gaokun-buttons=1`).
// Uses read-only SPMI PMIC Arbiter v5 observer polling (25 ms) — zero IRQ storm or XPU write risk!
// Hardware (from gaokun3/kernel sc8280xp-huawei-gaokun3.dts & sc8280xp-pmics.dtsi):
//   - Power:    PMK8280 PON (SID 0, periph 0x13, PPID 0x013), RT_STS (0x10) bit 7 (active high)
//   - Vol Down: PMK8280 PON (SID 0, periph 0x13, PPID 0x013), RT_STS (0x10) bit 6 (active high)
//   - Vol Up:   PMC8280_1 GPIO6 (SID 1, periph 0x8d, PPID 0x18D), RT_STS (0x10) bit 0 (active low)
// Feeds NativeHidInput report 2 via native_buttons_set_sink (bit 1=Power, bit 2=Vol+, bit 3=Vol-).

#include "GaokunSpmi.h"
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>

extern "C" void gaokun_crash_hud_toggle(void);

namespace {

static constexpr uint32_t kPonPpid        = 0x013U;
static constexpr uint32_t kVolUpGpioPpid  = 0x18DU;
static constexpr uint8_t  kRegRtSts       = 0x10U;
static constexpr uint8_t  kPowerBit       = (1U << 7);
static constexpr uint8_t  kResinBit       = (1U << 6);
static constexpr uint8_t  kVolUpBit       = (1U << 0);

static constexpr uint32_t kReportPower    = (1U << 1);
static constexpr uint32_t kReportVolUp    = (1U << 2);
static constexpr uint32_t kReportVolDown  = (1U << 3);

static void (*volatile g_btnSink)(void *, uint32_t) = nullptr;
static void *volatile g_btnSinkCtx = nullptr;

static volatile int g_btnStage = 0;
static volatile uint32_t g_btnReports = 0;
static volatile uint32_t g_btnMask = 0;
static volatile uint32_t g_injectPowerTaps = 0;
static volatile uint32_t g_powerTapsSent = 0;
static int g_ponApid = -1;
static int g_volUpApid = -1;
static uint8_t g_initPon = 0;
static uint8_t g_initGpio = 0xff;

static uint32_t sampleButtons() {
  uint32_t mask = 0;
  uint8_t pon = 0, gpio = 0xff;
  if (g_ponApid >= 0 && gaokun_spmi::readObs8(g_ponApid, kRegRtSts, &pon) == 0) {
    if (pon & kPowerBit) mask |= kReportPower;
    if (pon & kResinBit) mask |= kReportVolDown;
  }
  if (g_volUpApid >= 0 && gaokun_spmi::readObs8(g_volUpApid, kRegRtSts, &gpio) == 0) {
    if ((gpio & kVolUpBit) == 0) mask |= kReportVolUp;
  }
  return mask;
}

static void buttonsThread(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-buttons");
  uint32_t ver = 0, apids = 0;
  if (!gaokun_spmi::ensureInit(&ver, &apids)) {
    g_btnStage = -1;
    printf("GaokunButtons: SPMI v5 init failed (ver=0x%x apids=%u)\n", ver, apids);
    thread_terminate(current_thread());
    return;
  }
  g_ponApid = gaokun_spmi::findApid(kPonPpid);
  g_volUpApid = gaokun_spmi::findApid(kVolUpGpioPpid);
  if (g_ponApid >= 0) (void)gaokun_spmi::readObs8(g_ponApid, kRegRtSts, &g_initPon);
  if (g_volUpApid >= 0) (void)gaokun_spmi::readObs8(g_volUpApid, kRegRtSts, &g_initGpio);

  printf("GaokunButtons: SPMI ver=0x%x apids=%u pon=%d(rt=0x%02x) volup=%d(rt=0x%02x)\n",
         ver, apids, g_ponApid, g_initPon, g_volUpApid, g_initGpio);

  if (g_ponApid < 0 && g_volUpApid < 0) {
    g_btnStage = -2;
    thread_terminate(current_thread());
    return;
  }

  g_btnStage = 2;
  uint32_t last = sampleButtons();
  g_btnMask = last;

  for (;;) {
    IOSleep(25);
    if (__atomic_exchange_n(&g_injectPowerTaps, 0U, __ATOMIC_ACQ_REL) != 0U) {
      void (*sink)(void *, uint32_t) = __atomic_load_n(&g_btnSink, __ATOMIC_ACQUIRE);
      if (sink && (last & kReportPower) == 0U) {
        sink(g_btnSinkCtx, last | kReportPower);
        IOSleep(150);
        last = sampleButtons();
        g_btnMask = last;
        sink(g_btnSinkCtx, last);
        g_btnReports = g_btnReports + 2U;
        g_powerTapsSent = g_powerTapsSent + 1U;
      }
    }
    uint32_t cur = sampleButtons();
    if (cur != last) {
      // Simple 10 ms debounce confirmation
      IOSleep(10);
      uint32_t confirm = sampleButtons();
      if (confirm == cur && confirm != last) {
        if ((cur & (kReportVolUp | kReportVolDown)) == (kReportVolUp | kReportVolDown) &&
            (last & (kReportVolUp | kReportVolDown)) != (kReportVolUp | kReportVolDown)) {
          gaokun_crash_hud_toggle();
        }
        last = confirm;
        g_btnMask = cur;
        void (*sink)(void *, uint32_t) = __atomic_load_n(&g_btnSink, __ATOMIC_ACQUIRE);
        if (sink) {
          sink(g_btnSinkCtx, cur);
          g_btnReports = g_btnReports + 1;
        }
      }
    }
  }
}

} // namespace

extern "C" {

void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *ctx) {
  g_btnSinkCtx = ctx;
  __atomic_store_n(&g_btnSink, sink, __ATOMIC_RELEASE);
}

void gaokun_buttons_inject_power_tap(void) {
  __atomic_add_fetch(&g_injectPowerTaps, 1U, __ATOMIC_ACQ_REL);
}

uint32_t gaokun_buttons_get_power_taps(void) {
  return g_powerTapsSent;
}

void gaokun_buttons_probe(void) {
  unsigned enabled = 0;
  if (!PE_parse_boot_argn("gaokun-buttons", &enabled, sizeof(enabled)) || enabled != 1) return;
  if (g_btnStage != 0) return;
  g_btnStage = 1;
  thread_t th = nullptr;
  if (kernel_thread_start(buttonsThread, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  } else {
    g_btnStage = -3;
  }
}

void gaokun_buttons_diag_print(int sec) {
  if (!g_btnStage) return;
  printf("[GAOKUN-DIAG +%ds] BTN: st=%d pon=%d(0x%02x) volup=%d(0x%02x) mask=0x%x rep=%u sink=%d\n",
         sec, g_btnStage, g_ponApid, g_initPon, g_volUpApid, g_initGpio, g_btnMask, g_btnReports,
         __atomic_load_n(&g_btnSink, __ATOMIC_ACQUIRE) ? 1 : 0);
}

} // extern "C"
