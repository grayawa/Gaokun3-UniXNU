// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunAudio.cpp: SC8280XP Huawei MateBook E Go (gaokun3) Native Quad-Speaker Audio Driver (Stage R8.2 + R8.3)
//   Hardware Path: Q6 PRM (HW votes + MCLKs) -> LPASS LPI Pinctrl (gpio10/11) + TLMM (GPIO 178/179)
//                  -> VA Macro (fsgen) + WSA Macro (RX0/RX1 48kHz) -> SoundWire v1.6 swr0 (0x03250000)
//                  -> Dual WSA8830 (DP1) -> AudioReach WSA_CODEC_DMA_RX_0 (apps_smmu SID 0x0c01, IOVA 0x10200000)
//   Modes:
//     gaokun-audio=1 : Publish IOKit ShengAudio service (ShengAudioService.cpp + ShengAudio.driver HAL) for iPadOS CoreAudio!
//     gaokun-audio=2 : Console diag mode — play 1.5s 750 Hz stereo sine test tone directly through speakers.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "GaokunQcomBus.h"
#include "ShengAudioAbi.h"

extern "C" {
#include "qcom/QcomAudioReach.h"
#include "qcom/QcomGpr.h"

extern kmod_info_t g_kernel_kmod_info;
extern volatile int32_t native_audio_service[8];
extern volatile uint64_t native_audio_clock[4];
extern volatile int native_gpu_addon_files, native_gpu_addon_written, native_gpu_addon_error;
extern volatile int native_gpu_addon4_stage, native_gpu_addon4_status;
extern void gaokun_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_ShengAudioService.cpp");
extern void sheng_audio_service_start(void);

extern const uint8_t gaokun_audio_hal_addon_data[];
extern const uint32_t gaokun_audio_hal_addon_len;

int gaokun_adsp_is_spf_ready(void);
int gaokun_adsp_gpr_send(const uint8_t *pkt, uint32_t len);
typedef void (*gaokun_adsp_gpr_rx_fn)(const uint8_t *data, uint32_t len);
void gaokun_adsp_gpr_set_rx(gaokun_adsp_gpr_rx_fn cb);
int gaokun_smmu_map_sid(uint16_t sid);
int gaokun_smmu_map_iova32(uint32_t iova32, uint64_t pa, uint32_t size);
void gaokun_smmu_read_faults(uint32_t *outGfsr, uint32_t *outCbFsr);

IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type);
int sheng_audio_request(uint32_t selector);
int gaokun_audio_hal_addon(const uint8_t **data, uint64_t *bytes);

void gaokun_audio_probe(void);
void gaokun_audio_diag_print(int sec);
void gaokun_audio_get_hud_mic(char *buf, size_t cap);
void gaokun_audio_get_hud_mic_sweep(char *buf, size_t cap);
void gaokun_audio_get_hud_hph(char *buf, size_t cap);
}

namespace {

// SC8280XP Physical Addresses
static constexpr uint64_t kTlmmBase         = 0x0F100000ULL;
static constexpr uint64_t kTlmmSize         = 0x00300000ULL;
static constexpr uint64_t kLpassTlmmBase    = 0x033C0000ULL;
static constexpr uint64_t kLpassTlmmSize    = 0x00020000ULL;
static constexpr uint64_t kLpassSlewBase    = 0x03550000ULL;
static constexpr uint64_t kLpassSlewSize    = 0x00010000ULL;
static constexpr uint64_t kLpassAudioCcBase = 0x032A9000ULL;
static constexpr uint64_t kLpassAudioCcSize = 0x00001000ULL;
static constexpr uint32_t kLpassSwrRxCgcrOff = 0x00A0u;      // 0x032A90A0, bit 1
static constexpr uint64_t kRxMacroBase      = 0x03200000ULL;
static constexpr uint64_t kRxMacroSize      = 0x00001000ULL;
static constexpr uint64_t kSwr1Base         = 0x03210000ULL;
static constexpr uint64_t kSwr1Size         = 0x00002000ULL;
static constexpr uint64_t kVaMacroBase      = 0x03370000ULL;
static constexpr uint64_t kVaMacroSize      = 0x00001000ULL;
static constexpr uint64_t kWsaMacroBase     = 0x03240000ULL;
static constexpr uint64_t kWsaMacroSize     = 0x00001000ULL;
static constexpr uint64_t kSwr0Base         = 0x03250000ULL;
static constexpr uint64_t kSwr0Size         = 0x00002000ULL;
static constexpr uint64_t kTxMacroBase      = 0x03220000ULL;
static constexpr uint64_t kTxMacroSize      = 0x00001000ULL;
static constexpr uint64_t kSwr2Base         = 0x03330000ULL;
static constexpr uint64_t kSwr2Size         = 0x00002000ULL;
static constexpr uint64_t kLpassCcTxBase    = 0x033EC000ULL; // 0x033E0000 + 0xC000
static constexpr uint64_t kLpassCcTxSize    = 0x00001000ULL;
static constexpr uint32_t kLpassSwrTxCgcrOff = 0x0010u;      // 0x033EC010, bit 1

static constexpr uint16_t kQ6ApmSmmuSid     = 0x0C01u;
static constexpr uint32_t kAudioIova32      = 0x10200000u; // SLPI uses 0x10000000
static constexpr uint32_t kAudioGprPort     = 0x2002u;

static constexpr uint32_t kRate             = SHENG_AUDIO_RATE;
static constexpr uint32_t kChannels         = SHENG_AUDIO_OUT_CHANNELS;
static constexpr uint32_t kCapChannels      = SHENG_AUDIO_IN_CHANNELS; // 1
static constexpr uint32_t kPeriodFrames     = SHENG_AUDIO_PERIOD_FRAMES; // 480 (10 ms)
static constexpr uint32_t kPeriodBytes      = kPeriodFrames * kChannels * 2u; // 1920 B
static constexpr uint32_t kCapPeriodBytes   = kPeriodFrames * kCapChannels * 2u; // 960 B
static constexpr uint32_t kRingFrames       = SHENG_AUDIO_RING_FRAMES; // 65536
static constexpr uint32_t kDmaSlots         = 8u;
static constexpr uint32_t kSlotStride       = 4096u;
static constexpr uint32_t kCapDmaOffset     = 32768u; // Upper 32 KiB of existing 64 KiB eng.dma (slots 0..7 x 4096 B)
static constexpr uint32_t kDmaBytes         = 65536u;
static constexpr uint32_t kInFlight         = 4u;
static constexpr uint32_t kCapInFlight      = 4u;
static constexpr uint32_t kLeadFrames       = 30u * kPeriodFrames; // 300 ms
static constexpr int64_t  kDriftLimit       = 3 * (int64_t)kPeriodFrames;
static constexpr uint64_t kKeepMs           = 5000u;

// SoundWire v1.6.0 / v1.7.0 (swrm_v1_3_reg_layout) registers
static constexpr uint32_t kSwrCompHwVer       = 0x000u;
static constexpr uint32_t kSwrCompCfg         = 0x004u;
static constexpr uint32_t kSwrCompStatus      = 0x014u;
static constexpr uint32_t kSwrLinkMgrEe       = 0x018u;
static constexpr uint32_t kSwrCompParams      = 0x100u;
static constexpr uint32_t kSwrIntMask         = 0x204u;
static constexpr uint32_t kSwrIntClear        = 0x208u;
static constexpr uint32_t kSwrIntCpuEn        = 0x210u;
static constexpr uint32_t kSwrVer170          = 0x01070000u;
static constexpr uint32_t kSwrCmdFifoWr       = 0x300u;
static constexpr uint32_t kSwrCmdFifoRd       = 0x304u;
static constexpr uint32_t kSwrCmdFifoCmd      = 0x308u;
static constexpr uint32_t kSwrCmdFifoStatus   = 0x30Cu;
static constexpr uint32_t kSwrCmdFifoCfg      = 0x314u;
static constexpr uint32_t kSwrCmdFifoRdData   = 0x318u;
static constexpr uint32_t kSwrEnumCfg         = 0x500u;
static constexpr uint32_t kSwrSlvDevId1Base   = 0x530u;
static constexpr uint32_t kSwrSlvDevId2Base   = 0x534u;
static constexpr uint32_t kSwrMcpFrameCtrlB0  = 0x101Cu;
static constexpr uint32_t kSwrMcpBusCtrl      = 0x1044u;
static constexpr uint32_t kSwrMcpCfg          = 0x1048u;
static constexpr uint32_t kSwrMcpStatus       = 0x104Cu;
static constexpr uint32_t kSwrMcpSlvStatus    = 0x1090u;

static inline uint32_t swrDpPortCtrlBank(uint32_t n, uint32_t bank) {
  return 0x1124u + 0x100u * (n - 1u) + 0x40u * bank;
}
static inline uint32_t swrDpPortCtrl2Bank(uint32_t n, uint32_t bank) {
  return 0x1128u + 0x100u * (n - 1u) + 0x40u * bank;
}
static inline uint32_t swrDpBlockCtrl1(uint32_t n) {
  return 0x112Cu + 0x100u * (n - 1u);
}
static inline uint32_t swrDpPortHctrlBank(uint32_t n, uint32_t bank) {
  return 0x1134u + 0x100u * (n - 1u) + 0x40u * bank;
}
static inline uint32_t swrDpBlockCtrl3Bank(uint32_t n, uint32_t bank) {
  return 0x1138u + 0x100u * (n - 1u) + 0x40u * bank;
}

// WSA8830 46-entry register init table (Linux sound/soc/codecs/wsa883x.c)
struct RegVal8 { uint16_t reg; uint8_t val; };
static const RegVal8 kWsa883xInit[] = {
  {0x3416u, 0x00u}, {0x301du, 0x02u}, {0x3433u, 0x0Au}, {0x3434u, 0x08u},
  {0x3435u, 0xF3u}, {0x3436u, 0x07u}, {0x3437u, 0x79u}, {0x3438u, 0x02u},
  {0x3439u, 0x0Bu}, {0x343au, 0x02u}, {0x343bu, 0x8Au}, {0x343cu, 0x9Bu},
  {0x343du, 0x68u}, {0x343eu, 0x54u}, {0x343fu, 0xF2u}, {0x3440u, 0x20u},
  {0x3441u, 0x83u}, {0x3442u, 0x7Fu}, {0x3443u, 0x9Du}, {0x3444u, 0x82u},
  {0x3445u, 0x8Bu}, {0x3446u, 0x9Bu}, {0x3447u, 0x3Fu}, {0x300du, 0x20u},
  {0x346cu, 0x92u}, {0x346eu, 0x0Fu}, {0x3044u, 0xC4u}, {0x347du, 0x0Fu},
  {0x347eu, 0x00u}, {0x347fu, 0x01u}, {0x347cu, 0x01u}, {0x3478u, 0x1Au},
  {0x3479u, 0x2Cu}, {0x3424u, 0x02u}, {0x3425u, 0x02u}, {0x3581u, 0x49u},
  {0x3582u, 0x80u}, {0x3583u, 0xC9u}, {0x3584u, 0x40u}, {0x3478u, 0x1Bu},
  {0x3019u, 0x00u}, {0x301eu, 0x85u}, {0x301eu, 0x87u}, {0x305du, 0x14u},
  {0x305eu, 0x1Bu}, {0x3053u, 0xE2u},
};

// 64-sample 750 Hz @ 48 kHz sine table (amplitude +-4096 ~ -18 dBFS for diag tone)
static const int16_t kSine64[64] = {
      0,   401,   799,  1189,  1567,  1931,  2276,  2598,
   2896,  3166,  3406,  3612,  3784,  3920,  4017,  4076,
   4096,  4076,  4017,  3920,  3784,  3612,  3406,  3166,
   2896,  2598,  2276,  1931,  1567,  1189,   799,   401,
      0,  -401,  -799, -1189, -1567, -1931, -2276, -2598,
  -2896, -3166, -3406, -3612, -3784, -3920, -4017, -4076,
  -4096, -4076, -4017, -3920, -3784, -3612, -3406, -3166,
  -2896, -2598, -2276, -1931, -1567, -1189,  -799,  -401
};

enum Stage : int {
  StWaitSpf  = 1,
  StPrmVotes = 2,
  StPinctrl  = 3,
  StMacros   = 4,
  StSwrInit  = 5,
  StWsaInit  = 6,
  StGraph    = 7,
  StPlaying  = 8,
  StDone     = 9,
  StServing  = 10,
};

struct AudioDiag {
  int stage = 0;
  int err = 0;
  uint32_t prmMask = 0;
  uint32_t prmFailId = 0;
  uint32_t prmFailSt = 0;
  uint32_t swrVer = 0;
  uint32_t swrFrmGen = 0;
  uint32_t swrSlvStat = 0;
  uint32_t swrBank = 0;
  uint32_t vaCoreId = 0;
  uint32_t wsaCfg0 = 0;
  uint32_t wsaCfg1 = 0;
  uint32_t numSlaves = 0;
  uint8_t slvDev[2] = {0, 0};
  uint32_t slvIdLo[2] = {0, 0};
  uint16_t slvIdHi[2] = {0, 0};
  uint8_t wsaVar[2] = {0xff, 0xff};
  uint8_t wsaVer[2] = {0xff, 0xff};
  uint8_t fsmSta[2] = {0xff, 0xff};
  uint8_t fsmErr[2] = {0xff, 0xff};
  int smmuRc = -99;
  int iovaRc = -99;
  uint32_t gfsr = 0, cbFsr = 0;
  uint32_t graphStep = 0;
  uint32_t graphSt = 0;
  uint32_t memHandle = 0;
  uint32_t periodsTx = 0;
  uint32_t periodsDone = 0;
  uint32_t writeErrs = 0;
  uint32_t resyncs = 0;
  uint32_t starts = 0, stops = 0;
  uint32_t wcdSlaves = 0;
  uint8_t  wcdDev = 0;
  uint32_t wcdIdLo = 0;
  uint16_t wcdIdHi = 0;
  uint8_t  wcdChipId[2] = {0xff, 0xff};
  uint8_t  wcdMicb1 = 0xff, wcdMicb3 = 0xff;
  uint8_t  vaDmicCtl = 0xff, vaMux0 = 0xff, vaTx0Ctl = 0xff;
  uint32_t capGraphOk = 0;
  uint32_t capGraphStep = 0;
  uint32_t capGraphSt = 0;
  int      capGraphErr = 0;
  uint32_t capStarts = 0, capStops = 0;
  uint32_t capRx = 0, capDone = 0, capErrs = 0, capResyncs = 0;
  uint32_t capPeak = 0;
  uint32_t capMaxPeak = 0;
  uint64_t capPeakMs = 0;
  uint32_t swrTxVer = 0;
  uint32_t swrTxFrm = 0;
  uint32_t swrTxSlvStat = 0;
  uint8_t  activeDmic = 1;   // DMIC1 (falling edge, -90 dBFS noise floor on gaokun3)
  uint8_t  activeClkDiv = 2; // DIV_4 = 2.4 MHz (clean avg=1..2 across DMIC0/1/2)
  uint8_t  activeDecMode = 0;
  uint8_t  activeGainDb = 16;
  uint32_t capLastBytes = 0;
  char     sweepHud[176] = {};
  uint32_t swrRxVer = 0;
  uint32_t swrRxFrm = 0;
  uint32_t swrRxSlaves = 0;
  uint8_t  wcdRxDev = 0;
  uint32_t swrRxBank = 0;
  uint32_t wcdRxIdLo = 0;
  uint16_t wcdRxIdHi = 0;
  uint32_t rxPathCtl0 = 0;
  uint32_t rxPathCfg0 = 0;
  uint32_t hphGraphOk = 0;
  uint32_t hphGraphStep = 0;
  uint32_t hphGraphSt = 0;
  int      hphGraphErr = 0;
  uint32_t hsCapGraphOk = 0;
  uint32_t hsCapGraphStep = 0;
  uint32_t hsCapGraphSt = 0;
  int      hsCapGraphErr = 0;
  uint32_t jackType = 0; // 0=unplugged, 1=headphone, 2=headset
  uint32_t adcMv = 0;
  uint8_t  mbhcRes3 = 0;
  uint8_t  mbhcIntr0 = 0;
  uint8_t  hphSup = 0;
  uint8_t  hphAna = 0;
  uint8_t  hphStaL = 0;
  uint8_t  hphStaR = 0;
};

static AudioDiag g_diag;
static unsigned g_audioMode = 0;

static void setStage(int s) { g_diag.stage = s; }
static void setFail(int s, int e) { g_diag.err = e; g_diag.stage = -s; }

static uint64_t udivShl32(uint64_t a, uint64_t d) {
  // (a << 32) / d without __udivti3 (kernel has no 128-bit division); result must fit 64 bits.
  if (!d) return 0;
  uint64_t q = 0, r = 0;
  for (int i = 95; i >= 0; --i) {
    uint64_t bit = (i >= 32) ? ((a >> (i - 32)) & 1u) : 0u;
    r = (r << 1) | bit;
    if (r >= d) { r -= d; if (i < 64) q |= (1ULL << i); }
  }
  return q;
}

static uint64_t nowMs() {
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000ULL;
}

// ---- Thread-safe GPR answer FIFO (fed by adspWorker -> drained by audioWorker) ----
static constexpr uint32_t kAnsQSize = 64u;
struct AnsItem { int kind; ArAnswer ans; };
static IOLock *g_qLock = nullptr;
static AnsItem g_ansQ[kAnsQSize];
static uint32_t g_qHead = 0, g_qCount = 0;
static uint32_t g_nextToken = 1u;

// ---- Shared ShengAudio service state ----
static IOBufferMemoryDescriptor *g_ctlDesc = nullptr;
static IOBufferMemoryDescriptor *g_outRingDesc = nullptr;
static IOBufferMemoryDescriptor *g_inRingDesc = nullptr;
static ShengAudioControl *g_ctl = nullptr;
static int16_t *g_outRing = nullptr;
static int16_t *g_inRing = nullptr;
static volatile uint32_t g_serving = 0;
static volatile uint32_t g_want = 0;

static void wakeWorker() {
  if (!g_qLock) return;
  IOLockLock(g_qLock);
  IOLockWakeup(g_qLock, &g_qCount, false);
  IOLockUnlock(g_qLock);
}

static void audioGprRx(const uint8_t *data, uint32_t len) {
  ArAnswer a;
  int kind = ar_parse(data, len, &a);
  if (kind == ArBad || !g_qLock) return;
  IOLockLock(g_qLock);
  if (g_qCount < kAnsQSize) {
    uint32_t tail = (g_qHead + g_qCount) % kAnsQSize;
    g_ansQ[tail].kind = kind;
    g_ansQ[tail].ans = a;
    g_qCount++;
  }
  IOLockWakeup(g_qLock, &g_qCount, false);
  IOLockUnlock(g_qLock);
}

static bool popAnswer(uint32_t timeoutMs, int *outKind, ArAnswer *outAns) {
  if (!g_qLock) return false;
  uint64_t deadline = 0;
  clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
  IOLockLock(g_qLock);
  while (g_qCount == 0u) {
    uint64_t now = mach_absolute_time();
    if (now >= deadline) {
      IOLockUnlock(g_qLock);
      return false;
    }
    (void)IOLockSleepDeadline(g_qLock, &g_qCount, deadline, THREAD_UNINT);
  }
  AnsItem it = g_ansQ[g_qHead];
  g_qHead = (g_qHead + 1u) % kAnsQSize;
  g_qCount--;
  IOLockUnlock(g_qLock);
  if (outKind) *outKind = it.kind;
  if (outAns) *outAns = it.ans;
  return true;
}

static int sendGprRetry(const uint8_t *pkt, uint32_t len) {
  for (int tries = 0; tries < 25; ++tries) {
    if (gaokun_adsp_gpr_send(pkt, len) == 0) return 0;
    IOSleep(10);
  }
  return -11;
}

// Forward declaration for handling stray ArWriteDone during RPCs
struct AudioEngine;
static AudioEngine *g_engine = nullptr;

// ---- MMIO Helpers ----
struct MmioRegion {
  IOMemoryMap *map = nullptr;
  volatile uint32_t *base = nullptr;

  bool open(uint64_t phys, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, size);
    if (!mem) return false;
    map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    if (!map) return false;
    base = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    return base != nullptr;
  }
  void close() {
    if (map) { map->release(); map = nullptr; base = nullptr; }
  }
  uint32_t r32(uint32_t off) const {
    uint32_t v = base[off >> 2];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
  }
  void w32(uint32_t off, uint32_t v) const {
    __asm__ volatile("dsb st" ::: "memory");
    base[off >> 2] = v;
    __asm__ volatile("dsb sy" ::: "memory");
  }
  void upd32(uint32_t off, uint32_t mask, uint32_t val) const {
    uint32_t cur = r32(off);
    w32(off, (cur & ~mask) | (val & mask));
  }
};

// ---- SoundWire v1.6 Master Driver (swr0 @ 0x03250000) ----
struct SwrMaster {
  MmioRegion mmio;
  uint32_t wrFifoDepth = 16u;
  uint8_t wcmdId = 0;
  uint8_t rcmdId = 0;

  static uint32_t packCmd(uint8_t *cmdId, uint8_t data, uint8_t dev, uint16_t reg) {
    uint8_t id = *cmdId;
    if (id != 0x0Fu) {
      id = (id < 14u) ? (uint8_t)(id + 1u) : 0u;
      *cmdId = id;
    }
    return (uint32_t)reg | ((uint32_t)id << 16) | ((uint32_t)dev << 20) | ((uint32_t)data << 24);
  }

  bool waitWrAvail() const {
    for (int i = 0; i < 40; ++i) {
      if (((mmio.r32(kSwrCmdFifoStatus) >> 8) & 0x1Fu) < wrFifoDepth) return true;
      IODelay(500);
    }
    return false;
  }

  bool waitWrDone() const {
    for (int i = 0; i < 40; ++i) {
      if (((mmio.r32(kSwrCmdFifoStatus) >> 8) & 0x1Fu) == 0u) return true;
      IODelay(500);
    }
    return false;
  }

  bool waitRdAvail() const {
    for (int i = 0; i < 40; ++i) {
      if (((mmio.r32(kSwrCmdFifoStatus) >> 16) & 0x1Fu) > 0u) return true;
      IODelay(500);
    }
    return false;
  }

  int writeReg(uint8_t dev, uint16_t reg, uint8_t data) {
    if (!waitWrAvail()) return -60;
    uint32_t val;
    if (dev == 15u) {
      uint8_t bcast = 0x0Fu;
      val = packCmd(&bcast, data, dev, reg);
    } else {
      val = packCmd(&wcmdId, data, dev, reg);
    }
    mmio.w32(kSwrCmdFifoWr, val);
    if (dev == 15u) {
      (void)waitWrDone();
      IOSleep(15);
    } else {
      IODelay(120);
    }
    return 0;
  }

  int readReg(uint8_t dev, uint16_t reg, uint8_t *outVal) {
    if (!waitWrAvail()) return -60;
    uint32_t val = packCmd(&rcmdId, 1u, dev, reg);
    IODelay(100);
    mmio.w32(kSwrCmdFifoRd, val);
    IODelay(250);
    if (!waitRdAvail()) return -60;
    for (int attempt = 0; attempt < 3; ++attempt) {
      uint32_t raw = mmio.r32(kSwrCmdFifoRdData);
      uint8_t id = (uint8_t)((raw >> 8) & 0x0Fu);
      if (id == rcmdId) {
        if (outVal) *outVal = (uint8_t)(raw & 0xFFu);
        return 0;
      }
      IODelay(500);
      mmio.w32(kSwrCmdFifoCmd, 1u);
      if (attempt < 2) {
        mmio.w32(kSwrCmdFifoRd, val);
        IODelay(250);
        if (!waitRdAvail()) return -60;
      }
    }
    return -5;
  }

  int updateReg(uint8_t dev, uint16_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int rc = readReg(dev, reg, &cur);
    if (rc != 0) return rc;
    return writeReg(dev, reg, (uint8_t)((cur & ~mask) | (val & mask)));
  }
};

struct AudioEngine {
  SwrMaster swr, swrTx, swrRx;
  MmioRegion va, wsa, txMacro, rxMacro, audioCc;
  IOBufferMemoryDescriptor *dma = nullptr;
  uint8_t *dmaVa = nullptr;
  uint64_t dspAddr = 0;
  uint32_t memHandle = 0;
  bool running = false;
  bool toneMode = false;
  bool activeHphOut = false;
  bool activeHsIn = false;
  bool hphPaOn = false;
  uint32_t inFlight = 0;
  uint64_t nextPeriod = 0, donePeriod = 0, firstPeriod = 0;
  int64_t baseLead = 0;
  uint64_t stopAskedMs = 0;
  bool capRunning = false;
  uint32_t capInFlight = 0;
  uint64_t capNextSeq = 0;
  uint64_t capDonePeriods = 0;
  uint64_t capWriteFrame = 0;
  int64_t capBaseLag = 0;
  uint64_t capStopAskedMs = 0;
  int16_t *loopRecBuf = nullptr;
  uint32_t loopRecCap = 0;
  uint32_t loopRecPos = 0;
  uint32_t loopPopPeak = 0;
  uint32_t loopSteadyPeak = 0;
  const int16_t *loopPlayBuf = nullptr;
  uint32_t loopPlayLen = 0;
  uint32_t loopPlayPos = 0;
  bool probeForceZero = false;
  bool probeNoMicBias = false;
  bool probeOverride = false;
  uint8_t probeDmic = 0;
  uint8_t probeClkDiv = 0;
  uint8_t probeDecMode = 0;
  uint8_t probeGainDb = 0;
  bool probeStatsActive = false;
  int64_t probeSum = 0;
  uint64_t probeAbsSum = 0;
  uint32_t probePeak = 0;
  uint32_t probeCnt = 0;
  int16_t probeSample[4] = {};
  bool probeSampleCaptured = false;

  void powerMicBias(bool on) {
    if (g_diag.wcdDev == 0u || !swrTx.mmio.base) return;
    uint8_t dev = g_diag.wcdDev;
    if (on) {
      (void)swrTx.updateReg(dev, 0x3409u, 0xF0u, 0xF0u); // DIG_CLK_CTL
      (void)swrTx.updateReg(dev, 0x3408u, 0x10u, 0x10u); // ANA_CLK_CTL
      (void)swrTx.updateReg(dev, 0x3417u, 0x01u, 0x01u); // ANA_TX_CLK_CTL
      (void)swrTx.updateReg(dev, 0x3022u, 0xC0u, 0x40u); // MICB1_EN = 1
      (void)swrTx.updateReg(dev, 0x3025u, 0xC0u, 0x40u); // MICB3_EN = 1
      IOSleep(2);
      (void)swrTx.readReg(dev, 0x3022u, &g_diag.wcdMicb1);
      (void)swrTx.readReg(dev, 0x3025u, &g_diag.wcdMicb3);
    } else {
      (void)swrTx.updateReg(dev, 0x3022u, 0xC0u, 0x00u);
      (void)swrTx.updateReg(dev, 0x3025u, 0xC0u, 0x00u);
    }
  }

  void initWcd938x() {
    MmioRegion lpassCcTx;
    if (!txMacro.open(kTxMacroBase, kTxMacroSize) ||
        !lpassCcTx.open(kLpassCcTxBase, kLpassCcTxSize) ||
        !swrTx.mmio.open(kSwr2Base, kSwr2Size)) {
      txMacro.close();
      lpassCcTx.close();
      swrTx.mmio.close();
      return;
    }
    txMacro.upd32(0x0090u, 1u, 1u); // TOP_CSR_FREQ_MCLK
    txMacro.upd32(0x0000u, 1u, 1u); // MCLK_CONTROL: MCLK_ENABLE
    txMacro.upd32(0x0004u, 1u, 1u); // FS_CNT_CONTROL: FS_CNT_ENABLE
    txMacro.upd32(0x0008u, 2u, 2u); // SWR_CONTROL: assert SWR_RST
    txMacro.upd32(0x0008u, 1u, 1u); // SWR_CONTROL: enable SWR_CLK
    txMacro.upd32(0x0008u, 2u, 0u); // SWR_CONTROL: deassert SWR_RST

    if (va.base) {
      va.upd32(0x00D0u, 0xEEu, 0xCCu); // CDC_VA_TOP_CSR_SWR_MIC_CTL0: DIV1
      va.upd32(0x00D4u, 0xEEu, 0xCCu); // CDC_VA_TOP_CSR_SWR_MIC_CTL1: DIV1
      va.upd32(0x00D8u, 0xEEu, 0xCCu); // CDC_VA_TOP_CSR_SWR_MIC_CTL2: DIV1
      va.upd32(0x0008u, 0x02u, 0x02u); // CDC_VA_CLK_RST_CTRL_SWR_CONTROL: assert SWR_RST
      va.upd32(0x0008u, 0x01u, 0x01u); // CDC_VA_CLK_RST_CTRL_SWR_CONTROL: enable SWR_CLK
      va.upd32(0x0008u, 0x02u, 0x00u); // CDC_VA_CLK_RST_CTRL_SWR_CONTROL: deassert SWR_RST
    }

    lpassCcTx.upd32(kLpassSwrTxCgcrOff, (1u << 1), (1u << 1));
    IODelay(100);
    lpassCcTx.upd32(kLpassSwrTxCgcrOff, (1u << 1), 0u);
    (void)lpassCcTx.r32(kLpassSwrTxCgcrOff);
    lpassCcTx.close();
    IOSleep(5);

    g_diag.swrTxVer = swrTx.mmio.r32(kSwrCompHwVer);
    uint32_t wrDepth = (swrTx.mmio.r32(kSwrCompParams) >> 10) & 0x1Fu;
    swrTx.wrFifoDepth = wrDepth ? wrDepth : 16u;
    static constexpr uint32_t kFrameCtrlVal = (1u << 3) | 7u;
    swrTx.mmio.w32(kSwrMcpFrameCtrlB0, kFrameCtrlVal);
    swrTx.mmio.w32(kSwrEnumCfg, 1u);
    swrTx.mmio.w32(kSwrIntMask, 0x1FFFFu);
    swrTx.mmio.upd32(kSwrMcpCfg, (0x1Fu << 17), (0x1Fu << 17));
    if (g_diag.swrTxVer == kSwrVer170) {
      swrTx.mmio.w32(kSwrLinkMgrEe, 1u);              // SWRM_EE_CPU = 1
      swrTx.mmio.w32(kSwrMcpBusCtrl, (1u << 1) << 1); // SWRM_MCP_BUS_CLK_START << 1
    } else {
      swrTx.mmio.w32(kSwrMcpBusCtrl, (1u << 1));
    }
    swrTx.mmio.w32(kSwrCmdFifoCfg, 0x7u | (1u << 31));
    swrTx.mmio.w32(kSwrCompCfg, 1u);
    swrTx.mmio.w32(kSwrCompCfg, 2u);
    swrTx.mmio.w32(kSwrIntClear, 0xFFFFFFFFu);
    swrTx.mmio.w32(kSwrIntCpuEn, 0x1FFFFu);
    swrTx.mmio.w32(kSwrCompCfg, 3u);

    uint32_t slvStat = 0;
    auto pollSlaves = [&](uint32_t maxMs) -> uint32_t {
      uint32_t attached = 0;
      for (uint32_t ms = 0; ms < maxMs; ms += 10u) {
        g_diag.swrTxFrm = swrTx.mmio.r32(kSwrCompStatus) & 1u;
        slvStat = swrTx.mmio.r32(kSwrMcpSlvStatus);
        attached = 0;
        for (uint32_t d = 1u; d <= 11u; ++d) {
          if (((slvStat >> (d * 2u)) & 3u) == 1u) attached++;
        }
        if (attached >= 1u) break;
        IOSleep(10);
      }
      return attached;
    };
    if (pollSlaves(250u) == 0u) {
      MmioRegion tlmm;
      if (tlmm.open(kTlmmBase, kTlmmSize)) {
        uint32_t off = 106u * 0x1000u;
        tlmm.w32(off + 0x4u, 0u);
        tlmm.w32(off + 0x0u, (1u << 9));
        IOSleep(2);
        tlmm.w32(off + 0x4u, (1u << 1));
        tlmm.close();
        IOSleep(10);
      }
      (void)pollSlaves(400u);
    }
    g_diag.swrTxFrm = swrTx.mmio.r32(kSwrCompStatus) & 1u;
    g_diag.swrTxSlvStat = slvStat;
    for (uint32_t d = 1u; d <= 11u; ++d) {
      if (((slvStat >> (d * 2u)) & 3u) == 1u) {
        g_diag.wcdSlaves++;
        if (g_diag.wcdDev == 0u) {
          g_diag.wcdDev = (uint8_t)d;
          g_diag.wcdIdLo = swrTx.mmio.r32(kSwrSlvDevId1Base + 8u * d);
          g_diag.wcdIdHi = (uint16_t)(swrTx.mmio.r32(kSwrSlvDevId2Base + 8u * d) & 0xFFFFu);
        }
      }
    }
    if (g_diag.wcdDev != 0u) {
      uint8_t dev = g_diag.wcdDev;
      (void)swrTx.readReg(dev, 0x3403u, &g_diag.wcdChipId[0]);
      (void)swrTx.readReg(dev, 0x3404u, &g_diag.wcdChipId[1]);
      (void)swrTx.updateReg(dev, 0x3103u, 0x0Eu, 0x0Eu);
      (void)swrTx.updateReg(dev, 0x3103u, 0x80u, 0x80u);
      IOSleep(2);
      (void)swrTx.updateReg(dev, 0x3103u, 0x40u, 0x40u);
      IOSleep(2);
      (void)swrTx.updateReg(dev, 0x312Au, 0x10u, 0x00u);
      (void)swrTx.updateReg(dev, 0x3029u, 0xF0u, 0x80u);
      (void)swrTx.updateReg(dev, 0x3001u, 0x80u, 0x80u);
      (void)swrTx.updateReg(dev, 0x3001u, 0x40u, 0x40u);
      IOSleep(12);
      (void)swrTx.updateReg(dev, 0x3001u, 0x40u, 0x00u);
      (void)swrTx.updateReg(dev, 0x345Bu, 0x02u, 0x02u);
      // Complete wcd938x_io_init settings (RX DAC/RDAC + TXFE + TX_REQ_FB + HPH surge)
      (void)swrTx.updateReg(dev, 0x3132u, 0xF0u, 0x00u); // HPH_NEW_INT_RDAC_GAIN_CTL
      (void)swrTx.updateReg(dev, 0x3140u, 0x1Fu, 0x15u); // HPH_NEW_INT_RDAC_HD2_CTL_L_NEW
      (void)swrTx.updateReg(dev, 0x3141u, 0x1Fu, 0x15u); // HPH_NEW_INT_RDAC_HD2_CTL_R_NEW
      (void)swrTx.updateReg(dev, 0x30DDu, 0xC0u, 0x80u); // HPH_REFBUFF_UHQA_CTL
      (void)swrTx.writeReg(dev, 0x31E1u, 0x14u);         // TXFE_ICTRL_STG2CASC_ULP
      (void)swrTx.updateReg(dev, 0x31DFu, 0x1Fu, 0x08u); // TXFE_ICTRL_STG2MAIN_ULP
      (void)swrTx.writeReg(dev, 0x34D0u, 0x55u);         // DIGITAL_TX_REQ_FB_CTL_0
      (void)swrTx.writeReg(dev, 0x34D1u, 0x44u);         // DIGITAL_TX_REQ_FB_CTL_1
      (void)swrTx.writeReg(dev, 0x34D2u, 0x11u);         // DIGITAL_TX_REQ_FB_CTL_2
      (void)swrTx.writeReg(dev, 0x34D3u, 0x00u);         // DIGITAL_TX_REQ_FB_CTL_3
      (void)swrTx.writeReg(dev, 0x34D4u, 0x00u);         // DIGITAL_TX_REQ_FB_CTL_4
      (void)swrTx.updateReg(dev, 0x308Fu, 0x01u, 0x00u); // TX_3_4_TEST_BLK_EN2
      (void)swrTx.updateReg(dev, 0x30E2u, 0xC0u, 0xC0u); // HPH_SURGE_HPHLR_SURGE_EN
      (void)swrTx.updateReg(dev, 0x306Bu, 0xE0u, 0xE0u); // MICB1_TEST_CTL_1
      (void)swrTx.updateReg(dev, 0x306Eu, 0xE0u, 0xE0u); // MICB2_TEST_CTL_1
      (void)swrTx.updateReg(dev, 0x3071u, 0xE0u, 0xE0u); // MICB3_TEST_CTL_1
      (void)swrTx.updateReg(dev, 0x3074u, 0xE0u, 0xE0u); // MICB4_TEST_CTL_1
      (void)swrTx.updateReg(dev, 0x3022u, 0x3Fu, 0x10u); // ANA_MICB1 = 1.8V
      (void)swrTx.updateReg(dev, 0x3023u, 0x3Fu, 0x10u); // ANA_MICB2 = 1.8V
      (void)swrTx.updateReg(dev, 0x3025u, 0x3Fu, 0x10u); // ANA_MICB3 = 1.8V
      (void)swrTx.readReg(dev, 0x3022u, &g_diag.wcdMicb1);
      (void)swrTx.readReg(dev, 0x3025u, &g_diag.wcdMicb3);

      // Configure swr2 (TX) DP1 for WCD938X_ADC2 (slave DP1 bit1 <-> master DP1, lane 0)
      uint32_t nextBank = (swrTx.mmio.r32(kSwrMcpStatus) & 1u) ^ 1u;
      uint16_t bOff = nextBank ? 0x30u : 0x20u;
      (void)swrTx.writeReg(dev, 0x0102u, 0x00u);                        // DP1 PortCtrl = ISOCH/NORMAL
      (void)swrTx.writeReg(dev, 0x0103u, 0x00u);                        // DP1 BlockCtrl1 = 1-bit (bps-1=0)
      (void)swrTx.writeReg(dev, (uint16_t)(0x0100u | (bOff + 2u)), 0x01u); // SampleCtrl1 (si=0x01)
      (void)swrTx.writeReg(dev, (uint16_t)(0x0100u | (bOff + 4u)), 0x01u); // OffsetCtrl1 (off1=1)
      (void)swrTx.writeReg(dev, (uint16_t)(0x0100u | (bOff + 8u)), 0x00u); // LaneCtrl = 0
      (void)swrTx.writeReg(dev, (uint16_t)(0x0100u | (bOff + 0u)), 0x02u); // ChannelEn = BIT(1) ADC2

      swrTx.mmio.w32(swrDpBlockCtrl1(1u), 0x00u);
      swrTx.mmio.w32(swrDpPortCtrl2Bank(1u, nextBank), 0x00u);
      swrTx.mmio.w32(swrDpPortHctrlBank(1u, nextBank), 0xF0u);
      swrTx.mmio.w32(swrDpPortCtrlBank(1u, nextBank), (0x02u << 24) | (0x00u << 16) | (0x01u << 8) | 0x01u);
      swrTx.mmio.w32(kSwrMcpFrameCtrlB0 + 0x40u * nextBank, kFrameCtrlVal);
      (void)swrTx.writeReg(15u, nextBank ? 0x0070u : 0x0060u, (uint8_t)kFrameCtrlVal);

      initMbhc();
    }
    printf("GaokunAudio: SWR2 ver=0x%08x frm=%u slvStat=0x%x WCD9380 found=%u d=%u id=%04x%08x chip=%02x%02x mb=%02x/%02x\n",
           g_diag.swrTxVer, g_diag.swrTxFrm, g_diag.swrTxSlvStat,
           g_diag.wcdSlaves, g_diag.wcdDev, g_diag.wcdIdHi, g_diag.wcdIdLo,
           g_diag.wcdChipId[0], g_diag.wcdChipId[1], g_diag.wcdMicb1, g_diag.wcdMicb3);
  }

  void initMbhc() {
    if (g_diag.wcdDev == 0u || !swrTx.mmio.base) return;
    uint8_t dev = g_diag.wcdDev;
    // Edge-triggered IRQs, unmask MBHC_SW_DET (bit 4 of MASK_0), clear stale IRQs
    (void)swrTx.writeReg(dev, 0x3474u, 0x00u); // INTR_LEVEL_0
    (void)swrTx.writeReg(dev, 0x3475u, 0x00u); // INTR_LEVEL_1
    (void)swrTx.writeReg(dev, 0x3476u, 0x00u); // INTR_LEVEL_2
    (void)swrTx.writeReg(dev, 0x346Bu, 0xEFu); // INTR_MASK_0: enable MBHC_SW_DET
    (void)swrTx.writeReg(dev, 0x346Cu, 0xFFu); // INTR_MASK_1
    (void)swrTx.writeReg(dev, 0x346Du, 0xFFu); // INTR_MASK_2
    (void)swrTx.writeReg(dev, 0x3471u, 0xFFu); // INTR_CLEAR_0
    (void)swrTx.writeReg(dev, 0x3472u, 0xFFu); // INTR_CLEAR_1
    (void)swrTx.writeReg(dev, 0x3473u, 0xFFu); // INTR_CLEAR_2

    (void)swrTx.updateReg(dev, 0x31B1u, 0x1Fu, 0x01u); // HS_L_DET pull-up = 2uA
    (void)swrTx.updateReg(dev, 0x3122u, 0x0Fu, 0x06u); // INSREM_DBNC = 96 ms
    (void)swrTx.updateReg(dev, 0x3120u, 0x83u, 0x82u); // RCO_EN=1, BTN_DBNC=16 ms
    (void)swrTx.updateReg(dev, 0x3121u, 0x03u, 0x01u); // HS_VREF = 1.5V
    (void)swrTx.updateReg(dev, 0x3015u, 0x01u, 0x01u); // ANA_MBHC_BIAS_EN=1
    // L_DET_EN=1, MECH_DET_TYPE=1 (ins), HPHL_NO=1, GND_NO=1, HSL_PULLUP_COMP_EN=1, 100K_TO_GND=1
    (void)swrTx.writeReg(dev, 0x3014u, 0xBDu);
    IOSleep(120); // Allow initial 96 ms hardware debounce to latch if already plugged
  }

  void initRxAndSwr1(bool isV25Plus) {
    if (!rxMacro.open(kRxMacroBase, kRxMacroSize) ||
        !swrRx.mmio.open(kSwr1Base, kSwr1Size) ||
        !audioCc.base) {
      rxMacro.close();
      swrRx.mmio.close();
      return;
    }

    rxMacro.upd32(0x0100u, 0x03u, 0x03u); // CDC_RX_CLK_RST_CTRL_MCLK_CONTROL: MCLK + MCLK2
    rxMacro.upd32(0x0104u, 0x03u, 0x01u); // CDC_RX_CLK_RST_CTRL_FS_CNT_CONTROL: clr=0, en=1
    rxMacro.upd32(0x0108u, 0x02u, 0x02u); // assert SWR_RESET
    rxMacro.upd32(0x0108u, 0x01u, 0x01u); // enable SWR_CLK
    rxMacro.upd32(0x0108u, 0x02u, 0x00u); // deassert SWR_RESET

    audioCc.upd32(kLpassSwrRxCgcrOff, (1u << 1), (1u << 1));
    IODelay(100);
    audioCc.upd32(kLpassSwrRxCgcrOff, (1u << 1), 0u);
    (void)audioCc.r32(kLpassSwrRxCgcrOff);
    IOSleep(5);

    g_diag.swrRxVer = swrRx.mmio.r32(kSwrCompHwVer);
    uint32_t wrDepth = (swrRx.mmio.r32(kSwrCompParams) >> 10) & 0x1Fu;
    swrRx.wrFifoDepth = wrDepth ? wrDepth : 16u;
    static constexpr uint32_t kFrameCtrlVal = (1u << 3) | 7u; // 50 rows x 16 cols
    swrRx.mmio.w32(kSwrMcpFrameCtrlB0, kFrameCtrlVal);
    swrRx.mmio.w32(kSwrEnumCfg, 1u);
    swrRx.mmio.w32(kSwrIntMask, 0x1FFFFu);
    swrRx.mmio.w32(kSwrIntClear, 0x1FFFFu);
    swrRx.mmio.upd32(kSwrMcpCfg, (0x1Fu << 17), (0x1Fu << 17));
    swrRx.mmio.w32(kSwrMcpBusCtrl, (1u << 1));
    swrRx.mmio.w32(kSwrCmdFifoCfg, 0x7u | (1u << 31));
    swrRx.mmio.w32(kSwrCompCfg, 1u);

    uint32_t slvStat = 0;
    for (uint32_t ms = 0; ms < 400u; ms += 10u) {
      g_diag.swrRxFrm = swrRx.mmio.r32(kSwrCompStatus) & 1u;
      slvStat = swrRx.mmio.r32(kSwrMcpSlvStatus);
      uint32_t attached = 0;
      for (uint32_t d = 1u; d <= 11u; ++d) {
        if (((slvStat >> (d * 2u)) & 3u) == 1u) attached++;
      }
      if (attached >= 1u) break;
      IOSleep(10);
    }
    g_diag.swrRxFrm = swrRx.mmio.r32(kSwrCompStatus) & 1u;
    for (uint32_t d = 1u; d <= 11u; ++d) {
      if (((slvStat >> (d * 2u)) & 3u) == 1u) {
        g_diag.swrRxSlaves++;
        if (g_diag.wcdRxDev == 0u) {
          g_diag.wcdRxDev = (uint8_t)d;
          g_diag.wcdRxIdLo = swrRx.mmio.r32(kSwrSlvDevId1Base + 8u * d);
          g_diag.wcdRxIdHi = (uint16_t)(swrRx.mmio.r32(kSwrSlvDevId2Base + 8u * d) & 0xFFFFu);
        }
      }
    }

    if (g_diag.wcdRxDev != 0u) {
      // Configure rxmacro interpolators RX0 (HPHL) & RX1 (HPHR)
      uint32_t stride = isV25Plus ? 0xC0u : 0x80u;
      rxMacro.w32(0x0180u, 5u); // INP_MUX_RX_INT0_CFG0 = INTn_1_INP_SEL_RX0 (5)
      rxMacro.w32(0x0188u, 6u); // INP_MUX_RX_INT1_CFG0 = INTn_1_INP_SEL_RX1 (6)
      rxMacro.upd32(0x0200u, 0x01u, 0x01u); // CLSH_CRC: CLK_EN
      rxMacro.w32(0x0220u, 0xC0u);          // CLSH_K1_LSB
      rxMacro.upd32(0x021Cu, 0x0Fu, 0x00u); // CLSH_K1_MSB
      rxMacro.upd32(0x020Cu, 0x3Fu, 0x1Cu); // CLSH_HPH_V_PA = 0x1C
      rxMacro.upd32(0x0208u, 0x07u, 0x00u); // CLSH_DECAY_CTRL
      rxMacro.upd32(0x0028u, 0x80u, 0x80u); // TOP_HPHL_COMP_LUT: LUT_BYPASS
      rxMacro.upd32(0x003Cu, 0x80u, 0x80u); // TOP_HPHR_COMP_LUT: LUT_BYPASS
      rxMacro.upd32(0x081Cu, 0x20u, 0x00u); // COMPANDER0_CTL7: HPH_LOW_PWR_MODE=0 (LOHIFI)
      rxMacro.upd32(0x085Cu, 0x20u, 0x00u); // COMPANDER1_CTL7: HPH_LOW_PWR_MODE=0 (LOHIFI)

      for (uint32_t n = 0; n < 2u; ++n) {
        uint32_t b = 0x0400u + stride * n;
        rxMacro.upd32(b + 0x34u, 0x07u, 0x02u); // PATH_SEC7: DSM_OUT_DELAY_TWO_SAMPLE
        rxMacro.w32(b + 0x00u, 0x14u);          // PATH_CTL: PGA_MUTE=1 + 48 kHz
        rxMacro.upd32(b + 0x40u, 0x01u, 0x01u); // PATH_DSM_CTL: DSM_CLK_EN=1
        rxMacro.upd32(b + 0x0Cu, 0x03u, 0x03u); // PATH_CFG2: HPF_CUT_FREQ=3
        rxMacro.upd32(b + 0x10u, 0x03u, 0x03u); // PATH_CFG3: DC_COEFF_SEL=3
        rxMacro.upd32(b + 0x08u, 0x13u, 0x01u); // PATH_CFG1: SIDETONE_EN=0, EAR_SEL=0, CLSH_DSM_OUT=1
        rxMacro.upd32(b + 0x04u, 0x4Au, 0x48u); // PATH_CFG0: CLSH_EN=1, DLY_ZN_EN=1, COMP_EN=0
        rxMacro.upd32(b + 0x00u, 0x20u, 0x20u); // PATH_CTL: CLK_EN=1
        rxMacro.w32(b + 0x14u, 0x00u);          // VOL_CTL: 0 dB unity
        rxMacro.upd32(b + 0x00u, 0x10u, 0x00u); // PATH_CTL: unmute PGA
      }
      g_diag.rxPathCtl0 = rxMacro.r32(0x0400u);
      g_diag.rxPathCfg0 = rxMacro.r32(0x0404u);

      // Configure swr1 DP1 (HPH_L/R, lane 1, 2-bit) & DP2 (CLSH, lane 0, 8-bit) + bank switch
      uint8_t rxDev = g_diag.wcdRxDev;
      uint32_t nextBank = (swrRx.mmio.r32(kSwrMcpStatus) & 1u) ^ 1u;
      uint16_t bOff = nextBank ? 0x30u : 0x20u;

      // Slave & Master DP1: HPH_L/R (SDW_DPN_SIMPLE: PortCtrl=0x0102, BlockCtrl1=0x0103)
      (void)swrRx.writeReg(rxDev, 0x0102u, 0x00u);                        // DP1 PortCtrl = ISOCH/NORMAL
      (void)swrRx.writeReg(rxDev, 0x0103u, 0x01u);                        // DP1 BlockCtrl1 = 2-bit (bps-1=1)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0100u | (bOff + 2u)), 0x03u); // SampleCtrl1 (si=0x03)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0100u | (bOff + 4u)), 0x00u); // OffsetCtrl1 (off1=0)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0100u | (bOff + 8u)), 0x01u); // LaneCtrl = 1
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0100u | (bOff + 0u)), 0x03u); // ChannelEn = HPH_L|HPH_R

      swrRx.mmio.w32(swrDpBlockCtrl1(1u), 0x01u);
      swrRx.mmio.w32(swrDpPortCtrl2Bank(1u, nextBank), 0x01u);
      swrRx.mmio.w32(swrDpPortHctrlBank(1u, nextBank), 0xF0u);
      swrRx.mmio.w32(swrDpPortCtrlBank(1u, nextBank), (0x03u << 24) | 0x03u);

      // Slave & Master DP2: CLSH (SDW_DPN_SIMPLE: PortCtrl=0x0202, BlockCtrl1=0x0203)
      (void)swrRx.writeReg(rxDev, 0x0202u, 0x00u);                        // DP2 PortCtrl = ISOCH/NORMAL
      (void)swrRx.writeReg(rxDev, 0x0203u, 0x07u);                        // DP2 BlockCtrl1 = 8-bit (bps-1=7)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0200u | (bOff + 2u)), 0x1Fu); // SampleCtrl1 (si=0x1F)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0200u | (bOff + 4u)), 0x00u); // OffsetCtrl1 (off1=0)
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0200u | (bOff + 8u)), 0x00u); // LaneCtrl = 0
      (void)swrRx.writeReg(rxDev, (uint16_t)(0x0200u | (bOff + 0u)), 0x01u); // ChannelEn = CLSH

      swrRx.mmio.w32(swrDpBlockCtrl1(2u), 0x07u);
      swrRx.mmio.w32(swrDpPortCtrl2Bank(2u, nextBank), 0x00u);
      swrRx.mmio.w32(swrDpPortHctrlBank(2u, nextBank), 0x63u);
      swrRx.mmio.w32(swrDpPortCtrlBank(2u, nextBank), (0x01u << 24) | 0x1Fu);

      swrRx.mmio.w32(kSwrMcpFrameCtrlB0 + 0x40u * nextBank, kFrameCtrlVal);
      (void)swrRx.writeReg(15u, nextBank ? 0x0070u : 0x0060u, (uint8_t)kFrameCtrlVal);
      g_diag.swrRxBank = swrRx.mmio.r32(kSwrMcpStatus) & 1u;
    }
    printf("GaokunAudio: SWR1 ver=0x%08x frm=%u slv=%u d=%u id=%04x%08x bk=%u rx=(%02x,%02x)\n",
           g_diag.swrRxVer, g_diag.swrRxFrm, g_diag.swrRxSlaves, g_diag.wcdRxDev,
           g_diag.wcdRxIdHi, g_diag.wcdRxIdLo, g_diag.swrRxBank,
           g_diag.rxPathCtl0 & 0xFFu, g_diag.rxPathCfg0 & 0xFFu);
  }

  void powerHeadphones(bool on) {
    if (g_diag.wcdDev == 0u || !swrTx.mmio.base) return;
    uint8_t dev = g_diag.wcdDev;
    unsigned hphGain = 4u; // 4 * (-1.5dB) from +6dB = 0.0 dB nominal line/hph gain
    PE_parse_boot_argn("gaokun-hph-gain", &hphGain, sizeof(hphGain));
    if (hphGain > 24u) hphGain = 24u;

    if (on) {
      // 1. RXCLK
      (void)swrTx.updateReg(dev, 0x3408u, 0x03u, 0x03u); // ANA_RX_CLK | ANA_RX_DIV2_CLK
      (void)swrTx.updateReg(dev, 0x3008u, 0x01u, 0x01u); // RX_BIAS_EN
      (void)swrTx.updateReg(dev, 0x340Du, 0x40u, 0x00u); // clear DEM_DITHER RX0
      (void)swrTx.updateReg(dev, 0x340Eu, 0x40u, 0x00u); // clear DEM_DITHER RX1
      (void)swrTx.updateReg(dev, 0x340Fu, 0x40u, 0x00u); // clear DEM_DITHER RX2
      (void)swrTx.updateReg(dev, 0x3128u, 0x10u, 0x10u); // AUXPA_CLK_EN

      // 2. RDAC1 & RDAC2 + register gain (compander off)
      (void)swrTx.updateReg(dev, 0x3409u, 0x03u, 0x03u); // RXD0/1_CLK_EN
      (void)swrTx.updateReg(dev, 0x344Eu, 0x0Cu, 0x0Cu); // HPHL/R_RX_EN
      (void)swrTx.updateReg(dev, 0x30D9u, 0x80u, 0x00u); // CHOP_CLK_EN = 0
      (void)swrTx.updateReg(dev, 0x3133u, 0x1Fu, 0x02u); // RDAC_HD2_CTL_L
      (void)swrTx.updateReg(dev, 0x3136u, 0x1Fu, 0x02u); // RDAC_HD2_CTL_R
      (void)swrTx.updateReg(dev, 0x3414u, 0x03u, 0x00u); // compander off
      (void)swrTx.updateReg(dev, 0x30D3u, 0x3Fu, (uint8_t)(0x20u | hphGain)); // HPH_L_EN
      (void)swrTx.updateReg(dev, 0x30D6u, 0x3Fu, (uint8_t)(0x20u | hphGain)); // HPH_R_EN

      // 3. Class-H v3 (CLS_H_LOHIFI)
      (void)swrTx.updateReg(dev, 0x3008u, 0x06u, 0x04u); // Class-H + flyback LOHIFI
      (void)swrTx.updateReg(dev, 0x30A8u, 0xF0u, 0x80u); // FLYBACK_VNEG_CTRL_4
      (void)swrTx.updateReg(dev, 0x30AFu, 0xE0u, 0xA0u); // FLYBACK_VNEGDAC_CTRL_2
      IODelay(150);
      (void)swrTx.updateReg(dev, 0x3099u, 0x02u, 0x02u); // CLASSH_MODE_3
      (void)swrTx.writeReg(dev, 0x3098u, 0x1Cu);         // CLASSH_MODE_2
      (void)swrTx.updateReg(dev, 0x3138u, 0x20u, 0x20u); // HPH_NEW_INT_PA_MISC2
      (void)swrTx.updateReg(dev, 0x30BFu, 0xF0u, 0xC0u); // RX_BIAS_HPH_LOWPOWER
      (void)swrTx.updateReg(dev, 0x30D1u, 0x0Eu, 0x02u); // HPH_PA_CTL1
      (void)swrTx.updateReg(dev, 0x30A5u, 0xE0u, 0xE0u); // FLYBACK_VNEG_CTRL_1
      (void)swrTx.updateReg(dev, 0x3008u, 0x40u, 0x40u); // VNEG_EN = 1
      IODelay(150);
      (void)swrTx.updateReg(dev, 0x30AFu, 0xE0u, 0xE0u); // FLYBACK_VNEGDAC_CTRL_2
      IODelay(600);
      (void)swrTx.writeReg(dev, 0x30C7u, 0xAAu);         // RX_BIAS_FLYB_BUFF
      IODelay(150);
      (void)swrTx.updateReg(dev, 0x3008u, 0x08u, 0x08u); // buck LOHIFI
      (void)swrTx.updateReg(dev, 0x3008u, 0x80u, 0x80u); // VPOS_EN = 1
      IODelay(600);
      (void)swrTx.updateReg(dev, 0x3099u, 0x02u, 0x00u);
      (void)swrTx.writeReg(dev, 0x3098u, 0x3Au);
      IODelay(600);

      // 4. Pop-free HPHL/R PA enable
      (void)swrTx.updateReg(dev, 0x3009u, 0x0Cu, 0x08u); // temp HIFI during REF_EN
      (void)swrTx.updateReg(dev, 0x30DEu, 0x01u, 0x01u); // PREREF_FLIT_BYPASS = 1
      (void)swrTx.updateReg(dev, 0x3009u, 0x30u, 0x30u); // HPHL_REF_EN | HPHR_REF_EN
      (void)swrTx.updateReg(dev, 0x3009u, 0x0Cu, 0x04u); // CLS_H_LOHIFI (0x04)
      IODelay(150);
      (void)swrTx.updateReg(dev, 0x3465u, 0x07u, 0x03u); // PDM_WD_CTL0
      (void)swrTx.updateReg(dev, 0x3466u, 0x07u, 0x03u); // PDM_WD_CTL1
      (void)swrTx.updateReg(dev, 0x3009u, 0xC0u, 0xC0u); // HPHL_EN | HPHR_EN
      IOSleep(22);
      (void)swrTx.updateReg(dev, 0x30DEu, 0x01u, 0x00u); // PREREF_FLIT_BYPASS = 0
      (void)swrTx.updateReg(dev, 0x313Au, 0x02u, 0x02u); // AUTOCHOP_TIMER_EN = 1
      hphPaOn = true;
      (void)swrTx.readReg(dev, 0x3008u, &g_diag.hphSup);
      (void)swrTx.readReg(dev, 0x3009u, &g_diag.hphAna);
      (void)swrTx.readReg(dev, 0x30C9u, &g_diag.hphStaL);
      (void)swrTx.readReg(dev, 0x30CAu, &g_diag.hphStaR);
    } else {
      IOSleep(20);
      (void)swrTx.updateReg(dev, 0x3009u, 0xC0u, 0x00u); // HPHL/R_EN = 0
      IOSleep(22);
      (void)swrTx.updateReg(dev, 0x3009u, 0x30u, 0x00u); // HPHL/R_REF_EN = 0
      (void)swrTx.updateReg(dev, 0x3465u, 0x07u, 0x00u); // PDM_WD_CTL0 = 0
      (void)swrTx.updateReg(dev, 0x3466u, 0x07u, 0x00u); // PDM_WD_CTL1 = 0
      (void)swrTx.updateReg(dev, 0x3009u, 0x0Cu, 0x00u); // normal HPH mode
      (void)swrTx.updateReg(dev, 0x3008u, 0x40u, 0x00u); // VNEG_EN = 0
      IODelay(600);
      (void)swrTx.updateReg(dev, 0x3008u, 0x80u, 0x00u); // VPOS_EN = 0
      IODelay(600);
      (void)swrTx.updateReg(dev, 0x3138u, 0x20u, 0x00u);
      (void)swrTx.updateReg(dev, 0x30BFu, 0xF0u, 0x80u);
      (void)swrTx.updateReg(dev, 0x30D1u, 0x0Eu, 0x06u);
      (void)swrTx.updateReg(dev, 0x3008u, 0x0Cu, 0x00u);
      (void)swrTx.updateReg(dev, 0x30A8u, 0xF0u, 0x70u);
      (void)swrTx.updateReg(dev, 0x3133u, 0x1Fu, 0x01u);
      (void)swrTx.updateReg(dev, 0x3136u, 0x1Fu, 0x01u);
      (void)swrTx.updateReg(dev, 0x344Eu, 0x0Cu, 0x00u);
      (void)swrTx.updateReg(dev, 0x3409u, 0x03u, 0x00u);
      (void)swrTx.updateReg(dev, 0x3008u, 0x01u, 0x00u);
      (void)swrTx.updateReg(dev, 0x3408u, 0x03u, 0x00u);
      hphPaOn = false;
      (void)swrTx.readReg(dev, 0x3008u, &g_diag.hphSup);
      (void)swrTx.readReg(dev, 0x3009u, &g_diag.hphAna);
    }
  }

  void powerHeadsetMic(bool on) {
    if (g_diag.wcdDev == 0u || !swrTx.mmio.base || !txMacro.base) return;
    uint8_t dev = g_diag.wcdDev;
    if (on) {
      unsigned amicGain = 12u; // +18 dB analog gain (1.5 dB steps 0..20)
      unsigned txDigGain = 12u; // +12 dB digital gain
      PE_parse_boot_argn("gaokun-hsmic-gain", &amicGain, sizeof(amicGain));
      if (amicGain > 20u) amicGain = 20u;

      (void)swrTx.updateReg(dev, 0x3409u, 0xF0u, 0xF0u); // DIG_CLK_CTL TX clks
      (void)swrTx.updateReg(dev, 0x3408u, 0x18u, 0x18u); // ANA_TX_CLK | ANA_TX_DIV2
      (void)swrTx.updateReg(dev, 0x3417u, 0x01u, 0x01u); // TX_SC_CLK_EN
      (void)swrTx.updateReg(dev, 0x3023u, 0xC0u, 0x40u); // ANA_MICB2 = ENABLE (1.8V)
      IOSleep(2);
      (void)swrTx.updateReg(dev, 0x3127u, 0x90u, 0x00u); // TX_NEW_AMIC_MUX_CFG: ADC2<-INP2(AMIC2), NO_HDR12
      (void)swrTx.writeReg(dev, 0x3405u, 0x00u);         // SWR_TX_CLK_RATE = 9.6 MHz
      (void)swrTx.updateReg(dev, 0x3457u, 0x03u, 0x02u); // REQ_CTL: FS_RATE_4P8=1, NO_NOTCH=0
      (void)swrTx.updateReg(dev, 0x300Fu, 0x3Fu, (uint8_t)(0x20u | amicGain)); // ANA_TX_CH2: HPF2_INIT=1 + gain
      (void)swrTx.updateReg(dev, 0x3410u, 0xF0u, 0x30u); // TXD1_MODE = ADC_MODE_VAL_NORMAL
      (void)swrTx.updateReg(dev, 0x3409u, 0x20u, 0x20u); // TXD1_CLK_EN = 1
      (void)swrTx.updateReg(dev, 0x300Fu, 0x20u, 0x00u); // HPF2_INIT = 0

      // txMacro TX_DEC0 <- SWR_MIC <- ADC1 (TX SWR_ADC1 <- WCD ADC2_OUTPUT)
      txMacro.upd32(0x0104u, 0x03u, 0x01u); // ADC_MUX0_CFG1 = SWR_MIC (1)
      txMacro.upd32(0x0100u, 0x0Fu, 0x02u); // ADC_MUX0_CFG0 = ADC1 (2)
      txMacro.upd32(0x0404u, 0xE6u, 0x40u); // TX0_PATH_CFG0: DMIC_SEL=0, ADC_MODE=0, HPF=150Hz(2<<5)
      txMacro.w32(0x0400u, 0x14u);          // TX0_PATH_CTL: MUTE + 48kHz
      txMacro.upd32(0x0400u, 0x20u, 0x20u); // TX0_PATH_CTL: CLK_EN = 1
      txMacro.w32(0x0418u, 0x02u);          // TX0_PATH_SEC2: F_CHANGE
      txMacro.w32(0x0418u, 0x01u);          // TX0_PATH_SEC2: ZERO_NO_GATE
      IOSleep(7);
      txMacro.w32(0x040Cu, txDigGain & 0xFFu); // TX0_VOL_CTL
      IOSleep(40);                          // AMIC settle
      txMacro.upd32(0x0400u, 0x10u, 0x00u); // unmute TX0 PGA
    } else {
      txMacro.upd32(0x0400u, 0x10u, 0x10u); // mute TX0 PGA
      txMacro.upd32(0x0400u, 0x20u, 0x00u); // disable TX0 CLK
      (void)swrTx.updateReg(dev, 0x3410u, 0xF0u, 0x00u); // TXD1_MODE = 0
      (void)swrTx.updateReg(dev, 0x3409u, 0x20u, 0x00u); // TXD1_CLK_EN = 0
      (void)swrTx.updateReg(dev, 0x3408u, 0x08u, 0x00u); // ANA_TX_CLK = 0
      (void)swrTx.updateReg(dev, 0x3023u, 0xC0u, 0x00u); // MICB2 disable
    }
  }

  uint32_t measureMbhcAdcMv() {
    uint8_t dev = g_diag.wcdDev;
    if (dev == 0u || !swrTx.mmio.base) return 0u;
    (void)swrTx.updateReg(dev, 0x3409u, 0xF0u, 0xF0u); // DIG_CLK_CTL TX clks
    (void)swrTx.updateReg(dev, 0x3408u, 0x10u, 0x10u); // ANA_TX_DIV2
    (void)swrTx.updateReg(dev, 0x3417u, 0x01u, 0x01u); // TX_SC_CLK_EN
    (void)swrTx.updateReg(dev, 0x3023u, 0xC0u, 0x40u); // MICB2 enable (1.8V)
    IOSleep(10);
    (void)swrTx.updateReg(dev, 0x3015u, 0x86u, 0x00u); // FSM_EN=0, ELECT_SCHMT_ISRC=0
    (void)swrTx.updateReg(dev, 0x3120u, 0x18u, 0x00u); // ADC_MODE=0 (once), ADC_EN=0
    (void)swrTx.updateReg(dev, 0x3121u, 0x70u, 0x10u); // MUX_CTL = MUX_CTL_IN2P (1)
    (void)swrTx.updateReg(dev, 0x3015u, 0x80u, 0x80u); // FSM_EN = 1
    (void)swrTx.updateReg(dev, 0x3120u, 0x08u, 0x08u); // ADC_EN = 1
    uint32_t mv = 0u;
    for (int i = 0; i < 8; ++i) {
      IOSleep(1);
      uint8_t st = 0u;
      if (swrTx.readReg(dev, 0x3125u, &st) != 0) continue;
      if (st & 0x80u) continue; // timeout
      if (st & 0x40u) { // complete
        uint8_t res = 0u;
        if (swrTx.readReg(dev, 0x3126u, &res) == 0) {
          mv = ((uint32_t)res * 125u) / 10u; // MICBIAS2 = 1.8V -> 12.5 mV / LSB
        }
        break;
      }
    }
    (void)swrTx.updateReg(dev, 0x3120u, 0x08u, 0x00u); // ADC_EN = 0
    (void)swrTx.updateReg(dev, 0x3015u, 0x80u, 0x00u); // FSM_EN = 0
    (void)swrTx.updateReg(dev, 0x3121u, 0x70u, 0x00u); // MUX_CTL = AUTO
    (void)swrTx.updateReg(dev, 0x3023u, 0xC0u, 0x00u); // MICB2 disable
    return mv;
  }

  static uint8_t getCoreAudioDreCtl1() {
    // Default PA gain +12.0 dB (alsa_val=25 -> DRE_CTL_1=0x0D; 3 dB below HW default +15 dB).
    // Optional override via gaokun-audio-pa-db=0..15.
    unsigned paDb = 12u;
    PE_parse_boot_argn("gaokun-audio-pa-db", &paDb, sizeof(paDb));
    if (paDb > 15u) paDb = 15u;
    uint32_t alsaVal = 17u + (paDb * 2u + 1u) / 3u;
    if (alsaVal > 27u) alsaVal = 27u;
    return (uint8_t)(((31u - alsaVal) << 1) | 1u);
  }

  void pollHeadphoneJack(uint32_t wantCur) {
    if (g_diag.wcdDev != 0u && swrTx.mmio.base) {
      uint8_t dev = g_diag.wcdDev;
      uint8_t intr0 = 0u, res3 = 0u;
      if (swrTx.readReg(dev, 0x346Eu, &intr0) == 0) g_diag.mbhcIntr0 = intr0;
      if (swrTx.readReg(dev, 0x3019u, &res3) == 0) g_diag.mbhcRes3 = res3;
      if (intr0 & 0x10u) {
        uint8_t mech = 0u;
        (void)swrTx.readReg(dev, 0x3014u, &mech);
        bool wasInsDetect = (mech & 0x20u) != 0u;
        (void)swrTx.updateReg(dev, 0x3014u, 0x20u, wasInsDetect ? 0x00u : 0x20u);
        (void)swrTx.writeReg(dev, 0x3471u, 0x10u);
        if (wasInsDetect) {
          uint32_t mv = hphPaOn ? 0u : measureMbhcAdcMv();
          g_diag.adcMv = mv;
          g_diag.jackType = (mv >= 50u && mv <= 1700u) ? 2u : 1u;
          printf("GaokunAudio: [MBHC] JACK INSERTED type=%u mv=%u r3=%02x\n",
                 g_diag.jackType, g_diag.adcMv, g_diag.mbhcRes3);
        } else {
          g_diag.jackType = 0u;
          g_diag.adcMv = 0u;
          (void)swrTx.updateReg(dev, 0x3023u, 0xC0u, 0x00u); // ensure MICB2 off
          printf("GaokunAudio: [MBHC] JACK REMOVED r3=%02x\n", g_diag.mbhcRes3);
        }
      }
    }

    unsigned outOvr = 0u, inOvr = 0u;
    PE_parse_boot_argn("gaokun-audio-out", &outOvr, sizeof(outOvr)); // 0=auto, 1=spkr, 2=hph
    PE_parse_boot_argn("gaokun-audio-in", &inOvr, sizeof(inOvr));    // 0=auto, 1=dmic, 2=hsmic
    bool wantHphOut = ((outOvr == 2u) || (outOvr == 0u && g_diag.jackType >= 1u)) && (g_diag.hphGraphOk != 0u);
    bool wantHsIn   = ((inOvr  == 2u) || (inOvr  == 0u && g_diag.jackType == 2u)) && (g_diag.hsCapGraphOk != 0u);

    if (wantHphOut != activeHphOut) {
      bool wasRun = running;
      if (wasRun) stopOutput();
      activeHphOut = wantHphOut;
      if (wasRun || (wantCur & ShengAudioOutputRunning)) (void)startOutput(getCoreAudioDreCtl1());
      printf("GaokunAudio: [ROUTE] out -> %s\n", activeHphOut ? "HPH" : "SPKR");
    }
    if (wantHsIn != activeHsIn) {
      bool wasCap = capRunning;
      if (wasCap) stopInput();
      activeHsIn = wantHsIn;
      if (wasCap || (wantCur & ShengAudioInputRunning)) (void)startInput();
      printf("GaokunAudio: [ROUTE] in -> %s\n", activeHsIn ? "AMIC2" : "DMIC1");
    }
  }

  void powerVaMic(bool on) {
    if (!va.base) return;
    unsigned dmicIdx = g_diag.activeDmic;
    unsigned clkDiv = g_diag.activeClkDiv;
    unsigned decMode = g_diag.activeDecMode;
    unsigned gainDb = g_diag.activeGainDb;
    bool zeroMux = false;
    if (probeOverride) {
      dmicIdx = probeDmic;
      clkDiv = probeClkDiv;
      decMode = probeDecMode;
      gainDb = probeGainDb;
      zeroMux = probeForceZero;
    } else {
      PE_parse_boot_argn("gaokun-mic-dmic", &dmicIdx, sizeof(dmicIdx));
      PE_parse_boot_argn("gaokun-mic-div", &clkDiv, sizeof(clkDiv));
      PE_parse_boot_argn("gaokun-mic-gain", &gainDb, sizeof(gainDb));
    }
    if (dmicIdx > 3u) dmicIdx = 0u;
    if (clkDiv > 5u) clkDiv = 0u;
    if (decMode > 2u) decMode = 0u;
    if (gainDb > 40u) gainDb = 40u;

    uint32_t dmicClkReg = (dmicIdx < 2u) ? 0x0084u : 0x0088u;
    if (on) {
      va.upd32(0x0094u, (1u << 7), 0u); // clear RESET_ALL_DMICS
      if (zeroMux) {
        va.upd32(0x0084u, 0x01u, 0u);
        va.upd32(0x0088u, 0x01u, 0u);
        va.upd32(0x0104u, 0x01u, 0x00u); // ADC_MUX0_CFG1 = VA_DMIC
        va.upd32(0x0100u, 0xF0u, 0x00u); // ADC_MUX0_CFG0 = ZERO
      } else {
        va.upd32(dmicClkReg, 0x0Eu, (clkDiv & 7u) << 1); // DMICn_CTL: CLK_SEL
        va.upd32(dmicClkReg, 0x01u, 0x01u);               // DMIC_ENABLE
        va.upd32(0x0104u, 0x01u, 0x00u);                  // ADC_MUX0_CFG1 = VA_DMIC
        va.upd32(0x0100u, 0xF0u, ((dmicIdx + 1u) << 4));  // ADC_MUX0_CFG0 = DMICn
      }
      va.upd32(0x0404u, (1u << 7) | (3u << 1), (1u << 7) | ((decMode & 3u) << 1)); // TX0_PATH_CFG0: DMIC_SEL=1, ADC_MODE
      va.upd32(0x0400u, 0x0Fu, 0x04u);  // TX0_PATH_CTL: 48 kHz
      va.upd32(0x0400u, (1u << 4), (1u << 4)); // PGA_MUTE_EN
      va.upd32(0x0400u, (1u << 5), (1u << 5)); // TX_PATH_CLK_EN
      va.upd32(0x0418u, 0x01u, 0x00u);  // HPF_ZERO_GATE
      IOSleep(2);
      va.upd32(0x0404u, (3u << 5), (2u << 5)); // HPF 150 Hz
      va.upd32(0x0418u, (1u << 1), (1u << 1));
      IOSleep(2);
      va.upd32(0x0418u, (1u << 1), 0u);
      IOSleep(2);
      va.upd32(0x0418u, 0x01u, 0x01u);  // HPF_ZERO_NO_GATE
      IOSleep(7);
      va.w32(0x040Cu, gainDb & 0xFFu);  // TX0_VOL_CTL
      va.upd32(0x0400u, (1u << 4), 0u); // unmute PGA
      g_diag.vaDmicCtl = (uint8_t)(va.r32(dmicClkReg) & 0xFFu);
      g_diag.vaMux0    = (uint8_t)(va.r32(0x0100u) & 0xFFu);
      g_diag.vaTx0Ctl  = (uint8_t)(va.r32(0x0400u) & 0xFFu);
    } else {
      va.upd32(0x0400u, (1u << 4), (1u << 4)); // mute PGA
      va.upd32(0x0400u, (1u << 5), 0u);        // disable TX0 clk
      va.upd32(0x0084u, 0x01u, 0u);            // disable DMIC0/1 clk
      va.upd32(0x0088u, 0x01u, 0u);            // disable DMIC2/3 clk
    }
  }

  void powerAmps(bool on, uint8_t dreCtl1) {
    for (uint32_t i = 0; i < g_diag.numSlaves; ++i) {
      uint8_t dev = g_diag.slvDev[i];
      if (on) {
        (void)swr.writeReg(dev, 0x344Bu, 0x01u); // PDM_WD_CTL: PDM_ENABLE
        (void)swr.writeReg(dev, 0x346Du, dreCtl1); // DRE_CTL_1: PA Volume + CSR gain
        (void)swr.writeReg(dev, 0x3410u, 0x01u); // PA_FSM_CTL: GLOBAL_PA_ENABLE
      } else {
        (void)swr.writeReg(dev, 0x346Du, 0x00u);
        (void)swr.writeReg(dev, 0x3410u, 0x00u);
        (void)swr.writeReg(dev, 0x344Bu, 0x00u);
      }
    }
    if (on) IOSleep(20);
  }

  uint64_t framesNow() const {
    if (!g_ctl || !g_ctl->ticks_per_frame_q32) return 0;
    uint64_t now = mach_absolute_time();
    uint64_t anc = g_ctl->out_anchor_host;
    return (now > anc) ? udivShl32(now - anc, g_ctl->ticks_per_frame_q32) : 0;
  }

  bool submitPeriod(uint64_t n) {
    uint32_t slot = (uint32_t)(n % kDmaSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(dmaVa + (size_t)slot * kSlotStride);
    if (loopPlayBuf) {
      for (uint32_t f = 0; f < kPeriodFrames; ++f) {
        int16_t v = (loopPlayPos < loopPlayLen) ? loopPlayBuf[loopPlayPos++] : 0;
        dst[f * 2u] = v;
        dst[f * 2u + 1u] = v;
      }
    } else if (g_outRing && !toneMode) {
      uint32_t at = (uint32_t)((n * kPeriodFrames) % kRingFrames);
      uint32_t head = (kRingFrames - at < kPeriodFrames) ? (kRingFrames - at) : kPeriodFrames;
      memcpy(dst, g_outRing + (size_t)at * kChannels, (size_t)head * kChannels * 2u);
      if (head < kPeriodFrames) {
        memcpy(dst + (size_t)head * kChannels, g_outRing, (size_t)(kPeriodFrames - head) * kChannels * 2u);
      }
      memset(g_outRing + (size_t)at * kChannels, 0, (size_t)head * kChannels * 2u);
      if (head < kPeriodFrames) {
        memset(g_outRing, 0, (size_t)(kPeriodFrames - head) * kChannels * 2u);
      }
      // Track late periods & peak sample magnitude
      uint64_t recent = 0;
      nanoseconds_to_absolutetime(100000000ULL, &recent);
      if ((g_want & ShengAudioOutputRunning) &&
          mach_absolute_time() - g_ctl->out_written_host < recent &&
          g_ctl->out_written < (n + 1u) * kPeriodFrames) {
        g_ctl->out_late = g_ctl->out_late + 1u;
      }
      int32_t peak = 0;
      for (uint32_t i = 0; i < kPeriodFrames * kChannels; ++i) {
        int32_t v = dst[i] < 0 ? -dst[i] : dst[i];
        if (v > peak) peak = v;
      }
      if (peak > (native_audio_service[7] & 0xFFFF)) {
        native_audio_service[7] = (native_audio_service[7] & ~0xFFFF) | (peak & 0xFFFF);
      }
    }
    gaokun_qcom_bus_clean_poc(dst, kPeriodBytes);
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t outIid = activeHphOut ? AR_IID_HPH_SHMEM : AR_IID_PLAY_SHMEM;
    uint32_t wn = ar_write_to(pkt, sizeof(pkt), kAudioGprPort, (uint32_t)n, outIid,
                              dspAddr + (uint64_t)slot * kSlotStride, memHandle, kPeriodBytes);
    if (sendGprRetry(pkt, wn) != 0) return false;
    g_diag.periodsTx++;
    inFlight++;
    return true;
  }

  void syncPlayback() {
    if (!g_ctl || toneMode) return;
    uint64_t now = framesNow();
    uint64_t played = donePeriod - firstPeriod;
    int64_t lead = (int64_t)(nextPeriod * kPeriodFrames) - (int64_t)now;
    if (played < 2u * kInFlight) return;
    if (played == 2u * kInFlight) {
      baseLead = lead;
      int64_t want = lead + 2 * (int64_t)kPeriodFrames;
      if (want < (int64_t)kLeadFrames) want = (int64_t)kLeadFrames;
      if (want > 24000) want = 24000;
      g_ctl->lead_frames = (uint32_t)want;
      return;
    }
    int64_t drift = lead - baseLead;
    if (drift > kDriftLimit || drift < -kDriftLimit) {
      nextPeriod = (uint64_t)((int64_t)now + baseLead + (int64_t)(kPeriodFrames / 2u)) / kPeriodFrames;
      g_diag.resyncs++;
    }
  }

  bool submitCapture(uint64_t seq) {
    uint32_t slot = (uint32_t)(seq % kDmaSlots);
    uint8_t *buf = dmaVa + kCapDmaOffset + (size_t)slot * kSlotStride;
    gaokun_qcom_bus_clean_poc(buf, kCapPeriodBytes);
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t inIid = activeHsIn ? AR_IID_HSREC_SHMEM : AR_IID_REC_SHMEM;
    uint32_t rn = ar_read_from(pkt, sizeof(pkt), kAudioGprPort, (uint32_t)seq, inIid,
                               dspAddr + kCapDmaOffset + (uint64_t)slot * kSlotStride, memHandle, kCapPeriodBytes);
    if (sendGprRetry(pkt, rn) != 0) return false;
    g_diag.capRx++;
    capInFlight++;
    return true;
  }

  void handleAnswer(int kind, const ArAnswer &a) {
    if (kind == ArWriteDone) {
      g_diag.periodsDone++;
      if (a.status != 0u) g_diag.writeErrs++;
      if (inFlight) inFlight--;
      donePeriod++;
      if (g_ctl) g_ctl->out_frames = (donePeriod - firstPeriod) * kPeriodFrames;
      if (running) {
        if (!toneMode) syncPlayback();
        while (inFlight < kInFlight && submitPeriod(nextPeriod)) nextPeriod++;
      }
    } else if (kind == ArReadDone) {
      g_diag.capDone++;
      if (a.status != 0u) g_diag.capErrs++;
      if (capInFlight) capInFlight--;
      if (capRunning && a.data_bytes > 0u) g_diag.capLastBytes = a.data_bytes;
      if (capRunning && a.status == 0u && a.data_bytes > 0u) {
        uint32_t slot = a.token % kDmaSlots;
        uint32_t bytes = (a.data_bytes > kCapPeriodBytes) ? kCapPeriodBytes : a.data_bytes;
        const uint8_t *raw = dmaVa + kCapDmaOffset + (size_t)slot * kSlotStride;
        gaokun_qcom_bus_clean_poc(raw, bytes);
        uint32_t frames = bytes / (kCapChannels * 2u);
        const int16_t *src = reinterpret_cast<const int16_t *>(raw);
        bool blankInit = (capDonePeriods < 6u);
        int32_t peak = 0;
        for (uint32_t i = 0; i < frames; ++i) {
          int16_t rawS = src[i];
          int16_t s = blankInit ? 0 : rawS;
          if (g_inRing) g_inRing[(capWriteFrame + i) % kRingFrames] = s;
          int32_t v = (s < 0) ? -s : s;
          if (v > peak) peak = v;
        }
        uint64_t tMs = nowMs();
        if (tMs - g_diag.capPeakMs >= 1000u) {
          g_diag.capPeak = (uint32_t)peak;
          g_diag.capPeakMs = tMs;
        } else if ((uint32_t)peak > g_diag.capPeak) {
          g_diag.capPeak = (uint32_t)peak;
        }
        if ((uint32_t)peak > g_diag.capMaxPeak) g_diag.capMaxPeak = (uint32_t)peak;

        if (probeStatsActive && !blankInit) {
          for (uint32_t i = 0; i < frames; ++i) {
            int16_t rawS = src[i];
            probeSum += rawS;
            uint32_t v = (uint32_t)((rawS < 0) ? -rawS : rawS);
            probeAbsSum += v;
            if (v > probePeak) probePeak = v;
            probeCnt++;
          }
          if (!probeSampleCaptured && capDonePeriods >= 8u && frames >= 4u) {
            for (uint32_t j = 0; j < 4u; ++j) probeSample[j] = src[j];
            probeSampleCaptured = true;
          }
        }

        if (loopRecBuf && loopRecPos < loopRecCap) {
          uint32_t copy = frames;
          if (loopRecPos + copy > loopRecCap) copy = loopRecCap - loopRecPos;
          for (uint32_t i = 0; i < copy; ++i) {
            int16_t rawS = src[i];
            int16_t s = blankInit ? 0 : rawS;
            uint32_t rawV = (uint32_t)((rawS < 0) ? -rawS : rawS);
            uint32_t v = (uint32_t)((s < 0) ? -s : s);
            loopRecBuf[loopRecPos] = s;
            if (loopRecPos < 2400u) {
              if (rawV > loopPopPeak) loopPopPeak = rawV;
            } else {
              if (v > loopSteadyPeak) loopSteadyPeak = v;
            }
            loopRecPos++;
          }
        }

        capWriteFrame += frames;
        capDonePeriods++;
        if (g_ctl) {
          if (capDonePeriods == 2u * kCapInFlight) {
            capBaseLag = (int64_t)framesNow() - (int64_t)capWriteFrame;
          } else if (capDonePeriods > 2u * kCapInFlight) {
            int64_t drift = ((int64_t)framesNow() - (int64_t)capWriteFrame) - capBaseLag;
            if (drift > kDriftLimit || drift < -kDriftLimit) {
              int64_t target = (int64_t)framesNow() - capBaseLag;
              if (target > 0) capWriteFrame = (uint64_t)target;
              g_diag.capResyncs++;
            }
          }
          g_ctl->in_frames = capDonePeriods * kPeriodFrames;
          __atomic_store_n(&g_ctl->in_written, capWriteFrame, __ATOMIC_RELEASE);
        }
      }
      if (capRunning) {
        while (capInFlight < kCapInFlight && submitCapture(capNextSeq)) capNextSeq++;
      }
    } else if (kind == ArBasicResult && a.status != 0u) {
      g_diag.writeErrs++;
    }
  }

  int rpc(const uint8_t *pkt, uint32_t len, uint32_t token, int expectKind, uint32_t timeoutMs, ArAnswer *outAns) {
    if (!len) return -22;
    int rc = sendGprRetry(pkt, len);
    if (rc != 0) return rc;
    uint64_t endMs = nowMs() + timeoutMs;
    while (nowMs() < endMs) {
      int k = 0;
      ArAnswer a = {};
      uint64_t left = endMs - nowMs();
      if (!popAnswer((uint32_t)(left > 200 ? 200 : (left ? left : 1)), &k, &a)) continue;
      if (a.token == token && k == expectKind) {
        if (outAns) *outAns = a;
        if (k == ArBasicResult || k == ArPrmDone) return (a.status == 0u) ? 0 : -5;
        return 0;
      }
      if (k == ArWriteDone || k == ArReadDone) handleAnswer(k, a);
    }
    return -60;
  }

  bool capGraphCmd(uint32_t opcode) {
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t sgStream = activeHsIn ? AR_SG_REC_HS : AR_SG_REC;
    uint32_t sgDev    = activeHsIn ? AR_SG_HSMIC : AR_SG_MIC;
    uint32_t first = (opcode == AR_OP_GRAPH_STOP || opcode == AR_OP_GRAPH_CLOSE) ? sgStream : sgDev;
    uint32_t second = (first == sgStream) ? sgDev : sgStream;
    ArAnswer a = {};
    uint32_t t1 = g_nextToken++;
    if (rpc(pkt, ar_graph_command(pkt, sizeof(pkt), kAudioGprPort, t1, opcode, first), t1, ArBasicResult, 1500u, &a) != 0) return false;
    uint32_t t2 = g_nextToken++;
    if (rpc(pkt, ar_graph_command(pkt, sizeof(pkt), kAudioGprPort, t2, opcode, second), t2, ArBasicResult, 1500u, &a) != 0) return false;
    return true;
  }

  bool startInput() {
    bool graphReady = activeHsIn ? (g_diag.hsCapGraphOk != 0u) : (g_diag.capGraphOk != 0u);
    if (capRunning || !graphReady) return capRunning;
    if (activeHsIn) {
      powerHeadsetMic(true);
    } else {
      powerMicBias(!probeNoMicBias);
      powerVaMic(true);
    }
    if (!capGraphCmd(AR_OP_GRAPH_PREPARE) || !capGraphCmd(AR_OP_GRAPH_START)) {
      if (activeHsIn) {
        powerHeadsetMic(false);
      } else {
        powerVaMic(false);
        powerMicBias(false);
      }
      return false;
    }
    if (g_inRing) memset(g_inRing, 0, (size_t)kRingFrames * kCapChannels * 2u);
    capWriteFrame = framesNow();
    capNextSeq = 0;
    capDonePeriods = 0;
    capInFlight = 0;
    capBaseLag = 0;
    if (g_ctl) {
      g_ctl->in_frames = 0;
      __atomic_store_n(&g_ctl->in_written, capWriteFrame, __ATOMIC_RELEASE);
    }
    capRunning = true;
    g_diag.capStarts++;
    while (capInFlight < kCapInFlight && submitCapture(capNextSeq)) capNextSeq++;
    if (g_ctl) __atomic_or_fetch(&g_ctl->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    return true;
  }

  void stopInput() {
    if (!capRunning) return;
    capRunning = false;
    g_diag.capStops++;
    (void)capGraphCmd(AR_OP_GRAPH_STOP);
    if (activeHsIn) {
      powerHeadsetMic(false);
    } else {
      powerVaMic(false);
      powerMicBias(false);
    }
    if (g_ctl) __atomic_and_fetch(&g_ctl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
  }

  bool graphCmd(uint32_t opcode) {
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t sgStream = activeHphOut ? AR_SG_PLAY_HPH : AR_SG_PLAY;
    uint32_t sgDev    = activeHphOut ? AR_SG_HPH : AR_SG_SPEAKER;
    uint32_t first = (opcode == AR_OP_GRAPH_STOP || opcode == AR_OP_GRAPH_CLOSE) ? sgStream : sgDev;
    uint32_t second = (first == sgStream) ? sgDev : sgStream;
    ArAnswer a = {};
    uint32_t t1 = g_nextToken++;
    if (rpc(pkt, ar_graph_command(pkt, sizeof(pkt), kAudioGprPort, t1, opcode, first), t1, ArBasicResult, 1500u, &a) != 0) return false;
    uint32_t t2 = g_nextToken++;
    if (rpc(pkt, ar_graph_command(pkt, sizeof(pkt), kAudioGprPort, t2, opcode, second), t2, ArBasicResult, 1500u, &a) != 0) return false;
    return true;
  }

  bool startOutput(uint8_t paDreCtl1) {
    if (running) return true;
    if (activeHphOut) {
      powerHeadphones(true);
    } else {
      powerAmps(true, paDreCtl1);
    }
    if (!graphCmd(AR_OP_GRAPH_PREPARE) || !graphCmd(AR_OP_GRAPH_START)) {
      if (activeHphOut) powerHeadphones(false);
      else powerAmps(false, 0);
      return false;
    }
    if (g_outRing && !toneMode) memset(g_outRing, 0, (size_t)kRingFrames * kChannels * 2u);
    nextPeriod = donePeriod = firstPeriod = g_ctl ? ((framesNow() + kPeriodFrames - 1u) / kPeriodFrames) : 0u;
    if (g_ctl) g_ctl->out_frames = 0;
    inFlight = 0;
    running = true;
    g_diag.starts++;
    while (inFlight < kInFlight && submitPeriod(nextPeriod)) nextPeriod++;
    if (g_ctl) __atomic_or_fetch(&g_ctl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    return true;
  }

  void stopOutput() {
    if (!running) return;
    running = false;
    g_diag.stops++;
    (void)graphCmd(AR_OP_GRAPH_STOP);
    if (activeHphOut) {
      powerHeadphones(false);
    } else {
      powerAmps(false, 0);
    }
    if (g_ctl) __atomic_and_fetch(&g_ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
  }
};

static bool setupSharedRings() {
  g_ctlDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
      kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared, 4096u, 4096u);
  g_outRingDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
      kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared,
      kRingFrames * kChannels * 2u, 4096u);
  g_inRingDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
      kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared,
      kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u, 4096u);
  if (!g_ctlDesc || !g_outRingDesc || !g_inRingDesc ||
      g_ctlDesc->prepare() != kIOReturnSuccess ||
      g_outRingDesc->prepare() != kIOReturnSuccess ||
      g_inRingDesc->prepare() != kIOReturnSuccess) {
    return false;
  }
  bzero(g_ctlDesc->getBytesNoCopy(), 4096u);
  bzero(g_outRingDesc->getBytesNoCopy(), kRingFrames * kChannels * 2u);
  bzero(g_inRingDesc->getBytesNoCopy(), kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2u);
  g_ctl = static_cast<ShengAudioControl *>(g_ctlDesc->getBytesNoCopy());
  g_outRing = static_cast<int16_t *>(g_outRingDesc->getBytesNoCopy());
  g_inRing = static_cast<int16_t *>(g_inRingDesc->getBytesNoCopy());

  mach_timebase_info_data_t tb;
  clock_timebase_info(&tb);
  g_ctl->rate = kRate;
  g_ctl->out_channels = kChannels;
  g_ctl->in_channels = SHENG_AUDIO_IN_CHANNELS;
  g_ctl->period_frames = kPeriodFrames;
  g_ctl->ring_frames = kRingFrames;
  g_ctl->lead_frames = kLeadFrames;
  g_ctl->ticks_per_frame_q32 = udivShl32(1000000000ULL * tb.denom, (uint64_t)kRate * tb.numer);
  g_ctl->out_anchor_host = mach_absolute_time();
  g_ctl->in_anchor_host = g_ctl->out_anchor_host;
  g_ctl->state = ShengAudioOutputReady |
      ((g_diag.capGraphOk || g_diag.hsCapGraphOk) ? ShengAudioInputReady : 0u);
  g_ctl->version = SHENG_AUDIO_VERSION;
  __atomic_store_n(&g_ctl->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
  return true;
}

static void publishShengAudioService() {
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) { native_audio_service[0] = -10; return; }
  gaokun_audio_service_static_init();
  int st = OSMetaClass::postModLoad(handle);
  if (st != 0) { native_audio_service[0] = -11; return; }
  __atomic_store_n(&g_serving, 1u, __ATOMIC_RELEASE);
  sheng_audio_service_start();
  printf("GaokunAudio: ShengAudio IOKit service published (st=%d)!\n", native_audio_service[0]);
}

static void audioWorker(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-audio");
  setStage(StWaitSpf);

  // 1. Wait up to 20s for ADSP AudioReach APM SPF READY
  for (int i = 0; i < 400; ++i) {
    if (gaokun_adsp_is_spf_ready()) break;
    IOSleep(50);
  }
  if (!gaokun_adsp_is_spf_ready()) {
    setFail(StWaitSpf, -60);
    thread_terminate(current_thread());
    return;
  }
  gaokun_adsp_gpr_set_rx(audioGprRx);
  IOSleep(150);

  static AudioEngine eng;
  g_engine = &eng;

  auto prmVote = [&](uint32_t block, int enable, uint32_t *outSt) -> int {
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t tok = g_nextToken++;
    ArAnswer ans = {};
    int rc = eng.rpc(pkt, ar_prm_vote(pkt, sizeof(pkt), AR_PRM_IID, tok, block, enable), tok, ArPrmDone, 1500u, &ans);
    if (outSt) *outSt = ans.status;
    return rc;
  };
  auto prmClock = [&](uint32_t clkId, uint32_t hz, uint32_t *outSt) -> int {
    uint8_t pkt[GPR_MAX_PACKET];
    uint32_t tok = g_nextToken++;
    ArAnswer ans = {};
    int rc = eng.rpc(pkt, ar_prm_clock(pkt, sizeof(pkt), AR_PRM_IID, tok, clkId, hz), tok, ArPrmDone, 1500u, &ans);
    if (outSt) *outSt = ans.status;
    return rc;
  };

  // 2. Q6 PRM Hardware Core Votes & Clocks (MUST succeed BEFORE any LPASS MMIO!)
  setStage(StPrmVotes);
  uint32_t st = 0;
  if (prmVote(AR_HW_MACRO, 1, &st) != 0) {
    g_diag.prmFailId = AR_HW_MACRO; g_diag.prmFailSt = st;
    setFail(StPrmVotes, -1); thread_terminate(current_thread()); return;
  }
  g_diag.prmMask |= 1u << 0;
  if (prmVote(AR_HW_DCODEC, 1, &st) != 0) {
    g_diag.prmFailId = AR_HW_DCODEC; g_diag.prmFailSt = st;
    setFail(StPrmVotes, -2); thread_terminate(current_thread()); return;
  }
  g_diag.prmMask |= 1u << 1;

  if (prmClock(AR_CLK_TX_CORE_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 2;
  else { g_diag.prmFailId = AR_CLK_TX_CORE_MCLK; g_diag.prmFailSt = st; }
  if (prmClock(AR_CLK_WSA_CORE_TX_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 3;
  else { g_diag.prmFailId = AR_CLK_WSA_CORE_TX_MCLK; g_diag.prmFailSt = st; }
  if (prmClock(AR_CLK_WSA_CORE_TX_2X_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 4;
  else { g_diag.prmFailId = AR_CLK_WSA_CORE_TX_2X_MCLK; g_diag.prmFailSt = st; }
  if (prmClock(AR_CLK_TX_CORE_NPL_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 5;
  if (prmClock(AR_CLK_VA_CORE_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 6;
  if (prmClock(AR_CLK_VA_CORE_2X_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 7;
  if (prmClock(AR_CLK_RX_CORE_TX_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 8;
  if (prmClock(AR_CLK_RX_CORE_TX_2X_MCLK, 19200000u, &st) == 0) g_diag.prmMask |= 1u << 9;
  printf("GaokunAudio: PRM votes+clks mask=0x%x fail=(0x%x,%u)\n",
         g_diag.prmMask, g_diag.prmFailId, g_diag.prmFailSt);

  // 3. LPASS LPI Pinctrl (gpio10/11) + TLMM GPIO 178/179 WSA8830 reset/powerdown
  setStage(StPinctrl);
  {
    MmioRegion lpi, slew, tlmm;
    if (!lpi.open(kLpassTlmmBase, kLpassTlmmSize) ||
        !slew.open(kLpassSlewBase, kLpassSlewSize) ||
        !tlmm.open(kTlmmBase, kTlmmSize)) {
      lpi.close(); slew.close(); tlmm.close();
      setFail(StPinctrl, -12); thread_terminate(current_thread()); return;
    }
    lpi.upd32(10u * 0x1000u, 0x3FFu, (2u << 2) | 0u); // gpio10: wsa_swr_clk
    lpi.upd32(11u * 0x1000u, 0x3FFu, (2u << 2) | 2u); // gpio11: wsa_swr_data + keeper
    // DMIC0/1 & DMIC2/3 LPI pins (dmic01_default + dmic23_default)
    lpi.w32(6u * 0x1000u + 0x04u, (1u << 1));
    lpi.upd32(6u * 0x1000u, 0x3FFu, (1u << 9) | (3u << 6) | (1u << 2) | 0u); // gpio6: dmic1_clk out high, ds=8
    lpi.upd32(7u * 0x1000u, 0x3FFu, (3u << 6) | (1u << 2) | 0u);             // gpio7: dmic1_data in, ds=8
    lpi.w32(8u * 0x1000u + 0x04u, (1u << 1));
    lpi.upd32(8u * 0x1000u, 0x3FFu, (1u << 9) | (3u << 6) | (1u << 2) | 0u); // gpio8: dmic2_clk out high, ds=8
    lpi.upd32(9u * 0x1000u, 0x3FFu, (3u << 6) | (1u << 2) | 0u);             // gpio9: dmic2_data in, ds=8
    // TX SoundWire (swr2) LPI pins (tx_swr_default)
    lpi.upd32(0u * 0x1000u, 0x3FFu, (1u << 2) | 0u); // gpio0: swr_tx_clk
    lpi.upd32(1u * 0x1000u, 0x3FFu, (1u << 2) | 2u); // gpio1: swr_tx_data + keeper
    lpi.upd32(2u * 0x1000u, 0x3FFu, (1u << 2) | 2u); // gpio2: swr_tx_data + keeper
    // RX SoundWire (swr1) LPI pins (rx_swr_default)
    lpi.upd32(3u * 0x1000u, 0x3FFu, (1u << 2) | 0u); // gpio3: swr_rx_clk
    lpi.upd32(4u * 0x1000u, 0x3FFu, (1u << 2) | 2u); // gpio4: swr_rx_data + keeper
    lpi.upd32(5u * 0x1000u, 0x3FFu, (1u << 2) | 2u); // gpio5: swr_rx_data + keeper
    slew.upd32(0xA000u,
               (3u << 0) | (3u << 2) | (3u << 4) | (3u << 8) | (3u << 10) | (3u << 12) | (3u << 16) | (3u << 18),
               (1u << 0) | (1u << 2) | (1u << 4) | (1u << 8) | (1u << 10) | (1u << 12) | (1u << 16) | (1u << 18));

    static const uint32_t kResetGpios[3] = {106u, 178u, 179u}; // 106=WCD9380 reset, 178/179=WSA8830
    for (unsigned i = 0; i < 3u; ++i) {
      uint32_t off = kResetGpios[i] * 0x1000u;
      tlmm.w32(off + 0x4u, 0u);
      tlmm.w32(off + 0x0u, (1u << 9));
    }
    IOSleep(10);
    for (unsigned i = 0; i < 3u; ++i) {
      uint32_t off = kResetGpios[i] * 0x1000u;
      tlmm.w32(off + 0x4u, (1u << 1));
    }
    IOSleep(15);
    lpi.close(); slew.close(); tlmm.close();
  }

  // 4. VA Macro (fsgen) & WSA Macro (MCLK + SWR clk + RX0/RX1 48 kHz)
  setStage(StMacros);
  if (!eng.va.open(kVaMacroBase, kVaMacroSize) ||
      !eng.wsa.open(kWsaMacroBase, kWsaMacroSize) ||
      !eng.audioCc.open(kLpassAudioCcBase, kLpassAudioCcSize)) {
    setFail(StMacros, -12); thread_terminate(current_thread()); return;
  }
  eng.va.upd32(0x0000u, 1u, 1u);
  eng.va.upd32(0x0004u, 3u, 3u);
  IODelay(20);
  eng.va.upd32(0x0004u, 3u, 1u);
  eng.va.upd32(0x0080u, 2u, 2u);
  uint32_t core0 = eng.va.r32(0x00C0u);
  uint32_t core2 = eng.va.r32(0x00C8u);
  g_diag.vaCoreId = ((core0 & 0xFFu) << 8) | (core2 & 0xFFu);
  uint32_t maj = core0 & 0xFFu;
  uint32_t min = (core2 >> 4) & 0x0Fu;
  bool isV25Plus = (maj == 2u && min >= 5u);

  eng.wsa.upd32(0x0088u, 1u, 1u); // TOP_FREQ_MCLK: 19.2 MHz
  eng.wsa.upd32(0x0000u, 1u, 1u); // MCLK_CONTROL: MCLK_ENABLE
  eng.wsa.upd32(0x0004u, 1u, 1u); // FS_CNT_CONTROL: FS_CNT_ENABLE
  eng.wsa.upd32(0x0008u, 2u, 2u); // SWR_CONTROL: assert SWR_RST
  eng.wsa.upd32(0x0008u, 1u, 1u); // SWR_CONTROL: enable SWR_CLK
  eng.wsa.upd32(0x0008u, 2u, 0u); // SWR_CONTROL: deassert SWR_RST

  uint32_t comp1Ctl3 = isV25Plus ? 0x05ECu : 0x05CCu;
  uint32_t comp1Ctl7 = isV25Plus ? 0x05FCu : 0x05DCu;
  eng.wsa.upd32(0x058Cu, 0x80u, 0x00u); // COMPANDER0_CTL3
  eng.wsa.upd32(comp1Ctl3, 0x80u, 0x00u); // COMPANDER1_CTL3
  eng.wsa.upd32(0x059Cu, 0x01u, 0x00u); // COMPANDER0_CTL7
  eng.wsa.upd32(comp1Ctl7, 0x01u, 0x00u); // COMPANDER1_CTL7
  eng.wsa.upd32(0x0504u, 0x7Cu, 0x44u); // BOOST0_BOOST_CTL (SPKR_MODE_1)
  eng.wsa.upd32(0x0544u, 0x7Cu, 0x44u); // BOOST1_BOOST_CTL (SPKR_MODE_1)

  eng.wsa.w32(0x0100u, 1u); // INT0 <- RX0 (Left)
  eng.wsa.w32(0x0108u, 2u); // INT1 <- RX1 (Right)
  static const uint32_t kRxBases[2] = {0x0400u, 0x0480u};
  static const uint32_t kBoostPathCtl[2] = {0x0500u, 0x0540u};
  for (unsigned i = 0; i < 2u; ++i) {
    uint32_t b = kRxBases[i];
    // Set SPKR rate = FS_2P4_3P072 in CFG1 (b + 0x08), NOT CFG0 (b + 0x04)
    eng.wsa.upd32(b + 0x08u, (1u << 3), (1u << 3));
    // PRE_PMU interpolator: DC_DCOEFF, PGA mute + 48 kHz, HD2, DSMDEM clk
    eng.wsa.upd32(b + 0x10u, 0x03u, 0x03u); // CFG3: DC_DCOEFF = 3
    eng.wsa.w32(b + 0x00u, (1u << 4) | 0x04u); // PATH_CTL: MUTE + 48 kHz
    eng.wsa.upd32(b + 0x30u, 0x3Fu, 0x11u); // SEC3: HD2 ALPHA=0x10 | SCALE=0x01
    eng.wsa.upd32(b + 0x04u, (1u << 3) | (1u << 2) | (1u << 1), (1u << 2)); // CFG0: HD2=1, COMP=0, bit3=0
    eng.wsa.upd32(b + 0x4Cu, 0x01u, 0x01u); // DSMDEM_CTL: CLK_ENABLE
    // Enable interpolator clock, then write VOL_CTL (0 dB unity = 0x00)
    eng.wsa.upd32(b + 0x00u, (1u << 5), (1u << 5)); // PATH_CTL: CLK_ENABLE
    eng.wsa.w32(b + 0x14u, 0x00u); // RX_VOL_CTL: 0 dB unity digital gain
    // PRE_PMU INT chain: enable Smart Boost + boost path clock
    eng.wsa.upd32(b + 0x08u, (1u << 0), (1u << 0)); // CFG1: SMART_BST_ENABLE
    eng.wsa.upd32(kBoostPathCtl[i], (1u << 4), (1u << 4)); // BOOSTn_BOOST_PATH_CTL: CLK_ENABLE
    // POST_PMU INT chain: unmute PGA
    eng.wsa.upd32(b + 0x00u, (1u << 4), 0u); // PATH_CTL: unmute
  }
  g_diag.wsaCfg0 = eng.wsa.r32(0x0404u);
  g_diag.wsaCfg1 = eng.wsa.r32(0x0408u);

  // 5. SoundWire v1.6.0 Master (swr0 @ 0x03250000)
  setStage(StSwrInit);
  eng.audioCc.upd32(0x00B0u, (1u << 1), (1u << 1));
  IODelay(100);
  eng.audioCc.upd32(0x00B0u, (1u << 1), 0u);
  (void)eng.audioCc.r32(0x00B0u);
  IOSleep(5);

  if (!eng.swr.mmio.open(kSwr0Base, kSwr0Size)) {
    setFail(StSwrInit, -12); thread_terminate(current_thread()); return;
  }
  g_diag.swrVer = eng.swr.mmio.r32(kSwrCompHwVer);
  uint32_t wrDepth = (eng.swr.mmio.r32(kSwrCompParams) >> 10) & 0x1Fu;
  eng.swr.wrFifoDepth = wrDepth ? wrDepth : 16u;

  static constexpr uint32_t kFrameCtrlVal = (1u << 3) | 7u; // 50 rows x 16 cols
  eng.swr.mmio.w32(kSwrMcpFrameCtrlB0, kFrameCtrlVal);
  eng.swr.mmio.w32(kSwrEnumCfg, 1u);
  eng.swr.mmio.w32(kSwrIntMask, 0x1FFFFu);
  eng.swr.mmio.w32(kSwrIntClear, 0x1FFFFu);
  eng.swr.mmio.upd32(kSwrMcpCfg, (0x1Fu << 17), (0x1Fu << 17));
  eng.swr.mmio.w32(kSwrMcpBusCtrl, (1u << 1));
  eng.swr.mmio.w32(kSwrCmdFifoCfg, 0x7u | (1u << 31));
  eng.swr.mmio.w32(kSwrCompCfg, 1u);

  uint32_t firstAttachMs = 0;
  for (uint32_t ms = 0; ms < 600u; ms += 10u) {
    g_diag.swrFrmGen = eng.swr.mmio.r32(kSwrCompStatus) & 1u;
    g_diag.swrSlvStat = eng.swr.mmio.r32(kSwrMcpSlvStatus);
    uint32_t attached = 0;
    for (uint32_t d = 1u; d <= 11u; ++d) {
      if (((g_diag.swrSlvStat >> (d * 2u)) & 3u) == 1u) attached++;
    }
    if (attached >= 2u) break;
    if (attached >= 1u) {
      if (!firstAttachMs) firstAttachMs = ms;
      if (ms - firstAttachMs >= 100u) break;
    }
    IOSleep(10);
  }
  for (uint32_t d = 1u; d <= 11u && g_diag.numSlaves < 2u; ++d) {
    if (((g_diag.swrSlvStat >> (d * 2u)) & 3u) == 1u) {
      uint32_t idx = g_diag.numSlaves++;
      g_diag.slvDev[idx] = (uint8_t)d;
      g_diag.slvIdLo[idx] = eng.swr.mmio.r32(kSwrSlvDevId1Base + 8u * d);
      g_diag.slvIdHi[idx] = (uint16_t)(eng.swr.mmio.r32(kSwrSlvDevId2Base + 8u * d) & 0xFFFFu);
    }
  }
  printf("GaokunAudio: SWR0 ver=0x%08x frm=%u slvStat=0x%x found=%u (d=%u id=%04x%08x, d=%u id=%04x%08x)\n",
         g_diag.swrVer, g_diag.swrFrmGen, g_diag.swrSlvStat, g_diag.numSlaves,
         g_diag.slvDev[0], g_diag.slvIdHi[0], g_diag.slvIdLo[0],
         g_diag.slvDev[1], g_diag.slvIdHi[1], g_diag.slvIdLo[1]);
  if (g_diag.numSlaves == 0u) {
    setFail(StSwrInit, -19); thread_terminate(current_thread()); return;
  }

  // Order slvDev[0]=Left (unique_id 1 -> DP1/2/3), slvDev[1]=Right (unique_id 2 -> DP4/5/6)
  bool isRight[2] = {false, true};
  if (g_diag.numSlaves == 2u && (g_diag.slvIdHi[0] & 0x0Fu) == 2u && (g_diag.slvIdHi[1] & 0x0Fu) == 1u) {
    isRight[0] = true;
    isRight[1] = false;
  }

  // 6. Initialize dual WSA883x + Slave DP1..DP3 + Master DP1..DP6 + Bank Switch (keep PA muted until playback starts)
  setStage(StWsaInit);
  uint32_t nextBank = (eng.swr.mmio.r32(kSwrMcpStatus) & 1u) ^ 1u;
  uint16_t scpFrameCtrlNext = nextBank ? 0x0070u : 0x0060u;

  struct SwrPortDesc {
    uint8_t slvPort;
    uint8_t mPortL, mPortR;
    uint8_t si;
    uint8_t off1L, off1R;
    uint8_t off2;
    uint8_t bpMode;
    uint8_t chMask;
  };
  static const SwrPortDesc kSwrPorts[3] = {
    {1u, 1u, 4u, 0x07u, 0x01u, 0x06u, 0xFFu, 0xFFu, 0x01u}, // DP1: DAC
    {2u, 2u, 5u, 0x1Fu, 0x02u, 0x12u, 0x00u, 0xFFu, 0x0Fu}, // DP2: COMP
    {3u, 3u, 6u, 0x3Fu, 0x0Cu, 0x0Du, 0x1Fu, 0x01u, 0x03u}, // DP3: BOOST
  };

  for (uint32_t i = 0; i < g_diag.numSlaves; ++i) {
    uint8_t dev = g_diag.slvDev[i];
    (void)eng.swr.readReg(dev, 0x3580u, &g_diag.wsaVar[i]);
    (void)eng.swr.readReg(dev, 0x3401u, &g_diag.wsaVer[i]);
    for (unsigned r = 0; r < sizeof(kWsa883xInit) / sizeof(kWsa883xInit[0]); ++r) {
      (void)eng.swr.writeReg(dev, kWsa883xInit[r].reg, kWsa883xInit[r].val);
    }
    uint8_t var = g_diag.wsaVar[i] & 0x0Fu;
    if (var == 0u || var == 2u) (void)eng.swr.updateReg(dev, 0x346Cu, 0x07u, 0x03u);

    (void)eng.swr.updateReg(dev, 0x3408u, 0x02u, 0x00u);
    (void)eng.swr.updateReg(dev, 0x3039u, 0x08u, 0x00u);
    (void)eng.swr.updateReg(dev, 0x346Cu, 0xF0u, 0x90u);
    (void)eng.swr.updateReg(dev, 0x3426u, 0x0Fu, 0x07u);
    (void)eng.swr.updateReg(dev, 0x344Bu, 0x01u, 0x01u);

    for (unsigned p = 0; p < 3u; ++p) {
      const SwrPortDesc &d = kSwrPorts[p];
      uint16_t spBase = (uint16_t)d.slvPort << 8;
      uint8_t off1 = isRight[i] ? d.off1R : d.off1L;
      uint32_t mp = isRight[i] ? d.mPortR : d.mPortL;
      (void)eng.swr.writeReg(dev, (uint16_t)(spBase | 0x02u), 0x00u);
      (void)eng.swr.writeReg(dev, (uint16_t)(spBase | (nextBank ? 0x32u : 0x22u)), d.si);
      (void)eng.swr.writeReg(dev, (uint16_t)(spBase | (nextBank ? 0x34u : 0x24u)), off1);
      (void)eng.swr.writeReg(dev, (uint16_t)(spBase | (nextBank ? 0x30u : 0x20u)), d.chMask);

      eng.swr.mmio.w32(swrDpBlockCtrl1(mp), 0u);
      eng.swr.mmio.w32(swrDpPortHctrlBank(mp, nextBank), 0xF0u);
      if (d.bpMode != 0xFFu) {
        eng.swr.mmio.w32(swrDpBlockCtrl3Bank(mp, nextBank), d.bpMode);
      }
      uint32_t pctrl = ((uint32_t)d.chMask << 24) | ((uint32_t)d.off2 << 16) |
                       ((uint32_t)off1 << 8) | (uint32_t)d.si;
      eng.swr.mmio.w32(swrDpPortCtrlBank(mp, nextBank), pctrl);
    }
  }
  eng.swr.mmio.w32(kSwrMcpFrameCtrlB0 + 0x40u * nextBank, kFrameCtrlVal);
  (void)eng.swr.writeReg(15u, scpFrameCtrlNext, (uint8_t)kFrameCtrlVal);
  g_diag.swrBank = eng.swr.mmio.r32(kSwrMcpStatus) & 1u;

  // 6b. Non-fatal WCD9380 init on TX SoundWire (swr2 + txmacro) + RX SoundWire (swr1 + rxmacro)
  eng.initWcd938x();
  eng.initRxAndSwr1(isV25Plus);

  // 7. SMMU SID 0x0c01 + 32-bit IOVA 0x10200000 + Open & Map AudioReach WSA_CODEC_DMA_RX_0 Graph
  setStage(StGraph);
  g_diag.smmuRc = gaokun_smmu_map_sid(kQ6ApmSmmuSid);
  eng.dma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
      kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
      kDmaBytes, 0xFFFFFFFFFFFFF000ULL);
  if (!eng.dma || eng.dma->prepare() != kIOReturnSuccess) {
    setFail(StGraph, -12); thread_terminate(current_thread()); return;
  }
  eng.dmaVa = static_cast<uint8_t *>(eng.dma->getBytesNoCopy());
  uint64_t paBuf = eng.dma->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
  bzero(eng.dmaVa, kDmaBytes);
  g_diag.iovaRc = gaokun_smmu_map_iova32(kAudioIova32, paBuf, kDmaBytes);
  eng.dspAddr = ((uint64_t)(kQ6ApmSmmuSid & 0xFu) << 32) | (uint64_t)kAudioIova32;

  const ArFormat fmt = {kRate, 16u, (uint16_t)kChannels};
  uint8_t pkt[GPR_MAX_PACKET];
  ArAnswer ans = {};
  auto step = [&](uint32_t num, uint32_t len, uint32_t tok, int expectKind) -> bool {
    g_diag.graphStep = num;
    int rc = eng.rpc(pkt, len, tok, expectKind, 1500u, &ans);
    g_diag.graphSt = ans.status;
    if (rc != 0) { setFail(StGraph, rc); return false; }
    return true;
  };
  uint32_t tok;
  tok = g_nextToken++; if (!step(1, ar_open_wsa_speaker_device(pkt, sizeof(pkt), kAudioGprPort, tok), tok, ArBasicResult)) { thread_terminate(current_thread()); return; }
  tok = g_nextToken++; if (!step(2, ar_config_wsa_speaker_device(pkt, sizeof(pkt), kAudioGprPort, tok, &fmt, 0x3u), tok, ArBasicResult)) { thread_terminate(current_thread()); return; }
  tok = g_nextToken++; if (!step(3, ar_open_playback_stream(pkt, sizeof(pkt), kAudioGprPort, tok), tok, ArBasicResult)) { thread_terminate(current_thread()); return; }
  tok = g_nextToken++; if (!step(4, ar_config_playback_stream(pkt, sizeof(pkt), kAudioGprPort, tok, &fmt), tok, ArBasicResult)) { thread_terminate(current_thread()); return; }
  tok = g_nextToken++; if (!step(5, ar_config_playback_shmem(pkt, sizeof(pkt), kAudioGprPort, tok, &fmt), tok, ArBasicResult)) { thread_terminate(current_thread()); return; }
  tok = g_nextToken++; if (!step(6, ar_map(pkt, sizeof(pkt), kAudioGprPort, tok, eng.dspAddr, kDmaBytes), tok, ArMapped)) { thread_terminate(current_thread()); return; }
  eng.memHandle = ans.handle;
  g_diag.memHandle = ans.handle;

  // Non-fatal AudioReach Capture Graph (VA_CODEC_DMA_TX_0)
  {
    const ArFormat capFmt = {kRate, 16u, (uint16_t)kCapChannels};
    auto capStep = [&](uint32_t num, uint32_t len, uint32_t ctok) -> bool {
      g_diag.capGraphStep = num;
      ArAnswer cans = {};
      int rc = eng.rpc(pkt, len, ctok, ArBasicResult, 1500u, &cans);
      g_diag.capGraphSt = cans.status;
      if (rc != 0) { g_diag.capGraphErr = rc; return false; }
      return true;
    };
    uint32_t ct1 = g_nextToken++, ct2 = g_nextToken++, ct3 = g_nextToken++, ct4 = g_nextToken++;
    if (capStep(1, ar_open_va_mic_device(pkt, sizeof(pkt), kAudioGprPort, ct1), ct1) &&
        capStep(2, ar_config_va_mic_device(pkt, sizeof(pkt), kAudioGprPort, ct2, &capFmt, 0x1u), ct2) &&
        capStep(3, ar_open_capture_stream(pkt, sizeof(pkt), kAudioGprPort, ct3), ct3) &&
        capStep(4, ar_config_capture_stream(pkt, sizeof(pkt), kAudioGprPort, ct4, &capFmt), ct4)) {
      g_diag.capGraphOk = 1u;
    }
    printf("GaokunAudio: capture graph ok=%u step=%u st=%u err=%d\n",
           g_diag.capGraphOk, g_diag.capGraphStep, g_diag.capGraphSt, g_diag.capGraphErr);
  }

  // Non-fatal AudioReach Headphone Playback Graph (RX_CODEC_DMA_RX_0)
  {
    auto hphStep = [&](uint32_t num, uint32_t len, uint32_t htok) -> bool {
      g_diag.hphGraphStep = num;
      ArAnswer hans = {};
      int rc = eng.rpc(pkt, len, htok, ArBasicResult, 1500u, &hans);
      g_diag.hphGraphSt = hans.status;
      if (rc != 0) { g_diag.hphGraphErr = rc; return false; }
      return true;
    };
    uint32_t ht1 = g_nextToken++, ht2 = g_nextToken++, ht3 = g_nextToken++, ht4 = g_nextToken++, ht5 = g_nextToken++;
    if (hphStep(1, ar_open_hph_device(pkt, sizeof(pkt), kAudioGprPort, ht1), ht1) &&
        hphStep(2, ar_config_hph_device(pkt, sizeof(pkt), kAudioGprPort, ht2, &fmt, 0x3u), ht2) &&
        hphStep(3, ar_open_hph_playback_stream(pkt, sizeof(pkt), kAudioGprPort, ht3), ht3) &&
        hphStep(4, ar_config_hph_playback_stream(pkt, sizeof(pkt), kAudioGprPort, ht4, &fmt), ht4) &&
        hphStep(5, ar_config_hph_playback_shmem(pkt, sizeof(pkt), kAudioGprPort, ht5, &fmt), ht5)) {
      g_diag.hphGraphOk = 1u;
    }
    printf("GaokunAudio: hph graph ok=%u step=%u st=%u err=%d\n",
           g_diag.hphGraphOk, g_diag.hphGraphStep, g_diag.hphGraphSt, g_diag.hphGraphErr);
  }

  // Non-fatal AudioReach Headset Mic Capture Graph (TX_CODEC_DMA_TX_3)
  {
    const ArFormat hsCapFmt = {kRate, 16u, (uint16_t)kCapChannels};
    auto hsStep = [&](uint32_t num, uint32_t len, uint32_t stok) -> bool {
      g_diag.hsCapGraphStep = num;
      ArAnswer sans = {};
      int rc = eng.rpc(pkt, len, stok, ArBasicResult, 1500u, &sans);
      g_diag.hsCapGraphSt = sans.status;
      if (rc != 0) { g_diag.hsCapGraphErr = rc; return false; }
      return true;
    };
    uint32_t st1 = g_nextToken++, st2 = g_nextToken++, st3 = g_nextToken++, st4 = g_nextToken++;
    if (hsStep(1, ar_open_hsmic_device(pkt, sizeof(pkt), kAudioGprPort, st1), st1) &&
        hsStep(2, ar_config_hsmic_device(pkt, sizeof(pkt), kAudioGprPort, st2, &hsCapFmt, 0x1u), st2) &&
        hsStep(3, ar_open_hs_capture_stream(pkt, sizeof(pkt), kAudioGprPort, st3), st3) &&
        hsStep(4, ar_config_hs_capture_stream(pkt, sizeof(pkt), kAudioGprPort, st4, &hsCapFmt), st4)) {
      g_diag.hsCapGraphOk = 1u;
    }
    printf("GaokunAudio: hsmic graph ok=%u step=%u st=%u err=%d\n",
           g_diag.hsCapGraphOk, g_diag.hsCapGraphStep, g_diag.hsCapGraphSt, g_diag.hsCapGraphErr);
  }

  // Detect any already-inserted 3.5 mm jack before loopback or CoreAudio server starts
  eng.pollHeadphoneJack(0u);

  // Mode 2: Console diag loopback test (beep -> 3s DMIC record -> beep -> speaker playback)
  if (g_audioMode == 2u) {
    eng.toneMode = true;
    eng.loopPlayBuf = nullptr;
    uint32_t phase = 0;
    for (uint32_t s = 0; s < kDmaSlots; ++s) {
      int16_t *pcm = reinterpret_cast<int16_t *>(eng.dmaVa + (size_t)s * kSlotStride);
      for (uint32_t f = 0; f < kPeriodFrames; ++f) {
        int16_t v = kSine64[phase++ & 63u];
        pcm[f * 2u] = v;
        pcm[f * 2u + 1u] = v;
      }
    }
    auto runForMs = [&](uint32_t ms) {
      uint64_t endMs = nowMs() + ms;
      while (nowMs() < endMs) {
        int k = 0;
        ArAnswer a = {};
        if (popAnswer(20u, &k, &a)) eng.handleAnswer(k, a);
      }
    };

    const uint32_t kLoopFrames = kRate * 3u;
    const uint32_t kLoopBytes = kLoopFrames * (uint32_t)sizeof(int16_t);
    bool canCap = eng.activeHsIn ? (g_diag.hsCapGraphOk != 0u) : (g_diag.capGraphOk != 0u);
    IOBufferMemoryDescriptor *loopDesc = canCap
        ? IOBufferMemoryDescriptor::inTaskWithOptions(
              kernel_task, (IOOptionBits)kIODirectionInOut, kLoopBytes, 4096u)
        : nullptr;
    bool loopPrepared = (loopDesc && loopDesc->prepare() == kIOReturnSuccess);

    if (loopPrepared) {
      runForMs(50u);

      unsigned doSweep = 0u;
      PE_parse_boot_argn("gaokun-mic-sweep", &doSweep, sizeof(doSweep));
      if (doSweep) {
        // Automated DMIC noise-floor diagnostic sweep (0 dB gain across MUX ZERO, mb0, DMIC0..2, clkDiv, decMode)
        auto runProbe = [&](const char *tag, bool zeroMux, bool noMb, uint8_t dmic, uint8_t div, uint8_t mode,
                            uint32_t *outAvg, uint32_t *outPk) {
          eng.probeOverride = true;
          eng.probeForceZero = zeroMux;
          eng.probeNoMicBias = noMb;
          eng.probeDmic = dmic;
          eng.probeClkDiv = div;
          eng.probeDecMode = mode;
          eng.probeGainDb = 0u;
          eng.probeStatsActive = true;
          eng.probeSum = 0;
          eng.probeAbsSum = 0;
          eng.probePeak = 0;
          eng.probeCnt = 0;
          eng.probeSampleCaptured = false;
          if (eng.startInput()) {
            runForMs(180u);
            eng.stopInput();
          }
          eng.probeStatsActive = false;
          eng.probeOverride = false;
          eng.probeForceZero = false;
          eng.probeNoMicBias = false;
          runForMs(40u);
          int32_t dc = eng.probeCnt ? (int32_t)(eng.probeSum / (int64_t)eng.probeCnt) : 0;
          uint32_t avg = eng.probeCnt ? (uint32_t)(eng.probeAbsSum / eng.probeCnt) : 0u;
          printf("GaokunAudio: [SWEEP] %-4s dc=%d avg=%u pk=%u s=[%d,%d,%d,%d]\n",
                 tag, dc, avg, eng.probePeak,
                 eng.probeSample[0], eng.probeSample[1], eng.probeSample[2], eng.probeSample[3]);
          if (outAvg) *outAvg = avg;
          if (outPk) *outPk = eng.probePeak;
        };

        uint32_t aZ = 0, pkZ = 0, aMb0 = 0, pkMb0 = 0, aM1 = 0, pkM1 = 0, aM2 = 0, pkM2 = 0;
        uint32_t a0[5] = {}, pk0[5] = {}, a1[2] = {}, pk1[2] = {}, a2[2] = {}, pk2[2] = {};
        runProbe("Z",   true,  false, 0u, 0u, 0u, &aZ,   &pkZ);
        runProbe("mb0", false, true,  0u, 0u, 0u, &aMb0, &pkMb0);
        runProbe("0d0", false, false, 0u, 0u, 0u, &a0[0], &pk0[0]);
        runProbe("0d1", false, false, 0u, 1u, 0u, &a0[1], &pk0[1]);
        runProbe("0d2", false, false, 0u, 2u, 0u, &a0[2], &pk0[2]);
        runProbe("0d3", false, false, 0u, 3u, 0u, &a0[3], &pk0[3]);
        runProbe("0d4", false, false, 0u, 4u, 0u, &a0[4], &pk0[4]);
        runProbe("1d0", false, false, 1u, 0u, 0u, &a1[0], &pk1[0]);
        runProbe("1d2", false, false, 1u, 2u, 0u, &a1[1], &pk1[1]);
        runProbe("2d0", false, false, 2u, 0u, 0u, &a2[0], &pk2[0]);
        runProbe("2d2", false, false, 2u, 2u, 0u, &a2[1], &pk2[1]);
        runProbe("m1",  false, false, 0u, 2u, 1u, &aM1,  &pkM1);
        runProbe("m2",  false, false, 0u, 2u, 2u, &aM2,  &pkM2);

        if (eng.va.base) {
          printf("GaokunAudio: [SWEEP-REGS] pm=%x 80=%02x 84=%02x 94=%02x tx=(%02x,%02x,%02x,%02x,%02x,%02x,%02x)\n",
                 g_diag.prmMask,
                 eng.va.r32(0x0080u) & 0xFFu, eng.va.r32(0x0084u) & 0xFFu, eng.va.r32(0x0094u) & 0xFFu,
                 eng.va.r32(0x0400u) & 0xFFu, eng.va.r32(0x0404u) & 0xFFu, eng.va.r32(0x0408u) & 0xFFu,
                 eng.va.r32(0x040Cu) & 0xFFu, eng.va.r32(0x0418u) & 0xFFu, eng.va.r32(0x041Cu) & 0xFFu,
                 eng.va.r32(0x0420u) & 0xFFu);
        }

        struct SweepCand { uint8_t dmic; uint8_t div; uint32_t avg; uint32_t pk; };
        const SweepCand cands[9] = {
          {0u, 0u, a0[0], pk0[0]}, {0u, 1u, a0[1], pk0[1]}, {0u, 2u, a0[2], pk0[2]},
          {0u, 3u, a0[3], pk0[3]}, {0u, 4u, a0[4], pk0[4]},
          {1u, 0u, a1[0], pk1[0]}, {1u, 2u, a1[1], pk1[1]},
          {2u, 0u, a2[0], pk2[0]}, {2u, 2u, a2[1], pk2[1]},
        };
        bool foundWin = false;
        uint8_t winDmic = 0u, winDiv = 2u;
        uint32_t winAvg = 0xFFFFFFFFu;
        for (unsigned i = 0; i < 9u; ++i) {
          if (cands[i].pk > 5u && (!foundWin || cands[i].avg < winAvg)) {
            foundWin = true;
            winDmic = cands[i].dmic;
            winDiv = cands[i].div;
            winAvg = cands[i].avg;
          }
        }
        if (!foundWin) winAvg = a0[2];
        g_diag.activeDmic = winDmic;
        g_diag.activeClkDiv = winDiv;
        g_diag.activeDecMode = 0u;
        g_diag.activeGainDb = (winAvg < 250u) ? 16u : ((winAvg < 1000u) ? 8u : 0u);
        snprintf(g_diag.sweepHud, sizeof(g_diag.sweepHud),
                 "Z=%u mb0=%u d0=(%u,%u,%u,%u,%u) d1=(%u,%u) d2=(%u,%u) m=(%u,%u) win=%u/%u/%udB pm=%x",
                 aZ, aMb0, a0[0], a0[1], a0[2], a0[3], a0[4], a1[0], a1[1], a2[0], a2[1], aM1, aM2,
                 (unsigned)winDmic, (unsigned)winDiv, (unsigned)g_diag.activeGainDb, g_diag.prmMask);
        printf("GaokunAudio: [SWEEP] %s\n", g_diag.sweepHud);
      }

      setStage(StPlaying);
      if (eng.startOutput(0x15u)) { // +6.0 dB start beep
        for (uint32_t i = 0; i < g_diag.numSlaves; ++i) {
          (void)eng.swr.readReg(g_diag.slvDev[i], 0x3413u, &g_diag.fsmSta[i]);
          (void)eng.swr.readReg(g_diag.slvDev[i], 0x3414u, &g_diag.fsmErr[i]);
        }
        runForMs(300u);
        eng.stopOutput();
      }
      runForMs(200u);

      int16_t *loopBuf = static_cast<int16_t *>(loopDesc->getBytesNoCopy());
      bzero(loopBuf, kLoopBytes);
      eng.loopRecBuf = loopBuf;
      eng.loopRecCap = kLoopFrames;
      eng.loopRecPos = 0;
      eng.loopPopPeak = 0;
      eng.loopSteadyPeak = 0;
      printf("GaokunAudio: [LOOPBACK] SPEAK NOW! Recording 3.0s from %s (%s)...\n",
             eng.activeHsIn ? "AMIC2" : "DMIC", eng.activeHphOut ? "out=HPH" : "out=SPKR");
      if (eng.startInput()) {
        uint64_t recEnd = nowMs() + 3500u;
        while (eng.loopRecPos < kLoopFrames && nowMs() < recEnd) {
          int k = 0;
          ArAnswer a = {};
          if (popAnswer(20u, &k, &a)) eng.handleAnswer(k, a);
        }
        eng.stopInput();
      }
      eng.loopRecBuf = nullptr;
      runForMs(200u);
      printf("GaokunAudio: [LOOPBACK] RECORDED %u frames (pop50ms=%u, steadyPk=%u). Playing back...\n",
             eng.loopRecPos, eng.loopPopPeak, eng.loopSteadyPeak);

      eng.loopPlayBuf = nullptr;
      if (eng.startOutput(0x15u)) { // +6.0 dB end beep
        runForMs(150u);
        eng.stopOutput();
      }
      runForMs(250u);

      if (eng.loopRecPos > 0u) {
        eng.loopPlayBuf = loopBuf;
        eng.loopPlayLen = eng.loopRecPos;
        eng.loopPlayPos = 0;
        uint32_t playMs = (uint32_t)((uint64_t)eng.loopPlayLen * 1000u / kRate) + 120u;
        if (eng.startOutput(0x0Du)) { // +12.0 dB CoreAudio default PA gain
          runForMs(playMs);
          eng.stopOutput();
        }
        eng.loopPlayBuf = nullptr;
        runForMs(150u);
      }

      loopDesc->complete();
      loopDesc->release();
      gaokun_smmu_read_faults(&g_diag.gfsr, &g_diag.cbFsr);
      setStage(StDone);
      printf("GaokunAudio: [LOOPBACK] COMPLETE! tx=%u done=%u errs=%u rec=%u pop50ms=%u steadyPk=%u\n",
             g_diag.periodsTx, g_diag.periodsDone, g_diag.writeErrs,
             eng.loopRecPos, eng.loopPopPeak, eng.loopSteadyPeak);
    } else {
      if (loopDesc) loopDesc->release();
      setStage(StPlaying);
      if (eng.startOutput(0x15u)) { // +6.0 dB PA gain for clear test beep
        for (uint32_t i = 0; i < g_diag.numSlaves; ++i) {
          (void)eng.swr.readReg(g_diag.slvDev[i], 0x3413u, &g_diag.fsmSta[i]);
          (void)eng.swr.readReg(g_diag.slvDev[i], 0x3414u, &g_diag.fsmErr[i]);
        }
        runForMs(1500u);
        eng.stopOutput();
      }
      gaokun_smmu_read_faults(&g_diag.gfsr, &g_diag.cbFsr);
      setStage(StDone);
      printf("GaokunAudio: TEST TONE COMPLETE! tx=%u done=%u errs=%u smmu=(%d,%d,g=%x,cb=%x) h=%x\n",
             g_diag.periodsTx, g_diag.periodsDone, g_diag.writeErrs,
             g_diag.smmuRc, g_diag.iovaRc, g_diag.gfsr, g_diag.cbFsr, g_diag.memHandle);
    }
    // Keep serving ShengAudio even after Option 2 diag if HAL is loaded!
  }

  // Mode 1 (and post-tone Mode 2): Publish ShengAudio IOKit service & serve CoreAudio forever!
  eng.toneMode = false;
  if (!setupSharedRings()) {
    setFail(StServing, -12);
    thread_terminate(current_thread());
    return;
  }
  publishShengAudioService();
  setStage(StServing);

  uint64_t lastJackPollMs = 0;
  for (;;) {
    uint32_t want = __atomic_load_n(&g_want, __ATOMIC_ACQUIRE);
    uint64_t curMs = nowMs();
    if (curMs - lastJackPollMs >= 250u) {
      lastJackPollMs = curMs;
      eng.pollHeadphoneJack(want);
    }
    if (want & ShengAudioOutputRunning) {
      eng.stopAskedMs = 0;
      if (!eng.running) {
        (void)eng.startOutput(AudioEngine::getCoreAudioDreCtl1());
        if (!eng.activeHphOut) {
          for (uint32_t i = 0; i < g_diag.numSlaves; ++i) {
            (void)eng.swr.readReg(g_diag.slvDev[i], 0x3413u, &g_diag.fsmSta[i]);
            (void)eng.swr.readReg(g_diag.slvDev[i], 0x3414u, &g_diag.fsmErr[i]);
          }
        }
      }
    } else if (eng.running) {
      if (!eng.stopAskedMs) eng.stopAskedMs = curMs;
      else if (curMs - eng.stopAskedMs >= kKeepMs) {
        eng.stopAskedMs = 0;
        eng.stopOutput();
      }
    }
    if (want & ShengAudioInputRunning) {
      eng.capStopAskedMs = 0;
      bool canStartIn = eng.activeHsIn ? (g_diag.hsCapGraphOk != 0u) : (g_diag.capGraphOk != 0u);
      if (!eng.capRunning && canStartIn) {
        (void)eng.startInput();
      }
    } else if (eng.capRunning) {
      if (!eng.capStopAskedMs) eng.capStopAskedMs = curMs;
      else if (curMs - eng.capStopAskedMs >= kKeepMs) {
        eng.capStopAskedMs = 0;
        eng.stopInput();
      }
    }
    int k = 0;
    ArAnswer a = {};
    if (popAnswer((eng.running || eng.capRunning) ? 20u : 250u, &k, &a)) {
      eng.handleAnswer(k, a);
    }
  }
}

} // anonymous namespace

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
  if (!__atomic_load_n(&g_serving, __ATOMIC_ACQUIRE)) return nullptr;
  IOBufferMemoryDescriptor *m =
      (type == ShengAudioMemoryControl) ? g_ctlDesc :
      (type == ShengAudioMemoryOutput)  ? g_outRingDesc :
      (type == ShengAudioMemoryInput)   ? g_inRingDesc : nullptr;
  if (m) m->retain();
  return m;
}

extern "C" int sheng_audio_request(uint32_t selector) {
  if (!__atomic_load_n(&g_serving, __ATOMIC_ACQUIRE)) return -1;
  switch (selector) {
  case ShengAudioStartOutput: __atomic_or_fetch(&g_want, ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
  case ShengAudioStopOutput:  __atomic_and_fetch(&g_want, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
  case ShengAudioStartInput:  __atomic_or_fetch(&g_want, ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
  case ShengAudioStopInput:   __atomic_and_fetch(&g_want, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
  default: return -1;
  }
  wakeWorker();
  return 0;
}

extern "C" int gaokun_audio_hal_addon(const uint8_t **data, uint64_t *bytes) {
  unsigned mode = 0;
  if (!PE_parse_boot_argn("gaokun-audio", &mode, sizeof(mode)) || mode == 0u) return 0;
  if (!data || !bytes || !gaokun_audio_hal_addon_len) return 0;
  *data = gaokun_audio_hal_addon_data;
  *bytes = gaokun_audio_hal_addon_len;
  return 1;
}

extern "C" void gaokun_audio_probe(void) {
  unsigned mode = 0;
  if (!PE_parse_boot_argn("gaokun-audio", &mode, sizeof(mode)) || mode == 0u) return;
  g_audioMode = mode;
  if (!g_qLock) g_qLock = IOLockAlloc();
  thread_t th = nullptr;
  if (kernel_thread_start(audioWorker, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}

extern "C" void gaokun_audio_get_hud_mic(char *buf, size_t cap) {
  if (!buf || !cap) return;
  uint32_t misses = 0;
  if (g_ctl) {
    const ShengAudioDiag *d = reinterpret_cast<const ShengAudioDiag *>(
        reinterpret_cast<const uint8_t *>(g_ctl) + SHENG_AUDIO_DIAG_OFFSET);
    misses = d->in_misses;
  }
  uint32_t run = (g_engine && g_engine->capRunning) ? 1u : 0u;
  snprintf(buf, cap,
           "g=%u s2=(%04x,f%u,n%u,id=%02x%02x,mb=%02x/%02x) dm=%u/%u va=(%02x,%02x,%02x) c=(r%u,s%u,dn%u,e%u,b%u,m%u,pk%u/%u) p=(%d,%u/%u)",
           g_diag.capGraphOk,
           (g_diag.swrTxVer >> 16) & 0xFFFFu, g_diag.swrTxFrm, g_diag.wcdSlaves,
           g_diag.wcdChipId[0], g_diag.wcdChipId[1], g_diag.wcdMicb1, g_diag.wcdMicb3,
           (unsigned)g_diag.activeDmic, (unsigned)g_diag.activeClkDiv,
           g_diag.vaDmicCtl, g_diag.vaMux0, g_diag.vaTx0Ctl,
           run, g_diag.capStarts, g_diag.capDone, g_diag.capErrs,
           g_diag.capLastBytes, misses, g_diag.capPeak, g_diag.capMaxPeak,
           g_diag.stage, g_diag.starts, g_diag.periodsDone);
}

extern "C" void gaokun_audio_get_hud_mic_sweep(char *buf, size_t cap) {
  if (!buf || !cap) return;
  snprintf(buf, cap, "%s", g_diag.sweepHud);
}

extern "C" void gaokun_audio_get_hud_hph(char *buf, size_t cap) {
  if (!buf || !cap) return;
  const char *outStr = (g_engine && g_engine->activeHphOut) ? "hph" : "spkr";
  const char *inStr  = (g_engine && g_engine->activeHsIn) ? "amic2" : "dmic1";
  snprintf(buf, cap,
           "g=%u/%u s1=(%04x,f%u,n%u,d%u,bk%u) rx=(%02x,%02x) j=%u(mv=%u,r3=%02x,i0=%02x) pa=(%02x,%02x,%02x,%02x) out=%s in=%s",
           g_diag.hphGraphOk, g_diag.hsCapGraphOk,
           (g_diag.swrRxVer >> 16) & 0xFFFFu, g_diag.swrRxFrm, g_diag.swrRxSlaves,
           (unsigned)g_diag.wcdRxDev, g_diag.swrRxBank,
           g_diag.rxPathCtl0 & 0xFFu, g_diag.rxPathCfg0 & 0xFFu,
           g_diag.jackType, g_diag.adcMv, (unsigned)g_diag.mbhcRes3, (unsigned)g_diag.mbhcIntr0,
           (unsigned)g_diag.hphSup, (unsigned)g_diag.hphAna,
           (unsigned)g_diag.hphStaL, (unsigned)g_diag.hphStaR,
           outStr, inStr);
}

extern "C" void gaokun_audio_diag_print(int sec) {
  if (!g_audioMode) return;
  uint32_t loads = 0, volMilli = 0, hostClk = 0, writes = 0, late = 0, mixPk = 0;
  int32_t clkRc = -99;
  if (g_ctl) {
    const ShengAudioDiag *d = reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(g_ctl) + SHENG_AUDIO_DIAG_OFFSET);
    loads = d->loads; volMilli = d->volume_milli; hostClk = d->host_clock; clkRc = d->host_clock_result; writes = d->writes;
    late = g_ctl->out_late; mixPk = d->mix_peak;
  }
  uint32_t outPk = (uint32_t)(native_audio_service[7] & 0xFFFF);
  char micBuf[160] = {};
  char hphBuf[160] = {};
  gaokun_audio_get_hud_mic(micBuf, sizeof(micBuf));
  gaokun_audio_get_hud_hph(hphBuf, sizeof(hphBuf));
  printf("[GAOKUN-DIAG +%ds] AUDIO: st=%d err=%d prm=0x%x va=0x%x wsa=(%02x,%02x) swr=(%08x,n=%u,bk%u) fsm=(%02x/%02x,%02x/%02x) hal=(f%d,w%d,e%d,m%d/%d) svc=(%d,op%d,rq%d,ld%u,vol%u,clk%u/%d,wr%u) play=(st%u/%u,tx%u,dn%u,rs%u,e%u,lt%u,pk%u/%u) mic=[%s] hph=[%s]\n",
         sec, g_diag.stage, g_diag.err, g_diag.prmMask, g_diag.vaCoreId, g_diag.wsaCfg0, g_diag.wsaCfg1,
         g_diag.swrVer, g_diag.numSlaves, g_diag.swrBank,
         g_diag.fsmSta[0], g_diag.fsmErr[0], g_diag.fsmSta[1], g_diag.fsmErr[1],
         native_gpu_addon_files, native_gpu_addon_written, native_gpu_addon_error,
         native_gpu_addon4_stage, native_gpu_addon4_status,
         native_audio_service[0], native_audio_service[1], native_audio_service[3], loads, volMilli, hostClk, clkRc, writes,
         g_diag.starts, g_diag.stops, g_diag.periodsTx, g_diag.periodsDone, g_diag.resyncs, g_diag.writeErrs,
         late, mixPk, outPk, micBuf, hphBuf);
}
