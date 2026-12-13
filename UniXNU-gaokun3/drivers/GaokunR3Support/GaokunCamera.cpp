// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunCamera.cpp: SC8280XP CAMCC/CCI/CAMSS bring-up & capture for Huawei MateBook E Go (gaokun3).
// Boot arg `gaokun-cam=<bitmask>`:
//   Bit 0 (1): Stage C1 Front sensor ID probe (CCI2 master 1: HI846 @ 0x20, S5K4H7 @ 0x2d, EEPROM @ 0x50)
//   Bit 1 (2): Stage C1 Rear  sensor ID probe (CCI1 master 0: OV13B10 @ 0x36, S5K3L6 @ 0x10, EEPROM @ 0x50)
//   Bit 2 (4): Stage C2-C4 Front HI846   (1632x1224 4-lane RAW10) capture -> SMMU -> AE + RGB preview
//   Bit 3 (8): Stage C2-C4 Rear  OV13B10 (2104x1560 4-lane RAW10) capture -> SMMU -> AE + 180-deg RGB preview
//   Bit 4 (16): Publish AppleH10CamIn IOKit service & run continuous ping-pong capture loop for H10ISP.mediacapture

#include "GaokunCamAbi.h"
#include "GaokunHi846Regs.h"
#include "GaokunOv13b10Regs.h"
#include "GaokunQcomBus.h"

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

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
int gaokun_smmu_map_sid(uint16_t sid);
int gaokun_smmu_map_sid_masked(uint16_t sid, uint16_t mask);
int gaokun_smmu_map_iova32_pages(uint32_t iova32, const uint64_t *pagePas, uint32_t pageCount);
void gaokun_smmu_read_faults(uint32_t *outGfsr, uint32_t *outCbFsr);
void gaokun_camera_service_static_init(void) __asm__("__GLOBAL__sub_I_GaokunCameraService.cpp");
void gaokun_camera_publish_service(void);
IOBufferMemoryDescriptor *gaokun_camera_memory(uint32_t type);
int gaokun_camera_request(uint32_t selector, uint64_t a0, uint64_t a1);
extern volatile int32_t native_camera_service[8];
}

namespace {

// SC8280XP Physical Register Windows (sc8280xp.dtsi, gcc-sc8280xp.c, camcc-sc8280xp.c)
constexpr uint64_t kGccBase      = 0x00100000ULL;
constexpr uint64_t kGccSize      = 0x00030000ULL;
constexpr uint64_t kCamccBase    = 0x0AD00000ULL;
constexpr uint64_t kCamccSize    = 0x00020000ULL;
constexpr uint64_t kTlmmBase     = 0x0F100000ULL;
constexpr uint64_t kCci1Base     = 0x0AC4B000ULL; // Rear camera (cci1_i2c0 -> master 0)
constexpr uint64_t kCci2Base     = 0x0AC4C000ULL; // Front camera (cci2_i2c1 -> master 1)
constexpr uint64_t kCsiphy0Base  = 0x0AC65000ULL;
constexpr uint64_t kCsiphy3Base  = 0x0AC5C000ULL;
constexpr uint64_t kCsiphySize   = 0x00002000ULL;
constexpr uint64_t kVfeLite0Base = 0x0ACC4000ULL;
constexpr uint64_t kVfeLiteSize  = 0x00004000ULL;
constexpr uint64_t kCsidLite0Base= 0x0ACC8000ULL;
constexpr uint64_t kCsidLiteSize = 0x00001000ULL;

// GCC Camera Clock Branches (gcc-sc8280xp.c)
constexpr uint32_t kGccCameraAhbClk   = 0x26004U; // BRANCH_HALT
constexpr uint32_t kGccCameraHfAxiClk = 0x26010U; // BRANCH_HALT_SKIP
constexpr uint32_t kGccCameraSfAxiClk = 0x26014U; // BRANCH_HALT_SKIP
constexpr uint32_t kGccCameraXoClk    = 0x26020U; // BRANCH_HALT

// CAMCC PLLs (PLL0 = Lucid 5LPE @ 0x0000, PLL2 = Zonda @ 0x2000)
constexpr uint32_t kCamccPll0Base = 0x00000U;
constexpr uint32_t kCamccPll2Base = 0x02000U;

// CAMCC GDSCs, RCG2s & Branches (camcc-sc8280xp.c)
constexpr uint32_t kCamccMclk3CmdSrc        = 0x05064U;
constexpr uint32_t kCamccMclk3Clk           = 0x0507CU;
constexpr uint32_t kCamccMclk4CmdSrc        = 0x05084U;
constexpr uint32_t kCamccMclk4Clk           = 0x0509CU;
constexpr uint32_t kCamccCsi0PhyTimerSrc    = 0x06004U;
constexpr uint32_t kCamccCsi0PhyTimerClk    = 0x0601CU;
constexpr uint32_t kCamccCsiphy0Clk         = 0x06020U;
constexpr uint32_t kCamccCsi3PhyTimerSrc    = 0x06074U;
constexpr uint32_t kCamccCsi3PhyTimerClk    = 0x0608CU;
constexpr uint32_t kCamccCsiphy3Clk         = 0x06090U;
constexpr uint32_t kCamccSlowAhbSrc         = 0x07058U;
constexpr uint32_t kCamccCphyRxClkSrc       = 0x0A064U;
constexpr uint32_t kCamccIfeLite0ClkSrc     = 0x0C004U;
constexpr uint32_t kCamccIfeLite0Clk        = 0x0C01CU;
constexpr uint32_t kCamccIfeLite0CsidSrc    = 0x0C020U;
constexpr uint32_t kCamccIfeLite0CsidClk    = 0x0C038U;
constexpr uint32_t kCamccIfeLite0CphyRxClk  = 0x0C040U;
constexpr uint32_t kCamccCci1ClkSrc         = 0x0C124U;
constexpr uint32_t kCamccCci1Clk            = 0x0C13CU;
constexpr uint32_t kCamccCpasAhbClk         = 0x0C168U;
constexpr uint32_t kCamccCamnocAxiSrc       = 0x0C170U;
constexpr uint32_t kCamccCamnocAxiClk       = 0x0C18CU;
constexpr uint32_t kCamccTitanTopGdscr      = 0x0C1BCU;
constexpr uint32_t kCamccTitanCfgGdscr      = 0x0C1C0U;
constexpr uint32_t kCamccCoreAhbClk         = 0x0C1C8U; // BRANCH_HALT_DELAY
constexpr uint32_t kCamccGdscClk            = 0x0C1E4U;
constexpr uint32_t kCamccCci2ClkSrc         = 0x0C204U;
constexpr uint32_t kCamccCci2Clk            = 0x0C21CU;

// Qualcomm CCI v1.5 Register Map (i2c-qcom-cci.c)
constexpr uint32_t kCciHwVersion    = 0x000U;
constexpr uint32_t kCciReset        = 0x004U;
constexpr uint32_t kCciQueueStart   = 0x008U;
constexpr uint32_t kCciHalt         = 0x034U;
constexpr uint32_t kCciIrqGlobClear = 0xC00U;
constexpr uint32_t kCciIrqMask      = 0xC04U;
constexpr uint32_t kCciIrqClear     = 0xC08U;
constexpr uint32_t kCciIrqStatus    = 0xC0CU;

constexpr uint32_t kCciSetParam = 1U;
constexpr uint32_t kCciReport   = 8U;
constexpr uint32_t kCciWrite    = 9U;
constexpr uint32_t kCciRead     = 10U;
constexpr uint32_t kCciRepIrq   = 1U << 8;

constexpr uint32_t kCciRstDone = 1U << 24;
constexpr uint32_t kCciErrM0   = 0x18000EE6U;
constexpr uint32_t kCciErrM1   = 0x60EE6000U;

constexpr uint32_t cciSclCtl(unsigned m) { return 0x100U + 0x100U * m; }
constexpr uint32_t cciReadData(unsigned m) { return 0x118U + 0x100U * m; }
constexpr uint32_t cciReadLevel(unsigned m) { return 0x11CU + 0x100U * m; }
constexpr uint32_t cciExecCount(unsigned m, unsigned q) { return 0x300U + 0x200U * m + 0x100U * q; }
constexpr uint32_t cciCurCount(unsigned m, unsigned q) { return 0x304U + 0x200U * m + 0x100U * q; }
constexpr uint32_t cciLoadData(unsigned m, unsigned q) { return 0x310U + 0x200U * m + 0x100U * q; }
constexpr uint32_t cciDoneBits(unsigned m) {
  return m ? ((1U << 12) | (1U << 16) | (1U << 20)) : ((1U << 0) | (1U << 4) | (1U << 8));
}
constexpr uint32_t cciNackBits(unsigned m) {
  return m ? ((1U << 29) | (1U << 30)) : ((1U << 27) | (1U << 28));
}

// Capture geometries & preview buffers (HI846 1632x1224 front, OV13B10 2104x1560 rear)
constexpr uint32_t kCapW           = 1632U;
constexpr uint32_t kCapH           = 1224U;
constexpr uint32_t kLineBytes      = (kCapW * 5U) / 4U;         // 2040 active bytes/line
constexpr uint32_t kStride         = (kLineBytes + 15U) & ~15U; // 2048 bytes/line (16B RDI DMA align)
constexpr uint32_t kFrameBytes     = kStride * kCapH;           // 2,506,752 bytes (2448 KiB)
constexpr uint32_t kDmaBufSize     = 0x300000U;                 // 3 MiB mapped at IOVA 0x20000000
constexpr uint32_t kRearW          = 2104U;
constexpr uint32_t kRearH          = 1560U;
constexpr uint32_t kRearLineBytes  = (kRearW * 5U) / 4U;            // 2630 active bytes/line
constexpr uint32_t kRearStride     = (kRearLineBytes + 15U) & ~15U;// 2640 bytes/line (16B RDI DMA align)
constexpr uint32_t kRearFrameBytes = kRearStride * kRearH;         // 4,118,400 bytes (4022 KiB)
constexpr uint32_t kRearDmaBufSize = 0x400000U;                    // 4 MiB mapped at IOVA 0x20000000
constexpr uint32_t kMaxDmaBufSize  = 0x400000U;
constexpr uint32_t kCamIova32      = 0x20000000U;
constexpr uint32_t kPrevW          = 320U;
constexpr uint32_t kPrevH          = 240U;

// Precomputed sRGB gamma 2.2 LUT: round(255 * pow(i/255, 1/2.2))
static constexpr uint8_t kGamma22Lut[256] = {
    0,  21,  28,  34,  39,  43,  46,  50,  53,  56,  59,  61,  64,  66,  68,  70,
   72,  74,  76,  78,  80,  82,  84,  85,  87,  89,  90,  92,  93,  95,  96,  98,
   99, 101, 102, 103, 105, 106, 107, 109, 110, 111, 112, 114, 115, 116, 117, 118,
  119, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135,
  136, 137, 138, 139, 140, 141, 142, 143, 144, 144, 145, 146, 147, 148, 149, 150,
  151, 151, 152, 153, 154, 155, 156, 156, 157, 158, 159, 160, 160, 161, 162, 163,
  164, 164, 165, 166, 167, 167, 168, 169, 170, 170, 171, 172, 173, 173, 174, 175,
  175, 176, 177, 178, 178, 179, 180, 180, 181, 182, 182, 183, 184, 184, 185, 186,
  186, 187, 188, 188, 189, 190, 190, 191, 192, 192, 193, 194, 194, 195, 195, 196,
  197, 197, 198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206,
  206, 207, 207, 208, 209, 209, 210, 210, 211, 211, 212, 213, 213, 214, 214, 215,
  215, 216, 217, 217, 218, 218, 219, 219, 220, 220, 221, 221, 222, 222, 223, 224,
  224, 225, 225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231, 232,
  232, 233, 233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 239, 239, 240,
  240, 241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 245, 246, 246, 247, 247,
  248, 248, 249, 249, 250, 250, 251, 251, 252, 252, 253, 253, 254, 254, 255, 255,
};

struct Window {
  IOMemoryMap *map = nullptr;
  volatile uint32_t *va = nullptr;
};

struct CamState {
  int32_t  workerStarted = 0;
  int      stage = 0;
  uint32_t detail = 0;
  uint32_t gdscr = 0;
  uint32_t cci1Ver = 0;
  uint32_t cci2Ver = 0;
  int32_t  frontHi846 = 0;
  int32_t  frontS5k4h7 = 0;
  int32_t  frontEeprom = 0;
  int32_t  rearOv13b10 = 0;
  int32_t  rearS5k3l6 = 0;
  int32_t  rearEeprom = 0;
  uint32_t ms = 0;
};

struct CamCapState {
  int      stage = 0;
  uint32_t detail = 0;
  uint32_t pll0Mode = 0;
  uint32_t pll2Mode = 0;
  uint32_t pkts = 0;
  uint32_t ecc = 0;
  uint32_t crc = 0;
  uint32_t longHdr = 0;
  uint32_t phyStat0 = 0;
  uint32_t vfeBus0 = 0;
  uint32_t vfeBus1 = 0;
  uint32_t vfeTop0 = 0;
  uint32_t vfeViol = 0;
  int      smmuRc = 0;
  uint32_t smmuGfsr = 0;
  uint32_t smmuCbFsr = 0;
  uint32_t wrKb = 0;
  uint32_t mean = 0;
  uint32_t lo = 0;
  uint32_t hi = 0;
  uint32_t exp = 0;
  uint32_t gain = 0;
  uint32_t frames = 0;
};

static CamState g_cam;
static CamCapState g_c4;
static CamCapState g_r4;
static uint32_t g_camPreview[kPrevW * kPrevH];
static volatile int32_t g_camPreviewReady = 0;
static uint32_t g_rearPreview[kPrevW * kPrevH];
static volatile int32_t g_rearPreviewReady = 0;
static uint64_t g_camPagePas[kMaxDmaBufSize / 4096U];

static Window g_gccW, g_camccW, g_cci1W, g_cci2W;

struct PinEntry {
  unsigned gpio = 0;
  Window   w = {};
};
static constexpr unsigned kMaxPins = 16U;
static PinEntry g_pins[kMaxPins];
static unsigned g_pinCount = 0;

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

uint32_t rd32(volatile uint32_t *base, uint32_t off) {
  return base[off / 4U];
}

void wr32(volatile uint32_t *base, uint32_t off, uint32_t val) {
  base[off / 4U] = val;
  barrier();
}

uint64_t nowNs() {
  uint64_t t = 0, ns = 0;
  clock_get_uptime(&t);
  absolutetime_to_nanoseconds(t, &ns);
  return ns;
}

uint64_t nowMs() {
  return nowNs() / 1000000ULL;
}

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
  IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
  w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  OSSafeReleaseNULL(mem);
  w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
  return w.va != nullptr;
}

void unmapWindow(Window &w) {
  OSSafeReleaseNULL(w.map);
  w.va = nullptr;
}

bool failAt(int stage, uint32_t detail) {
  g_cam.detail = detail;
  __atomic_store_n(&g_cam.stage, -stage, __ATOMIC_RELEASE);
  return false;
}

void setStage(int stage) {
  __atomic_store_n(&g_cam.stage, stage, __ATOMIC_RELEASE);
}

bool capFailAt(CamCapState &st, int stage, uint32_t detail) {
  st.detail = detail;
  __atomic_store_n(&st.stage, -stage, __ATOMIC_RELEASE);
  return false;
}

void capSetStage(CamCapState &st, int stage) {
  __atomic_store_n(&st.stage, stage, __ATOMIC_RELEASE);
}

// ---- TLMM flat GPIO mapping ----
volatile uint32_t *pinBase(unsigned gpio) {
  for (unsigned i = 0; i < g_pinCount; ++i) {
    if (g_pins[i].gpio == gpio) return g_pins[i].w.va;
  }
  if (g_pinCount >= kMaxPins) return nullptr;
  if (!mapWindow(g_pins[g_pinCount].w, kTlmmBase + static_cast<uint64_t>(gpio) * 0x1000ULL, 0x1000ULL)) {
    return nullptr;
  }
  g_pins[g_pinCount].gpio = gpio;
  return g_pins[g_pinCount++].w.va;
}

bool pinOutput(unsigned gpio, bool high) {
  volatile uint32_t *p = pinBase(gpio);
  if (!p) return false;
  p[1] = high ? 2U : 0U; // IN_OUT bit 1 = GPIO_OUT
  barrier();
  p[0] = (1U << 9); // func=0, drive=2mA, OE=1
  barrier();
  return true;
}

bool pinFunc(unsigned gpio, unsigned func, unsigned mA, unsigned pull) {
  volatile uint32_t *p = pinBase(gpio);
  if (!p) return false;
  const uint32_t drv = (mA >= 2U) ? ((mA / 2U) - 1U) : 0U;
  p[0] = (pull & 3U) | ((func & 0xFU) << 2) | ((drv & 7U) << 6);
  barrier();
  return true;
}

void pinParkLow(unsigned gpio) {
  (void)pinOutput(gpio, false);
}

// ---- Clock & GDSC helpers ----
bool branchOn(volatile uint32_t *base, uint32_t cbcr, int stage, bool checkHalt = true) {
  wr32(base, cbcr, rd32(base, cbcr) | 1U);
  if (!checkHalt) return true;
  for (unsigned i = 0; i < 200U; ++i) {
    if ((rd32(base, cbcr) & (1U << 31)) == 0U) return true;
    IODelay(5);
  }
  return failAt(stage, cbcr);
}

bool branchOnCap(CamCapState &st, volatile uint32_t *base, uint32_t cbcr, int capStage) {
  wr32(base, cbcr, rd32(base, cbcr) | 1U);
  for (unsigned i = 0; i < 200U; ++i) {
    if ((rd32(base, cbcr) & (1U << 31)) == 0U) return true;
    IODelay(5);
  }
  return capFailAt(st, capStage, cbcr);
}

void branchOff(volatile uint32_t *base, uint32_t cbcr) {
  wr32(base, cbcr, rd32(base, cbcr) & ~1U);
}

bool rootSet(volatile uint32_t *base, uint32_t cmd, uint32_t src, uint32_t hid, int stage, CamCapState *capSt = nullptr) {
  wr32(base, cmd + 4U, ((src & 7U) << 8) | (hid & 0x1FU));
  wr32(base, cmd, rd32(base, cmd) | 1U);
  for (unsigned i = 0; i < 200U; ++i) {
    if ((rd32(base, cmd) & 1U) == 0U) return true;
    IODelay(5);
  }
  return capSt ? capFailAt(*capSt, stage, cmd) : failAt(stage, cmd);
}

bool rootXo(volatile uint32_t *base, uint32_t cmd, int stage, CamCapState *capSt = nullptr) {
  return rootSet(base, cmd, 0U, 0U, stage, capSt);
}

// ---- Polled Qualcomm CCI v1.5 master ----
uint32_t cciWaitIrq(volatile uint32_t *c, uint32_t want, unsigned us) {
  uint32_t seen = 0;
  const unsigned iters = (us + 9U) / 10U;
  for (unsigned i = 0; i < iters; ++i) {
    const uint32_t s = rd32(c, kCciIrqStatus);
    if (s) {
      wr32(c, kCciIrqClear, s);
      wr32(c, kCciIrqGlobClear, 1U);
      seen |= s;
    }
    if (seen & want) break;
    IODelay(10);
  }
  return seen;
}

bool cciInit(volatile uint32_t *c, unsigned master, int stage, CamCapState *capSt = nullptr) {
  wr32(c, kCciIrqMask, 0x07111111U | kCciErrM0 | kCciErrM1);
  wr32(c, kCciReset, 0x0F73F3F7U);
  const uint32_t s = cciWaitIrq(c, kCciRstDone, 100000U);
  if ((s & kCciRstDone) == 0U) {
    return capSt ? capFailAt(*capSt, stage, s) : failAt(stage, s);
  }
  // qcom-cci v1.5 standard mode (~100 kHz at 19.2 MHz CCI clock)
  wr32(c, cciSclCtl(master) + 0x00U, (78U << 16) | 114U);
  wr32(c, cciSclCtl(master) + 0x04U, (28U << 16) | 28U);
  wr32(c, cciSclCtl(master) + 0x08U, (10U << 16) | 77U);
  wr32(c, cciSclCtl(master) + 0x0CU, 118U);
  wr32(c, cciSclCtl(master) + 0x10U, (0U << 8) | (6U << 4) | 1U);
  return true;
}

int cciRunQueue(volatile uint32_t *c, unsigned m, unsigned q) {
  wr32(c, cciExecCount(m, q), rd32(c, cciCurCount(m, q)));
  wr32(c, kCciQueueStart, 1U << (m * 2U + q));
  const uint32_t err = m ? kCciErrM1 : kCciErrM0;
  const uint32_t s = cciWaitIrq(c, cciDoneBits(m) | err, 100000U);
  if (s & err) {
    wr32(c, kCciHalt, 1U << m);
    IODelay(1000);
    wr32(c, kCciReset, m ? 0x0003F001U : 0x000003F1U);
    (void)cciWaitIrq(c, kCciRstDone, 20000U);
    return (s & cciNackBits(m)) ? -1 : -3;
  }
  return (s & cciDoneBits(m)) ? 0 : -2;
}

int cciReadRegs16(volatile uint32_t *c, unsigned m, unsigned addr7, uint16_t reg, uint8_t *out, unsigned n) {
  wr32(c, cciLoadData(m, 0U), kCciSetParam | ((addr7 & 0x7FU) << 4));
  wr32(c, cciLoadData(m, 0U), kCciWrite | (2U << 4) | (static_cast<uint32_t>(reg >> 8) << 8) |
                                (static_cast<uint32_t>(reg & 0xFFU) << 16));
  wr32(c, cciLoadData(m, 0U), kCciReport | kCciRepIrq);
  int rc = cciRunQueue(c, m, 0U);
  if (rc != 0) return rc;

  wr32(c, cciLoadData(m, 1U), kCciSetParam | ((addr7 & 0x7FU) << 4));
  wr32(c, cciLoadData(m, 1U), kCciRead | (n << 4));
  rc = cciRunQueue(c, m, 1U);
  if (rc != 0) return rc;

  unsigned words = rd32(c, cciReadLevel(m));
  if (words != (n / 4U) + 1U) {
    g_cam.detail = words;
    return -3;
  }
  unsigned got = 0;
  bool first = true; // byte 0 of first FIFO word echoes slave address
  while (words--) {
    const uint32_t v = rd32(c, cciReadData(m));
    for (unsigned i = 0; i < 4U && got < n; ++i) {
      if (first) {
        first = false;
        continue;
      }
      out[got++] = static_cast<uint8_t>(v >> (8U * i));
    }
  }
  return 0;
}

int cciWriteReg8(volatile uint32_t *c, unsigned m, unsigned addr7, uint16_t reg, uint8_t val) {
  wr32(c, cciLoadData(m, 0U), kCciSetParam | ((addr7 & 0x7FU) << 4));
  wr32(c, cciLoadData(m, 0U), kCciWrite | (3U << 4) |
                                (static_cast<uint32_t>(reg >> 8) << 8) |
                                (static_cast<uint32_t>(reg & 0xFFU) << 16) |
                                (static_cast<uint32_t>(val) << 24));
  wr32(c, cciLoadData(m, 0U), kCciReport | kCciRepIrq);
  return cciRunQueue(c, m, 0U);
}

int cciWriteReg16(volatile uint32_t *c, unsigned m, unsigned addr7, uint16_t reg, uint16_t val) {
  const uint32_t w0 = kCciWrite | (4U << 4) |
                      (static_cast<uint32_t>(reg >> 8) << 8) |
                      (static_cast<uint32_t>(reg & 0xFFU) << 16) |
                      (static_cast<uint32_t>(val >> 8) << 24);
  const uint32_t w1 = static_cast<uint32_t>(val & 0xFFU);
  wr32(c, cciLoadData(m, 0U), kCciSetParam | ((addr7 & 0x7FU) << 4));
  wr32(c, cciLoadData(m, 0U), w0);
  wr32(c, cciLoadData(m, 0U), w1);
  wr32(c, cciLoadData(m, 0U), kCciReport | kCciRepIrq);
  return cciRunQueue(c, m, 0U);
}

int cciWriteReg24(volatile uint32_t *c, unsigned m, unsigned addr7, uint16_t reg, uint32_t val) {
  const uint32_t w0 = kCciWrite | (5U << 4) |
                      (static_cast<uint32_t>(reg >> 8) << 8) |
                      (static_cast<uint32_t>(reg & 0xFFU) << 16) |
                      (((val >> 16) & 0xFFU) << 24);
  const uint32_t w1 = ((val >> 8) & 0xFFU) | ((val & 0xFFU) << 8);
  wr32(c, cciLoadData(m, 0U), kCciSetParam | ((addr7 & 0x7FU) << 4));
  wr32(c, cciLoadData(m, 0U), w0);
  wr32(c, cciLoadData(m, 0U), w1);
  wr32(c, cciLoadData(m, 0U), kCciReport | kCciRepIrq);
  return cciRunQueue(c, m, 0U);
}

int cciWriteRegList8(volatile uint32_t *c, unsigned m, unsigned addr7,
                     const Ov13b10RegVal *list, size_t count, uint16_t *outFailReg = nullptr) {
  for (size_t i = 0; i < count; ++i) {
    int rc = cciWriteReg8(c, m, addr7, list[i].reg, list[i].val);
    if (rc != 0) {
      if (outFailReg) *outFailReg = list[i].reg;
      return rc;
    }
  }
  return 0;
}

int cciWriteRegList16(volatile uint32_t *c, unsigned m, unsigned addr7,
                      const GaokunHi846Reg *list, size_t count, uint16_t *outFailReg = nullptr) {
  for (size_t i = 0; i < count; ++i) {
    int rc = cciWriteReg16(c, m, addr7, list[i].reg, list[i].val);
    if (rc != 0) {
      if (outFailReg) *outFailReg = list[i].reg;
      return rc;
    }
  }
  return 0;
}

int vrmSet(const char *name, uint32_t mv, bool enable) {
  int rc = gaokun_qcom_bus_rpmh_vrm_write(name, 0U, mv);
  if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(name, 8U, 7U); // HPM
  if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(name, 4U, enable ? 1U : 0U);
  return rc;
}

bool setupDomainsAndClocks() {
  // Stage 1: RPMh ARC power domains (vote MX >= 256 NOM first, then MMCX >= 128 SVS; NEVER drop to 0)
  setStage(1);
  int rc = gaokun_qcom_bus_init();
  if (rc != 0) return failAt(1, static_cast<uint32_t>(rc));
  uint32_t mxIdx = 0, mmcxIdx = 0;
  rc = gaokun_qcom_bus_rpmh_arc_vote("mx.lvl", 256U, &mxIdx);
  if (rc != 0) return failAt(1, static_cast<uint32_t>(rc));
  rc = gaokun_qcom_bus_rpmh_arc_vote("mmcx.lvl", 128U, &mmcxIdx);
  if (rc != 0) return failAt(1, static_cast<uint32_t>(rc));

  // Stage 2: Map GCC + CAMCC and enable GCC camera clocks
  setStage(2);
  if (!mapWindow(g_gccW, kGccBase, kGccSize) || !mapWindow(g_camccW, kCamccBase, kCamccSize)) {
    return failAt(2, 0U);
  }
  if (!branchOn(g_gccW.va, kGccCameraAhbClk, 2)) return false;
  if (!branchOn(g_gccW.va, kGccCameraXoClk, 2)) return false;
  (void)branchOn(g_gccW.va, kGccCameraHfAxiClk, 2, false);
  (void)branchOn(g_gccW.va, kGccCameraSfAxiClk, 2, false);

  // Stage 3: CAMCC GDSC clock + TITAN_TOP_GDSC (preserve 2/2/0xf wait fields in upper bits)
  setStage(3);
  if (!branchOn(g_camccW.va, kCamccGdscClk, 3)) return false;
  const uint32_t gdscVal = rd32(g_camccW.va, kCamccTitanTopGdscr);
  if (gdscVal & 1U) {
    wr32(g_camccW.va, kCamccTitanTopGdscr, gdscVal & ~1U);
  }
  bool gdscOn = false;
  for (unsigned i = 0; i < 500U && !gdscOn; ++i) {
    gdscOn = ((rd32(g_camccW.va, kCamccTitanTopGdscr) & (1U << 31)) != 0U) ||
             ((rd32(g_camccW.va, kCamccTitanCfgGdscr) & (1U << 16)) != 0U);
    if (!gdscOn) IODelay(10);
  }
  g_cam.gdscr = rd32(g_camccW.va, kCamccTitanTopGdscr);
  if (!gdscOn) {
    return failAt(3, rd32(g_camccW.va, kCamccTitanCfgGdscr));
  }

  // Stage 4: CAMCC XO roots (19.2 MHz, no PLL required)
  setStage(4);
  if (!rootXo(g_camccW.va, kCamccSlowAhbSrc, 4) ||
      !rootXo(g_camccW.va, kCamccCamnocAxiSrc, 4) ||
      !rootXo(g_camccW.va, kCamccCci1ClkSrc, 4) ||
      !rootXo(g_camccW.va, kCamccCci2ClkSrc, 4) ||
      !rootXo(g_camccW.va, kCamccMclk3CmdSrc, 4) ||
      !rootXo(g_camccW.va, kCamccMclk4CmdSrc, 4)) {
    return false;
  }

  // Stage 5: CAMCC branches
  setStage(5);
  wr32(g_camccW.va, kCamccCoreAhbClk, rd32(g_camccW.va, kCamccCoreAhbClk) | 1U); // BRANCH_HALT_DELAY
  IODelay(50);
  if (!branchOn(g_camccW.va, kCamccCpasAhbClk, 5) ||
      !branchOn(g_camccW.va, kCamccCamnocAxiClk, 5) ||
      !branchOn(g_camccW.va, kCamccCci1Clk, 5) ||
      !branchOn(g_camccW.va, kCamccCci2Clk, 5)) {
    return false;
  }

  // Stage 6: Map CCI1 + CCI2 and read HW versions
  setStage(6);
  if (!mapWindow(g_cci1W, kCci1Base, 0x1000ULL) || !mapWindow(g_cci2W, kCci2Base, 0x1000ULL)) {
    return failAt(6, 0U);
  }
  g_cam.cci1Ver = rd32(g_cci1W.va, kCciHwVersion);
  g_cam.cci2Ver = rd32(g_cci2W.va, kCciHwVersion);
  return true;
}

bool frontPowerUp() {
  if (!pinFunc(12U, 1U, 2U, 3U) || !pinFunc(13U, 1U, 2U, 3U)) return false;
  pinParkLow(15U); // RST asserted (GPIO_ACTIVE_LOW -> low asserts reset)
  pinParkLow(44U); // DVDD off
  int rc = vrmSet("ldoc2", 1800U, true);
  if (rc == 0) rc = vrmSet("ldoc11", 2800U, true);
  if (rc != 0) return false;
  (void)pinOutput(44U, true);
  IOSleep(2);
  (void)pinFunc(17U, 1U, 6U, 0U); // cam_mclk3 = func 1
  if (!branchOn(g_camccW.va, kCamccMclk3Clk, 7)) return false;
  IOSleep(2);
  (void)pinOutput(15U, true); // release reset
  IOSleep(12);
  return true;
}

void frontPowerDown() {
  pinParkLow(15U);
  branchOff(g_camccW.va, kCamccMclk3Clk);
  pinParkLow(17U);
  pinParkLow(44U);
  (void)vrmSet("ldoc11", 2800U, false);
}

void probeFront() {
  // Stage 7: Front camera (CCI2 master 1: GPIO 12/13 cci_i2c, GPIO 15 RSTn, GPIO 44 DVDD, GPIO 17 MCLK3 func 1)
  setStage(7);
  if (!pinFunc(12U, 1U, 2U, 3U) || !pinFunc(13U, 1U, 2U, 3U)) {
    failAt(7, 12U);
    return;
  }
  if (!cciInit(g_cci2W.va, 1U, 7)) return;
  if (!frontPowerUp()) {
    frontPowerDown();
    failAt(7, 44U);
    return;
  }

  uint8_t buf[4] = {};
  int rc = cciReadRegs16(g_cci2W.va, 1U, 0x20U, 0x0F16U, buf, 2U);
  g_cam.frontHi846 = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[1]) << 8) | buf[0]) : rc;

  rc = cciReadRegs16(g_cci2W.va, 1U, 0x2DU, 0x0000U, buf, 4U);
  g_cam.frontS5k4h7 = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[0]) << 24) |
                                                        (static_cast<uint32_t>(buf[1]) << 16) |
                                                        (static_cast<uint32_t>(buf[2]) << 8)  |
                                                        buf[3])
                               : rc;

  rc = cciReadRegs16(g_cci2W.va, 1U, 0x50U, 0x0000U, buf, 2U);
  g_cam.frontEeprom = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[0]) << 8) | buf[1]) : rc;

  frontPowerDown();
}

bool rearPowerUp(int failStage, CamCapState *capSt = nullptr) {
  if (!pinFunc(10U, 1U, 2U, 3U) || !pinFunc(11U, 1U, 2U, 3U)) {
    return capSt ? capFailAt(*capSt, failStage, 10U) : failAt(failStage, 10U);
  }
  pinParkLow(7U);  // RST asserted
  pinParkLow(92U); // DVDD off
  int rc = vrmSet("ldoc2", 1800U, true);
  if (rc == 0) rc = vrmSet("ldob2", 2800U, true);
  if (rc != 0) {
    return capSt ? capFailAt(*capSt, failStage, static_cast<uint32_t>(rc))
                 : failAt(failStage, static_cast<uint32_t>(rc));
  }
  (void)pinOutput(92U, true);
  IOSleep(2);
  (void)pinOutput(7U, true); // release reset
  IOSleep(10);
  (void)pinFunc(6U, 3U, 6U, 0U); // cam_mclk4 on GPIO 6 = func 3
  const bool clkOk = capSt ? branchOnCap(*capSt, g_camccW.va, kCamccMclk4Clk, failStage)
                           : branchOn(g_camccW.va, kCamccMclk4Clk, failStage);
  if (!clkOk) return false;
  IOSleep(8);
  return true;
}

void rearPowerDown() {
  // Clean rear teardown: ALWAYS restore shared ldob2 to 1904 mV (panel VDDI); NEVER disable ldob2/ldoc2
  pinParkLow(7U);
  branchOff(g_camccW.va, kCamccMclk4Clk);
  pinParkLow(6U);
  pinParkLow(92U);
  (void)vrmSet("ldob2", 1904U, true);
}

void probeRear() {
  // Stage 8: Rear camera (CCI1 master 0: GPIO 10/11 cci_i2c, GPIO 7 RSTn, GPIO 92 DVDD, GPIO 6 MCLK4 func 3!)
  setStage(8);
  if (!pinFunc(10U, 1U, 2U, 3U) || !pinFunc(11U, 1U, 2U, 3U)) {
    failAt(8, 10U);
    return;
  }
  if (!cciInit(g_cci1W.va, 0U, 8)) return;
  if (!rearPowerUp(8)) {
    rearPowerDown();
    return;
  }

  uint8_t buf[4] = {};
  int rc = cciReadRegs16(g_cci1W.va, 0U, 0x36U, 0x300AU, buf, 3U);
  g_cam.rearOv13b10 = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[0]) << 16) |
                                                        (static_cast<uint32_t>(buf[1]) << 8)  |
                                                        buf[2])
                                : rc;

  rc = cciReadRegs16(g_cci1W.va, 0U, 0x10U, 0x0000U, buf, 4U);
  g_cam.rearS5k3l6 = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[0]) << 24) |
                                                       (static_cast<uint32_t>(buf[1]) << 16) |
                                                       (static_cast<uint32_t>(buf[2]) << 8)  |
                                                       buf[3])
                               : rc;

  rc = cciReadRegs16(g_cci1W.va, 0U, 0x50U, 0x0000U, buf, 2U);
  g_cam.rearEeprom = (rc == 0) ? static_cast<int32_t>((static_cast<uint32_t>(buf[0]) << 8) | buf[1]) : rc;

  rearPowerDown();
}

// ---- Stage C2-C4: PLL0, PLL2, MCLK3/4, CSIPHY0/3, CSID_LITE0, VFE_LITE0 ----
bool camccPll0On(CamCapState &st) {
  const uint32_t b = kCamccPll0Base;
  const uint32_t mode = rd32(g_camccW.va, b + 0x00U);
  const uint32_t opmode = rd32(g_camccW.va, b + 0x38U);
  if (((opmode & 1U) == 0U) || ((mode & 1U) == 0U)) {
    wr32(g_camccW.va, b + 0x04U, 0x3EU);      // L = 62 -> 1200 MHz (even=600, odd=400)
    wr32(g_camccW.va, b + 0x08U, 0x44U);      // CAL_L
    wr32(g_camccW.va, b + 0x40U, 0x8000U);    // ALPHA
    wr32(g_camccW.va, b + 0x18U, 0x20485699U);// CONFIG_CTL
    wr32(g_camccW.va, b + 0x1CU, 0x00002261U);// CONFIG_CTL_U
    wr32(g_camccW.va, b + 0x20U, 0x2A9A699CU);// CONFIG_CTL_U1 (sc8280xp)
    wr32(g_camccW.va, b + 0x24U, 0x00000000U);// TEST_CTL
    wr32(g_camccW.va, b + 0x28U, 0x00000000U);// TEST_CTL_U
    wr32(g_camccW.va, b + 0x2CU, 0x01800000U);// TEST_CTL_U1
    wr32(g_camccW.va, b + 0x0CU, 0x00003100U);// USER_CTL (even /2, odd /3)
    wr32(g_camccW.va, b + 0x10U, 0x00000805U);// USER_CTL_U
    wr32(g_camccW.va, b + 0x14U, 0x00000000U);// USER_CTL_U1

    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | (1U << 23)); // UPDATE_BYPASS
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) & ~1U);        // OUTCTRL off
    wr32(g_camccW.va, b + 0x38U, 0U);                                        // STANDBY
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | (1U << 2));  // RESET_N
    wr32(g_camccW.va, b + 0x38U, 1U);                                        // RUN

    bool locked = false;
    for (unsigned i = 0; i < 2000U && !locked; ++i) {
      locked = (rd32(g_camccW.va, b + 0x00U) & (1U << 31)) != 0U;
      if (!locked) IODelay(5);
    }
    st.pll0Mode = rd32(g_camccW.va, b + 0x00U);
    if (!locked) return capFailAt(st, 1, st.pll0Mode);

    wr32(g_camccW.va, b + 0x0CU, rd32(g_camccW.va, b + 0x0CU) | 7U); // main/even/odd outputs
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | 1U); // OUTCTRL on
  }
  st.pll0Mode = rd32(g_camccW.va, b + 0x00U);
  return true;
}

bool camccPll2On(CamCapState &st) {
  // Zonda PLL offsets from clk-alpha-pll.c: L=0x04, ALPHA=0x08, USER_CTL=0x0c,
  // CONFIG_CTL=0x10/0x14/0x18, TEST_CTL=0x1c/0x20/0x24, OPMODE=0x28, STATUS=0x38.
  const uint32_t b = kCamccPll2Base;
  const uint32_t mode = rd32(g_camccW.va, b + 0x00U);
  const uint32_t opmode = rd32(g_camccW.va, b + 0x28U);
  if (((opmode & 1U) == 0U) || ((mode & 1U) == 0U)) {
    wr32(g_camccW.va, b + 0x04U, 0x32U);       // L = 50 -> 960 MHz (early=960)
    wr32(g_camccW.va, b + 0x08U, 0x00U);       // ALPHA
    wr32(g_camccW.va, b + 0x0CU, 0x00000000U); // USER_CTL
    wr32(g_camccW.va, b + 0x10U, 0x08200800U); // CONFIG_CTL
    wr32(g_camccW.va, b + 0x14U, 0x05028011U); // CONFIG_CTL_U
    wr32(g_camccW.va, b + 0x18U, 0x08000000U); // CONFIG_CTL_U1
    wr32(g_camccW.va, b + 0x1CU, 0U);
    wr32(g_camccW.va, b + 0x20U, 0U);
    wr32(g_camccW.va, b + 0x24U, 0U);

    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) & ~3U);        // OUTCTRL=0, BYPASSNL=0
    wr32(g_camccW.va, b + 0x28U, 0U);                                        // STANDBY
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | (1U << 1));  // BYPASSNL=1
    IODelay(2);
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | (1U << 2));  // RESET_N=1
    wr32(g_camccW.va, b + 0x28U, 1U);                                        // RUN

    bool locked = false;
    for (unsigned i = 0; i < 2000U && !locked; ++i) {
      locked = (rd32(g_camccW.va, b + 0x00U) & (1U << 31)) != 0U;
      if (!locked) IODelay(5);
    }
    st.pll2Mode = rd32(g_camccW.va, b + 0x00U);
    if (!locked) return capFailAt(st, 1, st.pll2Mode);

    wr32(g_camccW.va, b + 0x0CU, rd32(g_camccW.va, b + 0x0CU) | 0xFU); // ZONDA_PLL_OUT_MASK
    wr32(g_camccW.va, b + 0x00U, rd32(g_camccW.va, b + 0x00U) | 1U);   // OUTCTRL=1
  }
  st.pll2Mode = rd32(g_camccW.va, b + 0x00U);
  return true;
}

void camccPllsOff(CamCapState *capSt = nullptr) {
  // Always park all RCG2 roots back on BI_TCXO before turning off PLL0/PLL2.
  (void)rootXo(g_camccW.va, kCamccMclk3CmdSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccMclk4CmdSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccCamnocAxiSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccCphyRxClkSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccCsi0PhyTimerSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccCsi3PhyTimerSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccIfeLite0ClkSrc, 1, capSt);
  (void)rootXo(g_camccW.va, kCamccIfeLite0CsidSrc, 1, capSt);

  if ((rd32(g_camccW.va, kCamccPll2Base + 0x28U) & 1U) != 0U) {
    wr32(g_camccW.va, kCamccPll2Base + 0x00U, rd32(g_camccW.va, kCamccPll2Base + 0x00U) & ~1U);
    wr32(g_camccW.va, kCamccPll2Base + 0x28U, 0U);
  }
  if ((rd32(g_camccW.va, kCamccPll0Base + 0x38U) & 1U) != 0U) {
    wr32(g_camccW.va, kCamccPll0Base + 0x00U, rd32(g_camccW.va, kCamccPll0Base + 0x00U) & ~1U);
    wr32(g_camccW.va, kCamccPll0Base + 0x38U, 0U);
  }
}

bool setMclk3_24MHz(CamCapState &st) {
  // F(24000000, P_CAMCC_PLL2_OUT_EARLY, 10, 1, 4): parent=5, pre_div=19, M=1, N=0xfc, D=0xfb, dual-edge=2
  const uint32_t c = kCamccMclk3CmdSrc;
  wr32(g_camccW.va, c + 0x08U, 1U);
  wr32(g_camccW.va, c + 0x0CU, 0xFCU);
  wr32(g_camccW.va, c + 0x10U, 0xFBU);
  wr32(g_camccW.va, c + 0x04U, (2U << 12) | (5U << 8) | 19U);
  wr32(g_camccW.va, c, rd32(g_camccW.va, c) | 1U);
  for (unsigned i = 0; i < 200U; ++i) {
    if ((rd32(g_camccW.va, c) & 1U) == 0U) return true;
    IODelay(5);
  }
  return capFailAt(st, 1, c);
}

struct CsiphyRegEnt {
  uint16_t off;
  uint8_t  val;
  uint8_t  type; // 0=default, 1=settle_lo, 2=skip(DNP)
};

// Exact lane_regs_sc8280xp[] from Linux camss-csiphy-3ph-1-0.c (GEN2 1.1 2PH)
static constexpr CsiphyRegEnt kCsiphyRegsSc8280xp[] = {
    // Lane 0 (0x000)
    {0x0004U, 0x0CU, 0U}, {0x002CU, 0x01U, 0U}, {0x0034U, 0x0FU, 0U}, {0x001CU, 0x0AU, 0U},
    {0x0014U, 0x60U, 0U}, {0x0028U, 0x00U, 2U}, {0x003CU, 0xB8U, 0U}, {0x0000U, 0x90U, 0U},
    {0x0008U, 0x0EU, 1U}, {0x000CU, 0x00U, 2U}, {0x0010U, 0x52U, 0U}, {0x0038U, 0xFEU, 0U},
    {0x0060U, 0x00U, 0U}, {0x0064U, 0x7FU, 0U},
    // Clock Lane (0x700)
    {0x0704U, 0x0CU, 0U}, {0x072CU, 0x01U, 0U}, {0x0734U, 0x0FU, 0U}, {0x071CU, 0x0AU, 0U},
    {0x0714U, 0x60U, 0U}, {0x0728U, 0x04U, 0U}, {0x073CU, 0xB8U, 0U}, {0x0700U, 0x80U, 0U},
    {0x0708U, 0x0EU, 1U}, {0x070CU, 0xA5U, 0U}, {0x0710U, 0x52U, 0U}, {0x0738U, 0x1FU, 0U},
    {0x0760U, 0x00U, 0U}, {0x0764U, 0x7FU, 0U},
    // Lane 1 (0x200)
    {0x0204U, 0x0CU, 0U}, {0x022CU, 0x01U, 0U}, {0x0234U, 0x0FU, 0U}, {0x021CU, 0x0AU, 0U},
    {0x0214U, 0x60U, 0U}, {0x0228U, 0x00U, 2U}, {0x023CU, 0xB8U, 0U}, {0x0200U, 0x90U, 0U},
    {0x0208U, 0x0EU, 1U}, {0x020CU, 0x00U, 2U}, {0x0210U, 0x52U, 0U}, {0x0238U, 0xFEU, 0U},
    {0x0260U, 0x00U, 0U}, {0x0264U, 0x7FU, 0U},
    // Lane 2 (0x400)
    {0x0404U, 0x0CU, 0U}, {0x042CU, 0x01U, 0U}, {0x0434U, 0x0FU, 0U}, {0x041CU, 0x0AU, 0U},
    {0x0414U, 0x60U, 0U}, {0x0428U, 0x00U, 2U}, {0x043CU, 0xB8U, 0U}, {0x0400U, 0x90U, 0U},
    {0x0408U, 0x0EU, 1U}, {0x040CU, 0x00U, 2U}, {0x0410U, 0x52U, 0U}, {0x0438U, 0xFEU, 0U},
    {0x0460U, 0x00U, 0U}, {0x0464U, 0x7FU, 0U},
    // Lane 3 (0x600)
    {0x0604U, 0x0CU, 0U}, {0x062CU, 0x01U, 0U}, {0x0634U, 0x0FU, 0U}, {0x061CU, 0x0AU, 0U},
    {0x0614U, 0x60U, 0U}, {0x0628U, 0x00U, 2U}, {0x063CU, 0xB8U, 0U}, {0x0600U, 0x90U, 0U},
    {0x0608U, 0x0EU, 1U}, {0x060CU, 0x00U, 2U}, {0x0610U, 0x52U, 0U}, {0x0638U, 0xFEU, 0U},
    {0x0660U, 0x00U, 0U}, {0x0664U, 0x7FU, 0U},
};

void csiphyOn(volatile uint32_t *p, uint8_t settleCnt) {
  wr32(p, 0x800U, 1U);
  IOSleep(6);
  wr32(p, 0x800U, 0U);
  wr32(p, 0x814U, 0xD5U); // clk lane (bit 7) + DL0..3 (bits 0, 2, 4, 6)
  wr32(p, 0x818U, 0x01U); // COMMON_PWRDN_B
  wr32(p, 0x81CU, 0x02U);
  wr32(p, 0x800U, 0x00U);
  for (size_t i = 0; i < sizeof(kCsiphyRegsSc8280xp) / sizeof(kCsiphyRegsSc8280xp[0]); ++i) {
    const auto &r = kCsiphyRegsSc8280xp[i];
    if (r.type == 2U) continue;
    wr32(p, r.off, (r.type == 1U) ? settleCnt : r.val);
  }
  for (unsigned n = 11U; n < 22U; ++n) {
    wr32(p, 0x800U + 4U * n, 0U);
  }
}

void csiphyOff(volatile uint32_t *p) {
  wr32(p, 0x814U, 0U);
  wr32(p, 0x818U, 0U);
}

bool csidLiteOn(volatile uint32_t *d, uint32_t phySel, CamCapState &st) {
  wr32(d, 0x078U, 1U);
  wr32(d, 0x080U, 1U);
  wr32(d, 0x074U, 1U);
  wr32(d, 0x080U, 1U);
  wr32(d, 0x010U, 0x1EU);
  bool done = false;
  for (unsigned i = 0; i < 1000U && !done; ++i) {
    done = (rd32(d, 0x070U) & 1U) != 0U;
    if (!done) IODelay(10);
  }
  wr32(d, 0x078U, 1U);
  wr32(d, 0x080U, 1U);
  if (!done) return capFailAt(st, 3, rd32(d, 0x070U));

  // RDI0 (lite offset 0x200..): payload-only, RAW10 DT=0x2b, VC=0, format measure + timestamp + byte cntr
  wr32(d, 0x024U, 0x0FFFFFFFU);
  wr32(d, 0x034U, 0x00007FFFU);
  const uint32_t rdiCfg0 = (1U << 0) | (1U << 1) | (1U << 2) | (0xFU << 12) | (0x2BU << 16);
  wr32(d, 0x200U, rdiCfg0);
  wr32(d, 0x204U, 2U);
  wr32(d, 0x210U, 1U); wr32(d, 0x20CU, 0U);
  wr32(d, 0x218U, 1U); wr32(d, 0x214U, 0U);
  wr32(d, 0x228U, 1U); wr32(d, 0x224U, 0U);
  wr32(d, 0x230U, 1U); wr32(d, 0x22CU, 0U);
  wr32(d, 0x208U, 0U);
  wr32(d, 0x200U, rdiCfg0 | (1U << 31));

  // RX CFG0: 4 lanes (3), DL0..3 = 0,1,2,3 (0x3210), PHY = phySel (0=CSIPHY0, 3=CSIPHY3)
  wr32(d, 0x100U, 3U | (0x3210U << 4) | ((phySel & 7U) << 20));
  wr32(d, 0x104U, 1U | (1U << 6));
  wr32(d, 0x108U, 1U | (1U << 1) | (0x2BU << 4));
  wr32(d, 0x208U, 1U); // resume RDI0 at frame boundary

  wr32(d, 0x028U, 0x0FFFFFFFU);
  wr32(d, 0x038U, 0x00007FFFU);
  wr32(d, 0x078U, 1U);
  wr32(d, 0x080U, 1U);
  return true;
}

void csidLiteOff(volatile uint32_t *d) {
  wr32(d, 0x208U, 0U);
  wr32(d, 0x200U, 0U);
  wr32(d, 0x108U, 0U);
  wr32(d, 0x100U, 0U);
  wr32(d, 0x024U, 0U);
  wr32(d, 0x034U, 0U);
}

bool vfeLiteOnAndArm(volatile uint32_t *f, uint32_t pa, uint32_t frameBytes, CamCapState &st) {
  wr32(f, 0x05CU, (1U << 31));
  wr32(f, 0x018U, 0x00003FBFU);
  bool done = false;
  for (unsigned i = 0; i < 1000U && !done; ++i) {
    done = (rd32(f, 0x06CU) & (1U << 31)) != 0U;
    if (!done) IODelay(10);
  }
  const uint32_t ack0 = rd32(f, 0x06CU);
  wr32(f, 0x064U, ack0);
  wr32(f, 0x068U, rd32(f, 0x070U));
  wr32(f, 0x058U, 1U);
  if (!done) return capFailAt(st, 3, ack0);

  wr32(f, 0x05CU, ~0U);
  wr32(f, 0x060U, ~0U);
  wr32(f, 0x2044U, ~0U);
  wr32(f, 0x2048U, ~0U);
  wr32(f, 0x204CU, ~0U);

  // WM0 (vfe-170 bus write master 0 @ 0x2200)
  wr32(f, 0x226CU, (1U << 1) | (1U << 7));
  wr32(f, 0x2080U, 0U);
  wr32(f, 0x200CU, 0xFFFFFU);
  wr32(f, 0x211CU, 0U);
  wr32(f, 0x2084U, 0xFFFFFFU);
  wr32(f, 0x225CU, 0x0FU);
  wr32(f, 0x221CU, 0xFF01U);
  wr32(f, 0x2220U, 0U);
  wr32(f, 0x2224U, 0U);
  wr32(f, 0x2228U, 0xFF01U);
  wr32(f, 0x2214U, pa);
  wr32(f, 0x2258U, frameBytes);
  wr32(f, 0x2208U, 1U | (1U << 1)); // WM_CFG: EN | MODE_MIPI_RAW
  wr32(f, 0x04ACU, (1U << 1));     // REG_UPDATE_RDI(0)
  return true;
}

void vfeLiteRearm(volatile uint32_t *f, uint32_t pa, uint32_t frameBytes) {
  wr32(f, 0x2214U, pa);
  wr32(f, 0x2258U, frameBytes);
  wr32(f, 0x04ACU, (1U << 1));
}

void vfeLiteOff(volatile uint32_t *f) {
  wr32(f, 0x2208U, 0U);
  wr32(f, 0x2044U, 0U);
  wr32(f, 0x2048U, 0U);
  wr32(f, 0x204CU, 0U);
  wr32(f, 0x05CU, 0U);
  wr32(f, 0x060U, 0U);
}

void measureFrame(const uint8_t *b, uint32_t w, uint32_t h, uint32_t lineBytes,
                  uint32_t stride, CamCapState &st) {
  uint64_t written = 0, sum = 0, n = 0;
  uint32_t lo = 255U, hi = 0U;
  for (uint32_t y = 0; y < h; ++y) {
    const uint32_t rowOff = y * stride;
    for (uint32_t i = (y * 7U) % 64U; i < lineBytes; i += 64U) {
      if (b[rowOff + i] != 0xA5U) ++written;
    }
  }
  for (uint32_t y = 0; y < h; y += 7U) {
    const uint32_t rowOff = y * stride;
    for (uint32_t x = 0; x < w; x += 9U) {
      const uint32_t v = b[rowOff + (x / 4U) * 5U + (x % 4U)];
      sum += v;
      ++n;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
  }
  uint64_t siteSum[4] = {};
  uint64_t siteCnt = 0;
  for (uint32_t y = 0; y + 1U < h; y += 16U) {
    const uint32_t r0 = y * stride;
    const uint32_t r1 = (y + 1U) * stride;
    for (uint32_t x = 0; x + 1U < w; x += 16U) {
      const uint32_t xe = x & ~1U;
      const uint32_t off0 = (xe / 4U) * 5U + (xe % 4U);
      const uint32_t off1 = ((xe + 1U) / 4U) * 5U + ((xe + 1U) % 4U);
      siteSum[0] += b[r0 + off0];
      siteSum[1] += b[r0 + off1];
      siteSum[2] += b[r1 + off0];
      siteSum[3] += b[r1 + off1];
      ++siteCnt;
    }
  }
  if (siteCnt > 0U) {
    const uint32_t s00 = static_cast<uint32_t>(siteSum[0] / siteCnt) & 0xFFU;
    const uint32_t s01 = static_cast<uint32_t>(siteSum[1] / siteCnt) & 0xFFU;
    const uint32_t s10 = static_cast<uint32_t>(siteSum[2] / siteCnt) & 0xFFU;
    const uint32_t s11 = static_cast<uint32_t>(siteSum[3] / siteCnt) & 0xFFU;
    st.detail = s00 | (s01 << 8) | (s10 << 16) | (s11 << 24);
  }
  st.wrKb = static_cast<uint32_t>((written * 64ULL) / 1024ULL);
  st.mean = n ? static_cast<uint32_t>(sum / n) : 0U;
  st.lo = lo;
  st.hi = hi;
}

inline uint32_t raw10Msb(const uint8_t *b, uint32_t stride, uint32_t x, uint32_t y) {
  return b[y * stride + (x / 4U) * 5U + (x % 4U)];
}

void debayerPreview(const uint8_t *b, uint32_t w, uint32_t h, uint32_t stride,
                    bool isGrbg, bool rotate180, uint32_t *dstRgb, volatile int32_t *readyFlag) {
  // Gray-world per-channel means: HI846 GBRG ((1,0)=B, (0,1)=R) vs OV13B10 GRBG ((1,0)=R, (0,1)=B)
  uint64_t sumR = 0, sumG = 0, sumB = 0, cnt = 0;
  constexpr uint32_t kBlk = 16U;
  for (uint32_t y = 0; y + 1U < h; y += 16U) {
    for (uint32_t x = 0; x + 1U < w; x += 16U) {
      const uint32_t xe = x & ~1U, ye = y & ~1U;
      const uint32_t g0 = raw10Msb(b, stride, xe, ye);
      const uint32_t p10 = raw10Msb(b, stride, xe + 1U, ye);
      const uint32_t p01 = raw10Msb(b, stride, xe, ye + 1U);
      const uint32_t g1 = raw10Msb(b, stride, xe + 1U, ye + 1U);
      const uint32_t r0 = isGrbg ? p10 : p01;
      const uint32_t b0 = isGrbg ? p01 : p10;
      sumG += ((g0 > kBlk ? g0 - kBlk : 0U) + (g1 > kBlk ? g1 - kBlk : 0U)) / 2U;
      sumB += (b0 > kBlk ? b0 - kBlk : 0U);
      sumR += (r0 > kBlk ? r0 - kBlk : 0U);
      ++cnt;
    }
  }
  uint32_t gainR = 256U, gainB = 256U; // 8.8 fixed-point relative to G
  if (cnt > 0U && sumG > 0U && sumR > 0U && sumB > 0U) {
    gainR = static_cast<uint32_t>((sumG * 256ULL) / sumR);
    gainB = static_cast<uint32_t>((sumG * 256ULL) / sumB);
    if (gainR < 128U) gainR = 128U; else if (gainR > 768U) gainR = 768U;
    if (gainB < 128U) gainB = 128U; else if (gainB > 768U) gainB = 768U;
  }

  for (uint32_t py = 0; py < kPrevH; ++py) {
    const uint32_t srcPy = rotate180 ? (kPrevH - 1U - py) : py;
    const uint32_t ye = ((srcPy * h) / kPrevH) & ~1U;
    const uint32_t sy = (ye + 1U < h) ? ye : (h - 2U);
    for (uint32_t px = 0; px < kPrevW; ++px) {
      const uint32_t srcPx = rotate180 ? (kPrevW - 1U - px) : px;
      const uint32_t xe = ((srcPx * w) / kPrevW) & ~1U;
      const uint32_t sx = (xe + 1U < w) ? xe : (w - 2U);
      const uint32_t g0 = raw10Msb(b, stride, sx, sy);
      const uint32_t p10 = raw10Msb(b, stride, sx + 1U, sy);
      const uint32_t p01 = raw10Msb(b, stride, sx, sy + 1U);
      const uint32_t g1 = raw10Msb(b, stride, sx + 1U, sy + 1U);
      const uint32_t rp = isGrbg ? p10 : p01;
      const uint32_t bp = isGrbg ? p01 : p10;

      uint32_t g = ((g0 > kBlk ? g0 - kBlk : 0U) + (g1 > kBlk ? g1 - kBlk : 0U)) / 2U;
      uint32_t r = ((rp > kBlk ? rp - kBlk : 0U) * gainR) >> 8;
      uint32_t bl = ((bp > kBlk ? bp - kBlk : 0U) * gainB) >> 8;

      // Boost normalized signal (~1.15x since black pedestal=16 out of 255) before gamma LUT
      r = (r * 280U) / 239U;
      g = (g * 280U) / 239U;
      bl = (bl * 280U) / 239U;
      if (r > 255U) r = 255U;
      if (g > 255U) g = 255U;
      if (bl > 255U) bl = 255U;

      const uint32_t ro = kGamma22Lut[r];
      const uint32_t go = kGamma22Lut[g];
      const uint32_t bo = kGamma22Lut[bl];
      dstRgb[py * kPrevW + px] = 0xFF000000U | (ro << 16) | (go << 8) | bo;
    }
  }
  __atomic_store_n(readyFlag, 1, __ATOMIC_RELEASE);
}

int mapCamssSmmu() {
  static constexpr uint16_t kSids[16] = {
      0x2000U, 0x2020U, 0x2040U, 0x2060U, 0x2080U, 0x20A0U, 0x20C0U, 0x20E0U,
      0x2400U, 0x2420U, 0x2440U, 0x2460U, 0x2480U, 0x24A0U, 0x24C0U, 0x24E0U,
  };
  int rc = gaokun_smmu_map_sid_masked(0x2000U, 0x04E0U);
  if (rc >= 0) return rc;
  // Fallback if EL2 HV rejects masked SMRs: map all 16 exact SIDs
  int okCnt = 0;
  int lastErr = rc;
  for (uint16_t sid : kSids) {
    int r = gaokun_smmu_map_sid(sid);
    if (r >= 0) ++okCnt;
    else lastErr = r;
  }
  return (okCnt == 16) ? 10 : lastErr;
}

uint8_t *allocAndMapCamDma(uint32_t bufSize, IOBufferMemoryDescriptor *&dmaDesc, CamCapState &st) {
  dmaDesc = IOBufferMemoryDescriptor::withOptions(
      static_cast<IOOptionBits>(kIODirectionInOut), bufSize, 4096U);
  if (!dmaDesc || dmaDesc->prepare() != kIOReturnSuccess) {
    OSSafeReleaseNULL(dmaDesc);
    capFailAt(st, 2, 1U);
    return nullptr;
  }
  const uint32_t pages = bufSize / 4096U;
  for (uint32_t i = 0; i < pages; ++i) {
    IOByteCount segLen = 0;
    const addr64_t segPa = dmaDesc->getPhysicalSegment(static_cast<IOByteCount>(i) * 4096U, &segLen, 0);
    if (segPa == 0ULL || (segPa & 0xFFFULL) != 0ULL || segLen < 4096U) {
      capFailAt(st, 2, 0x20000U | i);
      return nullptr;
    }
    g_camPagePas[i] = segPa;
  }
  uint8_t *buf = static_cast<uint8_t *>(dmaDesc->getBytesNoCopy());
  memset(buf, 0xA5, bufSize);
  gaokun_qcom_bus_clean_poc(buf, bufSize);

  st.smmuRc = mapCamssSmmu();
  if (st.smmuRc < 0) {
    capFailAt(st, 2, static_cast<uint32_t>(st.smmuRc));
    return nullptr;
  }
  for (uint32_t offPages = 0; offPages < pages; offPages += 512U) {
    const uint32_t chunk = (pages - offPages > 512U) ? 512U : (pages - offPages);
    const int mapRc = gaokun_smmu_map_iova32_pages(
        kCamIova32 + offPages * 4096U, g_camPagePas + offPages, chunk);
    if (mapRc != 0) {
      capFailAt(st, 2, 0x30000U | (static_cast<uint32_t>(mapRc) & 0xFFFFU));
      return nullptr;
    }
  }
  return buf;
}

bool pollVfeFrame(volatile uint32_t *vfe, CamCapState &st) {
  for (unsigned t = 0; t < 80U; ++t) {
    IOSleep(5);
    const uint32_t b0 = rd32(vfe, 0x205CU);
    const uint32_t b1 = rd32(vfe, 0x2060U);
    const uint32_t top0 = rd32(vfe, 0x06CU);
    st.vfeBus0 |= b0;
    st.vfeBus1 |= b1;
    st.vfeTop0 |= top0;
    if (b0 || b1) {
      wr32(vfe, 0x2050U, b0);
      wr32(vfe, 0x2054U, b1);
      wr32(vfe, 0x2068U, 1U);
    }
    if (top0) {
      wr32(vfe, 0x064U, top0);
      wr32(vfe, 0x058U, 1U);
    }
    if ((b1 & 1U) || (b0 & (1U << 5))) {
      return true;
    }
  }
  return false;
}

void readCaptureDiagnostics(volatile uint32_t *csid, volatile uint32_t *phy,
                            volatile uint32_t *vfe, CamCapState &st) {
  st.pkts     = rd32(csid, 0x160U);
  st.ecc      = rd32(csid, 0x164U);
  st.crc      = rd32(csid, 0x168U);
  st.longHdr  = rd32(csid, 0x130U);
  st.phyStat0 = rd32(phy, 0x8B0U);
  st.vfeViol  = rd32(vfe, 0x07CU);
  gaokun_smmu_read_faults(&st.smmuGfsr, &st.smmuCbFsr);
}

void captureFrontC4() {
  Window phyW, csidW, vfeW;
  IOBufferMemoryDescriptor *dmaDesc = nullptr;
  bool powered = false;
  bool hwOn = false;

  // C4.1: CSIPHY3 rails + PLL0 + PLL2 + MCLK3 24MHz + CAMSS clocks
  capSetStage(g_c4, 1);
  if (vrmSet("ldob6", 880U, true) != 0 || vrmSet("ldob3", 1200U, true) != 0) {
    capFailAt(g_c4, 1, 0xB6B3U);
    return;
  }
  if (!camccPll0On(g_c4) || !camccPll2On(g_c4) || !setMclk3_24MHz(g_c4)) {
    camccPllsOff(&g_c4);
    return;
  }
  if (!rootSet(g_camccW.va, kCamccCamnocAxiSrc, 3U, 1U, 1, &g_c4) ||
      !rootSet(g_camccW.va, kCamccCphyRxClkSrc, 3U, 1U, 1, &g_c4) ||
      !rootSet(g_camccW.va, kCamccCsi3PhyTimerSrc, 2U, 3U, 1, &g_c4) ||
      !rootSet(g_camccW.va, kCamccIfeLite0ClkSrc, 3U, 1U, 1, &g_c4) ||
      !rootSet(g_camccW.va, kCamccIfeLite0CsidSrc, 3U, 1U, 1, &g_c4)) {
    camccPllsOff(&g_c4);
    return;
  }
  if (!branchOnCap(g_c4, g_camccW.va, kCamccCsiphy3Clk, 1) ||
      !branchOnCap(g_c4, g_camccW.va, kCamccCsi3PhyTimerClk, 1) ||
      !branchOnCap(g_c4, g_camccW.va, kCamccIfeLite0Clk, 1) ||
      !branchOnCap(g_c4, g_camccW.va, kCamccIfeLite0CsidClk, 1) ||
      !branchOnCap(g_c4, g_camccW.va, kCamccIfeLite0CphyRxClk, 1) ||
      !branchOnCap(g_c4, g_camccW.va, kCamccCci2Clk, 1)) {
    camccPllsOff(&g_c4);
    return;
  }

  // C4.2: Non-contiguous 3 MiB DMA buffer -> contiguous 32-bit SMMU IOVA 0x20000000
  capSetStage(g_c4, 2);
  uint8_t *buf = allocAndMapCamDma(kDmaBufSize, dmaDesc, g_c4);
  if (!buf) goto cleanup;

  // C4.3: Map and configure CSIPHY3, CSID_LITE0, VFE_LITE0
  capSetStage(g_c4, 3);
  if (!mapWindow(phyW, kCsiphy3Base, kCsiphySize) ||
      !mapWindow(csidW, kCsidLite0Base, kCsidLiteSize) ||
      !mapWindow(vfeW, kVfeLite0Base, kVfeLiteSize)) {
    capFailAt(g_c4, 3, 0U);
    goto cleanup;
  }
  csiphyOn(phyW.va, 0x16U);
  if (!csidLiteOn(csidW.va, 3U, g_c4) || !vfeLiteOnAndArm(vfeW.va, kCamIova32, kFrameBytes, g_c4)) {
    hwOn = true;
    goto cleanup;
  }
  hwOn = true;

  // C4.4: Power HI846 at 24 MHz MCLK3, init 1632x1224 4-lane, stream ON, AE + debayer
  {
    capSetStage(g_c4, 4);
    if (!cciInit(g_cci2W.va, 1U, 4, &g_c4) || !frontPowerUp()) {
      capFailAt(g_c4, 4, 1U);
      goto cleanup;
    }
    powered = true;

    uint16_t failReg = 0;
    int rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Init4Lane,
                               sizeof(kHi846Init4Lane) / sizeof(kHi846Init4Lane[0]), &failReg);
    if (rc == 0) {
      rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Mode1632x1224Cfg,
                             sizeof(kHi846Mode1632x1224Cfg) / sizeof(kHi846Mode1632x1224Cfg[0]), &failReg);
    }
    if (rc == 0) {
      rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Mode1632x1224Mipi4,
                             sizeof(kHi846Mode1632x1224Mipi4) / sizeof(kHi846Mode1632x1224Mipi4[0]), &failReg);
    }
    if (rc != 0) {
      capFailAt(g_c4, 4, (static_cast<uint32_t>(failReg) << 16) | (static_cast<uint32_t>(rc) & 0xFFFFU));
      goto cleanup;
    }

    uint32_t expLines = 1200U;
    uint32_t againCode = 48U;
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0006U, 2526U); // FLL
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0008U, 3800U); // LLP
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0074U, static_cast<uint16_t>(expLines));
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0077U, static_cast<uint8_t>(againCode));
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0078U, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007AU, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007CU, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007EU, 0x0200U);

    rc = cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0A00U, 0x01U); // stream ON
    if (rc != 0) {
      capFailAt(g_c4, 4, static_cast<uint32_t>(rc));
      goto cleanup;
    }

    capSetStage(g_c4, 5);
    bool gotFrame = false;
    for (unsigned fr = 0; fr < 6U; ++fr) {
      const bool done = pollVfeFrame(vfeW.va, g_c4);
      gaokun_qcom_bus_clean_poc(buf, kFrameBytes);
      measureFrame(buf, kCapW, kCapH, kLineBytes, kStride, g_c4);
      g_c4.exp = expLines;
      g_c4.gain = againCode;
      if (done || g_c4.wrKb > 0U) {
        gotFrame = true;
        g_c4.frames = fr + 1U;
      }
      if (!done) break;

      const uint32_t target = 64U;
      const uint32_t black = 16U;
      if (fr >= 1U && g_c4.mean >= target - 12U && g_c4.mean <= target + 12U) {
        break;
      }

      // Simple proportional AE on HI846 (exposure first, then analog gain)
      const uint32_t cur = (g_c4.mean > black + 1U) ? (g_c4.mean - black) : 2U;
      const uint32_t want = target - black;
      uint32_t scaleQ8 = (want * 256U) / cur;
      if (scaleQ8 < 64U) scaleQ8 = 64U;
      if (scaleQ8 > 1024U) scaleQ8 = 1024U;

      const uint32_t total = (expLines * (16U + againCode / 8U) * scaleQ8) >> 8;
      if (total <= 2520U * 16U) {
        expLines = total / 16U;
        if (expLines < 6U) expLines = 6U;
        if (expLines > 2520U) expLines = 2520U;
        againCode = 0U;
      } else {
        expLines = 2520U;
        uint32_t mult16 = total / 2520U;
        uint32_t g8 = (mult16 > 16U) ? (mult16 - 16U) : 0U;
        againCode = g8 * 8U;
        if (againCode > 240U) againCode = 240U;
      }
      (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0074U, static_cast<uint16_t>(expLines));
      (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0077U, static_cast<uint8_t>(againCode));

      if (fr + 1U < 6U) {
        vfeLiteRearm(vfeW.va, kCamIova32, kFrameBytes);
      }
    }

    readCaptureDiagnostics(csidW.va, phyW.va, vfeW.va, g_c4);
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0A00U, 0x00U); // stream OFF
    IOSleep(20);

    if (gotFrame) {
      debayerPreview(buf, kCapW, kCapH, kStride, false, false, g_camPreview, &g_camPreviewReady);
      capSetStage(g_c4, 8);
    } else {
      capFailAt(g_c4, 5, g_c4.pkts);
    }
  }

cleanup:
  if (powered) {
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0A00U, 0x00U);
    frontPowerDown();
  }
  if (hwOn) {
    if (vfeW.va) vfeLiteOff(vfeW.va);
    if (csidW.va) csidLiteOff(csidW.va);
    if (phyW.va) csiphyOff(phyW.va);
  }
  unmapWindow(vfeW);
  unmapWindow(csidW);
  unmapWindow(phyW);
  if (dmaDesc) {
    dmaDesc->complete();
    OSSafeReleaseNULL(dmaDesc);
  }

  branchOff(g_camccW.va, kCamccCsiphy3Clk);
  branchOff(g_camccW.va, kCamccCsi3PhyTimerClk);
  branchOff(g_camccW.va, kCamccIfeLite0Clk);
  branchOff(g_camccW.va, kCamccIfeLite0CsidClk);
  branchOff(g_camccW.va, kCamccIfeLite0CphyRxClk);
  camccPllsOff(&g_c4);

  printf("GaokunCam-C4: st=%d d=0x%x pll=%08x/%08x pkts=%u/%u/%u hdr=%x phy=%x vfe=%x/%x/%x/%x sm=%d(g=%x,c=%x) fr=%u w=%uK m=%u(%u..%u) e=%u/%u prev=%d\n",
         g_c4.stage, g_c4.detail, g_c4.pll0Mode, g_c4.pll2Mode,
         g_c4.pkts, g_c4.ecc, g_c4.crc, g_c4.longHdr, g_c4.phyStat0,
         g_c4.vfeBus0, g_c4.vfeBus1, g_c4.vfeTop0, g_c4.vfeViol,
         g_c4.smmuRc, g_c4.smmuGfsr, g_c4.smmuCbFsr,
         g_c4.frames, g_c4.wrKb, g_c4.mean, g_c4.lo, g_c4.hi,
         g_c4.exp, g_c4.gain, __atomic_load_n(&g_camPreviewReady, __ATOMIC_ACQUIRE));
}

void captureRearC4() {
  Window phyW, csidW, vfeW;
  IOBufferMemoryDescriptor *dmaDesc = nullptr;
  bool powered = false;
  bool hwOn = false;

  // R4.1: CSIPHY0 rails + PLL0 + MCLK4 19.2MHz XO + CAMSS clocks (no PLL2 needed)
  capSetStage(g_r4, 1);
  if (vrmSet("ldod6", 880U, true) != 0 || vrmSet("ldod4", 1200U, true) != 0) {
    capFailAt(g_r4, 1, 0xD6D4U);
    return;
  }
  if (!camccPll0On(g_r4) || !rootXo(g_camccW.va, kCamccMclk4CmdSrc, 1, &g_r4)) {
    camccPllsOff(&g_r4);
    return;
  }
  if (!rootSet(g_camccW.va, kCamccCamnocAxiSrc, 3U, 1U, 1, &g_r4) ||
      !rootSet(g_camccW.va, kCamccCphyRxClkSrc, 3U, 1U, 1, &g_r4) ||
      !rootSet(g_camccW.va, kCamccCsi0PhyTimerSrc, 2U, 3U, 1, &g_r4) ||
      !rootSet(g_camccW.va, kCamccIfeLite0ClkSrc, 3U, 1U, 1, &g_r4) ||
      !rootSet(g_camccW.va, kCamccIfeLite0CsidSrc, 3U, 1U, 1, &g_r4)) {
    camccPllsOff(&g_r4);
    return;
  }
  if (!branchOnCap(g_r4, g_camccW.va, kCamccCsiphy0Clk, 1) ||
      !branchOnCap(g_r4, g_camccW.va, kCamccCsi0PhyTimerClk, 1) ||
      !branchOnCap(g_r4, g_camccW.va, kCamccIfeLite0Clk, 1) ||
      !branchOnCap(g_r4, g_camccW.va, kCamccIfeLite0CsidClk, 1) ||
      !branchOnCap(g_r4, g_camccW.va, kCamccIfeLite0CphyRxClk, 1) ||
      !branchOnCap(g_r4, g_camccW.va, kCamccCci1Clk, 1)) {
    camccPllsOff(&g_r4);
    return;
  }

  // R4.2: Non-contiguous 4 MiB DMA buffer -> contiguous 32-bit SMMU IOVA 0x20000000
  capSetStage(g_r4, 2);
  uint8_t *buf = allocAndMapCamDma(kRearDmaBufSize, dmaDesc, g_r4);
  if (!buf) goto cleanup;

  // R4.3: Map and configure CSIPHY0 (settle=0x15 for 560 MHz @ 300 MHz timer), CSID_LITE0 (PHY=0), VFE_LITE0
  capSetStage(g_r4, 3);
  if (!mapWindow(phyW, kCsiphy0Base, kCsiphySize) ||
      !mapWindow(csidW, kCsidLite0Base, kCsidLiteSize) ||
      !mapWindow(vfeW, kVfeLite0Base, kVfeLiteSize)) {
    capFailAt(g_r4, 3, 0U);
    goto cleanup;
  }
  csiphyOn(phyW.va, 0x15U);
  if (!csidLiteOn(csidW.va, 0U, g_r4) || !vfeLiteOnAndArm(vfeW.va, kCamIova32, kRearFrameBytes, g_r4)) {
    hwOn = true;
    goto cleanup;
  }
  hwOn = true;

  // R4.4: Power OV13B10 at 19.2 MHz MCLK4, init 2104x1560 4-lane, stream ON, AE + 180-deg GRBG debayer
  {
    capSetStage(g_r4, 4);
    if (!cciInit(g_cci1W.va, 0U, 4, &g_r4) || !rearPowerUp(4, &g_r4)) {
      goto cleanup;
    }
    powered = true;

    (void)cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0103U, 0x01U); // SW reset
    IOSleep(5);

    uint16_t failReg = 0;
    int rc = cciWriteRegList8(g_cci1W.va, 0U, 0x36U, kOv13b10Mipi1120Mbps,
                              sizeof(kOv13b10Mipi1120Mbps) / sizeof(kOv13b10Mipi1120Mbps[0]), &failReg);
    if (rc == 0) {
      rc = cciWriteRegList8(g_cci1W.va, 0U, 0x36U, kOv13b10Mode2104x1560,
                            sizeof(kOv13b10Mode2104x1560) / sizeof(kOv13b10Mode2104x1560[0]), &failReg);
    }
    if (rc != 0) {
      capFailAt(g_r4, 4, (static_cast<uint32_t>(failReg) << 16) | (static_cast<uint32_t>(rc) & 0xFFFFU));
      goto cleanup;
    }

    constexpr uint32_t kVts30Fps = 0x0C7CU; // 3196 lines -> max exposure 3188 lines
    constexpr uint32_t kMaxExp = kVts30Fps - 8U;
    uint32_t expLines = 1500U;
    uint32_t againVal = 0x180U; // 3x (0x80 = 1x, range 0x80..0x7c0)
    (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x380EU, static_cast<uint16_t>(kVts30Fps));
    (void)cciWriteReg24(g_cci1W.va, 0U, 0x36U, 0x3500U, expLines);
    (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x3508U, static_cast<uint16_t>(againVal << 1));

    rc = cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0100U, 0x01U); // stream ON
    if (rc != 0) {
      capFailAt(g_r4, 4, static_cast<uint32_t>(rc));
      goto cleanup;
    }

    capSetStage(g_r4, 5);
    bool gotFrame = false;
    for (unsigned fr = 0; fr < 6U; ++fr) {
      const bool done = pollVfeFrame(vfeW.va, g_r4);
      gaokun_qcom_bus_clean_poc(buf, kRearFrameBytes);
      measureFrame(buf, kRearW, kRearH, kRearLineBytes, kRearStride, g_r4);
      g_r4.exp = expLines;
      g_r4.gain = againVal;
      if (done || g_r4.wrKb > 0U) {
        gotFrame = true;
        g_r4.frames = fr + 1U;
      }
      if (!done) break;

      const uint32_t target = 64U;
      const uint32_t black = 16U;
      if (fr >= 1U && g_r4.mean >= target - 12U && g_r4.mean <= target + 12U) {
        break;
      }

      // Proportional AE on OV13B10 (exposure up to VTS-8 first, then analog gain 0x80..0x7c0)
      const uint32_t cur = (g_r4.mean > black + 1U) ? (g_r4.mean - black) : 2U;
      const uint32_t want = target - black;
      uint32_t scaleQ8 = (want * 256U) / cur;
      if (scaleQ8 < 64U) scaleQ8 = 64U;
      if (scaleQ8 > 1024U) scaleQ8 = 1024U;

      const uint64_t total = (static_cast<uint64_t>(expLines) * againVal * scaleQ8) >> 8;
      if (total <= static_cast<uint64_t>(kMaxExp) * 0x80ULL) {
        expLines = static_cast<uint32_t>(total / 0x80ULL);
        if (expLines < 4U) expLines = 4U;
        if (expLines > kMaxExp) expLines = kMaxExp;
        againVal = 0x80U;
      } else {
        expLines = kMaxExp;
        againVal = static_cast<uint32_t>(total / kMaxExp);
        if (againVal < 0x80U) againVal = 0x80U;
        if (againVal > 0x7C0U) againVal = 0x7C0U;
      }
      (void)cciWriteReg24(g_cci1W.va, 0U, 0x36U, 0x3500U, expLines);
      (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x3508U, static_cast<uint16_t>(againVal << 1));

      if (fr + 1U < 6U) {
        vfeLiteRearm(vfeW.va, kCamIova32, kRearFrameBytes);
      }
    }

    readCaptureDiagnostics(csidW.va, phyW.va, vfeW.va, g_r4);
    (void)cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0100U, 0x00U); // stream OFF
    IOSleep(20);

    if (gotFrame) {
      debayerPreview(buf, kRearW, kRearH, kRearStride, true, true, g_rearPreview, &g_rearPreviewReady);
      capSetStage(g_r4, 8);
    } else {
      capFailAt(g_r4, 5, g_r4.pkts);
    }
  }

cleanup:
  if (powered) {
    (void)cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0100U, 0x00U);
    rearPowerDown();
  } else {
    rearPowerDown();
  }
  if (hwOn) {
    if (vfeW.va) vfeLiteOff(vfeW.va);
    if (csidW.va) csidLiteOff(csidW.va);
    if (phyW.va) csiphyOff(phyW.va);
  }
  unmapWindow(vfeW);
  unmapWindow(csidW);
  unmapWindow(phyW);
  if (dmaDesc) {
    dmaDesc->complete();
    OSSafeReleaseNULL(dmaDesc);
  }

  branchOff(g_camccW.va, kCamccCsiphy0Clk);
  branchOff(g_camccW.va, kCamccCsi0PhyTimerClk);
  branchOff(g_camccW.va, kCamccIfeLite0Clk);
  branchOff(g_camccW.va, kCamccIfeLite0CsidClk);
  branchOff(g_camccW.va, kCamccIfeLite0CphyRxClk);
  camccPllsOff(&g_r4);

  printf("GaokunCam-R4: st=%d d=0x%x pll=%08x/%08x pkts=%u/%u/%u hdr=%x phy=%x vfe=%x/%x/%x/%x sm=%d(g=%x,c=%x) fr=%u w=%uK m=%u(%u..%u) e=%u/%u prev=%d\n",
         g_r4.stage, g_r4.detail, g_r4.pll0Mode, g_r4.pll2Mode,
         g_r4.pkts, g_r4.ecc, g_r4.crc, g_r4.longHdr, g_r4.phyStat0,
         g_r4.vfeBus0, g_r4.vfeBus1, g_r4.vfeTop0, g_r4.vfeViol,
         g_r4.smmuRc, g_r4.smmuGfsr, g_r4.smmuCbFsr,
         g_r4.frames, g_r4.wrKb, g_r4.mean, g_r4.lo, g_r4.hi,
         g_r4.exp, g_r4.gain, __atomic_load_n(&g_rearPreviewReady, __ATOMIC_ACQUIRE));
}

// ---- Persistent Userland Service State (AppleH10CamIn -> H10ISP.mediacapture) ----
constexpr uint32_t kUlSlotIova[2] = {0x20000000U, 0x20400000U};
static IOBufferMemoryDescriptor *g_ulCtlDesc = nullptr;
static IOBufferMemoryDescriptor *g_ulSlotDesc[2] = {nullptr, nullptr};
static GaokunCamControl *g_ulCtl = nullptr;
static uint8_t *g_ulSlotBuf[2] = {nullptr, nullptr};
static volatile uint32_t g_ulWantCam = 0U;      // 0=idle, 1=front, 2=rear
static volatile uint32_t g_ulManualExp = 0U;
static volatile uint32_t g_ulManualGain = 0U;
static volatile int32_t g_ulManualUpdated = 0;

struct ActiveStreamHw {
  Window phyW, csidW, vfeW;
  uint32_t cam = 0U;
  uint32_t w = 0U, h = 0U, lineBytes = 0U, stride = 0U, frameBytes = 0U;
  uint32_t expLines = 0U, againVal = 0U;
};

int mapDescriptorToIova(IOBufferMemoryDescriptor *desc, uint32_t bufSize, uint32_t iova32) {
  const uint32_t pages = bufSize / 4096U;
  if (!desc || pages > (kMaxDmaBufSize / 4096U)) return -22;
  for (uint32_t i = 0; i < pages; ++i) {
    IOByteCount segLen = 0;
    const addr64_t segPa = desc->getPhysicalSegment(static_cast<IOByteCount>(i) * 4096U, &segLen, 0);
    if (segPa == 0ULL || (segPa & 0xFFFULL) != 0ULL || segLen < 4096U) {
      return -14;
    }
    g_camPagePas[i] = segPa;
  }
  const int smmuRc = mapCamssSmmu();
  if (smmuRc < 0) return smmuRc;
  for (uint32_t offPages = 0; offPages < pages; offPages += 512U) {
    const uint32_t chunk = (pages - offPages > 512U) ? 512U : (pages - offPages);
    const int mapRc = gaokun_smmu_map_iova32_pages(
        iova32 + offPages * 4096U, g_camPagePas + offPages, chunk);
    if (mapRc != 0) return mapRc;
  }
  return 0;
}

uint32_t sampleMeanSparse(const uint8_t *b, uint32_t w, uint32_t h, uint32_t stride) {
  uint64_t sum = 0U, cnt = 0U;
  for (uint32_t y = 0U; y < h; y += 32U) {
    const uint32_t rowOff = y * stride;
    for (uint32_t x = 0U; x < w; x += 32U) {
      sum += b[rowOff + (x / 4U) * 5U + (x % 4U)];
      ++cnt;
    }
  }
  return cnt ? static_cast<uint32_t>(sum / cnt) : 0U;
}

void updateAeDamped(uint32_t cam, uint32_t mean, uint32_t &expLines, uint32_t &againVal, bool smooth) {
  constexpr uint32_t target = 68U;
  constexpr uint32_t black = 16U;
  if (mean >= target - 10U && mean <= target + 10U) return;
  const uint32_t cur = (mean > black + 1U) ? (mean - black) : 2U;
  const uint32_t want = target - black;
  uint32_t scaleQ8 = (want * 256U) / cur;
  const uint32_t minQ8 = smooth ? 192U : 64U;   // 0.75x or 0.25x
  const uint32_t maxQ8 = smooth ? 346U : 1024U; // 1.35x or 4.00x
  if (scaleQ8 < minQ8) scaleQ8 = minQ8;
  if (scaleQ8 > maxQ8) scaleQ8 = maxQ8;

  if (cam == 1U) {
    const uint32_t total = (expLines * (16U + againVal / 8U) * scaleQ8) >> 8;
    if (total <= 2520U * 16U) {
      expLines = total / 16U;
      if (expLines < 6U) expLines = 6U;
      if (expLines > 2520U) expLines = 2520U;
      againVal = 0U;
    } else {
      expLines = 2520U;
      uint32_t mult16 = total / 2520U;
      uint32_t g8 = (mult16 > 16U) ? (mult16 - 16U) : 0U;
      againVal = g8 * 8U;
      if (againVal > 240U) againVal = 240U;
    }
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0074U, static_cast<uint16_t>(expLines));
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0077U, static_cast<uint8_t>(againVal));
  } else {
    constexpr uint32_t kMaxExp = 0x0C7CU - 8U;
    const uint64_t total = (static_cast<uint64_t>(expLines) * againVal * scaleQ8) >> 8;
    if (total <= static_cast<uint64_t>(kMaxExp) * 0x80ULL) {
      expLines = static_cast<uint32_t>(total / 0x80ULL);
      if (expLines < 4U) expLines = 4U;
      if (expLines > kMaxExp) expLines = kMaxExp;
      againVal = 0x80U;
    } else {
      expLines = kMaxExp;
      againVal = static_cast<uint32_t>(total / kMaxExp);
      if (againVal < 0x80U) againVal = 0x80U;
      if (againVal > 0x7C0U) againVal = 0x7C0U;
    }
    (void)cciWriteReg24(g_cci1W.va, 0U, 0x36U, 0x3500U, expLines);
    (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x3508U, static_cast<uint16_t>(againVal << 1));
  }
}

void stopUserlandStream(ActiveStreamHw &hw) {
  if (hw.cam == 1U) {
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0A00U, 0x00U);
    frontPowerDown();
    branchOff(g_camccW.va, kCamccCsiphy3Clk);
    branchOff(g_camccW.va, kCamccCsi3PhyTimerClk);
  } else if (hw.cam == 2U) {
    (void)cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0100U, 0x00U);
    rearPowerDown(); // Always restores ldob2 to 1904 mV for display VDDI
    branchOff(g_camccW.va, kCamccCsiphy0Clk);
    branchOff(g_camccW.va, kCamccCsi0PhyTimerClk);
  }
  if (hw.vfeW.va) vfeLiteOff(hw.vfeW.va);
  if (hw.csidW.va) csidLiteOff(hw.csidW.va);
  if (hw.phyW.va) csiphyOff(hw.phyW.va);
  unmapWindow(hw.vfeW);
  unmapWindow(hw.csidW);
  unmapWindow(hw.phyW);
  branchOff(g_camccW.va, kCamccIfeLite0Clk);
  branchOff(g_camccW.va, kCamccIfeLite0CsidClk);
  branchOff(g_camccW.va, kCamccIfeLite0CphyRxClk);
  camccPllsOff();
  hw.cam = 0U;
  if (g_ulCtl) {
    g_ulCtl->activeCam = 0U;
    __atomic_store_n(&g_ulCtl->state, 0U, __ATOMIC_RELEASE);
  }
}

int startUserlandStream(ActiveStreamHw &hw, uint32_t wantCam) {
  CamCapState st;
  const bool isRear = (wantCam == 2U);
  hw.w = isRear ? kRearW : kCapW;
  hw.h = isRear ? kRearH : kCapH;
  hw.lineBytes = isRear ? kRearLineBytes : kLineBytes;
  hw.stride = isRear ? kRearStride : kStride;
  hw.frameBytes = isRear ? kRearFrameBytes : kFrameBytes;
  hw.expLines = isRear ? 1500U : 1200U;
  hw.againVal = isRear ? 0x180U : 48U;

  if (isRear) {
    if (vrmSet("ldod6", 880U, true) != 0 || vrmSet("ldod4", 1200U, true) != 0) return -1;
    if (!camccPll0On(st) || !rootXo(g_camccW.va, kCamccMclk4CmdSrc, 1, &st)) {
      camccPllsOff(&st);
      return -2;
    }
  } else {
    if (vrmSet("ldob6", 880U, true) != 0 || vrmSet("ldob3", 1200U, true) != 0) return -1;
    if (!camccPll0On(st) || !camccPll2On(st) || !setMclk3_24MHz(st)) {
      camccPllsOff(&st);
      return -2;
    }
  }

  const uint32_t timerSrc = isRear ? kCamccCsi0PhyTimerSrc : kCamccCsi3PhyTimerSrc;
  const uint32_t phyClk   = isRear ? kCamccCsiphy0Clk : kCamccCsiphy3Clk;
  const uint32_t tmrClk   = isRear ? kCamccCsi0PhyTimerClk : kCamccCsi3PhyTimerClk;
  const uint32_t cciClk   = isRear ? kCamccCci1Clk : kCamccCci2Clk;
  if (!rootSet(g_camccW.va, kCamccCamnocAxiSrc, 3U, 1U, 1, &st) ||
      !rootSet(g_camccW.va, kCamccCphyRxClkSrc, 3U, 1U, 1, &st) ||
      !rootSet(g_camccW.va, timerSrc, 2U, 3U, 1, &st) ||
      !rootSet(g_camccW.va, kCamccIfeLite0ClkSrc, 3U, 1U, 1, &st) ||
      !rootSet(g_camccW.va, kCamccIfeLite0CsidSrc, 3U, 1U, 1, &st) ||
      !branchOnCap(st, g_camccW.va, phyClk, 1) ||
      !branchOnCap(st, g_camccW.va, tmrClk, 1) ||
      !branchOnCap(st, g_camccW.va, kCamccIfeLite0Clk, 1) ||
      !branchOnCap(st, g_camccW.va, kCamccIfeLite0CsidClk, 1) ||
      !branchOnCap(st, g_camccW.va, kCamccIfeLite0CphyRxClk, 1) ||
      !branchOnCap(st, g_camccW.va, cciClk, 1)) {
    camccPllsOff(&st);
    return -3;
  }

  if (!mapWindow(hw.phyW, isRear ? kCsiphy0Base : kCsiphy3Base, kCsiphySize) ||
      !mapWindow(hw.csidW, kCsidLite0Base, kCsidLiteSize) ||
      !mapWindow(hw.vfeW, kVfeLite0Base, kVfeLiteSize)) {
    hw.cam = wantCam;
    stopUserlandStream(hw);
    return -4;
  }

  csiphyOn(hw.phyW.va, isRear ? 0x15U : 0x16U);
  if (!csidLiteOn(hw.csidW.va, isRear ? 0U : 3U, st) ||
      !vfeLiteOnAndArm(hw.vfeW.va, kUlSlotIova[0], hw.frameBytes, st)) {
    hw.cam = wantCam;
    stopUserlandStream(hw);
    return -5;
  }

  hw.cam = wantCam;
  if (isRear) {
    if (!cciInit(g_cci1W.va, 0U, 4, &st) || !rearPowerUp(4, &st)) {
      stopUserlandStream(hw);
      return -6;
    }
    (void)cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0103U, 0x01U);
    IOSleep(5);
    int rc = cciWriteRegList8(g_cci1W.va, 0U, 0x36U, kOv13b10Mipi1120Mbps,
                              sizeof(kOv13b10Mipi1120Mbps) / sizeof(kOv13b10Mipi1120Mbps[0]));
    if (rc == 0) {
      rc = cciWriteRegList8(g_cci1W.va, 0U, 0x36U, kOv13b10Mode2104x1560,
                            sizeof(kOv13b10Mode2104x1560) / sizeof(kOv13b10Mode2104x1560[0]));
    }
    if (rc != 0) {
      stopUserlandStream(hw);
      return -7;
    }
    (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x380EU, 0x0C7CU);
    (void)cciWriteReg24(g_cci1W.va, 0U, 0x36U, 0x3500U, hw.expLines);
    (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x3508U, static_cast<uint16_t>(hw.againVal << 1));
    rc = cciWriteReg8(g_cci1W.va, 0U, 0x36U, 0x0100U, 0x01U);
    if (rc != 0) {
      stopUserlandStream(hw);
      return -8;
    }
  } else {
    if (!cciInit(g_cci2W.va, 1U, 4, &st) || !frontPowerUp()) {
      stopUserlandStream(hw);
      return -6;
    }
    int rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Init4Lane,
                               sizeof(kHi846Init4Lane) / sizeof(kHi846Init4Lane[0]));
    if (rc == 0) {
      rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Mode1632x1224Cfg,
                             sizeof(kHi846Mode1632x1224Cfg) / sizeof(kHi846Mode1632x1224Cfg[0]));
    }
    if (rc == 0) {
      rc = cciWriteRegList16(g_cci2W.va, 1U, 0x20U, kHi846Mode1632x1224Mipi4,
                             sizeof(kHi846Mode1632x1224Mipi4) / sizeof(kHi846Mode1632x1224Mipi4[0]));
    }
    if (rc != 0) {
      stopUserlandStream(hw);
      return -7;
    }
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0006U, 2526U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0008U, 3800U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0074U, static_cast<uint16_t>(hw.expLines));
    (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0077U, static_cast<uint8_t>(hw.againVal));
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0078U, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007AU, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007CU, 0x0200U);
    (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x007EU, 0x0200U);
    rc = cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0A00U, 0x01U);
    if (rc != 0) {
      stopUserlandStream(hw);
      return -8;
    }
  }

  g_ulCtl->width = hw.w;
  g_ulCtl->height = hw.h;
  g_ulCtl->lineBytes = hw.lineBytes;
  g_ulCtl->stride = hw.stride;
  g_ulCtl->frameBytes = hw.frameBytes;
  g_ulCtl->bayerOrder = isRear ? 1U : 0U;
  g_ulCtl->rotate180 = isRear ? 1U : 0U;
  g_ulCtl->expLines = hw.expLines;
  g_ulCtl->againVal = hw.againVal;
  g_ulCtl->kernelErr = 0;
  g_ulCtl->activeCam = wantCam;
  __atomic_store_n(&g_ulCtl->state, isRear ? GaokunCamStateRearOn : GaokunCamStateFrontOn, __ATOMIC_RELEASE);
  return 0;
}

bool initUserlandBuffers() {
  uint32_t avail = 0U;
  if (g_cam.frontHi846 == 0x0846) avail |= GaokunCamAvailFront;
  if (g_cam.rearOv13b10 == 0x560D42) avail |= GaokunCamAvailRear;
  if (avail == 0U) return false;

  g_ulCtlDesc = IOBufferMemoryDescriptor::withOptions(
      static_cast<IOOptionBits>(kIODirectionInOut), 4096U, 4096U);
  g_ulSlotDesc[0] = IOBufferMemoryDescriptor::withOptions(
      static_cast<IOOptionBits>(kIODirectionInOut), GAOKUN_CAM_SLOT_BYTES, 4096U);
  g_ulSlotDesc[1] = IOBufferMemoryDescriptor::withOptions(
      static_cast<IOOptionBits>(kIODirectionInOut), GAOKUN_CAM_SLOT_BYTES, 4096U);
  if (!g_ulCtlDesc || g_ulCtlDesc->prepare() != kIOReturnSuccess ||
      !g_ulSlotDesc[0] || g_ulSlotDesc[0]->prepare() != kIOReturnSuccess ||
      !g_ulSlotDesc[1] || g_ulSlotDesc[1]->prepare() != kIOReturnSuccess) {
    return false;
  }

  g_ulCtl = static_cast<GaokunCamControl *>(g_ulCtlDesc->getBytesNoCopy());
  g_ulSlotBuf[0] = static_cast<uint8_t *>(g_ulSlotDesc[0]->getBytesNoCopy());
  g_ulSlotBuf[1] = static_cast<uint8_t *>(g_ulSlotDesc[1]->getBytesNoCopy());
  bzero(g_ulCtl, 4096U);
  g_ulCtl->magic = GAOKUN_CAM_MAGIC;
  g_ulCtl->version = GAOKUN_CAM_VERSION;
  g_ulCtl->availMask = avail;
  int traceOutput = 0;
  if (PE_parse_boot_argn("cam-trace", &traceOutput, sizeof(traceOutput)) && traceOutput >= 1 && traceOutput <= 2) {
    g_ulCtl->ulFrameDiagnostics.traceStatus = GaokunCamTraceRequested;
    g_ulCtl->ulFrameDiagnostics.traceSoftwareRequested = traceOutput >= 2;
  }

  if (mapDescriptorToIova(g_ulSlotDesc[0], GAOKUN_CAM_SLOT_BYTES, kUlSlotIova[0]) != 0 ||
      mapDescriptorToIova(g_ulSlotDesc[1], GAOKUN_CAM_SLOT_BYTES, kUlSlotIova[1]) != 0) {
    g_ulCtl->kernelErr = -19;
    return false;
  }
  void *metaHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!metaHandle) {
    native_camera_service[0] = -10;
    g_ulCtl->kernelErr = -10;
    return false;
  }
  gaokun_camera_service_static_init();
  const int metaSt = OSMetaClass::postModLoad(metaHandle);
  if (metaSt != 0) {
    native_camera_service[0] = -11;
    g_ulCtl->kernelErr = -11;
    return false;
  }
  gaokun_camera_publish_service();
  printf("GaokunCam: AppleH10CamIn published (avail=0x%x, svc=%d)\n", avail, native_camera_service[0]);
  return true;
}

[[noreturn]] void serveUserlandLoop() {
  ActiveStreamHw hw;
  uint32_t curSlot = 0U;
  uint32_t localFrames = 0U;

  for (;;) {
    const uint32_t want = __atomic_load_n(&g_ulWantCam, __ATOMIC_ACQUIRE);
    if (want != hw.cam) {
      __atomic_store_n(&g_ulCtl->state, GaokunCamStateSwitching, __ATOMIC_RELEASE);
      if (hw.cam != 0U) {
        stopUserlandStream(hw);
      }
      if (want != 0U) {
        curSlot = 0U;
        localFrames = 0U;
        const int rc = startUserlandStream(hw, want);
        if (rc != 0) {
          g_ulCtl->kernelErr = rc;
          __atomic_store_n(&g_ulWantCam, 0U, __ATOMIC_RELEASE);
        }
      }
      continue;
    }

    if (hw.cam == 0U) {
      IOSleep(20);
      continue;
    }

    bool done = false;
    for (unsigned t = 0U; t < 100U; ++t) {
      if (__atomic_load_n(&g_ulWantCam, __ATOMIC_ACQUIRE) != hw.cam) break;
      IOSleep(4);
      const uint32_t b0 = rd32(hw.vfeW.va, 0x205CU);
      const uint32_t b1 = rd32(hw.vfeW.va, 0x2060U);
      const uint32_t top0 = rd32(hw.vfeW.va, 0x06CU);
      if (b0 || b1) {
        wr32(hw.vfeW.va, 0x2050U, b0);
        wr32(hw.vfeW.va, 0x2054U, b1);
        wr32(hw.vfeW.va, 0x2068U, 1U);
      }
      if (top0) {
        wr32(hw.vfeW.va, 0x064U, top0);
        wr32(hw.vfeW.va, 0x058U, 1U);
      }
      if ((b1 & 1U) || (b0 & (1U << 5))) {
        done = true;
        break;
      }
    }
    if (!done) continue;

    const uint32_t nextSlot = 1U - curSlot;
    vfeLiteRearm(hw.vfeW.va, kUlSlotIova[nextSlot], hw.frameBytes);
    gaokun_qcom_bus_clean_poc(g_ulSlotBuf[curSlot], hw.frameBytes);

    ++localFrames;
    g_ulCtl->frameSlot = curSlot;
    g_ulCtl->frameTimestampNs = nowNs();
    g_ulCtl->pkts = rd32(hw.csidW.va, 0x160U);
    g_ulCtl->ecc  = rd32(hw.csidW.va, 0x164U);
    g_ulCtl->crc  = rd32(hw.csidW.va, 0x168U);
    g_ulCtl->expLines = hw.expLines;
    g_ulCtl->againVal = hw.againVal;

    if (__atomic_exchange_n(&g_ulManualUpdated, 0, __ATOMIC_ACQ_REL) != 0) {
      hw.expLines = __atomic_load_n(&g_ulManualExp, __ATOMIC_RELAXED);
      hw.againVal = __atomic_load_n(&g_ulManualGain, __ATOMIC_RELAXED);
      if (hw.cam == 1U) {
        (void)cciWriteReg16(g_cci2W.va, 1U, 0x20U, 0x0074U, static_cast<uint16_t>(hw.expLines));
        (void)cciWriteReg8(g_cci2W.va, 1U, 0x20U, 0x0077U, static_cast<uint8_t>(hw.againVal));
      } else {
        (void)cciWriteReg24(g_cci1W.va, 0U, 0x36U, 0x3500U, hw.expLines);
        (void)cciWriteReg16(g_cci1W.va, 0U, 0x36U, 0x3508U, static_cast<uint16_t>(hw.againVal << 1));
      }
    } else if ((localFrames & 1U) == 0U) {
      const uint32_t mean = sampleMeanSparse(g_ulSlotBuf[curSlot], hw.w, hw.h, hw.stride);
      g_ulCtl->meanLuma = mean;
      updateAeDamped(hw.cam, mean, hw.expLines, hw.againVal, (localFrames > 4U));
    }

    __asm__ volatile("dmb ishst" ::: "memory");
    __atomic_add_fetch(&g_ulCtl->frameSeq, 1ULL, __ATOMIC_RELEASE);
    curSlot = nextSlot;
  }
}

void cleanupMaps() {
  for (unsigned i = 0; i < g_pinCount; ++i) {
    unmapWindow(g_pins[i].w);
  }
  g_pinCount = 0;
  unmapWindow(g_cci2W);
  unmapWindow(g_cci1W);
  unmapWindow(g_camccW);
  unmapWindow(g_gccW);
}

void cameraWorker(void *, wait_result_t) {
  IOSleep(1500);
  unsigned camMask = 0U;
  (void)PE_parse_boot_argn("gaokun-cam", &camMask, sizeof(camMask));
  if (camMask == 0U) return;

  const uint64_t t0 = nowMs();
  if (setupDomainsAndClocks()) {
    if ((camMask & 1U) != 0U) probeFront();
    if (__atomic_load_n(&g_cam.stage, __ATOMIC_ACQUIRE) >= 0 && (camMask & 2U) != 0U) {
      probeRear();
    }
    if (__atomic_load_n(&g_cam.stage, __ATOMIC_ACQUIRE) >= 0 &&
        (camMask & 4U) != 0U && ((camMask & 1U) == 0U || g_cam.frontHi846 == 0x0846)) {
      captureFrontC4();
    }
    if (__atomic_load_n(&g_cam.stage, __ATOMIC_ACQUIRE) >= 0 &&
        (camMask & 8U) != 0U && ((camMask & 2U) == 0U || g_cam.rearOv13b10 == 0x560D42)) {
      captureRearC4();
    }
    if (__atomic_load_n(&g_cam.stage, __ATOMIC_ACQUIRE) >= 0) {
      setStage(9);
    }
    if ((camMask & 16U) != 0U && initUserlandBuffers()) {
      g_cam.ms = static_cast<uint32_t>(nowMs() - t0);
      printf("GaokunCam: st=%d det=0x%x gdsc=0x%x cci=%08x/%08x F[hi=%x s5k=%x ee=%x] R[ov=%x s5k=%x ee=%x] %ums (entering userland service)\n",
             g_cam.stage, g_cam.detail, g_cam.gdscr, g_cam.cci1Ver, g_cam.cci2Ver,
             (unsigned)g_cam.frontHi846, (unsigned)g_cam.frontS5k4h7, (unsigned)g_cam.frontEeprom,
             (unsigned)g_cam.rearOv13b10, (unsigned)g_cam.rearS5k3l6, (unsigned)g_cam.rearEeprom,
             g_cam.ms);
      serveUserlandLoop(); // Never returns; keeps GCC/CAMCC/CCI mapped for mediaserverd
    }
    branchOff(g_camccW.va, kCamccCci1Clk);
    branchOff(g_camccW.va, kCamccCci2Clk);
  }
  g_cam.ms = static_cast<uint32_t>(nowMs() - t0);
  cleanupMaps();

  printf("GaokunCam: st=%d det=0x%x gdsc=0x%x cci=%08x/%08x F[hi=%x s5k=%x ee=%x] R[ov=%x s5k=%x ee=%x] %ums\n",
         g_cam.stage, g_cam.detail, g_cam.gdscr, g_cam.cci1Ver, g_cam.cci2Ver,
         (unsigned)g_cam.frontHi846, (unsigned)g_cam.frontS5k4h7, (unsigned)g_cam.frontEeprom,
         (unsigned)g_cam.rearOv13b10, (unsigned)g_cam.rearS5k3l6, (unsigned)g_cam.rearEeprom,
         g_cam.ms);
}

} // namespace

extern "C" {

void gaokun_camera_probe(void) {
  unsigned camMask = 0U;
  if (!PE_parse_boot_argn("gaokun-cam", &camMask, sizeof(camMask)) || camMask == 0U) return;
  if (__atomic_exchange_n(&g_cam.workerStarted, 1, __ATOMIC_ACQ_REL) != 0) return;

  thread_t th = THREAD_NULL;
  kern_return_t kr = kernel_thread_start(cameraWorker, nullptr, &th);
  if (kr == KERN_SUCCESS && th != THREAD_NULL) {
    thread_deallocate(th);
  } else {
    failAt(1, static_cast<uint32_t>(kr));
  }
}

void gaokun_camera_get_hud_stats(int *st, uint32_t *det, uint32_t *gdsc,
                                 uint32_t *cci1Ver, uint32_t *cci2Ver,
                                 int32_t *fHi, int32_t *fS5k, int32_t *fEe,
                                 int32_t *rOv, int32_t *rS5k, int32_t *rEe,
                                 uint32_t *ms) {
  if (st)      *st      = __atomic_load_n(&g_cam.stage, __ATOMIC_ACQUIRE);
  if (det)     *det     = g_cam.detail;
  if (gdsc)    *gdsc    = g_cam.gdscr;
  if (cci1Ver) *cci1Ver = g_cam.cci1Ver;
  if (cci2Ver) *cci2Ver = g_cam.cci2Ver;
  if (fHi)     *fHi     = g_cam.frontHi846;
  if (fS5k)    *fS5k    = g_cam.frontS5k4h7;
  if (fEe)     *fEe     = g_cam.frontEeprom;
  if (rOv)     *rOv     = g_cam.rearOv13b10;
  if (rS5k)    *rS5k    = g_cam.rearS5k3l6;
  if (rEe)     *rEe     = g_cam.rearEeprom;
  if (ms)      *ms      = g_cam.ms;
}

void gaokun_camera_get_c4_stats(int *st, uint32_t *det, uint32_t *pll0, uint32_t *pll2,
                                uint32_t *pkts, uint32_t *ecc, uint32_t *crc,
                                uint32_t *vfeBus0, uint32_t *vfeBus1, int *smmuRc,
                                uint32_t *wrKb, uint32_t *mean, uint32_t *lo, uint32_t *hi,
                                uint32_t *exp, uint32_t *gain, uint32_t *frames) {
  if (st)      *st      = __atomic_load_n(&g_c4.stage, __ATOMIC_ACQUIRE);
  if (det)     *det     = g_c4.detail;
  if (pll0)    *pll0    = g_c4.pll0Mode;
  if (pll2)    *pll2    = g_c4.pll2Mode;
  if (pkts)    *pkts    = g_c4.pkts;
  if (ecc)     *ecc     = g_c4.ecc;
  if (crc)     *crc     = g_c4.crc;
  if (vfeBus0) *vfeBus0 = g_c4.vfeBus0;
  if (vfeBus1) *vfeBus1 = g_c4.vfeBus1;
  if (smmuRc)  *smmuRc  = g_c4.smmuRc;
  if (wrKb)    *wrKb    = g_c4.wrKb;
  if (mean)    *mean    = g_c4.mean;
  if (lo)      *lo      = g_c4.lo;
  if (hi)      *hi      = g_c4.hi;
  if (exp)     *exp     = g_c4.exp;
  if (gain)    *gain    = g_c4.gain;
  if (frames)  *frames  = g_c4.frames;
}

void gaokun_camera_get_r4_stats(int *st, uint32_t *det, uint32_t *pll0, uint32_t *pll2,
                                uint32_t *pkts, uint32_t *ecc, uint32_t *crc,
                                uint32_t *vfeBus0, uint32_t *vfeBus1, int *smmuRc,
                                uint32_t *wrKb, uint32_t *mean, uint32_t *lo, uint32_t *hi,
                                uint32_t *exp, uint32_t *gain, uint32_t *frames) {
  if (st)      *st      = __atomic_load_n(&g_r4.stage, __ATOMIC_ACQUIRE);
  if (det)     *det     = g_r4.detail;
  if (pll0)    *pll0    = g_r4.pll0Mode;
  if (pll2)    *pll2    = g_r4.pll2Mode;
  if (pkts)    *pkts    = g_r4.pkts;
  if (ecc)     *ecc     = g_r4.ecc;
  if (crc)     *crc     = g_r4.crc;
  if (vfeBus0) *vfeBus0 = g_r4.vfeBus0;
  if (vfeBus1) *vfeBus1 = g_r4.vfeBus1;
  if (smmuRc)  *smmuRc  = g_r4.smmuRc;
  if (wrKb)    *wrKb    = g_r4.wrKb;
  if (mean)    *mean    = g_r4.mean;
  if (lo)      *lo      = g_r4.lo;
  if (hi)      *hi      = g_r4.hi;
  if (exp)     *exp     = g_r4.exp;
  if (gain)    *gain    = g_r4.gain;
  if (frames)  *frames  = g_r4.frames;
}

const uint32_t *gaokun_camera_get_preview(uint32_t *outW, uint32_t *outH) {
  if (__atomic_load_n(&g_camPreviewReady, __ATOMIC_ACQUIRE) == 0) return nullptr;
  if (outW) *outW = kPrevW;
  if (outH) *outH = kPrevH;
  return g_camPreview;
}

const uint32_t *gaokun_camera_get_rear_preview(uint32_t *outW, uint32_t *outH) {
  if (__atomic_load_n(&g_rearPreviewReady, __ATOMIC_ACQUIRE) == 0) return nullptr;
  if (outW) *outW = kPrevW;
  if (outH) *outH = kPrevH;
  return g_rearPreview;
}

IOBufferMemoryDescriptor *gaokun_camera_memory(uint32_t type) {
  IOBufferMemoryDescriptor *m =
      (type == GaokunCamMemoryControl) ? g_ulCtlDesc :
      (type == GaokunCamMemoryFrame0)  ? g_ulSlotDesc[0] :
      (type == GaokunCamMemoryFrame1)  ? g_ulSlotDesc[1] : nullptr;
  if (m) m->retain();
  return m;
}

int gaokun_camera_request(uint32_t selector, uint64_t a0, uint64_t a1) {
  if (!g_ulCtl) return -1;
  switch (selector) {
  case GaokunCamStartFront:
    if ((g_ulCtl->availMask & GaokunCamAvailFront) == 0U) return -2;
    __atomic_store_n(&g_ulWantCam, 1U, __ATOMIC_RELEASE);
    return 0;
  case GaokunCamStartRear:
    if ((g_ulCtl->availMask & GaokunCamAvailRear) == 0U) return -2;
    __atomic_store_n(&g_ulWantCam, 2U, __ATOMIC_RELEASE);
    return 0;
  case GaokunCamStop:
    __atomic_store_n(&g_ulWantCam, 0U, __ATOMIC_RELEASE);
    return 0;
  case GaokunCamSetExposure:
    __atomic_store_n(&g_ulManualExp, static_cast<uint32_t>(a0), __ATOMIC_RELAXED);
    __atomic_store_n(&g_ulManualGain, static_cast<uint32_t>(a1), __ATOMIC_RELAXED);
    __atomic_store_n(&g_ulManualUpdated, 1, __ATOMIC_RELEASE);
    return 0;
  default:
    return -1;
  }
}

void gaokun_camera_get_ul_stats(int *svcSt, int *opens, int *closes, int *reqs, int *refused, int *maps,
                                uint32_t *activeCam, uint64_t *seq, uint32_t *cr, uint32_t *stCnt,
                                uint32_t *spCnt, uint32_t *frOut, uint32_t *stlCnt, int32_t *ulErr,
                                char *unkProp, size_t unkCap, char *setProp, size_t setCap) {
  if (svcSt)   *svcSt   = native_camera_service[0];
  if (opens)   *opens   = native_camera_service[1];
  if (closes)  *closes  = native_camera_service[2];
  if (reqs)    *reqs    = native_camera_service[3];
  if (refused) *refused = native_camera_service[4];
  if (maps)    *maps    = native_camera_service[5];
  if (g_ulCtl) {
    if (activeCam) *activeCam = g_ulCtl->activeCam;
    if (seq)       *seq       = g_ulCtl->frameSeq;
    if (cr)        *cr        = g_ulCtl->ulCreateCount;
    if (stCnt)     *stCnt     = g_ulCtl->ulStartCount;
    if (spCnt)     *spCnt     = g_ulCtl->ulStopCount;
    if (frOut)     *frOut     = g_ulCtl->ulFramesOut;
    if (stlCnt)    *stlCnt    = g_ulCtl->ulStillCount;
    if (ulErr)     *ulErr     = (g_ulCtl->kernelErr != 0) ? g_ulCtl->kernelErr : g_ulCtl->ulLastErr;
    if (unkProp && unkCap > 0U) {
      strlcpy(unkProp, g_ulCtl->ulLastUnknownProp, unkCap);
    }
    if (setProp && setCap > 0U) {
      strlcpy(setProp, g_ulCtl->ulLastSetProp, setCap);
    }
  } else {
    if (activeCam) *activeCam = 0U;
    if (seq)       *seq       = 0ULL;
    if (cr)        *cr        = 0U;
    if (stCnt)     *stCnt     = 0U;
    if (spCnt)     *spCnt     = 0U;
    if (frOut)     *frOut     = 0U;
    if (stlCnt)    *stlCnt    = 0U;
    if (ulErr)     *ulErr     = 0;
    if (unkProp && unkCap > 0U) unkProp[0] = '\0';
    if (setProp && setCap > 0U) setProp[0] = '\0';
  }
}

void gaokun_camera_get_ul_detail(uint32_t *devGet, uint32_t *strGet, uint32_t *setCnt,
                                 uint32_t *invCnt, char *lastGet, size_t lastGetCap) {
  if (g_ulCtl) {
    if (devGet) *devGet = g_ulCtl->ulDevGetCount;
    if (strGet) *strGet = g_ulCtl->ulStrGetCount;
    if (setCnt) *setCnt = g_ulCtl->ulSetCount;
    if (invCnt) *invCnt = g_ulCtl->ulInvCount;
    if (lastGet && lastGetCap > 0U) strlcpy(lastGet, g_ulCtl->ulLastGetProp, lastGetCap);
  } else {
    if (devGet) *devGet = 0U;
    if (strGet) *strGet = 0U;
    if (setCnt) *setCnt = 0U;
    if (invCnt) *invCnt = 0U;
    if (lastGet && lastGetCap > 0U) lastGet[0] = '\0';
  }
}

static GaokunCamSampleDiagnostics readCameraSampleDiagnostics(const GaokunCamSampleDiagnostics &diag) {
  return {
    __atomic_load_n(&diag.missingImage, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.wrongImageType, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dataNotReady, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.missingSurface, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.invalidTime, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dropLate, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dropOutOfBuffers, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dropDiscontinuity, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dropOther, __ATOMIC_RELAXED),
    __atomic_load_n(&diag.dataTaggedForDrop, __ATOMIC_RELAXED),
  };
}

void gaokun_camera_get_frame_diagnostics(GaokunCamFrameDiagnostics *out) {
  *out = {};
  if (!g_ulCtl) return;
  const auto &diag = g_ulCtl->ulFrameDiagnostics;
  out->poolFormat = __atomic_load_n(&diag.poolFormat, __ATOMIC_RELAXED);
  out->poolFallbacks = __atomic_load_n(&diag.poolFallbacks, __ATOMIC_RELAXED);
  out->outputFormat = __atomic_load_n(&diag.outputFormat, __ATOMIC_RELAXED);
  out->width = __atomic_load_n(&diag.width, __ATOMIC_RELAXED);
  out->height = __atomic_load_n(&diag.height, __ATOMIC_RELAXED);
  out->lumaRange = __atomic_load_n(&diag.lumaRange, __ATOMIC_RELAXED);
  out->renderFailures = __atomic_load_n(&diag.renderFailures, __ATOMIC_RELAXED);
  out->attachmentCalls = __atomic_load_n(&diag.attachmentCalls, __ATOMIC_RELAXED);
  out->samplesWithMetadata = __atomic_load_n(&diag.samplesWithMetadata, __ATOMIC_RELAXED);
  out->traceStatus = __atomic_load_n(&diag.traceStatus, __ATOMIC_RELAXED);
  out->traceTagged = __atomic_load_n(&diag.traceTagged, __ATOMIC_RELAXED);
  out->traceEmitted = __atomic_load_n(&diag.traceEmitted, __ATOMIC_RELAXED);
  out->traceOutputCalls = __atomic_load_n(&diag.traceOutputCalls, __ATOMIC_RELAXED);
  out->traceQueueStatus = __atomic_load_n(&diag.traceQueueStatus, __ATOMIC_RELAXED);
  out->traceQueueCalls = __atomic_load_n(&diag.traceQueueCalls, __ATOMIC_RELAXED);
  out->traceQueueUnusable = __atomic_load_n(&diag.traceQueueUnusable, __ATOMIC_RELAXED);
  out->traceQueueNoEndpoint = __atomic_load_n(&diag.traceQueueNoEndpoint, __ATOMIC_RELAXED);
  out->traceQueueRemote = __atomic_load_n(&diag.traceQueueRemote, __ATOMIC_RELAXED);
  out->traceQueueRemoteAdvanced = __atomic_load_n(&diag.traceQueueRemoteAdvanced, __ATOMIC_RELAXED);
  out->traceQueueLocal = __atomic_load_n(&diag.traceQueueLocal, __ATOMIC_RELAXED);
  out->traceQueueLocalAdvanced = __atomic_load_n(&diag.traceQueueLocalAdvanced, __ATOMIC_RELAXED);
  out->traceSourceSamples = readCameraSampleDiagnostics(diag.traceSourceSamples);
  out->traceQueueSamples = readCameraSampleDiagnostics(diag.traceQueueSamples);
  out->traceDropStatus = __atomic_load_n(&diag.traceDropStatus, __ATOMIC_RELAXED);
  out->traceSoftwareStatus = __atomic_load_n(&diag.traceSoftwareStatus, __ATOMIC_RELAXED);
  out->traceDropMessages = __atomic_load_n(&diag.traceDropMessages, __ATOMIC_RELAXED);
  out->tracePixelDropMessages = __atomic_load_n(&diag.tracePixelDropMessages, __ATOMIC_RELAXED);
  out->traceSoftwareFrames = __atomic_load_n(&diag.traceSoftwareFrames, __ATOMIC_RELAXED);
  out->traceTransferConfigured = __atomic_load_n(&diag.traceTransferConfigured, __ATOMIC_RELAXED);
  out->traceRotationConfigured = __atomic_load_n(&diag.traceRotationConfigured, __ATOMIC_RELAXED);
  out->traceTransferFormat = __atomic_load_n(&diag.traceTransferFormat, __ATOMIC_RELAXED);
  out->traceTransferWidth = __atomic_load_n(&diag.traceTransferWidth, __ATOMIC_RELAXED);
  out->traceTransferHeight = __atomic_load_n(&diag.traceTransferHeight, __ATOMIC_RELAXED);
  out->cpuEmitted = __atomic_load_n(&diag.cpuEmitted, __ATOMIC_RELAXED);
  out->cpuError = __atomic_load_n(&diag.cpuError, __ATOMIC_RELAXED);
  out->traceTransferError = __atomic_load_n(&diag.traceTransferError, __ATOMIC_RELAXED);
  out->traceRotationError = __atomic_load_n(&diag.traceRotationError, __ATOMIC_RELAXED);
  for (size_t i = 0; i + 1 < sizeof(out->traceDropNode); ++i) {
    out->traceDropNode[i] = __atomic_load_n(&diag.traceDropNode[i], __ATOMIC_RELAXED);
    out->traceDropReason[i] = __atomic_load_n(&diag.traceDropReason[i], __ATOMIC_RELAXED);
  }
}

} // extern "C"
