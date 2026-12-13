// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunEcBattery.cpp: Huawei MateBook E Go (gaokun3) EC (i2c15 @ 0x00A9C000, addr 0x38)
// + real Apple IOPMPowerSource battery service for iPadOS status bar & Settings > Battery.
// Boot-arg gated (`gaokun-ec=1`).
// Hardware & protocol verified from gaokun3/kernel:
//   - drivers/platform/arm64/huawei-gaokun-ec.c
//   - drivers/power/supply/huawei-gaokun-battery.c
//   - arch/arm64/boot/dts/qcom/sc8280xp.dtsi & sc8280xp-huawei-gaokun3.dts
//   - drivers/clk/qcom/gcc-sc8280xp.c (QUPv3 Wrap 1 SE 7)

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void gaokun_ec_static_init(void) __asm__("__GLOBAL__sub_I_GaokunEcBattery.cpp");
extern uint32_t gaokun_bl_is_off(void);
extern void gaokun_buttons_inject_power_tap(void);
}

namespace {

static constexpr uint64_t kGccBase      = 0x00100000ULL;
static constexpr uint64_t kGccSize      = 0x00060000ULL;
static constexpr uint32_t kGccGpll0Mode = 0x00000U;
static constexpr uint32_t kGccGpll0Vote = 0x52028U;
static constexpr uint32_t kGccQup1Vote  = 0x52008U;
static constexpr uint32_t kGccQup1Bits  = (1U << 18) | (1U << 19) | (1U << 20) | (1U << 21);
static constexpr uint32_t kGccQup1S7Reg = 0x52018U;
static constexpr uint32_t kGccQup1S7Bit = (1U << 28);
static constexpr uint32_t kGccQup1Halts[5] = {0x18004U, 0x18008U, 0x1800cU, 0x18014U, 0x18994U};

static constexpr uint64_t kTlmmBase     = 0x0F100000ULL;
static constexpr uint64_t kTlmmSize     = 0x000C0000ULL;
static constexpr uint32_t kEcBatGpio    = 41U;
static constexpr uint32_t kEcIntGpio    = 103U;
static constexpr uint32_t kEcEnGpio     = 173U;

static constexpr uint64_t kI2c15Base    = 0x00A9C000ULL;
static constexpr uint64_t kI2c15Size    = 0x00004000ULL;
static constexpr uint8_t  kEcAddr       = 0x38U;

// GENI SE registers (same QUPv3 layout as i2c4)
static constexpr uint32_t GENI_FORCE_DEFAULT_REG   = 0x020U;
static constexpr uint32_t GENI_OUTPUT_CTRL         = 0x024U;
static constexpr uint32_t SE_GENI_CGC_CTRL         = 0x028U;
static constexpr uint32_t SE_GENI_STATUS           = 0x040U;
static constexpr uint32_t GENI_SER_M_CLK_CFG       = 0x048U;
static constexpr uint32_t GENI_FW_REVISION_RO      = 0x068U;
static constexpr uint32_t SE_GENI_CLK_SEL          = 0x07cU;
static constexpr uint32_t SE_GENI_DMA_MODE_EN      = 0x258U;
static constexpr uint32_t SE_GENI_TX_PACKING_CFG0  = 0x260U;
static constexpr uint32_t SE_GENI_TX_PACKING_CFG1  = 0x264U;
static constexpr uint32_t SE_I2C_TX_TRANS_LEN      = 0x26cU;
static constexpr uint32_t SE_I2C_RX_TRANS_LEN      = 0x270U;
static constexpr uint32_t SE_I2C_SCL_COUNTERS      = 0x278U;
static constexpr uint32_t SE_GENI_RX_PACKING_CFG0  = 0x284U;
static constexpr uint32_t SE_GENI_RX_PACKING_CFG1  = 0x288U;
static constexpr uint32_t SE_GENI_M_CMD0           = 0x600U;
static constexpr uint32_t SE_GENI_M_CMD_CTRL_REG   = 0x604U;
static constexpr uint32_t SE_GENI_M_IRQ_STATUS     = 0x610U;
static constexpr uint32_t SE_GENI_M_IRQ_EN         = 0x614U;
static constexpr uint32_t SE_GENI_M_IRQ_CLEAR      = 0x618U;
static constexpr uint32_t SE_GENI_S_IRQ_CLEAR      = 0x648U;
static constexpr uint32_t SE_GENI_TX_FIFOn         = 0x700U;
static constexpr uint32_t SE_GENI_RX_FIFOn         = 0x780U;
static constexpr uint32_t SE_GENI_TX_FIFO_STATUS   = 0x800U;
static constexpr uint32_t SE_GENI_RX_FIFO_STATUS   = 0x804U;
static constexpr uint32_t SE_GENI_TX_WATERMARK_REG = 0x80cU;
static constexpr uint32_t SE_GENI_RX_WATERMARK_REG = 0x810U;
static constexpr uint32_t SE_GENI_RX_RFR_WM_REG    = 0x814U;
static constexpr uint32_t SE_DMA_TX_IRQ_CLR        = 0xc44U;
static constexpr uint32_t SE_DMA_RX_IRQ_CLR        = 0xd44U;
static constexpr uint32_t SE_GSI_EVENT_EN          = 0xe18U;
static constexpr uint32_t SE_IRQ_EN                = 0xe1cU;
static constexpr uint32_t SE_HW_PARAM_0            = 0xe24U;
static constexpr uint32_t SE_DMA_GENERAL_CFG       = 0xe30U;

static constexpr uint32_t M_CMD_DONE       = (1U << 0);
static constexpr uint32_t M_CMD_OVERRUN    = (1U << 1);
static constexpr uint32_t M_ILLEGAL_CMD    = (1U << 2);
static constexpr uint32_t M_CMD_FAILURE    = (1U << 3);
static constexpr uint32_t M_CMD_CANCEL_DN  = (1U << 4);
static constexpr uint32_t M_CMD_ABORT_DN   = (1U << 5);
static constexpr uint32_t M_GP_IRQ_1       = (1U << 6);
static constexpr uint32_t M_GP_IRQ_3       = (1U << 8);
static constexpr uint32_t M_GP_IRQ_4       = (1U << 9);
static constexpr uint32_t M_RX_FIFO_WM     = (1U << 26);
static constexpr uint32_t M_RX_FIFO_LAST   = (1U << 27);
static constexpr uint32_t M_TX_FIFO_WM     = (1U << 30);
static constexpr uint32_t M_I2C_ERR_MASK   = M_CMD_OVERRUN | M_ILLEGAL_CMD | M_CMD_FAILURE |
                                             M_GP_IRQ_1 | M_GP_IRQ_3 | M_GP_IRQ_4;
static constexpr uint32_t I2C_OP_WRITE     = 1U;
static constexpr uint32_t I2C_OP_READ      = 2U;
static constexpr uint32_t I2C_STOP_STRETCH = (1U << 2);

// Huawei EC register map (huawei-gaokun-ec.c & huawei-gaokun-battery.c)
static constexpr uint8_t EC_READ             = 0x80U;
static constexpr uint8_t EC_LID_STATE        = 0x80U; // bit 1 = open
static constexpr uint8_t EC_ADP_STATUS       = 0x81U; // bit 0 = AC online, bit 1 = battery present
static constexpr uint8_t EC_BAT_STATUS       = 0x82U; // bit 0 = dischg, bit 1 = chg, bit 2 = crit, bit 3 = full
static constexpr uint8_t EC_BAT_STATUS_START = 0x90U; // 14 bytes (7 x le16)
static constexpr uint8_t EC_BAT_INFO_START   = 0xA0U; // 12 bytes (6 x le16)

struct EcI2c {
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
  static IOMemoryMap *mapPhys(uint64_t pa, uint64_t sz) {
    IODeviceMemory *m = IODeviceMemory::withRange(pa, sz);
    IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    return map;
  }

  bool enableClocks() {
    wr32(gcc, kGccGpll0Vote, rd32(gcc, kGccGpll0Vote) | 1U);
    for (int t = 0; t < 2000; ++t) {
      if (rd32(gcc, kGccGpll0Mode) & (1U << 31)) break;
      IODelay(10);
    }
    wr32(gcc, kGccQup1Vote, rd32(gcc, kGccQup1Vote) | kGccQup1Bits);
    wr32(gcc, kGccQup1S7Reg, rd32(gcc, kGccQup1S7Reg) | kGccQup1S7Bit);
    for (int i = 0; i < 5; ++i) {
      bool allowHwcg = (i == 0 || i == 1);
      bool ok = false;
      for (int t = 0; t < 1000; ++t) {
        uint32_t v = rd32(gcc, kGccQup1Halts[i]);
        if ((v & (1U << 31)) == 0 || (allowHwcg && (v & 2U))) { ok = true; break; }
        IODelay(10);
      }
      if (!ok) {
        printf("GaokunEC: GCC halt[%d](0x%x)=0x%x failed\n", i, kGccQup1Halts[i], rd32(gcc, kGccQup1Halts[i]));
        return false;
      }
    }
    return true;
  }

  void configPacking8x4() {
    uint32_t cfg[4];
    for (uint32_t i = 0; i < 4; ++i) {
      uint32_t start = i * 8 + 7;
      cfg[i] = (start << 5) | (1U << 4) | (7U << 1);
    }
    cfg[3] |= 1U;
    uint32_t cfg0 = cfg[0] | (cfg[1] << 10);
    uint32_t cfg1 = cfg[2] | (cfg[3] << 10);
    wr32(se, SE_GENI_TX_PACKING_CFG0, cfg0);
    wr32(se, SE_GENI_TX_PACKING_CFG1, cfg1);
    wr32(se, SE_GENI_RX_PACKING_CFG0, cfg0);
    wr32(se, SE_GENI_RX_PACKING_CFG1, cfg1);
  }

  void cancelAbort() {
    wr32(se, SE_GENI_M_CMD_CTRL_REG, (1U << 2));
    for (int t = 0; t < 2000; ++t) {
      if (rd32(se, SE_GENI_M_IRQ_STATUS) & (M_CMD_CANCEL_DN | M_CMD_DONE)) break;
      IODelay(10);
    }
    if (rd32(se, SE_GENI_STATUS) & 1U) {
      wr32(se, SE_GENI_M_CMD_CTRL_REG, (1U << 1));
      for (int t = 0; t < 2000; ++t) {
        if (rd32(se, SE_GENI_M_IRQ_STATUS) & M_CMD_ABORT_DN) break;
        IODelay(10);
      }
    }
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
  }

  bool init() {
    gccMap = mapPhys(kGccBase, kGccSize);
    tlmmMap = mapPhys(kTlmmBase, kTlmmSize);
    seMap = mapPhys(kI2c15Base, kI2c15Size);
    if (!gccMap || !tlmmMap || !seMap) {
      printf("GaokunEC: MMIO map failed\n");
      return false;
    }
    gcc = reinterpret_cast<volatile uint32_t *>(gccMap->getVirtualAddress());
    tlmm = reinterpret_cast<volatile uint32_t *>(tlmmMap->getVirtualAddress());
    se = reinterpret_cast<volatile uint32_t *>(seMap->getVirtualAddress());
    if (!enableClocks()) return false;

    uint32_t fw = rd32(se, GENI_FW_REVISION_RO);
    uint32_t proto = (fw >> 8) & 0xffU;
    uint32_t hwp0 = rd32(se, SE_HW_PARAM_0);
    txFifoDepth = (hwp0 >> 16) & 0x3fU;
    if (txFifoDepth < 4) txFifoDepth = 16;

    uint32_t enIo = rd32(tlmm, kEcEnGpio * 0x1000U + 4U) & 1U;
    uint32_t batIo = rd32(tlmm, kEcBatGpio * 0x1000U + 4U) & 1U;
    uint32_t intIo = rd32(tlmm, kEcIntGpio * 0x1000U + 4U) & 1U;
    printf("GaokunEC: i2c15 fw=0x%x proto=%u fifo=%u en173=%u bat41=%u int103=%u\n",
           fw, proto, txFifoDepth, enIo, batIo, intIo);
    if (proto != 3) {
      printf("GaokunEC: unexpected GENI proto=%u\n", proto);
      return false;
    }

    // Put SE into polled FIFO mode
    wr32(se, SE_GSI_EVENT_EN, 0);
    wr32(se, SE_IRQ_EN, 0);
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
    wr32(se, SE_GENI_S_IRQ_CLEAR, 0xffffffffU);
    wr32(se, SE_DMA_TX_IRQ_CLR, 0xffffffffU);
    wr32(se, SE_DMA_RX_IRQ_CLR, 0xffffffffU);
    wr32(se, SE_GENI_CGC_CTRL, rd32(se, SE_GENI_CGC_CTRL) | 0x7fU);
    wr32(se, SE_DMA_GENERAL_CFG, rd32(se, SE_DMA_GENERAL_CFG) | 0x0fU);
    wr32(se, GENI_OUTPUT_CTRL, 0x7fU);
    wr32(se, GENI_FORCE_DEFAULT_REG, 1U);
    wr32(se, 0x254U, 0);
    wr32(se, SE_GENI_DMA_MODE_EN, rd32(se, SE_GENI_DMA_MODE_EN) & ~1U);
    wr32(se, SE_GENI_RX_WATERMARK_REG, txFifoDepth > 3 ? txFifoDepth - 3 : 1);
    wr32(se, SE_GENI_RX_RFR_WM_REG, txFifoDepth > 2 ? txFifoDepth - 2 : 2);
    wr32(se, SE_GENI_M_IRQ_EN, M_CMD_DONE | M_I2C_ERR_MASK | M_RX_FIFO_WM | M_RX_FIFO_LAST | M_TX_FIFO_WM);
    configPacking8x4();

    uint32_t clkCfg = rd32(se, GENI_SER_M_CLK_CFG);
    uint32_t sclCnt = rd32(se, SE_I2C_SCL_COUNTERS);
    if ((clkCfg & 1U) == 0 || sclCnt == 0) {
      wr32(se, SE_GENI_CLK_SEL, 0);
      wr32(se, GENI_SER_M_CLK_CFG, (2U << 4) | 1U);
      wr32(se, SE_I2C_SCL_COUNTERS, (5U << 20) | (11U << 10) | 22U);
    }
    return true;
  }

  int xferWrite(uint8_t addr, const uint8_t *buf, uint32_t len, bool stretch) {
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
    wr32(se, SE_I2C_TX_TRANS_LEN, len);
    uint32_t param = ((uint32_t)(addr & 0x7fU) << 9) | (stretch ? I2C_STOP_STRETCH : 0U);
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
        if ((rd32(se, SE_GENI_TX_FIFO_STATUS) & 0x0fffffffU) >= txFifoDepth - 1) break;
        uint32_t w = 0;
        for (uint32_t b = 0; b < 4 && sent < len; ++b) w |= (uint32_t)buf[sent++] << (8 * b);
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
    wr32(se, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
    wr32(se, SE_I2C_RX_TRANS_LEN, len);
    wr32(se, SE_GENI_M_CMD0, (I2C_OP_READ << 27) | ((uint32_t)(addr & 0x7fU) << 9));
    uint32_t got = 0;
    for (uint32_t iter = 0; iter < 50000; ++iter) {
      uint32_t st = rd32(se, SE_GENI_M_IRQ_STATUS);
      if (st & M_I2C_ERR_MASK) {
        cancelAbort();
        return -(int)(st & M_I2C_ERR_MASK);
      }
      uint32_t wc = rd32(se, SE_GENI_RX_FIFO_STATUS) & 0x01ffffffU;
      for (uint32_t j = 0; j < wc && got < len; ++j) {
        uint32_t w = rd32(se, SE_GENI_RX_FIFOn);
        for (uint32_t b = 0; b < 4 && got < len; ++b) { buf[got++] = (uint8_t)(w & 0xffU); w >>= 8; }
      }
      if (st & (M_RX_FIFO_WM | M_RX_FIFO_LAST)) wr32(se, SE_GENI_M_IRQ_CLEAR, st & (M_RX_FIFO_WM | M_RX_FIFO_LAST));
      if (st & M_CMD_DONE) {
        wc = rd32(se, SE_GENI_RX_FIFO_STATUS) & 0x01ffffffU;
        for (uint32_t j = 0; j < wc && got < len; ++j) {
          uint32_t w = rd32(se, SE_GENI_RX_FIFOn);
          for (uint32_t b = 0; b < 4 && got < len; ++b) { buf[got++] = (uint8_t)(w & 0xffU); w >>= 8; }
        }
        wr32(se, SE_GENI_M_IRQ_CLEAR, st);
        return (got == len) ? 0 : -5;
      }
      IODelay(5);
    }
    cancelAbort();
    return -110;
  }

  int ecRequest(const uint8_t *req, uint32_t reqLen, uint8_t *resp, uint32_t respLen) {
    int r = xferWrite(kEcAddr, req, reqLen, true);
    if (r == 0) r = xferRead(kEcAddr, resp, respLen);
    IOSleep(3); // ACPI EC transaction pacing (2..2.5 ms in huawei-gaokun-ec.c)
    if (r != 0) return r;
    return resp[0] ? -(int)resp[0] : 0;
  }

  int ecReadByte(uint8_t reg, uint8_t *out) {
    uint8_t req[4] = {0x02, EC_READ, 0x01, reg};
    uint8_t resp[3] = {};
    int r = ecRequest(req, 4, resp, 3);
    if (r == 0) *out = resp[2];
    return r;
  }

  int ecReadMulti(uint8_t startReg, uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) {
      int r = ecReadByte((uint8_t)(startReg + i), &buf[i]);
      if (r != 0) return r;
    }
    return 0;
  }
};

struct EcSnapshot {
  bool valid = false;
  bool present = false;
  bool acOnline = false;
  bool charging = false;
  bool discharging = false;
  bool full = false;
  bool critical = false;
  bool lidOpen = true;
  uint8_t rawAdp = 0;
  uint8_t rawBatSt = 0;
  uint16_t percent = 0;
  uint16_t voltageMv = 0;
  uint16_t capMah = 0;
  uint16_t fullMah = 0;
  int16_t currentMa = 0;
  uint16_t designMah = 0;
  uint16_t designMv = 0;
  uint16_t cycles = 0;
};

static EcI2c g_ec;
static EcSnapshot g_snap;
static volatile int g_ecStage = 0;
static volatile uint32_t g_ecReads = 0;
static volatile uint32_t g_ecErrs = 0;
static volatile int g_ecLastErr = 0;
static volatile uint32_t g_lidOpen = 1U;
static volatile uint32_t g_lidEvents = 0U;
static volatile uint8_t  g_lidRaw = 0U;
static uint32_t g_lidActionEnabled = 1U;

static inline uint16_t rdLe16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

} // namespace

class GaokunBattery : public IOPMPowerSource {
  OSDeclareDefaultStructors(GaokunBattery)
  bool published = false;

  void setNum(const char *key, int64_t val) {
    const OSSymbol *sym = OSSymbol::withCString(key);
    OSNumber *n = OSNumber::withNumber((unsigned long long)val, 32);
    if (sym && n) setPSProperty(sym, n);
    OSSafeReleaseNULL(n);
    OSSafeReleaseNULL(sym);
  }
  void setFlag(const char *key, bool val) {
    const OSSymbol *sym = OSSymbol::withCString(key);
    if (sym) setPSProperty(sym, val ? kOSBooleanTrue : kOSBooleanFalse);
    OSSafeReleaseNULL(sym);
  }

public:
  void publishSnapshot(const EcSnapshot &s) {
    setBatteryInstalled(s.present);
    setExternalConnected(s.acOnline);
    setExternalChargeCapable(s.acOnline);
    setIsCharging(s.charging);
    setAtCriticalLevel(s.critical);
    uint16_t pct = s.percent > 100 ? 100 : s.percent;
    setCurrentCapacity((unsigned)pct);
    setMaxCapacity(100);
    setVoltage((unsigned)s.voltageMv);
    setAmperage((int)s.currentMa);
    if (s.cycles > 0) setCycleCount((unsigned)s.cycles);
    setTimeRemaining(0xffff);
    setFlag("FullyCharged", s.full);
    setNum("InstantAmperage", (int64_t)s.currentMa);
    if (s.capMah > 0) setNum("AppleRawCurrentCapacity", (int64_t)s.capMah);
    if (s.fullMah > 0) {
      setNum("AppleRawMaxCapacity", (int64_t)s.fullMah);
      setNum("NominalChargeCapacity", (int64_t)s.fullMah);
    }
    if (s.designMah > 0) setNum("DesignCapacity", (int64_t)s.designMah);

    if (OSDictionary *adp = OSDictionary::withCapacity(4)) {
      uint32_t fam = s.acOnline ? 0xe000400aU : 0U; // kIOPSPowerAdapterFamilyUsbC
      if (OSNumber *f = OSNumber::withNumber(fam, 32)) {
        adp->setObject(kIOPMPSAdapterDetailsFamilyKey, f);
        f->release();
      }
      if (s.acOnline) {
        if (OSNumber *w = OSNumber::withNumber(65ULL, 32)) { adp->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release(); }
        if (OSNumber *mv = OSNumber::withNumber(20000ULL, 32)) { adp->setObject(kIOPMPSAdapterDetailsVoltage, mv); mv->release(); }
        if (OSNumber *ma = OSNumber::withNumber(3250ULL, 32)) { adp->setObject(kIOPMPSAdapterDetailsAmperageKey, ma); ma->release(); }
      }
      if (const OSSymbol *k = OSSymbol::withCString(kIOPMPSAdapterDetailsKey)) {
        setPSProperty(k, adp);
        k->release();
      }
      adp->release();
    }

    if (!published) {
      published = true;
      registerService();
      g_ecStage = 4;
      printf("GaokunEC: IOPMPowerSource PUBLISHED! %u%% %umV %dmA ac=%d chg=%d full=%d cyc=%u lid=%d\n",
             pct, s.voltageMv, (int)s.currentMa, s.acOnline ? 1 : 0, s.charging ? 1 : 0,
             s.full ? 1 : 0, s.cycles, s.lidOpen ? 1 : 0);
    }
    updateStatus();
  }
};
OSDefineMetaClassAndStructors(GaokunBattery, IOPMPowerSource)

namespace {

static GaokunBattery *g_battery = nullptr;

static bool readEcInfo(EcSnapshot &s) {
  uint8_t info[12] = {};
  int r = g_ec.ecReadMulti(EC_BAT_INFO_START, info, sizeof(info));
  if (r != 0) {
    g_ecLastErr = r;
    g_ecErrs = g_ecErrs + 1;
    return false;
  }
  s.designMah = rdLe16(info + 2);
  s.designMv  = rdLe16(info + 4);
  s.cycles    = rdLe16(info + 10);
  return true;
}

static bool readEcStatus(EcSnapshot &s) {
  uint8_t adp = 0, bst = 0, lid = 0;
  int r = g_ec.ecReadByte(EC_ADP_STATUS, &adp);
  if (r == 0) r = g_ec.ecReadByte(EC_BAT_STATUS, &bst);
  if (r == 0) r = g_ec.ecReadByte(EC_LID_STATE, &lid);
  if (r != 0) {
    g_ecLastErr = r;
    g_ecErrs = g_ecErrs + 1;
    return false;
  }
  s.rawAdp   = adp;
  s.rawBatSt = bst;
  __atomic_store_n(&g_lidRaw, lid, __ATOMIC_RELEASE);
  s.acOnline = (adp & 1U) != 0;
  s.present  = (adp & 2U) != 0;
  s.lidOpen  = (lid & 2U) != 0;

  if (!s.present) {
    s.valid = true;
    return true;
  }

  uint8_t st[14] = {};
  r = g_ec.ecReadMulti(EC_BAT_STATUS_START, st, sizeof(st));
  if (r != 0) {
    g_ecLastErr = r;
    g_ecErrs = g_ecErrs + 1;
    return false;
  }
  s.percent   = rdLe16(st + 0);
  s.voltageMv = rdLe16(st + 2);
  s.capMah    = rdLe16(st + 4);
  s.fullMah   = rdLe16(st + 6);
  s.currentMa = (int16_t)rdLe16(st + 10);

  // Bitwise decode matching huawei-gaokun-battery.c (discharging overrides stale charging bit)
  s.discharging = (bst & 1U) != 0;
  s.full        = !s.discharging && ((bst & 8U) != 0 || s.percent >= 100);
  s.charging    = !s.discharging && !s.full && ((bst & 2U) != 0);
  s.critical    = !s.charging && (s.percent <= 2 && ((bst & 4U) != 0 || s.percent == 0));
  s.valid       = true;
  g_ecReads     = g_ecReads + 1;
  return true;
}

static void ecBatteryThread(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-ec-bat");
  // Let early IOKit platform settle before talking to EC
  IOSleep(1500);

  if (!g_ec.init()) {
    g_ecStage = -1;
    thread_terminate(current_thread());
    return;
  }
  g_ecStage = 2;

  // Match gaokun_psy_get_bat_present(): if bat_sta (TLMM GPIO 41) is low, pull high & poke EC 0xB2/0x90
  uint32_t batIn = EcI2c::rd32(g_ec.tlmm, kEcBatGpio * 0x1000U + 4U) & 1U;
  if (!batIn) {
    EcI2c::wr32(g_ec.tlmm, kEcBatGpio * 0x1000U + 4U, 2U); // OUT=1
    uint32_t ctl = EcI2c::rd32(g_ec.tlmm, kEcBatGpio * 0x1000U);
    EcI2c::wr32(g_ec.tlmm, kEcBatGpio * 0x1000U, ctl | (1U << 9)); // OE=1
    uint8_t poke[4] = {0x02, 0xB2, 0x01, 0x90};
    uint8_t resp[2] = {};
    (void)g_ec.ecRequest(poke, 4, resp, 2);
  }

  // Register GaokunBattery metaclass late & attach to IOPlatformExpert
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) {
    g_ecStage = -2;
    thread_terminate(current_thread());
    return;
  }
  gaokun_ec_static_init();
  if (OSMetaClass::postModLoad(handle)) {
    g_ecStage = -3;
    thread_terminate(current_thread());
    return;
  }

  g_battery = OSTypeAlloc(GaokunBattery);
  if (!g_battery || !g_battery->init() || !g_battery->attach(IOService::getPlatform())) {
    OSSafeReleaseNULL(g_battery);
    g_ecStage = -4;
    thread_terminate(current_thread());
    return;
  }
  g_ecStage = 3;

  bool gotInfo = false;
  uint32_t batLoop = 0;
  uint32_t tick = 0;
  bool lidInit = false;
  bool stableLid = true;
  bool pendingLid = true;
  uint32_t pendingCount = 0;
  uint32_t lockRetryTicks = 0U;
  bool lockRetried = false;

  for (;;) {
    bool curLid = stableLid;
    bool lidValid = false;

    if ((tick % 33U) == 0U) {
      EcSnapshot s = g_snap;
      if (readEcStatus(s)) {
        if (s.present && (!gotInfo || (batLoop % 30U) == 0U)) {
          if (readEcInfo(s)) gotInfo = true;
        }
        g_snap = s;
        if (g_battery) g_battery->publishSnapshot(s);
        curLid = s.lidOpen;
        lidValid = true;
        ++batLoop;
      }
    } else {
      uint8_t lidByte = 0;
      if (g_ec.ecReadByte(EC_LID_STATE, &lidByte) == 0) {
        __atomic_store_n(&g_lidRaw, lidByte, __ATOMIC_RELEASE);
        curLid = (lidByte & 2U) != 0U;
        lidValid = true;
        g_snap.lidOpen = curLid;
      }
    }

    if (lidValid) {
      if (!lidInit) {
        lidInit = true;
        stableLid = curLid;
        pendingLid = curLid;
        pendingCount = 0;
        __atomic_store_n(&g_lidOpen, stableLid ? 1U : 0U, __ATOMIC_RELEASE);
      } else if (curLid == stableLid) {
        pendingCount = 0;
      } else {
        if (curLid == pendingLid) {
          ++pendingCount;
        } else {
          pendingLid = curLid;
          pendingCount = 1U;
        }
        if (pendingCount >= 2U) {
          stableLid = curLid;
          pendingCount = 0U;
          __atomic_store_n(&g_lidOpen, stableLid ? 1U : 0U, __ATOMIC_RELEASE);
          __atomic_add_fetch(&g_lidEvents, 1U, __ATOMIC_ACQ_REL);
          if (!stableLid) {
            lockRetried = false;
            lockRetryTicks = 0U;
            if (g_lidActionEnabled != 0U) {
              IOSleep(120);
              uint8_t lidCheck = 0;
              if (g_ec.ecReadByte(EC_LID_STATE, &lidCheck) == 0) {
                __atomic_store_n(&g_lidRaw, lidCheck, __ATOMIC_RELEASE);
                if ((lidCheck & 2U) == 0U && gaokun_bl_is_off() == 0U) {
                  printf("GaokunEC: lid CLOSED -> locking screen\n");
                  gaokun_buttons_inject_power_tap();
                  lockRetryTicks = 8U;
                }
              }
            }
          } else {
            lockRetryTicks = 0U;
            lockRetried = false;
            if (g_lidActionEnabled != 0U && gaokun_bl_is_off() != 0U) {
              printf("GaokunEC: lid OPENED -> waking screen\n");
              gaokun_buttons_inject_power_tap();
            }
          }
        }
      }
    }

    if (lockRetryTicks > 0U) {
      --lockRetryTicks;
      if (lockRetryTicks == 0U && !stableLid && !lockRetried &&
          g_lidActionEnabled != 0U && gaokun_bl_is_off() == 0U) {
        lockRetried = true;
        printf("GaokunEC: lid still CLOSED & lit -> retry lock\n");
        gaokun_buttons_inject_power_tap();
      }
    }

    ++tick;
    IOSleep(150);
  }
}

} // namespace

extern "C" {

void gaokun_ec_battery_probe(void) {
  unsigned en = 0;
  if (!PE_parse_boot_argn("gaokun-ec", &en, sizeof(en)) || en != 1) return;
  PE_parse_boot_argn("gaokun-lid", &g_lidActionEnabled, sizeof(g_lidActionEnabled));
  if (g_ecStage != 0) return;
  g_ecStage = 1;
  thread_t th = nullptr;
  if (kernel_thread_start(ecBatteryThread, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  } else {
    g_ecStage = -5;
  }
}

void gaokun_ec_diag_print(int sec) {
  if (!g_ecStage) return;
  printf("[GAOKUN-DIAG +%ds] EC-BAT: st=%d rd=%u err=%u(%d) %u%% %umV %dmA cap=%u/%u/%umAh cyc=%u ac=%d chg=%d lid=%d raw=(%02x,%02x)\n",
         sec, g_ecStage, g_ecReads, g_ecErrs, g_ecLastErr,
         g_snap.percent, g_snap.voltageMv, (int)g_snap.currentMa,
         g_snap.capMah, g_snap.fullMah, g_snap.designMah, g_snap.cycles,
         g_snap.acOnline ? 1 : 0, g_snap.charging ? 1 : 0, g_snap.lidOpen ? 1 : 0,
         g_snap.rawAdp, g_snap.rawBatSt);
}

uint32_t gaokun_ec_is_lid_open(void) {
  return __atomic_load_n(&g_lidOpen, __ATOMIC_ACQUIRE);
}

void gaokun_ec_get_hud_lid(uint32_t *lidOpen, uint32_t *lidEvents, uint8_t *lidRaw) {
  if (lidOpen) *lidOpen = __atomic_load_n(&g_lidOpen, __ATOMIC_ACQUIRE);
  if (lidEvents) *lidEvents = __atomic_load_n(&g_lidEvents, __ATOMIC_ACQUIRE);
  if (lidRaw) *lidRaw = __atomic_load_n(&g_lidRaw, __ATOMIC_ACQUIRE);
}

} // extern "C"
