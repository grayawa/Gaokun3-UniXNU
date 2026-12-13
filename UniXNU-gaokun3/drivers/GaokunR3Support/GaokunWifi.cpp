// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunWifi.cpp: Milestone R13 Stage 1 PCIe4 hardware bring-up & MHI/BAR0 probe for WCN6855
// on Huawei MateBook E Go (gaokun3 / SC8280XP). Boot-arg gated (`gaokun-wifi=1`).

#include "GaokunQcomBus.h"

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/systm.h>

namespace {

// SC8280XP PCIe4 & WCN6855 constants (sc8280xp.dtsi, sc8280xp-huawei-gaokun3.dts, gcc-sc8280xp.c)
constexpr uint64_t kGccBase  = 0x00100000ULL;
constexpr uint64_t kGccSize  = 0x000C0000ULL;
constexpr uint64_t kTlmmBase = 0x0F100000ULL;
constexpr uint64_t kTlmmSize = 0x000C0000ULL;
constexpr uint64_t kParfBase = 0x01C00000ULL;
constexpr uint64_t kParfSize = 0x00003000ULL;
constexpr uint64_t kPhyBase  = 0x01C06000ULL;
constexpr uint64_t kPhySize  = 0x00002000ULL;
constexpr uint64_t kDbiBase  = 0x30000000ULL;
constexpr uint64_t kDbiSize  = 0x00001000ULL;
constexpr uint64_t kAtuBase  = 0x30001000ULL;
constexpr uint64_t kAtuSize  = 0x00001000ULL;
constexpr uint64_t kCfgBase  = 0x30100000ULL;
constexpr uint64_t kCfgSize  = 0x00001000ULL;
constexpr uint64_t kMemBase  = 0x30300000ULL;
constexpr uint64_t kMemSize  = 0x01D00000ULL;

// TLMM GPIOs (sc8280xp-huawei-gaokun3.dts)
constexpr uint32_t kGpioWlanEn = 134U; // func 0 output active-high, 8mA
constexpr uint32_t kGpioWake   = 139U; // func 0 input
constexpr uint32_t kGpioClkReq = 140U; // func 1 (pcie4_clkreq), 2mA, pull-up
constexpr uint32_t kGpioPerst  = 141U; // func 0 output active-low, 2mA

// GCC registers (gcc-sc8280xp.c)
constexpr uint32_t kGccGpll0Mode   = 0x00000U;
constexpr uint32_t kGccGpll0Vote   = 0x52028U;
constexpr uint32_t kGccVote52000   = 0x52000U;
constexpr uint32_t kGccVote52008   = 0x52008U;
constexpr uint32_t kGccVote52018   = 0x52018U;
constexpr uint32_t kGccVote52020   = 0x52020U;
constexpr uint32_t kGccGdscVote    = 0x52128U; // bit 6 clear = uncollapse pcie_4_gdsc
constexpr uint32_t kGccPcie4Bcr    = 0x6b000U;
constexpr uint32_t kGccGdscr       = 0x6b004U; // bit 31 = PWR_ON
constexpr uint32_t kGccRchngRcg    = 0x6b044U; // gcc_pcie_4_phy_rchng_clk_src
constexpr uint32_t kGccPipeMux     = 0x6b05cU; // gcc_pcie_4_pipe_clk_src (0=PHY, 2=BI_TCXO)
constexpr uint32_t kGccAuxRcg      = 0x6b064U; // gcc_pcie_4_aux_clk_src
constexpr uint32_t kGccPhyBcr      = 0x6b308U;
constexpr uint32_t kGccPhyNocsrBcr = 0x6b30cU;
constexpr uint32_t kGccClkRef      = 0x8c030U; // gcc_pcie_4_clkref_clk (enable & halt)

// PARF offsets (pcie-qcom.c qcom_pcie_init_2_7_0 + cfg_sc8280xp)
constexpr uint32_t kParfSysCtrl      = 0x000U;
constexpr uint32_t kParfPmCtrl       = 0x020U;
constexpr uint32_t kParfPhyCtrl      = 0x040U;
constexpr uint32_t kParfMhiClkRst    = 0x174U;
constexpr uint32_t kParfAxiHaltV2    = 0x1a8U;
constexpr uint32_t kParfLtssm        = 0x1b0U;
constexpr uint32_t kParfSidOff       = 0x234U;
constexpr uint32_t kParfDbiBaseV2    = 0x350U;
constexpr uint32_t kParfDbiBaseV2Hi  = 0x354U;
constexpr uint32_t kParfSlvSpaceV2   = 0x358U;
constexpr uint32_t kParfSlvSpaceV2Hi = 0x35cU;
constexpr uint32_t kParfWrBlkBase    = 0x360U;
constexpr uint32_t kParfWrBlkBaseHi  = 0x364U;
constexpr uint32_t kParfWrBlkLim     = 0x368U;
constexpr uint32_t kParfWrBlkLimHi   = 0x36cU;
constexpr uint32_t kParfRdBlkBase    = 0x370U;
constexpr uint32_t kParfRdBlkBaseHi  = 0x374U;
constexpr uint32_t kParfRdBlkLim     = 0x378U;
constexpr uint32_t kParfRdBlkLimHi   = 0x37cU;
constexpr uint32_t kParfEcamBase     = 0x380U;
constexpr uint32_t kParfEcamBaseHi   = 0x384U;
constexpr uint32_t kParfNoSnoop      = 0x3d4U;
constexpr uint32_t kParfAtuBase      = 0x634U;
constexpr uint32_t kParfAtuBaseHi    = 0x638U;
constexpr uint32_t kParfDeviceType   = 0x1000U;
constexpr uint32_t kParfBdfToSidCfg  = 0x2c00U;

// QMP v5 Gen3x1 PHY bases & PCS controls (phy-qcom-qmp-pcie.c)
constexpr uint32_t kPhySerdesBase  = 0x0000U;
constexpr uint32_t kPhyPcsBase     = 0x0200U;
constexpr uint32_t kPhyPcsMiscBase = 0x0600U;
constexpr uint32_t kPhyTxBase      = 0x0E00U;
constexpr uint32_t kPhyRxBase      = 0x1000U;
constexpr uint32_t kPcsSwReset     = 0x000U;
constexpr uint32_t kPcsStatus1     = 0x014U;
constexpr uint32_t kPcsPwrdnCtrl   = 0x040U;
constexpr uint32_t kPcsStartCtrl   = 0x044U;

struct PhyCfg {
    uint16_t off;
    uint8_t  val;
};

constexpr PhyCfg kPhySerdesTbl[] = {
    {0x010U, 0x00U}, {0x01cU, 0x31U}, {0x020U, 0x01U}, {0x024U, 0xdeU},
    {0x028U, 0x07U}, {0x030U, 0x4cU}, {0x034U, 0x06U}, {0x048U, 0x90U},
    {0x058U, 0x0fU}, {0x074U, 0x06U}, {0x078U, 0x06U}, {0x07cU, 0x16U},
    {0x080U, 0x16U}, {0x084U, 0x36U}, {0x088U, 0x36U}, {0x094U, 0x08U},
    {0x0a4U, 0x42U}, {0x0acU, 0x0aU}, {0x0b0U, 0x1aU}, {0x0b4U, 0x14U},
    {0x0b8U, 0x34U}, {0x0bcU, 0x82U}, {0x0c4U, 0x68U}, {0x0ccU, 0x55U},
    {0x0d0U, 0x55U}, {0x0d4U, 0x03U}, {0x0d8U, 0xabU}, {0x0dcU, 0xaaU},
    {0x0e0U, 0x02U}, {0x10cU, 0x02U}, {0x110U, 0x24U}, {0x118U, 0xb4U},
    {0x11cU, 0x03U}, {0x154U, 0x34U}, {0x158U, 0x01U}, {0x16cU, 0x08U},
    {0x1acU, 0xb9U}, {0x1b0U, 0x1eU}, {0x1b4U, 0x94U}, {0x1b8U, 0x18U},
    {0x1bcU, 0x11U}, {0x050U, 0x07U},
};

constexpr PhyCfg kPhyTxTbl[] = {
    {0x0e4U, 0x20U}, {0x084U, 0x75U}, {0x090U, 0x3fU}, {0x03cU, 0x1dU}, {0x040U, 0x0cU},
};

constexpr PhyCfg kPhyRxTbl[] = {
    {0x15cU, 0x7fU}, {0x160U, 0xffU}, {0x164U, 0xbfU}, {0x168U, 0x3fU},
    {0x16cU, 0xd8U}, {0x170U, 0xdcU}, {0x174U, 0xdcU}, {0x178U, 0x5cU},
    {0x17cU, 0x34U}, {0x180U, 0xa6U}, {0x0ccU, 0xf0U}, {0x190U, 0x34U},
    {0x0d8U, 0x07U}, {0x0dcU, 0x00U}, {0x04cU, 0x08U}, {0x050U, 0x08U},
    {0x044U, 0xf0U}, {0x1a4U, 0x38U},
};

constexpr PhyCfg kPhyPcsTbl[] = {
    {0x0dcU, 0x05U}, {0x188U, 0x77U}, {0x198U, 0x0bU},
};

constexpr PhyCfg kPhyPcsMiscTbl[] = {
    {0x094U, 0x00U}, {0x054U, 0x00U}, {0x0a8U, 0x0fU}, {0x020U, 0xc1U},
};

enum {
    kStageOff    = 0,
    kStageMapped = 1,
    kStageRails  = 2,
    kStagePins   = 3,
    kStageClocks = 4,
    kStageParf   = 5,
    kStagePhy    = 6,
    kStageLink   = 7,
    kStageCfg    = 8,
    kStageBar    = 9,
};

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct WifiState {
    Window gcc;
    Window tlmm;
    Window parf;
    Window phy;
    Window dbi;
    Window atu;
    Window cfg;

    volatile int stage;
    volatile int err;
    uint32_t railMask;
    uint32_t gdscOn;
    uint32_t haltMask;
    uint32_t pcsStatus;
    uint32_t sidCfg;
    uint32_t sidOff;
    uint32_t portDebug0;
    uint32_t portDebug1;
    uint32_t lnkMs;
    uint16_t lnkSta;
    uint16_t vid;
    uint16_t did;
    uint32_t classRev;
    uint32_t bar0;
    uint32_t barSize;
    uint32_t mhiRegLen;
    uint32_t mhiVer;
    uint32_t mhiCfg;
    uint32_t bhiOff;
    uint32_t mhiStat;
    uint32_t bhiEe;
    uint32_t bhiStat;
    uint32_t tcsrSoc;
    int workerStarted;
};

WifiState gWifi = {};

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

bool mapWindow(Window &w, uint64_t pa, uint64_t size) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void releaseWindow(Window &w) {
    if (w.map) w.map->release();
    w = {};
}

inline uint32_t rd32(const Window &w, uint32_t off) {
    return w.va[off / 4U];
}

inline void wr32(const Window &w, uint32_t off, uint32_t val) {
    w.va[off / 4U] = val;
    barrier();
}

inline void failAt(int st, int err) {
    gWifi.err = err;
    __atomic_store_n(&gWifi.stage, -st, __ATOMIC_RELEASE);
}

inline void setStage(int st) {
    __atomic_store_n(&gWifi.stage, st, __ATOMIC_RELEASE);
}

void setPin(uint32_t gpio, uint32_t cfg, int out = -1) {
    if (out >= 0) {
        wr32(gWifi.tlmm, gpio * 0x1000U + 0x4U, out ? 2U : 0U);
    }
    wr32(gWifi.tlmm, gpio * 0x1000U, cfg);
}

bool waitClear(const Window &w, uint32_t off, uint32_t mask, unsigned tries) {
    for (unsigned i = 0; i < tries; ++i) {
        if ((rd32(w, off) & mask) == 0U) return true;
        IODelay(100);
    }
    return (rd32(w, off) & mask) == 0U;
}

bool waitSet(const Window &w, uint32_t off, uint32_t mask, unsigned tries) {
    for (unsigned i = 0; i < tries; ++i) {
        if ((rd32(w, off) & mask) == mask) return true;
        IODelay(100);
    }
    return (rd32(w, off) & mask) == mask;
}

template <size_t N>
void writePhyTbl(uint32_t base, const PhyCfg (&tbl)[N]) {
    for (size_t i = 0; i < N; ++i) {
        wr32(gWifi.phy, base + tbl[i].off, tbl[i].val);
    }
}

uint64_t nowMs() {
    uint64_t t = 0, ns = 0;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns / 1000000ULL;
}

int voteRails() {
    static constexpr struct {
        const char *name;
        uint32_t mv;
    } kRails[6] = {
        {"smpb10", 1800U},
        {"smpb11", 1272U},
        {"smpb12", 984U},
        {"smpc1",  1900U},
        {"ldod6",  880U},
        {"ldod4",  1200U},
    };
    int busRc = gaokun_qcom_bus_init();
    if (busRc != 0) return busRc;

    int firstErr = 0;
    uint32_t mask = 0U;
    for (unsigned i = 0; i < 6U; ++i) {
        int rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 0U, kRails[i].mv);
        if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 8U, 7U); // HPM
        if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 4U, 1U); // enable
        if (rc != 0) {
            if (firstErr == 0) firstErr = rc;
            printf("[GAOKUN-WIFI] rail %s vote failed rc=%d\n", kRails[i].name, rc);
        } else {
            mask |= (1U << i);
        }
        IOSleep(2);
    }
    gWifi.railMask = mask;
    return (mask == 0x3FU) ? 0 : (firstErr ? firstErr : -EIO);
}

void setupPins() {
    setPin(kGpioPerst, (1U << 9), 0);                    // PERST# asserted (LOW)
    setPin(kGpioClkReq, (1U << 2) | 3U);                 // func 1 (pcie4_clkreq), 2mA, pull-up
    setPin(kGpioWake, 3U);                               // func 0 input, pull-up
    setPin(kGpioWlanEn, (3U << 6) | (1U << 9), 0);       // WLAN_EN LOW
    IOSleep(150);
    setPin(kGpioWlanEn, (3U << 6) | (1U << 9), 1);       // WLAN_EN HIGH
    IOSleep(60);
}

int setupClocks() {
    // Enable PCIE_4_GDSC (collapse_ctrl BIT(6) clear, fallback GDSCR BIT(0) clear)
    wr32(gWifi.gcc, kGccGdscVote, rd32(gWifi.gcc, kGccGdscVote) & ~(1U << 6));
    if (!waitSet(gWifi.gcc, kGccGdscr, (1U << 31), 50)) {
        wr32(gWifi.gcc, kGccGdscr, rd32(gWifi.gcc, kGccGdscr) & ~1U);
    }
    const bool gdscReady = waitSet(gWifi.gcc, kGccGdscr, (1U << 31), 100);
    gWifi.gdscOn = gdscReady ? 1U : 0U;
    if (!gdscReady) {
        printf("[GAOKUN-WIFI] PCIE_4_GDSC timeout gdscr=0x%x vote=0x%x\n",
               rd32(gWifi.gcc, kGccGdscr), rd32(gWifi.gcc, kGccGdscVote));
        return -ETIMEDOUT;
    }

    // Ensure GPLL0 is on (300 MHz GPLL0_OUT_EVEN for rchng 100 MHz)
    wr32(gWifi.gcc, kGccGpll0Vote, rd32(gWifi.gcc, kGccGpll0Vote) | 1U);
    if (!waitSet(gWifi.gcc, kGccGpll0Mode, (1U << 31), 20)) return -ETIMEDOUT;

    // aux_clk_src = BI_TCXO (19.2 MHz)
    wr32(gWifi.gcc, kGccAuxRcg + 0x04U, 0U);
    wr32(gWifi.gcc, kGccAuxRcg, rd32(gWifi.gcc, kGccAuxRcg) | 1U);
    if (!waitClear(gWifi.gcc, kGccAuxRcg, 1U, 50)) return -ETIMEDOUT;

    // rchng_clk_src = GPLL0_OUT_EVEN (src=6) / 3 (HID=5 -> 100 MHz)
    wr32(gWifi.gcc, kGccRchngRcg + 0x04U, (6U << 8) | 5U);
    wr32(gWifi.gcc, kGccRchngRcg, rd32(gWifi.gcc, kGccRchngRcg) | 1U);
    if (!waitClear(gWifi.gcc, kGccRchngRcg, 1U, 50)) return -ETIMEDOUT;

    // Park pipe_clk_src on BI_TCXO during reset
    wr32(gWifi.gcc, kGccPipeMux, 2U);

    // Vote controller, NoC, TBU, and rchng branch clocks
    wr32(gWifi.gcc, kGccVote52008, rd32(gWifi.gcc, kGccVote52008) |
         (1U << 0) | (1U << 1) | (1U << 2) | (1U << 3) | (1U << 5));
    wr32(gWifi.gcc, kGccVote52000, rd32(gWifi.gcc, kGccVote52000) |
         (1U << 12) | (1U << 19) | (1U << 22));
    wr32(gWifi.gcc, kGccVote52018, rd32(gWifi.gcc, kGccVote52018) | (1U << 13));
    wr32(gWifi.gcc, kGccVote52020, rd32(gWifi.gcc, kGccVote52020) | (1U << 10));
    wr32(gWifi.gcc, kGccClkRef, rd32(gWifi.gcc, kGccClkRef) | 1U);

    static constexpr uint32_t kHalts[7] = {
        0x6b010U, 0x6b014U, 0x6b024U, 0x6b028U, 0x6b040U, 0x6b084U, 0x8c030U,
    };
    uint32_t haltMask = 0U;
    for (unsigned t = 0; t < 100U; ++t) {
        haltMask = 0U;
        for (unsigned i = 0; i < 7U; ++i) {
            const uint32_t v = rd32(gWifi.gcc, kHalts[i]);
            if ((v & (1U << 31)) && !(v & 2U)) haltMask |= (1U << i);
        }
        if (haltMask == 0U) break;
        IODelay(10);
    }
    gWifi.haltMask = haltMask;
    if (haltMask != 0U) {
        printf("[GAOKUN-WIFI] GCC halts off mask=0x%x\n", haltMask);
        return -EIO;
    }

    // Pulse GCC_PCIE_4_BCR
    wr32(gWifi.gcc, kGccPcie4Bcr, rd32(gWifi.gcc, kGccPcie4Bcr) | 1U);
    IODelay(1000);
    wr32(gWifi.gcc, kGccPcie4Bcr, rd32(gWifi.gcc, kGccPcie4Bcr) & ~1U);
    IODelay(2000);
    return 0;
}

void setupParf() {
    wr32(gWifi.parf, kParfDeviceType, 4U);
    wr32(gWifi.parf, kParfPhyCtrl, rd32(gWifi.parf, kParfPhyCtrl) & ~1U);
    wr32(gWifi.parf, kParfDbiBaseV2, static_cast<uint32_t>(kDbiBase));
    wr32(gWifi.parf, kParfDbiBaseV2Hi, static_cast<uint32_t>(kDbiBase >> 32));
    wr32(gWifi.parf, kParfAtuBase, static_cast<uint32_t>(kAtuBase));
    wr32(gWifi.parf, kParfAtuBaseHi, static_cast<uint32_t>(kAtuBase >> 32));
    wr32(gWifi.parf, kParfSlvSpaceV2, 0U);
    wr32(gWifi.parf, kParfSlvSpaceV2Hi, 0x80000000U);
    wr32(gWifi.parf, kParfSysCtrl, rd32(gWifi.parf, kParfSysCtrl) & ~(1U << 29));
    wr32(gWifi.parf, kParfMhiClkRst, rd32(gWifi.parf, kParfMhiClkRst) | (1U << 4));
    wr32(gWifi.parf, kParfPmCtrl, rd32(gWifi.parf, kParfPmCtrl) & ~(1U << 5));
    wr32(gWifi.parf, kParfAxiHaltV2, rd32(gWifi.parf, kParfAxiHaltV2) | (1U << 31));
    wr32(gWifi.parf, kParfNoSnoop, (1U << 1) | (1U << 3));
}

int setupPhy() {
    // Assert PHY BCR & nocsr BCR, then release PHY BCR
    wr32(gWifi.gcc, kGccPhyBcr, rd32(gWifi.gcc, kGccPhyBcr) | 1U);
    wr32(gWifi.gcc, kGccPhyNocsrBcr, rd32(gWifi.gcc, kGccPhyNocsrBcr) | 1U);
    IODelay(300);
    wr32(gWifi.gcc, kGccPhyBcr, rd32(gWifi.gcc, kGccPhyBcr) & ~1U);

    wr32(gWifi.phy, kPhyPcsBase + kPcsPwrdnCtrl,
         rd32(gWifi.phy, kPhyPcsBase + kPcsPwrdnCtrl) | 0x03U);

    writePhyTbl(kPhySerdesBase, kPhySerdesTbl);
    writePhyTbl(kPhyTxBase, kPhyTxTbl);
    writePhyTbl(kPhyRxBase, kPhyRxTbl);
    writePhyTbl(kPhyPcsBase, kPhyPcsTbl);
    writePhyTbl(kPhyPcsMiscBase, kPhyPcsMiscTbl);

    // Switch pipe clock to PHY output and vote pipe branches
    wr32(gWifi.gcc, kGccPipeMux, 0U);
    wr32(gWifi.gcc, kGccVote52008, rd32(gWifi.gcc, kGccVote52008) | (1U << 4));
    wr32(gWifi.gcc, kGccVote52018, rd32(gWifi.gcc, kGccVote52018) | (1U << 16));

    // Deassert nocsr reset, bring SerDes + PCS out of reset
    wr32(gWifi.gcc, kGccPhyNocsrBcr, rd32(gWifi.gcc, kGccPhyNocsrBcr) & ~1U);
    wr32(gWifi.phy, kPhyPcsBase + kPcsSwReset,
         rd32(gWifi.phy, kPhyPcsBase + kPcsSwReset) & ~1U);
    wr32(gWifi.phy, kPhyPcsBase + kPcsStartCtrl,
         rd32(gWifi.phy, kPhyPcsBase + kPcsStartCtrl) | 0x03U);
    IODelay(1200);

    const bool ok = waitClear(gWifi.phy, kPhyPcsBase + kPcsStatus1, (1U << 6), 500);
    gWifi.pcsStatus = rd32(gWifi.phy, kPhyPcsBase + kPcsStatus1) & 0xFFFFU;
    if (!ok) {
        printf("[GAOKUN-WIFI] QMP PHY timeout PCS_STATUS1=0x%x\n", gWifi.pcsStatus);
        return -ETIMEDOUT;
    }
    return 0;
}

int trainLink() {
    const uint64_t blkBase = kDbiBase + 0x1000ULL;
    const uint64_t blkLim  = kDbiBase + 0xFFFFFULL;
    wr32(gWifi.parf, kParfEcamBase, static_cast<uint32_t>(kDbiBase));
    wr32(gWifi.parf, kParfEcamBaseHi, static_cast<uint32_t>(kDbiBase >> 32));
    wr32(gWifi.parf, kParfWrBlkBase, static_cast<uint32_t>(blkBase));
    wr32(gWifi.parf, kParfWrBlkBaseHi, static_cast<uint32_t>(blkBase >> 32));
    wr32(gWifi.parf, kParfWrBlkLim, static_cast<uint32_t>(blkLim));
    wr32(gWifi.parf, kParfWrBlkLimHi, static_cast<uint32_t>(blkLim >> 32));
    wr32(gWifi.parf, kParfRdBlkBase, static_cast<uint32_t>(blkBase));
    wr32(gWifi.parf, kParfRdBlkBaseHi, static_cast<uint32_t>(blkBase >> 32));
    wr32(gWifi.parf, kParfRdBlkLim, static_cast<uint32_t>(blkLim));
    wr32(gWifi.parf, kParfRdBlkLimHi, static_cast<uint32_t>(blkLim >> 32));

    gWifi.sidCfg = rd32(gWifi.parf, kParfBdfToSidCfg);
    gWifi.sidOff = rd32(gWifi.parf, kParfSidOff);

    wr32(gWifi.dbi, 0x18U, 0x00010100U);                  // pri=0, sec=1, sub=1
    wr32(gWifi.dbi, 0x04U, rd32(gWifi.dbi, 0x04U) | 0x6U); // MEM + Bus Master
    wr32(gWifi.dbi, 0xa0U, (rd32(gWifi.dbi, 0xa0U) & ~0xFU) | 2U); // Target Gen2

    IOSleep(100);
    setPin(kGpioPerst, (1U << 9), 1);                     // Release PERST# (HIGH)
    IODelay(1000);
    wr32(gWifi.parf, kParfLtssm, rd32(gWifi.parf, kParfLtssm) | (1U << 8));

    const uint64_t t0 = nowMs();
    unsigned ms = 0U;
    for (; ms < 1000U; ++ms) {
        const uint32_t d0 = rd32(gWifi.dbi, 0x728U);
        const uint32_t d1 = rd32(gWifi.dbi, 0x72cU);
        if ((d1 & (1U << 4)) && ((d0 & 0x3FU) == 0x11U)) break;
        IOSleep(1);
    }
    const uint64_t elapsed = nowMs() - t0;
    gWifi.lnkMs = static_cast<uint32_t>(elapsed);
    gWifi.portDebug0 = rd32(gWifi.dbi, 0x728U);
    gWifi.portDebug1 = rd32(gWifi.dbi, 0x72cU);
    gWifi.lnkSta = static_cast<uint16_t>(rd32(gWifi.dbi, 0x80U) >> 16);
    if (ms == 1000U) {
        printf("[GAOKUN-WIFI] link timeout dbg0=0x%x dbg1=0x%x lnksta=0x%x\n",
               gWifi.portDebug0, gWifi.portDebug1, gWifi.lnkSta);
        return -ETIMEDOUT;
    }
    return 0;
}

int probeConfig() {
    wr32(gWifi.atu, 0x08U, static_cast<uint32_t>(kCfgBase));
    wr32(gWifi.atu, 0x0cU, static_cast<uint32_t>(kCfgBase >> 32));
    wr32(gWifi.atu, 0x10U, static_cast<uint32_t>(kCfgBase + 0xFFFFFULL));
    wr32(gWifi.atu, 0x20U, static_cast<uint32_t>((kCfgBase + 0xFFFFFULL) >> 32));
    wr32(gWifi.atu, 0x14U, (1U << 24));
    wr32(gWifi.atu, 0x18U, 0U);
    wr32(gWifi.atu, 0x00U, 0x4U);                         // CFG0
    wr32(gWifi.atu, 0x04U, (1U << 31));
    if (!waitSet(gWifi.atu, 0x04U, (1U << 31), 20)) return -EIO;

    const uint32_t id = rd32(gWifi.cfg, 0x00U);
    gWifi.vid = static_cast<uint16_t>(id & 0xFFFFU);
    gWifi.did = static_cast<uint16_t>(id >> 16);
    gWifi.classRev = rd32(gWifi.cfg, 0x08U);
    if (gWifi.vid != 0x17CBU) {
        printf("[GAOKUN-WIFI] unexpected PCI ID %04x:%04x class=%08x\n",
               gWifi.vid, gWifi.did, gWifi.classRev);
        return -ENODEV;
    }
    return 0;
}

int probeBarAndMhi() {
    constexpr uint32_t r1 = 0x200U;
    wr32(gWifi.atu, r1 + 0x08U, static_cast<uint32_t>(kMemBase));
    wr32(gWifi.atu, r1 + 0x0cU, static_cast<uint32_t>(kMemBase >> 32));
    wr32(gWifi.atu, r1 + 0x10U, static_cast<uint32_t>(kMemBase + kMemSize - 1ULL));
    wr32(gWifi.atu, r1 + 0x20U, static_cast<uint32_t>((kMemBase + kMemSize - 1ULL) >> 32));
    wr32(gWifi.atu, r1 + 0x14U, static_cast<uint32_t>(kMemBase));
    wr32(gWifi.atu, r1 + 0x18U, static_cast<uint32_t>(kMemBase >> 32));
    wr32(gWifi.atu, r1 + 0x00U, 0x0U);                    // MEM
    wr32(gWifi.atu, r1 + 0x04U, (1U << 31));
    if (!waitSet(gWifi.atu, r1 + 0x04U, (1U << 31), 20)) return -EIO;

    wr32(gWifi.dbi, 0x20U, static_cast<uint32_t>(((kMemBase + kMemSize - 1ULL) & 0xFFF00000ULL) |
                                                 ((kMemBase >> 16) & 0xFFF0U)));

    const uint32_t saved = rd32(gWifi.cfg, 0x10U);
    wr32(gWifi.cfg, 0x10U, 0xFFFFFFFFU);
    const uint32_t mask = rd32(gWifi.cfg, 0x10U);
    wr32(gWifi.cfg, 0x10U, saved);
    const uint32_t size = ~(mask & ~0xFU) + 1U;
    if ((mask & ~0xFU) == 0U || size == 0U || size > kMemSize) return -ENOMEM;

    const uint32_t barAddr = static_cast<uint32_t>((kMemBase + size - 1ULL) & ~static_cast<uint64_t>(size - 1U));
    wr32(gWifi.cfg, 0x10U, barAddr | (mask & 0xFU));
    if ((mask & 6U) == 4U) wr32(gWifi.cfg, 0x14U, 0U);
    wr32(gWifi.cfg, 0x04U, (rd32(gWifi.cfg, 0x04U) & 0xFFFFU) | 0x6U);

    // Disable endpoint ASPM L0s/L1
    uint8_t cap = static_cast<uint8_t>(rd32(gWifi.cfg, 0x34U) & 0xFFU);
    for (unsigned g = 0U; cap >= 0x40U && g < 48U; ++g) {
        const uint32_t w = rd32(gWifi.cfg, cap);
        if ((w & 0xFFU) == 0x10U) {
            wr32(gWifi.cfg, cap + 0x10U, rd32(gWifi.cfg, cap + 0x10U) & ~3U);
            break;
        }
        cap = static_cast<uint8_t>((w >> 8) & 0xFFU);
    }
    gWifi.bar0 = rd32(gWifi.cfg, 0x10U);
    gWifi.barSize = size;

    Window bar = {};
    const uint32_t mapLen = (size < 0x20000U) ? size : 0x20000U;
    if (!mapWindow(bar, barAddr, mapLen)) return -ENOMEM;
    gWifi.mhiRegLen = rd32(bar, 0x00U);
    gWifi.mhiVer    = rd32(bar, 0x08U);
    gWifi.mhiCfg    = rd32(bar, 0x10U);
    gWifi.bhiOff    = rd32(bar, 0x28U);
    gWifi.mhiStat   = rd32(bar, 0x48U);
    gWifi.tcsrSoc   = rd32(bar, 0x224U);
    if (gWifi.bhiOff != 0U && gWifi.bhiOff <= mapLen - 0x40U) {
        gWifi.bhiEe   = rd32(bar, gWifi.bhiOff + 0x28U);
        gWifi.bhiStat = rd32(bar, gWifi.bhiOff + 0x2cU);
    }
    releaseWindow(bar);
    if (gWifi.mhiVer == 0xFFFFFFFFU || gWifi.mhiVer == 0U) return -EIO;
    return 0;
}

extern "C" void gaokun_wifi_stack_run(uint64_t barPa, uint32_t barBytes);

void wifiWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "gaokun-wifi");
    IOSleep(4000); // Let USB & BT initial bring-up settle first.

    setStage(kStageMapped);
    if (!mapWindow(gWifi.gcc,  kGccBase,  kGccSize)  ||
        !mapWindow(gWifi.tlmm, kTlmmBase, kTlmmSize) ||
        !mapWindow(gWifi.parf, kParfBase, kParfSize) ||
        !mapWindow(gWifi.phy,  kPhyBase,  kPhySize)  ||
        !mapWindow(gWifi.dbi,  kDbiBase,  kDbiSize)  ||
        !mapWindow(gWifi.atu,  kAtuBase,  kAtuSize)  ||
        !mapWindow(gWifi.cfg,  kCfgBase,  kCfgSize)) {
        failAt(kStageMapped, -ENOMEM);
        return;
    }

    setStage(kStageRails);
    int e = voteRails();
    if (e != 0) { failAt(kStageRails, e); return; }

    setStage(kStagePins);
    setupPins();

    setStage(kStageClocks);
    e = setupClocks();
    if (e != 0) { failAt(kStageClocks, e); return; }

    setStage(kStageParf);
    setupParf();

    setStage(kStagePhy);
    e = setupPhy();
    if (e != 0) { failAt(kStagePhy, e); return; }

    setStage(kStageLink);
    e = trainLink();
    if (e != 0) { failAt(kStageLink, e); return; }

    setStage(kStageCfg);
    e = probeConfig();
    if (e != 0) { failAt(kStageCfg, e); return; }

    setStage(kStageBar);
    e = probeBarAndMhi();
    if (e != 0) { failAt(kStageBar, e); return; }

    gWifi.err = 0;
    printf("[GAOKUN-WIFI] STAGE1 READY: vid=%04x:%04x lnk=%04x/%ums bar=%08x mhi=%08x/%08x ee=%x soc=%08x sid=%x/%x\n",
           gWifi.vid, gWifi.did, gWifi.lnkSta, gWifi.lnkMs, gWifi.bar0,
           gWifi.mhiVer, gWifi.mhiStat, gWifi.bhiEe, gWifi.tcsrSoc, gWifi.sidCfg, gWifi.sidOff);

    unsigned wfMode = 1U;
    PE_parse_boot_argn("gaokun-wifi", &wfMode, sizeof(wfMode));
    if (wfMode != 9U) {
        gaokun_wifi_stack_run(static_cast<uint64_t>(gWifi.bar0 & ~0xFU), gWifi.barSize);
    }
}

} // namespace

extern "C" {

void gaokun_wifi_probe(void) {
    unsigned en = 0U;
    if (!PE_parse_boot_argn("gaokun-wifi", &en, sizeof(en)) || en == 0U) return;
    if (__atomic_exchange_n(&gWifi.workerStarted, 1, __ATOMIC_ACQ_REL) != 0) return;

    thread_t th = THREAD_NULL;
    kern_return_t kr = kernel_thread_start(wifiWorker, nullptr, &th);
    if (kr == KERN_SUCCESS && th != THREAD_NULL) {
        thread_deallocate(th);
    } else {
        failAt(kStageMapped, -ENOMEM);
    }
}

void gaokun_wifi_get_hud_stats(int *st, int *err, uint32_t *rails, uint32_t *gdscOn,
                               uint32_t *pcs, uint16_t *vid, uint16_t *did,
                               uint16_t *lnkSta, uint32_t *lnkMs) {
    if (st)     *st     = __atomic_load_n(&gWifi.stage, __ATOMIC_ACQUIRE);
    if (err)    *err    = gWifi.err;
    if (rails)  *rails  = gWifi.railMask;
    if (gdscOn) *gdscOn = gWifi.gdscOn;
    if (pcs)    *pcs    = gWifi.pcsStatus;
    if (vid)    *vid    = gWifi.vid;
    if (did)    *did    = gWifi.did;
    if (lnkSta) *lnkSta = gWifi.lnkSta;
    if (lnkMs)  *lnkMs  = gWifi.lnkMs;
}

void gaokun_wifi_get_hud_dbg(uint32_t *bar0, uint32_t *mhiVer, uint32_t *mhiStat,
                             uint32_t *bhiEe, uint32_t *tcsrSoc, uint32_t *sidCfg,
                             uint32_t *sidOff, uint32_t *haltMask) {
    if (bar0)     *bar0     = gWifi.bar0;
    if (mhiVer)   *mhiVer   = gWifi.mhiVer;
    if (mhiStat)  *mhiStat  = gWifi.mhiStat;
    if (bhiEe)    *bhiEe    = gWifi.bhiEe;
    if (tcsrSoc)  *tcsrSoc  = gWifi.tcsrSoc;
    if (sidCfg)   *sidCfg   = gWifi.sidCfg;
    if (sidOff)   *sidOff   = gWifi.sidOff;
    if (haltMask) *haltMask = gWifi.haltMask;
}

} // extern "C"
