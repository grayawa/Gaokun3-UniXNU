// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunBluetooth.cpp: Stage 2a Full QcaBluetooth + UART.SK stack for WCN6855 on Huawei MateBook E Go (gaokun3 / SC8280XP).
// Powers WCN6855 RPMh VRM rails, maps QUP0 SE2 stream 0x563 on apps_smmu, drives QcaBluetooth GENI SE-DMA at 3.0 Mbaud
// with embedded qca/hpbtfw21.tlv + qca/hpnv21g.bin, publishes /chosen/mac-address-bluetooth0 and /arm-io/bluetooth,
// and exposes com.apple.uart.sk.bluetooth (UART.SK) + kern.qbt_* sysctls. Boot-arg gated (`gaokun-bt=1`).

#include "GaokunQcomBus.h"
#include "qbt.h"
#include "qbt_geni.h"
#include "qbt_transport.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/systm.h>

extern "C" {
#include "qbt_internal.h"
int gaokun_smmu_map_sid(uint16_t sid);
extern const uint8_t gaokun_bt_fw_tlv[];
extern const uint32_t gaokun_bt_fw_tlv_len;
extern const uint8_t gaokun_bt_fw_nvm[];
extern const uint32_t gaokun_bt_fw_nvm_len;
}

namespace {

// SC8280XP hardware addresses (sc8280xp.dtsi, sc8280xp-huawei-gaokun3.dts, gcc-sc8280xp.c)
constexpr uint64_t kGccBase   = 0x00100000ULL;
constexpr uint64_t kGccSize   = 0x00060000ULL;
constexpr uint64_t kTlmmBase  = 0x0F100000ULL;
constexpr uint64_t kTlmmSize  = 0x000C0000ULL; // covers GPIO 0..191 (stride 0x1000)
constexpr uint64_t kQup0Base  = 0x009C0000ULL;
constexpr uint64_t kQup0Size  = 0x00006000ULL;
constexpr uint64_t kUart2Base = 0x00988000ULL;
constexpr uint64_t kUart2Size = 0x00004000ULL;

constexpr uint16_t kStreamId   = 0x563U;      // QUP0 apps_smmu SID on SC8280XP
constexpr uint32_t kSourceHz   = 96000000U;   // 96 MHz: /52 = 115200 (0.16%), /2 = 3.0 Mbaud exact
constexpr uint32_t kTargetBaud = 3000000U;

// GCC offsets
constexpr uint32_t kGccGpll0Mode     = 0x00000U;
constexpr uint32_t kGccGpll0Vote     = 0x52028U;
constexpr uint32_t kGccQup0Vote      = 0x52008U;
constexpr uint32_t kGccQup0Bits      = (1U << 6) | (1U << 7) | (1U << 8) | (1U << 9) | (1U << 12);
constexpr uint32_t kGccS2Rcg          = 0x173A8U; // gcc_qupv3_wrap0_s2_clk_src (MND16, HID5, DFS at +0x14)
constexpr uint32_t kGccQup0Halts[5]  = {0x17004U, 0x17008U, 0x1700CU, 0x17014U, 0x173A4U};

// TLMM pins (sc8280xp-huawei-gaokun3.dts)
constexpr uint32_t kGpioCts    = 121U; // qup2 (func 1)
constexpr uint32_t kGpioRts    = 122U; // qup2 (func 1)
constexpr uint32_t kGpioTx     = 123U; // qup2 (func 1)
constexpr uint32_t kGpioRx     = 124U; // qup2 (func 1)
constexpr uint32_t kGpioSwCtrl = 132U; // func 0 input
constexpr uint32_t kGpioBtEn   = 133U; // func 0 output active-high

// GENI registers touched directly during bringup/loopback/teardown
constexpr uint32_t kGeniStatus   = 0x040U;
constexpr uint32_t kGeniFwRev    = 0x068U;
constexpr uint32_t kUartLoopback = 0x22CU;
constexpr uint32_t kUartTxCfg    = 0x25CU;
constexpr uint32_t kGeniMCtrl    = 0x604U;
constexpr uint32_t kGeniMClear   = 0x618U;
constexpr uint32_t kGeniSCtrl    = 0x634U;
constexpr uint32_t kGeniSClear   = 0x648U;
constexpr uint32_t kGeniTxClear  = 0xC44U;
constexpr uint32_t kGeniTxRst    = 0xC58U;
constexpr uint32_t kGeniRxClear  = 0xD44U;
constexpr uint32_t kGeniRxRst    = 0xD58U;
constexpr uint32_t kGeniIrqEn    = 0xE1CU;
constexpr uint32_t kGeniDmaAct   = 0xE40U;

enum {
    kStageOff      = 0,
    kStageMapped   = 1,
    kStageRails    = 2,
    kStageDma      = 3,
    kStageClocks   = 4,
    kStageEngine   = 5,
    kStageLoopback = 6,
    kStageBtEn     = 7,
    kStageBoot     = 8,
    kStageReady    = 9,
};

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct BtState {
    Window gcc;
    Window tlmm;
    Window qup0;
    Window se;
    struct qbt *core;
    struct qbt_geni geni;
    IOBufferMemoryDescriptor *dma;
    uint8_t *bytes;
    uint64_t pa[3];
    uint8_t address[6];
    bool addressDone;
    bool addressStable;
    bool loopback;
    bool powered;
    bool service;
    bool serving;
    uint8_t loopRx[16];
    unsigned loopLength;
    uint32_t powerRequest;
    uint32_t dtFound;

    volatile int stage;
    volatile int err;
    int smmuRc;
    uint32_t railMask;
    uint32_t qupVer;
    uint32_t fwRev;
    uint32_t proto;
    uint32_t lbOk;
    uint32_t baud;
    uint8_t hciVer;
    uint8_t lmpVer;
    uint16_t hciRev;
    uint16_t mfr;
    uint16_t lmpSub;
    uint32_t productId;
    uint32_t socId;
    uint16_t romVer;
    uint16_t patchVer;
    uint32_t txBytes;
    uint32_t rxBytes;
    uint32_t tlvSent;
    uint32_t tlvAcks;
    uint32_t skState;
    uint32_t skErr;
    uint32_t geniState;
    int geniErr;
    uint32_t h2cBytes;
    uint32_t c2hBytes;
    char firmware[64];
    int workerStarted;
};

BtState gBt = {};

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

bool mapWindow(Window &w, uint64_t pa, uint64_t size) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

inline uint32_t rd32(const Window &w, uint32_t off) { return w.va[off / 4U]; }

inline void wr32(const Window &w, uint32_t off, uint32_t val) {
    w.va[off / 4U] = val;
    barrier();
}

inline void failAt(int st, int err) {
    gBt.err = err;
    __atomic_store_n(&gBt.stage, -st, __ATOMIC_RELEASE);
}

inline void setStage(int st) {
    __atomic_store_n(&gBt.stage, st, __ATOMIC_RELEASE);
}

void setPin(uint32_t gpio, uint32_t cfg, int out = -1) {
    if (out >= 0) {
        wr32(gBt.tlmm, gpio * 0x1000U + 0x4U, out ? 2U : 0U);
    }
    wr32(gBt.tlmm, gpio * 0x1000U, cfg);
}

void setUartPinsResetBias() {
    setPin(kGpioSwCtrl, 0x1U);                   // GPIO input, pull-down
    setPin(kGpioBtEn, (7U << 6) | (1U << 9), 0); // GPIO output 16mA, no-pull, LOW
    setPin(kGpioCts, 0x2U);                      // keeper
    setPin(kGpioRts, 0x0U);                      // no-pull
    setPin(kGpioTx,  0x0U);                      // no-pull
    setPin(kGpioRx,  0x3U);                      // pull-up
}

void setUartPinsFuncMux() {
    setPin(kGpioCts, (1U << 2) | 2U); // func 1 (qup2), bus-hold/keeper
    setPin(kGpioRts, (1U << 2) | 0U); // func 1 (qup2), 2mA, no-pull
    setPin(kGpioTx,  (1U << 2) | 0U); // func 1 (qup2), 2mA, no-pull
    setPin(kGpioRx,  (1U << 2) | 3U); // func 1 (qup2), pull-up
}

// ---- GENI DMA & qbt_platform callbacks ----

uint32_t urd(void *, uint32_t reg) { return gBt.se.va[reg / 4U]; }

void uwr(void *, uint32_t reg, uint32_t val) {
    gBt.se.va[reg / 4U] = val;
    barrier();
}

void dmaBarrier(void *) { barrier(); }

void dmaSync(void *, const struct qbt_dma_buffer *buffer, size_t bytes, bool device, bool tx) {
    if (bytes && (device || !tx)) {
        uint64_t ctr = 0;
        __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
        const size_t line = 4U << ((ctr >> 16) & 15U);
        uintptr_t at = reinterpret_cast<uintptr_t>(buffer->bytes) & ~(line - 1U);
        const uintptr_t end = reinterpret_cast<uintptr_t>(buffer->bytes) + bytes;
        for (; at < end; at += line) {
            if (tx) {
                __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
            } else if (device) {
                __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
            } else {
                __asm__ volatile("dc ivac, %0" :: "r"(at) : "memory");
            }
        }
    }
    barrier();
}

uint64_t nowNs(void *) {
    uint64_t t = 0, ns = 0;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns;
}

void irqMask(void *, bool) {}
void wakeWorker(void *) {}

size_t geniRxBytes(void *, const uint8_t *bytes, size_t n) {
    if (gBt.loopback) {
        size_t count = sizeof(gBt.loopRx) - gBt.loopLength;
        if (count > n) count = n;
        memcpy(gBt.loopRx + gBt.loopLength, bytes, count);
        gBt.loopLength += static_cast<unsigned>(count);
        return n;
    }
    return qbt_receive(gBt.core, bytes, n);
}

void *qbtAlloc(void *, size_t n) { return IOMallocData(n); }
void qbtFree(void *, void *p, size_t n) { IOFreeData(p, n); }
size_t writeUart(void *, const uint8_t *p, size_t n) { return qbt_geni_write(&gBt.geni, p, n); }
bool uartDrained(void *) { return qbt_geni_drained(&gBt.geni); }
int setFlow(void *, bool enabled) { qbt_geni_set_flow(&gBt.geni, enabled); return 0; }

void pump(void *) {
    if (qbt_geni_service(&gBt.geni)) (void)qbt_geni_service(&gBt.geni);
    if (gBt.geni.state == QBT_GENI_FAILED) qbt_fail(gBt.core, gBt.geni.error);
}

void waitUntil(void *, uint64_t deadline) {
    const uint64_t t = nowNs(nullptr);
    if (deadline <= t) return;
    uint64_t ns = deadline - t;
    if (ns > 1000000ULL) ns = 1000000ULL;
    if (ns >= 1000000ULL) IOSleep(1);
    else IODelay(static_cast<uint32_t>(ns / 1000ULL) + 1U);
}

int clockVote(void *, bool enabled) { return enabled ? 0 : -ENOTSUP; }

unsigned oversampling() { return (gBt.qupVer >= 0x20050000U) ? 16U : 32U; }

int quiesce() {
    const uint64_t end = nowNs(nullptr) + 40000000ULL;
    for (;;) {
        int e = qbt_geni_quiesce(&gBt.geni);
        if (!e) return 0;
        if (e != -EINPROGRESS && e != -EBUSY) return e;
        pump(nullptr);
        if (gBt.geni.state == QBT_GENI_STOPPED) return 0;
        if (nowNs(nullptr) >= end) return -ETIMEDOUT;
        IODelay(50);
    }
}

int setRate(void *, uint32_t baud) {
    int e = quiesce();
    if (e) {
        printf("[GAOKUN-BT] rate %u quiesce failed e=%d\n", baud, e);
        return e;
    }
    e = qbt_geni_set_rate(&gBt.geni, baud, kSourceHz, oversampling());
    if (!e) e = qbt_geni_resume(&gBt.geni);
    printf("[GAOKUN-BT] rate %u -> %d\n", baud, e);
    if (!e) gBt.baud = baud;
    return e;
}

size_t hostRx(void *, const uint8_t *bytes, size_t n) {
    if (!gBt.serving) return n;
    return qbt_transport_receive(bytes, static_cast<uint32_t>(n));
}

int firmwareGet(void *, const char *name, const uint8_t **data, size_t *size) {
    *data = nullptr;
    *size = 0;
    if (!name) return -ENOENT;
    const uint8_t *src = nullptr;
    size_t len = 0;
    if (strcmp(name, "qca/hpbtfw21.tlv") == 0) {
        src = gaokun_bt_fw_tlv;
        len = gaokun_bt_fw_tlv_len;
    } else if (strcmp(name, "qca/hpnv21g.bin") == 0) {
        src = gaokun_bt_fw_nvm;
        len = gaokun_bt_fw_nvm_len;
    } else {
        return -ENOENT;
    }
    uint8_t *buf = static_cast<uint8_t *>(IOMallocData(len));
    if (!buf) return -ENOMEM;
    memcpy(buf, src, len);
    *data = buf;
    *size = len;
    printf("[GAOKUN-BT] firmware %s (%zu bytes)\n", name, len);
    return 0;
}

void firmwarePut(void *, const uint8_t *data, size_t size) {
    if (data) IOFreeData(const_cast<uint8_t *>(data), size);
}

void qbtLog(void *, int level, const char *line) {
    if (level <= 6 && line) printf("[GAOKUN-BT] %s\n", line);
}

// ---- Platform bring-up steps ----

bool deriveAddress() {
    if (gBt.addressDone) return gBt.addressStable;
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t hash = 0xCBF29CE484222325ULL;
    static constexpr char kDomain[] = "unixnu-bluetooth";
    for (unsigned i = 0; i < sizeof(kDomain) - 1U; ++i) {
        hash = (hash ^ static_cast<uint8_t>(kDomain[i])) * 0x100000001B3ULL;
    }
    bool nonzero = false;
    if (id) {
        const uint8_t *seed = static_cast<const uint8_t *>(id->getBytesNoCopy());
        for (unsigned i = 0; i < id->getLength(); ++i) {
            nonzero |= (seed[i] != 0U);
            hash = (hash ^ seed[i]) * 0x100000001B3ULL;
        }
    }
    if (chosen) chosen->release();
    if (!nonzero) {
        static constexpr uint8_t kFallback[6] = {0x02, 0x47, 0x4B, 0x33, 0x42, 0x54};
        memcpy(gBt.address, kFallback, sizeof(gBt.address));
    } else {
        for (unsigned i = 0; i < 6U; ++i) {
            gBt.address[i] = static_cast<uint8_t>(hash >> (i * 8U));
        }
        gBt.address[0] = static_cast<uint8_t>((gBt.address[0] & 0xFEU) | 0x02U);
    }
    gBt.addressDone = true;
    gBt.addressStable = nonzero;
    return nonzero;
}

void publishAddress() {
    const bool stable = deriveAddress();
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-bluetooth0")) {
            chosen->setProperty("mac-address-bluetooth0", gBt.address, sizeof(gBt.address));
        }
        chosen->release();
    }
    IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
    gBt.dtFound = (node != nullptr) ? 1U : 0U;
    if (node) {
        if (!node->getProperty("local-mac-address")) {
            node->setProperty("local-mac-address", gBt.address, sizeof(gBt.address));
        }
        uint32_t encoding = 1U;
        uint32_t speed = kTargetBaud;
        if (!node->getProperty("transport-encoding")) {
            node->setProperty("transport-encoding", &encoding, sizeof(encoding));
        }
        if (!node->getProperty("transport-speed")) {
            node->setProperty("transport-speed", &speed, sizeof(speed));
        }
        node->release();
    }
    printf("[GAOKUN-BT] addr %02x:%02x:%02x:%02x:%02x:%02x (%s) dt=%s\n",
           gBt.address[0], gBt.address[1], gBt.address[2],
           gBt.address[3], gBt.address[4], gBt.address[5],
           stable ? "chip-id" : "fallback", node ? "ok" : "missing");
}

int voteRails() {
    static constexpr struct {
        const char *name;
        uint32_t mv;
    } kRails[4] = {
        {"smpb10", 1800U},
        {"smpb11", 1272U},
        {"smpb12", 984U},
        {"smpc1",  1900U},
    };
    int busRc = gaokun_qcom_bus_init();
    if (busRc != 0) return busRc;

    int firstErr = 0;
    uint32_t mask = 0;
    for (unsigned i = 0; i < 4U; ++i) {
        int rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 0U, kRails[i].mv);
        if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 8U, 7U); // HPM
        if (rc == 0) rc = gaokun_qcom_bus_rpmh_vrm_write(kRails[i].name, 4U, 1U); // enable
        if (rc != 0) {
            if (firstErr == 0) firstErr = rc;
            printf("[GAOKUN-BT] rail %s vote failed rc=%d\n", kRails[i].name, rc);
        } else {
            mask |= (1U << i);
        }
        IOSleep(2);
    }
    gBt.railMask = mask;
    return (mask == 0xFU) ? 0 : (firstErr ? firstErr : -EIO);
}

int dmaBuffers() {
    if (gBt.dma) return 0;
    gBt.dma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        3U * 4096U, 0x000000fffffff000ULL);
    if (!gBt.dma) return -ENOMEM;
    if (gBt.dma->prepare() != kIOReturnSuccess) {
        gBt.dma->release();
        gBt.dma = nullptr;
        return -ENOMEM;
    }
    gBt.bytes = static_cast<uint8_t *>(gBt.dma->getBytesNoCopy());
    if (!gBt.bytes) return -ENOMEM;
    memset(gBt.bytes, 0, 3U * 4096U);
    for (unsigned i = 0; i < 3U; ++i) {
        gBt.pa[i] = gBt.dma->getPhysicalSegment(i * 4096U, nullptr, 0);
        if (!gBt.pa[i] || (gBt.pa[i] & 0xFFFU)) return -EIO;
    }
    return 0;
}

int configureClocks() {
    setUartPinsResetBias();
    IOSleep(100);

    // Vote GPLL0 first (feeds QUPv3 DFS / GPLL0_OUT_EVEN = 300 MHz).
    wr32(gBt.gcc, kGccGpll0Vote, rd32(gBt.gcc, kGccGpll0Vote) | 1U);
    bool locked = false;
    for (unsigned i = 0; i < 1000U; ++i) {
        if (rd32(gBt.gcc, kGccGpll0Mode) & (1U << 31)) {
            locked = true;
            break;
        }
        IODelay(1);
    }
    if (!locked) return -ETIMEDOUT;

    // Configure gcc_qupv3_wrap0_s2_clk_src for 96 MHz:
    // GPLL0_OUT_EVEN (300 MHz, src=6), HID=1 (/1), MND mode 2, M=8, N=25 -> 96 MHz.
    wr32(gBt.gcc, kGccS2Rcg + 0x14U, rd32(gBt.gcc, kGccS2Rcg + 0x14U) & ~1U); // clear DFS enable
    for (unsigned i = 0; i < 1000U; ++i) {
        if ((rd32(gBt.gcc, kGccS2Rcg + 0x14U) & 1U) == 0U) break;
        IODelay(1);
    }
    if (rd32(gBt.gcc, kGccS2Rcg + 0x14U) & 1U) return -EIO;

    constexpr uint32_t kM = 8U;
    constexpr uint32_t kN = 25U;
    wr32(gBt.gcc, kGccS2Rcg + 0x08U, (rd32(gBt.gcc, kGccS2Rcg + 0x08U) & ~0xFFFFU) | kM);
    wr32(gBt.gcc, kGccS2Rcg + 0x0CU, (rd32(gBt.gcc, kGccS2Rcg + 0x0CU) & ~0xFFFFU) | ((~(kN - kM)) & 0xFFFFU));
    wr32(gBt.gcc, kGccS2Rcg + 0x10U, (rd32(gBt.gcc, kGccS2Rcg + 0x10U) & ~0xFFFFU) | ((~kN) & 0xFFFFU));
    uint32_t cfg = rd32(gBt.gcc, kGccS2Rcg + 0x04U);
    cfg = (cfg & ~0x10371FU) | 1U | (6U << 8) | (2U << 12);
    wr32(gBt.gcc, kGccS2Rcg + 0x04U, cfg);
    wr32(gBt.gcc, kGccS2Rcg + 0x00U, rd32(gBt.gcc, kGccS2Rcg + 0x00U) | 1U);
    bool rcgDone = false;
    for (unsigned i = 0; i < 1000U; ++i) {
        if ((rd32(gBt.gcc, kGccS2Rcg + 0x00U) & 1U) == 0U) {
            rcgDone = true;
            break;
        }
        IODelay(1);
    }
    if (!rcgDone) return -ETIMEDOUT;

    // Vote QUP0 wrapper M_AHB/S_AHB/CORE/CORE_2X + SE2 branch clocks.
    wr32(gBt.gcc, kGccQup0Vote, rd32(gBt.gcc, kGccQup0Vote) | kGccQup0Bits);
    uint32_t offMask = 0U;
    for (unsigned i = 0; i < 1000U; ++i) {
        offMask = 0U;
        for (unsigned h = 0; h < 5U; ++h) {
            const uint32_t v = rd32(gBt.gcc, kGccQup0Halts[h]);
            if ((v & (1U << 31)) && !(v & 2U)) offMask |= (1U << h);
        }
        if (offMask == 0U) break;
        IODelay(1);
    }
    if (offMask != 0U) {
        printf("[GAOKUN-BT] GCC halts still off mask=0x%x\n", offMask);
        return -EIO;
    }

    gBt.qupVer = rd32(gBt.qup0, 0x04U);
    gBt.fwRev = rd32(gBt.se, kGeniFwRev);
    gBt.proto = (gBt.fwRev >> 8) & 0xFFU;
    if (gBt.proto != 2U) {
        printf("[GAOKUN-BT] UART2 unexpected GENI proto=%u fwRev=0x%x qupVer=0x%x\n",
               gBt.proto, gBt.fwRev, gBt.qupVer);
        return -ENXIO;
    }
    return 0;
}

int stopEngine() {
    wr32(gBt.se, kGeniIrqEn, 0U);
    if ((rd32(gBt.se, kGeniStatus) & 0x1001U) || (rd32(gBt.se, kGeniDmaAct) & 3U)) {
        wr32(gBt.se, kGeniMCtrl, 2U);
        wr32(gBt.se, kGeniSCtrl, 2U);
        unsigned i = 0;
        for (; i < 1000U && (rd32(gBt.se, kGeniStatus) & 0x1001U); ++i) IODelay(1);
        if (i == 1000U) return -ETIMEDOUT;
        wr32(gBt.se, kGeniTxRst, 1U);
        wr32(gBt.se, kGeniRxRst, 1U);
        for (i = 0; i < 1000U && (rd32(gBt.se, kGeniDmaAct) & 3U); ++i) IODelay(1);
        if (i == 1000U) return -ETIMEDOUT;
    }
    wr32(gBt.se, kGeniMClear, UINT32_MAX);
    wr32(gBt.se, kGeniSClear, UINT32_MAX);
    wr32(gBt.se, kGeniTxClear, UINT32_MAX);
    wr32(gBt.se, kGeniRxClear, UINT32_MAX);
    gBt.geni.state = QBT_GENI_OFF;
    gBt.geni.rx_busy = gBt.geni.tx_busy = false;
    return 0;
}

int prepareEngine() {
    struct qbt_dma_buffer tx = {gBt.bytes, gBt.pa[0], QBT_GENI_TX_SIZE};
    struct qbt_dma_buffer rx[QBT_GENI_RX_COUNT];
    for (unsigned i = 0; i < QBT_GENI_RX_COUNT; ++i) {
        rx[i] = {gBt.bytes + 4096U + i * QBT_GENI_RX_SIZE,
                 gBt.pa[1U + i / 2U] + (i & 1U) * QBT_GENI_RX_SIZE,
                 QBT_GENI_RX_SIZE};
    }
    struct qbt_geni_ops ops = {nullptr, urd, uwr, dmaBarrier, dmaSync, nowNs, irqMask, wakeWorker, geniRxBytes};
    int e = qbt_geni_prepare(&gBt.geni, &ops, &tx, rx);
    if (e) return e;
    e = qbt_geni_set_rate(&gBt.geni, 115200U, kSourceHz, oversampling());
    if (!e) gBt.baud = 115200U;
    return e;
}

int loopbackCheck() {
    static constexpr uint8_t kPat[16] = {
        0x01, 0x55, 0xAA, 0x00, 0xFF, 0x04, 0x0E, 0x7E,
        0x81, 0x42, 0x24, 0x18, 0x10, 0x20, 0x40, 0x80,
    };
    wr32(gBt.se, kUartLoopback, 3U); // TX->RX & RTS->CTS
    wr32(gBt.se, kUartTxCfg, 2U);    // ignore CTS during loopback
    gBt.loopback = true;
    gBt.loopLength = 0U;

    int e = qbt_geni_start(&gBt.geni);
    const size_t sent = e ? 0U : qbt_geni_write(&gBt.geni, kPat, sizeof(kPat));
    const uint64_t end = nowNs(nullptr) + 100000000ULL;
    while (sent && gBt.loopLength < sizeof(kPat) && gBt.geni.state == QBT_GENI_RUN && nowNs(nullptr) < end) {
        if (!qbt_geni_service(&gBt.geni)) IOSleep(1);
    }
    const bool match = (gBt.loopLength == sizeof(kPat)) && (memcmp(gBt.loopRx, kPat, sizeof(kPat)) == 0);
    if (!e && gBt.geni.state == QBT_GENI_RUN) (void)quiesce();
    gBt.loopback = false;
    wr32(gBt.se, kUartLoopback, 0U);
    wr32(gBt.se, kUartTxCfg, 0U);

    int r = stopEngine();
    if (!r) r = prepareEngine();
    if (!match) {
        printf("[GAOKUN-BT] DMA loopback mismatch e=%d sent=%zu got=%u\n", e, sent, gBt.loopLength);
        return -EIO;
    }
    if (r) return r;
    gBt.lbOk = 1U;
    return 0;
}

int hciIdentify(const char *when) {
    uint8_t r[258] = {};
    size_t n = sizeof(r);
    int e = qbt_command(gBt.core, 0x0C03U, nullptr, 0U, 0U, r, &n);
    if (e || !n || r[0]) {
        printf("[GAOKUN-BT] %s HCI_Reset failed e=%d len=%zu st=0x%02x\n", when, e, n, n ? r[0] : 0xFFU);
        return e ? e : -EIO;
    }

    n = sizeof(r);
    e = qbt_command(gBt.core, 0x1001U, nullptr, 0U, 0U, r, &n);
    if (!e && n >= 9U && r[0] == 0U) {
        gBt.hciVer = r[1];
        gBt.hciRev = static_cast<uint16_t>(r[2] | (static_cast<uint16_t>(r[3]) << 8));
        gBt.lmpVer = r[4];
        gBt.mfr    = static_cast<uint16_t>(r[5] | (static_cast<uint16_t>(r[6]) << 8));
        gBt.lmpSub = static_cast<uint16_t>(r[7] | (static_cast<uint16_t>(r[8]) << 8));
        printf("[GAOKUN-BT] %s: mfr=%04x hci=%u/%04x lmp=%u/%04x\n",
               when, gBt.mfr, gBt.hciVer, gBt.hciRev, gBt.lmpVer, gBt.lmpSub);
        return 0;
    }
    printf("[GAOKUN-BT] %s Read_Local_Version failed e=%d len=%zu\n", when, e, n);
    return e ? e : -EIO;
}

void refreshStats() {
    if (!gBt.core) return;
    struct qbt_info info = {};
    struct qbt_stats s = {};
    qbt_get_info(gBt.core, &info);
    qbt_get_stats(gBt.core, &s);

    gBt.productId = info.product;
    gBt.socId     = info.soc;
    gBt.romVer    = info.rom;
    gBt.patchVer  = info.patch;
    if (info.baud) gBt.baud = info.baud;
    strlcpy(gBt.firmware, info.firmware, sizeof(gBt.firmware));

    gBt.tlvSent = static_cast<uint32_t>(s.tlv_sent);
    gBt.tlvAcks = static_cast<uint32_t>(s.tlv_acks);
    __atomic_store_n(&gBt.txBytes, static_cast<uint32_t>(s.tx_bytes), __ATOMIC_RELAXED);
    __atomic_store_n(&gBt.rxBytes, static_cast<uint32_t>(s.rx_bytes), __ATOMIC_RELAXED);
    __atomic_store_n(&gBt.h2cBytes, static_cast<uint32_t>(s.host_bytes), __ATOMIC_RELAXED);
    __atomic_store_n(&gBt.c2hBytes, static_cast<uint32_t>(s.delivered_bytes), __ATOMIC_RELAXED);
    gBt.geniState = static_cast<uint32_t>(gBt.geni.state);
    gBt.geniErr   = gBt.geni.error;
}

int powerOn() {
    setStage(kStageMapped);
    if (!mapWindow(gBt.gcc,  kGccBase,   kGccSize)  ||
        !mapWindow(gBt.tlmm, kTlmmBase,  kTlmmSize) ||
        !mapWindow(gBt.qup0, kQup0Base,  kQup0Size) ||
        !mapWindow(gBt.se,   kUart2Base, kUart2Size)) {
        return -ENOMEM;
    }

    setStage(kStageRails);
    int e = voteRails();
    if (e) return e;

    setStage(kStageDma);
    e = dmaBuffers();
    if (e) return e;
    gBt.smmuRc = gaokun_smmu_map_sid(kStreamId);
    if (gBt.smmuRc < 0) {
        printf("[GAOKUN-BT] SMMU map SID 0x%x failed rc=%d\n", kStreamId, gBt.smmuRc);
        return -EIO;
    }

    setStage(kStageClocks);
    e = configureClocks();
    if (e) return e;

    setStage(kStageEngine);
    e = stopEngine();
    if (e) return e;
    e = prepareEngine();
    if (e) return e;

    setStage(kStageLoopback);
    e = loopbackCheck();
    if (e) return e;

    setStage(kStageBtEn);
    setPin(kGpioBtEn, (7U << 6) | (1U << 9), 1);
    gBt.powered = true;
    IOSleep(110);
    setUartPinsFuncMux();
    e = qbt_geni_start(&gBt.geni);
    if (e) return e;

    for (unsigned i = 0; i < 50U; ++i) {
        pump(nullptr);
        IOSleep(1);
    }
    return 0;
}

void powerOff() {
    if (gBt.core && gBt.geni.state == QBT_GENI_RUN) {
        (void)qbt_shutdown(gBt.core);
        (void)quiesce();
    }
    if (gBt.se.va) (void)stopEngine();
    if (gBt.tlmm.va) setUartPinsResetBias();
    gBt.powered = false;
    refreshStats();
}

int bringUp() {
    int e = powerOn();
    if (e) {
        const int at = __atomic_load_n(&gBt.stage, __ATOMIC_ACQUIRE);
        powerOff();
        failAt(at > 0 ? at : kStageMapped, e);
        return e;
    }

    (void)hciIdentify("rom");

    setStage(kStageBoot);
    e = qbt_boot(gBt.core, kTargetBaud, gBt.address);
    refreshStats();
    if (!e) e = hciIdentify("patched");
    refreshStats();
    if (e) {
        const int at = __atomic_load_n(&gBt.stage, __ATOMIC_ACQUIRE);
        printf("[GAOKUN-BT] bringUp failed at=%d e=%d gs=%u ge=%d irq=%x/%x/%x/%x\n",
               at, e, gBt.geniState, gBt.geniErr,
               gBt.geni.fault_irq[0], gBt.geni.fault_irq[1],
               gBt.geni.fault_irq[2], gBt.geni.fault_irq[3]);
        powerOff();
        failAt(at > 0 ? at : kStageBoot, e);
        return e;
    }

    gBt.err = 0;
    setStage(kStageReady);
    printf("[GAOKUN-BT] READY: mfr=%04x lmp=%04x soc=%08x rom=%04x patch=%04x tlv=%u/%u baud=%u fw=%s\n",
           gBt.mfr, gBt.lmpSub, gBt.socId, gBt.romVer, gBt.patchVer,
           gBt.tlvSent, gBt.tlvAcks, gBt.baud, gBt.firmware);
    return 0;
}

// ---- UART.SK transport callbacks & serve loop ----

void transportWake(void *) {}

int requestPower(void *, bool enabled) {
    uint32_t expected = 0U;
    return __atomic_compare_exchange_n(
        &gBt.powerRequest, &expected, enabled ? 1U : 2U,
        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? 0 : EBUSY;
}

void powerResult(bool enabled, int e) {
    struct qbt_info info = {};
    if (gBt.core) qbt_get_info(gBt.core, &info);
    const int error = (e < 0) ? -e : e;
    const char *fw = info.firmware[0] ? info.firmware : "hpbtfw21.tlv";
    const uint32_t baud = info.baud ? info.baud : kTargetBaud;
    qbt_transport_power_result(enabled, error, fw, baud);
    gBt.skState = error ? 3U : (enabled ? 1U : 2U);
    gBt.skErr = static_cast<uint32_t>(error);
    refreshStats();
}

void serve() {
    struct qbt_transport_ops transport = {nullptr, transportWake, requestPower};
    int e = qbt_transport_init(&transport);
    if (e) {
        gBt.skState = 3U;
        gBt.skErr = static_cast<uint32_t>(e < 0 ? -e : e);
        printf("[GAOKUN-BT] uart.sk init failed e=%d\n", e);
        return;
    }
    gBt.serving = true;
    powerResult(true, 0);

    uint64_t health = nowNs(nullptr) + 1000000000ULL;
    uint64_t closeAt = 0ULL;
    uint64_t lastBytes = 0ULL;
    uint64_t lastActive = 0ULL;
    unsigned busy = 0U;
    bool autoOnTried = false;

    for (;;) {
        const uint32_t command = __atomic_exchange_n(&gBt.powerRequest, 0U, __ATOMIC_ACQ_REL);
        if (command == 1U) {
            closeAt = 0ULL;
            e = gBt.powered ? 0 : bringUp();
            if (e == 1) e = -EIO;
            powerResult(true, e);
        } else if (command == 2U) {
            if (gBt.powered) {
                powerOff();
                setStage(kStageOff);
            }
            gBt.service = false;
            closeAt = 0ULL;
            powerResult(false, 0);
        }

        if (!gBt.powered) {
            const bool active = qbt_transport_active();
            if (active && !autoOnTried) {
                autoOnTried = true;
                e = bringUp();
                if (e == 1) e = -EIO;
                printf("[GAOKUN-BT] uart.sk host connected while off: start %d\n", e);
                powerResult(true, e);
            } else if (!active) {
                autoOnTried = false;
            }
        }

        if (gBt.powered) {
            pump(nullptr);
            const bool active = qbt_transport_active();
            if (active != gBt.service) {
                qbt_set_service(gBt.core, active);
                gBt.service = active;
                closeAt = active ? 0ULL : (nowNs(nullptr) + 500000000ULL);
                printf("[GAOKUN-BT] uart.sk %s\n", active ? "connected" : "closed");
            }
            uint8_t tx[2048];
            size_t room = qbt_transmit_capacity(gBt.core);
            if (room > sizeof(tx)) room = sizeof(tx);
            if (room) {
                const uint32_t n = qbt_transport_tx_take(tx, static_cast<uint32_t>(room));
                if (n && qbt_transmit(gBt.core, tx, n)) {
                    printf("[GAOKUN-BT] uart.sk tx %u dropped\n", n);
                }
            }
            qbt_step(gBt.core);
            struct qbt_info info = {};
            qbt_get_info(gBt.core, &info);
            if (info.state == 3U || gBt.geni.state == QBT_GENI_FAILED ||
                (closeAt && nowNs(nullptr) >= closeAt)) {
                const int error = (info.state == 3U) ? info.error
                                : (gBt.geni.state == QBT_GENI_FAILED) ? gBt.geni.error : 0;
                powerOff();
                setStage(kStageOff);
                gBt.service = false;
                closeAt = 0ULL;
                powerResult(false, error);
            }
        }

        const uint64_t t = nowNs(nullptr);
        if (t >= health) {
            refreshStats();
            health = t + 1000000000ULL;
        }
        if (gBt.powered) {
            struct qbt_stats st = {};
            qbt_get_stats(gBt.core, &st);
            const uint64_t bytes = st.tx_bytes + st.rx_bytes;
            if (bytes != lastBytes) {
                lastBytes = bytes;
                lastActive = t;
            }
        }
        const bool traffic = gBt.powered && gBt.service && (t - lastActive < 100000000ULL);
        if (traffic && qbt_deadline(gBt.core) <= t && ++busy < 8U) continue;
        busy = 0U;
        IOSleep(!gBt.powered || !gBt.service ? 50U : (traffic ? 1U : 8U));
    }
}

void btWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "gaokun-bt");
    IOSleep(2000); // Let GaokunUsbXhci complete initial apps_smmu bank setup first.

    struct qbt_platform ops = {
        nullptr, qbtAlloc, qbtFree, nowNs, writeUart, uartDrained,
        setRate, setFlow, clockVote, pump, waitUntil, hostRx,
        firmwareGet, firmwarePut, qbtLog, nullptr,
    };
    gBt.core = qbt_create(&ops);
    if (!gBt.core) {
        failAt(kStageMapped, -ENOMEM);
        return;
    }

    int e = bringUp();
    if (e) return;
    serve();
}

} // namespace

extern "C" {

void gaokun_bt_probe(void) {
    unsigned en = 0U;
    if (!PE_parse_boot_argn("gaokun-bt", &en, sizeof(en)) || en != 1U) return;
    if (__atomic_exchange_n(&gBt.workerStarted, 1, __ATOMIC_ACQ_REL) != 0) return;

    publishAddress(); // Before launchd starts so MobileGestalt sees non-zero BT address.

    thread_t th = THREAD_NULL;
    kern_return_t kr = kernel_thread_start(btWorker, nullptr, &th);
    if (kr == KERN_SUCCESS && th != THREAD_NULL) {
        thread_deallocate(th);
    } else {
        failAt(kStageMapped, -ENOMEM);
    }
}

void gaokun_bt_diag_print(int sec) {
    if (__atomic_load_n(&gBt.workerStarted, __ATOMIC_ACQUIRE) == 0) return;
    const int st = __atomic_load_n(&gBt.stage, __ATOMIC_ACQUIRE);
    printf("[GAOKUN-DIAG +%ds] BT: st=%d err=%d r=%x sm=%d lb=%u bd=%u mfr=%04x soc=%08x rom=%04x pat=%04x lmp=%04x tx=%u rx=%u\n",
           sec, st, gBt.err, gBt.railMask, gBt.smmuRc, gBt.lbOk, gBt.baud,
           gBt.mfr, gBt.socId, gBt.romVer, gBt.patchVer, gBt.lmpSub,
           __atomic_load_n(&gBt.txBytes, __ATOMIC_RELAXED),
           __atomic_load_n(&gBt.rxBytes, __ATOMIC_RELAXED));
    printf("[GAOKUN-DIAG +%ds] BT-DBG: sk=%u ske=%u act=%u/%u/%u/%u tlv=%u/%u gs=%u/%d h2c=%u c2h=%u fw=%s\n",
           sec, gBt.skState, gBt.skErr,
           qbt_transport_activity[0], qbt_transport_activity[1],
           qbt_transport_activity[2], qbt_transport_activity[3],
           gBt.tlvSent, gBt.tlvAcks, gBt.geniState, gBt.geniErr,
           __atomic_load_n(&gBt.h2cBytes, __ATOMIC_RELAXED),
           __atomic_load_n(&gBt.c2hBytes, __ATOMIC_RELAXED),
           gBt.firmware[0] ? gBt.firmware : "-");
}

void gaokun_bt_get_hud_stats(int *st, int *err, uint32_t *rails, int *smmuRc,
                             uint32_t *lb, uint32_t *baud, uint16_t *mfr,
                             uint32_t *soc, uint16_t *rom, uint16_t *patch,
                             uint16_t *lmpSub, uint32_t *tx, uint32_t *rx) {
    if (st)     *st     = __atomic_load_n(&gBt.stage, __ATOMIC_ACQUIRE);
    if (err)    *err    = gBt.err;
    if (rails)  *rails  = gBt.railMask;
    if (smmuRc) *smmuRc = gBt.smmuRc;
    if (lb)     *lb     = gBt.lbOk;
    if (baud)   *baud   = gBt.baud;
    if (mfr)    *mfr    = gBt.mfr;
    if (soc)    *soc    = gBt.socId;
    if (rom)    *rom    = gBt.romVer;
    if (patch)  *patch  = gBt.patchVer;
    if (lmpSub) *lmpSub = gBt.lmpSub;
    if (tx)     *tx     = __atomic_load_n(&gBt.txBytes, __ATOMIC_RELAXED);
    if (rx)     *rx     = __atomic_load_n(&gBt.rxBytes, __ATOMIC_RELAXED);
}

void gaokun_bt_get_hud_dbg(uint32_t *skState, uint32_t *skErr, uint32_t act[4],
                           uint32_t *tlvSent, uint32_t *tlvAcks,
                           uint32_t *geniState, int *geniErr,
                           uint32_t *h2c, uint32_t *c2h,
                           char *fwOut, size_t fwCap) {
    if (skState)   *skState   = gBt.skState;
    if (skErr)     *skErr     = gBt.skErr;
    if (act) {
        act[0] = qbt_transport_activity[0];
        act[1] = qbt_transport_activity[1];
        act[2] = qbt_transport_activity[2];
        act[3] = qbt_transport_activity[3];
    }
    if (tlvSent)   *tlvSent   = gBt.tlvSent;
    if (tlvAcks)   *tlvAcks   = gBt.tlvAcks;
    if (geniState) *geniState = gBt.geniState;
    if (geniErr)   *geniErr   = gBt.geniErr;
    if (h2c)       *h2c       = __atomic_load_n(&gBt.h2cBytes, __ATOMIC_RELAXED);
    if (c2h)       *c2h       = __atomic_load_n(&gBt.c2hBytes, __ATOMIC_RELAXED);
    if (fwOut && fwCap) {
        strlcpy(fwOut, gBt.firmware[0] ? gBt.firmware : "-", fwCap);
    }
}

uint32_t gaokun_bt_get_dt_found(void) {
    return gBt.dtFound;
}

} // extern "C"
