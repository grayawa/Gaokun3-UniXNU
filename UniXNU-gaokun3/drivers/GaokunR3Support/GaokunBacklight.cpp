// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunBacklight.cpp: Native screen brightness & screen off/on for Huawei MateBook E Go (gaokun3)
// Qualcomm SC8280XP Dual-DSI (mdss0_dsi0 @ 0x0AE94000, mdss0_dsi1 @ 0x0AE96000) -> Himax HX83121A.
// Uses pure-MMIO TPG_DMA_FIFO_MODE to send MIPI DCS Long Write (0x39) [0x51, hi, lo] (12-bit 0..4095)
// during blanking without disturbing UEFI's active Video Mode + DSC 1.1 scanout.
// Impersonates AppleARMBacklight for CoreBrightness (backboardd) integration.
// Boot-arg gated (`gaokun-bl=1` normal GUI, `gaokun-bl=2` console self-test pulse).

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void gaokun_backlight_static_init(void) __asm__("__GLOBAL__sub_I_GaokunBacklight.cpp");
}

namespace {

constexpr uint64_t kDsi0Base = 0x0AE94000ULL;
constexpr uint64_t kDsi1Base = 0x0AE96000ULL;
constexpr uint64_t kDsiSize  = 0x00000400ULL;

// SC8280XP DSI 6G v2.5.1 MMIO register offsets (DSI_6G_REG_SHIFT = +0x04)
constexpr uint32_t kRegHwVersion      = 0x000U;
constexpr uint32_t kRegCtrl           = 0x004U;
constexpr uint32_t kRegStatus0        = 0x008U;
constexpr uint32_t kRegCmdDmaCtrl     = 0x03CU;
constexpr uint32_t kRegDmaLen         = 0x04CU;
constexpr uint32_t kRegAckErrStatus   = 0x068U;
constexpr uint32_t kRegTrigCtrl       = 0x084U;
constexpr uint32_t kRegTrigDma        = 0x090U;
constexpr uint32_t kRegIntrCtrl       = 0x110U;
constexpr uint32_t kRegTpgCtrl        = 0x15CU;
constexpr uint32_t kRegTpgDmaInitVal  = 0x17CU;
constexpr uint32_t kRegTpgFifoReset   = 0x1ECU;

// DSI_CTRL bits
constexpr uint32_t kCtrlEnable        = (1U << 0);
constexpr uint32_t kCtrlCmdModeEn     = (1U << 2);

// DSI_CMD_DMA_CTRL bits
constexpr uint32_t kCmdDmaEmbedMode   = (1U << 28);
constexpr uint32_t kCmdDmaLowPower    = (1U << 26);

// DSI_TRIG_CTRL bits
constexpr uint32_t kTrigDmaMask       = 0x7U;
constexpr uint32_t kTrigDmaSw         = 0x4U;

// DSI_INTR_CTRL bits (status bits are W1C; mask bits are RW)
constexpr uint32_t kIntrCmdDmaDone    = (1U << 0);
constexpr uint32_t kIntrError         = (1U << 24);
constexpr uint32_t kIntrMaskBits      = 0x02220202U;

// TEST_PATTERN_GEN_CTRL: CMD_DMA_PATTERN_SEL=3 (bits 17:16) | TPG_DMA_FIFO_MODE (bit 2) | CMD_DMA_TPG_EN (bit 1)
constexpr uint32_t kTpgDmaFifoEnable  = (3U << 16) | (1U << 2) | (1U << 1);

constexpr uint32_t kMaxLevel          = 4095U;
constexpr uint32_t kPanelMin          = 32U;
constexpr uint32_t kDefaultLevel      = 2048U;
constexpr uint32_t kMinNits           = 5U;
constexpr uint32_t kMidNits           = 140U;
constexpr uint32_t kMaxNits           = 400U;
constexpr uint32_t kStepMs            = 16U;
constexpr uint32_t kTxTimeoutUs       = 50000U;
constexpr uint32_t kTxPollStepUs      = 100U;

struct DsiWindow {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct BlState {
    DsiWindow dsi[2];
    int stage;
    int err;
    uint32_t mode;
    uint32_t dsiMask;
    bool useHs;
    bool sendWrctrld;
    bool offWrctrld;
    bool wrctrldSent;
    bool blEnabled;
    uint32_t offCnt;
    uint32_t hwVer[2];
    uint32_t initCtrl[2];
    uint32_t initDma[2];
    uint32_t initTrig[2];
    uint32_t reqCount;
    uint32_t fadeCnt;
    uint32_t nitsCnt;
    uint32_t level;
    uint32_t txOk;
    uint32_t txFail;
    uint32_t doneCnt[2];
    uint32_t lastIntr[2];
    uint32_t lastSt0[2];
    uint32_t lastAck[2];
    uint32_t diagStep;
};

BlState gBl = {};
// Newest brightness request from CoreBrightness: (1<<63) | (goal<<16) | fadeMs
volatile uint64_t gRequest = 0;

uint32_t rd32(volatile uint32_t *base, uint32_t off) {
    return base[off / 4U];
}

void wr32(volatile uint32_t *base, uint32_t off, uint32_t val) {
    base[off / 4U] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool mapDsiWindow(DsiWindow &w, uint64_t base, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

bool dsiActive(uint32_t idx) {
    return (gBl.dsiMask & (1U << idx)) != 0 && gBl.dsi[idx].va != nullptr;
}

struct DsiSavedState {
    uint32_t ctrl;
    uint32_t dmaCtrl;
    uint32_t trigCtrl;
    uint32_t intrCtrl;
};

bool sendDsiPacket(uint32_t w0, uint32_t w1, uint32_t dmaLen) {
    DsiSavedState saved[2] = {};
    bool armed[2] = {};

    for (uint32_t i = 0; i < 2; ++i) {
        if (!dsiActive(i)) continue;
        volatile uint32_t *dsi = gBl.dsi[i].va;

        saved[i].ctrl = rd32(dsi, kRegCtrl);
        saved[i].dmaCtrl = rd32(dsi, kRegCmdDmaCtrl);
        saved[i].trigCtrl = rd32(dsi, kRegTrigCtrl);
        saved[i].intrCtrl = rd32(dsi, kRegIntrCtrl);

        // Preserve active Video Mode, lanes, and clock; only add CMD_MODE_EN | ENABLE.
        wr32(dsi, kRegCtrl, saved[i].ctrl | kCtrlCmdModeEn | kCtrlEnable);

        // BIT(28) = EMBED_MODE: DSI controller reads the 4-byte MSM packet header from TPG FIFO.
        uint32_t dmaCtrl = saved[i].dmaCtrl | kCmdDmaEmbedMode;
        if (gBl.useHs) dmaCtrl &= ~kCmdDmaLowPower;
        else dmaCtrl |= kCmdDmaLowPower;
        wr32(dsi, kRegCmdDmaCtrl, dmaCtrl);

        wr32(dsi, kRegTrigCtrl, (saved[i].trigCtrl & ~kTrigDmaMask) | kTrigDmaSw);

        // Clear stale CMD_DMA_DONE / ERROR while preserving interrupt mask bits.
        const uint32_t intrMask = saved[i].intrCtrl & kIntrMaskBits;
        wr32(dsi, kRegIntrCtrl, intrMask | kIntrCmdDmaDone | kIntrError);

        // Reset TPG FIFO cleanly, then load 8-byte aligned MSM packet words.
        wr32(dsi, kRegTpgFifoReset, 1U);
        wr32(dsi, kRegTpgFifoReset, 0U);
        wr32(dsi, kRegTpgCtrl, kTpgDmaFifoEnable);
        wr32(dsi, kRegTpgDmaInitVal, w0);
        wr32(dsi, kRegTpgDmaInitVal, w1);
        wr32(dsi, kRegDmaLen, dmaLen);
        armed[i] = true;
    }

    // Trigger DSI0 then DSI1 back-to-back to keep synced dual-DSI hosts aligned.
    for (uint32_t i = 0; i < 2; ++i) {
        if (armed[i]) wr32(gBl.dsi[i].va, kRegTrigDma, 1U);
    }

    bool done[2] = {!armed[0], !armed[1]};
    const uint32_t maxPolls = kTxTimeoutUs / kTxPollStepUs;
    for (uint32_t p = 0; p < maxPolls && (!done[0] || !done[1]); ++p) {
        IODelay(kTxPollStepUs);
        for (uint32_t i = 0; i < 2; ++i) {
            if (!done[i] && (rd32(gBl.dsi[i].va, kRegIntrCtrl) & kIntrCmdDmaDone)) {
                done[i] = true;
            }
        }
    }

    bool allOk = armed[0] || armed[1];
    for (uint32_t i = 0; i < 2; ++i) {
        if (!armed[i]) continue;
        volatile uint32_t *dsi = gBl.dsi[i].va;

        gBl.lastIntr[i] = rd32(dsi, kRegIntrCtrl);
        gBl.lastSt0[i] = rd32(dsi, kRegStatus0);
        gBl.lastAck[i] = rd32(dsi, kRegAckErrStatus);

        if (done[i]) {
            gBl.doneCnt[i]++;
        } else {
            allOk = false;
        }

        const uint32_t intrMask = saved[i].intrCtrl & kIntrMaskBits;
        wr32(dsi, kRegIntrCtrl, intrMask | kIntrCmdDmaDone | kIntrError);
        wr32(dsi, kRegTpgFifoReset, 1U);
        wr32(dsi, kRegTpgFifoReset, 0U);
        wr32(dsi, kRegTpgCtrl, 0U);
        wr32(dsi, kRegTrigCtrl, saved[i].trigCtrl);
        wr32(dsi, kRegCmdDmaCtrl, saved[i].dmaCtrl);
        wr32(dsi, kRegCtrl, saved[i].ctrl);
        wr32(dsi, kRegIntrCtrl, intrMask);
    }

    if (allOk) gBl.txOk++;
    else gBl.txFail++;
    return allOk;
}

bool sendDsiBrightness(uint32_t value) {
    if (value > kMaxLevel) value = kMaxLevel;

    if (value == 0U) {
        const bool ok = sendDsiPacket(0xC0390003U, 0xFF000051U, 8U);
        if (gBl.sendWrctrld && gBl.offWrctrld && gBl.blEnabled) {
            // MIPI DCS Short Write 1-param (0x15): WRCTRLD (0x53) = 0x00 (turn off BCTRL/BL)
            if (sendDsiPacket(0x80150053U, 0U, 4U)) {
                gBl.blEnabled = false;
                __atomic_add_fetch(&gBl.offCnt, 1U, __ATOMIC_ACQ_REL);
            }
        }
        return ok;
    }

    if (gBl.sendWrctrld && (!gBl.wrctrldSent || !gBl.blEnabled)) {
        // MIPI DCS Short Write 1-param (0x15): WRCTRLD (0x53) = 0x24 (BCTRL | BL)
        // [param0=0x53, param1=0x24, dtype=0x15, flags=0x80 (LAST)]
        if (sendDsiPacket(0x80152453U, 0U, 4U)) {
            gBl.wrctrldSent = true;
            gBl.blEnabled = true;
        }
    }

    // MSM command FIFO packet (8 bytes, LE):
    // word 0: [len_lo=0x03, len_hi=0x00, dtype=0x39 (DCS Long Write), flags=0xC0 (LAST|LONG)]
    // word 1: [0x51, hi, lo, 0xFF] (MIPI_DCS_SET_DISPLAY_BRIGHTNESS 12-bit big-endian)
    const uint32_t w0 = 0xC0390003U;
    const uint32_t w1 = 0xFF000051U | (((value >> 8) & 0xFFU) << 8) | ((value & 0xFFU) << 16);
    return sendDsiPacket(w0, w1, 8U);
}

} // namespace

class GaokunBacklight : public IOService {
    OSDeclareDefaultStructors(GaokunBacklight)

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr;
    IOTimerEventSource *request = nullptr;
    IOTimerEventSource *diagTimer = nullptr;
    uint32_t level = kDefaultLevel;
    uint32_t from = kDefaultLevel;
    uint32_t to = kDefaultLevel;
    uint32_t lastGoal = kDefaultLevel;
    uint64_t start = 0;
    uint64_t period = 0;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;

    static uint64_t now() {
        return mach_absolute_time();
    }

    bool impersonate() {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }

    void publish(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *milliNits = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(kMaxLevel, 32);
        OSNumber *current = OSNumber::withNumber(value, 32);
        OSNumber *minMilli = OSNumber::withNumber(static_cast<uint64_t>(kMinNits) * 1000ULL, 32);
        OSNumber *maxMilli = OSNumber::withNumber(static_cast<uint64_t>(kMaxNits) * 1000ULL, 32);
        OSNumber *currentMilli = OSNumber::withNumber(
            static_cast<uint64_t>(value) * kMaxNits * 1000ULL / kMaxLevel, 32);
        if (brightness && milliNits && parameters && min && max && current &&
            minMilli && maxMilli && currentMilli) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", current);
            milliNits->setObject("min", minMilli);
            milliNits->setObject("max", maxMilli);
            milliNits->setObject("value", currentMilli);
            parameters->setObject("brightness", brightness);
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(current);
        OSSafeReleaseNULL(minMilli);
        OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(currentMilli);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(milliNits);
        OSSafeReleaseNULL(parameters);
    }

    void publishCalibration() {
        const int32_t table[3] = {
            static_cast<int32_t>(kMinNits << 16),
            static_cast<int32_t>(kMidNits << 16),
            static_cast<int32_t>(kMaxNits << 16),
        };
        if (OSData *marketing = OSData::withBytes(table, sizeof(table))) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        if (OSData *lmax = OSData::withBytes(&table[2], sizeof(table[2]))) {
            setProperty("LmaxProduct", lmax);
            lmax->release();
        }
        struct ProductProp {
            const char *key;
            uint32_t nits;
        };
        static constexpr ProductProp kProductProps[] = {
            {"LminProduct", kMinNits},
            {"LmidProduct", kMidNits},
        };
        for (const ProductProp &prop : kProductProps) {
            if (OSNumber *num = OSNumber::withNumber(static_cast<uint64_t>(prop.nits), 32)) {
                setProperty(prop.key, num);
                num->release();
            }
        }

        struct CalibParam {
            const char *key;
            uint32_t value;
        };
        static constexpr CalibParam kCalibParams[] = {
            {"current-for-max-backlight", 20U << 16},
            {"current-for-mid-backlight", 7U << 16},
            {"hardware-max-current-limit", 20U << 16},
            {"lMaxProduct", kMaxNits << 16},
            {"lMidProduct", kMidNits << 16},
            {"lMinProduct", kMinNits << 16},
            {"lMaxPanel", kMaxNits << 16},
            {"lMidPanel", kMidNits << 16},
            {"lMinPanel", kMinNits << 16},
            {"milliAmps2NitsScaleFactor", kMaxNits << 16},
        };
        OSDictionary *calib = OSDictionary::withCapacity(10);
        if (!calib) return;
        bool allOk = true;
        for (const CalibParam &entry : kCalibParams) {
            OSNumber *num = OSNumber::withNumber(static_cast<uint64_t>(entry.value), 32);
            if (!num || !calib->setObject(entry.key, num)) {
                allOk = false;
            }
            OSSafeReleaseNULL(num);
            if (!allOk) break;
        }
        if (allOk) {
            setProperty("backlight-calibration-parameters", calib);
        }
        OSSafeReleaseNULL(calib);
    }

    void applyLevel(uint32_t value) {
        level = value;
        __atomic_store_n(&gBl.level, value, __ATOMIC_RELEASE);
        sendDsiBrightness(value);
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        GaokunBacklight *self = static_cast<GaokunBacklight *>(owner);
        if (!self) return;
        const uint64_t elapsed = now() - self->start;
        uint32_t next = self->to;
        if (elapsed < self->period) {
            next = static_cast<uint32_t>(
                static_cast<int64_t>(self->from) +
                (static_cast<int64_t>(self->to) - static_cast<int64_t>(self->from)) *
                    static_cast<int64_t>(elapsed) / static_cast<int64_t>(self->period));
        }
        if (next != self->level) self->applyLevel(next);
        if (next != self->to && sender) sender->setTimeoutMS(kStepMs);
    }

    void beginFade(uint32_t goal, uint32_t milliseconds) {
        if (fade) fade->cancelTimeout();
        from = level;
        to = goal;
        start = now();
        nanoseconds_to_absolutetime(static_cast<uint64_t>(milliseconds) * NSEC_PER_MSEC, &period);
        fadeStep(this, fade);
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        GaokunBacklight *self = static_cast<GaokunBacklight *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            self->beginFade(static_cast<uint32_t>(req >> 16) & 0xFFFFU,
                            static_cast<uint32_t>(req) & 0xFFFFU);
        }
    }

    // Console diagnostic pulse test (gaokun-bl=2): 100 -> 4095 -> 2048
    static void diagFired(OSObject *owner, IOTimerEventSource *sender) {
        GaokunBacklight *self = static_cast<GaokunBacklight *>(owner);
        if (!self) return;
        static constexpr uint32_t kTestLevels[3] = {100U, 4095U, kDefaultLevel};
        if (gBl.diagStep < 3U) {
            const uint32_t target = kTestLevels[gBl.diagStep++];
            self->beginFade(target, 250U);
            self->publish(target);
            if (gBl.diagStep < 3U && sender) sender->setTimeoutMS(2500U);
        }
    }

    void publishFirst() {
        level = to = lastGoal = kDefaultLevel;
        __atomic_store_n(&gBl.level, level, __ATOMIC_RELEASE);

        uint32_t control = 1U;
        PE_parse_boot_argn("gaokun-bl-control", &control, sizeof(control));
        const bool impersonated = (control == 1U) && impersonate();
        if (impersonated) {
            setProperty("NativeSandboxGrantProcess", "backboardd");
            setProperty("backlight-control", true);
            setProperty("new-backlight-architecture", true);
            publishCalibration();
        }
        publish(level);
        registerService();
        gBl.stage = impersonated ? 4 : 3;
    }

    static IOReturn beginOnLoop(OSObject *owner, void *, void *, void *, void *) {
        GaokunBacklight *self = static_cast<GaokunBacklight *>(owner);
        if (!self) return kIOReturnBadArgument;
        self->publishFirst();
        if (gBl.mode == 2U && self->diagTimer) {
            self->diagTimer->setTimeoutMS(5000U);
        }
        return kIOReturnSuccess;
    }

public:
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &GaokunBacklight::fadeStep);
        request = IOTimerEventSource::timerEventSource(this, &GaokunBacklight::requestFired);
        if (!loop || !fade || !request) return false;
        if (loop->addEventSource(fade) || loop->addEventSource(request)) return false;

        if (gBl.mode == 2U) {
            diagTimer = IOTimerEventSource::timerEventSource(this, &GaokunBacklight::diagFired);
            if (!diagTimer || loop->addEventSource(diagTimer)) return false;
        }

        gBl.stage = 2;
        loop->runAction(&GaokunBacklight::beginOnLoop, this);
        return true;
    }

    static uint32_t levelForNits(int32_t fixed) {
        if (fixed <= 0) return 0U;
        const uint64_t scale = static_cast<uint64_t>(kMaxNits) << 16;
        const uint64_t scaled = (static_cast<uint64_t>(fixed) * kMaxLevel + scale / 2ULL) / scale;
        uint32_t goal = (scaled < 1ULL) ? 1U
                      : (scaled > kMaxLevel ? kMaxLevel : static_cast<uint32_t>(scaled));
        if (goal && goal < kPanelMin) goal = kPanelMin;
        return goal;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
        if (!dictionary) return kIOReturnBadArgument;

        uint32_t goal = 0U;
        uint64_t milliseconds = 0ULL;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dictionary->getObject("brightness-nits"))) {
            goal = levelForNits(static_cast<int32_t>(nits->unsigned32BitValue()));
            gBl.nitsCnt++;
        } else if (OSNumber *brightness = OSDynamicCast(OSNumber, dictionary->getObject("brightness"))) {
            OSNumber *fadePeriod = OSDynamicCast(OSNumber, dictionary->getObject("FadePeriod"));
            const int32_t requested = static_cast<int32_t>(brightness->unsigned32BitValue());
            goal = requested < 0 ? 0U
                 : (static_cast<uint32_t>(requested) > kMaxLevel ? kMaxLevel : static_cast<uint32_t>(requested));
            // Clamp visible minimum inside setProperties only; advertised range stays 0..4095 so
            // CoreBrightness screen-off (goal == 0) works cleanly.
            if (goal && goal < kPanelMin) goal = kPanelMin;
            milliseconds = fadePeriod ? ((static_cast<uint64_t>(fadePeriod->unsigned32BitValue()) * 1000ULL) >> 16) : 0ULL;
            if (milliseconds > 5000ULL) milliseconds = 5000ULL;
            if (milliseconds > 0ULL) gBl.fadeCnt++;
        } else {
            return kIOReturnSuccess;
        }

        gBl.reqCount++;
        if (goal != lastGoal || milliseconds > 0ULL) {
            lastGoal = goal;
            __atomic_store_n(&gRequest, (1ULL << 63) | (static_cast<uint64_t>(goal) << 16) | milliseconds, __ATOMIC_RELEASE);
            if (request) request->setTimeoutUS(1U);
            publish(goal);
        }
        return kIOReturnSuccess;
    }
};

// Expand OSDefineMetaClassAndStructors manually so getMetaClass() answers AppleARMBacklight
// cleanly on both arm64 and arm64e once impersonating.
GaokunBacklight::MetaClass GaokunBacklight::gMetaClass;
const OSMetaClass *const GaokunBacklight::metaClass = &GaokunBacklight::gMetaClass;
const OSMetaClass *const GaokunBacklight::superClass = &IOService::gMetaClass;
GaokunBacklight::GaokunBacklight(const OSMetaClass *meta) : IOService(meta) {}
GaokunBacklight::~GaokunBacklight() {}
const OSMetaClass *GaokunBacklight::getMetaClass() const {
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(GaokunBacklight, IOService, )
OSDefineDefaultStructors(GaokunBacklight, IOService)

extern "C" {

void gaokun_backlight_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("gaokun-bl", &mode, sizeof(mode)) || (mode != 1U && mode != 2U)) return;
    if (gBl.stage != 0) return;

    gBl.mode = mode;
    gBl.dsiMask = 3U;
    PE_parse_boot_argn("gaokun-bl-dsi", &gBl.dsiMask, sizeof(gBl.dsiMask));
    gBl.dsiMask &= 3U;
    if (!gBl.dsiMask) gBl.dsiMask = 3U;

    unsigned hs = 0;
    if (PE_parse_boot_argn("gaokun-bl-hs", &hs, sizeof(hs)) && hs == 1U) gBl.useHs = true;

    unsigned wrctrld = 1U;
    PE_parse_boot_argn("gaokun-bl-wrctrld", &wrctrld, sizeof(wrctrld));
    gBl.sendWrctrld = (wrctrld != 0U);

    unsigned offWr = 1U;
    PE_parse_boot_argn("gaokun-bl-off-wrctrld", &offWr, sizeof(offWr));
    gBl.offWrctrld = (offWr != 0U);
    gBl.blEnabled = true;

    if (!mapDsiWindow(gBl.dsi[0], kDsi0Base, kDsiSize) || !mapDsiWindow(gBl.dsi[1], kDsi1Base, kDsiSize)) {
        gBl.stage = -1;
        gBl.err = -12;
        return;
    }

    for (uint32_t i = 0; i < 2; ++i) {
        volatile uint32_t *dsi = gBl.dsi[i].va;
        gBl.hwVer[i] = rd32(dsi, kRegHwVersion);
        gBl.initCtrl[i] = rd32(dsi, kRegCtrl);
        gBl.initDma[i] = rd32(dsi, kRegCmdDmaCtrl);
        gBl.initTrig[i] = rd32(dsi, kRegTrigCtrl);
        if (dsiActive(i) && (gBl.hwVer[i] == 0U || gBl.hwVer[i] == 0xFFFFFFFFU)) {
            gBl.stage = -2;
            gBl.err = -19;
            return;
        }
    }
    gBl.stage = 1;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        gBl.stage = -3;
        gBl.err = -12;
        return;
    }
    gaokun_backlight_static_init();
    const OSReturn status = OSMetaClass::postModLoad(handle);
    if (status) {
        gBl.stage = -4;
        gBl.err = status;
        return;
    }

    GaokunBacklight *backlight = OSTypeAlloc(GaokunBacklight);
    if (!backlight || !backlight->init() || !backlight->attach(IOService::getPlatform()) || !backlight->startBacklight()) {
        OSSafeReleaseNULL(backlight);
        gBl.stage = -5;
        gBl.err = -19;
        return;
    }
    backlight->release();
}

void gaokun_backlight_diag_print(int sec) {
    if (!gBl.stage) return;
    printf("[GAOKUN-DIAG +%ds] BL: st=%d err=%d hw=(%x,%x) ctl=(%x,%x) dma=(%x,%x) trg=(%x,%x) req=%u lvl=%u ok=%u fail=%u dn=(%u,%u) intr=(%x,%x) st0=(%x,%x) ack=(%x,%x)\n",
           sec, gBl.stage, gBl.err,
           gBl.hwVer[0], gBl.hwVer[1],
           gBl.initCtrl[0], gBl.initCtrl[1],
           gBl.initDma[0], gBl.initDma[1],
           gBl.initTrig[0], gBl.initTrig[1],
           gBl.reqCount, gBl.level, gBl.txOk, gBl.txFail,
           gBl.doneCnt[0], gBl.doneCnt[1],
           gBl.lastIntr[0], gBl.lastIntr[1],
           gBl.lastSt0[0], gBl.lastSt0[1],
           gBl.lastAck[0], gBl.lastAck[1]);
}

void gaokun_bl_get_hud_stats(int *st, uint32_t *req, uint32_t *lvl,
                             uint32_t *ok, uint32_t *fail) {
    if (st)   *st   = gBl.stage;
    if (req)  *req  = gBl.reqCount;
    if (lvl)  *lvl  = gBl.level;
    if (ok)   *ok   = gBl.txOk;
    if (fail) *fail = gBl.txFail;
}

void gaokun_bl_get_hud_fade(uint32_t *fadeCnt) {
    if (fadeCnt) *fadeCnt = gBl.fadeCnt;
}

void gaokun_bl_get_hud_nits(uint32_t *nitsCnt) {
    if (nitsCnt) *nitsCnt = gBl.nitsCnt;
}

uint32_t gaokun_bl_is_off(void) {
    return (gBl.stage >= 3 && __atomic_load_n(&gBl.level, __ATOMIC_ACQUIRE) == 0U) ? 1U : 0U;
}

uint32_t gaokun_bl_get_off_count(void) {
    return __atomic_load_n(&gBl.offCnt, __ATOMIC_ACQUIRE);
}

} // extern "C"
