// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunAls.cpp: Ambient Light Sensor service bridging SLPI TCS3701 (`ambient_light`) to
// iPadOS 17.7.11 CoreBrightness (`backboardd`) via 21H461 IOHIDEventService ABI.
// Boot-arg gated (`gaokun-als=1`, verbose sampling log `gaokun-als-log=1`).

#include "OriginalHidEventServiceABI.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern void gaokun_als_static_init(void) __asm__("__GLOBAL__sub_I_GaokunAls.cpp");
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
}

namespace {

constexpr uint32_t kAppleVendorPage   = 0xFF00U;
constexpr uint32_t kAppleAlsUsage     = 0x0004U;
constexpr uint32_t kEventTypeAls      = 12U; // kIOHIDEventTypeAmbientLightSensor
constexpr uint32_t kDefaultIntervalUs = 250000U;
constexpr uint32_t kMinIntervalUs     = 50000U;
constexpr uint32_t kMaxIntervalUs     = 5000000U;
constexpr uint32_t kMaxLux            = 100000U;

struct AlsSharedInput {
    volatile uint32_t seq;
    volatile uint32_t lux;
    volatile uint32_t raw;
};

struct AlsDiagState {
    int stage;
    int err;
    uint32_t rxCnt;
    uint32_t txCnt;
    uint32_t copyCnt;
    uint32_t setPropsCnt;
    uint32_t reportIntervalUs;
    uint32_t lux;
    uint32_t raw;
    uint32_t ucCnt;
    uint32_t openCnt;
    uint32_t openFailCnt;
    uint32_t closeCnt;
    uint32_t blPropCnt;
    uint32_t lastBlProp;
    uint32_t otherPropCnt;
    int32_t autoBr = -1;
    uint32_t intMode;
    uint32_t riHist[4];
    uint32_t riHistLen;
    char lastPropKey[24];
    bool verbose;
    volatile uint8_t ucSpin;
    IOService *activeUc;
    uint32_t lastUcType;
    uint32_t lastOpenOpts;
};

AlsSharedInput gAlsInput = {};
AlsDiagState gAls = {};

void ucLock() {
    while (__atomic_test_and_set(&gAls.ucSpin, __ATOMIC_ACQUIRE)) {
        __asm__ volatile("yield");
    }
}

void ucUnlock() {
    __atomic_clear(&gAls.ucSpin, __ATOMIC_RELEASE);
}

OSObject *makeAlsEvent(uint32_t lux, uint32_t raw) {
    if (lux > kMaxLux) lux = kMaxLux;
    const uint32_t ch0 = raw ? raw : (lux * 4U);
    const uint32_t ch1 = ch0 / 2U;
    return gaokun_hid_als_event(mach_absolute_time(), lux, ch0, ch1, 0U, 0U, 0U);
}

void setUInt32Prop(OSDictionary *dict, const char *key, uint32_t value) {
    OSNumber *num = OSNumber::withNumber(value, 32);
    if (num) {
        dict->setObject(key, num);
        num->release();
    }
}

void setUInt32ServiceProp(IOService *svc, const char *key, uint32_t value) {
    OSNumber *num = OSNumber::withNumber(value, 32);
    if (num) {
        svc->setProperty(key, num);
        num->release();
    }
}

} // namespace

class GaokunAlsService : public IOHIDEventService {
    OSDeclareDefaultStructors(GaokunAlsService)

    IOWorkLoop *wl = nullptr;
    IOTimerEventSource *timer = nullptr;
    uint32_t reportIntervalUs = kDefaultIntervalUs;
    uint32_t lastSeq = 0;
    uint32_t quietTicks = 0;

    void publishIdentityProperties() {
        setUInt32ServiceProp(this, "PrimaryUsagePage", kAppleVendorPage);
        setUInt32ServiceProp(this, "PrimaryUsage", kAppleAlsUsage);
        setUInt32ServiceProp(this, "IOHIDOrientationType", 1U);
        setUInt32ServiceProp(this, "Orientation", 1U);
        setUInt32ServiceProp(this, "Placement", 1U);
        setUInt32ServiceProp(this, "ALSSensorType", 1U);
        setUInt32ServiceProp(this, "ReportInterval", reportIntervalUs);
        setUInt32ServiceProp(this, "QueueSize", 16384U);
        setProperty("Calibrated", true);
        setProperty("Built-In", true);
        setProperty("HIDServiceSupport", true);
        setProperty("HIDDefaultBehavior", true);
        setProperty("Transport", "SLPI");
        setProperty("Product", "Gaokun Ambient Light Sensor");
        setProperty("NativeSandboxGrantProcess", "backboardd");

        OSDictionary *pair = OSDictionary::withCapacity(2);
        OSArray *pairs = OSArray::withCapacity(1);
        if (pair && pairs) {
            setUInt32Prop(pair, "DeviceUsagePage", kAppleVendorPage);
            setUInt32Prop(pair, "DeviceUsage", kAppleAlsUsage);
            pairs->setObject(pair);
            setProperty("DeviceUsagePairs", pairs);
        }
        OSSafeReleaseNULL(pair);
        OSSafeReleaseNULL(pairs);
    }

    uint32_t intervalMs() const {
        if (reportIntervalUs == 0U) return 0U;
        uint32_t clamped = reportIntervalUs;
        if (clamped < kMinIntervalUs) clamped = kMinIntervalUs;
        if (clamped > kMaxIntervalUs) clamped = kMaxIntervalUs;
        return clamped / 1000U;
    }

    static IOReturn rearmAction(OSObject *owner, void *, void *, void *, void *) {
        GaokunAlsService *self = OSDynamicCast(GaokunAlsService, owner);
        if (!self || !self->timer) return kIOReturnSuccess;
        self->timer->cancelTimeout();
        const uint32_t ms = self->intervalMs();
        if (ms > 0U) {
            self->quietTicks = 999U;
            self->timer->setTimeoutMS(5U);
        }
        return kIOReturnSuccess;
    }

    static void tickFired(OSObject *owner, IOTimerEventSource *sender) {
        GaokunAlsService *self = OSDynamicCast(GaokunAlsService, owner);
        if (!self) return;

        const uint32_t seq = __atomic_load_n(&gAlsInput.seq, __ATOMIC_ACQUIRE);
        const uint32_t lux = __atomic_load_n(&gAlsInput.lux, __ATOMIC_RELAXED);
        const uint32_t raw = __atomic_load_n(&gAlsInput.raw, __ATOMIC_RELAXED);

        const uint32_t ms = self->intervalMs();
        if (seq != 0U && ms > 0U) {
            const bool changed = (seq != self->lastSeq);
            const uint32_t heartbeatTicks = (ms < 1000U) ? (1000U / ms) : 1U;
            if (changed || ++self->quietTicks >= heartbeatTicks) {
                self->lastSeq = seq;
                self->quietTicks = 0;
                if (OSObject *ev = makeAlsEvent(lux, raw)) {
                    self->dispatchEvent(ev, 0U);
                    ev->release();
                    gAls.txCnt++;
                    if (gAls.verbose && (gAls.txCnt <= 5U || changed)) {
                        printf("GaokunALS: dispatch lux=%u raw=%u tx=%u\n", lux, raw, gAls.txCnt);
                    }
                }
            }
        }

        if (ms > 0U && sender) sender->setTimeoutMS(ms);
    }

public:
    bool handleStart(IOService *provider) override {
        if (!IOHIDEventService::handleStart(provider)) return false;

        wl = IOWorkLoop::workLoop();
        timer = wl ? IOTimerEventSource::timerEventSource(this, &GaokunAlsService::tickFired) : nullptr;
        if (!wl || !timer || wl->addEventSource(timer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(timer);
            OSSafeReleaseNULL(wl);
            return false;
        }

        publishIdentityProperties();
        gAls.reportIntervalUs = reportIntervalUs;
        timer->setTimeoutMS(intervalMs());
        return true;
    }

    void handleStop(IOService *provider) override {
        if (timer) {
            timer->cancelTimeout();
            if (wl) wl->removeEventSource(timer);
            OSSafeReleaseNULL(timer);
        }
        IOHIDEventService::handleStop(provider);
    }

    void free() override {
        OSSafeReleaseNULL(wl);
        IOHIDEventService::free();
    }

    UInt32 getPrimaryUsagePage() override {
        return kAppleVendorPage;
    }

    UInt32 getPrimaryUsage() override {
        return kAppleAlsUsage;
    }

    bool handleOpen(IOService *forClient, IOOptionBits options, void *arg) override {
        gAls.lastOpenOpts = options;
        const bool ok = IOHIDEventService::handleOpen(forClient, options, arg);
        if (ok) {
            gAls.openCnt++;
            if (gAls.lastUcType == 0x65737563U) {
                const boolean_t prev = ml_set_interrupts_enabled(FALSE);
                ucLock();
                gAls.activeUc = forClient;
                ucUnlock();
                ml_set_interrupts_enabled(prev);
            }
        } else {
            gAls.openFailCnt++;
        }
        return ok;
    }

    void handleClose(IOService *forClient, IOOptionBits options) override {
        {
            const boolean_t prev = ml_set_interrupts_enabled(FALSE);
            ucLock();
            if (gAls.activeUc == forClient) {
                gAls.activeUc = nullptr;
            }
            ucUnlock();
            ml_set_interrupts_enabled(prev);
        }
        gAls.closeCnt++;
        IOHIDEventService::handleClose(forClient, options);
    }

    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override {
        gAls.lastUcType = type;
        gAls.ucCnt++;
        return IOHIDEventService::newUserClient(owningTask, securityID, type, properties, handler);
    }

    OSObject *copyEvent(UInt32 type, OSObject *matching, IOOptionBits options) override {
        if (type == kEventTypeAls) {
            gAls.copyCnt++;
            const uint32_t seq = __atomic_load_n(&gAlsInput.seq, __ATOMIC_ACQUIRE);
            const uint32_t lux = seq ? __atomic_load_n(&gAlsInput.lux, __ATOMIC_RELAXED) : 200U;
            const uint32_t raw = seq ? __atomic_load_n(&gAlsInput.raw, __ATOMIC_RELAXED) : (lux * 4U);
            return makeAlsEvent(lux, raw);
        }
        return IOHIDEventService::copyEvent(type, matching, options);
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (dict) {
            if (OSNumber *ri = OSDynamicCast(OSNumber, dict->getObject("ReportInterval"))) {
                uint32_t us = ri->unsigned32BitValue();
                if (us != 0U) {
                    if (us < kMinIntervalUs) us = kMinIntervalUs;
                    if (us > kMaxIntervalUs) us = kMaxIntervalUs;
                }
                if (gAls.riHistLen < 4U) {
                    gAls.riHist[gAls.riHistLen++] = us;
                } else {
                    gAls.riHist[0] = gAls.riHist[1];
                    gAls.riHist[1] = gAls.riHist[2];
                    gAls.riHist[2] = gAls.riHist[3];
                    gAls.riHist[3] = us;
                }
                const uint32_t prev = __atomic_exchange_n(&reportIntervalUs, us, __ATOMIC_RELEASE);
                gAls.reportIntervalUs = us;
                gAls.setPropsCnt++;
                setUInt32ServiceProp(this, "ReportInterval", us);
                if (gAls.verbose || gAls.setPropsCnt <= 5U) {
                    printf("GaokunALS: setProperties ReportInterval %u -> %u us\n", prev, us);
                }
                if (wl && ((prev == 0U && us != 0U) || us == 0U || (us != 0U && us < prev))) {
                    wl->runAction(&GaokunAlsService::rearmAction, this);
                }
            }
            if (OSCollectionIterator *iter = OSCollectionIterator::withCollection(dict)) {
                while (const OSSymbol *key = OSDynamicCast(OSSymbol, iter->getNextObject())) {
                    const char *kstr = key->getCStringNoCopy();
                    if (!kstr || strcmp(kstr, "ReportInterval") == 0) continue;
                    gAls.otherPropCnt++;
                    size_t i = 0;
                    for (; i + 1U < sizeof(gAls.lastPropKey) && kstr[i] != '\0'; ++i) {
                        gAls.lastPropKey[i] = kstr[i];
                    }
                    gAls.lastPropKey[i] = '\0';
                    if (strcmp(kstr, "IOHIDBacklightLevel") == 0) {
                        gAls.blPropCnt++;
                        if (OSNumber *blNum = OSDynamicCast(OSNumber, dict->getObject(key))) {
                            gAls.lastBlProp = blNum->unsigned32BitValue();
                        }
                    } else if (strcmp(kstr, "DisplayBrightnessAuto") == 0) {
                        if (OSBoolean *b = OSDynamicCast(OSBoolean, dict->getObject(key))) {
                            gAls.autoBr = b->isTrue() ? 1 : 0;
                        } else if (OSNumber *n = OSDynamicCast(OSNumber, dict->getObject(key))) {
                            gAls.autoBr = n->unsigned32BitValue() ? 1 : 0;
                        }
                    } else if (strcmp(kstr, "ALSIntegrationMode") == 0) {
                        if (OSNumber *n = OSDynamicCast(OSNumber, dict->getObject(key))) {
                            gAls.intMode = n->unsigned32BitValue();
                        }
                    }
                }
                OSSafeReleaseNULL(iter);
            }
        }
        return IOHIDEventService::setProperties(properties);
    }
};

OSDefineMetaClassAndStructors(GaokunAlsService, IOHIDEventService)

extern "C" {

void gaokun_als_update(uint32_t lux, uint32_t rawCh0) {
    if (lux > kMaxLux) lux = kMaxLux;
    __atomic_store_n(&gAlsInput.lux, lux, __ATOMIC_RELAXED);
    __atomic_store_n(&gAlsInput.raw, rawCh0, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gAlsInput.seq, 1U, __ATOMIC_RELEASE);
    gAls.lux = lux;
    gAls.raw = rawCh0;
    gAls.rxCnt++;
}

void gaokun_als_probe(void) {
    unsigned en = 0;
    if (!PE_parse_boot_argn("gaokun-als", &en, sizeof(en)) || en != 1U) return;
    if (gAls.stage != 0) return;

    unsigned log = 0;
    if (PE_parse_boot_argn("gaokun-als-log", &log, sizeof(log)) && log == 1U) gAls.verbose = true;

    gAls.stage = 1;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        gAls.stage = -1;
        gAls.err = -12;
        return;
    }
    gaokun_als_static_init();
    const OSReturn status = OSMetaClass::postModLoad(handle);
    if (status) {
        gAls.stage = -2;
        gAls.err = status;
        return;
    }

    IOService *platform = IOService::getPlatform();
    IOService *nub = new IOService;
    if (!platform || !nub || !nub->init()) {
        OSSafeReleaseNULL(nub);
        gAls.stage = -3;
        gAls.err = -12;
        return;
    }
    nub->setName("GaokunAlsNub");
    if (!nub->attach(platform) || !nub->start(platform)) {
        nub->detach(platform);
        nub->release();
        gAls.stage = -4;
        gAls.err = -19;
        return;
    }
    gAls.stage = 2;

    GaokunAlsService *svc = OSTypeAlloc(GaokunAlsService);
    if (!svc || !svc->init() || !svc->attach(nub) || !svc->start(nub)) {
        if (svc) {
            svc->detach(nub);
            svc->release();
        }
        nub->stop(platform);
        nub->detach(platform);
        nub->release();
        gAls.stage = -5;
        gAls.err = -19;
        return;
    }
    svc->release();
    nub->release();
    gAls.stage = 3;
    printf("GaokunALS: GaokunAlsService PUBLISHED (0xFF00:0x0004, IOHIDEventService)\n");
}

void gaokun_als_diag_print(int sec) {
    if (!gAls.stage) return;
    printf("[GAOKUN-DIAG +%ds] ALS: st=%d err=%d rx=%u tx=%u cp=%u sp=%u ri=%u lux=%u raw=%u uc=%u op=%u/%u cl=%u blp=%u(%u) ak=%u(%s)\n",
           sec, gAls.stage, gAls.err, gAls.rxCnt, gAls.txCnt,
           gAls.copyCnt, gAls.setPropsCnt, gAls.reportIntervalUs,
           gAls.lux, gAls.raw, gAls.ucCnt, gAls.openCnt, gAls.openFailCnt, gAls.closeCnt,
           gAls.blPropCnt, gAls.lastBlProp, gAls.otherPropCnt,
           gAls.lastPropKey[0] ? gAls.lastPropKey : "-");
}

void gaokun_als_get_hud_stats(int *st, uint32_t *rx, uint32_t *tx,
                              uint32_t *cp, uint32_t *sp, uint32_t *ri,
                              uint32_t *lux, uint32_t *raw) {
    if (st)  *st  = gAls.stage;
    if (rx)  *rx  = gAls.rxCnt;
    if (tx)  *tx  = gAls.txCnt;
    if (cp)  *cp  = gAls.copyCnt;
    if (sp)  *sp  = gAls.setPropsCnt;
    if (ri)  *ri  = gAls.reportIntervalUs;
    if (lux) *lux = __atomic_load_n(&gAlsInput.lux, __ATOMIC_RELAXED);
    if (raw) *raw = __atomic_load_n(&gAlsInput.raw, __ATOMIC_RELAXED);
}

void gaokun_als_get_hud_detail(uint32_t *uc, uint32_t *op, uint32_t *opf, uint32_t *cl,
                               uint32_t *blp, uint32_t *blv, uint32_t *ak,
                               char *lastKey, size_t lastKeyCap,
                               uint32_t *riHistOut, uint32_t *riHistLenOut) {
    if (uc)  *uc  = gAls.ucCnt;
    if (op)  *op  = gAls.openCnt;
    if (opf) *opf = gAls.openFailCnt;
    if (cl)  *cl  = gAls.closeCnt;
    if (blp) *blp = gAls.blPropCnt;
    if (blv) *blv = gAls.lastBlProp;
    if (ak)  *ak  = gAls.otherPropCnt;
    if (lastKey && lastKeyCap > 0U) {
        const char *src = gAls.lastPropKey[0] ? gAls.lastPropKey : "-";
        size_t i = 0;
        for (; i + 1U < lastKeyCap && src[i] != '\0'; ++i) {
            lastKey[i] = src[i];
        }
        lastKey[i] = '\0';
    }
    const uint32_t n = (gAls.riHistLen <= 4U) ? gAls.riHistLen : 4U;
    if (riHistLenOut) *riHistLenOut = n;
    if (riHistOut) {
        for (uint32_t i = 0; i < n; ++i) {
            riHistOut[i] = gAls.riHist[i];
        }
    }
}

void gaokun_als_get_hud_queue(uint32_t *ucType, uint32_t *openOpts, uint32_t *ucState,
                              uint32_t *hasQ, uint32_t *hasPort, uint32_t *enq,
                              uint32_t *drop, uint32_t *lastType, uint32_t *qOpts,
                              uint32_t *qNotify, uint32_t *qHead, uint32_t *qTail) {
    uint32_t vUcType = gAls.lastUcType;
    uint32_t vOpenOpts = gAls.lastOpenOpts;
    uint32_t vUcState = 0U;
    uint32_t vHasQ = 0U;
    uint32_t vHasPort = 0U;
    uint32_t vEnq = 0U;
    uint32_t vDrop = 0U;
    uint32_t vLastType = 0U;
    uint32_t vQOpts = 0U;
    uint32_t vQNotify = 0U;
    uint32_t vQHead = 0U;
    uint32_t vQTail = 0U;

    const boolean_t prev = ml_set_interrupts_enabled(FALSE);
    ucLock();
    const uint8_t *uc = reinterpret_cast<const uint8_t *>(gAls.activeUc);
    if (uc != nullptr) {
        const uint8_t *q = *reinterpret_cast<const uint8_t *const *>(uc + 224);
        vUcState = *reinterpret_cast<const uint32_t *>(uc + 248);
        vLastType = *reinterpret_cast<const uint32_t *>(uc + 264);
        vDrop = *reinterpret_cast<const uint32_t *>(uc + 268);
        vEnq = static_cast<uint32_t>(*reinterpret_cast<const uint64_t *>(uc + 280));
        const uintptr_t port = *reinterpret_cast<const uintptr_t *>(uc + 288);
        vHasPort = (port != 0U) ? 1U : 0U;
        if (q != nullptr) {
            vHasQ = 1U;
            vQOpts = *reinterpret_cast<const uint32_t *>(q + 64);
            vQNotify = static_cast<uint32_t>(*reinterpret_cast<const uint64_t *>(q + 72));
            const uint8_t *mem = *reinterpret_cast<const uint8_t *const *>(q + 16);
            if (mem != nullptr) {
                vQHead = *reinterpret_cast<const uint32_t *>(mem + 4);
                vQTail = *reinterpret_cast<const uint32_t *>(mem + 8);
            }
        }
    }
    ucUnlock();
    ml_set_interrupts_enabled(prev);

    if (ucType)   *ucType   = vUcType;
    if (openOpts) *openOpts = vOpenOpts;
    if (ucState)  *ucState  = vUcState;
    if (hasQ)     *hasQ     = vHasQ;
    if (hasPort)  *hasPort  = vHasPort;
    if (enq)      *enq      = vEnq;
    if (drop)     *drop     = vDrop;
    if (lastType) *lastType = vLastType;
    if (qOpts)    *qOpts    = vQOpts;
    if (qNotify)  *qNotify  = vQNotify;
    if (qHead)    *qHead    = vQHead;
    if (qTail)    *qTail    = vQTail;
}

void gaokun_als_get_hud_auto(int32_t *dba, uint32_t *aim) {
    if (dba) *dba = gAls.autoBr;
    if (aim) *aim = gAls.intMode;
}

} // extern "C"
