// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunWifiStack.cpp: SC8280XP PCIe4 + WCN6855 hw2.1 full Wi-Fi platform layer for Huawei MateBook E Go (gaokun3).
// Provides: <4 GiB DMA arena (via IOBufferMemoryDescriptor or /chosen/darwinboot-memory-outside), DesignWare iMSI
// (GIC SPI 141), PCI config/BAR0 callbacks, BSD VFS firmware reader (/private/var/ngpu/wifi-fw/), org.unixnu.wifi.control
// socket for unixnu-wpa_supplicant, late IOService registration for GaokunWifiNet (en0), and HUD telemetry.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "nw_abi.h"
#include "nw_control_endpoint.h"

extern "C" {
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
void _disable_preemption(void);
void _enable_preemption(void);
extern kmod_info_t g_kernel_kmod_info;

void native_wifi_net_static_init(void) __asm__("__GLOBAL__sub_I_GaokunWifiNet.cpp");
void gaokun_wifi_net_start(const uint8_t mac[6]);
int gaokun_wifi_vfs_read(const char *path, void *(*alloc_fn)(size_t), void (*free_fn)(void *, size_t),
                         uint8_t **out_data, size_t *out_size);

extern volatile int nw_wifi_bhi_next;
extern void (*volatile nw_wifi_pre_bhi)(uint32_t off, uint32_t v);
extern volatile int nw_wifi_gaokun_quirks;
extern volatile unsigned int nw_wifi_gaokun_dbg;
extern void nw_wifi_wr_note(uint32_t off, uint32_t v);

char native_wifi_text[512][112];
volatile uint32_t native_wifi_text_n;
char native_wifi_note[128][112];
volatile uint32_t native_wifi_note_n;
volatile uint32_t gaokun_wifi_stack[16];
}

namespace {

// SC8280XP PCIe4 constants (sc8280xp.dtsi: pcie4@1c00000)
constexpr uint64_t kDbi = 0x30000000ULL;
constexpr uint64_t kConfig = 0x30100000ULL;
constexpr uint32_t kMsiSpi = 141U;
constexpr uint32_t kMsiAddrLo = 0x820U;
constexpr uint32_t kMsiAddrHi = 0x824U;
constexpr uint32_t kMsiEnable0 = 0x828U;
constexpr uint32_t kMsiMask0 = 0x82cU;
constexpr uint32_t kMsiStatus0 = 0x830U;
constexpr char kFirmwareRoot[] = "/private/var/ngpu/wifi-fw/";

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    if (!mem) return false;
    w.map = mem->map(kIOMapAnywhere | cache);
    mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
inline void civacRange(const uint8_t *c, uint32_t n) {
    if (!c || !n) return;
    const uintptr_t start = reinterpret_cast<uintptr_t>(c) & ~63ULL;
    const uintptr_t end = (reinterpret_cast<uintptr_t>(c) + n + 63ULL) & ~63ULL;
    for (uintptr_t p = start; p < end; p += 64ULL) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    barrier();
}

void zeroArena(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    while (n && (reinterpret_cast<uintptr_t>(p) & 7ULL)) {
        *static_cast<volatile uint8_t *>(p++) = 0;
        --n;
    }
    volatile uint64_t *q = reinterpret_cast<volatile uint64_t *>(p);
    while (n >= 8U) {
        *q++ = 0ULL;
        n -= 8U;
    }
    p = const_cast<uint8_t *>(reinterpret_cast<const volatile uint8_t *>(q));
    while (n--) {
        *static_cast<volatile uint8_t *>(p++) = 0;
    }
}

unsigned gStepMs = 0;
void cp(uint32_t step) {
    gaokun_wifi_stack[0] = step;
    barrier();
    if (gStepMs) IOSleep(gStepMs);
}

void pLog(int level, const char *line);
extern "C" void gaokun_wifi_logf(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

// ---- Coherent <4 GiB DMA Arena -----------------------------------------------------------------------------------------------
constexpr unsigned kArenaBlocks = 32768U;
uint32_t arenaMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return uint32_t(ns / 1000000ULL);
}

struct Arena {
    uint8_t *va;
    uint64_t physBase;
    size_t bytes;
    uint32_t mode; // 1=XNU <4G cached, 2=darwinboot-outside <4G WC, 3=XNU 36-bit cached
    bool needCacheMaint;
    IOBufferMemoryDescriptor *bufDesc;
    IOMemoryMap *extMap;
    struct Block { uint32_t off, size; bool used; uint32_t born; } *blocks;
    unsigned count;
    size_t used, peak;
    unsigned failures;
} gArena;

uint32_t gArenaLock = 0;
inline void arenaLock() { while (__atomic_exchange_n(&gArenaLock, 1U, __ATOMIC_ACQUIRE)) __asm__ volatile("yield"); }
inline void arenaUnlock() { __atomic_store_n(&gArenaLock, 0U, __ATOMIC_RELEASE); }

bool findOutsideSlice32(size_t bytes, uint64_t *outPa) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *data = chosen ? OSDynamicCast(OSData, chosen->getProperty("darwinboot-memory-outside")) : nullptr;
    uint64_t bestPa = 0;
    if (data && data->getLength() >= 16U) {
        const uint64_t *pairs = static_cast<const uint64_t *>(data->getBytesNoCopy());
        const unsigned count = data->getLength() / 16U;
        for (unsigned i = 0; i < count; ++i) {
            const uint64_t base = pairs[2U * i];
            const uint64_t size = pairs[2U * i + 1U];
            if (!base || !size) continue;
            uint64_t lo = base;
            uint64_t hi = base + size;
            if (hi < lo) continue;
            if (lo < 0x80000000ULL) lo = 0x80000000ULL;
            if (hi > 0x100000000ULL) hi = 0x100000000ULL;
            if (hi <= lo || hi - lo < bytes) continue;
            // Take from the top of the range (2 MiB aligned)
            const uint64_t align = 0x200000ULL;
            const uint64_t candidate = (hi - bytes) & ~(align - 1ULL);
            if (candidate >= lo && candidate + bytes <= hi) {
                if (candidate > bestPa) bestPa = candidate;
            }
        }
    }
    OSSafeReleaseNULL(chosen);
    if (!bestPa) return false;
    *outPa = bestPa;
    return true;
}

bool arenaInit(size_t bytes) {
    gArena.blocks = static_cast<Arena::Block *>(IOMallocData(kArenaBlocks * sizeof(Arena::Block)));
    if (!gArena.blocks) return false;
    gArena.bytes = 0;

    // Mode 2: Free UEFI DRAM outside XNU's window below 4 GiB (/chosen/darwinboot-memory-outside)
    {
        const size_t candidates[] = { bytes, 64U << 20, 48U << 20, 32U << 20 };
        for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]) && !gArena.va; ++i) {
            const size_t tryBytes = candidates[i];
            if (!tryBytes || tryBytes > bytes) continue;
            bool dup = false;
            for (size_t j = 0; j < i; ++j) {
                if (candidates[j] == tryBytes) { dup = true; break; }
            }
            if (dup) continue;
            uint64_t extPa = 0;
            if (!findOutsideSlice32(tryBytes, &extPa)) continue;
            IODeviceMemory *mem = IODeviceMemory::withRange(extPa, tryBytes);
            IOMemoryMap *mp = mem ? mem->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
            if (mem) mem->release();
            if (mp && mp->getVirtualAddress()) {
                uint8_t *va = reinterpret_cast<uint8_t *>(mp->getVirtualAddress());
                // Clean & invalidate via mapped VA (never call flush_dcache64 phys=TRUE outside XNU gPhysBase)
                civacRange(va, static_cast<uint32_t>(tryBytes));
                gArena.extMap = mp;
                gArena.va = va;
                gArena.physBase = extPa;
                gArena.bytes = tryBytes;
                gArena.mode = 2U;
                gArena.needCacheMaint = false;
                zeroArena(gArena.va, tryBytes);
                barrier();
            } else if (mp) {
                mp->release();
            }
        }
    }

    const size_t fbBytes = bytes > (32U << 20) ? (32U << 20) : bytes;

    // Mode 1: XNU < 4 GiB physically contiguous DMA buffer (Normal WB, hardware coherent on SC8280XP pcie4)
    if (!gArena.va) {
        IOBufferMemoryDescriptor *d32 = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, fbBytes, 0x00000000FFFFF000ULL);
        if (d32 && d32->prepare() == kIOReturnSuccess) {
            uint8_t *va = static_cast<uint8_t *>(d32->getBytesNoCopy());
            const uint64_t pa = va ? d32->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone) : 0;
            if (va && pa >= 0x80000000ULL && pa + fbBytes <= 0x100000000ULL) {
                gArena.bufDesc = d32;
                gArena.va = va;
                gArena.physBase = pa;
                gArena.bytes = fbBytes;
                gArena.mode = 1U;
                gArena.needCacheMaint = true;
                zeroArena(gArena.va, fbBytes);
                civacRange(gArena.va, static_cast<uint32_t>(fbBytes));
            } else {
                d32->release();
            }
        } else if (d32) {
            d32->release();
        }
    }

    // Mode 3: 36-bit fallback inside XNU RAM
    if (!gArena.va) {
        IOBufferMemoryDescriptor *d36 = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, fbBytes, 0x0000000FFFFFF000ULL);
        if (d36 && d36->prepare() == kIOReturnSuccess) {
            uint8_t *va = static_cast<uint8_t *>(d36->getBytesNoCopy());
            const uint64_t pa = va ? d36->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone) : 0;
            if (va && pa) {
                gArena.bufDesc = d36;
                gArena.va = va;
                gArena.physBase = pa;
                gArena.bytes = fbBytes;
                gArena.mode = 3U;
                gArena.needCacheMaint = true;
                zeroArena(gArena.va, fbBytes);
                civacRange(gArena.va, static_cast<uint32_t>(fbBytes));
            } else {
                d36->release();
            }
        } else if (d36) {
            d36->release();
        }
    }

    if (!gArena.va || !gArena.physBase || !gArena.bytes) {
        IOFreeData(gArena.blocks, kArenaBlocks * sizeof(Arena::Block));
        gArena.blocks = nullptr;
        return false;
    }

    // Reserve last 4 KiB as MSI write sink; optionally reserve first 512 KiB for BHI SBL image
    unsigned base = 1U;
    PE_parse_boot_argn("gaokun-wifi-sbl-base", &base, sizeof base);
    const uint32_t startOff = (base && gArena.bytes > 0x100000U) ? 0x80000U : 0U;
    gArena.blocks[0] = {startOff, static_cast<uint32_t>(gArena.bytes - 4096U - startOff), false, 0U};
    gArena.count = 1U;
    gArena.used = gArena.peak = 4096U;
    return true;
}

inline uint64_t sinkIova() { return gArena.physBase + gArena.bytes - 4096ULL; }

void *arenaAllocLocked(size_t n, uint64_t *bus) {
    if (nw_wifi_bhi_next && n == 0x80000U && gArena.blocks[0].off == 0x80000U && gArena.count + 1U <= kArenaBlocks) {
        nw_wifi_bhi_next = 0;
        memmove(&gArena.blocks[1], &gArena.blocks[0], gArena.count * sizeof(Arena::Block));
        gArena.blocks[0] = {0U, 0x80000U, true, arenaMs()};
        ++gArena.count;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        zeroArena(gArena.va, n);
        if (gArena.needCacheMaint) civacRange(gArena.va, static_cast<uint32_t>(n));
        barrier();
        if (bus) *bus = gArena.physBase;
        return gArena.va;
    }
    n = (n + 63ULL) & ~size_t(63);
    if (n >= 4096U) n = (n + 4095ULL) & ~size_t(4095);
    uint32_t align = 64U;
    if (n >= 4096U) {
        align = 4096U;
        while (align < n && align < 0x100000U) align <<= 1;
    }
    for (unsigned i = 0; i < gArena.count; ++i) {
        Arena::Block &b = gArena.blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.off + align - 1U) & ~(align - 1U);
        const uint32_t pad = start - b.off;
        if (b.size < pad + n) continue;
        const bool tail = b.size > pad + n;
        const unsigned extra = (pad ? 1U : 0U) + (tail ? 1U : 0U);
        if (gArena.count + extra > kArenaBlocks) continue;
        const Arena::Block whole = b;
        memmove(&gArena.blocks[i + extra], &gArena.blocks[i], (gArena.count - i) * sizeof(Arena::Block));
        gArena.count += extra;
        unsigned at = i;
        if (pad) { gArena.blocks[at] = {whole.off, pad, false, 0U}; ++at; }
        gArena.blocks[at] = {start, static_cast<uint32_t>(n), true, arenaMs()};
        if (tail) gArena.blocks[at + 1] = {start + static_cast<uint32_t>(n), whole.size - pad - static_cast<uint32_t>(n), false, 0U};
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        zeroArena(p, n);
        if (gArena.needCacheMaint) civacRange(p, static_cast<uint32_t>(n));
        barrier();
        if (bus) *bus = gArena.physBase + start;
        return p;
    }
    ++gArena.failures;
    return nullptr;
}

void *arenaAlloc(size_t n, uint64_t *bus) {
    arenaLock();
    void *p = arenaAllocLocked(n, bus);
    const size_t used = gArena.used, total = gArena.bytes;
    arenaUnlock();
    if (!p) gaokun_wifi_logf(3, "wifi: DMA arena full (want %zu, used %zu / %zu)", n, used, total);
    return p;
}

void arenaFree(void *p) {
    if (!p || static_cast<uint8_t *>(p) < gArena.va || static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) return;
    const uint32_t off = uint32_t(static_cast<uint8_t *>(p) - gArena.va);
    arenaLock();
    for (unsigned i = 0; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) continue;
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1 < gArena.count && !gArena.blocks[i + 1].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1].size;
            memmove(&gArena.blocks[i + 1], &gArena.blocks[i + 2], (gArena.count - i - 2) * sizeof(Arena::Block));
            --gArena.count;
        }
        if (i > 0 && !gArena.blocks[i - 1].used) {
            gArena.blocks[i - 1].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1], (gArena.count - i - 1) * sizeof(Arena::Block));
            --gArena.count;
        }
        break;
    }
    arenaUnlock();
}

// ---- lx_platform callbacks -----------------------------------------------------------------------------------------------------
uint64_t pNowNs() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns; }
uint64_t pBootNs() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_continuous_time(), &ns); return ns; }
void pBusyDelayUs(unsigned int us) { IODelay(us); }
uint64_t pNow() { return pNowNs() / 1000000ULL; }
void pSleep(unsigned ms) { IOSleep(ms); }

volatile uint32_t gMsiPending, gMsiCount, gMsiBits, gMsiWake;
bool gMsiAttached = false;
volatile bool gMainlineReady = false;

void cleanBlocks(uint32_t maxSize) {
    if (!gArena.needCacheMaint || (nw_wifi_gaokun_quirks & 256) || !gArena.blocks) return;
    const uint32_t now = arenaMs();
    arenaLock();
    for (unsigned i = 0; i < gArena.count; ++i) {
        const Arena::Block &b = gArena.blocks[i];
        if (!b.used || (b.size > maxSize && now - b.born > 2000U)) continue;
        civacRange(gArena.va + b.off, b.size);
    }
    arenaUnlock();
    barrier();
}

void pPoll() {
    if (!(nw_wifi_gaokun_quirks & 512)) cleanBlocks(0x10000U);
    nw_wifi_irq_mode(gMsiAttached ? 1 : 0);
    const uint32_t pending = __atomic_exchange_n(&gMsiPending, 0U, __ATOMIC_ACQ_REL);
    if (pending) nw_wifi_irq_pending(pending);
    nw_wifi_poll();
}

uint32_t gLogRepeats = 0;
char gLastLogLine[112] = "-";
char gLastErrLine[112] = "";
void pLog(int level, const char *line) {
    static uint32_t recent[16];
    static uint64_t first = 0;
    uint32_t h = 2166136261U;
    for (const char *c = line; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 16777619U;
    h ^= static_cast<uint32_t>(level);
    for (uint32_t r : recent) if (r == h) { ++gLogRepeats; return; }
    memmove(&recent[1], &recent[0], sizeof recent - sizeof recent[0]);
    recent[0] = h;
    const uint64_t now = pNow();
    if (!first) first = now;
    const uint32_t i = __atomic_fetch_add(const_cast<uint32_t *>(&native_wifi_text_n), 1U, __ATOMIC_RELAXED) % 512U;
    snprintf(native_wifi_text[i], sizeof native_wifi_text[i], "%u %d %.100s", static_cast<uint32_t>(now - first), level, line);
    if (level <= 6) {
        const uint32_t j = __atomic_fetch_add(const_cast<uint32_t *>(&native_wifi_note_n), 1U, __ATOMIC_RELAXED) % 128U;
        memcpy(native_wifi_note[j], native_wifi_text[i], sizeof native_wifi_note[j]);
        strlcpy(gLastLogLine, line, sizeof gLastLogLine);
        if (level <= 4) strlcpy(gLastErrLine, line, sizeof gLastErrLine);
        printf("[GAOKUN-WIFI] %s\n", native_wifi_text[i]);
    }
}

void pHalt() { for (;;) IOSleep(1000); }

void *hAlloc(size_t n) {
    uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16U));
    if (!p) return nullptr;
    *reinterpret_cast<size_t *>(p) = n + 16U;
    return p + 16U;
}

void hFree(void *q) {
    if (!q) return;
    uint8_t *p = static_cast<uint8_t *>(q) - 16U;
    IOFreeData(p, *reinterpret_cast<size_t *>(p));
}

void *pDmaAlloc(size_t n, uint64_t *bus) { return arenaAlloc(n, bus); }
void pDmaFree(size_t, void *p, uint64_t) { arenaFree(p); }

void pDmaSync(uint64_t bus, size_t n, int) {
    if (!n || bus < gArena.physBase || bus + n > gArena.physBase + gArena.bytes) return;
    if (gArena.needCacheMaint && !(nw_wifi_gaokun_quirks & 256)) {
        const uint64_t off = (bus - gArena.physBase) & ~63ULL;
        civacRange(gArena.va + off, uint32_t(((bus - gArena.physBase) + n - off + 63ULL) & ~63ULL));
    } else {
        barrier();
    }
}

uint64_t pDmaMap(void *p, size_t n, int dir) {
    if (static_cast<uint8_t *>(p) < gArena.va || static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) return 0;
    const uint64_t bus = gArena.physBase + uint64_t(static_cast<uint8_t *>(p) - gArena.va);
    pDmaSync(bus, n, dir);
    return bus;
}

// ---- Firmware loader via GaokunWifiVfs.c ---------------------------------------------------------------------------------------
struct FwCache { char name[32]; uint8_t *data; size_t size; bool tried; } gFw[10];
volatile uint32_t gFwMask = 0;

void *vfsAllocWrap(size_t sz) { return IOMallocData(sz); }
void vfsFreeWrap(void *p, size_t sz) { IOFreeData(p, sz); }

bool boardMac(uint8_t m[6]) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t seed = 0;
    if (id && id->getLength() >= sizeof seed) memcpy(&seed, id->getBytesNoCopy(), sizeof seed);
    OSSafeReleaseNULL(chosen);
    if (!seed) return false;
    uint64_t h = 0xcbf29ce484222325ULL;
    for (unsigned i = 0; i < 8; ++i) h = (h ^ ((seed >> (8 * i)) & 0xff)) * 0x100000001b3ULL;
    for (unsigned i = 0; i < 6; ++i) m[i] = uint8_t(h >> (8 * i));
    m[0] = uint8_t((m[0] & 0xfe) | 0x02);
    return true;
}

int macFile(const uint8_t **data, size_t *size) {
    static char text[40];
    static size_t len = 0;
    if (!len) {
        uint8_t m[6];
        if (!boardMac(m)) return -1;
        len = size_t(snprintf(text, sizeof text, "address=%02x%02x%02x%02x%02x%02x\n", m[0], m[1], m[2], m[3], m[4], m[5]));
    }
    *data = reinterpret_cast<const uint8_t *>(text);
    *size = len;
    return 0;
}

void publishMac() {
    uint8_t m[6];
    if (!boardMac(m)) return;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-wifi0")) chosen->setProperty("mac-address-wifi0", m, sizeof m);
        chosen->release();
    }
    if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
        if (!wlan->getProperty("local-mac-address")) wlan->setProperty("local-mac-address", m, sizeof m);
        wlan->release();
    }
}

void markFwBit(const char *base) {
    if (!strcmp(base, "amss.bin")) gFwMask |= 1U;
    else if (!strcmp(base, "m3.bin")) gFwMask |= 2U;
    else if (!strcmp(base, "board-2.bin")) gFwMask |= 4U;
    else if (!strcmp(base, "regdb.bin")) gFwMask |= 8U;
}

int pFwGet(const char *path, const uint8_t **data, size_t *size) {
    const char *base = path;
    for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
    if (!strcmp(base, "wlan_mac.bin")) return macFile(data, size);

    FwCache *slot = nullptr;
    for (auto &f : gFw) if (f.tried && !strncmp(f.name, base, sizeof f.name)) { slot = &f; break; }
    if (!slot) for (auto &f : gFw) if (!f.tried) { slot = &f; strlcpy(f.name, base, sizeof f.name); f.tried = true; break; }
    if (!slot) return -1;
    if (!slot->data) {
        char full[128];
        snprintf(full, sizeof full, "%s%s", kFirmwareRoot, base);
        const int e = gaokun_wifi_vfs_read(full, vfsAllocWrap, vfsFreeWrap, &slot->data, &slot->size);
        if (e) {
            gaokun_wifi_logf(6, "wifi: firmware %s error %d", base, e);
            slot->tried = false;
            return -1;
        }
        markFwBit(base);
        gaokun_wifi_logf(6, "wifi: loaded %s (%zu bytes)", base, slot->size);
    }
    *data = slot->data;
    *size = slot->size;
    return 0;
}

// ---- PCI Config, BAR0 & pre-BHI cache maintenance ----------------------------------------------------------------------------
Window gCfgW, gBarW, gDbiW;
volatile uint32_t *gCfg, *gBarVa;
uint32_t gPcieCap = 0, gMsiCap = 0;

bool findCaps() {
    uint8_t cap = uint8_t(gCfg[0x34 / 4] & 0xff);
    for (unsigned guard = 0; cap >= 0x40 && guard < 48; ++guard) {
        const uint32_t w = gCfg[cap / 4];
        if (uint8_t(w) == 0x10) gPcieCap = cap;
        if (uint8_t(w) == 0x05) gMsiCap = cap;
        cap = uint8_t(w >> 8);
    }
    return gPcieCap && gMsiCap;
}

int pCfgRead(int off, int size, uint32_t *v) {
    uint32_t o = uint32_t(off);
    if (o & 0x80000000U) o = gPcieCap + (o & 0x7fffffffU);
    if (o >= 0x1000U) return -1;
    const uint32_t w = gCfg[(o & ~3U) / 4U];
    *v = size == 4 ? w : size == 2 ? (w >> ((o & 2U) * 8U)) & 0xffffU : (w >> ((o & 3U) * 8U)) & 0xffU;
    return 0;
}

int pCfgWrite(int off, int size, uint32_t v) {
    uint32_t o = uint32_t(off);
    if (o & 0x80000000U) o = gPcieCap + (o & 0x7fffffffU);
    nw_wifi_wr_note(0x80000000U | uint32_t(size & 15) << 24 | o, v);
    if ((nw_wifi_gaokun_quirks & 4) && gPcieCap && (o & ~3U) == gPcieCap + 8U) return 0;
    if ((nw_wifi_gaokun_quirks & 32) && gMsiCap && o >= gMsiCap && o < gMsiCap + 0x18U) return 0;
    if ((nw_wifi_gaokun_quirks & 8) && gMsiCap && (o & ~3U) == gMsiCap) {
        if (size == 4 && ((v >> 20) & 7U) > 2U) v = (v & ~(7U << 20)) | (2U << 20);
        if (size == 2 && (o & 2U) && ((v >> 4) & 7U) > 2U) v = (v & ~(7U << 4)) | (2U << 4);
    }
    if (o >= 0x1000U) return -1;
    if (size == 4) { gCfg[o / 4U] = v; barrier(); return 0; }
    const unsigned shift = (size == 2 ? (o & 2U) : (o & 3U)) * 8U;
    const uint32_t mask = (size == 2 ? 0xffffU : 0xffU) << shift;
    gCfg[(o & ~3U) / 4U] = (gCfg[(o & ~3U) / 4U] & ~mask) | ((v << shift) & mask);
    barrier();
    return 0;
}

void preWrite(uint32_t off, uint32_t v) {
    volatile uint32_t *m = gBarVa;
    if (!m) return;
    (void)v;
    const uint32_t bhi = m[0x28 / 4], bhie = m[0x2c / 4];
    if (bhi < 0x1000U && off == bhi + 0x08U) {
        cleanBlocks(~0U);
        return;
    }
    if (bhi < 0x1000U && off >= bhi && off < bhi + 0x40U) return;
    if (bhie < 0x1000U && off == bhie + 0x3cU) {
        cleanBlocks(~0U);
        return;
    }
    if (bhie < 0x1000U && off >= bhie && off < bhie + 0x80U) return;
    cleanBlocks(0x10000U);
}

int pMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data) {
    *lo = uint32_t(sinkIova());
    *hi = uint32_t(sinkIova() >> 32);
    *data = 0;
    return 0;
}

// ---- DesignWare iMSI receiver on SPI 141 ---------------------------------------------------------------------------------------
void msiIrq(void *) {
    const uint32_t status = gDbiW.va[kMsiStatus0 / 4U];
    if (status) gDbiW.va[kMsiStatus0 / 4U] = status;
    gMsiCount = gMsiCount + 1U;
    gMsiBits = gMsiBits | status;
    static uint32_t empty = 0;
    if (!status && ++empty > 100000U && gMsiAttached) {
        gDbiW.va[kMsiEnable0 / 4U] = 0;
        gMsiAttached = false;
    }
    __atomic_fetch_or(&gMsiPending, status, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWake, 1U, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gMsiWake));
}

int msiAttach() {
    if (!&armcpu_spi_attach) return -11;
    if (!gDbiW.va && !mapWindow(gDbiW, kDbi, 0x1000U)) return -12;
    gDbiW.va[kMsiAddrLo / 4U] = uint32_t(sinkIova());
    gDbiW.va[kMsiAddrHi / 4U] = uint32_t(sinkIova() >> 32);
    gDbiW.va[kMsiMask0 / 4U] = 0U;
    gDbiW.va[kMsiEnable0 / 4U] = 0xffffffffU;
    barrier();
    cp(0x116);
    const int rc = armcpu_spi_attach(32U + kMsiSpi, false, msiIrq, nullptr, nullptr, nullptr);
    gMsiAttached = (rc == 0);
    return rc;
}

void msiWait(unsigned ms) {
    if (__atomic_exchange_n(&gMsiWake, 0U, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout(event_t(&gMsiWake), THREAD_UNINT, ms, NSEC_PER_MSEC);
    if (__atomic_exchange_n(&gMsiWake, 0U, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(&gMsiWake, 0U, __ATOMIC_RELEASE);
}

// ---- Kernel control endpoint org.unixnu.wifi.control ---------------------------------------------------------------------------
struct ControlClient { uint64_t session; uint32_t unit; };
kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
ControlClient *gControlClient = nullptr;

errno_t controlError(int status) {
    switch (status) {
        case NW_CONTROL_OK: return 0;
        case NW_CONTROL_INVALID: return EINVAL;
        case NW_CONTROL_BUSY: return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY: return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT: return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY: return ENOBUFS;
        case NW_CONTROL_NOT_FOUND: return ENOENT;
        case NW_CONTROL_STALE: return ESTALE;
        default: return EIO;
    }
}

errno_t controlConnect(kern_ctl_ref, sockaddr_ctl *address, void **information) {
    auto *owner = static_cast<ControlClient *>(IOMalloc(sizeof(ControlClient)));
    if (!owner) return ENOMEM;
    const int status = nw_wifi_control_attach(&owner->session);
    if (status) { IOFree(owner, sizeof(*owner)); return controlError(status); }
    owner->unit = address->sc_unit;
    IOLockLock(gControlLock);
    gControlClient = owner;
    IOLockUnlock(gControlLock);
    *information = owner;
    return 0;
}

errno_t controlDisconnect(kern_ctl_ref, uint32_t, void *information) {
    if (!information) return 0;
    auto *owner = static_cast<ControlClient *>(information);
    nw_wifi_control_detach(owner->session);
    IOLockLock(gControlLock);
    if (gControlClient == owner) gControlClient = nullptr;
    IOLockUnlock(gControlLock);
    IOFree(owner, sizeof(*owner));
    return 0;
}

int controlReadMbuf(void *source, void *destination, size_t length) {
    return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, destination);
}

errno_t controlReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int) {
    auto *owner = static_cast<ControlClient *>(information);
    const int status = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(packet), controlReadMbuf, packet);
    mbuf_freem(packet);
    return controlError(status);
}

void controlReceived(kern_ctl_ref, uint32_t, void *information, int) {
    nw_wifi_control_writable(static_cast<ControlClient *>(information)->session);
}

errno_t controlGetOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length) {
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) { *length = sizeof(uint64_t); return EMSGSIZE; }
    const uint64_t session = static_cast<ControlClient *>(information)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int controlSend(void *, uint64_t session, const void *bytes, size_t length) {
    IOLockLock(gControlLock);
    const bool active = gControlClient && gControlClient->session == session;
    const uint32_t unit = active ? gControlClient->unit : 0;
    IOLockUnlock(gControlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t result = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
    if (!result) return NW_CONTROL_SEND_OK;
    if (result == ENOBUFS || result == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}

void controlWake(void *);
int controlStart() {
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    kern_ctl_reg registration{};
    snprintf(registration.ctl_name, sizeof(registration.ctl_name), "%s", NW_CONTROL_NAME);
    registration.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    registration.ctl_sendsize = 256 * 1024;
    registration.ctl_recvsize = 512 * 1024;
    registration.ctl_connect = controlConnect;
    registration.ctl_disconnect = controlDisconnect;
    registration.ctl_send = controlReceive;
    registration.ctl_getopt = controlGetOption;
    registration.ctl_rcvd = controlReceived;
    const errno_t result = ctl_register(&registration, &gControlRef);
    if (result) return result;
    static const struct nw_control_transport transport = {nullptr, controlSend, controlWake};
    const int status = nw_wifi_control_transport_set(&transport);
    if (status) { ctl_deregister(gControlRef); gControlRef = nullptr; return controlError(status); }
    return 0;
}

void netStart() {
    struct nw_wifi_status status;
    nw_wifi_status_get(&status);
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { gaokun_wifi_logf(3, "wifi: network classes: no module handle"); return; }
    native_wifi_net_static_init();
    const OSReturn r = OSMetaClass::postModLoad(handle);
    if (r) { gaokun_wifi_logf(3, "wifi: network classes not registered: %d", int(r)); return; }
    gaokun_wifi_net_start(status.mac);
    gaokun_wifi_stack[0] = 7U;
}

} // namespace

extern "C" {

void gaokun_wifi_logf(int level, const char *fmt, ...) {
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    pLog(level, line);
}

void native_wifi_logf(int level, const char *fmt, ...) {
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    pLog(level, line);
}

void gaokun_wifi_wake(void) {
    __atomic_store_n(&gMsiWake, 1U, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gMsiWake));
}

int gaokun_wifi_file(const char *name, const uint8_t **data, size_t *size) {
    return pFwGet(name, data, size);
}

void gaokun_wifi_stack_run(uint64_t barPa, uint32_t barBytes) {
    volatile uint32_t *st = gaokun_wifi_stack;
    publishMac();

    // Default quirks = 30 (2|4|8|16):
    //  2: skip MHI pre_load hook (WCN7850 workaround)
    //  4: keep MRRS as Stage 1 left it
    //  8: limit MSI vectors to <= 4
    // 16: no RDDM vector before BHI
    unsigned quirks = 30U;
    PE_parse_boot_argn("gaokun-wifi-quirks", &quirks, sizeof quirks);
    nw_wifi_gaokun_quirks = int(quirks);

    unsigned dbg = 0x60U; // ATH11K_DBG_QMI | ATH11K_DBG_BOOT
    PE_parse_boot_argn("gaokun-wifi-dbg", &dbg, sizeof dbg);
    nw_wifi_gaokun_dbg = dbg;

    unsigned mib = 96U;
    PE_parse_boot_argn("gaokun-wifi-dma-mib", &mib, sizeof mib);
    if (mib < 16U || mib > 256U) mib = 96U;

    PE_parse_boot_argn("gaokun-wifi-step-ms", &gStepMs, sizeof gStepMs);
    if (gStepMs > 5000U) gStepMs = 5000U;

    cp(0x111);
    if (!arenaInit(size_t(mib) << 20)) {
        st[0] = uint32_t(-2);
        return;
    }
    st[2] = gArena.mode;
    st[3] = static_cast<uint32_t>(gArena.physBase >> 12); // physBase >> 12 for HUD

    cp(0x1120);
    if (!gDbiW.va && !mapWindow(gDbiW, kDbi, 0x1000U)) { st[0] = uint32_t(-0x12); return; }
    st[12] = gDbiW.va[0x80U / 4U];
    st[13] = gDbiW.va[0x728U / 4U];
    if ((st[13] & 0x3fU) != 0x11U || !(st[12] & (1U << 29))) { st[0] = uint32_t(-0x13); return; }
    if (barBytes < 0x100000U || barBytes > 0x400000U) { st[0] = uint32_t(-0x14); return; }

    cp(0x1121);
    if (!mapWindow(gCfgW, kConfig, 0x1000U)) { st[0] = uint32_t(-3); return; }
    gCfg = gCfgW.va;
    cp(0x1122);
    st[14] = gCfg[0];

    cp(0x1123);
    if (!mapWindow(gBarW, barPa, barBytes)) { st[0] = uint32_t(-4); return; }
    gBarVa = gBarW.va;
    cp(0x1124);
    if ((gCfg[0] & 0xffffU) != 0x17cbU || !findCaps()) { st[0] = uint32_t(-5); return; }

    // Wait up to 30 s for /private/var/ngpu/wifi-fw/amss.bin from launchd's addon extract
    cp(0x113);
    const uint8_t *image = nullptr;
    size_t imageBytes = 0;
    unsigned waited = 0;
    for (; waited < 150U && pFwGet("amss.bin", &image, &imageBytes); ++waited) {
        st[14] = waited;
        IOSleep(200);
    }
    if (!image) {
        gaokun_wifi_logf(3, "wifi: firmware missing at %s", kFirmwareRoot);
        st[0] = uint32_t(-6);
        return;
    }

    cp(0x114);
    static const struct lx_platform plat = {
        pNow, pSleep, pPoll, pLog, pHalt, hAlloc, hFree,
        pDmaAlloc, pDmaFree, pDmaMap, pDmaSync, pFwGet,
        pNowNs, pBootNs, pBusyDelayUs, _disable_preemption, _enable_preemption
    };
    nw_wifi_set_platform(&plat);
    static struct nw_board board;
    board.bar = const_cast<uint32_t *>(gBarW.va);
    board.bar_len = size_t(barBytes);
    board.device_id = uint16_t(gCfg[0] >> 16);
    board.msi_cap = uint16_t(gMsiCap);
    board.irq_base = 1000;
    board.cfg_read = pCfgRead;
    board.cfg_write = pCfgWrite;
    board.msi_target = pMsiTarget;
    board.map_phys = nullptr;

    const int control = controlStart();
    if (control) gaokun_wifi_logf(3, "wifi: control endpoint reg failed: %d", control);

    // MSI enabled by default on SC8280XP pcie4 (SPI 141); gaokun-wifi-msi=0 disables
    unsigned msiLine = 1U;
    PE_parse_boot_argn("gaokun-wifi-msi", &msiLine, sizeof msiLine);
    cp(0x115);
    st[9] = uint32_t(msiLine ? msiAttach() : -1);
    nw_wifi_irq_mode(gMsiAttached ? 1 : 0);
    gaokun_wifi_logf(6, "wifi: arena mode=%u pa=0x%llx msi=%d (spi %u)",
                     gArena.mode, static_cast<unsigned long long>(gArena.physBase), int(st[9]), kMsiSpi);

    cp(0x117);
    nw_wifi_pre_bhi = preWrite;
    const int r = nw_wifi_start(&plat, &board);
    nw_wifi_pre_bhi = nullptr;
    st[11] = uint32_t(nw_wifi_stats.last_err);
    if (r) {
        if (gMsiCap) { gCfg[gMsiCap / 4U] &= ~(1U << 16); barrier(); }
        gCfg[0x04U / 4U] = (gCfg[0x04U / 4U] & 0xffffU) & ~0x4U;
        barrier();
        st[1] = nw_wifi_stats.stage | (nw_wifi_stats.scans << 8) | (nw_wifi_stats.bss_seen << 16);
        st[0] = 0x80000000U | uint32_t(-r & 0xffff);
        return;
    }

    st[0] = gMsiAttached ? 6U : 5U;
    __atomic_store_n(&gMainlineReady, true, __ATOMIC_RELEASE);
    bool netDone = false;
    uint64_t nextReport = 0, rounds = 0;
    for (;;) {
        const int busy = nw_wifi_step();
        ++rounds;
        if (!netDone && nw_wifi_stats.stage >= 4) {
            netDone = true;
            netStart();
        }
        if (!busy) {
            if (gMsiAttached) {
                const unsigned wait = nw_wifi_wait_ms(1000U);
                if (wait) msiWait(wait);
            } else {
                IOSleep(1);
            }
        } else if ((rounds & 63ULL) == 0ULL) {
            thread_yield_to_preemption();
        }
        if ((rounds & 63ULL) == 0ULL) {
            st[1] = nw_wifi_stats.stage | (nw_wifi_stats.scans << 8) | (nw_wifi_stats.bss_seen << 16);
            st[4] = uint32_t(gArena.used >> 10);
            st[5] = uint32_t(gArena.peak >> 10);
            st[6] = gArena.failures;
            st[7] = gMsiCount;
            st[8] = gMsiBits;
            st[10] = nw_wifi_stats.frames;
            st[11] = uint32_t(nw_wifi_stats.last_err);
            st[15] = uint32_t(rounds >> 10);
        }
        const uint64_t now = pNow();
        if (now >= nextReport) {
            nextReport = now + 30000ULL;
            gaokun_wifi_logf(6, "wifi: msi=%u bss=%d dma=%zuK/%zuK fail=%u fw=%x",
                             gMsiCount, nw_wifi_bss_count(), gArena.used >> 10, gArena.bytes >> 10, gArena.failures, gFwMask);
        }
    }
}

void gaokun_wifi_get_hud_stack(uint32_t *cpStep, uint32_t *athStage, int *lastErr,
                               uint32_t *arenaMode, uint64_t *arenaPa,
                               uint32_t *msiCnt, uint32_t *fwMask,
                               uint32_t *staState, int32_t *rssi, uint32_t *freq,
                               int *bssCnt, uint64_t *ctrlConn,
                               uint32_t *ctrlRx, uint32_t *ctrlTx,
                               char *lastNote, size_t lastNoteCap) {
    struct nw_wifi_status wst{};
    struct nw_control_stats cst{};
    int bss = 0;
    if (__atomic_load_n(&gMainlineReady, __ATOMIC_ACQUIRE)) {
        nw_wifi_status_get(&wst);
        nw_wifi_control_stats_get(&cst);
        bss = nw_wifi_bss_count();
    }
    if (cpStep)    *cpStep    = gaokun_wifi_stack[0];
    if (athStage)  *athStage  = nw_wifi_stats.stage;
    if (lastErr)   *lastErr   = nw_wifi_stats.last_err;
    if (arenaMode) *arenaMode = gArena.mode;
    if (arenaPa)   *arenaPa   = gArena.physBase;
    if (msiCnt)    *msiCnt    = gMsiCount;
    if (fwMask)    *fwMask    = gFwMask;
    if (staState)  *staState  = wst.state;
    if (rssi)      *rssi      = wst.signal_dbm;
    if (freq)      *freq      = wst.freq_mhz;
    if (bssCnt)    *bssCnt    = bss;
    if (ctrlConn)  *ctrlConn  = cst.connections;
    if (ctrlRx)    *ctrlRx    = cst.rx_items;
    if (ctrlTx)    *ctrlTx    = cst.tx_items;
    if (lastNote && lastNoteCap) {
        if (nw_wifi_stats.stage < 4U && gLastErrLine[0] != '\0') {
            snprintf(lastNote, lastNoteCap, "d=%u/%uM f=%u %s",
                     unsigned(gArena.used >> 20), unsigned(gArena.bytes >> 20),
                     gArena.failures, gLastErrLine);
        } else {
            strlcpy(lastNote, gLastLogLine, lastNoteCap);
        }
    }
}

} // extern "C"

namespace { void controlWake(void *) { gaokun_wifi_wake(); } }
