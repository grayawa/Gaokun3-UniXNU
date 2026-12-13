// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "GaokunNvme.h"
#include "GaokunNvmeDiagnostics.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/task.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <mach/kmod.h>
#include "GaokunNvmeBlock.h"
#include "GaokunNvmeMedia.h"
extern "C" unsigned gaokun_root_source(void);
extern "C" bool gaokun_verify_root_header(const void *);
extern "C" bool gaokun_root_trial_hud(char *, size_t);
#include <IOKit/IOBSD.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSIterator.h>

OSDefineMetaClassAndStructors(GaokunNvmeBlock, IOBlockStorageDevice)
extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void gaokun_nvme_init_class() __asm__("__GLOBAL__sub_I_GaokunNvme.cpp");

namespace {
// Never return memory to XNU while the endpoint may still reference it.
IOBufferMemoryDescriptor *pinned;
struct Bus {
    IOMemoryMap *window;
    ~Bus() { if (window) window->release(); }
    bool map(uint32_t address, uint32_t length) {
        if (window) window->release();
        IODeviceMemory *mem = IODeviceMemory::withRange(address, length);
        window = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (mem) mem->release();
        return window && window->getVirtualAddress();
    }
    uint32_t read(unsigned offset) const {
        return reinterpret_cast<volatile const uint32_t *>(window->getVirtualAddress())[offset / 4];
    }
    void write(unsigned offset, uint32_t value) {
        reinterpret_cast<volatile uint32_t *>(window->getVirtualAddress())[offset / 4] = value;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    bool enabled(bool want) const {
        for (unsigned i = 0; i < 100; ++i) {
            if (bool(read(0x1004) & GaokunNvme::kOn) == want) return true;
            IODelay(10);
        }
        return false;
    }
    void spin() const { IODelay(2); }
    void pause() const { IOSleep(1); }
    void sync(uint32_t *p, unsigned bytes) const {
        for (uintptr_t va = reinterpret_cast<uintptr_t>(p); bytes; bytes -= 64, va += 64)
            __asm__ volatile("dc civac, %0" :: "r"(va) : "memory");
        __asm__ volatile("dsb sy" ::: "memory");
    }
    const char *runIdentify(GaokunNvme::Report &r) {
        Bus parf = {};
        GaokunNvme::readRouting(parf, r);
        if (r.sidCfg != 1 || r.sidOffset) return "routing";
        const unsigned count = GaokunNvme::pageCount(r);
        auto *buf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, IOOptionBits(kIODirectionInOut), count * 4096, 0xfffff000ULL);
        if (!buf) buf = IOBufferMemoryDescriptor::withOptions(
            IOOptionBits(kIODirectionInOut), count * 4096, 4096);
        if (!buf) return "dma-alloc";
        if (buf->prepare() != kIOReturnSuccess) {
            buf->release();
            return "dma-pin";
        }
        auto *pages = static_cast<uint32_t *>(buf->getBytesNoCopy());
        for (unsigned i = 0; i < count; ++i) {
            IOByteCount length = 0;
            const uint64_t pa = buf->getPhysicalSegment(i * 4096, &length, kIOMemoryMapperNone);
            r.dma[i] = length >= 4096 ? pa : 0;
        }
        if (!pages || (reinterpret_cast<uintptr_t>(pages) & 4095U) || !GaokunNvme::validDma(r)) {
            buf->complete();
            buf->release();
            return "dma-range";
        }
        pinned = buf;
        return GaokunNvme::identify(*this, r, pages);
    }
};

GaokunNvme::Report report;
constexpr char pending[] = "pending";
const char *status;
constexpr char registered[] = "registered";
uint32_t requests;
uint64_t servedBytes;
Bus *activeBus;
GaokunNvme::Benchmark bench;
bool diagnostics, nativeDisk, beforeRoot;
GaokunNvmeBlock *dataDevice;
bool storeOpen;
uint64_t dataReads, dataWrites, dataFlushes, dataErrors;
uint64_t registryId;

uint64_t nowNs() {
    uint64_t ticks, ns;
    clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks, &ns);
    return ns;
}

// Accessed only by the HUD thread, after publication. Slot 0 is the whole disk.
GaokunMediaNode nodes[GaokunNvme::kMaxParts + 1];
unsigned mediaCount, nodeCount, mountCount;
uint64_t lastScan;
void scanMedia(unsigned count) {
    const uint64_t now = nowNs();
    if (lastScan && now - lastScan < 5000000000ULL) return;
    lastScan = now;
    memset(nodes, 0, sizeof(nodes));
    mediaCount = nodeCount = mountCount = 0;
    OSDictionary *match = IOService::serviceMatching("IOMedia");
    OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
    OSSafeReleaseNULL(match);
    if (!it) return;
    while (OSObject *obj = it->getNextObject()) {
        IOService *svc = OSDynamicCast(IOService, obj);
        if (!svc || svc->isInactive()) continue;
        bool ours = false;
        IOService *parent = svc;
        for (unsigned depth = 0; parent && depth < 32; ++depth, parent = parent->getProvider()) {
            if (parent->getRegistryEntryID() == registryId) { ours = true; break; }
        }
        if (!ours) continue;
        ++mediaCount;
        OSObject *base = svc->copyProperty("Base");
        OSObject *size = svc->copyProperty("Size");
        OSObject *name = svc->copyProperty(kIOBSDNameKey);
        auto *b = OSDynamicCast(OSNumber, base);
        auto *s = OSDynamicCast(OSNumber, size);
        auto *n = OSDynamicCast(OSString, name);
        if (s && n && n->getLength() < sizeof(nodes[0].name)) {
            for (unsigned i = 0; i <= count; ++i) {
                const uint64_t start = i ? report.parts[i - 1].start : 0;
                const uint64_t blocks = i ? report.parts[i - 1].blocks :
                    (report.volume ? report.parts[report.volume - 1].blocks : report.blocks);
                if ((b ? b->unsigned64BitValue() == start * report.sector : !i) &&
                    s->unsigned64BitValue() == blocks * report.sector) {
                    strlcpy(nodes[i].name, n->getCStringNoCopy(), sizeof(nodes[i].name));
                    break;
                }
            }
        }
        OSSafeReleaseNULL(base);
        OSSafeReleaseNULL(size);
        OSSafeReleaseNULL(name);
    }
    it->release();
    gaokun_nvme_check_nodes(nodes, count + 1);
    for (unsigned i = 0; i <= count; ++i) {
        if (nodes[i].node) ++nodeCount;
        if (nodes[i].mounted[0]) ++mountCount;
    }
}

// Stay inside the probe while serving requests. This keeps the BAR, outbound
// window and queue phase live. On an error the probe unwinds and disables DMA.
const char *diagnose(GaokunNvme::Report &r, uint32_t *pages) {
    return GaokunNvme::probeGpt(*activeBus, r, pages);
}

const char *publish(GaokunNvme::Report &r, uint32_t *pages) {
    GaokunNvme::Queue<Bus> queue{*activeBus, r, pages};
    if (r.isolated) {
        if (!r.volume || r.volume > GaokunNvme::kMaxParts) return "root-missing";
        if (auto error = queue.read(r.parts[r.volume - 1].start, 8)) return error;
        if (!gaokun_verify_root_header(pages + 2048)) return "root-digest";
    }
    if (r.persistent) {
        const auto first = r.parts[r.volume - 1].start + GaokunNvme::dataOffset(r);
        if (auto error = queue.read(first, 8)) return error;
        if (!GaokunNvme::validDataHeader(r, reinterpret_cast<uint8_t *>(pages + 2048))) return "data-header";
        r.dataFirst = first;
        if (!GaokunNvme::dataWindow(r)) return "data-window";
    }
    if (diagnostics) {
        if (const char *error = GaokunNvme::sampleDisk(queue, bench, nowNs)) return error;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return "meta-load";
    gaokun_nvme_init_class();
    if (OSMetaClass::postModLoad(handle)) return "meta-init";
    auto *device = OSTypeAlloc(GaokunNvmeBlock);
    IOService *provider = IOService::getPlatform();
    if (!device || !provider || !device->init(nullptr) || !device->configure(r) || !device->attach(provider)) {
        if (device) device->release();
        return "attach";
    }
    if (!device->start(provider)) {
        device->detach(provider);
        device->release();
        return "start";
    }
    device->setName("GaokunNVMe");
    registryId = device->getRegistryEntryID();
    if (r.persistent) {
        // Keep the offline object valid for late store callbacks after an I/O error.
        device->retain();
        __atomic_store_n(&dataDevice, device, __ATOMIC_RELEASE);
    }
    beforeRoot = nativeDisk && !gaokun_root_source();
    __atomic_store_n(&status, registered, __ATOMIC_RELEASE);
    device->registerService(kIOServiceAsynchronous);
    const char *failure = device->serve(queue, requests, servedBytes);
    device->terminate();
    device->release();
    return failure;
}

void worker(void *mode, wait_result_t) {
    thread_set_thread_name(current_thread(), "gaokun-nvme");
    Bus bus = {}, dbi = {};
    activeBus = &bus;
    const char *result = GaokunNvme::probe(bus, report, mode ? &dbi : nullptr);
    activeBus = nullptr;
    if (report.admin && !report.identify) GaokunNvme::readRouting(bus, report);
    printf("[GAOKUN-NVME] %s power=%x halted=%x pins=%x link=%x ltssm=%x atu=%x id=%x class=%x bar=%x pa=%x cap=%08x%08x vs=%x cc=%x csts=%x\n",
           result, report.power, report.halted, report.pins, report.link, report.debug,
           report.windows, report.id, report.classCode, report.bar, report.mapped,
           report.capHi, report.capLo, report.version, report.cc, report.csts);
    __atomic_store_n(&status, result, __ATOMIC_RELEASE);
}
}

// Board implementation of the historical RamBlock store ABI.
extern "C" uint8_t native_ram_block_seed_sha256[32];
extern "C" volatile uint32_t native_data_persist_state;
extern "C" unsigned native_ufs_store_mode(void) {
    return __atomic_load_n(&dataDevice, __ATOMIC_ACQUIRE) ? 2 : 0;
}

extern "C" unsigned native_ufs_store_gpt_check(void) {
    return native_ufs_store_mode() && GaokunNvme::dataWindow(report) ? 0 : 1;
}

extern "C" int native_ufs_store_open(uint64_t blocks, uint64_t *first, const char **why) {
    unsigned reset = 0;
    if (why) *why = "NVMe Data unavailable or seed mismatch";
    if (!first || native_ufs_store_gpt_check() || gaokun_root_source() != 2 ||
        blocks != persist::windowBlocks(GaokunNvme::dataPages(report)) ||
        memcmp(native_ram_block_seed_sha256, GaokunNvme::seedDigest(report), 32) ||
        (PE_parse_boot_argn("data-reset", &reset, sizeof(reset)) && reset)) return 0;
    *first = report.dataFirst / GaokunNvme::kPageSectors;
    __atomic_store_n(&storeOpen, true, __ATOMIC_RELEASE);
    return 1;
}

static bool dataIo(GaokunNvme::DataOp op, uint64_t block, uint32_t count, void *buffer) {
    if (!__atomic_load_n(&storeOpen, __ATOMIC_ACQUIRE)) return false;
    auto *device = __atomic_load_n(&dataDevice, __ATOMIC_ACQUIRE);
    uint64_t lba = 0;
    if (op != GaokunNvme::DataOp::Flush &&
        (!buffer || !GaokunNvme::storeLba(report, block, count, lba))) return false;
    if (!device || !device->store(op, lba, count, buffer)) {
        __atomic_add_fetch(&dataErrors, 1ULL, __ATOMIC_RELAXED);
        return false;
    }
    if (op == GaokunNvme::DataOp::Flush) __atomic_add_fetch(&dataFlushes, 1ULL, __ATOMIC_RELAXED);
    else __atomic_add_fetch(op == GaokunNvme::DataOp::Read ? &dataReads : &dataWrites, count, __ATOMIC_RELAXED);
    return true;
}

extern "C" int native_ufs_store_read(uint64_t block, uint32_t count, void *buffer) {
    if (block < GaokunNvme::storeFirst(report))
        return __atomic_load_n(&storeOpen, __ATOMIC_ACQUIRE) && GaokunNvme::storeMetadata(report, block, count, buffer);
    return dataIo(GaokunNvme::DataOp::Read, block, count, buffer);
}

extern "C" int native_ufs_store_write(uint64_t block, uint32_t count, const void *buffer) {
    return dataIo(GaokunNvme::DataOp::Write, block, count, const_cast<void *>(buffer));
}

extern "C" int native_ufs_store_write_cached(uint64_t block, uint32_t count, const void *buffer) {
    return native_ufs_store_write(block, count, buffer);
}

extern "C" int native_ufs_store_sync(void) {
    return dataIo(GaokunNvme::DataOp::Flush, 0, 0, nullptr);
}

extern "C" void gaokun_nvme_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("gaokun-nvme", &mode, sizeof(mode)) || mode < 1 || mode > 14) return;
    const char *expected = nullptr;
    if (!__atomic_compare_exchange_n(&status, &expected, pending, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
    thread_t thread = THREAD_NULL;
    report.identify = mode >= 3;
    report.enableIo = mode >= 4;
    nativeDisk = mode >= 9;
    report.isolated = mode >= 11;
    // Mode 14 probes only the packed seed. No private NVMe store is published.
    report.persistent = mode == 12 || mode == 13;
    report.largeData = mode == 13;
    if (report.enableIo && (!nativeDisk || report.isolated)) report.diagnose = diagnose;
    diagnostics = mode >= 6 && !nativeDisk;
    report.fast = mode >= 7;
    report.inspect = mode == 8;
    if (mode >= 5) report.serve = publish;
    if (kernel_thread_start(worker, mode >= 2 ? &report : nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else __atomic_store_n(&status, "thread", __ATOMIC_RELEASE);
}

extern "C" bool gaokun_nvme_detail(unsigned row, char *line, size_t size) {
    if (!row && __atomic_load_n(&dataDevice, __ATOMIC_ACQUIRE)) {
        snprintf(line, size, "Data: %s st=%u R=%llu W=%llu KiB flush=%llu err=%llu",
                 native_data_persist_state == 2 ? "NVMe" : "check", unsigned(native_data_persist_state),
                 (unsigned long long)__atomic_load_n(&dataReads, __ATOMIC_RELAXED) * 4,
                 (unsigned long long)__atomic_load_n(&dataWrites, __ATOMIC_RELAXED) * 4,
                 (unsigned long long)__atomic_load_n(&dataFlushes, __ATOMIC_RELAXED),
                 (unsigned long long)__atomic_load_n(&dataErrors, __ATOMIC_RELAXED));
        return true;
    }
    if (!row && gaokun_root_trial_hud(line, size)) return true;
    if (__atomic_load_n(&status, __ATOMIC_ACQUIRE) != registered || !diagnostics) return false;
    const unsigned count = report.volume ? 0 : report.partitions < GaokunNvme::kMaxParts ? report.partitions : GaokunNvme::kMaxParts;
    if (row == 0) {
        scanMedia(count);
        const uint64_t rate = bench.elapsedNs ? (bench.bytes * 10000000000ULL / bench.elapsedNs) >> 20 : 0;
        snprintf(line, size, "NVMe: media=%u disk=%s dev=%u mnt=%u | seq P%u %u KiB / %u ms = %u.%u MiB/s (4K QD1)",
                 mediaCount, nodes[0].name[0] ? nodes[0].name : "-", nodeCount, mountCount,
                 bench.partition, unsigned(bench.bytes >> 10), unsigned(bench.elapsedNs / 1000000),
                 unsigned(rate / 10), unsigned(rate % 10));
        return true;
    }
    if (report.fast && row == 1) {
        const auto rate = bench.batchNs ? (bench.batchBytes * 10000000000ULL / bench.batchNs) >> 20 : 0;
        snprintf(line, size, "NVMe: %u KiB / %u ms = %u.%u MiB/s (8K QD4) | %s P%u [%s]",
                 unsigned(bench.batchBytes >> 10), unsigned(bench.batchNs / 1000000),
                 unsigned(rate / 10), unsigned(rate % 10), report.volume ? "FAT32 RO" : "scan only",
                 report.volume ? report.parts[report.volume - 1].index : 0,
                 nodes[0].mounted[0] ? nodes[0].mounted : "-");
        return true;
    }
    if (report.inspect) {
        const unsigned total = report.partitions < GaokunNvme::kMaxParts ? report.partitions : GaokunNvme::kMaxParts;
        unsigned detail = row - 2;
        for (unsigned i = 0; i < total; ++i) {
            const auto &fat = report.fat[i];
            if (!fat.state) continue;
            if (detail) { --detail; continue; }
            const auto attr = report.attributes[i];
            const char *reason = report.volume == i + 1 ? "selected" :
                report.typeId[i] != 0xebd0a0a2 ? "type" : (attr & 1) ? "required" :
                (attr >> 62 & 1) ? "hidden" : (attr >> 63) ? "no-letter" :
                !(report.dataMask & (1U << i)) ? "type" : report.volume && report.volume < i + 1 ? "extra" : "layout";
            snprintf(line, size, "FAT32 P%u %08x/%016llx %s root D=%u F=%u %s %s %uB",
                     report.parts[i].index, report.typeId[i], (unsigned long long)attr, reason,
                     fat.dirs, fat.files, fat.child ? "sub" : "root", fat.state, fat.bytes);
            return true;
        }
        const unsigned first = detail * 4;
        if (first >= total) return false;
        size_t pos = 0;
        for (unsigned i = first; i < total && i < first + 4 && pos < size; ++i) {
            const auto &p = report.parts[i];
            int len = snprintf(line + pos, size - pos, "P%u %s %08x/%llx  ", p.index, p.signature,
                               report.typeId[i], (unsigned long long)report.attributes[i]);
            if (len <= 0) break;
            pos += size_t(len);
        }
        return true;
    }
    const unsigned start = (row - (report.fast ? 2 : 1)) * 4;
    if (start >= count) return false;
    size_t pos = 0;
    for (unsigned i = start; i < count && i < start + 4 && pos < size; ++i) {
        const auto &n = nodes[i + 1];
        const auto &p = report.parts[i];
        const int len = snprintf(line + pos, size - pos, "P%u %s%s %s [%s]  ", p.index,
                                 n.name[0] ? n.name : "-", n.name[0] && !n.node ? "!" : "",
                                 p.signature ? p.signature : "?", n.mounted[0] ? n.mounted : "-");
        if (len <= 0) break;
        pos += size_t(len);
    }
    return true;
}

extern "C" bool gaokun_nvme_hud(char *line, size_t size) {
    const char *state = __atomic_load_n(&status, __ATOMIC_ACQUIRE);
    if (!state) return false;
    if (state == pending) {
        snprintf(line, size, "NVMe: pending");
        return true;
    }
    if (state == registered && nativeDisk) {
        scanMedia(0);
        const unsigned root = gaokun_root_source();
        snprintf(line, size, "NVMe: %s RO %s disk=%s media=%u early=%u root=%s req=%u KiB=%llu",
                 report.isolated ? "P16" : "whole", report.isolated ? "32GiB" : report.model,
                 nodes[0].name[0] ? nodes[0].name : "-", mediaCount, unsigned(beforeRoot),
                 root == 2 ? "NVMe" : root == 1 ? "other" : "pending",
                 __atomic_load_n(&requests, __ATOMIC_RELAXED),
                 (unsigned long long)(__atomic_load_n(&servedBytes, __ATOMIC_RELAXED) >> 10));
        return true;
    }
    if (state == registered) {
        snprintf(line, size, "NVMe: registered RO model=%s parts=%u req=%u KiB=%llu",
                 report.model, report.partitions, __atomic_load_n(&requests, __ATOMIC_RELAXED),
                 (unsigned long long)(__atomic_load_n(&servedBytes, __ATOMIC_RELAXED) >> 10));
        return true;
    }
    if (report.enableIo && report.admin) {
        snprintf(line, size, "NVMe: %s reads=%u last=%llu mbr=%u hdr=%u tbl=%u parts=%u cid=%u cqe=%x sts=%x",
                 state, report.reads, (unsigned long long)report.lastLba, unsigned(report.protective),
                 unsigned(report.headerOk), unsigned(report.arrayOk), report.partitions,
                 report.cid, report.completion, report.finalStatus);
        return true;
    }
    if (report.identify && report.admin) {
        snprintf(line, size, "NVMe: %s model=%s ns=%x/%u MiB=%llu lba=%u cid=%u cqe=%x sts=%x dma=%llx/%llx/%llx",
                 state, report.model, report.nsid, report.namespaces,
                 (unsigned long long)((report.blocks * report.sector) >> 20),
                 report.sector, report.cid, report.completion, report.finalStatus,
                 (unsigned long long)report.dma[0], (unsigned long long)report.dma[1],
                 (unsigned long long)report.dma[2]);
        return true;
    }
    if (report.admin) {
        snprintf(line, size, "NVMe: %s aq=%s aqa=%x sq=%llx cq=%llx pci=%x sid=%x/%x/%x pg=%u db=%u",
                 state, report.admin, report.aqa, (unsigned long long)report.asq,
                 (unsigned long long)report.acq, report.command, report.sidCfg,
                 report.sidOffset, report.sidEntry, 4096U << ((report.cc >> 7) & 15U),
                 4U << (report.capHi & 15U));
        return true;
    }
    if (report.bar) {
        snprintf(line, size, "NVMe: %s tmp=%u pa=%x vs=%x cc=%x sts=%x cap=%08x%08x atu=%x/%x mem=%x-%x>%x bar=%x",
                 state, report.temporary, report.mapped, report.version, report.cc, report.csts,
                 report.capHi, report.capLo, report.windows, report.types,
                 report.firstBase, report.firstLimit, report.firstTarget, report.bar);
        return true;
    }
    snprintf(line, size, "NVMe: %s pwr=%x clk=%x pins=%x link=%x/%x atu=%x id=%08x cls=%x bar=%x pa=%x vs=%x cc=%x sts=%x",
             state, report.power, report.halted, report.pins, report.link, report.debug,
             report.windows, report.id, report.classCode, report.bar, report.mapped,
             report.version, report.cc, report.csts);
    return true;
}
