// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunRamRoot: RAM-backed SHNGROOT block storage & owner-root authenticator for MateBook E Go (gaokun3).
// Reads the immutable SHNGROOT image loaded by DarwinBoot into high physical RAM (/chosen/memory-map/RootImage),
// publishes each window ("OS", "SystemOS") as a read-only Solid-State IOBlockStorageDevice via a cached 1 MiB
// pmap_map sliding window, and implements the VerifiedRoot owner-binding hooks consumed by bsd_init / kern_exec.

#include "GaokunRootTrial.h"
#include "GaokunApfsLog.h"
#include <sys/msgbuf.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <sys/systm.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorage.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/crypto/sha2.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <mach/vm_param.h>
#include <mach/vm_prot.h>
#include <vm/vm_kern.h>
#include <vm/vm_map.h>

extern "C" {
extern vm_offset_t pmap_map(vm_offset_t virt, vm_map_offset_t start, vm_map_offset_t end, vm_prot_t prot, unsigned int flags);
extern void gaokun_usb_probe(void);
extern void gaokun_nvme_probe(void);
static bool matchesRootDigest(const uint8_t *digest) {
  // SHA-256 of bytes 0..4063 of the 21H461 SHNGROOT header, including both window digests.
  static constexpr uint8_t expected[32] = {
    0xdb,0x1c,0x51,0x7a,0x4d,0x5c,0x5a,0x86,0x60,0x8c,0x10,0x91,0x92,0xb3,0x79,0x22,
    0xa0,0x2a,0x3f,0x5e,0x1b,0xc1,0x24,0x5a,0xe4,0xe3,0x74,0xb2,0xed,0x28,0xdd,0xc7
  };
  return memcmp(digest, expected, sizeof(expected)) == 0;
}

bool gaokun_verify_root_header(const void *data) {
  const auto *bytes = static_cast<const uint8_t *>(data);
  SHA256_CTX ctx;
  uint8_t digest[32];
  SHA256_Init(&ctx);
  SHA256_Update(&ctx, bytes, 4064);
  SHA256_Final(digest, &ctx);
  return matchesRootDigest(digest) && !memcmp(digest, bytes + 4064, sizeof(digest));
}

static unsigned rootSource;
static GaokunRootTrial trial;
static unsigned trialDone;
bool gaokun_root_trial_hud(char *line, size_t size) {
  if (!__atomic_load_n(&trialDone, __ATOMIC_ACQUIRE)) return false;
  snprintf(line, size, "NVMe: root test %s %ums base=%llu MiB bytes=%llu rc=%x",
           trial.label(), trial.elapsed, (unsigned long long)(trial.base >> 20),
           (unsigned long long)trial.bytes, trial.result);
  return true;
}
unsigned gaokun_root_source(void) {
  return __atomic_load_n(&rootSource, __ATOMIC_ACQUIRE);
}
}

namespace {

constexpr uint32_t kCopybackWimg = 0x2; // VM_WIMG_COPYBACK (VM_MEM_COHERENT)
constexpr uint64_t kWindowBytes = 1ULL << 20; // 1 MiB cached sliding window

// Pinned iPadOS 17.7.11 (21H461) raw disk image identities (exact IPSW decoded bytes)
constexpr char kExpectedOsUuid[] = "04769D26-2CA0-4825-B443-E2E5F88300F2";
constexpr char kExpectedSystemOsUuid[] = "8846FE78-2910-4297-AF97-D59BB6F8FC16";
constexpr uint8_t kExpectedOsSha256[32] = {
  0xe5,0x63,0x4d,0x04,0xa8,0xac,0x35,0xf0,0x24,0x84,0x5f,0x58,0x33,0x94,0xe0,0xa3,
  0x5d,0xeb,0x26,0xa0,0x4c,0xb0,0xc0,0x02,0x86,0xa8,0x67,0x4e,0x25,0xa9,0xa4,0xf2
};
constexpr uint8_t kExpectedSystemOsSha256[32] = {
  0xb4,0x90,0x8c,0xde,0x41,0xd2,0x3e,0x6b,0xc0,0x5e,0x6a,0xf5,0x1a,0x2c,0x9e,0xeb,
  0x00,0xcf,0x0f,0x86,0x3a,0x6a,0x18,0xb1,0x60,0x0c,0x96,0xa3,0xfd,0x70,0x41,0x4f
};

struct __attribute__((packed)) ShngRootEntry {
  char     name[32];
  uint64_t offset;
  uint64_t size;
  uint32_t block_size;
  uint32_t flags;
  uint8_t  sha256[32];
  uint8_t  reserved[40];
};

struct __attribute__((packed)) ShngRootHeader {
  char          magic[8];
  uint32_t      version;
  uint32_t      count;
  uint64_t      image_bytes;
  ShngRootEntry entries[8];
  uint8_t       pad[4064 - 24 - 8 * sizeof(ShngRootEntry)];
  uint8_t       manifest_sha256[32];
};

static_assert(sizeof(ShngRootEntry) == 128, "SHNGROOT entry size");
static_assert(sizeof(ShngRootHeader) == 4096, "SHNGROOT header size");

constexpr uint32_t kMaxRamSegs = 32;
struct __attribute__((packed)) ShngSegEntry {
  uint64_t phys;
  uint64_t size;
};
struct __attribute__((packed)) ShngSegTable {
  char         magic[8];
  uint32_t     version;
  uint32_t     count;
  uint64_t     total_bytes;
  ShngSegEntry segs[kMaxRamSegs];
};
struct RamSeg {
  uint64_t logicalOff;
  uint64_t phys;
  uint64_t size;
};

// Shared cached physical reader over segmented SHNGROOT ranges (total gRootSpan).
IOLock     *gMapLock = nullptr;
vm_offset_t gMapVa = 0;
uint64_t    gMappedSlot = 0;
bool        gMappedValid = false;
RamSeg      gSegs[kMaxRamSegs] = {};
uint32_t    gSegCount = 0;
uint64_t    gRootSpan = 0;
uint8_t     gHeaderSha256[32] = {};

bool initPhysReader(uint64_t phys, uint64_t size)
{
  if (!phys || !size || (phys & 0xfffULL) != 0) return false;
  gMapLock = IOLockAlloc();
  if (!gMapLock) return false;
  kern_return_t kr = kmem_alloc(kernel_map, &gMapVa, kWindowBytes,
      static_cast<kma_flags_t>(KMA_NOFAIL | KMA_PAGEABLE | KMA_DATA), VM_KERN_MEMORY_IOKIT);
  if (kr != KERN_SUCCESS || !gMapVa) return false;

  ShngSegTable *tbl = static_cast<ShngSegTable *>(IOMalloc(sizeof(ShngSegTable)));
  if (!tbl) return false;

  const uint64_t slot = phys & ~(kWindowBytes - 1);
  const uint64_t inside = phys - slot;
  if (inside + sizeof(ShngSegTable) > kWindowBytes) {
    IOFree(tbl, sizeof(ShngSegTable));
    return false;
  }
  pmap_map(gMapVa, slot, slot + kWindowBytes, VM_PROT_READ, kCopybackWimg);
  gMappedSlot = slot;
  gMappedValid = true;
  memcpy(tbl, reinterpret_cast<const uint8_t *>(gMapVa) + inside, sizeof(ShngSegTable));

  if (memcmp(tbl->magic, "SHNGSEG1", 8) == 0) {
    if (tbl->version != 1 || tbl->count == 0 || tbl->count > kMaxRamSegs || tbl->total_bytes != size) {
      IOLog("GaokunRamRoot: invalid SHNGSEG1 table (ver=%u cnt=%u bytes=0x%llx exp=0x%llx)\n",
            tbl->version, tbl->count, tbl->total_bytes, size);
      IOFree(tbl, sizeof(ShngSegTable));
      return false;
    }
    uint64_t cursor = 0;
    for (uint32_t i = 0; i < tbl->count; ++i) {
      const uint64_t sPhys = tbl->segs[i].phys;
      const uint64_t sSize = tbl->segs[i].size;
      if ((sPhys & (kWindowBytes - 1)) != 0 || sSize == 0 ||
          (sSize & (kWindowBytes - 1)) != 0 || cursor > UINT64_MAX - sSize) {
        IOLog("GaokunRamRoot: invalid SHNGSEG1 seg[%u] phys=0x%llx size=0x%llx\n", i, sPhys, sSize);
        IOFree(tbl, sizeof(ShngSegTable));
        return false;
      }
      gSegs[i] = {cursor, sPhys, sSize};
      IOLog("GaokunRamRoot: seg[%u] off=0x%llx phys=0x%llx size=0x%llx\n", i, cursor, sPhys, sSize);
      cursor += sSize;
    }
    if (cursor < size) {
      IOLog("GaokunRamRoot: SHNGSEG1 span 0x%llx < 0x%llx\n", cursor, size);
      IOFree(tbl, sizeof(ShngSegTable));
      return false;
    }
    gSegCount = tbl->count;
    gRootSpan = cursor;
  } else {
    if ((phys & (kWindowBytes - 1)) != 0) {
      IOFree(tbl, sizeof(ShngSegTable));
      return false;
    }
    gSegCount = 1;
    gSegs[0] = {0, phys, (size + kWindowBytes - 1) & ~(kWindowBytes - 1)};
    gRootSpan = gSegs[0].size;
  }

  IOFree(tbl, sizeof(ShngSegTable));
  return true;
}

bool translateOffset(uint64_t relOffset, uint64_t *outPa, uint64_t *outAvail)
{
  for (uint32_t i = 0; i < gSegCount; ++i) {
    if (relOffset >= gSegs[i].logicalOff && relOffset - gSegs[i].logicalOff < gSegs[i].size) {
      const uint64_t inSeg = relOffset - gSegs[i].logicalOff;
      *outPa = gSegs[i].phys + inSeg;
      *outAvail = gSegs[i].size - inSeg;
      return true;
    }
  }
  return false;
}

bool readPhysBytes(uint64_t relOffset, void *dst, uint64_t len)
{
  if (!gMapLock || !gMapVa || relOffset > gRootSpan || len > gRootSpan - relOffset) return false;
  uint8_t *out = static_cast<uint8_t *>(dst);
  IOLockLock(gMapLock);
  uint64_t done = 0;
  bool ok = true;
  while (done < len) {
    uint64_t pa = 0, availInSeg = 0;
    if (!translateOffset(relOffset + done, &pa, &availInSeg)) {
      ok = false;
      break;
    }
    const uint64_t slot = pa & ~(kWindowBytes - 1);
    const uint64_t inside = pa - slot;
    uint64_t chunk = kWindowBytes - inside;
    if (chunk > availInSeg) chunk = availInSeg;
    if (chunk > len - done) chunk = len - done;
    if (!gMappedValid || gMappedSlot != slot) {
      if (gMappedValid) {
        pmap_remove(kernel_pmap, gMapVa, gMapVa + kWindowBytes);
      }
      pmap_map(gMapVa, slot, slot + kWindowBytes, VM_PROT_READ, kCopybackWimg);
      gMappedSlot = slot;
      gMappedValid = true;
    }
    memcpy(out + done, reinterpret_cast<const uint8_t *>(gMapVa) + inside, static_cast<size_t>(chunk));
    done += chunk;
  }
  IOLockUnlock(gMapLock);
  return ok;
}

bool readPhysToDescriptor(uint64_t relOffset, IOMemoryDescriptor *desc, uint64_t len)
{
  if (!gMapLock || !gMapVa || !desc || relOffset > gRootSpan || len > gRootSpan - relOffset) return false;
  IOLockLock(gMapLock);
  uint64_t done = 0;
  bool ok = true;
  while (done < len) {
    uint64_t pa = 0, availInSeg = 0;
    if (!translateOffset(relOffset + done, &pa, &availInSeg)) {
      ok = false;
      break;
    }
    const uint64_t slot = pa & ~(kWindowBytes - 1);
    const uint64_t inside = pa - slot;
    uint64_t chunk = kWindowBytes - inside;
    if (chunk > availInSeg) chunk = availInSeg;
    if (chunk > len - done) chunk = len - done;
    if (!gMappedValid || gMappedSlot != slot) {
      if (gMappedValid) {
        pmap_remove(kernel_pmap, gMapVa, gMapVa + kWindowBytes);
      }
      pmap_map(gMapVa, slot, slot + kWindowBytes, VM_PROT_READ, kCopybackWimg);
      gMappedSlot = slot;
      gMappedValid = true;
    }
    if (desc->writeBytes(done, reinterpret_cast<const uint8_t *>(gMapVa) + inside, chunk) != chunk) {
      ok = false;
      break;
    }
    done += chunk;
  }
  IOLockUnlock(gMapLock);
  return ok;
}

struct SubReadCtx {
  IOSubMemoryDescriptor *sub;
  IOStorageCompletion    orig;
};

void subReadComplete(void *target, void *, IOReturn status, UInt64 actualByteCount)
{
  SubReadCtx *ctx = static_cast<SubReadCtx *>(target);
  IOSubMemoryDescriptor *sub = ctx->sub;
  IOStorageCompletion orig = ctx->orig;
  IOFree(ctx, sizeof(SubReadCtx));
  OSSafeReleaseNULL(sub);
  if (orig.action) {
    orig.action(orig.target, orig.parameter, status, actualByteCount);
  }
}

} // namespace

extern "C" {
volatile uint32_t gaokun_ram_root_ready = 0;
volatile uint32_t gaokun_ram_root_windows = 0;
volatile uint64_t gaokun_ram_root_reads = 0;
volatile uint64_t gaokun_ram_root_read_bytes = 0;
int native_verified_block_root_authorized(dev_t device);
int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48]);
int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size);
}

class GaokunRamRootVolume : public IOBlockStorageDevice {
  OSDeclareDefaultStructors(GaokunRamRootVolume)
  char       winName[32] = {};
  uint64_t   winOffset = 0;
  uint64_t   winSize = 0;
  uint64_t   capacity = 0;
  uint8_t    winSha256[32] = {};
  IOStorage *diskBacking = nullptr;
  bool       online = false;
public:
  bool configure(const ShngRootEntry &entry, IOStorage *backing = nullptr) {
    memcpy(winName, entry.name, sizeof(winName));
    winName[31] = '\0';
    winOffset = entry.offset;
    winSize = entry.size;
    capacity = entry.size / 512;
    memcpy(winSha256, entry.sha256, 32);
    if (diskBacking != backing) {
      OSSafeReleaseNULL(diskBacking);
      if (backing) {
        backing->retain();
        diskBacking = backing;
      }
    }
    return capacity > 0;
  }

  void free() override {
    if (diskBacking) {
      diskBacking->close(this, 0);
      OSSafeReleaseNULL(diskBacking);
    }
    IOBlockStorageDevice::free();
  }

  bool start(IOService *provider) override {
    if (!IOBlockStorageDevice::start(provider)) return false;
    if (diskBacking && !diskBacking->open(this, 0, kIOStorageAccessReader)) {
      IOLog("GaokunDiskRoot[%s]: failed to open disk IOMedia reader\n", winName);
      return false;
    }
    setName(winName);
    OSDictionary *devChars = OSDictionary::withCapacity(1);
    OSString *medium = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    if (devChars && medium && devChars->setObject(kIOPropertyMediumTypeKey, medium)) {
      setProperty(kIOPropertyDeviceCharacteristicsKey, devChars);
    }
    OSSafeReleaseNULL(medium);
    OSSafeReleaseNULL(devChars);

    OSDictionary *protoChars = OSDictionary::withCapacity(1);
    OSString *loc = OSString::withCString(kIOPropertyInternalKey);
    if (protoChars && loc && protoChars->setObject(kIOPropertyPhysicalInterconnectLocationKey, loc)) {
      setProperty(kIOPropertyProtocolCharacteristicsKey, protoChars);
    }
    OSSafeReleaseNULL(loc);
    OSSafeReleaseNULL(protoChars);

    online = true;
    IOLog("%s[%s]: online offset=0x%llx size=0x%llx (%llu sectors)\n",
          diskBacking ? "GaokunDiskRootVolume" : "GaokunRamRootVolume",
          winName, winOffset, winSize, capacity);
    registerService();
    return true;
  }

  bool authenticatesVolume(const char *uuid, uint8_t *manifestDigest) const {
    if (!online || !uuid) return false;
    bool ok = false;
    if (strcmp(winName, "OS") == 0) {
      ok = (strcmp(uuid, kExpectedOsUuid) == 0) && (memcmp(winSha256, kExpectedOsSha256, 32) == 0);
    } else if (strcmp(winName, "SystemOS") == 0) {
      ok = (strcmp(uuid, kExpectedSystemOsUuid) == 0) && (memcmp(winSha256, kExpectedSystemOsSha256, 32) == 0);
    }
    if (!ok) return false;
    if (manifestDigest) {
      SHA384_CTX ctx;
      SHA384_Init(&ctx);
      SHA384_Update(&ctx, "GaokunRamRoot.v1", 16);
      SHA384_Update(&ctx, gHeaderSha256, 32);
      SHA384_Update(&ctx, winName, strlen(winName));
      SHA384_Update(&ctx, winSha256, 32);
      SHA384_Update(&ctx, uuid, strlen(uuid));
      SHA384_Final(manifestDigest, &ctx);
    }
    return true;
  }

  IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
  IOReturn doFormatMedia(UInt64) override { return kIOReturnNotWritable; }
  UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
  char *getVendorString() override { return const_cast<char *>("Gaokun3"); }
  char *getProductString() override { return winName; }
  char *getRevisionString() override { return const_cast<char *>("1.0"); }
  char *getAdditionalDeviceInfoString() override {
    return const_cast<char *>(diskBacking ? "Disk-backed SHNGROOT" : "RAM-backed SHNGROOT");
  }
  IOReturn reportBlockSize(UInt64 *value) override { *value = 512; return kIOReturnSuccess; }
  IOReturn reportEjectability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportMaxValidBlock(UInt64 *value) override { *value = capacity - 1; return kIOReturnSuccess; }
  IOReturn reportMediaState(bool *present, bool *changed) override {
    *present = online; if (changed) *changed = false; return kIOReturnSuccess;
  }
  IOReturn reportRemovability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportWriteProtection(bool *value) override { *value = true; return kIOReturnSuccess; }
  IOReturn doSynchronizeCache() override { return online ? kIOReturnSuccess : kIOReturnNotReady; }
  IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
  IOReturn getWriteCacheState(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }

  IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                            IOStorageAttributes *attributes, IOStorageCompletion *completion) override {
    if (!buffer || !completion || !completion->action || !count || block >= capacity ||
        count > capacity - block || count > UINT64_MAX / 512 || buffer->getLength() < count * 512) {
      return kIOReturnBadArgument;
    }
    if (buffer->getDirection() != kIODirectionIn) return kIOReturnNotWritable;
    if (!online) return kIOReturnNotReady;

    const uint64_t bytes = count * 512;
    const uint64_t offset = winOffset + block * 512;

    if (diskBacking) {
      __atomic_fetch_add(&gaokun_ram_root_reads, 1, __ATOMIC_RELAXED);
      __atomic_fetch_add(&gaokun_ram_root_read_bytes, bytes, __ATOMIC_RELAXED);
      if (buffer->getLength() == bytes) {
        diskBacking->read(this, offset, buffer, attributes, completion);
        return kIOReturnSuccess;
      }
      IOSubMemoryDescriptor *sub = IOSubMemoryDescriptor::withSubRange(buffer, 0, bytes, kIODirectionIn);
      SubReadCtx *ctx = sub ? static_cast<SubReadCtx *>(IOMalloc(sizeof(SubReadCtx))) : nullptr;
      if (!sub || !ctx) {
        if (ctx) IOFree(ctx, sizeof(SubReadCtx));
        OSSafeReleaseNULL(sub);
        completion->action(completion->target, completion->parameter, kIOReturnNoMemory, 0);
        return kIOReturnSuccess;
      }
      ctx->sub = sub;
      ctx->orig = *completion;
      IOStorageCompletion subComp = {ctx, subReadComplete, nullptr};
      diskBacking->read(this, offset, sub, attributes, &subComp);
      return kIOReturnSuccess;
    }

    const bool ok = readPhysToDescriptor(offset, buffer, bytes);
    if (ok) {
      __atomic_fetch_add(&gaokun_ram_root_reads, 1, __ATOMIC_RELAXED);
      __atomic_fetch_add(&gaokun_ram_root_read_bytes, bytes, __ATOMIC_RELAXED);
    }
    completion->action(completion->target, completion->parameter,
                       ok ? kIOReturnSuccess : kIOReturnIOError, ok ? bytes : 0);
    return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(GaokunRamRootVolume, IOBlockStorageDevice)

class GaokunRamRootHub : public IOService {
  OSDeclareDefaultStructors(GaokunRamRootHub)

  bool publishValidatedShngRoot(const ShngRootHeader *hdr, const uint8_t digest[32], IOStorage *diskBacking) {
    memcpy(gHeaderSha256, digest, 32);
    uint32_t published = 0;
    for (uint32_t i = 0; i < hdr->count; ++i) {
      const ShngRootEntry &e = hdr->entries[i];
      if (e.flags != 1 || e.block_size != 512 || !e.size ||
          e.offset > hdr->image_bytes || e.size > hdr->image_bytes - e.offset) {
        continue;
      }
      GaokunRamRootVolume *vol = OSTypeAlloc(GaokunRamRootVolume);
      if (!vol || !vol->init(nullptr) || !vol->configure(e, diskBacking)) {
        OSSafeReleaseNULL(vol);
        continue;
      }
      if (!vol->attach(this) || !vol->start(this)) {
        vol->detach(this);
        vol->release();
        continue;
      }
      vol->release();
      ++published;
    }
    if (published) __atomic_store_n(&rootSource, requireNvme ? 2U : 1U, __ATOMIC_RELEASE);
    gaokun_ram_root_windows = published;
    gaokun_ram_root_ready = published > 0 ? 1 : 0;
    IOLog("%s: published %u SHNGROOT windows\n",
          diskBacking ? "GaokunDiskRoot" : "GaokunRamRoot", published);
    return published > 0;
  }

  static bool isOurOwnMedia(IOService *svc) {
    unsigned depth = 0;
    for (IORegistryEntry *e = svc; e && depth++ < 32; e = e->getParentEntry(gIOServicePlane)) {
      if (OSDynamicCast(GaokunRamRootVolume, e) || e->metaCast("NativeRamBlock")) {
        return true;
      }
    }
    return false;
  }

  bool requireNvme = false, isolated = false;
  bool testNvme = false;
  uint64_t probeStart = 0;

  static uint64_t uptimeMs() {
    uint64_t ticks, ns;
    clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks, &ns);
    return ns / 1000000;
  }

  static bool isNvmeMedia(IOService *svc) {
    for (unsigned depth = 0; svc && depth < 32; ++depth, svc = svc->getProvider()) {
      if (svc->metaCast("GaokunNvmeBlock")) return true;
    }
    return false;
  }

  static void diskRootWorker(void *arg, wait_result_t) {
    GaokunRamRootHub *hub = static_cast<GaokunRamRootHub *>(arg);
    uint64_t rejectedIds[64] = {};
    uint32_t rejectedCount = 0;

    IOBufferMemoryDescriptor *hdrBuf =
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionIn, sizeof(ShngRootHeader));
    if (!hdrBuf) {
      IOLog("GaokunDiskRoot: failed to alloc header descriptor\n");
      hub->release();
      thread_terminate(current_thread());
      return;
    }

    // Poll on the worker only. Never hold IOService::start while matching storage.
    bool testing = hub->testNvme;
    for (unsigned tick = 0; tick < 250;) {
      if (testing) {
        trial.elapsed = unsigned(uptimeMs() - hub->probeStart);
        if (trial.finished(trial.elapsed)) {
          __atomic_store_n(&trialDone, 1U, __ATOMIC_RELEASE);
          testing = false;
        }
      }
      const bool wantNvme = testing || hub->requireNvme;
      OSDictionary *matching = IOService::serviceMatching("IOMedia");
      OSIterator *it = matching ? IOService::getMatchingServices(matching) : nullptr;
      OSSafeReleaseNULL(matching);

      bool done = false;
      while (it && !done) {
        OSObject *obj = it->getNextObject();
        if (!obj) break;
        IOService *svc = OSDynamicCast(IOService, obj);
        if (!svc || svc->isInactive() || isOurOwnMedia(svc)) continue;

        // Never race a USB root against a clone with identical APFS identities.
        if (wantNvme != isNvmeMedia(svc)) continue;
        uint64_t offset = 0;
        if (wantNvme) {
          if (testing) trial.note(GaokunRootTrial::Partition);
          auto *base = OSDynamicCast(OSNumber, svc->getProperty("Base"));
          auto *sector = OSDynamicCast(OSNumber, svc->getProperty("Preferred Block Size"));
          offset = base ? base->unsigned64BitValue() : 0;
          // The isolated device starts at logical offset zero. Whole-disk
          // profiles only accept a partition at a nonzero offset.
          if (hub->isolated ? offset != 0 : offset == 0) continue;
          if (testing) trial.note(GaokunRootTrial::Sector);
          if (!sector || sector->unsigned32BitValue() != 512) continue;
          if (testing) trial.note(GaokunRootTrial::Size);
        }
        uint64_t eid = svc->getRegistryEntryID();
        bool alreadyRejected = false;
        for (uint32_t r = 0; r < rejectedCount; ++r) {
          if (rejectedIds[r] == eid) {
            alreadyRejected = true;
            break;
          }
        }
        if (alreadyRejected) continue;

        OSNumber *szObj = OSDynamicCast(OSNumber, svc->getProperty("Size"));
        uint64_t mediaSize = szObj ? szObj->unsigned64BitValue() : 0ULL;
        if (mediaSize < (1ULL << 30)) continue;
        if (hub->isolated && mediaSize != (32ULL << 30)) continue;

        if (testing) trial.note(GaokunRootTrial::Open);
        IOStorage *st = static_cast<IOStorage *>(OSMetaClassBase::safeMetaCast(svc, &IOStorage::gMetaClass));
        if (!st) continue;
        if (!st->open(hub, 0, kIOStorageAccessReader)) continue;

        IOReturn pr = hdrBuf->prepare(kIODirectionIn);
        UInt64 actual = 0;
        IOReturn rr = (pr == kIOReturnSuccess)
            ? st->read(hub, 0, hdrBuf, nullptr, &actual)
            : pr;
        if (pr == kIOReturnSuccess) {
          hdrBuf->complete(kIODirectionIn);
        }
        st->close(hub, 0);

        const ShngRootHeader *hdr = static_cast<const ShngRootHeader *>(hdrBuf->getBytesNoCopy());
        bool valid = (rr == kIOReturnSuccess && actual == sizeof(ShngRootHeader) && hdr != nullptr &&
                      memcmp(hdr->magic, "SHNGROOT", 8) == 0 &&
                      (hdr->version == 1 || hdr->version == 2) &&
                      hdr->count > 0 && hdr->count <= 8 &&
                      hdr->image_bytes <= mediaSize);
        uint8_t digest[32] = {};
        if (valid) {
          SHA256_CTX ctx;
          SHA256_Init(&ctx);
          SHA256_Update(&ctx, hdr, 4064);
          SHA256_Final(digest, &ctx);
          if (memcmp(digest, hdr->manifest_sha256, 32) != 0) {
            IOLog("GaokunDiskRoot: SHNGROOT digest mismatch on IOMedia id=0x%llx\n", eid);
            valid = false;
          }
        }
        if (valid && wantNvme) {
          valid = matchesRootDigest(digest);
        }
        if (testing) {
          trial.record(offset, uint32_t(rr), actual, valid);
          // Even an exact clone must not replace the configured root in mode 9.
          break;
        }
        if (!valid) {
          if (rejectedCount < 64) rejectedIds[rejectedCount++] = eid;
          IOLog("GaokunDiskRoot: skipped IOMedia id=0x%llx size=0x%llx rr=0x%x act=%llu\n",
                eid, mediaSize, rr, actual);
          continue;
        }

        IOLog("GaokunDiskRoot: verified SHNGROOT on IOMedia id=0x%llx size=0x%llx cnt=%u\n",
              eid, mediaSize, hdr->count);
        done = hub->publishValidatedShngRoot(hdr, digest, st);
      }

      OSSafeReleaseNULL(it);
      if (done) {
        OSSafeReleaseNULL(hdrBuf);
        hub->release();
        thread_terminate(current_thread());
        return;
      }
      if (testing) {
        if (!trial.finished(unsigned(uptimeMs() - hub->probeStart))) IOSleep(25);
      } else {
        ++tick;
        IOSleep(200);
      }
    }

    IOLog("GaokunDiskRoot: timed out waiting for disk SHNGROOT after 50s\n");
    OSSafeReleaseNULL(hdrBuf);
    hub->release();
    thread_terminate(current_thread());
  }

public:
  bool start(IOService *provider) override {
    if (!IOService::start(provider)) return false;

    unsigned nvme = 0;
    PE_parse_boot_argn("gaokun-nvme", &nvme, sizeof(nvme));
    isolated = nvme == 11 || nvme == 12 || nvme == 13 || nvme == 14;
    requireNvme = nvme == 10 || isolated;
    testNvme = nvme == 9;
    if (testNvme || requireNvme) {
      probeStart = uptimeMs();
      gaokun_nvme_probe();
    }

    unsigned usbRoot = 0;
    PE_parse_boot_argn("gaokun-usb-root", &usbRoot, sizeof(usbRoot));

    uint64_t phys = 0, size = 0;
    if (IORegistryEntry *map = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane)) {
      OSData *range = OSDynamicCast(OSData, map->getProperty("RootImage"));
      if (range && range->getLength() == 16) {
        memcpy(&phys, range->getBytesNoCopy(), 8);
        memcpy(&size, static_cast<const uint8_t *>(range->getBytesNoCopy()) + 8, 8);
      }
      map->release();
    }

    if (requireNvme || usbRoot == 1 || !phys || !size) {
      IOLog("GaokunDiskRoot: starting direct SHNGROOT (usbRoot=%u phys=0x%llx)\n",
            usbRoot, phys);
      if (!requireNvme) gaokun_usb_probe();
      retain();
      thread_t th = nullptr;
      if (kernel_thread_start(diskRootWorker, this, &th) != KERN_SUCCESS) {
        IOLog("GaokunDiskRoot: failed to start worker thread\n");
        release();
        return false;
      }
      thread_deallocate(th);
      registerService();
      return true;
    }

    IOLog("GaokunRamRoot: RootImage phys=0x%llx size=0x%llx\n", phys, size);
    if (!initPhysReader(phys, size)) {
      IOLog("GaokunRamRoot: initPhysReader failed\n");
      return false;
    }

    ShngRootHeader *hdr = static_cast<ShngRootHeader *>(IOMalloc(sizeof(ShngRootHeader)));
    if (!hdr) return false;
    bool ok = readPhysBytes(0, hdr, sizeof(ShngRootHeader));
    if (!ok || memcmp(hdr->magic, "SHNGROOT", 8) != 0 ||
        (hdr->version != 1 && hdr->version != 2) ||
        hdr->count == 0 || hdr->count > 8 || hdr->image_bytes > size) {
      IOLog("GaokunRamRoot: invalid SHNGROOT header (ok=%d ver=%u cnt=%u)\n",
            ok ? 1 : 0, hdr->version, hdr->count);
      IOFree(hdr, sizeof(ShngRootHeader));
      return false;
    }

    uint8_t digest[32];
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, hdr, 4064);
    SHA256_Final(digest, &ctx);
    if (memcmp(digest, hdr->manifest_sha256, 32) != 0) {
      IOLog("GaokunRamRoot: SHNGROOT header SHA-256 mismatch!\n");
      IOFree(hdr, sizeof(ShngRootHeader));
      return false;
    }

    bool okPub = publishValidatedShngRoot(hdr, digest, nullptr);
    IOFree(hdr, sizeof(ShngRootHeader));
    registerService();
    return okPub;
  }
};
OSDefineMetaClassAndStructors(GaokunRamRootHub, IOService)

static int queryGaokunVerifiedVolume(dev_t device, const char *expectedUUID, uint8_t *manifestDigest)
{
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(2);
  OSNumber *mjr = OSNumber::withNumber(static_cast<unsigned>(major(static_cast<uint32_t>(device))), 32);
  OSNumber *mnr = OSNumber::withNumber(static_cast<unsigned>(minor(static_cast<uint32_t>(device))), 32);
  if (!matching || !properties || !mjr || !mnr) {
    OSSafeReleaseNULL(mnr); OSSafeReleaseNULL(mjr); OSSafeReleaseNULL(properties); OSSafeReleaseNULL(matching);
    return 0;
  }
  bool ready = properties->setObject(kIOBSDMajorKey, mjr) && properties->setObject(kIOBSDMinorKey, mnr) &&
               matching->setObject("IOPropertyMatch", properties);
  mnr->release(); mjr->release(); properties->release();
  OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
  matching->release();
  if (!iterator) return 0;

  bool authenticated = false;
  unsigned matches = 0;
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) continue;
    if (++matches != 1) { authenticated = false; break; }
    OSString *uuid = OSDynamicCast(OSString, media->getProperty("UUID"));
    if (!uuid || uuid->getLength() != 36 ||
        (expectedUUID && strcmp(expectedUUID, uuid->getCStringNoCopy()))) continue;
    unsigned depth = 0;
    for (IOService *provider = media; provider && depth++ < 64; provider = provider->getProvider()) {
      GaokunRamRootVolume *vol = OSDynamicCast(GaokunRamRootVolume, provider);
      if (!vol) continue;
      authenticated = vol->authenticatesVolume(uuid->getCStringNoCopy(), manifestDigest);
      break;
    }
  }
  iterator->release();
  if (!authenticated || matches != 1) {
    if (manifestDigest) bzero(manifestDigest, SHA384_DIGEST_LENGTH);
    return 0;
  }
  return 1;
}

extern "C" int native_verified_block_root_authorized(dev_t device)
{
  return queryGaokunVerifiedVolume(device, nullptr, nullptr);
}

extern "C" int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48])
{
  if (!digest) return 0;
  bzero(digest, SHA384_DIGEST_LENGTH);
  if (!uuid || strlen(uuid) != 36) return 0;
  return queryGaokunVerifiedVolume(device, uuid, digest);
}

namespace {
enum class Lookup { Missing, Pending, Found, Duplicate, Invalid, Registry, Empty, Rejected };
static Lookup lastLookup = Lookup::Missing;
static char dataDiscovery[96] = "not-scanned";
static GaokunApfsLog probeLog{};
static bool logCaptured;

extern "C" void bsd_log_lock_safe(void);
extern "C" void bsd_log_unlock(void);
extern "C" struct msgbuf *msgbufp;

static void snapshotApfsLog() {
  // Only the mode 14 boot thread writes this buffer. Never lock or allocate in panic.
  static char snapshot[65536];
  unsigned count = 0;
  bsd_log_lock_safe();
  const auto *m = msgbufp;
  if (m && m->msg_bufc && m->msg_size > 0 && m->msg_size <= MAX_MSG_BSIZE &&
      m->msg_bufx >= 0 && m->msg_bufx <= m->msg_size) {
    const unsigned size = m->msg_size;
    count = size < sizeof(snapshot) ? size : sizeof(snapshot);
    const unsigned start = (m->msg_bufx + size - count) % size;
    const unsigned first = count < size - start ? count : size - start;
    memcpy(snapshot, m->msg_bufc + start, first);
    if (count > first) memcpy(snapshot + first, m->msg_bufc, count - first);
  }
  bsd_log_unlock();
  probeLog.ingest(snapshot, count);
  logCaptured = true;
}

static Lookup findVerifiedVolume(const char *uuid, dev_t *device, char *path, size_t size)
{
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(1);
  OSString *wanted = OSString::withCString(uuid);
  if (!matching || !properties || !wanted) {
    OSSafeReleaseNULL(wanted); OSSafeReleaseNULL(properties); OSSafeReleaseNULL(matching);
    return Lookup::Registry;
  }
  bool ready = properties->setObject("UUID", wanted) && matching->setObject("IOPropertyMatch", properties);
  wanted->release(); properties->release();
  OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
  matching->release();
  // copyExistingServices can return NULL before any service matches.
  // Keep setup failures distinct and retry only a completed query.
  if (!ready) return Lookup::Registry;
  if (!iterator) return Lookup::Empty;

  unsigned matches = 0;
  Lookup result = Lookup::Missing;
  dev_t candidate = NODEV;
  char candidatePath[64] = {};
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) continue;
    if (++matches != 1) { result = Lookup::Duplicate; break; }
    OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
    OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
    OSNumber *mjr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
    OSNumber *mnr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
    result = Lookup::Invalid;
    if (!identity || strcmp(identity->getCStringNoCopy(), uuid)) continue;
    if (!name || !mjr || !mnr) { result = Lookup::Pending; continue; }
    if (!name->getLength() || name->getLength() >= sizeof(candidatePath) - 6 || name->getLength() >= size - 6 ||
        mjr->unsigned64BitValue() > 255 || mnr->unsigned64BitValue() > 0xffffff) continue;
    candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
    if (!queryGaokunVerifiedVolume(candidate, uuid, nullptr)) {
      result = Lookup::Rejected;
      continue;
    }
    snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
    result = Lookup::Found;
  }
  iterator->release();
  if (result != Lookup::Found || matches != 1) return result;
  *device = candidate;
  strlcpy(path, candidatePath, size);
  return Lookup::Found;
}
} // namespace

// Run on the boot thread, before panic. The panic callback only prints the snapshot.
extern "C" const char *gaokun_apfs_log_row(unsigned row) {
  if (!logCaptured) return nullptr;
  if (!probeLog.errors && !probeLog.events)
    return row == 0 ? "No matching APFS console lines" : nullptr;
  if (row < probeLog.errors) return probeLog.issues[row];
  row -= probeLog.errors;
  return row < probeLog.events ? probeLog.recent[row] : nullptr;
}

extern "C" void gaokun_snapshot_data_media(const char *uuid)
{
  unsigned mode = 0;
  PE_parse_boot_argn("gaokun-nvme", &mode, sizeof(mode));
  if (mode == 14) snapshotApfsLog();
  OSDictionary *match = IOService::serviceMatching("IOMedia");
  OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
  OSSafeReleaseNULL(match);
  if (!it) {
    strlcpy(dataDiscovery, "registry-error", sizeof(dataDiscovery));
    return;
  }
  unsigned mediaCount = 0, matches = 0, local = 0, bsd = 0;
  char client[32] = "none", lastUUID[9] = "-";
  while (OSObject *object = it->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) continue;
    OSString *id = OSDynamicCast(OSString, media->getProperty("UUID"));
    const bool wanted = id && !strcmp(id->getCStringNoCopy(), uuid);
    if (wanted) ++matches;
    IOService *provider = media;
    unsigned depth = 0;
    while (provider && depth++ < 64 && !provider->metaCast("NativeRamBlock"))
      provider = provider->getProvider();
    if (!provider || !provider->metaCast("NativeRamBlock")) continue;
    ++mediaCount;
    if (wanted) {
      ++local;
      if (media->getProperty(kIOBSDNameKey) && media->getProperty(kIOBSDMajorKey) &&
          media->getProperty(kIOBSDMinorKey)) ++bsd;
    }
    const char *kind = media->getMetaClass()->getClassName();
    if (id) strlcpy(lastUUID, id->getCStringNoCopy(), sizeof(lastUUID));
    if (media->metaCast("AppleAPFSMedia")) {
      OSIterator *children = media->getChildIterator(gIOServicePlane);
      while (children) {
        OSObject *child = children->getNextObject();
        if (!child) break;
        const char *name = child->getMetaClass()->getClassName();
        IOLog("Gaokun Data APFS client %s\n", name);
        if (strcmp(name, "IOMediaBSDClient")) strlcpy(client, name, sizeof(client));
      }
      OSSafeReleaseNULL(children);
    }
    IOLog("Gaokun Data media %s UUID=%s\n", kind, id ? id->getCStringNoCopy() : "-");
  }
  it->release();
  snprintf(dataDiscovery, sizeof(dataDiscovery), "media=%u uuid=%u local=%u bsd=%u client=%s %.8s",
           mediaCount, matches, local, bsd, client, lastUUID);
}

extern "C" const char *gaokun_data_media_status(void) { return dataDiscovery; }

extern "C" const char *gaokun_volume_lookup_status(void)
{
  switch (lastLookup) {
    case Lookup::Missing: return "no-volume";
    case Lookup::Pending: return "no-bsd";
    case Lookup::Found: return "found";
    case Lookup::Duplicate: return "duplicate";
    case Lookup::Invalid: return "invalid";
    case Lookup::Registry: return "registry";
    case Lookup::Empty: return "null-iter";
    case Lookup::Rejected: return "rejected";
  }
  return "unknown";
}

extern "C" int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size)
{
  if (!uuid || !device || !path || size < 6 || strlen(uuid) != 36) return 0;
  *device = NODEV;
  path[0] = 0;
  unsigned mode = 0;
  PE_parse_boot_argn("gaokun-nvme", &mode, sizeof(mode));
  if (mode == 14) snapshotApfsLog();
  // The root can finish before IOKit publishes the sibling SystemOS volume.
  // Release the iterator before sleeping and recheck uniqueness on each pass.
  unsigned retries = (mode == 13 || mode == 14) ? 100 : 0;
  for (;;) {
    lastLookup = findVerifiedVolume(uuid, device, path, size);
    if (lastLookup == Lookup::Found) return 1;
    if (!retries || (lastLookup != Lookup::Missing && lastLookup != Lookup::Pending &&
                     lastLookup != Lookup::Empty)) return 0;
    --retries;
    IOSleep(50);
  }
}
