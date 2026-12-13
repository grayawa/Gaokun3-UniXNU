// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunQcomBus.cpp: Shared SC8280XP Qualcomm DSP infrastructure for SLPI + ADSP.
#include "GaokunQcomBus.h"

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <string.h>

extern "C" {
#include "qcom/QcomQmp.h"
#include "qcom/QcomRpmh.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmp2p.h"

extern IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                  uint32_t *readback, uint64_t *router);
}

namespace {

static constexpr uint64_t kSmemBase   = 0x80900000ULL;
static constexpr uint64_t kSmemSize   = 0x00200000ULL;
static constexpr uint64_t kTcsrMutex3 = 0x01F40000ULL + 3ULL * 0x1000ULL;
static constexpr uint64_t kIpccBase   = 0x00408000ULL;
static constexpr uint64_t kAossBase   = 0x0C300000ULL;
static constexpr uint64_t kRscDrvBase = 0x18220000ULL; // SC8280XP apps_rsc drv-2
static constexpr uint32_t kRscTcsOff  = 0x0D00u;
static constexpr uint64_t kCmdDbBase  = 0x80860000ULL;
static constexpr uint64_t kCmdDbSize  = 0x00020000ULL;
static constexpr uint32_t kSpiIpcc    = 229u;
static constexpr uint32_t kMaxClients = 16u;

struct Window {
  IOMemoryMap *map = nullptr;
  volatile uint8_t *va = nullptr;
};

static bool mapWindow(Window &w, uint64_t pa, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
  IODeviceMemory *d = IODeviceMemory::withRange(pa, size);
  w.map = d ? d->map(kIOMapAnywhere | cache) : nullptr;
  OSSafeReleaseNULL(d);
  w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
  return w.va != nullptr;
}
static void unmapWindow(Window &w) {
  if (w.map) w.map->release();
  w.map = nullptr;
  w.va = nullptr;
}
static inline uint32_t rd32(const Window &w, uint64_t off) {
  return *reinterpret_cast<const volatile uint32_t *>(w.va + off);
}
static inline void wr32(const Window &w, uint64_t off, uint32_t val) {
  *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
  __asm__ volatile("dsb sy" ::: "memory");
}

static volatile int32_t g_initState = 0; // 0=uninit, 1=initing, 2=ready, -1=failed
static IOLock *g_busLock = nullptr;

static Window g_smemW, g_mutexW, g_ipccW, g_aossW, g_rscW;
static QcomSmem g_smem;
static QcomQmp g_qmp;
static bool g_qmpInited = false;
static QcomRscLayout g_rscLayout;
static uint8_t *g_cmdDb = nullptr;
static QcomRpmhResource g_lcx, g_lmx;
static uint32_t g_lcxCorner = 0, g_lmxCorner = 0;
static bool g_railsFound = false;
static int32_t g_railsRef = 0;

static volatile uint32_t g_ipccIrqs = 0;
static volatile uint32_t g_aopPending = 0;
static GaokunIpccHandler g_clientFn[kMaxClients] = {};
static void *g_clientCtx[kMaxClients] = {};

static void ipccIrq(void *) {
  bool aopHit = false;
  for (unsigned n = 0; n < 32u; ++n) {
    uint32_t id = rd32(g_ipccW, QCOM_IPCC_RECV_ID);
    if (id == QCOM_IPCC_NONE) break;
    wr32(g_ipccW, QCOM_IPCC_RECV_CLEAR, id);
    uint32_t client = (id >> 16) & 0xffffu;
    uint32_t sig = id & 0xffffu;
    if (client == QCOM_IPCC_CLIENT_AOP && sig == QCOM_IPCC_SIGNAL_GLINK_QMP) {
      aopHit = true;
    } else if (client < kMaxClients) {
      GaokunIpccHandler fn = __atomic_load_n(&g_clientFn[client], __ATOMIC_ACQUIRE);
      void *ctx = __atomic_load_n(&g_clientCtx[client], __ATOMIC_ACQUIRE);
      if (fn) fn(ctx, sig);
    }
  }
  __atomic_fetch_add(&g_ipccIrqs, 1u, __ATOMIC_RELAXED);
  if (aopHit) {
    __atomic_store_n(&g_aopPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&g_aopPending);
  }
}

static void kickAop(void *) {
  wr32(g_ipccW, QCOM_IPCC_SEND, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));
}

static bool lockSmem() {
  for (unsigned i = 0; i < 1000u; ++i) {
    wr32(g_mutexW, 0, 1u);
    if (rd32(g_mutexW, 0) == 1u) return true;
    IODelay(10);
  }
  return false;
}
static void unlockSmem() { wr32(g_mutexW, 0, 0u); }

static int sendRpmhActiveLocked(const uint32_t *addrs, const uint32_t *vals, unsigned count) {
  constexpr unsigned kTcs = 1u;
  const uint32_t irqBit = 1u << kTcs;
  wr32(g_rscW, kRscTcsOff + 0u, rd32(g_rscW, kRscTcsOff + 0u) | irqBit);
  QcomRpmhWrite writes[20];
  unsigned n = qcom_rpmh_active_request(&g_rscLayout, kTcs, addrs, vals, count, writes, 20u);
  if (!n) return -22;
  for (unsigned i = 0; i < n; ++i) wr32(g_rscW, kRscTcsOff + writes[i].offset, writes[i].value);
  for (unsigned t = 0; t < 10000u; ++t) {
    if (rd32(g_rscW, kRscTcsOff + g_rscLayout.irq_status) & irqBit) break;
    IODelay(2);
  }
  unsigned m = qcom_rpmh_finish(&g_rscLayout, kTcs, writes, 20u);
  for (unsigned i = 0; i < m; ++i) wr32(g_rscW, kRscTcsOff + writes[i].offset, writes[i].value);
  return 0;
}

static int voteRailsLocked(uint32_t lcx, uint32_t lmx) {
  if (!g_railsFound) return -2;
  const uint32_t addrs[2] = {g_lcx.address, g_lmx.address};
  const uint32_t vals[2] = {lcx, lmx};
  return sendRpmhActiveLocked(addrs, vals, 2u);
}

static bool waitQmpUntil(uint32_t ms, bool (*pred)(void)) {
  uint64_t deadline = 0;
  clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
  while (!pred()) {
    uint64_t now = mach_absolute_time();
    if (now >= deadline) return pred();
    uint64_t leftNs = 0;
    absolutetime_to_nanoseconds(deadline - now, &leftNs);
    uint32_t slice = (uint32_t)(leftNs / 1000000ULL) + 1u;
    if (slice > 20u) slice = 20u;
    if (!__atomic_exchange_n(&g_aopPending, 0u, __ATOMIC_ACQ_REL)) {
      assert_wait_timeout((event_t)&g_aopPending, THREAD_UNINT, slice, kMillisecondScale);
      if (__atomic_exchange_n(&g_aopPending, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
      } else {
        thread_block(THREAD_CONTINUE_NULL);
      }
    }
    (void)qcom_qmp_step(&g_qmp);
  }
  return true;
}

static bool predQmpOpenOrErr() { return qcom_qmp_step(&g_qmp) == QcomQmpOpen || g_qmp.state < 0; }
static bool predQmpOpen() { return qcom_qmp_step(&g_qmp) == QcomQmpOpen; }

static inline uint32_t readLE32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint16_t readLE16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int lz4DecompressBlock(const uint8_t *src, size_t srcLen, uint8_t *dst, size_t dstCap, size_t &outWritten) {
  size_t ip = 0, op = 0;
  while (ip < srcLen) {
    uint8_t tok = src[ip++];
    size_t litLen = tok >> 4;
    if (litLen == 15u) {
      uint8_t s;
      do { if (ip >= srcLen) return -1; s = src[ip++]; litLen += s; } while (s == 255u);
    }
    if (ip + litLen > srcLen || op + litLen > dstCap) return -2;
    if (litLen) { memcpy(dst + op, src + ip, litLen); ip += litLen; op += litLen; }
    if (ip >= srcLen) break;
    if (ip + 2u > srcLen) return -3;
    uint16_t offset = readLE16(src + ip); ip += 2u;
    if (offset == 0u || offset > op) return -4;
    size_t matchLen = (tok & 0x0fu) + 4u;
    if ((tok & 0x0fu) == 15u) {
      uint8_t s;
      do { if (ip >= srcLen) return -5; s = src[ip++]; matchLen += s; } while (s == 255u);
    }
    if (op + matchLen > dstCap) return -6;
    size_t mp = op - offset;
    for (size_t k = 0; k < matchLen; ++k) dst[op++] = dst[mp++];
  }
  outWritten = op;
  return 0;
}

} // anonymous namespace

extern "C" {

int gaokun_qcom_bus_init(void) {
  for (;;) {
    int32_t st = __atomic_load_n(&g_initState, __ATOMIC_ACQUIRE);
    if (st == 2) return 0;
    if (st < 0) return -12;
    int32_t zero = 0;
    if (__atomic_compare_exchange_n(&g_initState, &zero, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
      break;
    }
    IOSleep(10);
  }

  g_busLock = IOLockAlloc();
  if (!g_busLock ||
      !mapWindow(g_smemW, kSmemBase, kSmemSize) ||
      !mapWindow(g_mutexW, kTcsrMutex3, 0x1000u) ||
      !mapWindow(g_ipccW, kIpccBase, 0x1000u) ||
      !mapWindow(g_aossW, kAossBase, 0x1000u) ||
      !mapWindow(g_rscW, kRscDrvBase, 0x10000u)) {
    __atomic_store_n(&g_initState, -1, __ATOMIC_RELEASE);
    return -12;
  }

  g_smem = {g_smemW.va, (uint32_t)kSmemSize};
  g_rscLayout = qcom_rsc_layout(rd32(g_rscW, 0));

  uint8_t *dbCopy = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
  Window dbW = {};
  if (dbCopy && mapWindow(dbW, kCmdDbBase, kCmdDbSize)) {
    for (uint64_t i = 0; i < kCmdDbSize; i += 4u) {
      uint32_t w = rd32(dbW, i);
      memcpy(dbCopy + i, &w, 4u);
    }
    unmapWindow(dbW);
    if (!qcom_cmd_db_find(dbCopy, kCmdDbSize, "lcx.lvl", &g_lcx) &&
        !qcom_cmd_db_find(dbCopy, kCmdDbSize, "lmx.lvl", &g_lmx) &&
        !qcom_rpmh_level_index(&g_lcx, 0xffffffffu, &g_lcxCorner) &&
        !qcom_rpmh_level_index(&g_lmx, 0xffffffffu, &g_lmxCorner)) {
      g_railsFound = true;
    }
    g_cmdDb = dbCopy;
  } else if (dbCopy) {
    IOFree(dbCopy, kCmdDbSize);
  }

  IOReturn irc = armcpu_spi_attach(32u + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
  if (irc != kIOReturnSuccess) {
    printf("GaokunQcomBus: IPCC SPI %u attach rc=0x%x\n", kSpiIpcc, (unsigned)irc);
  }
  wr32(g_ipccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));

  printf("GaokunQcomBus: init OK (lcx=0x%x(%u) lmx=0x%x(%u))\n",
         g_lcx.address, g_lcxCorner, g_lmx.address, g_lmxCorner);
  __atomic_store_n(&g_initState, 2, __ATOMIC_RELEASE);
  return 0;
}

void gaokun_qcom_bus_ipcc_register(uint32_t client, GaokunIpccHandler fn, void *ctx) {
  if (client >= kMaxClients) return;
  __atomic_store_n(&g_clientCtx[client], ctx, __ATOMIC_RELEASE);
  __atomic_store_n(&g_clientFn[client], fn, __ATOMIC_RELEASE);
}

void gaokun_qcom_bus_ipcc_enable(uint32_t client, uint32_t signal) {
  if (__atomic_load_n(&g_initState, __ATOMIC_ACQUIRE) != 2) return;
  wr32(g_ipccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(client, signal));
}

void gaokun_qcom_bus_ipcc_ring(uint32_t client, uint32_t signal) {
  if (__atomic_load_n(&g_initState, __ATOMIC_ACQUIRE) != 2) return;
  wr32(g_ipccW, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));
}

uint32_t gaokun_qcom_bus_ipcc_irqs(void) {
  return __atomic_load_n(&g_ipccIrqs, __ATOMIC_RELAXED);
}

int gaokun_qcom_bus_smem_partition(uint16_t host0, uint16_t host1, QcomSmemPartition *out) {
  return qcom_smem_partition(&g_smem, host0, host1, out);
}

int gaokun_qcom_bus_smem_alloc(QcomSmemPartition *part, uint16_t id, uint32_t size) {
  IOLockLock(g_busLock);
  int rc = -16;
  if (lockSmem()) {
    rc = qcom_smem_alloc(&g_smem, part, id, size);
    unlockSmem();
  }
  IOLockUnlock(g_busLock);
  return (rc == QcomSmemExists) ? 0 : rc;
}

volatile uint8_t *gaokun_qcom_bus_smem_find(const QcomSmemPartition *part, uint16_t id, uint32_t *size) {
  uint32_t at = 0, bytes = 0;
  if (qcom_smem_find(&g_smem, part, id, &at, &bytes)) return nullptr;
  if (size) *size = bytes;
  return g_smemW.va + at;
}

void gaokun_qcom_bus_read_crash(uint16_t crashItem, char *out, size_t cap) {
  if (!out || !cap) return;
  out[0] = '\0';
  QcomSmemPartition global = {};
  uint32_t at = 0, size = 0;
  if (qcom_smem_partition(&g_smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
      qcom_smem_find(&g_smem, &global, crashItem, &at, &size) || !size) {
    return;
  }
  size_t n = 0;
  for (; n < cap - 1u && n < size; ++n) {
    char c = (char)g_smemW.va[at + n];
    if (!c) break;
    out[n] = (c >= 32 && c < 127) ? c : '.';
  }
  out[n] = '\0';
}

int gaokun_qcom_bus_qmp_load_state(const char *subsysName, int *outQmpState) {
  IOLockLock(g_busLock);
  if (!g_qmpInited) {
    qcom_qmp_init(&g_qmp, reinterpret_cast<volatile uint32_t *>(g_aossW.va), 0x400u, kickAop, nullptr);
    g_qmpInited = true;
    for (int ph = 0; ph < 4 && qcom_qmp_step(&g_qmp) > 0 && g_qmp.state != QcomQmpOpen; ++ph) {
      (void)waitQmpUntil(500u, predQmpOpenOrErr);
    }
  }
  int st = g_qmp.state;
  if (st == QcomQmpOpen) {
    char msg[96];
    snprintf(msg, sizeof(msg), "{class: image, res: load_state, name: %s, val: on}", subsysName);
    (void)qcom_qmp_send(&g_qmp, msg);
    if (!waitQmpUntil(1000u, predQmpOpen)) {
      qcom_qmp_abandon(&g_qmp);
    }
    st = g_qmp.state;
  }
  IOLockUnlock(g_busLock);
  if (outQmpState) *outQmpState = st;
  return (st == QcomQmpOpen) ? 0 : -5;
}

int gaokun_qcom_bus_rails_acquire(uint32_t *outLcx, uint32_t *outLmx) {
  IOLockLock(g_busLock);
  int rc = 0;
  if (g_railsRef == 0) {
    rc = voteRailsLocked(g_lcxCorner, g_lmxCorner);
  }
  if (rc == 0) g_railsRef++;
  if (outLcx) *outLcx = g_lcxCorner;
  if (outLmx) *outLmx = g_lmxCorner;
  IOLockUnlock(g_busLock);
  return rc;
}

void gaokun_qcom_bus_rails_release(void) {
  IOLockLock(g_busLock);
  if (g_railsRef > 0) {
    g_railsRef--;
    if (g_railsRef == 0) {
      (void)voteRailsLocked(0u, 0u);
    }
  }
  IOLockUnlock(g_busLock);
}

int gaokun_qcom_bus_rpmh_vrm_write(const char *name, uint32_t regOff, uint32_t val) {
  if (__atomic_load_n(&g_initState, __ATOMIC_ACQUIRE) != 2 || !g_cmdDb || !name) return -19;
  QcomRpmhResource res = {};
  if (qcom_cmd_db_find(g_cmdDb, kCmdDbSize, name, &res) != QcomRpmhOk || !res.address) return -2;
  const uint32_t addr = res.address + regOff;
  IOLockLock(g_busLock);
  int rc = sendRpmhActiveLocked(&addr, &val, 1u);
  IOLockUnlock(g_busLock);
  return rc;
}

int gaokun_qcom_bus_rpmh_arc_vote(const char *name, uint32_t minLevel, uint32_t *outIdx) {
  if (__atomic_load_n(&g_initState, __ATOMIC_ACQUIRE) != 2 || !g_cmdDb || !name) return -19;
  QcomRpmhResource res = {};
  if (qcom_cmd_db_find(g_cmdDb, kCmdDbSize, name, &res) != QcomRpmhOk || !res.address) return -2;
  uint32_t idx = 0;
  if (qcom_rpmh_level_index(&res, minLevel, &idx) != QcomRpmhOk) return -22;
  IOLockLock(g_busLock);
  int rc = sendRpmhActiveLocked(&res.address, &idx, 1u);
  IOLockUnlock(g_busLock);
  if (outIdx) *outIdx = idx;
  return rc;
}

bool gaokun_qcom_bus_scm_pas(uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c,
                             int64_t *outX0, uint64_t *outX1) {
  IOLockLock(g_busLock);
  int64_t rx0 = -1;
  uint64_t rx1 = 0;
  for (unsigned busy = 0; busy < 20u; ++busy) {
    uint64_t fn = qcom_scm_fn(QCOM_SCM_SVC_PIL, cmd), sess = 0;
    unsigned resumes = 0;
    for (;;) {
      register uint64_t x0 __asm__("x0") = fn, x1 __asm__("x1") = arginfo,
                        x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                        x4 __asm__("x4") = c, x5 __asm__("x5") = 0,
                        x6 __asm__("x6") = sess, x7 __asm__("x7") = 0;
      __asm__ volatile("smc #0"
                       : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                       :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
      rx0 = (int64_t)x0;
      rx1 = x1;
      if (rx0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
      fn = QCOM_SCM_INTERRUPTED;
      sess = x6;
    }
    if (rx0 != QCOM_SCM_V2_EBUSY) break;
    IOSleep(30);
  }
  IOLockUnlock(g_busLock);
  if (outX0) *outX0 = rx0;
  if (outX1) *outX1 = rx1;
  return rx0 == 0 && rx1 == 0;
}

void gaokun_qcom_bus_clean_poc(const void *start, size_t len) {
  uint64_t ctr = 0;
  __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
  const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
  for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
       a < reinterpret_cast<uintptr_t>(start) + len; a += line) {
    __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
  }
  __asm__ volatile("dsb sy" ::: "memory");
}

int gaokun_qcom_bus_lz4_decompress(const uint8_t *src, size_t srcLen,
                                   uint8_t *dst, size_t dstCap, size_t *outTotal) {
  if (srcLen < 7u || readLE32(src) != 0x184D2204u) return -10;
  uint8_t flg = src[4];
  size_t pos = 6u;
  bool hasBlockCsum = (flg & 0x10u) != 0u;
  if (flg & 0x08u) pos += 8u;
  if (flg & 0x01u) pos += 4u;
  pos += 1u;
  if (pos > srcLen) return -11;
  size_t total = 0;
  while (pos + 4u <= srcLen) {
    uint32_t blkSz = readLE32(src + pos); pos += 4u;
    if (blkSz == 0u) break;
    bool uncomp = (blkSz & 0x80000000u) != 0u;
    size_t n = blkSz & 0x7fffffffu;
    if (pos + n > srcLen) return -12;
    if (uncomp) {
      if (total + n > dstCap) return -13;
      memcpy(dst + total, src + pos, n);
      total += n;
    } else {
      size_t w = 0;
      int rc = lz4DecompressBlock(src + pos, n, dst + total, dstCap - total, w);
      if (rc != 0) return rc;
      total += w;
    }
    pos += n;
    if (hasBlockCsum) pos += 4u;
  }
  if (outTotal) *outTotal = total;
  return 0;
}

} // extern "C"
