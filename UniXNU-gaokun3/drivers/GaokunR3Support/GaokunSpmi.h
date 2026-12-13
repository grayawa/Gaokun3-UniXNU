// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunSpmi.h: Shared read-only Qualcomm SC8280XP SPMI PMIC Arbiter v5 observer helper.
// Addresses from gaokun3/kernel sc8280xp.dtsi (spmi@c440000, EE 0) and drivers/spmi/spmi-pmic-arb.c (v5):
//   core   = 0x0C440000 (size 0x1100):  version @ 0x00, features @ 0x04, APID_MAP[i] @ 0x900 + 4*i
//   cnfg   = 0x0C40A000 (size 0x26000): APID_OWNER[i] @ 0x700 + 4*i (bits 2:0 = write EE)
//   obsrvr = 0x0E600000 (size 0x100000): EE 0 channel for apid @ 0x10000 * ee + 0x80 * apid
//     +0x00 CMD (op<<27 | addr<<4 | (bc-1)), +0x08 STATUS (bit 0 DONE, bits 3:1 err), +0x18 RDATA0
#pragma once

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <stdint.h>

namespace gaokun_spmi {

static constexpr uint64_t kCoreBase   = 0x0C440000ULL;
static constexpr uint64_t kCoreSize   = 0x00002000ULL;
static constexpr uint64_t kCnfgBase   = 0x0C40A000ULL;
static constexpr uint64_t kCnfgSize   = 0x00004000ULL; // covers 0x700 + 4*512 = 0xF00
static constexpr uint64_t kObsBase    = 0x0E600000ULL;
static constexpr uint64_t kObsSize    = 0x00020000ULL; // covers EE 0, up to 1024 APIDs * 0x80 = 0x20000

static constexpr uint32_t kVerV5Min   = 0x50000000U;
static constexpr uint32_t kVerV7Min   = 0x70000000U;
static constexpr uint32_t kFeatures   = 0x0004U;
static constexpr uint32_t kApidMapV5  = 0x0900U;
static constexpr uint32_t kOwnerV5    = 0x0700U;
static constexpr uint32_t kObsStride  = 0x0080U;
static constexpr uint32_t kRegCmd     = 0x00U;
static constexpr uint32_t kRegStatus  = 0x08U;
static constexpr uint32_t kRegRdata0  = 0x18U;
static constexpr uint8_t  kOpExtReadL = 1U;

struct Arbiter {
  IOMemoryMap *coreMap = nullptr;
  IOMemoryMap *cnfgMap = nullptr;
  IOMemoryMap *obsMap = nullptr;
  volatile uint32_t *core = nullptr;
  volatile uint32_t *cnfg = nullptr;
  volatile uint32_t *obs = nullptr;
  uint32_t version = 0;
  uint32_t apids = 0;
  bool initialized = false;
  bool ok = false;
};

static Arbiter g_arb;
static volatile uint8_t g_lock = 0;

static inline bool lockEnter() {
  for (unsigned i = 0; i < 20000; ++i) {
    if (!__atomic_test_and_set(&g_lock, __ATOMIC_ACQUIRE)) return true;
    IODelay(5);
  }
  return false;
}

static inline void lockLeave() {
  __atomic_clear(&g_lock, __ATOMIC_RELEASE);
}

static inline IOMemoryMap *mapMmio(uint64_t pa, uint64_t sz) {
  IODeviceMemory *m = IODeviceMemory::withRange(pa, sz);
  IOMemoryMap *map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
  if (m) m->release();
  return map;
}

static inline bool initUnlocked() {
  if (g_arb.initialized) return g_arb.ok;
  g_arb.initialized = true;
  g_arb.coreMap = mapMmio(kCoreBase, kCoreSize);
  g_arb.cnfgMap = mapMmio(kCnfgBase, kCnfgSize);
  g_arb.obsMap  = mapMmio(kObsBase, kObsSize);
  if (!g_arb.coreMap || !g_arb.cnfgMap || !g_arb.obsMap) return false;
  g_arb.core = reinterpret_cast<volatile uint32_t *>(g_arb.coreMap->getVirtualAddress());
  g_arb.cnfg = reinterpret_cast<volatile uint32_t *>(g_arb.cnfgMap->getVirtualAddress());
  g_arb.obs  = reinterpret_cast<volatile uint32_t *>(g_arb.obsMap->getVirtualAddress());
  g_arb.version = g_arb.core[0];
  __asm__ volatile("dsb ld" ::: "memory");
  g_arb.apids = g_arb.core[kFeatures / 4] & 0x7ffU;
  __asm__ volatile("dsb ld" ::: "memory");
  if (g_arb.version < kVerV5Min || g_arb.version >= kVerV7Min || g_arb.apids == 0 || g_arb.apids > 512) {
    return false;
  }
  g_arb.ok = true;
  return true;
}

static inline bool ensureInit(uint32_t *verOut = nullptr, uint32_t *apidsOut = nullptr) {
  if (!lockEnter()) return false;
  bool r = initUnlocked();
  if (verOut) *verOut = g_arb.version;
  if (apidsOut) *apidsOut = g_arb.apids;
  lockLeave();
  return r;
}

// Find APID for a given PPID ((sid << 8) | periph), preferring EE 0 owner.
static inline int findApid(uint32_t ppid, int *ownerOut = nullptr) {
  if (!lockEnter()) return -1;
  int found = -1, owner = -1;
  if (initUnlocked()) {
    for (uint32_t i = 0; i < g_arb.apids; ++i) {
      uint32_t m = g_arb.core[(kApidMapV5 + 4 * i) / 4];
      __asm__ volatile("dsb ld" ::: "memory");
      if (!m || ((m >> 8) & 0xfffU) != ppid) continue;
      int o = (int)(g_arb.cnfg[(kOwnerV5 + 4 * i) / 4] & 7U);
      __asm__ volatile("dsb ld" ::: "memory");
      if (found < 0 || o == 0) {
        found = (int)i;
        owner = o;
      }
    }
  }
  lockLeave();
  if (ownerOut) *ownerOut = owner;
  return found;
}

// Read 1..4 bytes from peripheral byte_addr via EE 0 observer channel. Returns 0 on success.
static inline int readObs(int apid, uint8_t byteAddr, unsigned bytes, uint32_t *outVal) {
  if (apid < 0 || bytes == 0 || bytes > 4 || !outVal) return -22;
  if (!lockEnter()) return -16;
  int rc = -19;
  if (initUnlocked() && (uint32_t)apid < g_arb.apids) {
    volatile uint32_t *ch = g_arb.obs + (kObsStride * (uint32_t)apid) / 4;
    uint32_t cmd = ((uint32_t)kOpExtReadL << 27) | ((uint32_t)byteAddr << 4) | ((bytes - 1U) & 7U);
    __asm__ volatile("dsb st" ::: "memory");
    ch[kRegCmd / 4] = cmd;
    __asm__ volatile("dsb sy" ::: "memory");
    rc = 1; // timeout
    for (unsigned t = 0; t < 2000; ++t) {
      uint32_t st = ch[kRegStatus / 4];
      __asm__ volatile("dsb ld" ::: "memory");
      if (st & 1U) {
        if (st & 0xeU) {
          rc = 2; // bus error / denied / dropped
        } else {
          uint32_t d = ch[kRegRdata0 / 4];
          __asm__ volatile("dsb ld" ::: "memory");
          *outVal = (bytes >= 4) ? d : (d & ((1U << (8 * bytes)) - 1U));
          rc = 0;
        }
        break;
      }
      IODelay(2);
    }
  }
  lockLeave();
  return rc;
}

static inline int readObs8(int apid, uint8_t byteAddr, uint8_t *outVal) {
  uint32_t v = 0;
  int rc = readObs(apid, byteAddr, 1, &v);
  if (rc == 0) *outVal = (uint8_t)v;
  return rc;
}

static inline int readObsStable(int apid, uint8_t byteAddr, unsigned bytes, uint32_t *outVal) {
  uint32_t prev = 0, next = 0;
  int rc = readObs(apid, byteAddr, bytes, &prev);
  for (unsigned i = 1; !rc && i < 4; ++i) {
    rc = readObs(apid, byteAddr, bytes, &next);
    if (rc) break;
    if (next == prev) {
      *outVal = next;
      return 0;
    }
    prev = next;
  }
  return rc ? rc : 3;
}

} // namespace gaokun_spmi
