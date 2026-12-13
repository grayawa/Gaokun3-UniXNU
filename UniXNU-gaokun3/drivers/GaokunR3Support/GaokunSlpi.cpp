// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunSlpi.cpp: Qualcomm SC8280XP SLPI (Snapdragon Sensor Core, SubsysID=12)
// Stage R7.2a (rebuilt on battle-tested UniXNU-sheng/fuxi Qcom* modules):
//   - Embedded LZ4 qcslpi8280.mbn + QcomMdt + EL3 SCM PAS (0x88A00000..0x89F00000)
//   - AOSS QMP (0x0c300000) load_state="slpi" + RPMh cmd-db/RSC Active TCS1 (lcx.lvl, lmx.lvl)
//   - SMEM (0x80900000) + TCSR Mutex 3 (0x01F43000) + SMP2P (430/481) + IPCC (0x00408000, SPI 229)
//   - GLINK-SMEM (478/479/480) + QRTR ("IPCRTR") + Service 64 PD-Mapper (msm/slpi/sensor_pd)
// Gated behind boot-arg `gaokun-slpi=1` (Option 2 Console Diag first).

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "GaokunQcomBus.h"

extern "C" {
#include "qcom/QcomGlink.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomQrtr.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"

extern const uint8_t gaokun_slpi_fw_lz4[];
extern const uint32_t gaokun_slpi_fw_lz4_len;
extern const uint32_t gaokun_slpi_fw_raw_len;
struct GaokunSlpiVfsFile {
  const char *path;
  const uint8_t *data;
  uint32_t size;
};
extern const GaokunSlpiVfsFile gaokun_slpi_vfs_files[];
extern const uint32_t gaokun_slpi_vfs_count;
extern int gaokun_smmu_map_sid(uint16_t sid);
extern int gaokun_smmu_map_iova32(uint32_t iova32, uint64_t pa, uint32_t size);
extern void gaokun_orientation_set(uint8_t orient, bool userManual);
extern void gaokun_als_update(uint32_t lux, uint32_t rawCh0) __attribute__((weak_import));
void gaokun_slpi_probe(void);
void gaokun_slpi_diag_print(int sec);
}

namespace {

static constexpr uint64_t kSlpiBase   = 0x88A00000ULL; // Makena V4 uefipil.cfg & qcslpi8280.mbn PHDRs
static constexpr uint64_t kSlpiSize   = 0x01500000ULL;

static constexpr uint32_t kPasSlpi        = 12u;
static constexpr uint16_t kRemotePidSlpi  = 3u;
static constexpr uint32_t kIpccClientSlpi = 4u;
static constexpr uint16_t kItemSmp2pIn    = 481u; // qcom,smem[0] = SMP2P_INBOUND (SLPI -> APSS)
static constexpr uint16_t kItemSmp2pOut   = 430u; // qcom,smem[1] = SMP2P_OUTBOUND (APSS -> SLPI)
static constexpr uint16_t kItemCrashSlpi  = 424u;
static constexpr uint16_t kItemGlinkDesc  = 478u;
static constexpr uint16_t kItemGlinkTx    = 479u;
static constexpr uint16_t kItemGlinkRx    = 480u;
static constexpr uint32_t kGlinkFifoSz    = 0x4000u;

static constexpr uint32_t kFatal    = 1u << 0;
static constexpr uint32_t kReady    = 1u << 1;
static constexpr uint32_t kHandover = 1u << 2;

static constexpr uint32_t kEvSmp2p = 1u << 0;
static constexpr uint32_t kEvGlink = 1u << 1;

enum Stage : int {
  StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5,
  StLoadState = 6, StRails = 7, StLoaded = 8, StStarted = 9, StReady = 10,
  StGlink = 11, StQrtr = 12,
};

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

static inline uint32_t readLE32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint16_t readLE16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

// ============================================================================
// Runtime State & Diagnostics
// ============================================================================
struct SlpiDiag {
  int stage = 0;
  int err = 0;
  uint32_t itemsBits = 0;
  int32_t smp2pIn = -1;
  uint32_t ipccIrqs = 0;
  int qmpState = 0;
  uint32_t lcxIdx = 0, lmxIdx = 0;
  int64_t lastScmX0 = 0;
  uint64_t lastScmX1 = 0;
  int32_t readyMs = -1;
  uint32_t glinkVer = 0, glinkRx = 0, glinkTx = 0;
  uint32_t qrtrUp = 0, qrtrHello = 0, qrtrNode = 0, qrtrRemCnt = 0, servlocReq = 0;
  char note[96] = "";
  char qrtrSvcs[96] = "";
};
static SlpiDiag g_diag;
static int g_slpiEnabled = 0;

static QcomSmemPartition g_part;
static QcomSmp2p g_p2p;
static QcomGlink *g_glink = nullptr;
static QcomQrtr *g_qrtr = nullptr;
static QcomGlinkChannel *g_ipcrtrCh = nullptr;
static uint8_t *g_ipcrtrBuf = nullptr;
static QcomGlinkChannel *g_frpcCh = nullptr;
static uint8_t *g_frpcGlinkBuf = nullptr;
static bool g_glinkStarted = false;
static bool g_handedOver = false;
static uint32_t g_slaveBits = 0;
static volatile uint32_t g_pending = 0;

static void setStage(int s) { g_diag.stage = s; }
static void setFail(int s, int e) { g_diag.err = e; g_diag.stage = -s; }
static void setNote(const char *pfx, const char *txt) {
  snprintf(g_diag.note, sizeof(g_diag.note), "%s%s", pfx ? pfx : "", txt ? txt : "");
}

static void wake(uint32_t bits) {
  __atomic_fetch_or(&g_pending, bits, __ATOMIC_RELEASE);
  thread_wakeup((event_t)&g_pending);
}

static void slpiIpccCb(void *, uint32_t sig) {
  g_diag.ipccIrqs = g_diag.ipccIrqs + 1u;
  if (sig == QCOM_IPCC_SIGNAL_SMP2P) wake(kEvSmp2p);
  else if (sig == QCOM_IPCC_SIGNAL_GLINK_QMP) wake(kEvGlink);
}

static void kickGlink(void *) { gaokun_qcom_bus_ipcc_ring(kIpccClientSlpi, QCOM_IPCC_SIGNAL_GLINK_QMP); }
static void kickSmp2p() { gaokun_qcom_bus_ipcc_ring(kIpccClientSlpi, QCOM_IPCC_SIGNAL_SMP2P); }

static uint32_t waitEvents(uint32_t ms) {
  uint32_t bits = __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
  if (bits) return bits;
  assert_wait_timeout((event_t)&g_pending, THREAD_UNINT, ms, kMillisecondScale);
  bits = __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
  if (bits) { clear_wait(current_thread(), THREAD_AWAKENED); return bits; }
  thread_block(THREAD_CONTINUE_NULL);
  return __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
}

static int allocSmemItem(uint16_t id, uint32_t size) {
  return gaokun_qcom_bus_smem_alloc(&g_part, id, size);
}

static volatile uint8_t *findSmemItem(uint16_t id, uint32_t *size) {
  return gaokun_qcom_bus_smem_find(&g_part, id, size);
}

static void readCrashReason() {
  char txt[80];
  gaokun_qcom_bus_read_crash(kItemCrashSlpi, txt, sizeof(txt));
  if (txt[0]) {
    setNote("crash:", txt);
    printf("GaokunSLPI: CRASH REASON: %s\n", txt);
  }
}

static bool scmCallOk(uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
  return gaokun_qcom_bus_scm_pas(cmd, arginfo, a, b, c, &g_diag.lastScmX0, &g_diag.lastScmX1);
}

static void cleanToPoc(const void *start, size_t len) {
  gaokun_qcom_bus_clean_poc(start, len);
}

// Memory-backed QcomMdt reader over our LZ4-decompressed ELF buffer
struct MemBuf { const uint8_t *data; size_t len; };
static int memRead(void *ctx, uint64_t off, void *to, size_t len) {
  const MemBuf *m = static_cast<const MemBuf *>(ctx);
  if (!m || off > m->len || len > m->len - off) return -5;
  memcpy(to, m->data + off, len);
  return 0;
}

// ============================================================================
// QRTR ("IPCRTR") + Service 64 PD-Mapper for SLPI
// ============================================================================
static const QcomPdDomain kSlpiDomains[] = {
    {"msm/slpi/root_pd", 90u, nullptr},
    {"msm/slpi/sensor_pd", 90u, nullptr},
    {"msm/adsp/root_pd", 74u, nullptr},
    {"msm/cdsp/root_pd", 76u, nullptr},
};

static int qrtrSendCb(void *, const uint8_t *pkt, uint32_t len) {
  if (!g_glink || !g_ipcrtrCh) return -1;
  return (qcom_glink_send(g_glink, g_ipcrtrCh, pkt, len) == QcomGlinkOk) ? 0 : -1;
}

static void updateQrtrDiag() {
  if (!g_qrtr) return;
  g_diag.qrtrHello = g_qrtr->hello_received;
  g_diag.qrtrNode = g_qrtr->remote_node;
  g_diag.qrtrRemCnt = g_qrtr->remote_count;
  size_t pos = 0;
  g_diag.qrtrSvcs[0] = '\0';
  for (uint32_t i = 0; i < g_qrtr->remote_count && pos + 10u < sizeof(g_diag.qrtrSvcs); ++i) {
    int n = snprintf(g_diag.qrtrSvcs + pos, sizeof(g_diag.qrtrSvcs) - pos, "%s%x:%x",
                     pos ? " " : "", g_qrtr->remote[i].service, g_qrtr->remote[i].instance);
    if (n > 0) pos += (size_t)n;
  }
}

static void servlocCb(void *, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from,
                      const uint8_t *data, uint32_t len) {
  g_diag.servlocReq = g_diag.servlocReq + 1u;
  uint8_t ans[480];
  uint32_t outLen = qcom_servloc_answer(kSlpiDomains,
                                        sizeof(kSlpiDomains) / sizeof(kSlpiDomains[0]),
                                        data, len, ans, sizeof(ans));
  if (outLen) {
    (void)qcom_qrtr_send_data(q, port, node, from, ans, outLen);
  }
}

static void ipcrtrStateCb(void *, QcomGlinkChannel *, int up) {
  g_diag.qrtrUp = up ? 1u : 0u;
  if (up && g_qrtr) {
    qcom_qrtr_start(g_qrtr);
    printf("GaokunSLPI: GLINK IPCRTR UP -> QRTR HELLO sent!\n");
    if (g_diag.stage >= StGlink && g_diag.stage < StQrtr) setStage(StQrtr);
  }
}

static void ipcrtrRxCb(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
  if (!g_qrtr) return;
  (void)qcom_qrtr_receive(g_qrtr, data, len);
  updateQrtrDiag();
}

// ============================================================================
// Stage R7.2b: SSC (QMI Service 400 / 0x190) QMI + Protobuf Client
// Zero-FP, allocation-free wire implementation matching libssc / gaokun3 SSC.
// ============================================================================
static constexpr uint32_t kQmiSvcSsc        = 400u; // 0x190
static constexpr uint32_t kSscClientPort    = 2u;
static constexpr uint32_t kSscAlsPort       = 3u;
static constexpr uint16_t kSscQmiControl    = 0x0020u;
static constexpr uint16_t kSscQmiRepSmall   = 0x0021u;
static constexpr uint16_t kSscQmiRepLarge   = 0x0022u;
static constexpr uint64_t kSscSuidSentinel  = 0xABABABABABABABABULL;
static constexpr uint64_t kBuggyTcs3701AlsLo = 0xef49dfb91c177728ULL;
static constexpr uint64_t kBuggyTcs3701AlsHi = 0x57069a9c48dd76bdULL;
static constexpr uint32_t kSscMsgReqAttr    = 1u;
static constexpr uint32_t kSscMsgRspAttr    = 128u;
static constexpr uint32_t kSscMsgErrEvt     = 130u;
static constexpr uint32_t kSscMsgReqSuid    = 512u;
static constexpr uint32_t kSscMsgReqEnCont  = 513u;
static constexpr uint32_t kSscMsgReqOnChange = 514u;
static constexpr uint32_t kSscMsgRspSuid    = 768u;
static constexpr uint32_t kSscMsgRepMeas    = 1025u;
static constexpr uint32_t kFloat20HzBits    = 0x41A00000u; // IEEE-754 20.0f
static constexpr uint32_t kFloat2HzBits     = 0x40000000u; // IEEE-754 2.0f

struct SscState {
  int stage = 0;            // 0=wait_svc, 1=probe_reg, 2=probe_accel, 3=streaming
  uint32_t svcNode = 0;
  uint32_t svcPort = 0;
  uint16_t txn = 1u;
  uint32_t txCnt = 0;
  uint32_t rspCnt = 0;
  uint32_t lastQmiRes = 0;
  uint32_t indCnt = 0;
  uint32_t lastIndMsgId = 0;
  uint32_t regFound = 0;
  uint32_t accelFound = 0;
  uint64_t accelLo = 0, accelHi = 0;
  uint32_t orientFound = 0;
  uint32_t measCnt = 0;
  int32_t gx = 0, gy = 0, gz = 0; // milli-m/s^2 (1g ~= 9800)
  int32_t accuracy = 0;
  uint8_t curOrient = 0;
  uint8_t candOrient = 0;
  uint32_t candCount = 0;
  uint32_t probeTries = 0;
  uint64_t nextProbeDeadline = 0;

  // Ambient Light Sensor (TCS3701)
  uint32_t alsFound = 0;
  uint64_t alsLo = 0, alsHi = 0;
  uint32_t alsAttrSent = 0;
  uint32_t alsAttrGot = 0;
  int32_t  alsStreamType = -1;
  int32_t  alsAvail = -1;
  uint32_t alsRateBits = 0;
  char     alsName[32] = "";
  uint32_t alsEnabled = 0;
  uint32_t alsProbeTries = 0;
  uint64_t alsNextProbe = 0;
  uint32_t alsErrCnt = 0;
  uint32_t alsMeasCnt = 0;
  uint32_t alsLux = 0;
  int32_t  alsMilliLux = 0;
  uint32_t alsRaw = 0;
  int32_t  alsAcc = 0;
};
static SscState g_ssc;

static inline void putLE16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xffu);
  p[1] = (uint8_t)(v >> 8);
}
static inline void putLE32(uint8_t *p, uint32_t v) {
  putLE16(p, (uint16_t)(v & 0xffffu));
  putLE16(p + 2, (uint16_t)(v >> 16));
}
static inline void putLE64(uint8_t *p, uint64_t v) {
  putLE32(p, (uint32_t)(v & 0xffffffffu));
  putLE32(p + 4, (uint32_t)(v >> 32));
}
static inline uint64_t readLE64(const uint8_t *p) {
  return (uint64_t)readLE32(p) | ((uint64_t)readLE32(p + 4) << 32);
}

// Pure-integer IEEE-754 single-precision float -> milli-units (0.001 resolution)
static int32_t f32BitsToMilli(uint32_t bits) {
  uint32_t expRaw = (bits >> 23) & 0xffu;
  uint32_t frac = bits & 0x7fffffu;
  if (expRaw == 0u || expRaw == 0xffu) return 0;
  int exp = (int)expRaw - 127;
  uint64_t mant = (uint64_t)(frac | 0x800000u) * 1000ULL;
  int shift = 23 - exp;
  uint64_t mag = 0;
  if (shift >= 64) mag = 0;
  else if (shift >= 0) mag = mant >> shift;
  else if (-shift < 24) mag = mant << (-shift);
  else mag = 100000000ULL;
  if (mag > 100000000ULL) mag = 100000000ULL;
  int32_t v = (int32_t)mag;
  return (bits & 0x80000000u) ? -v : v;
}

static size_t pbPutVarint(uint8_t *dst, size_t cap, uint64_t v) {
  size_t n = 0;
  do {
    if (n >= cap) return 0;
    uint8_t b = (uint8_t)(v & 0x7fu);
    v >>= 7;
    if (v) b |= 0x80u;
    dst[n++] = b;
  } while (v);
  return n;
}

static bool pbGetVarint(const uint8_t *buf, size_t len, size_t &pos, uint64_t &out) {
  out = 0;
  unsigned shift = 0;
  while (pos < len && shift < 64u) {
    uint8_t b = buf[pos++];
    out |= (uint64_t)(b & 0x7fu) << shift;
    if (!(b & 0x80u)) return true;
    shift += 7u;
  }
  return false;
}

static bool pbSkipField(const uint8_t *buf, size_t len, size_t &pos, uint32_t wire) {
  uint64_t v = 0;
  switch (wire) {
    case 0: return pbGetVarint(buf, len, pos, v);
    case 1: if (pos + 8u > len) return false; pos += 8u; return true;
    case 2: if (!pbGetVarint(buf, len, pos, v) || v > len - pos) return false; pos += (size_t)v; return true;
    case 5: if (pos + 4u > len) return false; pos += 4u; return true;
    default: return false;
  }
}

static bool pbParseUid(const uint8_t *buf, size_t len, uint64_t &lo, uint64_t &hi) {
  size_t pos = 0;
  bool hasLo = false, hasHi = false;
  while (pos < len) {
    uint64_t tag = 0;
    if (!pbGetVarint(buf, len, pos, tag)) return false;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 1u && wire == 1u && pos + 8u <= len) { lo = readLE64(buf + pos); pos += 8u; hasLo = true; }
    else if (fld == 2u && wire == 1u && pos + 8u <= len) { hi = readLE64(buf + pos); pos += 8u; hasHi = true; }
    else if (!pbSkipField(buf, len, pos, wire)) return false;
  }
  return hasLo && hasHi;
}

static bool sscSendControl(uint32_t srcPort, uint64_t uidLo, uint64_t uidHi, uint32_t msgId,
                           const uint8_t *subMsg, size_t subLen) {
  if (!g_qrtr || !g_ssc.svcPort) return false;
  uint8_t pb[256];
  size_t p = 0;
  // field 1: SscUid (tag 0x0a, len 18)
  pb[p++] = 0x0au; pb[p++] = 18u;
  pb[p++] = 0x09u; putLE64(pb + p, uidLo); p += 8u;
  pb[p++] = 0x11u; putLE64(pb + p, uidHi); p += 8u;
  // field 2: msg_id fixed32 (tag 0x15)
  pb[p++] = 0x15u; putLE32(pb + p, msgId); p += 4u;
  // field 3: SscClientConfig { processor=1 (0x08 0x01), suspend_mode=0 (0x10 0x00) }
  pb[p++] = 0x1au; pb[p++] = 4u;
  pb[p++] = 0x08u; pb[p++] = 0x01u;
  pb[p++] = 0x10u; pb[p++] = 0x00u;
  // field 4: SscClientRequestBody { optional bytes msg = 2 (tag 0x12) }
  uint8_t body[160];
  size_t blen = 0;
  if (subMsg && subLen > 0) {
    if (subLen + 8u > sizeof(body)) return false;
    body[blen++] = 0x12u;
    size_t vn = pbPutVarint(body + blen, sizeof(body) - blen, subLen);
    if (!vn) return false;
    blen += vn;
    memcpy(body + blen, subMsg, subLen);
    blen += subLen;
  }
  pb[p++] = 0x22u;
  size_t bn = pbPutVarint(pb + p, sizeof(pb) - p, blen);
  if (!bn || p + bn + blen > sizeof(pb)) return false;
  p += bn;
  if (blen) { memcpy(pb + p, body, blen); p += blen; }

  // QMI Control SDU: 7B header + TLV 0x01 ([u16 pb_len][pb]) + TLV 0x10 ([u8 0x00])
  uint8_t sdu[320];
  size_t tlvLen = (3u + 2u + p) + (3u + 1u);
  if (QCOM_QMI_HEADER + tlvLen > sizeof(sdu)) return false;
  uint16_t txn = g_ssc.txn++;
  if (!g_ssc.txn) g_ssc.txn = 1u;
  sdu[0] = QCOM_QMI_REQUEST;
  putLE16(sdu + 1, txn);
  putLE16(sdu + 3, kSscQmiControl);
  putLE16(sdu + 5, (uint16_t)tlvLen);
  size_t off = QCOM_QMI_HEADER;
  sdu[off++] = 0x01u; putLE16(sdu + off, (uint16_t)(p + 2u)); off += 2u;
  putLE16(sdu + off, (uint16_t)p); off += 2u;
  memcpy(sdu + off, pb, p); off += p;
  sdu[off++] = 0x10u; putLE16(sdu + off, 1u); off += 2u;
  sdu[off++] = 0x00u; // REPORT_TYPE_SMALL

  int rc = qcom_qrtr_send_data(g_qrtr, srcPort, g_ssc.svcNode, g_ssc.svcPort, sdu, (uint32_t)off);
  if (rc == 0) g_ssc.txCnt++;
  return rc == 0;
}

static bool sscSendSuidLookup(const char *dataType, bool defaultOnly) {
  uint8_t sub[64];
  size_t slen = strlen(dataType);
  if (slen + 8u > sizeof(sub)) return false;
  size_t p = 0;
  sub[p++] = 0x0au; // field 1: string data_type
  p += pbPutVarint(sub + p, sizeof(sub) - p, slen);
  memcpy(sub + p, dataType, slen); p += slen;
  sub[p++] = 0x18u; // field 3: optional bool default_only (proto2 default is true!)
  sub[p++] = defaultOnly ? 0x01u : 0x00u;
  return sscSendControl(kSscClientPort, kSscSuidSentinel, kSscSuidSentinel, kSscMsgReqSuid, sub, p);
}

static bool sscSendEnableAccel(uint64_t lo, uint64_t hi) {
  uint8_t sub[8];
  sub[0] = 0x0du; // field 1: float sample_rate
  putLE32(sub + 1, kFloat20HzBits);
  return sscSendControl(kSscClientPort, lo, hi, kSscMsgReqEnCont, sub, 5u);
}

static bool sscSendAlsAttrReq(uint64_t lo, uint64_t hi) {
  return sscSendControl(kSscAlsPort, lo, hi, kSscMsgReqAttr, nullptr, 0u);
}

static bool sscSendEnableAlsOnChange(uint64_t lo, uint64_t hi) {
  return sscSendControl(kSscAlsPort, lo, hi, kSscMsgReqOnChange, nullptr, 0u);
}

static bool sscSendEnableAlsCont(uint64_t lo, uint64_t hi, uint32_t rateBits) {
  uint8_t sub[8];
  sub[0] = 0x0du; // field 1: float sample_rate
  putLE32(sub + 1, rateBits);
  return sscSendControl(kSscAlsPort, lo, hi, kSscMsgReqEnCont, sub, 5u);
}

static void sscFeedGravityOrientation(int32_t gx, int32_t gy, int32_t gz) {
  int32_t ax = gx < 0 ? -gx : gx;
  int32_t ay = gy < 0 ? -gy : gy;
  int32_t az = gz < 0 ? -gz : gz;
  // Flat on table (|gz| > ~8.3 m/s^2) -> hold current orientation
  if (az > 8300) { g_ssc.candCount = 0; return; }
  // Require clear dominant axis (> ~5.2 m/s^2, ~32 deg tilt)
  uint8_t cand = 0;
  if (ay > ax + 1500 && ay > 5200) {
    cand = (gy > 0) ? 1u : 2u; // Portrait (1) vs UpsideDown (2)
  } else if (ax > ay + 1500 && ax > 5200) {
    cand = (gx > 0) ? 3u : 4u; // LandscapeLeft (3) vs LandscapeRight (4)
  } else {
    g_ssc.candCount = 0;
    return;
  }
  if (cand == g_ssc.curOrient) { g_ssc.candCount = 0; return; }
  if (cand == g_ssc.candOrient) {
    g_ssc.candCount++;
    if (g_ssc.candCount >= 6u) { // ~300 ms at 20 Hz
      g_ssc.curOrient = cand;
      g_ssc.candCount = 0;
      gaokun_orientation_set(cand, false);
    }
  } else {
    g_ssc.candOrient = cand;
    g_ssc.candCount = 1u;
  }
}

static void sscHandleSuidResponse(const uint8_t *buf, size_t len) {
  size_t pos = 0;
  const char *dt = nullptr;
  size_t dtLen = 0;
  uint64_t firstLo = 0, firstHi = 0;
  uint64_t uidsLo[4] = {}, uidsHi[4] = {};
  uint32_t uidCnt = 0;
  while (pos < len) {
    uint64_t tag = 0;
    if (!pbGetVarint(buf, len, pos, tag)) break;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 1u && wire == 2u) {
      uint64_t sl = 0;
      if (!pbGetVarint(buf, len, pos, sl) || sl > len - pos) break;
      dt = reinterpret_cast<const char *>(buf + pos);
      dtLen = (size_t)sl;
      pos += (size_t)sl;
    } else if (fld == 2u && wire == 2u) {
      uint64_t ul = 0;
      if (!pbGetVarint(buf, len, pos, ul) || ul > len - pos) break;
      uint64_t lo = 0, hi = 0;
      if (pbParseUid(buf + pos, (size_t)ul, lo, hi)) {
        if (uidCnt == 0) { firstLo = lo; firstHi = hi; }
        if (uidCnt < 4u) { uidsLo[uidCnt] = lo; uidsHi[uidCnt] = hi; }
        uidCnt++;
      }
      pos += (size_t)ul;
    } else if (!pbSkipField(buf, len, pos, wire)) {
      break;
    }
  }
  if (!dt || !dtLen) return;
  char name[32];
  size_t cn = dtLen < sizeof(name) - 1u ? dtLen : sizeof(name) - 1u;
  memcpy(name, dt, cn);
  name[cn] = '\0';
  if (strcmp(name, "ambient_light") != 0 || uidCnt > 0 || g_ssc.alsProbeTries <= 3u) {
    printf("GaokunSLPI: SSC SUID(\"%s\") -> %u uid(s) first=%016llx:%016llx\n",
           name, uidCnt, firstLo, firstHi);
  }
  if (strcmp(name, "ambient_light") == 0 && uidCnt > 1u) {
    for (uint32_t i = 0; i < uidCnt && i < 4u; ++i) {
      printf("GaokunSLPI: SSC SUID(\"ambient_light\")[%u] = %016llx:%016llx\n",
             i, uidsLo[i], uidsHi[i]);
    }
  }
  if (strcmp(name, "registry") == 0) {
    g_ssc.regFound = uidCnt ? uidCnt : 1u;
    if (g_ssc.stage < 2) { g_ssc.stage = 2; g_ssc.nextProbeDeadline = 0; }
  } else if (strcmp(name, "accel") == 0 && uidCnt > 0) {
    g_ssc.accelFound = uidCnt;
    g_ssc.accelLo = firstLo;
    g_ssc.accelHi = firstHi;
    if (g_ssc.stage < 3) {
      g_ssc.stage = 3;
      (void)sscSendEnableAccel(firstLo, firstHi);
      printf("GaokunSLPI: SSC EnableContinuous(accel, 20Hz) sent!\n");
    }
  } else if (strcmp(name, "device_orient") == 0 && uidCnt > 0) {
    g_ssc.orientFound = uidCnt;
  } else if (strcmp(name, "ambient_light") == 0 && uidCnt > 0) {
    uint64_t pickLo = 0, pickHi = 0;
    bool picked = false;
    for (uint32_t i = 0; i < uidCnt && i < 4u; ++i) {
      if (uidsLo[i] == kBuggyTcs3701AlsLo && uidsHi[i] == kBuggyTcs3701AlsHi) continue;
      pickLo = uidsLo[i];
      pickHi = uidsHi[i];
      picked = true;
      break;
    }
    if (picked) {
      g_ssc.alsFound = uidCnt;
      g_ssc.alsLo = pickLo;
      g_ssc.alsHi = pickHi;
    } else {
      printf("GaokunSLPI: SSC ALS only buggy SUID returned, skipping enable & retrying\n");
    }
  }
}

static void sscParseFloatSample(const uint8_t *buf, size_t len, int32_t *vals, int maxVals, int &nvals, int32_t &acc) {
  size_t pos = 0;
  nvals = 0;
  acc = 0;
  while (pos < len) {
    uint64_t tag = 0;
    if (!pbGetVarint(buf, len, pos, tag)) break;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 1u && wire == 5u && pos + 4u <= len) {
      if (nvals < maxVals) vals[nvals++] = f32BitsToMilli(readLE32(buf + pos));
      pos += 4u;
    } else if (fld == 1u && wire == 2u) {
      uint64_t pl = 0;
      if (!pbGetVarint(buf, len, pos, pl) || pl > len - pos) break;
      for (size_t k = 0; k + 4u <= (size_t)pl && nvals < maxVals; k += 4u) {
        vals[nvals++] = f32BitsToMilli(readLE32(buf + pos + k));
      }
      pos += (size_t)pl;
    } else if (fld == 2u && wire == 0u) {
      uint64_t v = 0;
      if (!pbGetVarint(buf, len, pos, v)) break;
      acc = (int32_t)v;
    } else if (!pbSkipField(buf, len, pos, wire)) {
      break;
    }
  }
}

static void sscHandleAccelMeas(const uint8_t *buf, size_t len) {
  int32_t vals[3] = {0, 0, 0};
  int nvals = 0;
  int32_t acc = 0;
  sscParseFloatSample(buf, len, vals, 3, nvals, acc);
  if (nvals >= 3) {
    g_ssc.gx = vals[0];
    g_ssc.gy = vals[1];
    g_ssc.gz = vals[2];
    g_ssc.accuracy = acc;
    g_ssc.measCnt++;
    if (g_ssc.measCnt <= 3u) {
      printf("GaokunSLPI: SSC ACCEL #%u g=(%d,%d,%d)m/s2*1e3 acc=%d\n",
             g_ssc.measCnt, vals[0], vals[1], vals[2], acc);
    }
    sscFeedGravityOrientation(vals[0], vals[1], vals[2]);
  }
}

static void sscHandleAlsAttrData(int32_t attrId, const uint8_t *dbuf, size_t dlen) {
  size_t pos = 0;
  while (pos < dlen) {
    uint64_t tag = 0;
    if (!pbGetVarint(dbuf, dlen, pos, tag)) break;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 2u && wire == 2u) {
      uint64_t sl = 0;
      if (!pbGetVarint(dbuf, dlen, pos, sl) || sl > dlen - pos) break;
      if (attrId == 0 && sl > 0) {
        size_t n = (size_t)sl < sizeof(g_ssc.alsName) - 1u ? (size_t)sl : sizeof(g_ssc.alsName) - 1u;
        memcpy(g_ssc.alsName, dbuf + pos, n);
        g_ssc.alsName[n] = '\0';
      }
      pos += (size_t)sl;
    } else if (fld == 3u && wire == 5u && pos + 4u <= dlen) {
      uint32_t fbits = readLE32(dbuf + pos);
      if (attrId == 6 && (!g_ssc.alsRateBits || fbits == kFloat2HzBits)) g_ssc.alsRateBits = fbits;
      pos += 4u;
    } else if (fld == 4u && (wire == 0u || wire == 1u)) {
      int32_t ival = 0;
      if (wire == 0u) {
        uint64_t v = 0;
        if (!pbGetVarint(dbuf, dlen, pos, v)) break;
        ival = (int32_t)((v >> 1) ^ (uint64_t)(-(int64_t)(v & 1u)));
      } else {
        if (pos + 8u > dlen) break;
        ival = (int32_t)readLE64(dbuf + pos);
        pos += 8u;
      }
      if (attrId == 16) g_ssc.alsStreamType = ival;
    } else if (fld == 5u && wire == 0u) {
      uint64_t b = 0;
      if (!pbGetVarint(dbuf, dlen, pos, b)) break;
      if (attrId == 3) g_ssc.alsAvail = (b != 0u) ? 1 : 0;
    } else if (!pbSkipField(dbuf, dlen, pos, wire)) {
      break;
    }
  }
}

static void sscHandleAlsAttr(const uint8_t *buf, size_t len) {
  size_t pos = 0;
  while (pos < len) {
    uint64_t tag = 0;
    if (!pbGetVarint(buf, len, pos, tag)) break;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 1u && wire == 2u) {
      uint64_t al = 0;
      if (!pbGetVarint(buf, len, pos, al) || al > len - pos) break;
      const uint8_t *ab = buf + pos;
      size_t apos = 0, alen = (size_t)al;
      int32_t attrId = -1;
      const uint8_t *vbuf = nullptr;
      size_t vlen = 0;
      while (apos < alen) {
        uint64_t atag = 0;
        if (!pbGetVarint(ab, alen, apos, atag)) break;
        uint32_t af = (uint32_t)(atag >> 3), aw = (uint32_t)(atag & 7u);
        if (af == 1u && aw == 0u) {
          uint64_t idv = 0;
          if (!pbGetVarint(ab, alen, apos, idv)) break;
          attrId = (int32_t)idv;
        } else if (af == 2u && aw == 2u) {
          uint64_t vl = 0;
          if (!pbGetVarint(ab, alen, apos, vl) || vl > alen - apos) break;
          vbuf = ab + apos; vlen = (size_t)vl; apos += (size_t)vl;
        } else if (!pbSkipField(ab, alen, apos, aw)) break;
      }
      if (attrId >= 0 && vbuf && vlen > 0) {
        size_t vp = 0;
        while (vp < vlen) {
          uint64_t vtag = 0;
          if (!pbGetVarint(vbuf, vlen, vp, vtag)) break;
          uint32_t vf = (uint32_t)(vtag >> 3), vw = (uint32_t)(vtag & 7u);
          if (vf == 1u && vw == 2u) {
            uint64_t dl = 0;
            if (!pbGetVarint(vbuf, vlen, vp, dl) || dl > vlen - vp) break;
            sscHandleAlsAttrData(attrId, vbuf + vp, (size_t)dl);
            vp += (size_t)dl;
          } else if (!pbSkipField(vbuf, vlen, vp, vw)) break;
        }
      }
      pos += (size_t)al;
    } else if (!pbSkipField(buf, len, pos, wire)) {
      break;
    }
  }
  g_ssc.alsAttrGot = 1u;
  int32_t rateMHz = g_ssc.alsRateBits ? f32BitsToMilli(g_ssc.alsRateBits) : 0;
  printf("GaokunSLPI: SSC ALS ATTR name=\"%s\" avail=%d stype=%d rate=%d mHz (0x%08x)\n",
         g_ssc.alsName[0] ? g_ssc.alsName : "-",
         g_ssc.alsAvail, g_ssc.alsStreamType, rateMHz, g_ssc.alsRateBits);

  unsigned alsMode = 0;
  PE_parse_boot_argn("gaokun-als-mode", &alsMode, sizeof(alsMode));
  if (alsMode == 2u || g_ssc.alsEnabled) return;

  if (alsMode == 1u || g_ssc.alsStreamType == 0) {
    uint32_t rateBits = g_ssc.alsRateBits ? g_ssc.alsRateBits : kFloat2HzBits;
    g_ssc.alsEnabled = 1u;
    (void)sscSendEnableAlsCont(g_ssc.alsLo, g_ssc.alsHi, rateBits);
    printf("GaokunSLPI: SSC EnableContinuous(ambient_light, rate=%d mHz) sent on port 3!\n",
           f32BitsToMilli(rateBits));
  } else {
    if (g_ssc.alsLo == kBuggyTcs3701AlsLo && g_ssc.alsHi == kBuggyTcs3701AlsHi) {
      printf("GaokunSLPI: SSC ALS refusing buggy ON_CHANGE SUID\n");
      return;
    }
    g_ssc.alsEnabled = 2u;
    (void)sscSendEnableAlsOnChange(g_ssc.alsLo, g_ssc.alsHi);
    printf("GaokunSLPI: SSC EnableOnChange(ambient_light) sent on port 3!\n");
  }
}

static void sscHandleAlsMeas(const uint8_t *buf, size_t len) {
  int32_t vals[2] = {0, 0};
  int nvals = 0;
  int32_t acc = 0;
  sscParseFloatSample(buf, len, vals, 2, nvals, acc);
  if (nvals >= 1) {
    int32_t milliLux = vals[0];
    uint32_t lux = (milliLux > 0) ? (uint32_t)(milliLux / 1000) : 0u;
    if (lux > 100000u) lux = 100000u;
    uint32_t raw = (nvals >= 2 && vals[1] > 0) ? (uint32_t)(vals[1] / 1000) : (lux * 4u);
    g_ssc.alsMilliLux = milliLux;
    g_ssc.alsLux = lux;
    g_ssc.alsRaw = raw;
    g_ssc.alsAcc = acc;
    g_ssc.alsMeasCnt++;
    if (g_ssc.alsMeasCnt <= 5u) {
      printf("GaokunSLPI: SSC ALS #%u lux=%u (%d mLux) raw=%u acc=%d\n",
             g_ssc.alsMeasCnt, lux, milliLux, raw, acc);
    }
    if (gaokun_als_update) gaokun_als_update(lux, raw);
  }
}

static void sscParseClientResponse(const uint8_t *buf, size_t len) {
  size_t pos = 0;
  uint64_t uidLo = 0, uidHi = 0;
  while (pos < len) {
    uint64_t tag = 0;
    if (!pbGetVarint(buf, len, pos, tag)) break;
    uint32_t fld = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
    if (fld == 1u && wire == 2u) {
      uint64_t ul = 0;
      if (!pbGetVarint(buf, len, pos, ul) || ul > len - pos) break;
      (void)pbParseUid(buf + pos, (size_t)ul, uidLo, uidHi);
      pos += (size_t)ul;
    } else if (fld == 2u && wire == 2u) {
      uint64_t bl = 0;
      if (!pbGetVarint(buf, len, pos, bl) || bl > len - pos) break;
      const uint8_t *bb = buf + pos;
      size_t bpos = 0, blen = (size_t)bl;
      uint32_t msgId = 0;
      const uint8_t *payload = nullptr;
      size_t payLen = 0;
      while (bpos < blen) {
        uint64_t btag = 0;
        if (!pbGetVarint(bb, blen, bpos, btag)) break;
        uint32_t bf = (uint32_t)(btag >> 3), bw = (uint32_t)(btag & 7u);
        if (bf == 1u && bw == 5u && bpos + 4u <= blen) { msgId = readLE32(bb + bpos); bpos += 4u; }
        else if (bf == 3u && bw == 2u) {
          uint64_t ml = 0;
          if (!pbGetVarint(bb, blen, bpos, ml) || ml > blen - bpos) break;
          payload = bb + bpos; payLen = (size_t)ml; bpos += (size_t)ml;
        } else if (!pbSkipField(bb, blen, bpos, bw)) break;
      }
      g_ssc.lastIndMsgId = msgId;
      if (msgId == kSscMsgRspSuid && payload) {
        sscHandleSuidResponse(payload, payLen);
      } else if (msgId == kSscMsgRspAttr && payload && g_ssc.alsFound &&
                 uidLo == g_ssc.alsLo && uidHi == g_ssc.alsHi) {
        sscHandleAlsAttr(payload, payLen);
      } else if (msgId == kSscMsgErrEvt && payload) {
        g_ssc.alsErrCnt++;
        if (g_ssc.alsErrCnt <= 5u) {
          uint64_t errCode = 0;
          size_t epos = 0;
          uint64_t etag = 0;
          if (pbGetVarint(payload, payLen, epos, etag) && (etag >> 3) == 1u && (etag & 7u) == 0u) {
            (void)pbGetVarint(payload, payLen, epos, errCode);
          }
          printf("GaokunSLPI: SSC ERROR_EVENT err=%llu uid=%016llx:%016llx\n",
                 errCode, uidLo, uidHi);
        }
      } else if (msgId == kSscMsgRepMeas && payload &&
                 uidLo == g_ssc.accelLo && uidHi == g_ssc.accelHi) {
        sscHandleAccelMeas(payload, payLen);
      } else if (msgId == kSscMsgRepMeas && payload && g_ssc.alsFound &&
                 uidLo == g_ssc.alsLo && uidHi == g_ssc.alsHi) {
        sscHandleAlsMeas(payload, payLen);
      }
      pos += (size_t)bl;
    } else if (!pbSkipField(buf, len, pos, wire)) {
      break;
    }
  }
}

static void sscRxCb(void *, QcomQrtr *, uint32_t, uint32_t, uint32_t,
                    const uint8_t *data, uint32_t len) {
  QcomQmiMessage m;
  if (qcom_qmi_parse(data, len, &m) != 0) return;
  if (m.type == QCOM_QMI_RESPONSE) {
    g_ssc.rspCnt++;
    uint32_t sz = 0;
    const uint8_t *res = qcom_qmi_tlv(&m, 0x02u, &sz);
    if (res && sz >= 4u) g_ssc.lastQmiRes = readLE32(res);
    return;
  }
  if (m.type == QCOM_QMI_INDICATION &&
      (m.message == kSscQmiRepSmall || m.message == kSscQmiRepLarge)) {
    g_ssc.indCnt++;
    uint32_t sz = 0;
    const uint8_t *val = qcom_qmi_tlv(&m, 0x02u, &sz);
    if (val && sz >= 2u) {
      uint16_t pbLen = readLE16(val);
      if ((uint32_t)pbLen + 2u <= sz) {
        sscParseClientResponse(val + 2u, pbLen);
      }
    }
  }
}

static void sscStep() {
  if (!g_qrtr || !g_qrtr->hello_received) return;
  if (g_ssc.stage == 0) {
    int idx = qcom_qrtr_find_remote(g_qrtr, kQmiSvcSsc);
    if (idx < 0) return;
    g_ssc.svcNode = g_qrtr->remote[idx].node;
    g_ssc.svcPort = g_qrtr->remote[idx].port;
    g_ssc.stage = 1;
    g_ssc.nextProbeDeadline = 0;
    printf("GaokunSLPI: Found QMI_SERVICE_SSC (0x190) at node=%u port=%u\n",
           g_ssc.svcNode, g_ssc.svcPort);
  }
  if (g_ssc.stage == 1 || g_ssc.stage == 2) {
    uint64_t now = mach_absolute_time();
    if (g_ssc.nextProbeDeadline && now < g_ssc.nextProbeDeadline) return;
    clock_interval_to_deadline(2000u, kMillisecondScale, &g_ssc.nextProbeDeadline);
    g_ssc.probeTries++;
    if (g_ssc.stage == 1) {
      (void)sscSendSuidLookup("registry", false);
      // Also probe "accel" starting from try 2 so we see immediately if sensors are ready
      if (g_ssc.probeTries >= 2u) (void)sscSendSuidLookup("accel", true);
    } else if (g_ssc.stage == 2) {
      (void)sscSendSuidLookup("accel", true);
      if ((g_ssc.probeTries & 1u) == 1u) (void)sscSendSuidLookup("device_orient", true);
    }
  }
  if (g_ssc.stage >= 3 && g_ssc.measCnt >= 3u && !g_ssc.alsFound && g_ssc.alsProbeTries < 120u) {
    uint64_t now = mach_absolute_time();
    if (!g_ssc.alsNextProbe || now >= g_ssc.alsNextProbe) {
      clock_interval_to_deadline(2000u, kMillisecondScale, &g_ssc.alsNextProbe);
      g_ssc.alsProbeTries++;
      (void)sscSendSuidLookup("ambient_light", false);
    }
  }
  if (g_ssc.alsFound && !g_ssc.alsAttrSent) {
    g_ssc.alsAttrSent = 1u;
    (void)sscSendAlsAttrReq(g_ssc.alsLo, g_ssc.alsHi);
    printf("GaokunSLPI: SSC GetAttributes(ambient_light) sent on port 3!\n");
  }
}

// ============================================================================
// Stage R7.2b: FastRPC ("fastrpcglink-apps-dsp") Reverse Tunnel + apps_std VFS
// Matches Linux drivers/misc/fastrpc.c (compute-cb@1, SID 0x0521, sid_pos=32)
// and linux-msm/hexagonrpc (adsp_default_listener + adsp_listener_next2).
// ============================================================================
static constexpr uint16_t kFrpcSmmuSid       = 0x0521u; // sc8280xp.dtsi compute-cb@1
static constexpr uint64_t kFrpcSidOffset     = 1ULL << 32; // reg=<1>, sid_pos=32
static constexpr uint32_t kFrpcPdSensors     = 2u;      // SENSORS_PD
static constexpr int32_t  kFrpcClientId      = 100;
static constexpr uint32_t kFrpcHandleRemCtl  = 0u;
static constexpr uint32_t kFrpcHandleInit    = 1u;
static constexpr uint32_t kFrpcHandleListen  = 3u;
static constexpr uint64_t kFrpcPdNotifyCtx   = 0xABCDABCDULL;
static constexpr uint32_t kFrpcDmaBytes      = 65536u;
static constexpr uint32_t kFrpcOutBufCap     = 49152u;
static constexpr uint32_t kFrpcInBufCap      = 4096u;
static constexpr uint32_t kFrpcMaxFds        = 32u;

static constexpr uint32_t kAeeSuccess        = 0u;
static constexpr uint32_t kAeeEFailed        = 1u;
static constexpr uint32_t kAeeEBadParm       = 14u;
static constexpr uint32_t kAeeEUnsupported   = 20u;

struct FrpcMsg {
  int32_t  client_id;
  int32_t  tid;
  uint64_t ctx;
  uint32_t handle;
  uint32_t sc;
  uint64_t addr;
  uint64_t size;
};
static_assert(sizeof(FrpcMsg) == 40, "fastrpc_msg size");

struct FrpcRemoteBuf { uint64_t pv; uint64_t len; };
struct FrpcInvokeBuf { uint32_t num; uint32_t pgidx; };
struct FrpcPhyPage   { uint64_t addr; uint64_t size; };
static_assert(sizeof(FrpcRemoteBuf) == 16 && sizeof(FrpcInvokeBuf) == 8 && sizeof(FrpcPhyPage) == 16, "fastrpc meta");

struct FrpcIoBuf {
  const uint8_t *p;
  uint32_t s;
};

struct FrpcFd {
  bool used = false;
  bool isDir = false;
  int fileIdx = -1;
  uint32_t pos = 0;
  char dirPath[160] = "";
  uint32_t dirIdx = 0;
};

enum FrpcStage : int {
  FrpcWaitCh = 0,
  FrpcAttachSent = 1,
  FrpcOpenDefSent = 2,
  FrpcRegDefSent = 3,
  FrpcInit2Sent = 4,
  FrpcNext2Sent = 5,
  FrpcFailed = -1,
};

struct FrpcState {
  int stage = FrpcWaitCh;
  int chUp = 0;
  int smmuRc = 0;
  int lastErr = 0;
  uint32_t rxCnt = 0;
  uint32_t txCnt = 0;
  uint32_t revCalls = 0;
  uint32_t openOk = 0, openFail = 0, readCnt = 0, dirCnt = 0, statCnt = 0;
  char lastPath[64] = "";

  IOBufferMemoryDescriptor *dmaDesc = nullptr;
  uint8_t *dmaVa = nullptr;
  uint64_t dmaPa = 0;
  uint64_t dmaAddr = 0;

  uint8_t *outEnc = nullptr; // encoded outbufs for next2
  uint8_t *inEnc = nullptr;  // received encoded inbufs from next2
  uint8_t *readScratch = nullptr;

  bool pendingTx = false;
  FrpcMsg pendingMsg = {};
  uint32_t curMsgSize = 0;
  uint32_t curOutOff[4] = {};
  uint32_t curOutLen[4] = {};
  uint32_t curInBufs = 0;
  uint32_t curOutBufs = 0;
  uint64_t curCtx = 0;
  uint32_t ctxSeq = 1u;

  volatile bool rspReady = false;
  int32_t rspRetval = 0;

  uint32_t defHdl = 0;
  uint32_t nextRctx = 0;
  uint32_t nextRes = 0xffffffffu;
  uint32_t nextOutEncLen = 0;

  FrpcFd fds[kFrpcMaxFds];
};
static FrpcState g_frpc;

static inline uint32_t frpcAlign(uint32_t v, uint32_t a) {
  return (v + a - 1u) & ~(a - 1u);
}

static void frpcRecordPath(const char *p) {
  if (!p) return;
  size_t len = strlen(p);
  const char *tail = (len > 48u) ? (p + len - 48u) : p;
  snprintf(g_frpc.lastPath, sizeof(g_frpc.lastPath), "%s", tail);
}

// Normalize path: strip all '\r', resolve relative against baseDir, canonicalize /system/vendor & /mnt/vendor/persist, resolve . and ..
static bool vfsNormalizePath(const char *baseDir, const char *rawPath, char *out, size_t outCap) {
  if (!rawPath || outCap < 4u) return false;
  char tmp[256];
  size_t tp = 0;
  // Strip CR and copy baseDir if relative
  auto appendClean = [&](const char *s) {
    for (size_t i = 0; s && s[i] && tp + 2u < sizeof(tmp); ++i) {
      if (s[i] == '\r') continue;
      tmp[tp++] = s[i];
    }
  };
  const char *p = rawPath;
  while (*p == '\r') ++p;
  if (*p != '/') {
    if (baseDir && baseDir[0]) {
      appendClean(baseDir);
      if (tp > 0 && tmp[tp - 1] != '/' && tp + 2u < sizeof(tmp)) tmp[tp++] = '/';
    } else {
      tmp[tp++] = '/';
    }
  }
  appendClean(p);
  tmp[tp] = '\0';

  // Split segments and resolve '.' / '..'
  const char *segs[24];
  size_t segLen[24];
  size_t nSeg = 0;
  size_t i = 0;
  while (tmp[i]) {
    while (tmp[i] == '/') ++i;
    if (!tmp[i]) break;
    size_t start = i;
    while (tmp[i] && tmp[i] != '/') ++i;
    size_t len = i - start;
    if (len == 1u && tmp[start] == '.') continue;
    if (len == 2u && tmp[start] == '.' && tmp[start + 1] == '.') {
      if (nSeg > 0) --nSeg;
      continue;
    }
    if (nSeg < 24u) {
      segs[nSeg] = tmp + start;
      segLen[nSeg] = len;
      nSeg++;
    }
  }
  // Canonicalize /system/vendor/... -> /vendor/... and /mnt/vendor/persist/... -> /persist/...
  size_t drop = 0;
  if (nSeg >= 2u && segLen[0] == 6u && memcmp(segs[0], "system", 6) == 0 &&
      segLen[1] == 6u && memcmp(segs[1], "vendor", 6) == 0) {
    drop = 1u;
  } else if (nSeg >= 3u && segLen[0] == 3u && memcmp(segs[0], "mnt", 3) == 0 &&
             segLen[1] == 6u && memcmp(segs[1], "vendor", 6) == 0 &&
             segLen[2] == 7u && memcmp(segs[2], "persist", 7) == 0) {
    drop = 2u;
  }

  size_t op = 0;
  if (drop >= nSeg) {
    out[0] = '/'; out[1] = '\0';
    return true;
  }
  for (size_t k = drop; k < nSeg; ++k) {
    if (op + 1u + segLen[k] + 1u > outCap) return false;
    out[op++] = '/';
    memcpy(out + op, segs[k], segLen[k]);
    op += segLen[k];
  }
  out[op] = '\0';
  return true;
}

static int vfsFindFile(const char *normPath) {
  for (uint32_t i = 0; i < gaokun_slpi_vfs_count; ++i) {
    if (strcmp(gaokun_slpi_vfs_files[i].path, normPath) == 0) return (int)i;
  }
  return -1;
}

static bool vfsDirExists(const char *normPath) {
  if (strcmp(normPath, "/") == 0) return true;
  size_t len = strlen(normPath);
  for (uint32_t i = 0; i < gaokun_slpi_vfs_count; ++i) {
    const char *fp = gaokun_slpi_vfs_files[i].path;
    if (strncmp(fp, normPath, len) == 0 && fp[len] == '/') return true;
  }
  return false;
}

static int frpcAllocFd() {
  for (uint32_t i = 1u; i < kFrpcMaxFds; ++i) {
    if (!g_frpc.fds[i].used) {
      g_frpc.fds[i] = FrpcFd{};
      g_frpc.fds[i].used = true;
      return (int)i;
    }
  }
  return -1;
}

static bool frpcReaddirNext(FrpcFd &d, char *outName, size_t outCap) {
  outName[0] = '\0';
  bool isRoot = (strcmp(d.dirPath, "/") == 0);
  size_t baseLen = isRoot ? 1u : strlen(d.dirPath);
  while (d.dirIdx < gaokun_slpi_vfs_count) {
    uint32_t cur = d.dirIdx++;
    const char *fp = gaokun_slpi_vfs_files[cur].path;
    const char *child = nullptr;
    if (isRoot) {
      if (fp[0] == '/' && fp[1]) child = fp + 1;
    } else if (strncmp(fp, d.dirPath, baseLen) == 0 && fp[baseLen] == '/') {
      child = fp + baseLen + 1u;
    }
    if (!child || !child[0]) continue;
    const char *slash = strchr(child, '/');
    size_t clen = slash ? (size_t)(slash - child) : strlen(child);
    if (!clen || clen >= outCap) continue;
    // Deduplicate against earlier entries
    bool dup = false;
    for (uint32_t prev = 0; prev < cur; ++prev) {
      const char *pfp = gaokun_slpi_vfs_files[prev].path;
      const char *pchild = nullptr;
      if (isRoot) {
        if (pfp[0] == '/' && pfp[1]) pchild = pfp + 1;
      } else if (strncmp(pfp, d.dirPath, baseLen) == 0 && pfp[baseLen] == '/') {
        pchild = pfp + baseLen + 1u;
      }
      if (!pchild) continue;
      const char *pslash = strchr(pchild, '/');
      size_t plen = pslash ? (size_t)(pslash - pchild) : strlen(pchild);
      if (plen == clen && memcmp(pchild, child, clen) == 0) { dup = true; break; }
    }
    if (dup) continue;
    memcpy(outName, child, clen);
    outName[clen] = '\0';
    return true;
  }
  return false;
}

static uint32_t frpcEncodeOutbufs(const FrpcIoBuf *bufs, uint32_t nBufs, uint8_t *dst, uint32_t cap) {
  uint32_t pos = 0;
  for (uint32_t i = 0; i < nBufs; ++i) {
    if (pos + 4u > cap) return 0;
    putLE32(dst + pos, bufs[i].s);
    pos += 4u;
    if (bufs[i].s > 0) {
      uint32_t pad = (8u - (pos & 7u)) & 7u;
      if (pos + pad + bufs[i].s > cap) return 0;
      if (pad) { bzero(dst + pos, pad); pos += pad; }
      if (bufs[i].p) memcpy(dst + pos, bufs[i].p, bufs[i].s);
      else bzero(dst + pos, bufs[i].s);
      pos += bufs[i].s;
    }
  }
  return pos;
}

static bool frpcDecodeInbufs(const uint8_t *src, uint32_t len, uint32_t nInbufs, FrpcIoBuf *out, uint32_t maxOut) {
  if (nInbufs > maxOut) return false;
  uint32_t pos = 0;
  for (uint32_t i = 0; i < nInbufs; ++i) {
    if (pos + 4u > len) return false;
    uint32_t sz = readLE32(src + pos);
    pos += 4u;
    if (sz > 0) {
      uint32_t pad = (8u - (pos & 7u)) & 7u;
      if (pos + pad + sz > len) return false;
      pos += pad;
      out[i] = {src + pos, sz};
      pos += sz;
    } else {
      out[i] = {nullptr, 0};
    }
  }
  return true;
}

static void frpcDispatchReverse(uint32_t handle, uint32_t sc, const uint8_t *inEnc, uint32_t inEncLen,
                                uint32_t &outRes, uint32_t &outEncLen) {
  g_frpc.revCalls++;
  uint32_t method = (sc >> 24) & 0x1fu;
  uint32_t nIn = (sc >> 16) & 0xffu;
  uint32_t nOut = (sc >> 8) & 0xffu;
  FrpcIoBuf inb[8] = {};
  if (!frpcDecodeInbufs(inEnc, inEncLen, nIn, inb, 8u)) {
    outRes = kAeeEBadParm;
    outEncLen = 0;
    return;
  }
  if (method == 31u && nIn > 0 && inb[0].s >= 4u) {
    method = readLE32(inb[0].p);
  }

  outRes = kAeeEUnsupported;
  outEncLen = 0;

  // Handle 0: localctl (remotectl_open / close)
  if (handle == 0u) {
    if (method == 0u && nIn >= 2u && inb[0].s >= 8u && inb[1].p && inb[1].s > 0 && inb[1].p[inb[1].s - 1] == 0) {
      const char *name = reinterpret_cast<const char *>(inb[1].p);
      uint32_t errCap = readLE32(inb[0].p + 4);
      if (errCap > 512u) errCap = 512u;
      uint8_t retHdr[8] = {};
      if (strcmp(name, "apps_std") == 0) {
        putLE32(retHdr + 0, 1u); // apps_std = handle 1
        putLE32(retHdr + 4, 0u);
        outRes = kAeeSuccess;
        printf("GaokunSLPI: FastRPC localctl_open(\"%s\") -> hdl=1\n", name);
      } else {
        putLE32(retHdr + 0, 0u);
        putLE32(retHdr + 4, (uint32_t)-5);
        outRes = (uint32_t)-5;
        printf("GaokunSLPI: FastRPC localctl_open(\"%s\") -> -5\n", name);
      }
      FrpcIoBuf ob[2] = {{retHdr, 8u}, {nullptr, errCap}};
      outEncLen = frpcEncodeOutbufs(ob, nOut >= 2u ? 2u : nOut, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    if (method == 1u && nIn >= 1u && inb[0].s >= 4u) {
      uint32_t errCap = readLE32(inb[0].p);
      if (errCap > 512u) errCap = 512u;
      uint8_t zero4[4] = {};
      FrpcIoBuf ob[2] = {{zero4, 4u}, {nullptr, errCap}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, nOut >= 2u ? 2u : nOut, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    printf("GaokunSLPI: FastRPC localctl unhandled m=%u sc=0x%x\n", method, sc);
    return;
  }

  // Handle 1: apps_std VFS
  if (handle == 1u) {
    if (method == 2u) { // fflush
      uint8_t z[4] = {};
      FrpcIoBuf ob[1] = {{z, 4u}};
      outRes = kAeeSuccess;
      outEncLen = nOut ? frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap) : 0u;
      return;
    }
    if (method == 3u && nIn >= 1u && inb[0].s >= 4u) { // fclose
      uint32_t fd = readLE32(inb[0].p);
      if (fd > 0 && fd < kFrpcMaxFds && g_frpc.fds[fd].used) {
        g_frpc.fds[fd].used = false;
        outRes = kAeeSuccess;
      } else {
        outRes = kAeeEFailed;
      }
      outEncLen = 0;
      return;
    }
    if (method == 4u && nIn >= 1u && inb[0].s >= 8u) { // fread
      uint32_t fd = readLE32(inb[0].p);
      uint32_t reqSz = readLE32(inb[0].p + 4);
      if (fd == 0 || fd >= kFrpcMaxFds || !g_frpc.fds[fd].used || g_frpc.fds[fd].isDir) {
        outRes = kAeeEFailed;
        return;
      }
      if (reqSz > 40960u) reqSz = 40960u;
      FrpcFd &f = g_frpc.fds[fd];
      const GaokunSlpiVfsFile &vf = gaokun_slpi_vfs_files[f.fileIdx];
      uint32_t avail = (f.pos < vf.size) ? (vf.size - f.pos) : 0u;
      uint32_t n = avail < reqSz ? avail : reqSz;
      bzero(g_frpc.readScratch, reqSz);
      if (n > 0) {
        memcpy(g_frpc.readScratch, vf.data + f.pos, n);
        f.pos += n;
      }
      uint8_t hdr[8] = {};
      putLE32(hdr + 0, n);
      putLE32(hdr + 4, (n < reqSz) ? 1u : 0u);
      FrpcIoBuf ob[2] = {{hdr, 8u}, {g_frpc.readScratch, reqSz}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 2u, g_frpc.outEnc, kFrpcOutBufCap);
      g_frpc.readCnt++;
      return;
    }
    if (method == 9u && nIn >= 1u && inb[0].s >= 12u) { // fseek
      uint32_t fd = readLE32(inb[0].p);
      int32_t off = (int32_t)readLE32(inb[0].p + 4);
      uint32_t whence = readLE32(inb[0].p + 8);
      if (fd == 0 || fd >= kFrpcMaxFds || !g_frpc.fds[fd].used || g_frpc.fds[fd].isDir) {
        outRes = kAeeEFailed;
        return;
      }
      FrpcFd &f = g_frpc.fds[fd];
      int64_t sz = (int64_t)gaokun_slpi_vfs_files[f.fileIdx].size;
      int64_t np = 0;
      if (whence == 0u) np = off;
      else if (whence == 1u) np = (int64_t)f.pos + off;
      else if (whence == 2u) np = sz + off;
      else { outRes = kAeeEBadParm; return; }
      if (np < 0) np = 0;
      if (np > sz) np = sz;
      f.pos = (uint32_t)np;
      outRes = kAeeSuccess;
      outEncLen = 0;
      return;
    }
    if ((method == 19u && nIn >= 5u) || (method == 0u && nIn >= 3u)) { // fopen_with_env or fopen
      const char *envName = (method == 19u && inb[1].p && inb[1].s > 0) ? reinterpret_cast<const char *>(inb[1].p) : "ADSP_LIBRARY_PATH";
      const FrpcIoBuf &pathBuf = (method == 19u) ? inb[3] : inb[1];
      const FrpcIoBuf &modeBuf = (method == 19u) ? inb[4] : inb[2];
      if (!pathBuf.p || !pathBuf.s || pathBuf.p[pathBuf.s - 1] != 0 ||
          !modeBuf.p || !modeBuf.s || modeBuf.p[modeBuf.s - 1] != 0) {
        outRes = kAeeEBadParm;
        return;
      }
      char rw = (char)modeBuf.p[0];
      if (rw == 'w' || rw == 'a') {
        outRes = kAeeEUnsupported;
        return;
      }
      const char *baseDir = "/usr/lib/qcom/adsp";
      if (strcmp(envName, "ADSP_AVS_CFG_PATH") == 0) baseDir = "/vendor/etc/acdbdata";
      char norm[224];
      if (!vfsNormalizePath(baseDir, reinterpret_cast<const char *>(pathBuf.p), norm, sizeof(norm))) {
        outRes = kAeeEFailed;
        return;
      }
      frpcRecordPath(norm);
      int idx = vfsFindFile(norm);
      if (idx < 0) {
        g_frpc.openFail++;
        if (g_frpc.openFail <= 12u) {
          printf("GaokunSLPI: FastRPC open MISS \"%s\"\n", norm);
        }
        outRes = kAeeEFailed;
        return;
      }
      int fd = frpcAllocFd();
      if (fd < 0) { outRes = kAeeEFailed; return; }
      g_frpc.fds[fd].isDir = false;
      g_frpc.fds[fd].fileIdx = idx;
      g_frpc.fds[fd].pos = 0;
      g_frpc.openOk++;
      if (g_frpc.openOk <= 40u) {
        printf("GaokunSLPI: FastRPC open OK \"%s\" (%uB) -> fd=%d\n",
               norm, gaokun_slpi_vfs_files[idx].size, fd);
      }
      uint8_t fdBytes[4];
      putLE32(fdBytes, (uint32_t)fd);
      FrpcIoBuf ob[1] = {{fdBytes, 4u}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    if (method == 26u && nIn >= 2u && inb[1].p && inb[1].s > 0 && inb[1].p[inb[1].s - 1] == 0) { // opendir
      char norm[160];
      if (!vfsNormalizePath("/", reinterpret_cast<const char *>(inb[1].p), norm, sizeof(norm)) ||
          !vfsDirExists(norm)) {
        printf("GaokunSLPI: FastRPC opendir MISS \"%s\"\n", reinterpret_cast<const char *>(inb[1].p));
        outRes = kAeeEFailed;
        return;
      }
      int fd = frpcAllocFd();
      if (fd < 0) { outRes = kAeeEFailed; return; }
      g_frpc.fds[fd].isDir = true;
      snprintf(g_frpc.fds[fd].dirPath, sizeof(g_frpc.fds[fd].dirPath), "%s", norm);
      g_frpc.fds[fd].dirIdx = 0;
      g_frpc.dirCnt++;
      printf("GaokunSLPI: FastRPC opendir \"%s\" -> fd=%d\n", norm, fd);
      uint8_t out64[8];
      putLE64(out64, (uint64_t)fd);
      FrpcIoBuf ob[1] = {{out64, 8u}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    if (method == 27u && nIn >= 1u && inb[0].s >= 8u) { // closedir
      uint64_t fd = readLE64(inb[0].p);
      if (fd > 0 && fd < kFrpcMaxFds && g_frpc.fds[fd].used) {
        g_frpc.fds[fd].used = false;
        outRes = kAeeSuccess;
      } else {
        outRes = kAeeEFailed;
      }
      outEncLen = 0;
      return;
    }
    if (method == 28u && nIn >= 1u && inb[0].s >= 8u) { // readdir
      uint64_t fd = readLE64(inb[0].p);
      if (fd == 0 || fd >= kFrpcMaxFds || !g_frpc.fds[fd].used || !g_frpc.fds[fd].isDir) {
        outRes = kAeeEFailed;
        return;
      }
      uint8_t dirent[264];
      bzero(dirent, sizeof(dirent));
      char name[255];
      bool has = frpcReaddirNext(g_frpc.fds[fd], name, sizeof(name));
      if (has) {
        memcpy(dirent + 4u, name, strlen(name) + 1u);
        putLE32(dirent + 260u, 0u);
      } else {
        putLE32(dirent + 260u, 1u); // is_eof = 1
      }
      FrpcIoBuf ob[1] = {{dirent, sizeof(dirent)}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    if (method == 31u && nIn >= 2u && inb[1].p && inb[1].s > 0 && inb[1].p[inb[1].s - 1] == 0) { // stat
      char norm[224];
      if (!vfsNormalizePath("/usr/lib/qcom/adsp", reinterpret_cast<const char *>(inb[1].p), norm, sizeof(norm))) {
        outRes = kAeeEFailed;
        return;
      }
      int idx = vfsFindFile(norm);
      bool isDir = (idx < 0) && vfsDirExists(norm);
      if (idx < 0 && !isDir) {
        outRes = kAeeEFailed;
        return;
      }
      uint8_t st[96];
      bzero(st, sizeof(st));
      putLE64(st + 16u, (uint64_t)(idx >= 0 ? (idx + 10) : 2)); // ino
      putLE32(st + 24u, isDir ? 0040555u : 0100444u);           // mode
      putLE32(st + 28u, 1u);                                    // nlink
      putLE64(st + 40u, idx >= 0 ? (uint64_t)gaokun_slpi_vfs_files[idx].size : 0ULL); // size
      FrpcIoBuf ob[1] = {{st, sizeof(st)}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      g_frpc.statCnt++;
      return;
    }
    if (method == 13u && nIn >= 1u && inb[0].s >= 4u) { // flen
      uint32_t fd = readLE32(inb[0].p);
      if (fd == 0 || fd >= kFrpcMaxFds || !g_frpc.fds[fd].used || g_frpc.fds[fd].isDir) {
        outRes = kAeeEFailed;
        return;
      }
      uint8_t len8[8];
      putLE64(len8, (uint64_t)gaokun_slpi_vfs_files[g_frpc.fds[fd].fileIdx].size);
      FrpcIoBuf ob[1] = {{len8, 8u}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    if (method == 22u && nIn >= 1u && inb[0].s >= 4u) { // ftell
      uint32_t fd = readLE32(inb[0].p);
      if (fd == 0 || fd >= kFrpcMaxFds || !g_frpc.fds[fd].used || g_frpc.fds[fd].isDir) {
        outRes = kAeeEFailed;
        return;
      }
      uint8_t pos4[4];
      putLE32(pos4, g_frpc.fds[fd].pos);
      FrpcIoBuf ob[1] = {{pos4, 4u}};
      outRes = kAeeSuccess;
      outEncLen = frpcEncodeOutbufs(ob, 1u, g_frpc.outEnc, kFrpcOutBufCap);
      return;
    }
    printf("GaokunSLPI: FastRPC apps_std unhandled m=%u sc=0x%x\n", method, sc);
    return;
  }
  printf("GaokunSLPI: FastRPC unknown hdl=%u m=%u sc=0x%x\n", handle, method, sc);
}

static bool frpcStartInvoke(bool isKernel, uint32_t handle, uint32_t method,
                            const FrpcIoBuf *inArgs, uint32_t nIn,
                            const uint32_t *outLens, uint32_t nOut) {
  if (!g_frpc.dmaVa || !g_frpcCh) return false;
  uint32_t nScalars = nIn + nOut;
  uint32_t metaLen = (16u + 8u + 16u) * nScalars + 16u * 8u + 64u * 4u + 4u;
  uint32_t off = frpcAlign(metaLen, 128u);

  bzero(g_frpc.dmaVa, off);
  FrpcRemoteBuf *rpra = reinterpret_cast<FrpcRemoteBuf *>(g_frpc.dmaVa);
  FrpcInvokeBuf *list = reinterpret_cast<FrpcInvokeBuf *>(rpra + nScalars);
  FrpcPhyPage *pages = reinterpret_cast<FrpcPhyPage *>(list + nScalars);

  for (uint32_t i = 0; i < nScalars; ++i) {
    uint32_t len = (i < nIn) ? inArgs[i].s : outLens[i - nIn];
    rpra[i].pv = 0;
    rpra[i].len = len;
    list[i].num = len ? 1u : 0u;
    list[i].pgidx = i;
    pages[i].addr = 0;
    pages[i].size = 0;
    if (i >= nIn) {
      g_frpc.curOutOff[i - nIn] = 0;
      g_frpc.curOutLen[i - nIn] = len;
    }
    if (!len) continue;
    off = frpcAlign(off, 128u);
    if (off + len > kFrpcDmaBytes) return false;
    rpra[i].pv = reinterpret_cast<uint64_t>(g_frpc.dmaVa + off);
    pages[i].addr = (g_frpc.dmaAddr + off) & ~0xfffULL;
    uint32_t pgStart = off >> 12;
    uint32_t pgEnd = (off + len - 1u) >> 12;
    pages[i].size = (uint64_t)(pgEnd - pgStart + 1u) * 4096ULL;
    if (i < nIn) {
      if (inArgs[i].p) memcpy(g_frpc.dmaVa + off, inArgs[i].p, len);
      else bzero(g_frpc.dmaVa + off, len);
    } else {
      bzero(g_frpc.dmaVa + off, len);
      g_frpc.curOutOff[i - nIn] = off;
    }
    off += len;
  }

  uint32_t msgSz = frpcAlign(off, 4096u);
  if (msgSz > kFrpcDmaBytes) return false;
  cleanToPoc(g_frpc.dmaVa, msgSz);

  uint32_t seq = g_frpc.ctxSeq++;
  if (!g_frpc.ctxSeq) g_frpc.ctxSeq = 1u;
  uint64_t ctx = ((uint64_t)seq << 16) | (1ULL << 8) | kFrpcPdSensors;
  uint32_t sc = ((method & 0x1fu) << 24) | ((nIn & 0xffu) << 16) | ((nOut & 0xffu) << 8);

  FrpcMsg msg = {};
  msg.client_id = isKernel ? 0 : kFrpcClientId;
  msg.tid = kFrpcClientId;
  msg.ctx = ctx;
  msg.handle = handle;
  msg.sc = sc;
  msg.addr = g_frpc.dmaAddr;
  msg.size = msgSz;

  g_frpc.curCtx = ctx;
  g_frpc.curMsgSize = msgSz;
  g_frpc.curInBufs = nIn;
  g_frpc.curOutBufs = nOut;
  g_frpc.rspReady = false;
  g_frpc.rspRetval = 0;

  int rc = qcom_glink_send(g_glink, g_frpcCh, &msg, sizeof(msg));
  if (rc == QcomGlinkOk) {
    g_frpc.txCnt++;
    g_frpc.pendingTx = false;
  } else {
    g_frpc.pendingMsg = msg;
    g_frpc.pendingTx = true;
  }
  return true;
}

static void frpcSendNext2() {
  uint8_t primIn[16];
  putLE32(primIn + 0, g_frpc.nextRctx);
  putLE32(primIn + 4, g_frpc.nextRes);
  putLE32(primIn + 8, g_frpc.nextOutEncLen);
  putLE32(primIn + 12, kFrpcInBufCap);
  FrpcIoBuf inArgs[2] = {{primIn, 16u}, {g_frpc.outEnc, g_frpc.nextOutEncLen}};
  uint32_t outLens[2] = {16u, kFrpcInBufCap};
  if (frpcStartInvoke(false, kFrpcHandleListen, 4u, inArgs, 2u, outLens, 2u)) {
    g_frpc.stage = FrpcNext2Sent;
  } else {
    g_frpc.lastErr = -12;
    g_frpc.stage = FrpcFailed;
  }
}

static void frpcStateCb(void *, QcomGlinkChannel *, int up) {
  g_frpc.chUp = up ? 1 : 0;
  printf("GaokunSLPI: GLINK fastrpcglink-apps-dsp %s\n", up ? "UP" : "DOWN");
}

static void frpcRxCb(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
  g_frpc.rxCnt++;
  if (len < 12u) return;
  uint64_t ctx = readLE64(data);
  int32_t retval = (int32_t)readLE32(data + 8u);
  if (ctx == kFrpcPdNotifyCtx) return;
  if (ctx != g_frpc.curCtx) {
    printf("GaokunSLPI: FastRPC stray rsp ctx=0x%llx (want 0x%llx) rv=%d\n", ctx, g_frpc.curCtx, retval);
    return;
  }
  if (g_frpc.dmaVa && g_frpc.curMsgSize) {
    cleanToPoc(g_frpc.dmaVa, g_frpc.curMsgSize);
  }
  g_frpc.rspRetval = retval;
  g_frpc.rspReady = true;
}

static void frpcStep() {
  if (g_frpc.stage == FrpcFailed || !g_frpc.chUp) return;

  if (g_frpc.pendingTx) {
    if (qcom_glink_send(g_glink, g_frpcCh, &g_frpc.pendingMsg, sizeof(g_frpc.pendingMsg)) == QcomGlinkOk) {
      g_frpc.txCnt++;
      g_frpc.pendingTx = false;
    }
    return;
  }

  if (g_frpc.stage == FrpcWaitCh) {
    g_frpc.smmuRc = gaokun_smmu_map_sid(kFrpcSmmuSid);
    g_frpc.dmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        kFrpcDmaBytes, 0xfffffffffffff000ULL);
    g_frpc.outEnc = static_cast<uint8_t *>(IOMallocZero(kFrpcOutBufCap));
    g_frpc.inEnc = static_cast<uint8_t *>(IOMallocZero(kFrpcInBufCap));
    g_frpc.readScratch = static_cast<uint8_t *>(IOMallocZero(40960u));
    if (!g_frpc.dmaDesc || g_frpc.dmaDesc->prepare() != kIOReturnSuccess ||
        !g_frpc.outEnc || !g_frpc.inEnc || !g_frpc.readScratch) {
      g_frpc.lastErr = -12;
      g_frpc.stage = FrpcFailed;
      return;
    }
    g_frpc.dmaVa = static_cast<uint8_t *>(g_frpc.dmaDesc->getBytesNoCopy());
    g_frpc.dmaPa = g_frpc.dmaDesc->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    constexpr uint32_t kFrpcIova32 = 0x10000000u; // 256 MiB (2 MiB aligned, < 1 GiB)
    int mapRc = gaokun_smmu_map_iova32(kFrpcIova32, g_frpc.dmaPa, kFrpcDmaBytes);
    if (!g_frpc.dmaPa || mapRc != 0) {
      printf("GaokunSLPI: FastRPC SMMU IOVA map failed pa=0x%llx rc=%d\n", g_frpc.dmaPa, mapRc);
      g_frpc.lastErr = mapRc ? mapRc : -14;
      g_frpc.stage = FrpcFailed;
      return;
    }
    g_frpc.dmaAddr = kFrpcSidOffset | (uint64_t)kFrpcIova32;
    printf("GaokunSLPI: FastRPC init smmu=%d pa=0x%llx dma=0x%llx -> INIT_ATTACH(SENSORS_PD)\n",
           g_frpc.smmuRc, g_frpc.dmaPa, g_frpc.dmaAddr);
    uint8_t cidBuf[4];
    putLE32(cidBuf, (uint32_t)kFrpcClientId);
    FrpcIoBuf inArgs[1] = {{cidBuf, 4u}};
    if (frpcStartInvoke(true, kFrpcHandleInit, 0u, inArgs, 1u, nullptr, 0u)) {
      g_frpc.stage = FrpcAttachSent;
    } else {
      g_frpc.lastErr = -5;
      g_frpc.stage = FrpcFailed;
    }
    return;
  }

  if (!g_frpc.rspReady) return;
  g_frpc.rspReady = false;
  int32_t rv = g_frpc.rspRetval;

  if (g_frpc.stage == FrpcAttachSent) {
    printf("GaokunSLPI: FastRPC INIT_ATTACH_SNS rv=%d\n", rv);
    if (rv != 0) { g_frpc.lastErr = rv; g_frpc.stage = FrpcFailed; return; }
    static const char kDefName[] = "adsp_default_listener";
    uint8_t primIn[8];
    putLE32(primIn + 0, (uint32_t)sizeof(kDefName));
    putLE32(primIn + 4, 256u);
    FrpcIoBuf inArgs[2] = {{primIn, 8u}, {reinterpret_cast<const uint8_t *>(kDefName), (uint32_t)sizeof(kDefName)}};
    uint32_t outLens[2] = {8u, 256u};
    if (frpcStartInvoke(false, kFrpcHandleRemCtl, 0u, inArgs, 2u, outLens, 2u)) {
      g_frpc.stage = FrpcOpenDefSent;
    } else {
      g_frpc.lastErr = -5; g_frpc.stage = FrpcFailed;
    }
    return;
  }

  if (g_frpc.stage == FrpcOpenDefSent) {
    const uint8_t *out0 = g_frpc.dmaVa + g_frpc.curOutOff[0];
    uint32_t hdl = readLE32(out0);
    uint32_t dlerr = readLE32(out0 + 4u);
    printf("GaokunSLPI: FastRPC open(adsp_default_listener) rv=%d hdl=%u dlerr=%u\n", rv, hdl, dlerr);
    if (rv != 0 || dlerr != 0) { g_frpc.lastErr = rv ? rv : (int)dlerr; g_frpc.stage = FrpcFailed; return; }
    g_frpc.defHdl = hdl;
    if (frpcStartInvoke(false, hdl, 0u, nullptr, 0u, nullptr, 0u)) {
      g_frpc.stage = FrpcRegDefSent;
    } else {
      g_frpc.lastErr = -5; g_frpc.stage = FrpcFailed;
    }
    return;
  }

  if (g_frpc.stage == FrpcRegDefSent) {
    printf("GaokunSLPI: FastRPC adsp_default_listener_register rv=%d\n", rv);
    if (rv != 0) { g_frpc.lastErr = rv; g_frpc.stage = FrpcFailed; return; }
    if (frpcStartInvoke(false, kFrpcHandleListen, 3u, nullptr, 0u, nullptr, 0u)) {
      g_frpc.stage = FrpcInit2Sent;
    } else {
      g_frpc.lastErr = -5; g_frpc.stage = FrpcFailed;
    }
    return;
  }

  if (g_frpc.stage == FrpcInit2Sent) {
    printf("GaokunSLPI: FastRPC adsp_listener_init2 rv=%d -> entering reverse-RPC VFS loop!\n", rv);
    if (rv != 0) { g_frpc.lastErr = rv; g_frpc.stage = FrpcFailed; return; }
    g_frpc.nextRctx = 0;
    g_frpc.nextRes = 0xffffffffu;
    g_frpc.nextOutEncLen = 0;
    frpcSendNext2();
    return;
  }

  if (g_frpc.stage == FrpcNext2Sent) {
    if (rv != 0) {
      printf("GaokunSLPI: FastRPC adsp_listener_next2 rv=%d\n", rv);
      g_frpc.lastErr = rv;
      g_frpc.stage = FrpcFailed;
      return;
    }
    const uint8_t *out0 = g_frpc.dmaVa + g_frpc.curOutOff[0];
    const uint8_t *out1 = g_frpc.dmaVa + g_frpc.curOutOff[1];
    uint32_t rctx = readLE32(out0 + 0u);
    uint32_t hdl  = readLE32(out0 + 4u);
    uint32_t sc   = readLE32(out0 + 8u);
    uint32_t ilen = readLE32(out0 + 12u);
    if (ilen > kFrpcInBufCap) ilen = kFrpcInBufCap;
    if (ilen > 0) memcpy(g_frpc.inEnc, out1, ilen);

    uint32_t res = kAeeEUnsupported;
    uint32_t oenc = 0;
    frpcDispatchReverse(hdl, sc, g_frpc.inEnc, ilen, res, oenc);
    g_frpc.nextRctx = rctx;
    g_frpc.nextRes = res;
    g_frpc.nextOutEncLen = oenc;
    frpcSendNext2();
  }
}

// ============================================================================
// Event Pumping & SLPI Worker Thread
// ============================================================================
static void serviceSmp2p() {
  if (!g_p2p.in) {
    if (volatile uint8_t *in = findSmemItem(kItemSmp2pIn, nullptr)) {
      g_p2p.in = reinterpret_cast<volatile uint32_t *>(in);
    } else {
      return;
    }
  }
  uint32_t val = 0, chg = 0;
  if (qcom_smp2p_service(&g_p2p, "slave-kernel", &val, &chg)) kickSmp2p();
  g_slaveBits = val;
  g_diag.smp2pIn = (int32_t)val;
  if (chg) {
    printf("GaokunSLPI: SMP2P slave-kernel=0x%x (fatal=%u ready=%u handover=%u)\n",
           val, val & 1u, (val >> 1) & 1u, (val >> 2) & 1u);
  }
  if (chg & val & kFatal) readCrashReason();
  if ((val & kHandover) && !g_handedOver) {
    g_handedOver = true;
    gaokun_qcom_bus_rails_release();
  }
}

static void serviceGlink() {
  if (!g_glinkStarted || !g_glink) return;
  if (!g_glink->rx.data) {
    uint32_t sz = 0;
    if (volatile uint8_t *rx = findSmemItem(kItemGlinkRx, &sz)) {
      qcom_glink_set_rx(g_glink, rx, sz);
      printf("GaokunSLPI: GLINK RX FIFO (480) len=%u\n", sz);
    }
  }
  (void)qcom_glink_poll(g_glink);
  g_diag.glinkVer = g_glink->version_agreed;
  g_diag.glinkRx = g_glink->rx_messages;
  g_diag.glinkTx = g_glink->tx_messages;
  if (g_glink->version_agreed && g_diag.stage >= StReady && g_diag.stage < StGlink) {
    setStage(StGlink);
    printf("GaokunSLPI: GLINK version agreed!\n");
  }
  if (g_glink->unknown_opens && strncmp(g_diag.note, "crash:", 6) != 0) {
    setNote("ch:", g_glink->unknown_names);
  }
}

static void serviceEvents(uint32_t bits) {
  if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
  if (bits & kEvGlink) serviceGlink();
}

template <typename F>
static bool waitUntil(uint32_t ms, F done) {
  uint64_t deadline = 0;
  clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
  while (!done()) {
    uint64_t now = mach_absolute_time();
    if (now >= deadline) return done();
    uint64_t leftNs = 0;
    absolutetime_to_nanoseconds(deadline - now, &leftNs);
    uint32_t slice = (uint32_t)(leftNs / 1000000ULL) + 1u;
    if (slice > 25u) slice = 25u;
    uint32_t ev = waitEvents(slice);
    serviceEvents(ev | kEvSmp2p | kEvGlink);
  }
  return true;
}

static void slpiWorker(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-slpi");
  IOSleep(3000);

  if (gaokun_qcom_bus_init() != 0) {
    setFail(StMapped, -12);
    thread_terminate(current_thread());
    return;
  }
  setStage(StMapped);

  // Survey SMEM APSS<->SLPI partition
  uint32_t bits = 0;
  if (!gaokun_qcom_bus_smem_partition(QCOM_SMEM_HOST_APPS, kRemotePidSlpi, &g_part)) {
    bits |= 1u << 8;
    const uint16_t ids[5] = {kItemSmp2pIn, kItemSmp2pOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
    for (unsigned i = 0; i < 5u; ++i) if (findSmemItem(ids[i], nullptr)) bits |= 1u << i;
  }
  g_diag.itemsBits = bits;
  setStage(StSurveyed);

  // Decompress embedded LZ4 qcslpi8280.mbn and parse with QcomMdt
  size_t rawCap = gaokun_slpi_fw_raw_len;
  uint8_t *elf = static_cast<uint8_t *>(IOMalloc(rawCap));
  size_t rawLen = 0;
  int lzRc = elf ? gaokun_qcom_bus_lz4_decompress(gaokun_slpi_fw_lz4, gaokun_slpi_fw_lz4_len, elf, rawCap, &rawLen) : -12;
  QcomMdtImage *mdt = static_cast<QcomMdtImage *>(IOMallocZero(sizeof(QcomMdtImage)));
  MemBuf mb = {elf, rawLen};
  if (!elf || !mdt || lzRc != 0 || qcom_mdt_parse(mdt, rawLen, memRead, &mb) != 0) {
    setFail(StFirmware, lzRc ? lzRc : -5);
    if (mdt) IOFree(mdt, sizeof(QcomMdtImage));
    if (elf) IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  setStage(StFirmware);

  // Allocate outbound SMP2P (430)
  int rc = allocSmemItem(kItemSmp2pOut, QCOM_SMP2P_ITEM_BYTES);
  if (rc) {
    setFail(StSmp2p, rc);
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  qcom_smp2p_init_out(&g_p2p, reinterpret_cast<volatile uint32_t *>(findSmemItem(kItemSmp2pOut, nullptr)),
                      0u, kRemotePidSlpi);
  (void)qcom_smp2p_add_entry(&g_p2p, "master-kernel");
  setStage(StSmp2p);

  gaokun_qcom_bus_ipcc_register(kIpccClientSlpi, slpiIpccCb, nullptr);
  gaokun_qcom_bus_ipcc_enable(kIpccClientSlpi, QCOM_IPCC_SIGNAL_SMP2P);
  gaokun_qcom_bus_ipcc_enable(kIpccClientSlpi, QCOM_IPCC_SIGNAL_GLINK_QMP);
  kickSmp2p();
  setStage(StDoorbells);

  (void)gaokun_qcom_bus_qmp_load_state("slpi", &g_diag.qmpState);
  printf("GaokunSLPI: AOSS QMP state=%d\n", g_diag.qmpState);
  setStage(StLoadState);

  (void)gaokun_qcom_bus_rails_acquire(&g_diag.lcxIdx, &g_diag.lmxIdx);
  setStage(StRails);

  // SCM PAS_INIT_IMAGE + PAS_MEM_SETUP + loadSegments
  uint64_t mbytes = qcom_mdt_metadata_size(mdt);
  IOBufferMemoryDescriptor *meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
      kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
      mbytes, 0xfffffffffffff000ULL);
  if (!meta || meta->prepare() != kIOReturnSuccess) {
    setFail(StLoaded, -12);
    OSSafeReleaseNULL(meta);
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  uint8_t *mva = static_cast<uint8_t *>(meta->getBytesNoCopy());
  if (qcom_mdt_metadata(mdt, memRead, &mb, mva, mbytes) != 0) {
    setFail(StLoaded, -5);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  cleanToPoc(mva, mbytes);
  uint64_t mphys = meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
  if (!scmCallOk(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0),
                 kPasSlpi, mphys, 0)) {
    setFail(StLoaded, -1);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  uint64_t span = qcom_mdt_span(mdt);
  if (!span || span > kSlpiSize) span = kSlpiSize;
  if (!scmCallOk(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), kPasSlpi, kSlpiBase, span)) {
    setFail(StLoaded, -2);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  Window pilW = {};
  if (!mapWindow(pilW, kSlpiBase, kSlpiSize, kIOMapWriteCombineCache)) {
    setFail(StLoaded, -12);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  for (unsigned i = 0; i < mdt->count; ++i) {
    const QcomMdtSegment &s = mdt->segment[i];
    if (!s.load) continue;
    uint64_t at = 0;
    if (qcom_mdt_place(mdt, i, kSlpiBase, kSlpiSize, &at) != 0) continue;
    uint8_t *dst = const_cast<uint8_t *>(pilW.va) + at;
    if (s.file_size) memcpy(dst, elf + s.file_offset, (size_t)s.file_size);
    if (s.memory_size > s.file_size) bzero(dst + s.file_size, (size_t)(s.memory_size - s.file_size));
  }
  __asm__ volatile("dsb sy" ::: "memory");
  unmapWindow(pilW);
  IOFree(elf, rawCap);
  IOFree(mdt, sizeof(QcomMdtImage));
  setStage(StLoaded);

  // Release SLPI from reset!
  uint64_t began = mach_absolute_time();
  if (!scmCallOk(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasSlpi, 0, 0)) {
    setFail(StStarted, -3);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    thread_terminate(current_thread());
    return;
  }
  setStage(StStarted);

  bool ready = waitUntil(5000u, [] { return (g_slaveBits & (kReady | kFatal)) != 0u; });
  uint64_t elapsedNs = 0;
  absolutetime_to_nanoseconds(mach_absolute_time() - began, &elapsedNs);
  g_diag.readyMs = (int32_t)(elapsedNs / 1000000ULL);
  meta->complete();
  meta->release();

  if (!ready || (g_slaveBits & kFatal)) {
    readCrashReason();
    setFail(StReady, ready ? -5 : -60);
    (void)scmCallOk(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasSlpi, 0, 0);
    if (!g_handedOver) gaokun_qcom_bus_rails_release();
    thread_terminate(current_thread());
    return;
  }
  setStage(StReady);
  printf("GaokunSLPI: SLPI READY in %d ms!\n", g_diag.readyMs);

  // Start GLINK-SMEM + QRTR ("IPCRTR") + Service 64 PD-Mapper!
  if (allocSmemItem(kItemGlinkDesc, 32u) != 0 || allocSmemItem(kItemGlinkTx, kGlinkFifoSz) != 0) {
    setFail(StGlink, -12);
    thread_terminate(current_thread());
    return;
  }
  uint32_t txSz = 0;
  volatile uint32_t *desc = reinterpret_cast<volatile uint32_t *>(findSmemItem(kItemGlinkDesc, nullptr));
  volatile uint8_t *txf = findSmemItem(kItemGlinkTx, &txSz);
  g_glink = static_cast<QcomGlink *>(IOMallocZero(sizeof(QcomGlink)));
  g_qrtr = static_cast<QcomQrtr *>(IOMallocZero(sizeof(QcomQrtr)));
  g_ipcrtrBuf = static_cast<uint8_t *>(IOMallocZero(16u * 4096u));
  g_frpcGlinkBuf = static_cast<uint8_t *>(IOMallocZero(8u * 256u));
  if (!desc || !txf || !g_glink || !g_qrtr || !g_ipcrtrBuf || !g_frpcGlinkBuf) {
    setFail(StGlink, -12);
    thread_terminate(current_thread());
    return;
  }
  QcomGlinkFifo txFifo = {&desc[1], &desc[0], txf, txSz};
  QcomGlinkFifo rxFifo = {&desc[3], &desc[2], nullptr, 0};
  qcom_glink_init(g_glink, txFifo, rxFifo, kickGlink, nullptr);
  qcom_qrtr_init(g_qrtr, 1u, qrtrSendCb, nullptr);
  (void)qcom_qrtr_add_service(g_qrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, 1u, servlocCb, nullptr);
  (void)qcom_qrtr_add_service(g_qrtr, 0u, 0u, kSscClientPort, sscRxCb, nullptr);
  (void)qcom_qrtr_add_service(g_qrtr, 0u, 0u, kSscAlsPort, sscRxCb, nullptr);
  const QcomGlinkClient ipcrtrCli = {ipcrtrStateCb, ipcrtrRxCb};
  g_ipcrtrCh = qcom_glink_channel(g_glink, "IPCRTR", 4096u, 16u, g_ipcrtrBuf, &ipcrtrCli, nullptr, 0);
  const QcomGlinkClient frpcCli = {frpcStateCb, frpcRxCb};
  g_frpcCh = qcom_glink_channel(g_glink, "fastrpcglink-apps-dsp", 256u, 8u, g_frpcGlinkBuf, &frpcCli, nullptr, 0);
  g_glinkStarted = true;
  serviceGlink();

  for (;;) {
    uint32_t ev = waitEvents(50u);
    serviceEvents(ev | kEvSmp2p | kEvGlink);
    frpcStep();
    sscStep();
  }
}

} // anonymous namespace

extern "C" void gaokun_slpi_probe(void) {
  unsigned en = 0;
  if (!PE_parse_boot_argn("gaokun-slpi", &en, sizeof(en)) || en != 1u) return;
  g_slpiEnabled = 1;
  thread_t th = nullptr;
  if (kernel_thread_start(slpiWorker, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}

extern "C" void gaokun_slpi_diag_print(int sec) {
  if (!g_slpiEnabled) return;
  printf("[GAOKUN-DIAG +%ds] SLPI: st=%d err=%d scm=(%lld,%llu) qmp=%d rail=(%u,%u) rdy=%dms smp=0x%x irq=%u gl=(v%u,rx%u,tx%u) qr=(up%u,h%u,n%u,s%u,sl%u)[%s] %s\n",
         sec, g_diag.stage, g_diag.err, g_diag.lastScmX0, g_diag.lastScmX1,
         g_diag.qmpState, g_diag.lcxIdx, g_diag.lmxIdx, g_diag.readyMs,
         (unsigned)g_diag.smp2pIn, g_diag.ipccIrqs,
         g_diag.glinkVer, g_diag.glinkRx, g_diag.glinkTx,
         g_diag.qrtrUp, g_diag.qrtrHello, g_diag.qrtrNode, g_diag.qrtrRemCnt, g_diag.servlocReq,
         g_diag.qrtrSvcs[0] ? g_diag.qrtrSvcs : "-",
         g_diag.note[0] ? g_diag.note : "-");
  if (g_frpc.chUp || g_frpc.stage != 0) {
    printf("[GAOKUN-DIAG +%ds] SLPI-FRPC: st=%d up=%d smmu=%d pa=0x%llx tx=%u rx=%u rev=%u op=%u/%u rd=%u dir=%u stat=%u err=%d last=%s\n",
           sec, g_frpc.stage, g_frpc.chUp, g_frpc.smmuRc, g_frpc.dmaPa,
           g_frpc.txCnt, g_frpc.rxCnt, g_frpc.revCalls, g_frpc.openOk, g_frpc.openFail,
           g_frpc.readCnt, g_frpc.dirCnt, g_frpc.statCnt, g_frpc.lastErr,
           g_frpc.lastPath[0] ? g_frpc.lastPath : "-");
  }
  if (g_ssc.stage > 0) {
    printf("[GAOKUN-DIAG +%ds] SLPI-SSC: st=%d p=%u tx=%u rsp=%u(r=0x%x) ind=%u(m=%u) reg=%u acc=%u ori=%u meas=%u g=(%d,%d,%d) a=%d cur=%u als=(f%u,a%u,t%d,e%u,m%u,lux=%u,raw=%u)\n",
           sec, g_ssc.stage, g_ssc.svcPort, g_ssc.txCnt, g_ssc.rspCnt, g_ssc.lastQmiRes,
           g_ssc.indCnt, g_ssc.lastIndMsgId, g_ssc.regFound, g_ssc.accelFound, g_ssc.orientFound,
           g_ssc.measCnt, g_ssc.gx, g_ssc.gy, g_ssc.gz, g_ssc.accuracy, (unsigned)g_ssc.curOrient,
           g_ssc.alsFound, g_ssc.alsAttrGot, g_ssc.alsStreamType, g_ssc.alsEnabled,
           g_ssc.alsMeasCnt, g_ssc.alsLux, g_ssc.alsRaw);
  }
}
