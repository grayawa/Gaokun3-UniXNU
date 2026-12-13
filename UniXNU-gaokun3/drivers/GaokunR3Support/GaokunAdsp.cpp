// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunAdsp.cpp: Qualcomm SC8280XP ADSP (Audio DSP, SubsysID=1) Stage R8.1 Bring-up
//   - Embedded LZ4 qcadsp8280.mbn + QcomMdt + EL3 SCM PAS (0x86A00000..0x88A00000)
//   - Shared GaokunQcomBus (AOSS QMP load_state="adsp", RPMh lcx/lmx, SMEM, IPCC SPI 229)
//   - SMP2P (443=IN, 429=OUT, remote_pid=2, IPCC_CLIENT_LPASS=3)
//   - GLINK-SMEM (478/479/480) + QRTR ("IPCRTR" + Service 64 PD-Mapper for audio_pd)
//   - GPR ("adsp_apps") + AudioReach APM SPF readiness probe (0x01001021 -> 0x02001007)
// Gated behind boot-arg `gaokun-adsp=1` (Option 2 Console Diag first).

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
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
#include "qcom/QcomGpr.h"
#include "qcom/QcomMdt.h"
#include "qcom/QcomQrtr.h"
#include "qcom/QcomScm.h"
#include "qcom/QcomSmem.h"
#include "qcom/QcomSmp2p.h"

extern const uint8_t gaokun_adsp_fw_lz4[];
extern const uint32_t gaokun_adsp_fw_lz4_len;
extern const uint32_t gaokun_adsp_fw_raw_len;

void gaokun_adsp_probe(void);
void gaokun_adsp_diag_print(int sec);
int gaokun_adsp_is_spf_ready(void);
int gaokun_adsp_gpr_send(const uint8_t *pkt, uint32_t len);
typedef void (*gaokun_adsp_gpr_rx_fn)(const uint8_t *data, uint32_t len);
void gaokun_adsp_gpr_set_rx(gaokun_adsp_gpr_rx_fn cb);
}

namespace {

static constexpr uint64_t kAdspBase        = 0x86A00000ULL; // qcadsp8280.mbn ELF PHDRs
static constexpr uint64_t kAdspSize        = 0x02000000ULL; // 32 MiB (0x86A00000..0x88A00000)
static constexpr uint32_t kPasAdsp         = 1u;            // QCOM_SCM_PAS_ADSP
static constexpr uint16_t kRemotePidAdsp   = 2u;            // LPASS / ADSP
static constexpr uint32_t kIpccClientLpass = 3u;            // IPCC_CLIENT_LPASS
static constexpr uint16_t kItemSmp2pIn     = 443u;          // qcom,smem[0] = INBOUND (ADSP -> APSS)
static constexpr uint16_t kItemSmp2pOut    = 429u;          // qcom,smem[1] = OUTBOUND (APSS -> ADSP)
static constexpr uint16_t kItemCrashAdsp   = 423u;
static constexpr uint16_t kItemGlinkDesc   = 478u;
static constexpr uint16_t kItemGlinkTx     = 479u;
static constexpr uint16_t kItemGlinkRx     = 480u;
static constexpr uint32_t kGlinkFifoSz     = 0x4000u;

static constexpr uint32_t kFatal    = 1u << 0;
static constexpr uint32_t kReady    = 1u << 1;
static constexpr uint32_t kHandover = 1u << 2;

static constexpr uint32_t kEvSmp2p = 1u << 0;
static constexpr uint32_t kEvGlink = 1u << 1;

enum Stage : int {
  StBus = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5,
  StLoadState = 6, StRails = 7, StLoaded = 8, StStarted = 9, StReady = 10,
  StGlink = 11, StGpr = 12, StSpfReady = 13,
};

struct AdspDiag {
  int stage = 0;
  int err = 0;
  int32_t smp2pIn = -1;
  uint32_t adspIrqs = 0;
  int qmpState = 0;
  uint32_t lcxIdx = 0, lmxIdx = 0;
  int64_t lastScmX0 = 0;
  uint64_t lastScmX1 = 0;
  int32_t readyMs = -1;
  uint32_t glinkVer = 0, glinkRx = 0, glinkTx = 0;
  uint32_t qrtrUp = 0, qrtrHello = 0, qrtrNode = 0, qrtrRemCnt = 0, servlocReq = 0;
  uint32_t gprUp = 0, gprRx = 0, gprTx = 0;
  char note[96] = "";
  char qrtrSvcs[96] = "";
};
static AdspDiag g_diag;
static int g_adspEnabled = 0;

static QcomSmemPartition g_part;
static QcomSmp2p g_p2p;
static QcomGlink *g_glink = nullptr;
static QcomQrtr *g_qrtr = nullptr;
static QcomGlinkChannel *g_ipcrtrCh = nullptr;
static QcomGlinkChannel *g_gprCh = nullptr;
static uint8_t *g_ipcrtrBuf = nullptr;
static uint8_t *g_gprBuf = nullptr;
static GprSpfProbe g_spf;
static gaokun_adsp_gpr_rx_fn g_gprExtRx = nullptr;
static uint64_t g_nextSpfDeadline = 0;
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

static void adspIpccCb(void *, uint32_t sig) {
  g_diag.adspIrqs = g_diag.adspIrqs + 1u;
  if (sig == QCOM_IPCC_SIGNAL_SMP2P) wake(kEvSmp2p);
  else if (sig == QCOM_IPCC_SIGNAL_GLINK_QMP) wake(kEvGlink);
}

static void kickGlink(void *) { gaokun_qcom_bus_ipcc_ring(kIpccClientLpass, QCOM_IPCC_SIGNAL_GLINK_QMP); }
static void kickSmp2p() { gaokun_qcom_bus_ipcc_ring(kIpccClientLpass, QCOM_IPCC_SIGNAL_SMP2P); }

static uint32_t waitEvents(uint32_t ms) {
  uint32_t bits = __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
  if (bits) return bits;
  assert_wait_timeout((event_t)&g_pending, THREAD_UNINT, ms, kMillisecondScale);
  bits = __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
  if (bits) { clear_wait(current_thread(), THREAD_AWAKENED); return bits; }
  thread_block(THREAD_CONTINUE_NULL);
  return __atomic_exchange_n(&g_pending, 0u, __ATOMIC_ACQ_REL);
}

struct MemBuf { const uint8_t *data; size_t len; };
static int memRead(void *ctx, uint64_t off, void *to, size_t len) {
  const MemBuf *m = static_cast<const MemBuf *>(ctx);
  if (!m || off > m->len || len > m->len - off) return -5;
  memcpy(to, m->data + off, len);
  return 0;
}

// PD-Mapper (Service 64) for ADSP (from adspr.jsn + adspua.jsn)
static const char *const kRootPdSvcs[] = {"tms/pdr_enabled", nullptr};
static const char *const kAudioPdSvcs[] = {"avs/audio", nullptr};
static const QcomPdDomain kAdspDomains[] = {
    {"msm/adsp/root_pd", 74u, kRootPdSvcs},
    {"msm/adsp/audio_pd", 74u, kAudioPdSvcs},
    {"msm/slpi/root_pd", 90u, nullptr},
    {"msm/slpi/sensor_pd", 90u, nullptr},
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
  uint32_t outLen = qcom_servloc_answer(kAdspDomains,
                                        sizeof(kAdspDomains) / sizeof(kAdspDomains[0]),
                                        data, len, ans, sizeof(ans));
  if (outLen) {
    (void)qcom_qrtr_send_data(q, port, node, from, ans, outLen);
  }
}

static void ipcrtrStateCb(void *, QcomGlinkChannel *, int up) {
  g_diag.qrtrUp = up ? 1u : 0u;
  if (up && g_qrtr) {
    qcom_qrtr_start(g_qrtr);
    printf("GaokunADSP: GLINK IPCRTR UP -> QRTR HELLO sent!\n");
  }
}

static void ipcrtrRxCb(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
  if (!g_qrtr) return;
  (void)qcom_qrtr_receive(g_qrtr, data, len);
  updateQrtrDiag();
}

static void gprStateCb(void *, QcomGlinkChannel *, int up) {
  g_diag.gprUp = up ? 1u : 0u;
  if (up) {
    printf("GaokunADSP: GLINK adsp_apps (GPR) UP!\n");
    if (g_diag.stage >= StGlink && g_diag.stage < StGpr) setStage(StGpr);
    gpr_spf_init(&g_spf, 0x2001u, 40u);
    g_nextSpfDeadline = 0;
  }
}

static void gprRxCb(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
  g_diag.gprRx++;
  if (g_spf.state != SpfReady) {
    int r = gpr_spf_receive(&g_spf, data, len);
    if (r == SpfIsReady) {
      setStage(StSpfReady);
      printf("GaokunADSP: AudioReach APM SPF READY! (queries=%u answers=%u)\n",
             g_spf.queries, g_spf.answers);
      return;
    } else if (r == SpfNotReady || r == SpfError) {
      clock_interval_to_deadline(250u, kMillisecondScale, &g_nextSpfDeadline);
      return;
    }
  }
  gaokun_adsp_gpr_rx_fn cb = __atomic_load_n(&g_gprExtRx, __ATOMIC_ACQUIRE);
  if (cb) cb(data, len);
}

static void gprStep() {
  if (!g_diag.gprUp || !g_glink || !g_gprCh) return;
  if (g_spf.state == SpfReady || g_spf.state == SpfGaveUp) return;
  uint64_t now = mach_absolute_time();
  if (g_spf.state == SpfWaiting) {
    if (g_nextSpfDeadline && now >= g_nextSpfDeadline) {
      (void)gpr_spf_timeout(&g_spf);
      clock_interval_to_deadline(250u, kMillisecondScale, &g_nextSpfDeadline);
    }
    return;
  }
  if (g_nextSpfDeadline && now < g_nextSpfDeadline) return;
  uint8_t pkt[GPR_HEADER_BYTES];
  uint32_t n = gpr_spf_next(&g_spf, pkt);
  if (n) {
    if (qcom_glink_send(g_glink, g_gprCh, pkt, n) == QcomGlinkOk) {
      g_diag.gprTx++;
      clock_interval_to_deadline(1000u, kMillisecondScale, &g_nextSpfDeadline);
    } else {
      // No remote intent yet; rewind probe state and retry shortly
      g_spf.state = SpfIdle;
      if (g_spf.queries) g_spf.queries--;
      clock_interval_to_deadline(100u, kMillisecondScale, &g_nextSpfDeadline);
    }
  }
}

static void serviceSmp2p() {
  if (!g_p2p.in) {
    if (volatile uint8_t *in = gaokun_qcom_bus_smem_find(&g_part, kItemSmp2pIn, nullptr)) {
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
    printf("GaokunADSP: SMP2P slave-kernel=0x%x (fatal=%u ready=%u handover=%u)\n",
           val, val & 1u, (val >> 1) & 1u, (val >> 2) & 1u);
  }
  if (chg & val & kFatal) {
    char txt[80];
    gaokun_qcom_bus_read_crash(kItemCrashAdsp, txt, sizeof(txt));
    if (txt[0]) {
      setNote("crash:", txt);
      printf("GaokunADSP: CRASH REASON: %s\n", txt);
    }
  }
  if ((val & kHandover) && !g_handedOver) {
    g_handedOver = true;
    gaokun_qcom_bus_rails_release();
  }
}

static IORecursiveLock *g_glinkLock = nullptr;

static void serviceGlink() {
  if (!g_glinkStarted || !g_glink) return;
  if (g_glinkLock) IORecursiveLockLock(g_glinkLock);
  if (!g_glink->rx.data) {
    uint32_t sz = 0;
    if (volatile uint8_t *rx = gaokun_qcom_bus_smem_find(&g_part, kItemGlinkRx, &sz)) {
      qcom_glink_set_rx(g_glink, rx, sz);
      printf("GaokunADSP: GLINK RX FIFO (480) len=%u\n", sz);
    }
  }
  (void)qcom_glink_poll(g_glink);
  g_diag.glinkVer = g_glink->version_agreed;
  g_diag.glinkRx = g_glink->rx_messages;
  g_diag.glinkTx = g_glink->tx_messages;
  if (g_glink->version_agreed && g_diag.stage >= StReady && g_diag.stage < StGlink) {
    setStage(StGlink);
    printf("GaokunADSP: GLINK version agreed!\n");
  }
  if (g_glink->unknown_opens && strncmp(g_diag.note, "crash:", 6) != 0) {
    setNote("ch:", g_glink->unknown_names);
  }
  if (g_glinkLock) IORecursiveLockUnlock(g_glinkLock);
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
    (void)waitEvents(slice);
    serviceSmp2p();
    serviceGlink();
  }
  return true;
}

static void adspWorker(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-adsp");
  IOSleep(6000); // Start after SLPI finishes FastRPC sensor registration

  if (gaokun_qcom_bus_init() != 0) {
    setFail(StBus, -12);
    thread_terminate(current_thread());
    return;
  }
  setStage(StBus);

  if (gaokun_qcom_bus_smem_partition(QCOM_SMEM_HOST_APPS, kRemotePidAdsp, &g_part) != 0) {
    setFail(StSurveyed, -2);
    thread_terminate(current_thread());
    return;
  }
  setStage(StSurveyed);

  // Decompress embedded LZ4 qcadsp8280.mbn and parse with QcomMdt
  size_t rawCap = gaokun_adsp_fw_raw_len;
  uint8_t *elf = static_cast<uint8_t *>(IOMalloc(rawCap));
  size_t rawLen = 0;
  int lzRc = elf ? gaokun_qcom_bus_lz4_decompress(gaokun_adsp_fw_lz4, gaokun_adsp_fw_lz4_len, elf, rawCap, &rawLen) : -12;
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

  int rc = gaokun_qcom_bus_smem_alloc(&g_part, kItemSmp2pOut, QCOM_SMP2P_ITEM_BYTES);
  if (rc) {
    setFail(StSmp2p, rc);
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  qcom_smp2p_init_out(&g_p2p,
                      reinterpret_cast<volatile uint32_t *>(gaokun_qcom_bus_smem_find(&g_part, kItemSmp2pOut, nullptr)),
                      0u, kRemotePidAdsp);
  (void)qcom_smp2p_add_entry(&g_p2p, "master-kernel");
  setStage(StSmp2p);

  gaokun_qcom_bus_ipcc_register(kIpccClientLpass, adspIpccCb, nullptr);
  gaokun_qcom_bus_ipcc_enable(kIpccClientLpass, QCOM_IPCC_SIGNAL_SMP2P);
  gaokun_qcom_bus_ipcc_enable(kIpccClientLpass, QCOM_IPCC_SIGNAL_GLINK_QMP);
  kickSmp2p();
  setStage(StDoorbells);

  (void)gaokun_qcom_bus_qmp_load_state("adsp", &g_diag.qmpState);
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
  gaokun_qcom_bus_clean_poc(mva, mbytes);
  uint64_t mphys = meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
  if (!gaokun_qcom_bus_scm_pas(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0),
                               kPasAdsp, mphys, 0, &g_diag.lastScmX0, &g_diag.lastScmX1)) {
    setFail(StLoaded, -1);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  uint64_t span = qcom_mdt_span(mdt);
  if (!span || span > kAdspSize) span = kAdspSize;
  if (!gaokun_qcom_bus_scm_pas(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0),
                               kPasAdsp, kAdspBase, span, &g_diag.lastScmX0, &g_diag.lastScmX1)) {
    setFail(StLoaded, -2);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }

  IODeviceMemory *pilDev = IODeviceMemory::withRange(kAdspBase, kAdspSize);
  IOMemoryMap *pilMap = pilDev ? pilDev->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
  OSSafeReleaseNULL(pilDev);
  if (!pilMap) {
    setFail(StLoaded, -12);
    meta->complete(); meta->release();
    gaokun_qcom_bus_rails_release();
    IOFree(mdt, sizeof(QcomMdtImage));
    IOFree(elf, rawCap);
    thread_terminate(current_thread());
    return;
  }
  uint8_t *pilVa = reinterpret_cast<uint8_t *>(pilMap->getVirtualAddress());
  for (unsigned i = 0; i < mdt->count; ++i) {
    const QcomMdtSegment &s = mdt->segment[i];
    if (!s.load) continue;
    uint64_t at = 0;
    if (qcom_mdt_place(mdt, i, kAdspBase, kAdspSize, &at) != 0) continue;
    uint8_t *dst = pilVa + at;
    if (s.file_size) memcpy(dst, elf + s.file_offset, (size_t)s.file_size);
    if (s.memory_size > s.file_size) bzero(dst + s.file_size, (size_t)(s.memory_size - s.file_size));
  }
  __asm__ volatile("dsb sy" ::: "memory");
  pilMap->release();
  IOFree(elf, rawCap);
  IOFree(mdt, sizeof(QcomMdtImage));
  setStage(StLoaded);

  uint64_t began = mach_absolute_time();
  if (!gaokun_qcom_bus_scm_pas(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0),
                               kPasAdsp, 0, 0, &g_diag.lastScmX0, &g_diag.lastScmX1)) {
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
    char txt[80];
    gaokun_qcom_bus_read_crash(kItemCrashAdsp, txt, sizeof(txt));
    if (txt[0]) setNote("crash:", txt);
    setFail(StReady, ready ? -5 : -60);
    (void)gaokun_qcom_bus_scm_pas(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0),
                                  kPasAdsp, 0, 0, nullptr, nullptr);
    if (!g_handedOver) gaokun_qcom_bus_rails_release();
    thread_terminate(current_thread());
    return;
  }
  setStage(StReady);
  printf("GaokunADSP: ADSP READY in %d ms!\n", g_diag.readyMs);

  // Start GLINK-SMEM + QRTR ("IPCRTR") + GPR ("adsp_apps")!
  if (gaokun_qcom_bus_smem_alloc(&g_part, kItemGlinkDesc, 32u) != 0 ||
      gaokun_qcom_bus_smem_alloc(&g_part, kItemGlinkTx, kGlinkFifoSz) != 0) {
    setFail(StGlink, -12);
    thread_terminate(current_thread());
    return;
  }
  uint32_t txSz = 0;
  volatile uint32_t *desc = reinterpret_cast<volatile uint32_t *>(gaokun_qcom_bus_smem_find(&g_part, kItemGlinkDesc, nullptr));
  volatile uint8_t *txf = gaokun_qcom_bus_smem_find(&g_part, kItemGlinkTx, &txSz);
  g_glink = static_cast<QcomGlink *>(IOMallocZero(sizeof(QcomGlink)));
  g_qrtr = static_cast<QcomQrtr *>(IOMallocZero(sizeof(QcomQrtr)));
  g_ipcrtrBuf = static_cast<uint8_t *>(IOMallocZero(16u * 4096u));
  g_gprBuf = static_cast<uint8_t *>(IOMallocZero(16u * 1024u));
  if (!desc || !txf || !g_glink || !g_qrtr || !g_ipcrtrBuf || !g_gprBuf) {
    setFail(StGlink, -12);
    thread_terminate(current_thread());
    return;
  }
  QcomGlinkFifo txFifo = {&desc[1], &desc[0], txf, txSz};
  QcomGlinkFifo rxFifo = {&desc[3], &desc[2], nullptr, 0};
  qcom_glink_init(g_glink, txFifo, rxFifo, kickGlink, nullptr);
  qcom_qrtr_init(g_qrtr, 1u, qrtrSendCb, nullptr);
  (void)qcom_qrtr_add_service(g_qrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, 1u, servlocCb, nullptr);
  const QcomGlinkClient ipcrtrCli = {ipcrtrStateCb, ipcrtrRxCb};
  g_ipcrtrCh = qcom_glink_channel(g_glink, "IPCRTR", 4096u, 16u, g_ipcrtrBuf, &ipcrtrCli, nullptr, 0);
  const QcomGlinkClient gprCli = {gprStateCb, gprRxCb};
  g_gprCh = qcom_glink_channel(g_glink, "adsp_apps", 1024u, 16u, g_gprBuf, &gprCli, nullptr, 0);
  g_glinkStarted = true;
  serviceGlink();

  for (;;) {
    (void)waitEvents(20u);
    serviceSmp2p();
    serviceGlink();
    if (g_glinkLock) IORecursiveLockLock(g_glinkLock);
    gprStep();
    if (g_glinkLock) IORecursiveLockUnlock(g_glinkLock);
  }
}

} // anonymous namespace

extern "C" int gaokun_adsp_is_spf_ready(void) {
  return (g_diag.stage >= StSpfReady && g_diag.gprUp && g_glink && g_gprCh) ? 1 : 0;
}

extern "C" void gaokun_adsp_gpr_set_rx(gaokun_adsp_gpr_rx_fn cb) {
  __atomic_store_n(&g_gprExtRx, cb, __ATOMIC_RELEASE);
}

extern "C" int gaokun_adsp_gpr_send(const uint8_t *pkt, uint32_t len) {
  if (!g_diag.gprUp || !g_glink || !g_gprCh || !pkt || !len) return -1;
  if (g_glinkLock) IORecursiveLockLock(g_glinkLock);
  int rc = qcom_glink_send(g_glink, g_gprCh, pkt, len);
  if (rc == QcomGlinkOk) g_diag.gprTx++;
  if (g_glinkLock) IORecursiveLockUnlock(g_glinkLock);
  wake(kEvGlink);
  return (rc == QcomGlinkOk) ? 0 : -11;
}

extern "C" void gaokun_adsp_probe(void) {
  unsigned en = 0;
  if (!PE_parse_boot_argn("gaokun-adsp", &en, sizeof(en)) || en != 1u) return;
  g_adspEnabled = 1;
  if (!g_glinkLock) g_glinkLock = IORecursiveLockAlloc();
  thread_t th = nullptr;
  if (kernel_thread_start(adspWorker, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  }
}

extern "C" void gaokun_adsp_diag_print(int sec) {
  if (!g_adspEnabled) return;
  printf("[GAOKUN-DIAG +%ds] ADSP: st=%d err=%d scm=(%lld,%llu) qmp=%d rail=(%u,%u) rdy=%dms smp=0x%x irq=%u gl=(v%u,rx%u,tx%u) qr=(up%u,h%u,n%u,s%u,sl%u)[%s] gpr=(up%u,tx%u,rx%u,spf=%u,ans=%u,st=%u) %s\n",
         sec, g_diag.stage, g_diag.err, g_diag.lastScmX0, g_diag.lastScmX1,
         g_diag.qmpState, g_diag.lcxIdx, g_diag.lmxIdx, g_diag.readyMs,
         (unsigned)g_diag.smp2pIn, g_diag.adspIrqs,
         g_diag.glinkVer, g_diag.glinkRx, g_diag.glinkTx,
         g_diag.qrtrUp, g_diag.qrtrHello, g_diag.qrtrNode, g_diag.qrtrRemCnt, g_diag.servlocReq,
         g_diag.qrtrSvcs[0] ? g_diag.qrtrSvcs : "-",
         g_diag.gprUp, g_diag.gprTx, g_diag.gprRx, g_spf.state, g_spf.answers, g_spf.last_status,
         g_diag.note[0] ? g_diag.note : "-");
}
