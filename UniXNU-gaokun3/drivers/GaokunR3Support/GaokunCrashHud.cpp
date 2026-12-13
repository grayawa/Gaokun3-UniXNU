// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunCrashHud.cpp: Zero-overhead kernel process-exit recorder & toggleable framebuffer Crash HUD.
// Records non-normal process exits (signals, OS exit reasons, CS_KILLED, and key daemon/app exits)
// directly from XNU exit_with_reason(), and renders a dark overlay only when toggled on via
// Vol+ + Vol- (physical buttons) or Ctrl + Alt + D (keyboard).

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "GaokunCamAbi.h"

extern "C" {
extern bool gaokun_nvme_hud(char *line, size_t size);
extern bool gaokun_nvme_detail(unsigned row, char *line, size_t size);
extern unsigned int vm_page_free_count;
extern uint64_t gaokun_dczva_emul_count;
extern volatile uint32_t native_legacy_transfer_calls;
extern int gaokun_query_var_free_mb(int *);
extern void gaokun_als_get_hud_stats(int *st, uint32_t *rx, uint32_t *tx,
                                     uint32_t *cp, uint32_t *sp, uint32_t *ri,
                                     uint32_t *lux, uint32_t *raw);
extern void gaokun_als_get_hud_detail(uint32_t *uc, uint32_t *op, uint32_t *opf, uint32_t *cl,
                                      uint32_t *blp, uint32_t *blv, uint32_t *ak,
                                      char *lastKey, size_t lastKeyCap,
                                      uint32_t *riHistOut, uint32_t *riHistLenOut);
extern void gaokun_als_get_hud_queue(uint32_t *ucType, uint32_t *openOpts, uint32_t *ucState,
                                     uint32_t *hasQ, uint32_t *hasPort, uint32_t *enq,
                                     uint32_t *drop, uint32_t *lastType, uint32_t *qOpts,
                                     uint32_t *qNotify, uint32_t *qHead, uint32_t *qTail);
extern void gaokun_als_get_hud_auto(int32_t *dba, uint32_t *aim);
extern void gaokun_bl_get_hud_stats(int *st, uint32_t *req, uint32_t *lvl,
                                    uint32_t *ok, uint32_t *fail);
extern void gaokun_bl_get_hud_fade(uint32_t *fadeCnt);
extern void gaokun_bl_get_hud_nits(uint32_t *nitsCnt);
extern void gaokun_bt_get_hud_stats(int *st, int *err, uint32_t *rails, int *smmuRc,
                                    uint32_t *lb, uint32_t *baud, uint16_t *mfr,
                                    uint32_t *soc, uint16_t *rom, uint16_t *patch,
                                    uint16_t *lmpSub, uint32_t *tx, uint32_t *rx);
extern void gaokun_bt_get_hud_dbg(uint32_t *skState, uint32_t *skErr, uint32_t act[4],
                                  uint32_t *tlvSent, uint32_t *tlvAcks,
                                  uint32_t *geniState, int *geniErr,
                                  uint32_t *h2c, uint32_t *c2h,
                                  char *fwOut, size_t fwCap);
extern void gaokun_wifi_get_hud_stats(int *st, int *err, uint32_t *rails, uint32_t *gdscOn,
                                      uint32_t *pcs, uint16_t *vid, uint16_t *did,
                                      uint16_t *lnkSta, uint32_t *lnkMs);
extern void gaokun_wifi_get_hud_dbg(uint32_t *bar0, uint32_t *mhiVer, uint32_t *mhiStat,
                                    uint32_t *bhiEe, uint32_t *tcsrSoc, uint32_t *sidCfg,
                                    uint32_t *sidOff, uint32_t *haltMask);
extern void gaokun_wifi_get_hud_stack(uint32_t *cpStep, uint32_t *athStage, int *lastErr,
                                      uint32_t *arenaMode, uint64_t *arenaPa,
                                      uint32_t *msiCnt, uint32_t *fwMask,
                                      uint32_t *staState, int32_t *rssi, uint32_t *freq,
                                      int *bssCnt, uint64_t *ctrlConn,
                                      uint32_t *ctrlRx, uint32_t *ctrlTx,
                                      char *lastNote, size_t lastNoteCap);
extern void gaokun_wifi_get_hud_net(uint32_t *ifUp, uint32_t *ipAddr,
                                    uint64_t *rxPkts, uint64_t *txPkts,
                                    uint32_t *power, int32_t *assocRes);
extern void gaokun_power_get_hud_detail(char *buf, size_t bufLen);
extern void gaokun_epss_get_hud_stats(uint32_t *d0MHz, uint32_t *d1MHz,
                                      uint32_t *l3MHz, uint32_t *state);
extern void gaokun_ec_get_hud_lid(uint32_t *lidOpen, uint32_t *lidEvents, uint8_t *lidRaw);
extern void gaokun_camera_get_hud_stats(int *st, uint32_t *det, uint32_t *gdsc,
                                        uint32_t *cci1Ver, uint32_t *cci2Ver,
                                        int32_t *fHi, int32_t *fS5k, int32_t *fEe,
                                        int32_t *rOv, int32_t *rS5k, int32_t *rEe,
                                        uint32_t *ms);
extern void gaokun_camera_get_c4_stats(int *st, uint32_t *det, uint32_t *pll0, uint32_t *pll2,
                                       uint32_t *pkts, uint32_t *ecc, uint32_t *crc,
                                       uint32_t *vfeBus0, uint32_t *vfeBus1, int *smmuRc,
                                       uint32_t *wrKb, uint32_t *mean, uint32_t *lo, uint32_t *hi,
                                       uint32_t *exp, uint32_t *gain, uint32_t *frames);
extern void gaokun_camera_get_r4_stats(int *st, uint32_t *det, uint32_t *pll0, uint32_t *pll2,
                                       uint32_t *pkts, uint32_t *ecc, uint32_t *crc,
                                       uint32_t *vfeBus0, uint32_t *vfeBus1, int *smmuRc,
                                       uint32_t *wrKb, uint32_t *mean, uint32_t *lo, uint32_t *hi,
                                       uint32_t *exp, uint32_t *gain, uint32_t *frames);
extern const uint32_t *gaokun_camera_get_preview(uint32_t *outW, uint32_t *outH);
extern const uint32_t *gaokun_camera_get_rear_preview(uint32_t *outW, uint32_t *outH);
extern void gaokun_camera_get_ul_stats(int *svcSt, int *opens, int *closes, int *reqs, int *refused, int *maps,
                                       uint32_t *activeCam, uint64_t *seq, uint32_t *cr, uint32_t *stCnt,
                                       uint32_t *spCnt, uint32_t *frOut, uint32_t *stlCnt, int32_t *ulErr,
                                       char *unkProp, size_t unkCap, char *setProp, size_t setCap);
extern void gaokun_camera_get_ul_detail(uint32_t *devGet, uint32_t *strGet, uint32_t *setCnt,
                                        uint32_t *invCnt, char *lastGet, size_t lastGetCap);
extern void gaokun_camera_get_frame_diagnostics(GaokunCamFrameDiagnostics *out);
extern volatile int native_gpu_addon6_stage;
extern volatile int native_gpu_addon6_status;
extern uint32_t gaokun_buttons_get_power_taps(void);
extern uint32_t gaokun_bl_get_off_count(void);
extern volatile int native_gpu_addon5_stage;
extern volatile int native_gpu_addon5_status;
extern volatile int native_cryptex_os_stage;
extern volatile int native_cryptex_os_status;
extern volatile int native_ls_store_status;
extern volatile int native_staged_apps_stage;
extern volatile int native_staged_apps_mib;
extern volatile int native_staged_apps_failed;
extern volatile int native_staged_apps_error;
extern volatile int gaokun_safari_camera_ui_status;
extern volatile int gaokun_bt_exec_trace[8];
extern volatile int gaokun_wifi_exec_trace[4];
extern uint32_t gaokun_bt_get_dt_found(void);
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);

void gaokun_record_proc_exit(int pid, const char *comm, int rv,
                             uint32_t ns, uint64_t code, const char *desc, uint32_t cs_killed);
void gaokun_record_proc_exec(int pid, const char *name, int err);
void gaokun_record_lookup_fail(int pid, const char *name, int err, const char *path);
void gaokun_record_user_abort(int pid, uint64_t pc, uint64_t lr,
                              uint64_t far, uint32_t esr, uint64_t code0, uint32_t instr);
void gaokun_crash_hud_toggle(void);
void gaokun_crash_hud_probe(void);
void gaokun_hud_emergency_banner(const char *msg);
}

namespace {

static constexpr unsigned kMaxEntries = 64u;
static constexpr unsigned kKeyMaxEntries = 8u;
static constexpr unsigned kVisibleRecentRows = 28u;

struct CrashEntry {
  uint32_t seq = 0;
  uint32_t uptimeSec = 0;
  int      pid = 0;
  uint8_t  sig = 0;
  uint8_t  status = 0;
  uint8_t  csKilled = 0;
  uint32_t ns = 0;
  uint32_t freeMb = 0;
  uint64_t code = 0;
  char     comm[36] = {};
  char     desc[128] = {};
};

static constexpr unsigned kMaxFaults = 32u;
struct FaultRec {
  int      pid = 0;
  uint64_t pc = 0;
  uint64_t lr = 0;
  uint64_t far = 0;
  uint64_t code0 = 0;
  uint32_t esr = 0;
  uint32_t instr = 0;
  uint32_t uptimeSec = 0;
};

static constexpr unsigned kMaxLookups = 16u;
struct LookupRec {
  int      pid = 0;
  int      err = 0;
  uint32_t uptimeSec = 0;
  char     name[24] = {};
  char     path[80] = {};
};

static CrashEntry        g_ring[kMaxEntries];
static CrashEntry        g_keyRing[kKeyMaxEntries];
static FaultRec          g_faults[kMaxFaults];
static LookupRec         g_lookups[kMaxLookups];
static volatile uint32_t g_totalCount = 0;
static volatile uint32_t g_keyCount = 0;
static volatile uint32_t g_faultWrite = 0;
static volatile uint32_t g_lookupWrite = 0;
static volatile uint32_t g_exMs = 0;
static volatile uint32_t g_exWc = 0;
static volatile uint32_t g_exGpu = 0;
static volatile uint32_t g_exNet = 0;
static volatile uint32_t g_exSaf = 0;
static volatile uint32_t g_exErr = 0;
static char              g_lastXpcLu[76] = "-";
static char              g_lastWebLu[76] = "-";
static volatile uint32_t g_respawnKills = 0;
static volatile uint32_t g_iconKills = 0;
static uint32_t          g_lastRespawnSec = 0;
static uint32_t          g_lastIconSec = 0;
static bool              g_hasRespawn = false;
static bool              g_hasIcon = false;
static volatile uint8_t  g_spin = 0;
static volatile uint32_t g_hudVisible = 0;
static volatile int      g_hudThreadStarted = 0;
static volatile uint32_t *volatile g_fbVa = nullptr;
static uint32_t          g_fbW = 0;
static uint32_t          g_fbH = 0;
static uint32_t          g_fbStride = 0;
static uint32_t          g_fbMaxWords = 0;
static volatile uint32_t g_emergencyActive = 0;
static char              g_emergencyMsg[160] = {};
extern "C" const char *gaokun_apfs_log_row(unsigned);

static void drawEmergencyBanner(volatile uint32_t *fb, uint32_t W, uint32_t H,
                                uint32_t strideWords, uint32_t maxWords,
                                const char *msg);

// Classic 5x7 ASCII bitmap font (0x20..0x7E), column-major, bit 0 = top row, bit 6 = bottom row.
static const uint8_t kFont5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5f, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
    {0x14, 0x7f, 0x14, 0x7f, 0x14}, // '#'
    {0x24, 0x2a, 0x7f, 0x2a, 0x12}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '''
    {0x00, 0x1c, 0x22, 0x41, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1c, 0x00}, // ')'
    {0x14, 0x08, 0x3e, 0x08, 0x14}, // '*'
    {0x08, 0x08, 0x3e, 0x08, 0x08}, // '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
    {0x3e, 0x51, 0x49, 0x45, 0x3e}, // '0'
    {0x00, 0x42, 0x7f, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4b, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7f, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3c, 0x4a, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1e}, // '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
    {0x32, 0x49, 0x79, 0x41, 0x3e}, // '@'
    {0x7e, 0x11, 0x11, 0x11, 0x7e}, // 'A'
    {0x7f, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3e, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7f, 0x41, 0x41, 0x22, 0x1c}, // 'D'
    {0x7f, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7f, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3e, 0x41, 0x49, 0x49, 0x7a}, // 'G'
    {0x7f, 0x08, 0x08, 0x08, 0x7f}, // 'H'
    {0x00, 0x41, 0x7f, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3f, 0x01}, // 'J'
    {0x7f, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7f, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7f, 0x02, 0x0c, 0x02, 0x7f}, // 'M'
    {0x7f, 0x04, 0x08, 0x10, 0x7f}, // 'N'
    {0x3e, 0x41, 0x41, 0x41, 0x3e}, // 'O'
    {0x7f, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3e, 0x41, 0x51, 0x21, 0x5e}, // 'Q'
    {0x7f, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7f, 0x01, 0x01}, // 'T'
    {0x3f, 0x40, 0x40, 0x40, 0x3f}, // 'U'
    {0x1f, 0x20, 0x40, 0x20, 0x1f}, // 'V'
    {0x3f, 0x40, 0x38, 0x40, 0x3f}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
    {0x00, 0x7f, 0x41, 0x41, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // '\'
    {0x00, 0x41, 0x41, 0x7f, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // '_'
    {0x00, 0x01, 0x02, 0x04, 0x00}, // '`'
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 'a'
    {0x7f, 0x48, 0x44, 0x44, 0x38}, // 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 'c'
    {0x38, 0x44, 0x44, 0x48, 0x7f}, // 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 'e'
    {0x08, 0x7e, 0x09, 0x01, 0x02}, // 'f'
    {0x0c, 0x52, 0x52, 0x52, 0x3e}, // 'g'
    {0x7f, 0x08, 0x04, 0x04, 0x78}, // 'h'
    {0x00, 0x44, 0x7d, 0x40, 0x00}, // 'i'
    {0x20, 0x40, 0x44, 0x3d, 0x00}, // 'j'
    {0x7f, 0x10, 0x28, 0x44, 0x00}, // 'k'
    {0x00, 0x41, 0x7f, 0x40, 0x00}, // 'l'
    {0x7c, 0x04, 0x18, 0x04, 0x78}, // 'm'
    {0x7c, 0x08, 0x04, 0x04, 0x78}, // 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 'o'
    {0x7c, 0x14, 0x14, 0x14, 0x08}, // 'p'
    {0x08, 0x14, 0x14, 0x18, 0x7c}, // 'q'
    {0x7c, 0x08, 0x04, 0x04, 0x08}, // 'r'
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 's'
    {0x04, 0x3f, 0x44, 0x40, 0x20}, // 't'
    {0x3c, 0x40, 0x40, 0x20, 0x7c}, // 'u'
    {0x1c, 0x20, 0x40, 0x20, 0x1c}, // 'v'
    {0x3c, 0x40, 0x30, 0x40, 0x3c}, // 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 'x'
    {0x0c, 0x50, 0x50, 0x50, 0x3c}, // 'y'
    {0x44, 0x64, 0x54, 0x4c, 0x44}, // 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00}, // '{'
    {0x00, 0x00, 0x7f, 0x00, 0x00}, // '|'
    {0x00, 0x41, 0x36, 0x08, 0x00}, // '}'
    {0x10, 0x08, 0x08, 0x10, 0x08}, // '~'
};

static uint32_t getUptimeSec() {
  uint64_t absNow = 0, ns = 0;
  clock_get_uptime(&absNow);
  absolutetime_to_nanoseconds(absNow, &ns);
  return (uint32_t)(ns / 1000000000ULL);
}

static bool containsSubstr(const char *hay, const char *needle) {
  if (!hay || !needle || !*needle) return false;
  size_t nlen = strlen(needle);
  for (const char *p = hay; *p; ++p) {
    if (strncmp(p, needle, nlen) == 0) return true;
  }
  return false;
}

static bool isKeyUiOrDaemon(const char *comm) {
  static const char *const kWatch[] = {
      "Preferences",   "MobileSafari",  "SpringBoard", "backboardd",
      "runningboardd", "ReportCrash",   "osanalytics", "launchd",
      "WindowServer",  "mediaserverd",  "CoreAudio",   "Accessibility",
      "WebContent",    "WebKit",      "GPUExtension","Networking",
      "com.apple.Safari", "bluetoothd", "BlueTool",
      "xpcproxy",      "wifid",       "configd",     "wpa_supplicant",
  };
  for (unsigned i = 0; i < sizeof(kWatch) / sizeof(kWatch[0]); ++i) {
    if (containsSubstr(comm, kWatch[i])) return true;
  }
  return false;
}

static bool isRootCritical(const char *comm, uint32_t ns, uint32_t cs_killed) {
  if (ns == 1u || cs_killed != 0u) return true;
  static const char *const kRootWatch[] = {
      "backboardd",    "SpringBoard",   "Preferences",  "MobileSafari",
      "runningboardd", "launchd",       "Accessibility","ReportCrash",
      "mediaserverd",  "audiomxd",      "WindowServer", "bluetoothd",  "BlueTool",
      "wifid",         "configd",       "wpa_supplicant",
  };
  for (unsigned i = 0; i < sizeof(kRootWatch) / sizeof(kRootWatch[0]); ++i) {
    if (containsSubstr(comm, kRootWatch[i])) return true;
  }
  return false;
}

static const char *nsShortName(uint32_t ns) {
  switch (ns) {
    case 0:  return "NONE";
    case 1:  return "JETSAM";
    case 2:  return "SIG";
    case 3:  return "CS";
    case 4:  return "HANG";
    case 6:  return "DYLD";
    case 7:  return "XPC";
    case 8:  return "OBJC";
    case 9:  return "EXEC";
    case 10: return "SB";
    case 11: return "TCC";
    case 12: return "RCRASH";
    case 13: return "CA";
    case 15: return "RBS";
    case 18: return "LIBSYS";
    case 19: return "FOUND";
    case 20: return "WDOG";
    case 21: return "METAL";
    case 23: return "GUARD";
    case 24: return "ANALYT";
    case 25: return "SANDBOX";
    case 26: return "SEC";
    case 28: return "PAC";
    case 30: return "PORT";
    case 31: return "WEBKIT";
    default: return "OTHER";
  }
}

static void spinLock() {
  while (__atomic_test_and_set(&g_spin, __ATOMIC_ACQUIRE)) {
    __asm__ volatile("yield");
  }
}

static void spinUnlock() {
  __atomic_clear(&g_spin, __ATOMIC_RELEASE);
}

static inline void putLandscapePx(volatile uint32_t *fb, uint32_t W, uint32_t H,
                                uint32_t strideWords, uint32_t maxWords,
                                uint32_t lx, uint32_t ly, uint32_t color) {
  if (lx >= H || ly >= W) return;
  uint32_t px = (W - 1u) - ly;
  uint32_t py = lx;
  uint32_t idx = py * strideWords + px;
  if (idx < maxWords) fb[idx] = color;
}

static void fillLandscapeRect(volatile uint32_t *fb, uint32_t W, uint32_t H,
                              uint32_t strideWords, uint32_t maxWords,
                              uint32_t lx0, uint32_t ly0, uint32_t lw, uint32_t lh,
                              uint32_t color) {
  uint32_t lx1 = lx0 + lw;
  uint32_t ly1 = ly0 + lh;
  if (lx1 > H) lx1 = H;
  if (ly1 > W) ly1 = W;
  for (uint32_t lx = lx0; lx < lx1; ++lx) {
    uint32_t rowBase = lx * strideWords;
    if (rowBase >= maxWords) break;
    for (uint32_t ly = ly0; ly < ly1; ++ly) {
      uint32_t px = (W - 1u) - ly;
      uint32_t idx = rowBase + px;
      if (idx < maxWords) fb[idx] = color;
    }
  }
}

static void drawChar2x(volatile uint32_t *fb, uint32_t W, uint32_t H,
                       uint32_t strideWords, uint32_t maxWords,
                       uint32_t lx, uint32_t ly, char ch, uint32_t fg) {
  unsigned code = static_cast<unsigned char>(ch);
  if (code < 0x20u || code > 0x7eu) code = static_cast<unsigned char>('?');
  const uint8_t *glyph = kFont5x7[code - 0x20u];
  for (uint32_t cx = 0; cx < 5u; ++cx) {
    uint8_t col = glyph[cx];
    for (uint32_t cy = 0; cy < 7u; ++cy) {
      if (col & (1u << cy)) {
        uint32_t bx = lx + cx * 2u;
        uint32_t by = ly + cy * 2u;
        putLandscapePx(fb, W, H, strideWords, maxWords, bx, by, fg);
        putLandscapePx(fb, W, H, strideWords, maxWords, bx + 1u, by, fg);
        putLandscapePx(fb, W, H, strideWords, maxWords, bx, by + 1u, fg);
        putLandscapePx(fb, W, H, strideWords, maxWords, bx + 1u, by + 1u, fg);
      }
    }
  }
}

static void drawStr2x(volatile uint32_t *fb, uint32_t W, uint32_t H,
                      uint32_t strideWords, uint32_t maxWords,
                      uint32_t lx, uint32_t ly, uint32_t maxX,
                      const char *s, uint32_t fg) {
  if (!s) return;
  for (uint32_t x = lx; *s && (x + 10u) <= maxX; ++s, x += 12u) {
    drawChar2x(fb, W, H, strideWords, maxWords, x, ly, *s, fg);
  }
}

static void crashHudThread(void *, wait_result_t) {
  thread_set_thread_name(current_thread(), "gaokun-crash-hud");

  PE_Video video = {};
  if (PE_current_console(&video) || !video.v_baseAddr ||
      video.v_width < 800u || video.v_height < 800u ||
      video.v_depth != 32u || video.v_rowBytes < video.v_width * 4u) {
    printf("GaokunCrashHUD: invalid console video (%lux%lu depth=%lu base=0x%lx)\n",
           video.v_width, video.v_height, video.v_depth, video.v_baseAddr);
    thread_terminate(current_thread());
    return;
  }

  const uint32_t W = static_cast<uint32_t>(video.v_width);
  const uint32_t H = static_cast<uint32_t>(video.v_height);
  const uint32_t strideWords = static_cast<uint32_t>(video.v_rowBytes / 4u);
  const uint64_t fbBytes = video.v_rowBytes * video.v_height;
  IODeviceMemory *mem = IODeviceMemory::withRange(video.v_baseAddr, fbBytes);
  IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
  if (mem) mem->release();
  if (!map || !map->getVirtualAddress()) {
    if (map) map->release();
    printf("GaokunCrashHUD: FB map failed\n");
    thread_terminate(current_thread());
    return;
  }

  volatile uint32_t *fb = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
  const uint32_t maxWords = static_cast<uint32_t>(fbBytes / 4u);
  g_fbW = W;
  g_fbH = H;
  g_fbStride = strideWords;
  g_fbMaxWords = maxWords;
  __atomic_store_n(&g_fbVa, fb, __ATOMIC_RELEASE);

  const uint32_t boxX = 40u;
  const uint32_t boxY = 32u;
  const uint32_t boxW = (H > 80u) ? (H - 80u) : H;
  const uint32_t boxH = (W > 96u) ? (W - 96u) : W;
  const uint32_t textX = boxX + 16u;
  const uint32_t textMaxX = boxX + boxW - 16u;

  int varFreeMb = -1, varTotalMb = -1;
  uint32_t tick = 0;
  uint32_t prevSecSwaps = native_legacy_transfer_calls;
  uint32_t dSwaps = 0;

  for (;;) {
    IOSleep(250);
    const uint32_t swapsNow = native_legacy_transfer_calls;
    if ((tick & 3u) == 0u) {
      dSwaps = swapsNow - prevSecSwaps;
      prevSecSwaps = swapsNow;
    }
    if (__atomic_load_n(&g_hudVisible, __ATOMIC_ACQUIRE) == 0u) {
      ++tick;
      continue;
    }

    if ((tick++ & 3u) == 0u || varFreeMb < 0) {
      varFreeMb = gaokun_query_var_free_mb(&varTotalMb);
    }

    CrashEntry snap[kVisibleRecentRows];
    CrashEntry keySnap[kKeyMaxEntries];
    char xpcLuSnap[76] = {};
    char webLuSnap[76] = {};
    boolean_t prev = ml_set_interrupts_enabled(FALSE);
    spinLock();
    strlcpy(xpcLuSnap, g_lastXpcLu, sizeof(xpcLuSnap));
    strlcpy(webLuSnap, g_lastWebLu, sizeof(webLuSnap));
    uint32_t tot = g_totalCount;
    uint32_t rsp = g_respawnKills;
    uint32_t ics = g_iconKills;
    uint32_t show = (tot < kVisibleRecentRows) ? tot : kVisibleRecentRows;
    for (uint32_t k = 0; k < show; ++k) {
      uint32_t idx = (tot - 1u - k) % kMaxEntries;
      snap[k] = g_ring[idx];
    }
    uint32_t ktot = g_keyCount;
    uint32_t kshow = (ktot < kKeyMaxEntries) ? ktot : kKeyMaxEntries;
    for (uint32_t k = 0; k < kshow; ++k) {
      uint32_t idx = (ktot - 1u - k) % kKeyMaxEntries;
      keySnap[k] = g_keyRing[idx];
    }
    spinUnlock();
    ml_set_interrupts_enabled(prev);

    const uint32_t upSec = getUptimeSec();
    const uint32_t ramFreeMb = static_cast<uint32_t>(static_cast<uint64_t>(vm_page_free_count) >> 8);
    const uint32_t ramTotalMb = static_cast<uint32_t>(max_mem >> 20);
    const uint32_t swaps = swapsNow;

    // Background + 2 px border
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, boxW, boxH, 0xFF0C1220u);
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, boxW, 2u, 0xFF00D0FFu);
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY + boxH - 2u, boxW, 2u, 0xFF00D0FFu);
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, 2u, boxH, 0xFF00D0FFu);
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX + boxW - 2u, boxY, 2u, boxH, 0xFF00D0FFu);

    char line[256];
    const unsigned long long zva =
        static_cast<unsigned long long>(__atomic_load_n(&gaokun_dczva_emul_count, __ATOMIC_RELAXED));
    snprintf(line, sizeof(line),
             "GAOKUN CRASH HUD (Vol+&Vol- / Ctrl+Alt+D) | t=%us | RAM=%u/%uMB | /var free=%d/%dMiB | sw=%u(+%u/s) | tot=%u rsp=%u ics=%u zva=%llu",
             upSec, ramFreeMb, ramTotalMb, varFreeMb, varTotalMb, swaps, dSwaps, tot, rsp, ics, zva);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 14u, textMaxX, line, 0xFFFFE066u);

    snprintf(line, sizeof(line),
             "ns: 1=JETSAM 2=SIG 3=CS 6=DYLD 9=EXEC 10=SB 13=CA 15=RBS 20=WDOG 23=GUARD 25=SANDBOX 28=PAC");
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 36u, textMaxX, line, 0xFF9AA8B8u);

    int alsSt = 0, blSt = 0;
    uint32_t alsRx = 0, alsTx = 0, alsCp = 0, alsSp = 0, alsRi = 0, alsLux = 0, alsRaw = 0;
    uint32_t blReq = 0, blNits = 0, blLvl = 0, blOk = 0, blFail = 0, blFade = 0;
    gaokun_als_get_hud_stats(&alsSt, &alsRx, &alsTx, &alsCp, &alsSp, &alsRi, &alsLux, &alsRaw);
    gaokun_bl_get_hud_stats(&blSt, &blReq, &blLvl, &blOk, &blFail);
    gaokun_bl_get_hud_fade(&blFade);
    gaokun_bl_get_hud_nits(&blNits);
    snprintf(line, sizeof(line),
             "ALS: st=%d rx=%u tx=%u cp=%u sp=%u ri=%uus lux=%u raw=%u | BL: st=%d req=%u nt=%u lvl=%u/4095 ok=%u fail=%u fd=%u",
             alsSt, alsRx, alsTx, alsCp, alsSp, alsRi, alsLux, alsRaw,
             blSt, blReq, blNits, blLvl, blOk, blFail, blFade);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 58u, textMaxX, line, 0xFF66FF99u);

    uint32_t alsUc = 0, alsOp = 0, alsOpf = 0, alsCl = 0;
    uint32_t alsBlp = 0, alsBlv = 0, alsAk = 0, alsAim = 0, riHist[4] = {}, riHistLen = 0;
    int32_t alsDba = -1;
    char alsKey[24] = "-";
    gaokun_als_get_hud_detail(&alsUc, &alsOp, &alsOpf, &alsCl,
                              &alsBlp, &alsBlv, &alsAk, alsKey, sizeof(alsKey),
                              riHist, &riHistLen);
    gaokun_als_get_hud_auto(&alsDba, &alsAim);
    char riBuf[48];
    if (riHistLen == 0u) {
      snprintf(riBuf, sizeof(riBuf), "-");
    } else {
      size_t pos = 0;
      riBuf[0] = '\0';
      for (uint32_t i = 0; i < riHistLen && i < 4u && pos + 1u < sizeof(riBuf); ++i) {
        int n = snprintf(riBuf + pos, sizeof(riBuf) - pos, "%s%u",
                         (i > 0u) ? ">" : "", riHist[i] / 1000u);
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(riBuf) - pos) {
          pos = sizeof(riBuf) - 1u;
          break;
        }
        pos += static_cast<size_t>(n);
      }
      riBuf[pos] = '\0';
    }
    snprintf(line, sizeof(line),
             "ALS-DBG: uc=%u op=%u/%u cl=%u ri_ms=%s blp=%u(%u) ak=%u(%s) dba=%d aim=%u",
             alsUc, alsOp, alsOpf, alsCl, riBuf, alsBlp, alsBlv, alsAk, alsKey, alsDba, alsAim);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 78u, textMaxX, line, 0xFF88DDFFu);

    uint32_t qUcType = 0, qOpenOpts = 0, qUcState = 0, qHasQ = 0, qHasPort = 0;
    uint32_t qEnq = 0, qDrop = 0, qLastType = 0, qOpts = 0, qNotify = 0, qHead = 0, qTail = 0;
    gaokun_als_get_hud_queue(&qUcType, &qOpenOpts, &qUcState, &qHasQ, &qHasPort,
                             &qEnq, &qDrop, &qLastType, &qOpts, &qNotify, &qHead, &qTail);
    snprintf(line, sizeof(line),
             "ALS-Q: t=%x oo=%x st=%u q=%u p=%u enq=%u drp=%u lt=%u qo=%x ntf=%u h=%u tl=%u",
             qUcType, qOpenOpts, qUcState, qHasQ, qHasPort,
             qEnq, qDrop, qLastType, qOpts, qNotify, qHead, qTail);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 98u, textMaxX, line, 0xFFAACCFFu);

    int btSt = 0, btErr = 0, btSm = 0, btGe = 0;
    uint32_t btRails = 0, btLb = 0, btBaud = 0, btSoc = 0, btTx = 0, btRx = 0;
    uint16_t btMfr = 0, btRom = 0, btPat = 0, btLmp = 0;
    gaokun_bt_get_hud_stats(&btSt, &btErr, &btRails, &btSm, &btLb, &btBaud,
                            &btMfr, &btSoc, &btRom, &btPat, &btLmp, &btTx, &btRx);
    snprintf(line, sizeof(line),
             "BT: st=%d err=%d r=%x sm=%d lb=%u bd=%u mfr=%04x soc=%08x rom=%04x pat=%04x lmp=%04x tx=%u rx=%u",
             btSt, btErr, btRails, btSm, btLb, btBaud,
             btMfr, btSoc, btRom, btPat, btLmp, btTx, btRx);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 118u, textMaxX, line, 0xFF66FFCCu);

    uint32_t btSk = 0, btSke = 0, btAct[4] = {}, btTlvS = 0, btTlvA = 0, btGs = 0, btH2c = 0, btC2h = 0;
    char btFw[28] = "-";
    gaokun_bt_get_hud_dbg(&btSk, &btSke, btAct, &btTlvS, &btTlvA,
                          &btGs, &btGe, &btH2c, &btC2h, btFw, sizeof(btFw));
    snprintf(line, sizeof(line),
             "BT-DBG: sk=%u ske=%u act=%u/%u/%u/%u tlv=%u/%u gs=%u/%d h2c=%u c2h=%u fw=%s",
             btSk, btSke, btAct[0], btAct[1], btAct[2], btAct[3],
             btTlvS, btTlvA, btGs, btGe, btH2c, btC2h, btFw);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 138u, textMaxX, line, 0xFF66DDAAu);

    snprintf(line, sizeof(line),
             "BT-EX: m5=%d/%d dt=%u ex=bt:%d/%d btd:%d/%d stk:%d sig=bt:%d btd:%d/%d",
             native_gpu_addon5_stage, native_gpu_addon5_status, gaokun_bt_get_dt_found(),
             gaokun_bt_exec_trace[0], gaokun_bt_exec_trace[1],
             gaokun_bt_exec_trace[2], gaokun_bt_exec_trace[3],
             gaokun_bt_exec_trace[4], gaokun_bt_exec_trace[7],
             gaokun_bt_exec_trace[5], gaokun_bt_exec_trace[6]);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 158u, textMaxX, line, 0xFF88FFBBu);

    int wfSt = 0, wfErr = 0;
    uint32_t wfRails = 0, wfGdsc = 0, wfPcs = 0, wfLnkMs = 0;
    uint16_t wfVid = 0, wfDid = 0, wfLnkSta = 0;
    gaokun_wifi_get_hud_stats(&wfSt, &wfErr, &wfRails, &wfGdsc, &wfPcs,
                              &wfVid, &wfDid, &wfLnkSta, &wfLnkMs);
    snprintf(line, sizeof(line),
             "WIFI: st=%d err=%d r=%x gdsc=%u pcs=%02x vid=%04x:%04x lnk=%04x/%ums",
             wfSt, wfErr, wfRails, wfGdsc, wfPcs, wfVid, wfDid, wfLnkSta, wfLnkMs);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 178u, textMaxX, line, 0xFF66EEFFu);

    uint32_t wfBar0 = 0, wfMhiVer = 0, wfMhiStat = 0, wfBhiEe = 0;
    uint32_t wfTcsrSoc = 0, wfSidCfg = 0, wfSidOff = 0, wfHalt = 0;
    gaokun_wifi_get_hud_dbg(&wfBar0, &wfMhiVer, &wfMhiStat, &wfBhiEe,
                            &wfTcsrSoc, &wfSidCfg, &wfSidOff, &wfHalt);
    snprintf(line, sizeof(line),
             "WIFI-DBG: bar=%08x mhi=%08x/%08x ee=%x soc=%08x sid=%x/%x h=%x",
             wfBar0, wfMhiVer, wfMhiStat, wfBhiEe, wfTcsrSoc, wfSidCfg, wfSidOff, wfHalt);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 198u, textMaxX, line, 0xFF66CCFFu);

    uint32_t wfCp = 0, wfAthSt = 0, wfAmode = 0, wfMsi = 0, wfFw = 0, wfSta = 0, wfFreq = 0, wfCtrlRx = 0, wfCtrlTx = 0;
    int wfLastErr = 0, wfBss = 0;
    int32_t wfRssi = 0, wfAssoc = 0;
    uint64_t wfApa = 0, wfCtrlConn = 0, wfRxPkt = 0, wfTxPkt = 0;
    uint32_t wfIfUp = 0, wfIp = 0, wfPwr = 0;
    char wfNote[84] = "-";
    gaokun_wifi_get_hud_stack(&wfCp, &wfAthSt, &wfLastErr, &wfAmode, &wfApa, &wfMsi, &wfFw,
                              &wfSta, &wfRssi, &wfFreq, &wfBss, &wfCtrlConn, &wfCtrlRx, &wfCtrlTx,
                              wfNote, sizeof(wfNote));
    gaokun_wifi_get_hud_net(&wfIfUp, &wfIp, &wfRxPkt, &wfTxPkt, &wfPwr, &wfAssoc);
    snprintf(line, sizeof(line),
             "WIFI-2: cp=0x%x ath=%u err=%d dma=%u:%llx fw=%x msi=%u sta=%u bss=%d rssi=%d ch=%u",
             wfCp, wfAthSt, wfLastErr, wfAmode, (unsigned long long)wfApa,
             wfFw, wfMsi, wfSta, wfBss, wfRssi, wfFreq);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 218u, textMaxX, line, 0xFF55FFAAu);

    snprintf(line, sizeof(line),
             "WIFI-NET: en0=%u pwr=%u ip=%u.%u.%u.%u rx=%llu tx=%llu ctl=%llu(%u/%u) sup=%d/%d|%d/%d %s",
             wfIfUp, wfPwr, wfIp & 0xffu, (wfIp >> 8) & 0xffu, (wfIp >> 16) & 0xffu, (wfIp >> 24) & 0xffu,
             (unsigned long long)wfRxPkt, (unsigned long long)wfTxPkt,
             (unsigned long long)wfCtrlConn, wfCtrlRx, wfCtrlTx,
             gaokun_wifi_exec_trace[0], gaokun_wifi_exec_trace[1],
             gaokun_wifi_exec_trace[2], gaokun_wifi_exec_trace[3], wfNote);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 238u, textMaxX, line, 0xFF88FFCCu);

    char pwrDetail[96] = {};
    uint32_t epD0 = 0, epD1 = 0, epL3 = 0, epSt = 0;
    uint32_t lidOpen = 1, lidEv = 0;
    uint8_t lidRaw = 0;
    gaokun_power_get_hud_detail(pwrDetail, sizeof(pwrDetail));
    gaokun_epss_get_hud_stats(&epD0, &epD1, &epL3, &epSt);
    gaokun_ec_get_hud_lid(&lidOpen, &lidEv, &lidRaw);
    const uint32_t pwrTaps = gaokun_buttons_get_power_taps();
    const uint32_t blOff = gaokun_bl_get_off_count();
    const char epCh = (epSt == 0u) ? 'O' : ((epSt == 1u) ? 'I' : 'B');
    snprintf(line, sizeof(line), "PWR: %s | cpu=%u/%u/%u(%c) lid=%u(%u,%02x,t=%u) bl0=%u",
             pwrDetail, epD0, epD1, epL3, epCh, lidOpen, lidEv, (unsigned)lidRaw, pwrTaps, blOff);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 258u, textMaxX, line, 0xFFFFCC88u);

    snprintf(line, sizeof(line),
             "SAFARI: crx=%d/%d ls=%d stg=%d/%dM/f%d/e%d | ex ms=%u wc=%u gpu=%u net=%u saf=%u err=%u cam-ui=%d",
             native_cryptex_os_stage, native_cryptex_os_status, native_ls_store_status,
             native_staged_apps_stage, native_staged_apps_mib,
             native_staged_apps_failed, native_staged_apps_error,
             __atomic_load_n(&g_exMs, __ATOMIC_RELAXED),
             __atomic_load_n(&g_exWc, __ATOMIC_RELAXED),
             __atomic_load_n(&g_exGpu, __ATOMIC_RELAXED),
             __atomic_load_n(&g_exNet, __ATOMIC_RELAXED),
             __atomic_load_n(&g_exSaf, __ATOMIC_RELAXED),
             __atomic_load_n(&g_exErr, __ATOMIC_RELAXED), gaokun_safari_camera_ui_status);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 278u, textMaxX, line, 0xFF77DDFFu);

    if (!gaokun_nvme_hud(line, sizeof(line))) {
      snprintf(line, sizeof(line), "SAFARI-LU: xpc=%s | web=%s", xpcLuSnap, webLuSnap);
    }
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 298u, textMaxX, line, 0xFFFFBB77u);

    int camSt = 0;
    uint32_t camDet = 0, camGdsc = 0, camCci1 = 0, camCci2 = 0, camMs = 0;
    int32_t camFHi = 0, camFS5k = 0, camFEe = 0, camROv = 0, camRS5k = 0, camREe = 0;
    gaokun_camera_get_hud_stats(&camSt, &camDet, &camGdsc, &camCci1, &camCci2,
                                &camFHi, &camFS5k, &camFEe, &camROv, &camRS5k, &camREe, &camMs);
    snprintf(line, sizeof(line),
             "CAM: st=%d det=%x gdsc=%x cci=%x/%x F[hi=%x s5k=%x ee=%x] R[ov=%x s5k=%x ee=%x] %ums",
             camSt, camDet, camGdsc, camCci1, camCci2,
             (unsigned)camFHi, (unsigned)camFS5k, (unsigned)camFEe,
             (unsigned)camROv, (unsigned)camRS5k, (unsigned)camREe, camMs);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 318u, textMaxX, line, 0xFF99FF88u);

    int c4St = 0, c4Sm = 0;
    uint32_t c4Det = 0, c4Pll0 = 0, c4Pll2 = 0, c4Pkts = 0, c4Ecc = 0, c4Crc = 0;
    uint32_t c4Vb0 = 0, c4Vb1 = 0, c4WrKb = 0, c4Mean = 0, c4Lo = 0, c4Hi = 0, c4Exp = 0, c4Gain = 0, c4Fr = 0;
    gaokun_camera_get_c4_stats(&c4St, &c4Det, &c4Pll0, &c4Pll2, &c4Pkts, &c4Ecc, &c4Crc,
                               &c4Vb0, &c4Vb1, &c4Sm, &c4WrKb, &c4Mean, &c4Lo, &c4Hi,
                               &c4Exp, &c4Gain, &c4Fr);
    snprintf(line, sizeof(line),
             "CAM-C4: st=%d d=%x pll=%x/%x p=%u/%u/%u v=%x/%x sm=%d f=%u w=%uK m=%u(%u..%u) e=%u/%u",
             c4St, c4Det, c4Pll0, c4Pll2, c4Pkts, c4Ecc, c4Crc,
             c4Vb0, c4Vb1, c4Sm, c4Fr, c4WrKb, c4Mean, c4Lo, c4Hi, c4Exp, c4Gain);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 338u, textMaxX, line, 0xFF88FFCCu);

    int r4St = 0, r4Sm = 0;
    uint32_t r4Det = 0, r4Pll0 = 0, r4Pll2 = 0, r4Pkts = 0, r4Ecc = 0, r4Crc = 0;
    uint32_t r4Vb0 = 0, r4Vb1 = 0, r4WrKb = 0, r4Mean = 0, r4Lo = 0, r4Hi = 0, r4Exp = 0, r4Gain = 0, r4Fr = 0;
    gaokun_camera_get_r4_stats(&r4St, &r4Det, &r4Pll0, &r4Pll2, &r4Pkts, &r4Ecc, &r4Crc,
                               &r4Vb0, &r4Vb1, &r4Sm, &r4WrKb, &r4Mean, &r4Lo, &r4Hi,
                               &r4Exp, &r4Gain, &r4Fr);
    snprintf(line, sizeof(line),
             "CAM-R4: st=%d d=%x pll=%x/%x p=%u/%u/%u v=%x/%x sm=%d f=%u w=%uK m=%u(%u..%u) e=%u/%u",
             r4St, r4Det, r4Pll0, r4Pll2, r4Pkts, r4Ecc, r4Crc,
             r4Vb0, r4Vb1, r4Sm, r4Fr, r4WrKb, r4Mean, r4Lo, r4Hi, r4Exp, r4Gain);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 358u, textMaxX, line, 0xFF88DDFFu);

    int ulSvc = 0, ulOp = 0, ulCl = 0, ulRq = 0, ulRef = 0, ulMp = 0;
    uint32_t ulAct = 0, ulCr = 0, ulSt = 0, ulSp = 0, ulFr = 0, ulStl = 0;
    uint32_t ulDevG = 0, ulStrG = 0, ulSetC = 0, ulInvC = 0;
    uint64_t ulSeq = 0;
    int32_t ulErr = 0;
    char ulUnk[32] = {}, ulSet[32] = {}, ulGet[32] = {};
    gaokun_camera_get_ul_stats(&ulSvc, &ulOp, &ulCl, &ulRq, &ulRef, &ulMp,
                               &ulAct, &ulSeq, &ulCr, &ulSt, &ulSp, &ulFr, &ulStl, &ulErr,
                               ulUnk, sizeof(ulUnk), ulSet, sizeof(ulSet));
    gaokun_camera_get_ul_detail(&ulDevG, &ulStrG, &ulSetC, &ulInvC, ulGet, sizeof(ulGet));
    snprintf(line, sizeof(line),
             "CAM-UL: m=%d/%d s=%d op=%d/%d rq=%d/%d mp=%d act=%u seq=%llu cr=%u st=%u/%u fr=%u/%u gp=%u/%u/%u iv=%u e=%d g=%s u=%s",
             native_gpu_addon6_stage, native_gpu_addon6_status, ulSvc,
             ulOp, ulCl, ulRq, ulRef, ulMp, ulAct, (unsigned long long)ulSeq,
             ulCr, ulSt, ulSp, ulFr, ulStl, ulDevG, ulStrG, ulSetC, ulInvC, ulErr,
             ulGet[0] ? ulGet : "-", ulUnk[0] ? ulUnk : "-");
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 378u, textMaxX, line, 0xFFCCBBFFu);

    GaokunCamFrameDiagnostics camFrame = {};
    gaokun_camera_get_frame_diagnostics(&camFrame);
    snprintf(line, sizeof(line),
             "CAM-FR: pool=%08x fb=%u out=%08x %ux%u y=%u..%u fail=%u meta=%u/%u emit=%u/%u(%d) seen=%u",
             camFrame.poolFormat, camFrame.poolFallbacks, camFrame.outputFormat,
             camFrame.width, camFrame.height, camFrame.lumaRange >> 8, camFrame.lumaRange & 0xffu,
             camFrame.renderFailures, camFrame.samplesWithMetadata, camFrame.attachmentCalls,
             camFrame.traceEmitted, camFrame.traceTagged, camFrame.traceStatus, camFrame.traceOutputCalls);
    drawStr2x(fb, W, H, strideWords, maxWords, textX, boxY + 398u, textMaxX, line, 0xFFCCBBFFu);

    uint32_t ly = boxY + 422u;
    for (unsigned row = 0; row < 9 && gaokun_nvme_detail(row, line, sizeof(line)); ++row) {
      drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, 0xFFFFCC88u);
      ly += 20u;
    }
    if (camFrame.traceStatus != 0) {
      snprintf(line, sizeof(line), "CAM-Q: st=%d calls=%u bad=%u nil=%u remote=%u/%u local=%u/%u",
               camFrame.traceQueueStatus, camFrame.traceQueueCalls, camFrame.traceQueueUnusable,
               camFrame.traceQueueNoEndpoint, camFrame.traceQueueRemoteAdvanced, camFrame.traceQueueRemote,
               camFrame.traceQueueLocalAdvanced, camFrame.traceQueueLocal);
      drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, 0xFFCCBBFFu);
      ly += 20u;

      const GaokunCamSampleDiagnostics *sampleStats[] = {&camFrame.traceSourceSamples, &camFrame.traceQueueSamples};
      const char *sampleStages[] = {"CAM-SRC", "CAM-IN"};
      for (uint32_t i = 0; i < 2u; ++i) {
        const auto &sample = *sampleStats[i];
        snprintf(line, sizeof(line), "%s: noimg=%u type=%u wait=%u nosurf=%u pts=%u drop=%u/%u/%u/%u tag=%u",
                 sampleStages[i], sample.missingImage, sample.wrongImageType, sample.dataNotReady,
                 sample.missingSurface, sample.invalidTime, sample.dropLate, sample.dropOutOfBuffers,
                 sample.dropDiscontinuity, sample.dropOther, sample.dataTaggedForDrop);
        drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, 0xFFCCBBFFu);
        ly += 20u;
      }

      snprintf(line, sizeof(line), "CAM-DROP: st=%d n=%u pixel=%u node=%s reason=%s",
               camFrame.traceDropStatus, camFrame.traceDropMessages, camFrame.tracePixelDropMessages,
               camFrame.traceDropNode[0] ? camFrame.traceDropNode : "-",
               camFrame.traceDropReason[0] ? camFrame.traceDropReason : "-");
      drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, 0xFFCCBBFFu);
      ly += 20u;
      if (camFrame.traceSoftwareStatus != 0) {
        snprintf(line, sizeof(line), "CAM-VT: st=%d frames=%u transfer=%u/%d rotate=%u/%d out=%08x %ux%u cpu=%u/%d",
                 camFrame.traceSoftwareStatus, camFrame.traceSoftwareFrames,
                 camFrame.traceTransferConfigured, camFrame.traceTransferError,
                 camFrame.traceRotationConfigured, camFrame.traceRotationError,
                 camFrame.traceTransferFormat, camFrame.traceTransferWidth, camFrame.traceTransferHeight,
                 camFrame.cpuEmitted, camFrame.cpuError);
        drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, 0xFFCCBBFFu);
        ly += 20u;
      }
    }
    drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX,
              "--- KEY / ROOT CRASHES (non-respawn) ---", 0xFF55FFFFu);
    ly += 20u;
    if (kshow == 0u) {
      drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX,
                "(No key/root abnormal exits recorded yet)", 0xFF88FF88u);
      ly += 20u;
    } else {
      for (uint32_t k = 0; k < kshow; ++k) {
        if (ly + 16u > boxY + boxH - 4u) break;
        const CrashEntry &e = keySnap[k];
        snprintf(line, sizeof(line),
                 "#%u [t=%us] %s(%d) sig=%u st=%u ns=%u(%s) c=0x%llx cs=%u f=%uM | %s",
                 e.seq, e.uptimeSec, e.comm, e.pid, e.sig, e.status,
                 e.ns, nsShortName(e.ns), e.code, e.csKilled, e.freeMb,
                 e.desc[0] ? e.desc : "-");
        uint32_t col = (e.ns == 1u) ? 0xFFFFCC55u : 0xFFFF6666u;
        drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, col);
        ly += 20u;
      }
    }

    ly += 4u;
    if (ly + 16u <= boxY + boxH - 4u) {
      drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX,
                "--- RECENT EXITS ---", 0xFFFFE066u);
      ly += 20u;
    }
    if (show == 0u) {
      if (ly + 16u <= boxY + boxH - 4u) {
        drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX,
                  "(No abnormal process exits recorded yet)", 0xFF88FF88u);
      }
    } else {
      for (uint32_t k = 0; k < show; ++k) {
        if (ly + 16u > boxY + boxH - 4u) break;
        const CrashEntry &e = snap[k];
        snprintf(line, sizeof(line),
                 "#%u [t=%us] %s(%d) sig=%u st=%u ns=%u(%s) c=0x%llx cs=%u f=%uM | %s",
                 e.seq, e.uptimeSec, e.comm, e.pid, e.sig, e.status,
                 e.ns, nsShortName(e.ns), e.code, e.csKilled, e.freeMb,
                 e.desc[0] ? e.desc : "-");
        uint32_t col = 0xFFEEEEEEu;
        if (isKeyUiOrDaemon(e.comm)) {
          col = 0xFFFF6666u;
        } else if (e.ns == 1u) {
          col = 0xFF55FFFFu;
        }
        drawStr2x(fb, W, H, strideWords, maxWords, textX, ly, textMaxX, line, col);
        ly += 20u;
      }
    }

    uint32_t rw = 0, rh = 0, pw = 0, ph = 0;
    const uint32_t *rearRgb = gaokun_camera_get_rear_preview(&rw, &rh);
    const uint32_t *frontRgb = gaokun_camera_get_preview(&pw, &ph);
    struct CamPrevSlot {
      const uint32_t *rgb;
      uint32_t w;
      uint32_t h;
      const char *label;
      uint32_t col;
    };
    const CamPrevSlot slots[2] = {
        {rearRgb,  rw, rh, "OV13B10 2104x1560 PREVIEW", 0xFF88DDFFu},
        {frontRgb, pw, ph, "HI846 1632x1224 PREVIEW",   0xFF88FF88u},
    };
    uint32_t rightEdge = boxX + boxW - 24u;
    for (uint32_t si = 0u; si < 2u; ++si) {
      const CamPrevSlot &s = slots[si];
      if (!s.rgb || s.w == 0u || s.h == 0u) continue;
      const uint32_t dispW = s.w * 2u;
      const uint32_t dispH = s.h * 2u;
      if (rightEdge < boxX + dispW + 24u || boxH <= dispH + 56u) continue;
      const uint32_t px0 = rightEdge - dispW;
      const uint32_t py0 = boxY + boxH - dispH - 24u;
      if (py0 >= boxY + 24u) {
        drawStr2x(fb, W, H, strideWords, maxWords, px0, py0 - 20u,
                  px0 + dispW, s.label, s.col);
      }
      fillLandscapeRect(fb, W, H, strideWords, maxWords,
                        px0 - 2u, py0 - 2u, dispW + 4u, dispH + 4u, s.col);
      for (uint32_t r = 0u; r < s.h; ++r) {
        for (uint32_t c = 0u; c < s.w; ++c) {
          const uint32_t col = s.rgb[r * s.w + c];
          const uint32_t lx = px0 + c * 2u;
          const uint32_t lyPix = py0 + r * 2u;
          putLandscapePx(fb, W, H, strideWords, maxWords, lx, lyPix, col);
          putLandscapePx(fb, W, H, strideWords, maxWords, lx + 1u, lyPix, col);
          putLandscapePx(fb, W, H, strideWords, maxWords, lx, lyPix + 1u, col);
          putLandscapePx(fb, W, H, strideWords, maxWords, lx + 1u, lyPix + 1u, col);
        }
      }
      rightEdge = (px0 > 24u) ? (px0 - 24u) : 0u;
    }

    if (__atomic_load_n(&g_emergencyActive, __ATOMIC_ACQUIRE) != 0u) {
      drawEmergencyBanner(fb, W, H, strideWords, maxWords, g_emergencyMsg);
    }
    __asm__ volatile("dsb sy" ::: "memory");
  }
}

static void drawEmergencyBanner(volatile uint32_t *fb, uint32_t W, uint32_t H,
                                uint32_t strideWords, uint32_t maxWords,
                                const char *msg) {
  const uint32_t boxX = 40u, boxY = 32u, boxH = 48u;
  const uint32_t boxW = (H > 80u) ? (H - 80u) : H;
  fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, boxW, boxH, 0xFF881111u);
  fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, boxW, 2u, 0xFFFFFF44u);
  fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY + boxH - 2u, boxW, 2u, 0xFFFFFF44u);
  fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, boxY, 2u, boxH, 0xFFFFFF44u);
  fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX + boxW - 2u, boxY, 2u, boxH, 0xFFFFFF44u);
  drawStr2x(fb, W, H, strideWords, maxWords, boxX + 16u, boxY + 17u,
            boxX + boxW - 16u, msg ? msg : "GAOKUN-PWR: HALT/RESET FAILED", 0xFFFFFF88u);
  for (unsigned i = 0; i < 12; ++i) {
    const char *line = gaokun_apfs_log_row(i);
    const unsigned y = boxY + boxH + 24 * i;
    if (!line || y + 24 > W || boxW < 48) break;
    fillLandscapeRect(fb, W, H, strideWords, maxWords, boxX, y, boxW, 24, 0xFF101820u);
    drawStr2x(fb, W, H, strideWords, maxWords, boxX + 16, y + 4, boxX + boxW - 16,
              line, 0xFFFFFFFFu);
  }
}

} // namespace

extern "C" {

void gaokun_record_user_abort(int pid, uint64_t pc, uint64_t lr,
                              uint64_t far, uint32_t esr, uint64_t code0, uint32_t instr) {
  const uint32_t up = getUptimeSec();
  boolean_t prev = ml_set_interrupts_enabled(FALSE);
  spinLock();
  uint32_t w = g_faultWrite;
  FaultRec &rec = g_faults[w % kMaxFaults];
  rec.pid = pid;
  rec.pc = pc;
  rec.lr = lr;
  rec.far = far;
  rec.code0 = code0;
  rec.esr = esr;
  rec.instr = instr;
  rec.uptimeSec = up;
  g_faultWrite = w + 1u;
  spinUnlock();
  ml_set_interrupts_enabled(prev);

  printf("[GAOKUN-ABORT +%us] pid=%d pc=0x%llx lr=0x%llx far=0x%llx esr=0x%x c0=0x%llx ins=0x%08x\n",
         up, pid, (unsigned long long)pc, (unsigned long long)lr,
         (unsigned long long)far, esr, (unsigned long long)code0, instr);
}

void gaokun_record_proc_exit(int pid, const char *comm, int rv,
                             uint32_t ns, uint64_t code, const char *desc, uint32_t cs_killed) {
  const uint8_t sig = static_cast<uint8_t>(rv & 0x7fu);
  const uint8_t st = static_cast<uint8_t>((rv >> 8) & 0xffu);
  const char *cname = (comm && *comm) ? comm : "?";

  const bool btDaemon = containsSubstr(cname, "bluetoothd") || containsSubstr(cname, "BlueTool");
  const bool interesting = (sig != 0u) || (ns != 0u) || (cs_killed != 0u) ||
                           btDaemon || (st != 0u && isKeyUiOrDaemon(cname));
  if (!interesting) return;

  CrashEntry entry;
  entry.uptimeSec = getUptimeSec();
  entry.pid = pid;
  entry.sig = sig;
  entry.status = st;
  entry.csKilled = static_cast<uint8_t>(cs_killed ? 1u : 0u);
  entry.ns = ns;
  entry.freeMb = static_cast<uint32_t>(static_cast<uint64_t>(vm_page_free_count) >> 8);
  entry.code = code;
  strlcpy(entry.comm, cname, sizeof(entry.comm));
  if (desc && *desc) {
    strlcpy(entry.desc, desc, sizeof(entry.desc));
  } else {
    entry.desc[0] = '\0';
  }

  if (entry.desc[0] == '\0') {
    FaultRec matched;
    bool foundFault = false;
    boolean_t prevF = ml_set_interrupts_enabled(FALSE);
    spinLock();
    const uint32_t fw = g_faultWrite;
    const uint32_t n = (fw < kMaxFaults) ? fw : kMaxFaults;
    for (uint32_t k = 0; k < n; ++k) {
      const FaultRec &f = g_faults[(fw - 1u - k) % kMaxFaults];
      if (f.pid == pid && entry.uptimeSec <= f.uptimeSec + 15u) {
        matched = f;
        foundFault = true;
        break;
      }
    }
    spinUnlock();
    ml_set_interrupts_enabled(prevF);
    if (foundFault) {
      snprintf(entry.desc, sizeof(entry.desc),
               "pc=%llx lr=%llx far=%llx esr=%x c0=%llx ins=%08x",
               (unsigned long long)matched.pc, (unsigned long long)matched.lr,
               (unsigned long long)matched.far, matched.esr,
               (unsigned long long)matched.code0, matched.instr);
    } else {
      LookupRec luMatch;
      bool foundLu = false;
      boolean_t prevL = ml_set_interrupts_enabled(FALSE);
      spinLock();
      const uint32_t lw = g_lookupWrite;
      const uint32_t ln = (lw < kMaxLookups) ? lw : kMaxLookups;
      for (uint32_t k = 0; k < ln; ++k) {
        const LookupRec &r = g_lookups[(lw - 1u - k) % kMaxLookups];
        if (r.pid == pid && entry.uptimeSec <= r.uptimeSec + 15u) {
          luMatch = r;
          foundLu = true;
          break;
        }
      }
      spinUnlock();
      ml_set_interrupts_enabled(prevL);
      if (foundLu) {
        snprintf(entry.desc, sizeof(entry.desc), "lu=e%d:%s", luMatch.err, luMatch.path);
      }
    }
  }

  const bool isRespawnCascade = desc && containsSubstr(desc, "backboardd respawn");
  const bool isIconSpam = !isRespawnCascade && containsSubstr(cname, "iconservices");

  boolean_t prev = ml_set_interrupts_enabled(FALSE);
  spinLock();
  if (isRespawnCascade) {
    g_respawnKills = g_respawnKills + 1u;
    if (!g_hasRespawn || entry.uptimeSec > g_lastRespawnSec + 5u) {
      g_hasRespawn = true;
      g_lastRespawnSec = entry.uptimeSec;
      strlcpy(entry.comm, "backboardd-burst", sizeof(entry.comm));
      uint32_t seq = g_totalCount + 1u;
      entry.seq = seq;
      g_ring[(seq - 1u) % kMaxEntries] = entry;
      g_totalCount = seq;
    } else {
      g_lastRespawnSec = entry.uptimeSec;
    }
  } else if (isIconSpam) {
    g_iconKills = g_iconKills + 1u;
    if (!g_hasIcon || entry.uptimeSec > g_lastIconSec + 60u) {
      g_hasIcon = true;
      g_lastIconSec = entry.uptimeSec;
      uint32_t seq = g_totalCount + 1u;
      entry.seq = seq;
      g_ring[(seq - 1u) % kMaxEntries] = entry;
      g_totalCount = seq;
    }
  } else {
    uint32_t seq = g_totalCount + 1u;
    entry.seq = seq;
    g_ring[(seq - 1u) % kMaxEntries] = entry;
    g_totalCount = seq;
    if (isRootCritical(cname, ns, cs_killed)) {
      uint32_t kseq = g_keyCount;
      g_keyRing[kseq % kKeyMaxEntries] = entry;
      g_keyCount = kseq + 1u;
    }
  }
  spinUnlock();
  ml_set_interrupts_enabled(prev);

  if (sig != 0u || ns != 0u || cs_killed != 0u) {
    printf("[GAOKUN-EXIT +%us] %s(%d) sig=%u st=%u ns=%u(%s) code=0x%llx cs=%u free=%uM %s\n",
           entry.uptimeSec, entry.comm, entry.pid, entry.sig, entry.status,
           entry.ns, nsShortName(entry.ns), entry.code, entry.csKilled, entry.freeMb, entry.desc);
  }
}

void gaokun_record_proc_exec(int pid, const char *name, int err) {
  if (!name || !*name) return;
  if (containsSubstr(name, "MobileSafari")) {
    __atomic_add_fetch(&g_exMs, 1u, __ATOMIC_RELAXED);
  } else if (containsSubstr(name, "WebContent")) {
    __atomic_add_fetch(&g_exWc, 1u, __ATOMIC_RELAXED);
  } else if (containsSubstr(name, "WebKit.GPU") || containsSubstr(name, "GPUExtension")) {
    __atomic_add_fetch(&g_exGpu, 1u, __ATOMIC_RELAXED);
  } else if (containsSubstr(name, "Networking")) {
    __atomic_add_fetch(&g_exNet, 1u, __ATOMIC_RELAXED);
  } else if (containsSubstr(name, "com.apple.Safari")) {
    __atomic_add_fetch(&g_exSaf, 1u, __ATOMIC_RELAXED);
  }
  if (err == 0) return;

  __atomic_add_fetch(&g_exErr, 1u, __ATOMIC_RELAXED);
  const bool watch = isKeyUiOrDaemon(name) || containsSubstr(name, "Safari") ||
                     containsSubstr(name, "Web") || containsSubstr(name, "GPU") ||
                     containsSubstr(name, "Net");
  if (!watch) return;

  CrashEntry entry;
  entry.uptimeSec = getUptimeSec();
  entry.pid = pid;
  entry.sig = 0u;
  entry.status = static_cast<uint8_t>(err & 0xff);
  entry.csKilled = 0u;
  entry.ns = 9u;
  entry.freeMb = static_cast<uint32_t>(static_cast<uint64_t>(vm_page_free_count) >> 8);
  entry.code = static_cast<uint64_t>(static_cast<uint32_t>(err));
  strlcpy(entry.comm, name, sizeof(entry.comm));
  strlcpy(entry.desc, "exec_fail", sizeof(entry.desc));

  boolean_t prev = ml_set_interrupts_enabled(FALSE);
  spinLock();
  uint32_t seq = g_totalCount + 1u;
  entry.seq = seq;
  g_ring[(seq - 1u) % kMaxEntries] = entry;
  g_totalCount = seq;
  spinUnlock();
  ml_set_interrupts_enabled(prev);
}

void gaokun_record_lookup_fail(int pid, const char *name, int err, const char *path) {
  if (!name || !path || err == 0) return;
  const char c0 = name[0];
  if (c0 != 'x' && c0 != 'M' && c0 != 'W' && c0 != 'G' && c0 != 'N' && c0 != 'c') return;

  const bool isXpc = containsSubstr(name, "xpcproxy");
  const bool isWeb = !isXpc && (containsSubstr(name, "MobileSafari") ||
                                containsSubstr(name, "WebContent") ||
                                containsSubstr(name, "WebKit.GPU") ||
                                containsSubstr(name, "GPUExtension") ||
                                containsSubstr(name, "Networking") ||
                                containsSubstr(name, "com.apple.Safari"));
  if (!isXpc && !isWeb) return;

  if (containsSubstr(path, ".lproj") || containsSubstr(path, "/Trial/") ||
      containsSubstr(path, "/Preferences/Logging/") ||
      containsSubstr(path, "/System/Library/Caches/")) {
    return;
  }

  char tail[76];
  const size_t plen = strlen(path);
  if (plen > 70u) {
    snprintf(tail, sizeof(tail), "..%s", path + (plen - 70u));
  } else {
    strlcpy(tail, path, sizeof(tail));
  }

  const uint32_t up = getUptimeSec();
  boolean_t prev = ml_set_interrupts_enabled(FALSE);
  spinLock();
  uint32_t w = g_lookupWrite;
  LookupRec &rec = g_lookups[w % kMaxLookups];
  rec.pid = pid;
  rec.err = err;
  rec.uptimeSec = up;
  strlcpy(rec.name, name, sizeof(rec.name));
  strlcpy(rec.path, tail, sizeof(rec.path));
  g_lookupWrite = w + 1u;

  char summary[96];
  snprintf(summary, sizeof(summary), "e%d:%s", err, tail);
  if (isXpc) {
    strlcpy(g_lastXpcLu, summary, sizeof(g_lastXpcLu));
  } else {
    strlcpy(g_lastWebLu, summary, sizeof(g_lastWebLu));
  }
  spinUnlock();
  ml_set_interrupts_enabled(prev);
}

void gaokun_crash_hud_toggle(void) {
  uint32_t prev = __atomic_load_n(&g_hudVisible, __ATOMIC_ACQUIRE);
  uint32_t next = prev ? 0u : 1u;
  __atomic_store_n(&g_hudVisible, next, __ATOMIC_RELEASE);
  printf("GaokunCrashHUD: %s (recorded=%u)\n", next ? "SHOWN" : "HIDDEN", g_totalCount);
}

void gaokun_hud_emergency_banner(const char *msg) {
  strlcpy(g_emergencyMsg, msg ? msg : "GAOKUN-PWR: HALT/RESET FAILED",
          sizeof(g_emergencyMsg));
  __atomic_store_n(&g_emergencyActive, 1u, __ATOMIC_RELEASE);
  volatile uint32_t *fb = __atomic_load_n(&g_fbVa, __ATOMIC_ACQUIRE);
  if (!fb || g_fbW == 0u || g_fbH == 0u || g_fbStride == 0u || g_fbMaxWords == 0u) return;
  drawEmergencyBanner(fb, g_fbW, g_fbH, g_fbStride, g_fbMaxWords, g_emergencyMsg);
  __asm__ volatile("dsb sy" ::: "memory");
}

void gaokun_crash_hud_probe(void) {
  if (__atomic_exchange_n(&g_hudThreadStarted, 1, __ATOMIC_ACQ_REL) != 0) return;
  thread_t th = nullptr;
  if (kernel_thread_start(crashHudThread, nullptr, &th) == KERN_SUCCESS) {
    thread_deallocate(th);
  } else {
    __atomic_store_n(&g_hudThreadStarted, 0, __ATOMIC_RELEASE);
  }
}

} // extern "C"
