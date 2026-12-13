// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunWifiNet.cpp: iPadOS 17.7.11 (21H461) en0 network interface, IO80211 registry nodes, and Apple80211 ioctl bridge
// for Huawei MateBook E Go (gaokun3 / WCN6855 hw2.1). Ported from gts7xlwifi package/T970WifiNet.cpp.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSAtomic.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSerialize.h>
#include <sys/kern_event.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net/if_ether.h>
#include <net/kpi_interface.h>
extern "C" {
#include <net/bpf.h>
}
#include <net/if_types.h>
#include <netinet/in.h>
#include <sys/kpi_mbuf.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <sys/systm.h>
#include <stdarg.h>
#include "nw_abi.h"
#include "nw_control_endpoint.h"

extern "C" void native_wifi_logf(int level, const char *fmt, ...);
extern "C" int gaokun_wifi_file(const char *name, const uint8_t **data, size_t *size);
extern "C" void gaokun_wifi_wake(void);

#define SIOCSA80211 0x802869c8UL
#define SIOCGA80211 0xc02869c9UL

extern "C" int gaokun_kev_post(struct kev_msg *) __asm__("_kev_post_msg");

namespace {

struct apple80211req {
  char req_if_name[16];
  int32_t req_type;
  int32_t req_val;
  uint32_t req_len;
  user_addr_t req_data __attribute__((aligned(8)));
};

enum {
  kSsid = 1, kAuthType = 2, kCipherKey = 3, kChannel = 4, kPowerSave = 5, kTxPower = 7, kRate = 8, kBssid = 9, kScanReq = 10, kScanResult = 11,
  kCardCaps = 12, kState = 13, kPhyMode = 14, kOpMode = 15, kRssi = 16, kNoise = 17, kPower = 19, kAssociate = 20, kAssociateResult = 21,
  kDisassociate = 22, kSupportedChannels = 27, kLocale = 28, kDeauth = 29, kDriverVersion = 43, kHardwareVersion = 44, kCountryCode = 51,
  kRadioInfo = 54, kScanReqMultiple = 86, kScanCacheClear = 90, kCurrentNetwork = 103, kChannelsInfo = 207, kHwSupportedChannels = 254,
};
enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10, kEvRssiChanged = 39 };
enum { kAssocPending = 0xffff, kAssocOk = 1, kAssocFailed = 2, kAssocTimeout = 9, kAssocBadKey = 21 };

struct assoc_event17_entry {
  uint8_t bssid[6];
  uint8_t pad[2];
  uint32_t fields[9];
};
struct assoc_event17 {
  uint32_t header[4];
  assoc_event17_entry attempts[3];
  uint32_t extended_status;
};
static_assert(sizeof(assoc_event17_entry) == 0x2c &&
              sizeof(assoc_event17) == 0x98 &&
              __builtin_offsetof(assoc_event17, attempts) == 0x10 &&
              __builtin_offsetof(assoc_event17, extended_status) == 0x94,
              "21H461 association event");

struct assoc_event27 {
  uint8_t attempts[10][52];
  uint32_t reserved[2], reason, result, has_result;
};
static_assert(sizeof(assoc_event27) == 540 && __builtin_offsetof(assoc_event27, result) == 0x214 &&
              __builtin_offsetof(assoc_event27, has_result) == 0x218, "association event");

struct channel { uint32_t version, channel, flags; };
struct channels_list { uint32_t version, count; channel list[401]; uint32_t unused; };
struct scan_result {
  uint32_t version; channel ch; uint16_t noise_known; int16_t noise, snr, rssi; uint16_t beacon_interval, capability; uint8_t bssid[6];
  uint8_t rate_count, unused0; uint32_t rates[15]; uint8_t ssid_length, ssid[32], unused1[3]; uint32_t age_ms; uint8_t flags, unused2;
  uint16_t elements_length; uint8_t elements[1024];
};
struct assoc_parameters {
  uint32_t ssid_length; uint8_t ssid[32]; uint8_t bssid[6], unused[2];
  uint32_t key_version, key_length, key_cipher; uint16_t key_flags, key_index; uint8_t key[64];
};
struct assoc_request {
  uint32_t version; uint16_t mode, auth_lower, auth_upper, unused;
  assoc_parameters network; uint8_t rest[0x250 - 0x88];
};
struct assoc_request27 {
  uint32_t version; uint16_t mode, unused; uint32_t auth_lower, auth_upper;
  assoc_parameters network; uint8_t rest[0x290 - 0x8c];
};
struct assoc_request17 {
  uint32_t version; uint16_t mode, auth_lower, auth_upper, unused;
  assoc_parameters network; uint8_t rest[0x358 - 0x88];
};
struct link_event { uint8_t down, unused0[3]; int32_t rssi; uint16_t snr, noise; uint8_t unused1[4]; uint8_t involuntary, unused2[3]; uint32_t reason, subreason; uint8_t unused3[4]; };
static_assert(sizeof(scan_result) == 1164 && __builtin_offsetof(scan_result, ssid_length) == 0x60 && __builtin_offsetof(scan_result, age_ms) == 0x84 &&
              __builtin_offsetof(scan_result, elements) == 0x8c, "scan result layout");
static_assert(sizeof(assoc_parameters) == 0x7c && __builtin_offsetof(assoc_parameters, key) == 0x3c &&
              __builtin_offsetof(assoc_parameters, key_length) == 0x30 &&
              __builtin_offsetof(assoc_parameters, key_cipher) == 0x34, "association network prefix");
static_assert(sizeof(assoc_request17) == 856 && __builtin_offsetof(assoc_request17, network) == 0x0c &&
              __builtin_offsetof(assoc_request17, network) + __builtin_offsetof(assoc_parameters, key) == 0x48, "21H461 association layout");
static_assert(sizeof(channels_list) == 4824, "channel list layout");
static_assert(sizeof(link_event) == 32, "link event layout");

ifnet_t gIf = nullptr;
uint8_t gMac[6];
lck_grp_t *gGrp = nullptr;
lck_mtx_t *gLock = nullptr;
bool gBpfTap = true;
bool gPower = true;
bool gLinkRepeat = false;
bool gLinkSignalPosted = false;
bool gLqm = true;
void post_rssi(int dbm);
bool gLinkSuppressed = false;
bool gKeyed = false;
uint32_t gRxFrames = 0, gRxErrors = 0, gRxLastError = 0, gRxNoBuffer = 0, gRxChains = 0, gRxLongest = 0;
uint32_t gRxPendingPackets = 0, gRxPendingBytes = 0, gRxBatches = 0, gRxLargestBatch = 0, gRxBulkAllocations = 0, gRxAllocRetries = 0;
mbuf_t gRxHead = nullptr, gRxTail = nullptr, gRxSpare = nullptr;
int gAssocResult = kAssocOk;
bool gAssocModern = false;
uint16_t gAuthLower = 1, gAuthUpper = 0;
unsigned gPostJoinLog = 0;
bool gJoinPending = false;
unsigned gScanCursor = 0, gScanning = 0;
bool gUserJoin = false;

void log(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void log(int level, const char *fmt, ...) {
  char line[160]; va_list ap; va_start(ap, fmt); vsnprintf(line, sizeof line, fmt, ap); va_end(ap);
  native_wifi_logf(level, "%s", line);
}

void post_event(uint32_t code, const void *payload, size_t length) {
  char name[16] = "en0";
  struct kev_msg msg; memset(&msg, 0, sizeof msg);
  msg.vendor_code = KEV_VENDOR_APPLE; msg.kev_class = 6; msg.kev_subclass = 1; msg.event_code = code;
  msg.dv[0].data_length = sizeof name; msg.dv[0].data_ptr = name;
  msg.dv[1].data_length = static_cast<uint32_t>(length); msg.dv[1].data_ptr = const_cast<void *>(payload);
  const int error = gaokun_kev_post(&msg);
  if (code != kEvScanDone || error) log(6, "wifi-net: event %u bytes %u -> %d", code, static_cast<unsigned>(length), error);
}

void post_link(bool up) {
  if (!gIf) return;
  ifnet_set_flags(gIf, up ? IFF_RUNNING : 0, IFF_RUNNING);
  struct { struct net_event_data data; } payload; memset(&payload, 0, sizeof payload);
  payload.data.if_family = IFNET_FAMILY_ETHERNET; payload.data.if_unit = 0; snprintf(payload.data.if_name, sizeof payload.data.if_name, "en");
  struct kev_msg msg; memset(&msg, 0, sizeof msg);
  msg.vendor_code = KEV_VENDOR_APPLE; msg.kev_class = KEV_NETWORK_CLASS; msg.kev_subclass = KEV_DL_SUBCLASS; msg.event_code = up ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF;
  msg.dv[0].data_length = sizeof payload; msg.dv[0].data_ptr = &payload;
  (void)gaokun_kev_post(&msg);
}

void post_link_down(bool involuntary, int reason) {
  post_link(false);
  link_event ev{}; ev.down = 1; ev.involuntary = involuntary; ev.reason = static_cast<uint32_t>(reason);
  post_event(kEvLinkChanged, &ev, sizeof ev);
  post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);
}

void post_association_result() {
  if (gAssocModern) {
    assoc_event27 event{}; event.result = gAssocResult; event.has_result = 1;
    nw_wifi_status current; nw_wifi_status_get(&current);
    memcpy(event.attempts[0], current.bssid, 6);
    post_event(kEvAssocDone, &event, sizeof event);
  } else {
    assoc_event17 event17{};
    if (gAssocResult == kAssocOk) {
      nw_wifi_status current; nw_wifi_status_get(&current);
      memcpy(event17.attempts[0].bssid, current.bssid, 6);
    }
    post_event(kEvAssocDone, &event17, sizeof event17);
  }
}

void disconnect_user() {
  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
  gUserJoin = true; gLinkSuppressed = true; gAssocResult = kAssocFailed;
  nw_wifi_disconnect();
  gaokun_wifi_wake();
  log(6, "wifi-net: explicit link down");
  post_link_down(false, 0);
  if (pending) {
    post_association_result();
  }
}

int drain_disconnect() {
  disconnect_user(); gaokun_wifi_wake();
  for (unsigned waited = 0; waited < 2000; waited += 10) {
    nw_wifi_status current; nw_wifi_status_get(&current);
    if (current.state < NW_STA_AUTH) return 0;
    IOSleep(10);
  }
  log(4, "wifi-net: disconnect did not drain within 2000 ms");
  return ETIMEDOUT;
}

void visible_status(nw_wifi_status &st) {
  nw_wifi_status_get(&st);
  if (!gPower || gLinkSuppressed) {
    st.state = NW_STA_IDLE; st.ssid_len = 0; memset(st.ssid, 0, sizeof st.ssid);
    memset(st.bssid, 0, sizeof st.bssid); st.freq_mhz = 0; st.signal_dbm = 0;
  }
}

void on_scan_done() { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); gScanCursor = 0; post_event(kEvScanDone, nullptr, 0); }
thread_call_t gCachedScan = nullptr;
void cached_scan_done(thread_call_param_t, thread_call_param_t) { on_scan_done(); }

void on_connect_done(int result) {
  if (!gPower || gLinkSuppressed) {
    log(6, "wifi-net: ignore join completion after explicit disconnect: %d", result);
    return;
  }
  nw_wifi_status snapshot; nw_wifi_status_get(&snapshot);
  if (result == NW_RES_OK && snapshot.state != NW_STA_UP) {
    log(6, "wifi-net: ignore authorization without an active link"); return;
  }
  gAssocResult = result == NW_RES_OK ? kAssocOk : result == NW_RES_BAD_KEY ? kAssocBadKey : result == NW_RES_TIMEOUT ? kAssocTimeout : kAssocFailed;
  const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
  log(6, "wifi-net: join finished: module result %d", result);
  if (result == NW_RES_OK) gPostJoinLog = 60;
  post_link(result == NW_RES_OK);
  if (pending) post_association_result();
  if (result == NW_RES_OK) {
    post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);
    nw_wifi_status st; nw_wifi_status_get(&st);
    link_event ev; memset(&ev, 0, sizeof ev); ev.rssi = st.signal_dbm; ev.noise = static_cast<uint16_t>(-95); ev.snr = st.signal_dbm > -95 ? st.signal_dbm + 95 : 0;
    gLinkSignalPosted = st.signal_dbm < 0;
    post_event(kEvLinkChanged, &ev, sizeof ev);
    post_rssi(st.signal_dbm);
  }
}

void on_link_lost(int reason) {
  log(6, "wifi-net: link lost: reason %d", reason);
  gAssocResult = kAssocFailed;
  post_link_down(true, reason);
}

void post_rssi(int dbm) {
  if (!gLqm || dbm >= 0 || dbm < -127) return;
  uint8_t e[0xb8] = {};
  const int32_t rssi = dbm; const int16_t noise = -95, snr = static_cast<int16_t>(dbm > -95 ? dbm + 95 : 0);
  e[0] = 1; memcpy(e + 4, &rssi, 4);
  e[8] = 1; e[9] = static_cast<uint8_t>(static_cast<int8_t>(dbm)); e[10] = static_cast<uint8_t>(static_cast<int8_t>(dbm));
  e[0xb] = 1; memcpy(e + 0xc, &snr, 2);
  e[0xe] = 1; memcpy(e + 0x10, &noise, 2);
  post_event(kEvRssiChanged, e, sizeof e);
}

void on_link_update(const nw_wifi_status *status) {
  if (!gPower || gLinkSuppressed || status->state != NW_STA_UP || status->signal_dbm >= 0) return;
  post_rssi(status->signal_dbm);
  if (!gLinkRepeat) { if (gLinkSignalPosted) return; gLinkSignalPosted = true; }
  link_event event{}; event.rssi = status->signal_dbm;
  event.noise = static_cast<uint16_t>(-95); event.snr = status->signal_dbm > -95 ? status->signal_dbm + 95 : 0;
  post_event(kEvLinkChanged, &event, sizeof event);
}

struct Kinds { uint32_t arp, ip4, dhcp, ip6, other, dns, tcp, syn, synack, rst; } gKindsIn, gKindsOut;
void note_frame(const uint8_t *e, size_t n, bool out) {
  Kinds &k = out ? gKindsOut : gKindsIn; const unsigned type = n >= 14 ? (e[12] << 8 | e[13]) : 0;
  if (type == 0x0806) { k.arp++; return; }
  if (type == 0x86dd) { k.ip6++; return; }
  if (type != 0x0800 || n < 34) { k.other++; return; }
  k.ip4++; const uint8_t *ip = e + 14; const unsigned ihl = (ip[0] & 15) * 4;
  if (ip[9] == 6 && n >= 14 + ihl + 14) {
    const uint8_t flags = ip[ihl + 13]; k.tcp++;
    if ((flags & 0x12) == 0x02) k.syn++; else if ((flags & 0x12) == 0x12) k.synack++;
    if (flags & 0x04) k.rst++;
    return;
  }
  if (ip[9] != 17 || n < 14 + ihl + 8) return;
  const uint8_t *udp = ip + ihl; const unsigned sp = udp[0] << 8 | udp[1], dp = udp[2] << 8 | udp[3];
  if (sp == 53 || dp == 53) { k.dns++; return; }
  if ((sp == 67 || sp == 68) && (dp == 67 || dp == 68)) k.dhcp++;
}

lck_spin_t *gTapLock = nullptr; thread_call_t gTapCall = nullptr;
mbuf_t gTapHead = nullptr, gTapTail = nullptr; uint32_t gTapQueued = 0, gTapDropped = 0, gTapped = 0;
enum : uint32_t { TapBacklog = 128 };

void tap_drain(thread_call_param_t, thread_call_param_t) {
  lck_spin_lock(gTapLock);
  mbuf_t m = gTapHead; gTapHead = gTapTail = nullptr; gTapQueued = 0;
  lck_spin_unlock(gTapLock);
  while (m) {
    mbuf_t next = mbuf_nextpkt(m); mbuf_setnextpkt(m, nullptr);
    if (mbuf_pkthdr_rcvif(m)) bpf_tap_in(gIf, DLT_EN10MB, m, nullptr, 0); else bpf_tap_out(gIf, DLT_EN10MB, m, nullptr, 0);
    gTapped++; mbuf_freem(m); m = next;
  }
}

void tap_queue(mbuf_t m, bool out) {
  if (!gBpfTap || !gTapCall || !gIf) return;
  mbuf_t copy = nullptr;
  if (mbuf_dup(m, MBUF_DONTWAIT, &copy) || !copy) { gTapDropped++; return; }
  mbuf_pkthdr_setrcvif(copy, out ? nullptr : gIf); mbuf_setnextpkt(copy, nullptr);
  lck_spin_lock(gTapLock);
  const bool room = gTapQueued < TapBacklog, kick = room && gTapQueued == 0;
  if (room) { if (gTapTail) mbuf_setnextpkt(gTapTail, copy); else gTapHead = copy; gTapTail = copy; gTapQueued++; }
  lck_spin_unlock(gTapLock);
  if (!room) { gTapDropped++; mbuf_freem(copy); return; }
  if (kick) thread_call_enter(gTapCall);
}

void release_rx_spares() {
  while (gRxSpare) {
    mbuf_t packet = gRxSpare; gRxSpare = mbuf_nextpkt(packet);
    mbuf_setnextpkt(packet, nullptr); mbuf_freem(packet);
  }
}

void flush_rx() {
  release_rx_spares();
  if (!gRxHead) return;
  mbuf_t packets = gRxHead; const uint32_t count = gRxPendingPackets, bytes = gRxPendingBytes;
  gRxHead = gRxTail = nullptr; gRxPendingPackets = gRxPendingBytes = 0;
  struct ifnet_stat_increment_param inc{}; inc.packets_in = count; inc.bytes_in = bytes;
  const errno_t error = ifnet_input(gIf, packets, &inc);
  gRxBatches++; if (count > gRxLargestBatch) gRxLargestBatch = count;
  if (error) { gRxErrors += count; gRxLastError = error; } else gRxFrames += count;
}

mbuf_t allocate_rx(size_t length) {
  if (length <= 2048) {
    if (!gRxSpare) {
      unsigned chunks = 1;
      if (!mbuf_allocpacket_list(16, MBUF_DONTWAIT, 2048, &chunks, &gRxSpare)) gRxBulkAllocations++;
    }
    if (gRxSpare) {
      mbuf_t packet = gRxSpare; gRxSpare = mbuf_nextpkt(packet);
      mbuf_setnextpkt(packet, nullptr); return packet;
    }
  }
  mbuf_t packet = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, length, nullptr, &packet)) return nullptr;
  return packet;
}

void note_packet(void *context, size_t length, nw_packet_reader reader, bool out) {
  uint8_t header[64]; const size_t peek = length < sizeof(header) ? length : sizeof(header);
  if (reader(context, 0, header, peek)) return;
  note_frame(header, peek, out);
}

void on_rx_packet(void *context, size_t length, nw_packet_reader reader) {
  if (!gIf || length < 14) return;
  note_packet(context, length, reader, false);
  enum : size_t { Align = 2 };
  mbuf_t m = allocate_rx(length + Align);
  if (!m && gRxHead) {
    flush_rx(); gRxAllocRetries++; m = allocate_rx(length + Align);
  }
  if (!m) { gRxNoBuffer++; return; }
  if (length > gRxLongest) gRxLongest = static_cast<uint32_t>(length);
  if (mbuf_next(m)) gRxChains++;
  size_t done = 0; bool first = true;
  for (mbuf_t n = m; n; n = mbuf_next(n)) {
    size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
    if (first) { if (room < Align + 14) break; mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + Align, 0); room -= Align; }
    const size_t take = length - done < room ? length - done : room;
    if (reader(context, done, mbuf_data(n), take)) { done = 0; break; }
    mbuf_setlen(n, take); done += take; first = false;
  }
  if (done != length) { gRxNoBuffer++; mbuf_freem(m); return; }
  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);
  tap_queue(m, false);
  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);
  mbuf_setnextpkt(m, nullptr);
  if (gRxTail) mbuf_setnextpkt(gRxTail, m); else gRxHead = m;
  gRxTail = m; gRxPendingPackets++; gRxPendingBytes += static_cast<uint32_t>(length);
  if (gRxPendingPackets >= 64) flush_rx();
}

int flat_read(void *context, size_t offset, void *destination, size_t length) {
  memcpy(destination, static_cast<uint8_t *>(context) + offset, length); return 0;
}
void on_rx(const uint8_t *eth, size_t length) { on_rx_packet(const_cast<uint8_t *>(eth), length, flat_read); }
const struct nw_wifi_events gEvents = { on_scan_done, on_connect_done, on_link_lost, on_rx, flush_rx, on_rx_packet, on_link_update };

int mbuf_read(void *context, size_t offset, void *destination, size_t length) {
  return mbuf_copydata(static_cast<mbuf_t>(context), offset, length, destination);
}
void mbuf_release(void *context) { mbuf_freem(static_cast<mbuf_t>(context)); }

errno_t if_output(ifnet_t, mbuf_t m) {
  size_t length = mbuf_pkthdr_len(m);
  if (length >= 14 && length <= 2000) {
    note_packet(m, length, mbuf_read, true);
    tap_queue(m, true);
    if (nw_wifi_tx_packet(m, length, mbuf_read, mbuf_release)) log(6, "wifi-net: tx dropped (queue full)");
    else { ifnet_stat_increment_out(gIf, 1, static_cast<uint32_t>(length), 0); gaokun_wifi_wake(); return 0; }
  }
  mbuf_freem(m);
  return 0;
}
void if_event_stub(ifnet_t, const struct kev_msg *) {}

void fill_channel(channel &c, uint32_t mhz) {
  c.version = 1;
  if (mhz >= 4900) { c.channel = (mhz - 5000) / 5; c.flags = 0x2 | 0x10; }
  else { c.channel = mhz == 2484 ? 14 : (mhz - 2407) / 5; c.flags = 0x2 | 0x8; }
}

void fill_result(scan_result &r, const nw_bss_info &b) {
  memset(&r, 0, sizeof r); r.version = 1; fill_channel(r.ch, b.freq_mhz); r.noise_known = 1; r.noise = -95;
  r.rssi = b.signal_dbm; r.snr = b.signal_dbm + 95;
  r.beacon_interval = b.beacon_int; r.capability = b.caps; memcpy(r.bssid, b.bssid, 6);
  r.ssid_length = b.ssid_len; memcpy(r.ssid, b.ssid, 32);
  r.age_ms = b.age_ms; r.elements_length = b.ie_len > sizeof r.elements ? sizeof r.elements : b.ie_len;
  memcpy(r.elements, b.ie, r.elements_length);
  r.rate_count = 0;
}

int copy_out(const apple80211req &rq, const void *src, size_t size) {
  if (rq.req_len == 0 || !rq.req_data) return EINVAL;
  return copyout(src, rq.req_data, rq.req_len < size ? rq.req_len : size);
}
int answer_value(apple80211req &rq, uint32_t value) {
  if (rq.req_len == 0 || !rq.req_data) { rq.req_val = static_cast<int32_t>(value); return 0; }
  const uint32_t w[2] = { 1, value }; return copyout(w, rq.req_data, rq.req_len < sizeof w ? rq.req_len : sizeof w);
}
int answer_bytes(apple80211req &rq, const void *src, uint32_t size) {
  if (!rq.req_data) return EINVAL;
  const uint32_t n = rq.req_len < size ? rq.req_len : size; rq.req_len = size; return copyout(src, rq.req_data, n);
}
int copy_in(const apple80211req &rq, void *dst, size_t size) {
  if (!rq.req_data) return EINVAL;
  memset(dst, 0, size);
  return copyin(rq.req_data, dst, rq.req_len < size ? rq.req_len : size);
}

int copy_association(const apple80211req &rq, assoc_parameters &out) {
  if (rq.req_len != sizeof(assoc_request) && rq.req_len != sizeof(assoc_request27) && rq.req_len != sizeof(assoc_request17)) {
    log(4, "wifi-net: unsupported association layout: %u bytes", rq.req_len);
    return EINVAL;
  }
  union { assoc_request legacy; assoc_request27 current; assoc_request17 ios17; } wire;
  int error = copy_in(rq, &wire, sizeof wire);
  if (!error) {
    if (rq.req_len == sizeof(assoc_request17)) {
      if (wire.ios17.version != 1) error = EINVAL;
      else {
        out = wire.ios17.network; gAuthLower = wire.ios17.auth_lower; gAuthUpper = wire.ios17.auth_upper;
        const assoc_parameters &n = wire.ios17.network;
        log(6, "wifi-net: join 21H461 mode %u auth %x/%x ssid %u '%.*s' key len %u cipher %u",
            wire.ios17.mode, wire.ios17.auth_lower, wire.ios17.auth_upper, n.ssid_length,
            int(n.ssid_length <= 32 ? n.ssid_length : 0), n.ssid, n.key_length, n.key_cipher);
      }
    } else if (rq.req_len == sizeof(assoc_request27)) {
      if (wire.current.version != 1) error = EINVAL;
      else {
        out = wire.current.network; gAuthLower = wire.current.auth_lower; gAuthUpper = wire.current.auth_upper;
      }
    } else {
      if (wire.legacy.version != 1) error = EINVAL;
      else {
        out = wire.legacy.network; gAuthLower = wire.legacy.auth_lower; gAuthUpper = wire.legacy.auth_upper;
      }
    }
  }
  memset(&wire, 0, sizeof wire);
  return error;
}

unsigned gResultsShown = 0;
void country(char cc[3]) {
  cc[0] = 'X'; cc[1] = 'X'; cc[2] = 0; int best = -200; nw_bss_info b;
  for (int i = 0, n = nw_wifi_bss_count(); i < n; ++i) {
    if (nw_wifi_bss_get(i, &b) || b.signal_dbm <= best) continue;
    for (unsigned o = 0; o + 2 <= b.ie_len && o + 2 + b.ie[o + 1] <= b.ie_len; o += 2 + b.ie[o + 1])
      if (b.ie[o] == 7 && b.ie[o + 1] >= 2 && b.ie[o + 2] >= 'A' && b.ie[o + 2] <= 'Z' && b.ie[o + 3] >= 'A' && b.ie[o + 3] <= 'Z') {
        cc[0] = static_cast<char>(b.ie[o + 2]); cc[1] = static_cast<char>(b.ie[o + 3]); best = b.signal_dbm; break;
      }
  }
}

int map_state(unsigned s) {
  switch (s) {
    case NW_STA_SCANNING: return 1;
    case NW_STA_AUTH: return 2;
    case NW_STA_ASSOC: case NW_STA_KEYS: return 3;
    case NW_STA_UP: return 4;
    default: return 0;
  }
}

int apple80211(bool set, apple80211req &rq) {
  nw_wifi_status st; visible_status(st);
  const int type = rq.req_type;
  union Out { uint8_t raw[5120]; channels_list chans; scan_result res; };
  Out *outp = static_cast<Out *>(IOMallocData(sizeof(Out)));
  if (!outp) return ENOMEM;
  memset(outp, 0, sizeof(Out));
  struct Free { Out *p; ~Free() { IOFreeData(p, sizeof(Out)); } } freeOut{outp};
  Out &out = *outp;
  uint32_t *w = reinterpret_cast<uint32_t *>(out.raw);
  if (set) {
    switch (type) {
    case kPower: {
      uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT;
      gUserJoin = true; gPower = in[2] != 0; log(6, "wifi-net: power set %u", in[2]);
      if (!gPower) disconnect_user();
      nw_wifi_power(gPower); gaokun_wifi_wake(); post_event(kEvPowerChanged, nullptr, 0);
      return 0;
    }
    case kScanReq: case kScanReqMultiple: {
      if (!gPower) return ENETDOWN;
      if (gLinkSuppressed) {
        nw_wifi_status current; nw_wifi_status_get(&current);
        if (current.state >= NW_STA_AUTH) return EBUSY;
      }
      uint8_t buf[0x80]; if (copy_in(rq, buf, sizeof buf)) return EFAULT;
      uint32_t ssidLength; memcpy(&ssidLength, buf + 16, 4); const uint8_t *ssid = buf + 20;
      if (st.state >= NW_STA_AUTH && nw_wifi_bss_count() > 0) {
        if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);
        gScanning = 1; gScanCursor = 0; gResultsShown = 24;
        uint64_t at; clock_interval_to_deadline(2000, kMillisecondScale, &at);
        thread_call_enter_delayed(gCachedScan, at);
        return 0;
      }
      gScanning = 1; gScanCursor = 0; gResultsShown = 0;
      int result = nw_wifi_scan(ssidLength && ssidLength <= 32 ? ssid : nullptr, ssidLength <= 32 ? ssidLength : 0);
      if (result) { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); return ENETDOWN; }
      gaokun_wifi_wake();
      return 0;
    }
    case kAssociate: {
      assoc_parameters a{};
      struct Clear { assoc_parameters &p; ~Clear() { memset(&p, 0, sizeof p); } } clear{a};
      int error = copy_association(rq, a); if (error) return error;
      if (!a.ssid_length || a.ssid_length > 32 || a.key_length > 64) return EINVAL;
      if (a.key_length && !((a.key_cipher == 6 && a.key_length == 32) ||
                            (a.key_cipher == 10 && a.key_length >= 8 && a.key_length <= 63))) return EINVAL;
      const bool hasBssid = (a.bssid[0] | a.bssid[1] | a.bssid[2] | a.bssid[3] | a.bssid[4] | a.bssid[5]) != 0;
      const bool hasKey = a.key_length != 0 && a.key_length <= 64;
      if (!gPower) return ENETDOWN;
      nw_wifi_status current; nw_wifi_status_get(&current);
      if (current.state >= NW_STA_AUTH) {
        log(6, "wifi-net: switching network: draining state %u", current.state);
        int err = drain_disconnect(); if (err) return err;
        if (!gPower) return ENETDOWN;
      }
      char pass[65]; memset(pass, 0, sizeof pass); if (hasKey) memcpy(pass, a.key, a.key_length);
      unsigned keyLength = a.key_length;
      if (hasKey && a.key_cipher == 6 && a.key_length == 32) {
        static const char hex[] = "0123456789abcdef";
        for (int i = 0; i < 32; i++) { pass[2 * i] = hex[a.key[i] >> 4]; pass[2 * i + 1] = hex[a.key[i] & 15]; }
        keyLength = 64;
      }
      gAssocResult = kAssocPending; gAssocModern = rq.req_len == sizeof(assoc_request27);
      gUserJoin = true; gLinkSuppressed = false;
      __atomic_store_n(&gJoinPending, true, __ATOMIC_RELEASE);
      gKeyed = hasKey;
      int r = nw_wifi_connect(a.ssid, a.ssid_length, hasBssid ? a.bssid : nullptr, hasKey ? pass : nullptr, hasKey ? keyLength : 0);
      if (!r) gaokun_wifi_wake();
      else { gAssocResult = kAssocFailed; __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE); }
      memset(pass, 0, sizeof pass); memset(&a, 0, sizeof a);
      return r ? EINVAL : 0;
    }
    case kDisassociate: case kDeauth:
      log(6, "wifi-net: leave"); disconnect_user(); return 0;
    case kScanCacheClear: case kLocale: case kCountryCode: case kPowerSave: case kAuthType: case kCipherKey: return 0;
    case 383: case 470: case 471: case 473: return 0;
    default: return EOPNOTSUPP;
    }
  }
  switch (type) {
  case kPower: w[0] = 1; w[1] = 1; w[2] = gPower && st.state != NW_STA_OFF ? 1 : 0; return copy_out(rq, w, 24);
  case kState: return answer_value(rq, static_cast<uint32_t>(gPower ? map_state(st.state) : 0));
  case kOpMode: return answer_value(rq, 1);
  case kAuthType: w[0] = 1; w[1] = gAuthLower; w[2] = st.state >= NW_STA_ASSOC ? gAuthUpper : 0; w[3] = 0; return copy_out(rq, w, 16);
  case kPowerSave: return answer_value(rq, 0);
  case kCardCaps: {
    static const uint8_t has[] = { 2, 3, 6, 9, 10, 14, 17, 19 };
    for (uint8_t b : has) out.raw[b / 8] |= static_cast<uint8_t>(1u << (b % 8));
    return answer_bytes(rq, out.raw, 12);
  }
  case kPhyMode: w[0] = 1; w[1] = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x40; w[2] = st.state == NW_STA_UP ? 0x8 : 0; return copy_out(rq, w, 12);
  case kSsid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.ssid, st.ssid_len);
  case kBssid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.bssid, 6);
  case kChannel: if (st.state < NW_STA_AUTH) return ENOENT; w[0] = 1; fill_channel(*reinterpret_cast<channel *>(out.raw + 4), st.freq_mhz); return copy_out(rq, w, 16);
  case kRssi: case kNoise: {
    if (type == kRssi && st.state != NW_STA_UP) return ENOENT;
    const uint32_t v = static_cast<uint32_t>(type == kRssi ? static_cast<int32_t>(st.signal_dbm) : -95);
    w[0] = 1; w[1] = 1; w[2] = 0; for (int i = 3; i < 13; i++) w[i] = v; return copy_out(rq, w, 13 * 4);
  }
  case kRate: return answer_value(rq, st.state == NW_STA_UP ? st.tx_rate_100kbps / 10 : 0);
  case kTxPower: return answer_value(rq, 15);
  case kDriverVersion: case kHardwareVersion: {
    const char *v = type == kDriverVersion ? "nativewifi 1" : "WCN6855";
    strlcpy(reinterpret_cast<char *>(out.raw), v, 256); return copy_out(rq, out.raw, 256);
  }
  case kCountryCode: { char cc[3]; country(cc); return answer_bytes(rq, cc, 3); }
  case kAssociateResult: return answer_value(rq, static_cast<uint32_t>(gAssocResult));
  case kSupportedChannels: case kHwSupportedChannels: {
    out.chans.version = 1; unsigned n = 0;
    static const uint16_t known[] = { 2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825 };
    for (uint16_t f : known) { fill_channel(*reinterpret_cast<channel *>(&out.chans.list[n]), f); out.chans.list[n].flags |= 0x80; n++; }
    out.chans.count = n; return copy_out(rq, &out.chans, sizeof out.chans);
  }
  case kScanResult: {
    nw_bss_info b; const int count = nw_wifi_bss_count();
    if (gScanCursor >= static_cast<unsigned>(count) || nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) { gScanCursor = 0; return EIO; }
    gScanCursor++; fill_result(out.res, b);
    if (gResultsShown < 24) {
      ++gResultsShown;
      log(6, "wifi-net: scan %u: %u MHz, %d dBm, %.*s", gScanCursor, b.freq_mhz, b.signal_dbm, b.ssid_len, reinterpret_cast<const char *>(b.ssid));
    }
    return copy_out(rq, &out.res, sizeof out.res);
  }
  case kCurrentNetwork: {
    if (st.state < NW_STA_ASSOC) return ENOENT;
    nw_bss_info b; const int count = nw_wifi_bss_count();
    for (int i = 0; i < count; i++) if (!nw_wifi_bss_get(i, &b) && !memcmp(b.bssid, st.bssid, 6)) {
      fill_result(out.res, b); out.res.rssi = st.signal_dbm;
      out.res.snr = st.signal_dbm > -95 && st.signal_dbm < 0 ? st.signal_dbm + 95 : 0;
      return copy_out(rq, &out.res, sizeof out.res);
    }
    return ENOENT;
  }
  default: return EOPNOTSUPP;
  }
}

errno_t if_ioctl(ifnet_t, unsigned long cmd, void *data) {
  switch (cmd) {
  case SIOCGA80211: case SIOCSA80211: {
    apple80211req *rq = static_cast<apple80211req *>(data);
    int e = apple80211(cmd == SIOCSA80211, *rq);
    const int type = rq->req_type;
    if (type == kAssociate || type == kAssociateResult || type == kAuthType || type == kState || type == kDisassociate) {
      nw_wifi_status current; visible_status(current);
      log(6, "wifi-net: op %d %c -> %d sta %u pending %u res %d",
          type, cmd == SIOCSA80211 ? 'S' : 'G', e, current.state,
          __atomic_load_n(&gJoinPending, __ATOMIC_ACQUIRE), gAssocResult);
    }
    return e;
  }
  case SIOCGIFMEDIA: {
    struct ifmediareq *m = static_cast<struct ifmediareq *>(data);
    nw_wifi_status st; visible_status(st);
    m->ifm_current = IFM_IEEE80211 | IFM_AUTO; m->ifm_mask = 0; m->ifm_status = IFM_AVALID | (st.state == NW_STA_UP ? IFM_ACTIVE : 0);
    m->ifm_active = IFM_IEEE80211 | IFM_AUTO; m->ifm_count = 1;
    return 0;
  }
  case SIOCGIFDEVMTU: {
    struct ifreq *r = static_cast<struct ifreq *>(data);
    r->ifr_devmtu.ifdm_current = 1500; r->ifr_devmtu.ifdm_min = 1280; r->ifr_devmtu.ifdm_max = 1500;
    return 0;
  }
  case SIOCSIFFLAGS: case SIOCSIFMTU: case SIOCADDMULTI: case SIOCDELMULTI: case SIOCSIFADDR: case SIOCSIFMEDIA: return 0;
  default: return EOPNOTSUPP;
  }
}

}  // namespace

class IO80211Controller : public IOService { OSDeclareDefaultStructors(IO80211Controller); };
OSDefineMetaClassAndStructors(IO80211Controller, IOService);
class IONetworkInterface : public IOService { OSDeclareDefaultStructors(IONetworkInterface); };
OSDefineMetaClassAndStructors(IONetworkInterface, IOService);

class IO80211Interface : public IONetworkInterface {
  OSDeclareDefaultStructors(IO80211Interface);
 public:
  IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **) APPLE_KEXT_OVERRIDE {
    return kIOReturnUnsupported;
  }
};
OSDefineMetaClassAndStructors(IO80211Interface, IONetworkInterface);

class IONetworkStackUserClient : public IOUserClient {
  OSDeclareDefaultStructors(IONetworkStackUserClient);
 public:
  IOReturn setProperties(OSObject *) APPLE_KEXT_OVERRIDE { return kIOReturnSuccess; }
  IOReturn clientClose() APPLE_KEXT_OVERRIDE { terminate(); return kIOReturnSuccess; }
};
OSDefineMetaClassAndStructors(IONetworkStackUserClient, IOUserClient);

class IONetworkStack : public IOService {
  OSDeclareDefaultStructors(IONetworkStack);
 public:
  IOReturn newUserClient(task_t task, void *security, UInt32 type, OSDictionary *, IOUserClient **handler) APPLE_KEXT_OVERRIDE {
    IONetworkStackUserClient *client = OSTypeAlloc(IONetworkStackUserClient);
    if (!client || !client->initWithTask(task, security, type)) { OSSafeReleaseNULL(client); return kIOReturnNoMemory; }
    if (!client->attach(this)) { client->release(); return kIOReturnError; }
    if (!client->start(this)) { client->detach(this); client->release(); return kIOReturnError; }
    *handler = client; return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(IONetworkStack, IOService);

namespace {

IOService *publish(IOService *service, IOService *provider, const char *name) {
  if (!service || !service->attach(provider)) { OSSafeReleaseNULL(service); return nullptr; }
  service->setName(name);
  if (!service->start(provider)) { service->detach(provider); service->release(); return nullptr; }
  service->registerService();
  return service;
}

void publish_registry(const char *ifname) {
  IOService *platform = IOService::getPlatform();
  if (IONetworkStack *stack = OSTypeAlloc(IONetworkStack)) {
    if (!stack->init() || !publish(stack, platform, "IONetworkStack")) log(3, "wifi-net: IONetworkStack failed");
    else stack->release();
  }
  IO80211Controller *controller = OSTypeAlloc(IO80211Controller);
  IO80211Interface *wlan = OSTypeAlloc(IO80211Interface);
  if (!platform || !controller || !wlan || !controller->init() || !wlan->init()) {
    OSSafeReleaseNULL(controller); OSSafeReleaseNULL(wlan); return;
  }
  if (OSData *mac = OSData::withBytes(gMac, 6)) { controller->setProperty("IOMACAddress", mac); mac->release(); }
  controller->setProperty("IOBuiltin", true);
  controller = static_cast<IO80211Controller *>(publish(controller, platform, "GaokunWLANController"));
  if (!controller) { wlan->release(); return; }
  wlan->setProperty("IOInterfaceName", ifname);
  wlan->setProperty("BSD Name", ifname);
  wlan->setProperty("IOInterfaceNamePrefix", "en");
  if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(IFT_ETHER), 32)) { wlan->setProperty("IOInterfaceType", n); n->release(); }
  if (OSNumber *n = OSNumber::withNumber(0ULL, 32)) { wlan->setProperty("IOInterfaceUnit", n); n->release(); }
  wlan->setProperty("IOBuiltin", true);
  wlan->setProperty("IOPrimaryInterface", true);
  wlan->setProperty("IO80211InterfaceRole", "Infrastructure");
  wlan->setProperty("NativeSandboxGrantProcess", "configd,wifid,wifianalyticsd,WiFiCloudAssetsClient,locationd,sharingd,mDNSResponder");
  controller->setProperty("NativeSandboxGrantProcess", "configd,wifid");
  if (!publish(wlan, controller, "GaokunWLAN")) log(3, "wifi-net: GaokunWLAN failed");
  else wlan->release();
  controller->release();
}

void trafficLog(void *, wait_result_t) {
  for (unsigned second = 1;; ++second) {
    IOSleep(1000);
    nw_wifi_status st; nw_wifi_status_get(&st);
    if (st.state == NW_STA_UP && (second % 30U) == 0U && gIf) {
      struct ifnet_stats_param stats; memset(&stats, 0, sizeof stats); ifnet_stat(gIf, &stats);
      log(6, "wifi-net: en0 in=%llu out=%llu", static_cast<unsigned long long>(stats.packets_in), static_cast<unsigned long long>(stats.packets_out));
    }
  }
}

}  // namespace

extern "C" void gaokun_wifi_net_start(const uint8_t mac[6]) {
  if (gIf) return;
  memcpy(gMac, mac, 6);
  gGrp = lck_grp_alloc_init("gaokun-wifi-net", LCK_GRP_ATTR_NULL);
  gLock = lck_mtx_alloc_init(gGrp, LCK_ATTR_NULL);
  gTapLock = lck_spin_alloc_init(gGrp, LCK_ATTR_NULL);
  gTapCall = thread_call_allocate(tap_drain, nullptr);
  struct ifnet_init_eparams p; memset(&p, 0, sizeof p);
  p.ver = IFNET_INIT_CURRENT_VERSION; p.len = sizeof p;
  p.flags = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO;
  p.name = "en"; p.unit = 0;
  p.family = IFNET_FAMILY_ETHERNET; p.subfamily = IFNET_SUBFAMILY_WIFI; p.type = IFT_ETHER;
  p.output = if_output; p.demux = ether_demux; p.add_proto = ether_add_proto;
  p.del_proto = ether_del_proto; p.check_multi = ether_check_multi; p.framer = ether_frameout;
  p.ioctl = if_ioctl; p.event = if_event_stub;
  static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
  p.broadcast_addr = bcast; p.broadcast_len = 6;
  ifnet_t ifp = nullptr;
  errno_t e = ifnet_allocate_extended(&p, &ifp);
  if (e || !ifp) { log(3, "wifi-net: ifnet_allocate failed: %d", e); return; }
  ifnet_set_mtu(ifp, 1500);
  ifnet_set_flags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST, 0xffff);
  ifnet_set_baudrate(ifp, 54000000ULL);
  ifnet_set_hdrlen(ifp, 14);
  ifnet_set_addrlen(ifp, 6);
  ifnet_set_eflags(ifp, IFEF_ENQUEUE_MULTI, IFEF_ENQUEUE_MULTI);
  e = ifnet_attach(ifp, nullptr);
  if (e) { log(3, "wifi-net: ifnet_attach failed: %d", e); ifnet_release(ifp); return; }
  ifnet_set_lladdr(ifp, mac, 6);
  e = bpf_attach(ifp, DLT_EN10MB, 14, nullptr, nullptr);
  if (e) log(3, "wifi-net: bpf_attach failed: %d", e);
  gIf = ifp;
  ifnet_set_flags(ifp, IFF_UP, IFF_UP);
  nw_wifi_set_events(&gEvents);
  publish_registry("en0");
  { uint32_t bpf = 1; PE_parse_boot_argn("gaokun-wifi-bpf", &bpf, sizeof bpf); gBpfTap = bpf != 0; }
  { uint32_t repeat = 0; PE_parse_boot_argn("gaokun-wifi-linkrepeat", &repeat, sizeof repeat); gLinkRepeat = repeat != 0; }
  { uint32_t lqm = 1; PE_parse_boot_argn("gaokun-wifi-lqm", &lqm, sizeof lqm); gLqm = lqm != 0; }
  thread_t t = nullptr;
  if (kernel_thread_start(trafficLog, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
  log(6, "wifi-net: en0 UP mac %02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

extern "C" void gaokun_wifi_get_hud_net(uint32_t *ifUp, uint32_t *ipAddr,
                                        uint64_t *rxPkts, uint64_t *txPkts,
                                        uint32_t *power, int32_t *assocRes) {
  if (power)    *power    = gPower ? 1U : 0U;
  if (assocRes) *assocRes = gAssocResult;
  if (!gIf) {
    if (ifUp)   *ifUp   = 0U;
    if (ipAddr) *ipAddr = 0U;
    if (rxPkts) *rxPkts = 0ULL;
    if (txPkts) *txPkts = 0ULL;
    return;
  }
  if (ifUp) *ifUp = 1U;
  struct ifnet_stats_param stats{};
  ifnet_stat(gIf, &stats);
  if (rxPkts) *rxPkts = stats.packets_in;
  if (txPkts) *txPkts = stats.packets_out;
  uint32_t ip = 0U;
  ifaddr_t *list = nullptr;
  if (!ifnet_get_address_list_family(gIf, &list, AF_INET) && list) {
    if (list[0]) {
      struct sockaddr_in a{};
      if (!ifaddr_address(list[0], reinterpret_cast<struct sockaddr *>(&a), sizeof a)) {
        memcpy(&ip, &a.sin_addr, 4);
      }
    }
    ifnet_free_address_list(list);
  }
  if (ipAddr) *ipAddr = ip;
}
