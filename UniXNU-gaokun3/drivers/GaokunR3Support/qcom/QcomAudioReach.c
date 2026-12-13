/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Qualcomm AudioReach (APM + PRM) GPR packet encoder/parser for SC8280XP gaokun3.
 * Adapted from UniXNU-sheng/fuxi (ShengAudioReach.c) for WSA_CODEC_DMA_RX_0 speakers. */
#include "QcomAudioReach.h"
#include "QcomGpr.h"

#define PARAM_HEADER 16u
#define CMD_HEADER 16u
#define PARAM_CONTAINER_CONFIG 0x08001000u
#define PARAM_SG_CONFIG 0x08001001u
#define PARAM_MODULE_LIST 0x08001002u
#define PARAM_MODULE_PROP 0x08001003u
#define PARAM_MODULE_CONN 0x08001004u
#define PARAM_SG_LIST 0x08001005u
#define PARAM_PCM_OUTPUT 0x08001008u
#define PARAM_MEDIA_FORMAT 0x0800100Cu
#define PROP_SG_PERF 0x0800100Eu
#define PROP_SG_DIRECTION 0x0800100Fu
#define PROP_SG_SCENARIO 0x08001010u
#define PROP_CONT_CAPS 0x08001011u
#define PROP_CONT_POS 0x08001012u
#define PROP_CONT_STACK 0x08001013u
#define PROP_CONT_DOMAIN 0x08001014u
#define PROP_PORT_INFO 0x08001015u
#define PARAM_HW_EP_MF 0x08001017u
#define PARAM_FRAME_SIZE_FACTOR 0x08001018u
#define PARAM_CODEC_DMA_INTF 0x08001063u
#define PARAM_HW_EP_POWER_MODE 0x08001176u

#define CONTAINER_GC 0x0B001001u
#define MEDIA_PCM 0x09001000u
#define PERF_LOW_LATENCY 2u
#define DIR_TX 1u
#define DIR_RX 2u
#define SCENARIO_PLAYBACK 1u
#define SCENARIO_RECORD 2u
#define POS_STREAM 1u
#define POS_GLOBAL_DEV 4u
#define DOMAIN_ADSP 2u
#define STACK 8192u
#define OUT_PORT 1u
#define IN_PORT 2u
#define INTERLEAVED 1u
#define DEINTERLEAVED_UNPACKED 3u

typedef struct { uint8_t *p; uint32_t n, cap; int bad; } W;

static void put8(W *w, uint32_t v) {
    if (w->n + 1u > w->cap) { w->bad = 1; return; }
    w->p[w->n++] = (uint8_t)v;
}
static void put16(W *w, uint32_t v) { put8(w, v); put8(w, v >> 8); }
static void put32(W *w, uint32_t v) { put16(w, v); put16(w, v >> 16); }
static void pad_to(W *w, uint32_t end) { while (!w->bad && w->n < end) put8(w, 0); }
static uint32_t align8(uint32_t v) { return (v + 7u) & ~7u; }
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void set32(W *w, uint32_t at, uint32_t v) {
    if (at + 4u <= w->n) {
        w->p[at] = (uint8_t)v;
        w->p[at + 1] = (uint8_t)(v >> 8);
        w->p[at + 2] = (uint8_t)(v >> 16);
        w->p[at + 3] = (uint8_t)(v >> 24);
    }
}

static void begin(W *w, uint8_t *out, uint32_t capacity, uint32_t port, uint32_t dst, uint32_t token, uint32_t opcode) {
    w->p = out;
    w->n = 0;
    w->cap = capacity < GPR_MAX_PACKET ? capacity : GPR_MAX_PACKET;
    w->bad = 0;
    put32(w, 0);
    put32(w, GPR_DOMAIN_ADSP | (GPR_DOMAIN_APPS << 8));
    put32(w, port);
    put32(w, dst);
    put32(w, token);
    put32(w, opcode);
}

static uint32_t finish(W *w) {
    if (w->bad) return 0;
    set32(w, 0, (GPR_VERSION & 0xfu) | ((GPR_HEADER_BYTES / 4u) << 4) | (w->n << 8));
    return w->n;
}

static void cmd_header(W *w, uint32_t payload) { put32(w, 0); put32(w, 0); put32(w, 0); put32(w, payload); }
static uint32_t cmd_payload_start(W *w) { uint32_t at = w->n; cmd_header(w, 0); return at; }
static void cmd_payload_end(W *w, uint32_t at) { set32(w, at + 12u, w->n - at - CMD_HEADER); }
static uint32_t param_begin(W *w, uint32_t iid, uint32_t id) {
    uint32_t at = w->n;
    put32(w, iid); put32(w, id); put32(w, 0); put32(w, 0);
    return at;
}
static void param_end(W *w, uint32_t at) {
    pad_to(w, at + align8(w->n - at));
    set32(w, at + 8u, w->n - at - PARAM_HEADER);
}

typedef struct { uint32_t id, perf, direction, scenario; } Sg;
typedef struct { uint32_t id, position; } Container;
typedef struct { uint32_t module, iid, inputs, outputs; } Module;
typedef struct { uint32_t from, to; } Link;

static uint32_t graph_open(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                           const Sg *sg, const Container *c,
                           const Module *m, unsigned modules, const Link *l, unsigned links) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_GRAPH_OPEN);
    const uint32_t cmd = cmd_payload_start(&w);
    uint32_t at = param_begin(&w, AR_APM_IID, PARAM_SG_CONFIG);
    put32(&w, 1);
    put32(&w, sg->id); put32(&w, 3);
    put32(&w, PROP_SG_PERF); put32(&w, 4); put32(&w, sg->perf);
    put32(&w, PROP_SG_DIRECTION); put32(&w, 4); put32(&w, sg->direction);
    put32(&w, PROP_SG_SCENARIO); put32(&w, 4); put32(&w, sg->scenario);
    param_end(&w, at);

    at = param_begin(&w, AR_APM_IID, PARAM_CONTAINER_CONFIG);
    put32(&w, 1);
    put32(&w, c->id); put32(&w, 4);
    put32(&w, PROP_CONT_CAPS); put32(&w, 8); put32(&w, 1); put32(&w, CONTAINER_GC);
    put32(&w, PROP_CONT_POS); put32(&w, 4); put32(&w, c->position);
    put32(&w, PROP_CONT_STACK); put32(&w, 4); put32(&w, STACK);
    put32(&w, PROP_CONT_DOMAIN); put32(&w, 4); put32(&w, DOMAIN_ADSP);
    param_end(&w, at);

    at = param_begin(&w, AR_APM_IID, PARAM_MODULE_LIST);
    put32(&w, 1);
    put32(&w, sg->id); put32(&w, c->id); put32(&w, modules);
    for (unsigned i = 0; i < modules; ++i) { put32(&w, m[i].module); put32(&w, m[i].iid); }
    param_end(&w, at);

    at = param_begin(&w, AR_APM_IID, PARAM_MODULE_PROP);
    put32(&w, modules);
    for (unsigned i = 0; i < modules; ++i) {
        put32(&w, m[i].iid); put32(&w, 1); put32(&w, PROP_PORT_INFO);
        put32(&w, 8); put32(&w, m[i].inputs); put32(&w, m[i].outputs);
    }
    param_end(&w, at);

    at = param_begin(&w, AR_APM_IID, PARAM_MODULE_CONN);
    put32(&w, links);
    for (unsigned i = 0; i < links; ++i) {
        put32(&w, l[i].from); put32(&w, OUT_PORT); put32(&w, l[i].to); put32(&w, IN_PORT);
    }
    param_end(&w, at);

    cmd_payload_end(&w, cmd);
    return finish(&w);
}

static uint32_t open_dma_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                uint32_t sg_id, uint32_t position, uint32_t scenario,
                                uint32_t mod_id, uint32_t iid, uint32_t inputs, uint32_t outputs) {
    const Sg sg = {sg_id, PERF_LOW_LATENCY, DIR_TX, scenario};
    const Container c = {sg_id, position};
    const Module m[] = {{mod_id, iid, inputs, outputs}};
    return graph_open(out, capacity, port, token, &sg, &c, m, 1, 0, 0);
}

static void hw_ep_mf(W *w, uint32_t iid, const ArFormat *f) {
    const uint32_t at = param_begin(w, iid, PARAM_HW_EP_MF);
    put32(w, f->rate); put16(w, f->bits); put16(w, f->channels); put32(w, 1);
    param_end(w, at);
}

static void frame_size_factor(W *w, uint32_t iid) {
    const uint32_t at = param_begin(w, iid, PARAM_FRAME_SIZE_FACTOR);
    put32(w, 1);
    param_end(w, at);
}

static void channel_map(W *w, unsigned channels) {
    for (unsigned i = 0; i < channels; ++i) put8(w, i + 1u);
}

static uint32_t config_dma_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                  uint32_t iid, uint32_t lpaif_type, uint32_t intf_idx,
                                  const ArFormat *f, uint32_t channel_mask) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    hw_ep_mf(&w, iid, f);
    frame_size_factor(&w, iid);
    uint32_t at = param_begin(&w, iid, PARAM_CODEC_DMA_INTF);
    put32(&w, lpaif_type);
    put32(&w, intf_idx);
    put32(&w, channel_mask);
    param_end(&w, at);
    at = param_begin(&w, iid, PARAM_HW_EP_POWER_MODE);
    put32(&w, 0);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

static uint32_t open_playback_stream_for(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                         uint32_t sg_id, uint32_t shmem_iid, uint32_t dec_iid,
                                         uint32_t cnv_iid, uint32_t dma_iid) {
    const Sg sg = {sg_id, PERF_LOW_LATENCY, DIR_RX, SCENARIO_PLAYBACK};
    const Container c = {sg_id, POS_STREAM};
    const Module m[] = {
        {AR_MOD_WR_SHMEM, shmem_iid, 0, 1},
        {AR_MOD_PCM_DEC, dec_iid, 1, 1},
        {AR_MOD_PCM_CNV, cnv_iid, 1, 1}
    };
    const Link l[] = {
        {shmem_iid, dec_iid},
        {dec_iid, cnv_iid},
        {cnv_iid, dma_iid}
    };
    return graph_open(out, capacity, port, token, &sg, &c, m, 3, l, 3);
}

uint32_t ar_open_wsa_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_dma_device(out, capacity, port, token, AR_SG_SPEAKER, POS_STREAM, SCENARIO_PLAYBACK,
                           AR_MOD_CODEC_DMA_SINK, AR_IID_SPEAKER_DMA, 1, 0);
}

uint32_t ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_playback_stream_for(out, capacity, port, token, AR_SG_PLAY,
                                    AR_IID_PLAY_SHMEM, AR_IID_PLAY_DEC, AR_IID_PLAY_CNV, AR_IID_SPEAKER_DMA);
}

uint32_t ar_open_hph_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_dma_device(out, capacity, port, token, AR_SG_HPH, POS_STREAM, SCENARIO_PLAYBACK,
                           AR_MOD_CODEC_DMA_SINK, AR_IID_HPH_DMA, 1, 0);
}

uint32_t ar_open_hph_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_playback_stream_for(out, capacity, port, token, AR_SG_PLAY_HPH,
                                    AR_IID_HPH_SHMEM, AR_IID_HPH_DEC, AR_IID_HPH_CNV, AR_IID_HPH_DMA);
}

uint32_t ar_config_wsa_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                      const ArFormat *f, uint32_t channel_mask) {
    return config_dma_device(out, capacity, port, token, AR_IID_SPEAKER_DMA, AR_LPAIF_WSA, AR_CODEC_RX0, f, channel_mask);
}

uint32_t ar_config_hph_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                              const ArFormat *f, uint32_t channel_mask) {
    return config_dma_device(out, capacity, port, token, AR_IID_HPH_DMA, AR_LPAIF_RXTX, AR_CODEC_RX0, f, channel_mask);
}

static void pcm_output(W *w, uint32_t iid, const ArFormat *f, uint32_t interleaving) {
    const uint32_t at = param_begin(w, iid, PARAM_PCM_OUTPUT);
    put32(w, 1); put32(w, MEDIA_PCM); put32(w, (16u + f->channels + 3u) & ~3u);
    put16(w, f->bits); put16(w, 1); put16(w, f->bits); put16(w, f->bits - 1u);
    put16(w, 1); put16(w, interleaving); put16(w, 0);
    put16(w, f->channels);
    channel_map(w, f->channels);
    param_end(w, at);
}

static uint32_t config_playback_stream_for(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                           uint32_t dec_iid, uint32_t cnv_iid, const ArFormat *f) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    pcm_output(&w, dec_iid, f, INTERLEAVED);
    pcm_output(&w, cnv_iid, f, DEINTERLEAVED_UNPACKED);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

static uint32_t config_playback_shmem_for(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                          uint32_t shmem_iid, const ArFormat *f) {
    W w;
    begin(&w, out, capacity, port, shmem_iid, token, AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, shmem_iid, PARAM_MEDIA_FORMAT);
    const uint32_t body = align8(12u + 16u + f->channels);
    put32(&w, 1); put32(&w, MEDIA_PCM); put32(&w, body + PARAM_HEADER - 12u);
    put32(&w, f->rate); put16(&w, f->bits); put16(&w, 1); put16(&w, f->bits);
    put16(&w, f->bits - 1u); put16(&w, 1); put16(&w, f->channels);
    channel_map(&w, f->channels);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_playback_stream_for(out, capacity, port, token, AR_IID_PLAY_DEC, AR_IID_PLAY_CNV, f);
}

uint32_t ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_playback_shmem_for(out, capacity, port, token, AR_IID_PLAY_SHMEM, f);
}

uint32_t ar_config_hph_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_playback_stream_for(out, capacity, port, token, AR_IID_HPH_DEC, AR_IID_HPH_CNV, f);
}

uint32_t ar_config_hph_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_playback_shmem_for(out, capacity, port, token, AR_IID_HPH_SHMEM, f);
}

uint32_t ar_graph_command(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t opcode, uint32_t sg) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, opcode);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, AR_APM_IID, PARAM_SG_LIST);
    put32(&w, 1); put32(&w, sg);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t ar_map(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t bytes) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_MEM_MAP);
    put16(&w, 3); put16(&w, 1); put32(&w, 0);
    put32(&w, (uint32_t)address); put32(&w, (uint32_t)(address >> 32)); put32(&w, (bytes + 4095u) & ~4095u);
    pad_to(&w, w.n + CMD_HEADER);
    return finish(&w);
}

uint32_t ar_unmap(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t handle) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_MEM_UNMAP);
    put32(&w, handle);
    pad_to(&w, w.n + CMD_HEADER);
    return finish(&w);
}

uint32_t ar_write_to(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t dst_iid,
                     uint64_t address, uint32_t handle, uint32_t bytes) {
    W w;
    begin(&w, out, capacity, port, dst_iid, token, AR_OP_WRITE);
    put32(&w, (uint32_t)address); put32(&w, (uint32_t)(address >> 32)); put32(&w, handle); put32(&w, bytes);
    put32(&w, 0); put32(&w, 0); put32(&w, 0);
    put32(&w, 0); put32(&w, 0); put32(&w, 0); put32(&w, 0);
    return finish(&w);
}

uint32_t ar_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes) {
    return ar_write_to(out, capacity, port, token, AR_IID_PLAY_SHMEM, address, handle, bytes);
}

static uint32_t open_capture_stream_for(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                        uint32_t sg_id, uint32_t dma_iid, uint32_t cnv_iid,
                                        uint32_t enc_iid, uint32_t shmem_iid) {
    const Sg sg = {sg_id, PERF_LOW_LATENCY, DIR_TX, SCENARIO_RECORD};
    const Container c = {sg_id, POS_GLOBAL_DEV};
    const Module m[] = {
        {AR_MOD_PCM_CNV, cnv_iid, 1, 1},
        {AR_MOD_PCM_ENC, enc_iid, 1, 1},
        {AR_MOD_RD_SHMEM, shmem_iid, 1, 0}
    };
    const Link l[] = {
        {dma_iid, cnv_iid},
        {cnv_iid, enc_iid},
        {enc_iid, shmem_iid}
    };
    return graph_open(out, capacity, port, token, &sg, &c, m, 3, l, 3);
}

static uint32_t config_capture_stream_for(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                          uint32_t cnv_iid, uint32_t enc_iid, const ArFormat *f) {
    W w;
    begin(&w, out, capacity, port, AR_APM_IID, token, AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    pcm_output(&w, cnv_iid, f, INTERLEAVED);
    pcm_output(&w, enc_iid, f, INTERLEAVED);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t ar_open_va_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_dma_device(out, capacity, port, token, AR_SG_MIC, POS_GLOBAL_DEV, SCENARIO_RECORD,
                           AR_MOD_CODEC_DMA_SOURCE, AR_IID_MIC_DMA, 0, 1);
}

uint32_t ar_config_va_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                 const ArFormat *f, uint32_t channel_mask) {
    return config_dma_device(out, capacity, port, token, AR_IID_MIC_DMA, AR_LPAIF_VA, AR_CODEC_TX0, f, channel_mask);
}

uint32_t ar_open_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_capture_stream_for(out, capacity, port, token, AR_SG_REC,
                                   AR_IID_MIC_DMA, AR_IID_REC_CNV, AR_IID_REC_ENC, AR_IID_REC_SHMEM);
}

uint32_t ar_config_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_capture_stream_for(out, capacity, port, token, AR_IID_REC_CNV, AR_IID_REC_ENC, f);
}

uint32_t ar_open_hsmic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_dma_device(out, capacity, port, token, AR_SG_HSMIC, POS_GLOBAL_DEV, SCENARIO_RECORD,
                           AR_MOD_CODEC_DMA_SOURCE, AR_IID_HSMIC_DMA, 0, 1);
}

uint32_t ar_config_hsmic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                const ArFormat *f, uint32_t channel_mask) {
    return config_dma_device(out, capacity, port, token, AR_IID_HSMIC_DMA, AR_LPAIF_RXTX, AR_CODEC_TX3, f, channel_mask);
}

uint32_t ar_open_hs_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token) {
    return open_capture_stream_for(out, capacity, port, token, AR_SG_REC_HS,
                                   AR_IID_HSMIC_DMA, AR_IID_HSREC_CNV, AR_IID_HSREC_ENC, AR_IID_HSREC_SHMEM);
}

uint32_t ar_config_hs_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f) {
    return config_capture_stream_for(out, capacity, port, token, AR_IID_HSREC_CNV, AR_IID_HSREC_ENC, f);
}

uint32_t ar_read_from(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t dst_iid,
                      uint64_t address, uint32_t handle, uint32_t bytes) {
    W w;
    begin(&w, out, capacity, port, dst_iid, token, AR_OP_READ);
    put32(&w, (uint32_t)address); put32(&w, (uint32_t)(address >> 32)); put32(&w, handle); put32(&w, bytes);
    put32(&w, 0); put32(&w, 0); put32(&w, 0); put32(&w, 0);
    return finish(&w);
}

uint32_t ar_read(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                 uint64_t address, uint32_t handle, uint32_t bytes) {
    return ar_read_from(out, capacity, port, token, AR_IID_REC_SHMEM, address, handle, bytes);
}

uint32_t ar_prm_clock(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t clock_id, uint32_t hz) {
    W w;
    begin(&w, out, capacity, port, AR_PRM_IID, token, hz ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, AR_PRM_IID, 0x0800102Cu);
    put32(&w, 1); put32(&w, clock_id);
    if (hz) { put32(&w, hz); put32(&w, 1u); put32(&w, 0u); }
    set32(&w, at + 8u, w.n - at - PARAM_HEADER);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t ar_prm_vote(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t block, int enable) {
    W w;
    begin(&w, out, capacity, port, AR_PRM_IID, token, enable ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, AR_PRM_IID, 0x08001032u);
    put32(&w, block);
    set32(&w, at + 8u, w.n - at - PARAM_HEADER);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

int ar_parse(const uint8_t *in, uint32_t length, ArAnswer *a) {
    GprPacket p;
    for (unsigned i = 0; i < sizeof(*a); ++i) ((uint8_t *)a)[i] = 0;
    if (gpr_decode(in, length, &p) != GprOk) return ArBad;
    a->opcode = p.opcode;
    a->token = p.token;
    a->src_port = p.src_port;
    const uint8_t *d = p.payload;
    switch (p.opcode) {
    case GPR_OP_BASIC_RESULT:
        if (p.payload_bytes < 8u) return ArBad;
        a->result_opcode = le32(d);
        a->status = le32(d + 4u);
        return ArBasicResult;
    case AR_OP_PRM_REQUEST_DONE:
    case AR_OP_PRM_RELEASE_DONE:
        if (p.payload_bytes < 4u) return ArBad;
        a->status = le32(d + (p.payload_bytes >= 8u ? 4u : 0u));
        return ArPrmDone;
    case GPR_OP_APM_SPF_STATE:
        if (p.payload_bytes < 4u) return ArBad;
        a->status = le32(d);
        return ArFrameworkState;
    case AR_OP_MEM_MAP_DONE:
        if (p.payload_bytes < 4u) return ArBad;
        a->handle = le32(d);
        return ArMapped;
    case AR_OP_WRITE_DONE:
        if (p.payload_bytes < 16u) return ArBad;
        a->address = le32(d) | ((uint64_t)le32(d + 4u) << 32);
        a->handle = le32(d + 8u);
        a->status = le32(d + 12u);
        return ArWriteDone;
    case AR_OP_READ_DONE:
        if (p.payload_bytes < 20u) return ArBad;
        a->status = le32(d);
        a->address = le32(d + 4u) | ((uint64_t)le32(d + 8u) << 32);
        a->handle = le32(d + 12u);
        a->data_bytes = le32(d + 16u);
        a->offset = 0u; /* d + 20 is timestamp_lsw in DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 */
        return ArReadDone;
    default:
        return ArUnknown;
    }
}
