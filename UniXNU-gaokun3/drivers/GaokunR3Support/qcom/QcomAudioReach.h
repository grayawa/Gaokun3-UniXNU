/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Qualcomm AudioReach (APM + PRM) GPR packet encoder/parser for SC8280XP gaokun3.
 * Adapted from UniXNU-sheng/fuxi (ShengAudioReach.h) for WSA_CODEC_DMA_RX_0 speakers. */
#ifndef QCOM_AUDIOREACH_H
#define QCOM_AUDIOREACH_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AR_APM_IID 1u
#define AR_PRM_IID 2u

#define AR_OP_GRAPH_OPEN 0x01001000u
#define AR_OP_GRAPH_PREPARE 0x01001001u
#define AR_OP_GRAPH_START 0x01001002u
#define AR_OP_GRAPH_STOP 0x01001003u
#define AR_OP_GRAPH_CLOSE 0x01001004u
#define AR_OP_SET_CFG 0x01001006u
#define AR_OP_MEM_MAP 0x0100100Cu
#define AR_OP_MEM_UNMAP 0x0100100Du
#define AR_OP_PRM_REQUEST 0x0100100Fu
#define AR_OP_PRM_RELEASE 0x01001010u
#define AR_OP_MEM_MAP_DONE 0x02001001u
#define AR_OP_PRM_REQUEST_DONE 0x02001002u
#define AR_OP_PRM_RELEASE_DONE 0x02001003u
#define AR_OP_WRITE 0x0400100Au
#define AR_OP_WRITE_DONE 0x05001004u
#define AR_OP_READ 0x0400100Bu
#define AR_OP_READ_DONE 0x05001005u

/* Module IDs */
#define AR_MOD_WR_SHMEM 0x07001000u
#define AR_MOD_RD_SHMEM 0x07001001u
#define AR_MOD_PCM_CNV 0x07001003u
#define AR_MOD_PCM_ENC 0x07001004u
#define AR_MOD_PCM_DEC 0x07001005u
#define AR_MOD_CODEC_DMA_SINK 0x07001023u
#define AR_MOD_CODEC_DMA_SOURCE 0x07001024u

/* Subgraph & instance IDs */
#define AR_SG_PLAY 0x4001u
#define AR_SG_REC 0x4002u
#define AR_SG_PLAY_HPH 0x4003u
#define AR_SG_REC_HS 0x4004u
#define AR_SG_SPEAKER 0x4005u
#define AR_SG_MIC 0x4006u
#define AR_SG_HPH 0x4007u
#define AR_SG_HSMIC 0x4008u
#define AR_IID_PLAY_SHMEM 0x6001u
#define AR_IID_PLAY_DEC 0x6002u
#define AR_IID_PLAY_CNV 0x6003u
#define AR_IID_REC_CNV 0x6021u
#define AR_IID_REC_ENC 0x6022u
#define AR_IID_REC_SHMEM 0x6023u
#define AR_IID_HPH_SHMEM 0x6031u
#define AR_IID_HPH_DEC 0x6032u
#define AR_IID_HPH_CNV 0x6033u
#define AR_IID_HSREC_CNV 0x6041u
#define AR_IID_HSREC_ENC 0x6042u
#define AR_IID_HSREC_SHMEM 0x6043u
#define AR_IID_SPEAKER_DMA 0x6051u
#define AR_IID_MIC_DMA 0x6061u
#define AR_IID_HPH_DMA 0x6071u
#define AR_IID_HSMIC_DMA 0x6081u

/* LPAIF types & CODEC DMA indices (1-based) */
#define AR_LPAIF_RXTX 1u
#define AR_LPAIF_WSA 2u
#define AR_LPAIF_VA 3u
#define AR_CODEC_RX0 1u
#define AR_CODEC_TX0 1u
#define AR_CODEC_TX3 4u

/* PRM hardware core vote IDs & clock IDs (from Linux q6prm.h) */
#define AR_HW_MACRO 1u
#define AR_HW_DCODEC 2u
#define AR_CLK_WSA_CORE_MCLK 0x305u
#define AR_CLK_WSA_CORE_NPL_MCLK 0x306u
#define AR_CLK_VA_CORE_MCLK 0x307u
#define AR_CLK_VA_CORE_2X_MCLK 0x308u
#define AR_CLK_TX_CORE_MCLK 0x30Cu
#define AR_CLK_TX_CORE_NPL_MCLK 0x30Du
#define AR_CLK_RX_CORE_MCLK 0x30Eu
#define AR_CLK_RX_CORE_NPL_MCLK 0x30Fu
#define AR_CLK_RX_CORE_TX_MCLK 0x312u
#define AR_CLK_RX_CORE_TX_2X_MCLK 0x313u
#define AR_CLK_WSA_CORE_TX_MCLK 0x314u
#define AR_CLK_WSA_CORE_TX_2X_MCLK 0x315u

typedef struct {
    uint32_t rate;
    uint16_t bits;
    uint16_t channels;
} ArFormat;

uint32_t ar_open_wsa_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_wsa_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                      const ArFormat *f, uint32_t channel_mask);
uint32_t ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_graph_command(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t opcode, uint32_t sg);
uint32_t ar_map(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t bytes);
uint32_t ar_unmap(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t handle);
uint32_t ar_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
uint32_t ar_write_to(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t dst_iid,
                     uint64_t address, uint32_t handle, uint32_t bytes);

uint32_t ar_open_hph_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_hph_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                              const ArFormat *f, uint32_t channel_mask);
uint32_t ar_open_hph_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_hph_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_config_hph_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);

uint32_t ar_open_va_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_va_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                 const ArFormat *f, uint32_t channel_mask);
uint32_t ar_open_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_read(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                 uint64_t address, uint32_t handle, uint32_t bytes);
uint32_t ar_read_from(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t dst_iid,
                      uint64_t address, uint32_t handle, uint32_t bytes);

uint32_t ar_open_hsmic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_hsmic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                const ArFormat *f, uint32_t channel_mask);
uint32_t ar_open_hs_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_hs_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);

uint32_t ar_prm_clock(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t clock_id, uint32_t hz);
uint32_t ar_prm_vote(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t block, int enable);

typedef struct {
    uint32_t opcode, token, src_port;
    uint32_t result_opcode, status;
    uint32_t handle;
    uint64_t address;
    uint32_t data_bytes, offset;
} ArAnswer;

enum {
    ArUnknown = 0,
    ArBasicResult = 1,
    ArMapped = 2,
    ArWriteDone = 3,
    ArReadDone = 4,
    ArFrameworkState = 5,
    ArPrmDone = 6,
    ArBad = -1
};

int ar_parse(const uint8_t *in, uint32_t length, ArAnswer *a);

#ifdef __cplusplus
}
#endif
#endif
