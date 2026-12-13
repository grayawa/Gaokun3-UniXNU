/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Qualcomm GPR (Generic Packet Router) over GLINK channel "adsp_apps".
 * Imported from UniXNU-sheng/fuxi (ShengGpr.h). */
#ifndef QCOM_GPR_H
#define QCOM_GPR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define GPR_HEADER_BYTES 24u
#define GPR_VERSION 0u
#define GPR_DOMAIN_MODEM 1u
#define GPR_DOMAIN_ADSP 2u
#define GPR_DOMAIN_APPS 3u
#define GPR_PORT_APM 1u
#define GPR_OP_BASIC_RESULT 0x02001005u
#define GPR_OP_APM_GET_SPF_STATE 0x01001021u
#define GPR_OP_APM_SPF_STATE 0x02001007u
#define GPR_MAX_PACKET 512u

typedef struct {
    uint32_t version, header_bytes, size;
    uint32_t dst_domain, src_domain, src_port, dst_port, token, opcode;
    const uint8_t *payload;
    uint32_t payload_bytes;
} GprPacket;

enum {GprOk = 0, GprShort = -1, GprBadVersion = -2, GprBadHeader = -3, GprBadSize = -4};

uint32_t gpr_encode(uint8_t *out, uint32_t capacity, const GprPacket *p, const void *payload, uint32_t payload_bytes);
int gpr_decode(const uint8_t *in, uint32_t length, GprPacket *p);
int gpr_basic_result(const GprPacket *p, uint32_t *opcode, uint32_t *status);

enum {SpfIdle, SpfWaiting, SpfReady, SpfGaveUp};
enum {SpfIgnored = 0, SpfNotReady = 1, SpfIsReady = 2, SpfError = 3, SpfDone = 4};
typedef struct {
    uint32_t port, token, state, queries, max_queries;
    uint32_t answers, errors, timeouts, ignored, last_status, last_opcode;
} GprSpfProbe;

void gpr_spf_init(GprSpfProbe *s, uint32_t port, uint32_t max_queries);
uint32_t gpr_spf_next(GprSpfProbe *s, uint8_t out[GPR_HEADER_BYTES]);
int gpr_spf_receive(GprSpfProbe *s, const uint8_t *data, uint32_t length);
int gpr_spf_timeout(GprSpfProbe *s);

#ifdef __cplusplus
}
#endif
#endif
