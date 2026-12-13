// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunQcomBus.h: Shared SC8280XP Qualcomm DSP Bus (SLPI + ADSP coexist cleanly)
// Owns single-instance SMEM, TCSR Mutex 3, IPCC SPI 229 demux, AOSS QMP, RPMh Active TCS 1,
// serialized EL3 SCM PAS calls, and LZ4 frame decompression.
#pragma once
#include <stddef.h>
#include <stdint.h>

extern "C" {
#include "qcom/QcomSmem.h"

typedef void (*GaokunIpccHandler)(void *ctx, uint32_t signal);

// Initialize shared SC8280XP QCOM bus once (thread-safe, idempotent). Returns 0 on success.
int gaokun_qcom_bus_init(void);

// Register IPCC client handler (lock-free ISR dispatch) and enable SMP2P + GLINK signals.
void gaokun_qcom_bus_ipcc_register(uint32_t client, GaokunIpccHandler fn, void *ctx);
void gaokun_qcom_bus_ipcc_enable(uint32_t client, uint32_t signal);
void gaokun_qcom_bus_ipcc_ring(uint32_t client, uint32_t signal);
uint32_t gaokun_qcom_bus_ipcc_irqs(void);

// SMEM helpers (protected by bus lock + TCSR Mutex 3).
int gaokun_qcom_bus_smem_partition(uint16_t host0, uint16_t host1, QcomSmemPartition *out);
int gaokun_qcom_bus_smem_alloc(QcomSmemPartition *part, uint16_t id, uint32_t size);
volatile uint8_t *gaokun_qcom_bus_smem_find(const QcomSmemPartition *part, uint16_t id, uint32_t *size);
void gaokun_qcom_bus_read_crash(uint16_t crashItem, char *out, size_t cap);

// Serialized AOSS QMP load_state="name" = on.
int gaokun_qcom_bus_qmp_load_state(const char *subsysName, int *outQmpState);

// Refcounted RPMh Active TCS 1 lcx.lvl + lmx.lvl vote.
int gaokun_qcom_bus_rails_acquire(uint32_t *outLcx, uint32_t *outLmx);
void gaokun_qcom_bus_rails_release(void);

// Look up a VRM resource in cmd-db (first match) and send a single-command RPMh Active TCS 1 write
// to (address + regOff): regOff=0 voltage(mV), regOff=4 enable(0/1), regOff=8 mode(7=HPM).
int gaokun_qcom_bus_rpmh_vrm_write(const char *name, uint32_t regOff, uint32_t val);

// Look up an ARC resource in cmd-db and send a single-command RPMh Active TCS 1 vote for >= minLevel.
int gaokun_qcom_bus_rpmh_arc_vote(const char *name, uint32_t minLevel, uint32_t *outIdx);

// Serialized EL3 SCM PAS call.
bool gaokun_qcom_bus_scm_pas(uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c,
                             int64_t *outX0, uint64_t *outX1);

// ARM64 DC CIVAC cache clean+invalidate to PoC + DSB SY.
void gaokun_qcom_bus_clean_poc(const void *start, size_t len);

// Minimal LZ4 frame decompressor (for `lz4 -9 -B4 --no-frame-crc`).
int gaokun_qcom_bus_lz4_decompress(const uint8_t *src, size_t srcLen,
                                   uint8_t *dst, size_t dstCap, size_t *outTotal);
}
