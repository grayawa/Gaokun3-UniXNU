// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunNvmeGpt.h"

namespace GaokunNvme {
inline const char *signature(const uint8_t *b) {
    if (!memcmp(b + 32, "NXSB", 4)) return "APFS";
    if (!memcmp(b + 3, "-FVE-FS-", 8)) return "BitLocker";
    if (b[510] != 0x55 || b[511] != 0xaa) return "?";
    if (!memcmp(b + 3, "NTFS    ", 8)) return "NTFS";
    if (!memcmp(b + 3, "EXFAT   ", 8)) return "exFAT";
    if (!memcmp(b + 82, "FAT32   ", 8)) return "FAT32";
    if (!memcmp(b + 54, "FAT16   ", 8)) return "FAT16";
    if (!memcmp(b + 54, "FAT12   ", 8)) return "FAT12";
    return "?";
}

inline unsigned fat16(const uint8_t *p) {
    return p[0] | (unsigned(p[1]) << 8);
}
inline unsigned fat32(const uint8_t *p) {
    return fat16(p) | (fat16(p + 2) << 16);
}

// A bounded raw read probe. Never pass names or file contents to the HUD.
// A malformed filesystem only ends this sample. Transport errors stop the queue.
template <typename Reader>
const char *sampleFat(Reader &q, const Partition &part, FatSample &out) {
    const auto *b = reinterpret_cast<const uint8_t *>(q.pages + 2048);
    const unsigned sector = q.r.sector, spc = b[13], reserved = fat16(b + 14), copies = b[16];
    const unsigned total = fat32(b + 32), length = fat32(b + 36), root = fat32(b + 44);
    const unsigned flags = fat16(b + 40), active = (flags & 128) ? flags & 15 : 0;
    const uint64_t first = reserved + uint64_t(copies) * length;
    out.state = "bad-BPB";
    if (sector < 512 || sector > 4096 || (sector & (sector - 1)) || sector != fat16(b + 11) ||
        !spc || spc > 128 || (spc & (spc - 1)) || !reserved || !copies || copies > 2 ||
        active >= copies || fat16(b + 17) || fat16(b + 19) || fat16(b + 22) || fat16(b + 42) ||
        !length || total > part.blocks || first >= total) return nullptr;
    const uint64_t clusters = (total - first) / spc;
    auto valid = [&](unsigned c) { return c >= 2 && c < clusters + 2 && c < 0x0ffffff0; };
    if (!valid(root) || clusters + 2 > uint64_t(length) * sector / 4) return nullptr;
    auto lba = [&](unsigned c) { return part.start + first + uint64_t(c - 2) * spc; };
    unsigned dir = root, file = 0, size = 0;
    for (unsigned level = 0; level < 2; ++level) {
        unsigned child = 0, seen[8] = {}, scanned = 0;
        bool done = false;
        for (unsigned chain = 0; !done; ++chain) {
            out.state = "limit";
            if (chain == 8) return nullptr;
            out.state = "bad-chain";
            if (!valid(dir)) return nullptr;
            for (unsigned n = 0; n < chain; ++n) if (seen[n] == dir) return nullptr;
            seen[chain] = dir;
            for (unsigned i = 0; !done && i < spc; ++i) {
                if (++scanned > 128) { out.state = "limit"; return nullptr; }
                if (auto err = q.read(lba(dir) + i)) return err;
                for (unsigned j = 0; j < sector; j += 32) {
                    const auto *e = b + j;
                    if (!e[0]) { done = true; break; }
                    if (e[0] == 0xe5 || e[0] == '.' || (e[11] & 8)) continue;
                    const unsigned c = (fat16(e + 20) << 16) | fat16(e + 26);
                    if (e[11] & 16) {
                        if (!level) ++out.dirs;
                        if (!child && valid(c) && c != root) child = c;
                    } else {
                        if (!level) ++out.files;
                        if (!file && valid(c) && c != root && c != dir && fat32(e + 28)) {
                            file = c;
                            size = fat32(e + 28);
                        }
                    }
                }
            }
            if (done) break;
            const uint64_t at = uint64_t(dir) * 4;
            if (auto err = q.read(part.start + reserved + uint64_t(active) * length + at / sector)) return err;
            dir = fat32(b + at % sector) & 0x0fffffff;
            done = dir >= 0x0ffffff8;
        }
        if (file || level || !child) break;
        dir = child;
        out.child = true;
    }
    out.state = "no-sample";
    if (!file) return nullptr;
    const unsigned bytes = size < sector ? size : sector;
    if (auto err = q.read(lba(file))) return err;
    const auto crc = crc32Update(UINT32_MAX, b, bytes);
    if (auto err = q.read(lba(file))) return err;
    if (crc != crc32Update(UINT32_MAX, b, bytes)) return "file-mismatch";
    out.bytes = bytes;
    out.state = "read-ok";
    return nullptr;
}

struct Benchmark {
    uint64_t bytes, elapsedNs, batchBytes, batchNs;
    unsigned partition;
};

template <typename Bus, typename Clock>
const char *sampleDisk(Queue<Bus> &q, Benchmark &bench, Clock now) {
    Report &r = q.r;
    if (!r.headerOk || !r.arrayOk || !r.protective || !r.sector || 4096 % r.sector) return "sample-layout";
    const Partition *largest = nullptr;
    for (unsigned i = 0; i < r.partitions && i < kMaxParts; ++i) {
        Partition &part = r.parts[i];
        if (!part.blocks || part.start >= r.blocks || part.blocks > r.blocks - part.start) return "sample-bounds";
        if (auto err = q.read(part.start)) return err;
        part.signature = signature(reinterpret_cast<const uint8_t *>(q.pages + 2048));
        if (r.inspect && !strcmp(part.signature, "FAT32")) {
            if (auto err = sampleFat(q, part, r.fat[i])) return err;
            const auto state = r.fat[i].state;
            if (!r.volume && (r.dataMask & (1U << i)) &&
                (!strcmp(state, "read-ok") || !strcmp(state, "no-sample"))) r.volume = i + 1;
        } else if (r.fast && !r.volume && (r.dataMask & (1U << i)) && !strcmp(part.signature, "FAT32")) {
            const auto *b = reinterpret_cast<const uint8_t *>(q.pages + 2048);
            const unsigned total = q.pages[2048 + 8];
            if ((b[11] | (unsigned(b[12]) << 8)) == r.sector && b[13] && !(b[13] & (b[13] - 1)) &&
                b[16] && !b[17] && !b[18] && !b[22] && !b[23] && total && total <= part.blocks)
                r.volume = i + 1;
        }
        if (!largest || part.blocks > largest->blocks) largest = &part;
    }
    const unsigned step = 4096 / r.sector;
    const unsigned chunks = r.inspect && largest && largest->blocks >= 2U * 65536 * step
        ? 65536 : 2048;
    if (!largest || largest->blocks < 2U * chunks * step) return nullptr;
    bench.partition = largest->index;
    const uint64_t start = now();
    for (unsigned i = 0; i < chunks; ++i) {
        if (auto err = q.read(largest->start + (chunks + i) * step, step)) return err;
        bench.bytes += 4096;
        if ((i & 31U) == 31U && now() - start >= 10000000000ULL) break;
    }
    bench.elapsedNs = now() - start;
    if (r.fast) {
        const uint64_t base = largest->start + chunks * step;
        // Check the full first batch against eight independent reads before publication.
        if (auto err = q.batchRead(base, 8 * step)) return err;
        for (unsigned i = 0; i < 8; ++i) {
            if (auto err = q.read(base + i * step, step)) return err;
            if (memcmp(q.pages + 2048, q.pages + 5120 + i * 1024, 4096)) return "batch-mismatch";
        }
        const uint64_t begin = now();
        while (bench.batchBytes < bench.bytes) {
            if (auto err = q.batchRead(base + bench.batchBytes / r.sector, 8 * step)) return err;
            bench.batchBytes += 32768;
            if (now() - begin >= 10000000000ULL) break;
        }
        bench.batchNs = now() - begin;
        memset(q.pages + 5120, 0, 32768);
    }
    memset(q.pages + 2048, 0, 4096);
    return nullptr;
}

} // namespace GaokunNvme
