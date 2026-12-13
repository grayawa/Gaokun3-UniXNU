// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunNvme.h"

// The isolated boot profile parses GPT privately before any IOMedia publication.
namespace GaokunNvme {
inline uint32_t crc32Update(uint32_t crc, const uint8_t *p, unsigned count) {
    while (count--) {
        crc ^= *p++;
        for (unsigned b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
    }
    return crc;
}

// Both XNU on this board and the host tests use little-endian words.
inline uint64_t wordPair(const uint32_t *p) {
    return p[0] | (uint64_t(p[1]) << 32);
}

// B720D5DB-3C6A-4149-8B8D-2A8CFFD9009C in GPT byte order.
inline bool unixnuType(const uint32_t *entry) {
    return wordPair(entry) == 0x41493c6ab720d5dbULL && wordPair(entry + 2) == 0x9c00d9ff8c2a8d8bULL;
}

inline const char *selectRoot(Report &r, unsigned slot) {
    if (!r.protective || !r.headerOk || !r.arrayOk || r.sector != 512 ||
        !slot || slot > r.partitions || r.partitions > kMaxParts) return "root-gpt";
    const auto &root = r.parts[slot - 1];
    if (root.index != 16 || root.blocks != (1ULL << 26) || root.start >= r.blocks ||
        root.blocks > r.blocks - root.start) return "root-layout";
    for (unsigned i = 0; i < r.partitions; ++i) {
        const auto &part = r.parts[i];
        if (i != slot - 1 && part.start < root.start + root.blocks &&
            root.start < part.start + part.blocks) return "root-overlap";
    }
    r.volume = slot;
    return nullptr;
}

template <typename Bus>
const char *probeGpt(Bus &bus, Report &r, uint32_t *pages) {
    auto *data = pages + 2048;
    auto *bytes = reinterpret_cast<uint8_t *>(data);
    Queue<Bus> q{bus, r, pages};
    const char *err;
    if ((err = q.read(0))) return err;
    if (bytes[510] == 0x55 && bytes[511] == 0xaa) {
        for (unsigned i = 446; i < 510; i += 16)
            if (bytes[i + 4] == 0xee &&
                bytes[i + 8] == 1 && !bytes[i + 9] && !bytes[i + 10] && !bytes[i + 11]) r.protective = true;
    }
    if ((err = q.read(1))) return err;
    if (memcmp(bytes, "EFI PART", 8)) return "no-gpt";
    const unsigned size = data[3];
    if (size < 92 || size > r.sector || wordPair(data + 6) != 1 ||
        wordPair(data + 8) != r.blocks - 1) return "header";
    const uint32_t expected = data[4];
    data[4] = 0; // Modify the private DMA copy only.
    if (~crc32Update(UINT32_MAX, bytes, size) != expected) return "header-crc";
    r.headerOk = true;
    const uint64_t first = wordPair(data + 10), last = wordPair(data + 12), table = wordPair(data + 18);
    const uint32_t count = data[20], stride = data[21], arrayCrc = data[22];
    if (stride != 128 || !count || count > 1024) return "entry-format";
    unsigned rootSlot = 0;
    unsigned remaining = count * stride;
    const unsigned sectors = (remaining + r.sector - 1) / r.sector;
    if (first > last || last >= r.blocks - 1 || table < 2 || table >= first ||
        sectors > first - table || sectors > r.blocks - 2 - last) return "layout";
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < sectors; ++i) {
        if ((err = q.read(table + i))) return err;
        const unsigned used = remaining < r.sector ? remaining : r.sector;
        crc = crc32Update(crc, bytes, used);
        for (unsigned j = 0; j < used / 4; j += stride / 4) {
            if (!(wordPair(data + j) | wordPair(data + j + 2))) continue;
            const uint64_t lo = wordPair(data + j + 8), hi = wordPair(data + j + 10);
            if (lo < first || hi > last || lo > hi) return "entry-range";
            if (r.isolated && unixnuType(data + j)) {
                if (rootSlot) return "root-duplicate";
                rootSlot = r.partitions + 1;
            }
            if (r.partitions < kMaxParts)
                r.parts[r.partitions] = {lo, hi - lo + 1,
                    (i * r.sector + j * 4) / stride + 1, nullptr};
            if (r.partitions < kMaxParts) {
                r.typeId[r.partitions] = data[j];
                r.attributes[r.partitions] = wordPair(data + j + 12);
            }
            // Microsoft Basic Data only. Exclude required, hidden and no-automount entries.
            if (r.partitions < kMaxParts && wordPair(data + j) == 0x4433b9e5ebd0a0a2ULL &&
                wordPair(data + j + 2) == 0xc79926b7b668c087ULL &&
                !(wordPair(data + j + 12) & 0xc000000000000001ULL))
                r.dataMask |= 1U << r.partitions;
            ++r.partitions;
        }
        remaining -= used;
    }
    r.arrayOk = ~crc == arrayCrc;
    if (r.isolated) {
        if (auto failure = selectRoot(r, rootSlot)) return failure;
    }
    if (r.arrayOk && r.protective && r.serve) return r.serve(r, pages);
    return r.arrayOk ? "gpt-ok" : "array-crc";
}
} // namespace GaokunNvme
