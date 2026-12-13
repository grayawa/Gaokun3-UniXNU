// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunNvme.h"
#include "../../../UniXNU/drivers/RamBlock/PersistOverlay.h"

namespace GaokunNvme {
// The raw APFS tail already contains every page. Present it through the
// RamBlock store ABI with a fixed in-memory header and an all-present bitmap.
// No overlay metadata is stored in the OS windows or the partition slack.
inline uint64_t storeFirst(const Report &r) { return persist::pageBlock(dataPages(r), 0); }
constexpr uint8_t kLargeSeedDigest[32] = {
    0xec,0xe1,0x09,0x58,0x5a,0x86,0xe7,0x39,0xd6,0x18,0xa4,0x89,0xe7,0x39,0x7a,0x69,
    0xc5,0xcc,0x73,0x08,0xe3,0x93,0x94,0xd0,0x1f,0x8c,0xc2,0x29,0xcd,0xeb,0xd7,0xa1
};
constexpr uint8_t kSeedDigest[32] = {
    0xe3,0x36,0xbf,0x87,0xb5,0x93,0xf3,0x41,0xd9,0x93,0x51,0x87,0x3f,0x12,0xc0,0x69,
    0x09,0x2c,0xfe,0x60,0x2d,0x32,0x4e,0xbc,0xf6,0x56,0x4d,0xd6,0x88,0x63,0x20,0x3f
};

inline const uint8_t *seedDigest(const Report &r) { return r.largeData ? kLargeSeedDigest : kSeedDigest; }

inline bool validDataHeader(const Report &r, const uint8_t *page) {
    static constexpr uint8_t uuid[16] = {
        0xbd,0x75,0x7e,0xfb,0x81,0xb6,0x44,0xdd,0xbd,0x0a,0x6b,0x62,0x3f,0x9d,0xea,0x74
    };
    return !memcmp(page + 32, "NXSB", 4) && persist::get32(page + 36) == 4096 &&
           persist::get64(page + 40) == dataPages(r) && !memcmp(page + 72, uuid, 16);
}

inline bool storeMetadata(const Report &r, uint64_t block, uint32_t count, void *out) {
    if (!out || count != 1 || block >= storeFirst(r)) return false;
    if (!block) persist::encodeHeader(static_cast<uint8_t *>(out), dataPages(r), seedDigest(r), 1);
    else memset(out, 0xff, 4096);
    return true;
}

inline bool storeLba(const Report &r, uint64_t block, uint32_t count, uint64_t &lba) {
    if (block < storeFirst(r) || block - storeFirst(r) >= dataPages(r)) return false;
    lba = r.dataFirst + (block - storeFirst(r)) * kPageSectors;
    return dataRange(r, lba, uint64_t(count) * kPageSectors);
}

enum class DataOp { Read, Write, Flush };

template <typename Bus>
const char *transferData(Queue<Bus> &q, DataOp op, uint64_t lba, uint32_t count, void *buffer) {
    if (op == DataOp::Flush) return q.flushData();
    if (!buffer || !dataRange(q.r, lba, uint64_t(count) * kPageSectors)) return "data-bounds";
    auto *cursor = static_cast<uint8_t *>(buffer);
    for (uint32_t i = 0; i < count; ++i, lba += kPageSectors, cursor += 4096) {
        if (op == DataOp::Read) {
            if (auto error = q.read(lba, kPageSectors)) return error;
            memcpy(cursor, q.pages + 2048, 4096);
        } else {
            if (auto error = q.writeData(lba, cursor)) return error;
        }
    }
    return nullptr;
}
} // namespace GaokunNvme
