// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../drivers/GaokunR3Support/GaokunNvmeData.h"
#include "../../UniXNU/drivers/RamBlock/DirectDisk.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <map>
#include <vector>

using namespace GaokunNvme;
using Page = std::array<uint8_t, 4096>;
struct Bus {
    uint32_t pages[13 * 1024] = {};
    unsigned issued = 0, flushes = 0;
    bool error = false;
    std::map<uint64_t, Page> durable;
    void pause() {}
    void spin() {}
    void sync(uint32_t *, unsigned) {}
    void write(unsigned off, uint32_t tail) {
        if (off == 0x100c) return;
        assert(off == 0x1008 && tail == ((issued + 1) & 15));
        const unsigned slot = issued & 15;
        auto *cmd = pages + 3072 + slot * 16;
        auto *data = pages + 2048;
        const uint64_t lba = cmd[10] | (uint64_t(cmd[11]) << 32);
        assert(cmd[1] == 1);
        switch (cmd[0] & 0xffff) {
            case 0:
                assert(!lba && !cmd[6] && !cmd[7] && !cmd[12]);
                ++flushes;
                break;
            case 1:
                assert(cmd[12] == 0x40000007 && cmd[6] == 0x1000 && cmd[7] == 1);
                if (!error) memcpy(durable[lba].data(), data, 4096);
                break;
            case 2:
                assert(cmd[12] == 7);
                memcpy(data, durable[lba].data(), 4096);
                break;
            default: assert(false);
        }
        auto *cq = pages + 4096 + slot * 4;
        cq[2] = 1U << 16;
        cq[3] = (error ? 0x20000 : 0) | ((1U ^ ((issued >> 4) & 1U)) << 16) | uint16_t(issued + 1);
        ++issued;
    }
};

struct Store {
    Queue<Bus> q;
    bool read(uint64_t block, uint32_t count, void *dst) {
        if (block < storeFirst(q.r)) return storeMetadata(q.r, block, count, dst);
        uint64_t lba;
        return storeLba(q.r, block, count, lba) && !transferData(q, DataOp::Read, lba, count, dst);
    }
    bool write(uint64_t block, uint32_t count, const void *src) {
        uint64_t lba;
        return storeLba(q.r, block, count, lba) &&
               !transferData(q, DataOp::Write, lba, count, const_cast<void *>(src));
    }
    bool sync() { return !q.flushData(); }
};
struct Buffer {
    Page bytes{};
    uint64_t copy(uint64_t off, const void *ptr, uint64_t n) {
        memcpy(bytes.data() + off, ptr, n);
        return n;
    }
    uint64_t read(uint64_t off, void *ptr, uint64_t n) {
        memcpy(ptr, bytes.data() + off, n);
        return n;
    }
};
struct Seed {
    uint64_t bytes = 1ULL << 30;
    const uint8_t *find(uint64_t) const { assert(false); return nullptr; }
};

void checkData(bool large, const char *image) {
    uint64_t pages = 0;
    assert(!seedCountNonzero(nullptr, 0, &pages));
    Report r{};
    r.sector = 512;
    r.blocks = 2000409264;
    r.nsid = 1;
    r.volume = r.partitions = 1;
    r.dma[2] = 0x100001000ULL;
    r.parts[0] = {1427263488, 67108864, 16, nullptr};
    r.isolated = r.headerOk = r.arrayOk = r.protective = true;
    r.largeData = large;
    r.dataFirst = r.parts[0].start + dataOffset(r);
    const auto capacity = dataPages(r) * kPageSectors;
    assert(storeFirst(r) == (large ? 177 : 9));
    Bus bus;
    Store store{{bus, r, bus.pages}};
    Page page{};
    if (image) {
        auto *f = fopen(image, "rb");
        assert(f && fseek(f, large ? 0 : kDataOffset * 512, SEEK_SET) == 0);
        assert(fread(page.data(), 1, 4096, f) == 4096);
        fclose(f);
        assert(validDataHeader(r, page.data()));
        for (int i : {32, 36, 40, 72}) {
            page[i] ^= 1;
            assert(!validDataHeader(r, page.data()));
            page[i] ^= 1;
        }
    }
    assert(!store.write(storeFirst(r), 1, page.data()) && !store.sync());
    r.persistent = true;
    r.largeData = !large;
    assert(!dataWindow(r));
    r.largeData = large;
    ++r.dataFirst;
    assert(!dataWindow(r));
    --r.dataFirst;
    const auto end = storeFirst(r) + dataPages(r);
    assert(!store.write(0, 1, page.data()) && !store.write(8, 1, page.data()));
    assert(!store.write(end - 1, 2, page.data()) && !store.write(end, 1, page.data()));
    assert(!store.write(UINT64_MAX, 1, page.data()) && !store.write(storeFirst(r), 0, page.data()));
    assert(store.q.writeData(r.dataFirst - 8, page.data()));
    assert(store.q.writeData(r.dataFirst + 1, page.data()));
    assert(store.q.writeData(r.dataFirst + capacity, page.data()));
    assert(store.q.submit(true, 0, 1, r.dma[2], uint32_t(r.dataFirst), 0, 7));
    assert(!bus.issued);
    static uint8_t bits[176 * 4096] = {};
    persist::Overlay ov{};
    assert(ov.open(store, dataPages(r), seedDigest(r), false, bits) == persist::Open::Resumed);
    assert(ov.present == dataPages(r) && !bus.issued);
    Buffer buf;
    buf.bytes.fill(0x5a);
    bool err = false;
    Seed seed{capacity * 512};
    const auto offset = seed.bytes - 4608;
    assert(directDiskIO(seed, ov, store, page.data(), 1, true, offset, 4096, buf, &err) == 4096 && !err);
    assert(ov.flush(store) && bus.flushes == 1);
    assert(bus.durable.size() == 2);
    assert(bus.durable.at(r.dataFirst + capacity - 8)[3584] == 0);
    assert(bus.durable.at(r.dataFirst + capacity - 16)[3583] == 0);
    // Reopen with no in-memory overlay or staging data.
    memset(bits, 0, sizeof(bits));
    persist::Overlay resumed{};
    assert(resumed.open(store, dataPages(r), seedDigest(r), false, bits) == persist::Open::Resumed);
    buf.bytes.fill(0);
    page.fill(0);
    assert(directDiskIO(seed, resumed, store, page.data(), 1, false, offset, 4096, buf, &err) == 4096 && !err);
    for (auto x : buf.bytes) assert(x == 0x5a);
    for (unsigned i = 0; i < 40; ++i) assert(store.write(end - 1, 1, page.data()));
    bus.error = true;
    assert(!store.write(end - 1, 1, page.data()));
    Bus failed;
    failed.error = true;
    r.reads = 0;
    Store flush{{failed, r, failed.pages}};
    assert(!flush.sync());
}

// APFS probes the packed seed before the persistent store is attached.
// Its container geometry must match both the disk and DBRDISK1.
static bool checkLargeSeed(const char *path) {
    auto *f = fopen(path, "rb");
    if (!f) return false;
    assert(fseek(f, 0, SEEK_END) == 0);
    const long size = ftell(f);
    assert(size >= 32 && size <= (256 << 20));
    rewind(f);
    std::vector<uint8_t> b(size);
    assert(fread(b.data(), 1, b.size(), f) == b.size());
    fclose(f);
    uint64_t logical = 0;
    if (!ramPackedLayout(b.data(), b.size(), &logical) || logical != kLargePages * 4096) return false;
    const auto count = ramU64(b.data() + 24);
    if (!count || ramU64(b.data() + 32) || ramU64(b.data() + 40) < 4096) return false;
    Report r{};
    r.largeData = true;
    return validDataHeader(r, b.data() + 32 + count * 16);
}

int main(int argc, char **argv) {
    if (argc > 3 && !checkLargeSeed(argv[3])) {
        fprintf(stderr, "Invalid 22 GiB packed Data seed or APFS geometry\n");
        return 1;
    }
    checkData(false, argc > 1 ? argv[1] : nullptr);
    checkData(true, argc > 2 ? argv[2] : nullptr);
}
