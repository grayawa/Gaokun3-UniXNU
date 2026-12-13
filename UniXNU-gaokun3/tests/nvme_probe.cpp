// SPDX-License-Identifier: BSD-2-Clause-Patent
// c++ -std=c++17 tests/nvme_probe.cpp -o /tmp/nvme-probe && /tmp/nvme-probe
#include "../drivers/GaokunR3Support/GaokunNvmeDiagnostics.h"
#include "../drivers/GaokunRamRoot/GaokunRootTrial.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>

using namespace GaokunNvme;
struct FakeBus {
    const char *runIdentify(Report &) { return "profile-ok"; }
    uint32_t current = 0, size = 0;
    bool denyMap = false, denyEnable = false;
    unsigned writes = 0;
    std::map<uint32_t, uint32_t> reg = {
        {0x19d004, kOn}, {kDbi + 8, 0x06040000}, {kDbi + 4, 2},
        {kDbi + 0x18, 0x10100}, {kDbi + 0x20, 0x3df03c30},
        {kDbi + 0x80, 0x00430000}, {kDbi + 0x72c, 16},
        {kDbi + 0x1000, 4}, {kDbi + 0x1004, kOn}, {kDbi + 0x1008, kCfg},
        {kDbi + 0x1010, kCfg + 0xfffff}, {kDbi + 0x1014, 1U << 24},
        {kDbi + 0x1204, kOn}, {kDbi + 0x1208, kMem + 0x100000},
        {kDbi + 0x1210, kEnd - 1}, {kDbi + 0x1214, kMem},
        {kCfg, 0x12345678}, {kCfg + 4, 2}, {kCfg + 8, 0x01080201}, {kCfg + 16, kMem | 4},
        {kMem + 0x100000, 255}, {kMem + 0x100008, 0x10400},
        {kMem + 0x100014, 1}, {kMem + 0x10001c, 1},
    };
    bool map(uint32_t base, uint32_t bytes) {
        current = base;
        size = bytes;
        return !denyMap || base < kMem;
    }
    void write(uint32_t off, uint32_t value) {
        assert(current == kDbi && off >= 0x1000 && off <= 0x1020);
        ++writes;
        if (!(denyEnable && off == 0x1004 && value == kOn)) reg[current + off] = value;
    }
    bool enabled(bool want) {
        return bool(read(0x1004) & kOn) == want;
    }
    uint32_t read(uint32_t off) {
        assert(!(off & 3) && off < size);
        return reg[current + off];
    }
};

struct TestAdmin {
    uint32_t pages[4096] = {};
    uint32_t regs[1026] = {};
    unsigned scenario = 0;
    uint32_t read(unsigned off) { return regs[off / 4]; }
    void sync(uint32_t *, unsigned) {}
    void spin() {}
    void pause() {}
    void write(unsigned off, uint32_t value) {
        regs[off / 4] = value;
        if (off == 0x14) {
            regs[7] = value & 1;
            if ((value & 0x4000) && scenario != 4) regs[7] |= 8;
        }
        if (off != 0x1000) return;
        assert(value && value <= 3);
        const unsigned n = value - 1;
        auto *cmd = pages + n * 16;
        assert(cmd[0] == ((value << 16) | 6));
        assert(cmd[1] == (n == 2 ? 7U : 0U));
        if (!scenario) {
            assert(regs[10] == 0x90000000U && regs[11] == 1);
            assert(regs[12] == 0x21000000U && regs[13] == 2);
            assert(cmd[6] == 0x4000U && cmd[7] == 3);
        } else {
            assert(cmd[6] == 0x90002000U && !cmd[7]);
        }
        assert(cmd[10] == (n == 0 ? 1U : n == 1 ? 2U : 0U));
        if (scenario == 1) return;
        pages[1024 + 4 * n + 3] = 0x10000U | (scenario == 2 ? 55U : value) |
                                   (scenario == 3 ? 0x20000U : 0U);
        auto *data = pages + 2048;
        if (n == 0) {
            data[0] = 0x1234;
            memcpy(data + 6, "Test SSD", 8);
            data[129] = 1;
        } else if (n == 1) data[0] = scenario == 5 ? 0 : 7;
        else {
            data[0] = 1234;
            data[1] = 1;
            data[32] = (scenario == 6 ? 64U : 9U) << 16;
        }
    }
};

struct TestDisk {
    uint32_t pages[5120] = {};
    uint32_t table[4096] = {};
    unsigned scenario, reads = 0, admin = 0;
    Report r = {};
    explicit TestDisk(unsigned test, unsigned sector) : scenario(test) {
        r.sector = sector;
        r.nsid = 7;
        r.blocks = 100000;
        r.dma[2] = 0x110001000ULL;
        r.dma[3] = 0x230002000ULL;
        r.dma[4] = 0x340003000ULL;
        table[0] = table[127 * 32] = 1;
        table[8] = 2048;
        table[10] = 4095;
        table[127 * 32 + 8] = 4096;
        table[127 * 32 + 10] = 8191;
    }
    void sync(uint32_t *, unsigned) {}
    void spin() {}
    void pause() {}
    void write(unsigned off, uint32_t value) {
        if (off == 0x1004 || off == 0x100c) return;
        if (off == 0x1000) {
            assert(value == 4 + admin && value <= 6);
            auto *cmd = pages + 16 * (value - 1);
            const uint32_t ops[] = {9, 5, 1};
            assert(cmd[0] == ((value << 16) | ops[admin]));
            assert(cmd[10] == (admin ? 0xf0001U : 7U));
            assert(cmd[11] == (admin == 2 ? 0x10001U : admin));
            assert(wordPair(cmd + 6) == (admin ? r.dma[5 - admin] : 0));
            pages[1024 + 4 * (value - 1) + 3] = 0x10000 | value | (scenario == 4 ? 0x20000 : 0);
            ++admin;
            return;
        }
        assert(off == 0x1008 && admin == 3 && value == ((reads + 1) & 15));
        const unsigned slot = reads & 15;
        auto *cmd = pages + 3072 + 16 * slot;
        assert(cmd[0] == (((reads + 1) << 16) | 2U));
        assert(cmd[1] == 7 && wordPair(cmd + 6) == r.dma[2]);
        assert(wordPair(cmd + 10) == reads && cmd[12] == 0);
        if (scenario == 5) return;
        auto *data = pages + 2048;
        auto *bytes = reinterpret_cast<uint8_t *>(data);
        if (reads == 0) {
            bytes[510] = 0x55;
            bytes[511] = 0xaa;
            bytes[450] = 0xee;
            bytes[454] = 1;
        } else if (reads == 1) {
            memcpy(data, "EFI PART", 8);
            data[2] = 0x10000;
            data[3] = 92;
            data[6] = 1;
            data[8] = uint32_t(r.blocks - 1);
            data[10] = 34;
            data[12] = uint32_t(r.blocks - 34);
            data[18] = scenario == 3 ? 33 : 2;
            data[20] = 128;
            data[21] = 128;
            data[22] = ~crc32Update(UINT32_MAX, reinterpret_cast<uint8_t *>(table), sizeof(table));
            data[4] = ~crc32Update(UINT32_MAX, bytes, 92);
            if (scenario == 1) ++data[4];
        } else {
            assert((reads - 1) * r.sector <= sizeof(table));
            memcpy(data, table + (reads - 2) * r.sector / 4, r.sector);
            if (scenario == 2 && reads == 2) ++data[4];
        }
        auto *cq = pages + 4096 + slot * 4;
        cq[2] = 1U << 16;
        cq[3] = ((1U ^ ((reads >> 4) & 1U)) << 16) | (reads + 1);
        if (scenario == 6) cq[3] |= 0x20000;
        ++reads;
    }
};

struct TestReader {
    uint32_t pages[5120] = {};
    unsigned index = 0;
    void sync(uint32_t *, unsigned) {}
    void spin() {}
    void pause() {}
    void write(unsigned off, uint32_t value) {
        if (off == 0x100c) return;
        assert(off == 0x1008 && value == ((index + 1) & 15));
        const unsigned slot = index & 15;
        const uint32_t *cmd = pages + 3072 + slot * 16;
        assert((cmd[0] & 0xffffU) == 2 && cmd[1] == 1);
        assert(wordPair(cmd + 10) == 0x100001000ULL);
        assert(cmd[12] == 7);
        auto *cq = pages + 4096 + slot * 4;
        cq[2] = 0x10000;
        cq[3] = ((1U ^ ((index >> 4) & 1U)) << 16) | ((index + 1) & 0xffff);
        ++index;
    }
};

struct SampleBus {
    uint32_t pages[5120] = {};
    unsigned issued = 0;
    void sync(uint32_t *, unsigned) {}
    void spin() {}
    void pause() {}
    void write(unsigned off, uint32_t value) {
        if (off == 0x100c) return;
        assert(off == 0x1008 && value == ((issued + 1) & 15));
        const unsigned slot = issued & 15;
        const auto *cmd = pages + 3072 + 16 * slot;
        assert((cmd[0] & 0xffff) == 2);
        if (issued < 2) {
            assert(wordPair(cmd + 10) == (issued ? 4096 : 2048) && cmd[12] == 0);
            auto *data = reinterpret_cast<uint8_t *>(pages + 2048);
            memcpy(data + 3, issued ? "-FVE-FS-" : "NTFS    ", 8);
            data[510] = 0x55;
            data[511] = 0xaa;
        } else {
            assert(wordPair(cmd + 10) == 4096 + 16384 + (issued - 2) * 8 && cmd[12] == 7);
        }
        auto *cq = pages + 4096 + 4 * slot;
        cq[2] = 0x10000;
        cq[3] = ((1U ^ ((issued >> 4) & 1U)) << 16) | uint16_t(issued + 1);
        ++issued;
    }
};

struct BatchBus {
    uint32_t pages[13 * 1024] = {};
    unsigned fault, spins = 0, sleeps = 0, ack = 0;
    void sync(uint32_t *, unsigned) {}
    void spin() { ++spins; }
    void pause() { ++sleeps; }
    void write(unsigned off, uint32_t tail) {
        assert(tail == 2);
        if (off == 0x100c) { ++ack; return; }
        assert(off == 0x1008);
        for (unsigned j = 0; j < 4; ++j) {
            const unsigned slot = (14 + j) & 15U;
            const auto *cmd = pages + 3072 + slot * 16;
            assert((cmd[0] & 65535) == 2 && (cmd[0] >> 16) == uint16_t(65535 + j));
            assert(wordPair(cmd + 10) == 10 + j * 16 && cmd[12] == (j == 3 ? 0U : 15U));
            assert(wordPair(cmd + 6) == 0x123450000ULL + j * 16384);
            assert(wordPair(cmd + 8) == (j == 3 ? 0 : wordPair(cmd + 6) + 8192));
            auto *cq = pages + 4096 + slot * 4;
            cq[2] = 1U << 16;
            cq[3] = (j < 2 ? 0U : 65536U) | uint16_t(65538 - j);
            if (fault == 1 && !j) cq[3] ^= 65536;
            if (fault == 2 && j == 1) cq[3] = 2;
            if (fault == 3 && j == 2) cq[3] |= 1U << 17;
        }
    }
};

struct VolumeBus {
    uint32_t pages[13 * 1024] = {};
    unsigned issued = 0;
    bool corrupt = false;
    void spin() {}
    void pause() {}
    void sync(uint32_t *, unsigned) {}
    void write(unsigned off, unsigned tail) {
        if (off == 0x100c) return;
        assert(off == 0x1008);
        const unsigned depth = (tail - issued) & 15;
        assert(depth == 1 || depth == 4);
        for (unsigned j = 0; j < depth; ++j, ++issued) {
            const unsigned slot = issued & 15;
            auto *cmd = pages + 3072 + 16 * slot;
            auto *out = pages + (depth == 1 ? 2048 : 5120 + j * 2048);
            if (!issued) {
                auto *b = reinterpret_cast<uint8_t *>(out);
                b[510] = 0x55;
                b[511] = 0xaa;
                b[12] = 2;
                b[13] = 8;
                b[16] = 2;
                b[14] = 32;
                out[9] = 1024;
                out[11] = 2;
                out[8] = 1000000;
                memcpy(b + 82, "FAT32   ", 8);
            } else if (cmd[10] == 2048 + 2080) {
                assert(cmd[12] == 0); // Empty FAT32 root.
            } else {
                for (unsigned i = 0; i <= cmd[12]; ++i) out[i * 128] = cmd[10] + i;
                if (depth == 4 && corrupt) ++out[1024];
            }
            auto *cq = pages + 4096 + slot * 4;
            cq[2] = 1U << 16;
            cq[3] = ((1U ^ ((issued >> 4) & 1U)) << 16) | uint16_t(issued + 1);
        }
    }
};

struct FatReader {
    Report r = {};
    uint32_t pages[3072] = {};
    unsigned scenario, reads = 0, fileReads = 0;
    explicit FatReader(unsigned n) : scenario(n) {
        r.sector = 512;
        auto *b = reinterpret_cast<uint8_t *>(pages + 2048);
        b[12] = 2;
        b[13] = 1;
        b[14] = 32;
        b[16] = 1;
        pages[2048 + 8] = n == 1 ? 100001 : 100000;
        pages[2048 + 9] = 800;
        pages[2048 + 11] = 2;
    }
    const char *read(uint64_t lba) {
        ++reads;
        assert(lba >= 100 && lba < 100100 && reads <= 6);
        auto *b = reinterpret_cast<uint8_t *>(pages + 2048);
        memset(b, 0, 512);
        if (lba == 932) {
            if (scenario == 2 || scenario == 3) {
                memset(b, 0xe5, 512);
            } else {
                b[0] = 'A';
                b[11] = 15; // Long name.
                b[32] = 'B';
                b[43] = 8; // Volume label.
                b[64] = 'C';
                b[75] = 16;
                b[90] = 3;
            }
        } else if (lba == 132) {
            b[8] = scenario == 2 ? 2 : 3;
        } else if (lba == 933) {
            b[0] = '.';
            b[11] = 16;
            b[32] = 'X';
            b[58] = 4;
            b[60] = 21;
        } else {
            assert(lba == 934);
            if (scenario == 4) return "read-error";
            ++fileReads;
            b[0] = scenario == 5 ? fileReads : 42;
        }
        return nullptr;
    }
};

// Optional sgdisk backup replay. The backup stores both headers before the table.
struct BackupDisk {
    uint32_t pages[5120] = {};
    uint8_t image[35 * 512] = {};
    unsigned issued = 0;
    void spin() {}
    void pause() {}
    void sync(uint32_t *, unsigned) {}
    void write(unsigned off, uint32_t tail) {
        if (off == 0x100c) return;
        assert(off == 0x1008 && tail == ((issued + 1) & 15));
        const unsigned slot = issued & 15;
        const auto *cmd = pages + 3072 + slot * 16;
        const auto lba = wordPair(cmd + 10);
        assert((cmd[0] & 65535) == 2 && !cmd[12] && lba < 34);
        memcpy(pages + 2048, image + (lba + (lba >= 2)) * 512, 512);
        auto *cq = pages + 4096 + slot * 4;
        cq[2] = 1U << 16;
        cq[3] = ((1U ^ ((issued >> 4) & 1U)) << 16) | (issued + 1);
        ++issued;
    }
};

int main(int argc, char **argv) {
    if (argc == 2) {
        BackupDisk disk;
        auto *file = fopen(argv[1], "rb");
        assert(file && fread(disk.image, 1, sizeof(disk.image), file) == sizeof(disk.image));
        fclose(file);
        Report r{};
        r.isolated = true;
        r.sector = 512;
        r.blocks = 1024209543168ULL / 512;
        assert(!strcmp(probeGpt(disk, r, disk.pages), "gpt-ok"));
        assert(r.volume == 16 && r.parts[15].start == 1427263488 && r.parts[15].blocks == 67108864);
    }
    {
        uint64_t lba = 0;
        assert(mapRead(1427263488, 67108864, 0, 8, lba) && lba == 1427263488);
        assert(mapRead(1427263488, 67108864, 67108863, 1, lba) && lba == 1494372351);
        assert(!mapRead(1427263488, 67108864, 67108863, 2, lba));
        assert(!mapRead(1427263488, 67108864, 67108864, 1, lba));
        assert(!mapRead(1427263488, 67108864, 1, UINT64_MAX, lba));
        assert(!mapRead(UINT64_MAX, 2, 1, 1, lba));
        assert(!mapRead(10, 40, 0, 0, lba));
    }
    for (unsigned scenario = 0; scenario < 7; ++scenario) {
        TestDisk disk(scenario == 6 ? 2 : 0, 512);
        auto &r = disk.r;
        r.blocks = 100000000;
        r.isolated = true;
        const uint32_t type[] = {0xb720d5db, 0x41493c6a, 0x8c2a8d8b, 0x9c00d9ff};
        auto *entry = disk.table + (scenario == 4 ? 14 : 15) * 32;
        memcpy(entry, type, sizeof(type));
        entry[8] = 8192;
        entry[10] = entry[8] + 67108864 - 1;
        if (scenario == 1) entry[3] ^= 1;
        if (scenario == 2) --entry[10];
        if (scenario == 3) ++disk.table[127 * 32 + 10];
        if (scenario == 5) memcpy(disk.table, type, sizeof(type));
        r.serve = [](Report &, uint32_t *) { return "published"; };
        assert(!createIoQueues(disk, r, disk.pages));
        const auto result = probeGpt(disk, r, disk.pages);
        const char *expected[] = {"published", "root-gpt", "root-layout", "root-overlap",
                                  "root-layout", "root-duplicate", "root-gpt"};
        assert(!strcmp(result, expected[scenario]));
        assert(r.volume == (scenario == 0 ? 2U : 0U));
    }
    {
        GaokunRootTrial t;
        assert(!t.finished(4999) && t.finished(5000) && !strcmp(t.label(), "no-media"));
        t.note(GaokunRootTrial::Partition);
        t.note(GaokunRootTrial::Open);
        t.note(GaokunRootTrial::Sector);
        assert(!t.finished(100) && !strcmp(t.label(), "open"));
        t.record(1048576, 0, 4096, false);
        assert(t.finished(100) && !strcmp(t.label(), "read-ok") && t.base == 1048576);
        GaokunRootTrial bad;
        bad.record(1, 0, 512, true);
        assert(bad.finished(10) && !bad.pinned && !strcmp(bad.label(), "short-read"));
        GaokunRootTrial error;
        error.record(1, 1, 4096, true);
        assert(error.finished(10) && !error.pinned && !strcmp(error.label(), "read-error"));
        GaokunRootTrial valid;
        valid.record(1, 0, 4096, true);
        assert(valid.finished(10) && valid.pinned && !strcmp(valid.label(), "image-ok"));
    }
    for (unsigned sector : {512U, 4096U}) {
        TestDisk disk(0, sector);
        disk.r.serve = [](Report &, uint32_t *) { return "whole"; };
        assert(!strcmp(startIo(disk, disk.r, disk.pages), "whole"));
        assert(disk.admin == 3 && disk.reads == 0 && !disk.r.volume);
    }
    for (unsigned n = 0; n < 6; ++n) {
        FatReader reader(n);
        FatSample out{};
        const auto err = sampleFat(reader, {100, 100000, 1, "FAT32"}, out);
        if (n == 1) assert(!err && !reader.reads && !strcmp(out.state, "bad-BPB"));
        else if (n == 2) assert(!err && !strcmp(out.state, "bad-chain"));
        else if (n == 4 || n == 5) assert(err && !strcmp(err, n == 4 ? "read-error" : "file-mismatch"));
        else {
            assert(!err && !strcmp(out.state, "read-ok") && out.bytes == 21 && reader.fileReads == 2);
            assert(out.child == (n == 0) && out.files == (n == 3) && out.dirs == (n == 0));
        }
    }
    for (unsigned scenario = 0; scenario < 5; ++scenario) {
        TestDisk disk(0, 512);
        const uint32_t basic[] = {0xebd0a0a2, 0x4433b9e5, 0xb668c087, 0xc79926b7};
        memcpy(disk.table, basic, sizeof(basic));
        disk.table[13] = scenario == 1 ? 0x80000000U : scenario == 4 ? 0x40000000U : 0;
        assert(!createIoQueues(disk, disk.r, disk.pages));
        assert(!strcmp(probeGpt(disk, disk.r, disk.pages), "gpt-ok"));
        auto &r = disk.r;
        assert(r.dataMask == (scenario == 1 || scenario == 4 ? 0U : 1U));
        r.inspect = scenario >= 3;
        assert(r.typeId[0] == basic[0] && r.attributes[0] == uint64_t(disk.table[13]) << 32);
        r.fast = true;
        r.reads = 0;
        r.blocks = 2000000;
        r.partitions = 1;
        r.parts[0].blocks = 1200000;
        VolumeBus bus{};
        bus.corrupt = scenario == 2;
        Queue<VolumeBus> q{bus, r, bus.pages};
        Benchmark bench{};
        uint64_t t = 0;
        auto err = sampleDisk(q, bench, [&]() { return ++t; });
        assert(r.volume == r.dataMask);
        if (bus.corrupt) assert(err && !strcmp(err, "batch-mismatch"));
        else assert(!err && bench.batchBytes == (r.inspect ? 268435456 : 8388608) && bench.batchBytes == bench.bytes);
        if (r.inspect) assert(!strcmp(r.fat[0].state, "no-sample"));
    }
    for (unsigned fault = 0; fault < 4; ++fault) {
        Report r = {};
        r.fast = true;
        r.sector = 512;
        r.blocks = 100;
        r.reads = 65534;
        for (unsigned j = 0; j < 8; ++j) r.dma[5 + j] = 0x123450000ULL + j * 8192;
        BatchBus bus{};
        bus.fault = fault;
        Queue<BatchBus> q{bus, r, bus.pages};
        assert(q.batchRead(10, 0) && q.batchRead(10, 65) && q.batchRead(52, 49));
        const auto err = q.batchRead(10, 49);
        if (!fault) assert(!err && bus.ack == 1 && r.reads == 65538);
        else {
            assert(!bus.ack && r.reads == 65534);
            assert(err && !strcmp(err, fault == 1 ? "read-timeout" : fault == 2 ? "bad-cqe" : "read-error"));
            if (fault == 1) assert(bus.spins == 32 && bus.sleeps);
        }
    }
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        Report r = {};
        r.blocks = 40000;
        r.sector = 512;
        r.arrayOk = r.headerOk = r.protective = true;
        r.partitions = 2;
        r.parts[0] = {2048, 2048, 1, nullptr};
        r.parts[1] = {4096, 32768, 7, nullptr};
        if (scenario == 1) r.parts[1].blocks--;
        if (scenario == 2) r.headerOk = false;
        SampleBus reader;
        Queue<SampleBus> q{reader, r, reader.pages};
        Benchmark bench = {};
        uint64_t t = 0;
        auto err = sampleDisk(q, bench, [&]() { return t += scenario == 3 ? 10000000000ULL : 1000000ULL; });
        if (scenario == 2) { assert(err && reader.issued == 0); continue; }
        assert(!err && !strcmp(r.parts[0].signature, "NTFS") && !strcmp(r.parts[1].signature, "BitLocker"));
        assert(bench.bytes == (scenario == 1 ? 0 : scenario == 3 ? 32 * 4096 : 8388608));
        assert(bench.bytes / 4096 + 2 == reader.issued);
        assert(!bench.bytes || bench.partition == 7);
    }
    {
        TestReader reader;
        Report r = {};
        r.nsid = 1;
        r.sector = 512;
        r.blocks = 0x100001008ULL;
        Queue<TestReader> q{reader, r, reader.pages};
        assert(q.read(r.blocks, 1) && q.read(r.blocks - 1, 2));
        assert(q.read(0, 0) && q.read(0, 9));
        assert(q.submit(true, 0, 1, 0, 0, 0));
        assert(!reader.index);
        for (unsigned i = 0; i < 65540; ++i) assert(!q.read(r.blocks - 8, 8));
        assert(r.cid == 4 && r.reads == reader.index);
    }
    assert(~crc32Update(UINT32_MAX, reinterpret_cast<const uint8_t *>("123456789"), 9) == 0xcbf43926U);
    const char *gpt[] = {"gpt-ok", "header-crc", "array-crc", "layout", "queue-error", "read-timeout", "read-error"};
    for (unsigned sector : {512U, 4096U}) {
        for (unsigned i = 0; i < 7; ++i) {
            TestDisk disk(i, sector);
            auto result = createIoQueues(disk, disk.r, disk.pages);
            if (!result) result = probeGpt(disk, disk.r, disk.pages);
            assert(!strcmp(result, gpt[i]));
            if (!i) {
                assert(disk.r.headerOk && disk.r.arrayOk && disk.r.protective);
                assert(disk.r.reads == 2 + 16384 / sector && disk.r.partitions == 2);
                assert(disk.r.parts[1].index == 128 && disk.r.parts[1].start == 4096);
            }
            if (i == 1 || i == 3) assert(disk.reads == 2);
            if (i == 4) assert(!disk.reads);
        }
    }
    for (uint64_t pa : {0ULL, 0x90001000ULL, 0x90000001ULL, 0x1000000000ULL, 0xfd510000ULL, 0xfd511000ULL}) {
        Report r = {};
        TestAdmin t;
        r.asq = 0xfd510000;
        r.acq = 0xfd511000;
        r.dma[0] = 0x90000000;
        r.dma[1] = 0x90001000;
        r.dma[2] = pa;
        t.regs[5] = r.cc = 0x460001;
        t.regs[7] = r.csts = 1;
        assert(!strcmp(identify(t, r, t.pages), "dma-addr"));
        assert(t.regs[5] == r.cc && t.regs[7] == 1 && !t.regs[1024]);
    }
    const char *results[] = {"identified", "timeout", "bad-cqe", "command", "fw-shutdown", "no-ns", "bad-ns"};
    for (unsigned i = 0; i < 7; ++i) {
        Report r = {};
        TestAdmin t;
        t.scenario = i;
        t.regs[5] = r.cc = 0x460001;
        t.regs[7] = r.csts = 1;
        r.id = 0x1234;
        r.dma[0] = i ? 0x90000000ULL : 0x190000000ULL;
        r.dma[1] = i ? 0x90001000ULL : 0x221000000ULL;
        r.dma[2] = i ? 0x90002000ULL : 0x300004000ULL;
        assert(!strcmp(identify(t, r, t.pages), results[i]));
        if (i != 4) assert(t.regs[5] == 0 && t.regs[7] == 0);
        if (!i) {
            assert(!strcmp(r.model, "Test SSD") && r.nsid == 7 && r.sector == 512);
            assert(r.blocks == 0x1000004d2ULL);
        }
    }
    constexpr uint32_t bar = kMem + 0x100000;
    {
        FakeBus bus;
        Report r = {};
        bus.reg[bar + 0x14] = 0x460001;
        bus.reg[bar + 0x24] = 0x000f000f;
        bus.reg[bar + 0x28] = 0x1000;
        bus.reg[bar + 0x2c] = 2;
        bus.reg[bar + 0x30] = 0x2000;
        bus.reg[bar + 0x34] = 2;
        assert(std::strcmp(probe(bus, r), "ready") == 0);
        assert(r.asq == 0x200001000ULL && r.acq == 0x200002000ULL);
        assert(std::strcmp(r.admin, "configured") == 0);
        r.aqa = 0x000f007f;
        assert(std::strcmp(queueLayout(r), "overlap") == 0);
        r.acq++;
        assert(std::strcmp(queueLayout(r), "align") == 0);
        r.acq = 0;
        assert(std::strcmp(queueLayout(r), "invalid") == 0);
        r.acq = UINT64_MAX - 4095;
        r.aqa = 0x0fff000f;
        assert(std::strcmp(queueLayout(r), "overflow") == 0);
        r.cc |= 128;
        assert(std::strcmp(queueLayout(r), "page") == 0);
        bus.reg[0x01c223fc] = 0x01000300;
        bus.reg[0x01c22c00] = 1;
        readRouting(bus, r);
        assert(r.sidCfg == 1 && r.sidEntry == 0);
        bus.reg[0x01c22c00] = 0;
        readRouting(bus, r);
        assert(r.sidEntry == 0x01000300 && bus.writes == 0);
    }
    const auto check = [](uint32_t reg, uint32_t value, const char *expected, uint32_t last) {
        FakeBus bus;
        bus.reg[reg] = value;
        Report r = {};
        assert(std::strcmp(probe(bus, r), expected) == 0);
        assert(bus.current == last);
    };
    check(0x19d004, 0, "power", 0x19d000);
    check(0x19d024, kOn, "clocks", 0x19d000);
    check(kDbi + 0x72c, 0, "link", kDbi);
    check(kDbi + 0x1004, 0, "cfg-atu", kDbi);
    check(kDbi + 0x1014, 0, "cfg-atu", kDbi);
    check(kCfg, UINT32_MAX, "absent", kCfg);
    check(kCfg + 8, 0x02000000, "class", kCfg);
    check(kCfg + 20, 1, "bar-type", kCfg);
    check(kCfg + 4, 0, "decode", kCfg);
    check(kDbi + 0x1210, kEnd, "ready", bar);
    check(kDbi + 0x1208, kEnd, "mem-atu", kCfg);
    check(kDbi + 0x1204, 0, "mem-atu", kCfg);
    check(bar + 8, UINT32_MAX, "invalid", bar);
    check(bar + 0x1c, 3, "fatal", bar);
    check(bar + 0x1c, 9, "shutdown", bar);
    check(bar + 0x1c, 0, "transition", bar);
    check(bar + 0x1c, 1, "ready", bar);
    // Firmware uses regions 1 and 2, with no memory window matching BAR0.
    for (unsigned scenario = 0; scenario < 6; ++scenario) {
        FakeBus bus;
        for (unsigned off = 0; off <= 0x20; off += 4) {
            bus.reg[kDbi + 0x1400 + off] = bus.reg[kDbi + 0x1000 + off];
            bus.reg[kDbi + 0x1000 + off] = off + 1;
        }
        bus.reg[kDbi + 0x1200] = 2;
        bus.reg[kDbi + 0x1210] = kMem + 0x1fffff;
        constexpr uint32_t addr = 0x3de00000;
        bus.reg[kCfg + 16] = addr | 4;
        bus.reg[addr] = 255;
        bus.reg[addr + 8] = 0x10400;
        bus.denyMap = scenario == 1;
        bus.denyEnable = scenario == 2;
        if (scenario == 3) bus.reg[kDbi + 0x1004] = kOn;
        if (scenario == 4) bus.reg[kDbi + 0x1210] = kEnd - 1;
        if (scenario == 5) {
            bus.reg[kDbi + 0x1200] = 0;
            bus.reg[kDbi + 0x1208] = bus.reg[kDbi + 0x1214] = kMem - 0x100000;
            bus.reg[kDbi + 0x1210] = kEnd - 1;
        }
        FakeBus dbi = bus;
        const auto before = dbi.reg;
        Report r = {};
        const char *expected[] = {"disabled", "mmio", "atu-enable", "atu-busy", "atu-overlap", "disabled"};
        assert(std::strcmp(probe(bus, r, &dbi), expected[scenario]) == 0);
        assert(!bus.writes && (dbi.writes != 0) == (scenario < 3));
        assert(r.temporary == (scenario < 2));
        for (const auto &entry : before) assert(dbi.reg.at(entry.first) == entry.second);
        if (!scenario) {
            bus.reg[addr] = 0x0f013fff;
            bus.reg[addr + 4] = 0x00100030;
            bus.reg[addr + 8] = 0x10300;
            bus.reg[addr + 0x14] = 0x460001;
            bus.reg[addr + 0x1c] = 1;
            bus.reg[addr + 0x24] = 0x10001;
            bus.reg[addr + 0x28] = 0xfd510000;
            bus.reg[addr + 0x30] = 0xfd511000;
            Report rejected = {};
            rejected.identify = true;
            assert(!strcmp(probe(bus, rejected, &dbi), "profile"));
            bus.reg[kCfg + 4] = 6;
            Report allowed = {};
            allowed.identify = true;
            assert(!strcmp(probe(bus, allowed, &dbi), "profile-ok"));
            Report passive = {};
            assert(!strcmp(probe(bus, passive, &dbi), "ready"));
        }
    }
}
