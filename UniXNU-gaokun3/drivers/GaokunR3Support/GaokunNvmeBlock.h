// SPDX-License-Identifier: BSD-2-Clause-Patent
// Public media remains read-only. Private Data requests share the same FIFO and DMA worker.
#pragma once
#include "GaokunNvmeData.h"
#include <IOKit/IOLocks.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <libkern/c++/OSString.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorage.h>

class GaokunNvmeBlock : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(GaokunNvmeBlock)
    struct Request {
        IOMemoryDescriptor *buffer;
        IOStorageCompletion completion;
        uint64_t block, count;
        Request *next;
        void *raw;
        GaokunNvme::DataOp op;
        bool finished, success;
    };
    IOLock *lock = nullptr;
    Request *head = nullptr, *tail = nullptr;
    uint64_t capacity = 0, base = 0;
    uint32_t sector = 0;
    bool online = false, removable = false;
    char model[41] = {};
    thread_t worker = THREAD_NULL;
    void enqueueNvmeRequest(Request *req) {
        if (tail) tail->next = req;
        else head = req;
        tail = req;
        IOLockWakeup(lock, &head, false);
    }
public:
    bool configure(const GaokunNvme::Report &r) {
        worker = current_thread();
        lock = IOLockAlloc();
        if (r.isolated && !r.volume) return false;
        capacity = r.blocks;
        if (r.volume) {
            const auto &part = r.parts[r.volume - 1];
            base = part.start;
            capacity = part.blocks;
            removable = !r.isolated;
            auto *props = OSDictionary::withCapacity(1);
            auto *loc = OSString::withCString(removable ? kIOPropertyExternalKey : kIOPropertyInternalKey);
            const bool ok = props && loc && props->setObject(kIOPropertyPhysicalInterconnectLocationKey, loc)
                && setProperty(kIOPropertyProtocolCharacteristicsKey, props);
            OSSafeReleaseNULL(loc);
            OSSafeReleaseNULL(props);
            if (!ok) return false;
        }
        sector = r.sector;
        if (r.isolated) strlcpy(model, "UniXNU NVMe", sizeof(model));
        else memcpy(model, r.model, sizeof(model));
        online = lock && capacity && sector;
        return online;
    }
    void free() override {
        if (lock) IOLockFree(lock);
        IOBlockStorageDevice::free();
    }
    IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnNotWritable; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
    char *getVendorString() override { return const_cast<char *>("Gaokun3"); }
    char *getProductString() override { return model; }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override { return const_cast<char *>("NVMe read-only"); }
    IOReturn reportBlockSize(UInt64 *v) override { *v = sector; return kIOReturnSuccess; }
    IOReturn reportMaxValidBlock(UInt64 *v) override { *v = capacity - 1; return kIOReturnSuccess; }
    IOReturn reportMediaState(bool *v, bool *changed) override {
        IOLockLock(lock);
        *v = online;
        IOLockUnlock(lock);
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }
    IOReturn reportEjectability(bool *v) override { *v = false; return kIOReturnSuccess; }
    IOReturn reportRemovability(bool *v) override { *v = removable; return kIOReturnSuccess; }
    IOReturn reportWriteProtection(bool *v) override { *v = true; return kIOReturnSuccess; }
    IOReturn doSynchronizeCache() override { return kIOReturnSuccess; }
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn getWriteCacheState(bool *v) override { *v = false; return kIOReturnSuccess; }
    IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                              IOStorageAttributes *, IOStorageCompletion *done) override {
        uint64_t lba;
        if (!buffer || !done || !done->action || !GaokunNvme::mapRead(base, capacity, block, count, lba) ||
            count > buffer->getLength() / sector) return kIOReturnBadArgument;
        if (buffer->getDirection() != kIODirectionIn) return kIOReturnNotWritable;
        auto *req = static_cast<Request *>(IOMalloc(sizeof(Request)));
        if (!req) return kIOReturnNoMemory;
        *req = {buffer, *done, lba, count, nullptr, nullptr, GaokunNvme::DataOp::Read, false, false};
        buffer->retain();
        IOLockLock(lock);
        if (!online) {
            IOLockUnlock(lock);
            buffer->release();
            IOFree(req, sizeof(Request));
            return kIOReturnNotReady;
        }
        enqueueNvmeRequest(req);
        IOLockUnlock(lock);
        return kIOReturnSuccess;
    }

    // RamBlock owns the staging buffer until this synchronous request completes.
    bool store(GaokunNvme::DataOp op, uint64_t lba, uint32_t pages, void *buffer) {
        if (current_thread() == worker) return false;
        Request req = {nullptr, {}, lba, pages, nullptr, buffer, op, false, false};
        IOLockLock(lock);
        if (!online) { IOLockUnlock(lock); return false; }
        enqueueNvmeRequest(&req);
        while (!req.finished) IOLockSleep(lock, &req, THREAD_UNINT);
        IOLockUnlock(lock);
        return req.success;
    }

    template <typename Bus>
    const char *serve(GaokunNvme::Queue<Bus> &q, uint32_t &requests, uint64_t &bytes) {
        const char *failure = nullptr;
        for (;;) {
            IOLockLock(lock);
            while (!head && online) IOLockSleep(lock, &head, THREAD_UNINT);
            Request *req = head;
            if (!req) {
                IOLockUnlock(lock);
                return failure;
            }
            head = req->next;
            if (!head) tail = nullptr;
            IOLockUnlock(lock);
            if (!req->buffer) {
                if (!failure)
                    failure = GaokunNvme::transferData(q, req->op, req->block, uint32_t(req->count), req->raw);
                IOLockLock(lock);
                if (failure) online = false;
                req->success = !failure;
                req->finished = true;
                IOLockWakeup(lock, req, false);
                IOLockUnlock(lock);
                continue;
            }
            __atomic_add_fetch(&requests, 1U, __ATOMIC_RELAXED);
            uint64_t offset = 0;
            while (!failure && req->count) {
                const bool batch = q.r.fast && req->count > 4096 / sector;
                const unsigned max = (batch ? 32768 : 4096) / sector;
                const unsigned n = req->count > max ? max : unsigned(req->count);
                failure = batch ? q.batchRead(req->block, n) : q.read(req->block, n);
                if (failure) break;
                const unsigned length = n * sector;
                if (req->buffer->writeBytes(offset, q.pages + (batch ? 5120 : 2048), length) != length) {
                    failure = "copy-error";
                    break;
                }
                offset += length;
                req->block += n;
                req->count -= n;
                __atomic_add_fetch(&bytes, length, __ATOMIC_RELAXED);
            }
            if (failure) {
                IOLockLock(lock);
                online = false;
                IOLockUnlock(lock);
            }
            const auto done = req->completion;
            req->buffer->release();
            IOFree(req, sizeof(Request));
            done.action(done.target, done.parameter, failure ? kIOReturnIOError : kIOReturnSuccess, offset);
        }
    }
};
