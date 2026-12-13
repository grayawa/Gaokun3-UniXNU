// SPDX-License-Identifier: BSD-2-Clause-Patent
// Kernel IOKit service (AppleH10CamIn / AppleH10CamInUserClient) exposing ping-pong RAW10 DMA slots
// and camera start/stop/switch controls to /System/Library/MediaCapture/H10ISP.mediacapture inside mediaserverd.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include "GaokunCamAbi.h"

extern "C" IOBufferMemoryDescriptor *gaokun_camera_memory(uint32_t type); // retained; null when absent
extern "C" int gaokun_camera_request(uint32_t selector, uint64_t a0, uint64_t a1);

// [0]=published(1/neg), [1]=opens, [2]=closes, [3]=requests, [4]=refused, [5]=memoryMaps
extern "C" { volatile int32_t native_camera_service[8]; }

class AppleH10CamIn : public IOService {
  OSDeclareDefaultStructors(AppleH10CamIn)
public:
  bool startCamera() {
    // Stock mediaserverd runs sandboxed; grant explicit IOKit user-client access just like ShengAudio.
    setProperty("NativeSandboxGrantProcess", "mediaserverd");
    setProperty("IOUserClientClass", "AppleH10CamInUserClient");
    registerService();
    return true;
  }
};
OSDefineMetaClassAndStructors(AppleH10CamIn, IOService)

class AppleH10CamInUserClient : public IOUserClient {
  OSDeclareDefaultStructors(AppleH10CamInUserClient)
  task_t owner = nullptr;
public:
  bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) override {
    if (!IOUserClient::initWithTask(task, security, type, properties)) return false;
    owner = task;
    return true;
  }
  bool start(IOService *provider) override {
    if (!OSDynamicCast(AppleH10CamIn, provider) || !IOUserClient::start(provider)) return false;
    native_camera_service[1] = native_camera_service[1] + 1;
    return true;
  }
  IOReturn clientClose() override {
    (void)gaokun_camera_request(GaokunCamStop, 0ULL, 0ULL);
    native_camera_service[2] = native_camera_service[2] + 1;
    terminate();
    return kIOReturnSuccess;
  }
  IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
    IOBufferMemoryDescriptor *m = gaokun_camera_memory(type);
    if (!m) return kIOReturnBadArgument;
    *options = 0;
    *memory = m; // caller consumes reference returned by gaokun_camera_memory()
    native_camera_service[5] = native_camera_service[5] + 1;
    return kIOReturnSuccess;
  }
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                          IOExternalMethodDispatch *dispatch __unused,
                          OSObject *target __unused, void *reference __unused) override {
    if (!args || args->structureInputSize != 0U) return kIOReturnBadArgument;
    if (selector > GaokunCamSetExposure) return kIOReturnBadArgument;
    if (selector != GaokunCamSetExposure && args->scalarInputCount != 0U) return kIOReturnBadArgument;
    if (selector == GaokunCamSetExposure && args->scalarInputCount != 2U) return kIOReturnBadArgument;
    native_camera_service[3] = native_camera_service[3] + 1;
    const uint64_t a0 = (args->scalarInputCount >= 1U) ? args->scalarInput[0] : 0ULL;
    const uint64_t a1 = (args->scalarInputCount >= 2U) ? args->scalarInput[1] : 0ULL;
    if (gaokun_camera_request(selector, a0, a1) != 0) {
      native_camera_service[4] = native_camera_service[4] + 1;
      return kIOReturnNotReady;
    }
    return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(AppleH10CamInUserClient, IOUserClient)

extern "C" void gaokun_camera_publish_service(void) {
  AppleH10CamIn *cam = OSTypeAlloc(AppleH10CamIn);
  if (!cam || !cam->init() || !cam->attach(IOService::getPlatform())) {
    if (cam) cam->release();
    native_camera_service[0] = -1;
    return;
  }
  if (!cam->start(IOService::getPlatform()) || !cam->startCamera()) {
    native_camera_service[0] = -2;
    cam->detach(IOService::getPlatform());
    cam->release();
    return;
  }
  native_camera_service[0] = 1;
  cam->release();
}
