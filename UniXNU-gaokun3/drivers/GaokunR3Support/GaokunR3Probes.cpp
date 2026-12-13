// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunR3Probes.cpp: Clean board glue for AppleKeyStoreState (aks=1) and GopFramebuffer
// (NativeLegacyDisplay CPU scanout to 0xC6200000 1600x2560) on Huawei MateBook E Go (gaokun3).

#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/task.h>
#include <sys/proc.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>

extern "C" kmod_info_t g_kernel_kmod_info;

// Optional weak_import feature stubs for Linux static ld64 (features remain cleanly disabled)
extern "C" {
bool ml_static_mfree_prepare(vm_offset_t, vm_size_t) { return false; }
bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
bool native_gpu_trace_enabled(void) { return false; }
void native_gpu_trace_record(uint32_t, uint64_t, uint64_t, uint64_t) {}
uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }
volatile uint32_t native_ufs_dpu_state = 0;

}

// ---- AppleKeyStoreState (NativeKeyStoreEvents.cpp) ----
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);

extern "C" {
volatile uint32_t native_keyevents_stage = 0, native_keyevents_refused_opens = 0;
volatile int native_keyevents_status = -1;
volatile uint64_t native_keyevents_service = 0;
volatile uint32_t native_aks_opens = 0, native_aks_calls = 0;

void native_keyevents_open_refused(void) {
  native_keyevents_refused_opens = native_keyevents_refused_opens + 1;
}

bool native_aks_state_enabled(void) {
  static int cached = -1;
  if (cached < 0) {
    unsigned value = 0;
    cached = PE_parse_boot_argn("aks", &value, sizeof(value)) && value == 1;
  }
  return cached == 1;
}

uint32_t native_aks_lock_state(void) {
  static int cached = -1;
  if (cached < 0) {
    unsigned value = 0;
    if (!PE_parse_boot_argn("aks-sls", &value, sizeof(value)) || value > 7) value = 0;
    cached = (int)value;
  }
  return (uint32_t)cached;
}

size_t native_aks_device_id(uint8_t *out, size_t capacity) {
  IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
  OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
  size_t n = 0;
  if (id && id->getLength() >= 8 && id->getLength() <= capacity) {
    const uint8_t *bytes = static_cast<const uint8_t *>(id->getBytesNoCopy());
    bool nonzero = false;
    for (unsigned i = 0; i < id->getLength(); ++i) { out[i] = bytes[i]; nonzero |= bytes[i] != 0; }
    if (nonzero) n = id->getLength();
  }
  if (chosen) chosen->release();
  return n;
}

void native_aks_opened(void) {
  native_aks_opens = native_aks_opens + 1;
}

void native_aks_call(uint32_t, int32_t) {
  native_aks_calls = native_aks_calls + 1;
}

static void gaokun_keystore_probe(void) {
  unsigned enabled = 0;
  if (!PE_parse_boot_argn("offline-key-events", &enabled, sizeof(enabled)) || enabled != 1 || native_keyevents_stage) {
    return;
  }
  native_keyevents_stage = 1;
  const OSSymbol *name = OSSymbol::withCString("AppleKeyStore");
  bool absent = name && !OSMetaClass::getMetaClassWithName(name);
  OSSafeReleaseNULL(name);
  if (!absent) return;
  IOService *provider = IOService::getResourceService();
  if (!provider) return;
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) return;
  native_keyevents_static_init();
  native_keyevents_status = OSMetaClass::postModLoad(handle);
  if (native_keyevents_status) return;
  native_keyevents_stage = 2;
  IOService *service = native_keyevents_allocate();
  bool initialized = service && service->init();
  bool attached = initialized && service->attach(provider);
  bool started = attached && service->start(provider);
  if (!started) {
    if (attached) service->detach(provider);
    OSSafeReleaseNULL(service);
    native_keyevents_status = kIOReturnError;
    return;
  }
  native_keyevents_service = (uintptr_t)service;
  native_keyevents_status = kIOReturnSuccess;
  native_keyevents_stage = 3;
  printf("GaokunR3: AppleKeyStore state service published (aks=%d sls=%u)\n",
         native_aks_state_enabled() ? 1 : 0, native_aks_lock_state());
}
} // extern "C"

// ---- GopFramebuffer (NativeLegacyDisplay.cpp) ----
extern "C" void native_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);

static IOService *pendingLegacyDisplay = nullptr;
static IOService *activeLegacyDisplay = nullptr;
static IOService *activeGOPNub = nullptr;
static IORegistryEntry *unitScaleChosen = nullptr;
static bool unitScaleAdded = false, unitRotationAdded = false;

static void finishUnitScalePolicy(bool keep) {
  if (unitScaleChosen && !keep) {
    if (unitScaleAdded) unitScaleChosen->removeProperty("display-scale");
    if (unitRotationAdded) unitScaleChosen->removeProperty("display-rotation");
  }
  OSSafeReleaseNULL(unitScaleChosen);
  unitScaleAdded = false;
  unitRotationAdded = false;
}

static bool publishOrMatchWord(IORegistryEntry *entry, const char *key, uint32_t value, bool &added) {
  OSObject *previous = entry->getProperty(key);
  if (previous) {
    OSData *data = OSDynamicCast(OSData, previous);
    uint32_t word = 0;
    if (!data || data->getLength() != sizeof(word)) return false;
    memcpy(&word, data->getBytesNoCopy(), sizeof(word));
    return word == value;
  }
  OSData *data = OSData::withBytes(&value, sizeof(value));
  bool result = data && entry->setProperty(key, data);
  OSSafeReleaseNULL(data);
  added = result;
  return result;
}

extern "C" {
volatile uint32_t native_legacy_stage = 0;
volatile int native_legacy_meta_status = -1;
volatile uint32_t native_legacy_init_result = 0, native_legacy_start_result = 0, native_legacy_probe_match = 0;
volatile uint32_t native_legacy_parent_match = 0, native_legacy_object_size = 0, native_legacy_released = 0;
volatile uint64_t native_legacy_object = 0, native_legacy_nub = 0;
volatile int native_legacy_surface_status = -1;
volatile uint32_t native_legacy_surface_found = 0;
volatile uint64_t native_legacy_video_base = 0, native_legacy_video_bytes = 0;
volatile uint32_t native_legacy_dt_attached = 0;
volatile uint32_t native_legacy_frame_count = 0;
volatile uint32_t native_legacy_transfer_calls = 0;
volatile int native_legacy_transfer_status = -1;
volatile uint64_t native_legacy_transfer_bytes = 0;
volatile uint32_t native_legacy_retirement_calls = 0;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *);

static bool g_console_released = false;
static volatile uint32_t g_client_opens = 0;
static volatile uint32_t g_swap_validations = 0;
static volatile uint32_t g_surface_rejects = 0;

bool native_legacy_prepare_scanout(void) {
  if (!g_console_released) {
    g_console_released = true;
    printf("GaokunFB: first scanout -> handing framebuffer over to iPadOS GUI!\n");
    PE_initialize_console(nullptr, kPEDisableScreen);
  }
  return true;
}
void native_legacy_pm_observed(unsigned step, IOReturn status, unsigned long ordinal) {
  if (status != kIOReturnSuccess) {
    printf("GaokunFB: PM step=%u status=0x%x ordinal=%lu\n", step, status, ordinal);
  }
}
void native_legacy_swap_stage(unsigned) {}
void native_legacy_surface_rejected(uint64_t w, uint64_t h, uint32_t fmt, uint32_t planes, uint64_t stride, uint64_t alloc, uint64_t bytes) {
  uint32_t n = g_surface_rejects;
  g_surface_rejects = n + 1;
  if (n < 8) {
    printf("GaokunFB: surface rejected #%u %llux%llu fmt=%08x planes=%u stride=%llu alloc=%llu bytes=%llu\n",
           n, w, h, fmt, planes, stride, alloc, bytes);
  }
}
void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx, uint64_t miny, uint64_t maxx, uint64_t maxy) {
  uint32_t n = native_legacy_frame_count;
  native_legacy_frame_count = n + 1;
  if (n < 4) {
    printf("GaokunFB: frame %u kind %u: %llu lit pixels in (%llu,%llu)-(%llu,%llu)\n",
           n, kind, count, minx, miny, maxx, maxy);
  }
}
void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *, const void *) {
  uint32_t n = g_swap_validations;
  g_swap_validations = n + 1;
  if (n < 8 || (!accepted && n < 16)) {
    printf("GaokunFB: swap validate #%u accepted=%d reason=%u\n", n, accepted ? 1 : 0, reason);
  }
}
void native_legacy_copy_timing_observed(uint64_t, uint64_t) {}
void native_legacy_transfer_observed(IOReturn status, const void *, uint64_t bytes) {
  uint32_t n = native_legacy_transfer_calls;
  native_legacy_transfer_calls = n + 1;
  native_legacy_transfer_status = status;
  native_legacy_transfer_bytes = bytes;
  if (n < 4 || status != kIOReturnSuccess) {
    printf("GaokunFB: transfer #%u status=0x%x bytes=%llu\n", n, status, bytes);
  }
}
bool native_legacy_gpu_offer(void *, IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t, uint32_t) { return false; }
void native_legacy_gpu_fallback_observed(int) {}
void native_legacy_retirement_observed(IOService *) { native_legacy_retirement_calls = native_legacy_retirement_calls + 1; }
void native_legacy_registration_observed(IOService *) {
  printf("GaokunFB: NativeLegacyDisplay registerService() completed\n");
}
void native_legacy_client_enter(task_t, uint32_t type) {
  uint32_t n = g_client_opens;
  g_client_opens = n + 1;
  if (n < 8) {
    printf("GaokunFB: userClient open #%u type=%u\n", n, type);
  }
}
void native_legacy_client_observed(IOReturn status, IOUserClient *) {
  if (g_client_opens <= 8 || status != kIOReturnSuccess) {
    printf("GaokunFB: userClient result=0x%x\n", status);
  }
}
void native_legacy_vsync_observed(unsigned, unsigned) {}

bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping, uint32_t width, uint32_t height) {
  if ((uintptr_t)object != native_legacy_object) panic("NativeLegacyDisplay: wrong mapping owner");
  unsigned enabled = 0;
  PE_parse_boot_argn("offline-legacy-unit-scale", &enabled, sizeof(enabled));
  if (!enabled) return true;
  unsigned phase = 0;
  PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
  PE_Video video = {};
  if (enabled < 1 || enabled > 3 || phase != 4 || unitScaleChosen || PE_current_console(&video) ||
      video.v_width != width || video.v_height != height || video.v_rotate ||
      mapping->getPhysicalAddress() != video.v_baseAddr) {
    return false;
  }
  unitScaleChosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
  if (!unitScaleChosen || !publishOrMatchWord(unitScaleChosen, "display-scale", enabled, unitScaleAdded) ||
      !publishOrMatchWord(unitScaleChosen, "display-rotation", video.v_rotate, unitRotationAdded)) {
    finishUnitScalePolicy(false);
    return false;
  }
  return true;
}

__attribute__((noreturn, noinline)) void native_legacy_backend_guard(unsigned slot, void *, void *caller) {
  panic("NativeLegacyDisplay: guarded leaf=%u caller=%llx stage=%u frames=%u",
        slot, (uint64_t)(uintptr_t)caller, native_legacy_stage, native_legacy_frame_count);
}

void native_legacy_display_probe(void);
void native_legacy_display_probe(void) {
  if (native_legacy_stage) return;
  native_legacy_stage = 1;
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) return;
  native_legacy_display_static_init();
  native_legacy_meta_status = OSMetaClass::postModLoad(handle);
  if (native_legacy_meta_status) return;
  PE_Video video = {};
  native_legacy_stage = 2;
  if (PE_current_console(&video) || !video.v_baseAddr || !video.v_width || !video.v_height ||
      video.v_depth != 32 || video.v_rotate || video.v_width > 16384 || video.v_height > 16384 ||
      video.v_rowBytes < video.v_width * 4 || video.v_rowBytes > UINT64_MAX / video.v_height) {
    IOLog("GaokunFB: invalid PE_current_console video\n");
    return;
  }
  IOService *display = native_legacy_display_allocate();
  native_legacy_object = (uintptr_t)display;
  if (!display) return;
  native_legacy_object_size = display->getMetaClass()->getClassSize();
  native_legacy_parent_match = (display->metaCast("IOMobileFramebufferLegacy") &&
                                display->metaCast("IOMobileFramebuffer") &&
                                display->metaCast("IOService"));
  native_legacy_stage = 3;
  native_legacy_init_result = display->init();
  unsigned phase = 1;
  PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
  if (native_legacy_init_result && phase == 4) {
    pendingLegacyDisplay = display;
    return;
  }
  display->release();
  native_legacy_released = 1;
}

static void gaokun_start_subsystems(void) {
  extern void native_hid_input_probe(void);
  extern void gaokun_i2c_touch_probe(void);
  extern void gaokun_usb_probe(void);
  extern void gaokun_buttons_probe(void);
  extern void gaokun_epss_probe(void);
  extern void gaokun_ec_battery_probe(void);
  extern void gaokun_slpi_probe(void);
  extern void gaokun_adsp_probe(void);
  extern void gaokun_audio_probe(void);
  extern void gaokun_backlight_probe(void);
  extern void gaokun_als_probe(void);
  extern void gaokun_bt_probe(void);
  extern void gaokun_wifi_probe(void);
  extern void gaokun_camera_probe(void);
  extern void gaokun_nvme_probe(void);
  extern void gaokun_crash_hud_probe(void);
  extern void gaokun_power_probe(void);
  gaokun_power_probe();
  native_hid_input_probe();
  gaokun_i2c_touch_probe();
  gaokun_buttons_probe();
  gaokun_epss_probe();
  gaokun_ec_battery_probe();
  gaokun_usb_probe();
  gaokun_slpi_probe();
  gaokun_adsp_probe();
  gaokun_audio_probe();
  gaokun_backlight_probe();
  gaokun_als_probe();
  gaokun_bt_probe();
  gaokun_wifi_probe();
  gaokun_camera_probe();
  gaokun_nvme_probe();
  gaokun_crash_hud_probe();
}

void native_legacy_display_late_probe(void);
void native_legacy_display_late_probe(void) {
  gaokun_keystore_probe();
  IOService *display = pendingLegacyDisplay;
  if (!display) {
    gaokun_start_subsystems();
    return;
  }
  pendingLegacyDisplay = nullptr;

  native_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
  OSDictionary *matching = OSDictionary::withCapacity(1);
  {
    const OSObject *names[] = {OSString::withCString("IOCoreSurfaceRoot"), OSString::withCString("IOSurfaceRoot")};
    OSArray *list = names[0] && names[1] ? OSArray::withObjects(names, 2) : nullptr;
    if (!matching || !list || !matching->setObject(gIONameMatchKey, list)) OSSafeReleaseNULL(matching);
    OSSafeReleaseNULL(list);
    for (const OSObject *name : names) if (name) name->release();
  }
  IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
  native_legacy_surface_found = surface != nullptr;
  OSSafeReleaseNULL(surface);
  OSSafeReleaseNULL(matching);

  PE_Video video = {};
  if (!native_legacy_surface_status && native_legacy_surface_found && !PE_current_console(&video) &&
      video.v_baseAddr && video.v_width && video.v_height && video.v_depth == 32 && !video.v_rotate &&
      video.v_width <= 16384 && video.v_height <= 16384 &&
      video.v_rowBytes >= video.v_width * 4 && video.v_rowBytes <= UINT64_MAX / video.v_height) {
    native_legacy_video_base = video.v_baseAddr;
    native_legacy_video_bytes = video.v_rowBytes * video.v_height;
    native_legacy_stage = 4;
    IOService *nub = new IOService;
    native_legacy_nub = (uintptr_t)nub;
    bool nubAttached = false, nubStarted = false, attached = false, started = false, dtAttached = false;
    IORegistryEntry *displayTreeParent = nullptr;
    IOService *parent = IOService::getResourceService();
    IODeviceMemory *memory = IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
    OSArray *ranges = OSArray::withCapacity(1);
    if (nub && memory && ranges && parent && nub->init()) {
      ranges->setObject(memory);
      nub->setDeviceMemory(ranges);
      nub->setName("NativeGOPFramebuffer");
      nubAttached = nub->attach(parent);
      if (nubAttached) nubStarted = nub->start(parent);
      if (nubStarted) {
        displayTreeParent = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
        const char type[] = "display-subsystem";
        OSData *data = OSData::withBytes(type, sizeof(type));
        if (displayTreeParent && data && nub->setProperty("device_type", data)) {
          nub->setName("gop-display", gIODTPlane);
          dtAttached = nub->attachToParent(displayTreeParent, gIODTPlane);
        }
        OSSafeReleaseNULL(data);
        native_legacy_dt_attached = dtAttached;
        SInt32 score = 0;
        native_legacy_probe_match = dtAttached && display->probe(nub, &score) == display;
        if (native_legacy_probe_match) attached = display->attach(nub);
        if (attached) {
          native_legacy_stage = 5;
          started = display->start(nub);
          native_legacy_start_result = started;
        }
        if (started) {
          activeLegacyDisplay = display;
          activeGOPNub = nub;
          native_legacy_stage = 10;
          finishUnitScalePolicy(true);
          OSSafeReleaseNULL(displayTreeParent);
          printf("GaokunFB: NativeLegacyDisplay PUBLISHED! %lux%lu @ 0x%lx (v_display=%lu)\n",
                 video.v_width, video.v_height, video.v_baseAddr, video.v_display);
          gaokun_start_subsystems();
          return;
        }
      }
    }
    printf("GaokunFB: FAILED to publish display (stage=%u dt=%u probe=%u start=%u v_display=%lu)\n",
           native_legacy_stage, native_legacy_dt_attached, native_legacy_probe_match,
           native_legacy_start_result, video.v_display);
    finishUnitScalePolicy(false);
    if (started) display->stop(nub);
    if (attached) display->detach(nub);
    if (dtAttached) nub->detachFromParent(displayTreeParent, gIODTPlane);
    if (nubStarted) nub->stop(parent);
    if (nubAttached) nub->detach(parent);
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(memory);
    OSSafeReleaseNULL(nub);
    OSSafeReleaseNULL(displayTreeParent);
  } else {
    IOLog("GaokunFB: skipped display (surface_status=%d found=%u)\n",
          native_legacy_surface_status, native_legacy_surface_found);
  }
  display->release();
  native_legacy_released = 1;
  gaokun_start_subsystems();
}
} // extern "C"
