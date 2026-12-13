// SPDX-License-Identifier: BSD-2-Clause-Patent
// /System/Library/MediaCapture/H10ISP.mediacapture: Native FigCaptureDevice / FigCaptureStream
// userland plugin loaded by stock iPadOS 17.7.11 mediaserverd (CMCapture) when AppleH10CamIn is present.
#include <Block.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <CoreVideo/CVPixelBufferIOSurface.h>
#include <IOKit/IOKitLib.h>
#include <VideoToolbox/VTSession.h>
#include <dlfcn.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "GaokunCamAbi.h"

// ---- CMBase / FigCapture C ABI (verified against iPadOS 17.7.11 21H461 H9ISP.mediacapture) ----
typedef CFTypeRef CMBaseObjectRef;
typedef CFTypeRef FigCaptureDeviceRef;
typedef CFTypeRef FigCaptureStreamRef;

typedef struct CMBaseClass {
  uint64_t version; // 1
  size_t   derivedStorageSize;
  CFStringRef (*copyFormattingDescription)(CMBaseObjectRef obj, CFDictionaryRef options);
  void     (*invalidate)(CMBaseObjectRef obj);
  void     (*finalize)(CMBaseObjectRef obj);
  CFStringRef (*copyDebugDescription)(CMBaseObjectRef obj);
  OSStatus (*copyProperty)(CMBaseObjectRef obj, CFStringRef key, CFAllocatorRef allocator, void *valueOut);
  OSStatus (*setProperty)(CMBaseObjectRef obj, CFStringRef key, CFTypeRef value);
  void     *reserved[5];
} CMBaseClass;

typedef struct CMBaseVTable {
  const void        *superVTable; // NULL
  const CMBaseClass *baseClass;
  const void        *derivedClass;
} CMBaseVTable;

typedef struct FigCaptureDeviceClass {
  uint64_t version; // 2
  OSStatus (*createProcessingSession)(FigCaptureDeviceRef dev, CFAllocatorRef alloc, CFDictionaryRef opts, void **out);
  OSStatus (*requestControlOfStreams)(FigCaptureDeviceRef dev, CFArrayRef streams, CFDictionaryRef opts);
  OSStatus (*relinquishControlOfStreams)(FigCaptureDeviceRef dev, CFArrayRef streams, CFDictionaryRef opts);
  void     *reserved[2];
} FigCaptureDeviceClass;

typedef struct FigCaptureStreamClass {
  uint64_t version; // 2
  OSStatus (*start)(FigCaptureStreamRef stream);
  OSStatus (*stop)(FigCaptureStreamRef stream);
  OSStatus (*addAttachmentsToSampleBuffer)(FigCaptureStreamRef stream, CMSampleBufferRef sbuf, CFDictionaryRef options);
  void     *reserved[2];
} FigCaptureStreamClass;

typedef void (^PixelBufferHandlerBlock)(CVPixelBufferRef pb, CMTime pts);
typedef void (^EventHandlerBlock)(CFStringRef eventName, CFTypeRef payload, CMTime pts);

enum {
  kCMBaseErr_Param            = -12780,
  kCMBaseErr_PropertyNotFound = -12784,
  kCMBaseErr_Invalidated      = -12785,
  kCMBaseErr_AllocFailed      = -12786,
};

// Dynamic CoreMedia / CMCapture lookups (masked for arm64/arm64e safety)
typedef OSStatus  (*FnCMDerivedObjectCreate)(CFAllocatorRef, const void *, CFTypeID, void *);
typedef void *    (*FnCMBaseObjectGetDerivedStorage)(CMBaseObjectRef);
typedef CFTypeID  (*FnGetClassID)(void);

static FnCMDerivedObjectCreate         pCMDerivedObjectCreate = NULL;
static FnCMBaseObjectGetDerivedStorage pCMBaseObjectGetDerivedStorage = NULL;
static FnGetClassID                    pFigCaptureDeviceGetClassID = NULL;
static FnGetClassID                    pFigCaptureStreamGetClassID = NULL;
static pthread_once_t                  g_symOnce = PTHREAD_ONCE_INIT;

static uintptr_t lookupSym(const char *name) {
  return (uintptr_t)dlsym(RTLD_DEFAULT, name) & (((uintptr_t)1 << 47) - 1);
}

static void initPrivateSymbols(void) {
  pCMDerivedObjectCreate         = (FnCMDerivedObjectCreate)lookupSym("CMDerivedObjectCreate");
  pCMBaseObjectGetDerivedStorage = (FnCMBaseObjectGetDerivedStorage)lookupSym("CMBaseObjectGetDerivedStorage");
  pFigCaptureDeviceGetClassID    = (FnGetClassID)lookupSym("FigCaptureDeviceGetClassID");
  pFigCaptureStreamGetClassID    = (FnGetClassID)lookupSym("FigCaptureStreamGetClassID");
}

// ---- Kernel AppleH10CamIn Client State ----
static pthread_mutex_t   g_hwLock = PTHREAD_MUTEX_INITIALIZER;
static io_connect_t      g_conn = 0;
static GaokunCamControl *g_ctl = NULL;
static uint8_t          *g_slot[2] = {NULL, NULL};

typedef void (*EmitCameraSampleFn)(id, SEL, CMSampleBufferRef);
typedef void (*EmitDroppedSampleFn)(id, SEL, id);
typedef void (*RenderQueueSampleFn)(id, SEL, CMSampleBufferRef, id);
static EmitCameraSampleFn g_originalEmitSample;
static EmitDroppedSampleFn g_originalEmitDrop;
static RenderQueueSampleFn g_originalQueueRender;
static RenderQueueSampleFn g_originalPixelRender;
static pthread_once_t g_traceEmitOnce = PTHREAD_ONCE_INIT;
static ptrdiff_t g_queueRemoteOffset, g_queueLocalOffset, g_queueLastPtsOffset;
static ptrdiff_t g_transferSessionOffset, g_rotationSessionOffset;
static Ivar g_dropOutputNode, g_dropSampleReason, g_pixelOutput;
static Class g_droppedSampleClass, g_videoFormatClass;
static SEL g_outputFormat, g_formatWidth, g_formatHeight, g_formatPixelType;

typedef struct VideoTransferBackendKeys {
  CFStringRef software;
  CFStringRef gpu;
  CFStringRef hardware;
} VideoTransferBackendKeys;

static VideoTransferBackendKeys g_transferKeys, g_rotationKeys;

static Method lookupCameraTraceMethod(Class cls, SEL selector) {
  Method method = cls ? class_getInstanceMethod(cls, selector) : NULL;
  if (method && method != class_getInstanceMethod(class_getSuperclass(cls), selector)) return method;
  return NULL;
}

static bool cameraSampleMethodMatches(Method method, unsigned argCount) {
  char resultType[8] = {0}, sampleType[64] = {0};
  if (method_getNumberOfArguments(method) != argCount) return false;
  method_getReturnType(method, resultType, sizeof(resultType));
  method_getArgumentType(method, 2, sampleType, sizeof(sampleType));
  return strcmp(resultType, "v") == 0 && strcmp(sampleType, "^{opaqueCMSampleBuffer=}") == 0;
}

static ptrdiff_t lookupTraceIvarOffset(Class cls, const char *name, const char *encoding, size_t size) {
  Ivar ivar = class_getInstanceVariable(cls, name);
  if (!ivar || strcmp(ivar_getTypeEncoding(ivar), encoding) != 0) return -1;
  const ptrdiff_t offset = ivar_getOffset(ivar);
  const size_t instanceSize = class_getInstanceSize(cls);
  return offset >= 0 && instanceSize >= size && (size_t)offset <= instanceSize - size ? offset : -1;
}

static Ivar lookupTraceObjectIvar(Class cls, const char *name, const char *encoding) {
  if (!cls) return NULL;
  Ivar ivar = class_getInstanceVariable(cls, name);
  return ivar && strcmp(ivar_getTypeEncoding(ivar), encoding) == 0 ? ivar : NULL;
}

static void traceEmitDroppedSample(id output, SEL selector, id sample) {
  EmitDroppedSampleFn emit = __atomic_load_n(&g_originalEmitDrop, __ATOMIC_ACQUIRE);
  if (sample && object_getClass(sample) == g_droppedSampleClass &&
      __atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) != 0U) {
    GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
    CFStringRef reason = (CFStringRef)object_getIvar(sample, g_dropSampleReason);
    id node = object_getIvar(output, g_dropOutputNode);
    if (reason && CFGetTypeID(reason) == CFStringGetTypeID()) {
      char label[32] = {0}, className[32] = {0};
      CFStringGetCString(reason, label, sizeof(label), kCFStringEncodingASCII);
      if (node) strlcpy(className, object_getClassName(node), sizeof(className));
      for (size_t i = 0; i + 1 < sizeof(label); ++i) {
        __atomic_store_n(&diag->traceDropReason[i], label[i], __ATOMIC_RELAXED);
        __atomic_store_n(&diag->traceDropNode[i], className[i], __ATOMIC_RELAXED);
      }
      if (CFEqual(reason, CFSTR("PixelTransferFailure"))) {
        __atomic_add_fetch(&diag->tracePixelDropMessages, 1U, __ATOMIC_RELAXED);
      }
    }
    __atomic_add_fetch(&diag->traceDropMessages, 1U, __ATOMIC_RELAXED);
  }
  emit(output, selector, sample);
}

static int installCameraDropTrace(Class output) {
  SEL emit = sel_registerName("emitDroppedSample:");
  Method method = lookupCameraTraceMethod(output, emit);
  g_droppedSampleClass = objc_lookUpClass("BWDroppedSample");
  if (!method || !g_droppedSampleClass) return GaokunCamTraceUnavailable;
  g_dropOutputNode = lookupTraceObjectIvar(output, "_node", "@\"BWNode\"");
  g_dropSampleReason = lookupTraceObjectIvar(g_droppedSampleClass, "_reason", "@\"NSString\"");
  IMP original = method_getImplementation(method);
  if (!original || !g_dropOutputNode || !g_dropSampleReason ||
      strcmp(method_getTypeEncoding(method), "v24@0:8@16") != 0) return GaokunCamTraceSignatureMismatch;

  IMP tracer = imp_implementationWithBlock((id)^void(id nodeOutput, id droppedSample) {
    traceEmitDroppedSample(nodeOutput, emit, droppedSample);
  });
  if (!tracer) return GaokunCamTraceUnavailable;
  uintptr_t originalAddress = (uintptr_t)original & (((uintptr_t)1 << 47) - 1);
  __atomic_store_n(&g_originalEmitDrop, (EmitDroppedSampleFn)originalAddress, __ATOMIC_RELEASE);
  method_setImplementation(method, tracer);
  return GaokunCamTraceActive;
}

static Boolean isNv12Surface(CVPixelBufferRef pb);
static CVPixelBufferRef allocStreamPixelBuffer(CVPixelBufferPoolRef pool, uint32_t w, uint32_t h,
                                              uint32_t pixFmt, GaokunCamFrameDiagnostics *diag);

// Expand studio-range NV12 into a separate full-range surface. Keep UV neutral at 128.
static bool expandPlane(const uint8_t *src, size_t srcStride, uint8_t *dst, size_t dstStride,
                        size_t width, size_t rows, bool chroma, bool flipVertical) {
  if (!src || !dst || srcStride < width || dstStride < width) return false;
  const unsigned span = chroma ? 224U : 219U;
  for (size_t y = 0; y < rows; ++y) {
    uint8_t *row = dst + (flipVertical ? rows - 1U - y : y) * dstStride;
    for (size_t x = 0; x < width; ++x) {
      const unsigned v = src[x];
      row[x] = v <= 16U ? 0 : v >= 16U + span ? 255 : ((v - 16U) * 255U + span / 2U) / span;
    }
    src += srcStride;
  }
  return true;
}

static OSStatus copyFullRangeSample(CMSampleBufferRef sample, CVPixelBufferRef src,
                                    uint32_t w, uint32_t h, CMSampleBufferRef *result) {
  CMSampleTimingInfo timing;
  OSStatus rc = CMSampleBufferGetSampleTimingInfo(sample, 0, &timing);
  if (rc) return rc;
  // The CPU path bypasses the native orientation step. Reverse both HI846 planes
  // together, preserving horizontal order and the rear sensor's existing rotation.
  const bool flipVertical = __atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) == 1U;
  CVPixelBufferRef dst = allocStreamPixelBuffer(NULL, w, h, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, NULL);
  if (!dst) return kCVReturnAllocationFailed;
  rc = CVPixelBufferLockBaseAddress(src, kCVPixelBufferLock_ReadOnly);
  if (!rc) {
    rc = CVPixelBufferLockBaseAddress(dst, 0);
    if (!rc) {
      for (size_t p = 0; p < 2; ++p) {
        const size_t rows = p ? h / 2U : h;
        if (CVPixelBufferGetHeightOfPlane(src, p) < rows || CVPixelBufferGetHeightOfPlane(dst, p) < rows ||
            !expandPlane(CVPixelBufferGetBaseAddressOfPlane(src, p), CVPixelBufferGetBytesPerRowOfPlane(src, p),
                         CVPixelBufferGetBaseAddressOfPlane(dst, p), CVPixelBufferGetBytesPerRowOfPlane(dst, p),
                         w, rows, p != 0, flipVertical)) {
          rc = kCVReturnInvalidArgument;
          break;
        }
      }
      CVPixelBufferUnlockBaseAddress(dst, 0);
    }
    CVPixelBufferUnlockBaseAddress(src, kCVPixelBufferLock_ReadOnly);
  }
  CMVideoFormatDescriptionRef desc = NULL;
  if (!rc) {
    CVBufferPropagateAttachments(src, dst);
    rc = CMVideoFormatDescriptionCreateForImageBuffer(NULL, dst, &desc);
  }
  if (!rc) rc = CMSampleBufferCreateReadyWithImageBuffer(NULL, dst, desc, &timing, result);
  if (!rc) {
    CMPropagateAttachments(sample, *result);
    const CMTime pts = CMSampleBufferGetOutputPresentationTimeStamp(sample);
    if (CMTIME_IS_NUMERIC(pts)) CMSampleBufferSetOutputPresentationTimeStamp(*result, pts);
  }
  if (desc) CFRelease(desc);
  CFRelease(dst);
  return rc;
}

static bool emitFullRangeIfMatched(GaokunCamFrameDiagnostics *diag, id node, CMSampleBufferRef sample) {
  id output = object_getIvar(node, g_pixelOutput);
  id format = ((id (*)(id, SEL))objc_msgSend)(output, g_outputFormat);
  if (!format || object_getClass(format) != g_videoFormatClass) return false;

  uint32_t width = (uint32_t)((uint64_t (*)(id, SEL))objc_msgSend)(format, g_formatWidth);
  uint32_t height = (uint32_t)((uint64_t (*)(id, SEL))objc_msgSend)(format, g_formatHeight);
  uint32_t pixelType = ((uint32_t (*)(id, SEL))objc_msgSend)(format, g_formatPixelType);
  __atomic_store_n(&diag->traceTransferWidth, width, __ATOMIC_RELAXED);
  __atomic_store_n(&diag->traceTransferHeight, height, __ATOMIC_RELAXED);
  __atomic_store_n(&diag->traceTransferFormat, pixelType, __ATOMIC_RELAXED);
  if (pixelType != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ||
      CMSampleBufferGetNumSamples(sample) != 1 || !CMSampleBufferDataIsReady(sample)) return false;
  CVPixelBufferRef src = CMSampleBufferGetImageBuffer(sample);
  if (!src || !isNv12Surface(src) || CVPixelBufferGetPixelFormatType(src) != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
      CVPixelBufferGetWidth(src) != width || CVPixelBufferGetHeight(src) != height) return false;

  EmitCameraSampleFn emit = __atomic_load_n(&g_originalEmitSample, __ATOMIC_ACQUIRE);
  if (!emit) return false;
  CMSampleBufferRef converted = NULL;
  const OSStatus rc = copyFullRangeSample(sample, src, width, height, &converted);
  if (rc || !converted) {
    __atomic_store_n(&diag->cpuError, rc ? rc : kCVReturnError, __ATOMIC_RELAXED);
    if (converted) CFRelease(converted);
    return false;
  }
  emit(output, sel_registerName("emitSampleBuffer:"), converted);
  CFRelease(converted);
  __atomic_add_fetch(&diag->cpuEmitted, 1U, __ATOMIC_RELAXED);
  return true;
}

static VTSessionRef readPixelTransferSession(id node, ptrdiff_t offset) {
  VTSessionRef session = NULL;
  memcpy(&session, (const uint8_t *)node + offset, sizeof(session));
  return session;
}

static OSStatus setTransferBackendProperty(VTSessionRef session, CFStringRef key, CFBooleanRef value) {
  CFTypeRef current = NULL;
  const OSStatus readStatus = VTSessionCopyProperty(session, key, kCFAllocatorDefault, &current);
  const bool matches = readStatus == noErr && current && CFEqual(current, value);
  if (current) CFRelease(current);
  if (matches) return noErr;
  return VTSessionSetProperty(session, key, value);
}

static void configureSoftwareSession(VTSessionRef session, const VideoTransferBackendKeys *keys,
                                    uint32_t *configured, int32_t *lastError) {
  if (!session) return;
  const OSStatus software = setTransferBackendProperty(session, keys->software, kCFBooleanTrue);
  if (software != noErr) {
    __atomic_store_n(lastError, software, __ATOMIC_RELAXED);
    return;
  }

  const OSStatus gpu = setTransferBackendProperty(session, keys->gpu, kCFBooleanFalse);
  const OSStatus hardware = setTransferBackendProperty(session, keys->hardware, kCFBooleanFalse);
  if (gpu == noErr && hardware == noErr) {
    __atomic_add_fetch(configured, 1U, __ATOMIC_RELAXED);
  } else {
    __atomic_store_n(lastError, gpu != noErr ? gpu : hardware, __ATOMIC_RELAXED);
  }
}

static void tracePixelTransfer(id node, SEL selector, CMSampleBufferRef sample, id input) {
  RenderQueueSampleFn render = __atomic_load_n(&g_originalPixelRender, __ATOMIC_ACQUIRE);
  if (!sample || CMGetAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-software"), NULL) != kCFBooleanTrue ||
      __atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) == 0U) {
    render(node, selector, sample, input);
    return;
  }

  GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
  CMRemoveAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-software"));
  __atomic_add_fetch(&diag->traceSoftwareFrames, 1U, __ATOMIC_RELAXED);
  if (emitFullRangeIfMatched(diag, node, sample)) return;
  VTSessionRef transfer = readPixelTransferSession(node, g_transferSessionOffset);
  VTSessionRef rotation = readPixelTransferSession(node, g_rotationSessionOffset);
  configureSoftwareSession(transfer, &g_transferKeys, &diag->traceTransferConfigured, &diag->traceTransferError);
  configureSoftwareSession(rotation, &g_rotationKeys, &diag->traceRotationConfigured, &diag->traceRotationError);
  render(node, selector, sample, input);

  // CMCapture creates these sessions lazily and replaces them on some format changes.
  VTSessionRef currentTransfer = readPixelTransferSession(node, g_transferSessionOffset);
  VTSessionRef currentRotation = readPixelTransferSession(node, g_rotationSessionOffset);
  if (currentTransfer != transfer) {
    configureSoftwareSession(currentTransfer, &g_transferKeys,
                             &diag->traceTransferConfigured, &diag->traceTransferError);
  }
  if (currentRotation != rotation) {
    configureSoftwareSession(currentRotation, &g_rotationKeys,
                             &diag->traceRotationConfigured, &diag->traceRotationError);
  }
}

static bool methodHasEncoding(Class cls, SEL name, const char *encoding) {
  Method method = class_getInstanceMethod(cls, name);
  return method && strcmp(method_getTypeEncoding(method), encoding) == 0;
}

static CFStringRef findTransferProperty(const char *symbol) {
  const CFStringRef *key = (const CFStringRef *)dlsym(RTLD_DEFAULT, symbol);
  if (!key || !*key || CFGetTypeID(*key) != CFStringGetTypeID()) return NULL;
  return *key;
}

static int installCameraSoftwareTransfer(Class output) {
  Class pixelTransfer = objc_lookUpClass("BWPixelTransferNode");
  g_videoFormatClass = objc_lookUpClass("BWVideoFormat");
  SEL render = sel_registerName("renderSampleBuffer:forInput:");
  Method method = lookupCameraTraceMethod(pixelTransfer, render);
  if (!method || !g_videoFormatClass || !output) return GaokunCamTraceUnavailable;

  g_pixelOutput = lookupTraceObjectIvar(pixelTransfer, "_output", "@\"BWNodeOutput\"");
  g_transferSessionOffset = lookupTraceIvarOffset(pixelTransfer, "_transferSession",
                                                 "^{OpaqueVTPixelTransferSession=}", sizeof(VTSessionRef));
  g_rotationSessionOffset = lookupTraceIvarOffset(pixelTransfer, "_rotationSession",
                                                 "^{OpaqueVTPixelRotationSession=}", sizeof(VTSessionRef));
  g_outputFormat = sel_registerName("liveFormat");
  g_formatWidth = sel_registerName("width");
  g_formatHeight = sel_registerName("height");
  g_formatPixelType = sel_registerName("pixelFormat");
  IMP original = method_getImplementation(method);
  if (!original || !g_pixelOutput || g_transferSessionOffset < 0 || g_rotationSessionOffset < 0 ||
      strcmp(method_getTypeEncoding(method), "v32@0:8^{opaqueCMSampleBuffer=}16@24") != 0 ||
      !methodHasEncoding(output, g_outputFormat, "@16@0:8") ||
      !methodHasEncoding(g_videoFormatClass, g_formatWidth, "Q16@0:8") ||
      !methodHasEncoding(g_videoFormatClass, g_formatHeight, "Q16@0:8") ||
      !methodHasEncoding(g_videoFormatClass, g_formatPixelType, "I16@0:8")) return GaokunCamTraceSignatureMismatch;

  g_transferKeys = (VideoTransferBackendKeys){
    findTransferProperty("kVTPixelTransferPropertyKey_EnableSoftwareTransfer"),
    findTransferProperty("kVTPixelTransferPropertyKey_EnableGPUAcceleratedTransfer"),
    findTransferProperty("kVTPixelTransferPropertyKey_EnableHardwareAcceleratedTransfer"),
  };
  g_rotationKeys = (VideoTransferBackendKeys){
    findTransferProperty("kVTPixelRotationPropertyKey_EnableSoftwareTransfer"),
    findTransferProperty("kVTPixelRotationPropertyKey_EnableGPUAcceleratedTransfer"),
    findTransferProperty("kVTPixelRotationPropertyKey_EnableHardwareAcceleratedTransfer"),
  };
  if (!g_transferKeys.software || !g_transferKeys.gpu || !g_transferKeys.hardware ||
      !g_rotationKeys.software || !g_rotationKeys.gpu || !g_rotationKeys.hardware) return GaokunCamTraceUnavailable;

  IMP tracer = imp_implementationWithBlock((id)^void(id node, CMSampleBufferRef sample, id input) {
    tracePixelTransfer(node, render, sample, input);
  });
  if (!tracer) return GaokunCamTraceUnavailable;
  uintptr_t originalAddress = (uintptr_t)original & (((uintptr_t)1 << 47) - 1);
  __atomic_store_n(&g_originalPixelRender, (RenderQueueSampleFn)originalAddress, __ATOMIC_RELEASE);
  method_setImplementation(method, tracer);
  return GaokunCamTraceActive;
}

static bool traceSampleProperties(GaokunCamSampleDiagnostics *diag, CMSampleBufferRef sample,
                                  CMTime pts, CMTime outputPts) {
  const CFTypeRef reason = CMGetAttachment(sample, kCMSampleBufferAttachmentKey_DroppedFrameReason, NULL);
  if (reason) {
    uint32_t *count = &diag->dropOther;
    if (CFEqual(reason, kCMSampleBufferDroppedFrameReason_FrameWasLate)) {
      count = &diag->dropLate;
    } else if (CFEqual(reason, kCMSampleBufferDroppedFrameReason_OutOfBuffers)) {
      count = &diag->dropOutOfBuffers;
    } else if (CFEqual(reason, kCMSampleBufferDroppedFrameReason_Discontinuity)) {
      count = &diag->dropDiscontinuity;
    }
    __atomic_add_fetch(count, 1U, __ATOMIC_RELAXED);
  }
  if (CMGetAttachment(sample, CFSTR("SampleDataToBeDropped"), NULL) == kCFBooleanTrue) {
    __atomic_add_fetch(&diag->dataTaggedForDrop, 1U, __ATOMIC_RELAXED);
  }

  CVImageBufferRef image = CMSampleBufferGetImageBuffer(sample);
  uint32_t *firstFailure = NULL;
  if (!image) {
    firstFailure = &diag->missingImage;
  } else if (CFGetTypeID(image) != CVPixelBufferGetTypeID()) {
    firstFailure = &diag->wrongImageType;
  } else if (!CMSampleBufferDataIsReady(sample)) {
    firstFailure = &diag->dataNotReady;
  } else if (!CVPixelBufferGetIOSurface(image)) {
    firstFailure = &diag->missingSurface;
  } else if (!CMTIME_IS_NUMERIC(pts) && !CMTIME_IS_NUMERIC(outputPts)) {
    firstFailure = &diag->invalidTime;
  }
  if (!firstFailure) return false;
  __atomic_add_fetch(firstFailure, 1U, __ATOMIC_RELAXED);
  return true;
}

static void traceQueueRender(id node, SEL selector, CMSampleBufferRef sample, id input) {
  RenderQueueSampleFn render = __atomic_load_n(&g_originalQueueRender, __ATOMIC_ACQUIRE);
  if (!sample || __atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) == 0U) {
    render(node, selector, sample, input);
    return;
  }

  GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
  if (CMGetAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-software"), NULL)) {
    CMRemoveAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-software"));
  }
  __atomic_add_fetch(&diag->traceQueueCalls, 1U, __ATOMIC_RELAXED);
  const CMTime pts = CMSampleBufferGetPresentationTimeStamp(sample);
  const CMTime outputPts = CMSampleBufferGetOutputPresentationTimeStamp(sample);
  if (traceSampleProperties(&diag->traceQueueSamples, sample, pts, outputPts)) {
    __atomic_add_fetch(&diag->traceQueueUnusable, 1U, __ATOMIC_RELAXED);
  }

  const uint8_t *nodeBytes = (const uint8_t *)node;
  uintptr_t remote = 0, local = 0;
  memcpy(&remote, nodeBytes + g_queueRemoteOffset, sizeof(remote));
  memcpy(&local, nodeBytes + g_queueLocalOffset, sizeof(local));
  if (!remote && !local) {
    __atomic_add_fetch(&diag->traceQueueNoEndpoint, 1U, __ATOMIC_RELAXED);
    render(node, selector, sample, input);
    return;
  }

  uint32_t *attempts = remote ? &diag->traceQueueRemote : &diag->traceQueueLocal;
  uint32_t *advanced = remote ? &diag->traceQueueRemoteAdvanced : &diag->traceQueueLocalAdvanced;
  __atomic_add_fetch(attempts, 1U, __ATOMIC_RELAXED);
  // In 21H461, the sink records the presentation time after the queue send returns success.
  CMTime before, after;
  memcpy(&before, nodeBytes + g_queueLastPtsOffset, sizeof(before));
  render(node, selector, sample, input);
  memcpy(&after, nodeBytes + g_queueLastPtsOffset, sizeof(after));
  if (CMTIME_IS_NUMERIC(after) && (!CMTIME_IS_NUMERIC(before) || CMTimeCompare(before, after) != 0) &&
      ((CMTIME_IS_NUMERIC(pts) && CMTimeCompare(pts, after) == 0) ||
       (CMTIME_IS_NUMERIC(outputPts) && CMTimeCompare(outputPts, after) == 0))) {
    __atomic_add_fetch(advanced, 1U, __ATOMIC_RELAXED);
  }
}

static int installCameraQueueTrace(void) {
  Class sink = objc_lookUpClass("BWRemoteQueueSinkNode");
  SEL render = sel_registerName("renderSampleBuffer:forInput:");
  Method method = lookupCameraTraceMethod(sink, render);
  if (!method) return GaokunCamTraceUnavailable;

  char inputType[8] = {0};
  if (!cameraSampleMethodMatches(method, 4U)) return GaokunCamTraceSignatureMismatch;
  method_getArgumentType(method, 3, inputType, sizeof(inputType));
  IMP original = method_getImplementation(method);
  if (!original || strcmp(inputType, "@") != 0) return GaokunCamTraceSignatureMismatch;

  g_queueRemoteOffset = lookupTraceIvarOffset(sink, "_remoteQueueSender", "^{remoteQueueSenderOpaque=}", sizeof(uintptr_t));
  g_queueLocalOffset = lookupTraceIvarOffset(sink, "_localQueue", "^{localQueueOpaque=}", sizeof(uintptr_t));
  g_queueLastPtsOffset = lookupTraceIvarOffset(sink, "_lastPTS", "{?=\"value\"q\"timescale\"i\"flags\"I\"epoch\"q}", sizeof(CMTime));
  if (g_queueRemoteOffset < 0 || g_queueLocalOffset < 0 || g_queueLastPtsOffset < 0) {
    return GaokunCamTraceSignatureMismatch;
  }

  IMP tracer = imp_implementationWithBlock((id)^void(id node, CMSampleBufferRef sample, id input) {
    traceQueueRender(node, render, sample, input);
  });
  if (!tracer) return GaokunCamTraceUnavailable;
  uintptr_t originalAddress = (uintptr_t)original & (((uintptr_t)1 << 47) - 1);
  __atomic_store_n(&g_originalQueueRender, (RenderQueueSampleFn)originalAddress, __ATOMIC_RELEASE);
  method_setImplementation(method, tracer);
  return GaokunCamTraceActive;
}

static void traceEmitCameraSample(id output, SEL selector, CMSampleBufferRef sample) {
  GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
  if (__atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) != 0U) {
    __atomic_add_fetch(&diag->traceOutputCalls, 1U, __ATOMIC_RELAXED);
  }
  if (sample && CMGetAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-trace"), NULL) == kCFBooleanTrue) {
    CMRemoveAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-trace"));
    if (__atomic_load_n(&diag->traceSoftwareStatus, __ATOMIC_ACQUIRE) == GaokunCamTraceActive) {
      CMSetAttachment(sample, CFSTR("org.unixnu.gaokun3.camera-software"), kCFBooleanTrue,
                      kCMAttachmentMode_ShouldPropagate);
    }
    traceSampleProperties(&diag->traceSourceSamples, sample, CMSampleBufferGetPresentationTimeStamp(sample),
                          CMSampleBufferGetOutputPresentationTimeStamp(sample));
    __atomic_add_fetch(&diag->traceEmitted, 1U, __ATOMIC_RELAXED);
  }
  __atomic_load_n(&g_originalEmitSample, __ATOMIC_ACQUIRE)(output, selector, sample);
}

static void installCameraOutputTrace(void) {
  GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
  __atomic_store_n(&diag->traceQueueStatus, installCameraQueueTrace(), __ATOMIC_RELEASE);
  Class output = objc_lookUpClass("BWNodeOutput");
  __atomic_store_n(&diag->traceDropStatus, installCameraDropTrace(output), __ATOMIC_RELEASE);
  if (diag->traceSoftwareRequested) {
    __atomic_store_n(&diag->traceSoftwareStatus, installCameraSoftwareTransfer(output), __ATOMIC_RELEASE);
  }
  SEL emit = sel_registerName("emitSampleBuffer:");
  Method method = lookupCameraTraceMethod(output, emit);
  if (!method) {
    __atomic_store_n(&diag->traceStatus, GaokunCamTraceUnavailable, __ATOMIC_RELAXED);
    return;
  }

  IMP original = method_getImplementation(method);
  if (!original || !cameraSampleMethodMatches(method, 3U)) {
    __atomic_store_n(&diag->traceStatus, GaokunCamTraceSignatureMismatch, __ATOMIC_RELAXED);
    return;
  }

  IMP tracer = imp_implementationWithBlock((id)^void(id instance, CMSampleBufferRef sample) {
    traceEmitCameraSample(instance, emit, sample);
  });
  if (!tracer) {
    __atomic_store_n(&diag->traceStatus, GaokunCamTraceUnavailable, __ATOMIC_RELAXED);
    return;
  }

  // This arm64 plug-in also runs in an arm64e mediaserverd. Call the original entry with its selector.
  uintptr_t originalAddress = (uintptr_t)original & (((uintptr_t)1 << 47) - 1);
  __atomic_store_n(&g_originalEmitSample, (EmitCameraSampleFn)originalAddress, __ATOMIC_RELEASE);
  method_setImplementation(method, tracer);
  __atomic_store_n(&diag->traceStatus, GaokunCamTraceActive, __ATOMIC_RELEASE);
}

static int mapMemType(uint32_t type, void **outPtr) {
  mach_vm_address_t addr = 0;
  mach_vm_size_t sz = 0;
  kern_return_t kr = IOConnectMapMemory64(g_conn, type, mach_task_self(), &addr, &sz, kIOMapAnywhere);
  if (kr != kIOReturnSuccess || addr == 0) return -1;
  *outPtr = (void *)(uintptr_t)addr;
  return 0;
}

static int ensureHwConnected(void) {
  pthread_mutex_lock(&g_hwLock);
  if (g_ctl) {
    pthread_mutex_unlock(&g_hwLock);
    return 0;
  }
  io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(GAOKUN_CAM_SERVICE_CLASS));
  if (!svc) {
    pthread_mutex_unlock(&g_hwLock);
    return -1;
  }
  kern_return_t kr = IOServiceOpen(svc, mach_task_self(), 0, &g_conn);
  IOObjectRelease(svc);
  if (kr != KERN_SUCCESS || !g_conn) {
    g_conn = 0;
    pthread_mutex_unlock(&g_hwLock);
    return -2;
  }
  void *ctlPtr = NULL, *s0 = NULL, *s1 = NULL;
  if (mapMemType(GaokunCamMemoryControl, &ctlPtr) != 0 ||
      mapMemType(GaokunCamMemoryFrame0, &s0) != 0 ||
      mapMemType(GaokunCamMemoryFrame1, &s1) != 0) {
    IOServiceClose(g_conn);
    g_conn = 0;
    pthread_mutex_unlock(&g_hwLock);
    return -3;
  }
  GaokunCamControl *c = (GaokunCamControl *)ctlPtr;
  if (c->magic != GAOKUN_CAM_MAGIC || c->version != GAOKUN_CAM_VERSION) {
    IOServiceClose(g_conn);
    g_conn = 0;
    pthread_mutex_unlock(&g_hwLock);
    return -4;
  }
  g_ctl = c;
  g_slot[0] = (uint8_t *)s0;
  g_slot[1] = (uint8_t *)s1;
  pthread_mutex_unlock(&g_hwLock);
  return 0;
}

static void recordErr(int32_t err) {
  if (!g_ctl) return;
  __atomic_add_fetch(&g_ctl->ulErrCount, 1U, __ATOMIC_RELAXED);
  __atomic_store_n(&g_ctl->ulLastErr, err, __ATOMIC_RELAXED);
}

static void recordStr32(char dst[32], CFStringRef str) {
  if (!dst || !str) return;
  char buf[32];
  memset(buf, 0, sizeof(buf));
  CFIndex used = 0;
  CFIndex len = CFStringGetLength(str);
  if (len > 0) {
    CFStringGetBytes(str, CFRangeMake(0, len), kCFStringEncodingUTF8, '?', false,
                     (UInt8 *)buf, (CFIndex)(sizeof(buf) - 1), &used);
    buf[(used >= 0 && used < (CFIndex)sizeof(buf)) ? used : (CFIndex)(sizeof(buf) - 1)] = '\0';
  }
  memcpy(dst, buf, sizeof(buf));
}

static Boolean cfValueToBool(CFTypeRef v) {
  if (!v || v == kCFNull) return false;
  if (CFGetTypeID(v) == CFBooleanGetTypeID()) {
    return CFBooleanGetValue((CFBooleanRef)v);
  }
  if (CFGetTypeID(v) == CFNumberGetTypeID()) {
    int32_t n = 0;
    return CFNumberGetValue((CFNumberRef)v, kCFNumberSInt32Type, &n) && (n != 0);
  }
  return false;
}

static void *replaceHandlerBlock(void *oldBlk, CFTypeRef val) {
  if (!val) return oldBlk;
  if (oldBlk) Block_release(oldBlk);
  if (val == kCFNull) return NULL;
  return _Block_copy(val);
}

// ---- sRGB Gamma 2.2 LUT ----
static const uint8_t kGamma22Lut[256] = {
    0,  21,  28,  34,  39,  43,  46,  50,  53,  56,  59,  61,  64,  66,  68,  70,
   72,  74,  76,  78,  80,  82,  84,  85,  87,  89,  90,  92,  93,  95,  96,  98,
   99, 101, 102, 103, 105, 106, 107, 109, 110, 111, 112, 114, 115, 116, 117, 118,
  119, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135,
  136, 137, 138, 139, 140, 141, 142, 143, 144, 144, 145, 146, 147, 148, 149, 150,
  151, 151, 152, 153, 154, 155, 156, 156, 157, 158, 159, 160, 160, 161, 162, 163,
  164, 164, 165, 166, 167, 167, 168, 169, 170, 170, 171, 172, 173, 173, 174, 175,
  175, 176, 177, 178, 178, 179, 180, 180, 181, 182, 182, 183, 184, 184, 185, 186,
  186, 187, 188, 188, 189, 190, 190, 191, 192, 192, 193, 194, 194, 195, 195, 196,
  197, 197, 198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206,
  206, 207, 207, 208, 209, 209, 210, 210, 211, 211, 212, 213, 213, 214, 214, 215,
  215, 216, 217, 217, 218, 218, 219, 219, 220, 220, 221, 221, 222, 222, 223, 224,
  224, 225, 225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231, 232,
  232, 233, 233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 239, 239, 240,
  240, 241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 245, 246, 246, 247, 247,
  248, 248, 249, 249, 250, 250, 251, 251, 252, 252, 253, 253, 254, 254, 255, 255,
};

// ---- Format definitions (matching J120/AVCaptureSession.plist FigCaptureStreamFormats) ----
typedef struct CamFmtSpec {
  uint32_t sensorW;
  uint32_t sensorH;
  uint32_t fesW;       // 0 if FES=False
  uint32_t fesH;       // 0 if FES=False
  uint32_t maxFps;     // exact integer match for plist MaxFrameRate
  uint8_t  binned;     // VideoIsBinned
  const char *name;
} CamFmtSpec;

static const CamFmtSpec kBackFormats[] = {
    {4032U, 3024U,    0U,    0U,  30U, 0U, "Photo"},
    {4032U, 3024U, 2736U, 2052U,  30U, 0U, "Photo-FESCompanion"},
    {4032U, 3024U, 1440U, 1080U,  30U, 0U, "Video-4by3-Low-Resolution"},
    {4096U, 2304U, 2304U, 1296U,  30U, 0U, "Video-FES-30"},
    {4096U, 2304U,    0U,    0U,  30U, 0U, "Video-BES-30"},
    {4096U, 2304U, 2304U, 1296U,  60U, 0U, "Video-FES-60"},
    {4096U, 2304U,    0U,    0U,  60U, 0U, "Video-BES-SBS-60"},
    {2048U, 1536U,    0U,    0U,  30U, 1U, "LowPower-Binned-2048x1536"},
    {4096U, 3072U,    0U,    0U,  30U, 0U, "FullSensor"},
    {2048U, 1152U,    0U,    0U, 120U, 1U, "Video-Binned-BES-120"},
    {2048U, 1152U,    0U,    0U, 240U, 1U, "Video-Binned-BES-240"},
    {2048U, 1152U, 1280U,  720U, 240U, 1U, "Video-Binned-FES-240"},
};
#define kNumBackFormats (sizeof(kBackFormats) / sizeof(kBackFormats[0]))

static const CamFmtSpec kFrontFormats[] = {
    {3088U, 2320U,    0U,    0U,  30U, 0U, "Photo"},
    {3088U, 2320U, 1440U, 1080U,  30U, 0U, "Video-4by3-Low-Resolution"},
    {3088U, 2320U, 2224U, 1668U,  30U, 0U, "LowPower-Binned-4by3"},
    {3840U, 2160U, 1920U, 1080U,  30U, 0U, "Video-FES-30"},
    {3840U, 2160U,    0U,    0U,  30U, 0U, "Video-BES-30"},
    {3856U, 1170U, 1440U, 1080U,  60U, 1U, "LowPower-FES-60-Binned"},
    {3856U, 1170U,    0U,    0U,  60U, 1U, "Video-60-Binned"},
};
#define kNumFrontFormats (sizeof(kFrontFormats) / sizeof(kFrontFormats[0]))

// ---- Device / Stream Object Storage ----
typedef struct StreamStorage {
  uint8_t              invalidated;
  uint32_t             camId; // 1 = front (HI846), 2 = rear (OV13B10)
  uint32_t             sensorW;
  uint32_t             sensorH;
  uint32_t             sensorId;
  const CamFmtSpec    *formats;
  size_t               numFormats;
  CFStringRef          portType;
  CFStringRef          uniqueId;
  CFStringRef          localizedName;
  CFArrayRef           supportedFormats;
  CFDictionaryRef      supportedProps;
  CFDictionaryRef      colorInfo;
  CFDictionaryRef      moduleInfo;
  CFDictionaryRef      sensorDims;
  CFDictionaryRef      lastOutputCfgs;

  pthread_mutex_t      lock;
  int32_t              formatIndex;
  float                minFps;
  float                maxFps;
  float                zoomFactor;
  Boolean              deferAttachments;

  Boolean              primaryEnabled;
  uint32_t             primaryW;
  uint32_t             primaryH;
  uint32_t             primaryPixFmt;
  CVPixelBufferPoolRef primaryPool;
  PixelBufferHandlerBlock primaryHandler;
  EventHandlerBlock    primaryEventHandler;

  Boolean              secondaryEnabled;
  uint32_t             secondaryW;
  uint32_t             secondaryH;
  uint32_t             secondaryPixFmt;
  CVPixelBufferPoolRef secondaryPool;
  PixelBufferHandlerBlock secondaryHandler;
  EventHandlerBlock    secondaryEventHandler;

  Boolean              stillEnabled;
  uint32_t             stillW;
  uint32_t             stillH;
  uint32_t             stillPixFmt;
  CVPixelBufferPoolRef stillPool;
  PixelBufferHandlerBlock stillHandler;
  EventHandlerBlock    stillEventHandler;
  volatile int32_t     pendingStill;

  Boolean              running;
  Boolean              workerValid;
  pthread_t            worker;
  struct StreamStorage *previousRunningStream;
} StreamStorage;

// The newest running stream selects the hardware camera. g_hwLock protects this list.
static StreamStorage *g_runningStreams;

typedef struct DeviceStorage {
  uint8_t         invalidated;
  pthread_mutex_t lock;
  CFArrayRef      streams;
  CFArrayRef      activeStreams;
  CFDictionaryRef supportedProps;
} DeviceStorage;

// ---- CF Helpers ----
static void addPropSpec(CFMutableDictionaryRef dict, CFStringRef key, CFStringRef typeStr, CFStringRef rwStr) {
  const void *keys[2] = {CFSTR("PropertyType"), CFSTR("ReadWriteStatus")};
  const void *vals[2] = {typeStr, rwStr};
  CFDictionaryRef spec = CFDictionaryCreate(kCFAllocatorDefault, keys, vals, 2,
                                            &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  if (spec) {
    CFDictionarySetValue(dict, key, spec);
    CFRelease(spec);
  }
}

static void dictSetInt32(CFMutableDictionaryRef d, CFStringRef k, int32_t v) {
  CFNumberRef n = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &v);
  if (n) { CFDictionarySetValue(d, k, n); CFRelease(n); }
}

static void dictSetFloat32(CFMutableDictionaryRef d, CFStringRef k, float v) {
  CFNumberRef n = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &v);
  if (n) { CFDictionarySetValue(d, k, n); CFRelease(n); }
}

static CFArrayRef makeSupportedPixelFormats(void) {
  int32_t f1 = (int32_t)kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
  int32_t f2 = (int32_t)kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
  CFNumberRef n1 = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &f1);
  CFNumberRef n2 = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &f2);
  const void *items[2] = {n1, n2};
  CFArrayRef arr = CFArrayCreate(kCFAllocatorDefault, items, 2, &kCFTypeArrayCallBacks);
  if (n1) CFRelease(n1);
  if (n2) CFRelease(n2);
  return arr;
}

static CFDictionaryRef makeColorInfoDict(void) {
  CFMutableDictionaryRef entry = CFDictionaryCreateMutable(kCFAllocatorDefault, 4,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CFDictionarySetValue(entry, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_601_4);
  CFDictionarySetValue(entry, kCVImageBufferColorPrimariesKey, kCVImageBufferColorPrimaries_ITU_R_709_2);
  CFDictionarySetValue(entry, kCVImageBufferTransferFunctionKey, kCVImageBufferTransferFunction_ITU_R_709_2);

  const void *keys[3] = {CFSTR("PrimaryScaler"), CFSTR("SecondaryScaler"), CFSTR("StillImage")};
  const void *vals[3] = {entry, entry, entry};
  CFDictionaryRef out = CFDictionaryCreate(kCFAllocatorDefault, keys, vals, 3,
                                           &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CFRelease(entry);
  return out;
}

static CFDictionaryRef makeOutputSpecDict(CFArrayRef pixFmts, CFDictionaryRef cropDict,
                                          uint32_t natW, uint32_t natH) {
  CFMutableDictionaryRef cfg = CFDictionaryCreateMutable(kCFAllocatorDefault, 4,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  if (!cfg) return NULL;
  if (pixFmts) CFDictionarySetValue(cfg, CFSTR("SupportedPixelFormats"), pixFmts);
  dictSetInt32(cfg, CFSTR("NativeWidth"), (int32_t)natW);
  dictSetInt32(cfg, CFSTR("NativeHeight"), (int32_t)natH);
  if (cropDict) CFDictionarySetValue(cfg, CFSTR("DefaultCropRect"), cropDict);
  return cfg;
}

static CFArrayRef makeSupportedFormats(const CamFmtSpec *specs, size_t count, OSType nativeFormat) {
  CFMutableArrayRef arr = CFArrayCreateMutable(kCFAllocatorDefault, (CFIndex)count, &kCFTypeArrayCallBacks);
  CFDictionaryRef cropDict = CGRectCreateDictionaryRepresentation(CGRectMake(0.0, 0.0, 1.0, 1.0));
  CFArrayRef pixFmts = makeSupportedPixelFormats();

  for (size_t i = 0; i < count; ++i) {
    const CamFmtSpec *sp = &specs[i];
    const uint32_t natW = sp->fesW ? sp->fesW : sp->sensorW;
    const uint32_t natH = sp->fesH ? sp->fesH : sp->sensorH;

    CFMutableDictionaryRef d = CFDictionaryCreateMutable(kCFAllocatorDefault, 24,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    CMVideoFormatDescriptionRef fdesc = NULL;
    if (CMVideoFormatDescriptionCreate(kCFAllocatorDefault,
                                       nativeFormat,
                                       (int32_t)natW, (int32_t)natH, NULL, &fdesc) == 0 && fdesc) {
      CFDictionarySetValue(d, CFSTR("FormatDescription"), fdesc);
      CFRelease(fdesc);
    }

    CFStringRef fname = CFStringCreateWithCString(kCFAllocatorDefault, sp->name, kCFStringEncodingUTF8);
    if (fname) { CFDictionarySetValue(d, CFSTR("FormatName"), fname); CFRelease(fname); }

    dictSetInt32(d, CFSTR("Width"), (int32_t)natW);
    dictSetInt32(d, CFSTR("Height"), (int32_t)natH);
    dictSetInt32(d, CFSTR("NativeWidth"), (int32_t)natW);
    dictSetInt32(d, CFSTR("NativeHeight"), (int32_t)natH);
    dictSetInt32(d, CFSTR("SensorWidth"), (int32_t)sp->sensorW);
    dictSetInt32(d, CFSTR("SensorHeight"), (int32_t)sp->sensorH);
    dictSetInt32(d, CFSTR("RawSensorWidth"), (int32_t)sp->sensorW);
    dictSetInt32(d, CFSTR("RawSensorHeight"), (int32_t)sp->sensorH);
    dictSetInt32(d, CFSTR("MaxPhotoDimensionsWidth"), (int32_t)sp->sensorW);
    dictSetInt32(d, CFSTR("MaxPhotoDimensionsHeight"), (int32_t)sp->sensorH);
    if (sp->fesW > 0U && sp->fesH > 0U) {
      dictSetInt32(d, CFSTR("FrontEndScalerOutputWidth"), (int32_t)sp->fesW);
      dictSetInt32(d, CFSTR("FrontEndScalerOutputHeight"), (int32_t)sp->fesH);
    }
    CFDictionarySetValue(d, CFSTR("VideoIsBinned"), sp->binned ? kCFBooleanTrue : kCFBooleanFalse);
    CFDictionarySetValue(d, CFSTR("Experimental"), kCFBooleanFalse);
    dictSetInt32(d, CFSTR("SensorHDRMode"), 0);
    dictSetInt32(d, CFSTR("QuadraBinningFactor"), 0);
    CFDictionarySetValue(d, CFSTR("SIFREnabled"), kCFBooleanFalse);
    dictSetInt32(d, CFSTR("SIFRBinningFactor"), 0);
    dictSetFloat32(d, CFSTR("VideoMinFrameRate"), 2.0f);
    dictSetInt32(d, CFSTR("VideoMaxFrameRate"), (int32_t)sp->maxFps);
    dictSetFloat32(d, CFSTR("PixelSize"), 1.12f);
    if (cropDict) CFDictionarySetValue(d, CFSTR("DefaultCropRect"), cropDict);

    CFDictionaryRef outCfg = makeOutputSpecDict(pixFmts, cropDict, natW, natH);
    if (outCfg) {
      CFMutableDictionaryRef supOuts = CFDictionaryCreateMutable(kCFAllocatorDefault, 3,
          &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
      CFDictionarySetValue(supOuts, CFSTR("PrimaryScaler"), outCfg);
      CFDictionarySetValue(supOuts, CFSTR("SecondaryScaler"), outCfg);
      CFDictionarySetValue(supOuts, CFSTR("StillImage"), outCfg);
      CFDictionarySetValue(d, CFSTR("SupportedOutputs"), supOuts);
      CFRelease(supOuts);
      CFRelease(outCfg);
    }

    CFArrayAppendValue(arr, d);
    CFRelease(d);
  }

  if (pixFmts) CFRelease(pixFmts);
  if (cropDict) CFRelease(cropDict);
  return arr;
}

static CFDictionaryRef makeStreamSupportedProps(void) {
  CFMutableDictionaryRef d = CFDictionaryCreateMutable(kCFAllocatorDefault, 40,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  addPropSpec(d, CFSTR("PortType"),                         CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("UniqueID"),                         CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("LocalizedName"),                    CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("NonLocalizedName"),                 CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("Manufacturer"),                     CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ModelID"),                          CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("SupportedFormatsArray"),            CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("FormatIndex"),                      CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("MinimumFrameRate"),                 CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("MaximumFrameRate"),                 CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("VideoOutputConfigurations"),        CFSTR("Collection"), CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("VideoOutputHandlers"),              CFSTR("Collection"), CFSTR("WriteOnly"));
  addPropSpec(d, CFSTR("VideoOutputsEnabled"),              CFSTR("Collection"), CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("VideoOutputsColorInfo"),            CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ModuleInfo"),                       CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("SensorID"),                         CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("SensorDimensions"),                 CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("PixelSize"),                        CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("AEMaxGain"),                        CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("AEMinGain"),                        CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ColorSpace"),                       CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("SupportedColorSpaces"),             CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("AngleInfoYaw"),                     CFSTR("Number"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("DeferAdditionOfAttachments"),       CFSTR("Boolean"),    CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("VideoZoomFactor"),                  CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("AEStability"),                      CFSTR("Boolean"),    CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("StillImageCaptureNow"),             CFSTR("Collection"), CFSTR("WriteOnly"));
  addPropSpec(d, CFSTR("ClientIsActive"),                   CFSTR("Boolean"),    CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("ClientName"),                       CFSTR("String"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("ClientPID"),                        CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("MemoryPoolID"),                     CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("AEMeteringMode"),                   CFSTR("Number"),     CFSTR("ReadWrite"));
  return d;
}

static CFDictionaryRef makeDeviceSupportedProps(void) {
  CFMutableDictionaryRef d = CFDictionaryCreateMutable(kCFAllocatorDefault, 16,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  addPropSpec(d, CFSTR("Clock"),                              CFSTR("Clock"),      CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("StreamArray"),                        CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ActiveStreams"),                      CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("SupportedSynchronizedStreamsGroups"), CFSTR("Collection"), CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("UniqueID"),                           CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("LocalizedName"),                      CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("NonLocalizedName"),                   CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("Manufacturer"),                       CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ModelID"),                            CFSTR("String"),     CFSTR("ReadOnly"));
  addPropSpec(d, CFSTR("ClientIsActive"),                     CFSTR("Boolean"),    CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("ClientName"),                         CFSTR("String"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("ClientPID"),                          CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("MemoryPoolID"),                       CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("ApplicationState"),                   CFSTR("Number"),     CFSTR("ReadWrite"));
  addPropSpec(d, CFSTR("PIDToInheritApplicationStateFrom"),   CFSTR("Number"),     CFSTR("ReadWrite"));
  return d;
}

// ---- Integer Bayer RAW10 -> NV12 Debayer & Aspect-Crop Scaler ----
static inline uint32_t raw10Msb(const uint8_t *b, uint32_t stride, uint32_t x, uint32_t y) {
  return b[y * stride + (x / 4U) * 5U + (x % 4U)];
}

static void renderRaw10ToNv12(const uint8_t *raw, uint32_t srcW, uint32_t srcH, uint32_t srcStride,
                              uint32_t isGrbg, uint32_t rotate180,
                              uint8_t *yPlane, uint32_t yStride,
                              uint8_t *uvPlane, uint32_t uvStride,
                              uint32_t outW, uint32_t outH, uint32_t fullRange) {
  // 1. Gray-world WB estimate over sparse 16x16 grid
  uint64_t sumR = 0, sumG = 0, sumB = 0, cnt = 0;
  const uint32_t kBlk = 16U;
  for (uint32_t y = 0U; y + 1U < srcH; y += 16U) {
    for (uint32_t x = 0U; x + 1U < srcW; x += 16U) {
      const uint32_t xe = x & ~1U, ye = y & ~1U;
      const uint32_t g0  = raw10Msb(raw, srcStride, xe, ye);
      const uint32_t p10 = raw10Msb(raw, srcStride, xe + 1U, ye);
      const uint32_t p01 = raw10Msb(raw, srcStride, xe, ye + 1U);
      const uint32_t g1  = raw10Msb(raw, srcStride, xe + 1U, ye + 1U);
      const uint32_t r0  = isGrbg ? p10 : p01;
      const uint32_t b0  = isGrbg ? p01 : p10;
      sumG += ((g0 > kBlk ? g0 - kBlk : 0U) + (g1 > kBlk ? g1 - kBlk : 0U)) / 2U;
      sumR += (r0 > kBlk ? r0 - kBlk : 0U);
      sumB += (b0 > kBlk ? b0 - kBlk : 0U);
      ++cnt;
    }
  }
  uint32_t gainR = 256U, gainB = 256U;
  if (cnt > 0U && sumG > 0U && sumR > 0U && sumB > 0U) {
    gainR = (uint32_t)((sumG * 256ULL) / sumR);
    gainB = (uint32_t)((sumG * 256ULL) / sumB);
    if (gainR < 128U) gainR = 128U; else if (gainR > 768U) gainR = 768U;
    if (gainB < 128U) gainB = 128U; else if (gainB > 768U) gainB = 768U;
  }

  // 2. Precompute per-frame WB + black-level + pedestal boost + gamma LUTs (zero inner-loop divides)
  uint8_t lutR[256], lutG[256], lutB[256];
  for (uint32_t i = 0U; i < 256U; ++i) {
    const uint32_t v = (i > kBlk) ? (i - kBlk) : 0U;
    uint32_t g = (v * 280U) / 239U;
    uint32_t r = (((v * gainR) >> 8) * 280U) / 239U;
    uint32_t b = (((v * gainB) >> 8) * 280U) / 239U;
    if (g > 255U) g = 255U;
    if (r > 255U) r = 255U;
    if (b > 255U) b = 255U;
    lutG[i] = kGamma22Lut[g];
    lutR[i] = kGamma22Lut[r];
    lutB[i] = kGamma22Lut[b];
  }

  // 3. Center aspect-preserving crop (4:3 sensor -> 16:9 / 4:3 output)
  uint32_t cropW = srcW, cropH = srcH, cropX0 = 0U, cropY0 = 0U;
  if ((uint64_t)srcW * outH > (uint64_t)outW * srcH) {
    cropW = (uint32_t)(((uint64_t)srcH * outW) / outH) & ~1U;
    if (cropW < 2U) cropW = 2U;
    cropX0 = ((srcW - cropW) / 2U) & ~1U;
  } else if ((uint64_t)srcH * outW > (uint64_t)srcW * outH) {
    cropH = (uint32_t)(((uint64_t)srcW * outH) / outW) & ~1U;
    if (cropH < 2U) cropH = 2U;
    cropY0 = ((srcH - cropH) / 2U) & ~1U;
  }

  // 4. Process 2x2 output pixels per step -> fill 4 Y samples + 1 UV pair (NV12)
  const uint32_t halfW = outW / 2U;
  const uint32_t halfH = outH / 2U;
  const uint32_t xStep = (cropW << 16) / halfW;
  const uint32_t yStep = (cropH << 16) / halfH;
  const uint32_t maxSx = srcW - 2U;
  const uint32_t maxSy = srcH - 2U;

  for (uint32_t py2 = 0U; py2 < halfH; ++py2) {
    const uint32_t py = py2 * 2U;
    const uint32_t srcPy = rotate180 ? (halfH - 1U - py2) : py2;
    const uint32_t ye = (cropY0 + ((srcPy * yStep) >> 16)) & ~1U;
    const uint32_t sy = (ye <= maxSy) ? ye : maxSy;

    const uint8_t *row0 = raw + (size_t)sy * srcStride;
    const uint8_t *row1 = row0 + srcStride;
    uint8_t *yRow0 = yPlane + (size_t)py * yStride;
    uint8_t *yRow1 = yRow0 + yStride;
    uint8_t *uvRow = uvPlane + (size_t)py2 * uvStride;

    for (uint32_t px2 = 0U; px2 < halfW; ++px2) {
      const uint32_t px = px2 * 2U;
      const uint32_t srcPx = rotate180 ? (halfW - 1U - px2) : px2;
      const uint32_t xe = (cropX0 + ((srcPx * xStep) >> 16)) & ~1U;
      const uint32_t sx = (xe <= maxSx) ? xe : maxSx;
      // Even sx guarantees sx and sx+1 live in the same 4-pixel 5-byte RAW10 group
      const uint32_t off0 = (sx >> 2) * 5U + (sx & 3U);

      const uint32_t g0  = row0[off0];
      const uint32_t p10 = row0[off0 + 1U];
      const uint32_t p01 = row1[off0];
      const uint32_t g1  = row1[off0 + 1U];
      const uint32_t rp  = isGrbg ? p10 : p01;
      const uint32_t bp  = isGrbg ? p01 : p10;

      const int32_t ro = (int32_t)lutR[rp];
      const int32_t go = (int32_t)lutG[(g0 + g1) >> 1];
      const int32_t bo = (int32_t)lutB[bp];

      int32_t yv, cbv, crv;
      if (fullRange) {
        yv  = (77 * ro + 150 * go + 29 * bo + 128) >> 8;
        cbv = ((-43 * ro - 85 * go + 128 * bo + 128) >> 8) + 128;
        crv = ((128 * ro - 107 * go - 21 * bo + 128) >> 8) + 128;
      } else {
        yv  = ((66 * ro + 129 * go + 25 * bo + 128) >> 8) + 16;
        cbv = ((-38 * ro - 74 * go + 112 * bo + 128) >> 8) + 128;
        crv = ((112 * ro - 94 * go - 18 * bo + 128) >> 8) + 128;
      }
      if (cbv < 0) cbv = 0; else if (cbv > 255) cbv = 255;
      if (crv < 0) crv = 0; else if (crv > 255) crv = 255;

      const int32_t gAvg = (int32_t)((g0 + g1) >> 1);
      const uint32_t rawQuads[4] = {
          rotate180 ? g1 : g0,
          rotate180 ? p01 : p10,
          rotate180 ? p10 : p01,
          rotate180 ? g0 : g1,
      };
      for (int q = 0; q < 4; ++q) {
        int32_t yy = yv + (((int32_t)rawQuads[q] - gAvg) >> 1);
        if (yy < 0) yy = 0; else if (yy > 255) yy = 255;
        if (q < 2) {
          yRow0[px + (uint32_t)q] = (uint8_t)yy;
        } else {
          yRow1[px + (uint32_t)(q - 2)] = (uint8_t)yy;
        }
      }
      uvRow[px]      = (uint8_t)cbv;
      uvRow[px + 1U] = (uint8_t)crv;
    }
  }
}

// ---- Stream Frame Delivery Thread ----
static void dictSetRect(CFMutableDictionaryRef d, CFStringRef k, double x, double y, double w, double h) {
  CFDictionaryRef r = CGRectCreateDictionaryRepresentation(CGRectMake(x, y, w, h));
  if (r) {
    CFDictionarySetValue(d, k, r);
    CFRelease(r);
  }
}

static CFMutableDictionaryRef makeFrameMetadataDict(CFStringRef portType, uint32_t sensorId,
                                                    uint32_t sensorW, uint32_t sensorH,
                                                    uint32_t outW, uint32_t outH, float zoomFactor) {
  CFMutableDictionaryRef meta = CFDictionaryCreateMutable(kCFAllocatorDefault, 16,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  if (!meta) return NULL;
  if (portType) CFDictionarySetValue(meta, CFSTR("PortType"), portType);
  dictSetInt32(meta, CFSTR("SensorID"), (int32_t)sensorId);
  CFDictionarySetValue(meta, CFSTR("AEStability"), kCFBooleanTrue);
  dictSetFloat32(meta, CFSTR("ZoomFactor"), (zoomFactor >= 1.0f) ? zoomFactor : 1.0f);
  dictSetFloat32(meta, CFSTR("ExposureTime"), 0.033f);
  dictSetFloat32(meta, CFSTR("CurrentFrameRate"), 30.0f);
  dictSetRect(meta, CFSTR("ValidBufferRect"), 0.0, 0.0, (double)outW, (double)outH);
  dictSetRect(meta, CFSTR("SecondaryScalerValidBufferRect"), 0.0, 0.0, (double)outW, (double)outH);
  dictSetRect(meta, CFSTR("SensorReadoutRect"), 0.0, 0.0, (double)sensorW, (double)sensorH);
  dictSetRect(meta, CFSTR("TotalSensorCropRect"), 0.0, 0.0, (double)sensorW, (double)sensorH);
  dictSetRect(meta, CFSTR("FinalCropRect"), 0.0, 0.0, 1.0, 1.0);
  return meta;
}

static Boolean isNv12Surface(CVPixelBufferRef pb) {
  const OSType format = CVPixelBufferGetPixelFormatType(pb);
  const size_t w = CVPixelBufferGetWidth(pb), h = CVPixelBufferGetHeight(pb);
  return (format == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
          format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) &&
         w >= 16U && h >= 16U && (w & 1U) == 0U && (h & 1U) == 0U &&
         CVPixelBufferGetPlaneCount(pb) == 2U && CVPixelBufferGetIOSurface(pb) != NULL;
}

static CVPixelBufferRef allocStreamPixelBuffer(CVPixelBufferPoolRef pool, uint32_t w, uint32_t h,
                                              uint32_t pixFmt, GaokunCamFrameDiagnostics *diag) {
  CVPixelBufferRef pb = NULL;
  if (pool) {
    const CVReturn rc = CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &pb);
    if (diag) {
      __atomic_store_n(&diag->poolFormat, pb ? CVPixelBufferGetPixelFormatType(pb) : 0U, __ATOMIC_RELAXED);
    }
    if (rc == kCVReturnSuccess && pb && isNv12Surface(pb)) return pb;
    if (pb) CFRelease(pb);
    pb = NULL;
    if (diag) __atomic_add_fetch(&diag->poolFallbacks, 1U, __ATOMIC_RELAXED);
  } else if (diag) {
    __atomic_store_n(&diag->poolFormat, 0U, __ATOMIC_RELAXED);
  }
  CFMutableDictionaryRef ioProps = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CFMutableDictionaryRef attrs = CFDictionaryCreateMutable(kCFAllocatorDefault, 1,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  if (ioProps && attrs) {
    CFDictionarySetValue(attrs, kCVPixelBufferIOSurfacePropertiesKey, ioProps);
    if (CVPixelBufferCreate(kCFAllocatorDefault, w, h, pixFmt, attrs, &pb) != kCVReturnSuccess) {
      pb = NULL;
    }
  }
  if (attrs) CFRelease(attrs);
  if (ioProps) CFRelease(ioProps);
  if (pb && !isNv12Surface(pb)) {
    CFRelease(pb);
    return NULL;
  }
  return pb;
}

static uint32_t sampleLumaRange(const uint8_t *y, uint32_t stride, uint32_t w, uint32_t h) {
  uint32_t low = 255U, high = 0U;
  for (uint32_t row = 1U; row < 8U; row += 2U) {
    for (uint32_t col = 1U; col < 8U; col += 2U) {
      const uint32_t sample = y[(row * h / 8U) * stride + col * w / 8U];
      if (sample < low) low = sample;
      if (sample > high) high = sample;
    }
  }
  return (low << 8) | high;
}

static CVPixelBufferRef renderFramePixelBuffer(CVPixelBufferPoolRef pool,
                                               const uint8_t *raw, uint32_t srcW, uint32_t srcH,
                                               uint32_t srcStride, uint32_t isGrbg, uint32_t rot180,
                                               uint32_t reqW, uint32_t reqH, uint32_t reqFmt,
                                               CFStringRef portType, uint32_t sensorId,
                                               uint32_t sensorW, uint32_t sensorH, float zoomFactor,
                                               GaokunCamFrameDiagnostics *diag) {
  uint32_t outW = reqW & ~1U;
  uint32_t outH = reqH & ~1U;
  if (outW < 16U) outW = 640U;
  if (outH < 16U) outH = 480U;
  uint32_t pixFmt = (reqFmt == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)
                        ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
                        : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;

  CVPixelBufferRef pb = allocStreamPixelBuffer(pool, outW, outH, pixFmt, diag);
  if (!pb || CVPixelBufferLockBaseAddress(pb, 0) != kCVReturnSuccess) {
    if (pb) CFRelease(pb);
    if (diag) __atomic_add_fetch(&diag->renderFailures, 1U, __ATOMIC_RELAXED);
    return NULL;
  }

  outW = (uint32_t)CVPixelBufferGetWidth(pb);
  outH = (uint32_t)CVPixelBufferGetHeight(pb);
  const uint32_t actualFmt = (uint32_t)CVPixelBufferGetPixelFormatType(pb);
  const uint32_t fullRange = (actualFmt == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) ? 1U : 0U;
  uint8_t *yP = (uint8_t *)CVPixelBufferGetBaseAddressOfPlane(pb, 0);
  uint8_t *uvP = (uint8_t *)CVPixelBufferGetBaseAddressOfPlane(pb, 1);
  const uint32_t yS = (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
  const uint32_t uvS = (uint32_t)CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
  if (!yP || !uvP || yS < outW || uvS < outW ||
      CVPixelBufferGetHeightOfPlane(pb, 0) < outH || CVPixelBufferGetHeightOfPlane(pb, 1) < outH / 2U) {
    CVPixelBufferUnlockBaseAddress(pb, 0);
    CFRelease(pb);
    if (diag) __atomic_add_fetch(&diag->renderFailures, 1U, __ATOMIC_RELAXED);
    return NULL;
  }
  renderRaw10ToNv12(raw, srcW, srcH, srcStride, isGrbg, rot180,
                    yP, yS, uvP, uvS, outW, outH, fullRange);
  const uint32_t lumaRange = diag ? sampleLumaRange(yP, yS, outW, outH) : 0U;
  if (CVPixelBufferUnlockBaseAddress(pb, 0) != kCVReturnSuccess) {
    CFRelease(pb);
    if (diag) __atomic_add_fetch(&diag->renderFailures, 1U, __ATOMIC_RELAXED);
    return NULL;
  }
  if (diag) {
    __atomic_store_n(&diag->outputFormat, actualFmt, __ATOMIC_RELAXED);
    __atomic_store_n(&diag->width, outW, __ATOMIC_RELAXED);
    __atomic_store_n(&diag->height, outH, __ATOMIC_RELAXED);
    __atomic_store_n(&diag->lumaRange, lumaRange, __ATOMIC_RELAXED);
  }

  CVBufferSetAttachment(pb, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_601_4, kCVAttachmentMode_ShouldPropagate);
  CVBufferSetAttachment(pb, kCVImageBufferColorPrimariesKey, kCVImageBufferColorPrimaries_ITU_R_709_2, kCVAttachmentMode_ShouldPropagate);
  CVBufferSetAttachment(pb, kCVImageBufferTransferFunctionKey, kCVImageBufferTransferFunction_ITU_R_709_2, kCVAttachmentMode_ShouldPropagate);

  CFMutableDictionaryRef meta = makeFrameMetadataDict(portType, sensorId, sensorW, sensorH,
                                                      outW, outH, zoomFactor);
  if (meta) {
    CVBufferSetAttachment(pb, CFSTR("MetadataDictionary"), meta, kCVAttachmentMode_ShouldPropagate);
    CFRelease(meta);
  }
  return pb;
}

static void *streamWorkerMain(void *arg) {
  StreamStorage *st = (StreamStorage *)arg;
  uint64_t lastSeq = __atomic_load_n(&g_ctl->frameSeq, __ATOMIC_ACQUIRE);

  for (;;) {
    pthread_mutex_lock(&st->lock);
    const Boolean keepGoing = st->running && !st->invalidated;
    const uint32_t pW = st->primaryW, pH = st->primaryH, pFmt = st->primaryPixFmt;
    const Boolean pEn = st->primaryEnabled;
    CVPixelBufferPoolRef pPool = st->primaryPool ? (CVPixelBufferPoolRef)CFRetain(st->primaryPool) : NULL;
    PixelBufferHandlerBlock pHandler = st->primaryHandler ? (PixelBufferHandlerBlock)Block_copy(st->primaryHandler) : NULL;

    const uint32_t secW = st->secondaryW, secH = st->secondaryH, secFmt = st->secondaryPixFmt;
    const Boolean secEn = st->secondaryEnabled;
    CVPixelBufferPoolRef secPool = st->secondaryPool ? (CVPixelBufferPoolRef)CFRetain(st->secondaryPool) : NULL;
    PixelBufferHandlerBlock secHandler = st->secondaryHandler ? (PixelBufferHandlerBlock)Block_copy(st->secondaryHandler) : NULL;

    const uint32_t sW = st->stillW, sH = st->stillH, sFmt = st->stillPixFmt;
    CVPixelBufferPoolRef sPool = st->stillPool ? (CVPixelBufferPoolRef)CFRetain(st->stillPool) : NULL;
    PixelBufferHandlerBlock sHandler = st->stillHandler ? (PixelBufferHandlerBlock)Block_copy(st->stillHandler) : NULL;
    const float zoom = st->zoomFactor;
    CFStringRef portType = st->portType;
    const uint32_t sensorId = st->sensorId;
    const uint32_t sensorW = st->sensorW;
    const uint32_t sensorH = st->sensorH;
    pthread_mutex_unlock(&st->lock);

    if (!keepGoing) {
      if (pHandler) Block_release(pHandler);
      if (secHandler) Block_release(secHandler);
      if (sHandler) Block_release(sHandler);
      if (pPool) CFRelease(pPool);
      if (secPool) CFRelease(secPool);
      if (sPool) CFRelease(sPool);
      break;
    }

    const uint64_t seq = __atomic_load_n(&g_ctl->frameSeq, __ATOMIC_ACQUIRE);
    if (seq == lastSeq || __atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) != st->camId) {
      if (pHandler) Block_release(pHandler);
      if (secHandler) Block_release(secHandler);
      if (sHandler) Block_release(sHandler);
      if (pPool) CFRelease(pPool);
      if (secPool) CFRelease(secPool);
      if (sPool) CFRelease(sPool);
      usleep(4000);
      continue;
    }
    lastSeq = seq;

    const uint32_t slotIdx = g_ctl->frameSlot & 1U;
    const uint32_t srcW = g_ctl->width;
    const uint32_t srcH = g_ctl->height;
    const uint32_t srcStride = g_ctl->stride;
    const uint32_t isGrbg = g_ctl->bayerOrder;
    const uint32_t rot180 = g_ctl->rotate180;
    const uint8_t *raw = g_slot[slotIdx];

    const int doPrimary = pEn && (pHandler != NULL);
    const int doSecondary = secEn && (secHandler != NULL);
    const int doStill = (__atomic_load_n(&st->pendingStill, __ATOMIC_ACQUIRE) > 0) && (sHandler != NULL);
    if (!raw || srcW < 4U || srcH < 4U || (!doPrimary && !doSecondary && !doStill)) {
      if (pHandler) Block_release(pHandler);
      if (secHandler) Block_release(secHandler);
      if (sHandler) Block_release(sHandler);
      if (pPool) CFRelease(pPool);
      if (secPool) CFRelease(secPool);
      if (sPool) CFRelease(sPool);
      continue;
    }

    const CMTime pts = CMClockGetTime(CMClockGetHostTimeClock());
    GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
    CVPixelBufferRef pPb = NULL;
    if (doPrimary) {
      pPb = renderFramePixelBuffer(pPool, raw, srcW, srcH, srcStride, isGrbg, rot180,
                                   pW, pH, pFmt, portType, sensorId, sensorW, sensorH, zoom, diag);
      if (pPb) {
        pHandler(pPb, pts);
        __atomic_add_fetch(&g_ctl->ulFramesOut, 1U, __ATOMIC_RELAXED);
      }
    }
    if (doSecondary) {
      CVPixelBufferRef secPb = renderFramePixelBuffer(secPool, raw, srcW, srcH, srcStride, isGrbg, rot180,
                                                      secW, secH, secFmt, portType, sensorId, sensorW, sensorH, zoom,
                                                      doPrimary ? NULL : diag);
      if (secPb) {
        secHandler(secPb, pts);
        if (!doPrimary) {
          __atomic_add_fetch(&g_ctl->ulFramesOut, 1U, __ATOMIC_RELAXED);
        }
        CFRelease(secPb);
      }
    }
    if (doStill && __atomic_exchange_n(&st->pendingStill, 0, __ATOMIC_ACQ_REL) > 0) {
      if (pPb && sPool == NULL && sW == pW && sH == pH && sFmt == pFmt) {
        sHandler(pPb, pts);
        __atomic_add_fetch(&g_ctl->ulStillCount, 1U, __ATOMIC_RELAXED);
      } else {
        CVPixelBufferRef sPb = renderFramePixelBuffer(sPool, raw, srcW, srcH, srcStride, isGrbg, rot180,
                                                      sW, sH, sFmt, portType, sensorId, sensorW, sensorH, zoom, NULL);
        if (sPb) {
          sHandler(sPb, pts);
          __atomic_add_fetch(&g_ctl->ulStillCount, 1U, __ATOMIC_RELAXED);
          CFRelease(sPb);
        }
      }
    }

    if (pPb) CFRelease(pPb);
    if (pHandler) Block_release(pHandler);
    if (secHandler) Block_release(secHandler);
    if (sHandler) Block_release(sHandler);
    if (pPool) CFRelease(pPool);
    if (secPool) CFRelease(secPool);
    if (sPool) CFRelease(sPool);
  }
  return NULL;
}

// ---- Stream CMBase + FigCaptureStream Implementation ----
static CFStringRef streamCopyFormattingDesc(CMBaseObjectRef obj __unused, CFDictionaryRef options __unused) {
  return CFSTR("H10ISPCaptureStream");
}
static CFStringRef streamCopyDebugDesc(CMBaseObjectRef obj __unused) {
  return CFSTR("H10ISPCaptureStream");
}

static OSStatus streamStop(FigCaptureStreamRef stream);

static void streamInvalidate(CMBaseObjectRef obj) {
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!st) return;
  (void)streamStop(obj);
  pthread_mutex_lock(&st->lock);
  st->invalidated = 1U;
  if (st->primaryHandler) { Block_release(st->primaryHandler); st->primaryHandler = NULL; }
  if (st->primaryEventHandler) { Block_release(st->primaryEventHandler); st->primaryEventHandler = NULL; }
  if (st->primaryPool) { CFRelease(st->primaryPool); st->primaryPool = NULL; }
  if (st->secondaryHandler) { Block_release(st->secondaryHandler); st->secondaryHandler = NULL; }
  if (st->secondaryEventHandler) { Block_release(st->secondaryEventHandler); st->secondaryEventHandler = NULL; }
  if (st->secondaryPool) { CFRelease(st->secondaryPool); st->secondaryPool = NULL; }
  if (st->stillHandler) { Block_release(st->stillHandler); st->stillHandler = NULL; }
  if (st->stillEventHandler) { Block_release(st->stillEventHandler); st->stillEventHandler = NULL; }
  if (st->stillPool) { CFRelease(st->stillPool); st->stillPool = NULL; }
  if (st->lastOutputCfgs) { CFRelease(st->lastOutputCfgs); st->lastOutputCfgs = NULL; }
  pthread_mutex_unlock(&st->lock);
}

static void streamFinalize(CMBaseObjectRef obj) {
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!st) return;
  streamInvalidate(obj);
  if (st->portType) CFRelease(st->portType);
  if (st->uniqueId) CFRelease(st->uniqueId);
  if (st->localizedName) CFRelease(st->localizedName);
  if (st->supportedFormats) CFRelease(st->supportedFormats);
  if (st->supportedProps) CFRelease(st->supportedProps);
  if (st->colorInfo) CFRelease(st->colorInfo);
  if (st->moduleInfo) CFRelease(st->moduleInfo);
  if (st->sensorDims) CFRelease(st->sensorDims);
  pthread_mutex_destroy(&st->lock);
}

static OSStatus streamCopyProperty(CMBaseObjectRef obj, CFStringRef key, CFAllocatorRef alloc __unused, void *valueOut) {
  if (!obj || !key || !valueOut) return kCMBaseErr_Param;
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!st || st->invalidated) return kCMBaseErr_Invalidated;
  if (g_ctl) {
    __atomic_add_fetch(&g_ctl->ulStrGetCount, 1U, __ATOMIC_RELAXED);
    recordStr32(g_ctl->ulLastGetProp, key);
  }

  pthread_mutex_lock(&st->lock);
  OSStatus rc = 0;
  CFTypeRef out = NULL;

  if (CFEqual(key, CFSTR("SupportedPropertiesDictionary"))) {
    out = CFRetain(st->supportedProps);
  } else if (CFEqual(key, CFSTR("PortType"))) {
    out = CFRetain(st->portType);
  } else if (CFEqual(key, CFSTR("UniqueID"))) {
    out = CFRetain(st->uniqueId);
  } else if (CFEqual(key, CFSTR("LocalizedName")) || CFEqual(key, CFSTR("NonLocalizedName"))) {
    out = CFRetain(st->localizedName);
  } else if (CFEqual(key, CFSTR("Manufacturer"))) {
    out = CFRetain(CFSTR("Apple Inc."));
  } else if (CFEqual(key, CFSTR("ModelID"))) {
    out = CFRetain(CFSTR("iPad7,1"));
  } else if (CFEqual(key, CFSTR("SupportedFormatsArray"))) {
    out = CFRetain(st->supportedFormats);
  } else if (CFEqual(key, CFSTR("FormatIndex"))) {
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &st->formatIndex);
  } else if (CFEqual(key, CFSTR("MinimumFrameRate"))) {
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &st->minFps);
  } else if (CFEqual(key, CFSTR("MaximumFrameRate"))) {
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &st->maxFps);
  } else if (CFEqual(key, CFSTR("VideoOutputConfigurations"))) {
    out = st->lastOutputCfgs ? CFRetain(st->lastOutputCfgs)
                             : CFDictionaryCreate(kCFAllocatorDefault, NULL, NULL, 0,
                                                  &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  } else if (CFEqual(key, CFSTR("VideoOutputsColorInfo"))) {
    out = CFRetain(st->colorInfo);
  } else if (CFEqual(key, CFSTR("ModuleInfo"))) {
    out = CFRetain(st->moduleInfo);
  } else if (CFEqual(key, CFSTR("SensorID"))) {
    int32_t sid = (int32_t)st->sensorId;
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &sid);
  } else if (CFEqual(key, CFSTR("SensorDimensions"))) {
    out = CFRetain(st->sensorDims);
  } else if (CFEqual(key, CFSTR("PixelSize"))) {
    float px = 1.12f;
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &px);
  } else if (CFEqual(key, CFSTR("AEMaxGain"))) {
    float v = 16.0f;
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &v);
  } else if (CFEqual(key, CFSTR("AEMinGain"))) {
    float v = 1.0f;
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &v);
  } else if (CFEqual(key, CFSTR("ColorSpace")) || CFEqual(key, CFSTR("AngleInfoYaw")) ||
             CFEqual(key, CFSTR("ClientPID")) || CFEqual(key, CFSTR("MemoryPoolID")) ||
             CFEqual(key, CFSTR("AEMeteringMode"))) {
    int32_t z = 0;
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &z);
  } else if (CFEqual(key, CFSTR("SupportedColorSpaces"))) {
    int32_t z = 0;
    CFNumberRef zn = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &z);
    const void *items[1] = {zn};
    out = CFArrayCreate(kCFAllocatorDefault, items, 1, &kCFTypeArrayCallBacks);
    if (zn) CFRelease(zn);
  } else if (CFEqual(key, CFSTR("DeferAdditionOfAttachments"))) {
    out = CFRetain(st->deferAttachments ? kCFBooleanTrue : kCFBooleanFalse);
  } else if (CFEqual(key, CFSTR("VideoZoomFactor"))) {
    out = CFNumberCreate(kCFAllocatorDefault, kCFNumberFloat32Type, &st->zoomFactor);
  } else if (CFEqual(key, CFSTR("AEStability")) || CFEqual(key, CFSTR("ClientIsActive"))) {
    out = CFRetain(kCFBooleanTrue);
  } else if (CFEqual(key, CFSTR("ClientName"))) {
    out = CFRetain(CFSTR(""));
  } else if (CFEqual(key, CFSTR("VideoOutputsEnabled"))) {
    CFMutableDictionaryRef d = CFDictionaryCreateMutable(kCFAllocatorDefault, 3,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFDictionarySetValue(d, CFSTR("PrimaryScaler"), st->primaryEnabled ? kCFBooleanTrue : kCFBooleanFalse);
    CFDictionarySetValue(d, CFSTR("SecondaryScaler"), st->secondaryEnabled ? kCFBooleanTrue : kCFBooleanFalse);
    CFDictionarySetValue(d, CFSTR("StillImage"), st->stillEnabled ? kCFBooleanTrue : kCFBooleanFalse);
    out = d;
  } else {
    if (g_ctl) recordStr32(g_ctl->ulLastUnknownProp, key);
    rc = kCMBaseErr_PropertyNotFound;
  }

  pthread_mutex_unlock(&st->lock);
  if (rc == 0) *(CFTypeRef *)valueOut = out;
  return rc;
}

static void parseOutputCfgDict(CFDictionaryRef sub, uint32_t *ioW, uint32_t *ioH,
                               uint32_t *ioFmt, CVPixelBufferPoolRef *ioPool) {
  if (!sub || CFGetTypeID(sub) != CFDictionaryGetTypeID()) return;
  CFNumberRef wn = (CFNumberRef)CFDictionaryGetValue(sub, CFSTR("Width"));
  CFNumberRef hn = (CFNumberRef)CFDictionaryGetValue(sub, CFSTR("Height"));
  CFNumberRef pn = (CFNumberRef)CFDictionaryGetValue(sub, CFSTR("PixelFormat"));
  int32_t v = 0;
  if (wn && CFGetTypeID(wn) == CFNumberGetTypeID() && CFNumberGetValue(wn, kCFNumberSInt32Type, &v) && v >= 16) {
    *ioW = (uint32_t)v;
  }
  if (hn && CFGetTypeID(hn) == CFNumberGetTypeID() && CFNumberGetValue(hn, kCFNumberSInt32Type, &v) && v >= 16) {
    *ioH = (uint32_t)v;
  }
  if (pn && CFGetTypeID(pn) == CFNumberGetTypeID() && CFNumberGetValue(pn, kCFNumberSInt32Type, &v) && v != 0) {
    *ioFmt = (uint32_t)v;
  }
  if (ioPool) {
    CFTypeRef poolObj = CFDictionaryGetValue(sub, CFSTR("BufferPool"));
    if (poolObj == kCFNull) {
      if (*ioPool) CFRelease(*ioPool);
      *ioPool = NULL;
    } else if (poolObj && CFGetTypeID(poolObj) == CVPixelBufferPoolGetTypeID()) {
      if (*ioPool) CFRelease(*ioPool);
      *ioPool = (CVPixelBufferPoolRef)CFRetain(poolObj);
    }
  }
}

static OSStatus streamSetProperty(CMBaseObjectRef obj, CFStringRef key, CFTypeRef value) {
  if (!obj || !key) return kCMBaseErr_Param;
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!st || st->invalidated) return kCMBaseErr_Invalidated;
  if (g_ctl) __atomic_add_fetch(&g_ctl->ulSetCount, 1U, __ATOMIC_RELAXED);

  pthread_mutex_lock(&st->lock);

  if (CFEqual(key, CFSTR("FormatIndex")) && value && CFGetTypeID(value) == CFNumberGetTypeID()) {
    int32_t idx = 0;
    if (CFNumberGetValue((CFNumberRef)value, kCFNumberSInt32Type, &idx)) {
      if (idx >= 0 && (size_t)idx < st->numFormats) {
        st->formatIndex = idx;
        if (st->primaryW == 0U || st->primaryH == 0U) {
          const CamFmtSpec *sp = &st->formats[idx];
          st->primaryW = sp->fesW ? sp->fesW : 1280U;
          st->primaryH = sp->fesH ? sp->fesH : 720U;
        }
        if (g_ctl) g_ctl->ulActiveFmtIdx = (uint32_t)idx;
      }
    }
  } else if (CFEqual(key, CFSTR("MinimumFrameRate")) && value && CFGetTypeID(value) == CFNumberGetTypeID()) {
    (void)CFNumberGetValue((CFNumberRef)value, kCFNumberFloat32Type, &st->minFps);
  } else if (CFEqual(key, CFSTR("MaximumFrameRate")) && value && CFGetTypeID(value) == CFNumberGetTypeID()) {
    (void)CFNumberGetValue((CFNumberRef)value, kCFNumberFloat32Type, &st->maxFps);
  } else if (CFEqual(key, CFSTR("DeferAdditionOfAttachments")) && value) {
    st->deferAttachments = cfValueToBool(value);
  } else if (CFEqual(key, CFSTR("VideoZoomFactor")) && value && CFGetTypeID(value) == CFNumberGetTypeID()) {
    (void)CFNumberGetValue((CFNumberRef)value, kCFNumberFloat32Type, &st->zoomFactor);
  } else if (CFEqual(key, CFSTR("VideoOutputConfigurations")) && value && CFGetTypeID(value) == CFDictionaryGetTypeID()) {
    CFDictionaryRef d = (CFDictionaryRef)value;
    if (st->lastOutputCfgs) CFRelease(st->lastOutputCfgs);
    st->lastOutputCfgs = CFDictionaryCreateCopy(kCFAllocatorDefault, d);
    parseOutputCfgDict((CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("PrimaryScaler")),
                       &st->primaryW, &st->primaryH, &st->primaryPixFmt, &st->primaryPool);
    parseOutputCfgDict((CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("SecondaryScaler")),
                       &st->secondaryW, &st->secondaryH, &st->secondaryPixFmt, &st->secondaryPool);
    parseOutputCfgDict((CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("StillImage")),
                       &st->stillW, &st->stillH, &st->stillPixFmt, &st->stillPool);
  } else if (CFEqual(key, CFSTR("VideoOutputHandlers")) && value && CFGetTypeID(value) == CFDictionaryGetTypeID()) {
    CFDictionaryRef d = (CFDictionaryRef)value;
    CFDictionaryRef pSub = (CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("PrimaryScaler"));
    if (pSub && CFGetTypeID(pSub) == CFDictionaryGetTypeID()) {
      st->primaryHandler = (PixelBufferHandlerBlock)replaceHandlerBlock(
          st->primaryHandler, CFDictionaryGetValue(pSub, CFSTR("PixelBufferHandler")));
      st->primaryEventHandler = (EventHandlerBlock)replaceHandlerBlock(
          st->primaryEventHandler, CFDictionaryGetValue(pSub, CFSTR("EventHandler")));
    }
    CFDictionaryRef secSub = (CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("SecondaryScaler"));
    if (secSub && CFGetTypeID(secSub) == CFDictionaryGetTypeID()) {
      st->secondaryHandler = (PixelBufferHandlerBlock)replaceHandlerBlock(
          st->secondaryHandler, CFDictionaryGetValue(secSub, CFSTR("PixelBufferHandler")));
      st->secondaryEventHandler = (EventHandlerBlock)replaceHandlerBlock(
          st->secondaryEventHandler, CFDictionaryGetValue(secSub, CFSTR("EventHandler")));
    }
    CFDictionaryRef sSub = (CFDictionaryRef)CFDictionaryGetValue(d, CFSTR("StillImage"));
    if (sSub && CFGetTypeID(sSub) == CFDictionaryGetTypeID()) {
      st->stillHandler = (PixelBufferHandlerBlock)replaceHandlerBlock(
          st->stillHandler, CFDictionaryGetValue(sSub, CFSTR("PixelBufferHandler")));
      st->stillEventHandler = (EventHandlerBlock)replaceHandlerBlock(
          st->stillEventHandler, CFDictionaryGetValue(sSub, CFSTR("EventHandler")));
    }
  } else if (CFEqual(key, CFSTR("VideoOutputsEnabled")) && value && CFGetTypeID(value) == CFDictionaryGetTypeID()) {
    CFDictionaryRef d = (CFDictionaryRef)value;
    CFTypeRef p = CFDictionaryGetValue(d, CFSTR("PrimaryScaler"));
    CFTypeRef sec = CFDictionaryGetValue(d, CFSTR("SecondaryScaler"));
    CFTypeRef s = CFDictionaryGetValue(d, CFSTR("StillImage"));
    if (p) st->primaryEnabled = cfValueToBool(p);
    if (sec) st->secondaryEnabled = cfValueToBool(sec);
    if (s) st->stillEnabled = cfValueToBool(s);
  } else if (CFEqual(key, CFSTR("StillImageCaptureNow"))) {
    __atomic_add_fetch(&st->pendingStill, 1, __ATOMIC_RELEASE);
  } else {
    if (g_ctl) recordStr32(g_ctl->ulLastSetProp, key);
  }

  pthread_mutex_unlock(&st->lock);
  return 0;
}

static uint32_t selectedCameraLocked(void) {
  return g_runningStreams ? g_runningStreams->camId : 0U;
}

static kern_return_t requestCameraLocked(uint32_t camera) {
  uint32_t sel = GaokunCamStop;
  if (camera == 1U) sel = GaokunCamStartFront;
  if (camera == 2U) sel = GaokunCamStartRear;
  return IOConnectCallScalarMethod(g_conn, sel, NULL, 0, NULL, NULL);
}

static OSStatus streamStart(FigCaptureStreamRef stream) {
  if (!stream) return kCMBaseErr_Param;
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(stream);
  if (!st || st->invalidated) return kCMBaseErr_Invalidated;
  if (ensureHwConnected() != 0) {
    recordErr(-1101);
    return -12780;
  }

  pthread_mutex_lock(&st->lock);
  if (st->running) {
    pthread_mutex_unlock(&st->lock);
    return 0;
  }
  if (st->workerValid) {
    pthread_mutex_unlock(&st->lock);
    return kCMBaseErr_Param;
  }

  pthread_mutex_lock(&g_hwLock);
  kern_return_t kr = requestCameraLocked(st->camId);
  if (kr != KERN_SUCCESS) {
    pthread_mutex_unlock(&g_hwLock);
    pthread_mutex_unlock(&st->lock);
    recordErr(kr);
    return -12780;
  }

  // Wait up to 2000 ms for kernel sensor switch/power-up before starting consumer worker
  for (int i = 0; i < 200; ++i) {
    if (__atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) == st->camId) break;
    usleep(10000);
  }
  if (__atomic_load_n(&g_ctl->activeCam, __ATOMIC_ACQUIRE) != st->camId) {
    (void)requestCameraLocked(selectedCameraLocked());
    pthread_mutex_unlock(&g_hwLock);
    pthread_mutex_unlock(&st->lock);
    recordErr(-1102);
    return -12780;
  }

  st->running = true;
  if (pthread_create(&st->worker, NULL, streamWorkerMain, st) != 0) {
    st->running = false;
    (void)requestCameraLocked(selectedCameraLocked());
    pthread_mutex_unlock(&g_hwLock);
    pthread_mutex_unlock(&st->lock);
    recordErr(-1103);
    return -12786;
  }
  st->workerValid = true;
  st->previousRunningStream = g_runningStreams;
  g_runningStreams = st;
  pthread_mutex_unlock(&g_hwLock);
  __atomic_add_fetch(&g_ctl->ulStartCount, 1U, __ATOMIC_RELAXED);
  pthread_mutex_unlock(&st->lock);
  return 0;
}

static OSStatus streamStop(FigCaptureStreamRef stream) {
  if (!stream) return kCMBaseErr_Param;
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(stream);
  if (!st) return kCMBaseErr_Param;

  pthread_mutex_lock(&st->lock);
  if (!st->running) {
    pthread_mutex_unlock(&st->lock);
    return 0;
  }
  pthread_t w = st->worker;
  st->running = false;

  pthread_mutex_lock(&g_hwLock);
  const uint32_t previousCamera = selectedCameraLocked();
  StreamStorage **entry = &g_runningStreams;
  while (*entry && *entry != st) entry = &(*entry)->previousRunningStream;
  if (*entry) *entry = st->previousRunningStream;
  st->previousRunningStream = NULL;
  const uint32_t nextCamera = selectedCameraLocked();
  if (nextCamera != previousCamera) {
    kern_return_t kr = requestCameraLocked(nextCamera);
    if (kr != KERN_SUCCESS) recordErr(kr);
  }
  pthread_mutex_unlock(&g_hwLock);
  pthread_mutex_unlock(&st->lock);

  pthread_join(w, NULL);
  pthread_mutex_lock(&st->lock);
  st->workerValid = false;
  __atomic_add_fetch(&g_ctl->ulStopCount, 1U, __ATOMIC_RELAXED);
  pthread_mutex_unlock(&st->lock);
  return 0;
}

static OSStatus streamAddAttachments(FigCaptureStreamRef stream, CMSampleBufferRef sbuf, CFDictionaryRef options __unused) {
  if (!stream || !sbuf) return 0;
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(stream);
  if (!st || st->invalidated) return 0;

  GaokunCamFrameDiagnostics *diag = &g_ctl->ulFrameDiagnostics;
  __atomic_add_fetch(&diag->attachmentCalls, 1U, __ATOMIC_RELAXED);
  CFTypeRef sampleMeta = CMGetAttachment(sbuf, CFSTR("MetadataDictionary"), NULL);
  Boolean hasMetadata = sampleMeta && CFGetTypeID(sampleMeta) == CFDictionaryGetTypeID();
  if (!hasMetadata) {
    CVImageBufferRef img = CMSampleBufferGetImageBuffer(sbuf);
    CFMutableDictionaryRef meta = NULL;
    if (img) {
      CFTypeRef pbMeta = CVBufferCopyAttachment(img, CFSTR("MetadataDictionary"), NULL);
      if (pbMeta) {
        if (CFGetTypeID(pbMeta) == CFDictionaryGetTypeID()) {
          meta = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, (CFDictionaryRef)pbMeta);
        }
        CFRelease(pbMeta);
      }
    }
    if (!meta) {
      uint32_t outW = img ? (uint32_t)CVPixelBufferGetWidth(img) : 1280U;
      uint32_t outH = img ? (uint32_t)CVPixelBufferGetHeight(img) : 720U;
      if (outW < 16U) outW = 1280U;
      if (outH < 16U) outH = 720U;
      meta = makeFrameMetadataDict(st->portType, st->sensorId, st->sensorW, st->sensorH,
                                   outW, outH, st->zoomFactor);
    }
    if (meta) {
      CMSetAttachment(sbuf, CFSTR("MetadataDictionary"), meta, kCMAttachmentMode_ShouldPropagate);
      if (img) {
        CVBufferSetAttachment(img, CFSTR("MetadataDictionary"), meta, kCVAttachmentMode_ShouldPropagate);
      }
      CFRelease(meta);
      hasMetadata = true;
    }
  }
  if (hasMetadata) __atomic_add_fetch(&diag->samplesWithMetadata, 1U, __ATOMIC_RELAXED);
  if (__atomic_load_n(&diag->traceStatus, __ATOMIC_ACQUIRE) == GaokunCamTraceActive) {
    CMSetAttachment(sbuf, CFSTR("org.unixnu.gaokun3.camera-trace"), kCFBooleanTrue,
                    kCMAttachmentMode_ShouldPropagate);
    __atomic_add_fetch(&diag->traceTagged, 1U, __ATOMIC_RELAXED);
  }
  return 0;
}

static const CMBaseClass kStreamBaseClass = {
    .version                   = 1,
    .derivedStorageSize        = sizeof(StreamStorage),
    .copyFormattingDescription = streamCopyFormattingDesc,
    .invalidate                = streamInvalidate,
    .finalize                  = streamFinalize,
    .copyDebugDescription      = streamCopyDebugDesc,
    .copyProperty              = streamCopyProperty,
    .setProperty               = streamSetProperty,
};

static const FigCaptureStreamClass kStreamClass = {
    .version                      = 2,
    .start                        = streamStart,
    .stop                         = streamStop,
    .addAttachmentsToSampleBuffer = streamAddAttachments,
};

static const CMBaseVTable kStreamVTable = {
    .superVTable  = NULL,
    .baseClass    = &kStreamBaseClass,
    .derivedClass = &kStreamClass,
};

static FigCaptureStreamRef createCameraStream(CFAllocatorRef alloc, uint32_t camId) {
  const Boolean isRear = (camId == 2U);
  FigCaptureStreamRef stream = NULL;
  if (pCMDerivedObjectCreate(alloc, &kStreamVTable, pFigCaptureStreamGetClassID(), &stream) != 0 || !stream) {
    return NULL;
  }
  StreamStorage *st = (StreamStorage *)pCMBaseObjectGetDerivedStorage(stream);
  memset(st, 0, sizeof(*st));
  pthread_mutex_init(&st->lock, NULL);

  st->camId = camId;
  st->sensorW = isRear ? 2104U : 1632U;
  st->sensorH = isRear ? 1560U : 1224U;
  st->sensorId = isRear ? 0x0303U : 0x0314U;
  st->formats = isRear ? kBackFormats : kFrontFormats;
  st->numFormats = isRear ? kNumBackFormats : kNumFrontFormats;
  st->portType = (CFStringRef)CFRetain(isRear ? CFSTR("PortTypeBack") : CFSTR("PortTypeFront"));
  st->uniqueId = (CFStringRef)CFRetain(
      isRear ? CFSTR("com.apple.avfoundation.avcapturedevice.built-in_video:0")
             : CFSTR("com.apple.avfoundation.avcapturedevice.built-in_video:1"));
  st->localizedName = (CFStringRef)CFRetain(isRear ? CFSTR("Back Camera") : CFSTR("Front Camera"));
  const OSType nativeFormat = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
  st->supportedFormats = makeSupportedFormats(st->formats, st->numFormats, nativeFormat);
  st->supportedProps = makeStreamSupportedProps();
  st->colorInfo = makeColorInfoDict();

  CFMutableDictionaryRef mod = CFDictionaryCreateMutable(kCFAllocatorDefault, 1,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  dictSetInt32(mod, CFSTR("SensorID"), (int32_t)st->sensorId);
  st->moduleInfo = mod;

  CFMutableDictionaryRef sdims = CFDictionaryCreateMutable(kCFAllocatorDefault, 2,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  dictSetInt32(sdims, CFSTR("width"), isRear ? 4032 : 3088);
  dictSetInt32(sdims, CFSTR("height"), isRear ? 3024 : 2320);
  st->sensorDims = sdims;

  st->formatIndex = 0;
  st->minFps = 15.0f;
  st->maxFps = 30.0f;
  st->zoomFactor = 1.0f;
  st->primaryEnabled = true;
  st->primaryW = 1280U;
  st->primaryH = 720U;
  st->primaryPixFmt = nativeFormat;
  st->secondaryEnabled = false;
  st->secondaryW = 640U;
  st->secondaryH = 480U;
  st->secondaryPixFmt = nativeFormat;
  st->stillW = 1280U;
  st->stillH = 960U;
  st->stillPixFmt = nativeFormat;
  return stream;
}

// ---- Device CMBase + FigCaptureDevice Implementation ----
static CFStringRef deviceCopyFormattingDesc(CMBaseObjectRef obj __unused, CFDictionaryRef options __unused) {
  return CFSTR("H10ISPCaptureDevice");
}
static CFStringRef deviceCopyDebugDesc(CMBaseObjectRef obj __unused) {
  return CFSTR("H10ISPCaptureDevice");
}

static void deviceInvalidate(CMBaseObjectRef obj) {
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!ds) return;
  if (g_ctl) __atomic_add_fetch(&g_ctl->ulInvCount, 1U, __ATOMIC_RELAXED);
  ds->invalidated = 1U;
  pthread_mutex_lock(&ds->lock);
  if (ds->activeStreams) { CFRelease(ds->activeStreams); ds->activeStreams = NULL; }
  pthread_mutex_unlock(&ds->lock);
  if (ds->streams) {
    CFIndex cnt = CFArrayGetCount(ds->streams);
    for (CFIndex i = 0; i < cnt; ++i) {
      streamInvalidate((CMBaseObjectRef)CFArrayGetValueAtIndex(ds->streams, i));
    }
  }
}

static void deviceFinalize(CMBaseObjectRef obj) {
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!ds) return;
  deviceInvalidate(obj);
  if (ds->streams) CFRelease(ds->streams);
  if (ds->supportedProps) CFRelease(ds->supportedProps);
  pthread_mutex_destroy(&ds->lock);
}

static OSStatus deviceCopyProperty(CMBaseObjectRef obj, CFStringRef key, CFAllocatorRef alloc __unused, void *valueOut) {
  if (!obj || !key || !valueOut) return kCMBaseErr_Param;
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!ds || ds->invalidated) return kCMBaseErr_Invalidated;
  if (g_ctl) {
    __atomic_add_fetch(&g_ctl->ulDevGetCount, 1U, __ATOMIC_RELAXED);
    recordStr32(g_ctl->ulLastGetProp, key);
  }

  if (CFEqual(key, CFSTR("SupportedPropertiesDictionary"))) {
    *(CFTypeRef *)valueOut = CFRetain(ds->supportedProps);
    return 0;
  }
  if (CFEqual(key, CFSTR("Clock"))) {
    CMClockRef clk = CMClockGetHostTimeClock();
    if (!clk) return kCMBaseErr_AllocFailed;
    *(CFTypeRef *)valueOut = CFRetain(clk);
    return 0;
  }
  if (CFEqual(key, CFSTR("StreamArray"))) {
    *(CFTypeRef *)valueOut = CFRetain(ds->streams);
    return 0;
  }
  if (CFEqual(key, CFSTR("ActiveStreams"))) {
    pthread_mutex_lock(&ds->lock);
    *(CFTypeRef *)valueOut = ds->activeStreams
                                 ? CFRetain(ds->activeStreams)
                                 : CFArrayCreate(kCFAllocatorDefault, NULL, 0, &kCFTypeArrayCallBacks);
    pthread_mutex_unlock(&ds->lock);
    return 0;
  }
  if (CFEqual(key, CFSTR("SupportedSynchronizedStreamsGroups"))) {
    *(CFTypeRef *)valueOut = CFArrayCreate(kCFAllocatorDefault, NULL, 0, &kCFTypeArrayCallBacks);
    return 0;
  }
  if (CFEqual(key, CFSTR("UniqueID"))) {
    *(CFTypeRef *)valueOut = CFRetain(CFSTR("com.apple.isp.h10"));
    return 0;
  }
  if (CFEqual(key, CFSTR("LocalizedName")) || CFEqual(key, CFSTR("NonLocalizedName"))) {
    *(CFTypeRef *)valueOut = CFRetain(CFSTR("Gaokun3 Camera ISP"));
    return 0;
  }
  if (CFEqual(key, CFSTR("Manufacturer"))) {
    *(CFTypeRef *)valueOut = CFRetain(CFSTR("Apple Inc."));
    return 0;
  }
  if (CFEqual(key, CFSTR("ModelID"))) {
    *(CFTypeRef *)valueOut = CFRetain(CFSTR("iPad7,1"));
    return 0;
  }
  if (CFEqual(key, CFSTR("ClientIsActive"))) {
    *(CFTypeRef *)valueOut = CFRetain(kCFBooleanTrue);
    return 0;
  }
  if (CFEqual(key, CFSTR("ClientName"))) {
    *(CFTypeRef *)valueOut = CFRetain(CFSTR(""));
    return 0;
  }
  if (CFEqual(key, CFSTR("ApplicationState")) ||
      CFEqual(key, CFSTR("PIDToInheritApplicationStateFrom")) ||
      CFEqual(key, CFSTR("ClientPID")) ||
      CFEqual(key, CFSTR("MemoryPoolID"))) {
    int32_t z = 0;
    *(CFTypeRef *)valueOut = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &z);
    return 0;
  }
  if (g_ctl) recordStr32(g_ctl->ulLastUnknownProp, key);
  return kCMBaseErr_PropertyNotFound;
}

static OSStatus deviceSetProperty(CMBaseObjectRef obj, CFStringRef key, CFTypeRef value __unused) {
  if (!obj || !key) return kCMBaseErr_Param;
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(obj);
  if (!ds || ds->invalidated) return kCMBaseErr_Invalidated;
  if (g_ctl) {
    __atomic_add_fetch(&g_ctl->ulSetCount, 1U, __ATOMIC_RELAXED);
    recordStr32(g_ctl->ulLastSetProp, key);
  }
  return 0;
}

static OSStatus deviceCreateProcessingSession(FigCaptureDeviceRef dev __unused, CFAllocatorRef alloc __unused,
                                              CFDictionaryRef opts __unused, void **out) {
  if (out) *out = NULL;
  return kCMBaseErr_PropertyNotFound;
}

static OSStatus deviceRequestControlOfStreams(FigCaptureDeviceRef dev, CFArrayRef streams, CFDictionaryRef opts __unused) {
  if (!dev) return kCMBaseErr_Param;
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(dev);
  if (!ds || ds->invalidated) return kCMBaseErr_Invalidated;
  pthread_mutex_lock(&ds->lock);
  if (ds->activeStreams) { CFRelease(ds->activeStreams); ds->activeStreams = NULL; }
  if (streams) ds->activeStreams = CFArrayCreateCopy(kCFAllocatorDefault, streams);
  pthread_mutex_unlock(&ds->lock);
  return 0;
}

static OSStatus deviceRelinquishControlOfStreams(FigCaptureDeviceRef dev, CFArrayRef streams __unused, CFDictionaryRef opts __unused) {
  if (!dev) return kCMBaseErr_Param;
  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(dev);
  if (!ds || ds->invalidated) return kCMBaseErr_Invalidated;
  pthread_mutex_lock(&ds->lock);
  if (ds->activeStreams) { CFRelease(ds->activeStreams); ds->activeStreams = NULL; }
  pthread_mutex_unlock(&ds->lock);
  return 0;
}

static const CMBaseClass kDeviceBaseClass = {
    .version                   = 1,
    .derivedStorageSize        = sizeof(DeviceStorage),
    .copyFormattingDescription = deviceCopyFormattingDesc,
    .invalidate                = deviceInvalidate,
    .finalize                  = deviceFinalize,
    .copyDebugDescription      = deviceCopyDebugDesc,
    .copyProperty              = deviceCopyProperty,
    .setProperty               = deviceSetProperty,
};

static const FigCaptureDeviceClass kDeviceClass = {
    .version                    = 2,
    .createProcessingSession    = deviceCreateProcessingSession,
    .requestControlOfStreams    = deviceRequestControlOfStreams,
    .relinquishControlOfStreams = deviceRelinquishControlOfStreams,
};

static const CMBaseVTable kDeviceVTable = {
    .superVTable  = NULL,
    .baseClass    = &kDeviceBaseClass,
    .derivedClass = &kDeviceClass,
};

// ---- Plugin Entry Point Exported to mediaserverd (CMCapture) ----
__attribute__((visibility("default")))
OSStatus H10ISPCaptureDeviceCreate(CFAllocatorRef allocator, CFDictionaryRef options __unused,
                                     FigCaptureDeviceRef *outDevice) {
  if (!outDevice) return kCMBaseErr_Param;
  *outDevice = NULL;

  (void)pthread_once(&g_symOnce, initPrivateSymbols);
  if (!pCMDerivedObjectCreate || !pCMBaseObjectGetDerivedStorage ||
      !pFigCaptureDeviceGetClassID || !pFigCaptureStreamGetClassID) {
    return kCMBaseErr_PropertyNotFound;
  }
  if (ensureHwConnected() != 0) {
    return kCMBaseErr_PropertyNotFound;
  }
  if (__atomic_load_n(&g_ctl->ulFrameDiagnostics.traceStatus, __ATOMIC_RELAXED) == GaokunCamTraceRequested) {
    (void)pthread_once(&g_traceEmitOnce, installCameraOutputTrace);
  }
  __atomic_add_fetch(&g_ctl->ulCreateCount, 1U, __ATOMIC_RELAXED);

  CFAllocatorRef alloc = allocator ? allocator : kCFAllocatorDefault;
  FigCaptureDeviceRef dev = NULL;
  OSStatus rc = pCMDerivedObjectCreate(alloc, &kDeviceVTable, pFigCaptureDeviceGetClassID(), &dev);
  if (rc != 0 || !dev) {
    recordErr(rc ? rc : -1002);
    return rc ? rc : kCMBaseErr_AllocFailed;
  }

  DeviceStorage *ds = (DeviceStorage *)pCMBaseObjectGetDerivedStorage(dev);
  memset(ds, 0, sizeof(*ds));
  pthread_mutex_init(&ds->lock, NULL);
  ds->supportedProps = makeDeviceSupportedProps();

  CFMutableArrayRef streams = CFArrayCreateMutable(alloc, 2, &kCFTypeArrayCallBacks);
  if (g_ctl->availMask & GaokunCamAvailRear) {
    FigCaptureStreamRef rear = createCameraStream(alloc, 2U);
    if (rear) { CFArrayAppendValue(streams, rear); CFRelease(rear); }
  }
  if (g_ctl->availMask & GaokunCamAvailFront) {
    FigCaptureStreamRef front = createCameraStream(alloc, 1U);
    if (front) { CFArrayAppendValue(streams, front); CFRelease(front); }
  }
  ds->streams = streams;

  *outDevice = dev;
  return 0;
}
