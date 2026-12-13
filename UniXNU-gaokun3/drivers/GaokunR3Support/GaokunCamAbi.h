// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared ABI between AppleH10CamIn kernel user client and /System/Library/MediaCapture/H10ISP.mediacapture.
#ifndef GAOKUN_CAM_ABI_H
#define GAOKUN_CAM_ABI_H

#include <stdint.h>

#define GAOKUN_CAM_SERVICE_CLASS "AppleH10CamIn"
#define GAOKUN_CAM_MAGIC         0x4743414Du /* "GCAM" */
#define GAOKUN_CAM_VERSION       1u
#define GAOKUN_CAM_SLOT_BYTES    0x400000u   /* 4 MiB per RAW10 ping-pong DMA slot */

enum {
  GaokunCamMemoryControl = 0,
  GaokunCamMemoryFrame0  = 1,
  GaokunCamMemoryFrame1  = 2,
};

enum {
  GaokunCamStartFront  = 0,
  GaokunCamStartRear   = 1,
  GaokunCamStop        = 2,
  GaokunCamSetExposure = 3, /* 2 scalar inputs: expLines, againVal */
};

enum {
  GaokunCamAvailFront = 1u << 0,
  GaokunCamAvailRear  = 1u << 1,
};

enum {
  GaokunCamStateFrontOn   = 1u << 0,
  GaokunCamStateRearOn    = 1u << 1,
  GaokunCamStateSwitching = 1u << 2,
};

enum {
  GaokunCamTraceRequested = 2,
  GaokunCamTraceActive = 1,
  GaokunCamTraceUnavailable = -1,
  GaokunCamTraceSignatureMismatch = -2,
};

typedef struct GaokunCamSampleDiagnostics {
  uint32_t missingImage;
  uint32_t wrongImageType;
  uint32_t dataNotReady;
  uint32_t missingSurface;
  uint32_t invalidTime;
  uint32_t dropLate;
  uint32_t dropOutOfBuffers;
  uint32_t dropDiscontinuity;
  uint32_t dropOther;
  uint32_t dataTaggedForDrop;
} GaokunCamSampleDiagnostics;

typedef struct GaokunCamFrameDiagnostics {
  uint32_t poolFormat;
  uint32_t poolFallbacks;
  uint32_t outputFormat;
  uint32_t width;
  uint32_t height;
  uint32_t lumaRange;
  uint32_t renderFailures;
  uint32_t attachmentCalls;
  uint32_t samplesWithMetadata;
  int32_t traceStatus;
  uint32_t traceTagged;
  uint32_t traceEmitted;
  uint32_t traceOutputCalls;
  int32_t traceQueueStatus;
  uint32_t traceQueueCalls;
  uint32_t traceQueueUnusable;
  uint32_t traceQueueNoEndpoint;
  uint32_t traceQueueRemote;
  uint32_t traceQueueRemoteAdvanced;
  uint32_t traceQueueLocal;
  uint32_t traceQueueLocalAdvanced;
  GaokunCamSampleDiagnostics traceSourceSamples;
  GaokunCamSampleDiagnostics traceQueueSamples;
  int32_t traceDropStatus;
  int32_t traceSoftwareStatus;
  uint32_t traceDropMessages;
  uint32_t tracePixelDropMessages;
  uint32_t traceSoftwareRequested;
  uint32_t traceSoftwareFrames;
  uint32_t traceTransferConfigured;
  char traceDropNode[32];
  char traceDropReason[32];
  uint32_t traceRotationConfigured;
  uint32_t traceTransferFormat;
  uint32_t traceTransferWidth;
  uint32_t traceTransferHeight;
  int32_t traceTransferError;
  int32_t traceRotationError;
  uint32_t cpuEmitted;
  int32_t cpuError;
} GaokunCamFrameDiagnostics;

typedef struct GaokunCamControl {
  uint32_t magic;
  uint32_t version;
  uint32_t availMask;
  volatile uint32_t state;
  volatile uint32_t activeCam; /* 0 = none, 1 = front (HI846), 2 = rear (OV13B10) */

  volatile uint32_t width;
  volatile uint32_t height;
  volatile uint32_t lineBytes;
  volatile uint32_t stride;
  volatile uint32_t frameBytes;
  volatile uint32_t bayerOrder; /* 0 = GBRG (HI846), 1 = GRBG (OV13B10) */
  volatile uint32_t rotate180;
  uint32_t reserved0;

  volatile uint64_t frameSeq;
  volatile uint64_t frameTimestampNs;
  volatile uint32_t frameSlot;  /* 0 or 1: latest completed slot */
  volatile uint32_t expLines;
  volatile uint32_t againVal;
  volatile uint32_t meanLuma;
  volatile uint32_t pkts;
  volatile uint32_t ecc;
  volatile uint32_t crc;
  volatile int32_t  kernelErr;

  /* Userland telemetry written by H10ISP.mediacapture and displayed on Crash HUD */
  volatile uint32_t ulCreateCount;
  volatile uint32_t ulStartCount;
  volatile uint32_t ulStopCount;
  volatile uint32_t ulFramesOut;
  volatile uint32_t ulStillCount;
  volatile uint32_t ulErrCount;
  volatile int32_t  ulLastErr;
  volatile uint32_t ulActiveFmtIdx;
  char ulLastUnknownProp[32];
  char ulLastSetProp[32];
  volatile uint32_t ulDevGetCount;
  volatile uint32_t ulStrGetCount;
  volatile uint32_t ulSetCount;
  volatile uint32_t ulInvCount;
  char ulLastGetProp[32];
  /* Appended telemetry in the existing zeroed control page. */
  GaokunCamFrameDiagnostics ulFrameDiagnostics;
} GaokunCamControl;

#endif /* GAOKUN_CAM_ABI_H */
