// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

// Mode 9 tests the same media path as mode 10 but cannot publish an NVMe root.
struct GaokunRootTrial {
  enum Stage : unsigned { Waiting, Partition, Sector, Size, Open, Read, Short, Ready };
  Stage stage = Waiting;
  unsigned elapsed = 0;
  uint32_t result = 0;
  uint64_t bytes = 0;
  uint64_t base = 0;
  bool pinned = false;

  void note(Stage next) {
    if (next > stage) stage = next;
  }

  void record(uint64_t offset, uint32_t code, uint64_t actual, bool matches) {
    const Stage next = code ? Read : actual == 4096 ? Ready : Short;
    if (next < stage) return;
    stage = next;
    base = offset;
    result = code;
    bytes = actual;
    pinned = stage == Ready && matches;
  }

  bool finished(unsigned ms) const { return stage >= Read || ms >= 5000; }

  const char *label() const {
    switch (stage) {
      case Waiting: return "no-media";
      case Partition: return "no-partition";
      case Sector: return "sector";
      case Size: return "too-small";
      case Open: return "open";
      case Read: return "read-error";
      case Short: return "short-read";
      case Ready: return pinned ? "image-ok" : "read-ok";
    }
    return "unknown";
  }
};
