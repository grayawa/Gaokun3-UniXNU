// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <string.h>

// Keep failures separate so routine root-mount messages cannot evict them.
struct GaokunApfsLog {
  char issues[8][160], recent[4][160];
  unsigned errors, events;

  static bool contains(const char *s, const char *word) {
    for (; *s; ++s) {
      unsigned n = 0;
      while (word[n] && s[n]) {
        char c = s[n];
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        if (c != word[n]) break;
        ++n;
      }
      if (!word[n]) return true;
    }
    return false;
  }

  void record(const char *line) {
    if (!contains(line, "apfs") && !contains(line, "nx_") &&
        !contains(line, "spaceman") && !contains(line, "checkpoint") &&
        !contains(line, "omap_") && !contains(line, "bd757efb") &&
        !contains(line, "cc52ebf3")) return;
    bool issue = contains(line, "fail") || contains(line, "error") ||
                 contains(line, "invalid") || contains(line, "bad ") ||
                 contains(line, "corrupt") || contains(line, "mismatch") ||
                 contains(line, "unsupported") || contains(line, "cannot");
    auto *rows = issue ? issues : recent;
    unsigned &count = issue ? errors : events;
    const unsigned limit = issue ? 8 : 4;
    for (unsigned i = 0; i < count; ++i)
      if (!strncmp(rows[i], line, 159)) return;
    if (count == limit) {
      memmove(rows, rows + 1, (limit - 1) * sizeof(rows[0]));
      --count;
    }
    size_t n = strlen(line);
    if (n > 159) n = 159;
    memcpy(rows[count], line, n);
    rows[count++][n] = 0;
  }

  void ingest(const char *bytes, unsigned length) {
    char line[384];
    unsigned n = 0;
    for (unsigned i = 0; i < length; ++i) {
      const char c = bytes[i];
      if (c == '\n' || c == '\r' || !c) {
        if (n) {
          line[n] = 0;
          record(line);
          n = 0;
        }
      } else if (c >= 32 && c <= 126 && n + 1 < sizeof(line)) line[n++] = c;
    }
  }
};
