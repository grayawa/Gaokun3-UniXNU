// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../drivers/GaokunRamRoot/GaokunApfsLog.h"
#include <cassert>
#include <cstdio>

int main() {
    GaokunApfsLog log{};
    const char input[] = "unrelated failure\nAPFS: invalid block\r\n"
                         "APFS: invalid block\n\0nx_mount: done\n";
    log.ingest(input, sizeof(input));
    assert(log.errors == 1 && log.events == 1);
    assert(!strcmp(log.issues[0], "APFS: invalid block"));
    for (unsigned i = 0; i < 18; ++i) {
        char line[64];
        snprintf(line, sizeof(line), "spaceman error %u", i);
        log.record(line);
        snprintf(line, sizeof(line), "checkpoint %u", i);
        log.record(line);
    }
    assert(log.errors == 8 && log.events == 4);
    assert(!strcmp(log.issues[0], "spaceman error 10"));
    assert(!strcmp(log.recent[3], "checkpoint 17"));
    char longLine[1024];
    memset(longLine, 'x', sizeof(longLine));
    memcpy(longLine, "apfs:", 5);
    longLine[1023] = '\n';
    log.ingest(longLine, sizeof(longLine));
    assert(strlen(log.recent[3]) == 159);
}
