#!/usr/bin/env python3
"""Repair the R33 probe seed or the R34 trial's extracted spaceman page."""
import argparse
import hashlib
from pathlib import Path
import struct

PAGE = 4096
SOURCE_SHA = "762a2e424b36e63a8297f5588bf98b3e87565d3455718dfa1df0fadba94b1065"
TRIAL_PAGE_SHA = "56bcdbbe5ffe5f5fd0179a443e5a897f77a3411aa9689f9c8eb9fc0e43a2dec5"


def checksum(page):
    modulus = 0xffffffff
    low = high = 0
    for word in struct.unpack_from("<1022I", page, 8):
        low = (low + word) % modulus
        high = (high + low) % modulus
    first = modulus - (low + high) % modulus
    return struct.pack("<II", first, modulus - (low + first) % modulus)


def tier2_offset(page):
    # Each device lists CAB addresses if present, otherwise CIB addresses.
    cibs, cabs = struct.unpack_from("<II", page, 64)
    start, = struct.unpack_from("<I", page, 80)
    end = start + 8 * (cabs or cibs)
    if start % 8 or end > len(page):
        raise ValueError("invalid spaceman address table")
    return end


def repair_page(page, xid):
    if page[:8] != checksum(page) or struct.unpack_from("<QQI", page, 8) != (1024, xid, 0x80000005):
        raise ValueError("unexpected spaceman checkpoint")
    if tier2_offset(page) != 2584 or struct.unpack_from("<I", page, 128) != (2576,):
        raise ValueError("unexpected spaceman layout")
    struct.pack_into("<I", page, 128, tier2_offset(page))
    page[:8] = checksum(page)


def repair(blob):
    if len(blob) == PAGE and hashlib.sha256(blob).hexdigest() == TRIAL_PAGE_SHA:
        page = bytearray(blob)
        repair_page(page, 4916)
        return page
    if hashlib.sha256(blob).hexdigest() != SOURCE_SHA:
        raise ValueError("expected the original R31/R32 packed seed")
    result = bytearray(blob)
    count, = struct.unpack_from("<Q", result, 24)
    cursor = 32 + count * 16
    for i in range(count):
        offset, length = struct.unpack_from("<QQ", result, 32 + 16 * i)
        if offset <= 27 * PAGE < offset + length:
            pos = cursor + 27 * PAGE - offset
            page = memoryview(result)[pos:pos + PAGE]
            repair_page(page, 4)
            return result
        cursor += length
    raise ValueError("missing spaceman checkpoint")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if not args.source.is_file() or args.source.stat().st_size not in (PAGE, 1044480):
        parser.error("expected the packed seed or extracted trial page 202")
    data = repair(args.source.read_bytes())
    with args.output.open("xb") as stream:
        stream.write(data)
