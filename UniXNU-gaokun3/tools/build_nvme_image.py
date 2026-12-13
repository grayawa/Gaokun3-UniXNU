#!/usr/bin/env python3
"""Build a 21H461 SHNGROOT partition image with a separate raw Data tail."""
import argparse
import hashlib
import os
from pathlib import Path
import struct

ROOT_SIZE = 9382658048
DATA_SIZE = 1 << 30
HEADER_SHA = "db1c517a4d5c5a86608c109192b37922a02a3f5e1bc1245ae4e374b2ed28ddc7"
SEED_SHA = "a2c2680aca3065a2ebd41265b2b13d5ce73381634b4684c5280ac07d70cb6b82"
DATA_SHA = "e336bf87b593f341d99351873f12c069092cfe602d324ebcf6564dd68863203f"


def check(ok, message):
    if not ok:
        raise ValueError(message)


def verify_region(stream, offset, size, digest):
    stream.seek(offset)
    result = hashlib.sha256()
    while size:
        chunk = stream.read(min(size, 8 << 20))
        check(chunk, "truncated image")
        result.update(chunk)
        size -= len(chunk)
    check(result.hexdigest() == digest, f"checksum mismatch at {offset}")


def verify_root(stream):
    stream.seek(0)
    header = stream.read(4096)
    check(hashlib.sha256(header[:4064]).hexdigest() == HEADER_SHA and
          header[4064:] == bytes.fromhex(HEADER_SHA), "unexpected SHNGROOT manifest")
    for index in range(2):
        name, offset, size, _, _, digest = struct.unpack_from("<32sQQII32s", header, 24 + 128 * index)
        verify_region(stream, offset, size, digest.hex())
        print(name.rstrip(bytes(1)).decode(), offset, size, "verified", flush=True)


def unpack_seed(seed, target):
    check(hashlib.sha256(seed).hexdigest() == SEED_SHA, "unexpected packed seed")
    magic, version, page, size, count = struct.unpack_from("<8sIIQQ", seed)
    check((magic, version, page, size) == (b"DBRDISK1", 1, 4096, DATA_SIZE), "seed format")
    pos = 32 + 16 * count
    end = 0
    target.truncate(ROOT_SIZE + DATA_SIZE)
    for index in range(count):
        start, length = struct.unpack_from("<QQ", seed, 32 + index * 16)
        check(end <= start < start + length <= size and pos + length <= len(seed), "seed extent")
        target.seek(ROOT_SIZE + start)
        target.write(seed[pos:pos + length])
        pos += length
        end = start + length
    check(pos == len(seed), "trailing seed bytes")


def build(root, seed, output):
    check(root.is_file() and root.stat().st_size == ROOT_SIZE, "wrong root size")
    check(seed.is_file() and seed.stat().st_size == 1048688, "wrong seed size")
    check(output.suffix == ".img" and not output.exists(), "choose a new .img file")
    packed = seed.read_bytes()
    check(hashlib.sha256(packed).hexdigest() == SEED_SHA, "wrong seed")
    with root.open("rb") as source, output.open("x+b") as target:
        remaining = ROOT_SIZE
        while remaining:
            chunk = source.read(min(remaining, 8 << 20))
            check(chunk, "short root read")
            target.write(chunk)
            remaining -= len(chunk)
        unpack_seed(packed, target)
        target.flush()
        os.fsync(target.fileno())
    with output.open("rb") as image:
        verify_root(image)
        verify_region(image, ROOT_SIZE, DATA_SIZE, DATA_SHA)
        print("Data", ROOT_SIZE, DATA_SIZE, "verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("root", "seed", "output"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    build(args.root, args.seed, args.output)
