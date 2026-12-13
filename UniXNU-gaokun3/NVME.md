# NVMe bring-up on Gaokun3

The SC8280XP driver exposes a read-only namespace through IOBlockStorageDevice.
I/O uses polling with up to four 8 KiB reads per batch. The controller and
DMA mappings stay active while the worker serves requests.

## R20 validation and build integration

The 21H461 device run reached the GUI with `disk=disk0 media=17 early=1
root=NVMe`. The namespace spans the physical SSD. The OS and SystemOS
windows come from the 32 GiB UniXNU partition on the test machine. The HUD
uses the controller model string for the disk label and queries the mounted
`/private/var` filesystem for available space in MiB.

The local R3 archive builder lives outside this checkout in
`smoke/build_r3_archives.py`. Compile `GaokunNvmeMedia.c` with the BSD
headers and `GaokunNvme.cpp` with the storage headers. Include both objects
in the late driver archive. Before archiving the C++ object, run
`llvm-objcopy --remove-section=__DATA,__mod_init_func --globalize-symbol=__GLOBAL__sub_I_GaokunNvme.cpp GaokunNvme.o GaokunNvme.late.o`.
The worker invokes that initializer when registering the block device.

## Boot profiles

- Omit `gaokun-nvme` to leave the controller alone.
- `gaokun-nvme=8` runs the optional GPT, FAT32 and sequential read probes.
- `gaokun-nvme=9` starts the whole disk during root discovery. Pair it with
  `gaokun-usb-root=1` to skip the DarwinBoot RAM preload. Without this flag
  the RAM path bypasses the test entirely. On the direct disk path the worker
  polls for up to five seconds for an NVMe partition
  of at least 1 GiB with 512-byte sectors. It tries one 4096-byte read through
  IOStorage before continuing normal non-NVMe root discovery. A pending read
  uses the driver's own timeout. The default and RAM boot paths do not wait.
  Check the HUD for `root test read-ok`, `bytes=4096`, `rc=0` and `root=other`.
  `image-ok` means the sampled header also matched the expected manifest.
  The test samples the first eligible partition it can open. Neither outcome
  selects the sampled partition as root. The `early` flag only reports driver
  publication order and can be 1 even if no partition was readable.
- `gaokun-nvme=10` is experimental. It requires a 512-byte-sector NVMe
  partition with the pinned 21H461 SHNGROOT header. The root worker waits
  up to approximately 50 seconds and excludes other disks. Keep this mode
  out of the boot menu until the image is installed on dedicated media.
  Firmware and the kernel loader still need their own EFI boot path.
- `gaokun-nvme=11` with `gaokun-usb-root=1` publishes only the 32 GiB
  read-only P16 window. The private GPT reader requires a protective MBR,
  valid header and array CRCs, at most 32 populated entries and a single
  partition of type `B720D5DB-3C6A-4149-8B8D-2A8CFFD9009C` at index 16.
  The driver rejects overlapping layouts and checks the pinned SHNGROOT
  header before publication. The root worker reads the virtual disk at
  offset zero. Failure does not trigger whole-disk publication.
  Expect `P16 RO 32GiB`, `media=1` and `root=NVMe`. Compare Settings with
  the HUD's `/var free` values. The RAM Data volume still limits writes.

## Booting through gaokunBoot

Use a separate directory on an EFI system partition visible to gaokunBoot.
Keep the existing firmware boot order and fallback loader intact. Place the
following entry in `EFI/gaokunBoot/entries/unixnu-gaokun3.conf` on that ESP.

```text
title UniXNU - iPadOS 17.7.11 (NVMe)
version 21H461
sort-key zzzz-unixnu
efi /EFI/UniXNU/UniXNU.efi
```

Put `UniXNU.efi`, `unixnu.toml`, `Drivers/DarwinBoot.efi` and the
`Payloads` directory together under `EFI/UniXNU`. The XNU entry uses
`Payloads/xnu_gaokun3.macho`, its matching ADT and trust cache, and
`Payloads/scratch-data.img` as initrd. Keep the full argument string under
1024 bytes. Use `gaokun-usb-root=1 gaokun-nvme=10` with the board arguments.
The first flag skips the firmware RAM preload. Mode 10 restricts root
discovery to the NVMe driver even with that first flag present.

For the first boot, disconnect USB storage and select the UniXNU entry.
Check for `root=NVMe` on the HUD and confirm the GUI loads. This indicates
the read-only system regions are served from NVMe. In modes 10 and 11,
Data resets at reboot. To hide the entry, rename its `.conf` suffix to
`.disabled` on that ESP.

## Partition image

Run from the board checkout with a new output path and at least 10 GiB free.

```sh
python3 tools/build_nvme_image.py userdata-root.img data-seed/scratch-data.img gaokun3-nvme.img
```

The builder copies the original 9,382,658,048-byte SHNGROOT image, expands
the packed Data seed to a 1 GiB raw tail and verifies both system regions
and the initial Data contents. The output contains no GPT or EFI loader.
Writing it over a whole disk would destroy the partition table.

The header covers only the read-only OS and SystemOS regions. The root
worker checks the header digest. Full region hashes are checked by the
host builder. Keep the initial raw Data image available for recovery.

## Experimental persistent Data (R22)

Keep the R21 entry available. Select `gaokun-nvme=12 gaokun-usb-root=1`
with the R22 kernel to enable writes to the 1 GiB APFS Data region starting
at byte 9382658048 within P16. The published P16 device remains read-only.
The private RamBlock store checks the Data container identity, geometry
and seed. It synthesizes overlay metadata in memory because the image
already contains every page. It refuses reset requests. Data reads,
4 KiB FUA writes and flushes use the same NVMe worker.

Look for `root=NVMe` and `Data: NVMe st=2` on the HUD. Record read, write,
flush and error counts. Create a Safari bookmark, wait for a flush and
shut down normally. Boot R22 again to check the bookmark survived.
R21 uses the original RAM seed and cannot verify persistence.

## Expanded Data trial (R29)

Mode 13 uses a separate 22 GiB APFS container at byte 10456399872
within P16, immediately after R22. Its exclusive end is 34078720000.
Keep the R22 entry and its original initrd for rollback. Changes made
after copying Data stay in whichever container was booted.

Use `gaokun-nvme=13 gaokun-usb-root=1` with the R29 kernel and
`R29/scratch-data.img`. APFS probes the packed seed before the private
store supplies every page. R23 declared 22 GiB in DBRDISK1 but retained
a 1 GiB APFS container. R24 used a matching 22 GiB seed and reached
SystemOS, then panicked preparing Data. R25 reuses that seed and retries
volume discovery up to 100 times at 50 ms intervals in mode 13.
R26 reports mount diagnostics directly from the panic callback.
R27 waits up to five seconds for SystemOS volume publication in mode 13.
At SystemOS stage 1, `mount=-1` means mounting has not started. Record
`vol=` from the banner. Only `no-volume` and `no-bsd` trigger retries.
Duplicate matches and failed identity checks stop selection immediately.

R28 records IOMedia counts at Data discovery timeout. Read `media` as
the number under NativeRamBlock, `uuid` as all matching UUIDs, `local`
as matches under NativeRamBlock and `bsd` as local matches with a BSD
name and device numbers. R29 moves the active seed checkpoint descriptors
from blocks 7–8 to 1–2, leaving P16 unchanged. On timeout, `client` shows
the last observed non-BSD child of AppleAPFSMedia. For Data, stage 0 covers
seed selection and size validation, stage 1 prepares mount arguments, stage 2 calls mount
and stage 3 verifies the mounted device. The image builder above
creates only R22. Mode 13 needs a separately prepared container with
the expected UUID and 5767168 blocks of 4096 bytes.

Check that the HUD reports `st=2`, zero errors and over 20 GiB free on
the initial copy. Confirm existing settings survived migration, then
repeat the bookmark test across two R29 boots. Return to R22 if mounting
fails. Avoid resetting Data or overwriting the partition during diagnosis.

## Data discovery control (R30)

R29 found AppleAPFSContainer but no matching Data volume. R30 uses
`gaokun-nvme=14` to test the original R22 APFS container inside a 22 GiB
logical disk. Only the DBRDISK1 length changes. This diagnostic seed must
never be used as a persistent image. Mode 14 leaves the NVMe store disabled
and intentionally stops before mounting Data, even on success.

Record the red banner. `FOUND` means the expected UUID and BSD device
were selected. `NO-DATA` means selection timed out. Include the media
counts and client class. Reboot into R22 for normal use.

## Adjacent bitmap trial (R31)

R30 found the original Data volume on a 22 GiB logical device. R31
keeps mode 14 and uses a 22 GiB APFS seed derived from R28. Its 16
internal pool bitmap blocks start at 262144 and the pool begins at
262160. Only the seed changes. Compare the discovery banner with R28
and R30. A successful probe does not validate writable mounting.

## APFS console capture (R32)

R31 returned `NO-DATA`. R32 keeps the same packed seed and read-only
mode 14. It samples the latest 64 KiB of kernel console output during
SystemOS selection and after Data discovery. Photograph the lines below
the banner. They can include unrelated SystemOS or root events. Check
the disk name and UUID before attributing any message to Data.

## Spaceman address table probe (R33)

R32 reported `spaceman_sanity_check:338` at checkpoint block 27.
The expanded main device lists two 8-byte CIB addresses at offset 2568.
The empty tier 2 address table still pointed to the second address
at 2576. R33 places it at 2584 and recomputes the block checksum.

Run `python3 tools/repair_probe_seed.py R32/scratch-data.img R33/scratch-data.img`
with a new output path. The only supported packed input is the R31/R32 seed.
Mode 14 stops before mounting. The persistent container has a different
checkpoint location and must be handled separately.

## Persistent mount trial (R34)

R33 reached `FOUND err=45` on hardware. This confirms discovery only.
R34 pairs the same packed seed with mode 13 and its updated seed digest.
Use the matching R34 kernel and initrd together. Keep R22 as a fallback.

The original 22 GiB trial has the same stale offset in block 202 at
XID 4916. To reproduce the repair on an offline copy, extract that page
with `dd if=trial.raw of=old.page bs=4096 skip=202 count=1`, then run
`python3 tools/repair_probe_seed.py old.page new.page`. The tool checks
the original page digest and creates a new file. Never restore the old
page after a writable boot. APFS may have advanced its checkpoint.

Check for `Data: NVMe st=2`, 22528 MiB and zero I/O failures. Confirm
persistence across two R34 boots with a bookmark and a clean shutdown.

## SystemOS lookup retry (R35)

R34 stopped at `stage=1 mount=-1 vol=registry root=1` before the
SystemOS mount. IOKit can return a null iterator when no service has
matched yet. R35 includes this case in the existing five-second retry
budget for modes 13 and 14. A timeout with a null iterator now reports
`vol=null-iter`. Query construction failures still report `vol=registry`.
Duplicate, invalid and unauthorized volumes still fail immediately.
Use the R34 seed and mode 13 without changing the disk.

## Host tests

```sh
c++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined tests/nvme_probe.cpp -o /tmp/nvme-probe
/tmp/nvme-probe
c++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined tests/nvme_data.cpp -o /tmp/nvme-data
/tmp/nvme-data gaokun3-nvme.img
c++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined tests/apfs_log.cpp -o /tmp/apfs-log
/tmp/apfs-log
```

Both store sizes are exercised. Supply a standalone 22 GiB Data image
as a second argument to check its container header. Pass the packed
initrd as a third argument to validate its logical size and APFS header.

Optionally pass `/tmp/nvme-probe` a local `sgdisk --backup` file for the installed Gaokun3
layout to replay partition selection. The test checks P16 starts at LBA
1427263488 and spans 67108864 sectors. Keep disk backups out of Git.
