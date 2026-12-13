# UniXNU-gaokun3

UniXNU device repository for **Huawei MateBook E Go (2022/2023, codename `gaokun3`)**, powered by Qualcomm Snapdragon 8cx Gen 3 (`SC8280XP`).

## R35 source preview

This experimental port targets iPadOS 17.7.11 (21H461). On the test
tablet, R20 booted the GUI from NVMe, R22 added a persistent 1 GiB
Data region, and Safari camera capture worked with corrected front
camera orientation. Results apply to the tested device and build.

**22 GiB Data is experimental.** R33 discovered the volume in a
read-only probe. R34 stopped before mounting SystemOS. R35 retries a
null IOKit iterator for up to five seconds. A successful writable boot
and persistence across reboots still need device confirmation.

Use a dedicated test device with backups and independent recovery media.
The storage code assumes a specific GPT layout, volume identity and seed.
The boot profile changes service startup policy. See [NVMe bring-up](NVME.md)
before testing. The supplied image builder targets the 1 GiB layout.

## Development

Keep [UniXNU](https://github.com/UniXNU/UniXNU), `UniXNU-gaokun3` and
`UniXNU-sc8280xp-common` side by side. The tested UniXNU base is
`8542980d02b4d2cc5c32ee3542de1760b2562aac`. Initialize its submodules.
For a sibling SoC checkout, override the original WSL feed in an
untracked `local.toml` in this directory.

```toml
[[source]]
name = "sc8280xp"
kind = "soc"
local = "../UniXNU-sc8280xp-common"
```

From `UniXNU/`, run `./unixnu defconfig gaokun3_defconfig -D ../UniXNU-gaokun3`
and `./unixnu status --json` to inspect the selected profile.
The full device build also needs local UniXNU changes, driver archives,
firmware and OS inputs. Adjust `CONFIG_XNU_EXTRA_LD_ARCHIVES` to your
workspace. No boot image, firmware or personal Data volume is included.

## Host checks

Run from the device repository with a C++17 compiler and sanitizer support.
These checks use mock devices and require no access to the physical SSD.

```sh
set -e
out=$(mktemp -d)
for test in nvme_probe nvme_data apfs_log; do
    c++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
        "tests/$test.cpp" -o "$out/$test"
    "$out/$test"
done
```

## Hardware Facts (Verified on Native UEFI)
- **UEFI**: Native Qualcomm/Huawei ARM64 UEFI (`EL1`, `SecureBoot=0`), boots `UniXNU.efi` + `DarwinBoot.efi` directly without Mu-Silicium/BootShim.
- **CPU**: 4x Cortex-A78C (`0x0..0x300`, `E`) + 4x Cortex-X1C (`0x400..0x700`, `P`), `CNTFRQ = 19.2 MHz`, `MMFR0 = 0x101122` (4K/16K/64K supported).
- **GICv3**: GICD `0x17a00000` (64 KiB), GICR `0x17a60000` (1 MiB, stride `0x20000`).
- **Display**: Native panel 1600x2560 (Mode 0, BGRA32), `Display Reserved` physical framebuffer at `0xC6200000` (36 MiB).
- **Memory**: 15.6 GiB usable `EfiConventionalMemory` including a 12 GiB contiguous span at `0xFFFFF000 + 0x300001000`.
- **Target OS Profile**: `ipados-17.7.11-21H461` (`arm64`).
