# Gaokun3 / UniXNU R35 source preview

Experimental Huawei MateBook E Go (SC8280XP) port targeting iPadOS 17.7.11
(21H461). Start with the [board guide](UniXNU-gaokun3/README.md) and
[NVMe test notes](UniXNU-gaokun3/NVME.md). R35 has been built. Its 22 GiB
writable boot remains unconfirmed. No installer or disk image is included.

## Device results

| Area | Validation |
| --- | --- |
| Boot | R20 reached the iPadOS GUI from NVMe on the test tablet. |
| Camera | Safari capture and front camera orientation were tested on hardware. |
| Storage | R22 added a 1 GiB persistent Data region. R33 identified a 22 GiB volume during a read-only probe. |
| R35 | R34 stopped before mounting SystemOS. R35 retries lookup for up to five seconds. Hardware confirmation is pending. |

Use a dedicated test device with backups and recovery media. The storage
layout and volume identifiers are specific to the development setup.
The host tests for NVMe probing, Data I/O and APFS log parsing passed
with AddressSanitizer and UndefinedBehaviorSanitizer.

## Development layout

Place [UniXNU](https://github.com/UniXNU/UniXNU) beside the two source
directories. Check out the listed base, then run
`git -C UniXNU submodule update --init --recursive`. The NVMe host tests
require headers from the pinned `drivers/RamBlock` submodule.
Apply each patch in its own clean repository. From the extracted directory,
for example, run `git -C UniXNU apply ../integration/UniXNU.patch` and
`git -C UniXNU/drivers/ArmCpu apply ../../../integration/ArmCpu.patch`.

| Checkout | Base revision | Changes |
| --- | --- | --- |
| `UniXNU` | `8542980d02b4d2cc5c32ee3542de1760b2562aac` | [patch](integration/UniXNU.patch) |
| `UniXNU/drivers/ArmCpu` | `5f3702697ed80fd2e98594de1af7e32b4b77b08b` | [patch](integration/ArmCpu.patch) |
| `UniXNU/drivers/DarwinBoot` | `5243c68ec332a227fe3680cd5da6d5a0e127035c` | [patch](integration/DarwinBoot.patch) |
| `UniXNU/drivers/GopFramebuffer` | `b0d812d578efa2acb005b66f73168891719af09a` | [patch](integration/GopFramebuffer.patch) |
| `UniXNU/kits/XnuPrelink` | `440589b0c31625f17edf363e24b3c82c51c70bb9` | [patch](integration/XnuPrelink.patch) |

The bundled SoC source corresponds to `e145b8b5d5e0dc86b83ef09a2f3c06b6dee11d31`.
Use the sibling checkout override in the board guide. Run the host tests
before attempting a kernel build.

## Build limitations

The five Python scripts in `smoke/` document local archive and HAL builds.
Review paths before running them. They write to a separate Linux build
tree and refer to prior milestone outputs, storage ABI bindings, external
Wi-Fi sources, firmware and Apple OS inputs that are absent here. The
snapshot alone cannot reproduce the boot image. Use only inputs you
are authorized to use. Never flash a raw image to a shared SSD.

## Attribution

See [third-party notices](NOTICE.md) and [license texts](LICENSES/).
Existing file-level notices apply. This snapshot assigns no blanket
license to files without an explicit license.
