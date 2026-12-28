![ReMeizu · LineageOS 22.2 device families](https://raw.githubusercontent.com/ReMeizu/.github/main/profile/assets/families.svg)

[Android 15 manifest](https://github.com/ReMeizu/android_local_manifests_meizu/tree/lineage-22.2) · [Board profiles](#board-profiles) · [Check a family](#check-a-family) · [Build](#build-an-image)

Ten Meizu boards share [product defaults](common/product-base.mk),
[device services](common/device-common.mk) and [HAL sources](hardware/remeizu/Android.bp).
Each product keeps its own display geometry, partition sizes, second-stage
offset and kernel with an appended device tree (DTB).

> **Experimental builds.** These profiles use permissive SELinux and
> development implementations of KeyMint and Gatekeeper. Use dedicated
> test hardware without personal data. Boot and peripherals require
> separate validation on every board.

## Compare boards offline

Run the following command from this checkout with Python 3, GNU Make
and `fdtget`. Open the resulting file in a browser to compare two
products, inspect partition budgets and copy a chipset check command.

```sh
python3 -B tools/families.py --html devices.html
```

The [catalog](common/boards.mk) and the kernel images in this checkout
supply the data. Use `--lang ru` for Russian or add `--soc mt6750` to
limit the page to one chip. Choose a new filename when generating a
second copy. Matching kernel hashes do not make device trees interchangeable.

## Select by chipset

The `mt6755` Android boot platform covers both MT6750 and MT6755 phones.
Use `python3 tools/families.py --soc mt6750` for M3s, U10, M6 and M6T.
Use `--soc mt6755` for the MT6755 products, or `--family mt6755` for both
sets.

## Shared device profiles

[common/boards.mk](common/boards.mk) lists the active products. Each row
holds the Android boot platform, chip, display dimensions, density,
software rotation and eMMC path. The [product rules](common/products/mtk.mk)
and [BoardConfig](common/BoardConfigCommon.mk) read the same row as the
[offline checks](tools/families.py). Keep flash partition sizes and
hardware overrides in the individual device directory.

Run `python3 -B -m unittest discover -s tools` after a profile change.
An external draft can supply its own profile for isolated checks. It
does not enter the product list or the installer.

## Board profiles

Platform is the Android boot identifier (`androidboot.hardware`).
The SoC column identifies the chip. For example, the M6 reports the
`mt6755` platform and uses an MT6750 device tree.

| Platform | SoC | Profiles | Panel |
| --- | --- | --- | --- |
| [mt6755](common/platforms/mt6755.mk) | MT6750 | [M3s](m3s/) · [M6](m6/) · [U10](u10/) | 720 × 1280 |
| [mt6755](common/platforms/mt6755.mk) | MT6750 | [M6T](m6t/) | 720 × 1440 |
| [mt6755](common/platforms/mt6755.mk) | MT6755 | M3 Note [M681](m681/) · [L681](l681/) | 1080 × 1920 |
| [mt6735](common/platforms/mt6735.mk) | MT6753 | [M2 Note](m2note/) | 1080 × 1920 |
| [mt6735](common/platforms/mt6735.mk) | MT6753 | [M5s](m5s/) | 720 × 1280 |
| [mt6735](common/platforms/mt6735.mk) | MT6737M | [M5c](m5c/) | 720 × 1280 |
| [mt6797](common/platforms/mt6797.mk) | MT6797 | [MX6](m95/) · `m95` | 1080 × 1920 |

The profiles describe two levels of reuse. The build shares platform
settings, while the kernel and DTB are checked independently. The [M6](m6/BoardConfig.mk)
and [M6T](m6t/BoardConfig.mk) use the same platform file but keep different
display heights and recovery sizes.

## Check a family

Run from the root of this repository with Python 3, GNU Make and `fdtget`
(from the device tree compiler tools). No Android checkout is required.

```sh
python3 tools/families.py
python3 tools/families.py --family mt6755
python3 -B tools/test_families.py
python3 -B tools/test_images.py
python3 -B tools/test_a15_services.py
```

The [checker](tools/families.py) evaluates local Make settings, verifies
the lunch choices and compares the embedded DTB's board and SoC with the
selected product. It also checks the MX6 alias `meizu,mx6` for `m95`.
The [service verifier](tools/test_a15_services.py) checks `init.remeizu.rc`,
`ueventd.remeizu.rc`, `hardware/remeizu/Android.bp`, Treble API 34 SELinux
contexts/properties, audio policy XML, and VINTF manifest well-formedness.

To inspect the shared kernel payloads, use a **new output directory**:

```sh
python3 tools/families.py --split ../meizu-parts
```

The ten [prebuilt images](prebuilt-kernel/) contain **two distinct compressed
Linux kernels** (`6.18.54-remeizu-r3`) and ten board-specific DTBs:

- **`compact`** (`6.18.54-remeizu-r3`, `f759eb2c4b5f`, 8.92 MiB): `m5c`,
  `m3s`, `m6`, `m6t`, `u10`, `m2note`, `m5s`, `m95` (8 boards).
- **`slim16`** (`6.18.54-remeizu-r3-slim16`, `249b7a40c051`, 7.65 MiB, with
  `CONFIG_IKCONFIG=y` and `CONFIG_MEDIATEK_WATCHDOG=y` preserved under the
  stock 16 MiB `recovery` partition limit): `m681`, `l681` (2 boards).

The checker writes each kernel once, saves each DTB alongside `boards.json`
and verifies that reassembly reproduces the original image SHA-256. The split
files are for inspection. Keep using the board-specific image for a build.

Each board has its own lunch target. There is no universal installation ZIP.

All ten profiles ship the unified `6.18.54-remeizu-r3` kernel stack with:

- eMMC MSDC0 `default` and `state_uhs` pinctrl states across all four SoC
  families (`MT6735/37M`, `MT6753`, `MT6750/MT6755`, `MT6797`);
- USB 2.0 peripheral wiring (`SSUSB`/`MTU3`/`MUSB`) with clock gates and
  `vusb33` supply;
- LK `atag,videolfb` → `simpledrm` handoff on all five boards without a native
  DSI panel driver (`m3s`, `u10`, `l681`, `m2note`, `m5s`) when the scanout
  window lies outside Linux RAM (early display only; native DSI and hardware
  validation remain open);
- 4-SoC CONNSYS bring-up fixes (SPM `CONN` power domains on MT6735/MT6755/MT6797,
  TOPRGU `mtk_wdt` reset controller `#reset-cells = <1>`, non-overlapping
  `mcu`/`btif`/`dma` register windows, and stock BTIF/DMA/BGF/WDT IRQs).
  Loadable connectivity `.ko` modules (`connsys.ko`, `cfg80211.ko`, `rfkill.ko`)
  and `/vendor/firmware` blobs remain external, and hardware boot validation on
  all ten boards is still open (`hardware_tested: false`).

The boot-device test resolves the eMMC controller and both pinmux states
in each DTB. For the shared audio HAL, run the offline PCM regression
test with a host compiler and ALSA UAPI headers.

```sh
out=$(mktemp -d)
cc -pthread -O2 -Wall -Wextra -Werror tools/test_hal_audio.c -o "$out/test_hal_audio"
"$out/test_hal_audio"
```

The [camera test](tools/test_hal_camera.c) covers NV12 and NV21 copies
into one YUV output, including plane strides, fences and error handling.
The mapper and capture source are simulated. Capture metadata and a
working Android camera provider remain open.

```sh
out=$(mktemp -d)
cc -pthread -O2 -Wall -Wextra -Werror tools/test_hal_camera.c -ldl -o "$out/test_hal_camera"
"$out/test_hal_camera"
```

## Build an image

Use a fresh LineageOS checkout. The Android 15 manifest places this tree
at `device/meizu`. Keep it separate from Android 13 device manifests.

```bash
repo init -u https://github.com/LineageOS/android.git -b lineage-22.2 --depth=1 --git-lfs
mkdir -p .repo/local_manifests
curl -fsSL https://raw.githubusercontent.com/ReMeizu/android_local_manifests_meizu/lineage-22.2/meizu_a15.xml \
  -o .repo/local_manifests/meizu_a15.xml
repo sync -c -j4 --no-clone-bundle --no-tags
source build/envsetup.sh
lunch lineage_m5c-bp1a-userdebug
m bootimage recoveryimage vendorimage systemimage bacon
```

For other products, use the lunch choices in the corresponding
`AndroidProducts.mk`. See the [M5c configuration](m5c/BoardConfig.mk)
for an example of image parameters and the selected kernel.

## Check image sizes and boot headers

From the Android root after a build, pass the selected board and its
product output directory. For example, for M5c run

```bash
python3 -B device/meizu/tools/check_images.py --board m5c --product-out "$ANDROID_PRODUCT_OUT"
```

The [inspector](tools/check_images.py) checks the board kernel and appended
DTB in both boot and recovery, load addresses, command line and partition
budgets. It counts expanded blocks for sparse system and vendor images.
Always compare these budgets with the actual GPT. This check cannot
establish filesystem integrity, OTA destinations or hardware support.

To check the ten header layouts before a platform build, use
`python3 -B device/meizu/tools/check_images.py --mkbootimg system/tools/mkbootimg/mkbootimg.py`.
These temporary images contain inert bytes in place of a ramdisk and second
stage. The tool removes them after inspection.

## Source coverage

The [Linux 6.18 port](https://github.com/ReMeizu/linux-remeizu) contains
board descriptions and driver work. A reproducible build of each bundled
kernel requires its exact source revision and configuration. Separate
firmware requirements and device validation remain open.
