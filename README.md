# Meizu device configurations for Android 15

This experimental LineageOS 22.2 tree pairs ten MediaTek board profiles
with Linux 6.18. The [common product configuration](common/device-common.mk)
selects the [HAL sources](hardware/remeizu/Android.bp) in this checkout.
Each board configuration selects a **prebuilt kernel** with an appended
device tree from [prebuilt-kernel/](prebuilt-kernel/).

The profiles describe build targets. Boot and peripheral support must be
tested separately on each board. These builds select permissive SELinux
and development implementations of KeyMint and Gatekeeper. Use dedicated
test hardware without personal data.

## Board profiles

| Codename | Model | SoC | GPU | Display | DTB |
|---|---|---|---|---|---|
| `m5c` | Meizu M5c | MT6737M | Mali-T720 | 720x1280 (320dpi) | `mt6737m-meizu-m5c.dtb` |
| `m681` | Meizu M3 Note (M681) | MT6755 | Mali-T860 | 1080x1920 (480dpi) | `mt6755-meizu-m681.dtb` |
| `l681` | Meizu M3 Note (L681) | MT6755 | Mali-T860 | 1080x1920 (480dpi) | `mt6755-meizu-l681.dtb` |
| `m95` | Meizu MX6 | MT6797 | Mali-T880 | 1080x1920 (480dpi) | `mt6797-meizu-mx6.dtb` |
| `m5s` | Meizu M5s | MT6753 | Mali-T720 | 720x1280 (320dpi) | `mt6753-meizu-m5s.dtb` |
| `m2note` | Meizu M2 Note | MT6753 | Mali-T720 | 1080x1920 (480dpi) | `mt6753-meizu-m2note.dtb` |
| `m6` | Meizu M6 | MT6750 | Mali-T860 | 720x1280 (320dpi) | `mt6750-meizu-m6.dtb` |
| `m6t` | Meizu M6T | MT6750 | Mali-T860 | 720x1440 (320dpi) | `mt6750-meizu-m6t.dtb` |
| `m3s` | Meizu M3s | MT6750 | Mali-T860 | 720x1280 (320dpi) | `mt6750-meizu-m3s.dtb` |
| `u10` | Meizu U10 | MT6750 | Mali-T860 | 720x1280 (320dpi) | `mt6750-meizu-u10.dtb` |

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

## Source coverage

The [Linux 6.18 port](https://github.com/ReMeizu/linux-remeizu) contains
board descriptions and driver work. A reproducible build of each bundled
kernel requires its exact source revision and configuration. Separate
firmware requirements and device validation remain open.
