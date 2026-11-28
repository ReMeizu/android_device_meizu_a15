# ReMeizu Android 15 (LineageOS 22.2) — Unified Open-Source Device Tree

100% open-source Android 15 (`lineage-22.2`, `bp1a`) device trees for all 10 Meizu MediaTek devices running mainline Linux 6.18 (`ReMeizu/linux-remeizu`) and open-source HALs (`ReMeizu/open-mtk-hal`).

## Supported Devices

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

## Build

```bash
repo init -u https://github.com/LineageOS/android.git -b lineage-22.2 --depth=1 --git-lfs
curl -fsSL https://raw.githubusercontent.com/ReMeizu/android_local_manifests_meizu/lineage-22.2/meizu_a15.xml \
  -o .repo/local_manifests/meizu_a15.xml
repo sync -c -j4 --no-clone-bundle --no-tags --force-sync
source build/envsetup.sh
lunch lineage_m5c-bp1a-userdebug
m bootimage recoveryimage vendorimage systemimage bacon
```
