# SPDX-License-Identifier: Apache-2.0
# BoardConfig for Meizu M5s (m5s, MT6753, Mali-T720)

include device/meizu/common/BoardConfigCommon.mk

# Prebuilt compact Linux 6.18 Image.gz + appended mt6753-meizu-m5s.dtb
TARGET_PREBUILT_KERNEL := device/meizu/prebuilt-kernel/Image.gz-dtb-m5s

# Kernel boot header parameters (legacy MTK LK v0)
BOARD_KERNEL_BASE := 0x40000000
BOARD_KERNEL_OFFSET := 0x00008000
BOARD_RAMDISK_OFFSET := 0x04000000
BOARD_SECOND_OFFSET := 0x00f00000
BOARD_TAGS_OFFSET := 0x0e000000
BOARD_MKBOOTIMG_ARGS := --ramdisk_offset $(BOARD_RAMDISK_OFFSET) --second_offset $(BOARD_SECOND_OFFSET) --tags_offset $(BOARD_TAGS_OFFSET)
BOARD_KERNEL_CMDLINE := bootopt=64S3,32N2,64N2 androidboot.hardware=mt6735 androidboot.selinux=permissive clk_ignore_unused

# Display
TARGET_SCREEN_WIDTH := 720
TARGET_SCREEN_HEIGHT := 1280
TARGET_SCREEN_DENSITY := 320

# Partition sizes
BOARD_BOOTIMAGE_PARTITION_SIZE := 16777216
BOARD_RECOVERYIMAGE_PARTITION_SIZE := 33554432
BOARD_SYSTEMIMAGE_PARTITION_SIZE := 1879048192
BOARD_VENDORIMAGE_PARTITION_SIZE := 536870912
BOARD_CACHEIMAGE_PARTITION_SIZE := 419430400
BOARD_USERDATAIMAGE_PARTITION_SIZE := 28197781504
# Tight system partition: skip dexpreopt to keep system.img compact
WITH_DEXPREOPT := false
DONT_DEXPREOPT_PREBUILTS := true

