# SPDX-License-Identifier: Apache-2.0
# BoardConfig for Meizu M5s (m5s, MT6753, Mali-T720)

TARGET_PREBUILT_KERNEL := device/meizu/prebuilt-kernel/Image.gz-dtb-m5s
BOARD_SECOND_OFFSET := 0x00f00000

include device/meizu/common/platforms/mt6735.mk
include device/meizu/common/BoardConfigCommon.mk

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
