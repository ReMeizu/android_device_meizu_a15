# SPDX-License-Identifier: Apache-2.0
# BoardConfig for Meizu M2 Note (m2note, MT6753, Mali-T720)

TARGET_PREBUILT_KERNEL := device/meizu/prebuilt-kernel/Image.gz-dtb-m2note
BOARD_SECOND_OFFSET := 0x00f00000

include device/meizu/common/platforms/mt6735.mk
include device/meizu/common/BoardConfigCommon.mk

# Display
TARGET_SCREEN_WIDTH := 1080
TARGET_SCREEN_HEIGHT := 1920
TARGET_SCREEN_DENSITY := 480

# Partition sizes
BOARD_BOOTIMAGE_PARTITION_SIZE := 16777216
BOARD_RECOVERYIMAGE_PARTITION_SIZE := 20971520
BOARD_SYSTEMIMAGE_PARTITION_SIZE := 1610612736
BOARD_VENDORIMAGE_PARTITION_SIZE := 536870912
BOARD_CACHEIMAGE_PARTITION_SIZE := 419430400
BOARD_USERDATAIMAGE_PARTITION_SIZE := 12831948800
# Tight system partition: skip dexpreopt to keep system.img compact
WITH_DEXPREOPT := false
