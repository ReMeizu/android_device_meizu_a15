# SPDX-License-Identifier: Apache-2.0
# BoardConfig for Meizu MX6 (m95, MT6797, Mali-T880)

include device/meizu/common/BoardConfigCommon.mk

# Partition sizes
BOARD_BOOTIMAGE_PARTITION_SIZE := 16777216
BOARD_RECOVERYIMAGE_PARTITION_SIZE := 31457280
# Stock GPT. The 4 GiB system partition requires a resized device.
BOARD_SYSTEMIMAGE_PARTITION_SIZE := 2684354560
BOARD_VENDORIMAGE_PARTITION_SIZE := 536870912
BOARD_CACHEIMAGE_PARTITION_SIZE := 452984832
# Omit userdata.img until the target's post-resize p33 size is known.
