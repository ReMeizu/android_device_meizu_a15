# SPDX-License-Identifier: Apache-2.0

BOARD_KERNEL_BASE := 0x40000000
BOARD_RAMDISK_OFFSET := 0x04000000
BOARD_TAGS_OFFSET := 0x0e000000
BOARD_KERNEL_CMDLINE := bootopt=64S3,32N2,64N2 androidboot.hardware=mt6735 androidboot.selinux=permissive clk_ignore_unused
