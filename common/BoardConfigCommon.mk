# SPDX-License-Identifier: Apache-2.0
# Common BoardConfig for ReMeizu Android 15 (LineageOS 22.2) on Linux 6.18

# Architecture (64-bit userspace)
TARGET_ARCH := arm64
TARGET_ARCH_VARIANT := armv8-a
TARGET_CPU_ABI := arm64-v8a
TARGET_CPU_ABI2 :=
TARGET_CPU_VARIANT := cortex-a53
TARGET_CPU_VARIANT_RUNTIME := cortex-a53

TARGET_2ND_ARCH :=
TARGET_2ND_ARCH_VARIANT :=
TARGET_2ND_CPU_ABI :=
TARGET_2ND_CPU_ABI2 :=
TARGET_2ND_CPU_VARIANT :=
TARGET_2ND_CPU_VARIANT_RUNTIME :=

# Bootloader / Platform
TARGET_NO_BOOTLOADER := true
TARGET_BOOTLOADER_BOARD_NAME := remeizu_mainline618

# Kernel (prebuilt compact Linux 6.18 Image.gz + appended Meizu DTB)
TARGET_KERNEL_ARCH := arm64
TARGET_KERNEL_VERSION := 6.18
# Draft profiles are defined only by their external board files.
include device/meizu/common/boards.mk
REMEIZU_TARGET := $(or $(REMEIZU_PROFILE_$(TARGET_DEVICE)),$(REMEIZU_DRAFT_$(TARGET_DEVICE)))
ifneq ($(REMEIZU_TARGET),)
TARGET_PREBUILT_KERNEL := device/meizu/prebuilt-kernel/Image.gz-dtb-$(TARGET_DEVICE)
include device/meizu/common/platforms/$(word 1,$(REMEIZU_TARGET)).mk
TARGET_SCREEN_WIDTH := $(word 3,$(REMEIZU_TARGET))
TARGET_SCREEN_HEIGHT := $(word 4,$(REMEIZU_TARGET))
TARGET_SCREEN_DENSITY := $(word 5,$(REMEIZU_TARGET))
REMEIZU_BOOT_DEVICE := $(word 7,$(REMEIZU_TARGET))
endif

BOARD_MKBOOTIMG_ARGS := --kernel_offset $(BOARD_KERNEL_OFFSET) --ramdisk_offset $(BOARD_RAMDISK_OFFSET) --second_offset $(BOARD_SECOND_OFFSET) --tags_offset $(BOARD_TAGS_OFFSET)
BOARD_KERNEL_PAGESIZE := 2048
BOARD_FLASH_BLOCK_SIZE := 131072
BOARD_USES_RECOVERY_AS_BOOT := false

ifneq ($(REMEIZU_TARGET),)
BOARD_KERNEL_CMDLINE += androidboot.boot_devices=$(REMEIZU_BOOT_DEVICE)
endif

# Partitions
BOARD_SYSTEMIMAGE_FILE_SYSTEM_TYPE := ext4
BOARD_VENDORIMAGE_FILE_SYSTEM_TYPE := ext4
BOARD_USERDATAIMAGE_FILE_SYSTEM_TYPE := ext4
BOARD_CACHEIMAGE_FILE_SYSTEM_TYPE := ext4
BOARD_USES_VENDORIMAGE := true
TARGET_COPY_OUT_VENDOR := vendor
BOARD_EXT4_SHARE_DUP_BLOCKS := true
TARGET_USERIMAGES_USE_EXT4 := true
TARGET_USERIMAGES_USE_F2FS := true
BOARD_HAS_LARGE_FILESYSTEM := true

# Recovery & Non-A/B OTA (legacy Meizu MTK A-only partition layout)
AB_OTA_UPDATER := false
TARGET_RECOVERY_FSTAB := device/meizu/common/fstab.remeizu
TARGET_RECOVERY_PIXEL_FORMAT := RGBA_8888
BOARD_USES_FULL_RECOVERY_IMAGE := true
BOARD_RAMDISK_USE_XZ := true

# Graphics (Open-source DRM + minigbm + HWC3)
BOARD_USE_DRM_HWCOMPOSER := true
BOARD_USES_MINIGBM := true
TARGET_USES_VULKAN := false

# Audio
BOARD_USES_ALSA := true
USE_XML_AUDIO_POLICY_CONF := 1

# Wi-Fi (cfg80211 / nl80211 over open CONNSYS; unset BOARD_WLAN_DEVICE uses AOSP libwifi-hal-fallback)
BOARD_WPA_SUPPLICANT_DRIVER := NL80211
WPA_SUPPLICANT_VERSION := VER_0_8_X
BOARD_HOSTAPD_DRIVER := NL80211

# VINTF (Mainline 6.18 kernel + AIDL HALs)
DEVICE_MANIFEST_FILE += device/meizu/common/vintf/manifest.xml

# SELinux (clean Android 15 vendor policy)
BOARD_VENDOR_SEPOLICY_DIRS += device/meizu/common/sepolicy

# AVB disabled for legacy Meizu LK bootloaders
BOARD_AVB_ENABLE := false
