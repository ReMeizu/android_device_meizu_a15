# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M3 Note (M681) (m681)

# 64-bit-only inheritance MUST precede core_minimal/full_base
$(call inherit-product, $(SRC_TARGET_DIR)/product/core_64_bit_only.mk)
$(call inherit-product, $(SRC_TARGET_DIR)/product/full_base_telephony.mk)
$(call inherit-product, vendor/lineage/config/common_mini_phone.mk)

# Device config
$(call inherit-product, device/meizu/m681/device.mk)

PRODUCT_NAME := lineage_m681
PRODUCT_DEVICE := m681
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M3 Note (M681)
PRODUCT_GMS_CLIENTID_BASE := android-meizu
