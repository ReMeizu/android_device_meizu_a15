# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu MX6 (m95)

# 64-bit-only inheritance MUST precede core_minimal/full_base
$(call inherit-product, $(SRC_TARGET_DIR)/product/core_64_bit_only.mk)
$(call inherit-product, $(SRC_TARGET_DIR)/product/full_base_telephony.mk)
$(call inherit-product, vendor/lineage/config/common_mini_phone.mk)

# Device config
$(call inherit-product, device/meizu/m95/device.mk)

PRODUCT_NAME := lineage_m95
PRODUCT_DEVICE := m95
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu MX6
PRODUCT_GMS_CLIENTID_BASE := android-meizu
