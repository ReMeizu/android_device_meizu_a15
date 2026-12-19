# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M5c (m5c)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m5c/device.mk)

PRODUCT_NAME := lineage_m5c
PRODUCT_DEVICE := m5c
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M5c
PRODUCT_GMS_CLIENTID_BASE := android-meizu
