# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M5s (m5s)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m5s/device.mk)

PRODUCT_NAME := lineage_m5s
PRODUCT_DEVICE := m5s
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M5s
PRODUCT_GMS_CLIENTID_BASE := android-meizu
