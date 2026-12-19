# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M3s (m3s)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m3s/device.mk)

PRODUCT_NAME := lineage_m3s
PRODUCT_DEVICE := m3s
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M3s
PRODUCT_GMS_CLIENTID_BASE := android-meizu
