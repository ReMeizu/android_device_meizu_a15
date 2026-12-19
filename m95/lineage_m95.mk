# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu MX6 (m95)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m95/device.mk)

PRODUCT_NAME := lineage_m95
PRODUCT_DEVICE := m95
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu MX6
PRODUCT_GMS_CLIENTID_BASE := android-meizu
