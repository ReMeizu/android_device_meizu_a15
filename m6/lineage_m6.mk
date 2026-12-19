# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M6 (m6)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m6/device.mk)

PRODUCT_NAME := lineage_m6
PRODUCT_DEVICE := m6
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M6
PRODUCT_GMS_CLIENTID_BASE := android-meizu
