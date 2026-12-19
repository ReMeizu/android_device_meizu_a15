# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M6T (m6t)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m6t/device.mk)

PRODUCT_NAME := lineage_m6t
PRODUCT_DEVICE := m6t
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M6T
PRODUCT_GMS_CLIENTID_BASE := android-meizu
