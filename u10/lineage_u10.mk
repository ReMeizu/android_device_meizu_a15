# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu U10 (u10)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/u10/device.mk)

PRODUCT_NAME := lineage_u10
PRODUCT_DEVICE := u10
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu U10
PRODUCT_GMS_CLIENTID_BASE := android-meizu
