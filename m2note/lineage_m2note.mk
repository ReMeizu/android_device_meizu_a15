# SPDX-License-Identifier: Apache-2.0
# LineageOS 22.2 (Android 15) product makefile for Meizu M2 Note (m2note)

include device/meizu/common/product-base.mk
$(call inherit-product, device/meizu/m2note/device.mk)

PRODUCT_NAME := lineage_m2note
PRODUCT_DEVICE := m2note
PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_MODEL := Meizu M2 Note
PRODUCT_GMS_CLIENTID_BASE := android-meizu
