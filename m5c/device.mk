# SPDX-License-Identifier: Apache-2.0
# Device configuration for Meizu M5c (m5c)

$(call inherit-product, device/meizu/common/device-common.mk)

PRODUCT_AAPT_CONFIG := normal
PRODUCT_AAPT_PREF_CONFIG := xhdpi

PRODUCT_VENDOR_PROPERTIES += \
    ro.sf.lcd_density=320 \
    ro.vendor.remeizu.device=m5c \
    ro.vendor.remeizu.soc=mt6737m
