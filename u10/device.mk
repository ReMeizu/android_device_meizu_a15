# SPDX-License-Identifier: Apache-2.0
# Device configuration for Meizu U10 (u10)

$(call inherit-product, device/meizu/common/device-common.mk)

PRODUCT_AAPT_CONFIG := normal
PRODUCT_AAPT_PREF_CONFIG := xhdpi

PRODUCT_VENDOR_PROPERTIES += \
    ro.sf.lcd_density=320 \
    ro.vendor.remeizu.device=u10 \
    ro.vendor.remeizu.soc=mt6750
