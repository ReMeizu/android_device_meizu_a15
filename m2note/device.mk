# SPDX-License-Identifier: Apache-2.0
# Device configuration for Meizu M2 Note (m2note)

$(call inherit-product, device/meizu/common/device-common.mk)

PRODUCT_AAPT_CONFIG := normal
PRODUCT_AAPT_PREF_CONFIG := xxhdpi

PRODUCT_VENDOR_PROPERTIES += \
    ro.sf.lcd_density=480 \
    ro.vendor.remeizu.device=m2note \
    ro.vendor.remeizu.soc=mt6753
