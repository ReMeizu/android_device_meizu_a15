# SPDX-License-Identifier: Apache-2.0
# Meizu MT6750 and MT6755 use the same Android boot platform.
# The board supplies its identity and panel orientation before this include.
$(call inherit-product, device/meizu/common/device-common.mk)

ifeq ($(REMEIZU_MT675X_SOC),mt6750)
PRODUCT_AAPT_PREF_CONFIG := xhdpi
PRODUCT_VENDOR_PROPERTIES += ro.sf.lcd_density=320
else ifeq ($(REMEIZU_MT675X_SOC),mt6755)
PRODUCT_AAPT_PREF_CONFIG := xxhdpi
PRODUCT_VENDOR_PROPERTIES += ro.sf.lcd_density=480
else
$(error Missing or unsupported Meizu MT675x SoC)
endif

ifeq ($(REMEIZU_MT675X_ROTATION),180)
PRODUCT_VENDOR_PROPERTIES += \
    ro.sf.hwrotation=180 \
    ro.surface_flinger.primary_display_orientation=ORIENTATION_180
else ifneq ($(REMEIZU_MT675X_ROTATION),0)
$(error Set REMEIZU_MT675X_ROTATION to 0 or 180 for this panel)
endif

# Expand the board variables now so later product includes cannot replace them.
PRODUCT_VENDOR_PROPERTIES := $(PRODUCT_VENDOR_PROPERTIES) \
    ro.vendor.remeizu.device=$(REMEIZU_MT675X_BOARD) \
    ro.vendor.remeizu.soc=$(REMEIZU_MT675X_SOC)
