# SPDX-License-Identifier: Apache-2.0
# Expand the selected profile before Make reads the next product.
include device/meizu/common/boards.mk
REMEIZU_PRODUCT_PROFILE := $(or $(REMEIZU_PROFILE_$(REMEIZU_PRODUCT)),$(REMEIZU_DRAFT_$(REMEIZU_PRODUCT)))
ifeq ($(REMEIZU_PRODUCT_PROFILE),)
$(error Missing Meizu product profile for $(REMEIZU_PRODUCT))
endif
$(call inherit-product, device/meizu/common/device-common.mk)

REMEIZU_DPI := $(word 5,$(REMEIZU_PRODUCT_PROFILE))
ifeq ($(REMEIZU_DPI),320)
PRODUCT_AAPT_PREF_CONFIG := xhdpi
else ifeq ($(REMEIZU_DPI),480)
PRODUCT_AAPT_PREF_CONFIG := xxhdpi
else
$(error Unsupported display density for $(REMEIZU_PRODUCT))
endif

PRODUCT_VENDOR_PROPERTIES += ro.sf.lcd_density=$(REMEIZU_DPI)
ifeq ($(word 6,$(REMEIZU_PRODUCT_PROFILE)),180)
PRODUCT_VENDOR_PROPERTIES += \
    ro.sf.hwrotation=180 \
    ro.surface_flinger.primary_display_orientation=ORIENTATION_180
else ifneq ($(word 6,$(REMEIZU_PRODUCT_PROFILE)),0)
$(error Unsupported panel rotation for $(REMEIZU_PRODUCT))
endif
PRODUCT_VENDOR_PROPERTIES := $(PRODUCT_VENDOR_PROPERTIES) \
    ro.vendor.remeizu.device=$(REMEIZU_PRODUCT) \
    ro.vendor.remeizu.soc=$(word 2,$(REMEIZU_PRODUCT_PROFILE))
