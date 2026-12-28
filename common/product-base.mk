# SPDX-License-Identifier: Apache-2.0

# 64-bit-only inheritance MUST precede core_minimal/full_base
$(call inherit-product, $(SRC_TARGET_DIR)/product/core_64_bit_only.mk)
$(call inherit-product, $(SRC_TARGET_DIR)/product/full_base_telephony.mk)
$(call inherit-product, vendor/lineage/config/common_mini_phone.mk)

PRODUCT_MANUFACTURER := Meizu
PRODUCT_BRAND := Meizu
PRODUCT_GMS_CLIENTID_BASE := android-meizu
