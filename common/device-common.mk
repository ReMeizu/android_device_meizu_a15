# SPDX-License-Identifier: Apache-2.0
# Common product config for ReMeizu Android 15 (LineageOS 22.2) on Linux 6.18

PRODUCT_AAPT_CONFIG := normal
PRODUCT_SHIPPING_API_LEVEL := 34
PRODUCT_ENFORCE_VINTF_MANIFEST := true
PRODUCT_OTA_ENFORCE_VINTF_KERNEL_REQUIREMENTS := false
PRODUCT_USE_DYNAMIC_PARTITIONS := false

# HALs and daemons built from device/meizu/hardware/remeizu
PRODUCT_PACKAGES += \
    remeizu_connsys_init \
    remeizu_ccci_fsd \
    audio.primary.remeizu_open \
    libremeizu_at_ril \
    camera.remeizu_open \
    sensors.remeizu_open \
    gps.remeizu_open \
    lights.remeizu_open \
    vibrator.remeizu_open \
    thermal.remeizu_open

# Open-source Android 15 Graphics (DRM HWC3 + minigbm allocator/mapper)
PRODUCT_PACKAGES += \
    libgbm \
    gralloc.minigbm \
    android.hardware.graphics.allocator-service.minigbm \
    mapper.minigbm \
    android.hardware.composer.hwc3-service.drm

# Open-source Android 15 Default AIDL HAL services
PRODUCT_PACKAGES += \
    android.hardware.health-service.example \
    android.hardware.health-service.example_recovery \
    android.hardware.lights-service.example \
    android.hardware.power-service.example \
    com.android.hardware.thermal \
    android.hardware.usb-service.example \
    android.hardware.vibrator-service.example \
    com.android.hardware.gatekeeper.nonsecure \
    android.hardware.security.keymint-service.nonsecure

# Standard AOSP Wi-Fi / Bluetooth / Audio utilities
PRODUCT_PACKAGES += \
    wpa_supplicant \
    hostapd \
    wificond

# Init, fstab, ueventd, audio/media configs
PRODUCT_COPY_FILES += \
    device/meizu/common/fstab.remeizu:$(TARGET_COPY_OUT_VENDOR)/etc/fstab.remeizu \
    device/meizu/common/fstab.remeizu:$(TARGET_COPY_OUT_RAMDISK)/fstab.remeizu \
    device/meizu/common/init.remeizu.rc:$(TARGET_COPY_OUT_VENDOR)/etc/init/init.remeizu.rc \
    device/meizu/common/ueventd.remeizu.rc:$(TARGET_COPY_OUT_VENDOR)/etc/ueventd.rc \
    device/meizu/common/audio/audio_policy_configuration.xml:$(TARGET_COPY_OUT_VENDOR)/etc/audio_policy_configuration.xml \
    frameworks/av/services/audiopolicy/config/audio_policy_volumes.xml:$(TARGET_COPY_OUT_VENDOR)/etc/audio_policy_volumes.xml \
    frameworks/av/services/audiopolicy/config/default_volume_tables.xml:$(TARGET_COPY_OUT_VENDOR)/etc/default_volume_tables.xml \
    frameworks/av/services/audiopolicy/config/r_submix_audio_policy_configuration.xml:$(TARGET_COPY_OUT_VENDOR)/etc/r_submix_audio_policy_configuration.xml \
    frameworks/av/services/audiopolicy/config/usb_audio_policy_configuration.xml:$(TARGET_COPY_OUT_VENDOR)/etc/usb_audio_policy_configuration.xml \
    frameworks/av/media/libeffects/data/audio_effects.xml:$(TARGET_COPY_OUT_VENDOR)/etc/audio_effects.xml \
    frameworks/av/media/libstagefright/data/media_codecs_google_audio.xml:$(TARGET_COPY_OUT_VENDOR)/etc/media_codecs_google_audio.xml \
    frameworks/av/media/libstagefright/data/media_codecs_google_video.xml:$(TARGET_COPY_OUT_VENDOR)/etc/media_codecs_google_video.xml

# Hardware feature permissions
PRODUCT_COPY_FILES += \
    frameworks/native/data/etc/android.hardware.wifi.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.wifi.xml \
    frameworks/native/data/etc/android.hardware.wifi.direct.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.wifi.direct.xml \
    frameworks/native/data/etc/android.hardware.bluetooth.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.bluetooth.xml \
    frameworks/native/data/etc/android.hardware.bluetooth_le.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.bluetooth_le.xml \
    frameworks/native/data/etc/android.hardware.location.gps.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.location.gps.xml \
    frameworks/native/data/etc/android.hardware.touchscreen.multitouch.jazzhand.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.touchscreen.multitouch.jazzhand.xml \
    frameworks/native/data/etc/android.hardware.usb.accessory.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.usb.accessory.xml \
    frameworks/native/data/etc/android.hardware.usb.host.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.usb.host.xml \
    frameworks/native/data/etc/android.hardware.telephony.gsm.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.telephony.gsm.xml \
    frameworks/native/data/etc/android.hardware.sensor.accelerometer.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.sensor.accelerometer.xml \
    frameworks/native/data/etc/android.hardware.sensor.light.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.sensor.light.xml \
    frameworks/native/data/etc/android.hardware.sensor.proximity.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.sensor.proximity.xml

# Vendor properties for Linux 6.18 + open HAL stack
PRODUCT_VENDOR_PROPERTIES += \
    ro.hardware.gralloc=minigbm \
    ro.hardware.hwcomposer=drm \
    ro.hardware.audio.primary=remeizu_open \
    ro.hardware.camera=remeizu_open \
    ro.hardware.sensors=remeizu_open \
    ro.hardware.gps=remeizu_open \
    ro.hardware.lights=remeizu_open \
    ro.hardware.vibrator=remeizu_open \
    ro.hardware.thermal=remeizu_open \
    wifi.interface=wlan0 \
    ro.vendor.remeizu.kernel=6.18-mainline \
    ro.vendor.remeizu.stack=open-source \
    ro.adb.secure=0 \
    persist.sys.usb.config=mtp,adb
