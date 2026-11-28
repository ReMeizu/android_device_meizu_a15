/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_hal_abi.h - Minimal self-contained Android libhardware base ABI
 *
 * Binary-compatible with AOSP hardware/libhardware/include/hardware/hardware.h
 * across Android 9..17 (aarch64 / arm). Keeps HAL modules buildable both inside
 * AOSP Soong (Android.bp) and via the standalone NDK Makefile.
 */
#ifndef REMEIZU_HAL_ABI_H
#define REMEIZU_HAL_ABI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAKE_TAG_CONSTANT(A, B, C, D) \
    ((((uint32_t)(A)) << 24) | (((uint32_t)(B)) << 16) | (((uint32_t)(C)) << 8) | ((uint32_t)(D)))

#define HARDWARE_MODULE_TAG MAKE_TAG_CONSTANT('H', 'W', 'M', 'T')
#define HARDWARE_DEVICE_TAG MAKE_TAG_CONSTANT('H', 'W', 'D', 'T')

#define HARDWARE_MAKE_API_VERSION(maj, min) \
    ((uint16_t)((((maj) & 0xffU) << 8) | ((min) & 0xffU)))

#define HARDWARE_MAKE_API_VERSION_2(maj, min, hdr) \
    ((((uint32_t)(maj) & 0xffU) << 24) | (((uint32_t)(min) & 0xffU) << 16) | ((uint32_t)(hdr) & 0xffffU))

#define HARDWARE_HAL_API_VERSION HARDWARE_MAKE_API_VERSION(1, 0)
#define HARDWARE_MODULE_API_VERSION(maj, min) HARDWARE_MAKE_API_VERSION(maj, min)
#define HARDWARE_DEVICE_API_VERSION(maj, min) ((uint32_t)HARDWARE_MAKE_API_VERSION(maj, min))
#define HARDWARE_DEVICE_API_VERSION_2(maj, min, hdr) HARDWARE_MAKE_API_VERSION_2(maj, min, hdr)

#define HAL_MODULE_INFO_SYM        HMI
#define HAL_MODULE_INFO_SYM_AS_STR "HMI"

struct hw_module_t;
struct hw_module_methods_t;
struct hw_device_t;

typedef struct hw_module_methods_t {
    int (*open)(const struct hw_module_t *module, const char *id,
                struct hw_device_t **device);
} hw_module_methods_t;

typedef struct hw_module_t {
    uint32_t tag;
    uint16_t module_api_version;
    uint16_t hal_api_version;
    const char *id;
    const char *name;
    const char *author;
    struct hw_module_methods_t *methods;
    void *dso;
#ifdef __LP64__
    uint64_t reserved[32 - 7];
#else
    uint32_t reserved[32 - 7];
#endif
} hw_module_t;

typedef struct hw_device_t {
    uint32_t tag;
    uint32_t version;
    struct hw_module_t *module;
#ifdef __LP64__
    uint64_t reserved[12];
#else
    uint32_t reserved[12];
#endif
    int (*close)(struct hw_device_t *device);
} hw_device_t;

#ifdef __cplusplus
}
#endif

#endif /* REMEIZU_HAL_ABI_H */
