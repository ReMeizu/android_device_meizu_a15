/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * lights_vibrator_thermal_remeizu.c - Open-Source Linux 6.18 Sysfs & Input HALs
 *
 * Builds three standard Android libhardware shared modules from one clean source:
 *   1. -DREMEIZU_HAL_LIGHTS   -> lights.remeizu_open.so
 *      Drives /sys/class/backlight and /sys/class/leds (RGB + timed blink)
 *   2. -DREMEIZU_HAL_VIBRATOR -> vibrator.remeizu_open.so
 *      Drives Linux input force-feedback (/dev/input/event* FF_RUMBLE) with
 *      fallback to /sys/class/leds/vibrator and /sys/class/timed_output/vibrator
 *   3. -DREMEIZU_HAL_THERMAL  -> thermal.remeizu_open.so
 *      Reads /sys/class/thermal/thermal_zone*, /proc/stat, and cooling_device*
 */

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <float.h>
#include <limits.h>
#include <linux/input.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "remeizu_hal_abi.h"

#if !defined(REMEIZU_HAL_LIGHTS) && !defined(REMEIZU_HAL_VIBRATOR) && !defined(REMEIZU_HAL_THERMAL)
#define REMEIZU_HAL_LIGHTS 1
#endif

#ifndef REMEIZU_SYSFS_ROOT
#define REMEIZU_SYSFS_ROOT ""
#endif
#ifndef REMEIZU_DEV_INPUT_DIR
#define REMEIZU_DEV_INPUT_DIR "/dev/input"
#endif
#ifndef REMEIZU_PROC_STAT_PATH
#define REMEIZU_PROC_STAT_PATH "/proc/stat"
#endif

#ifdef __LP64__
_Static_assert(sizeof(hw_module_t) == 248, "libhardware module size");
_Static_assert(sizeof(hw_device_t) == 120, "libhardware device size");
_Static_assert(offsetof(hw_device_t, close) == 112, "libhardware close offset");
#endif

/* ============================================================================
 * Shared Sysfs Helpers
 * ============================================================================ */
static bool sysfs_read_str(const char *path, char *buf, size_t sz) {
    if (!path || !buf || sz < 2U) {
        return false;
    }
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    ssize_t n;
    do {
        n = read(fd, buf, sz - 1U);
    } while (n < 0 && errno == EINTR);
    close(fd);
    if (n <= 0) {
        return false;
    }
    buf[n] = '\0';
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' ||
                     buf[n - 1] == ' ' || buf[n - 1] == '\t')) {
        buf[--n] = '\0';
    }
    return n > 0;
}

static bool sysfs_read_int_strict(const char *path, int *out) {
    if (!out) {
        return false;
    }
    char buf[32];
    if (!sysfs_read_str(path, buf, sizeof(buf))) {
        return false;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(buf, &end, 10);
    if (!end || end == buf || errno == ERANGE || v < INT_MIN || v > INT_MAX) {
        return false;
    }
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
        end++;
    }
    if (*end != '\0') {
        return false;
    }
    *out = (int)v;
    return true;
}

static int sysfs_read_int(const char *path, int fallback) {
    int v = fallback;
    if (!sysfs_read_int_strict(path, &v)) {
        return fallback;
    }
    return v;
}

#if defined(REMEIZU_HAL_LIGHTS) || defined(REMEIZU_HAL_VIBRATOR)
static int write_all_fd(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0U;
    while (off < len) {
        ssize_t n = write(fd, p + off, len - off);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -(errno ? errno : EIO);
        }
        if (n == 0) {
            return -EIO;
        }
        off += (size_t)n;
    }
    return 0;
}

static int sysfs_write_str(const char *path, const char *str) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return -(errno ? errno : EIO);
    }
    int rc = write_all_fd(fd, str, strlen(str));
    close(fd);
    return rc;
}

static int sysfs_write_int(const char *path, int val) {
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%d\n", val);
    if (len <= 0 || (size_t)len >= sizeof(buf)) {
        return -EINVAL;
    }
    return sysfs_write_str(path, buf);
}
#endif

#if defined(REMEIZU_HAL_VIBRATOR)
static int sysfs_write_uint(const char *path, unsigned int val) {
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%u\n", val);
    if (len <= 0 || (size_t)len >= sizeof(buf)) {
        return -EINVAL;
    }
    return sysfs_write_str(path, buf);
}
#endif

/* ============================================================================
 * 1. LIGHTS HAL (lights.remeizu_open.so)
 * ============================================================================ */
#if defined(REMEIZU_HAL_LIGHTS)

#define LIGHTS_HARDWARE_MODULE_ID       "lights"
#define LIGHTS_HEADER_VERSION           1
#define LIGHTS_DEVICE_API_VERSION_2_0   HARDWARE_DEVICE_API_VERSION_2(2, 0, LIGHTS_HEADER_VERSION)

#define LIGHT_ID_BACKLIGHT              "backlight"
#define LIGHT_ID_KEYBOARD               "keyboard"
#define LIGHT_ID_BUTTONS                "buttons"
#define LIGHT_ID_BATTERY                "battery"
#define LIGHT_ID_NOTIFICATIONS          "notifications"
#define LIGHT_ID_ATTENTION              "attention"

#define LIGHT_FLASH_NONE                0
#define LIGHT_FLASH_TIMED               1
#define LIGHT_FLASH_HARDWARE            2

#define BRIGHTNESS_MODE_LOW_PERSISTENCE 2

struct light_state_t {
    unsigned int color;
    int flashMode;
    int flashOnMS;
    int flashOffMS;
    int brightnessMode;
};

struct light_device_t {
    struct hw_device_t common;
    int (*set_light)(struct light_device_t *dev, struct light_state_t const *state);
};

#ifdef __LP64__
_Static_assert(sizeof(struct light_state_t) == 20, "light_state_t size");
_Static_assert(sizeof(struct light_device_t) == 128, "light_device_t size");
_Static_assert(offsetof(struct light_device_t, set_light) == 120, "light_device_t set_light");
#endif

static pthread_mutex_t g_lights_lock = PTHREAD_MUTEX_INITIALIZER;
static char g_backlight_br[384] = {0};
static char g_backlight_max[384] = {0};

static unsigned int rgb_to_brightness(unsigned int color) {
    unsigned int r = (color >> 16) & 0xffU;
    unsigned int g = (color >> 8) & 0xffU;
    unsigned int b = color & 0xffU;
    return ((77U * r) + (150U * g) + (29U * b)) >> 8;
}

static int scale_brightness(unsigned int level, int max_br) {
    if (max_br <= 0) {
        max_br = 255;
    }
    if (level == 0U) {
        return 0;
    }
    uint64_t scaled = ((uint64_t)level * (uint64_t)max_br + 127ULL) / 255ULL;
    if (scaled == 0ULL) {
        scaled = 1ULL;
    }
    if (scaled > (uint64_t)max_br) {
        scaled = (uint64_t)max_br;
    }
    return (int)scaled;
}

static bool discover_backlight_locked(void) {
    if (g_backlight_br[0] != '\0') {
        if (access(g_backlight_br, F_OK) == 0) {
            return true;
        }
        g_backlight_br[0] = '\0';
        g_backlight_max[0] = '\0';
    }
    char bl_dir[256];
    int dn = snprintf(bl_dir, sizeof(bl_dir), "%s/sys/class/backlight", REMEIZU_SYSFS_ROOT);
    if (dn > 0 && (size_t)dn < sizeof(bl_dir)) {
        DIR *dir = opendir(bl_dir);
        if (dir) {
            struct dirent *de;
            while ((de = readdir(dir)) != NULL) {
                if (de->d_name[0] == '.') {
                    continue;
                }
                char br_path[384];
                char max_path[384];
                int n1 = snprintf(br_path, sizeof(br_path), "%s/%s/brightness", bl_dir, de->d_name);
                int n2 = snprintf(max_path, sizeof(max_path),
                                  "%s/%s/max_brightness", bl_dir, de->d_name);
                if (n1 > 0 && (size_t)n1 < sizeof(br_path) &&
                    n2 > 0 && (size_t)n2 < sizeof(max_path) &&
                    access(br_path, F_OK) == 0) {
                    memcpy(g_backlight_br, br_path, (size_t)n1 + 1U);
                    memcpy(g_backlight_max, max_path, (size_t)n2 + 1U);
                    closedir(dir);
                    return true;
                }
            }
            closedir(dir);
        }
    }
    char fb_br[384];
    char fb_max[384];
    int n1 = snprintf(fb_br, sizeof(fb_br),
                      "%s/sys/class/leds/lcd-backlight/brightness", REMEIZU_SYSFS_ROOT);
    int n2 = snprintf(fb_max, sizeof(fb_max),
                      "%s/sys/class/leds/lcd-backlight/max_brightness", REMEIZU_SYSFS_ROOT);
    if (n1 > 0 && (size_t)n1 < sizeof(fb_br) && n2 > 0 && (size_t)n2 < sizeof(fb_max) &&
        access(fb_br, F_OK) == 0) {
        memcpy(g_backlight_br, fb_br, (size_t)n1 + 1U);
        memcpy(g_backlight_max, fb_max, (size_t)n2 + 1U);
        return true;
    }
    return false;
}

static int set_led_channel(const char *led_name, unsigned int level,
                           int flash_mode, int on_ms, int off_ms) {
    char base[256];
    char path[384];
    int bn = snprintf(base, sizeof(base), "%s/sys/class/leds/%s", REMEIZU_SYSFS_ROOT, led_name);
    if (bn <= 0 || (size_t)bn >= sizeof(base)) {
        return -ENAMETOOLONG;
    }
    int pn = snprintf(path, sizeof(path), "%s/brightness", base);
    if (pn <= 0 || (size_t)pn >= sizeof(path)) {
        return -ENAMETOOLONG;
    }
    if (access(path, F_OK) != 0) {
        return -ENOENT;
    }

    char max_path[384];
    int max_br = 255;
    int mn = snprintf(max_path, sizeof(max_path), "%s/max_brightness", base);
    if (mn > 0 && (size_t)mn < sizeof(max_path)) {
        max_br = sysfs_read_int(max_path, 255);
    }
    int scaled = scale_brightness(level, max_br);

    char trig_path[384];
    int tn = snprintf(trig_path, sizeof(trig_path), "%s/trigger", base);
    if (tn > 0 && (size_t)tn < sizeof(trig_path)) {
        if ((flash_mode == LIGHT_FLASH_TIMED || flash_mode == LIGHT_FLASH_HARDWARE) &&
            scaled > 0 && on_ms > 0 && off_ms > 0) {
            int trc = sysfs_write_str(trig_path, "timer\n");
            if (trc != 0 && trc != -ENOENT) {
                return trc;
            }
            if (trc == 0) {
                if (snprintf(path, sizeof(path), "%s/delay_on", base) < (int)sizeof(path)) {
                    int drc = sysfs_write_int(path, on_ms);
                    if (drc != 0 && drc != -ENOENT) {
                        return drc;
                    }
                }
                if (snprintf(path, sizeof(path), "%s/delay_off", base) < (int)sizeof(path)) {
                    int drc = sysfs_write_int(path, off_ms);
                    if (drc != 0 && drc != -ENOENT) {
                        return drc;
                    }
                }
            }
        } else {
            int trc = sysfs_write_str(trig_path, "none\n");
            if (trc != 0 && trc != -ENOENT) {
                return trc;
            }
        }
    }

    (void)snprintf(path, sizeof(path), "%s/brightness", base);
    return sysfs_write_int(path, scaled);
}

static int set_light_backlight(struct light_device_t *dev, struct light_state_t const *state) {
    if (!dev || !state) {
        return -EINVAL;
    }
    if (state->brightnessMode == BRIGHTNESS_MODE_LOW_PERSISTENCE) {
        return -ENOSYS;
    }
    pthread_mutex_lock(&g_lights_lock);
    if (!discover_backlight_locked()) {
        pthread_mutex_unlock(&g_lights_lock);
        return -ENOENT;
    }
    unsigned int br8 = rgb_to_brightness(state->color);
    int max_br = sysfs_read_int(g_backlight_max, 255);
    int scaled = scale_brightness(br8, max_br);
    int rc = sysfs_write_int(g_backlight_br, scaled);
    if (rc == -ENOENT) {
        g_backlight_br[0] = '\0';
        g_backlight_max[0] = '\0';
    }
    pthread_mutex_unlock(&g_lights_lock);
    return rc;
}

static int set_light_buttons(struct light_device_t *dev, struct light_state_t const *state) {
    if (!dev || !state) {
        return -EINVAL;
    }
    unsigned int br = rgb_to_brightness(state->color);
    pthread_mutex_lock(&g_lights_lock);
    int rc = set_led_channel("button-backlight", br, LIGHT_FLASH_NONE, 0, 0);
    if (rc == -ENOENT) {
        rc = set_led_channel("keyboard-backlight", br, LIGHT_FLASH_NONE, 0, 0);
    }
    pthread_mutex_unlock(&g_lights_lock);
    return rc;
}

static int set_light_rgb(struct light_device_t *dev, struct light_state_t const *state) {
    if (!dev || !state) {
        return -EINVAL;
    }
    unsigned int r = (state->color >> 16) & 0xffU;
    unsigned int g = (state->color >> 8) & 0xffU;
    unsigned int b = state->color & 0xffU;
    unsigned int luma = rgb_to_brightness(state->color);

    pthread_mutex_lock(&g_lights_lock);
    int rc_r = set_led_channel("red", r, state->flashMode, state->flashOnMS, state->flashOffMS);
    int rc_g = set_led_channel("green", g, state->flashMode, state->flashOnMS, state->flashOffMS);
    int rc_b = set_led_channel("blue", b, state->flashMode, state->flashOnMS, state->flashOffMS);
    int rc = 0;
    if (rc_r != 0 && rc_r != -ENOENT) {
        rc = rc_r;
    } else if (rc_g != 0 && rc_g != -ENOENT) {
        rc = rc_g;
    } else if (rc_b != 0 && rc_b != -ENOENT) {
        rc = rc_b;
    } else if (rc_r == -ENOENT && rc_g == -ENOENT && rc_b == -ENOENT) {
        /* Single monochrome notification LED fallback (e.g. Meizu mBack white LED) */
        rc = set_led_channel("white", luma, state->flashMode,
                             state->flashOnMS, state->flashOffMS);
        if (rc == -ENOENT) {
            rc = set_led_channel("mx-led", luma, state->flashMode,
                                 state->flashOnMS, state->flashOffMS);
        }
    }
    pthread_mutex_unlock(&g_lights_lock);
    return rc;
}

static int lights_close(hw_device_t *dev) {
    if (!dev) {
        return -EINVAL;
    }
    free(dev);
    return 0;
}

static int lights_open(const hw_module_t *module, const char *name, hw_device_t **device) {
    if (!module || !name || !device) {
        return -EINVAL;
    }

    int (*set_fn)(struct light_device_t *, struct light_state_t const *) = NULL;
    if (strcmp(name, LIGHT_ID_BACKLIGHT) == 0) {
        set_fn = set_light_backlight;
    } else if (strcmp(name, LIGHT_ID_BUTTONS) == 0 || strcmp(name, LIGHT_ID_KEYBOARD) == 0) {
        set_fn = set_light_buttons;
    } else if (strcmp(name, LIGHT_ID_BATTERY) == 0 ||
               strcmp(name, LIGHT_ID_NOTIFICATIONS) == 0 ||
               strcmp(name, LIGHT_ID_ATTENTION) == 0) {
        set_fn = set_light_rgb;
    } else {
        return -EINVAL;
    }

    struct light_device_t *dev = calloc(1, sizeof(*dev));
    if (!dev) {
        return -ENOMEM;
    }
    dev->common.tag     = HARDWARE_DEVICE_TAG;
    dev->common.version = LIGHTS_DEVICE_API_VERSION_2_0;
    dev->common.module  = (hw_module_t *)module;
    dev->common.close   = lights_close;
    dev->set_light      = set_fn;

    *device = &dev->common;
    return 0;
}

static struct hw_module_methods_t g_lights_methods = {
    .open = lights_open,
};

__attribute__((visibility("default")))
struct hw_module_t HAL_MODULE_INFO_SYM = {
    .tag                = HARDWARE_MODULE_TAG,
    .module_api_version = HARDWARE_MODULE_API_VERSION(1, 0),
    .hal_api_version    = HARDWARE_HAL_API_VERSION,
    .id                 = LIGHTS_HARDWARE_MODULE_ID,
    .name               = "ReMeizu Open-Source Sysfs Lights HAL",
    .author             = "ReMeizu Open Source Project",
    .methods            = &g_lights_methods,
};

_Static_assert(sizeof(HMI) == sizeof(hw_module_t), "missing lights HMI");

#endif /* REMEIZU_HAL_LIGHTS */

/* ============================================================================
 * 2. VIBRATOR HAL (vibrator.remeizu_open.so)
 * ============================================================================ */
#if defined(REMEIZU_HAL_VIBRATOR)

#define VIBRATOR_HARDWARE_MODULE_ID "vibrator"
#define VIBRATOR_DEVICE_ID_MAIN     "main_vibrator"
#define VIBRATOR_API_VERSION        HARDWARE_MODULE_API_VERSION(1, 0)

typedef struct vibrator_device {
    struct hw_device_t common;
    int (*vibrator_on)(struct vibrator_device *vibradev, unsigned int timeout_ms);
    int (*vibrator_off)(struct vibrator_device *vibradev);
} vibrator_device_t;

#ifdef __LP64__
_Static_assert(sizeof(vibrator_device_t) == 136, "vibrator_device_t size");
_Static_assert(offsetof(vibrator_device_t, vibrator_on) == 120, "vibrator_on offset");
_Static_assert(offsetof(vibrator_device_t, vibrator_off) == 128, "vibrator_off offset");
#endif

enum vib_backend {
    VIB_BACKEND_NONE = 0,
    VIB_BACKEND_INPUT_FF,
    VIB_BACKEND_LED_TIMED,
    VIB_BACKEND_TIMED_OUTPUT,
};

struct remeizu_vibrator_device {
    vibrator_device_t base;
    pthread_mutex_t   lock;
    enum vib_backend  backend;
    int               ff_fd;
    int               ff_effect_id;
};

static bool test_bit_u8(const uint8_t *bits, unsigned int bit) {
    return (bits[bit / 8U] & (1U << (bit % 8U))) != 0U;
}

static int find_ff_input_device(void) {
    DIR *dir = opendir(REMEIZU_DEV_INPUT_DIR);
    if (!dir) {
        return -1;
    }

    int found_fd = -1;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (strncmp(de->d_name, "event", 5) != 0 || !isdigit((unsigned char)de->d_name[5])) {
            continue;
        }
        char path[320];
        int n = snprintf(path, sizeof(path), "%s/%s", REMEIZU_DEV_INPUT_DIR, de->d_name);
        if (n <= 0 || (size_t)n >= sizeof(path)) {
            continue;
        }
        int fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) {
            continue;
        }

        uint8_t ev_bits[(EV_MAX / 8) + 1] = {0};
        uint8_t ff_bits[(FF_MAX / 8) + 1] = {0};
        if (ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits) >= 0 &&
            test_bit_u8(ev_bits, EV_FF) &&
            ioctl(fd, EVIOCGBIT(EV_FF, sizeof(ff_bits)), ff_bits) >= 0 &&
            test_bit_u8(ff_bits, FF_RUMBLE)) {
            found_fd = fd;
            break;
        }
        close(fd);
    }

    closedir(dir);
    return found_fd;
}

static int vib_ff_stop_locked(struct remeizu_vibrator_device *vdev) {
    if (vdev->ff_fd < 0) {
        return -ENODEV;
    }
    if (vdev->ff_effect_id < 0) {
        return 0;
    }
    int effect_id = vdev->ff_effect_id;
    struct input_event play;
    memset(&play, 0, sizeof(play));
    play.type = EV_FF;
    play.code = (uint16_t)effect_id;
    play.value = 0;

    int rc = write_all_fd(vdev->ff_fd, &play, sizeof(play));
    if (ioctl(vdev->ff_fd, EVIOCRMFF, effect_id) < 0) {
        int rm_err = -(errno ? errno : EIO);
        if (rc == 0) {
            rc = rm_err;
        }
    }
    vdev->ff_effect_id = -1;
    return rc;
}

static int vib_led_off_locked(void) {
    char act_path[256];
    char br_path[256];
    (void)snprintf(act_path, sizeof(act_path), "%s/sys/class/leds/vibrator/activate",
                   REMEIZU_SYSFS_ROOT);
    (void)snprintf(br_path, sizeof(br_path), "%s/sys/class/leds/vibrator/brightness",
                   REMEIZU_SYSFS_ROOT);
    if (access(act_path, W_OK) == 0) {
        return sysfs_write_int(act_path, 0);
    }
    return sysfs_write_int(br_path, 0);
}

static int vib_on(struct vibrator_device *vibradev, unsigned int timeout_ms) {
    struct remeizu_vibrator_device *vdev = (struct remeizu_vibrator_device *)vibradev;
    if (!vdev) {
        return -EINVAL;
    }
    int rc = 0;

    pthread_mutex_lock(&vdev->lock);
    if (vdev->backend == VIB_BACKEND_INPUT_FF && vdev->ff_fd >= 0) {
        if (timeout_ms == 0U) {
            rc = vib_ff_stop_locked(vdev);
            pthread_mutex_unlock(&vdev->lock);
            return rc;
        }
        (void)vib_ff_stop_locked(vdev);

        struct ff_effect effect;
        memset(&effect, 0, sizeof(effect));
        effect.type = FF_RUMBLE;
        effect.id = -1;
        effect.u.rumble.strong_magnitude = 0xFFFFU;
        effect.u.rumble.weak_magnitude = 0xFFFFU;
        effect.replay.length = (timeout_ms > 0xFFFFU) ? 0xFFFFU : (uint16_t)timeout_ms;
        effect.replay.delay = 0;

        if (ioctl(vdev->ff_fd, EVIOCSFF, &effect) < 0) {
            rc = -(errno ? errno : EIO);
        } else {
            vdev->ff_effect_id = effect.id;
            struct input_event play;
            memset(&play, 0, sizeof(play));
            play.type = EV_FF;
            play.code = (uint16_t)effect.id;
            play.value = 1;
            rc = write_all_fd(vdev->ff_fd, &play, sizeof(play));
            if (rc != 0) {
                (void)ioctl(vdev->ff_fd, EVIOCRMFF, vdev->ff_effect_id);
                vdev->ff_effect_id = -1;
            }
        }
    } else if (vdev->backend == VIB_BACKEND_LED_TIMED) {
        char dur_path[256];
        char act_path[256];
        char max_path[256];
        char br_path[256];
        (void)snprintf(dur_path, sizeof(dur_path), "%s/sys/class/leds/vibrator/duration",
                       REMEIZU_SYSFS_ROOT);
        (void)snprintf(act_path, sizeof(act_path), "%s/sys/class/leds/vibrator/activate",
                       REMEIZU_SYSFS_ROOT);
        (void)snprintf(max_path, sizeof(max_path), "%s/sys/class/leds/vibrator/max_brightness",
                       REMEIZU_SYSFS_ROOT);
        (void)snprintf(br_path, sizeof(br_path), "%s/sys/class/leds/vibrator/brightness",
                       REMEIZU_SYSFS_ROOT);
        if (timeout_ms == 0U) {
            rc = vib_led_off_locked();
        } else if (access(dur_path, W_OK) == 0 && access(act_path, W_OK) == 0) {
            rc = sysfs_write_uint(dur_path, timeout_ms);
            if (rc == 0) {
                rc = sysfs_write_int(act_path, 1);
            }
        } else {
            int max_br = sysfs_read_int(max_path, 255);
            if (max_br <= 0) {
                max_br = 255;
            }
            rc = sysfs_write_int(br_path, max_br);
        }
    } else if (vdev->backend == VIB_BACKEND_TIMED_OUTPUT) {
        char en_path[256];
        (void)snprintf(en_path, sizeof(en_path), "%s/sys/class/timed_output/vibrator/enable",
                       REMEIZU_SYSFS_ROOT);
        rc = sysfs_write_uint(en_path, timeout_ms);
    } else {
        rc = -ENODEV;
    }
    pthread_mutex_unlock(&vdev->lock);
    return rc;
}

static int vib_off(struct vibrator_device *vibradev) {
    struct remeizu_vibrator_device *vdev = (struct remeizu_vibrator_device *)vibradev;
    if (!vdev) {
        return -EINVAL;
    }
    int rc = 0;

    pthread_mutex_lock(&vdev->lock);
    if (vdev->backend == VIB_BACKEND_INPUT_FF) {
        rc = vib_ff_stop_locked(vdev);
    } else if (vdev->backend == VIB_BACKEND_LED_TIMED) {
        rc = vib_led_off_locked();
    } else if (vdev->backend == VIB_BACKEND_TIMED_OUTPUT) {
        char en_path[256];
        (void)snprintf(en_path, sizeof(en_path), "%s/sys/class/timed_output/vibrator/enable",
                       REMEIZU_SYSFS_ROOT);
        rc = sysfs_write_int(en_path, 0);
    } else {
        rc = -ENODEV;
    }
    pthread_mutex_unlock(&vdev->lock);
    return rc;
}

static int vib_close(hw_device_t *dev) {
    struct remeizu_vibrator_device *vdev = (struct remeizu_vibrator_device *)dev;
    if (!vdev) {
        return -EINVAL;
    }
    (void)vib_off(&vdev->base);
    if (vdev->ff_fd >= 0) {
        close(vdev->ff_fd);
    }
    pthread_mutex_destroy(&vdev->lock);
    free(vdev);
    return 0;
}

static int vib_open(const hw_module_t *module, const char *id, hw_device_t **device) {
    if (!module || !id || !device || strcmp(id, VIBRATOR_DEVICE_ID_MAIN) != 0) {
        return -EINVAL;
    }

    struct remeizu_vibrator_device *vdev = calloc(1, sizeof(*vdev));
    if (!vdev) {
        return -ENOMEM;
    }

    int err = pthread_mutex_init(&vdev->lock, NULL);
    if (err != 0) {
        free(vdev);
        return -err;
    }
    vdev->ff_fd = find_ff_input_device();
    vdev->ff_effect_id = -1;

    char led_br[256];
    char led_act[256];
    char to_en[256];
    (void)snprintf(led_br, sizeof(led_br), "%s/sys/class/leds/vibrator/brightness",
                   REMEIZU_SYSFS_ROOT);
    (void)snprintf(led_act, sizeof(led_act), "%s/sys/class/leds/vibrator/activate",
                   REMEIZU_SYSFS_ROOT);
    (void)snprintf(to_en, sizeof(to_en), "%s/sys/class/timed_output/vibrator/enable",
                   REMEIZU_SYSFS_ROOT);

    if (vdev->ff_fd >= 0) {
        vdev->backend = VIB_BACKEND_INPUT_FF;
    } else if (access(led_br, F_OK) == 0 || access(led_act, F_OK) == 0) {
        vdev->backend = VIB_BACKEND_LED_TIMED;
    } else if (access(to_en, F_OK) == 0) {
        vdev->backend = VIB_BACKEND_TIMED_OUTPUT;
    } else {
        vdev->backend = VIB_BACKEND_NONE;
    }

    vdev->base.common.tag     = HARDWARE_DEVICE_TAG;
    vdev->base.common.version = VIBRATOR_API_VERSION;
    vdev->base.common.module  = (hw_module_t *)module;
    vdev->base.common.close   = vib_close;
    vdev->base.vibrator_on    = vib_on;
    vdev->base.vibrator_off   = vib_off;

    *device = &vdev->base.common;
    return 0;
}

static struct hw_module_methods_t g_vib_methods = {
    .open = vib_open,
};

__attribute__((visibility("default")))
struct hw_module_t HAL_MODULE_INFO_SYM = {
    .tag                = HARDWARE_MODULE_TAG,
    .module_api_version = VIBRATOR_API_VERSION,
    .hal_api_version    = HARDWARE_HAL_API_VERSION,
    .id                 = VIBRATOR_HARDWARE_MODULE_ID,
    .name               = "ReMeizu Open-Source Input-FF/Sysfs Vibrator HAL",
    .author             = "ReMeizu Open Source Project",
    .methods            = &g_vib_methods,
};

_Static_assert(sizeof(HMI) == sizeof(hw_module_t), "missing vibrator HMI");

#endif /* REMEIZU_HAL_VIBRATOR */

/* ============================================================================
 * 3. THERMAL HAL (thermal.remeizu_open.so)
 * ============================================================================ */
#if defined(REMEIZU_HAL_THERMAL)

#define THERMAL_HARDWARE_MODULE_API_VERSION_0_1 HARDWARE_MODULE_API_VERSION(0, 1)
#define THERMAL_HARDWARE_MODULE_ID              "thermal"
#define UNKNOWN_TEMPERATURE                     (-FLT_MAX)

enum temperature_type {
    DEVICE_TEMPERATURE_UNKNOWN = -1,
    DEVICE_TEMPERATURE_CPU     = 0,
    DEVICE_TEMPERATURE_GPU     = 1,
    DEVICE_TEMPERATURE_BATTERY = 2,
    DEVICE_TEMPERATURE_SKIN    = 3,
};

enum cooling_type {
    FAN_RPM = 0,
};

typedef struct {
    enum temperature_type type;
    const char *name;
    float current_value;
    float throttling_threshold;
    float shutdown_threshold;
    float vr_throttling_threshold;
} temperature_t;

typedef struct {
    enum cooling_type type;
    const char *name;
    float current_value;
} cooling_device_t;

typedef struct {
    const char *name;
    uint64_t active;
    uint64_t total;
    bool is_online;
} cpu_usage_t;

typedef struct thermal_module {
    struct hw_module_t common;
    ssize_t (*getTemperatures)(struct thermal_module *module, temperature_t *list, size_t size);
    ssize_t (*getCpuUsages)(struct thermal_module *module, cpu_usage_t *list);
    ssize_t (*getCoolingDevices)(struct thermal_module *module, cooling_device_t *list, size_t size);
} thermal_module_t;

#ifdef __LP64__
_Static_assert(sizeof(temperature_t) == 32, "temperature_t size");
_Static_assert(offsetof(temperature_t, name) == 8, "temperature_t name");
_Static_assert(offsetof(temperature_t, current_value) == 16, "temperature_t current_value");
_Static_assert(offsetof(temperature_t, vr_throttling_threshold) == 28, "temperature_t vr");
_Static_assert(sizeof(cooling_device_t) == 24, "cooling_device_t size");
_Static_assert(offsetof(cooling_device_t, current_value) == 16, "cooling_device_t value");
_Static_assert(sizeof(cpu_usage_t) == 32, "cpu_usage_t size");
_Static_assert(offsetof(cpu_usage_t, active) == 8, "cpu_usage_t active");
_Static_assert(offsetof(cpu_usage_t, total) == 16, "cpu_usage_t total");
_Static_assert(offsetof(cpu_usage_t, is_online) == 24, "cpu_usage_t is_online");
_Static_assert(sizeof(thermal_module_t) == 272, "thermal_module_t size");
_Static_assert(offsetof(thermal_module_t, getTemperatures) == 248, "getTemperatures offset");
_Static_assert(offsetof(thermal_module_t, getCpuUsages) == 256, "getCpuUsages offset");
_Static_assert(offsetof(thermal_module_t, getCoolingDevices) == 264, "getCoolingDevices offset");
#endif

#define REMEIZU_MAX_THERMAL_ZONES 32
#define REMEIZU_MAX_CPUS          16
#define REMEIZU_MAX_COOLING_DEVS  16

struct cached_thermal_zone {
    int                   zone_idx;
    char                  zone_dir[256];
    char                  name[80];
    enum temperature_type type;
    float                 throttle_c;
    float                 shutdown_c;
};

struct cached_cooling_dev {
    int  dev_idx;
    char dir[256];
    char name[80];
};

static pthread_mutex_t g_thermal_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_zones_scanned = false;
static size_t g_zone_count = 0;
static struct cached_thermal_zone g_zones[REMEIZU_MAX_THERMAL_ZONES];

static bool g_cooling_scanned = false;
static size_t g_cooling_count = 0;
static struct cached_cooling_dev g_cooling[REMEIZU_MAX_COOLING_DEVS];

static const char *const k_cpu_names[REMEIZU_MAX_CPUS] = {
    "CPU0",  "CPU1",  "CPU2",  "CPU3",  "CPU4",  "CPU5",  "CPU6",  "CPU7",
    "CPU8",  "CPU9",  "CPU10", "CPU11", "CPU12", "CPU13", "CPU14", "CPU15",
};

static bool str_has_ci(const char *haystack, const char *needle) {
    size_t nlen = strlen(needle);
    for (const char *p = haystack; *p != '\0'; p++) {
        size_t i = 0;
        while (i < nlen && p[i] != '\0' &&
               tolower((unsigned char)p[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == nlen) {
            return true;
        }
    }
    return false;
}

static bool parse_prefixed_index(const char *name, const char *prefix, int *out_idx) {
    size_t plen = strlen(prefix);
    if (strncmp(name, prefix, plen) != 0 || !isdigit((unsigned char)name[plen])) {
        return false;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(name + plen, &end, 10);
    if (!end || *end != '\0' || errno == ERANGE || v < 0 || v > INT_MAX) {
        return false;
    }
    *out_idx = (int)v;
    return true;
}

static int cmp_int_asc(const void *a, const void *b) {
    int ia = *(const int *)a;
    int ib = *(const int *)b;
    return (ia > ib) - (ia < ib);
}

static enum temperature_type classify_thermal_zone(const char *type_str) {
    if (str_has_ci(type_str, "cpu") || str_has_ci(type_str, "soc") ||
        str_has_ci(type_str, "mtkts_cpu")) {
        return DEVICE_TEMPERATURE_CPU;
    }
    if (str_has_ci(type_str, "gpu") || str_has_ci(type_str, "mali")) {
        return DEVICE_TEMPERATURE_GPU;
    }
    if (str_has_ci(type_str, "batt") || str_has_ci(type_str, "bms")) {
        return DEVICE_TEMPERATURE_BATTERY;
    }
    if (str_has_ci(type_str, "skin") || str_has_ci(type_str, "tsap") ||
        str_has_ci(type_str, "mtktsap") || str_has_ci(type_str, "pmic")) {
        return DEVICE_TEMPERATURE_SKIN;
    }
    return DEVICE_TEMPERATURE_UNKNOWN;
}

static void read_zone_trip_points(struct cached_thermal_zone *z) {
    z->throttle_c = UNKNOWN_TEMPERATURE;
    z->shutdown_c = UNKNOWN_TEMPERATURE;

    for (int tp = 0; tp < 8; tp++) {
        char tp_type_path[320];
        char tp_temp_path[320];
        char tp_type[32];
        int n1 = snprintf(tp_type_path, sizeof(tp_type_path),
                          "%s/trip_point_%d_type", z->zone_dir, tp);
        int n2 = snprintf(tp_temp_path, sizeof(tp_temp_path),
                          "%s/trip_point_%d_temp", z->zone_dir, tp);
        if (n1 <= 0 || (size_t)n1 >= sizeof(tp_type_path) ||
            n2 <= 0 || (size_t)n2 >= sizeof(tp_temp_path)) {
            break;
        }
        if (!sysfs_read_str(tp_type_path, tp_type, sizeof(tp_type))) {
            break;
        }
        int milli = 0;
        if (!sysfs_read_int_strict(tp_temp_path, &milli) || milli < -273150) {
            continue;
        }
        float deg_c = (float)milli / 1000.0f;
        if ((strcmp(tp_type, "passive") == 0 || strcmp(tp_type, "active") == 0) &&
            z->throttle_c == UNKNOWN_TEMPERATURE) {
            z->throttle_c = deg_c;
        } else if ((strcmp(tp_type, "critical") == 0 || strcmp(tp_type, "hot") == 0) &&
                   z->shutdown_c == UNKNOWN_TEMPERATURE) {
            z->shutdown_c = deg_c;
        }
    }
}

static bool zone_name_exists_locked(const char *candidate) {
    for (size_t i = 0; i < g_zone_count; i++) {
        if (strcmp(g_zones[i].name, candidate) == 0) {
            return true;
        }
    }
    return false;
}

static void scan_thermal_zones_locked(void) {
    if (g_zones_scanned) {
        return;
    }
    char thermal_dir[256];
    int dn = snprintf(thermal_dir, sizeof(thermal_dir), "%s/sys/class/thermal", REMEIZU_SYSFS_ROOT);
    if (dn <= 0 || (size_t)dn >= sizeof(thermal_dir)) {
        g_zones_scanned = true;
        return;
    }
    DIR *dir = opendir(thermal_dir);
    if (!dir) {
        g_zones_scanned = true;
        return;
    }

    int indices[128];
    size_t n_indices = 0;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL && n_indices < 128U) {
        int idx = -1;
        if (parse_prefixed_index(de->d_name, "thermal_zone", &idx)) {
            indices[n_indices++] = idx;
        }
    }
    closedir(dir);

    qsort(indices, n_indices, sizeof(indices[0]), cmp_int_asc);

    for (size_t k = 0; k < n_indices && g_zone_count < REMEIZU_MAX_THERMAL_ZONES; k++) {
        int idx = indices[k];
        char zdir[256];
        char type_path[320];
        char ztype[64];
        int n1 = snprintf(zdir, sizeof(zdir), "%s/thermal_zone%d", thermal_dir, idx);
        if (n1 <= 0 || (size_t)n1 >= sizeof(zdir)) {
            continue;
        }
        int n2 = snprintf(type_path, sizeof(type_path), "%s/type", zdir);
        if (n2 <= 0 || (size_t)n2 >= sizeof(type_path)) {
            continue;
        }
        if (!sysfs_read_str(type_path, ztype, sizeof(ztype))) {
            continue;
        }
        struct cached_thermal_zone *z = &g_zones[g_zone_count];
        memset(z, 0, sizeof(*z));
        z->zone_idx = idx;
        memcpy(z->zone_dir, zdir, (size_t)n1 + 1U);
        if (zone_name_exists_locked(ztype)) {
            (void)snprintf(z->name, sizeof(z->name), "%.63s_%d", ztype, idx);
        } else {
            (void)snprintf(z->name, sizeof(z->name), "%.63s", ztype);
        }
        z->type = classify_thermal_zone(ztype);
        read_zone_trip_points(z);
        g_zone_count++;
    }
    g_zones_scanned = true;
}

static ssize_t thermal_get_temperatures(struct thermal_module *module,
                                        temperature_t *list, size_t size) {
    if (!module) {
        return -EINVAL;
    }
    pthread_mutex_lock(&g_thermal_lock);
    scan_thermal_zones_locked();

    if (list) {
        size_t n = (g_zone_count < size) ? g_zone_count : size;
        for (size_t i = 0; i < n; i++) {
            char temp_path[320];
            float cur = UNKNOWN_TEMPERATURE;
            int pn = snprintf(temp_path, sizeof(temp_path), "%s/temp", g_zones[i].zone_dir);
            int milli = 0;
            if (pn > 0 && (size_t)pn < sizeof(temp_path) &&
                sysfs_read_int_strict(temp_path, &milli) && milli >= -273150) {
                cur = (float)milli / 1000.0f;
            }
            list[i].type = g_zones[i].type;
            list[i].name = g_zones[i].name;
            list[i].current_value = cur;
            list[i].throttling_threshold = g_zones[i].throttle_c;
            list[i].shutdown_threshold = g_zones[i].shutdown_c;
            list[i].vr_throttling_threshold = UNKNOWN_TEMPERATURE;
        }
    }

    ssize_t count = (ssize_t)g_zone_count;
    pthread_mutex_unlock(&g_thermal_lock);
    return count;
}

static uint64_t ticks_to_ms(unsigned long long ticks, unsigned long long tps) {
    return (uint64_t)((ticks / tps) * 1000ULL + ((ticks % tps) * 1000ULL) / tps);
}

static ssize_t thermal_get_cpu_usages(struct thermal_module *module, cpu_usage_t *list) {
    if (!module) {
        return -EINVAL;
    }
    long nprocs = sysconf(_SC_NPROCESSORS_CONF);
    if (nprocs <= 0) {
        nprocs = 1;
    }
    if (nprocs > REMEIZU_MAX_CPUS) {
        nprocs = REMEIZU_MAX_CPUS;
    }
    if (!list) {
        return (ssize_t)nprocs;
    }

    long ticks_per_sec = sysconf(_SC_CLK_TCK);
    if (ticks_per_sec <= 0) {
        ticks_per_sec = 100;
    }

    for (long c = 0; c < nprocs; c++) {
        list[c].name = k_cpu_names[c];
        list[c].active = 0;
        list[c].total = 0;
        char on_path[256];
        int pn = snprintf(on_path, sizeof(on_path),
                          "%s/sys/devices/system/cpu/cpu%ld/online", REMEIZU_SYSFS_ROOT, c);
        list[c].is_online = (pn > 0 && (size_t)pn < sizeof(on_path))
                                ? (sysfs_read_int(on_path, 1) != 0)
                                : true;
    }

    FILE *fp = fopen(REMEIZU_PROC_STAT_PATH, "r");
    if (!fp) {
        return -(errno ? errno : EIO);
    }
    char line[256];
    while (fgets(line, sizeof(line), fp) != NULL) {
        size_t len = strlen(line);
        if (len > 0U && line[len - 1U] != '\n') {
            int ch;
            while ((ch = fgetc(fp)) != EOF && ch != '\n') {
            }
        }
        unsigned int cpu_id = 0;
        unsigned long long u = 0, n = 0, s = 0, id = 0, iow = 0, irq = 0, sirq = 0, st = 0;
        if (sscanf(line, "cpu%u %llu %llu %llu %llu %llu %llu %llu %llu",
                   &cpu_id, &u, &n, &s, &id, &iow, &irq, &sirq, &st) >= 5 &&
            cpu_id < (unsigned int)nprocs) {
            unsigned long long active_ticks = u + n + s + irq + sirq + st;
            unsigned long long total_ticks = active_ticks + id + iow;
            list[cpu_id].active = ticks_to_ms(active_ticks, (unsigned long long)ticks_per_sec);
            list[cpu_id].total  = ticks_to_ms(total_ticks, (unsigned long long)ticks_per_sec);
        }
    }
    fclose(fp);
    return (ssize_t)nprocs;
}

static bool cooling_name_exists_locked(const char *candidate) {
    for (size_t i = 0; i < g_cooling_count; i++) {
        if (strcmp(g_cooling[i].name, candidate) == 0) {
            return true;
        }
    }
    return false;
}

static ssize_t thermal_get_cooling_devices(struct thermal_module *module,
                                           cooling_device_t *list, size_t size) {
    if (!module) {
        return -EINVAL;
    }
    pthread_mutex_lock(&g_thermal_lock);
    if (!g_cooling_scanned) {
        char thermal_dir[256];
        int dn = snprintf(thermal_dir, sizeof(thermal_dir),
                          "%s/sys/class/thermal", REMEIZU_SYSFS_ROOT);
        DIR *dir = (dn > 0 && (size_t)dn < sizeof(thermal_dir)) ? opendir(thermal_dir) : NULL;
        if (dir) {
            int indices[128];
            size_t n_indices = 0;
            struct dirent *de;
            while ((de = readdir(dir)) != NULL && n_indices < 128U) {
                int idx = -1;
                if (parse_prefixed_index(de->d_name, "cooling_device", &idx)) {
                    indices[n_indices++] = idx;
                }
            }
            closedir(dir);

            qsort(indices, n_indices, sizeof(indices[0]), cmp_int_asc);

            for (size_t k = 0; k < n_indices && g_cooling_count < REMEIZU_MAX_COOLING_DEVS; k++) {
                int idx = indices[k];
                char cdir[256];
                char tpath[320];
                char ctype[64];
                int n1 = snprintf(cdir, sizeof(cdir), "%s/cooling_device%d", thermal_dir, idx);
                if (n1 <= 0 || (size_t)n1 >= sizeof(cdir)) {
                    continue;
                }
                int n2 = snprintf(tpath, sizeof(tpath), "%s/type", cdir);
                if (n2 <= 0 || (size_t)n2 >= sizeof(tpath)) {
                    continue;
                }
                if (!sysfs_read_str(tpath, ctype, sizeof(ctype))) {
                    continue;
                }
                if (!str_has_ci(ctype, "fan")) {
                    continue;
                }
                struct cached_cooling_dev *cd = &g_cooling[g_cooling_count];
                memset(cd, 0, sizeof(*cd));
                cd->dev_idx = idx;
                memcpy(cd->dir, cdir, (size_t)n1 + 1U);
                if (cooling_name_exists_locked(ctype)) {
                    (void)snprintf(cd->name, sizeof(cd->name), "%.63s_%d", ctype, idx);
                } else {
                    (void)snprintf(cd->name, sizeof(cd->name), "%.63s", ctype);
                }
                g_cooling_count++;
            }
        }
        g_cooling_scanned = true;
    }

    if (list) {
        size_t n = (g_cooling_count < size) ? g_cooling_count : size;
        for (size_t i = 0; i < n; i++) {
            char spath[320];
            int val = 0;
            int pn = snprintf(spath, sizeof(spath), "%s/cur_state", g_cooling[i].dir);
            if (pn > 0 && (size_t)pn < sizeof(spath)) {
                (void)sysfs_read_int_strict(spath, &val);
            }
            list[i].type = FAN_RPM;
            list[i].name = g_cooling[i].name;
            list[i].current_value = (float)val;
        }
    }

    ssize_t count = (ssize_t)g_cooling_count;
    pthread_mutex_unlock(&g_thermal_lock);
    return count;
}

static int thermal_mod_open(const hw_module_t *module, const char *id, hw_device_t **device) {
    (void)module;
    (void)id;
    (void)device;
    return -ENOSYS;
}

static struct hw_module_methods_t g_thermal_methods = {
    .open = thermal_mod_open,
};

__attribute__((visibility("default")))
thermal_module_t HAL_MODULE_INFO_SYM = {
    .common = {
        .tag                = HARDWARE_MODULE_TAG,
        .module_api_version = THERMAL_HARDWARE_MODULE_API_VERSION_0_1,
        .hal_api_version    = HARDWARE_HAL_API_VERSION,
        .id                 = THERMAL_HARDWARE_MODULE_ID,
        .name               = "ReMeizu Open-Source Sysfs Thermal HAL",
        .author             = "ReMeizu Open Source Project",
        .methods            = &g_thermal_methods,
    },
    .getTemperatures   = thermal_get_temperatures,
    .getCpuUsages      = thermal_get_cpu_usages,
    .getCoolingDevices = thermal_get_cooling_devices,
};

_Static_assert(sizeof(HMI) == sizeof(thermal_module_t), "missing thermal HMI");

#endif /* REMEIZU_HAL_THERMAL */
