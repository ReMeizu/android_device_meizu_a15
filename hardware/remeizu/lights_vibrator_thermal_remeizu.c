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

/* ============================================================================
 * Shared Sysfs Helpers
 * ============================================================================ */
static bool sysfs_read_str(const char *path, char *buf, size_t sz) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    ssize_t n = read(fd, buf, sz - 1U);
    close(fd);
    if (n <= 0) {
        return false;
    }
    buf[n] = '\0';
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || buf[n - 1] == ' ')) {
        buf[--n] = '\0';
    }
    return true;
}

static int sysfs_read_int(const char *path, int fallback) {
    char buf[32];
    if (!sysfs_read_str(path, buf, sizeof(buf))) {
        return fallback;
    }
    return atoi(buf);
}

#if defined(REMEIZU_HAL_LIGHTS) || defined(REMEIZU_HAL_VIBRATOR)
static int sysfs_write_str(const char *path, const char *str) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return -errno;
    }
    size_t len = strlen(str);
    ssize_t n = write(fd, str, len);
    int saved = errno;
    close(fd);
    return (n == (ssize_t)len) ? 0 : -saved;
}

static int sysfs_write_int(const char *path, int val) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%d\n", val);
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

static pthread_mutex_t g_lights_lock = PTHREAD_MUTEX_INITIALIZER;
static char g_backlight_br[128] = {0};
static char g_backlight_max[128] = {0};

static unsigned int rgb_to_brightness(unsigned int color) {
    unsigned int r = (color >> 16) & 0xffU;
    unsigned int g = (color >> 8) & 0xffU;
    unsigned int b = color & 0xffU;
    return ((77U * r) + (150U * g) + (29U * b)) >> 8;
}

static void discover_backlight_locked(void) {
    if (g_backlight_br[0] != '\0') {
        return;
    }
    DIR *dir = opendir("/sys/class/backlight");
    if (dir) {
        struct dirent *de;
        while ((de = readdir(dir)) != NULL) {
            if (de->d_name[0] == '.') {
                continue;
            }
            snprintf(g_backlight_br, sizeof(g_backlight_br),
                     "/sys/class/backlight/%s/brightness", de->d_name);
            snprintf(g_backlight_max, sizeof(g_backlight_max),
                     "/sys/class/backlight/%s/max_brightness", de->d_name);
            if (access(g_backlight_br, F_OK) == 0) {
                closedir(dir);
                return;
            }
        }
        closedir(dir);
    }
    snprintf(g_backlight_br, sizeof(g_backlight_br), "/sys/class/leds/lcd-backlight/brightness");
    snprintf(g_backlight_max, sizeof(g_backlight_max), "/sys/class/leds/lcd-backlight/max_brightness");
}

static int set_led_channel(const char *led_name, unsigned int level,
                           int flash_mode, int on_ms, int off_ms) {
    char base[128];
    char path[160];
    snprintf(base, sizeof(base), "/sys/class/leds/%s", led_name);
    snprintf(path, sizeof(path), "%s/brightness", base);
    if (access(path, F_OK) != 0) {
        return -ENOENT;
    }

    char max_path[160];
    snprintf(max_path, sizeof(max_path), "%s/max_brightness", base);
    int max_br = sysfs_read_int(max_path, 255);
    if (max_br <= 0) {
        max_br = 255;
    }
    int scaled = (int)((level * (unsigned int)max_br) / 255U);

    char trig_path[160];
    snprintf(trig_path, sizeof(trig_path), "%s/trigger", base);
    if ((flash_mode == LIGHT_FLASH_TIMED || flash_mode == LIGHT_FLASH_HARDWARE) &&
        scaled > 0 && on_ms > 0 && off_ms > 0) {
        (void)sysfs_write_str(trig_path, "timer\n");
        snprintf(path, sizeof(path), "%s/delay_on", base);
        (void)sysfs_write_int(path, on_ms);
        snprintf(path, sizeof(path), "%s/delay_off", base);
        (void)sysfs_write_int(path, off_ms);
    } else {
        (void)sysfs_write_str(trig_path, "none\n");
    }

    snprintf(path, sizeof(path), "%s/brightness", base);
    return sysfs_write_int(path, scaled);
}

static int set_light_backlight(struct light_device_t *dev, struct light_state_t const *state) {
    (void)dev;
    if (!state) {
        return -EINVAL;
    }
    if (state->brightnessMode == BRIGHTNESS_MODE_LOW_PERSISTENCE) {
        return -ENOSYS;
    }
    pthread_mutex_lock(&g_lights_lock);
    discover_backlight_locked();
    unsigned int br8 = rgb_to_brightness(state->color);
    int max_br = sysfs_read_int(g_backlight_max, 255);
    if (max_br <= 0) {
        max_br = 255;
    }
    int scaled = (int)((br8 * (unsigned int)max_br) / 255U);
    int rc = sysfs_write_int(g_backlight_br, scaled);
    pthread_mutex_unlock(&g_lights_lock);
    return rc;
}

static int set_light_buttons(struct light_device_t *dev, struct light_state_t const *state) {
    (void)dev;
    if (!state) {
        return -EINVAL;
    }
    unsigned int br = rgb_to_brightness(state->color);
    pthread_mutex_lock(&g_lights_lock);
    int rc = set_led_channel("button-backlight", br, LIGHT_FLASH_NONE, 0, 0);
    if (rc == -ENOENT) {
        rc = set_led_channel("keyboard-backlight", br, LIGHT_FLASH_NONE, 0, 0);
    }
    pthread_mutex_unlock(&g_lights_lock);
    return (rc == -ENOENT) ? 0 : rc;
}

static int set_light_rgb(struct light_device_t *dev, struct light_state_t const *state) {
    (void)dev;
    if (!state) {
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
    if (rc_r == -ENOENT && rc_g == -ENOENT && rc_b == -ENOENT) {
        /* Single monochrome notification LED fallback (e.g. Meizu mBack white LED) */
        int rc_w = set_led_channel("white", luma, state->flashMode,
                                   state->flashOnMS, state->flashOffMS);
        if (rc_w == -ENOENT) {
            (void)set_led_channel("mx-led", luma, state->flashMode,
                                  state->flashOnMS, state->flashOffMS);
        }
    }
    pthread_mutex_unlock(&g_lights_lock);
    return 0;
}

static int lights_close(hw_device_t *dev) {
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
    DIR *dir = opendir("/dev/input");
    if (!dir) {
        return -1;
    }

    int found_fd = -1;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (strncmp(de->d_name, "event", 5) != 0 || !isdigit((unsigned char)de->d_name[5])) {
            continue;
        }
        char path[64];
        snprintf(path, sizeof(path), "/dev/input/%s", de->d_name);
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
    if (vdev->ff_fd < 0 || vdev->ff_effect_id < 0) {
        return 0;
    }
    struct input_event play;
    memset(&play, 0, sizeof(play));
    play.type = EV_FF;
    play.code = (uint16_t)vdev->ff_effect_id;
    play.value = 0;
    (void)write(vdev->ff_fd, &play, sizeof(play));
    (void)ioctl(vdev->ff_fd, EVIOCRMFF, vdev->ff_effect_id);
    vdev->ff_effect_id = -1;
    return 0;
}

static int vib_on(struct vibrator_device *vibradev, unsigned int timeout_ms) {
    struct remeizu_vibrator_device *vdev = (struct remeizu_vibrator_device *)vibradev;
    if (!vdev) {
        return -EINVAL;
    }
    int rc = 0;

    pthread_mutex_lock(&vdev->lock);
    if (vdev->backend == VIB_BACKEND_INPUT_FF && vdev->ff_fd >= 0) {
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
            rc = -errno;
        } else {
            vdev->ff_effect_id = effect.id;
            struct input_event play;
            memset(&play, 0, sizeof(play));
            play.type = EV_FF;
            play.code = (uint16_t)effect.id;
            play.value = 1;
            if (write(vdev->ff_fd, &play, sizeof(play)) != (ssize_t)sizeof(play)) {
                rc = -errno;
            }
        }
    } else if (vdev->backend == VIB_BACKEND_LED_TIMED) {
        if (access("/sys/class/leds/vibrator/duration", W_OK) == 0 &&
            access("/sys/class/leds/vibrator/activate", W_OK) == 0) {
            rc = sysfs_write_int("/sys/class/leds/vibrator/duration", (int)timeout_ms);
            if (rc == 0) {
                rc = sysfs_write_int("/sys/class/leds/vibrator/activate", 1);
            }
        } else {
            int max_br = sysfs_read_int("/sys/class/leds/vibrator/max_brightness", 255);
            rc = sysfs_write_int("/sys/class/leds/vibrator/brightness",
                                 timeout_ms > 0U ? max_br : 0);
        }
    } else if (vdev->backend == VIB_BACKEND_TIMED_OUTPUT) {
        rc = sysfs_write_int("/sys/class/timed_output/vibrator/enable", (int)timeout_ms);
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
        if (access("/sys/class/leds/vibrator/activate", W_OK) == 0) {
            rc = sysfs_write_int("/sys/class/leds/vibrator/activate", 0);
        } else {
            rc = sysfs_write_int("/sys/class/leds/vibrator/brightness", 0);
        }
    } else if (vdev->backend == VIB_BACKEND_TIMED_OUTPUT) {
        rc = sysfs_write_int("/sys/class/timed_output/vibrator/enable", 0);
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
    if (!module || !device || (id && strcmp(id, VIBRATOR_DEVICE_ID_MAIN) != 0)) {
        return -EINVAL;
    }

    struct remeizu_vibrator_device *vdev = calloc(1, sizeof(*vdev));
    if (!vdev) {
        return -ENOMEM;
    }

    pthread_mutex_init(&vdev->lock, NULL);
    vdev->ff_fd = find_ff_input_device();
    vdev->ff_effect_id = -1;

    if (vdev->ff_fd >= 0) {
        vdev->backend = VIB_BACKEND_INPUT_FF;
    } else if (access("/sys/class/leds/vibrator/brightness", F_OK) == 0 ||
               access("/sys/class/leds/vibrator/activate", F_OK) == 0) {
        vdev->backend = VIB_BACKEND_LED_TIMED;
    } else if (access("/sys/class/timed_output/vibrator/enable", F_OK) == 0) {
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

#define REMEIZU_MAX_THERMAL_ZONES 32
#define REMEIZU_MAX_CPUS          16
#define REMEIZU_MAX_COOLING_DEVS  16

struct cached_thermal_zone {
    char                  zone_dir[96];
    char                  name[64];
    enum temperature_type type;
    float                 throttle_c;
    float                 shutdown_c;
};

struct cached_cooling_dev {
    char dir[96];
    char name[64];
};

static pthread_mutex_t g_thermal_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_zones_scanned = false;
static size_t g_zone_count = 0;
static struct cached_thermal_zone g_zones[REMEIZU_MAX_THERMAL_ZONES];

static bool g_cooling_scanned = false;
static size_t g_cooling_count = 0;
static struct cached_cooling_dev g_cooling[REMEIZU_MAX_COOLING_DEVS];

static char g_cpu_names[REMEIZU_MAX_CPUS][16];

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
        char tp_type_path[128];
        char tp_temp_path[128];
        char tp_type[32];
        snprintf(tp_type_path, sizeof(tp_type_path), "%s/trip_point_%d_type", z->zone_dir, tp);
        snprintf(tp_temp_path, sizeof(tp_temp_path), "%s/trip_point_%d_temp", z->zone_dir, tp);
        if (!sysfs_read_str(tp_type_path, tp_type, sizeof(tp_type))) {
            break;
        }
        int milli = sysfs_read_int(tp_temp_path, -1000000);
        if (milli <= -1000000) {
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

static void scan_thermal_zones_locked(void) {
    if (g_zones_scanned) {
        return;
    }
    for (int idx = 0; idx < REMEIZU_MAX_THERMAL_ZONES && g_zone_count < REMEIZU_MAX_THERMAL_ZONES;
         idx++) {
        char zdir[96];
        char type_path[128];
        char ztype[64];
        snprintf(zdir, sizeof(zdir), "/sys/class/thermal/thermal_zone%d", idx);
        snprintf(type_path, sizeof(type_path), "%s/type", zdir);
        if (!sysfs_read_str(type_path, ztype, sizeof(ztype))) {
            continue;
        }
        struct cached_thermal_zone *z = &g_zones[g_zone_count++];
        snprintf(z->zone_dir, sizeof(z->zone_dir), "%s", zdir);
        snprintf(z->name, sizeof(z->name), "%s", ztype);
        z->type = classify_thermal_zone(ztype);
        read_zone_trip_points(z);
    }
    g_zones_scanned = true;
}

static ssize_t thermal_get_temperatures(struct thermal_module *module,
                                        temperature_t *list, size_t size) {
    (void)module;
    pthread_mutex_lock(&g_thermal_lock);
    scan_thermal_zones_locked();

    if (list) {
        size_t n = (g_zone_count < size) ? g_zone_count : size;
        for (size_t i = 0; i < n; i++) {
            char temp_path[128];
            char buf[32];
            snprintf(temp_path, sizeof(temp_path), "%s/temp", g_zones[i].zone_dir);
            float cur = UNKNOWN_TEMPERATURE;
            if (sysfs_read_str(temp_path, buf, sizeof(buf))) {
                cur = (float)strtol(buf, NULL, 10) / 1000.0f;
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

static ssize_t thermal_get_cpu_usages(struct thermal_module *module, cpu_usage_t *list) {
    (void)module;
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
        snprintf(g_cpu_names[c], sizeof(g_cpu_names[c]), "CPU%ld", c);
        list[c].name = g_cpu_names[c];
        list[c].active = 0;
        list[c].total = 0;
        char on_path[64];
        snprintf(on_path, sizeof(on_path), "/sys/devices/system/cpu/cpu%ld/online", c);
        list[c].is_online = (c == 0) ? true : (sysfs_read_int(on_path, 1) != 0);
    }

    FILE *fp = fopen("/proc/stat", "r");
    if (!fp) {
        return -errno;
    }
    char line[256];
    while (fgets(line, sizeof(line), fp) != NULL) {
        unsigned int cpu_id = 0;
        unsigned long long u = 0, n = 0, s = 0, id = 0, iow = 0, irq = 0, sirq = 0, st = 0;
        if (sscanf(line, "cpu%u %llu %llu %llu %llu %llu %llu %llu %llu",
                   &cpu_id, &u, &n, &s, &id, &iow, &irq, &sirq, &st) >= 5 &&
            cpu_id < (unsigned int)nprocs) {
            unsigned long long active_ticks = u + n + s + irq + sirq + st;
            unsigned long long total_ticks = active_ticks + id + iow;
            list[cpu_id].active = (uint64_t)((active_ticks * 1000ULL) / (unsigned long long)ticks_per_sec);
            list[cpu_id].total  = (uint64_t)((total_ticks * 1000ULL) / (unsigned long long)ticks_per_sec);
        }
    }
    fclose(fp);
    return (ssize_t)nprocs;
}

static ssize_t thermal_get_cooling_devices(struct thermal_module *module,
                                           cooling_device_t *list, size_t size) {
    (void)module;
    pthread_mutex_lock(&g_thermal_lock);
    if (!g_cooling_scanned) {
        for (int idx = 0; idx < REMEIZU_MAX_COOLING_DEVS && g_cooling_count < REMEIZU_MAX_COOLING_DEVS;
             idx++) {
            char cdir[96];
            char tpath[128];
            char ctype[64];
            snprintf(cdir, sizeof(cdir), "/sys/class/thermal/cooling_device%d", idx);
            snprintf(tpath, sizeof(tpath), "%s/type", cdir);
            if (!sysfs_read_str(tpath, ctype, sizeof(ctype))) {
                continue;
            }
            if (!str_has_ci(ctype, "fan")) {
                continue;
            }
            struct cached_cooling_dev *cd = &g_cooling[g_cooling_count++];
            snprintf(cd->dir, sizeof(cd->dir), "%s", cdir);
            snprintf(cd->name, sizeof(cd->name), "%s", ctype);
        }
        g_cooling_scanned = true;
    }

    if (list) {
        size_t n = (g_cooling_count < size) ? g_cooling_count : size;
        for (size_t i = 0; i < n; i++) {
            char spath[128];
            snprintf(spath, sizeof(spath), "%s/cur_state", g_cooling[i].dir);
            list[i].type = FAN_RPM;
            list[i].name = g_cooling[i].name;
            list[i].current_value = (float)sysfs_read_int(spath, 0);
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

#endif /* REMEIZU_HAL_THERMAL */
