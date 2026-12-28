/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * sensors_iio_remeizu.c - Open-Source Linux IIO Sensors HAL (sensors.remeizu_open.so)
 *
 * Clean-room open-source Linux 6.18 IIO Sensors HAL implementing Android
 * sensors_module_t / sensors_poll_device_1_t v1.3:
 *   - Scans /sys/bus/iio/devices/iio:device* for accelerometer, gyroscope,
 *     magnetometer, ambient light, and proximity channels
 *   - Applies scale, offset, mount_matrix, and SI unit conversions (m/s^2,
 *     rad/s, uT, lux, cm)
 *   - Runs a dedicated polling/trigger worker thread feeding a lock-protected
 *     event ring with full batch() and flush() (META_DATA_FLUSH_COMPLETE) support
 */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "remeizu_hal_abi.h"

#define REMEIZU_IIO_MATH_IMPL
#include "sensors_iio_math.h"

/* ============================================================================
 * Minimal self-contained Android Sensors HAL v1.3 ABI
 * (binary-compatible with hardware/sensors.h & hardware/sensors-base.h)
 * ============================================================================ */
#define SENSORS_HARDWARE_MODULE_ID       "sensors"
#define SENSORS_HARDWARE_POLL            "poll"
#define SENSORS_HEADER_VERSION           1
#define SENSORS_MODULE_API_VERSION_0_1   HARDWARE_MODULE_API_VERSION(0, 1)
#define SENSORS_DEVICE_API_VERSION_1_3   HARDWARE_DEVICE_API_VERSION_2(1, 3, SENSORS_HEADER_VERSION)

#define SENSOR_HAL_NORMAL_MODE           0U
#define SENSOR_HAL_DATA_INJECTION_MODE   1U

#define SENSORS_BATCH_DRY_RUN            0x00000001
#define META_DATA_FLUSH_COMPLETE         1

#define SENSOR_FLAG_WAKE_UP              1U
#define SENSOR_FLAG_CONTINUOUS_MODE      0U
#define SENSOR_FLAG_ON_CHANGE_MODE       2U

#define SENSOR_STATUS_ACCURACY_HIGH      3

#define SENSOR_STRING_TYPE_ACCELEROMETER   "android.sensor.accelerometer"
#define SENSOR_STRING_TYPE_MAGNETIC_FIELD  "android.sensor.magnetic_field"
#define SENSOR_STRING_TYPE_GYROSCOPE       "android.sensor.gyroscope"
#define SENSOR_STRING_TYPE_LIGHT           "android.sensor.light"
#define SENSOR_STRING_TYPE_PROXIMITY       "android.sensor.proximity"

typedef struct {
    union {
        float v[3];
        struct {
            float x;
            float y;
            float z;
        };
    };
    int8_t  status;
    uint8_t reserved[3];
} sensors_vec_t;

typedef struct {
    int32_t what;
    int32_t sensor;
} meta_data_event_t;

typedef struct sensors_event_t {
    int32_t version;
    int32_t sensor;
    int32_t type;
    int32_t reserved0;
    int64_t timestamp;
    union {
        union {
            float             data[16];
            sensors_vec_t     acceleration;
            sensors_vec_t     magnetic;
            sensors_vec_t     gyro;
            float             distance;
            float             light;
            meta_data_event_t meta_data;
        };
        union {
            uint64_t data[8];
            uint64_t step_counter;
        } u64;
    };
    uint32_t flags;
    uint32_t reserved1[3];
} sensors_event_t;

struct sensor_t {
    const char *name;
    const char *vendor;
    int         version;
    int         handle;
    int         type;
    float       maxRange;
    float       resolution;
    float       power;
    int32_t     minDelay;
    uint32_t    fifoReservedEventCount;
    uint32_t    fifoMaxEventCount;
    const char *stringType;
    const char *requiredPermission;
#ifdef __LP64__
    int64_t     maxDelay;
    uint64_t    flags;
#else
    int32_t     maxDelay;
    uint32_t    flags;
#endif
    void       *reserved[2];
};

struct sensors_module_t {
    struct hw_module_t common;
    int (*get_sensors_list)(struct sensors_module_t *module,
                            struct sensor_t const **list);
    int (*set_operation_mode)(unsigned int mode);
};

struct sensors_poll_device_t {
    struct hw_device_t common;
    int (*activate)(struct sensors_poll_device_t *dev, int sensor_handle, int enabled);
    int (*setDelay)(struct sensors_poll_device_t *dev, int sensor_handle,
                    int64_t sampling_period_ns);
    int (*poll)(struct sensors_poll_device_t *dev, sensors_event_t *data, int count);
};

struct sensors_direct_mem_t;
struct sensors_direct_cfg_t;

typedef struct sensors_poll_device_1 {
    union {
        struct sensors_poll_device_t v0;
        struct {
            struct hw_device_t common;
            int (*activate)(struct sensors_poll_device_t *dev, int sensor_handle, int enabled);
            int (*setDelay)(struct sensors_poll_device_t *dev, int sensor_handle,
                            int64_t sampling_period_ns);
            int (*poll)(struct sensors_poll_device_t *dev, sensors_event_t *data, int count);
        };
    };
    int (*batch)(struct sensors_poll_device_1 *dev, int sensor_handle, int flags,
                 int64_t sampling_period_ns, int64_t max_report_latency_ns);
    int (*flush)(struct sensors_poll_device_1 *dev, int sensor_handle);
    int (*inject_sensor_data)(struct sensors_poll_device_1 *dev, const sensors_event_t *data);
    int (*register_direct_channel)(struct sensors_poll_device_1 *dev,
                                   const struct sensors_direct_mem_t *mem, int channel_handle);
    int (*config_direct_report)(struct sensors_poll_device_1 *dev, int sensor_handle,
                                int channel_handle, const struct sensors_direct_cfg_t *config);
    void (*reserved_procs[5])(void);
} sensors_poll_device_1_t;

#ifdef __LP64__
_Static_assert(sizeof(hw_module_t) == 248, "libhardware module size");
_Static_assert(sizeof(hw_device_t) == 120, "libhardware device size");
_Static_assert(offsetof(hw_device_t, close) == 112, "libhardware close offset");
_Static_assert(sizeof(sensors_vec_t) == 16, "sensors_vec_t size");
_Static_assert(sizeof(meta_data_event_t) == 8, "meta_data_event_t size");
_Static_assert(sizeof(sensors_event_t) == 104, "sensors_event_t size");
_Static_assert(offsetof(sensors_event_t, timestamp) == 16, "sensors_event_t timestamp");
_Static_assert(offsetof(sensors_event_t, acceleration) == 24, "sensors_event_t data");
_Static_assert(offsetof(sensors_event_t, flags) == 88, "sensors_event_t flags");
_Static_assert(sizeof(struct sensor_t) == 104, "sensor_t size");
_Static_assert(offsetof(struct sensor_t, stringType) == 56, "sensor_t stringType");
_Static_assert(offsetof(struct sensor_t, maxDelay) == 72, "sensor_t maxDelay");
_Static_assert(offsetof(struct sensor_t, flags) == 80, "sensor_t flags");
_Static_assert(sizeof(struct sensors_module_t) == 264, "sensors_module_t size");
_Static_assert(offsetof(struct sensors_module_t, get_sensors_list) == 248, "get_sensors_list");
_Static_assert(offsetof(struct sensors_module_t, set_operation_mode) == 256, "set_operation_mode");
_Static_assert(sizeof(struct sensors_poll_device_t) == 144, "sensors_poll_device_t size");
_Static_assert(sizeof(sensors_poll_device_1_t) == 224, "sensors_poll_device_1_t size");
_Static_assert(offsetof(sensors_poll_device_1_t, activate) == 120, "activate offset");
_Static_assert(offsetof(sensors_poll_device_1_t, batch) == 144, "batch offset");
_Static_assert(offsetof(sensors_poll_device_1_t, flush) == 152, "flush offset");
_Static_assert(offsetof(sensors_poll_device_1_t, inject_sensor_data) == 160, "inject offset");
_Static_assert(offsetof(sensors_poll_device_1_t, register_direct_channel) == 168, "direct_ch");
_Static_assert(offsetof(sensors_poll_device_1_t, config_direct_report) == 176, "direct_cfg");
#endif

/* ============================================================================
 * IIO Sensor Channel State & Ring Queue
 * ============================================================================ */
#define REMEIZU_MAX_SENSORS     16
#define REMEIZU_EVENT_RING_SIZE 256U
#ifndef REMEIZU_IIO_SYSFS_ROOT
#define REMEIZU_IIO_SYSFS_ROOT  "/sys/bus/iio/devices"
#endif

struct iio_sensor_entry {
    struct sensor_t desc;
    char   name_buf[96];
    char   iio_dir[256];
    char   dev_node[280];
    char   ch_path[3][320];
    double scale[3];
    double offset[3];
    remeizu_mount_matrix_t mount_mat;
    bool   is_processed;
    bool   prox_high_near;
    double prox_threshold;

    bool    active;
    int64_t period_ns;
    int64_t max_latency_ns;
    int64_t next_sample_ns;
    bool    has_last_scalar;
    float   last_scalar;
};

struct remeizu_sensors_device {
    sensors_poll_device_1_t base;
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    pthread_t       worker;
    bool            worker_running;
    bool            stop_requested;
    int             wake_pipe[2];

    sensors_event_t ring[REMEIZU_EVENT_RING_SIZE];
    uint32_t        ring_head;
    uint32_t        ring_tail;
    uint32_t        ring_count;
};

static pthread_mutex_t g_scan_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_scanned = false;
static int g_sensor_count = 0;
static struct iio_sensor_entry g_sensors[REMEIZU_MAX_SENSORS];
static struct sensor_t g_sensor_list[REMEIZU_MAX_SENSORS];
static unsigned int g_operation_mode = SENSOR_HAL_NORMAL_MODE;

/* ============================================================================
 * Sysfs IIO Reading & Scanning Helpers
 * ============================================================================ */
static int64_t now_boottime_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_BOOTTIME, &ts) != 0) {
        clock_gettime(CLOCK_MONOTONIC, &ts);
    }
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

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

static bool sysfs_read_double(const char *path, double *out) {
    if (!out) {
        return false;
    }
    char buf[64];
    if (!sysfs_read_str(path, buf, sizeof(buf))) {
        return false;
    }
    char *end = NULL;
    errno = 0;
    double v = strtod(buf, &end);
    if (!end || end == buf || errno == ERANGE || !isfinite(v)) {
        return false;
    }
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
        end++;
    }
    if (*end != '\0') {
        return false;
    }
    *out = v;
    return true;
}

static void sysfs_write_double(const char *path, double val) {
    if (!path || !isfinite(val)) {
        return;
    }
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return;
    }
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%.2f\n", val);
    if (len > 0 && (size_t)len < sizeof(buf)) {
        size_t off = 0U;
        while (off < (size_t)len) {
            ssize_t n = write(fd, buf + off, (size_t)len - off);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (n == 0) {
                break;
            }
            off += (size_t)n;
        }
    }
    close(fd);
}

static void init_identity_matrix(remeizu_mount_matrix_t *mat) {
    memset(mat, 0, sizeof(*mat));
    mat->m[0] = 1.0f;
    mat->m[4] = 1.0f;
    mat->m[8] = 1.0f;
}

static bool fmt_path2(char *dst, size_t dst_sz, const char *a, const char *b) {
    int n = snprintf(dst, dst_sz, "%s/%s", a, b);
    return n > 0 && (size_t)n < dst_sz;
}

static void load_axis_params(const char *dir, const char *prefix,
                             struct iio_sensor_entry *ent) {
    static const char axes[3] = {'x', 'y', 'z'};
    char path[320];

    double shared_scale = 1.0;
    double shared_offset = 0.0;
    int n = snprintf(path, sizeof(path), "%s/%s_scale", dir, prefix);
    if (n > 0 && (size_t)n < sizeof(path)) {
        (void)sysfs_read_double(path, &shared_scale);
    }
    n = snprintf(path, sizeof(path), "%s/%s_offset", dir, prefix);
    if (n > 0 && (size_t)n < sizeof(path)) {
        (void)sysfs_read_double(path, &shared_offset);
    }

    for (int i = 0; i < 3; i++) {
        ent->scale[i] = shared_scale;
        ent->offset[i] = shared_offset;

        n = snprintf(path, sizeof(path), "%s/%s_%c_scale", dir, prefix, axes[i]);
        if (n > 0 && (size_t)n < sizeof(path)) {
            (void)sysfs_read_double(path, &ent->scale[i]);
        }
        n = snprintf(path, sizeof(path), "%s/%s_%c_offset", dir, prefix, axes[i]);
        if (n > 0 && (size_t)n < sizeof(path)) {
            (void)sysfs_read_double(path, &ent->offset[i]);
        }

        n = snprintf(ent->ch_path[i], sizeof(ent->ch_path[i]),
                     "%s/%s_%c_raw", dir, prefix, axes[i]);
        if (n <= 0 || (size_t)n >= sizeof(ent->ch_path[i]) ||
            access(ent->ch_path[i], R_OK) != 0) {
            n = snprintf(ent->ch_path[i], sizeof(ent->ch_path[i]),
                         "%s/%s_%c_input", dir, prefix, axes[i]);
            if (n <= 0 || (size_t)n >= sizeof(ent->ch_path[i])) {
                ent->ch_path[i][0] = '\0';
            }
            ent->is_processed = true;
            ent->scale[i] = 1.0;
            ent->offset[i] = 0.0;
        }
    }
}

static void add_iio_sensor(const char *iio_dir, const char *dev_name,
                           const char *iio_dev_entry, unsigned int cap) {
    if (g_sensor_count >= REMEIZU_MAX_SENSORS) {
        return;
    }

    struct iio_sensor_entry *ent = &g_sensors[g_sensor_count];
    memset(ent, 0, sizeof(*ent));
    if (snprintf(ent->iio_dir, sizeof(ent->iio_dir), "%s", iio_dir) >= (int)sizeof(ent->iio_dir)) {
        return;
    }
    if (snprintf(ent->dev_node, sizeof(ent->dev_node), "/dev/%s", iio_dev_entry) >=
        (int)sizeof(ent->dev_node)) {
        ent->dev_node[0] = '\0';
    }
    init_identity_matrix(&ent->mount_mat);

    char mm_path[320];
    char mm_buf[128];
    if (fmt_path2(mm_path, sizeof(mm_path), iio_dir, "mount_matrix") &&
        sysfs_read_str(mm_path, mm_buf, sizeof(mm_buf))) {
        (void)remeizu_iio_parse_mount_matrix(mm_buf, &ent->mount_mat);
    }

    int handle = g_sensor_count + 1;
    ent->period_ns = 20000000LL; /* 50 Hz default */

    struct sensor_t *d = &ent->desc;
    d->vendor = "ReMeizu Linux IIO";
    d->version = 1;
    d->handle = handle;
    d->requiredPermission = "";
    d->fifoReservedEventCount = 0;
    d->fifoMaxEventCount = 64;

    if (cap == REMEIZU_IIO_CAP_ACCEL) {
        (void)snprintf(ent->name_buf, sizeof(ent->name_buf), "%.70s Accelerometer", dev_name);
        load_axis_params(iio_dir, "in_accel", ent);
        double res = ent->scale[0] >= 0.0 ? ent->scale[0] : -ent->scale[0];
        d->type = SENSOR_TYPE_ACCELEROMETER;
        d->stringType = SENSOR_STRING_TYPE_ACCELEROMETER;
        d->maxRange = 16.0f * REMEIZU_GRAVITY_EARTH;
        d->resolution = (float)(res > 0.0 ? res : 0.001);
        d->power = 0.25f;
        d->minDelay = 5000;    /* 200 Hz */
        d->maxDelay = 200000;  /* 5 Hz */
        d->flags = SENSOR_FLAG_CONTINUOUS_MODE;
    } else if (cap == REMEIZU_IIO_CAP_GYRO) {
        (void)snprintf(ent->name_buf, sizeof(ent->name_buf), "%.70s Gyroscope", dev_name);
        load_axis_params(iio_dir, "in_anglvel", ent);
        double res = ent->scale[0] >= 0.0 ? ent->scale[0] : -ent->scale[0];
        d->type = SENSOR_TYPE_GYROSCOPE;
        d->stringType = SENSOR_STRING_TYPE_GYROSCOPE;
        d->maxRange = 34.906585f; /* 2000 dps in rad/s */
        d->resolution = (float)(res > 0.0 ? res : 0.001);
        d->power = 0.85f;
        d->minDelay = 5000;
        d->maxDelay = 200000;
        d->flags = SENSOR_FLAG_CONTINUOUS_MODE;
    } else if (cap == REMEIZU_IIO_CAP_MAGN) {
        (void)snprintf(ent->name_buf, sizeof(ent->name_buf), "%.70s Magnetometer", dev_name);
        load_axis_params(iio_dir, "in_magn", ent);
        double res = ent->scale[0] >= 0.0 ? ent->scale[0] : -ent->scale[0];
        d->type = SENSOR_TYPE_MAGNETIC_FIELD;
        d->stringType = SENSOR_STRING_TYPE_MAGNETIC_FIELD;
        d->maxRange = 4900.0f; /* uT */
        d->resolution = (float)(res > 0.0 ? res * REMEIZU_GAUSS_TO_UT : 0.15);
        d->power = 0.50f;
        d->minDelay = 10000;
        d->maxDelay = 200000;
        d->flags = SENSOR_FLAG_CONTINUOUS_MODE;
    } else if (cap == REMEIZU_IIO_CAP_LIGHT) {
        (void)snprintf(ent->name_buf, sizeof(ent->name_buf), "%.70s Ambient Light", dev_name);
        ent->scale[0] = 1.0;
        ent->offset[0] = 0.0;
        if (fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]), iio_dir, "in_illuminance_input") &&
            access(ent->ch_path[0], R_OK) == 0) {
            ent->is_processed = true;
        } else if (fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                             iio_dir, "in_illuminance0_input") &&
                   access(ent->ch_path[0], R_OK) == 0) {
            ent->is_processed = true;
        } else {
            if (!fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                           iio_dir, "in_illuminance_raw") ||
                access(ent->ch_path[0], R_OK) != 0) {
                (void)fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                                iio_dir, "in_illuminance0_raw");
            }
            char spath[320];
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_illuminance_scale")) {
                (void)sysfs_read_double(spath, &ent->scale[0]);
            }
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_illuminance_offset")) {
                (void)sysfs_read_double(spath, &ent->offset[0]);
            }
        }
        d->type = SENSOR_TYPE_LIGHT;
        d->stringType = SENSOR_STRING_TYPE_LIGHT;
        d->maxRange = 65535.0f;
        d->resolution = 1.0f;
        d->power = 0.15f;
        d->minDelay = 0;
        d->maxDelay = 1000000;
        d->flags = SENSOR_FLAG_ON_CHANGE_MODE;
    } else if (cap == REMEIZU_IIO_CAP_PROX) {
        (void)snprintf(ent->name_buf, sizeof(ent->name_buf), "%.70s Proximity", dev_name);
        ent->scale[0] = 1.0;
        ent->offset[0] = 0.0;
        ent->prox_high_near = true;
        ent->prox_threshold = 50.0;
        if (fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]), iio_dir, "in_proximity_raw") &&
            access(ent->ch_path[0], R_OK) == 0) {
            char spath[320];
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_proximity_scale")) {
                (void)sysfs_read_double(spath, &ent->scale[0]);
            }
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_proximity_offset")) {
                (void)sysfs_read_double(spath, &ent->offset[0]);
            }
        } else if (fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                             iio_dir, "in_proximity0_raw") &&
                   access(ent->ch_path[0], R_OK) == 0) {
            char spath[320];
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_proximity_scale")) {
                (void)sysfs_read_double(spath, &ent->scale[0]);
            }
            if (fmt_path2(spath, sizeof(spath), iio_dir, "in_proximity_offset")) {
                (void)sysfs_read_double(spath, &ent->offset[0]);
            }
        } else {
            ent->is_processed = true;
            if (!fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                           iio_dir, "in_proximity_input") ||
                access(ent->ch_path[0], R_OK) != 0) {
                (void)fmt_path2(ent->ch_path[0], sizeof(ent->ch_path[0]),
                                iio_dir, "in_proximity0_input");
            }
        }
        d->type = SENSOR_TYPE_PROXIMITY;
        d->stringType = SENSOR_STRING_TYPE_PROXIMITY;
        d->maxRange = REMEIZU_PROX_FAR_CM;
        d->resolution = 5.0f;
        d->power = 0.50f;
        d->minDelay = 0;
        d->maxDelay = 1000000;
        d->flags = SENSOR_FLAG_ON_CHANGE_MODE | SENSOR_FLAG_WAKE_UP;
    } else {
        return;
    }

    /* Discovery sees channel names independently. Publish only complete samples. */
    int channels = (cap == REMEIZU_IIO_CAP_ACCEL || cap == REMEIZU_IIO_CAP_GYRO ||
                    cap == REMEIZU_IIO_CAP_MAGN) ? 3 : 1;
    for (int i = 0; i < channels; ++i) {
        if (!ent->ch_path[i][0] || access(ent->ch_path[i], R_OK) != 0) {
            return;
        }
    }

    d->name = ent->name_buf;
    g_sensor_list[g_sensor_count] = *d;
    g_sensor_count++;
}

static void scan_iio_devices_locked(void) {
    if (g_scanned) {
        return;
    }

    DIR *root = opendir(REMEIZU_IIO_SYSFS_ROOT);
    if (!root) {
        g_scanned = true;
        return;
    }

    struct dirent *de;
    while ((de = readdir(root)) != NULL && g_sensor_count < REMEIZU_MAX_SENSORS) {
        if (strncmp(de->d_name, "iio:device", 10) != 0) {
            continue;
        }
        char dev_dir[256];
        if (!fmt_path2(dev_dir, sizeof(dev_dir), REMEIZU_IIO_SYSFS_ROOT, de->d_name)) {
            continue;
        }

        char name_path[320];
        char dev_name[64];
        if (!fmt_path2(name_path, sizeof(name_path), dev_dir, "name") ||
            !sysfs_read_str(name_path, dev_name, sizeof(dev_name))) {
            (void)snprintf(dev_name, sizeof(dev_name), "%.63s", de->d_name);
        }

        DIR *sub = opendir(dev_dir);
        if (!sub) {
            continue;
        }
        unsigned int caps = 0U;
        struct dirent *fe;
        while ((fe = readdir(sub)) != NULL) {
            caps |= remeizu_iio_classify_filename(fe->d_name);
        }
        closedir(sub);

        static const unsigned int ordered_caps[5] = {
            REMEIZU_IIO_CAP_ACCEL,
            REMEIZU_IIO_CAP_GYRO,
            REMEIZU_IIO_CAP_MAGN,
            REMEIZU_IIO_CAP_LIGHT,
            REMEIZU_IIO_CAP_PROX,
        };
        for (size_t i = 0; i < 5U; i++) {
            if ((caps & ordered_caps[i]) != 0U) {
                add_iio_sensor(dev_dir, dev_name, de->d_name, ordered_caps[i]);
            }
        }
    }

    closedir(root);
    g_scanned = true;
}

/* ============================================================================
 * Event Queue & Polling/Trigger Worker Thread
 * ============================================================================ */
static void ring_push_locked(struct remeizu_sensors_device *sdev, const sensors_event_t *ev) {
    if (sdev->ring_count == REMEIZU_EVENT_RING_SIZE) {
        sdev->ring_head = (sdev->ring_head + 1U) % REMEIZU_EVENT_RING_SIZE;
        sdev->ring_count--;
    }
    sdev->ring[sdev->ring_tail] = *ev;
    sdev->ring_tail = (sdev->ring_tail + 1U) % REMEIZU_EVENT_RING_SIZE;
    sdev->ring_count++;
    pthread_cond_signal(&sdev->cond);
}

static void ring_purge_handle_locked(struct remeizu_sensors_device *sdev, int handle) {
    uint32_t old_count = sdev->ring_count;
    if (old_count == 0U) {
        return;
    }
    sensors_event_t kept[REMEIZU_EVENT_RING_SIZE];
    uint32_t new_count = 0U;
    for (uint32_t i = 0U; i < old_count; i++) {
        uint32_t idx = (sdev->ring_head + i) % REMEIZU_EVENT_RING_SIZE;
        const sensors_event_t *ev = &sdev->ring[idx];
        if (ev->type != SENSOR_TYPE_META_DATA && ev->sensor == handle) {
            continue;
        }
        kept[new_count++] = *ev;
    }
    for (uint32_t i = 0U; i < new_count; i++) {
        sdev->ring[i] = kept[i];
    }
    sdev->ring_head = 0U;
    sdev->ring_tail = new_count % REMEIZU_EVENT_RING_SIZE;
    sdev->ring_count = new_count;
}

static void wake_worker(struct remeizu_sensors_device *sdev) {
    char b = 1;
    if (sdev->wake_pipe[1] >= 0) {
        ssize_t rc;
        do {
            rc = write(sdev->wake_pipe[1], &b, 1);
        } while (rc < 0 && errno == EINTR);
    }
}

static bool sample_iio_sensor(struct iio_sensor_entry *ent, int64_t ts_ns,
                              sensors_event_t *out_ev) {
    memset(out_ev, 0, sizeof(*out_ev));
    out_ev->version = (int32_t)sizeof(sensors_event_t);
    out_ev->sensor = ent->desc.handle;
    out_ev->type = ent->desc.type;
    out_ev->timestamp = ts_ns;

    if (ent->desc.type == SENSOR_TYPE_ACCELEROMETER ||
        ent->desc.type == SENSOR_TYPE_GYROSCOPE ||
        ent->desc.type == SENSOR_TYPE_MAGNETIC_FIELD) {
        double raw[3];
        for (int i = 0; i < 3; i++) {
            if (!sysfs_read_double(ent->ch_path[i], &raw[i])) {
                return false;
            }
        }
        float xyz[3];
        if (ent->desc.type == SENSOR_TYPE_ACCELEROMETER) {
            remeizu_iio_convert_accel(raw, ent->offset, ent->scale, &ent->mount_mat, xyz);
            out_ev->acceleration.x = xyz[0];
            out_ev->acceleration.y = xyz[1];
            out_ev->acceleration.z = xyz[2];
            out_ev->acceleration.status = SENSOR_STATUS_ACCURACY_HIGH;
        } else if (ent->desc.type == SENSOR_TYPE_GYROSCOPE) {
            remeizu_iio_convert_gyro(raw, ent->offset, ent->scale, &ent->mount_mat, xyz);
            out_ev->gyro.x = xyz[0];
            out_ev->gyro.y = xyz[1];
            out_ev->gyro.z = xyz[2];
            out_ev->gyro.status = SENSOR_STATUS_ACCURACY_HIGH;
        } else {
            remeizu_iio_convert_magn_gauss(raw, ent->offset, ent->scale, &ent->mount_mat, xyz);
            out_ev->magnetic.x = xyz[0];
            out_ev->magnetic.y = xyz[1];
            out_ev->magnetic.z = xyz[2];
            out_ev->magnetic.status = SENSOR_STATUS_ACCURACY_HIGH;
        }
        return true;
    }

    if (ent->desc.type == SENSOR_TYPE_LIGHT) {
        double raw = 0.0;
        if (!sysfs_read_double(ent->ch_path[0], &raw)) {
            return false;
        }
        float lux = remeizu_iio_convert_light(raw, ent->offset[0], ent->scale[0], ent->is_processed);
        if (ent->has_last_scalar && lux == ent->last_scalar) {
            return false;
        }
        ent->has_last_scalar = true;
        ent->last_scalar = lux;
        out_ev->light = lux;
        return true;
    }

    if (ent->desc.type == SENSOR_TYPE_PROXIMITY) {
        double raw = 0.0;
        if (!sysfs_read_double(ent->ch_path[0], &raw)) {
            return false;
        }
        float cm = remeizu_iio_convert_proximity(raw, ent->offset[0], ent->scale[0],
                                                 ent->prox_threshold, ent->prox_high_near, false);
        if (ent->has_last_scalar && cm == ent->last_scalar) {
            return false;
        }
        ent->has_last_scalar = true;
        ent->last_scalar = cm;
        out_ev->distance = cm;
        return true;
    }

    return false;
}

static void *sensors_worker_thread(void *arg) {
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)arg;

    for (;;) {
        pthread_mutex_lock(&sdev->lock);
        if (sdev->stop_requested) {
            pthread_mutex_unlock(&sdev->lock);
            break;
        }

        int64_t now = now_boottime_ns();
        int64_t earliest_due = 0;
        bool any_active = false;
        unsigned int op_mode = __atomic_load_n(&g_operation_mode, __ATOMIC_ACQUIRE);

        for (int i = 0; i < g_sensor_count; i++) {
            struct iio_sensor_entry *ent = &g_sensors[i];
            if (!ent->active || op_mode == SENSOR_HAL_DATA_INJECTION_MODE) {
                continue;
            }
            any_active = true;
            if (now >= ent->next_sample_ns) {
                sensors_event_t ev;
                if (sample_iio_sensor(ent, now, &ev)) {
                    ring_push_locked(sdev, &ev);
                }
                int64_t step = ent->period_ns > 1000000LL ? ent->period_ns : 1000000LL;
                ent->next_sample_ns = now + step;
            }
            if (earliest_due == 0 || ent->next_sample_ns < earliest_due) {
                earliest_due = ent->next_sample_ns;
            }
        }
        pthread_mutex_unlock(&sdev->lock);

        int timeout_ms = -1;
        if (any_active) {
            int64_t delta_ns = earliest_due - now_boottime_ns();
            if (delta_ns <= 1000000LL) {
                timeout_ms = 1;
            } else if (delta_ns >= 60000000000LL) {
                timeout_ms = 60000;
            } else {
                timeout_ms = (int)(delta_ns / 1000000LL);
            }
        }

        struct pollfd pfd = {
            .fd     = sdev->wake_pipe[0],
            .events = POLLIN,
        };
        int prc = poll(&pfd, 1, timeout_ms);
        if (prc < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (prc > 0 && (pfd.revents & POLLIN) != 0) {
            char drain[32];
            while (read(sdev->wake_pipe[0], drain, sizeof(drain)) > 0) {
            }
        }
    }

    return NULL;
}

static struct iio_sensor_entry *find_sensor_by_handle(int handle) {
    for (int i = 0; i < g_sensor_count; i++) {
        if (g_sensors[i].desc.handle == handle) {
            return &g_sensors[i];
        }
    }
    return NULL;
}

/* ============================================================================
 * Android Sensors HAL v1.3 Device Callbacks
 * ============================================================================ */
static int sensors_activate(struct sensors_poll_device_t *dev, int handle, int enabled) {
    if (!dev) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;
    pthread_mutex_lock(&sdev->lock);
    struct iio_sensor_entry *ent = find_sensor_by_handle(handle);
    if (!ent) {
        pthread_mutex_unlock(&sdev->lock);
        return -EINVAL;
    }

    ring_purge_handle_locked(sdev, handle);
    ent->active = (enabled != 0);
    ent->has_last_scalar = false;
    ent->next_sample_ns = now_boottime_ns();
    pthread_mutex_unlock(&sdev->lock);
    wake_worker(sdev);
    return 0;
}

static void sensors_set_delay_locked(struct iio_sensor_entry *ent, int64_t sampling_period_ns) {
    int64_t min_ns = (ent->desc.minDelay > 0) ? ((int64_t)ent->desc.minDelay * 1000LL) : 10000000LL;
    int64_t max_ns = (ent->desc.maxDelay > 0) ? ((int64_t)ent->desc.maxDelay * 1000LL) : 1000000000LL;
    if (sampling_period_ns < min_ns) {
        sampling_period_ns = min_ns;
    }
    if (sampling_period_ns > max_ns) {
        sampling_period_ns = max_ns;
    }
    ent->period_ns = sampling_period_ns;

    int64_t due_cap = now_boottime_ns() + sampling_period_ns;
    if (ent->next_sample_ns > due_cap) {
        ent->next_sample_ns = due_cap;
    }

    /* Best-effort hardware ODR update via IIO sampling_frequency sysfs */
    if (sampling_period_ns > 0) {
        char freq_path[320];
        if (fmt_path2(freq_path, sizeof(freq_path), ent->iio_dir, "sampling_frequency")) {
            sysfs_write_double(freq_path, 1e9 / (double)sampling_period_ns);
        }
    }
}

static int sensors_set_delay(struct sensors_poll_device_t *dev, int handle,
                             int64_t sampling_period_ns) {
    if (!dev || sampling_period_ns < 0) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;
    pthread_mutex_lock(&sdev->lock);
    struct iio_sensor_entry *ent = find_sensor_by_handle(handle);
    if (!ent) {
        pthread_mutex_unlock(&sdev->lock);
        return -EINVAL;
    }

    sensors_set_delay_locked(ent, sampling_period_ns);
    pthread_mutex_unlock(&sdev->lock);
    wake_worker(sdev);
    return 0;
}

static int sensors_batch(struct sensors_poll_device_1 *dev, int handle, int flags,
                         int64_t sampling_period_ns, int64_t max_report_latency_ns) {
    if (!dev || sampling_period_ns < 0 || max_report_latency_ns < 0) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;
    pthread_mutex_lock(&sdev->lock);
    struct iio_sensor_entry *ent = find_sensor_by_handle(handle);
    if (!ent) {
        pthread_mutex_unlock(&sdev->lock);
        return -EINVAL;
    }
    if ((flags & SENSORS_BATCH_DRY_RUN) != 0) {
        pthread_mutex_unlock(&sdev->lock);
        return 0;
    }
    ent->max_latency_ns = max_report_latency_ns;
    sensors_set_delay_locked(ent, sampling_period_ns);
    pthread_mutex_unlock(&sdev->lock);
    wake_worker(sdev);
    return 0;
}

static int sensors_flush(struct sensors_poll_device_1 *dev, int handle) {
    if (!dev) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;
    pthread_mutex_lock(&sdev->lock);
    struct iio_sensor_entry *ent = find_sensor_by_handle(handle);
    if (!ent || !ent->active) {
        pthread_mutex_unlock(&sdev->lock);
        return -EINVAL;
    }

    sensors_event_t meta;
    memset(&meta, 0, sizeof(meta));
    meta.version = (int32_t)sizeof(sensors_event_t);
    meta.sensor = 0;
    meta.type = SENSOR_TYPE_META_DATA;
    meta.timestamp = 0;
    meta.meta_data.what = META_DATA_FLUSH_COMPLETE;
    meta.meta_data.sensor = handle;
    ring_push_locked(sdev, &meta);

    pthread_mutex_unlock(&sdev->lock);
    return 0;
}

static int sensors_inject_data(struct sensors_poll_device_1 *dev, const sensors_event_t *data) {
    if (!dev || !data) {
        return -EINVAL;
    }
    if (__atomic_load_n(&g_operation_mode, __ATOMIC_ACQUIRE) != SENSOR_HAL_DATA_INJECTION_MODE) {
        return -EPERM;
    }
    if (data->version != (int32_t)sizeof(sensors_event_t)) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;
    pthread_mutex_lock(&sdev->lock);
    if (data->type != SENSOR_TYPE_META_DATA && !find_sensor_by_handle(data->sensor)) {
        pthread_mutex_unlock(&sdev->lock);
        return -EINVAL;
    }
    ring_push_locked(sdev, data);
    pthread_mutex_unlock(&sdev->lock);
    return 0;
}

static int sensors_poll(struct sensors_poll_device_t *dev, sensors_event_t *data, int count) {
    if (!dev || !data || count <= 0) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)dev;

    pthread_mutex_lock(&sdev->lock);
    while (sdev->ring_count == 0U && !sdev->stop_requested) {
        pthread_cond_wait(&sdev->cond, &sdev->lock);
    }

    int emitted = 0;
    while (emitted < count && sdev->ring_count > 0U) {
        data[emitted++] = sdev->ring[sdev->ring_head];
        sdev->ring_head = (sdev->ring_head + 1U) % REMEIZU_EVENT_RING_SIZE;
        sdev->ring_count--;
    }
    pthread_mutex_unlock(&sdev->lock);
    return emitted;
}

static int sensors_close_dev(hw_device_t *device) {
    if (!device) {
        return -EINVAL;
    }
    struct remeizu_sensors_device *sdev = (struct remeizu_sensors_device *)device;
    pthread_mutex_lock(&sdev->lock);
    sdev->stop_requested = true;
    pthread_cond_broadcast(&sdev->cond);
    pthread_mutex_unlock(&sdev->lock);

    wake_worker(sdev);
    if (sdev->worker_running) {
        pthread_join(sdev->worker, NULL);
    }
    for (int i = 0; i < g_sensor_count; i++) {
        g_sensors[i].active = false;
        g_sensors[i].has_last_scalar = false;
    }
    if (sdev->wake_pipe[0] >= 0) {
        close(sdev->wake_pipe[0]);
    }
    if (sdev->wake_pipe[1] >= 0) {
        close(sdev->wake_pipe[1]);
    }
    pthread_cond_destroy(&sdev->cond);
    pthread_mutex_destroy(&sdev->lock);
    free(sdev);
    return 0;
}

/* ============================================================================
 * Sensors Module Entry Points
 * ============================================================================ */
static int sensors_get_list(struct sensors_module_t *module, struct sensor_t const **list) {
    (void)module;
    if (!list) {
        return -EINVAL;
    }
    pthread_mutex_lock(&g_scan_lock);
    scan_iio_devices_locked();
    *list = g_sensor_list;
    int count = g_sensor_count;
    pthread_mutex_unlock(&g_scan_lock);
    return count;
}

static int sensors_set_op_mode(unsigned int mode) {
    if (mode != SENSOR_HAL_NORMAL_MODE && mode != SENSOR_HAL_DATA_INJECTION_MODE) {
        return -EINVAL;
    }
    __atomic_store_n(&g_operation_mode, mode, __ATOMIC_RELEASE);
    return 0;
}

static int sensors_mod_open(const hw_module_t *module, const char *id, hw_device_t **device) {
    if (!module || !id || !device || strcmp(id, SENSORS_HARDWARE_POLL) != 0) {
        return -EINVAL;
    }

    pthread_mutex_lock(&g_scan_lock);
    scan_iio_devices_locked();
    for (int i = 0; i < g_sensor_count; i++) {
        g_sensors[i].active = false;
        g_sensors[i].has_last_scalar = false;
    }
    pthread_mutex_unlock(&g_scan_lock);

    struct remeizu_sensors_device *sdev = calloc(1, sizeof(*sdev));
    if (!sdev) {
        return -ENOMEM;
    }
    sdev->wake_pipe[0] = -1;
    sdev->wake_pipe[1] = -1;

    if (pipe(sdev->wake_pipe) != 0) {
        int err = errno ? errno : EIO;
        free(sdev);
        return -err;
    }
    (void)fcntl(sdev->wake_pipe[0], F_SETFD, FD_CLOEXEC);
    (void)fcntl(sdev->wake_pipe[1], F_SETFD, FD_CLOEXEC);
    (void)fcntl(sdev->wake_pipe[0], F_SETFL, O_NONBLOCK);
    (void)fcntl(sdev->wake_pipe[1], F_SETFL, O_NONBLOCK);

    int err = pthread_mutex_init(&sdev->lock, NULL);
    if (err != 0) {
        close(sdev->wake_pipe[0]);
        close(sdev->wake_pipe[1]);
        free(sdev);
        return -err;
    }
    err = pthread_cond_init(&sdev->cond, NULL);
    if (err != 0) {
        pthread_mutex_destroy(&sdev->lock);
        close(sdev->wake_pipe[0]);
        close(sdev->wake_pipe[1]);
        free(sdev);
        return -err;
    }

    sdev->base.common.tag     = HARDWARE_DEVICE_TAG;
    sdev->base.common.version = SENSORS_DEVICE_API_VERSION_1_3;
    sdev->base.common.module  = (hw_module_t *)module;
    sdev->base.common.close   = sensors_close_dev;

    sdev->base.activate           = sensors_activate;
    sdev->base.setDelay           = sensors_set_delay;
    sdev->base.poll               = sensors_poll;
    sdev->base.batch              = sensors_batch;
    sdev->base.flush              = sensors_flush;
    sdev->base.inject_sensor_data = sensors_inject_data;

    err = pthread_create(&sdev->worker, NULL, sensors_worker_thread, sdev);
    if (err != 0) {
        pthread_cond_destroy(&sdev->cond);
        pthread_mutex_destroy(&sdev->lock);
        close(sdev->wake_pipe[0]);
        close(sdev->wake_pipe[1]);
        free(sdev);
        return -err;
    }
    sdev->worker_running = true;

    *device = &sdev->base.common;
    return 0;
}

static struct hw_module_methods_t g_sensors_module_methods = {
    .open = sensors_mod_open,
};

__attribute__((visibility("default")))
struct sensors_module_t HAL_MODULE_INFO_SYM = {
    .common = {
        .tag                = HARDWARE_MODULE_TAG,
        .module_api_version = SENSORS_MODULE_API_VERSION_0_1,
        .hal_api_version    = HARDWARE_HAL_API_VERSION,
        .id                 = SENSORS_HARDWARE_MODULE_ID,
        .name               = "ReMeizu Open-Source Linux IIO Sensors HAL",
        .author             = "ReMeizu Open Source Project",
        .methods            = &g_sensors_module_methods,
    },
    .get_sensors_list   = sensors_get_list,
    .set_operation_mode = sensors_set_op_mode,
};

_Static_assert(sizeof(HMI) == sizeof(struct sensors_module_t), "missing sensors HMI");
