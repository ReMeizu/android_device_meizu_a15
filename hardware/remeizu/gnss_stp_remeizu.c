/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * gnss_stp_remeizu.c - Open-Source MediaTek STP GNSS HAL (gps.remeizu_open.so)
 *
 * Clean-room open-source GNSS HAL implementing Android gps_device_t / GpsInterface:
 *   - Reads NMEA-0183 sentences ($GPGGA, $GPRMC, $GPGSV, $GNGGA, $GNRMC, $GPGSA)
 *     from MediaTek CONNSYS STP GPS character device (/dev/stpgps)
 *   - Parses latitude, longitude, altitude, speed, bearing, horizontal accuracy,
 *     UTC timestamp, and per-constellation satellite info into Android
 *     GpsLocation and GnssSvStatus callbacks
 */

#include <errno.h>
#include <fcntl.h>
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

#define REMEIZU_NMEA_PARSER_IMPL
#include "gnss_nmea_parser.h"

/* ============================================================================
 * Minimal self-contained Android GPS/GNSS HAL ABI
 * (binary-compatible with hardware/gps.h & hardware/gnss-base.h)
 * ============================================================================ */
#define GPS_HARDWARE_MODULE_ID        "gps"
#define GPS_DEBUG_INTERFACE           "gps-debug"

typedef uint32_t GpsPositionMode;
typedef uint32_t GpsPositionRecurrence;
typedef uint16_t GpsStatusValue;
typedef uint16_t GpsAidingData;

enum {
    GPS_CAPABILITY_SCHEDULING     = (1U << 0),
    GPS_CAPABILITY_SINGLE_SHOT    = (1U << 3),
    GPS_CAPABILITY_ON_DEMAND_TIME = (1U << 4),
};

enum {
    GPS_STATUS_NONE          = 0,
    GPS_STATUS_SESSION_BEGIN = 1,
    GPS_STATUS_SESSION_END   = 2,
    GPS_STATUS_ENGINE_ON     = 3,
    GPS_STATUS_ENGINE_OFF    = 4,
};

typedef struct {
    size_t         size;
    GpsStatusValue status;
} GpsStatus;

typedef struct {
    size_t size;
    int    prn;
    float  snr;
    float  elevation;
    float  azimuth;
} GpsSvInfo;

typedef struct {
    size_t    size;
    int       num_svs;
    GpsSvInfo sv_list[GPS_MAX_SVS];
    uint32_t  ephemeris_mask;
    uint32_t  almanac_mask;
    uint32_t  used_in_fix_mask;
} GpsSvStatus;

typedef struct {
    size_t   size;
    uint16_t year_of_hw;
} GnssSystemInfo;

typedef void (*gps_location_callback)(GpsLocation *location);
typedef void (*gps_status_callback)(GpsStatus *status);
typedef void (*gps_sv_status_callback)(GpsSvStatus *sv_info);
typedef void (*gnss_sv_status_callback)(GnssSvStatus *sv_info);
typedef void (*gps_nmea_callback)(GpsUtcTime timestamp, const char *nmea, int length);
typedef void (*gps_set_capabilities)(uint32_t capabilities);
typedef void (*gps_acquire_wakelock)(void);
typedef void (*gps_release_wakelock)(void);
typedef void (*gps_request_utc_time)(void);
typedef pthread_t (*gps_create_thread)(const char *name, void (*start)(void *), void *arg);
typedef void (*gnss_set_system_info)(const GnssSystemInfo *info);

typedef struct {
    size_t                  size;
    gps_location_callback   location_cb;
    gps_status_callback     status_cb;
    gps_sv_status_callback  sv_status_cb;
    gps_nmea_callback       nmea_cb;
    gps_set_capabilities    set_capabilities_cb;
    gps_acquire_wakelock    acquire_wakelock_cb;
    gps_release_wakelock    release_wakelock_cb;
    gps_create_thread       create_thread_cb;
    gps_request_utc_time    request_utc_time_cb;
    gnss_set_system_info    set_system_info_cb;
    gnss_sv_status_callback gnss_sv_status_cb;
} GpsCallbacks;

typedef struct {
    size_t size;
    int    (*init)(GpsCallbacks *callbacks);
    int    (*start)(void);
    int    (*stop)(void);
    void   (*cleanup)(void);
    int    (*inject_time)(GpsUtcTime time, int64_t timeReference, int uncertainty);
    int    (*inject_location)(double latitude, double longitude, float accuracy);
    void   (*delete_aiding_data)(GpsAidingData flags);
    int    (*set_position_mode)(GpsPositionMode mode, GpsPositionRecurrence recurrence,
                                uint32_t min_interval, uint32_t preferred_accuracy,
                                uint32_t preferred_time);
    const void *(*get_extension)(const char *name);
} GpsInterface;

typedef struct {
    size_t size;
    size_t (*get_internal_state)(char *buffer, size_t bufferSize);
} GpsDebugInterface;

struct gps_device_t {
    struct hw_device_t common;
    const GpsInterface *(*get_gps_interface)(struct gps_device_t *dev);
};

#ifdef __LP64__
_Static_assert(sizeof(hw_module_t) == 248, "libhardware module size");
_Static_assert(sizeof(hw_device_t) == 120, "libhardware device size");
_Static_assert(offsetof(hw_device_t, close) == 112, "libhardware close offset");
_Static_assert(sizeof(GpsLocation) == 64, "GpsLocation size");
_Static_assert(offsetof(GpsLocation, flags) == 8, "GpsLocation flags");
_Static_assert(offsetof(GpsLocation, latitude) == 16, "GpsLocation latitude");
_Static_assert(offsetof(GpsLocation, speed) == 40, "GpsLocation speed");
_Static_assert(offsetof(GpsLocation, timestamp) == 56, "GpsLocation timestamp");
_Static_assert(sizeof(GpsStatus) == 16, "GpsStatus size");
_Static_assert(sizeof(GpsSvInfo) == 24, "GpsSvInfo size");
_Static_assert(sizeof(GnssSvInfo) == 32, "GnssSvInfo size");
_Static_assert(offsetof(GnssSvInfo, svid) == 8, "GnssSvInfo svid");
_Static_assert(offsetof(GnssSvInfo, constellation) == 10, "GnssSvInfo constellation");
_Static_assert(offsetof(GnssSvInfo, c_n0_dbhz) == 12, "GnssSvInfo c_n0_dbhz");
_Static_assert(offsetof(GnssSvInfo, flags) == 24, "GnssSvInfo flags");
_Static_assert(sizeof(GpsSvStatus) == 800, "GpsSvStatus size");
_Static_assert(sizeof(GnssSvStatus) == 2064, "GnssSvStatus size");
_Static_assert(sizeof(GnssSystemInfo) == 16, "GnssSystemInfo size");
_Static_assert(sizeof(GpsCallbacks) == 96, "GpsCallbacks size");
_Static_assert(offsetof(GpsCallbacks, create_thread_cb) == 64, "GpsCallbacks create_thread");
_Static_assert(offsetof(GpsCallbacks, set_system_info_cb) == 80, "GpsCallbacks sysinfo");
_Static_assert(offsetof(GpsCallbacks, gnss_sv_status_cb) == 88, "GpsCallbacks gnss_sv");
_Static_assert(sizeof(GpsInterface) == 80, "GpsInterface size");
_Static_assert(offsetof(GpsInterface, get_extension) == 72, "GpsInterface get_extension");
_Static_assert(sizeof(GpsDebugInterface) == 16, "GpsDebugInterface size");
_Static_assert(sizeof(struct gps_device_t) == 128, "gps_device_t size");
_Static_assert(offsetof(struct gps_device_t, get_gps_interface) == 120, "get_gps_interface");
#endif

/* ============================================================================
 * STP GNSS Runtime State
 * ============================================================================ */
#define REMEIZU_STPGPS_DEV "/dev/stpgps"

enum gnss_cmd {
    GNSS_CMD_START = 'S',
    GNSS_CMD_STOP  = 'P',
    GNSS_CMD_QUIT  = 'Q',
};

struct remeizu_gnss_state {
    pthread_mutex_t       lock;
    bool                  initialized;
    bool                  cleaning_up;
    bool                  started;
    bool                  quit_requested;
    bool                  thread_started;
    GpsCallbacks          cb;
    pthread_t             thread;
    int                   cmd_pipe[2];
    int                   gps_fd;
    uint32_t              min_interval_ms;
    int64_t               last_report_mono_ms;
    bool                  has_reported;
    uint64_t              sentences_parsed;
    uint64_t              fixes_reported;
    remeizu_nmea_parser_t parser;
};

static struct remeizu_gnss_state g_gnss = {
    .lock            = PTHREAD_MUTEX_INITIALIZER,
    .cmd_pipe        = {-1, -1},
    .gps_fd          = -1,
    .min_interval_ms = 1000U,
};

static int64_t now_utc_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000LL);
}

static int64_t now_mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000LL);
}

static void notify_status(GpsStatusValue status_val) {
    if (g_gnss.cb.status_cb) {
        GpsStatus st;
        memset(&st, 0, sizeof(st));
        st.size = sizeof(st);
        st.status = status_val;
        g_gnss.cb.status_cb(&st);
    }
}

static void emit_legacy_sv_status(const GnssSvStatus *gnss_sv) {
    if (!g_gnss.cb.sv_status_cb) {
        return;
    }
    GpsSvStatus legacy;
    memset(&legacy, 0, sizeof(legacy));
    legacy.size = sizeof(legacy);
    for (int i = 0; i < gnss_sv->num_svs && legacy.num_svs < (int)GPS_MAX_SVS; i++) {
        const GnssSvInfo *src = &gnss_sv->gnss_sv_list[i];
        if (src->constellation != GNSS_CONSTELLATION_GPS) {
            continue;
        }
        GpsSvInfo *dst = &legacy.sv_list[legacy.num_svs++];
        dst->size = sizeof(*dst);
        dst->prn = src->svid;
        dst->snr = src->c_n0_dbhz;
        dst->elevation = src->elevation;
        dst->azimuth = src->azimuth;
        if (src->svid >= 1 && src->svid <= 32 &&
            (src->flags & GNSS_SV_FLAGS_USED_IN_FIX) != 0U) {
            legacy.used_in_fix_mask |= (1U << (src->svid - 1));
        }
    }
    g_gnss.cb.sv_status_cb(&legacy);
}

static void process_nmea_line(const char *line, size_t len) {
    if (len == 0U || line[0] != '$') {
        return;
    }

    int64_t utc_ms = now_utc_ms();
    int64_t mono_ms = now_mono_ms();
    if (g_gnss.cb.nmea_cb) {
        g_gnss.cb.nmea_cb(utc_ms, line, (int)len);
    }

    unsigned int flags = remeizu_nmea_parse_sentence(&g_gnss.parser, line, len);
    if ((flags & REMEIZU_NMEA_PARSED_INVALID) != 0U) {
        return;
    }

    pthread_mutex_lock(&g_gnss.lock);
    g_gnss.sentences_parsed++;
    uint32_t min_interval = g_gnss.min_interval_ms;
    pthread_mutex_unlock(&g_gnss.lock);

    if ((flags & REMEIZU_NMEA_PARSED_LOCATION) != 0U) {
        if (g_gnss.parser.location.timestamp == 0) {
            g_gnss.parser.location.timestamp = utc_ms;
        }
        if (!g_gnss.has_reported || mono_ms - g_gnss.last_report_mono_ms >= (int64_t)min_interval) {
            g_gnss.last_report_mono_ms = mono_ms;
            g_gnss.has_reported = true;
            pthread_mutex_lock(&g_gnss.lock);
            g_gnss.fixes_reported++;
            pthread_mutex_unlock(&g_gnss.lock);
            if (g_gnss.cb.location_cb) {
                GpsLocation loc = g_gnss.parser.location;
                g_gnss.cb.location_cb(&loc);
            }
        }
    }

    if ((flags & REMEIZU_NMEA_PARSED_SV_STATUS) != 0U) {
        GnssSvStatus sv = g_gnss.parser.sv_status;
        if (g_gnss.cb.gnss_sv_status_cb) {
            g_gnss.cb.gnss_sv_status_cb(&sv);
        } else {
            emit_legacy_sv_status(&sv);
        }
    }
}

static void feed_nmea_chunk(const char *buf, ssize_t n) {
    for (ssize_t i = 0; i < n; i++) {
        char c = buf[i];
        if (c == '$') {
            g_gnss.parser.line_len = 0U;
            g_gnss.parser.line_overflow = false;
            g_gnss.parser.line_buf[g_gnss.parser.line_len++] = c;
            continue;
        }
        if (c == '\n' || c == '\r') {
            if (g_gnss.parser.line_len > 0U && !g_gnss.parser.line_overflow) {
                g_gnss.parser.line_buf[g_gnss.parser.line_len] = '\0';
                process_nmea_line(g_gnss.parser.line_buf, g_gnss.parser.line_len);
            }
            g_gnss.parser.line_len = 0U;
            g_gnss.parser.line_overflow = false;
            continue;
        }
        if (g_gnss.parser.line_len > 0U && !g_gnss.parser.line_overflow) {
            if (c == '\0' || g_gnss.parser.line_len + 1U >= REMEIZU_NMEA_MAX_LINE) {
                g_gnss.parser.line_overflow = true;
            } else {
                g_gnss.parser.line_buf[g_gnss.parser.line_len++] = c;
            }
        }
    }
}

static int open_stpgps_device(void) {
    const char *override = getenv("REMEIZU_GNSS_DEV");
    if (override && override[0] != '\0') {
        int fd = open(override, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0) {
            return fd;
        }
        return open(override, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    }
    int fd = open(REMEIZU_STPGPS_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd >= 0) {
        return fd;
    }
    return open("/dev/gps", O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
}

static void gnss_worker_main(void *arg) {
    (void)arg;
    bool running = true;
    bool active = false;
    bool wakelock_held = false;
    bool reopen_backoff = false;

    while (running) {
        pthread_mutex_lock(&g_gnss.lock);
        bool quit_now = g_gnss.quit_requested;
        pthread_mutex_unlock(&g_gnss.lock);
        if (quit_now) {
            break;
        }

        struct pollfd pfds[2];
        nfds_t nfds = 1;
        pfds[0].fd = g_gnss.cmd_pipe[0];
        pfds[0].events = POLLIN;
        pfds[0].revents = 0;

        int timeout_ms = -1;
        if (active) {
            if (g_gnss.gps_fd < 0 && !reopen_backoff) {
                g_gnss.gps_fd = open_stpgps_device();
            }
            if (g_gnss.gps_fd >= 0) {
                pfds[1].fd = g_gnss.gps_fd;
                pfds[1].events = POLLIN;
                pfds[1].revents = 0;
                nfds = 2;
            } else {
                timeout_ms = reopen_backoff ? 50 : 500;
            }
        }

        int rc = poll(pfds, nfds, timeout_ms);
        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (rc == 0) {
            reopen_backoff = false;
            continue;
        }

        if ((pfds[0].revents & POLLIN) != 0) {
            char cmd = 0;
            while (read(g_gnss.cmd_pipe[0], &cmd, 1) == 1) {
                if (cmd == GNSS_CMD_START && !active) {
                    active = true;
                    reopen_backoff = false;
                    g_gnss.has_reported = false;
                    g_gnss.last_report_mono_ms = 0;
                    remeizu_nmea_init(&g_gnss.parser);
                    if (g_gnss.cb.acquire_wakelock_cb && !wakelock_held) {
                        g_gnss.cb.acquire_wakelock_cb();
                        wakelock_held = true;
                    }
                    notify_status(GPS_STATUS_ENGINE_ON);
                    notify_status(GPS_STATUS_SESSION_BEGIN);
                } else if (cmd == GNSS_CMD_STOP && active) {
                    active = false;
                    reopen_backoff = false;
                    if (g_gnss.gps_fd >= 0) {
                        close(g_gnss.gps_fd);
                        g_gnss.gps_fd = -1;
                    }
                    notify_status(GPS_STATUS_SESSION_END);
                    notify_status(GPS_STATUS_ENGINE_OFF);
                    if (g_gnss.cb.release_wakelock_cb && wakelock_held) {
                        g_gnss.cb.release_wakelock_cb();
                        wakelock_held = false;
                    }
                } else if (cmd == GNSS_CMD_QUIT) {
                    running = false;
                    break;
                }
            }
        }

        if (running && active && nfds == 2 && g_gnss.gps_fd >= 0 &&
            (pfds[1].revents & (POLLIN | POLLERR | POLLHUP | POLLNVAL)) != 0) {
            bool close_dev = false;
            if ((pfds[1].revents & POLLIN) != 0) {
                char buf[512];
                ssize_t n = read(g_gnss.gps_fd, buf, sizeof(buf));
                if (n > 0) {
                    feed_nmea_chunk(buf, n);
                } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) {
                    close_dev = true;
                }
            } else {
                close_dev = true;
            }
            if (close_dev) {
                close(g_gnss.gps_fd);
                g_gnss.gps_fd = -1;
                reopen_backoff = true;
            }
        }
    }

    if (g_gnss.gps_fd >= 0) {
        close(g_gnss.gps_fd);
        g_gnss.gps_fd = -1;
    }
    if (active) {
        notify_status(GPS_STATUS_SESSION_END);
        notify_status(GPS_STATUS_ENGINE_OFF);
    }
    if (wakelock_held && g_gnss.cb.release_wakelock_cb) {
        g_gnss.cb.release_wakelock_cb();
    }
}

static void *gnss_pthread_trampoline(void *arg) {
    gnss_worker_main(arg);
    return NULL;
}

static void gnss_send_cmd(char cmd) {
    if (g_gnss.cmd_pipe[1] >= 0) {
        ssize_t rc;
        do {
            rc = write(g_gnss.cmd_pipe[1], &cmd, 1);
        } while (rc < 0 && errno == EINTR);
    }
}

/* ============================================================================
 * Android GpsInterface Implementation
 * ============================================================================ */
static int gnss_init(GpsCallbacks *callbacks) {
    if (!callbacks) {
        return -1;
    }
    if (callbacks->size != 0U && callbacks->size < sizeof(size_t)) {
        return -1;
    }

    pthread_mutex_lock(&g_gnss.lock);
    if (g_gnss.cleaning_up) {
        pthread_mutex_unlock(&g_gnss.lock);
        return -1;
    }
    if (g_gnss.initialized) {
        pthread_mutex_unlock(&g_gnss.lock);
        return 0;
    }

    memset(&g_gnss.cb, 0, sizeof(g_gnss.cb));
    size_t copy_sz = callbacks->size;
    if (copy_sz == 0U || copy_sz > sizeof(g_gnss.cb)) {
        copy_sz = sizeof(g_gnss.cb);
    }
    memcpy(&g_gnss.cb, callbacks, copy_sz);
    remeizu_nmea_init(&g_gnss.parser);
    g_gnss.started = false;
    g_gnss.quit_requested = false;
    g_gnss.has_reported = false;
    g_gnss.last_report_mono_ms = 0;
    g_gnss.sentences_parsed = 0;
    g_gnss.fixes_reported = 0;

    if (pipe(g_gnss.cmd_pipe) != 0) {
        pthread_mutex_unlock(&g_gnss.lock);
        return -1;
    }
    (void)fcntl(g_gnss.cmd_pipe[0], F_SETFD, FD_CLOEXEC);
    (void)fcntl(g_gnss.cmd_pipe[1], F_SETFD, FD_CLOEXEC);
    (void)fcntl(g_gnss.cmd_pipe[0], F_SETFL, O_NONBLOCK);
    (void)fcntl(g_gnss.cmd_pipe[1], F_SETFL, O_NONBLOCK);

    if (g_gnss.cb.create_thread_cb) {
        g_gnss.thread = g_gnss.cb.create_thread_cb("remeizu_gnss", gnss_worker_main, NULL);
        if (g_gnss.thread == (pthread_t)0) {
            close(g_gnss.cmd_pipe[0]);
            close(g_gnss.cmd_pipe[1]);
            g_gnss.cmd_pipe[0] = -1;
            g_gnss.cmd_pipe[1] = -1;
            pthread_mutex_unlock(&g_gnss.lock);
            return -1;
        }
        g_gnss.thread_started = true;
    } else if (pthread_create(&g_gnss.thread, NULL, gnss_pthread_trampoline, NULL) == 0) {
        g_gnss.thread_started = true;
    } else {
        close(g_gnss.cmd_pipe[0]);
        close(g_gnss.cmd_pipe[1]);
        g_gnss.cmd_pipe[0] = -1;
        g_gnss.cmd_pipe[1] = -1;
        pthread_mutex_unlock(&g_gnss.lock);
        return -1;
    }

    gps_set_capabilities caps_cb = g_gnss.cb.set_capabilities_cb;
    gnss_set_system_info sysinfo_cb = g_gnss.cb.set_system_info_cb;
    g_gnss.initialized = true;
    pthread_mutex_unlock(&g_gnss.lock);

    if (caps_cb) {
        caps_cb(GPS_CAPABILITY_SCHEDULING |
                GPS_CAPABILITY_SINGLE_SHOT |
                GPS_CAPABILITY_ON_DEMAND_TIME);
    }
    if (sysinfo_cb) {
        GnssSystemInfo sysinfo = {
            .size       = sizeof(GnssSystemInfo),
            .year_of_hw = 2016,
        };
        sysinfo_cb(&sysinfo);
    }
    return 0;
}

static int gnss_start(void) {
    pthread_mutex_lock(&g_gnss.lock);
    if (!g_gnss.initialized || g_gnss.cleaning_up) {
        pthread_mutex_unlock(&g_gnss.lock);
        return -1;
    }
    g_gnss.started = true;
    gnss_send_cmd(GNSS_CMD_START);
    pthread_mutex_unlock(&g_gnss.lock);
    return 0;
}

static int gnss_stop(void) {
    pthread_mutex_lock(&g_gnss.lock);
    if (!g_gnss.initialized || g_gnss.cleaning_up) {
        pthread_mutex_unlock(&g_gnss.lock);
        return -1;
    }
    g_gnss.started = false;
    gnss_send_cmd(GNSS_CMD_STOP);
    pthread_mutex_unlock(&g_gnss.lock);
    return 0;
}

static void gnss_cleanup(void) {
    pthread_mutex_lock(&g_gnss.lock);
    if (!g_gnss.initialized || g_gnss.cleaning_up) {
        pthread_mutex_unlock(&g_gnss.lock);
        return;
    }
    g_gnss.cleaning_up = true;
    g_gnss.started = false;
    g_gnss.quit_requested = true;
    gnss_send_cmd(GNSS_CMD_STOP);
    gnss_send_cmd(GNSS_CMD_QUIT);
    bool join_worker = g_gnss.thread_started;
    pthread_t tid = g_gnss.thread;
    g_gnss.thread_started = false;
    pthread_mutex_unlock(&g_gnss.lock);

    if (join_worker) {
        pthread_join(tid, NULL);
    }
    pthread_mutex_lock(&g_gnss.lock);
    if (g_gnss.cmd_pipe[0] >= 0) {
        close(g_gnss.cmd_pipe[0]);
        g_gnss.cmd_pipe[0] = -1;
    }
    if (g_gnss.cmd_pipe[1] >= 0) {
        close(g_gnss.cmd_pipe[1]);
        g_gnss.cmd_pipe[1] = -1;
    }
    g_gnss.initialized = false;
    g_gnss.cleaning_up = false;
    g_gnss.quit_requested = false;
    pthread_mutex_unlock(&g_gnss.lock);
}

static int gnss_inject_time(GpsUtcTime time_ms, int64_t time_ref, int uncertainty) {
    (void)time_ms;
    (void)time_ref;
    if (uncertainty < 0) {
        return -EINVAL;
    }
    return 0;
}

static int gnss_inject_location(double latitude, double longitude, float accuracy) {
    if (!isfinite(latitude) || latitude < -90.0 || latitude > 90.0 ||
        !isfinite(longitude) || longitude < -180.0 || longitude > 180.0 ||
        !isfinite(accuracy) || accuracy < 0.0f) {
        return -EINVAL;
    }
    return 0;
}

static void gnss_delete_aiding_data(GpsAidingData flags) {
    (void)flags;
}

static int gnss_set_position_mode(GpsPositionMode mode, GpsPositionRecurrence recurrence,
                                  uint32_t min_interval, uint32_t preferred_accuracy,
                                  uint32_t preferred_time) {
    (void)mode;
    (void)recurrence;
    (void)preferred_accuracy;
    (void)preferred_time;
    pthread_mutex_lock(&g_gnss.lock);
    g_gnss.min_interval_ms = (min_interval > 0U) ? min_interval : 1000U;
    pthread_mutex_unlock(&g_gnss.lock);
    return 0;
}

static size_t gnss_debug_get_internal_state(char *buffer, size_t buffer_size) {
    if (!buffer || buffer_size == 0U) {
        return 0U;
    }
    pthread_mutex_lock(&g_gnss.lock);
    int started = g_gnss.started ? 1 : 0;
    unsigned long long sentences = (unsigned long long)g_gnss.sentences_parsed;
    unsigned long long fixes = (unsigned long long)g_gnss.fixes_reported;
    pthread_mutex_unlock(&g_gnss.lock);

    int n = snprintf(buffer, buffer_size,
                     "ReMeizu STP GNSS HAL: started=%d sentences=%llu fixes=%llu\n",
                     started, sentences, fixes);
    if (n <= 0) {
        return 0U;
    }
    return ((size_t)n >= buffer_size) ? (buffer_size - 1U) : (size_t)n;
}

static const GpsDebugInterface g_gps_debug_interface = {
    .size               = sizeof(GpsDebugInterface),
    .get_internal_state = gnss_debug_get_internal_state,
};

static const void *gnss_get_extension(const char *name) {
    if (name && strcmp(name, GPS_DEBUG_INTERFACE) == 0) {
        return &g_gps_debug_interface;
    }
    return NULL;
}

static const GpsInterface g_gps_interface = {
    .size               = sizeof(GpsInterface),
    .init               = gnss_init,
    .start              = gnss_start,
    .stop               = gnss_stop,
    .cleanup            = gnss_cleanup,
    .inject_time        = gnss_inject_time,
    .inject_location    = gnss_inject_location,
    .delete_aiding_data = gnss_delete_aiding_data,
    .set_position_mode  = gnss_set_position_mode,
    .get_extension      = gnss_get_extension,
};

static const GpsInterface *gps_dev_get_interface(struct gps_device_t *dev) {
    (void)dev;
    return &g_gps_interface;
}

static int gps_dev_close(hw_device_t *device) {
    if (!device) {
        return -EINVAL;
    }
    gnss_cleanup();
    free(device);
    return 0;
}

static int gps_mod_open(const hw_module_t *module, const char *name, hw_device_t **device) {
    if (!module || !device || (name && strcmp(name, GPS_HARDWARE_MODULE_ID) != 0)) {
        return -EINVAL;
    }
    struct gps_device_t *dev = calloc(1, sizeof(*dev));
    if (!dev) {
        return -ENOMEM;
    }
    dev->common.tag        = HARDWARE_DEVICE_TAG;
    dev->common.version    = 0;
    dev->common.module     = (hw_module_t *)module;
    dev->common.close      = gps_dev_close;
    dev->get_gps_interface = gps_dev_get_interface;

    *device = &dev->common;
    return 0;
}

static struct hw_module_methods_t g_gps_module_methods = {
    .open = gps_mod_open,
};

__attribute__((visibility("default")))
struct hw_module_t HAL_MODULE_INFO_SYM = {
    .tag                = HARDWARE_MODULE_TAG,
    .module_api_version = HARDWARE_MODULE_API_VERSION(1, 0),
    .hal_api_version    = HARDWARE_HAL_API_VERSION,
    .id                 = GPS_HARDWARE_MODULE_ID,
    .name               = "ReMeizu Open-Source STP NMEA GNSS HAL",
    .author             = "ReMeizu Open Source Project",
    .methods            = &g_gps_module_methods,
};

_Static_assert(sizeof(HMI) == sizeof(hw_module_t), "missing gps HMI");
