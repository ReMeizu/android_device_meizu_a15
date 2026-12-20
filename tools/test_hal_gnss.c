/* SPDX-License-Identifier: Apache-2.0
 * Host (ASan+UBSan) and NDK arm64 (qemu-aarch64-static) test harness for
 * gnss_stp_remeizu.c and gnss_nmea_parser.h using a real FIFO via REMEIZU_GNSS_DEV.
 */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

#include "../hardware/remeizu/gnss_stp_remeizu.c"

static bool near_d(double a, double b, double eps) {
    double d = a - b;
    return (d < 0.0 ? -d : d) <= eps;
}

static size_t make_nmea(char *out, size_t cap, const char *body) {
    uint8_t x = 0U;
    for (const char *p = body; *p != '\0'; p++) {
        x ^= (uint8_t)*p;
    }
    int n = snprintf(out, cap, "$%s*%02X\r\n", body, (unsigned int)x);
    assert(n > 0 && (size_t)n < cap);
    return (size_t)n;
}

static void test_nmea_parser(void) {
    char s[256];
    size_t len;

    /* Checksum verification */
    len = make_nmea(s, sizeof(s), "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
    assert(remeizu_nmea_verify_checksum(s, len));
    s[len - 3] ^= 0x01; /* corrupt hex */
    assert(!remeizu_nmea_verify_checksum(s, len));
    assert(!remeizu_nmea_verify_checksum("$GPGGA,123519", 13));
    assert(!remeizu_nmea_verify_checksum("$GPGGA*0", 8));
    assert(!remeizu_nmea_verify_checksum(NULL, 10));
    /* Embedded NUL and embedded '$' must be rejected */
    const char nul_sent[] = "$GPGGA\0,1*00";
    assert(!remeizu_nmea_verify_checksum(nul_sent, sizeof(nul_sent) - 1U));
    len = make_nmea(s, sizeof(s), "GP$GA,1,2");
    assert(!remeizu_nmea_verify_checksum(s, len));

    /* Coordinate parsing + NaN/Inf/hex/sign regression tests */
    double deg = 0.0;
    assert(remeizu_nmea_parse_coord("4807.038", 'N', &deg) && near_d(deg, 48.1173, 1e-4));
    assert(remeizu_nmea_parse_coord("4807.038", 'S', &deg) && near_d(deg, -48.1173, 1e-4));
    assert(remeizu_nmea_parse_coord("01131.000", 'E', &deg) && near_d(deg, 11.516667, 1e-4));
    assert(remeizu_nmea_parse_coord("12225.164", 'W', &deg) && near_d(deg, -122.4194, 1e-4));
    assert(!remeizu_nmea_parse_coord("9000.001", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("18000.001", 'E', &deg));
    assert(!remeizu_nmea_parse_coord("4860.000", 'N', &deg)); /* 60 minutes invalid */
    assert(!remeizu_nmea_parse_coord("nan", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("inf", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("0x100", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("+4807.0", 'N', &deg));
    assert(!remeizu_nmea_parse_coord(" 4807.0", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("1e2", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("-4807.0", 'N', &deg));
    assert(!remeizu_nmea_parse_coord("48.07.0", 'N', &deg));

    /* UTC date/time & leap-year validation */
    assert(remeizu_nmea_utc_to_ms(1970, 1, 1, 0, 0, 0, 0) == 0);
    assert(remeizu_nmea_utc_to_ms(2024, 2, 29, 12, 0, 0, 500) > 0);
    assert(remeizu_nmea_utc_to_ms(2023, 2, 29, 12, 0, 0, 0) == 0); /* non-leap */
    assert(remeizu_nmea_utc_to_ms(2024, 4, 31, 0, 0, 0, 0) == 0);  /* April has 30 days */
    assert(remeizu_nmea_utc_to_ms(2024, 6, 15, 12, 34, 56, 789) == 1718454896789LL);

    /* Constellation mapping */
    assert(remeizu_nmea_talker_to_constellation("GP", 10) == GNSS_CONSTELLATION_GPS);
    assert(remeizu_nmea_talker_to_constellation("GP", 131) == GNSS_CONSTELLATION_SBAS);
    assert(remeizu_nmea_talker_to_constellation("GL", 65) == GNSS_CONSTELLATION_GLONASS);
    assert(remeizu_nmea_talker_to_constellation("GA", 5) == GNSS_CONSTELLATION_GALILEO);
    assert(remeizu_nmea_talker_to_constellation("GB", 12) == GNSS_CONSTELLATION_BEIDOU);
    assert(remeizu_nmea_talker_to_constellation("BD", 12) == GNSS_CONSTELLATION_BEIDOU);
    assert(remeizu_nmea_talker_to_constellation("QZ", 193) == GNSS_CONSTELLATION_QZSS);
    assert(remeizu_nmea_talker_to_constellation("GN", 70) == GNSS_CONSTELLATION_GLONASS);
    assert(remeizu_nmea_talker_to_constellation("GN", 205) == GNSS_CONSTELLATION_BEIDOU);
    assert(remeizu_nmea_talker_to_constellation(NULL, 1) == GNSS_CONSTELLATION_UNKNOWN);

    /* Full RMC + GGA + fix-loss + malformed fields tests */
    remeizu_nmea_parser_t p;
    remeizu_nmea_init(&p);

    len = make_nmea(s, sizeof(s), "GPRMC,123456.78,A,3723.2475,N,12158.3416,W,10.0,180.5,150624,,,A");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_LOCATION);
    assert(p.has_utc_date && p.utc_year == 2024 && p.utc_month == 6 && p.utc_day == 15);
    assert((p.location.flags & GPS_LOCATION_HAS_LAT_LONG) != 0);
    assert((p.location.flags & GPS_LOCATION_HAS_SPEED) != 0);
    assert((p.location.flags & GPS_LOCATION_HAS_BEARING) != 0);
    assert(near_d(p.location.speed, 10.0 * REMEIZU_KNOTS_TO_MPS, 1e-3));
    assert(near_d(p.location.bearing, 180.5, 1e-3));
    assert(p.location.timestamp == 1718454896780LL);

    len = make_nmea(s, sizeof(s), "GPGGA,123500.00,3723.2475,N,12158.3416,W,1,08,1.2,42.5,M,-30.0,M,,");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_LOCATION);
    assert((p.location.flags & GPS_LOCATION_HAS_ALTITUDE) != 0);
    assert((p.location.flags & GPS_LOCATION_HAS_HORIZONTAL_ACCURACY) != 0);
    assert(near_d(p.location.altitude, 42.5, 1e-3));
    assert(near_d(p.location.accuracy, 6.0, 1e-3));
    assert(p.location.timestamp == 1718454900000LL);

    /* Fix loss (RMC 'V' or GGA quality=0) clears stale flags and timestamp */
    len = make_nmea(s, sizeof(s), "GPRMC,123501.00,V,,,,,,,150624,,,N");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_NONE);
    assert(p.location.flags == 0U && p.location.timestamp == 0);

    /* Invalid RMC status 'X' rejected */
    len = make_nmea(s, sizeof(s), "GPRMC,123502.00,X,3723.2475,N,12158.3416,W,1.0,2.0,150624,,,A");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_INVALID);

    /* Garbage/NaN/Inf speed, bearing, HDOP, altitude must NOT set flags */
    len = make_nmea(s, sizeof(s), "GPRMC,123502.00,A,3723.2475,N,12158.3416,W,inf,abc,150624,,,A");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_LOCATION);
    assert((p.location.flags & GPS_LOCATION_HAS_SPEED) == 0);
    assert((p.location.flags & GPS_LOCATION_HAS_BEARING) == 0);

    len = make_nmea(s, sizeof(s), "GPGGA,123503.00,3723.2475,N,12158.3416,W,1,06,inf,nan,M,,M,,");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_LOCATION);
    assert((p.location.flags & GPS_LOCATION_HAS_HORIZONTAL_ACCURACY) == 0);
    assert((p.location.flags & GPS_LOCATION_HAS_ALTITUDE) == 0);

    /* Invalid GGA quality rejected */
    len = make_nmea(s, sizeof(s), "GPGGA,123503.00,3723.2475,N,12158.3416,W,bad,06,1.0,10.0,M,,M,,");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_INVALID);

    /* GSA + GSV multi-sentence burst & GLONASS PRN non-collision */
    len = make_nmea(s, sizeof(s), "GPGSA,A,3,01,12,,,,,,,,,,,2.5,1.5,2.0");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_NONE);

    /* Out-of-order GSV (msg 2 without msg 1) rejected */
    len = make_nmea(s, sizeof(s), "GPGSV,2,2,05,12,45,120,38");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_INVALID);

    /* Valid 2-part GPS GSV */
    len = make_nmea(s, sizeof(s), "GPGSV,2,1,02,01,50,180,42");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_NONE);
    /* Mismatched talker mid-burst rejected */
    len = make_nmea(s, sizeof(s), "GLGSV,2,2,02,65,40,090,35");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_INVALID);

    /* Valid 2-part GPS GSV completing */
    len = make_nmea(s, sizeof(s), "GPGSV,2,1,02,01,50,180,42");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_NONE);
    len = make_nmea(s, sizeof(s), "GPGSV,2,2,02,12,45,120,38");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_SV_STATUS);
    assert(p.sv_status.num_svs == 2);
    assert(p.sv_status.gnss_sv_list[0].svid == 1 &&
           (p.sv_status.gnss_sv_list[0].flags & GNSS_SV_FLAGS_USED_IN_FIX) != 0);
    assert(p.sv_status.gnss_sv_list[1].svid == 12 &&
           (p.sv_status.gnss_sv_list[1].flags & GNSS_SV_FLAGS_USED_IN_FIX) != 0);

    /* GLONASS PRN 65 normalized to OSN 1 must NOT collide with GPS PRN 1 in GSA */
    len = make_nmea(s, sizeof(s), "GLGSV,1,1,01,65,40,090,35");
    assert(remeizu_nmea_parse_sentence(&p, s, len) == REMEIZU_NMEA_PARSED_SV_STATUS);
    assert(p.sv_status.num_svs == 1);
    assert(p.sv_status.gnss_sv_list[0].constellation == GNSS_CONSTELLATION_GLONASS);
    assert(p.sv_status.gnss_sv_list[0].svid == 1);
    assert((p.sv_status.gnss_sv_list[0].flags & GNSS_SV_FLAGS_USED_IN_FIX) == 0);
}

/* Callback synchronization for live worker tests */
static pthread_mutex_t g_cb_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_cb_cond = PTHREAD_COND_INITIALIZER;
static int g_caps_called, g_sysinfo_called;
static uint32_t g_caps_val;
static uint16_t g_year_val;
static int g_wakelock_acq, g_wakelock_rel;
static int g_status_seq[16], g_status_count;
static int g_nmea_count, g_loc_count, g_sv_count, g_legacy_sv_count;
static GpsLocation g_last_loc;
static GnssSvStatus g_last_sv;
static GpsSvStatus g_last_legacy_sv;

static void reset_cb_state(void) {
    pthread_mutex_lock(&g_cb_lock);
    g_caps_called = g_sysinfo_called = 0;
    g_caps_val = 0;
    g_year_val = 0;
    g_wakelock_acq = g_wakelock_rel = 0;
    g_status_count = 0;
    g_nmea_count = g_loc_count = g_sv_count = g_legacy_sv_count = 0;
    memset(&g_last_loc, 0, sizeof(g_last_loc));
    memset(&g_last_sv, 0, sizeof(g_last_sv));
    memset(&g_last_legacy_sv, 0, sizeof(g_last_legacy_sv));
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_location(GpsLocation *loc) {
    pthread_mutex_lock(&g_cb_lock);
    g_last_loc = *loc;
    g_loc_count++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_status(GpsStatus *st) {
    pthread_mutex_lock(&g_cb_lock);
    assert(st->size == sizeof(GpsStatus));
    if (g_status_count < 16) {
        g_status_seq[g_status_count++] = st->status;
    }
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_gnss_sv(GnssSvStatus *sv) {
    pthread_mutex_lock(&g_cb_lock);
    assert(sv->size == sizeof(GnssSvStatus));
    g_last_sv = *sv;
    g_sv_count++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_legacy_sv(GpsSvStatus *sv) {
    pthread_mutex_lock(&g_cb_lock);
    assert(sv->size == sizeof(GpsSvStatus));
    g_last_legacy_sv = *sv;
    g_legacy_sv_count++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_nmea(GpsUtcTime ts, const char *nmea, int length) {
    (void)ts;
    pthread_mutex_lock(&g_cb_lock);
    assert(nmea != NULL && length > 0 && length < (int)REMEIZU_NMEA_MAX_LINE);
    assert(nmea[0] == '$');
    g_nmea_count++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_caps(uint32_t caps) {
    pthread_mutex_lock(&g_cb_lock);
    g_caps_called++;
    g_caps_val = caps;
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_sysinfo(const GnssSystemInfo *info) {
    pthread_mutex_lock(&g_cb_lock);
    assert(info->size == sizeof(GnssSystemInfo));
    g_sysinfo_called++;
    g_year_val = info->year_of_hw;
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_acq_wl(void) {
    pthread_mutex_lock(&g_cb_lock);
    g_wakelock_acq++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static void cb_rel_wl(void) {
    pthread_mutex_lock(&g_cb_lock);
    g_wakelock_rel++;
    pthread_cond_broadcast(&g_cb_cond);
    pthread_mutex_unlock(&g_cb_lock);
}

static pthread_t cb_create_thread_fail(const char *name, void (*start)(void *), void *arg) {
    (void)name;
    (void)start;
    (void)arg;
    return (pthread_t)0;
}

static bool wait_for_counter(const int *counter, int target, int timeout_ms) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&g_cb_lock);
    while (*counter < target) {
        if (pthread_cond_timedwait(&g_cb_cond, &g_cb_lock, &ts) == ETIMEDOUT) {
            break;
        }
    }
    bool ok = (*counter >= target);
    pthread_mutex_unlock(&g_cb_lock);
    return ok;
}

int main(void) {
    test_nmea_parser();

    /* Prepare a real FIFO for REMEIZU_GNSS_DEV */
    char tmpdir[128] = "/var/tmp/remeizu-gnss-test.XXXXXX";
    assert(mkdtemp(tmpdir) != NULL);
    char fifo_path[256];
    snprintf(fifo_path, sizeof(fifo_path), "%s/stpgps", tmpdir);
    assert(mkfifo(fifo_path, 0600) == 0);
    assert(setenv("REMEIZU_GNSS_DEV", fifo_path, 1) == 0);

    /* Module ABI & open/close validation */
    assert(HMI.tag == HARDWARE_MODULE_TAG);
    assert(strcmp(HMI.id, GPS_HARDWARE_MODULE_ID) == 0);
    hw_device_t *base = NULL;
    assert(HMI.methods->open(&HMI, "wrong", &base) == -EINVAL);
    assert(HMI.methods->open(&HMI, GPS_HARDWARE_MODULE_ID, NULL) == -EINVAL);
    assert(HMI.methods->open(&HMI, GPS_HARDWARE_MODULE_ID, &base) == 0);
    assert(base != NULL && base->tag == HARDWARE_DEVICE_TAG);

    struct gps_device_t *gdev = (struct gps_device_t *)base;
    const GpsInterface *iface = gdev->get_gps_interface(gdev);
    assert(iface != NULL && iface->size == sizeof(GpsInterface));
    const GpsDebugInterface *dbg =
        (const GpsDebugInterface *)iface->get_extension(GPS_DEBUG_INTERFACE);
    assert(dbg != NULL && dbg->size == sizeof(GpsDebugInterface));
    assert(iface->get_extension("unknown-ext") == NULL);

    /* Pre-init checks */
    assert(iface->start() == -1);
    assert(iface->stop() == -1);
    assert(iface->init(NULL) == -1);

    GpsCallbacks bad_cb;
    memset(&bad_cb, 0, sizeof(bad_cb));
    bad_cb.size = 1;
    assert(iface->init(&bad_cb) == -1);

    /* create_thread_cb returning 0 must fail cleanly without crash/leak */
    GpsCallbacks fail_thr_cb;
    memset(&fail_thr_cb, 0, sizeof(fail_thr_cb));
    fail_thr_cb.size = sizeof(fail_thr_cb);
    fail_thr_cb.create_thread_cb = cb_create_thread_fail;
    assert(iface->init(&fail_thr_cb) == -1);

    /* Injection validation */
    assert(iface->inject_time(1000, 500, 10) == 0);
    assert(iface->inject_time(1000, 500, -1) == -EINVAL);
    assert(iface->inject_location(37.5, -122.1, 10.0f) == 0);
    assert(iface->inject_location(95.0, 0.0, 10.0f) == -EINVAL);
    assert(iface->inject_location(0.0, 181.0, 10.0f) == -EINVAL);
    assert(iface->inject_location(NAN, 0.0, 10.0f) == -EINVAL);
    assert(iface->inject_location(0.0, 0.0, -1.0f) == -EINVAL);

    /* Open FIFO with O_RDWR so open_stpgps_device() and writes never block */
    int wfd = open(fifo_path, O_RDWR | O_NONBLOCK);
    assert(wfd >= 0);

    /* Init with full callbacks */
    reset_cb_state();
    GpsCallbacks cb;
    memset(&cb, 0, sizeof(cb));
    cb.size = sizeof(cb);
    cb.location_cb = cb_location;
    cb.status_cb = cb_status;
    cb.gnss_sv_status_cb = cb_gnss_sv;
    cb.nmea_cb = cb_nmea;
    cb.set_capabilities_cb = cb_caps;
    cb.set_system_info_cb = cb_sysinfo;
    cb.acquire_wakelock_cb = cb_acq_wl;
    cb.release_wakelock_cb = cb_rel_wl;

    assert(iface->init(&cb) == 0);
    assert(g_caps_called == 1 && (g_caps_val & GPS_CAPABILITY_SCHEDULING) != 0);
    assert(g_sysinfo_called == 1 && g_year_val == 2016);

    assert(iface->set_position_mode(0, 0, 10, 0, 0) == 0);
    assert(iface->start() == 0);
    assert(wait_for_counter(&g_status_count, 2, 2000));
    assert(g_status_seq[0] == GPS_STATUS_ENGINE_ON);
    assert(g_status_seq[1] == GPS_STATUS_SESSION_BEGIN);
    assert(g_wakelock_acq == 1 && g_wakelock_rel == 0);

    /* Send an overlong >300 byte line (must be discarded, NOT passed to nmea_cb) */
    char overlong[320];
    overlong[0] = '$';
    memset(overlong + 1, 'A', sizeof(overlong) - 3);
    overlong[sizeof(overlong) - 2] = '\r';
    overlong[sizeof(overlong) - 1] = '\n';
    assert(write(wfd, overlong, sizeof(overlong)) == (ssize_t)sizeof(overlong));

    /* Send chunked RMC + GGA + GSA + GSV across split writes */
    char rmc[160], gga[160], gsa[160], gsv[160];
    size_t rmc_n = make_nmea(rmc, sizeof(rmc),
                             "GPRMC,123456.00,A,4807.038,N,01131.000,E,5.0,90.0,150624,,,A");
    size_t gga_n = make_nmea(gga, sizeof(gga),
                             "GPGGA,123457.00,4807.038,N,01131.000,E,1,08,0.8,512.0,M,46.9,M,,");
    size_t gsa_n = make_nmea(gsa, sizeof(gsa), "GPGSA,A,3,05,11,,,,,,,,,,,2.0,0.8,1.5");
    size_t gsv_n = make_nmea(gsv, sizeof(gsv), "GPGSV,1,1,02,05,60,120,40,11,30,240,35");

    /* Split RMC into two chunks */
    assert(write(wfd, rmc, 12) == 12);
    usleep(5000);
    assert(write(wfd, rmc + 12, rmc_n - 12) == (ssize_t)(rmc_n - 12));
    assert(wait_for_counter(&g_loc_count, 1, 2000));

    usleep(20000); /* > min_interval 10ms */
    assert(write(wfd, gga, gga_n) == (ssize_t)gga_n);
    assert(write(wfd, gsa, gsa_n) == (ssize_t)gsa_n);
    assert(write(wfd, gsv, gsv_n) == (ssize_t)gsv_n);
    assert(wait_for_counter(&g_loc_count, 2, 2000));
    assert(wait_for_counter(&g_sv_count, 1, 2000));

    pthread_mutex_lock(&g_cb_lock);
    assert(g_nmea_count == 4); /* Overlong line was NOT delivered */
    assert(near_d(g_last_loc.latitude, 48.1173, 1e-4));
    assert(near_d(g_last_loc.longitude, 11.516667, 1e-4));
    assert(near_d(g_last_loc.altitude, 512.0, 1e-2));
    assert(g_last_sv.num_svs == 2);
    assert(g_last_sv.gnss_sv_list[0].svid == 5 &&
           (g_last_sv.gnss_sv_list[0].flags & GNSS_SV_FLAGS_USED_IN_FIX) != 0);
    pthread_mutex_unlock(&g_cb_lock);

    /* Debug interface: full buffer & truncation return value check */
    char dbg_full[128];
    size_t dn = dbg->get_internal_state(dbg_full, sizeof(dbg_full));
    assert(dn > 0 && dn < sizeof(dbg_full) && strstr(dbg_full, "sentences=4") != NULL &&
           strstr(dbg_full, "fixes=2") != NULL);
    char dbg_small[10];
    size_t dn_small = dbg->get_internal_state(dbg_small, sizeof(dbg_small));
    assert(dn_small == 9 && dbg_small[9] == '\0');
    assert(dbg->get_internal_state(NULL, 10) == 0);
    assert(dbg->get_internal_state(dbg_small, 0) == 0);

    /* Stop session & check symmetric status + wakelock release */
    assert(iface->stop() == 0);
    assert(wait_for_counter(&g_wakelock_rel, 1, 2000));
    assert(g_status_count == 4);
    assert(g_status_seq[2] == GPS_STATUS_SESSION_END);
    assert(g_status_seq[3] == GPS_STATUS_ENGINE_OFF);
    iface->cleanup();

    /* Re-init with legacy sv_status_cb only + test FIFO HUP handling without spin */
    reset_cb_state();
    cb.gnss_sv_status_cb = NULL;
    cb.sv_status_cb = cb_legacy_sv;
    assert(iface->init(&cb) == 0);
    assert(iface->set_position_mode(0, 0, 5000, 0, 0) == 0); /* 5s interval */
    assert(iface->start() == 0);
    assert(wait_for_counter(&g_status_count, 2, 2000));

    /* First fix after re-init must NOT be dropped by 5s throttle! */
    assert(write(wfd, rmc, rmc_n) == (ssize_t)rmc_n);
    assert(write(wfd, gsa, gsa_n) == (ssize_t)gsa_n);
    assert(write(wfd, gsv, gsv_n) == (ssize_t)gsv_n);
    assert(wait_for_counter(&g_loc_count, 1, 2000));
    assert(wait_for_counter(&g_legacy_sv_count, 1, 2000));
    assert(g_last_legacy_sv.num_svs == 2);
    assert((g_last_legacy_sv.used_in_fix_mask & ((1U << 4) | (1U << 10))) ==
           ((1U << 4) | (1U << 10)));

    /* Close FIFO writer while active to exercise POLLHUP / EOF backoff, then close device */
    close(wfd);
    usleep(30000);
    assert(base->close(NULL) == -EINVAL);
    assert(base->close(base) == 0);
    assert(g_wakelock_rel == 1);

    unlink(fifo_path);
    rmdir(tmpdir);
    puts("PASS GNSS HAL ABI, NMEA parser, FIFO streaming, legacy SV, HUP recovery and lifecycle");
    return 0;
}
