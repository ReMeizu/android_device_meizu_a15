/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * gnss_nmea_parser.h - Pure-C NMEA-0183 parser for Android GNSS HAL & host tests
 *
 * Parses $GPGGA, $GNGGA, $GPRMC, $GNRMC, $GPGSV/$GLGSV/$GAGSV/$GBGSV/$BDGSV/$GNGSV,
 * and $GPGSA/$GNGSA sentences into Android GpsLocation & GnssSvStatus structs.
 *
 * Define REMEIZU_NMEA_PARSER_IMPL in one translation unit to emit implementations.
 */
#ifndef REMEIZU_GNSS_NMEA_PARSER_H
#define REMEIZU_GNSS_NMEA_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Android GNSS/GPS ABI constants (matching hardware/gps.h & gnss-base.h) */
#define GNSS_MAX_SVS_COUNT 64U
#define GNSS_MAX_SVS       GNSS_MAX_SVS_COUNT
#define GPS_MAX_SVS        32U

enum {
    GNSS_CONSTELLATION_UNKNOWN = 0,
    GNSS_CONSTELLATION_GPS     = 1,
    GNSS_CONSTELLATION_SBAS    = 2,
    GNSS_CONSTELLATION_GLONASS = 3,
    GNSS_CONSTELLATION_QZSS    = 4,
    GNSS_CONSTELLATION_BEIDOU  = 5,
    GNSS_CONSTELLATION_GALILEO = 6,
};

enum {
    GPS_LOCATION_HAS_LAT_LONG            = (1U << 0),
    GPS_LOCATION_HAS_ALTITUDE            = (1U << 1),
    GPS_LOCATION_HAS_SPEED               = (1U << 2),
    GPS_LOCATION_HAS_BEARING             = (1U << 3),
    GPS_LOCATION_HAS_HORIZONTAL_ACCURACY = (1U << 4),
    GPS_LOCATION_HAS_ACCURACY            = GPS_LOCATION_HAS_HORIZONTAL_ACCURACY,
};

enum {
    GNSS_SV_FLAGS_NONE                  = 0,
    GNSS_SV_FLAGS_HAS_EPHEMERIS_DATA    = (1U << 0),
    GNSS_SV_FLAGS_HAS_ALMANAC_DATA      = (1U << 1),
    GNSS_SV_FLAGS_USED_IN_FIX           = (1U << 2),
    GNSS_SV_FLAGS_HAS_CARRIER_FREQUENCY = (1U << 3),
};

typedef int64_t  GpsUtcTime;
typedef uint16_t GpsLocationFlags;
typedef uint8_t  GnssSvFlags;
typedef uint8_t  GnssConstellationType;

typedef struct {
    size_t     size;
    uint16_t   flags;
    double     latitude;
    double     longitude;
    double     altitude;
    float      speed;
    float      bearing;
    float      accuracy;
    GpsUtcTime timestamp;
} GpsLocation;

typedef struct {
    size_t                size;
    int16_t               svid;
    GnssConstellationType constellation;
    float                 c_n0_dbhz;
    float                 elevation;
    float                 azimuth;
    GnssSvFlags           flags;
} GnssSvInfo;

typedef struct {
    size_t     size;
    int        num_svs;
    GnssSvInfo gnss_sv_list[GNSS_MAX_SVS];
} GnssSvStatus;

/* Return flags from remeizu_nmea_parse_sentence() */
#define REMEIZU_NMEA_PARSED_NONE      0U
#define REMEIZU_NMEA_PARSED_LOCATION  (1U << 0)
#define REMEIZU_NMEA_PARSED_SV_STATUS (1U << 1)
#define REMEIZU_NMEA_PARSED_INVALID   (1U << 7)

#define REMEIZU_NMEA_MAX_LINE         256U
#define REMEIZU_NMEA_MAX_USED_PRNS    24U
#define REMEIZU_KNOTS_TO_MPS          0.514444444f
#define REMEIZU_HDOP_TO_ACCURACY_M    5.0f

typedef struct {
    GpsLocation  location;
    GnssSvStatus sv_status;
    GnssSvStatus sv_pending;

    /* Last known UTC date from RMC (for combining with GGA time) */
    int  utc_year;
    int  utc_month;
    int  utc_day;
    bool has_utc_date;

    /* PRNs reported as used in fix by GSA */
    int16_t used_prns[REMEIZU_NMEA_MAX_USED_PRNS];
    size_t  num_used_prns;

    /* GSV multi-sentence sequence state */
    int  sv_pending_total;
    int  sv_expected_msg;
    char sv_pending_talker[2];

    /* Incremental line assembly buffer */
    char   line_buf[REMEIZU_NMEA_MAX_LINE];
    size_t line_len;
    bool   line_overflow;
} remeizu_nmea_parser_t;

void remeizu_nmea_init(remeizu_nmea_parser_t *p);
bool remeizu_nmea_verify_checksum(const char *sentence, size_t len);
bool remeizu_nmea_parse_coord(const char *field, char hemi, double *out_deg);
int64_t remeizu_nmea_utc_to_ms(int year, int month, int day,
                               int hour, int min, int sec, int msec);
GnssConstellationType remeizu_nmea_talker_to_constellation(const char *talker, int16_t svid);
unsigned int remeizu_nmea_parse_sentence(remeizu_nmea_parser_t *p,
                                         const char *sentence, size_t len);

#ifdef REMEIZU_NMEA_PARSER_IMPL

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int nmea_hex_digit(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    return -1;
}

static bool nmea_parse_int_strict(const char *s, int *out) {
    if (!s || !s[0] || !out || isspace((unsigned char)s[0])) {
        return false;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (!end || end == s || *end != '\0' || errno == ERANGE || v < INT_MIN || v > INT_MAX) {
        return false;
    }
    *out = (int)v;
    return true;
}

static bool nmea_parse_double_strict(const char *s, double *out) {
    if (!s || !s[0] || !out || isspace((unsigned char)s[0])) {
        return false;
    }
    char *end = NULL;
    errno = 0;
    double v = strtod(s, &end);
    if (!end || end == s || *end != '\0' || errno == ERANGE || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

static bool nmea_parse_float_strict(const char *s, float *out) {
    double v = 0.0;
    if (!nmea_parse_double_strict(s, &v)) {
        return false;
    }
    float f = (float)v;
    if (!isfinite(f)) {
        return false;
    }
    *out = f;
    return true;
}

static int nmea_days_in_month(int year, int month) {
    static const int days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month < 1 || month > 12) {
        return 0;
    }
    int d = days[month - 1];
    if (month == 2 && (year % 4 == 0 && (year % 100 != 0 || year % 400 == 0))) {
        d = 29;
    }
    return d;
}

void remeizu_nmea_init(remeizu_nmea_parser_t *p) {
    if (!p) {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->location.size = sizeof(GpsLocation);
    p->sv_status.size = sizeof(GnssSvStatus);
    p->sv_pending.size = sizeof(GnssSvStatus);
}

bool remeizu_nmea_verify_checksum(const char *sentence, size_t len) {
    if (!sentence || len < 6U || sentence[0] != '$') {
        return false;
    }

    /* Strip trailing CR/LF/whitespace */
    while (len > 0U && (sentence[len - 1U] == '\r' || sentence[len - 1U] == '\n' ||
                        sentence[len - 1U] == ' ')) {
        len--;
    }

    const char *star = NULL;
    uint8_t calc = 0U;
    for (size_t i = 1U; i < len; i++) {
        char c = sentence[i];
        if (c == '\0' || c == '$') {
            return false;
        }
        if (c == '*') {
            star = &sentence[i];
            break;
        }
        calc ^= (uint8_t)c;
    }

    if (!star) {
        /* Reject sentences without NMEA checksum delimiter */
        return false;
    }

    size_t star_idx = (size_t)(star - sentence);
    if (star_idx < 2U || star_idx + 3U != len) {
        return false;
    }

    int hi = nmea_hex_digit(sentence[star_idx + 1U]);
    int lo = nmea_hex_digit(sentence[star_idx + 2U]);
    if (hi < 0 || lo < 0) {
        return false;
    }

    uint8_t expected = (uint8_t)((hi << 4) | lo);
    return calc == expected;
}

bool remeizu_nmea_parse_coord(const char *field, char hemi, double *out_deg) {
    if (!field || !field[0] || !out_deg) {
        return false;
    }

    size_t int_len = 0U;
    bool seen_dot = false;
    for (const char *p = field; *p != '\0'; p++) {
        if (*p == '.') {
            if (seen_dot) {
                return false;
            }
            seen_dot = true;
            continue;
        }
        if (!isdigit((unsigned char)*p)) {
            return false;
        }
        if (!seen_dot) {
            int_len++;
        }
    }
    if (int_len < 3U || int_len > 5U) {
        return false;
    }

    double raw = 0.0;
    if (!nmea_parse_double_strict(field, &raw) || raw < 0.0 || raw >= 18100.0) {
        return false;
    }

    int deg = (int)(raw / 100.0);
    double minutes = raw - ((double)deg * 100.0);
    if (minutes < 0.0 || minutes >= 60.0) {
        return false;
    }

    double val = (double)deg + (minutes / 60.0);
    switch (hemi) {
    case 'N':
    case 'n':
        if (val > 90.0) {
            return false;
        }
        break;
    case 'S':
    case 's':
        if (val > 90.0) {
            return false;
        }
        val = -val;
        break;
    case 'E':
    case 'e':
        if (val > 180.0) {
            return false;
        }
        break;
    case 'W':
    case 'w':
        if (val > 180.0) {
            return false;
        }
        val = -val;
        break;
    default:
        return false;
    }

    *out_deg = val;
    return true;
}

/* Howard Hinnant's civil-to-days algorithm (UTC, zero timezone dependence) */
int64_t remeizu_nmea_utc_to_ms(int year, int month, int day,
                               int hour, int min, int sec, int msec) {
    int max_day = nmea_days_in_month(year, month);
    if (year < 1970 || max_day == 0 || day < 1 || day > max_day ||
        hour < 0 || hour > 23 || min < 0 || min > 59 || sec < 0 || sec > 60 ||
        msec < 0 || msec > 999) {
        return 0;
    }

    int64_t y = (int64_t)year - (month <= 2 ? 1 : 0);
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int64_t yoe = y - era * 400;
    int64_t m = (int64_t)month;
    int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + (int64_t)day - 1;
    int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int64_t days = era * 146097 + doe - 719468;

    int64_t total_sec = days * 86400LL + (int64_t)hour * 3600LL +
                        (int64_t)min * 60LL + (int64_t)sec;
    return total_sec * 1000LL + (int64_t)msec;
}

GnssConstellationType remeizu_nmea_talker_to_constellation(const char *talker, int16_t svid) {
    if (!talker) {
        return GNSS_CONSTELLATION_UNKNOWN;
    }
    if (talker[0] == 'G' && talker[1] == 'P') {
        if (svid >= 120 && svid <= 151) {
            return GNSS_CONSTELLATION_SBAS;
        }
        return GNSS_CONSTELLATION_GPS;
    }
    if (talker[0] == 'G' && talker[1] == 'L') {
        return GNSS_CONSTELLATION_GLONASS;
    }
    if (talker[0] == 'G' && talker[1] == 'A') {
        return GNSS_CONSTELLATION_GALILEO;
    }
    if ((talker[0] == 'G' && talker[1] == 'B') ||
        (talker[0] == 'B' && talker[1] == 'D')) {
        return GNSS_CONSTELLATION_BEIDOU;
    }
    if (talker[0] == 'Q' && talker[1] == 'Z') {
        return GNSS_CONSTELLATION_QZSS;
    }
    /* Combined GN talker: infer from NMEA 4.10 / MTK SVID ranges */
    if (svid >= 1 && svid <= 32) {
        return GNSS_CONSTELLATION_GPS;
    }
    if (svid >= 65 && svid <= 96) {
        return GNSS_CONSTELLATION_GLONASS;
    }
    if (svid >= 193 && svid <= 200) {
        return GNSS_CONSTELLATION_QZSS;
    }
    if (svid >= 201 && svid <= 237) {
        return GNSS_CONSTELLATION_BEIDOU;
    }
    return GNSS_CONSTELLATION_UNKNOWN;
}

static size_t nmea_split_fields(char *body, char **fields, size_t max_fields) {
    size_t count = 0U;
    char *cur = body;
    while (count < max_fields) {
        fields[count++] = cur;
        char *comma = strchr(cur, ',');
        if (!comma) {
            break;
        }
        *comma = '\0';
        cur = comma + 1;
    }
    return count;
}

static bool nmea_parse_utc_time(const char *field, int *hour, int *min, int *sec, int *msec) {
    if (!field || strlen(field) < 6U) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        if (!isdigit((unsigned char)field[i])) {
            return false;
        }
    }
    *hour = (field[0] - '0') * 10 + (field[1] - '0');
    *min  = (field[2] - '0') * 10 + (field[3] - '0');
    *sec  = (field[4] - '0') * 10 + (field[5] - '0');
    *msec = 0;

    if (field[6] != '\0') {
        if (field[6] != '.') {
            return false;
        }
        int mult = 100;
        for (size_t i = 7U; field[i] != '\0'; i++) {
            if (!isdigit((unsigned char)field[i])) {
                return false;
            }
            if (mult > 0) {
                *msec += (field[i] - '0') * mult;
                mult /= 10;
            }
        }
    }
    return (*hour <= 23 && *min <= 59 && *sec <= 60);
}

static bool nmea_parse_utc_date(const char *field, int *year, int *month, int *day) {
    if (!field || strlen(field) != 6U) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        if (!isdigit((unsigned char)field[i])) {
            return false;
        }
    }
    *day   = (field[0] - '0') * 10 + (field[1] - '0');
    *month = (field[2] - '0') * 10 + (field[3] - '0');
    int yy = (field[4] - '0') * 10 + (field[5] - '0');
    *year  = (yy >= 80) ? (1900 + yy) : (2000 + yy);
    int max_day = nmea_days_in_month(*year, *month);
    return (max_day > 0 && *day >= 1 && *day <= max_day);
}

static bool nmea_is_prn_used(const remeizu_nmea_parser_t *p, int16_t svid) {
    for (size_t i = 0U; i < p->num_used_prns; i++) {
        if (p->used_prns[i] == svid) {
            return true;
        }
    }
    return false;
}

static unsigned int nmea_handle_gga(remeizu_nmea_parser_t *p, char **fields, size_t nfields) {
    /* $xxGGA,time,lat,NS,lon,EW,quality,numSV,HDOP,alt,altUnit,... */
    if (nfields < 10U) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    int quality = 0;
    if (fields[6][0] != '\0') {
        if (!nmea_parse_int_strict(fields[6], &quality) || quality < 0) {
            return REMEIZU_NMEA_PARSED_INVALID;
        }
    }
    if (quality == 0) {
        p->location.flags = 0U;
        p->location.timestamp = 0;
        return REMEIZU_NMEA_PARSED_NONE;
    }

    if (fields[3][0] == '\0' || fields[3][1] != '\0' ||
        fields[5][0] == '\0' || fields[5][1] != '\0') {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    double lat = 0.0;
    double lon = 0.0;
    if (!remeizu_nmea_parse_coord(fields[2], fields[3][0], &lat) ||
        !remeizu_nmea_parse_coord(fields[4], fields[5][0], &lon)) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    p->location.size = sizeof(GpsLocation);
    p->location.latitude = lat;
    p->location.longitude = lon;
    p->location.flags |= GPS_LOCATION_HAS_LAT_LONG;

    if (fields[8][0] != '\0') {
        float hdop = 0.0f;
        if (nmea_parse_float_strict(fields[8], &hdop) && hdop > 0.0f) {
            p->location.accuracy = hdop * REMEIZU_HDOP_TO_ACCURACY_M;
            p->location.flags |= GPS_LOCATION_HAS_HORIZONTAL_ACCURACY;
        }
    }

    if (fields[9][0] != '\0') {
        double alt = 0.0;
        if (nmea_parse_double_strict(fields[9], &alt)) {
            p->location.altitude = alt;
            p->location.flags |= GPS_LOCATION_HAS_ALTITUDE;
        }
    }

    int hh = 0, mm = 0, ss = 0, ms = 0;
    if (p->has_utc_date && nmea_parse_utc_time(fields[1], &hh, &mm, &ss, &ms)) {
        p->location.timestamp =
            remeizu_nmea_utc_to_ms(p->utc_year, p->utc_month, p->utc_day, hh, mm, ss, ms);
    }

    return REMEIZU_NMEA_PARSED_LOCATION;
}

static unsigned int nmea_handle_rmc(remeizu_nmea_parser_t *p, char **fields, size_t nfields) {
    /* $xxRMC,time,status,lat,NS,lon,EW,spdKnots,cogDeg,date,... */
    if (nfields < 10U) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    if (fields[2][0] == 'V' && fields[2][1] == '\0') {
        p->location.flags = 0U;
        p->location.timestamp = 0;
        return REMEIZU_NMEA_PARSED_NONE;
    }
    if (fields[2][0] != 'A' || fields[2][1] != '\0') {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    if (fields[4][0] == '\0' || fields[4][1] != '\0' ||
        fields[6][0] == '\0' || fields[6][1] != '\0') {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    double lat = 0.0;
    double lon = 0.0;
    if (!remeizu_nmea_parse_coord(fields[3], fields[4][0], &lat) ||
        !remeizu_nmea_parse_coord(fields[5], fields[6][0], &lon)) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    p->location.size = sizeof(GpsLocation);
    p->location.latitude = lat;
    p->location.longitude = lon;
    p->location.flags |= GPS_LOCATION_HAS_LAT_LONG;

    if (fields[7][0] != '\0') {
        float knots = 0.0f;
        if (nmea_parse_float_strict(fields[7], &knots) && knots >= 0.0f) {
            p->location.speed = knots * REMEIZU_KNOTS_TO_MPS;
            p->location.flags |= GPS_LOCATION_HAS_SPEED;
        }
    }

    if (fields[8][0] != '\0') {
        float bearing = 0.0f;
        if (nmea_parse_float_strict(fields[8], &bearing) && bearing >= 0.0f && bearing <= 360.0f) {
            p->location.bearing = bearing;
            p->location.flags |= GPS_LOCATION_HAS_BEARING;
        }
    }

    int year = 0, month = 0, day = 0;
    int hh = 0, mm = 0, ss = 0, ms = 0;
    if (nmea_parse_utc_date(fields[9], &year, &month, &day)) {
        p->utc_year = year;
        p->utc_month = month;
        p->utc_day = day;
        p->has_utc_date = true;
        if (nmea_parse_utc_time(fields[1], &hh, &mm, &ss, &ms)) {
            p->location.timestamp =
                remeizu_nmea_utc_to_ms(year, month, day, hh, mm, ss, ms);
        }
    }

    return REMEIZU_NMEA_PARSED_LOCATION;
}

static unsigned int nmea_handle_gsa(remeizu_nmea_parser_t *p, char **fields, size_t nfields) {
    /* $xxGSA,opMode,navMode,sv1..sv12,PDOP,HDOP,VDOP */
    if (nfields < 17U) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    p->num_used_prns = 0U;
    for (size_t i = 3U; i < 15U && p->num_used_prns < REMEIZU_NMEA_MAX_USED_PRNS; i++) {
        if (fields[i][0] != '\0') {
            int prn = 0;
            if (nmea_parse_int_strict(fields[i], &prn) && prn > 0 && prn <= 999) {
                p->used_prns[p->num_used_prns++] = (int16_t)prn;
            }
        }
    }

    if (fields[16][0] != '\0') {
        float hdop = 0.0f;
        if (nmea_parse_float_strict(fields[16], &hdop) && hdop > 0.0f) {
            p->location.accuracy = hdop * REMEIZU_HDOP_TO_ACCURACY_M;
            p->location.flags |= GPS_LOCATION_HAS_HORIZONTAL_ACCURACY;
        }
    }
    return REMEIZU_NMEA_PARSED_NONE;
}

static unsigned int nmea_handle_gsv(remeizu_nmea_parser_t *p, const char *talker,
                                    char **fields, size_t nfields) {
    /* $xxGSV,numMsg,msgNum,numSV, (svid,elv,az,cno) x up to 4 */
    if (nfields < 4U) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    int total_msgs = 0;
    int msg_num = 0;
    if (!nmea_parse_int_strict(fields[1], &total_msgs) ||
        !nmea_parse_int_strict(fields[2], &msg_num) ||
        total_msgs <= 0 || total_msgs > 16 || msg_num <= 0 || msg_num > total_msgs) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    if (msg_num == 1) {
        memset(&p->sv_pending, 0, sizeof(p->sv_pending));
        p->sv_pending.size = sizeof(GnssSvStatus);
        p->sv_pending_total = total_msgs;
        p->sv_expected_msg = 2;
        p->sv_pending_talker[0] = talker[0];
        p->sv_pending_talker[1] = talker[1];
    } else {
        if (p->sv_expected_msg != msg_num ||
            p->sv_pending_total != total_msgs ||
            p->sv_pending_talker[0] != talker[0] ||
            p->sv_pending_talker[1] != talker[1]) {
            p->sv_expected_msg = 0;
            p->sv_pending_total = 0;
            return REMEIZU_NMEA_PARSED_INVALID;
        }
        p->sv_expected_msg = msg_num + 1;
    }

    for (size_t idx = 4U; idx + 3U < nfields; idx += 4U) {
        if (fields[idx][0] == '\0') {
            continue;
        }
        if ((size_t)p->sv_pending.num_svs >= GNSS_MAX_SVS) {
            break;
        }

        int svid_raw = 0;
        if (!nmea_parse_int_strict(fields[idx], &svid_raw) || svid_raw <= 0 || svid_raw > 999) {
            continue;
        }

        GnssSvInfo *sv = &p->sv_pending.gnss_sv_list[p->sv_pending.num_svs++];
        memset(sv, 0, sizeof(*sv));
        sv->size = sizeof(GnssSvInfo);
        sv->constellation = remeizu_nmea_talker_to_constellation(talker, (int16_t)svid_raw);

        /* Normalize GLONASS NMEA PRNs (65..96 -> OSN 1..32) */
        if (sv->constellation == GNSS_CONSTELLATION_GLONASS && svid_raw >= 65 && svid_raw <= 96) {
            sv->svid = (int16_t)(svid_raw - 64);
        } else {
            sv->svid = (int16_t)svid_raw;
        }

        float fval = 0.0f;
        if (fields[idx + 1U][0] != '\0' && nmea_parse_float_strict(fields[idx + 1U], &fval)) {
            sv->elevation = fval;
        }
        if (fields[idx + 2U][0] != '\0' && nmea_parse_float_strict(fields[idx + 2U], &fval)) {
            sv->azimuth = fval;
        }
        if (fields[idx + 3U][0] != '\0' && nmea_parse_float_strict(fields[idx + 3U], &fval) &&
            fval >= 0.0f) {
            sv->c_n0_dbhz = fval;
        }
        sv->flags = GNSS_SV_FLAGS_NONE;
        if (nmea_is_prn_used(p, (int16_t)svid_raw)) {
            sv->flags |= GNSS_SV_FLAGS_USED_IN_FIX;
        }
    }

    if (msg_num == total_msgs) {
        p->sv_status = p->sv_pending;
        p->sv_status.size = sizeof(GnssSvStatus);
        p->sv_expected_msg = 0;
        p->sv_pending_total = 0;
        return REMEIZU_NMEA_PARSED_SV_STATUS;
    }

    return REMEIZU_NMEA_PARSED_NONE;
}

unsigned int remeizu_nmea_parse_sentence(remeizu_nmea_parser_t *p,
                                         const char *sentence, size_t len) {
    if (!p || !sentence || len == 0U || len >= REMEIZU_NMEA_MAX_LINE) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    if (!remeizu_nmea_verify_checksum(sentence, len)) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    char work[REMEIZU_NMEA_MAX_LINE];
    memcpy(work, sentence, len);
    work[len] = '\0';

    char *star = strchr(work, '*');
    if (star) {
        *star = '\0';
    }

    char *fields[24];
    size_t nfields = nmea_split_fields(work + 1, fields, 24U);
    if (nfields < 2U || strlen(fields[0]) != 5U) {
        return REMEIZU_NMEA_PARSED_INVALID;
    }

    const char *talker = fields[0];
    const char *msg_type = fields[0] + 2;

    if (strcmp(msg_type, "GGA") == 0) {
        return nmea_handle_gga(p, fields, nfields);
    }
    if (strcmp(msg_type, "RMC") == 0) {
        return nmea_handle_rmc(p, fields, nfields);
    }
    if (strcmp(msg_type, "GSV") == 0) {
        return nmea_handle_gsv(p, talker, fields, nfields);
    }
    if (strcmp(msg_type, "GSA") == 0) {
        return nmea_handle_gsa(p, fields, nfields);
    }

    return REMEIZU_NMEA_PARSED_NONE;
}

#endif /* REMEIZU_NMEA_PARSER_IMPL */

#ifdef __cplusplus
}
#endif

#endif /* REMEIZU_GNSS_NMEA_PARSER_H */
