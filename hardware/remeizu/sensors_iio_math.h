/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * sensors_iio_math.h - Linux IIO scaling, unit conversion, and scan-element math
 *
 * Shared between sensors_iio_remeizu.c (Android Sensors HAL v1.3) and host
 * unit tests (tests/test_iio_sensors.c).
 *
 * Define REMEIZU_IIO_MATH_IMPL in one translation unit to emit implementations.
 */
#ifndef REMEIZU_SENSORS_IIO_MATH_H
#define REMEIZU_SENSORS_IIO_MATH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Android sensor type constants (matching hardware/sensors-base.h) */
#ifndef SENSOR_TYPE_META_DATA
#define SENSOR_TYPE_META_DATA      0
#define SENSOR_TYPE_ACCELEROMETER  1
#define SENSOR_TYPE_MAGNETIC_FIELD 2
#define SENSOR_TYPE_GYROSCOPE      4
#define SENSOR_TYPE_LIGHT          5
#define SENSOR_TYPE_PROXIMITY      8
#endif

#define REMEIZU_GRAVITY_EARTH      9.80665f
#define REMEIZU_GAUSS_TO_UT        100.0
#define REMEIZU_PROX_NEAR_CM       0.0f
#define REMEIZU_PROX_FAR_CM        5.0f

/* Linux IIO scan_elements <ch>_type descriptor (e.g. "le:s16/16>>0") */
typedef struct {
    bool     is_big_endian;
    bool     is_signed;
    uint8_t  realbits;
    uint8_t  storagebits;
    uint8_t  shift;
} remeizu_iio_type_spec_t;

/* 3x3 row-major sensor mounting matrix (default = identity) */
typedef struct {
    float m[9];
} remeizu_mount_matrix_t;

/* Channel flags discovered in /sys/bus/iio/devices/iio:deviceN */
enum {
    REMEIZU_IIO_CAP_ACCEL = (1U << 0),
    REMEIZU_IIO_CAP_GYRO  = (1U << 1),
    REMEIZU_IIO_CAP_MAGN  = (1U << 2),
    REMEIZU_IIO_CAP_LIGHT = (1U << 3),
    REMEIZU_IIO_CAP_PROX  = (1U << 4),
};

double remeizu_iio_scale_sample(double raw, double offset, double scale);
void remeizu_iio_apply_mount_matrix(const remeizu_mount_matrix_t *mat,
                                    float in_x, float in_y, float in_z,
                                    float out_xyz[3]);
void remeizu_iio_convert_accel(const double raw[3], const double offset[3],
                               const double scale[3], const remeizu_mount_matrix_t *mat,
                               float out_mps2[3]);
void remeizu_iio_convert_gyro(const double raw[3], const double offset[3],
                              const double scale[3], const remeizu_mount_matrix_t *mat,
                              float out_rads[3]);
void remeizu_iio_convert_magn_gauss(const double raw[3], const double offset[3],
                                    const double scale[3], const remeizu_mount_matrix_t *mat,
                                    float out_ut[3]);
float remeizu_iio_convert_light(double raw, double offset, double scale, bool is_processed);
float remeizu_iio_convert_proximity(double raw, double offset, double scale,
                                    double near_threshold, bool high_means_near,
                                    bool is_meters);
bool remeizu_iio_parse_type_spec(const char *spec_str, remeizu_iio_type_spec_t *out);
bool remeizu_iio_decode_scan_sample(const uint8_t *buf, size_t buf_len,
                                    const remeizu_iio_type_spec_t *spec,
                                    int64_t *out_val);
unsigned int remeizu_iio_classify_filename(const char *filename);
bool remeizu_iio_parse_mount_matrix(const char *str, remeizu_mount_matrix_t *out);

#ifdef REMEIZU_IIO_MATH_IMPL

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

double remeizu_iio_scale_sample(double raw, double offset, double scale) {
    return (raw + offset) * scale;
}

void remeizu_iio_apply_mount_matrix(const remeizu_mount_matrix_t *mat,
                                    float in_x, float in_y, float in_z,
                                    float out_xyz[3]) {
    if (!mat) {
        out_xyz[0] = in_x;
        out_xyz[1] = in_y;
        out_xyz[2] = in_z;
        return;
    }
    out_xyz[0] = mat->m[0] * in_x + mat->m[1] * in_y + mat->m[2] * in_z;
    out_xyz[1] = mat->m[3] * in_x + mat->m[4] * in_y + mat->m[5] * in_z;
    out_xyz[2] = mat->m[6] * in_x + mat->m[7] * in_y + mat->m[8] * in_z;
}

void remeizu_iio_convert_accel(const double raw[3], const double offset[3],
                               const double scale[3], const remeizu_mount_matrix_t *mat,
                               float out_mps2[3]) {
    /* Linux IIO ABI: in_accel_* scaled value is in m/s^2 (same as Android) */
    float x = (float)remeizu_iio_scale_sample(raw[0], offset[0], scale[0]);
    float y = (float)remeizu_iio_scale_sample(raw[1], offset[1], scale[1]);
    float z = (float)remeizu_iio_scale_sample(raw[2], offset[2], scale[2]);
    remeizu_iio_apply_mount_matrix(mat, x, y, z, out_mps2);
}

void remeizu_iio_convert_gyro(const double raw[3], const double offset[3],
                              const double scale[3], const remeizu_mount_matrix_t *mat,
                              float out_rads[3]) {
    /* Linux IIO ABI: in_anglvel_* scaled value is in rad/s (same as Android) */
    float x = (float)remeizu_iio_scale_sample(raw[0], offset[0], scale[0]);
    float y = (float)remeizu_iio_scale_sample(raw[1], offset[1], scale[1]);
    float z = (float)remeizu_iio_scale_sample(raw[2], offset[2], scale[2]);
    remeizu_iio_apply_mount_matrix(mat, x, y, z, out_rads);
}

void remeizu_iio_convert_magn_gauss(const double raw[3], const double offset[3],
                                    const double scale[3], const remeizu_mount_matrix_t *mat,
                                    float out_ut[3]) {
    /* Linux IIO ABI: in_magn_* scaled value is in Gauss; Android uses micro-Tesla (1 G = 100 uT) */
    float x = (float)(remeizu_iio_scale_sample(raw[0], offset[0], scale[0]) * REMEIZU_GAUSS_TO_UT);
    float y = (float)(remeizu_iio_scale_sample(raw[1], offset[1], scale[1]) * REMEIZU_GAUSS_TO_UT);
    float z = (float)(remeizu_iio_scale_sample(raw[2], offset[2], scale[2]) * REMEIZU_GAUSS_TO_UT);
    remeizu_iio_apply_mount_matrix(mat, x, y, z, out_ut);
}

float remeizu_iio_convert_light(double raw, double offset, double scale, bool is_processed) {
    double lux = is_processed ? raw : remeizu_iio_scale_sample(raw, offset, scale);
    if (lux < 0.0) {
        lux = 0.0;
    }
    return (float)lux;
}

float remeizu_iio_convert_proximity(double raw, double offset, double scale,
                                    double near_threshold, bool high_means_near,
                                    bool is_meters) {
    double val = remeizu_iio_scale_sample(raw, offset, scale);
    if (is_meters) {
        double cm = val * 100.0;
        if (cm < 0.0) {
            cm = 0.0;
        }
        return (float)cm;
    }
    bool is_near = high_means_near ? (val >= near_threshold) : (val <= near_threshold);
    return is_near ? REMEIZU_PROX_NEAR_CM : REMEIZU_PROX_FAR_CM;
}

bool remeizu_iio_parse_type_spec(const char *spec_str, remeizu_iio_type_spec_t *out) {
    if (!spec_str || !out) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    char endian[3] = {0};
    char sign_ch = '\0';
    unsigned int realbits = 0U;
    unsigned int storagebits = 0U;
    unsigned int shift = 0U;

    int matched = sscanf(spec_str, "%2[a-z]:%c%u/%u>>%u",
                         endian, &sign_ch, &realbits, &storagebits, &shift);
    if (matched < 4) {
        return false;
    }

    if (strcmp(endian, "le") == 0) {
        out->is_big_endian = false;
    } else if (strcmp(endian, "be") == 0) {
        out->is_big_endian = true;
    } else {
        return false;
    }

    if (sign_ch == 's') {
        out->is_signed = true;
    } else if (sign_ch == 'u') {
        out->is_signed = false;
    } else {
        return false;
    }

    if (realbits == 0U || realbits > 64U ||
        (storagebits != 8U && storagebits != 16U && storagebits != 32U && storagebits != 64U) ||
        realbits + shift > storagebits) {
        return false;
    }

    out->realbits = (uint8_t)realbits;
    out->storagebits = (uint8_t)storagebits;
    out->shift = (matched >= 5) ? (uint8_t)shift : 0U;
    return true;
}

bool remeizu_iio_decode_scan_sample(const uint8_t *buf, size_t buf_len,
                                    const remeizu_iio_type_spec_t *spec,
                                    int64_t *out_val) {
    if (!buf || !spec || !out_val) {
        return false;
    }
    size_t nbytes = (size_t)spec->storagebits / 8U;
    if (nbytes == 0U || nbytes > 8U || buf_len < nbytes || spec->realbits == 0U) {
        return false;
    }

    uint64_t raw = 0ULL;
    if (spec->is_big_endian) {
        for (size_t i = 0U; i < nbytes; i++) {
            raw = (raw << 8) | (uint64_t)buf[i];
        }
    } else {
        for (size_t i = 0U; i < nbytes; i++) {
            raw |= ((uint64_t)buf[i]) << (i * 8U);
        }
    }

    raw >>= spec->shift;

    if (spec->realbits < 64U) {
        uint64_t mask = (1ULL << spec->realbits) - 1ULL;
        raw &= mask;
        if (spec->is_signed) {
            uint64_t sign_bit = 1ULL << (spec->realbits - 1U);
            if ((raw & sign_bit) != 0ULL) {
                raw |= ~mask;
            }
        }
    }

    *out_val = (int64_t)raw;
    return true;
}

unsigned int remeizu_iio_classify_filename(const char *filename) {
    if (!filename) {
        return 0U;
    }
    if (strncmp(filename, "in_accel_", 9) == 0 &&
        (strstr(filename, "_raw") || strstr(filename, "_input"))) {
        return REMEIZU_IIO_CAP_ACCEL;
    }
    if (strncmp(filename, "in_anglvel_", 11) == 0 &&
        (strstr(filename, "_raw") || strstr(filename, "_input"))) {
        return REMEIZU_IIO_CAP_GYRO;
    }
    if (strncmp(filename, "in_magn_", 8) == 0 &&
        (strstr(filename, "_raw") || strstr(filename, "_input"))) {
        return REMEIZU_IIO_CAP_MAGN;
    }
    if (strncmp(filename, "in_illuminance", 14) == 0 &&
        (strstr(filename, "_raw") || strstr(filename, "_input"))) {
        return REMEIZU_IIO_CAP_LIGHT;
    }
    if (strncmp(filename, "in_proximity", 12) == 0 &&
        (strstr(filename, "_raw") || strstr(filename, "_input"))) {
        return REMEIZU_IIO_CAP_PROX;
    }
    return 0U;
}

bool remeizu_iio_parse_mount_matrix(const char *str, remeizu_mount_matrix_t *out) {
    if (!str || !out) {
        return false;
    }
    /* Linux IIO mount_matrix format: "1, 0, 0; 0, 1, 0; 0, 0, 1" */
    float vals[9];
    int count = sscanf(str, " %f , %f , %f ; %f , %f , %f ; %f , %f , %f",
                       &vals[0], &vals[1], &vals[2],
                       &vals[3], &vals[4], &vals[5],
                       &vals[6], &vals[7], &vals[8]);
    if (count != 9) {
        return false;
    }
    for (int i = 0; i < 9; i++) {
        out->m[i] = vals[i];
    }
    return true;
}

#endif /* REMEIZU_IIO_MATH_IMPL */

#ifdef __cplusplus
}
#endif

#endif /* REMEIZU_SENSORS_IIO_MATH_H */
