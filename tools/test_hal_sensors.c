/* SPDX-License-Identifier: Apache-2.0
 * Host (ASan+UBSan) and NDK arm64 (qemu-aarch64-static) test harness for
 * sensors_iio_remeizu.c and sensors_iio_math.h using a real temp IIO sysfs tree.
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
#include <unistd.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

static char g_test_iio_root[128];
static int g_fail_pthread_create = 0;

static int test_pthread_create(pthread_t *thread, const pthread_attr_t *attr,
                               void *(*start_routine)(void *), void *arg) {
    if (g_fail_pthread_create) {
        return EAGAIN;
    }
    return pthread_create(thread, attr, start_routine, arg);
}

#define REMEIZU_IIO_SYSFS_ROOT g_test_iio_root
#define pthread_create test_pthread_create
#include "../hardware/remeizu/sensors_iio_remeizu.c"
#undef pthread_create

static void write_text_file(const char *path, const char *content) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    assert(fd >= 0);
    size_t len = strlen(content);
    assert(write(fd, content, len) == (ssize_t)len);
    close(fd);
}

static void read_text_file(const char *path, char *buf, size_t sz) {
    int fd = open(path, O_RDONLY);
    assert(fd >= 0);
    ssize_t n = read(fd, buf, sz - 1U);
    assert(n >= 0);
    buf[n] = '\0';
    close(fd);
}

static void mkfile(const char *dir, const char *name, const char *content) {
    char path[384];
    int n = snprintf(path, sizeof(path), "%s/%s", dir, name);
    assert(n > 0 && (size_t)n < sizeof(path));
    write_text_file(path, content);
}

static void rm_rf_iio(const char *root) {
    DIR *d = opendir(root);
    if (!d) {
        return;
    }
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) {
            continue;
        }
        char sub[384];
        int n = snprintf(sub, sizeof(sub), "%s/%s", root, de->d_name);
        if (n <= 0 || (size_t)n >= sizeof(sub)) {
            continue;
        }
        struct stat st;
        if (lstat(sub, &st) == 0 && S_ISDIR(st.st_mode)) {
            rm_rf_iio(sub);
            rmdir(sub);
        } else {
            unlink(sub);
        }
    }
    closedir(d);
    rmdir(root);
}

static bool near_f(float a, float b, float eps) {
    float diff = a - b;
    if (diff < 0.0f) {
        diff = -diff;
    }
    return diff <= eps;
}

static void test_iio_math_and_parsers(void) {
    /* Scale & mount matrix */
    assert(near_f((float)remeizu_iio_scale_sample(100.0, -20.0, 0.5), 40.0f, 1e-4f));

    remeizu_mount_matrix_t rot;
    assert(remeizu_iio_parse_mount_matrix("0, -1, 0; 1, 0, 0; 0, 0, 1\n", &rot));
    float out[3] = {0};
    remeizu_iio_apply_mount_matrix(&rot, 1.0f, 2.0f, 3.0f, out);
    assert(near_f(out[0], -2.0f, 1e-5f));
    assert(near_f(out[1], 1.0f, 1e-5f));
    assert(near_f(out[2], 3.0f, 1e-5f));
    remeizu_iio_apply_mount_matrix(NULL, 1.0f, 2.0f, 3.0f, out);
    assert(near_f(out[0], 1.0f, 1e-5f) && near_f(out[1], 2.0f, 1e-5f) &&
           near_f(out[2], 3.0f, 1e-5f));

    /* Mount matrix rejection cases */
    assert(!remeizu_iio_parse_mount_matrix(NULL, &rot));
    assert(!remeizu_iio_parse_mount_matrix("1, 0, 0; 0, nan, 0; 0, 0, 1", &rot));
    assert(!remeizu_iio_parse_mount_matrix("1, 0, 0; 0, inf, 0; 0, 0, 1", &rot));
    assert(!remeizu_iio_parse_mount_matrix("1, 0, 0; 0, 1, 0; 0, 0, 1 junk", &rot));
    assert(!remeizu_iio_parse_mount_matrix("1, 0, 0; 0, 1, 0", &rot));

    /* Accel / Gyro / Mag conversions */
    const double raw3[3] = {100.0, -50.0, 25.0};
    const double off3[3] = {0.0, 10.0, -5.0};
    const double sc3[3] = {0.01, 0.01, 0.01};
    remeizu_iio_convert_accel(raw3, off3, sc3, &rot, out);
    /* pre-rot: (1.0, -0.4, 0.2), post-rot: (0.4, 1.0, 0.2) */
    assert(near_f(out[0], 0.4f, 1e-4f));
    assert(near_f(out[1], 1.0f, 1e-4f));
    assert(near_f(out[2], 0.2f, 1e-4f));

    remeizu_iio_convert_gyro(raw3, off3, sc3, NULL, out);
    assert(near_f(out[0], 1.0f, 1e-4f) && near_f(out[1], -0.4f, 1e-4f) &&
           near_f(out[2], 0.2f, 1e-4f));

    remeizu_iio_convert_magn_gauss(raw3, off3, sc3, NULL, out);
    assert(near_f(out[0], 100.0f, 1e-3f) && near_f(out[1], -40.0f, 1e-3f) &&
           near_f(out[2], 20.0f, 1e-3f));

    /* Light & proximity edge cases (NaN/Inf/negative clamping) */
    assert(near_f(remeizu_iio_convert_light(120.0, 10.0, 2.0, false), 260.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_light(120.0, 10.0, 2.0, true), 120.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_light(-5.0, 0.0, 1.0, false), 0.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_light(NAN, 0.0, 1.0, false), 0.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_light(INFINITY, 0.0, 1.0, false), 0.0f, 1e-4f));

    assert(near_f(remeizu_iio_convert_proximity(60.0, 0.0, 1.0, 50.0, true, false),
                  REMEIZU_PROX_NEAR_CM, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(40.0, 0.0, 1.0, 50.0, true, false),
                  REMEIZU_PROX_FAR_CM, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(40.0, 0.0, 1.0, 50.0, false, false),
                  REMEIZU_PROX_NEAR_CM, 1e-4f));
    /* Raw near levels use ADC counts even when the chip exposes gain. */
    assert(near_f(remeizu_iio_convert_proximity(60.0, 0.0, 6.4, 120.0, true, false),
                  REMEIZU_PROX_FAR_CM, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(120.0, 0.0, 0.1, 120.0, true, false),
                  REMEIZU_PROX_NEAR_CM, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(30.0, 0.0, 0.001, 0.0, true, true),
                  3.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(0.03, 0.0, 1.0, 0.0, true, true), 3.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(-1.0, 0.0, 1.0, 0.0, true, true), 0.0f, 1e-4f));
    assert(near_f(remeizu_iio_convert_proximity(NAN, 0.0, 1.0, 50.0, true, false),
                  REMEIZU_PROX_FAR_CM, 1e-4f));

    /* Type spec parser & scan sample decoder (regression for shift overflow & UB) */
    remeizu_iio_type_spec_t spec;
    assert(remeizu_iio_parse_type_spec("le:s16/16>>0", &spec));
    assert(!spec.is_big_endian && spec.is_signed && spec.realbits == 16 &&
           spec.storagebits == 16 && spec.shift == 0);
    const uint8_t le_neg[2] = {0x18, 0xFC}; /* -1000 */
    int64_t val = 0;
    assert(remeizu_iio_decode_scan_sample(le_neg, sizeof(le_neg), &spec, &val));
    assert(val == -1000);

    assert(remeizu_iio_parse_type_spec("be:s12/16>>4\n", &spec));
    const uint8_t be_neg[2] = {0xFF, 0xF0}; /* -1 << 4 */
    assert(remeizu_iio_decode_scan_sample(be_neg, sizeof(be_neg), &spec, &val));
    assert(val == -1);

    assert(remeizu_iio_parse_type_spec("le:u8/8", &spec));
    const uint8_t u8_val[1] = {0xFE};
    assert(remeizu_iio_decode_scan_sample(u8_val, sizeof(u8_val), &spec, &val));
    assert(val == 254);

    /* Reject malformed / overflowing type specs */
    assert(!remeizu_iio_parse_type_spec(NULL, &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/16>>-1", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/16>>4294967295", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/16>>", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/16>>0xyz", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/16garbage", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s0/16>>0", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s17/16>>0", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s12/16>>5", &spec));
    assert(!remeizu_iio_parse_type_spec("le:s16/24>>0", &spec));
    assert(!remeizu_iio_parse_type_spec("xx:s16/16>>0", &spec));
    assert(!remeizu_iio_parse_type_spec("le:x16/16>>0", &spec));

    /* Direct invalid spec passed to decoder must fail safely without UB */
    remeizu_iio_type_spec_t bad_spec = {false, true, 16, 16, 200};
    assert(!remeizu_iio_decode_scan_sample(le_neg, sizeof(le_neg), &bad_spec, &val));
    bad_spec = (remeizu_iio_type_spec_t){false, true, 16, 24, 0};
    assert(!remeizu_iio_decode_scan_sample(le_neg, sizeof(le_neg), &bad_spec, &val));
    bad_spec = (remeizu_iio_type_spec_t){false, true, 16, 16, 0};
    assert(!remeizu_iio_decode_scan_sample(le_neg, 1, &bad_spec, &val));

    /* Filename classification suffix validation */
    assert(remeizu_iio_classify_filename("in_accel_x_raw") == REMEIZU_IIO_CAP_ACCEL);
    assert(remeizu_iio_classify_filename("in_accel_y_input") == REMEIZU_IIO_CAP_ACCEL);
    assert(remeizu_iio_classify_filename("in_anglvel_z_raw") == REMEIZU_IIO_CAP_GYRO);
    assert(remeizu_iio_classify_filename("in_magn_x_raw") == REMEIZU_IIO_CAP_MAGN);
    assert(remeizu_iio_classify_filename("in_illuminance_input") == REMEIZU_IIO_CAP_LIGHT);
    assert(remeizu_iio_classify_filename("in_illuminance0_raw") == REMEIZU_IIO_CAP_LIGHT);
    assert(remeizu_iio_classify_filename("in_proximity_raw") == REMEIZU_IIO_CAP_PROX);
    assert(remeizu_iio_classify_filename("in_proximity0_input") == REMEIZU_IIO_CAP_PROX);
    assert(remeizu_iio_classify_filename("in_accel_x_raw_available") == 0U);
    assert(remeizu_iio_classify_filename("in_illuminance_raw_offset") == 0U);
    assert(remeizu_iio_classify_filename("in_proximity_scale") == 0U);
    assert(remeizu_iio_classify_filename(NULL) == 0U);
}

static void setup_fake_iio_tree(void) {
    snprintf(g_test_iio_root, sizeof(g_test_iio_root), "/var/tmp/remeizu-iio-test.XXXXXX");
    assert(mkdtemp(g_test_iio_root) != NULL);

    char d0[256], d1[256], d2[256], d3[256];
    snprintf(d0, sizeof(d0), "%s/iio:device0", g_test_iio_root);
    snprintf(d1, sizeof(d1), "%s/iio:device1", g_test_iio_root);
    snprintf(d2, sizeof(d2), "%s/iio:device2", g_test_iio_root);
    snprintf(d3, sizeof(d3), "%s/iio:device3", g_test_iio_root);
    assert(mkdir(d0, 0755) == 0);
    assert(mkdir(d1, 0755) == 0);
    assert(mkdir(d2, 0755) == 0);
    assert(mkdir(d3, 0755) == 0);

    /* Device 0: IMU (accel + gyro) with 90-deg mount_matrix */
    mkfile(d0, "name", "bmi160\n");
    mkfile(d0, "mount_matrix", "0, -1, 0; 1, 0, 0; 0, 0, 1\n");
    mkfile(d0, "in_accel_scale", "0.001\n");
    mkfile(d0, "in_accel_offset", "0\n");
    mkfile(d0, "in_accel_z_offset", "100\n");
    mkfile(d0, "in_accel_x_raw", "1000\n");
    mkfile(d0, "in_accel_y_raw", "-2000\n");
    mkfile(d0, "in_accel_z_raw", "9700\n");
    mkfile(d0, "in_anglvel_scale", "0.01\n");
    mkfile(d0, "in_anglvel_x_raw", "10\n");
    mkfile(d0, "in_anglvel_y_raw", "20\n");
    mkfile(d0, "in_anglvel_z_raw", "30\n");
    mkfile(d0, "sampling_frequency", "50.00\n");

    /* Device 1: Magnetometer (Gauss -> uT) */
    mkfile(d1, "name", "ak09911\n");
    mkfile(d1, "in_magn_scale", "0.001\n");
    mkfile(d1, "in_magn_x_raw", "200\n");
    mkfile(d1, "in_magn_y_raw", "-300\n");
    mkfile(d1, "in_magn_z_raw", "400\n");

    /* Device 2: ALS (raw + scale + offset) + Proximity (processed input must ignore raw scale) */
    mkfile(d2, "name", "stk3311\n");
    mkfile(d2, "in_illuminance_raw", "100\n");
    mkfile(d2, "in_illuminance_scale", "2.5\n");
    mkfile(d2, "in_illuminance_offset", "10\n");
    mkfile(d2, "in_proximity_input", "100\n");
    mkfile(d2, "in_proximity_scale", "0.001\n"); /* Must be ignored for _input */

    /* Device 3: Corrupt/NaN sensor to verify non-finite rejection */
    mkfile(d3, "name", "corrupt_als\n");
    /* An isolated X axis cannot produce an Android vector. */
    mkfile(d3, "in_accel_x_raw", "20\n");
    mkfile(d3, "in_illuminance_input", "nan\n");
}

static bool poll_until_type(struct sensors_poll_device_t *poll_dev, int expected_type,
                            int expected_handle, sensors_event_t *out) {
    for (int tries = 0; tries < 64; tries++) {
        sensors_event_t ev[8];
        int n = poll_dev->poll(poll_dev, ev, 8);
        assert(n > 0);
        for (int i = 0; i < n; i++) {
            if (ev[i].type == expected_type &&
                (expected_handle < 0 || ev[i].sensor == expected_handle)) {
                *out = ev[i];
                return true;
            }
        }
    }
    return false;
}

int main(void) {
    test_iio_math_and_parsers();
    setup_fake_iio_tree();

    /* Module ABI & discovery checks */
    assert(HMI.common.tag == HARDWARE_MODULE_TAG);
    assert(strcmp(HMI.common.id, SENSORS_HARDWARE_MODULE_ID) == 0);
    assert(HMI.get_sensors_list(&HMI, NULL) == -EINVAL);

    const struct sensor_t *list = NULL;
    int count = HMI.get_sensors_list(&HMI, &list);
    assert(count == 6 && list != NULL);

    int h_accel = -1, h_gyro = -1, h_magn = -1, h_light = -1, h_prox = -1, h_bad_als = -1;
    for (int i = 0; i < count; i++) {
        if (list[i].type == SENSOR_TYPE_ACCELEROMETER) {
            h_accel = list[i].handle;
        } else if (list[i].type == SENSOR_TYPE_GYROSCOPE) {
            h_gyro = list[i].handle;
        } else if (list[i].type == SENSOR_TYPE_MAGNETIC_FIELD) {
            h_magn = list[i].handle;
        } else if (list[i].type == SENSOR_TYPE_PROXIMITY) {
            h_prox = list[i].handle;
        } else if (list[i].type == SENSOR_TYPE_LIGHT) {
            if (strstr(list[i].name, "stk3311")) {
                h_light = list[i].handle;
            } else if (strstr(list[i].name, "corrupt_als")) {
                h_bad_als = list[i].handle;
            }
        }
    }
    assert(h_accel > 0 && h_gyro > 0 && h_magn > 0 && h_light > 0 && h_prox > 0 && h_bad_als > 0);

    /* Open validation & pthread_create failure path */
    hw_device_t *base = NULL;
    assert(HMI.common.methods->open(&HMI.common, "wrong", &base) == -EINVAL);
    assert(HMI.common.methods->open(&HMI.common, NULL, &base) == -EINVAL);
    assert(HMI.common.methods->open(&HMI.common, SENSORS_HARDWARE_POLL, NULL) == -EINVAL);

    g_fail_pthread_create = 1;
    assert(HMI.common.methods->open(&HMI.common, SENSORS_HARDWARE_POLL, &base) == -EAGAIN);
    assert(base == NULL);
    g_fail_pthread_create = 0;

    assert(HMI.common.methods->open(&HMI.common, SENSORS_HARDWARE_POLL, &base) == 0);
    assert(base != NULL && base->tag == HARDWARE_DEVICE_TAG);
    assert(base->version == SENSORS_DEVICE_API_VERSION_1_3);

    sensors_poll_device_1_t *dev = (sensors_poll_device_1_t *)base;

    /* NULL & invalid argument checks */
    assert(dev->activate(NULL, h_accel, 1) == -EINVAL);
    assert(dev->activate(&dev->v0, 999, 1) == -EINVAL);
    assert(dev->setDelay(NULL, h_accel, 10000000LL) == -EINVAL);
    assert(dev->setDelay(&dev->v0, h_accel, -1) == -EINVAL);
    assert(dev->setDelay(&dev->v0, 999, 10000000LL) == -EINVAL);
    assert(dev->batch(NULL, h_accel, 0, 10000000LL, 0) == -EINVAL);
    assert(dev->batch(dev, h_accel, 0, -1, 0) == -EINVAL);
    assert(dev->batch(dev, h_accel, 0, 10000000LL, -1) == -EINVAL);
    assert(dev->batch(dev, 999, 0, 10000000LL, 0) == -EINVAL);
    assert(dev->flush(NULL, h_accel) == -EINVAL);
    assert(dev->flush(dev, h_accel) == -EINVAL); /* Inactive sensor */
    assert(dev->flush(dev, 999) == -EINVAL);
    sensors_event_t dummy_ev;
    assert(dev->poll(NULL, &dummy_ev, 1) == -EINVAL);
    assert(dev->poll(&dev->v0, NULL, 1) == -EINVAL);
    assert(dev->poll(&dev->v0, &dummy_ev, 0) == -EINVAL);

    /* DRY_RUN batch must not modify stored period/latency or sysfs */
    assert(dev->batch(dev, h_accel, SENSORS_BATCH_DRY_RUN, 5000000LL, 12345LL) == 0);
    assert(find_sensor_by_handle(h_accel)->max_latency_ns == 0);

    /* Real batch updates period, clamping to minDelay (5ms -> 200 Hz) and writing sysfs */
    assert(dev->batch(dev, h_accel, 0, 1000000LL, 50000000LL) == 0);
    assert(find_sensor_by_handle(h_accel)->period_ns == 5000000LL);
    assert(find_sensor_by_handle(h_accel)->max_latency_ns == 50000000LL);
    char freq_path[384], freq_buf[32];
    snprintf(freq_path, sizeof(freq_path), "%s/iio:device0/sampling_frequency", g_test_iio_root);
    read_text_file(freq_path, freq_buf, sizeof(freq_buf));
    assert(strncmp(freq_buf, "200.00", 6) == 0);

    /* Activate accel, gyro, magn, light, prox, corrupt_als and verify scaled samples */
    assert(dev->batch(dev, h_gyro, 0, 5000000LL, 0) == 0);
    assert(dev->batch(dev, h_magn, 0, 10000000LL, 0) == 0);
    assert(dev->batch(dev, h_light, 0, 10000000LL, 0) == 0);
    assert(dev->batch(dev, h_prox, 0, 10000000LL, 0) == 0);
    assert(dev->batch(dev, h_bad_als, 0, 10000000LL, 0) == 0);

    assert(dev->activate(&dev->v0, h_accel, 1) == 0);
    assert(dev->activate(&dev->v0, h_gyro, 1) == 0);
    assert(dev->activate(&dev->v0, h_magn, 1) == 0);
    assert(dev->activate(&dev->v0, h_light, 1) == 0);
    assert(dev->activate(&dev->v0, h_prox, 1) == 0);
    assert(dev->activate(&dev->v0, h_bad_als, 1) == 0);

    sensors_event_t ev_accel = {0}, ev_gyro = {0}, ev_magn = {0}, ev_light = {0}, ev_prox = {0};
    bool got_accel = false, got_gyro = false, got_magn = false, got_light = false, got_prox = false;
    for (int tries = 0; tries < 64 && !(got_accel && got_gyro && got_magn && got_light && got_prox);
         tries++) {
        sensors_event_t batch_ev[16];
        int n = dev->poll(&dev->v0, batch_ev, 16);
        assert(n > 0);
        for (int i = 0; i < n; i++) {
            assert(batch_ev[i].sensor != h_bad_als); /* NaN sysfs must never emit */
            if (batch_ev[i].sensor == h_accel && !got_accel) {
                ev_accel = batch_ev[i];
                got_accel = true;
            } else if (batch_ev[i].sensor == h_gyro && !got_gyro) {
                ev_gyro = batch_ev[i];
                got_gyro = true;
            } else if (batch_ev[i].sensor == h_magn && !got_magn) {
                ev_magn = batch_ev[i];
                got_magn = true;
            } else if (batch_ev[i].sensor == h_light && !got_light) {
                ev_light = batch_ev[i];
                got_light = true;
            } else if (batch_ev[i].sensor == h_prox && !got_prox) {
                ev_prox = batch_ev[i];
                got_prox = true;
            }
        }
    }
    assert(got_accel && got_gyro && got_magn && got_light && got_prox);

    assert(ev_accel.version == (int32_t)sizeof(sensors_event_t));
    /* Pre-rot: (1.0, -2.0, (9700+100)*0.001=9.8); post-rot: (2.0, 1.0, 9.8) */
    assert(near_f(ev_accel.acceleration.x, 2.0f, 1e-3f));
    assert(near_f(ev_accel.acceleration.y, 1.0f, 1e-3f));
    assert(near_f(ev_accel.acceleration.z, 9.8f, 1e-3f));
    assert(ev_accel.acceleration.status == SENSOR_STATUS_ACCURACY_HIGH);

    /* Pre-rot: (0.1, 0.2, 0.3); post-rot: (-0.2, 0.1, 0.3) */
    assert(near_f(ev_gyro.gyro.x, -0.2f, 1e-3f));
    assert(near_f(ev_gyro.gyro.y, 0.1f, 1e-3f));
    assert(near_f(ev_gyro.gyro.z, 0.3f, 1e-3f));

    /* (0.2, -0.3, 0.4) G * 100 -> (20, -30, 40) uT */
    assert(near_f(ev_magn.magnetic.x, 20.0f, 1e-2f));
    assert(near_f(ev_magn.magnetic.y, -30.0f, 1e-2f));
    assert(near_f(ev_magn.magnetic.z, 40.0f, 1e-2f));

    /* (100 + 10) * 2.5 = 275.0 lux */
    assert(near_f(ev_light.light, 275.0f, 1e-2f));

    /* in_proximity_input = 100 >= 50 -> NEAR (0.0 cm), ignoring raw scale */
    assert(near_f(ev_prox.distance, REMEIZU_PROX_NEAR_CM, 1e-4f));

    /* Update proximity to FAR (10 < 50) and verify on-change event fires */
    sensors_event_t ev;
    char prox_path[384];
    snprintf(prox_path, sizeof(prox_path), "%s/iio:device2/in_proximity_input", g_test_iio_root);
    write_text_file(prox_path, "10\n");
    assert(poll_until_type(&dev->v0, SENSOR_TYPE_PROXIMITY, h_prox, &ev));
    assert(near_f(ev.distance, REMEIZU_PROX_FAR_CM, 1e-4f));

    /* Flush active sensor -> META_DATA_FLUSH_COMPLETE */
    assert(dev->flush(dev, h_accel) == 0);
    assert(poll_until_type(&dev->v0, SENSOR_TYPE_META_DATA, 0, &ev));
    assert(ev.meta_data.what == META_DATA_FLUSH_COMPLETE);
    assert(ev.meta_data.sensor == h_accel);

    /* Deactivate all sensors */
    for (int i = 0; i < count; i++) {
        assert(dev->activate(&dev->v0, list[i].handle, 0) == 0);
    }

    /* Data injection mode & stale event purge on activate */
    assert(HMI.set_operation_mode(99U) == -EINVAL);
    sensors_event_t inj;
    memset(&inj, 0, sizeof(inj));
    inj.version = (int32_t)sizeof(sensors_event_t);
    inj.sensor = h_accel;
    inj.type = SENSOR_TYPE_ACCELEROMETER;
    inj.timestamp = 123456789LL;
    inj.acceleration.x = 3.5f;

    assert(dev->inject_sensor_data(dev, &inj) == -EPERM);
    assert(HMI.set_operation_mode(SENSOR_HAL_DATA_INJECTION_MODE) == 0);

    /* Invalid injected events rejected */
    sensors_event_t bad_inj = inj;
    bad_inj.version = 1;
    assert(dev->inject_sensor_data(dev, &bad_inj) == -EINVAL);
    bad_inj = inj;
    bad_inj.sensor = 999;
    assert(dev->inject_sensor_data(dev, &bad_inj) == -EINVAL);

    /* Valid injection delivered by poll() */
    assert(dev->inject_sensor_data(dev, &inj) == 0);
    sensors_event_t got;
    assert(dev->poll(&dev->v0, &got, 1) == 1);
    assert(got.sensor == h_accel && got.timestamp == 123456789LL &&
           near_f(got.acceleration.x, 3.5f, 1e-5f));

    /* Stale event purge: inject accel event + light event, activate(accel) purges ONLY accel */
    sensors_event_t inj_light = inj;
    inj_light.sensor = h_light;
    inj_light.type = SENSOR_TYPE_LIGHT;
    inj_light.light = 42.0f;
    assert(dev->inject_sensor_data(dev, &inj) == 0);
    assert(dev->inject_sensor_data(dev, &inj_light) == 0);
    assert(dev->activate(&dev->v0, h_accel, 1) == 0);
    assert(dev->poll(&dev->v0, &got, 1) == 1);
    assert(got.sensor == h_light && near_f(got.light, 42.0f, 1e-5f));

    assert(HMI.set_operation_mode(SENSOR_HAL_NORMAL_MODE) == 0);

    /* Close resets active state cleanly; reopen starts with all sensors inactive */
    assert(base->close(NULL) == -EINVAL);
    assert(base->close(base) == 0);
    for (int i = 0; i < count; i++) {
        assert(!g_sensors[i].active);
    }

    hw_device_t *base2 = NULL;
    assert(HMI.common.methods->open(&HMI.common, SENSORS_HARDWARE_POLL, &base2) == 0);
    assert(base2->close(base2) == 0);

    rm_rf_iio(g_test_iio_root);
    puts("PASS sensors HAL ABI, IIO math, discovery, scaling, batch, flush, injection and lifecycle");
    return 0;
}
