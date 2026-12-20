/* SPDX-License-Identifier: Apache-2.0
 * Host (ASan+UBSan) and NDK arm64 (qemu-aarch64-static) test harness for
 * lights_vibrator_thermal_remeizu.c across all three compile modes:
 *   -DREMEIZU_HAL_LIGHTS
 *   -DREMEIZU_HAL_VIBRATOR
 *   -DREMEIZU_HAL_THERMAL
 */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <float.h>
#include <linux/input.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

#if !defined(REMEIZU_HAL_LIGHTS) && !defined(REMEIZU_HAL_VIBRATOR) && !defined(REMEIZU_HAL_THERMAL)
#define REMEIZU_HAL_LIGHTS 1
#endif

static char g_test_root[128];
#if defined(REMEIZU_HAL_VIBRATOR)
static char g_test_input_dir[160];
#endif
#if defined(REMEIZU_HAL_THERMAL)
static char g_test_proc_stat[160];
#endif

#if defined(REMEIZU_HAL_LIGHTS)
static int g_write_mode = 0; /* 0=normal, 1=1-byte-at-a-time+EINTR, 2=return 0 (short/stall) */
static int g_eintr_once = 0;

static ssize_t test_write(int fd, const void *buf, size_t count) {
    if (g_write_mode == 2) {
        errno = 0; /* Ensure zero-progress write still returns -EIO, not 0 */
        return 0;
    }
    if (g_write_mode == 1) {
        if (!g_eintr_once) {
            g_eintr_once = 1;
            errno = EINTR;
            return -1;
        }
        return write(fd, buf, count > 1U ? 1U : count);
    }
    return write(fd, buf, count);
}
#define write test_write
#endif

#if defined(REMEIZU_HAL_VIBRATOR)
static int g_ff_mock_enabled = 0;
static int g_ff_next_id = 7;
static int g_ff_uploads = 0;
static int g_ff_removes = 0;
static int g_ff_last_length = -1;
static int g_ff_last_play_val = -1;
static int g_ff_fail_play_short = 0;
static int g_ff_fail_stop_write = 0;
static int g_ff_fail_rmff = 0;
static int g_ff_active_fd = -1;

static int test_ioctl(int fd, unsigned long req, ...) {
    if (!g_ff_mock_enabled) {
        errno = ENOTTY;
        return -1;
    }
    va_list ap;
    va_start(ap, req);
    if (req == EVIOCGBIT(0, (EV_MAX / 8) + 1)) {
        uint8_t *bits = va_arg(ap, uint8_t *);
        va_end(ap);
        bits[EV_FF / 8U] |= (uint8_t)(1U << (EV_FF % 8U));
        g_ff_active_fd = fd;
        return (EV_MAX / 8) + 1;
    }
    if (req == EVIOCGBIT(EV_FF, (FF_MAX / 8) + 1)) {
        uint8_t *bits = va_arg(ap, uint8_t *);
        va_end(ap);
        bits[FF_RUMBLE / 8U] |= (uint8_t)(1U << (FF_RUMBLE % 8U));
        return (FF_MAX / 8) + 1;
    }
    if (req == EVIOCSFF) {
        struct ff_effect *eff = va_arg(ap, struct ff_effect *);
        va_end(ap);
        assert(eff->type == FF_RUMBLE);
        g_ff_uploads++;
        g_ff_last_length = eff->replay.length;
        eff->id = (int16_t)(g_ff_next_id++);
        return 0;
    }
    if (req == EVIOCRMFF) {
        int id = va_arg(ap, int);
        va_end(ap);
        (void)id;
        g_ff_removes++;
        if (g_ff_fail_rmff) {
            errno = EIO;
            return -1;
        }
        return 0;
    }
    va_end(ap);
    errno = ENOTTY;
    return -1;
}

static ssize_t test_vib_write(int fd, const void *buf, size_t count) {
    if (g_ff_mock_enabled && fd == g_ff_active_fd && count == sizeof(struct input_event)) {
        const struct input_event *ev = (const struct input_event *)buf;
        assert(ev->type == EV_FF);
        g_ff_last_play_val = ev->value;
        if (ev->value == 1 && g_ff_fail_play_short) {
            errno = 0; /* Partial/zero write without errno must return -EIO */
            return 0;
        }
        if (ev->value == 0 && g_ff_fail_stop_write) {
            errno = EIO;
            return -1;
        }
        return (ssize_t)count;
    }
    return write(fd, buf, count);
}
#define ioctl test_ioctl
#define write test_vib_write
#endif

#define REMEIZU_SYSFS_ROOT g_test_root
#if defined(REMEIZU_HAL_VIBRATOR)
#define REMEIZU_DEV_INPUT_DIR g_test_input_dir
#endif
#if defined(REMEIZU_HAL_THERMAL)
#define REMEIZU_PROC_STAT_PATH g_test_proc_stat
#endif

#include "../hardware/remeizu/lights_vibrator_thermal_remeizu.c"

#if defined(REMEIZU_HAL_LIGHTS)
#undef write
#endif
#if defined(REMEIZU_HAL_VIBRATOR)
#undef ioctl
#undef write
#endif

static void mkdir_p(const char *path) {
    char tmp[384];
    int n = snprintf(tmp, sizeof(tmp), "%s", path);
    assert(n > 0 && (size_t)n < sizeof(tmp));
    for (char *p = tmp + 1; *p != '\0'; p++) {
        if (*p == '/') {
            *p = '\0';
            (void)mkdir(tmp, 0755);
            *p = '/';
        }
    }
    (void)mkdir(tmp, 0755);
}

static void write_file_raw(const char *path, const char *content) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    assert(fd >= 0);
    size_t len = strlen(content);
    if (len > 0U) {
        assert(write(fd, content, len) == (ssize_t)len);
    }
    close(fd);
}

#if defined(REMEIZU_HAL_LIGHTS) || defined(REMEIZU_HAL_VIBRATOR)
static void read_file_raw(const char *path, char *buf, size_t sz) {
    int fd = open(path, O_RDONLY);
    assert(fd >= 0);
    ssize_t n = read(fd, buf, sz - 1U);
    assert(n >= 0);
    buf[n] = '\0';
    close(fd);
}
#endif

static void rm_rf(const char *root) {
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
            rm_rf(sub);
            rmdir(sub);
        } else {
            chmod(sub, 0644);
            unlink(sub);
        }
    }
    closedir(d);
    rmdir(root);
}

#if defined(REMEIZU_HAL_LIGHTS)
static void run_lights_tests(void) {
    assert(HMI.tag == HARDWARE_MODULE_TAG);
    assert(strcmp(HMI.id, LIGHTS_HARDWARE_MODULE_ID) == 0);

    hw_device_t *base = NULL;
    assert(HMI.methods->open(&HMI, NULL, &base) == -EINVAL);
    assert(HMI.methods->open(&HMI, "unknown", &base) == -EINVAL);
    assert(HMI.methods->open(&HMI, LIGHT_ID_BACKLIGHT, NULL) == -EINVAL);

    /* 1. Backlight: missing -> -ENOENT, then dynamically discovered once created */
    assert(HMI.methods->open(&HMI, LIGHT_ID_BACKLIGHT, &base) == 0);
    assert(base->tag == HARDWARE_DEVICE_TAG && base->version == LIGHTS_DEVICE_API_VERSION_2_0);
    struct light_device_t *bl = (struct light_device_t *)base;

    struct light_state_t st;
    memset(&st, 0, sizeof(st));
    st.color = 0xFF808080U;
    assert(bl->set_light(NULL, &st) == -EINVAL);
    assert(bl->set_light(bl, NULL) == -EINVAL);
    assert(bl->set_light(bl, &st) == -ENOENT);

    /* Low-persistence returns -ENOSYS without touching hardware */
    st.brightnessMode = BRIGHTNESS_MODE_LOW_PERSISTENCE;
    assert(bl->set_light(bl, &st) == -ENOSYS);
    st.brightnessMode = 0;

    /* Create /sys/class/backlight/mtk-bl */
    char dir[256], p_br[320], p_max[320], buf[64];
    snprintf(dir, sizeof(dir), "%s/sys/class/backlight/mtk-bl", g_test_root);
    mkdir_p(dir);
    snprintf(p_br, sizeof(p_br), "%s/brightness", dir);
    snprintf(p_max, sizeof(p_max), "%s/max_brightness", dir);
    write_file_raw(p_br, "0\n");
    write_file_raw(p_max, "1023\n");

    st.color = 0xFFFFFFFFU;
    assert(bl->set_light(bl, &st) == 0);
    read_file_raw(p_br, buf, sizeof(buf));
    assert(strcmp(buf, "1023\n") == 0);

    /* Minimum non-zero brightness must not round down to 0 */
    write_file_raw(p_max, "100\n");
    assert(truncate(p_br, 0) == 0);
    st.color = 0xFF010101U; /* luma = 1 -> 1*100/255 rounds to 1 */
    assert(bl->set_light(bl, &st) == 0);
    read_file_raw(p_br, buf, sizeof(buf));
    assert(strcmp(buf, "1\n") == 0);

    /* Partial writes + EINTR retry succeed; zero-progress write returns -EIO */
    assert(truncate(p_br, 0) == 0);
    g_write_mode = 1;
    g_eintr_once = 0;
    st.color = 0xFF808080U;
    assert(bl->set_light(bl, &st) == 0);
    assert(g_eintr_once == 1);
    read_file_raw(p_br, buf, sizeof(buf));
    assert(strcmp(buf, "50\n") == 0);
    g_write_mode = 2;
    assert(bl->set_light(bl, &st) == -EIO);
    g_write_mode = 0;

    /* Remove /sys/class/backlight/mtk-bl and verify fallback to lcd-backlight */
    unlink(p_br);
    unlink(p_max);
    rmdir(dir);
    snprintf(dir, sizeof(dir), "%s/sys/class/leds/lcd-backlight", g_test_root);
    mkdir_p(dir);
    snprintf(p_br, sizeof(p_br), "%s/brightness", dir);
    write_file_raw(p_br, "0\n");
    st.color = 0xFF404040U;
    assert(bl->set_light(bl, &st) == 0);
    read_file_raw(p_br, buf, sizeof(buf));
    assert(atoi(buf) > 0);
    assert(base->close(NULL) == -EINVAL);
    assert(base->close(base) == 0);

    /* 2. Buttons light: missing returns -ENOENT, fallback keyboard-backlight, error propagation */
    assert(HMI.methods->open(&HMI, LIGHT_ID_BUTTONS, &base) == 0);
    struct light_device_t *btn = (struct light_device_t *)base;
    assert(btn->set_light(btn, &st) == -ENOENT);

    snprintf(dir, sizeof(dir), "%s/sys/class/leds/keyboard-backlight", g_test_root);
    mkdir_p(dir);
    snprintf(p_br, sizeof(p_br), "%s/brightness", dir);
    write_file_raw(p_br, "0\n");
    assert(btn->set_light(btn, &st) == 0);
    chmod(p_br, 0444);
    if (geteuid() != 0) {
        assert(btn->set_light(btn, &st) == -EACCES);
    }
    chmod(p_br, 0644);
    assert(base->close(base) == 0);

    /* 3. RGB / Notifications: missing -> -ENOENT, mx-led fallback + timed blink, RGB + error */
    assert(HMI.methods->open(&HMI, LIGHT_ID_NOTIFICATIONS, &base) == 0);
    struct light_device_t *rgb = (struct light_device_t *)base;
    st.color = 0xFFFF8000U;
    st.flashMode = LIGHT_FLASH_TIMED;
    st.flashOnMS = 250;
    st.flashOffMS = 750;
    assert(rgb->set_light(rgb, &st) == -ENOENT);

    /* Monochrome mx-led fallback */
    snprintf(dir, sizeof(dir), "%s/sys/class/leds/mx-led", g_test_root);
    mkdir_p(dir);
    char p_trig[320], p_on[320], p_off[320];
    snprintf(p_br, sizeof(p_br), "%s/brightness", dir);
    snprintf(p_trig, sizeof(p_trig), "%s/trigger", dir);
    snprintf(p_on, sizeof(p_on), "%s/delay_on", dir);
    snprintf(p_off, sizeof(p_off), "%s/delay_off", dir);
    write_file_raw(p_br, "0\n");
    write_file_raw(p_trig, "none\n");
    write_file_raw(p_on, "0\n");
    write_file_raw(p_off, "0\n");
    assert(rgb->set_light(rgb, &st) == 0);
    read_file_raw(p_trig, buf, sizeof(buf));
    assert(strcmp(buf, "timer\n") == 0);
    read_file_raw(p_on, buf, sizeof(buf));
    assert(strcmp(buf, "250\n") == 0);
    read_file_raw(p_off, buf, sizeof(buf));
    assert(strcmp(buf, "750\n") == 0);

    assert(truncate(p_trig, 0) == 0);
    st.flashMode = LIGHT_FLASH_NONE;
    assert(rgb->set_light(rgb, &st) == 0);
    read_file_raw(p_trig, buf, sizeof(buf));
    assert(strcmp(buf, "none\n") == 0);

    /* RGB channels: partial RGB (red+green without blue) works, EACCES on green propagates */
    char dr[256], dg[256], pr[320], pg[320];
    snprintf(dr, sizeof(dr), "%s/sys/class/leds/red", g_test_root);
    snprintf(dg, sizeof(dg), "%s/sys/class/leds/green", g_test_root);
    mkdir_p(dr);
    mkdir_p(dg);
    snprintf(pr, sizeof(pr), "%s/brightness", dr);
    snprintf(pg, sizeof(pg), "%s/brightness", dg);
    write_file_raw(pr, "0\n");
    write_file_raw(pg, "0\n");
    st.color = 0xFFFF8000U;
    assert(rgb->set_light(rgb, &st) == 0);
    read_file_raw(pr, buf, sizeof(buf));
    assert(strcmp(buf, "255\n") == 0);
    read_file_raw(pg, buf, sizeof(buf));
    assert(strcmp(buf, "128\n") == 0);

    chmod(pg, 0444);
    if (geteuid() != 0) {
        assert(rgb->set_light(rgb, &st) == -EACCES);
    }
    chmod(pg, 0644);
    assert(base->close(base) == 0);
    puts("PASS lights HAL ABI, discovery, scaling, blink, partial-write and error propagation");
}
#endif

#if defined(REMEIZU_HAL_VIBRATOR)
static void run_vibrator_tests(void) {
    assert(HMI.tag == HARDWARE_MODULE_TAG);
    assert(strcmp(HMI.id, VIBRATOR_HARDWARE_MODULE_ID) == 0);

    snprintf(g_test_input_dir, sizeof(g_test_input_dir), "%s/dev/input", g_test_root);

    hw_device_t *base = NULL;
    assert(HMI.methods->open(&HMI, NULL, &base) == -EINVAL);
    assert(HMI.methods->open(&HMI, "wrong", &base) == -EINVAL);
    assert(HMI.methods->open(&HMI, VIBRATOR_DEVICE_ID_MAIN, NULL) == -EINVAL);

    /* 1. VIB_BACKEND_NONE -> both vibrator_on and vibrator_off return -ENODEV */
    assert(HMI.methods->open(&HMI, VIBRATOR_DEVICE_ID_MAIN, &base) == 0);
    vibrator_device_t *v = (vibrator_device_t *)base;
    assert(v->vibrator_on(NULL, 50) == -EINVAL);
    assert(v->vibrator_off(NULL) == -EINVAL);
    assert(v->vibrator_on(v, 50) == -ENODEV);
    assert(v->vibrator_off(v) == -ENODEV);
    assert(base->close(NULL) == -EINVAL);
    assert(base->close(base) == 0);

    /* 2. VIB_BACKEND_TIMED_OUTPUT (including unsigned > INT_MAX without overflow) */
    char dir[256], p_en[320], buf[64];
    snprintf(dir, sizeof(dir), "%s/sys/class/timed_output/vibrator", g_test_root);
    mkdir_p(dir);
    snprintf(p_en, sizeof(p_en), "%s/enable", dir);
    write_file_raw(p_en, "0\n");

    assert(HMI.methods->open(&HMI, VIBRATOR_DEVICE_ID_MAIN, &base) == 0);
    v = (vibrator_device_t *)base;
    assert(v->vibrator_on(v, 3000000000U) == 0);
    read_file_raw(p_en, buf, sizeof(buf));
    assert(strcmp(buf, "3000000000\n") == 0);
    assert(truncate(p_en, 0) == 0);
    assert(v->vibrator_off(v) == 0);
    read_file_raw(p_en, buf, sizeof(buf));
    assert(strcmp(buf, "0\n") == 0);
    assert(base->close(base) == 0);

    /* 3. VIB_BACKEND_LED_TIMED (duration + activate, and timeout_ms=0 stops) */
    char p_dur[320], p_act[320];
    snprintf(dir, sizeof(dir), "%s/sys/class/leds/vibrator", g_test_root);
    mkdir_p(dir);
    snprintf(p_dur, sizeof(p_dur), "%s/duration", dir);
    snprintf(p_act, sizeof(p_act), "%s/activate", dir);
    write_file_raw(p_dur, "0\n");
    write_file_raw(p_act, "0\n");

    assert(HMI.methods->open(&HMI, VIBRATOR_DEVICE_ID_MAIN, &base) == 0);
    v = (vibrator_device_t *)base;
    assert(v->vibrator_on(v, 150) == 0);
    read_file_raw(p_dur, buf, sizeof(buf));
    assert(strcmp(buf, "150\n") == 0);
    read_file_raw(p_act, buf, sizeof(buf));
    assert(strcmp(buf, "1\n") == 0);
    assert(v->vibrator_on(v, 0) == 0);
    read_file_raw(p_act, buf, sizeof(buf));
    assert(strcmp(buf, "0\n") == 0);
    assert(base->close(base) == 0);

    /* 4. VIB_BACKEND_INPUT_FF */
    mkdir_p(g_test_input_dir);
    char ev_path[320];
    snprintf(ev_path, sizeof(ev_path), "%s/event0", g_test_input_dir);
    write_file_raw(ev_path, "");
    g_ff_mock_enabled = 1;

    assert(HMI.methods->open(&HMI, VIBRATOR_DEVICE_ID_MAIN, &base) == 0);
    v = (vibrator_device_t *)base;

    /* Clamp duration > 65535 */
    assert(v->vibrator_on(v, 100000U) == 0);
    assert(g_ff_uploads == 1 && g_ff_last_length == 0xFFFF && g_ff_last_play_val == 1);

    /* Regression: timeout_ms == 0 must stop instead of uploading length=0 (infinite!) */
    int uploads_before = g_ff_uploads;
    assert(v->vibrator_on(v, 0U) == 0);
    assert(g_ff_uploads == uploads_before && g_ff_removes == 1 && g_ff_last_play_val == 0);

    /* Regression: short play write returns -EIO AND removes uploaded effect */
    g_ff_fail_play_short = 1;
    int removes_before = g_ff_removes;
    assert(v->vibrator_on(v, 80U) == -EIO);
    assert(g_ff_removes == removes_before + 1);
    g_ff_fail_play_short = 0;

    /* Regression: vibrator_off propagates write / EVIOCRMFF errors */
    assert(v->vibrator_on(v, 80U) == 0);
    g_ff_fail_stop_write = 1;
    assert(v->vibrator_off(v) == -EIO);
    g_ff_fail_stop_write = 0;

    assert(v->vibrator_on(v, 80U) == 0);
    g_ff_fail_rmff = 1;
    assert(v->vibrator_off(v) == -EIO);
    g_ff_fail_rmff = 0;

    assert(base->close(base) == 0);
    g_ff_mock_enabled = 0;
    puts("PASS vibrator HAL ABI, input-FF, timed-led, timed-output, 0ms stop and error handling");
}
#endif

#if defined(REMEIZU_HAL_THERMAL)
static void make_zone(int idx, const char *type, const char *temp,
                      const char *tp0_type, const char *tp0_temp,
                      const char *tp1_type, const char *tp1_temp) {
    char dir[256], path[320];
    snprintf(dir, sizeof(dir), "%s/sys/class/thermal/thermal_zone%d", g_test_root, idx);
    mkdir_p(dir);
    snprintf(path, sizeof(path), "%s/type", dir);
    write_file_raw(path, type);
    if (temp) {
        snprintf(path, sizeof(path), "%s/temp", dir);
        write_file_raw(path, temp);
    }
    if (tp0_type && tp0_temp) {
        snprintf(path, sizeof(path), "%s/trip_point_0_type", dir);
        write_file_raw(path, tp0_type);
        snprintf(path, sizeof(path), "%s/trip_point_0_temp", dir);
        write_file_raw(path, tp0_temp);
    }
    if (tp1_type && tp1_temp) {
        snprintf(path, sizeof(path), "%s/trip_point_1_type", dir);
        write_file_raw(path, tp1_type);
        snprintf(path, sizeof(path), "%s/trip_point_1_temp", dir);
        write_file_raw(path, tp1_temp);
    }
}

static void make_cooling(int idx, const char *type, const char *cur_state) {
    char dir[256], path[320];
    snprintf(dir, sizeof(dir), "%s/sys/class/thermal/cooling_device%d", g_test_root, idx);
    mkdir_p(dir);
    snprintf(path, sizeof(path), "%s/type", dir);
    write_file_raw(path, type);
    snprintf(path, sizeof(path), "%s/cur_state", dir);
    write_file_raw(path, cur_state);
}

static bool near_f(float a, float b, float eps) {
    float d = a - b;
    return (d < 0.0f ? -d : d) <= eps;
}

static void run_thermal_tests(void) {
    assert(HMI.common.tag == HARDWARE_MODULE_TAG);
    assert(strcmp(HMI.common.id, THERMAL_HARDWARE_MODULE_ID) == 0);
    hw_device_t *dummy = NULL;
    assert(HMI.common.methods->open(&HMI.common, "thermal", &dummy) == -ENOSYS);

    /* NULL module checks */
    assert(HMI.getTemperatures(NULL, NULL, 0) == -EINVAL);
    assert(HMI.getCpuUsages(NULL, NULL) == -EINVAL);
    assert(HMI.getCoolingDevices(NULL, NULL, 0) == -EINVAL);

    /* Create sparse thermal zones including index > 31, duplicate names, corrupt temp & disabled tp */
    make_zone(0, "mtkts_cpu\n", "45500\n", "passive\n", "80000\n", "critical\n", "105000\n");
    make_zone(5, "mali_gpu\n", "52000\n", NULL, NULL, NULL, NULL);
    make_zone(40, "mtkts_cpu\n", "notanumber\n", NULL, NULL, NULL, NULL);
    make_zone(41, "battery\n", "34200\n", NULL, NULL, NULL, NULL);
    make_zone(42, "mtktsap_skin\n", "38100\n", "passive\n", "-274000\n", "hot\n", "70000\n");

    assert(HMI.getTemperatures(&HMI, NULL, 0) == 5);
    temperature_t partial[2];
    assert(HMI.getTemperatures(&HMI, partial, 2) == 5);
    assert(partial[0].type == DEVICE_TEMPERATURE_CPU && near_f(partial[0].current_value, 45.5f, 1e-3f));
    assert(partial[1].type == DEVICE_TEMPERATURE_GPU && near_f(partial[1].current_value, 52.0f, 1e-3f));

    temperature_t all[8];
    assert(HMI.getTemperatures(&HMI, all, 8) == 5);
    assert(strcmp(all[0].name, "mtkts_cpu") == 0);
    assert(near_f(all[0].throttling_threshold, 80.0f, 1e-3f));
    assert(near_f(all[0].shutdown_threshold, 105.0f, 1e-3f));
    assert(all[0].vr_throttling_threshold == UNKNOWN_TEMPERATURE);

    /* Zone 40: duplicate name disambiguated & corrupt temp -> UNKNOWN_TEMPERATURE (not 0.0C!) */
    assert(strcmp(all[2].name, "mtkts_cpu_40") == 0);
    assert(all[2].type == DEVICE_TEMPERATURE_CPU);
    assert(all[2].current_value == UNKNOWN_TEMPERATURE);

    assert(all[3].type == DEVICE_TEMPERATURE_BATTERY && near_f(all[3].current_value, 34.2f, 1e-3f));
    assert(all[4].type == DEVICE_TEMPERATURE_SKIN && near_f(all[4].current_value, 38.1f, 1e-3f));
    assert(all[4].throttling_threshold == UNKNOWN_TEMPERATURE); /* -274000 disabled tp ignored */
    assert(near_f(all[4].shutdown_threshold, 70.0f, 1e-3f));

    /* Cooling devices: non-fan skipped, duplicate fan names disambiguated, bad state -> 0 */
    make_cooling(2, "thermal-cpufreq-0\n", "3\n");
    make_cooling(10, "chassis-fan\n", "1500\n");
    make_cooling(25, "chassis-fan\n", "bad\n");
    assert(HMI.getCoolingDevices(&HMI, NULL, 0) == 2);
    cooling_device_t cdevs[4];
    assert(HMI.getCoolingDevices(&HMI, cdevs, 1) == 2);
    assert(cdevs[0].type == FAN_RPM && strcmp(cdevs[0].name, "chassis-fan") == 0 &&
           near_f(cdevs[0].current_value, 1500.0f, 1e-3f));
    assert(HMI.getCoolingDevices(&HMI, cdevs, 4) == 2);
    assert(strcmp(cdevs[1].name, "chassis-fan_25") == 0 &&
           near_f(cdevs[1].current_value, 0.0f, 1e-3f));

    /* CPU usages with 2000-byte intr line + offline cpu1 */
    snprintf(g_test_proc_stat, sizeof(g_test_proc_stat), "%s/proc_stat", g_test_root);
    FILE *fp = fopen(g_test_proc_stat, "w");
    assert(fp != NULL);
    fputs("cpu  1000 100 200 5000 50 10 20 0\n", fp);
    fputs("cpu0 100 20 30 500 50 0 0 0\n", fp);
    fputs("intr ", fp);
    for (int i = 0; i < 400; i++) {
        fputs("12345 ", fp);
    }
    fputs("\n", fp);
    fclose(fp);

    char cpu1_dir[256], cpu1_on[320];
    snprintf(cpu1_dir, sizeof(cpu1_dir), "%s/sys/devices/system/cpu/cpu1", g_test_root);
    mkdir_p(cpu1_dir);
    snprintf(cpu1_on, sizeof(cpu1_on), "%s/online", cpu1_dir);
    write_file_raw(cpu1_on, "0\n");

    ssize_t ncpus = HMI.getCpuUsages(&HMI, NULL);
    assert(ncpus >= 1 && ncpus <= REMEIZU_MAX_CPUS);
    cpu_usage_t usages[REMEIZU_MAX_CPUS];
    memset(usages, 0, sizeof(usages));
    assert(HMI.getCpuUsages(&HMI, usages) == ncpus);
    assert(strcmp(usages[0].name, "CPU0") == 0 && usages[0].is_online);
    long tps = sysconf(_SC_CLK_TCK);
    if (tps <= 0) {
        tps = 100;
    }
    uint64_t exp_active = (uint64_t)((150ULL * 1000ULL) / (unsigned long long)tps);
    uint64_t exp_total = (uint64_t)((700ULL * 1000ULL) / (unsigned long long)tps);
    assert(usages[0].active == exp_active && usages[0].total == exp_total);
    if (ncpus >= 2) {
        assert(strcmp(usages[1].name, "CPU1") == 0 && !usages[1].is_online);
    }
    puts("PASS thermal HAL ABI, sparse zones, corrupt temp, cooling devices and CPU usages");
}
#endif

int main(void) {
    snprintf(g_test_root, sizeof(g_test_root), "/var/tmp/remeizu-lvt-test.XXXXXX");
    assert(mkdtemp(g_test_root) != NULL);

#if defined(REMEIZU_HAL_LIGHTS)
    run_lights_tests();
#elif defined(REMEIZU_HAL_VIBRATOR)
    run_vibrator_tests();
#elif defined(REMEIZU_HAL_THERMAL)
    run_thermal_tests();
#endif

    rm_rf(g_test_root);
    return 0;
}
