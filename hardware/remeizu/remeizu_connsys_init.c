/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_connsys_init.c - Open-Source MediaTek CONNSYS / WMT Loader & Launcher Daemon
 *
 * Clean-room open-source replacement for the closed-source proprietary binaries:
 *   1. /vendor/bin/wmt_loader    (ELF64-aarch64)
 *   2. /vendor/bin/6620_launcher (ELF64-aarch64)
 *
 * Supported SoCs (Legacy 3.18/4.4/4.9 & Mainline Linux 6.18 CONNSYS):
 *   - MT6735 / MT6737 / MT6737M / MT6753 (0x6735 / 0x6737 / 0x0321 / 0x0335 / 0x0337)
 *   - MT6750 / MT6755                    (0x6755 / 0x6750 / 0x0326)
 *   - MT6797 (Helio X20 / MX6)           (0x6797 / 0x0279)
 *
 * Features:
 *   - Multi-SoC chip detection & normalization via /dev/wmtdetect
 *   - Priority firmware directory scanning (/vendor/firmware, /lib/firmware, ...)
 *   - Exact MediaTek ROMv2_lm_patch*.bin / ROMv3_patch*.bin header parsing & sorting
 *   - Automatic WMT_SOC.cfg selection (SoC-specific -> WMT_SOC.cfg -> WMT.cfg)
 *   - Retry + watchdog supervision over /dev/stpwmt with poll() & resp_%d replies
 *   - Subsystem readiness probing (/dev/wmtWifi, /dev/stpbt, /dev/stpgps) and
 *     Android property signaling (persist.mtk.wcn.combo.chipid + sys.remeizu.connsys.ready)
 */

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#ifdef __ANDROID__
#include <sys/system_properties.h>
#endif

#include "remeizu_connsys_proto.h"

#ifndef CONNSYS_OPEN_RETRIES
#define CONNSYS_OPEN_RETRIES            20
#endif
#ifndef CONNSYS_OPEN_RETRY_US
#define CONNSYS_OPEN_RETRY_US           500000U
#endif
#ifndef CONNSYS_PWR_ON_RETRIES
#define CONNSYS_PWR_ON_RETRIES          20
#endif
#ifndef CONNSYS_PWR_ON_RETRY_US
#define CONNSYS_PWR_ON_RETRY_US         1000000U
#endif
#ifndef CONNSYS_SUBSYS_WAIT_TICKS
#define CONNSYS_SUBSYS_WAIT_TICKS       10
#endif
#ifndef CONNSYS_SUBSYS_WAIT_US
#define CONNSYS_SUBSYS_WAIT_US          200000U
#endif
#ifndef CONNSYS_WATCHDOG_POLL_MS
#define CONNSYS_WATCHDOG_POLL_MS        5000
#endif
#ifndef CONNSYS_MAX_REOPEN_BACKOFF_S
#define CONNSYS_MAX_REOPEN_BACKOFF_S    16
#endif

static volatile sig_atomic_t g_terminate = 0;

#ifndef REMEIZU_CONNSYS_NO_MAIN
static void sig_handler(int sig) {
    (void)sig;
    g_terminate = 1;
}
#endif

static int default_android_prop_set(void *ctx, const char *key, const char *val) {
    (void)ctx;
#ifdef __ANDROID__
    if (__system_property_set(key, val) != 0) {
        fprintf(stderr, "remeizu_connsys_init: warn: property_set(%s=%s) failed\n", key, val);
        return -1;
    }
    return 0;
#else
    printf("remeizu_connsys_init: [host-prop] %s=%s\n", key, val);
    return 0;
#endif
}

static connsys_prop_set_fn g_prop_set_fn = default_android_prop_set;
static void *g_prop_set_ctx = NULL;

static int android_prop_set(void *ctx, const char *key, const char *val) {
    (void)ctx;
    if (!g_prop_set_fn) {
        return 0;
    }
    return g_prop_set_fn(g_prop_set_ctx, key, val);
}

static void sleep_us(unsigned int us) {
    if (us == 0) {
        return;
    }
    struct timespec req;
    req.tv_sec  = (time_t)(us / 1000000U);
    req.tv_nsec = (long)((us % 1000000U) * 1000U);
    (void)nanosleep(&req, NULL);
}

static int open_with_retry(const char *path, int flags, int max_retries, unsigned int delay_us) {
    int fd = -1;
    int last_errno = ENOENT;
    for (int retry = 0; retry < max_retries && !g_terminate; retry++) {
        fd = open(path, flags);
        if (fd >= 0) {
            return fd;
        }
        last_errno = errno;
        if (retry + 1 < max_retries) {
            sleep_us(delay_us);
        }
    }
    errno = last_errno;
    return -1;
}

/* ============================================================================
 * Phase 1: WMT Detect & Kernel Module Init (replaces /vendor/bin/wmt_loader)
 * ============================================================================ */
static int run_wmt_loader_phase(int *out_raw_chip_id) {
    int fd = open_with_retry("/dev/wmtdetect", O_RDWR | O_NOCTTY | O_CLOEXEC,
                             CONNSYS_OPEN_RETRIES, CONNSYS_OPEN_RETRY_US);
    if (fd < 0) {
        fprintf(stderr, "remeizu_connsys_init: open(/dev/wmtdetect) failed: %s\n",
                strerror(errno));
        return -1;
    }

    int chip_id = -1;
    bool external_chip = false;

    for (int attempt = 0; attempt < 5 && !g_terminate; attempt++) {
        int pwr_ret = ioctl(fd, COMBO_IOCTL_EXT_CHIP_PWR_ON, NULL);
        if (pwr_ret == 0) {
            int ext_detected = ioctl(fd, COMBO_IOCTL_EXT_CHIP_DETECT, NULL);
            if (ext_detected > 0) {
                external_chip = true;
                chip_id = ioctl(fd, COMBO_IOCTL_GET_CHIP_ID, NULL);
                (void)ioctl(fd, COMBO_IOCTL_DO_SDIO_AUDS, &chip_id);
            }
            (void)ioctl(fd, COMBO_IOCTL_EXT_CHIP_PWR_OFF, NULL);
        }

        if (!external_chip) {
            chip_id = ioctl(fd, COMBO_IOCTL_GET_SOC_CHIP_ID, NULL);
        }

        if (chip_id > 0) {
            break;
        }
        sleep_us(CONNSYS_OPEN_RETRY_US);
    }

    if (chip_id <= 0) {
        fprintf(stderr, "remeizu_connsys_init: failed to detect CONNSYS chip ID\n");
        close(fd);
        return -1;
    }

    const struct connsys_soc_desc *soc = connsys_lookup_soc(chip_id);
    printf("remeizu_connsys_init: detected %s CONNSYS chipid=0x%04x (canonical=0x%04x family=%s)\n",
           external_chip ? "external" : "internal SoC",
           chip_id,
           connsys_normalize_chip_id(chip_id),
           soc ? soc->family : "generic");

    connsys_signal_chipid_props(chip_id, android_prop_set, NULL);

    if (ioctl(fd, COMBO_IOCTL_SET_CHIP_ID, chip_id) < 0) {
        fprintf(stderr, "remeizu_connsys_init: COMBO_IOCTL_SET_CHIP_ID(0x%04x) warn: %s\n",
                chip_id, strerror(errno));
    }

    int init_ret = -1;
    for (int retry = 0; retry < 3 && !g_terminate; retry++) {
        init_ret = ioctl(fd, COMBO_IOCTL_DO_MODULE_INIT, chip_id);
        if (init_ret == 0) {
            break;
        }
        fprintf(stderr, "remeizu_connsys_init: COMBO_IOCTL_DO_MODULE_INIT(0x%04x) attempt %d -> %d (%s)\n",
                chip_id, retry + 1, init_ret, strerror(errno));
        sleep_us(CONNSYS_OPEN_RETRY_US);
    }

    printf("remeizu_connsys_init: COMBO_IOCTL_DO_MODULE_INIT(0x%04x) -> %d\n", chip_id, init_ret);
    close(fd);

    if (out_raw_chip_id) {
        *out_raw_chip_id = chip_id;
    }
    return (init_ret == 0) ? 0 : -1;
}

/* ============================================================================
 * Patch Discovery & Registration against /dev/stpwmt
 * ============================================================================ */
static size_t build_fw_dir_list(const char *custom_dir, const char **dirs, size_t max_dirs) {
    static const char *const defaults[] = {
        "/vendor/firmware",
        "/lib/firmware",
        "/lib/firmware/mediatek",
        "/system/etc/firmware",
        "/etc/firmware",
    };
    size_t n = 0;

    if (custom_dir && custom_dir[0] != '\0' && n < max_dirs) {
        dirs[n++] = custom_dir;
    }

    for (size_t i = 0; i < sizeof(defaults) / sizeof(defaults[0]) && n < max_dirs; i++) {
        bool dup = false;
        for (size_t j = 0; j < n; j++) {
            if (strcmp(dirs[j], defaults[i]) == 0) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            dirs[n++] = defaults[i];
        }
    }
    return n;
}

static int register_connsys_patches(int stp_fd,
                                    const struct connsys_soc_desc *soc,
                                    const char *const *fw_dirs,
                                    size_t num_dirs) {
    int fw_ver = ioctl(stp_fd, WMT_IOCTL_GET_CHIP_INFO, WMTCHIN_FWVER);
    if (fw_ver < 0) {
        fw_ver = 0;
    }

    struct connsys_parsed_patch patches[CONNSYS_MAX_PATCH_SEGMENTS];
    char chosen_dir[256] = {0};
    int found = connsys_discover_patches(soc, fw_dirs, num_dirs, fw_ver,
                                         patches, CONNSYS_MAX_PATCH_SEGMENTS,
                                         chosen_dir, sizeof(chosen_dir));
    if (found <= 0) {
        fprintf(stderr, "remeizu_connsys_init: no matching ROM patches found (fw_ver=0x%04x)\n",
                fw_ver & 0xffff);
        return -1;
    }

    uint16_t total_num = patches[0].total_num;
    if ((uint16_t)found > total_num) {
        total_num = (uint16_t)found;
    }
    if (ioctl(stp_fd, WMT_IOCTL_SET_PATCH_NUM, (int)total_num) < 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_SET_PATCH_NUM(%u) warn: %s\n",
                total_num, strerror(errno));
    }

    int registered = 0;
    for (int i = 0; i < found; i++) {
        struct wmt_patch_info pinfo;
        connsys_build_patch_ioctl_info(&patches[i], &pinfo);
        if (ioctl(stp_fd, WMT_IOCTL_SET_PATCH_INFO, &pinfo) == 0) {
            printf("remeizu_connsys_init: registered [%u/%u] %s/%s (hw=0x%04x sw=0x%04x)\n",
                   patches[i].seq_num, total_num, chosen_dir, patches[i].filename,
                   patches[i].hw_ver, patches[i].sw_ver);
            registered++;
        } else {
            fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_SET_PATCH_INFO(%s) failed: %s\n",
                    patches[i].filename, strerror(errno));
        }
    }

    return (registered > 0) ? registered : -1;
}

static int power_on_connsys_with_retry(int stp_fd, int chip_id) {
    for (int attempt = 0; attempt < CONNSYS_PWR_ON_RETRIES && !g_terminate; attempt++) {
        if (ioctl(stp_fd, WMT_IOCTL_LPBK_POWER_CTRL, 1) == 0) {
            printf("remeizu_connsys_init: CONNSYS 0x%04x powered on (attempt %d)\n",
                   chip_id, attempt + 1);
            return 0;
        }
        (void)ioctl(stp_fd, WMT_IOCTL_LPBK_POWER_CTRL, 0);
        fprintf(stderr, "remeizu_connsys_init: power on 0x%04x failed (attempt %d/%d): %s\n",
                chip_id, attempt + 1, CONNSYS_PWR_ON_RETRIES, strerror(errno));
        sleep_us(CONNSYS_PWR_ON_RETRY_US);
    }
    return -1;
}

static int configure_stpwmt(int stp_fd,
                            int *chip_id_inout,
                            const char *const *fw_dirs,
                            size_t num_dirs,
                            int requested_stp_mode,
                            const struct connsys_soc_desc **out_soc) {
    int chip_id = *chip_id_inout;
    int queried_chip = ioctl(stp_fd, WMT_IOCTL_WMT_QUERY_CHIPID, NULL);
    if (queried_chip > 0) {
        chip_id = queried_chip;
    } else if (chip_id > 0) {
        if (ioctl(stp_fd, WMT_IOCTL_WMT_TELL_CHIPID, chip_id) < 0) {
            fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_WMT_TELL_CHIPID(0x%04x) failed: %s\n",
                    chip_id, strerror(errno));
            return -1;
        }
    } else {
        fprintf(stderr, "remeizu_connsys_init: unable to determine CONNSYS chip ID via /dev/stpwmt\n");
        return -1;
    }

    *chip_id_inout = chip_id;
    const struct connsys_soc_desc *soc = connsys_lookup_soc(chip_id);
    if (out_soc) {
        *out_soc = soc;
    }

    connsys_signal_chipid_props(chip_id, android_prop_set, NULL);

    /* Select and configure WMT_SOC.cfg / WMT.cfg */
    char cfg_name[64] = {0};
    char cfg_path[512] = {0};
    bool cfg_found = connsys_select_wmt_cfg(soc, fw_dirs, num_dirs,
                                            cfg_name, sizeof(cfg_name),
                                            cfg_path, sizeof(cfg_path));
    printf("remeizu_connsys_init: WMT cfg=%s (%s)\n",
           cfg_name, cfg_found ? cfg_path : "kernel default");
    if (ioctl(stp_fd, WMT_IOCTL_WMT_CFG_NAME, cfg_name) < 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_WMT_CFG_NAME(%s) warn: %s\n",
                cfg_name, strerror(errno));
    }

    /* Configure STP mode with MAND flag for internal SoC BTIF (matches 6620_launcher) */
    int effective_mode = (requested_stp_mode > 0)
                             ? requested_stp_mode
                             : (soc ? soc->default_stp_mode : STP_MODE_BTIF_FULL);
    int stp_arg = connsys_encode_stp_mode_arg(effective_mode, soc ? soc->is_internal_soc : true);
    if (ioctl(stp_fd, WMT_IOCTL_SET_STP_MODE, stp_arg) < 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_SET_STP_MODE(0x%02x) failed: %s\n",
                stp_arg, strerror(errno));
        return -1;
    }

    /* Clear launcher-kill flag */
    if (ioctl(stp_fd, WMT_IOCTL_SET_LAUNCHER_KILL, 0) < 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_SET_LAUNCHER_KILL(0) failed: %s\n",
                strerror(errno));
        return -1;
    }

    /* Discover & register ROM patches (best-effort when kernel loads firmware internally) */
    (void)register_connsys_patches(stp_fd, soc, fw_dirs, num_dirs);

    /* If kernel requests Always Power On (APO), bring CONNSYS up with retries */
    int apo = ioctl(stp_fd, WMT_IOCTL_GET_APO_FLAG, NULL);
    if (apo > 0) {
        if (power_on_connsys_with_retry(stp_fd, chip_id) != 0) {
            fprintf(stderr, "remeizu_connsys_init: APO power-on failed for 0x%04x\n", chip_id);
            return -1;
        }
    }

    return 0;
}

static void refresh_readiness_signaling(bool driver_ok,
                                        bool *last_driver_ready,
                                        struct connsys_readiness *last_state) {
    struct connsys_readiness cur;
    connsys_probe_subsystems("/dev", &cur);
    bool effective_ready = driver_ok && connsys_any_subsystem_ready(&cur);

    if (!last_state || !last_driver_ready ||
        effective_ready != *last_driver_ready ||
        cur.wifi_ready != last_state->wifi_ready ||
        cur.bt_ready   != last_state->bt_ready   ||
        cur.gps_ready  != last_state->gps_ready) {
        printf("remeizu_connsys_init: readiness wmtWifi=%d stpbt=%d stpgps=%d ready=%d\n",
               cur.wifi_ready ? 1 : 0,
               cur.bt_ready   ? 1 : 0,
               cur.gps_ready  ? 1 : 0,
               effective_ready ? 1 : 0);
        connsys_signal_readiness_props(effective_ready, &cur, android_prop_set, NULL);
        if (last_state) {
            *last_state = cur;
        }
        if (last_driver_ready) {
            *last_driver_ready = effective_ready;
        }
    }
}

static void send_wmt_response(int stp_fd, int status_code) {
    char resp[32];
    int len = connsys_format_wmt_resp(status_code, resp, sizeof(resp));
    if (len > 0) {
        ssize_t written = write(stp_fd, resp, (size_t)len);
        if (written < 0) {
            fprintf(stderr, "remeizu_connsys_init: write(%s) failed: %s\n",
                    resp, strerror(errno));
        }
    }
}

static int handle_stpwmt_command(int stp_fd,
                                 int chip_id,
                                 const struct connsys_soc_desc *soc,
                                 const char *const *fw_dirs,
                                 size_t num_dirs) {
    char cmd_buf[128];
    memset(cmd_buf, 0, sizeof(cmd_buf));
    ssize_t n = read(stp_fd, cmd_buf, sizeof(cmd_buf) - 1);
    if (n <= 0) {
        return (n < 0 && (errno == EINTR || errno == EAGAIN)) ? 0 : -1;
    }
    enum connsys_wmt_cmd cmd = connsys_parse_wmt_cmd(cmd_buf);
    int resp_rc = 0;

    switch (cmd) {
        case CONNSYS_CMD_SRH_PATCH:
            resp_rc = (register_connsys_patches(stp_fd, soc, fw_dirs, num_dirs) > 0) ? 0 : -1;
            break;
        case CONNSYS_CMD_PWR_ON:
            resp_rc = power_on_connsys_with_retry(stp_fd, chip_id);
            break;
        case CONNSYS_CMD_OPEN_STP:
        case CONNSYS_CMD_CLOSE_STP:
        case CONNSYS_CMD_RST_STP:
        case CONNSYS_CMD_BAUD:
            /* Internal BTIF mode requires no UART ldisc setup */
            resp_rc = 0;
            break;
        case CONNSYS_CMD_UNKNOWN:
        default:
            fprintf(stderr, "remeizu_connsys_init: unknown stpwmt cmd: %s\n", cmd_buf);
            resp_rc = -1;
            break;
    }
    send_wmt_response(stp_fd, resp_rc);
    return resp_rc;
}

/* ============================================================================
 * Phase 2: STP Launcher & Watchdog Event Loop (replaces /vendor/bin/6620_launcher)
 * ============================================================================ */
static int run_stp_launcher_phase(int chip_id, const char *custom_fw_dir,
                                  int stp_mode, bool daemon_loop) {
    const char *fw_dirs[8];
    size_t num_dirs = build_fw_dir_list(custom_fw_dir, fw_dirs, 8);

    int stp_fd = open_with_retry("/dev/stpwmt", O_RDWR | O_NOCTTY | O_CLOEXEC,
                                 CONNSYS_OPEN_RETRIES, CONNSYS_OPEN_RETRY_US);
    if (stp_fd < 0) {
        fprintf(stderr, "remeizu_connsys_init: open(/dev/stpwmt) failed: %s\n",
                strerror(errno));
        struct connsys_readiness empty = { false, false, false };
        connsys_signal_readiness_props(false, &empty, android_prop_set, NULL);
        return -1;
    }

    const struct connsys_soc_desc *soc = NULL;
    if (configure_stpwmt(stp_fd, &chip_id, fw_dirs, num_dirs, stp_mode, &soc) != 0) {
        struct connsys_readiness cur = { false, false, false };
        connsys_probe_subsystems("/dev", &cur);
        connsys_signal_readiness_props(false, &cur, android_prop_set, NULL);
        close(stp_fd);
        return -1;
    }

    /* Wait for /dev/wmtWifi, /dev/stpbt, /dev/stpgps while servicing any immediate
     * kernel /dev/stpwmt requests (e.g. srh_patch / pwr_on), even in -1 oneshot mode. */
    struct connsys_readiness readiness = { false, false, false };
    bool bringup_ok = true;
    int wait_ms = (int)(CONNSYS_SUBSYS_WAIT_US / 1000U);

    for (int tick = 0; tick < CONNSYS_SUBSYS_WAIT_TICKS && !g_terminate; tick++) {
        connsys_probe_subsystems("/dev", &readiness);
        if (readiness.wifi_ready && readiness.bt_ready && readiness.gps_ready) {
            break;
        }
        struct pollfd pfd;
        memset(&pfd, 0, sizeof(pfd));
        pfd.fd = stp_fd;
        pfd.events = POLLIN | POLLERR | POLLHUP;
        int prc = poll(&pfd, 1, wait_ms);
        if (prc > 0) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                fprintf(stderr, "remeizu_connsys_init: /dev/stpwmt error during bring-up (0x%x)\n",
                        (unsigned int)pfd.revents);
                bringup_ok = false;
                break;
            }
            if (pfd.revents & POLLIN) {
                (void)handle_stpwmt_command(stp_fd, chip_id, soc, fw_dirs, num_dirs);
            }
        }
    }
    connsys_probe_subsystems("/dev", &readiness);
    bool driver_ready = bringup_ok && connsys_any_subsystem_ready(&readiness);
    connsys_signal_readiness_props(driver_ready, &readiness, android_prop_set, NULL);

    if (!daemon_loop) {
        if (!driver_ready) {
            fprintf(stderr,
                    "remeizu_connsys_init: oneshot bring-up incomplete (wmtWifi=%d stpbt=%d stpgps=%d)\n",
                    readiness.wifi_ready ? 1 : 0,
                    readiness.bt_ready ? 1 : 0,
                    readiness.gps_ready ? 1 : 0);
        }
        close(stp_fd);
        return driver_ready ? 0 : -1;
    }

    /* Watchdog + kernel /dev/stpwmt command loop */
    unsigned int backoff_s = 1;
    bool driver_ok = bringup_ok;
    while (!g_terminate) {
        if (stp_fd < 0) {
            refresh_readiness_signaling(false, &driver_ready, &readiness);
            sleep(backoff_s);
            if (backoff_s < CONNSYS_MAX_REOPEN_BACKOFF_S) {
                backoff_s *= 2U;
            }
            if (g_terminate) {
                break;
            }
            stp_fd = open_with_retry("/dev/stpwmt", O_RDWR | O_NOCTTY | O_CLOEXEC,
                                     CONNSYS_OPEN_RETRIES, CONNSYS_OPEN_RETRY_US);
            if (stp_fd < 0) {
                continue;
            }
            if (configure_stpwmt(stp_fd, &chip_id, fw_dirs, num_dirs, stp_mode, &soc) != 0) {
                close(stp_fd);
                stp_fd = -1;
                driver_ok = false;
                continue;
            }
            driver_ok = true;
            refresh_readiness_signaling(driver_ok, &driver_ready, &readiness);
            backoff_s = 1;
            continue;
        }

        struct pollfd pfd;
        memset(&pfd, 0, sizeof(pfd));
        pfd.fd     = stp_fd;
        pfd.events = POLLIN | POLLERR | POLLHUP;

        int prc = poll(&pfd, 1, CONNSYS_WATCHDOG_POLL_MS);
        if (prc < 0) {
            if (errno == EINTR) {
                continue;
            }
            fprintf(stderr, "remeizu_connsys_init: poll(/dev/stpwmt) error: %s\n",
                    strerror(errno));
            sleep(1);
            continue;
        }

        if (prc == 0) {
            /* Watchdog tick: refresh subsystem readiness nodes */
            refresh_readiness_signaling(driver_ok, &driver_ready, &readiness);
            continue;
        }

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "remeizu_connsys_init: /dev/stpwmt hangup/error (0x%x), reopening in %us\n",
                    (unsigned int)pfd.revents, backoff_s);
            close(stp_fd);
            stp_fd = -1;
            driver_ok = false;
            continue;
        }

        if (pfd.revents & POLLIN) {
            (void)handle_stpwmt_command(stp_fd, chip_id, soc, fw_dirs, num_dirs);
            refresh_readiness_signaling(driver_ok, &driver_ready, &readiness);
        }
    }

    if (stp_fd >= 0) {
        (void)ioctl(stp_fd, WMT_IOCTL_SET_LAUNCHER_KILL, 1);
        close(stp_fd);
    }
    struct connsys_readiness down = { false, false, false };
    connsys_signal_readiness_props(false, &down, android_prop_set, NULL);
    return 0;
}

struct connsys_cli_opts {
    const char *fw_dir;
    int stp_mode;
    bool daemon_loop;
    bool show_help;
};

static int parse_strict_int(const char *s, int *out) {
    if (!s || s[0] == '\0' || !out) {
        return -1;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < INT32_MIN || v > INT32_MAX) {
        return -1;
    }
    *out = (int)v;
    return 0;
}

static int parse_connsys_args(int argc, char **argv, struct connsys_cli_opts *opts) {
    if (!opts) {
        return -1;
    }
    opts->fw_dir = "/vendor/firmware";
    opts->stp_mode = 0; /* 0 = auto-select from SoC descriptor */
    opts->daemon_loop = true;
    opts->show_help = false;

    opterr = 0;
    optind = 1;
    int opt;
    while ((opt = getopt(argc, argv, ":m:p:d:b:c:n:1h")) != -1) {
        switch (opt) {
            case 'm': {
                int mode = 0;
                if (parse_strict_int(optarg, &mode) != 0 ||
                    (mode != STP_MODE_UART_FULL && mode != STP_MODE_SDIO &&
                     mode != STP_MODE_BTIF_FULL)) {
                    fprintf(stderr, "remeizu_connsys_init: invalid -m STP mode '%s' (expected 1..3)\n",
                            optarg ? optarg : "");
                    return -1;
                }
                opts->stp_mode = mode;
                break;
            }
            case 'p':
                if (!optarg || optarg[0] == '\0') {
                    fprintf(stderr, "remeizu_connsys_init: -p requires a non-empty directory\n");
                    return -1;
                }
                opts->fw_dir = optarg;
                break;
            case 'd':
            case 'b':
            case 'c':
            case 'n':
                /* Accepted for 6620_launcher CLI compatibility */
                break;
            case '1':
                opts->daemon_loop = false;
                break;
            case 'h':
                opts->show_help = true;
                return 0;
            case ':':
                fprintf(stderr, "remeizu_connsys_init: option -%c requires an argument\n", optopt);
                return -1;
            case '?':
            default:
                fprintf(stderr, "remeizu_connsys_init: unknown option -%c\n", optopt);
                return -1;
        }
    }

    if (optind < argc) {
        fprintf(stderr, "remeizu_connsys_init: unexpected argument '%s'\n", argv[optind]);
        return -1;
    }
    return 0;
}

#ifndef REMEIZU_CONNSYS_NO_MAIN
static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [-m stp_mode] [-p firmware_dir] [-1]\n"
            "  -m <mode>  STP interface mode (1=UART, 2=SDIO, 3=BTIF default)\n"
            "  -p <dir>   Primary firmware directory (default: /vendor/firmware)\n"
            "  -1         One-shot initialization without watchdog daemon loop\n",
            prog);
}

int main(int argc, char **argv) {
    struct connsys_cli_opts opts;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sig_handler;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);

    if (parse_connsys_args(argc, argv, &opts) != 0) {
        print_usage(argv[0]);
        return 2;
    }
    if (opts.show_help) {
        print_usage(argv[0]);
        return 0;
    }

    int chip_id = -1;
    if (run_wmt_loader_phase(&chip_id) != 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT loader phase failed, attempting stpwmt fallback\n");
    }

    return (run_stp_launcher_phase(chip_id, opts.fw_dir, opts.stp_mode, opts.daemon_loop) == 0)
               ? 0
               : 1;
}
#endif /* REMEIZU_CONNSYS_NO_MAIN */
