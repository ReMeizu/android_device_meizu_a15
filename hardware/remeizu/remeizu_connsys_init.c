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

#define CONNSYS_OPEN_RETRIES            20
#define CONNSYS_OPEN_RETRY_US           500000U
#define CONNSYS_PWR_ON_RETRIES          20
#define CONNSYS_PWR_ON_RETRY_US         1000000U
#define CONNSYS_SUBSYS_WAIT_TICKS       10
#define CONNSYS_SUBSYS_WAIT_US          200000U
#define CONNSYS_WATCHDOG_POLL_MS        5000
#define CONNSYS_MAX_REOPEN_BACKOFF_S    16

static volatile sig_atomic_t g_terminate = 0;

static void sig_handler(int sig) {
    (void)sig;
    g_terminate = 1;
}

static int android_prop_set(void *ctx, const char *key, const char *val) {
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

static void sleep_us(unsigned int us) {
    struct timespec req;
    req.tv_sec  = (time_t)(us / 1000000U);
    req.tv_nsec = (long)((us % 1000000U) * 1000U);
    (void)nanosleep(&req, NULL);
}

static int open_with_retry(const char *path, int flags, int max_retries, unsigned int delay_us) {
    int fd = -1;
    for (int retry = 0; retry < max_retries && !g_terminate; retry++) {
        fd = open(path, flags);
        if (fd >= 0) {
            return fd;
        }
        if (retry + 1 < max_retries) {
            sleep_us(delay_us);
        }
    }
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
        (void)ioctl(stp_fd, WMT_IOCTL_WMT_TELL_CHIPID, chip_id);
    }

    *chip_id_inout = chip_id;
    const struct connsys_soc_desc *soc = connsys_lookup_soc(chip_id);
    if (out_soc) {
        *out_soc = soc;
    }

    if (chip_id > 0) {
        connsys_signal_chipid_props(chip_id, android_prop_set, NULL);
    }

    /* Select and configure WMT_SOC.cfg / WMT.cfg */
    char cfg_name[64] = {0};
    char cfg_path[512] = {0};
    bool cfg_found = connsys_select_wmt_cfg(soc, fw_dirs, num_dirs,
                                            cfg_name, sizeof(cfg_name),
                                            cfg_path, sizeof(cfg_path));
    printf("remeizu_connsys_init: WMT cfg=%s (%s)\n",
           cfg_name, cfg_found ? cfg_path : "kernel default");
    (void)ioctl(stp_fd, WMT_IOCTL_WMT_CFG_NAME, cfg_name);

    /* Configure STP mode with MAND flag for internal SoC BTIF (matches 6620_launcher) */
    int effective_mode = (requested_stp_mode > 0)
                             ? requested_stp_mode
                             : (soc ? soc->default_stp_mode : STP_MODE_BTIF_FULL);
    int stp_arg = connsys_encode_stp_mode_arg(effective_mode, soc ? soc->is_internal_soc : true);
    if (ioctl(stp_fd, WMT_IOCTL_SET_STP_MODE, stp_arg) < 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT_IOCTL_SET_STP_MODE(0x%02x) warn: %s\n",
                stp_arg, strerror(errno));
    }

    /* Clear launcher-kill flag */
    (void)ioctl(stp_fd, WMT_IOCTL_SET_LAUNCHER_KILL, 0);

    /* Discover & register ROM patches */
    (void)register_connsys_patches(stp_fd, soc, fw_dirs, num_dirs);

    /* If kernel requests Always Power On (APO), bring CONNSYS up with retries */
    int apo = ioctl(stp_fd, WMT_IOCTL_GET_APO_FLAG, NULL);
    if (apo > 0) {
        (void)power_on_connsys_with_retry(stp_fd, chip_id);
    }

    return 0;
}

static void refresh_readiness_signaling(bool driver_ready, struct connsys_readiness *last_state) {
    struct connsys_readiness cur;
    connsys_probe_subsystems("/dev", &cur);

    if (!last_state ||
        cur.wifi_ready != last_state->wifi_ready ||
        cur.bt_ready   != last_state->bt_ready   ||
        cur.gps_ready  != last_state->gps_ready) {
        printf("remeizu_connsys_init: readiness wmtWifi=%d stpbt=%d stpgps=%d ready=%d\n",
               cur.wifi_ready ? 1 : 0,
               cur.bt_ready   ? 1 : 0,
               cur.gps_ready  ? 1 : 0,
               driver_ready   ? 1 : 0);
        connsys_signal_readiness_props(driver_ready, &cur, android_prop_set, NULL);
        if (last_state) {
            *last_state = cur;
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
    configure_stpwmt(stp_fd, &chip_id, fw_dirs, num_dirs, stp_mode, &soc);

    /* Wait briefly for /dev/wmtWifi, /dev/stpbt, /dev/stpgps nodes to materialize */
    struct connsys_readiness readiness = { false, false, false };
    for (int tick = 0; tick < CONNSYS_SUBSYS_WAIT_TICKS && !g_terminate; tick++) {
        connsys_probe_subsystems("/dev", &readiness);
        if (readiness.wifi_ready && readiness.bt_ready && readiness.gps_ready) {
            break;
        }
        sleep_us(CONNSYS_SUBSYS_WAIT_US);
    }
    connsys_signal_readiness_props(true, &readiness, android_prop_set, NULL);

    if (!daemon_loop) {
        close(stp_fd);
        return 0;
    }

    /* Watchdog + kernel /dev/stpwmt command loop */
    unsigned int backoff_s = 1;
    while (!g_terminate) {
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
            refresh_readiness_signaling(true, &readiness);
            continue;
        }

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "remeizu_connsys_init: /dev/stpwmt hangup/error (0x%x), reopening in %us\n",
                    (unsigned int)pfd.revents, backoff_s);
            close(stp_fd);
            stp_fd = -1;
            sleep(backoff_s);
            if (backoff_s < CONNSYS_MAX_REOPEN_BACKOFF_S) {
                backoff_s *= 2U;
            }
            stp_fd = open_with_retry("/dev/stpwmt", O_RDWR | O_NOCTTY | O_CLOEXEC,
                                     CONNSYS_OPEN_RETRIES, CONNSYS_OPEN_RETRY_US);
            if (stp_fd < 0) {
                continue;
            }
            configure_stpwmt(stp_fd, &chip_id, fw_dirs, num_dirs, stp_mode, &soc);
            refresh_readiness_signaling(true, &readiness);
            backoff_s = 1;
            continue;
        }

        if (pfd.revents & POLLIN) {
            char cmd_buf[128];
            memset(cmd_buf, 0, sizeof(cmd_buf));
            ssize_t n = read(stp_fd, cmd_buf, sizeof(cmd_buf) - 1);
            if (n <= 0) {
                continue;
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
            refresh_readiness_signaling(true, &readiness);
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

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [-m stp_mode] [-p firmware_dir] [-1]\n"
            "  -m <mode>  STP interface mode (1=UART, 2=SDIO, 3=BTIF default)\n"
            "  -p <dir>   Primary firmware directory (default: /vendor/firmware)\n"
            "  -1         One-shot initialization without watchdog daemon loop\n",
            prog);
}

int main(int argc, char **argv) {
    const char *fw_dir = "/vendor/firmware";
    int stp_mode = 0; /* 0 = auto-select from SoC descriptor */
    bool daemon_loop = true;
    int opt;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sig_handler;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);

    while ((opt = getopt(argc, argv, "m:p:d:b:c:n:1h")) != -1) {
        switch (opt) {
            case 'm':
                stp_mode = atoi(optarg);
                break;
            case 'p':
                fw_dir = optarg;
                break;
            case '1':
                daemon_loop = false;
                break;
            case 'h':
                print_usage(argv[0]);
                return 0;
            default:
                break;
        }
    }

    int chip_id = -1;
    if (run_wmt_loader_phase(&chip_id) != 0) {
        fprintf(stderr, "remeizu_connsys_init: WMT loader phase failed, attempting stpwmt fallback\n");
    }

    return run_stp_launcher_phase(chip_id, fw_dir, stp_mode, daemon_loop);
}
