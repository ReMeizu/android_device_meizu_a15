/* SPDX-License-Identifier: Apache-2.0
 * Host + Android API 35 arm64 tests for remeizu_ccci_fsd and remeizu_connsys_init.
 *
 * Build (host ASan+UBSan):
 *   gcc -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
 *     -fno-omit-frame-pointer -no-pie tools/test_daemons_ccci_connsys.c -o "$TMPDIR/test_daemons"
 *
 * Build (NDK API 35 arm64 static for qemu-aarch64-static):
 *   aarch64-linux-android35-clang -static -O2 -Wall -Wextra -Werror \
 *     tools/test_daemons_ccci_connsys.c -o "$TMPDIR/test_daemons_arm64"
 */

#define _GNU_SOURCE 1

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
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

/* ============================================================================
 * Part 1: Include remeizu_ccci_fsd.c directly (real temp sandbox in /var/tmp)
 * ============================================================================ */
#define REMEIZU_FSD_NO_MAIN 1
#define REMEIZU_FSD_TESTING 1
#include "../hardware/remeizu/remeizu_ccci_fsd.c"

/* ============================================================================
 * Part 2: Syscall mocks for remeizu_connsys_init.c (no real /dev access)
 * ============================================================================ */
enum {
    MOCK_FD_DETECT = 9001,
    MOCK_FD_STPWMT = 9002,
};

struct mock_connsys_env {
    int detect_open_err;
    int stp_open_err;
    int stp_open_fail_count;
    int ext_pwr_on_rc;
    int ext_detect_rc;
    int soc_chip_id;
    int query_chip_id;
    int module_init_rc;
    int set_stp_mode_rc;
    int set_launcher_kill_rc;
    int apo_flag;
    int pwr_ctrl_rc;
    int fw_ver;

    bool node_wifi_present;
    bool node_wifi_is_chr;
    bool node_wifi_rw;
    bool node_bt_present;
    bool node_gps_present;

    /* Scripted kernel -> launcher commands on /dev/stpwmt */
    const char *queued_cmds[4];
    int queued_head;
    int queued_tail;
    bool inject_pollhup;
    bool enable_wifi_after_cmd;

    /* Observed side effects */
    int detect_opens;
    int stp_opens;
    int stp_closes;
    int patch_info_count;
    int set_stp_mode_arg;
    char last_resp[64];

    /* Captured properties */
    char prop_wcn_ready[16];
    char prop_vendor_ready[16];
    char prop_remeizu_ready[16];
    char prop_wifi[16];
    char prop_bt[16];
    char prop_gps[16];
    char prop_chipid[32];
};

static struct mock_connsys_env g_mock;

static void mock_connsys_reset(void) {
    memset(&g_mock, 0, sizeof(g_mock));
    g_mock.ext_pwr_on_rc = -1;
    g_mock.soc_chip_id = 0x6750;
    g_mock.query_chip_id = 0x6755;
    g_mock.fw_ver = 0x8a00;
    g_mock.node_wifi_is_chr = true;
    g_mock.node_wifi_rw = true;
}

static int mock_prop_capture(void *ctx, const char *key, const char *val) {
    (void)ctx;
    if (strcmp(key, "service.wcn.driver.ready") == 0) {
        snprintf(g_mock.prop_wcn_ready, sizeof(g_mock.prop_wcn_ready), "%s", val);
    } else if (strcmp(key, "vendor.connsys.driver.ready") == 0) {
        snprintf(g_mock.prop_vendor_ready, sizeof(g_mock.prop_vendor_ready), "%s", val);
    } else if (strcmp(key, "sys.remeizu.connsys.ready") == 0) {
        snprintf(g_mock.prop_remeizu_ready, sizeof(g_mock.prop_remeizu_ready), "%s", val);
    } else if (strcmp(key, "sys.remeizu.connsys.wifi") == 0) {
        snprintf(g_mock.prop_wifi, sizeof(g_mock.prop_wifi), "%s", val);
    } else if (strcmp(key, "sys.remeizu.connsys.bt") == 0) {
        snprintf(g_mock.prop_bt, sizeof(g_mock.prop_bt), "%s", val);
    } else if (strcmp(key, "sys.remeizu.connsys.gps") == 0) {
        snprintf(g_mock.prop_gps, sizeof(g_mock.prop_gps), "%s", val);
    } else if (strcmp(key, "persist.mtk.wcn.combo.chipid") == 0) {
        snprintf(g_mock.prop_chipid, sizeof(g_mock.prop_chipid), "%s", val);
    }
    return 0;
}

static int mock_connsys_open(const char *path, int flags) {
    if (strcmp(path, "/dev/wmtdetect") == 0) {
        g_mock.detect_opens++;
        if (g_mock.detect_open_err != 0) {
            errno = g_mock.detect_open_err;
            return -1;
        }
        return MOCK_FD_DETECT;
    }
    if (strcmp(path, "/dev/stpwmt") == 0) {
        g_mock.stp_opens++;
        if (g_mock.stp_open_fail_count > 0) {
            g_mock.stp_open_fail_count--;
            errno = ENOENT;
            return -1;
        }
        if (g_mock.stp_open_err != 0) {
            errno = g_mock.stp_open_err;
            return -1;
        }
        return MOCK_FD_STPWMT;
    }
    return open(path, flags);
}

static int mock_connsys_close(int fd) {
    if (fd == MOCK_FD_DETECT) {
        return 0;
    }
    if (fd == MOCK_FD_STPWMT) {
        g_mock.stp_closes++;
        return 0;
    }
    return close(fd);
}

static ssize_t mock_connsys_read(int fd, void *buf, size_t len) {
    if (fd == MOCK_FD_STPWMT) {
        if (g_mock.queued_head < g_mock.queued_tail) {
            const char *cmd = g_mock.queued_cmds[g_mock.queued_head++];
            size_t n = strlen(cmd);
            if (n > len) {
                n = len;
            }
            memcpy(buf, cmd, n);
            return (ssize_t)n;
        }
        errno = EAGAIN;
        return -1;
    }
    return read(fd, buf, len);
}

static ssize_t mock_connsys_write(int fd, const void *buf, size_t len) {
    if (fd == MOCK_FD_STPWMT) {
        size_t n = (len < sizeof(g_mock.last_resp) - 1) ? len : (sizeof(g_mock.last_resp) - 1);
        memcpy(g_mock.last_resp, buf, n);
        g_mock.last_resp[n] = '\0';
        if (g_mock.enable_wifi_after_cmd && g_mock.queued_head >= g_mock.queued_tail) {
            g_mock.node_wifi_present = true;
        }
        return (ssize_t)len;
    }
    return write(fd, buf, len);
}

static int mock_connsys_poll(struct pollfd *fds, nfds_t nfds, int timeout) {
    (void)timeout;
    assert(nfds == 1);
    assert(fds[0].fd == MOCK_FD_STPWMT);
    fds[0].revents = 0;
    if (g_mock.inject_pollhup) {
        g_mock.inject_pollhup = false;
        fds[0].revents = POLLHUP;
        return 1;
    }
    if (g_mock.queued_head < g_mock.queued_tail) {
        fds[0].revents = POLLIN;
        return 1;
    }
    return 0;
}

static int mock_connsys_stat(const char *path, struct stat *st) {
    if (strcmp(path, "/dev/wmtWifi") == 0) {
        if (!g_mock.node_wifi_present) {
            errno = ENOENT;
            return -1;
        }
        memset(st, 0, sizeof(*st));
        st->st_mode = g_mock.node_wifi_is_chr ? (S_IFCHR | 0660) : (S_IFREG | 0660);
        return 0;
    }
    if (strcmp(path, "/dev/stpbt") == 0) {
        if (!g_mock.node_bt_present) {
            errno = ENOENT;
            return -1;
        }
        memset(st, 0, sizeof(*st));
        st->st_mode = S_IFCHR | 0660;
        return 0;
    }
    if (strcmp(path, "/dev/stpgps") == 0) {
        if (!g_mock.node_gps_present) {
            errno = ENOENT;
            return -1;
        }
        memset(st, 0, sizeof(*st));
        st->st_mode = S_IFCHR | 0660;
        return 0;
    }
    return stat(path, st);
}

static int mock_connsys_access(const char *path, int mode) {
    if (strcmp(path, "/dev/wmtWifi") == 0) {
        if (!g_mock.node_wifi_present) {
            errno = ENOENT;
            return -1;
        }
        if ((mode & (R_OK | W_OK)) && !g_mock.node_wifi_rw) {
            errno = EACCES;
            return -1;
        }
        return 0;
    }
    if (strcmp(path, "/dev/stpbt") == 0) {
        if (!g_mock.node_bt_present) {
            errno = ENOENT;
            return -1;
        }
        return 0;
    }
    if (strcmp(path, "/dev/stpgps") == 0) {
        if (!g_mock.node_gps_present) {
            errno = ENOENT;
            return -1;
        }
        return 0;
    }
    return access(path, mode);
}

static unsigned int mock_connsys_sleep(unsigned int s) {
    (void)s;
    return 0;
}

#include "../hardware/remeizu/remeizu_connsys_proto.h"

static int mock_connsys_ioctl(int fd, unsigned long req, uintptr_t arg) {
    if (fd == MOCK_FD_DETECT) {
        switch (req) {
            case COMBO_IOCTL_EXT_CHIP_PWR_ON:
                if (g_mock.ext_pwr_on_rc < 0) {
                    errno = ENODEV;
                }
                return g_mock.ext_pwr_on_rc;
            case COMBO_IOCTL_EXT_CHIP_DETECT:
                return g_mock.ext_detect_rc;
            case COMBO_IOCTL_EXT_CHIP_PWR_OFF:
                return 0;
            case COMBO_IOCTL_GET_SOC_CHIP_ID:
                return g_mock.soc_chip_id;
            case COMBO_IOCTL_SET_CHIP_ID:
                return 0;
            case COMBO_IOCTL_DO_MODULE_INIT:
                if (g_mock.module_init_rc < 0) {
                    errno = EIO;
                }
                return g_mock.module_init_rc;
            default:
                errno = ENOTTY;
                return -1;
        }
    }
    if (fd == MOCK_FD_STPWMT) {
        switch (req) {
            case WMT_IOCTL_WMT_QUERY_CHIPID:
                return g_mock.query_chip_id;
            case WMT_IOCTL_WMT_TELL_CHIPID:
                return 0;
            case WMT_IOCTL_WMT_CFG_NAME:
                return 0;
            case WMT_IOCTL_SET_STP_MODE:
                g_mock.set_stp_mode_arg = (int)arg;
                if (g_mock.set_stp_mode_rc < 0) {
                    errno = EINVAL;
                }
                return g_mock.set_stp_mode_rc;
            case WMT_IOCTL_SET_LAUNCHER_KILL:
                if (g_mock.set_launcher_kill_rc < 0) {
                    errno = EPERM;
                }
                return g_mock.set_launcher_kill_rc;
            case WMT_IOCTL_GET_CHIP_INFO:
                return g_mock.fw_ver;
            case WMT_IOCTL_SET_PATCH_NUM:
                return 0;
            case WMT_IOCTL_SET_PATCH_INFO:
                g_mock.patch_info_count++;
                return 0;
            case WMT_IOCTL_GET_APO_FLAG:
                return g_mock.apo_flag;
            case WMT_IOCTL_LPBK_POWER_CTRL:
                if (arg == 1 && g_mock.pwr_ctrl_rc < 0) {
                    errno = EIO;
                    return -1;
                }
                return 0;
            default:
                errno = ENOTTY;
                return -1;
        }
    }
    errno = EBADF;
    return -1;
}

/* Re-include connsys header functions with mocked stat/access? No: proto.h is
 * already included above; re-define its syscalls via thin wrappers for init.c,
 * and override connsys_probe_subsystems for mock /dev checks. */
#define CONNSYS_OPEN_RETRIES         2
#define CONNSYS_OPEN_RETRY_US        0U
#define CONNSYS_PWR_ON_RETRIES       2
#define CONNSYS_PWR_ON_RETRY_US      0U
#define CONNSYS_SUBSYS_WAIT_TICKS    3
#define CONNSYS_SUBSYS_WAIT_US       1000U
#define CONNSYS_WATCHDOG_POLL_MS     10
#define REMEIZU_CONNSYS_NO_MAIN      1

static void mock_probe_subsystems(const char *dev_root, struct connsys_readiness *out) {
    struct stat st;
    out->wifi_ready = false;
    out->bt_ready = false;
    out->gps_ready = false;
    (void)dev_root;
    if (mock_connsys_stat("/dev/wmtWifi", &st) == 0 && S_ISCHR(st.st_mode) &&
        mock_connsys_access("/dev/wmtWifi", R_OK | W_OK) == 0) {
        out->wifi_ready = true;
    }
    if (mock_connsys_stat("/dev/stpbt", &st) == 0 && S_ISCHR(st.st_mode) &&
        mock_connsys_access("/dev/stpbt", R_OK | W_OK) == 0) {
        out->bt_ready = true;
    }
    if (mock_connsys_stat("/dev/stpgps", &st) == 0 && S_ISCHR(st.st_mode) &&
        mock_connsys_access("/dev/stpgps", R_OK | W_OK) == 0) {
        out->gps_ready = true;
    }
}

#define open(path, flags)            mock_connsys_open(path, flags)
#define close(fd)                    mock_connsys_close(fd)
#define read(fd, buf, len)           mock_connsys_read(fd, buf, len)
#define write(fd, buf, len)          mock_connsys_write(fd, buf, len)
#define poll(fds, nfds, timeout)     mock_connsys_poll(fds, nfds, timeout)
#define ioctl(fd, req, arg)          mock_connsys_ioctl(fd, req, (uintptr_t)(arg))
#define sleep(s)                     mock_connsys_sleep(s)
#define connsys_probe_subsystems     mock_probe_subsystems
#include "../hardware/remeizu/remeizu_connsys_init.c"
#undef connsys_probe_subsystems
#undef sleep
#undef ioctl
#undef poll
#undef write
#undef read
#undef close
#undef open

/* ============================================================================
 * Helpers for CCCI FS tests
 * ============================================================================ */
static void make_pkt_hdr(struct fs_stream_pkt_hdr *h, uint32_t op, uint32_t arg_num) {
    memset(h, 0, sizeof(*h));
    h->hdr.channel = CCCI_FS_RX_CH;
    h->hdr.seq_num = 7;
    h->buffer_slot = 2;
    h->op_id = op;
    h->arg_num = arg_num;
}

static int32_t resp_get_i32(const uint8_t *resp, size_t resp_len, uint32_t idx) {
    struct fs_stream_pkt_hdr h;
    assert(resp_len >= FS_PACKET_PREFIX_LEN);
    memcpy(&h, resp, sizeof(h));
    assert(h.hdr.channel == CCCI_FS_TX_CH);
    assert(idx < h.arg_num);
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    assert(fs_parse_args(resp + FS_PACKET_PREFIX_LEN, resp_len - FS_PACKET_PREFIX_LEN,
                         h.arg_num, ptr, alen) == 0);
    assert(alen[idx] >= 4);
    int32_t v = 0;
    memcpy(&v, ptr[idx], 4);
    return v;
}

static size_t build_str_payload(uint8_t *buf, size_t cap, const char *s) {
    return fs_append_arg(buf, 0, cap, s, (uint32_t)strlen(s) + 1);
}

static void write_file_bytes(const char *path, const void *data, size_t len) {
    int fd = open(path, O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0600);
    assert(fd >= 0);
    if (len > 0) {
        assert(write(fd, data, len) == (ssize_t)len);
    }
    close(fd);
}

/* ============================================================================
 * Test Suite A: CONNSYS Init & Protocol
 * ============================================================================ */
static void test_connsys_cli_and_proto(const char *tmp_dir) {
    struct connsys_cli_opts opts;

    /* Valid invocations */
    char *av1[] = { "remeizu_connsys_init", "-1" };
    assert(parse_connsys_args(2, av1, &opts) == 0);
    assert(opts.daemon_loop == false && opts.stp_mode == 0 && !opts.show_help);

    char *av2[] = { "remeizu_connsys_init", "-m", "3", "-p", "/custom/fw", "-1" };
    assert(parse_connsys_args(6, av2, &opts) == 0);
    assert(opts.stp_mode == 3 && strcmp(opts.fw_dir, "/custom/fw") == 0 && !opts.daemon_loop);

    char *av_help[] = { "remeizu_connsys_init", "-h" };
    assert(parse_connsys_args(2, av_help, &opts) == 0 && opts.show_help);

    /* Invalid invocations must fail */
    char *bad1[] = { "remeizu_connsys_init", "-m", "0" };
    assert(parse_connsys_args(3, bad1, &opts) != 0);
    char *bad2[] = { "remeizu_connsys_init", "-m", "99" };
    assert(parse_connsys_args(3, bad2, &opts) != 0);
    char *bad3[] = { "remeizu_connsys_init", "-m", "abc" };
    assert(parse_connsys_args(3, bad3, &opts) != 0);
    char *bad4[] = { "remeizu_connsys_init", "-p", "" };
    assert(parse_connsys_args(3, bad4, &opts) != 0);
    char *bad5[] = { "remeizu_connsys_init", "-z" };
    assert(parse_connsys_args(2, bad5, &opts) != 0);
    char *bad6[] = { "remeizu_connsys_init", "unexpected" };
    assert(parse_connsys_args(2, bad6, &opts) != 0);

    /* SoC table + STP encoding */
    assert(connsys_normalize_chip_id(0x6750) == 0x6755);
    assert(connsys_normalize_chip_id(0x0279) == 0x6797);
    assert(connsys_normalize_chip_id(0x0321) == 0x6735);
    assert(connsys_encode_stp_mode_arg(STP_MODE_BTIF_FULL, true) == 0x23);
    assert(connsys_encode_stp_mode_arg(STP_MODE_UART_FULL, false) == 0x01);

    /* Patch header parser: valid nibble + valid extended + malformed rejections */
    uint8_t hdr[32];
    memset(hdr, 0, sizeof(hdr));
    memcpy(hdr, "20161128120000  ", 16);
    memcpy(hdr + 16, "MT67", 4);
    hdr[20] = 0x8a; hdr[21] = 0x00; /* hw_ver */
    hdr[22] = 0x8a; hdr[23] = 0x00; /* sw_ver */
    hdr[24] = 0x21; /* total=2, seq=1 */
    hdr[25] = 0x10; hdr[26] = 0x20; hdr[27] = 0x30;

    struct connsys_parsed_patch parsed;
    assert(connsys_parse_patch_header(hdr, sizeof(hdr), &parsed) == 0);
    assert(parsed.total_num == 2 && parsed.seq_num == 1 && parsed.sw_ver == 0x8a00);
    assert(parsed.address[0] == 0 && parsed.address[1] == 0x10 && parsed.address[3] == 0x30);

    /* Non-printable byte at build_date[15] must now be rejected */
    hdr[15] = 0x01;
    assert(connsys_parse_patch_header(hdr, sizeof(hdr), &parsed) == -EINVAL);
    hdr[15] = ' ';

    /* Truncated header rejected */
    assert(connsys_parse_patch_header(hdr, 20, &parsed) == -EINVAL);

    /* Extended 16-bit total/seq format */
    hdr[24] = 0x00;
    hdr[28] = 0x00; hdr[29] = 0x02; /* total=2 */
    hdr[30] = 0x00; hdr[31] = 0x02; /* seq=2 */
    assert(connsys_parse_patch_header(hdr, sizeof(hdr), &parsed) == 0);
    assert(parsed.total_num == 2 && parsed.seq_num == 2);

    /* seq > total rejected */
    hdr[31] = 0x03;
    assert(connsys_parse_patch_header(hdr, sizeof(hdr), &parsed) == -EINVAL);

    /* Patch file discovery + deterministic seq sorting + WMT cfg selection */
    char fw_dir[256];
    snprintf(fw_dir, sizeof(fw_dir), "%s/fw", tmp_dir);
    assert(mkdir(fw_dir, 0700) == 0);

    char p1[320], p2[320], cfg[320];
    snprintf(p2, sizeof(p2), "%s/ROMv2_lm_patch_1_1_hdr.bin", fw_dir);
    snprintf(p1, sizeof(p1), "%s/ROMv2_lm_patch_1_0_hdr.bin", fw_dir);
    snprintf(cfg, sizeof(cfg), "%s/WMT_SOC_mt6755.cfg", fw_dir);

    hdr[24] = 0x22; /* seq=2 */
    write_file_bytes(p2, hdr, sizeof(hdr));
    hdr[24] = 0x21; /* seq=1 */
    write_file_bytes(p1, hdr, sizeof(hdr));
    write_file_bytes(cfg, "coex_wmt_ant_mode=0\n", 20);

    const char *dirs[1] = { fw_dir };
    struct connsys_parsed_patch list[4];
    char chosen[128] = { 0 };
    const struct connsys_soc_desc *soc = connsys_lookup_soc(0x6755);
    assert(soc != NULL);
    int found = connsys_discover_patches(soc, dirs, 1, 0x8a00, list, 4, chosen, sizeof(chosen));
    assert(found == 2);
    assert(list[0].seq_num == 1 && list[1].seq_num == 2);
    assert(strcmp(chosen, fw_dir) == 0);

    char cfg_name[64], cfg_full[256];
    assert(connsys_select_wmt_cfg(soc, dirs, 1, cfg_name, sizeof(cfg_name), cfg_full, sizeof(cfg_full)));
    assert(strcmp(cfg_name, "WMT_SOC_mt6755.cfg") == 0);

    /* Real connsys_probe_subsystems must reject regular files (requires S_ISCHR) */
    char fake_dev[256], fake_wifi[320];
    snprintf(fake_dev, sizeof(fake_dev), "%s/fakedev", tmp_dir);
    assert(mkdir(fake_dev, 0700) == 0);
    snprintf(fake_wifi, sizeof(fake_wifi), "%s/wmtWifi", fake_dev);
    write_file_bytes(fake_wifi, "not-a-chrdev", 12);
    struct connsys_readiness r_real;
    connsys_probe_subsystems(fake_dev, &r_real);
    assert(!r_real.wifi_ready && !r_real.bt_ready && !r_real.gps_ready);
}

static void test_connsys_oneshot_and_daemon(const char *tmp_dir) {
    char fw_dir[256];
    snprintf(fw_dir, sizeof(fw_dir), "%s/fw", tmp_dir);
    g_prop_set_fn = mock_prop_capture;
    g_prop_set_ctx = NULL;
    g_terminate = 0;

    /* 1. /dev/wmtdetect missing -> fails cleanly and preserves errno */
    mock_connsys_reset();
    g_mock.detect_open_err = ENOENT;
    int chip = -1;
    assert(run_wmt_loader_phase(&chip) == -1);
    assert(g_mock.detect_opens == CONNSYS_OPEN_RETRIES);

    /* 2. /dev/wmtdetect present, DO_MODULE_INIT succeeds -> chip_id populated */
    mock_connsys_reset();
    assert(run_wmt_loader_phase(&chip) == 0);
    assert(chip == 0x6750);
    assert(strcmp(g_mock.prop_chipid, "0x6750") == 0);

    /* 3. /dev/stpwmt missing in -1 mode -> must fail & set ready=0/no */
    mock_connsys_reset();
    g_mock.stp_open_err = ENODEV;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);
    assert(strcmp(g_mock.prop_wcn_ready, "no") == 0);

    /* 4. -1 mode: ioctls succeed, but NO subsystem char devices appear -> MUST NOT LIE! */
    mock_connsys_reset();
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);
    assert(strcmp(g_mock.prop_wcn_ready, "no") == 0);
    assert(strcmp(g_mock.prop_wifi, "0") == 0);
    assert(g_mock.stp_opens == g_mock.stp_closes);

    /* 5. -1 mode: /dev/wmtWifi exists as regular file (not char dev) -> MUST NOT report ready */
    mock_connsys_reset();
    g_mock.node_wifi_present = true;
    g_mock.node_wifi_is_chr = false;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);

    /* 6. -1 mode: WMT_IOCTL_SET_STP_MODE fails even if /dev/wmtWifi exists -> MUST FAIL */
    mock_connsys_reset();
    g_mock.node_wifi_present = true;
    g_mock.set_stp_mode_rc = -1;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);
    assert(g_mock.stp_opens == g_mock.stp_closes);

    /* 7. -1 mode: APO power-on fails -> MUST FAIL & ready=0 */
    mock_connsys_reset();
    g_mock.node_wifi_present = true;
    g_mock.apo_flag = 1;
    g_mock.pwr_ctrl_rc = -1;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);

    /* 8. -1 mode: kernel sends srh_patch + pwr_on during bring-up, then wmtWifi appears -> PASS */
    mock_connsys_reset();
    g_mock.queued_cmds[0] = "srh_patch";
    g_mock.queued_cmds[1] = "pwr_on";
    g_mock.queued_tail = 2;
    g_mock.enable_wifi_after_cmd = true;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == 0);
    assert(strcmp(g_mock.last_resp, "resp_0") == 0);
    assert(g_mock.patch_info_count >= 2);
    assert(g_mock.set_stp_mode_arg == 0x23);
    assert(strcmp(g_mock.prop_remeizu_ready, "1") == 0);
    assert(strcmp(g_mock.prop_wcn_ready, "yes") == 0);
    assert(strcmp(g_mock.prop_wifi, "1") == 0);
    assert(strcmp(g_mock.prop_bt, "0") == 0);
    assert(g_mock.stp_opens == g_mock.stp_closes);

    /* 9. -1 mode: POLLHUP during bring-up -> MUST FAIL & ready=0 */
    mock_connsys_reset();
    g_mock.inject_pollhup = true;
    assert(run_stp_launcher_phase(0x6755, fw_dir, 0, false) == -1);
    assert(strcmp(g_mock.prop_remeizu_ready, "0") == 0);
}

/* ============================================================================
 * Test Suite B: CCCI FSD CLI, Protocol Bounds, Symlink Escape, & RPC Ops
 * ============================================================================ */
static void test_ccci_fsd_cli_and_protocol(void) {
    int md_id = -1, verbose = -1, help = -1;

    /* Valid CLI invocations including init.remeizu.rc's "-m 0" */
    char *av1[] = { "remeizu_ccci_fsd", "-m", "0" };
    assert(fs_parse_cli_args(3, av1, &md_id, &verbose, &help) == 0);
    assert(md_id == 0 && verbose == 0 && help == 0);

    char *av2[] = { "remeizu_ccci_fsd", "-m", "0", "-v" };
    assert(fs_parse_cli_args(4, av2, &md_id, &verbose, &help) == 0);
    assert(md_id == 0 && verbose == 1 && help == 0);

    char *av3[] = { "remeizu_ccci_fsd", "-v", "-m2" };
    assert(fs_parse_cli_args(3, av3, &md_id, &verbose, &help) == 0);
    assert(md_id == 2 && verbose == 1);

    char *av4[] = { "remeizu_ccci_fsd", "-m", "4" };
    assert(fs_parse_cli_args(3, av4, &md_id, &verbose, &help) == 0);
    assert(md_id == 4);

    char *av5[] = { "remeizu_ccci_fsd", "-h" };
    assert(fs_parse_cli_args(2, av5, &md_id, &verbose, &help) == 0 && help == 1);

    /* Invalid CLI invocations must be rejected */
    char *b1[] = { "remeizu_ccci_fsd", "-m" };
    assert(fs_parse_cli_args(2, b1, &md_id, &verbose, &help) != 0);
    char *b2[] = { "remeizu_ccci_fsd", "-m", "3" };
    assert(fs_parse_cli_args(3, b2, &md_id, &verbose, &help) != 0);
    char *b3[] = { "remeizu_ccci_fsd", "-m", "-1" };
    assert(fs_parse_cli_args(3, b3, &md_id, &verbose, &help) != 0);
    char *b4[] = { "remeizu_ccci_fsd", "-m", "foo" };
    assert(fs_parse_cli_args(3, b4, &md_id, &verbose, &help) != 0);
    char *b5[] = { "remeizu_ccci_fsd", "-z" };
    assert(fs_parse_cli_args(2, b5, &md_id, &verbose, &help) != 0);
    char *b6[] = { "remeizu_ccci_fsd", "-m", "0", "1" };
    assert(fs_parse_cli_args(4, b6, &md_id, &verbose, &help) != 0);

    /* Protocol integer overflow & bounds checks */
    uint8_t buf[64] = { 0 };
    assert(fs_append_arg(buf, 0, sizeof(buf), "abc", 0xFFFFFFFEU) == 0);
    assert(fs_append_arg(buf, 0, sizeof(buf), "abc", FS_MAX_ARG_LEN + 1U) == 0);
    assert(fs_append_arg(buf, 0, sizeof(buf), NULL, 4) == 0);

    const uint8_t *ptrs[FS_MAX_ARG_NUM];
    uint32_t lens[FS_MAX_ARG_NUM];
    assert(fs_parse_args(NULL, 0, 1, ptrs, lens) == -1);
    assert(fs_parse_args(buf, sizeof(buf), FS_MAX_ARG_NUM + 1, ptrs, lens) == -1);
    uint32_t bogus_len = FS_MAX_ARG_LEN + 4;
    memcpy(buf, &bogus_len, 4);
    assert(fs_parse_args(buf, sizeof(buf), 1, ptrs, lens) == -1);
}

static void test_ccci_fsd_sandbox_and_ops(const char *tmp_dir) {
    char root_dir[256], outside_dir[256], outside_file[320];
    snprintf(root_dir, sizeof(root_dir), "%s/nvram", tmp_dir);
    snprintf(outside_dir, sizeof(outside_dir), "%s/outside", tmp_dir);
    snprintf(outside_file, sizeof(outside_file), "%s/secret.txt", outside_dir);
    assert(mkdir(root_dir, 0700) == 0);
    assert(mkdir(outside_dir, 0700) == 0);
    write_file_bytes(outside_file, "TOPSECRET", 9);

    /* Plant both a final-component symlink and an intermediate-dir symlink */
    char sym_file[320], sym_dir[320];
    snprintf(sym_file, sizeof(sym_file), "%s/symfile", root_dir);
    snprintf(sym_dir, sizeof(sym_dir), "%s/symdir", root_dir);
    assert(symlink(outside_file, sym_file) == 0);
    assert(symlink(outside_dir, sym_dir) == 0);

    struct fs_sandbox sb;
    fs_sandbox_single_root(&sb, root_dir);

    /* Path traversal & decoding tests */
    char out_path[512];
    const char *p_ok = "Z:\\NVD_DATA..BIN";
    assert(fs_resolve_path(&sb, (const uint8_t *)p_ok, (uint32_t)strlen(p_ok) + 1,
                           out_path, sizeof(out_path)) == 0);
    const char *p_trav = "Z:\\sub\\..\\..\\outside\\secret.txt";
    assert(fs_resolve_path(&sb, (const uint8_t *)p_trav, (uint32_t)strlen(p_trav) + 1,
                           out_path, sizeof(out_path)) == -1);
    const char *p_rel = "relative\\file.bin";
    assert(fs_resolve_path(&sb, (const uint8_t *)p_rel, (uint32_t)strlen(p_rel) + 1,
                           out_path, sizeof(out_path)) == -1);
    const char *p_ctrl = "Z:\\bad\nname";
    assert(fs_resolve_path(&sb, (const uint8_t *)p_ctrl, (uint32_t)strlen(p_ctrl) + 1,
                           out_path, sizeof(out_path)) == -1);
    const uint8_t p_utf16[] = { 0xFF, 0xFE, 'Z', 0, ':', 0, '\\', 0, 'A', 0, 0, 0 };
    assert(fs_resolve_path(&sb, p_utf16, sizeof(p_utf16), out_path, sizeof(out_path)) == 0);
    assert(strstr(out_path, "/A") != NULL);

    /* Root with trailing slash must still resolve Z:\ cleanly */
    char root_slash[260];
    snprintf(root_slash, sizeof(root_slash), "%s/", root_dir);
    struct fs_sandbox sb_slash;
    fs_sandbox_single_root(&sb_slash, root_slash);
    const char *p_root = "Z:\\";
    assert(fs_resolve_path(&sb_slash, (const uint8_t *)p_root, 4, out_path, sizeof(out_path)) == 0);
    assert(strcmp(out_path, root_dir) == 0);

    /* Init state and test RPC operations */
    struct fs_state st;
    assert(fs_state_init(&st, &sb) == 0);

    uint8_t *pay = calloc(1, FS_MAX_BUF_SIZE);
    uint8_t *resp = calloc(1, FS_MAX_PACKET_SIZE);
    assert(pay != NULL && resp != NULL);
    struct fs_stream_pkt_hdr req;
    size_t plen, rlen;

    /* Symlink escapes MUST all be blocked with MD_FS_ACCESS_DENIED */
    const char *escapes[] = { "Z:\\symfile", "Z:\\symdir\\secret.txt" };
    for (size_t i = 0; i < 2; i++) {
        plen = build_str_payload(pay, FS_MAX_BUF_SIZE, escapes[i]);
        uint32_t ro = MD_FS_READ_ONLY;
        plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &ro, sizeof(ro));
        make_pkt_hdr(&req, FS_CCCI_OP_OPEN, 2);
        rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
        assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);

        make_pkt_hdr(&req, FS_CCCI_OP_CMPT_READ, 1);
        plen = build_str_payload(pay, FS_MAX_BUF_SIZE, escapes[i]);
        rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
        assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);
    }

    /* Intermediate symlink dir escape on COUNT, FINDFIRST, XDELETE, DELETE */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\symdir");
    make_pkt_hdr(&req, FS_CCCI_OP_COUNT, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);

    make_pkt_hdr(&req, FS_CCCI_OP_FINDFIRST, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);

    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\symdir\\secret.txt");
    make_pkt_hdr(&req, FS_CCCI_OP_DELETE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);
    assert(access(outside_file, F_OK) == 0); /* outside file untouched! */

    /* Sandbox root Z:\ cannot be deleted or renamed */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\");
    make_pkt_hdr(&req, FS_CCCI_OP_XDELETE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);
    assert(access(root_dir, F_OK) == 0);

    /* Read-only sandbox must block MD_FS_READ_ONLY | MD_FS_CREATE_ALWAYS */
    sb.read_only = 1;
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\ro_bypass.bin");
    uint32_t evil_flags = MD_FS_READ_ONLY | MD_FS_CREATE_ALWAYS;
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &evil_flags, sizeof(evil_flags));
    make_pkt_hdr(&req, FS_CCCI_OP_OPEN, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_ACCESS_DENIED);
    sb.read_only = 0;

    /* Full lifecycle: CREATEDIR -> OPEN -> WRITE -> SEEK -> READ -> TRUNCATE -> CLOSE -> XDELETE */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal");
    make_pkt_hdr(&req, FS_CCCI_OP_CREATEDIR, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal\\NVD_01.BIN");
    uint32_t rw_create = MD_FS_READ_WRITE | MD_FS_CREATE_ALWAYS;
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &rw_create, sizeof(rw_create));
    make_pkt_hdr(&req, FS_CCCI_OP_OPEN, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    int32_t handle = resp_get_i32(resp, rlen, 0);
    assert(handle >= 1);

    /* WRITE 10 bytes */
    const char *data = "0123456789";
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, data, 10);
    make_pkt_hdr(&req, FS_CCCI_OP_WRITE, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);
    assert(resp_get_i32(resp, rlen, 1) == 10);

    /* TRUNCATE: negative size rejected, valid size (6) succeeds */
    int32_t neg_sz = -5;
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &neg_sz, sizeof(neg_sz));
    make_pkt_hdr(&req, FS_CCCI_OP_TRUNCATE, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_PARAM_ERROR);

    int32_t new_sz = 6;
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &new_sz, sizeof(new_sz));
    make_pkt_hdr(&req, FS_CCCI_OP_TRUNCATE, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    /* SEEK back to 0 and READ */
    int32_t zero = 0, whence = MD_FS_SEEK_SET;
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &zero, sizeof(zero));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &whence, sizeof(whence));
    make_pkt_hdr(&req, FS_CCCI_OP_SEEK, 3);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == 0);

    uint32_t want = 16;
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &want, sizeof(want));
    make_pkt_hdr(&req, FS_CCCI_OP_READ, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);
    {
        const uint8_t *ptrs[FS_MAX_ARG_NUM] = { 0 };
        uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
        assert(fs_parse_args(resp + FS_PACKET_PREFIX_LEN, rlen - FS_PACKET_PREFIX_LEN, 2, ptrs, alen) == 0);
        assert(alen[1] == 6 && memcmp(ptrs[1], "012345", 6) == 0);
    }

    /* CLOSE */
    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &handle, sizeof(handle));
    make_pkt_hdr(&req, FS_CCCI_OP_CLOSE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    /* CMPT_READ: negative want rejected; valid seek+read succeeds */
    uint32_t cflags = FS_CMPT_ALL;
    int32_t coff = 2, cwant = -1;
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal\\NVD_01.BIN");
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &cflags, 4);
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &coff, 4);
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &cwant, 4);
    make_pkt_hdr(&req, FS_CCCI_OP_CMPT_READ, 4);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_PARAM_ERROR);

    cwant = 4;
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal\\NVD_01.BIN");
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &cflags, 4);
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &coff, 4);
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, &cwant, 4);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);
    assert(resp_get_i32(resp, rlen, 1) == 4);

    /* FINDFIRST with glob "*.BIN" -> FINDNEXT -> FINDCLOSE */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal");
    plen = fs_append_arg(pay, plen, FS_MAX_BUF_SIZE, "*.BIN", 6);
    make_pkt_hdr(&req, FS_CCCI_OP_FINDFIRST, 2);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    int32_t fh = resp_get_i32(resp, rlen, 0);
    assert(fh >= 1);

    plen = fs_append_arg(pay, 0, FS_MAX_BUF_SIZE, &fh, 4);
    make_pkt_hdr(&req, FS_CCCI_OP_FINDNEXT, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_MORE_FILES);

    make_pkt_hdr(&req, FS_CCCI_OP_FINDCLOSE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    /* XDELETE on a regular file MUST return MD_FS_NO_ERROR (double-unlink regression!) */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal\\NVD_01.BIN");
    make_pkt_hdr(&req, FS_CCCI_OP_XDELETE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    /* XDELETE on directory tree */
    plen = build_str_payload(pay, FS_MAX_BUF_SIZE, "Z:\\cal");
    make_pkt_hdr(&req, FS_CCCI_OP_XDELETE, 1);
    rlen = fs_handle_request(&st, &req, pay, plen, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NO_ERROR);

    /* Unsupported op returns MD_FS_NOT_SUPPORTED */
    make_pkt_hdr(&req, 0x9999, 0);
    rlen = fs_handle_request(&st, &req, pay, 0, resp, FS_MAX_PACKET_SIZE);
    assert(resp_get_i32(resp, rlen, 0) == MD_FS_NOT_SUPPORTED);

    fs_state_fini(&st);
    free(pay);
    free(resp);
}

int main(void) {
    char tmp_tmpl[] = "/var/tmp/remeizu_daemons_test.XXXXXX";
    char *tmp_dir = mkdtemp(tmp_tmpl);
    assert(tmp_dir != NULL);

    test_connsys_cli_and_proto(tmp_dir);
    test_connsys_oneshot_and_daemon(tmp_dir);
    test_ccci_fsd_cli_and_protocol();
    test_ccci_fsd_sandbox_and_ops(tmp_dir);

    /* Cleanup temp directory tree via our symlink-safe remover */
    int dfd = open("/var/tmp", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dfd >= 0) {
        const char *base = strrchr(tmp_dir, '/');
        if (base != NULL) {
            (void)fs_remove_tree_fd(dfd, base + 1, 0);
        }
        close(dfd);
    }

    puts("PASS remeizu_connsys_init & remeizu_ccci_fsd tests");
    return 0;
}
