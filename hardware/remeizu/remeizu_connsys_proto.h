/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_connsys_proto.h - Shared MediaTek CONNSYS / WMT Protocol, Multi-SoC Table,
 *                           ROM Patch Header Parser, Firmware Scanner, and Readiness Logic
 *
 * Cross-checked against:
 *   - /vendor/bin/wmt_loader    (ELF64-aarch64, .rodata chipid table @ 0x1a00)
 *   - /vendor/bin/6620_launcher (ELF64-aarch64, srh_patch @ 0x3750..0x3ee0)
 *   - Linux 6.18 CONNSYS / WMT UAPI (/dev/wmtdetect, /dev/stpwmt, /dev/wmtWifi,
 *     /dev/stpbt, /dev/stpgps)
 */

#ifndef REMEIZU_CONNSYS_PROTO_H
#define REMEIZU_CONNSYS_PROTO_H

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

/* ============================================================================
 * 1. /dev/wmtdetect ioctl definitions (Magic 'w' = 0x77)
 * ============================================================================ */
#define WMT_DETECT_IOC_MAGIC            'w'
#define COMBO_IOCTL_GET_CHIP_ID         _IOR(WMT_DETECT_IOC_MAGIC, 0, int)
#define COMBO_IOCTL_SET_CHIP_ID         _IOW(WMT_DETECT_IOC_MAGIC, 1, int)
#define COMBO_IOCTL_EXT_CHIP_DETECT     _IOR(WMT_DETECT_IOC_MAGIC, 2, int)
#define COMBO_IOCTL_GET_SOC_CHIP_ID     _IOR(WMT_DETECT_IOC_MAGIC, 3, int)
#define COMBO_IOCTL_DO_MODULE_INIT      _IOR(WMT_DETECT_IOC_MAGIC, 4, int)
#define COMBO_IOCTL_MODULE_CLEANUP      _IOR(WMT_DETECT_IOC_MAGIC, 5, int)
#define COMBO_IOCTL_EXT_CHIP_PWR_ON     _IOR(WMT_DETECT_IOC_MAGIC, 6, int)
#define COMBO_IOCTL_EXT_CHIP_PWR_OFF    _IOR(WMT_DETECT_IOC_MAGIC, 7, int)
#define COMBO_IOCTL_DO_SDIO_AUDS        _IOR(WMT_DETECT_IOC_MAGIC, 8, int)

/* ============================================================================
 * 2. /dev/stpwmt ioctl definitions (Magic 0xa0)
 * ============================================================================ */
#define WMT_IOC_MAGIC                   0xa0
#define WMT_IOCTL_SET_PATCH_NAME        _IOW(WMT_IOC_MAGIC, 4, char *)
#define WMT_IOCTL_SET_STP_MODE          _IOW(WMT_IOC_MAGIC, 5, int)
#define WMT_IOCTL_FUNC_ONOFF_CTRL       _IOW(WMT_IOC_MAGIC, 6, int)
#define WMT_IOCTL_LPBK_POWER_CTRL       _IOW(WMT_IOC_MAGIC, 7, int)
#define WMT_IOCTL_LPBK_TEST             _IOWR(WMT_IOC_MAGIC, 8, char *)
#define WMT_IOCTL_GET_CHIP_INFO         _IOR(WMT_IOC_MAGIC, 12, int)
#define WMT_IOCTL_SET_LAUNCHER_KILL     _IOW(WMT_IOC_MAGIC, 13, int)
#define WMT_IOCTL_SET_PATCH_NUM         _IOW(WMT_IOC_MAGIC, 14, int)
#define WMT_IOCTL_SET_PATCH_INFO        _IOW(WMT_IOC_MAGIC, 15, char *)
#define WMT_IOCTL_PORT_NAME             _IOWR(WMT_IOC_MAGIC, 20, char *)
#define WMT_IOCTL_WMT_CFG_NAME          _IOWR(WMT_IOC_MAGIC, 21, char *)
#define WMT_IOCTL_WMT_QUERY_CHIPID      _IOR(WMT_IOC_MAGIC, 22, int)
#define WMT_IOCTL_WMT_TELL_CHIPID       _IOW(WMT_IOC_MAGIC, 23, int)
#define WMT_IOCTL_WMT_COREDUMP_CTRL     _IOW(WMT_IOC_MAGIC, 24, int)
#define WMT_IOCTL_SEND_BGW_DS_CMD       _IOW(WMT_IOC_MAGIC, 25, char *)
#define WMT_IOCTL_ADIE_LPBK_TEST        _IOWR(WMT_IOC_MAGIC, 26, char *)
#define WMT_IOCTL_GET_APO_FLAG          _IOR(WMT_IOC_MAGIC, 28, int)

/* WMT_IOCTL_GET_CHIP_INFO indices */
#define WMTCHIN_CHIPID                  0
#define WMTCHIN_HWVER                   1
#define WMTCHIN_FWVER                   2

/* STP mode encoding (verified in 6620_launcher @ 0x1e00: (mode & 0x0f) | 0x20):
 *   Low nibble:  1 = UART, 2 = SDIO, 3 = BTIF (internal SoC CONNSYS)
 *   High nibble: 0x10 = FULL, 0x20 = MAND (default for SoC BTIF in 6620_launcher)
 */
#define STP_MODE_UART_FULL              0x01
#define STP_MODE_SDIO                   0x02
#define STP_MODE_BTIF_FULL              0x03
#define STP_PROTO_MAND_FLAG             0x20

/* System properties signaled for Android / ReMeizu init */
#define CONNSYS_PROP_CHIPID             "persist.mtk.wcn.combo.chipid"
#define CONNSYS_PROP_VENDOR_CHIPID      "persist.vendor.connsys.chipid"
#define CONNSYS_PROP_WCN_READY          "service.wcn.driver.ready"
#define CONNSYS_PROP_VENDOR_READY       "vendor.connsys.driver.ready"
#define CONNSYS_PROP_REMEIZU_READY      "sys.remeizu.connsys.ready"
#define CONNSYS_PROP_WIFI_READY         "sys.remeizu.connsys.wifi"
#define CONNSYS_PROP_BT_READY           "sys.remeizu.connsys.bt"
#define CONNSYS_PROP_GPS_READY          "sys.remeizu.connsys.gps"

#define CONNSYS_MAX_PATCH_SEGMENTS      16
#define CONNSYS_PATCH_HDR_MIN_BYTES     28
#define CONNSYS_PATCH_HDR_BYTES         32

/* ============================================================================
 * 3. Binary Wire Structures (strictly matching kernel wmt_dev.c & 6620_launcher)
 * ============================================================================ */

/* Passed to WMT_IOCTL_SET_PATCH_INFO: exact size 264 bytes (0x108) */
struct wmt_patch_info {
    int32_t download_seq;
    uint8_t address[4];
    char    patch_name[256];
};

/* MediaTek CONNSYS ROMv2_lm_patch / ROMv3_patch 32-byte header */
struct wmt_patch_hdr {
    char     build_date[16];    /* +0x00: ASCII YYYYMMDDHHMMSS */
    char     platform[4];       /* +0x10: e.g. "MT67" / "6735" / "6797" */
    uint16_t hw_ver_be;         /* +0x14: big-endian HW version */
    uint16_t sw_ver_be;         /* +0x16: big-endian SW/ROM version (matched vs WMTCHIN_FWVER) */
    uint8_t  patch_info[4];     /* +0x18: b0=(total<<4)|seq, b1..b3=patch addr */
    uint16_t ext_total_num_be;  /* +0x1c: alternate big-endian total_num */
    uint16_t ext_seq_num_be;    /* +0x1e: alternate big-endian seq_num */
} __attribute__((packed));

_Static_assert(sizeof(struct wmt_patch_info) == 264, "wmt_patch_info must be 264 bytes");
_Static_assert(sizeof(struct wmt_patch_hdr) == CONNSYS_PATCH_HDR_BYTES,
               "wmt_patch_hdr must be 32 bytes");

struct connsys_parsed_patch {
    char     build_date[17];
    char     platform[5];
    uint16_t hw_ver;
    uint16_t sw_ver;
    uint16_t total_num;
    uint16_t seq_num;
    uint8_t  address[4];
    char     filename[256];
    char     full_path[512];
};

/* ============================================================================
 * 4. Multi-SoC Descriptor Table
 *    Covers MT6735/MT6737/MT6753, MT6750/MT6755, MT6797, plus legacy/combo IDs
 * ============================================================================ */
struct connsys_soc_desc {
    int         raw_chip_id;
    int         canonical_chip_id;
    const char *family;
    const char *primary_patch_prefix;
    const char *fallback_patch_prefix;
    const char *soc_cfg_name;
    const char *default_cfg_name;
    int         default_stp_mode;
    bool        is_internal_soc;
};

static const struct connsys_soc_desc k_connsys_soc_table[] = {
    /* MT6735 / MT6737 / MT6737M / MT6753 (Denali: M5c, M2/M2 Note, M5s) */
    { 0x6735, 0x6735, "mt6735", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6735.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x6737, 0x6735, "mt6735", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6735.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x0321, 0x6735, "mt6735", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6735.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x0335, 0x6735, "mt6735", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6735.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x0337, 0x6735, "mt6735", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6735.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },

    /* MT6755 / MT6750 (Jade: M3 Note m681/l681, U10, M3s, M6, M6T) */
    { 0x6755, 0x6755, "mt6755", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6755.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x6750, 0x6755, "mt6755", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6755.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x0326, 0x6755, "mt6755", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC_mt6755.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },

    /* MT6797 (Everest / Helio X20: Meizu MX6 m95) */
    { 0x6797, 0x6797, "mt6797", "ROMv3_patch",    "ROMv2_lm_patch", "WMT_SOC_mt6797.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x0279, 0x6797, "mt6797", "ROMv3_patch",    "ROMv2_lm_patch", "WMT_SOC_mt6797.cfg", "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },

    /* Additional MediaTek SoC & External Combo IDs present in wmt_loader */
    { 0x6752, 0x6752, "mt6752", "ROMv2_patch",    "ROMv2_lm_patch", "WMT_SOC.cfg",        "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x6580, 0x6580, "mt6580", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC.cfg",        "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x8163, 0x8163, "mt8163", "ROMv2_lm_patch", "ROMv2_patch",    "WMT_SOC.cfg",        "WMT_SOC.cfg", STP_MODE_BTIF_FULL, true },
    { 0x6620, 0x6620, "mt6620", "mt6620_patch",   "ROMv1_patch",    "WMT.cfg",            "WMT.cfg",     STP_MODE_UART_FULL, false },
    { 0x6628, 0x6628, "mt6628", "mt6628_patch",   "ROMv1_patch",    "WMT.cfg",            "WMT.cfg",     STP_MODE_UART_FULL, false },
    { 0x6630, 0x6630, "mt6630", "mt6630_patch",   "ROMv2_patch",    "WMT.cfg",            "WMT.cfg",     STP_MODE_SDIO,      false },
};

static inline const struct connsys_soc_desc *connsys_lookup_soc(int chip_id) {
    size_t n = sizeof(k_connsys_soc_table) / sizeof(k_connsys_soc_table[0]);
    for (size_t i = 0; i < n; i++) {
        if (k_connsys_soc_table[i].raw_chip_id == chip_id) {
            return &k_connsys_soc_table[i];
        }
    }
    return NULL;
}

static inline int connsys_normalize_chip_id(int raw_chip_id) {
    const struct connsys_soc_desc *desc = connsys_lookup_soc(raw_chip_id);
    return desc ? desc->canonical_chip_id : raw_chip_id;
}

static inline int connsys_encode_stp_mode_arg(int stp_mode, bool is_internal_soc) {
    int mode_low = stp_mode & 0x0f;
    if (is_internal_soc) {
        return mode_low | STP_PROTO_MAND_FLAG;
    }
    return mode_low;
}

/* ============================================================================
 * 5. ROM Patch Header Parser (ROMv2_lm_patch*.bin / ROMv3_patch*.bin)
 * ============================================================================ */
static inline uint16_t connsys_read_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/*
 * Parse a MediaTek CONNSYS ROM patch header buffer (28..32+ bytes).
 * Supports:
 *   1. Standard 6620_launcher nibble format at +0x18:
 *        patch_info[0]: high nibble = total_num (1..15), low nibble = seq_num (1..15)
 *        patch_info[1..3]: patch target address bytes (address[0] cleared to 0)
 *   2. Extended big-endian 16-bit format at +0x1c/+0x1e when patch_info[0] == 0:
 *        ext_total_num_be at +0x1c, ext_seq_num_be at +0x1e (1..16)
 *
 * Returns 0 on success, negative -EINVAL on malformed header.
 */
static inline int connsys_parse_patch_header(const uint8_t *buf, size_t len,
                                             struct connsys_parsed_patch *out) {
    if (!buf || !out || len < CONNSYS_PATCH_HDR_MIN_BYTES) {
        return -EINVAL;
    }

    memset(out, 0, sizeof(*out));
    memcpy(out->build_date, buf, 16);
    out->build_date[16] = '\0';
    memcpy(out->platform, buf + 16, 4);
    out->platform[4] = '\0';

    /* Validate build_date contains printable ASCII and at least one digit (e.g. "2016...") */
    bool has_digit = false;
    for (int i = 0; i < 16; i++) {
        unsigned char c = (unsigned char)out->build_date[i];
        if (c == '\0') {
            break;
        }
        if (isdigit(c)) {
            has_digit = true;
        } else if (!isprint(c)) {
            return -EINVAL;
        }
    }
    if (!has_digit) {
        return -EINVAL;
    }

    out->hw_ver = connsys_read_be16(buf + 20);
    out->sw_ver = connsys_read_be16(buf + 22);

    const uint8_t *pinfo = buf + 24;
    uint16_t total_num = 0;
    uint16_t seq_num   = 0;

    if (pinfo[0] != 0) {
        total_num = (uint16_t)((pinfo[0] >> 4) & 0x0fU);
        seq_num   = (uint16_t)(pinfo[0] & 0x0fU);
        out->address[0] = 0x00;
        out->address[1] = pinfo[1];
        out->address[2] = pinfo[2];
        out->address[3] = pinfo[3];
    } else if (len >= CONNSYS_PATCH_HDR_BYTES) {
        total_num = connsys_read_be16(buf + 28);
        seq_num   = connsys_read_be16(buf + 30);
        out->address[0] = 0x00;
        out->address[1] = pinfo[1];
        out->address[2] = pinfo[2];
        out->address[3] = pinfo[3];
    }

    if (total_num == 0 || total_num > CONNSYS_MAX_PATCH_SEGMENTS ||
        seq_num == 0 || seq_num > total_num) {
        return -EINVAL;
    }

    out->total_num = total_num;
    out->seq_num   = seq_num;
    return 0;
}

static inline int connsys_parse_patch_file(const char *full_path,
                                           const char *filename,
                                           struct connsys_parsed_patch *out) {
    if (!full_path || !out) {
        return -EINVAL;
    }
    int fd = open(full_path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return -errno;
    }
    uint8_t raw[CONNSYS_PATCH_HDR_BYTES];
    memset(raw, 0, sizeof(raw));
    size_t got = 0;
    int read_err = 0;
    while (got < sizeof(raw)) {
        ssize_t n = read(fd, raw + got, sizeof(raw) - got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            read_err = errno;
            break;
        }
        if (n == 0) {
            break;
        }
        got += (size_t)n;
    }
    close(fd);
    if (read_err != 0) {
        return -read_err;
    }
    if (got < CONNSYS_PATCH_HDR_MIN_BYTES) {
        return -EINVAL;
    }
    int rc = connsys_parse_patch_header(raw, got, out);
    if (rc != 0) {
        return rc;
    }
    snprintf(out->filename, sizeof(out->filename), "%s", filename ? filename : full_path);
    snprintf(out->full_path, sizeof(out->full_path), "%s", full_path);
    return 0;
}

static inline void connsys_build_patch_ioctl_info(const struct connsys_parsed_patch *p,
                                                  struct wmt_patch_info *dst) {
    memset(dst, 0, sizeof(*dst));
    dst->download_seq = (int32_t)p->seq_num;
    memcpy(dst->address, p->address, sizeof(dst->address));
    snprintf(dst->patch_name, sizeof(dst->patch_name), "%s", p->filename);
}

static inline bool connsys_has_bin_suffix(const char *name) {
    size_t len = strlen(name);
    return (len > 4 && strcmp(name + len - 4, ".bin") == 0);
}

static inline int connsys_cmp_patch_seq(const void *a, const void *b) {
    const struct connsys_parsed_patch *pa = (const struct connsys_parsed_patch *)a;
    const struct connsys_parsed_patch *pb = (const struct connsys_parsed_patch *)b;
    if (pa->seq_num != pb->seq_num) {
        return (pa->seq_num < pb->seq_num) ? -1 : 1;
    }
    return strcmp(pa->filename, pb->filename);
}

/*
 * Scan a single firmware directory for matching ROM patches.
 * If expected_fw_ver > 0, prefers segments whose (sw_ver & 0xff) == (expected_fw_ver & 0xff),
 * matching 6620_launcher @ 0x3a70.
 * Sorts discovered segments deterministically by seq_num (1..total_num).
 * Returns number of parsed patches found (>= 0), or -errno if directory cannot be opened.
 */
static inline int connsys_scan_patch_dir(const char *fw_dir,
                                         const char *prefix,
                                         int expected_fw_ver,
                                         struct connsys_parsed_patch *out_list,
                                         size_t max_items) {
    if (!fw_dir || !prefix || !out_list || max_items == 0) {
        return -EINVAL;
    }

    DIR *dir = opendir(fw_dir);
    if (!dir) {
        return -errno;
    }

    size_t prefix_len = strlen(prefix);
    size_t count = 0;
    struct dirent *de;

    while ((de = readdir(dir)) != NULL && count < max_items) {
        if (de->d_name[0] == '.') {
            continue;
        }
        if (strncmp(de->d_name, prefix, prefix_len) != 0) {
            continue;
        }
        if (!connsys_has_bin_suffix(de->d_name)) {
            continue;
        }

        char full_path[512];
        int w = snprintf(full_path, sizeof(full_path), "%s/%s", fw_dir, de->d_name);
        if (w <= 0 || (size_t)w >= sizeof(full_path)) {
            continue;
        }

        struct connsys_parsed_patch parsed;
        if (connsys_parse_patch_file(full_path, de->d_name, &parsed) != 0) {
            continue;
        }

        if (expected_fw_ver > 0 && ((parsed.sw_ver & 0xffU) != ((unsigned int)expected_fw_ver & 0xffU))) {
            continue;
        }

        out_list[count++] = parsed;
    }

    closedir(dir);

    if (count > 1) {
        qsort(out_list, count, sizeof(out_list[0]), connsys_cmp_patch_seq);
    }

    return (int)count;
}

/*
 * Scan ordered list of firmware directories with primary & fallback patch prefixes
 * for the given SoC descriptor. Writes the directory that yielded patches into chosen_dir.
 */
static inline int connsys_discover_patches(const struct connsys_soc_desc *soc,
                                           const char *const *dirs,
                                           size_t num_dirs,
                                           int expected_fw_ver,
                                           struct connsys_parsed_patch *out_list,
                                           size_t max_items,
                                           char *chosen_dir,
                                           size_t chosen_dir_cap) {
    const char *prefixes[2];
    size_t n_prefixes = 0;

    if (soc) {
        prefixes[n_prefixes++] = soc->primary_patch_prefix;
        if (soc->fallback_patch_prefix &&
            strcmp(soc->fallback_patch_prefix, soc->primary_patch_prefix) != 0) {
            prefixes[n_prefixes++] = soc->fallback_patch_prefix;
        }
    } else {
        prefixes[n_prefixes++] = "ROMv2_lm_patch";
        prefixes[n_prefixes++] = "ROMv3_patch";
    }

    /* Pass 1: filter by expected_fw_ver if known; Pass 2: accept any matching prefix if none matched fw_ver */
    int fw_filters[2] = { expected_fw_ver, 0 };
    size_t n_passes = (expected_fw_ver > 0) ? 2 : 1;

    for (size_t pass = 0; pass < n_passes; pass++) {
        for (size_t p = 0; p < n_prefixes; p++) {
            for (size_t d = 0; d < num_dirs; d++) {
                if (!dirs[d] || dirs[d][0] == '\0') {
                    continue;
                }
                int n = connsys_scan_patch_dir(dirs[d], prefixes[p], fw_filters[pass],
                                               out_list, max_items);
                if (n > 0) {
                    if (chosen_dir && chosen_dir_cap > 0) {
                        snprintf(chosen_dir, chosen_dir_cap, "%s", dirs[d]);
                    }
                    return n;
                }
            }
        }
    }

    return 0;
}

/* ============================================================================
 * 6. WMT_SOC.cfg Selection across Firmware Directories
 * ============================================================================ */
static inline bool connsys_file_readable(const char *path) {
    struct stat st;
    return (path && stat(path, &st) == 0 && S_ISREG(st.st_mode) && access(path, R_OK) == 0);
}

/*
 * Selects best WMT config file (e.g. WMT_SOC_mt6797.cfg -> WMT_SOC.cfg -> WMT.cfg).
 * Writes basename to out_cfg_name (for WMT_IOCTL_WMT_CFG_NAME) and full path to out_full_path.
 * Returns true if an existing config file was found on disk; otherwise falls back to
 * default "WMT_SOC.cfg" (or "WMT.cfg" for external combo) and returns false.
 */
static inline bool connsys_select_wmt_cfg(const struct connsys_soc_desc *soc,
                                          const char *const *dirs,
                                          size_t num_dirs,
                                          char *out_cfg_name,
                                          size_t cfg_name_cap,
                                          char *out_full_path,
                                          size_t full_path_cap) {
    const char *candidates[3];
    size_t n_cand = 0;

    if (soc && soc->soc_cfg_name) {
        candidates[n_cand++] = soc->soc_cfg_name;
    }
    if (soc && soc->default_cfg_name &&
        (n_cand == 0 || strcmp(soc->default_cfg_name, candidates[0]) != 0)) {
        candidates[n_cand++] = soc->default_cfg_name;
    }
    if (n_cand == 0) {
        candidates[n_cand++] = "WMT_SOC.cfg";
    }
    bool has_wmt_cfg = false;
    for (size_t i = 0; i < n_cand; i++) {
        if (strcmp(candidates[i], "WMT.cfg") == 0) {
            has_wmt_cfg = true;
        }
    }
    if (!has_wmt_cfg && n_cand < 3) {
        candidates[n_cand++] = "WMT.cfg";
    }

    for (size_t c = 0; c < n_cand; c++) {
        for (size_t d = 0; d < num_dirs; d++) {
            if (!dirs[d] || dirs[d][0] == '\0') {
                continue;
            }
            char path[512];
            int w = snprintf(path, sizeof(path), "%s/%s", dirs[d], candidates[c]);
            if (w <= 0 || (size_t)w >= sizeof(path)) {
                continue;
            }
            if (connsys_file_readable(path)) {
                if (out_cfg_name && cfg_name_cap > 0) {
                    snprintf(out_cfg_name, cfg_name_cap, "%s", candidates[c]);
                }
                if (out_full_path && full_path_cap > 0) {
                    snprintf(out_full_path, full_path_cap, "%s", path);
                }
                return true;
            }
        }
    }

    const char *fallback = (soc && soc->default_cfg_name) ? soc->default_cfg_name : "WMT_SOC.cfg";
    if (out_cfg_name && cfg_name_cap > 0) {
        snprintf(out_cfg_name, cfg_name_cap, "%s", fallback);
    }
    if (out_full_path && full_path_cap > 0) {
        out_full_path[0] = '\0';
    }
    return false;
}

/* ============================================================================
 * 7. Subsystem Readiness Probing (wmtWifi / stpbt / stpgps) & Property Signaling
 * ============================================================================ */
struct connsys_readiness {
    bool wifi_ready; /* /dev/wmtWifi present */
    bool bt_ready;   /* /dev/stpbt present */
    bool gps_ready;  /* /dev/stpgps present */
};

typedef int (*connsys_prop_set_fn)(void *ctx, const char *key, const char *val);

static inline bool connsys_node_ready(const char *path) {
    struct stat st;
    if (!path || stat(path, &st) != 0) {
        return false;
    }
    if (!S_ISCHR(st.st_mode)) {
        return false;
    }
    return access(path, R_OK | W_OK) == 0;
}

static inline void connsys_probe_subsystems(const char *dev_root,
                                            struct connsys_readiness *out) {
    if (!out) {
        return;
    }
    out->wifi_ready = false;
    out->bt_ready = false;
    out->gps_ready = false;

    const char *root = (dev_root && dev_root[0] != '\0') ? dev_root : "/dev";
    char path[256];
    int w;

    w = snprintf(path, sizeof(path), "%s/wmtWifi", root);
    if (w > 0 && (size_t)w < sizeof(path)) {
        out->wifi_ready = connsys_node_ready(path);
    }

    w = snprintf(path, sizeof(path), "%s/stpbt", root);
    if (w > 0 && (size_t)w < sizeof(path)) {
        out->bt_ready = connsys_node_ready(path);
    }

    w = snprintf(path, sizeof(path), "%s/stpgps", root);
    if (w > 0 && (size_t)w < sizeof(path)) {
        out->gps_ready = connsys_node_ready(path);
    }
}

static inline bool connsys_any_subsystem_ready(const struct connsys_readiness *r) {
    return r && (r->wifi_ready || r->bt_ready || r->gps_ready);
}

static inline void connsys_signal_chipid_props(int chip_id,
                                               connsys_prop_set_fn set_fn,
                                               void *ctx) {
    if (!set_fn) {
        return;
    }
    char hex[32];
    snprintf(hex, sizeof(hex), "0x%04x", chip_id & 0xffff);
    (void)set_fn(ctx, CONNSYS_PROP_CHIPID, hex);
    (void)set_fn(ctx, CONNSYS_PROP_VENDOR_CHIPID, hex);
}

static inline void connsys_signal_readiness_props(bool driver_ready,
                                                  const struct connsys_readiness *r,
                                                  connsys_prop_set_fn set_fn,
                                                  void *ctx) {
    if (!set_fn) {
        return;
    }
    (void)set_fn(ctx, CONNSYS_PROP_WCN_READY, driver_ready ? "yes" : "no");
    (void)set_fn(ctx, CONNSYS_PROP_VENDOR_READY, driver_ready ? "yes" : "no");
    (void)set_fn(ctx, CONNSYS_PROP_WIFI_READY, (r && r->wifi_ready) ? "1" : "0");
    (void)set_fn(ctx, CONNSYS_PROP_BT_READY,   (r && r->bt_ready)   ? "1" : "0");
    (void)set_fn(ctx, CONNSYS_PROP_GPS_READY,  (r && r->gps_ready)  ? "1" : "0");
    (void)set_fn(ctx, CONNSYS_PROP_REMEIZU_READY, driver_ready ? "1" : "0");
}

/* ============================================================================
 * 8. Kernel /dev/stpwmt Command Classification & Response Formatting
 * ============================================================================ */
enum connsys_wmt_cmd {
    CONNSYS_CMD_UNKNOWN = 0,
    CONNSYS_CMD_SRH_PATCH,
    CONNSYS_CMD_OPEN_STP,
    CONNSYS_CMD_CLOSE_STP,
    CONNSYS_CMD_RST_STP,
    CONNSYS_CMD_PWR_ON,
    CONNSYS_CMD_BAUD,
};

static inline enum connsys_wmt_cmd connsys_parse_wmt_cmd(const char *cmd) {
    if (!cmd || cmd[0] == '\0') {
        return CONNSYS_CMD_UNKNOWN;
    }
    if (strncmp(cmd, "srh_patch", 9) == 0) {
        return CONNSYS_CMD_SRH_PATCH;
    }
    if (strncmp(cmd, "open_stp", 8) == 0) {
        return CONNSYS_CMD_OPEN_STP;
    }
    if (strncmp(cmd, "close_stp", 9) == 0) {
        return CONNSYS_CMD_CLOSE_STP;
    }
    if (strncmp(cmd, "rst_stp", 7) == 0) {
        return CONNSYS_CMD_RST_STP;
    }
    if (strncmp(cmd, "pwr_on", 6) == 0) {
        return CONNSYS_CMD_PWR_ON;
    }
    if (strncmp(cmd, "baud_", 5) == 0) {
        return CONNSYS_CMD_BAUD;
    }
    return CONNSYS_CMD_UNKNOWN;
}

static inline int connsys_format_wmt_resp(int status_code, char *buf, size_t cap) {
    if (!buf || cap == 0) {
        return -EINVAL;
    }
    return snprintf(buf, cap, "resp_%d", status_code);
}

#endif /* REMEIZU_CONNSYS_PROTO_H */
