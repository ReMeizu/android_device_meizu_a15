/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * ccci_fs_protocol.h - wire contract for the MediaTek CCCI_FS NVRAM RPC.
 *
 * Shared by:
 *   - remeizu_ccci_fsd.c (the AP-side daemon that answers the modem), and
 *   - tests/test_ccci_fs.c (host contract + behaviour tests).
 *
 * Provenance: derived from the closed /vendor/bin/ccci_fsd ("md_fsd Ver:v2.1")
 * via strings + ARM disassembly, and from the kernel CCCI char-port contract.
 * See CCCI_FS_PROTOCOL.md for the offsets each claim is based on.
 *
 * Reality check: only the parts below marked [verified] were read directly out
 * of the binary. Everything else is a best-effort model; the daemon is
 * defensive about all of it and never trusts a field it has not bounds-checked.
 *
 * [verified] packaging:
 *   struct ccci_header (16 B) | buffer_slot u32 | op_id u32 | arg_num u32 |
 *   arg array.  Arguments are `u32 len` + payload, and the *next* argument
 *   starts 4-byte aligned after the previous payload (the binary rounds
 *   len up with `bfc r1, #0, #2`), i.e. they are NOT byte-packed.
 * [verified] arg_num is capped (the daemon refuses > 5, or > 6 in one mode).
 * [verified] op_ids 0x1001..0x1022 are dispatched; anything else logs
 *   "Unknow File Op ID".
 * [verified] drive prefixes "Z:", "X:", "Y:", "W:", "V:".
 * [verified] NVRAM roots /data/nvram, /protect_f, /protect_s, /data/md3.
 */
#ifndef REMEIZU_CCCI_FS_PROTOCOL_H
#define REMEIZU_CCCI_FS_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ============================================================================
 * Framing constants
 * ============================================================================ */

/* Port characters, see drivers/misc/mediatek/eccci/port_char.c (CCCI_FS_RX/TX). */
#define CCCI_FS_RX_CH 14 /* MD -> AP */
#define CCCI_FS_TX_CH 15 /* AP -> MD */

#define CCCI_HEADER_LEN 16
#define FS_SLOT_FIELDS_LEN 12 /* buffer_slot + op_id + arg_num */
#define FS_PACKET_PREFIX_LEN (CCCI_HEADER_LEN + FS_SLOT_FIELDS_LEN)

/* Payload capacity of one packet. The binary gates on 0x4000 (16384). */
#define FS_MAX_BUF_SIZE (16 * 1024)
/* Largest single argument accepted from the modem. */
#define FS_MAX_ARG_LEN FS_MAX_BUF_SIZE
/* Hard cap on argument count (the binary uses 5, one mode allows 6). */
#define FS_MAX_ARG_NUM 6
/* Windows-style MODEM_MAX_PATH_LEN gate seen at 0x4000/0x81 in the binary. */
#define FS_MAX_PATH_LEN 128
/* Largest packet either direction, header included. */
#define FS_MAX_PACKET_SIZE (FS_PACKET_PREFIX_LEN + FS_MAX_BUF_SIZE)
/* Upper bound for the shared-memory ring the kernel may hand us. */
#define FS_MAX_SHM_SIZE (64 * 1024 * 1024)
/* Open handle namespace: index 0 is never handed out. */
#define FS_MAX_OPEN_FILES 64
/* Find handle namespace (shared with the open table numbering convention). */
#define FS_HANDLE_IDX_BIAS 1

/* ============================================================================
 * CCCI_FS NVRAM RPC operation IDs [verified dispatch range 0x1001..0x1022]
 * ============================================================================ */
enum ccci_fs_op_id {
    FS_CCCI_OP_OPEN         = 0x1001,
    FS_CCCI_OP_SEEK         = 0x1002,
    FS_CCCI_OP_READ         = 0x1003,
    FS_CCCI_OP_WRITE        = 0x1004,
    FS_CCCI_OP_CLOSE        = 0x1005,
    FS_CCCI_OP_CLOSE_ALL    = 0x1006,
    FS_CCCI_OP_CREATEDIR    = 0x1007,
    FS_CCCI_OP_REMOVEDIR    = 0x1008,
    FS_CCCI_OP_GETFILESIZE  = 0x1009,
    FS_CCCI_OP_GETFOLDER    = 0x100A,
    FS_CCCI_OP_RENAME       = 0x100B,
    FS_CCCI_OP_DELETE       = 0x100C,
    FS_CCCI_OP_COUNT        = 0x100D,
    FS_CCCI_OP_GETDISKINFO  = 0x100E,
    FS_CCCI_OP_XDELETE      = 0x100F,
    FS_CCCI_OP_OPENHINT     = 0x1010,
    FS_CCCI_OP_FINDFIRST    = 0x1011,
    FS_CCCI_OP_RESTORE      = 0x1012,
    FS_CCCI_OP_CMPT_READ    = 0x1013, /* compact read, variant A */
    FS_CCCI_OP_OTP_READ     = 0x1014,
    FS_CCCI_OP_CMPT_READ_V2 = 0x1015, /* compact read (open+seek+read+close) */
    FS_CCCI_OP_FINDNEXT     = 0x1016,
    FS_CCCI_OP_FINDCLOSE    = 0x1017,
    FS_CCCI_OP_WRITE_NVRAM  = 0x1018,
    FS_CCCI_OP_READ_NVRAM   = 0x1019,
    FS_CCCI_OP_GET_VERSION  = 0x101A,
    FS_CCCI_OP_GET_CUST     = 0x101B,
    FS_CCCI_OP_RESERVED_1C  = 0x101C,
    FS_CCCI_OP_GET_DEFAULTS = 0x101D,
    FS_CCCI_OP_SET_DEFAULTS = 0x101E,
    FS_CCCI_OP_GET_MD_INFO  = 0x101F,
    FS_CCCI_OP_RESERVED_20  = 0x1020,
    FS_CCCI_OP_TRUNCATE     = 0x1021,
    FS_CCCI_OP_FLUSH        = 0x1022,
    FS_CCCI_OP_MAX          = 0x1022,
};

/* Compact read action bitmap. */
#define FS_CMPT_OPEN        (1U << 0)
#define FS_CMPT_GETFILESIZE (1U << 1)
#define FS_CMPT_SEEK        (1U << 2)
#define FS_CMPT_READ        (1U << 3)
#define FS_CMPT_CLOSE       (1U << 4)
#define FS_CMPT_ALL         (FS_CMPT_OPEN | FS_CMPT_GETFILESIZE | FS_CMPT_SEEK | \
                             FS_CMPT_READ | FS_CMPT_CLOSE)

/* Modem FS flags (MediaTek Nucleus/MOLY RTOS FS_* bitflags). */
#define MD_FS_READ_WRITE    0x00000000U
#define MD_FS_READ_ONLY     0x00000100U
#define MD_FS_CREATE        0x00010000U
#define MD_FS_CREATE_ALWAYS 0x00020000U

/* Seek origins (modem SEEK_SET/CUR/END). */
#define MD_FS_SEEK_SET 0
#define MD_FS_SEEK_CUR 1
#define MD_FS_SEEK_END 2

/* Error codes returned to the baseband. */
#define MD_FS_NO_ERROR               0
#define MD_FS_ERROR_RESERVED        (-1)
#define MD_FS_PARAM_ERROR           (-2)
#define MD_FS_INVALID_FILENAME      (-3)
#define MD_FS_FILE_NOT_FOUND        (-9)
#define MD_FS_INVALID_FILE_HANDLE  (-11)
#define MD_FS_ACCESS_DENIED        (-16)
#define MD_FS_PATH_NOT_FOUND       (-19)
#define MD_FS_DISK_FULL            (-23)
#define MD_FS_NOT_SUPPORTED        (-24)
#define MD_FS_IO_ERROR             (-28)
#define MD_FS_NO_MORE_FILES        (-30)

/* ============================================================================
 * Wire structures (packed: the modem writes them into shared memory)
 * ============================================================================ */

/* 16-byte CCCI channel header. data[1] is the total packet length. */
struct ccci_header {
    uint32_t data[2];
    uint16_t channel;
    uint16_t seq_num;
    uint32_t reserved;
} __attribute__((packed));

/* Fixed part of a CCCI_FS packet, without the argument payload. */
struct fs_stream_pkt_hdr {
    struct ccci_header hdr;
    uint32_t buffer_slot;
    uint32_t op_id;
    uint32_t arg_num;
} __attribute__((packed));

/* Full CCCI_FS packet: header + slot + op + arg count + payload. */
struct fs_stream_pkt {
    struct fs_stream_pkt_hdr phdr;
    uint8_t payload[FS_MAX_BUF_SIZE];
} __attribute__((packed));

/* Length-prefixed value used by the modem argument list. */
struct fs_lv_item {
    uint32_t len;
    uint8_t val[];
} __attribute__((packed));

_Static_assert(sizeof(struct ccci_header) == CCCI_HEADER_LEN, "ccci_header must be 16 bytes");
_Static_assert(sizeof(struct fs_stream_pkt_hdr) == FS_PACKET_PREFIX_LEN, "fs packet prefix");
_Static_assert(sizeof(struct fs_stream_pkt) == FS_MAX_PACKET_SIZE, "fs_stream_pkt size");

/* ============================================================================
 * Pure helpers (implemented inline so daemon and tests share one definition)
 * ============================================================================ */

/** Round a length up to the 4-byte argument alignment used on the wire. */
static inline uint32_t fs_align4(uint32_t len)
{
    return (len + 3U) & ~3U;
}

/**
 * Parse the length-prefixed argument array.
 *
 * @param buf        first byte of the argument array
 * @param total_len  bytes available after the fixed packet header
 * @param arg_num    count requested by the modem
 * @param out_ptr    receives a pointer into @p buf for each argument
 * @param out_len    receives the *declared* length of each argument
 * @return 0 on success, -1 on any malformed input.
 *
 * Rejects arg_num > FS_MAX_ARG_NUM, truncated prefixes, lengths that overrun
 * the packet, and lengths above FS_MAX_ARG_LEN. Out-arguments are only written
 * for successfully parsed entries, so on failure the caller must treat the
 * array as fully invalid.
 */
static inline int fs_parse_args(const uint8_t *buf, size_t total_len, uint32_t arg_num,
                                const uint8_t **out_ptr, uint32_t *out_len)
{
    size_t off = 0;

    if (arg_num > FS_MAX_ARG_NUM) {
        return -1;
    }
    if (arg_num > 0 && (buf == NULL || out_ptr == NULL || out_len == NULL)) {
        return -1;
    }
    for (uint32_t i = 0; i < arg_num; i++) {
        uint32_t len;

        if (off + sizeof(uint32_t) > total_len) {
            return -1;
        }
        memcpy(&len, buf + off, sizeof(len));
        off += sizeof(uint32_t);
        if (len > FS_MAX_ARG_LEN || len > total_len - off) {
            return -1;
        }
        out_ptr[i] = buf + off;
        out_len[i] = len;
        /* The next argument starts on the next 4-byte boundary. */
        size_t step = fs_align4(len);
        if (step > total_len - off) {
            /* Trailing alignment padding may legitimately be absent on the
             * very last argument; only enforce it while more remain. */
            if (i + 1 != arg_num) {
                return -1;
            }
            break;
        }
        off += step;
    }
    return 0;
}

/**
 * Append one length-prefixed argument to a reply buffer.
 *
 * @return the new offset, or @p off unchanged if the value does not fit.
 */
static inline size_t fs_append_arg(uint8_t *dst, size_t off, size_t max_len,
                                   const void *src, uint32_t len)
{
    if (dst == NULL || len > FS_MAX_ARG_LEN || (len > 0 && src == NULL)) {
        return off;
    }
    uint32_t padded = fs_align4(len);

    if (padded < len || max_len < off || padded > max_len - off ||
        sizeof(uint32_t) > max_len - off - padded) {
        return off;
    }
    memcpy(dst + off, &len, sizeof(len));
    off += sizeof(len);
    if (len > 0) {
        memcpy(dst + off, src, len);
    }
    /* Zero the alignment padding so nothing leaks from the stack. */
    if (padded > len) {
        memset(dst + off + len, 0, padded - len);
    }
    off += padded;
    return off;
}

/** True if @p op is inside the verified dispatch window. */
static inline int fs_op_supported(uint32_t op)
{
    return op >= FS_CCCI_OP_OPEN && op <= FS_CCCI_OP_MAX;
}

#endif /* REMEIZU_CCCI_FS_PROTOCOL_H */
