/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ccci_fs.h - CCCI_FS daemon internals exposed for host testing.
 *
 * remeizu_ccci_fsd.c is a program, but almost all of its logic is a pure
 * function from (request packet, filesystem sandbox) to reply packet. Keeping
 * that function in a header the tests can include means the host tests
 * exercise the *same* code the daemon runs, not a copy of it.
 *
 * Define REMEIZU_FSD_NO_MAIN before including the daemon source to link the
 * logic without main().
 */
#ifndef REMEIZU_CCCI_FS_H
#define REMEIZU_CCCI_FS_H

#include <stddef.h>
#include <stdint.h>

#include "ccci_fs_protocol.h"

/* Maximum number of simultaneously open find (FINDFIRST/FINDNEXT) handles. */
#define FS_MAX_FIND_HANDLES 16

/*
 * Filesystem sandbox. The daemon resolves every modem path into one of these
 * roots; tests point them at a temporary directory.
 *
 * Drives follow the vendor binary: Z: X: Y: W: V:.
 */
struct fs_sandbox {
    const char *root_z; /* /data/nvram      */
    const char *root_x; /* /protect_s       */
    const char *root_y; /* /protect_f       */
    const char *root_w; /* /data/nvcfg      */
    const char *root_v; /* /data/md3        */
    int read_only;      /* reject mutating ops for tests              */
};

/* Fill @p sb with the production defaults (the paths the vendor daemon uses). */
void fs_sandbox_defaults(struct fs_sandbox *sb);
/* Point every drive at @p base (tests). */
void fs_sandbox_single_root(struct fs_sandbox *sb, const char *base);

/* Daemon state. One instance == one modem. */
struct fs_state {
    int fd_table[FS_MAX_OPEN_FILES];
    int fd_drive[FS_MAX_OPEN_FILES];
    struct fs_find_handle *find_table;
    const struct fs_sandbox *sandbox;
    int verbose;
};

/*
 * Decode a modem path (UTF-16LE, ASCII, or a mix) into a canonical host path.
 *
 * Guarantees, all tested:
 *   - returns 0 with a NUL-terminated absolute path below one of the roots;
 *   - returns -1 for anything containing "..", for empty paths, for paths
 *     longer than FS_MAX_PATH_LEN, and for drives with no root;
 *   - never follows symlinks out of the sandbox for open() (O_NOFOLLOW is
 *     applied by the daemon, not here).
 */
int fs_resolve_path(const struct fs_sandbox *sb, const uint8_t *raw, uint32_t raw_len,
                    char *out, size_t out_max);

/*
 * Process one decoded request and build the reply.
 *
 * @param st       daemon state (fd table)
 * @param req      request packet header + payload
 * @param payload  pointer to the first argument byte
 * @param pay_len  bytes available at @p payload
 * @param resp     reply buffer (at least FS_MAX_PACKET_SIZE bytes)
 * @return bytes to write back, or 0 when no reply should be sent.
 */
size_t fs_handle_request(struct fs_state *st, const struct fs_stream_pkt_hdr *req,
                         const uint8_t *payload, size_t pay_len,
                         uint8_t *resp, size_t resp_max);

/* Release every handle owned by @p st (used on CLOSE_ALL and shutdown). */
void fs_close_all(struct fs_state *st);

/* Initialise/free state. @return 0 on success. */
int fs_state_init(struct fs_state *st, const struct fs_sandbox *sb);
void fs_state_fini(struct fs_state *st);

/* Error-code mapping (tested directly). */
int fs_errno_to_md(int err);

/* Path helpers. */
int fs_decode_modem_path(const uint8_t *raw, uint32_t raw_len, char *out, size_t out_max);
int fs_canonicalize(const char *in, char *out, size_t out_max);

/* CLI parser (exposed so host tests can verify -m / -v / invalid-arg handling). */
int fs_parse_cli_args(int argc, char **argv, int *md_id_out, int *verbose_out, int *help_out);

#endif /* REMEIZU_CCCI_FS_H */
