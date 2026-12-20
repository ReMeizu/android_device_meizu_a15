/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ccci_fsd.c - Open-Source MediaTek CCCI NVRAM Filesystem RPC Daemon
 *
 * Clean-room open-source replacement for the closed-source proprietary binary
 * /vendor/bin/ccci_fsd ("md_fsd Ver:v2.1"), derived from strings + ARM
 * disassembly of that binary and from the kernel CCCI char-port contract.
 *
 * What the modem asks for, and what this daemon does
 * --------------------------------------------------
 * The baseband has no filesystem driver for the AP's storage. When it needs a
 * calibration file it sends a CCCI_FS RPC: an opcode plus length-prefixed
 * arguments naming a DOS-style path such as "Z:\NVRAM\NVD_DATA\...". This
 * daemon maps that path into a host tree, performs the operation, and replies
 * with the same opcode and buffer slot.
 *
 * Correctness details that the prototype got wrong and this version fixes:
 *   - Arguments are 4-byte aligned on the wire. The vendor parser rounds each
 *     length up (`bfc r1, #0, #2`) before advancing, so a byte-packed parser
 *     desynchronises on every argument whose length is not a multiple of four
 *     - which is most NVRAM names.
 *   - Traversal protection is per *path component*. A substring test for ".."
 *     is not equivalent: "NAME..BIN" is a perfectly legal NVRAM file.
 *   - The reply argument list is also aligned, and no more than
 *     FS_MAX_ARG_NUM-1 arguments may be returned.
 *   - O_NOFOLLOW on every open, so a symlink planted under /data/nvram cannot
 *     be used to reach /data/system.
 *
 * Threading: single-threaded by design, exactly like the vendor daemon. One
 * modem, one request at a time; a slow read blocks that modem only.
 */

#define _GNU_SOURCE 1

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <fnmatch.h>
#include <limits.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>

#include "remeizu_ccci_fs.h"

#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

/* ============================================================================
 * Kernel CCCI ioctls (drivers/misc/mediatek/include/mt-plat/mt_ccci_common.h)
 * ============================================================================ */
#define CCCI_IOC_MAGIC 'C'
#define CCCI_IOC_MD_RESET _IO(CCCI_IOC_MAGIC, 0)
#define CCCI_IOC_GET_MD_STATE _IOR(CCCI_IOC_MAGIC, 1, unsigned int)
/* The vendor binary issues 0x4b01 before arming its wake lock and
 * 0x80044b02 with a length pointer afterwards; both are 'K'-magic MediaTek
 * vendor ioctls. They are best-effort: failure is logged, never fatal. */
#define CCCI_IOC_FS_LOCK _IO('K', 1)
#define CCCI_IOC_FS_GETBUF _IOR('K', 2, unsigned int)

#ifndef O_NOFOLLOW
#define O_NOFOLLOW 0
#endif

#define FS_LOG(fmt, ...)                                \
    do {                                                \
        if (g_state.verbose) {                          \
            fprintf(stderr, "[ccci_fs] " fmt "\n", ##__VA_ARGS__); \
        }                                               \
    } while (0)

/* ============================================================================
 * State
 * ============================================================================ */

struct fs_find_handle {
    int used;
    DIR *dir;
    char pattern[FS_MAX_PATH_LEN + 1];
    char dos_prefix[FS_MAX_PATH_LEN + 1]; /* modem-visible prefix of the dir */
    char host_dir[512];
};

static struct fs_state g_state;
static volatile sig_atomic_t g_stop;

#define FS_MAX_REMOVE_DEPTH 32

/* ============================================================================
 * Path handling
 * ============================================================================ */

void fs_sandbox_defaults(struct fs_sandbox *sb)
{
    if (sb == NULL) {
        return;
    }
    sb->root_z = "/data/nvram";
    sb->root_x = "/protect_s";
    sb->root_y = "/protect_f";
    sb->root_w = "/data/nvcfg";
    sb->root_v = "/data/md3";
    sb->read_only = 0;
}

void fs_sandbox_single_root(struct fs_sandbox *sb, const char *base)
{
    if (sb == NULL) {
        return;
    }
    sb->root_z = base;
    sb->root_x = base;
    sb->root_y = base;
    sb->root_w = base;
    sb->root_v = base;
    sb->read_only = 0;
}

/* Decode UTF-16LE (with or without a BOM) or single-byte text into UTF-8ish
 * ASCII. The modem only ever sends ASCII NVRAM names; anything outside
 * printable ASCII is rejected rather than passed to the kernel. */
int fs_decode_modem_path(const uint8_t *raw, uint32_t raw_len, char *out, size_t out_max)
{
    size_t o = 0;
    uint32_t i = 0;
    int utf16;

    if (raw == NULL || out == NULL || out_max == 0 || raw_len == 0) {
        return -1;
    }
    utf16 = (raw_len >= 2 && raw[0] == 0xFF && raw[1] == 0xFE);
    if (utf16) {
        i = 2;
    } else if (raw_len >= 4 && raw[1] == 0x00 && raw[3] == 0x00 && raw[0] != 0x00) {
        utf16 = 1;
    }
    while (i < raw_len) {
        unsigned int ch;
        if (utf16) {
            if (i + 1 >= raw_len) {
                return -1;
            }
            ch = (unsigned int)raw[i] | ((unsigned int)raw[i + 1] << 8);
            i += 2;
        } else {
            ch = raw[i++];
        }
        if (ch == 0) {
            break;
        }
        if (ch < 0x20 || ch >= 0x7f) {
            /* Non-printable or non-ASCII NVRAM paths do not exist on these
             * parts; refusing is safer than guessing an encoding. */
            return -1;
        }
        if (ch == '\\') {
            ch = '/';
        }
        if (o + 1 >= out_max) {
            return -1;
        }
        out[o++] = (char)ch;
    }
    out[o] = '\0';
    return 0;
}

/* Lexically canonicalise an absolute path: collapse duplicate slashes, drop
 * "." components, and reject ".." anywhere. Symlinks are handled at open time
 * with O_NOFOLLOW. */
int fs_canonicalize(const char *in, char *out, size_t out_max)
{
    size_t o = 0;
    const char *p;

    if (in == NULL || out == NULL || out_max < 2) {
        return -1;
    }
    if (in[0] != '/') {
        return -1;
    }
    out[o++] = '/';
    p = in;
    while (*p) {
        const char *seg;
        size_t seg_len;

        while (*p == '/') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        seg = p;
        while (*p != '\0' && *p != '/') {
            p++;
        }
        seg_len = (size_t)(p - seg);
        if (seg_len == 1 && seg[0] == '.') {
            continue;
        }
        if (seg_len == 2 && seg[0] == '.' && seg[1] == '.') {
            return -1;
        }
        if (o > 1) {
            if (o + 1 >= out_max) {
                return -1;
            }
            out[o++] = '/';
        }
        if (o + seg_len >= out_max) {
            return -1;
        }
        memcpy(out + o, seg, seg_len);
        o += seg_len;
    }
    out[o] = '\0';
    return 0;
}

static const char *drive_root(const struct fs_sandbox *sb, char drive)
{
    switch (drive) {
        case 'Z':
            return sb->root_z;
        case 'X':
            return sb->root_x;
        case 'Y':
            return sb->root_y;
        case 'W':
            return sb->root_w;
        case 'V':
            return sb->root_v;
        default:
            return NULL;
    }
}

static int fs_resolve_parts(const struct fs_sandbox *sb, const uint8_t *raw, uint32_t raw_len,
                            char *root_canon, size_t root_max,
                            char *rel_out, size_t rel_max)
{
    char decoded[FS_MAX_PATH_LEN * 2 + 2];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    const char *root;
    const char *r;
    size_t o = 0;

    if (sb == NULL || root_canon == NULL || root_max < 2 || rel_out == NULL || rel_max == 0) {
        return -1;
    }
    if (fs_decode_modem_path(raw, raw_len, decoded, sizeof(decoded)) != 0) {
        return -1;
    }
    if (decoded[0] == '\0') {
        return -1;
    }
    /* Modem paths longer than MODEM_MAX_PATH_LEN are rejected by the vendor
     * daemon ("file path too long"); mirror that. */
    if (strlen(decoded) > FS_MAX_PATH_LEN) {
        return -1;
    }

    /* Drive-letter prefix, "Z:" or relative (no drive -> default drive Z). */
    if (decoded[1] == ':') {
        char drive = decoded[0];
        if (drive >= 'a' && drive <= 'z') {
            drive = (char)(drive - 'a' + 'A');
        }
        root = drive_root(sb, drive);
        if (root == NULL) {
            return -1;
        }
        r = decoded + 2;
    } else {
        root = sb->root_z;
        r = decoded;
    }

    if (root == NULL || root[0] != '/') {
        return -1;
    }
    if (fs_canonicalize(root, root_canon, root_max) != 0) {
        return -1;
    }

    /* Relative modem paths are refused: the vendor daemon logs
     * "Error, can't use relative path for security: %s". */
    if (r[0] != '/' && r[0] != '\\') {
        return -1;
    }
    while (*r == '/' || *r == '\\') {
        r++;
    }

    /* Component-wise copy: reject "." / ".." segments but keep names such as
     * "NVD_DATA..BIN" which are legal and do occur. */
    while (*r) {
        const char *seg = r;
        size_t seg_len;
        while (*r != '\0' && *r != '/' && *r != '\\') {
            r++;
        }
        seg_len = (size_t)(r - seg);
        while (*r == '/' || *r == '\\') {
            r++;
        }
        if (seg_len == 0) {
            continue;
        }
        if (seg_len == 1 && seg[0] == '.') {
            continue;
        }
        if (seg_len == 2 && seg[0] == '.' && seg[1] == '.') {
            return -1;
        }
        if (o > 0) {
            if (o + 1 >= sizeof(rel)) {
                return -1;
            }
            rel[o++] = '/';
        }
        if (o + seg_len >= sizeof(rel)) {
            return -1;
        }
        memcpy(rel + o, seg, seg_len);
        o += seg_len;
    }
    rel[o] = '\0';

    if (o + 1 > rel_max) {
        return -1;
    }
    memcpy(rel_out, rel, o + 1);
    return 0;
}

int fs_resolve_path(const struct fs_sandbox *sb, const uint8_t *raw, uint32_t raw_len,
                    char *out, size_t out_max)
{
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    char joined[FS_MAX_PATH_LEN * 2 + 8];
    char canon[FS_MAX_PATH_LEN * 2 + 8];
    size_t root_len;
    size_t rel_len;

    if (out == NULL || out_max < 2) {
        return -1;
    }
    if (fs_resolve_parts(sb, raw, raw_len, root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        return -1;
    }

    root_len = strlen(root_canon);
    rel_len = strlen(rel);
    if (root_len + 1 + rel_len + 1 > sizeof(joined)) {
        return -1;
    }
    if (rel[0] == '\0') {
        memcpy(joined, root_canon, root_len + 1);
    } else if (root_len == 1 && root_canon[0] == '/') {
        joined[0] = '/';
        memcpy(joined + 1, rel, rel_len + 1);
    } else {
        memcpy(joined, root_canon, root_len);
        joined[root_len] = '/';
        memcpy(joined + root_len + 1, rel, rel_len + 1);
    }
    if (strlen(joined) > FS_MAX_PATH_LEN * 2) {
        return -1;
    }
    if (fs_canonicalize(joined, canon, sizeof(canon)) != 0) {
        return -1;
    }
    /* Final containment check: the canonical path must still start with the
     * canonical root. This is cheap insurance against a future parser change. */
    if (root_len == 1 && root_canon[0] == '/') {
        if (canon[0] != '/') {
            return -1;
        }
    } else if (strncmp(canon, root_canon, root_len) != 0 ||
               (canon[root_len] != '\0' && canon[root_len] != '/')) {
        return -1;
    }
    if (strlen(canon) + 1 > out_max) {
        return -1;
    }
    snprintf(out, out_max, "%s", canon);
    return 0;
}

/* Open the parent directory of @p rel below @p root_canon without following any
 * intermediate symlink (O_NOFOLLOW | O_DIRECTORY on every path segment).
 * Returns 0 and sets *parent_fd_out and @p leaf_out on success, or -1 with
 * errno set on failure. Requires non-empty @p rel. */
static int fs_open_parent_nofollow(const char *root_canon, const char *rel,
                                   int *parent_fd_out, char *leaf_out, size_t leaf_cap)
{
    int dirfd;
    const char *p = rel;

    if (root_canon == NULL || rel == NULL || rel[0] == '\0' ||
        parent_fd_out == NULL || leaf_out == NULL || leaf_cap == 0) {
        errno = EINVAL;
        return -1;
    }
    dirfd = open(root_canon, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dirfd < 0) {
        return -1;
    }

    for (;;) {
        const char *slash = strchr(p, '/');
        if (slash == NULL) {
            size_t len = strlen(p);
            if (len == 0 || len >= leaf_cap) {
                close(dirfd);
                errno = ENAMETOOLONG;
                return -1;
            }
            memcpy(leaf_out, p, len + 1);
            *parent_fd_out = dirfd;
            return 0;
        }
        size_t seg_len = (size_t)(slash - p);
        char seg[FS_MAX_PATH_LEN + 1];
        if (seg_len == 0 || seg_len >= sizeof(seg)) {
            close(dirfd);
            errno = ENAMETOOLONG;
            return -1;
        }
        memcpy(seg, p, seg_len);
        seg[seg_len] = '\0';
        int next_fd = openat(dirfd, seg, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        int saved_errno = errno;
        if (next_fd < 0 && saved_errno == ENOTDIR) {
            struct stat lst;
            if (fstatat(dirfd, seg, &lst, AT_SYMLINK_NOFOLLOW) == 0 && S_ISLNK(lst.st_mode)) {
                saved_errno = ELOOP;
            }
        }
        close(dirfd);
        if (next_fd < 0) {
            errno = saved_errno;
            return -1;
        }
        dirfd = next_fd;
        p = slash + 1;
    }
}

/* Open a directory at @p root_canon / @p rel without following any symlink
 * at any intermediate or final component. */
static int fs_open_dir_nofollow(const char *root_canon, const char *rel)
{
    if (root_canon == NULL || rel == NULL) {
        errno = EINVAL;
        return -1;
    }
    if (rel[0] == '\0') {
        return open(root_canon, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    }
    int parent_fd = -1;
    char leaf[FS_MAX_PATH_LEN + 1];
    if (fs_open_parent_nofollow(root_canon, rel, &parent_fd, leaf, sizeof(leaf)) != 0) {
        return -1;
    }
    int fd = openat(parent_fd, leaf, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    int saved_errno = errno;
    if (fd < 0 && saved_errno == ENOTDIR) {
        struct stat lst;
        if (fstatat(parent_fd, leaf, &lst, AT_SYMLINK_NOFOLLOW) == 0 && S_ISLNK(lst.st_mode)) {
            saved_errno = ELOOP;
        }
    }
    close(parent_fd);
    if (fd < 0) {
        errno = saved_errno;
    }
    return fd;
}

/* ============================================================================
 * Error mapping
 * ============================================================================ */

int fs_errno_to_md(int err)
{
    switch (err) {
        case 0:
            return MD_FS_NO_ERROR;
        case ENOENT:
            return MD_FS_FILE_NOT_FOUND;
        case ENOTDIR:
            return MD_FS_PATH_NOT_FOUND;
        case EACCES:
        case EPERM:
        case EROFS:
        case ELOOP:
            return MD_FS_ACCESS_DENIED;
        case EBADF:
            return MD_FS_INVALID_FILE_HANDLE;
        case EINVAL:
        case ENAMETOOLONG:
            return MD_FS_PARAM_ERROR;
        case ENOSPC:
        case EDQUOT:
            return MD_FS_DISK_FULL;
        case EISDIR:
            return MD_FS_ACCESS_DENIED;
        case EEXIST:
        case ENOTEMPTY:
            return MD_FS_ACCESS_DENIED;
        default:
            return MD_FS_IO_ERROR;
    }
}

/* ============================================================================
 * Reply construction
 * ============================================================================ */

struct reply {
    uint8_t *buf;
    size_t max;
    size_t off;      /* payload offset */
    uint32_t arg_num;
    int overflow;
};

static void reply_init(struct reply *r, uint8_t *buf, size_t max, const struct fs_stream_pkt_hdr *req)
{
    struct fs_stream_pkt_hdr *h = (struct fs_stream_pkt_hdr *)buf;

    memset(r, 0, sizeof(*r));
    r->buf = buf;
    r->max = max;
    memset(h, 0, sizeof(*h));
    h->hdr.channel = CCCI_FS_TX_CH;
    h->hdr.seq_num = req->hdr.seq_num;
    h->buffer_slot = req->buffer_slot;
    h->op_id = req->op_id;
}

static void reply_add(struct reply *r, const void *data, uint32_t len)
{
    size_t base = FS_PACKET_PREFIX_LEN;

    if (len > FS_MAX_BUF_SIZE || r->arg_num >= FS_MAX_ARG_NUM - 1) {
        r->overflow = 1;
        return;
    }
    size_t need = sizeof(uint32_t) + fs_align4(len);
    if (r->max < base || r->off > r->max - base || need > r->max - base - r->off) {
        r->overflow = 1;
        return;
    }
    r->off = fs_append_arg(r->buf + base, r->off, r->max - base, data, len);
    r->arg_num++;
}

static void reply_add_int(struct reply *r, int32_t value)
{
    reply_add(r, &value, sizeof(value));
}

static void reply_add_u32(struct reply *r, uint32_t value)
{
    reply_add(r, &value, sizeof(value));
}

static size_t reply_finish(struct reply *r)
{
    struct fs_stream_pkt_hdr *h = (struct fs_stream_pkt_hdr *)r->buf;
    size_t total = FS_PACKET_PREFIX_LEN + r->off;

    h->arg_num = r->arg_num;
    h->hdr.data[1] = (uint32_t)total;
    return total;
}

/* ============================================================================
 * Handle management
 * ============================================================================ */

static int handle_alloc(struct fs_state *st, int fd)
{
    for (int i = 1; i < FS_MAX_OPEN_FILES; i++) {
        if (st->fd_table[i] < 0) {
            st->fd_table[i] = fd;
            return i;
        }
    }
    return -1;
}

static int handle_get(const struct fs_state *st, int32_t handle)
{
    if (handle <= 0 || handle >= FS_MAX_OPEN_FILES) {
        return -1;
    }
    return st->fd_table[handle];
}

void fs_close_all(struct fs_state *st)
{
    if (st == NULL) {
        return;
    }
    for (int i = 1; i < FS_MAX_OPEN_FILES; i++) {
        if (st->fd_table[i] >= 0) {
            (void)close(st->fd_table[i]);
            st->fd_table[i] = -1;
        }
    }
    if (st->find_table != NULL) {
        for (int i = 0; i < FS_MAX_FIND_HANDLES; i++) {
            if (st->find_table[i].used) {
                if (st->find_table[i].dir != NULL) {
                    (void)closedir(st->find_table[i].dir);
                }
                st->find_table[i].used = 0;
                st->find_table[i].dir = NULL;
            }
        }
    }
}

int fs_state_init(struct fs_state *st, const struct fs_sandbox *sb)
{
    if (st == NULL) {
        return -1;
    }
    memset(st, 0, sizeof(*st));
    for (int i = 0; i < FS_MAX_OPEN_FILES; i++) {
        st->fd_table[i] = -1;
    }
    st->find_table = calloc(FS_MAX_FIND_HANDLES, sizeof(struct fs_find_handle));
    if (st->find_table == NULL) {
        return -1;
    }
    st->sandbox = sb;
    return 0;
}

void fs_state_fini(struct fs_state *st)
{
    if (st == NULL) {
        return;
    }
    fs_close_all(st);
    free(st->find_table);
    st->find_table = NULL;
    st->sandbox = NULL;
}

/* Open with the modem's flag vocabulary, always O_NOFOLLOW at every path
 * component and always O_CLOEXEC. Returns a host fd or negative MD_FS_*. */
static int open_modem_path(struct fs_state *st, const uint8_t *path, uint32_t path_len,
                           uint32_t md_flags, char *host_path, size_t host_max,
                           uint32_t *mode_out)
{
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    char leaf[FS_MAX_PATH_LEN + 1];
    int parent_fd = -1;
    int flags;
    int fd;

    if (fs_resolve_path(st->sandbox, path, path_len, host_path, host_max) != 0 ||
        fs_resolve_parts(st->sandbox, path, path_len, root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        return MD_FS_INVALID_FILENAME;
    }
    if (rel[0] == '\0') {
        return MD_FS_ACCESS_DENIED;
    }
    if (st->sandbox->read_only &&
        ((md_flags & MD_FS_READ_ONLY) == 0 ||
         (md_flags & (MD_FS_CREATE | MD_FS_CREATE_ALWAYS)) != 0)) {
        return MD_FS_ACCESS_DENIED;
    }
    if ((md_flags & MD_FS_READ_ONLY) == 0) {
        flags = O_RDWR;
    } else {
        flags = O_RDONLY;
    }
    if (md_flags & MD_FS_CREATE) {
        flags |= O_CREAT;
    }
    if (md_flags & MD_FS_CREATE_ALWAYS) {
        flags |= O_CREAT | O_TRUNC;
    }
    if (fs_open_parent_nofollow(root_canon, rel, &parent_fd, leaf, sizeof(leaf)) != 0) {
        FS_LOG("open parent %s failed: %s", host_path, strerror(errno));
        return fs_errno_to_md(errno);
    }
    fd = openat(parent_fd, leaf, flags | O_CLOEXEC | O_NOFOLLOW, 0660);
    int saved_errno = errno;
    close(parent_fd);
    if (fd < 0) {
        FS_LOG("open %s failed: %s", host_path, strerror(saved_errno));
        return fs_errno_to_md(saved_errno);
    }
    if (mode_out != NULL) {
        *mode_out = md_flags;
    }
    return fd;
}

/* ============================================================================
 * Request dispatch
 * ============================================================================ */

static size_t op_open(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                      uint32_t arg_num, int hint)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char host[512];
    uint32_t md_flags = MD_FS_READ_ONLY;
    int fd;
    int handle;

    (void)hint;
    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    /* The vendor OPEN carries path + flags; older images send only a path,
     * which we treat as read-only. */
    if (arg_num >= 2 && alen[1] >= sizeof(uint32_t)) {
        memcpy(&md_flags, ptr[1], sizeof(md_flags));
    }
    fd = open_modem_path(st, ptr[0], alen[0], md_flags, host, sizeof(host), NULL);
    if (fd < 0) {
        reply_add_int(r, fd);
        return 0;
    }
    handle = handle_alloc(st, fd);
    if (handle < 0) {
        (void)close(fd);
        reply_add_int(r, MD_FS_ERROR_RESERVED);
        return 0;
    }
    reply_add_int(r, handle);
    return 0;
}

static size_t op_seek(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                      uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle, offset, whence;
    int fd;
    off_t pos;

    if (arg_num < 3 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 ||
        alen[0] < 4 || alen[1] < 4 || alen[2] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    memcpy(&offset, ptr[1], 4);
    memcpy(&whence, ptr[2], 4);
    fd = handle_get(st, handle);
    if (fd < 0) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    int host_whence;
    switch (whence) {
        case MD_FS_SEEK_SET:
            host_whence = SEEK_SET;
            break;
        case MD_FS_SEEK_CUR:
            host_whence = SEEK_CUR;
            break;
        case MD_FS_SEEK_END:
            host_whence = SEEK_END;
            break;
        default:
            reply_add_int(r, MD_FS_PARAM_ERROR);
            return 0;
    }
    pos = lseek(fd, (off_t)offset, host_whence);
    if (pos < 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        return 0;
    }
    if (pos > INT32_MAX) {
        reply_add_int(r, MD_FS_IO_ERROR);
        return 0;
    }
    reply_add_int(r, (int32_t)pos);
    return 0;
}

static size_t op_read(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                      uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    uint32_t want;
    int fd;
    uint8_t *buf;
    ssize_t got = 0;
    int err = 0;

    if (arg_num < 2 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 ||
        alen[0] < 4 || alen[1] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add(r, NULL, 0);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    memcpy(&want, ptr[1], 4);
    fd = handle_get(st, handle);
    if (fd < 0) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        reply_add(r, NULL, 0);
        return 0;
    }
    /* Never ask for more than fits next to the status word. */
    if (want > FS_MAX_BUF_SIZE - 64) {
        want = FS_MAX_BUF_SIZE - 64;
    }
    buf = malloc(want ? want : 1);
    if (buf == NULL) {
        reply_add_int(r, MD_FS_ERROR_RESERVED);
        reply_add(r, NULL, 0);
        return 0;
    }
    do {
        got = read(fd, buf, want);
    } while (got < 0 && errno == EINTR);
    if (got < 0) {
        err = errno;
        got = 0;
    }
    reply_add_int(r, (err != 0) ? fs_errno_to_md(err) : MD_FS_NO_ERROR);
    reply_add(r, buf, (uint32_t)got);
    free(buf);
    return 0;
}

static size_t op_write(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                       uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    int fd;
    ssize_t wrote = 0;
    int err = 0;

    if (arg_num < 2 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 || alen[0] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add_u32(r, 0);
        return 0;
    }
    if (st->sandbox->read_only) {
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        reply_add_u32(r, 0);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    fd = handle_get(st, handle);
    if (fd < 0) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        reply_add_u32(r, 0);
        return 0;
    }
    size_t off = 0;
    while (off < alen[1]) {
        ssize_t n = write(fd, ptr[1] + off, alen[1] - off);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            err = errno;
            break;
        }
        off += (size_t)n;
    }
    wrote = (ssize_t)off;
    reply_add_int(r, (err != 0) ? fs_errno_to_md(err) : MD_FS_NO_ERROR);
    reply_add_u32(r, (uint32_t)wrote);
    return 0;
}

static size_t op_close(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                       uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    int fd;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 || alen[0] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    fd = handle_get(st, handle);
    if (fd < 0) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    (void)fsync(fd);
    (void)close(fd);
    st->fd_table[handle] = -1;
    reply_add_int(r, MD_FS_NO_ERROR);
    return 0;
}

static size_t op_getfilesize(struct fs_state *st, struct reply *r, const uint8_t *payload,
                             size_t len, uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    int fd;
    struct stat stbuf;
    uint32_t size = 0;
    int rc = MD_FS_NO_ERROR;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 || alen[0] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add_u32(r, 0);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    fd = handle_get(st, handle);
    if (fd < 0) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        reply_add_u32(r, 0);
        return 0;
    }
    if (fstat(fd, &stbuf) != 0) {
        rc = fs_errno_to_md(errno);
    } else {
        size = (uint32_t)stbuf.st_size;
    }
    reply_add_int(r, rc);
    reply_add_u32(r, size);
    return 0;
}

/* Depth-limited, symlink-safe recursive remove via openat/unlinkat.
 * Returns 0 on success or -1 with errno set. */
static int fs_remove_tree_fd(int parent_fd, const char *name, int depth)
{
    if (depth > FS_MAX_REMOVE_DEPTH) {
        errno = ELOOP;
        return -1;
    }
    int dfd = openat(parent_fd, name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (dfd < 0) {
        return -1;
    }
    DIR *d = fdopendir(dfd);
    if (d == NULL) {
        int saved = errno;
        close(dfd);
        errno = saved;
        return -1;
    }
    struct dirent *ent;
    int rc = 0;
    int saved_err = 0;

    while ((ent = readdir(d)) != NULL) {
        struct stat stbuf;
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        if (fstatat(dfd, ent->d_name, &stbuf, AT_SYMLINK_NOFOLLOW) != 0) {
            saved_err = errno;
            rc = -1;
            break;
        }
        if (S_ISDIR(stbuf.st_mode)) {
            if (fs_remove_tree_fd(dfd, ent->d_name, depth + 1) != 0) {
                saved_err = errno;
                rc = -1;
                break;
            }
        } else if (unlinkat(dfd, ent->d_name, 0) != 0) {
            saved_err = errno;
            rc = -1;
            break;
        }
    }
    closedir(d);
    if (rc == 0 && unlinkat(parent_fd, name, AT_REMOVEDIR) != 0) {
        saved_err = errno;
        rc = -1;
    }
    if (rc != 0) {
        errno = saved_err;
    }
    return rc;
}

static size_t op_delete(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                        uint32_t arg_num, int recursive)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    char leaf[FS_MAX_PATH_LEN + 1];
    int parent_fd = -1;
    struct stat stbuf;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    if (st->sandbox->read_only) {
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        return 0;
    }
    if (fs_resolve_parts(st->sandbox, ptr[0], alen[0], root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        reply_add_int(r, MD_FS_INVALID_FILENAME);
        return 0;
    }
    if (rel[0] == '\0') {
        /* Never allow deleting the sandbox root itself. */
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        return 0;
    }
    if (fs_open_parent_nofollow(root_canon, rel, &parent_fd, leaf, sizeof(leaf)) != 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        return 0;
    }
    if (fstatat(parent_fd, leaf, &stbuf, AT_SYMLINK_NOFOLLOW) != 0) {
        int saved = errno;
        close(parent_fd);
        reply_add_int(r, fs_errno_to_md(saved));
        return 0;
    }
    int rc = 0;
    int saved_err = 0;
    if (S_ISDIR(stbuf.st_mode)) {
        if (!recursive) {
            saved_err = EISDIR;
            rc = -1;
        } else if (fs_remove_tree_fd(parent_fd, leaf, 0) != 0) {
            saved_err = errno;
            rc = -1;
        }
    } else if (unlinkat(parent_fd, leaf, 0) != 0) {
        saved_err = errno;
        rc = -1;
    }
    close(parent_fd);
    reply_add_int(r, (rc == 0) ? MD_FS_NO_ERROR : fs_errno_to_md(saved_err));
    return 0;
}

static size_t op_mkdir(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                       uint32_t arg_num, int remove)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    char leaf[FS_MAX_PATH_LEN + 1];
    int parent_fd = -1;
    int rc = 0;
    int saved_err = 0;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    if (st->sandbox->read_only) {
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        return 0;
    }
    if (fs_resolve_parts(st->sandbox, ptr[0], alen[0], root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        reply_add_int(r, MD_FS_INVALID_FILENAME);
        return 0;
    }
    if (rel[0] == '\0') {
        reply_add_int(r, remove ? MD_FS_ACCESS_DENIED : MD_FS_NO_ERROR);
        return 0;
    }
    if (fs_open_parent_nofollow(root_canon, rel, &parent_fd, leaf, sizeof(leaf)) != 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        return 0;
    }
    if (remove) {
        rc = unlinkat(parent_fd, leaf, AT_REMOVEDIR);
        if (rc != 0) {
            saved_err = errno;
        }
    } else {
        rc = mkdirat(parent_fd, leaf, 0770);
        if (rc != 0) {
            saved_err = errno;
            if (saved_err == EEXIST) {
                struct stat stbuf;
                if (fstatat(parent_fd, leaf, &stbuf, AT_SYMLINK_NOFOLLOW) == 0 &&
                    S_ISDIR(stbuf.st_mode)) {
                    rc = 0; /* idempotent when existing target is a real directory */
                }
            }
        }
    }
    close(parent_fd);
    reply_add_int(r, (rc == 0) ? MD_FS_NO_ERROR : fs_errno_to_md(saved_err));
    return 0;
}

static mode_t host_mode_to_dos(mode_t mode)
{
    if (S_ISDIR(mode)) {
        return 0x10; /* FS_ATTR_DIRECTORY */
    }
    return 0x00;
}

static size_t op_rename(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                        uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char from_root[FS_MAX_PATH_LEN * 2 + 8];
    char from_rel[FS_MAX_PATH_LEN * 2 + 2];
    char from_leaf[FS_MAX_PATH_LEN + 1];
    char to_root[FS_MAX_PATH_LEN * 2 + 8];
    char to_rel[FS_MAX_PATH_LEN * 2 + 2];
    char to_leaf[FS_MAX_PATH_LEN + 1];
    int from_pfd = -1;
    int to_pfd = -1;

    if (arg_num < 2 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    if (st->sandbox->read_only) {
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        return 0;
    }
    if (fs_resolve_parts(st->sandbox, ptr[0], alen[0], from_root, sizeof(from_root),
                         from_rel, sizeof(from_rel)) != 0 ||
        fs_resolve_parts(st->sandbox, ptr[1], alen[1], to_root, sizeof(to_root),
                         to_rel, sizeof(to_rel)) != 0) {
        reply_add_int(r, MD_FS_INVALID_FILENAME);
        return 0;
    }
    if (from_rel[0] == '\0' || to_rel[0] == '\0') {
        reply_add_int(r, MD_FS_ACCESS_DENIED);
        return 0;
    }
    if (fs_open_parent_nofollow(from_root, from_rel, &from_pfd, from_leaf, sizeof(from_leaf)) != 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        return 0;
    }
    if (fs_open_parent_nofollow(to_root, to_rel, &to_pfd, to_leaf, sizeof(to_leaf)) != 0) {
        int saved = errno;
        close(from_pfd);
        reply_add_int(r, fs_errno_to_md(saved));
        return 0;
    }
    int rc = renameat(from_pfd, from_leaf, to_pfd, to_leaf);
    int saved_err = (rc != 0) ? errno : 0;
    close(from_pfd);
    close(to_pfd);
    reply_add_int(r, (rc == 0) ? MD_FS_NO_ERROR : fs_errno_to_md(saved_err));
    return 0;
}

/* Count entries of a directory (non-recursive), as FS_CCCI_OP_COUNT does. */
static int count_dir_entries_fd(int dfd, uint32_t *out)
{
    DIR *d = fdopendir(dfd);
    struct dirent *ent;
    uint32_t n = 0;

    if (d == NULL) {
        int saved = errno;
        close(dfd);
        errno = saved;
        return -1;
    }
    while ((ent = readdir(d)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        n++;
    }
    closedir(d);
    *out = n;
    return 0;
}

static size_t op_count(struct fs_state *st, struct reply *r, const uint8_t *payload, size_t len,
                       uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    uint32_t n = 0;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add_u32(r, 0);
        return 0;
    }
    if (fs_resolve_parts(st->sandbox, ptr[0], alen[0], root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        reply_add_int(r, MD_FS_INVALID_FILENAME);
        reply_add_u32(r, 0);
        return 0;
    }
    int dfd = fs_open_dir_nofollow(root_canon, rel);
    if (dfd < 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        reply_add_u32(r, 0);
        return 0;
    }
    if (count_dir_entries_fd(dfd, &n) != 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        reply_add_u32(r, 0);
        return 0;
    }
    reply_add_int(r, MD_FS_NO_ERROR);
    reply_add_u32(r, n);
    return 0;
}

static size_t op_diskinfo(struct fs_state *st, struct reply *r)
{
    struct statvfs vfs;
    uint64_t total = 0;
    uint64_t avail = 0;
    const char *root = (st->sandbox->root_z != NULL) ? st->sandbox->root_z : "/";

    if (statvfs(root, &vfs) == 0) {
        total = (uint64_t)vfs.f_blocks * (uint64_t)vfs.f_frsize;
        avail = (uint64_t)vfs.f_bavail * (uint64_t)vfs.f_frsize;
    }
    reply_add_int(r, MD_FS_NO_ERROR);
    reply_add_u32(r, (uint32_t)(total >> 10));
    reply_add_u32(r, (uint32_t)(avail >> 10));
    return 0;
}

static int fs_pattern_matches(const char *pattern, const char *name)
{
    if (strcmp(pattern, "*") == 0 || strcmp(pattern, "*.*") == 0) {
        return 1;
    }
    return fnmatch(pattern, name, 0) == 0;
}

/* FINDFIRST: <path>,<pattern>. Opens a directory handle and returns the first
 * matching entry as <name>,<size>,<attributes>. */
static size_t op_findfirst(struct fs_state *st, struct reply *r, const uint8_t *payload,
                           size_t len, uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    char root_canon[FS_MAX_PATH_LEN * 2 + 8];
    char rel[FS_MAX_PATH_LEN * 2 + 2];
    char pattern[64] = "*";
    int slot = -1;

    if (st->find_table == NULL) {
        reply_add_int(r, MD_FS_ERROR_RESERVED);
        return 0;
    }
    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    if (arg_num >= 2 && alen[1] > 0) {
        if (fs_decode_modem_path(ptr[1], alen[1], pattern, sizeof(pattern)) != 0 ||
            strchr(pattern, '/') != NULL) {
            reply_add_int(r, MD_FS_PARAM_ERROR);
            return 0;
        }
    }
    if (fs_resolve_parts(st->sandbox, ptr[0], alen[0], root_canon, sizeof(root_canon),
                         rel, sizeof(rel)) != 0) {
        reply_add_int(r, MD_FS_INVALID_FILENAME);
        return 0;
    }
    for (int i = 0; i < FS_MAX_FIND_HANDLES; i++) {
        if (!st->find_table[i].used) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        reply_add_int(r, MD_FS_ERROR_RESERVED);
        return 0;
    }
    int dfd = fs_open_dir_nofollow(root_canon, rel);
    if (dfd < 0) {
        reply_add_int(r, fs_errno_to_md(errno));
        return 0;
    }
    st->find_table[slot].dir = fdopendir(dfd);
    if (st->find_table[slot].dir == NULL) {
        int saved = errno;
        close(dfd);
        reply_add_int(r, fs_errno_to_md(saved));
        return 0;
    }
    st->find_table[slot].used = 1;
    snprintf(st->find_table[slot].pattern, sizeof(st->find_table[slot].pattern), "%s", pattern);

    /* First entry. */
    struct dirent *ent;
    int dir_fd = dirfd(st->find_table[slot].dir);
    while ((ent = readdir(st->find_table[slot].dir)) != NULL) {
        struct stat stbuf;
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        if (!fs_pattern_matches(pattern, ent->d_name)) {
            continue;
        }
        if (fstatat(dir_fd, ent->d_name, &stbuf, AT_SYMLINK_NOFOLLOW) != 0) {
            continue;
        }
        reply_add_int(r, slot + 1);
        reply_add(r, ent->d_name, (uint32_t)strlen(ent->d_name) + 1);
        reply_add_u32(r, (uint32_t)stbuf.st_size);
        reply_add_u32(r, (uint32_t)host_mode_to_dos(stbuf.st_mode));
        return 0;
    }
    closedir(st->find_table[slot].dir);
    st->find_table[slot].dir = NULL;
    st->find_table[slot].used = 0;
    reply_add_int(r, MD_FS_NO_MORE_FILES);
    return 0;
}

static size_t op_findnext(struct fs_state *st, struct reply *r, const uint8_t *payload,
                          size_t len, uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    int slot;
    struct dirent *ent;

    if (st->find_table == NULL) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 || alen[0] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    slot = handle - 1;
    if (slot < 0 || slot >= FS_MAX_FIND_HANDLES || !st->find_table[slot].used ||
        st->find_table[slot].dir == NULL) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    int dir_fd = dirfd(st->find_table[slot].dir);
    while ((ent = readdir(st->find_table[slot].dir)) != NULL) {
        struct stat stbuf;
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        if (!fs_pattern_matches(st->find_table[slot].pattern, ent->d_name)) {
            continue;
        }
        if (fstatat(dir_fd, ent->d_name, &stbuf, AT_SYMLINK_NOFOLLOW) != 0) {
            continue;
        }
        reply_add_int(r, MD_FS_NO_ERROR);
        reply_add(r, ent->d_name, (uint32_t)strlen(ent->d_name) + 1);
        reply_add_u32(r, (uint32_t)stbuf.st_size);
        reply_add_u32(r, (uint32_t)host_mode_to_dos(stbuf.st_mode));
        return 0;
    }
    reply_add_int(r, MD_FS_NO_MORE_FILES);
    return 0;
}

static size_t op_findclose(struct fs_state *st, struct reply *r, const uint8_t *payload,
                           size_t len, uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    int32_t handle;
    int slot;

    if (st->find_table == NULL) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0 || alen[0] < 4) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        return 0;
    }
    memcpy(&handle, ptr[0], 4);
    slot = handle - 1;
    if (slot < 0 || slot >= FS_MAX_FIND_HANDLES || !st->find_table[slot].used) {
        reply_add_int(r, MD_FS_INVALID_FILE_HANDLE);
        return 0;
    }
    if (st->find_table[slot].dir != NULL) {
        closedir(st->find_table[slot].dir);
        st->find_table[slot].dir = NULL;
    }
    st->find_table[slot].used = 0;
    reply_add_int(r, MD_FS_NO_ERROR);
    return 0;
}

/* Compact read: open + (size) + (seek) + (read) + (close) in one round trip.
 *
 * Reply: <status>,<bytes read>,<data>. The vendor daemon has a distinct error
 * message for each sub-action, which tells us the flags are a bitmap in the
 * first integer argument and the seek offset is the second. */
static size_t op_cmpt_read(struct fs_state *st, struct reply *r, const uint8_t *payload,
                           size_t len, uint32_t arg_num)
{
    const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
    uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
    uint32_t flags = FS_CMPT_ALL;
    int32_t offset = 0;
    int32_t want = FS_MAX_BUF_SIZE - 128;
    char host[512];
    int fd;
    int rc;
    uint8_t *buf = NULL;
    ssize_t got = 0;

    if (arg_num < 1 || fs_parse_args(payload, len, arg_num, ptr, alen) != 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add_u32(r, 0);
        reply_add(r, NULL, 0);
        return 0;
    }
    if (arg_num >= 2 && alen[1] >= 4) {
        memcpy(&flags, ptr[1], 4);
    }
    if (arg_num >= 3 && alen[2] >= 4) {
        memcpy(&offset, ptr[2], 4);
    }
    if (arg_num >= 4 && alen[3] >= 4) {
        memcpy(&want, ptr[3], 4);
    }
    if (want < 0 || offset < 0) {
        reply_add_int(r, MD_FS_PARAM_ERROR);
        reply_add_u32(r, 0);
        reply_add(r, NULL, 0);
        return 0;
    }
    if (want > FS_MAX_BUF_SIZE - 128) {
        want = FS_MAX_BUF_SIZE - 128;
    }
    fd = open_modem_path(st, ptr[0], alen[0], MD_FS_READ_ONLY, host, sizeof(host), NULL);
    if (fd < 0) {
        FS_LOG("cmpt_Read, open fail: %s (%d)", host, fd);
        reply_add_int(r, fd);
        reply_add_u32(r, 0);
        reply_add(r, NULL, 0);
        return 0;
    }
    if ((flags & FS_CMPT_SEEK) && offset > 0) {
        if (lseek(fd, (off_t)offset, SEEK_SET) < 0) {
            rc = fs_errno_to_md(errno);
            (void)close(fd);
            reply_add_int(r, rc);
            reply_add_u32(r, 0);
            reply_add(r, NULL, 0);
            return 0;
        }
    }
    buf = malloc((size_t)want + 1);
    if (buf == NULL) {
        (void)close(fd);
        reply_add_int(r, MD_FS_ERROR_RESERVED);
        reply_add_u32(r, 0);
        reply_add(r, NULL, 0);
        return 0;
    }
    if ((flags & FS_CMPT_READ) || flags == 0) {
        do {
            got = read(fd, buf, (size_t)want);
        } while (got < 0 && errno == EINTR);
        if (got < 0) {
            FS_LOG("cmpt_Read, read fail: %s", strerror(errno));
            rc = fs_errno_to_md(errno);
            got = 0;
        } else {
            rc = MD_FS_NO_ERROR;
        }
    } else {
        rc = MD_FS_NO_ERROR;
    }
    (void)close(fd);
    reply_add_int(r, rc);
    reply_add_u32(r, (uint32_t)got);
    reply_add(r, buf, (uint32_t)got);
    free(buf);
    return 0;
}

size_t fs_handle_request(struct fs_state *st, const struct fs_stream_pkt_hdr *req,
                         const uint8_t *payload, size_t pay_len, uint8_t *resp,
                         size_t resp_max)
{
    struct reply r;

    if (st == NULL || st->sandbox == NULL || req == NULL || resp == NULL ||
        resp_max < FS_MAX_PACKET_SIZE || (pay_len > 0 && payload == NULL)) {
        return 0;
    }
    reply_init(&r, resp, resp_max, req);

    if (!fs_op_supported(req->op_id)) {
        FS_LOG("Unknow File Op ID (%u)", req->op_id);
        reply_add_int(&r, MD_FS_NOT_SUPPORTED);
        return reply_finish(&r);
    }
    if (req->arg_num > FS_MAX_ARG_NUM) {
        FS_LOG("invalid packet number: %u", req->arg_num);
        reply_add_int(&r, MD_FS_PARAM_ERROR);
        return reply_finish(&r);
    }

    switch (req->op_id) {
        case FS_CCCI_OP_OPEN:
            (void)op_open(st, &r, payload, pay_len, req->arg_num, 0);
            break;
        case FS_CCCI_OP_OPENHINT:
            (void)op_open(st, &r, payload, pay_len, req->arg_num, 1);
            break;
        case FS_CCCI_OP_SEEK:
            (void)op_seek(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_READ:
            (void)op_read(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_WRITE:
            (void)op_write(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_CLOSE:
            (void)op_close(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_CLOSE_ALL:
            fs_close_all(st);
            reply_add_int(&r, MD_FS_NO_ERROR);
            break;
        case FS_CCCI_OP_CREATEDIR:
            (void)op_mkdir(st, &r, payload, pay_len, req->arg_num, 0);
            break;
        case FS_CCCI_OP_REMOVEDIR:
            (void)op_mkdir(st, &r, payload, pay_len, req->arg_num, 1);
            break;
        case FS_CCCI_OP_GETFILESIZE:
            (void)op_getfilesize(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_RENAME:
            (void)op_rename(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_DELETE:
            (void)op_delete(st, &r, payload, pay_len, req->arg_num, 0);
            break;
        case FS_CCCI_OP_XDELETE:
            (void)op_delete(st, &r, payload, pay_len, req->arg_num, 1);
            break;
        case FS_CCCI_OP_COUNT:
            (void)op_count(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_GETDISKINFO:
            (void)op_diskinfo(st, &r);
            break;
        case FS_CCCI_OP_FINDFIRST:
            (void)op_findfirst(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_FINDNEXT:
            (void)op_findnext(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_FINDCLOSE:
            (void)op_findclose(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_CMPT_READ:
        case FS_CCCI_OP_CMPT_READ_V2:
            (void)op_cmpt_read(st, &r, payload, pay_len, req->arg_num);
            break;
        case FS_CCCI_OP_TRUNCATE: {
            const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
            uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
            int32_t handle = 0, size = 0;
            int fd;
            if (req->arg_num < 2 || fs_parse_args(payload, pay_len, req->arg_num, ptr, alen) != 0 ||
                alen[0] < 4 || alen[1] < 4) {
                reply_add_int(&r, MD_FS_PARAM_ERROR);
                break;
            }
            memcpy(&handle, ptr[0], sizeof(handle));
            memcpy(&size, ptr[1], sizeof(size));
            if (size < 0) {
                reply_add_int(&r, MD_FS_PARAM_ERROR);
                break;
            }
            fd = handle_get(st, handle);
            if (fd < 0) {
                reply_add_int(&r, MD_FS_INVALID_FILE_HANDLE);
            } else if (st->sandbox->read_only) {
                reply_add_int(&r, MD_FS_ACCESS_DENIED);
            } else if (ftruncate(fd, (off_t)size) != 0) {
                reply_add_int(&r, fs_errno_to_md(errno));
            } else {
                reply_add_int(&r, MD_FS_NO_ERROR);
            }
            break;
        }
        case FS_CCCI_OP_FLUSH: {
            const uint8_t *ptr[FS_MAX_ARG_NUM] = { 0 };
            uint32_t alen[FS_MAX_ARG_NUM] = { 0 };
            int32_t handle;
            int fd;
            if (req->arg_num < 1 || fs_parse_args(payload, pay_len, req->arg_num, ptr, alen) != 0 ||
                alen[0] < 4) {
                reply_add_int(&r, MD_FS_PARAM_ERROR);
                break;
            }
            memcpy(&handle, ptr[0], 4);
            fd = handle_get(st, handle);
            reply_add_int(&r, (fd < 0) ? MD_FS_INVALID_FILE_HANDLE
                                       : (fsync(fd) == 0 ? MD_FS_NO_ERROR : fs_errno_to_md(errno)));
            break;
        }
        case FS_CCCI_OP_GET_VERSION: {
            static const char ver[] = "ReMeizu-ccci_fsd/2.0";
            reply_add_int(&r, MD_FS_NO_ERROR);
            reply_add(&r, ver, sizeof(ver));
            break;
        }
        default:
            /* Opcodes the vendor binary dispatches but whose semantics are not
             * needed by the NVRAM path (GETFOLDER, RESTORE, OTP_READ, ...).
             * Answering "not supported" is better than pretending success:
             * the modem then falls back to its built-in defaults instead of
             * believing a write landed. */
            FS_LOG("op 0x%x not implemented", req->op_id);
            reply_add_int(&r, MD_FS_NOT_SUPPORTED);
            break;
    }
    return reply_finish(&r);
}

/* ============================================================================
 * NVRAM directory bootstrap (mirrors the vendor daemon)
 * ============================================================================ */

static void ensure_dir(const char *path)
{
    struct stat stbuf;

    if (path == NULL) {
        return;
    }
    if (stat(path, &stbuf) == 0) {
        return;
    }
    if (mkdir(path, 0770) != 0 && errno != EEXIST) {
        FS_LOG("mkdir %s failed: %s", path, strerror(errno));
    }
}

#if defined(REMEIZU_FSD_TESTING)
#define FSD_TESTABLE
#else
#define FSD_TESTABLE static
#endif

FSD_TESTABLE void bootstrap_dirs(int md_id)
{
    ensure_dir("/data/nvram");
    ensure_dir("/data/nvram/md_cmn");
    switch (md_id) {
        case 0:
            ensure_dir("/data/nvram/md");
            ensure_dir("/protect_f/md");
            ensure_dir("/protect_s/md");
            break;
        case 1:
            ensure_dir("/data/nvram/md2");
            ensure_dir("/protect_f/md2");
            ensure_dir("/protect_s/md2");
            break;
        case 2:
            ensure_dir("/data/nvram/md3");
            ensure_dir("/protect_f/md3");
            ensure_dir("/protect_s/md3");
            ensure_dir("/data/md3");
            break;
        case 4:
            ensure_dir("/data/nvram/md5");
            ensure_dir("/protect_f/md5");
            ensure_dir("/protect_s/md5");
            break;
        default:
            FS_LOG("Invalid md sys id(%d)", md_id);
            break;
    }
}

static int fs_parse_md_id_str(const char *s, int *out)
{
    if (s == NULL || s[0] == '\0' || out == NULL) {
        return -1;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < INT_MIN || v > INT_MAX) {
        return -1;
    }
    if (v != 0 && v != 1 && v != 2 && v != 4) {
        return -1;
    }
    *out = (int)v;
    return 0;
}

int fs_parse_cli_args(int argc, char **argv, int *md_id_out, int *verbose_out, int *help_out)
{
    int md_id = 0;
    int verbose = 0;
    int help = 0;
    int md_seen = 0;

    if (md_id_out == NULL || verbose_out == NULL || help_out == NULL) {
        return -1;
    }
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (a == NULL) {
            return -1;
        }
        if (strcmp(a, "-v") == 0) {
            verbose = 1;
        } else if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) {
            help = 1;
        } else if (strcmp(a, "-m") == 0) {
            if (i + 1 >= argc || fs_parse_md_id_str(argv[i + 1], &md_id) != 0) {
                return -1;
            }
            md_seen = 1;
            i++;
        } else if (strncmp(a, "-m", 2) == 0 && a[2] != '\0') {
            if (fs_parse_md_id_str(a + 2, &md_id) != 0) {
                return -1;
            }
            md_seen = 1;
        } else if (a[0] == '-') {
            return -1;
        } else {
            if (md_seen || fs_parse_md_id_str(a, &md_id) != 0) {
                return -1;
            }
            md_seen = 1;
        }
    }
    *md_id_out = md_id;
    *verbose_out = verbose;
    *help_out = help;
    return 0;
}

#ifndef REMEIZU_FSD_NO_MAIN

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

/* Read exactly one packet from the char device. The CCCI char port delivers
 * whole packets per read(). */
static ssize_t read_packet(int fd, uint8_t *buf, size_t cap)
{
    for (;;) {
        ssize_t n = read(fd, buf, cap);
        if (n < 0) {
            if (errno == EINTR) {
                if (g_stop) {
                    return -1;
                }
                continue;
            }
            if (errno == EAGAIN) {
                usleep(10000);
                continue;
            }
            return -1;
        }
        return n;
    }
}

static int write_packet(int fd, const uint8_t *buf, size_t len)
{
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}

static const char *ccci_dev_for_md(int md_id)
{
    switch (md_id) {
        case 0:
            return "/dev/ccci_fs";
        case 1:
            return "/dev/ccci2_fs";
        case 2:
            return "/dev/ccci3_fs";
        case 4:
            return "/dev/ccci5_fs";
        default:
            return NULL;
    }
}

int main(int argc, char **argv)
{
    struct fs_sandbox sb;
    int md_id = 0;
    int verbose = 0;
    int help = 0;
    int fd;
    const char *dev;
    uint8_t *rx = NULL;
    uint8_t *tx = NULL;
    unsigned int smem_len = 0;

    if (fs_parse_cli_args(argc, argv, &md_id, &verbose, &help) != 0) {
        fprintf(stderr, "Usage: %s [-v] [-m <0|1|2|4>]\n", argv[0]);
        return 2;
    }
    if (help) {
        fprintf(stderr, "Usage: %s [-v] [-m <0|1|2|4>]\n", argv[0]);
        return 0;
    }
    dev = ccci_dev_for_md(md_id);
    if (dev == NULL) {
        fprintf(stderr, "remeizu_ccci_fsd: Invalid md sys id(%d)!\n", md_id);
        return 2;
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    fs_sandbox_defaults(&sb);
    if (fs_state_init(&g_state, &sb) != 0) {
        return 1;
    }
    g_state.verbose = verbose || (getenv("REMEIZU_FSD_VERBOSE") != NULL);
    bootstrap_dirs(md_id);

    fd = -1;
    int last_open_errno = ENOENT;
    for (int attempt = 0; attempt < 40 && !g_stop; attempt++) {
        fd = open(dev, O_RDWR | O_CLOEXEC);
        if (fd >= 0) {
            break;
        }
        last_open_errno = errno;
        if (attempt + 1 < 40) {
            usleep(250000);
        }
    }
    if (fd < 0) {
        fprintf(stderr, "remeizu_ccci_fsd: fail to open %s: %s\n", dev, strerror(last_open_errno));
        fs_state_fini(&g_state);
        return 1;
    }
    /* Vendor: 0x4b01 then 0x80044b02. Both optional. */
    if (ioctl(fd, CCCI_IOC_FS_LOCK, 0) != 0) {
        FS_LOG("CCCI_IOC_FS_LOCK unsupported: %s", strerror(errno));
    }
    if (ioctl(fd, CCCI_IOC_FS_GETBUF, &smem_len) != 0) {
        FS_LOG("CCCI_IOC_FS_GETBUF unsupported: %s", strerror(errno));
        smem_len = 0;
    }
    printf("remeizu_ccci_fsd: %s ready (md%d, buffer %u)\n", dev, md_id, smem_len);
    fflush(stdout);

    rx = malloc(FS_MAX_PACKET_SIZE);
    tx = malloc(FS_MAX_PACKET_SIZE);
    if (rx == NULL || tx == NULL) {
        fprintf(stderr, "remeizu_ccci_fsd: Main: [error]malloc buffer fail\n");
        free(rx);
        free(tx);
        fs_state_fini(&g_state);
        close(fd);
        return 1;
    }

    while (!g_stop) {
        ssize_t n = read_packet(fd, rx, FS_MAX_PACKET_SIZE);
        if (n < 0) {
            break;
        }
        if ((size_t)n < FS_PACKET_PREFIX_LEN) {
            continue;
        }
        struct fs_stream_pkt_hdr h;
        memcpy(&h, rx, sizeof(h));
        if (h.hdr.channel != CCCI_FS_RX_CH) {
            FS_LOG("dropping packet on channel %u", h.hdr.channel);
            continue;
        }
        size_t pkt_len = (size_t)n;
        if (h.hdr.data[1] != 0) {
            if (h.hdr.data[1] < FS_PACKET_PREFIX_LEN || h.hdr.data[1] > (uint32_t)n) {
                FS_LOG("Wrong packet data length: %u (read %zd)", h.hdr.data[1], n);
                continue;
            }
            pkt_len = h.hdr.data[1];
        }
        size_t pay_len = pkt_len - FS_PACKET_PREFIX_LEN;
        size_t out = fs_handle_request(&g_state, &h, rx + FS_PACKET_PREFIX_LEN, pay_len, tx,
                                       FS_MAX_PACKET_SIZE);
        if (out > 0) {
            if (write_packet(fd, tx, out) != 0) {
                FS_LOG("fail write fs stream: op_id=%x", h.op_id);
            }
        }
    }

    free(rx);
    free(tx);
    fs_state_fini(&g_state);
    close(fd);
    return 0;
}

#endif /* REMEIZU_FSD_NO_MAIN */
