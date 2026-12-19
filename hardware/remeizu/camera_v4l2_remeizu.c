/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * camera_v4l2_remeizu.c - Open-Source V4L2 Camera HAL3 (camera.remeizu_open.so)
 *
 * Clean-room open-source Linux 6.18 V4L2 / Media Controller Camera HAL
 * implementing Android camera_module_t v2.4 and camera3_device_t v3.2:
 *   - Enumerates /dev/media* entities and /dev/video* capture nodes (rear + front)
 *   - Copies contiguous NV12/NV21 to a single mapped YCbCr_420_888 output
 *   - Reports unavailable capture metadata separately from buffer delivery
 *   - Controls camera flash/torch via /sys/class/leds/ (flash / torch entries)
 */

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "remeizu_hal_abi.h"

/* ============================================================================
 * Minimal self-contained Android Camera HAL v2.4 / Camera3 v3.2 ABI
 * (binary-compatible with hardware/camera_common.h & hardware/camera3.h)
 * ============================================================================ */
#define CAMERA_HARDWARE_MODULE_ID       "camera"
#define CAMERA_MODULE_API_VERSION_2_4   HARDWARE_MODULE_API_VERSION(2, 4)
#define CAMERA_DEVICE_API_VERSION_3_2   HARDWARE_DEVICE_API_VERSION(3, 2)

#define CAMERA_FACING_BACK              0
#define CAMERA_FACING_FRONT             1
#define CAMERA_FACING_EXTERNAL          2

#define TORCH_MODE_STATUS_NOT_AVAILABLE 0
#define TORCH_MODE_STATUS_AVAILABLE_OFF 1
#define TORCH_MODE_STATUS_AVAILABLE_ON  2

#define HAL_PIXEL_FORMAT_YCrCb_420_SP            0x11
#define HAL_PIXEL_FORMAT_RAW16                   0x20
#define HAL_PIXEL_FORMAT_BLOB                    0x21
#define HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED  0x22
#define HAL_PIXEL_FORMAT_YCbCr_420_888           0x23
#define HAL_PIXEL_FORMAT_RAW10                   0x25

#define GRALLOC_USAGE_SW_WRITE_OFTEN             0x00000030U
#define GRALLOC_USAGE_PROTECTED                  0x00004000U

#define CAMERA3_STREAM_OUTPUT                    0
#define CAMERA3_STREAM_INPUT                     1
#define CAMERA3_STREAM_BIDIRECTIONAL             2

#define CAMERA3_BUFFER_STATUS_OK                 0
#define CAMERA3_BUFFER_STATUS_ERROR              1

#define CAMERA3_MSG_ERROR                        1
#define CAMERA3_MSG_SHUTTER                      2

#define CAMERA3_MSG_ERROR_DEVICE                 1
#define CAMERA3_MSG_ERROR_REQUEST                2
#define CAMERA3_MSG_ERROR_RESULT                 3
#define CAMERA3_MSG_ERROR_BUFFER                 4

#define CAMERA3_TEMPLATE_PREVIEW                 1
#define CAMERA3_TEMPLATE_STILL_CAPTURE           2
#define CAMERA3_TEMPLATE_VIDEO_RECORD            3
#define CAMERA3_TEMPLATE_VIDEO_SNAPSHOT          4
#define CAMERA3_TEMPLATE_ZERO_SHUTTER_LAG        5
#define CAMERA3_TEMPLATE_MANUAL                  6
#define CAMERA3_TEMPLATE_COUNT                   7

typedef struct camera_metadata camera_metadata_t;
typedef const struct native_handle *buffer_handle_t;
typedef int android_dataspace_t;

#include "camera_yuv_output.h"

typedef struct vendor_tag_ops {
    int         (*get_tag_count)(const struct vendor_tag_ops *v);
    void        (*get_all_tags)(const struct vendor_tag_ops *v, uint32_t *tag_array);
    const char *(*get_section_name)(const struct vendor_tag_ops *v, uint32_t tag);
    const char *(*get_tag_name)(const struct vendor_tag_ops *v, uint32_t tag);
    int         (*get_tag_type)(const struct vendor_tag_ops *v, uint32_t tag);
    void       *reserved[8];
} vendor_tag_ops_t;

typedef struct vendor_tag_query_ops vendor_tag_query_ops_t;

typedef struct camera_info {
    int facing;
    int orientation;
    uint32_t device_version;
    const camera_metadata_t *static_camera_characteristics;
    int resource_cost;
    char **conflicting_devices;
    size_t conflicting_devices_length;
} camera_info_t;

typedef struct camera_module_callbacks {
    void (*camera_device_status_change)(const struct camera_module_callbacks *,
                                        int camera_id, int new_status);
    void (*torch_mode_status_change)(const struct camera_module_callbacks *,
                                     const char *camera_id, int new_status);
} camera_module_callbacks_t;

typedef struct camera_stream_combination camera_stream_combination_t;

typedef struct camera_module {
    hw_module_t common;
    int (*get_number_of_cameras)(void);
    int (*get_camera_info)(int camera_id, struct camera_info *info);
    int (*set_callbacks)(const camera_module_callbacks_t *callbacks);
    void (*get_vendor_tag_ops)(vendor_tag_ops_t *ops);
    int (*open_legacy)(const struct hw_module_t *module, const char *id,
                       uint32_t halVersion, struct hw_device_t **device);
    int (*set_torch_mode)(const char *camera_id, bool enabled);
    int (*init)(void);
    int (*get_physical_camera_info)(int physical_camera_id,
                                    camera_metadata_t **static_metadata);
    int (*is_stream_combination_supported)(int camera_id,
                                           const camera_stream_combination_t *streams);
    void (*notify_device_state_change)(uint64_t deviceState);
    void *reserved[2];
} camera_module_t;

typedef struct camera3_stream {
    int stream_type;
    uint32_t width;
    uint32_t height;
    int format;
    uint32_t usage;
    uint32_t max_buffers;
    void *priv;
    android_dataspace_t data_space;
    int rotation;
    const char *physical_camera_id;
    void *reserved[6];
} camera3_stream_t;

typedef struct camera3_stream_configuration {
    uint32_t num_streams;
    camera3_stream_t **streams;
    uint32_t operation_mode;
    const camera_metadata_t *session_parameters;
} camera3_stream_configuration_t;

typedef struct camera3_stream_buffer {
    camera3_stream_t *stream;
    buffer_handle_t *buffer;
    int status;
    int acquire_fence;
    int release_fence;
} camera3_stream_buffer_t;

typedef struct camera3_stream_buffer_set {
    camera3_stream_t *stream;
    uint32_t num_buffers;
    buffer_handle_t **buffers;
} camera3_stream_buffer_set_t;

typedef struct camera3_error_msg {
    uint32_t frame_number;
    camera3_stream_t *error_stream;
    int error_code;
} camera3_error_msg_t;

typedef struct camera3_shutter_msg {
    uint32_t frame_number;
    uint64_t timestamp;
} camera3_shutter_msg_t;

typedef struct camera3_notify_msg {
    int type;
    union {
        camera3_error_msg_t error;
        camera3_shutter_msg_t shutter;
        uint8_t generic[32];
    } message;
} camera3_notify_msg_t;

typedef struct camera3_capture_request {
    uint32_t frame_number;
    const camera_metadata_t *settings;
    camera3_stream_buffer_t *input_buffer;
    uint32_t num_output_buffers;
    const camera3_stream_buffer_t *output_buffers;
    uint32_t num_physcam_settings;
    const char **physcam_id;
    const camera_metadata_t **physcam_settings;
} camera3_capture_request_t;

typedef struct camera3_capture_result {
    uint32_t frame_number;
    const camera_metadata_t *result;
    uint32_t num_output_buffers;
    const camera3_stream_buffer_t *output_buffers;
    const camera3_stream_buffer_t *input_buffer;
    uint32_t partial_result;
    uint32_t num_physcam_metadata;
    const char **physcam_ids;
    const camera_metadata_t **physcam_metadata;
} camera3_capture_result_t;

typedef struct camera3_callback_ops {
    void (*process_capture_result)(const struct camera3_callback_ops *,
                                   const camera3_capture_result_t *result);
    void (*notify)(const struct camera3_callback_ops *,
                   const camera3_notify_msg_t *msg);
    void *request_stream_buffers;
    void *return_stream_buffers;
} camera3_callback_ops_t;

struct camera3_device;

typedef struct camera3_device_ops {
    int (*initialize)(const struct camera3_device *,
                      const camera3_callback_ops_t *callback_ops);
    int (*configure_streams)(const struct camera3_device *,
                             camera3_stream_configuration_t *stream_list);
    int (*register_stream_buffers)(const struct camera3_device *,
                                   const camera3_stream_buffer_set_t *buffer_set);
    const camera_metadata_t *(*construct_default_request_settings)(
        const struct camera3_device *, int type);
    int (*process_capture_request)(const struct camera3_device *,
                                   camera3_capture_request_t *request);
    void (*get_metadata_vendor_tag_ops)(const struct camera3_device *,
                                        vendor_tag_query_ops_t *ops);
    void (*dump)(const struct camera3_device *, int fd);
    int (*flush)(const struct camera3_device *);
    void *signal_stream_flush;
    void *is_reconfiguration_required;
    void *reserved[6];
} camera3_device_ops_t;

typedef struct camera3_device {
    hw_device_t common;
    camera3_device_ops_t *ops;
    void *priv;
} camera3_device_t;

/*
 * Minimal binary-compatible Android camera_metadata_t header (56 bytes,
 * matching system/media/camera/src/camera_metadata.c v1 layout, 0 entries).
 */
struct camera_metadata {
    uint32_t size;
    uint32_t version;
    uint32_t flags;
    uint32_t entry_count;
    uint32_t entry_capacity;
    uint32_t entries_start;
    uint32_t data_count;
    uint32_t data_capacity;
    uint32_t data_start;
    uint32_t padding;
    uint64_t reserved[2];
};

static const struct camera_metadata g_empty_metadata = {
    .size           = sizeof(struct camera_metadata),
    .version        = 1U,
    .flags          = 1U, /* FLAG_SORTED */
    .entry_count    = 0U,
    .entry_capacity = 0U,
    .entries_start  = sizeof(struct camera_metadata),
    .data_count     = 0U,
    .data_capacity  = 0U,
    .data_start     = sizeof(struct camera_metadata),
};

/* ============================================================================
 * V4L2 Camera Descriptor, Ring Buffer, and Active Session State
 * ============================================================================ */
#define REMEIZU_MAX_CAMERAS      4
#define REMEIZU_V4L2_BUF_COUNT   4U
#define REMEIZU_DEFAULT_WIDTH    1280U
#define REMEIZU_DEFAULT_HEIGHT   720U

struct v4l2_camera_desc {
    char     dev_path[64];
    char     card_name[64];
    char     driver_name[64];
    char     flash_brightness_path[128];
    char     flash_max_path[128];
    int      facing;
    int      orientation;
    bool     is_mplane;
    bool     has_flash;
    uint32_t yuv_fourcc;
    uint32_t max_width;
    uint32_t max_height;
};

struct v4l2_mmap_buf {
    void  *start;
    size_t length;
    bool   queued;
};

struct remeizu_camera_device {
    camera3_device_t base;
    int camera_id;
    struct v4l2_camera_desc desc;

    pthread_mutex_t lock;
    const camera3_callback_ops_t *cb_ops;

    int v4l2_fd;
    enum v4l2_buf_type buf_type;
    uint32_t active_width;
    uint32_t active_height;
    uint32_t active_fourcc;
    bool streaming;
    uint32_t active_stride;
    bool have_settings;

    struct v4l2_mmap_buf bufs[REMEIZU_V4L2_BUF_COUNT];
    uint32_t num_bufs;

    camera3_stream_t *output;
    const struct camera_mapper *mapper;
    uint64_t frames_captured;
};

static pthread_mutex_t g_mod_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_enumerated = false;
static int g_num_cameras = 0;
static struct v4l2_camera_desc g_cameras[REMEIZU_MAX_CAMERAS];
static bool g_camera_open[REMEIZU_MAX_CAMERAS];
static bool g_torch_enabled[REMEIZU_MAX_CAMERAS];
static const camera_module_callbacks_t *g_mod_callbacks = NULL;

/* ============================================================================
 * Sysfs & Media/V4L2 Helper Utilities
 * ============================================================================ */
static int xioctl(int fd, unsigned long req, void *arg) {
    int rc;
    do {
        rc = ioctl(fd, req, arg);
    } while (rc < 0 && errno == EINTR);
    return rc;
}

static bool str_contains_ci(const char *haystack, const char *needle) {
    if (!haystack || !needle || !needle[0]) {
        return false;
    }
    size_t nlen = strlen(needle);
    for (const char *p = haystack; *p != '\0'; p++) {
        size_t i = 0;
        while (i < nlen && p[i] != '\0' &&
               tolower((unsigned char)p[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == nlen) {
            return true;
        }
    }
    return false;
}

static int sysfs_read_int(const char *path, int fallback) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) {
        return fallback;
    }
    char buf[32];
    ssize_t n = read(fd, buf, sizeof(buf) - 1U);
    close(fd);
    if (n <= 0) {
        return fallback;
    }
    buf[n] = '\0';
    return atoi(buf);
}

static int sysfs_write_int(const char *path, int val) {
    int fd = open(path, O_WRONLY);
    if (fd < 0) {
        return -errno;
    }
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%d\n", val);
    ssize_t n = write(fd, buf, (size_t)len);
    int saved = errno;
    close(fd);
    return (n == len) ? 0 : -saved;
}

static bool find_flash_led(char *brightness_path, size_t bp_sz,
                           char *max_path, size_t mp_sz) {
    DIR *dir = opendir("/sys/class/leds");
    if (!dir) {
        return false;
    }

    bool found = false;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (de->d_name[0] == '.') {
            continue;
        }
        if (!str_contains_ci(de->d_name, "flash") &&
            !str_contains_ci(de->d_name, "torch")) {
            continue;
        }
        int n = snprintf(brightness_path, bp_sz, "/sys/class/leds/%s/brightness", de->d_name);
        if (n < 0 || (size_t)n >= bp_sz) continue;
        n = snprintf(max_path, mp_sz, "/sys/class/leds/%s/max_brightness", de->d_name);
        if (n < 0 || (size_t)n >= mp_sz) continue;
        if (access(brightness_path, F_OK) == 0) {
            found = true;
            break;
        }
    }
    closedir(dir);
    return found;
}

static int set_flash_brightness(const struct v4l2_camera_desc *desc, bool enabled) {
    if (!desc->has_flash || desc->flash_brightness_path[0] == '\0') {
        return -ENOSYS;
    }
    int max_br = sysfs_read_int(desc->flash_max_path, 255);
    if (max_br <= 0) {
        max_br = 1;
    }
    int target = enabled ? ((max_br > 1) ? (max_br / 2) : 1) : 0;
    return sysfs_write_int(desc->flash_brightness_path, target);
}

/*
 * Probe /dev/media* entities to classify rear vs front sensors when a media
 * graph exposes camera sensor subdevs (e.g. MediaTek seninf/camsv on 6.18).
 */
static void probe_media_entities(bool *has_front_entity, bool *has_rear_entity) {
    *has_front_entity = false;
    *has_rear_entity = false;

    DIR *dir = opendir("/dev");
    if (!dir) {
        return;
    }
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (strncmp(de->d_name, "media", 5) != 0 || !isdigit((unsigned char)de->d_name[5])) {
            continue;
        }
        char mpath[64];
        int n = snprintf(mpath, sizeof(mpath), "/dev/%s", de->d_name);
        if (n < 0 || (size_t)n >= sizeof(mpath)) continue;
        int mfd = open(mpath, O_RDWR | O_CLOEXEC);
        if (mfd < 0) {
            continue;
        }

        struct media_entity_desc ent;
        memset(&ent, 0, sizeof(ent));
        ent.id = MEDIA_ENT_ID_FLAG_NEXT;
        while (xioctl(mfd, MEDIA_IOC_ENUM_ENTITIES, &ent) == 0) {
            if (ent.type == MEDIA_ENT_T_V4L2_SUBDEV_SENSOR) {
                if (str_contains_ci(ent.name, "front") || str_contains_ci(ent.name, "sub") ||
                    str_contains_ci(ent.name, "gc5")   || str_contains_ci(ent.name, "ov5670")) {
                    *has_front_entity = true;
                } else {
                    *has_rear_entity = true;
                }
            }
            ent.id |= MEDIA_ENT_ID_FLAG_NEXT;
        }
        close(mfd);
    }
    closedir(dir);
}

static bool probe_v4l2_node(const char *path, struct v4l2_camera_desc *out) {
    int fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }

    struct v4l2_capability cap;
    memset(&cap, 0, sizeof(cap));
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
        close(fd);
        return false;
    }

    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                        ? cap.device_caps
                        : cap.capabilities;
    bool cap_sp = (caps & V4L2_CAP_VIDEO_CAPTURE) != 0U;
    bool cap_mp = (caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) != 0U;
    if ((!cap_sp && !cap_mp) || (caps & V4L2_CAP_STREAMING) == 0U) {
        close(fd);
        return false;
    }

    /* Ignore memory-to-memory codec / ISP metadata nodes */
    if ((caps & (V4L2_CAP_VIDEO_M2M | V4L2_CAP_VIDEO_M2M_MPLANE)) != 0U) {
        close(fd);
        return false;
    }

    memset(out, 0, sizeof(*out));
    snprintf(out->dev_path, sizeof(out->dev_path), "%s", path);
    snprintf(out->card_name, sizeof(out->card_name), "%s", (const char *)cap.card);
    snprintf(out->driver_name, sizeof(out->driver_name), "%s", (const char *)cap.driver);
    out->is_mplane = cap_mp && !cap_sp;
    out->max_width = REMEIZU_DEFAULT_WIDTH;
    out->max_height = REMEIZU_DEFAULT_HEIGHT;

    enum v4l2_buf_type btype = out->is_mplane
                                   ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                                   : V4L2_BUF_TYPE_VIDEO_CAPTURE;

    struct v4l2_fmtdesc fmtd;
    memset(&fmtd, 0, sizeof(fmtd));
    fmtd.type = btype;
    while (xioctl(fd, VIDIOC_ENUM_FMT, &fmtd) == 0) {
        uint32_t pf = fmtd.pixelformat;
        /* The M-suffixed formats use separate V4L2 memory planes. */
        if (pf == V4L2_PIX_FMT_NV12 || pf == V4L2_PIX_FMT_NV21) {
            out->yuv_fourcc = pf;
        }

        struct v4l2_frmsizeenum fsz;
        memset(&fsz, 0, sizeof(fsz));
        fsz.pixel_format = pf;
        while (xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fsz) == 0) {
            if (fsz.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
                if (fsz.discrete.width > out->max_width) {
                    out->max_width = fsz.discrete.width;
                }
                if (fsz.discrete.height > out->max_height) {
                    out->max_height = fsz.discrete.height;
                }
            } else if (fsz.type == V4L2_FRMSIZE_TYPE_STEPWISE ||
                       fsz.type == V4L2_FRMSIZE_TYPE_CONTINUOUS) {
                if (fsz.stepwise.max_width > out->max_width) {
                    out->max_width = fsz.stepwise.max_width;
                }
                if (fsz.stepwise.max_height > out->max_height) {
                    out->max_height = fsz.stepwise.max_height;
                }
                break;
            }
            fsz.index++;
        }
        fmtd.index++;
    }

    if (str_contains_ci(out->card_name, "front") ||
        str_contains_ci(out->card_name, "sub") ||
        str_contains_ci(out->card_name, "selfie")) {
        out->facing = CAMERA_FACING_FRONT;
        out->orientation = 270;
    } else {
        out->facing = CAMERA_FACING_BACK;
        out->orientation = 90;
    }

    close(fd);
    return true;
}

static void enumerate_cameras_locked(void) {
    if (g_enumerated) {
        return;
    }

    bool has_front_ent = false;
    bool has_rear_ent = false;
    probe_media_entities(&has_front_ent, &has_rear_ent);
    (void)has_rear_ent;

    char flash_br[128] = {0};
    char flash_max[128] = {0};
    bool has_flash = find_flash_led(flash_br, sizeof(flash_br), flash_max, sizeof(flash_max));

    g_num_cameras = 0;
    for (int idx = 0; idx < 32 && g_num_cameras < REMEIZU_MAX_CAMERAS; idx++) {
        char path[64];
        snprintf(path, sizeof(path), "/dev/video%d", idx);
        struct v4l2_camera_desc desc;
        if (!probe_v4l2_node(path, &desc)) {
            continue;
        }
        /* Second camera defaults to front-facing if no explicit naming hint */
        if (g_num_cameras == 1 && desc.facing == CAMERA_FACING_BACK &&
            (has_front_ent || g_cameras[0].facing == CAMERA_FACING_BACK)) {
            desc.facing = CAMERA_FACING_FRONT;
            desc.orientation = 270;
        }
        if (desc.facing == CAMERA_FACING_BACK && has_flash) {
            desc.has_flash = true;
            snprintf(desc.flash_brightness_path, sizeof(desc.flash_brightness_path), "%s", flash_br);
            snprintf(desc.flash_max_path, sizeof(desc.flash_max_path), "%s", flash_max);
        }
        g_cameras[g_num_cameras++] = desc;
    }

    /* Ensure back camera is ID 0 if front was enumerated first */
    if (g_num_cameras >= 2 &&
        g_cameras[0].facing == CAMERA_FACING_FRONT &&
        g_cameras[1].facing == CAMERA_FACING_BACK) {
        struct v4l2_camera_desc tmp = g_cameras[0];
        g_cameras[0] = g_cameras[1];
        g_cameras[1] = tmp;
    }

    g_enumerated = true;
}

/* ============================================================================
 * V4L2 MMAP Streaming Lifecycle
 * ============================================================================ */
static void v4l2_stop_streaming_locked(struct remeizu_camera_device *cdev) {
    if (cdev->v4l2_fd < 0 || !cdev->buf_type) {
        return;
    }
    if (cdev->streaming) {
        enum v4l2_buf_type bt = cdev->buf_type;
        (void)xioctl(cdev->v4l2_fd, VIDIOC_STREAMOFF, &bt);
        cdev->streaming = false;
    }
    for (uint32_t i = 0; i < cdev->num_bufs; i++) {
        if (cdev->bufs[i].start && cdev->bufs[i].start != MAP_FAILED) {
            munmap(cdev->bufs[i].start, cdev->bufs[i].length);
        }
        cdev->bufs[i].start = NULL;
        cdev->bufs[i].length = 0;
        cdev->bufs[i].queued = false;
    }
    cdev->num_bufs = 0;

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 0;
    req.type = cdev->buf_type;
    req.memory = V4L2_MEMORY_MMAP;
    (void)xioctl(cdev->v4l2_fd, VIDIOC_REQBUFS, &req);
}

static int v4l2_start_streaming_locked(struct remeizu_camera_device *cdev,
                                       uint32_t width, uint32_t height, uint32_t fourcc) {
    v4l2_stop_streaming_locked(cdev);

    cdev->buf_type = cdev->desc.is_mplane
                         ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                         : V4L2_BUF_TYPE_VIDEO_CAPTURE;

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = cdev->buf_type;
    if (cdev->desc.is_mplane) {
        fmt.fmt.pix_mp.width = width;
        fmt.fmt.pix_mp.height = height;
        fmt.fmt.pix_mp.pixelformat = fourcc;
        fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
        fmt.fmt.pix_mp.num_planes = 1;
    } else {
        fmt.fmt.pix.width = width;
        fmt.fmt.pix.height = height;
        fmt.fmt.pix.pixelformat = fourcc;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
    }
    if (xioctl(cdev->v4l2_fd, VIDIOC_S_FMT, &fmt) < 0) {
        return -errno;
    }

    cdev->active_width = cdev->desc.is_mplane ? fmt.fmt.pix_mp.width : fmt.fmt.pix.width;
    cdev->active_height = cdev->desc.is_mplane ? fmt.fmt.pix_mp.height : fmt.fmt.pix.height;
    cdev->active_fourcc = cdev->desc.is_mplane ? fmt.fmt.pix_mp.pixelformat : fmt.fmt.pix.pixelformat;

    cdev->active_stride = cdev->desc.is_mplane ? fmt.fmt.pix_mp.plane_fmt[0].bytesperline
                                               : fmt.fmt.pix.bytesperline;
    if (cdev->active_width != width || cdev->active_height != height ||
        cdev->active_fourcc != fourcc || cdev->active_stride < width ||
        (cdev->desc.is_mplane && fmt.fmt.pix_mp.num_planes != 1)) {
        return -EINVAL;
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = REMEIZU_V4L2_BUF_COUNT;
    req.type = cdev->buf_type;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(cdev->v4l2_fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0U) {
        return -ENOMEM;
    }

    uint32_t nbufs = req.count > REMEIZU_V4L2_BUF_COUNT ? REMEIZU_V4L2_BUF_COUNT : req.count;
    for (uint32_t i = 0; i < nbufs; i++) {
        struct v4l2_buffer buf;
        struct v4l2_plane planes[VIDEO_MAX_PLANES];
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type = cdev->buf_type;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (cdev->desc.is_mplane) {
            buf.m.planes = planes;
            buf.length = 1;
        }
        int rc = xioctl(cdev->v4l2_fd, VIDIOC_QUERYBUF, &buf);
        if (rc < 0 || (cdev->desc.is_mplane && buf.length != 1)) {
            int err = rc < 0 ? -errno : -EINVAL;
            cdev->num_bufs = i;
            v4l2_stop_streaming_locked(cdev);
            return err;
        }

        uint32_t blen = cdev->desc.is_mplane ? planes[0].length : buf.length;
        if ((uint64_t)cdev->active_stride * (height + height / 2U) > blen) {
            cdev->num_bufs = i;
            v4l2_stop_streaming_locked(cdev);
            return -EINVAL;
        }
        off_t boff = cdev->desc.is_mplane ? (off_t)planes[0].m.mem_offset : (off_t)buf.m.offset;
        void *mapped = mmap(NULL, blen, PROT_READ | PROT_WRITE, MAP_SHARED, cdev->v4l2_fd, boff);
        if (mapped == MAP_FAILED) {
            int err = -errno;
            cdev->num_bufs = i;
            v4l2_stop_streaming_locked(cdev);
            return err;
        }
        cdev->bufs[i].start = mapped;
        cdev->bufs[i].length = blen;

        if (xioctl(cdev->v4l2_fd, VIDIOC_QBUF, &buf) < 0) {
            int err = -errno;
            cdev->num_bufs = i + 1U;
            v4l2_stop_streaming_locked(cdev);
            return err;
        }
        cdev->bufs[i].queued = true;
    }
    cdev->num_bufs = nbufs;

    enum v4l2_buf_type bt = cdev->buf_type;
    if (xioctl(cdev->v4l2_fd, VIDIOC_STREAMON, &bt) < 0) {
        int err = -errno;
        v4l2_stop_streaming_locked(cdev);
        return err;
    }
    cdev->streaming = true;
    return 0;
}

/* ============================================================================
 * Camera3 Device Operations
 * ============================================================================ */
static int cam3_initialize(const camera3_device_t *dev,
                           const camera3_callback_ops_t *callback_ops) {
    if (!dev || !dev->priv || !callback_ops || !callback_ops->notify ||
        !callback_ops->process_capture_result) {
        return -EINVAL;
    }
    struct remeizu_camera_device *cdev = (struct remeizu_camera_device *)dev->priv;
    pthread_mutex_lock(&cdev->lock);
    cdev->cb_ops = callback_ops;
    pthread_mutex_unlock(&cdev->lock);
    return 0;
}

static int cam3_configure_streams(const camera3_device_t *dev,
                                  camera3_stream_configuration_t *stream_list) {
    if (!dev || !dev->priv || !stream_list || stream_list->num_streams != 1 ||
        !stream_list->streams) return -EINVAL;
    camera3_stream_t *s = stream_list->streams[0];
    if (!s || s->stream_type != CAMERA3_STREAM_OUTPUT ||
        s->format != HAL_PIXEL_FORMAT_YCbCr_420_888 || (s->usage & GRALLOC_USAGE_PROTECTED) ||
        !s->width || !s->height || ((s->width | s->height) & 1U) ||
        s->width > INT_MAX || s->height > INT_MAX) return -EINVAL;

    struct remeizu_camera_device *cdev = dev->priv;
    pthread_mutex_lock(&cdev->lock);
    if (!cdev->cb_ops) {
        pthread_mutex_unlock(&cdev->lock);
        return -ENOSYS;
    }
    if (!cdev->mapper) {
        pthread_once(&mapper_once, load_camera_mapper);
        if (native_mapper.create) cdev->mapper = &native_mapper;
    }
    if (!cdev->mapper || (cdev->desc.yuv_fourcc != V4L2_PIX_FMT_NV12 &&
                          cdev->desc.yuv_fourcc != V4L2_PIX_FMT_NV21)) {
        pthread_mutex_unlock(&cdev->lock);
        return -EINVAL;
    }

    cdev->output = NULL;
    cdev->have_settings = false;
    int rc = v4l2_start_streaming_locked(cdev, s->width, s->height, cdev->desc.yuv_fourcc);
    if (!rc) {
        s->usage = GRALLOC_USAGE_SW_WRITE_OFTEN;
        s->max_buffers = cdev->num_bufs;
        s->priv = cdev;
        cdev->output = s;
    }
    pthread_mutex_unlock(&cdev->lock);
    return rc;
}

static const camera_metadata_t *cam3_construct_default_request_settings(
    const camera3_device_t *dev, int type) {
    (void)dev;
    if (type < CAMERA3_TEMPLATE_PREVIEW || type >= CAMERA3_TEMPLATE_COUNT) {
        return NULL;
    }
    return &g_empty_metadata;
}

static bool wait_readable(int fd) {
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    return poll(&pfd, 1, 100) == 1 && (pfd.revents & POLLIN) &&
           !(pfd.revents & (POLLERR | POLLHUP | POLLNVAL));
}

static bool capture_yuv_locked(struct remeizu_camera_device *cdev,
                               camera3_stream_buffer_t *out, uint64_t *timestamp) {
    /* Until the fence signals, hand it back as the release fence on failure. */
    if (out->release_fence >= 0) {
        if (!wait_readable(out->release_fence)) return false;
        close(out->release_fence);
        out->release_fence = -1;
    }
    if (!wait_readable(cdev->v4l2_fd)) return false;

    struct v4l2_plane plane = {0};
    struct v4l2_buffer buf = { .type = cdev->buf_type, .memory = V4L2_MEMORY_MMAP };
    if (cdev->desc.is_mplane) {
        buf.m.planes = &plane;
        buf.length = 1;
    }
    if (xioctl(cdev->v4l2_fd, VIDIOC_DQBUF, &buf) < 0) return false;
    if (buf.index >= cdev->num_bufs || !cdev->bufs[buf.index].queued ||
        (cdev->desc.is_mplane && buf.length != 1)) {
        v4l2_stop_streaming_locked(cdev);
        return false;
    }

    struct v4l2_mmap_buf *mapped = &cdev->bufs[buf.index];
    mapped->queued = false;
    size_t used = cdev->desc.is_mplane ? plane.bytesused : buf.bytesused;
    size_t offset = cdev->desc.is_mplane ? plane.data_offset : 0;
    bool ok = false;
    if (!(buf.flags & V4L2_BUF_FLAG_ERROR) && mapped->start && mapped->start != MAP_FAILED &&
        used <= mapped->length && offset < used && buf.timestamp.tv_sec >= 0 &&
        buf.timestamp.tv_usec >= 0 && buf.timestamp.tv_usec < 1000000 &&
        (buf.timestamp.tv_sec || buf.timestamp.tv_usec)) {
        *timestamp = (uint64_t)buf.timestamp.tv_sec * 1000000000ULL +
                     (uint64_t)buf.timestamp.tv_usec * 1000ULL;
        ok = camera_write_yuv(cdev->mapper, *out->buffer, cdev->active_width,
                              cdev->active_height, cdev->active_fourcc, cdev->active_stride,
                              (const uint8_t *)mapped->start + offset, used - offset);
    }
    /* The driver may overwrite the MMAP region immediately after QBUF. */
    if (xioctl(cdev->v4l2_fd, VIDIOC_QBUF, &buf) < 0) {
        v4l2_stop_streaming_locked(cdev);
        return false;
    }
    mapped->queued = true;
    return ok;
}

static int cam3_process_capture_request(const camera3_device_t *dev,
                                        camera3_capture_request_t *request) {
    if (!dev || !dev->priv || !request || request->input_buffer ||
        request->num_output_buffers != 1 || !request->output_buffers) return -EINVAL;

    struct remeizu_camera_device *cdev = dev->priv;
    pthread_mutex_lock(&cdev->lock);
    const camera3_callback_ops_t *cb = cdev->cb_ops;
    if (!cb || !cdev->output || !cdev->streaming) {
        pthread_mutex_unlock(&cdev->lock);
        return -ENOSYS;
    }
    camera3_stream_buffer_t out = request->output_buffers[0];
    if ((!request->settings && !cdev->have_settings) || out.stream != cdev->output ||
        out.stream->width != cdev->active_width || out.stream->height != cdev->active_height ||
        out.stream->format != HAL_PIXEL_FORMAT_YCbCr_420_888 ||
        out.stream->stream_type != CAMERA3_STREAM_OUTPUT ||
        (out.stream->usage & GRALLOC_USAGE_PROTECTED) ||
        out.status != CAMERA3_BUFFER_STATUS_OK || !out.buffer || !*out.buffer ||
        out.acquire_fence < -1) {
        /* Rejected requests and all their fences still belong to the caller. */
        pthread_mutex_unlock(&cdev->lock);
        return -EINVAL;
    }
    cdev->have_settings = true;
    out.release_fence = out.acquire_fence;
    out.acquire_fence = -1;
    uint64_t timestamp = 0;
    bool copied = capture_yuv_locked(cdev, &out, &timestamp);
    out.status = copied ? CAMERA3_BUFFER_STATUS_OK : CAMERA3_BUFFER_STATUS_ERROR;
    if (copied) {
        cdev->frames_captured++;
        const camera3_notify_msg_t shutter = {
            .type = CAMERA3_MSG_SHUTTER,
            .message.shutter = { .frame_number = request->frame_number, .timestamp = timestamp },
        };
        cb->notify(cb, &shutter);
    }

    /* Even with valid pixels, no sensor result metadata is available yet. */
    const camera3_notify_msg_t error = {
        .type = CAMERA3_MSG_ERROR,
        .message.error = {
            .frame_number = request->frame_number,
            .error_code = copied ? CAMERA3_MSG_ERROR_RESULT : CAMERA3_MSG_ERROR_REQUEST,
        },
    };
    cb->notify(cb, &error);
    const camera3_capture_result_t result = {
        .frame_number = request->frame_number,
        .num_output_buffers = 1,
        .output_buffers = &out,
    };
    cb->process_capture_result(cb, &result);
    pthread_mutex_unlock(&cdev->lock);
    return 0;
}

static void cam3_dump(const camera3_device_t *dev, int fd) {
    if (!dev || !dev->priv || fd < 0) {
        return;
    }
    struct remeizu_camera_device *cdev = (struct remeizu_camera_device *)dev->priv;
    dprintf(fd, "ReMeizu V4L2 Camera %d (%s): %ux%u fourcc=0x%08x streaming=%d frames=%llu\n",
            cdev->camera_id, cdev->desc.dev_path,
            cdev->active_width, cdev->active_height, cdev->active_fourcc,
            cdev->streaming ? 1 : 0, (unsigned long long)cdev->frames_captured);
}

static int cam3_flush(const camera3_device_t *dev) {
    if (!dev || !dev->priv) {
        return -EINVAL;
    }
    struct remeizu_camera_device *cdev = (struct remeizu_camera_device *)dev->priv;
    pthread_mutex_lock(&cdev->lock);
    /* Requests are synchronous under this lock. Stop and discard queued
     * frames now, then restart from the last negotiated configuration. */
    int rc = 0;
    if (cdev->output) {
        rc = v4l2_start_streaming_locked(cdev, cdev->output->width, cdev->output->height,
                                         cdev->desc.yuv_fourcc);
    }
    pthread_mutex_unlock(&cdev->lock);
    return rc;
}

static camera3_device_ops_t g_camera3_ops = {
    .initialize                         = cam3_initialize,
    .configure_streams                  = cam3_configure_streams,
    .register_stream_buffers            = NULL,
    .construct_default_request_settings = cam3_construct_default_request_settings,
    .process_capture_request            = cam3_process_capture_request,
    .get_metadata_vendor_tag_ops        = NULL,
    .dump                               = cam3_dump,
    .flush                              = cam3_flush,
};

static int cam3_close(hw_device_t *device) {
    if (!device) {
        return -EINVAL;
    }
    struct remeizu_camera_device *cdev = (struct remeizu_camera_device *)device;
    int cid = cdev->camera_id;
    bool notify_torch = false;
    const camera_module_callbacks_t *cb = NULL;

    pthread_mutex_lock(&cdev->lock);
    v4l2_stop_streaming_locked(cdev);
    if (cdev->v4l2_fd >= 0) {
        close(cdev->v4l2_fd);
        cdev->v4l2_fd = -1;
    }
    pthread_mutex_unlock(&cdev->lock);
    pthread_mutex_destroy(&cdev->lock);

    pthread_mutex_lock(&g_mod_lock);
    if (cid >= 0 && cid < g_num_cameras) {
        g_camera_open[cid] = false;
        if (g_cameras[cid].has_flash) {
            notify_torch = true;
            cb = g_mod_callbacks;
        }
    }
    pthread_mutex_unlock(&g_mod_lock);

    if (notify_torch && cb && cb->torch_mode_status_change) {
        char id_str[16];
        snprintf(id_str, sizeof(id_str), "%d", cid);
        cb->torch_mode_status_change(cb, id_str, TORCH_MODE_STATUS_AVAILABLE_OFF);
    }

    free(cdev);
    return 0;
}

/* ============================================================================
 * Camera Module v2.4 Methods
 * ============================================================================ */
static int cam_mod_init(void) {
    pthread_mutex_lock(&g_mod_lock);
    enumerate_cameras_locked();
    pthread_mutex_unlock(&g_mod_lock);
    return 0;
}

static int cam_mod_get_number_of_cameras(void) {
    pthread_mutex_lock(&g_mod_lock);
    enumerate_cameras_locked();
    int n = g_num_cameras;
    pthread_mutex_unlock(&g_mod_lock);
    return n;
}

static int cam_mod_get_camera_info(int camera_id, struct camera_info *info) {
    if (!info) {
        return -EINVAL;
    }
    pthread_mutex_lock(&g_mod_lock);
    enumerate_cameras_locked();
    if (camera_id < 0 || camera_id >= g_num_cameras) {
        pthread_mutex_unlock(&g_mod_lock);
        return -EINVAL;
    }

    memset(info, 0, sizeof(*info));
    info->facing = g_cameras[camera_id].facing;
    info->orientation = g_cameras[camera_id].orientation;
    info->device_version = CAMERA_DEVICE_API_VERSION_3_2;
    info->static_camera_characteristics = &g_empty_metadata;
    info->resource_cost = 100;
    info->conflicting_devices = NULL;
    info->conflicting_devices_length = 0;

    pthread_mutex_unlock(&g_mod_lock);
    return 0;
}

static int cam_mod_set_callbacks(const camera_module_callbacks_t *callbacks) {
    if (!callbacks) {
        return -EINVAL;
    }
    pthread_mutex_lock(&g_mod_lock);
    g_mod_callbacks = callbacks;
    pthread_mutex_unlock(&g_mod_lock);
    return 0;
}

static void cam_mod_get_vendor_tag_ops(vendor_tag_ops_t *ops) {
    (void)ops;
}

static int cam_mod_open_legacy(const hw_module_t *module, const char *id,
                               uint32_t halVersion, hw_device_t **device) {
    (void)module;
    (void)id;
    (void)halVersion;
    (void)device;
    return -ENOSYS;
}

static int cam_mod_set_torch_mode(const char *camera_id, bool enabled) {
    if (!camera_id || !isdigit((unsigned char)camera_id[0])) {
        return -EINVAL;
    }
    int cid = atoi(camera_id);

    pthread_mutex_lock(&g_mod_lock);
    enumerate_cameras_locked();
    if (cid < 0 || cid >= g_num_cameras) {
        pthread_mutex_unlock(&g_mod_lock);
        return -EINVAL;
    }
    if (!g_cameras[cid].has_flash) {
        pthread_mutex_unlock(&g_mod_lock);
        return -ENOSYS;
    }
    if (g_camera_open[cid]) {
        pthread_mutex_unlock(&g_mod_lock);
        return -EBUSY;
    }

    int rc = set_flash_brightness(&g_cameras[cid], enabled);
    const camera_module_callbacks_t *cb = g_mod_callbacks;
    if (rc == 0) {
        g_torch_enabled[cid] = enabled;
    }
    pthread_mutex_unlock(&g_mod_lock);

    if (rc == 0 && cb && cb->torch_mode_status_change) {
        cb->torch_mode_status_change(cb, camera_id,
                                     enabled ? TORCH_MODE_STATUS_AVAILABLE_ON
                                             : TORCH_MODE_STATUS_AVAILABLE_OFF);
    }
    return rc;
}

static int cam_mod_open(const hw_module_t *module, const char *name, hw_device_t **device) {
    if (!module || !name || !device || !isdigit((unsigned char)name[0])) {
        return -EINVAL;
    }
    int cid = atoi(name);

    pthread_mutex_lock(&g_mod_lock);
    enumerate_cameras_locked();
    if (cid < 0 || cid >= g_num_cameras) {
        pthread_mutex_unlock(&g_mod_lock);
        return -EINVAL;
    }
    if (g_camera_open[cid]) {
        pthread_mutex_unlock(&g_mod_lock);
        return -EBUSY;
    }

    int fd = open(g_cameras[cid].dev_path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        pthread_mutex_unlock(&g_mod_lock);
        return -ENODEV;
    }

    struct remeizu_camera_device *cdev = calloc(1, sizeof(*cdev));
    if (!cdev) {
        close(fd);
        pthread_mutex_unlock(&g_mod_lock);
        return -ENOMEM;
    }

    pthread_mutex_init(&cdev->lock, NULL);
    cdev->camera_id = cid;
    cdev->desc = g_cameras[cid];
    cdev->v4l2_fd = fd;

    cdev->base.common.tag     = HARDWARE_DEVICE_TAG;
    cdev->base.common.version = CAMERA_DEVICE_API_VERSION_3_2;
    cdev->base.common.module  = (hw_module_t *)module;
    cdev->base.common.close   = cam3_close;
    cdev->base.ops            = &g_camera3_ops;
    cdev->base.priv           = cdev;

    bool notify_torch = false;
    const camera_module_callbacks_t *cb = g_mod_callbacks;
    if (g_cameras[cid].has_flash) {
        if (g_torch_enabled[cid]) {
            (void)set_flash_brightness(&g_cameras[cid], false);
            g_torch_enabled[cid] = false;
        }
        notify_torch = true;
    }
    g_camera_open[cid] = true;
    pthread_mutex_unlock(&g_mod_lock);

    if (notify_torch && cb && cb->torch_mode_status_change) {
        cb->torch_mode_status_change(cb, name, TORCH_MODE_STATUS_NOT_AVAILABLE);
    }

    *device = &cdev->base.common;
    return 0;
}

static struct hw_module_methods_t g_cam_module_methods = {
    .open = cam_mod_open,
};

__attribute__((visibility("default")))
camera_module_t HAL_MODULE_INFO_SYM = {
    .common = {
        .tag                = HARDWARE_MODULE_TAG,
        .module_api_version = CAMERA_MODULE_API_VERSION_2_4,
        .hal_api_version    = HARDWARE_HAL_API_VERSION,
        .id                 = CAMERA_HARDWARE_MODULE_ID,
        .name               = "ReMeizu Open-Source V4L2 Camera HAL3",
        .author             = "ReMeizu Open Source Project",
        .methods            = &g_cam_module_methods,
    },
    .get_number_of_cameras = cam_mod_get_number_of_cameras,
    .get_camera_info       = cam_mod_get_camera_info,
    .set_callbacks         = cam_mod_set_callbacks,
    .get_vendor_tag_ops    = cam_mod_get_vendor_tag_ops,
    .open_legacy           = cam_mod_open_legacy,
    .set_torch_mode        = cam_mod_set_torch_mode,
    .init                  = cam_mod_init,
};
