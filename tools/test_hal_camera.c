/* SPDX-License-Identifier: Apache-2.0
 * Run the camera3 callbacks against byte fixtures. No camera device required.
 * cc -pthread tools/test_hal_camera.c -ldl -o "$TMPDIR/test_hal_camera"
 */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

enum failure {
    NONE, FORMAT, DQ, SHORT, OVERSIZE, BAD_FLAG, INDEX, REQUEUE,
    IMPORT, LOCK, UNLOCK, ALIAS, STRIDE, OFFSET, TIMESTAMP, SMALL_MAP, PLANES,
};
static enum failure fail;
static int video[2], dequeued, maps, locked, unmaps, callbacks, shutter, error;
static int release_fd, status;
static unsigned char src[40], dst[48];
static unsigned int frame;

static void *test_map(void *addr, size_t len, int prot, int flags, int fd, off_t off) {
    assert(!addr && len == sizeof(src) && prot && flags && fd == video[0] && off == 0);
    return src;
}

static int test_unmap(void *addr, size_t len) {
    assert(addr == src && len == sizeof(src));
    return 0;
}

static int test_ioctl(int fd, unsigned long op, void *arg) {
    assert(fd == video[0]);
    struct v4l2_buffer *b = arg;
    switch (op) {
    case VIDIOC_S_FMT: {
        struct v4l2_format *f = arg;
        if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            f->fmt.pix_mp.plane_fmt[0].bytesperline = 6;
        } else {
            f->fmt.pix.bytesperline = 6;
            if (fail == FORMAT) f->fmt.pix.width++;
        }
        break;
    }
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *req = arg;
        if (req->count) req->count = 1;
        break;
    }
    case VIDIOC_QUERYBUF:
        if (b->m.planes) b->m.planes[0].length = sizeof(src);
        else b->length = (fail == SMALL_MAP) ? 35 : sizeof(src);
        break;
    case VIDIOC_STREAMOFF:
    case VIDIOC_STREAMON:
        break;
    case VIDIOC_DQBUF:
        if (fail == DQ) {
            errno = EAGAIN;
            return -1;
        }
        dequeued++;
        b->index = (fail == INDEX) ? 1 : 0;
        b->flags = (fail == BAD_FLAG) ? V4L2_BUF_FLAG_ERROR : 0;
        b->timestamp.tv_sec = (fail == TIMESTAMP) ? 0 : 7;
        if (b->m.planes) {
            b->m.planes[0].bytesused = sizeof(src);
            b->m.planes[0].data_offset = (fail == OFFSET) ? 41 : 4;
        } else {
            b->bytesused = fail == SHORT ? 35 : fail == OVERSIZE ? 41 : 36;
        }
        break;
    case VIDIOC_QBUF:
        assert(!locked && maps == unmaps);
        memset(src, 0xee, sizeof(src)); /* The driver immediately reuses it. */
        if (fail == REQUEUE) {
            errno = EIO;
            return -1;
        }
        break;
    default:
        assert(!"unexpected ioctl");
    }
    return 0;
}

#define ioctl(fd, op, arg) test_ioctl(fd, op, arg)
#define mmap test_map
#define munmap test_unmap
#include "../hardware/remeizu/camera_v4l2_remeizu.c"
#undef ioctl
#undef mmap
#undef munmap

static int interleaved;
static buffer_handle_t handle = (buffer_handle_t)dst;
static int test_create(const AHardwareBuffer_Desc *d, buffer_handle_t h, int32_t method,
                       AHardwareBuffer **buffer) {
    assert(h == handle && d->width == 4 && d->height == 4 && method == 3);
    assert(d->layers == 1 && d->format == HAL_PIXEL_FORMAT_YCbCr_420_888);
    assert(d->usage == GRALLOC_USAGE_SW_WRITE_OFTEN);
    if (fail == IMPORT) return -EINVAL;
    *buffer = (AHardwareBuffer *)dst;
    maps++;
    return 0;
}

static int test_lock(AHardwareBuffer *b, uint64_t usage, int32_t fence, const ARect *rect,
                     AHardwareBuffer_Planes *out) {
    assert(b == (AHardwareBuffer *)dst && usage == GRALLOC_USAGE_SW_WRITE_OFTEN);
    assert(fence == -1 && !rect && !locked);
    if (fail == LOCK) return -EIO;
    locked++;
    out->planeCount = (fail == PLANES) ? 2 : 3;
    out->planes[0] = (AHardwareBuffer_Plane){dst, 1, fail == STRIDE ? 3 : 6};
    out->planes[1] = (AHardwareBuffer_Plane){dst + 24, interleaved ? 2 : 1, 6};
    out->planes[2] = (AHardwareBuffer_Plane){dst + (interleaved ? 25 : 36),
                                            interleaved ? 2 : 1, 6};
    if (fail == ALIAS) out->planes[2].data = dst;
    return 0;
}

static int test_unlock(AHardwareBuffer *b, int32_t *fence) {
    assert(b == (AHardwareBuffer *)dst && !fence && locked == 1);
    locked--;
    return fail == UNLOCK ? -EIO : 0;
}

static void test_release(AHardwareBuffer *b) {
    assert(b == (AHardwareBuffer *)dst && !locked);
    unmaps++;
}

static void notify(const camera3_callback_ops_t *cb, const camera3_notify_msg_t *msg) {
    assert(cb && callbacks == 0);
    if (msg->type == CAMERA3_MSG_SHUTTER) {
        assert(!shutter && !error && msg->message.shutter.frame_number == frame);
        assert(msg->message.shutter.timestamp == 7000000000ULL);
        shutter++;
    } else {
        assert(msg->type == CAMERA3_MSG_ERROR && !error);
        assert(msg->message.error.frame_number == frame);
        error = msg->message.error.error_code;
    }
}

static void result(const camera3_callback_ops_t *cb, const camera3_capture_result_t *r) {
    assert(cb && r->frame_number == frame && !r->result && !r->partial_result);
    assert(r->num_output_buffers == 1 && r->output_buffers->buffer == &handle);
    assert(r->output_buffers->acquire_fence == -1);
    release_fd = r->output_buffers->release_fence;
    status = r->output_buffers->status;
    callbacks++;
}

static void run_request(camera3_device_t *dev, camera3_capture_request_t *r, int success) {
    struct remeizu_camera_device *c = dev->priv;
    unsigned long long before = c->frames_captured;
    r->frame_number = ++frame;
    shutter = error = callbacks = 0;
    memset(dst, 0xcc, sizeof(dst));
    for (size_t i = 0; i < sizeof(src); i++) src[i] = (unsigned char)i;
    assert(dev->ops->process_capture_request(dev, r) == 0);
    assert(callbacks == 1 && !locked && maps == unmaps);
    assert(c->frames_captured == before + success);
    assert(shutter == success);
    assert(status == (success ? CAMERA3_BUFFER_STATUS_OK : CAMERA3_BUFFER_STATUS_ERROR));
    assert(error == (success ? CAMERA3_MSG_ERROR_RESULT : CAMERA3_MSG_ERROR_REQUEST));
    if (!success && fail != UNLOCK && fail != REQUEUE) {
        for (size_t i = 0; i < sizeof(dst); i++) assert(dst[i] == 0xcc);
    }
}

static void check_copy(unsigned offset, int nv21) {
    unsigned char expected[sizeof(dst)];
    memset(expected, 0xcc, sizeof(expected));
    for (unsigned y = 0; y < 4; y++)
        for (unsigned x = 0; x < 4; x++)
            expected[y * 6 + x] = offset + y * 6 + x;
    for (unsigned y = 0; y < 2; y++) {
        for (unsigned x = 0; x < 2; x++) {
            unsigned uv = offset + 24 + y * 6 + x * 2;
            expected[24 + y * 6 + x * (1 + interleaved)] = uv + nv21;
            expected[(interleaved ? 25 : 36) + y * 6 + x * (1 + interleaved)] = uv + 1 - nv21;
        }
    }
    assert(!memcmp(expected, dst, sizeof(dst)));
}

int main(void) {
    assert(pipe(video) == 0 && write(video[1], "v", 1) == 1);
    const struct camera_mapper mapper = {test_create, test_lock, test_unlock, test_release};
    const camera3_callback_ops_t cb = { .notify = notify, .process_capture_result = result };
    struct remeizu_camera_device c = {
        .v4l2_fd = video[0], .mapper = &mapper, .lock = PTHREAD_MUTEX_INITIALIZER,
        .desc.yuv_fourcc = V4L2_PIX_FMT_NV12,
    };
    camera3_device_t d = { .priv = &c, .ops = &g_camera3_ops };
    camera3_stream_t s = {.width = 4, .height = 4, .format = HAL_PIXEL_FORMAT_BLOB};
    camera3_stream_t *stream = &s;
    camera3_stream_configuration_t cfg = {.num_streams = 1, .streams = &stream};
    camera3_stream_buffer_t out = {
        .stream = &s, .buffer = &handle, .acquire_fence = -1, .release_fence = -1,
    };
    camera3_capture_request_t r = {.num_output_buffers = 1, .output_buffers = &out};
    assert(d.ops->initialize(&d, &cb) == 0);
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL);
    s.format = HAL_PIXEL_FORMAT_YCbCr_420_888;
    s.usage = GRALLOC_USAGE_PROTECTED;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL);
    s.usage = 0;
    cfg.num_streams = 2;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL);
    cfg.num_streams = 1;
    s.stream_type = CAMERA3_STREAM_BIDIRECTIONAL;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL);
    s.stream_type = CAMERA3_STREAM_OUTPUT;
    c.desc.yuv_fourcc = V4L2_PIX_FMT_NV12M;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL);
    c.desc.yuv_fourcc = V4L2_PIX_FMT_NV12;
    fail = FORMAT;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL && !c.streaming);
    fail = SMALL_MAP;
    assert(d.ops->configure_streams(&d, &cfg) == -EINVAL && !c.streaming);
    fail = NONE;
    assert(d.ops->configure_streams(&d, &cfg) == 0);
    int fence[2];
    assert(pipe(fence) == 0);
    out.acquire_fence = fence[0];
    assert(d.ops->process_capture_request(&d, &r) == -EINVAL);
    r.settings = &g_empty_metadata;
    r.num_output_buffers = 5;
    assert(d.ops->process_capture_request(&d, &r) == -EINVAL);
    r.num_output_buffers = 1;
    r.input_buffer = &out;
    assert(d.ops->process_capture_request(&d, &r) == -EINVAL);
    r.input_buffer = NULL;
    camera3_stream_t unconfigured = s;
    out.stream = &unconfigured;
    assert(d.ops->process_capture_request(&d, &r) == -EINVAL);
    out.stream = &s;
    out.buffer = NULL;
    assert(d.ops->process_capture_request(&d, &r) == -EINVAL);
    out.buffer = &handle;
    assert(!callbacks && !dequeued && fcntl(fence[0], F_GETFD) >= 0);
    run_request(&d, &r, 0);
    assert(release_fd == fence[0] && !dequeued && fcntl(fence[0], F_GETFD) >= 0);
    assert(write(fence[1], "x", 1) == 1);
    run_request(&d, &r, 1);
    assert(release_fd == -1 && fcntl(fence[0], F_GETFD) == -1 && errno == EBADF);
    close(fence[1]);
    out.acquire_fence = -1;
    check_copy(0, 0);
    r.settings = NULL;
    const enum failure errors[] = {DQ, SHORT, OVERSIZE, BAD_FLAG, TIMESTAMP, IMPORT,
                                   LOCK, UNLOCK, ALIAS, STRIDE, PLANES, INDEX, REQUEUE};
    for (size_t i = 0; i < sizeof(errors) / sizeof(*errors); i++) {
        fail = errors[i];
        run_request(&d, &r, 0);
        fail = NONE;
        if (!c.streaming) assert(d.ops->flush(&d) == 0);
    }
    c.desc.is_mplane = true;
    c.desc.yuv_fourcc = V4L2_PIX_FMT_NV21;
    assert(d.ops->configure_streams(&d, &cfg) == 0);
    r.settings = &g_empty_metadata;
    interleaved = 1;
    fail = OFFSET;
    run_request(&d, &r, 0);
    fail = NONE;
    run_request(&d, &r, 1);
    check_copy(4, 1);
    assert(c.frames_captured == 2 && !locked && maps == unmaps);
    v4l2_stop_streaming_locked(&c);
    pthread_mutex_destroy(&c.lock);
    close(video[0]);
    close(video[1]);
    puts("PASS camera3 YUV transfer, bounds, fences, callbacks and failure handling");
    return 0;
}
