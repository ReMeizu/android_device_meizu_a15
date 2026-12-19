/* SPDX-License-Identifier: Apache-2.0 */
#ifndef REMEIZU_CAMERA_YUV_OUTPUT_H
#define REMEIZU_CAMERA_YUV_OUTPUT_H

#include <dlfcn.h>
#include <limits.h>
#include <stdint.h>
#include <string.h>

#if __has_include(<android/hardware_buffer.h>)
#include <android/hardware_buffer.h>
#else
/* Standalone host build and vendor builds without nativewindow headers. */
typedef struct AHardwareBuffer AHardwareBuffer;
typedef struct ARect ARect;
typedef struct {
    uint32_t width, height, layers, format;
    uint64_t usage;
    uint32_t stride, rfu0;
    uint64_t rfu1;
} AHardwareBuffer_Desc;
typedef struct {
    void *data;
    uint32_t pixelStride, rowStride;
} AHardwareBuffer_Plane;
typedef struct {
    uint32_t planeCount;
    AHardwareBuffer_Plane planes[4];
} AHardwareBuffer_Planes;
#endif

/* The VNDK createFromHandle entry point is not part of the public NDK.
 * Only import a clone. Never assume a native_handle is a linear dma-buf. */
struct camera_mapper {
    int (*create)(const AHardwareBuffer_Desc *, buffer_handle_t, int32_t, AHardwareBuffer **);
    int (*lock)(AHardwareBuffer *, uint64_t, int32_t, const ARect *, AHardwareBuffer_Planes *);
    int (*unlock)(AHardwareBuffer *, int32_t *);
    void (*release)(AHardwareBuffer *);
};

static pthread_once_t mapper_once = PTHREAD_ONCE_INIT;
static struct camera_mapper native_mapper;

static void load_camera_mapper(void) {
    void *lib = dlopen("libnativewindow.so", RTLD_NOW | RTLD_LOCAL);
    if (!lib) return;
    struct camera_mapper ops = {
        .create = dlsym(lib, "AHardwareBuffer_createFromHandle"),
        .lock = dlsym(lib, "AHardwareBuffer_lockPlanes"),
        .unlock = dlsym(lib, "AHardwareBuffer_unlock"),
        .release = dlsym(lib, "AHardwareBuffer_release"),
    };
    if (!ops.create || !ops.lock || !ops.unlock || !ops.release) {
        dlclose(lib);
        return;
    }
    native_mapper = ops;
}

/* Mapper validation supplies the allocation bounds. Reject incompatible
 * strides and aliasing before touching even the first destination byte. */
static bool camera_valid_planes(const AHardwareBuffer_Planes *dst, uint32_t w, uint32_t h) {
    const AHardwareBuffer_Plane *p = dst->planes;
    if (dst->planeCount != 3 || p[0].pixelStride != 1 ||
        (p[1].pixelStride != 1 && p[1].pixelStride != 2) ||
        p[1].pixelStride != p[2].pixelStride || p[1].rowStride != p[2].rowStride) {
        return false;
    }
    uintptr_t begin[3], end[3];
    for (unsigned i = 0; i < 3; i++) {
        const uint32_t width = i ? w / 2 : w;
        const uint32_t height = i ? h / 2 : h;
        if (!p[i].data || p[i].rowStride < width * p[i].pixelStride) return false;
        uint64_t size = (uint64_t)(height - 1) * p[i].rowStride +
                        (uint64_t)(width - 1) * p[i].pixelStride + 1;
        begin[i] = (uintptr_t)p[i].data;
        if (size > UINTPTR_MAX - begin[i]) return false;
        end[i] = begin[i] + size;
    }
    for (unsigned i = 1; i < 3; i++) {
        if (begin[i] < end[0] && begin[0] < end[i]) return false;
    }
    if (p[1].pixelStride == 2) {
        return begin[1] + 1 == begin[2] || begin[2] + 1 == begin[1];
    }
    return end[1] <= begin[2] || end[2] <= begin[1];
}

/* One contiguous V4L2 NV12/NV21 image. No conversion, scaling or rotation
 * beyond arranging the chroma samples in the mapper's Cb/Cr layout. */
static bool camera_write_yuv(const struct camera_mapper *mapper, buffer_handle_t handle,
                             uint32_t w, uint32_t h, uint32_t fourcc, uint32_t stride,
                             const uint8_t *src, size_t available) {
    if (!handle || !src || !w || !h || ((w | h) & 1U) || w > INT_MAX || h > INT_MAX ||
        (fourcc != V4L2_PIX_FMT_NV12 && fourcc != V4L2_PIX_FMT_NV21) || stride < w ||
        (uint64_t)stride * (h + h / 2U) > available) return false;

    /* A camera3 handle provides no allocator stride. Request a width-stride
     * import and fail if the mapper cannot validate it. Use only locked
     * plane strides for the copy, never the requested import stride. */
    const AHardwareBuffer_Desc desc = {
        .width = w, .height = h, .layers = 1, .stride = w,
        .format = HAL_PIXEL_FORMAT_YCbCr_420_888,
        .usage = GRALLOC_USAGE_SW_WRITE_OFTEN,
    };
    enum { CREATE_FROM_HANDLE_CLONE = 3 };
    AHardwareBuffer *buffer = NULL;
    if (mapper->create(&desc, handle, CREATE_FROM_HANDLE_CLONE, &buffer) != 0 || !buffer) {
        return false;
    }
    AHardwareBuffer_Planes dst = {0};
    bool ok = false;
    if (mapper->lock(buffer, GRALLOC_USAGE_SW_WRITE_OFTEN, -1, NULL, &dst) == 0) {
        if (camera_valid_planes(&dst, w, h)) {
            const AHardwareBuffer_Plane *p = dst.planes;
            for (size_t y = 0; y < h; y++) {
                memcpy((uint8_t *)p[0].data + y * p[0].rowStride, src + y * stride, w);
            }
            const uint8_t *uv = src + (size_t)stride * h;
            const unsigned cb = (fourcc == V4L2_PIX_FMT_NV21);
            for (size_t y = 0; y < h / 2; y++) {
                uint8_t *u = (uint8_t *)p[1].data + y * p[1].rowStride;
                uint8_t *v = (uint8_t *)p[2].data + y * p[2].rowStride;
                for (size_t x = 0; x < w / 2; x++) {
                    u[x * p[1].pixelStride] = uv[y * stride + 2 * x + cb];
                    v[x * p[2].pixelStride] = uv[y * stride + 2 * x + (1 - cb)];
                }
            }
            ok = true;
        }
        /* Synchronous unlock, no release fence outstanding. */
        if (mapper->unlock(buffer, NULL) != 0) ok = false;
    }
    mapper->release(buffer);
    return ok;
}
#endif
