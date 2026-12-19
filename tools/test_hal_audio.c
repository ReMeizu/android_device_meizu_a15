/* SPDX-License-Identifier: Apache-2.0
 * Build with cc -pthread tools/test_hal_audio.c -o "$TMPDIR/test_hal_audio".
 * Exercise the exported audio callbacks without opening any real ALSA device.
 */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sound/asound.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

enum { MOCK_FD = 123, FRAME_BYTES = 4 };
static int open_error, opened, closed, transfers, prepared, resumed;
static int missing_secondary;
static unsigned long setup_error;
static int results[8];
static unsigned char *expected_buffer;

static int mock_open(const char *path, int flags) {
    (void)flags;
    if (missing_secondary && !strcmp(path, "/dev/snd/pcmC0D3c")) {
        errno = ENOENT;
        return -1;
    }
    if (!strcmp(path, "/dev/snd/controlC0") || open_error) {
        errno = open_error ? open_error : ENODEV;
        return -1;
    }
    assert(!strncmp(path, "/dev/snd/pcm", 12));
    opened++;
    return MOCK_FD;
}

static int mock_close(int fd) {
    assert(fd == MOCK_FD);
    closed++;
    errno = EBADF; /* Ensure teardown cannot overwrite the original error. */
    return 0;
}

static int mock_ioctl(int fd, unsigned long req, void *arg) {
    assert(fd == MOCK_FD);
    if (req == setup_error) {
        errno = EBUSY;
        return -1;
    }
    switch (req) {
    case SNDRV_PCM_IOCTL_HW_PARAMS:
    case SNDRV_PCM_IOCTL_SW_PARAMS:
    case SNDRV_PCM_IOCTL_DROP:
        return 0;
    case SNDRV_PCM_IOCTL_PREPARE:
        prepared++;
        return 0;
    case SNDRV_PCM_IOCTL_RESUME:
        resumed++;
        return 0;
    case SNDRV_PCM_IOCTL_READI_FRAMES:
    case SNDRV_PCM_IOCTL_WRITEI_FRAMES: {
        struct snd_xferi *x = arg;
        assert(transfers < 8 && x->buf == expected_buffer);
        int n = results[transfers++];
        if (n == -ENODEV) {
            errno = ENODEV;
            return -1;
        }
        x->result = n;
        if (n > 0 && (size_t)n <= x->frames) {
            if (req == SNDRV_PCM_IOCTL_READI_FRAMES)
                memset(x->buf, 0x5a, n * FRAME_BYTES);
            expected_buffer += n * FRAME_BYTES;
        }
        return 0;
    }
    default:
        assert(!"unhandled ALSA ioctl");
        return -1;
    }
}

#define open(path, flags) mock_open(path, flags)
#define close(fd) mock_close(fd)
#define ioctl(fd, req, arg) mock_ioctl(fd, req, (void *)(uintptr_t)(arg))
#include "../hardware/remeizu/audio_hw_remeizu_open.c"
#undef ioctl
#undef close
#undef open

static void script(unsigned char *buffer, int first, int second) {
    transfers = 0;
    results[0] = first;
    results[1] = second;
    expected_buffer = buffer;
}

int main(void) {
    hw_device_t *base;
    assert(HMI.methods->open(&HMI, AUDIO_HARDWARE_INTERFACE, &base) == 0);
    struct audio_hw_device *dev = (struct audio_hw_device *)base;
    struct remeizu_audio_route_state *route = &((struct remeizu_audio_device *)dev)->route;
    struct audio_stream_out *out;
    struct audio_stream_in *in;
    assert(dev->open_output_stream(dev, 0, 0, 0, NULL, &out, "") == 0);
    assert(dev->open_input_stream(dev, 0, 0, NULL, &in, 0, "", 0) == 0);
    unsigned char buf[4 * FRAME_BYTES] = {0};
    int64_t frames, ts;
    uint32_t rendered;

    open_error = EACCES;
    assert(out->write(out, buf, sizeof(buf)) == -EACCES);
    missing_secondary = 1;
    assert(in->read(in, buf, sizeof(buf)) == -EACCES);
    missing_secondary = 0;
    assert(!route->active_in_streams && !route->active_out_streams);
    assert(in->get_capture_position(in, &frames, &ts) == 0 && frames == 0);
    assert(out->get_render_position(out, &rendered) == 0 && rendered == 0);
    open_error = 0;
    assert(out->write(out, buf, 3) == -EINVAL);
    assert(in->read(in, buf, 3) == -EINVAL);
    assert(!opened);

    const unsigned long setup[] = {SNDRV_PCM_IOCTL_HW_PARAMS, SNDRV_PCM_IOCTL_SW_PARAMS,
                                   SNDRV_PCM_IOCTL_PREPARE};
    for (size_t i = 0; i < sizeof(setup) / sizeof(*setup); i++) {
        setup_error = setup[i];
        assert(out->write(out, buf, sizeof(buf)) == -EBUSY);
        assert(opened == closed && !route->active_out_streams);
    }
    setup_error = 0;
    script(buf, 0, 0);
    assert(out->write(out, buf, sizeof(buf)) == -EIO && transfers == 5);
    assert(opened == closed && !route->active_out_streams);
    script(buf, 5, 0);
    assert(in->read(in, buf, sizeof(buf)) == -EIO);
    assert(opened == closed && !route->active_in_streams);
    assert(in->get_input_frames_lost(in) == 4 && in->get_input_frames_lost(in) == 0);

    script(buf, 1, 3);
    assert(out->write(out, buf, sizeof(buf)) == sizeof(buf) && transfers == 2);
    assert(route->active_out_streams == 1);
    int old_prepared = prepared;
    script(buf, -EPIPE, 4);
    assert(out->write(out, buf, sizeof(buf)) == sizeof(buf) && prepared == old_prepared + 1);
    assert(out->get_render_position(out, &rendered) == 0 && rendered == 8);
    script(buf, -ESTRPIPE, 4);
    assert(in->read(in, buf, sizeof(buf)) == sizeof(buf) && resumed == 1);
    assert(buf[0] == 0x5a && buf[sizeof(buf) - 1] == 0x5a);
    assert(route->active_in_streams == 1);

    memset(buf, 0, sizeof(buf));
    script(buf, 2, -ENODEV);
    assert(in->read(in, buf, sizeof(buf)) == 2 * FRAME_BYTES);
    assert(buf[0] == 0x5a && buf[2 * FRAME_BYTES] == 0);
    assert(in->get_capture_position(in, &frames, &ts) == 0 && frames == 6);
    assert(in->get_input_frames_lost(in) == 2);
    assert(in->read(in, buf, sizeof(buf)) == -ENODEV && transfers == 2);
    script(buf, 1, -EIO);
    assert(out->write(out, buf, sizeof(buf)) == FRAME_BYTES);
    assert(out->get_render_position(out, &rendered) == 0 && rendered == 9);
    assert(out->write(out, NULL, 0) == 0);
    assert(out->write(out, buf, sizeof(buf)) == -EIO && transfers == 2);
    assert(!route->active_in_streams && !route->active_out_streams && opened == closed);
    script(buf, -ENODEV, 0);
    assert(in->read(in, buf, sizeof(buf)) == -ENODEV);
    assert(in->get_capture_position(in, &frames, &ts) == 0 && frames == 6);

    assert(dev->set_mic_mute(dev, true) == 0);
    script(buf, 4, 0);
    assert(in->read(in, buf, sizeof(buf)) == sizeof(buf) && transfers == 1);
    for (size_t i = 0; i < sizeof(buf); ++i) assert(!buf[i]);
    script(buf, 4, 0);
    assert(out->write(out, buf, sizeof(buf)) == sizeof(buf));
    assert(out->get_render_position(out, &rendered) == 0 && rendered == 4);
    assert(route->active_in_streams == 1 && route->active_out_streams == 1);
    script(buf, 1, -ENODEV);
    assert(out->write(out, buf, sizeof(buf)) == FRAME_BYTES);
    assert(out->common.standby(&out->common) == 0);
    script(buf, 4, 0);
    assert(out->write(out, buf, sizeof(buf)) == sizeof(buf));
    dev->close_input_stream(dev, in);
    dev->close_output_stream(dev, out);
    assert(!route->active_in_streams && !route->active_out_streams && opened == closed);
    assert(base->close(base) == 0);
    puts("PASS audio HAL PCM failures, partial transfers, recovery, mute and close");
    return 0;
}
