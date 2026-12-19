/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * audio_hw_remeizu_open.c - Open-Source ALSA/ASoC Primary Audio HAL for ReMeizu
 *
 * Clean-room open-source replacement for closed-source MediaTek Audio HAL blobs:
 *   /vendor/lib64/hw/audio.primary.mt6735.so
 *   /vendor/lib64/hw/audio.primary.mt6755.so
 *   /vendor/lib64/hw/audio.primary.mt6797.so
 *
 * Supports both:
 *   1. Legacy MediaTek 3.18 / 4.4 / 4.9 AFE ALSA drivers (mt-snd-card):
 *      - Playback: /dev/snd/pcmC0D0p (DL1_PCM, 48kHz stereo S16_LE)
 *      - Capture:  /dev/snd/pcmC0D1c (UL1_PCM, 48kHz stereo S16_LE)
 *      - Voice MD: /dev/snd/pcmC0D2p (Voice_MD1_Playback)
 *      - Controls: Audio_Speaker_Amp_Switch, Speaker_Amp_Switch, Ext_Speaker_Amp_Switch,
 *                  Audio_Amp_L_Switch, Audio_Amp_R_Switch, Voice_Amp_Switch,
 *                  Headset_Speaker_Amp_Switch, Speech_MD_Usage / Speech_MD_USAGE,
 *                  Handset_PGA_GAIN, Headset_PGAL_GAIN, Headset_PGAR_GAIN,
 *                  Audio_MicSource1_Setting, Audio_ADC_1_Switch, Audio_Preamp1_Switch,
 *                  Audio_PGA1_Setting, cmb stub Audio Control
 *   2. Mainline Linux 6.18 ASoC (mt6735/mt6755/mt6797-afe + mt6328/mt6351 + tfa989x):
 *      - Playback: /dev/snd/pcmC0D0p (Playback_1 / DL1)
 *      - Capture:  /dev/snd/pcmC0D3c (Capture_1 / UL1, fallback D1c)
 *      - Speech:   /dev/snd/pcmC0D8p (Hostless_Speech / PCM 1 MD1)
 *      - Controls: LOL Mux, HPL Mux, HPR Mux, RCV Mux, Headphone Volume, Lineout Volume,
 *                  Handset Volume, PGA Volume, ADC L Mux, ADC R Mux,
 *                  PCM_1_PB_CH1 ADDA_UL_CH1, tfa989x Mode / Amp Input / SmartPA_Amp_Switch
 */

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#include <sound/asound.h>

#include "remeizu_audio_routing.h"
#include "remeizu_hal_abi.h"

/* ============================================================================
 * Android 15 hardware/audio.h layout for standalone NDK and Soong builds.
 * ============================================================================ */
#define AUDIO_HARDWARE_MODULE_ID        "audio"
#define AUDIO_HARDWARE_INTERFACE        "audio_hw_if"
#define AUDIO_DEVICE_API_VERSION_3_0    HARDWARE_DEVICE_API_VERSION(3, 0)
#define AUDIO_MODULE_API_VERSION_0_1    HARDWARE_MODULE_API_VERSION(0, 1)

#define AUDIO_FORMAT_PCM_16_BIT         0x00000001U
#define AUDIO_CHANNEL_OUT_MONO          0x00000001U
#define AUDIO_CHANNEL_OUT_STEREO        0x00000003U
#define AUDIO_CHANNEL_IN_MONO           0x00000010U
#define AUDIO_CHANNEL_IN_STEREO         0x0000000CU

#define REMEIZU_SAMPLE_RATE             48000U
#define REMEIZU_SCO_RATE_NB             8000U
#define REMEIZU_SCO_RATE_WB             16000U
#define REMEIZU_PERIOD_FRAMES           1024U
#define REMEIZU_PERIOD_COUNT            4U
#define REMEIZU_CHANNELS                2U
#define REMEIZU_FRAME_SIZE              (REMEIZU_CHANNELS * sizeof(int16_t))

#define REMEIZU_MAX_AUDIO_PATCHES       16

struct audio_config {
    uint32_t sample_rate;
    uint32_t channel_mask;
    uint32_t format;
    /* system/audio.h embeds audio_offload_info_t v0.2 by value. PCM leaves it intact. */
    _Alignas(8) uint8_t offload_info[64];
    uint32_t frame_count;
};

/* Minimal opaque forward declarations for HAL 3.0 optional callbacks */
struct audio_mmap_buffer_info;
struct audio_mmap_position;
struct source_metadata;
struct sink_metadata;
struct audio_microphone_characteristic_t;
struct audio_port;
struct audio_port_config;

struct audio_stream {
    uint32_t (*get_sample_rate)(const struct audio_stream *stream);
    int      (*set_sample_rate)(struct audio_stream *stream, uint32_t rate);
    size_t   (*get_buffer_size)(const struct audio_stream *stream);
    uint32_t (*get_channels)(const struct audio_stream *stream);
    uint32_t (*get_format)(const struct audio_stream *stream);
    int      (*set_format)(struct audio_stream *stream, uint32_t format);
    int      (*standby)(struct audio_stream *stream);
    int      (*dump)(const struct audio_stream *stream, int fd);
    uint32_t (*get_device)(const struct audio_stream *stream);
    int      (*set_device)(struct audio_stream *stream, uint32_t device);
    int      (*set_parameters)(struct audio_stream *stream, const char *kv_pairs);
    char *   (*get_parameters)(const struct audio_stream *stream, const char *keys);
    int      (*add_audio_effect)(const struct audio_stream *stream, void *effect);
    int      (*remove_audio_effect)(const struct audio_stream *stream, void *effect);
};

struct audio_stream_out {
    struct audio_stream common;
    uint32_t (*get_latency)(const struct audio_stream_out *stream);
    int      (*set_volume)(struct audio_stream_out *stream, float left, float right);
    ssize_t  (*write)(struct audio_stream_out *stream, const void *buffer, size_t bytes);
    int      (*get_render_position)(const struct audio_stream_out *stream, uint32_t *dsp_frames);
    int      (*get_next_write_timestamp)(const struct audio_stream_out *stream, int64_t *timestamp);
    int      (*set_callback)(struct audio_stream_out *stream, void *callback, void *cookie);
    int      (*pause)(struct audio_stream_out *stream);
    int      (*resume)(struct audio_stream_out *stream);
    int      (*drain)(struct audio_stream_out *stream, int type);
    int      (*flush)(struct audio_stream_out *stream);
    int      (*get_presentation_position)(const struct audio_stream_out *stream,
                                          uint64_t *frames, struct timespec *timestamp);
    int      (*start)(const struct audio_stream_out *stream);
    int      (*stop)(const struct audio_stream_out *stream);
    int      (*create_mmap_buffer)(const struct audio_stream_out *stream,
                                   int32_t min_size_frames,
                                   struct audio_mmap_buffer_info *info);
    int      (*get_mmap_position)(const struct audio_stream_out *stream,
                                  struct audio_mmap_position *position);
    void     (*update_source_metadata)(struct audio_stream_out *stream,
                                       const struct source_metadata *source_metadata);
    int      (*set_event_callback)(struct audio_stream_out *stream,
                                   void *callback, void *cookie);
    /* Unimplemented slots must stay NULL, ahead of the private stream state. */
    void     (*optional_callbacks[10])(void); /* update_source_metadata_v7 .. set_latency_mode_callback */
};

struct audio_stream_in {
    struct audio_stream common;
    int      (*set_gain)(struct audio_stream_in *stream, float gain);
    ssize_t  (*read)(struct audio_stream_in *stream, void *buffer, size_t bytes);
    uint32_t (*get_input_frames_lost)(struct audio_stream_in *stream);
    int      (*get_capture_position)(const struct audio_stream_in *stream,
                                     int64_t *frames, int64_t *time);
    int      (*start)(const struct audio_stream_in *stream);
    int      (*stop)(const struct audio_stream_in *stream);
    int      (*create_mmap_buffer)(const struct audio_stream_in *stream,
                                   int32_t min_size_frames,
                                   struct audio_mmap_buffer_info *info);
    int      (*get_mmap_position)(const struct audio_stream_in *stream,
                                  struct audio_mmap_position *position);
    int      (*get_active_microphones)(const struct audio_stream_in *stream,
                                       struct audio_microphone_characteristic_t *mic_array,
                                       size_t *mic_count);
    int      (*set_microphone_direction)(const struct audio_stream_in *stream, int direction);
    int      (*set_microphone_field_dimension)(const struct audio_stream_in *stream, float zoom);
    void     (*update_sink_metadata)(struct audio_stream_in *stream,
                                     const struct sink_metadata *sink_metadata);
    void     (*optional_callbacks[1])(void); /* update_sink_metadata_v7 */
};

struct audio_hw_device {
    struct hw_device_t common;
    uint32_t (*get_supported_devices)(const struct audio_hw_device *dev);
    int      (*init_check)(const struct audio_hw_device *dev);
    int      (*set_voice_volume)(struct audio_hw_device *dev, float volume);
    int      (*set_master_volume)(struct audio_hw_device *dev, float volume);
    int      (*get_master_volume)(struct audio_hw_device *dev, float *volume);
    int      (*set_mode)(struct audio_hw_device *dev, int mode);
    int      (*set_mic_mute)(struct audio_hw_device *dev, bool state);
    int      (*get_mic_mute)(const struct audio_hw_device *dev, bool *state);
    int      (*set_parameters)(struct audio_hw_device *dev, const char *kv_pairs);
    char *   (*get_parameters)(const struct audio_hw_device *dev, const char *keys);
    size_t   (*get_input_buffer_size)(const struct audio_hw_device *dev,
                                      const struct audio_config *config);
    int      (*open_output_stream)(struct audio_hw_device *dev, int handle, uint32_t devices,
                                   uint32_t flags, struct audio_config *config,
                                   struct audio_stream_out **stream_out, const char *address);
    void     (*close_output_stream)(struct audio_hw_device *dev,
                                    struct audio_stream_out *stream_out);
    int      (*open_input_stream)(struct audio_hw_device *dev, int handle, uint32_t devices,
                                  struct audio_config *config,
                                  struct audio_stream_in **stream_in, uint32_t flags,
                                  const char *address, uint32_t source);
    void     (*close_input_stream)(struct audio_hw_device *dev,
                                   struct audio_stream_in *stream_in);
    int      (*get_microphones)(const struct audio_hw_device *dev,
                                struct audio_microphone_characteristic_t *mic_array,
                                size_t *mic_count);
    int      (*dump)(const struct audio_hw_device *dev, int fd);
    int      (*set_master_mute)(struct audio_hw_device *dev, bool mute);
    int      (*get_master_mute)(struct audio_hw_device *dev, bool *mute);
    int      (*create_audio_patch)(struct audio_hw_device *dev,
                                   unsigned int num_sources,
                                   const struct audio_port_config *sources,
                                   unsigned int num_sinks,
                                   const struct audio_port_config *sinks,
                                   int *handle);
    int      (*release_audio_patch)(struct audio_hw_device *dev, int handle);
    int      (*get_audio_port)(struct audio_hw_device *dev, struct audio_port *port);
    int      (*set_audio_port_config)(struct audio_hw_device *dev,
                                      const struct audio_port_config *config);
    int      (*add_device_effect)(struct audio_hw_device *dev, int device, void *effect);
    int      (*remove_device_effect)(struct audio_hw_device *dev, int device, void *effect);
    void     (*optional_callbacks[2])(void); /* get_audio_port_v7, set_device_connected_state_v7 */
};

/* Guard offsets used by external callers, independently of our own accessors. */
_Static_assert(offsetof(struct audio_config, frame_count) == 80, "audio_config frame_count");
_Static_assert(sizeof(struct audio_config) == 88, "audio_config size");
#ifdef __LP64__
_Static_assert(sizeof(hw_module_t) == 248, "libhardware module size");
_Static_assert(offsetof(hw_device_t, close) == 112, "libhardware close offset");
_Static_assert(offsetof(struct audio_hw_device, open_output_stream) == 208, "open_output_stream offset");
_Static_assert(sizeof(struct audio_hw_device) == 336, "audio_hw_device size");
_Static_assert(sizeof(struct audio_stream_out) == 328, "audio_stream_out size");
_Static_assert(sizeof(struct audio_stream_in) == 216, "audio_stream_in size");
#endif

/* ============================================================================
 * Private HAL Device & Stream Structures
 * Lock hierarchy: always acquire stream->lock BEFORE adev->lock if both needed.
 * ============================================================================ */
struct remeizu_audio_device {
    struct audio_hw_device hw_dev;
    pthread_mutex_t lock;
    int ctl_fd;
    int voice_pcm_fd;
    struct remeizu_audio_route_state route;
    struct remeizu_mixer_ops mixer_ops;
    int next_patch_handle;
    bool active_patches[REMEIZU_MAX_AUDIO_PATCHES];
};

struct remeizu_stream_out {
    struct audio_stream_out stream;
    struct remeizu_audio_device *adev;
    pthread_mutex_t lock;
    int pcm_fd;
    int pending_error;
    bool standby;
    bool paused;
    uint32_t sample_rate;
    uint32_t channel_mask;
    uint32_t format;
    size_t frame_size;
    float vol_left;
    float vol_right;
    uint64_t written_frames;
    uint64_t dsp_frames_since_standby;
    struct remeizu_pcm_recovery_stats stats;
};

struct remeizu_stream_in {
    struct audio_stream_in stream;
    struct remeizu_audio_device *adev;
    pthread_mutex_t lock;
    int pcm_fd;
    int pending_error;
    bool standby;
    uint32_t sample_rate;
    uint32_t channel_mask;
    uint32_t format;
    size_t frame_size;
    float gain;
    int64_t read_frames;
    uint32_t frames_lost;
    struct remeizu_pcm_recovery_stats stats;
};

/* ============================================================================
 * Direct Linux ALSA UAPI Control & PCM Helpers (<sound/asound.h>)
 * ============================================================================ */
static int alsa_open_ctl_locked(struct remeizu_audio_device *adev) {
    if (adev->ctl_fd >= 0) {
        return adev->ctl_fd;
    }
    adev->ctl_fd = open("/dev/snd/controlC0", O_RDWR | O_CLOEXEC);
    return adev->ctl_fd;
}

static bool alsa_probe_ctl_exists(int ctl_fd, const char *ctl_name) {
    if (ctl_fd < 0 || !ctl_name) {
        return false;
    }
    struct snd_ctl_elem_info info;
    memset(&info, 0, sizeof(info));
    info.id.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
    snprintf((char *)info.id.name, sizeof(info.id.name), "%s", ctl_name);
    return ioctl(ctl_fd, SNDRV_CTL_IOCTL_ELEM_INFO, &info) == 0;
}

static int alsa_mixer_set_ctl(void *ctx, const char *ctl_name, long value) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)ctx;
    int fd = alsa_open_ctl_locked(adev);
    if (fd < 0) {
        return -errno;
    }

    struct snd_ctl_elem_info info;
    memset(&info, 0, sizeof(info));
    info.id.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
    snprintf((char *)info.id.name, sizeof(info.id.name), "%s", ctl_name);
    if (ioctl(fd, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0) {
        return -errno;
    }

    struct snd_ctl_elem_value ev;
    memset(&ev, 0, sizeof(ev));
    ev.id = info.id;

    unsigned int count = info.count;
    if (count == 0) {
        count = 1;
    }

    switch (info.type) {
        case SNDRV_CTL_ELEM_TYPE_ENUMERATED: {
            unsigned int item = (value < 0) ? 0U : (unsigned int)value;
            if (info.value.enumerated.items > 0 && item >= info.value.enumerated.items) {
                item = info.value.enumerated.items - 1U;
            }
            if (count > 128U) {
                count = 128U;
            }
            for (unsigned int i = 0; i < count; i++) {
                ev.value.enumerated.item[i] = item;
            }
            break;
        }
        case SNDRV_CTL_ELEM_TYPE_BOOLEAN: {
            long b = (value != 0) ? 1L : 0L;
            if (count > 128U) {
                count = 128U;
            }
            for (unsigned int i = 0; i < count; i++) {
                ev.value.integer.value[i] = b;
            }
            break;
        }
        case SNDRV_CTL_ELEM_TYPE_INTEGER: {
            long clamped = value;
            if (clamped < info.value.integer.min) {
                clamped = info.value.integer.min;
            }
            if (clamped > info.value.integer.max) {
                clamped = info.value.integer.max;
            }
            if (count > 128U) {
                count = 128U;
            }
            for (unsigned int i = 0; i < count; i++) {
                ev.value.integer.value[i] = clamped;
            }
            break;
        }
        default:
            return -EINVAL;
    }

    if (ioctl(fd, SNDRV_CTL_IOCTL_ELEM_WRITE, &ev) < 0) {
        return -errno;
    }
    return 0;
}

static bool alsa_detect_smartpa_locked(struct remeizu_audio_device *adev) {
    int fd = alsa_open_ctl_locked(adev);
    if (fd < 0) {
        return false;
    }
    return alsa_probe_ctl_exists(fd, "TFA98xx Profile") ||
           alsa_probe_ctl_exists(fd, "TFA98xx_Profile") ||
           alsa_probe_ctl_exists(fd, "SmartPA_Amp_Switch") ||
           alsa_probe_ctl_exists(fd, "Amp Input");
}

static void alsa_mask_set(struct snd_mask *m, unsigned int bit) {
    memset(m, 0, sizeof(*m));
    m->bits[bit / 32U] |= (1U << (bit % 32U));
}

static void alsa_interval_set_minmax(struct snd_interval *iv, unsigned int min_v, unsigned int max_v) {
    memset(iv, 0, sizeof(*iv));
    iv->min = min_v;
    iv->max = max_v;
    iv->integer = 1;
}

static int alsa_open_pcm(const char *dev_path, int open_flags,
                         uint32_t rate, uint32_t channels,
                         uint32_t period_frames, uint32_t period_count) {
    int fd = open(dev_path, open_flags | O_CLOEXEC);
    if (fd < 0) {
        return -errno;
    }

    struct snd_pcm_hw_params hwp;
    memset(&hwp, 0, sizeof(hwp));
    memset(hwp.masks, 0xff, sizeof(hwp.masks));
    for (size_t i = 0; i < sizeof(hwp.intervals) / sizeof(hwp.intervals[0]); i++) {
        hwp.intervals[i].min = 0;
        hwp.intervals[i].max = ~0U;
    }

    alsa_mask_set(&hwp.masks[SNDRV_PCM_HW_PARAM_ACCESS - SNDRV_PCM_HW_PARAM_FIRST_MASK],
                  SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    alsa_mask_set(&hwp.masks[SNDRV_PCM_HW_PARAM_FORMAT - SNDRV_PCM_HW_PARAM_FIRST_MASK],
                  SNDRV_PCM_FORMAT_S16_LE);
    alsa_interval_set_minmax(&hwp.intervals[SNDRV_PCM_HW_PARAM_CHANNELS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL],
                             channels, channels);
    alsa_interval_set_minmax(&hwp.intervals[SNDRV_PCM_HW_PARAM_RATE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL],
                             rate, rate);
    alsa_interval_set_minmax(&hwp.intervals[SNDRV_PCM_HW_PARAM_PERIOD_SIZE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL],
                             period_frames, period_frames);
    alsa_interval_set_minmax(&hwp.intervals[SNDRV_PCM_HW_PARAM_PERIODS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL],
                             period_count, period_count);

    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hwp) < 0) {
        int err = -errno;
        close(fd);
        return err;
    }

    struct snd_pcm_sw_params swp;
    memset(&swp, 0, sizeof(swp));
    swp.tstamp_mode      = SNDRV_PCM_TSTAMP_ENABLE;
    swp.period_step      = 1;
    swp.avail_min        = period_frames;
    swp.start_threshold  = period_frames;
    swp.stop_threshold   = period_frames * period_count;
    swp.silence_threshold = 0;
    swp.silence_size     = 0;
    swp.boundary         = (snd_pcm_uframes_t)(period_frames * period_count);
    if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &swp) < 0 ||
        ioctl(fd, SNDRV_PCM_IOCTL_PREPARE, NULL) < 0) {
        int err = -errno;
        close(fd);
        return err;
    }

    return fd;
}

static int alsa_open_pcm_candidates(const char *const *paths, size_t n_paths,
                                    uint32_t rate, uint32_t channels) {
    int error = -ENODEV;
    for (size_t i = 0; i < n_paths; i++) {
        int fd = alsa_open_pcm(paths[i], O_RDWR, rate, channels,
                               REMEIZU_PERIOD_FRAMES, REMEIZU_PERIOD_COUNT);
        if (fd >= 0) {
            return fd;
        }
        /* Missing fallback nodes must not hide an earlier setup failure. */
        if (error == -ENOENT || error == -ENODEV) {
            error = fd;
        }
    }
    return error;
}

static void alsa_update_voice_pcm_locked(struct remeizu_audio_device *adev) {
    bool want_voice = remeizu_is_in_call(&adev->route);
    if (want_voice && adev->voice_pcm_fd < 0) {
        static const char *const voice_devs[] = {
            "/dev/snd/pcmC0D2p", /* Legacy MediaTek Voice_MD1_Playback */
            "/dev/snd/pcmC0D8p", /* Mainline 6.18 MT6797 Hostless_Speech */
        };
        adev->voice_pcm_fd = alsa_open_pcm_candidates(voice_devs, 2,
                                                      REMEIZU_SCO_RATE_WB, 2);
        if (adev->voice_pcm_fd >= 0) {
            (void)ioctl(adev->voice_pcm_fd, SNDRV_PCM_IOCTL_START, NULL);
        }
    } else if (!want_voice && adev->voice_pcm_fd >= 0) {
        (void)ioctl(adev->voice_pcm_fd, SNDRV_PCM_IOCTL_DROP, NULL);
        close(adev->voice_pcm_fd);
        adev->voice_pcm_fd = -1;
    }
}

/* ALSA ioctl callbacks for remeizu_pcm_transfer_with_recovery() */
static void audio_sleep_us(uint64_t us) {
    struct timespec req;
    req.tv_sec  = (time_t)(us / 1000000ULL);
    req.tv_nsec = (long)((us % 1000000ULL) * 1000ULL);
    (void)nanosleep(&req, NULL);
}

struct alsa_fd_ctx {
    int fd;
    bool is_capture;
    size_t transferred;
};

static int alsa_fd_xfer(void *ctx, void *buf, size_t frames, size_t *done_frames) {
    struct alsa_fd_ctx *c = (struct alsa_fd_ctx *)ctx;
    struct snd_xferi xfer;
    memset(&xfer, 0, sizeof(xfer));
    xfer.buf    = buf;
    xfer.frames = (snd_pcm_uframes_t)frames;

    unsigned long req = c->is_capture ? SNDRV_PCM_IOCTL_READI_FRAMES
                                      : SNDRV_PCM_IOCTL_WRITEI_FRAMES;
    if (ioctl(c->fd, req, &xfer) < 0) {
        return -errno;
    }
    if (xfer.result < 0) {
        return (int)xfer.result;
    }
    if ((size_t)xfer.result > frames) {
        return -EIO;
    }
    /* A zero result is handled by the bounded retry loop. */
    *done_frames = (size_t)xfer.result;
    c->transferred += *done_frames;
    return 0;
}

static int alsa_fd_prepare(void *ctx) {
    struct alsa_fd_ctx *c = (struct alsa_fd_ctx *)ctx;
    return (ioctl(c->fd, SNDRV_PCM_IOCTL_PREPARE, NULL) < 0) ? -errno : 0;
}

static int alsa_fd_resume(void *ctx) {
    struct alsa_fd_ctx *c = (struct alsa_fd_ctx *)ctx;
    if (ioctl(c->fd, SNDRV_PCM_IOCTL_RESUME, NULL) < 0) {
        int err = errno;
        if (err == EAGAIN) {
            audio_sleep_us(10000ULL);
        }
        return -err;
    }
    return 0;
}

/* Android returns successful bytes first and reports a late failure on the
 * next read/write. Keep the error separate from the byte count. */
static ssize_t alsa_pcm_transfer(int fd, bool capture, void *buffer, size_t frames,
                                 size_t frame_size, struct remeizu_pcm_recovery_stats *stats,
                                 int *pending_error) {
    struct alsa_fd_ctx ctx = { .fd = fd, .is_capture = capture };
    const struct remeizu_pcm_io_ops ops = {
        .xfer = alsa_fd_xfer,
        .prepare = alsa_fd_prepare,
        .resume = alsa_fd_resume,
        .ctx = &ctx,
    };
    int rc = remeizu_pcm_transfer_with_recovery(&ops, buffer, frames, frame_size, stats);
    if (rc < 0) {
        if (!ctx.transferred) {
            return rc;
        }
        *pending_error = rc;
    }
    return (ssize_t)(ctx.transferred * frame_size);
}

/* ============================================================================
 * Stream Out Callbacks
 * ============================================================================ */
static uint32_t out_get_sample_rate(const struct audio_stream *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    return out->sample_rate;
}

static int out_set_sample_rate(struct audio_stream *stream, uint32_t rate) {
    (void)stream;
    return (rate == REMEIZU_SAMPLE_RATE) ? 0 : -EINVAL;
}

static size_t out_get_buffer_size(const struct audio_stream *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    return REMEIZU_PERIOD_FRAMES * out->frame_size;
}

static uint32_t out_get_channels(const struct audio_stream *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    return out->channel_mask;
}

static uint32_t out_get_format(const struct audio_stream *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    return out->format;
}

static int out_set_format(struct audio_stream *stream, uint32_t format) {
    (void)stream;
    return (format == AUDIO_FORMAT_PCM_16_BIT) ? 0 : -EINVAL;
}

static uint32_t out_get_device(const struct audio_stream *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->adev->lock);
    uint32_t dev = out->adev->route.out_devices;
    pthread_mutex_unlock(&out->adev->lock);
    return dev;
}

static int out_set_device(struct audio_stream *stream, uint32_t device) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    if (device == 0) {
        return 0;
    }
    pthread_mutex_lock(&out->adev->lock);
    out->adev->route.out_devices = device;
    remeizu_apply_output_routing(&out->adev->route, &out->adev->mixer_ops);
    pthread_mutex_unlock(&out->adev->lock);
    return 0;
}

static int out_add_audio_effect(const struct audio_stream *stream, void *effect) {
    (void)stream;
    (void)effect;
    return 0;
}

static int out_remove_audio_effect(const struct audio_stream *stream, void *effect) {
    (void)stream;
    (void)effect;
    return 0;
}

static void out_stop_locked(struct remeizu_stream_out *out) {
    if (!out->standby) {
        if (out->pcm_fd >= 0) {
            (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_DROP, NULL);
            close(out->pcm_fd);
            out->pcm_fd = -1;
        }
        out->standby = true;
        out->paused = false;

        pthread_mutex_lock(&out->adev->lock);
        if (out->adev->route.active_out_streams > 0) {
            out->adev->route.active_out_streams--;
        }
        pthread_mutex_unlock(&out->adev->lock);
    }
}

static int out_standby(struct audio_stream *stream) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    out_stop_locked(out);
    out->pending_error = 0;
    out->dsp_frames_since_standby = 0;
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_dump(const struct audio_stream *stream, int fd) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    dprintf(fd, "ReMeizu StreamOut: standby=%d paused=%d rate=%u written=%llu xruns=%u suspends=%u\n",
            out->standby ? 1 : 0,
            out->paused ? 1 : 0,
            out->sample_rate,
            (unsigned long long)out->written_frames,
            out->stats.xrun_recoveries,
            out->stats.suspend_recoveries);
    return 0;
}

static int out_set_parameters(struct audio_stream *stream, const char *kv_pairs) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->adev->lock);
    unsigned int changed = remeizu_parse_parameters(&out->adev->route,
                                                    REMEIZU_PARAM_SCOPE_OUT,
                                                    kv_pairs,
                                                    &out->adev->mixer_ops);
    if (changed & 0x04U) {
        alsa_update_voice_pcm_locked(out->adev);
    }
    pthread_mutex_unlock(&out->adev->lock);
    return 0;
}

static char *out_get_parameters(const struct audio_stream *stream, const char *keys) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    char buf[512];
    pthread_mutex_lock(&out->adev->lock);
    remeizu_format_parameters(&out->adev->route, REMEIZU_PARAM_SCOPE_OUT, keys, buf, sizeof(buf));
    pthread_mutex_unlock(&out->adev->lock);
    return strdup(buf);
}

static uint32_t out_get_latency(const struct audio_stream_out *stream) {
    const struct remeizu_stream_out *out = (const struct remeizu_stream_out *)stream;
    return (REMEIZU_PERIOD_FRAMES * REMEIZU_PERIOD_COUNT * 1000U) / out->sample_rate;
}

static int out_set_volume(struct audio_stream_out *stream, float left, float right) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    out->vol_left  = remeizu_clamp_unit(left);
    out->vol_right = remeizu_clamp_unit(right);
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_pause(struct audio_stream_out *stream) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    if (!out->standby && !out->paused && out->pcm_fd >= 0) {
        (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_PAUSE, 1);
        out->paused = true;
    }
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_resume(struct audio_stream_out *stream) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    if (!out->standby && out->paused && out->pcm_fd >= 0) {
        (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_PAUSE, 0);
        out->paused = false;
    }
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_drain(struct audio_stream_out *stream, int type) {
    (void)type;
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    if (!out->standby && out->pcm_fd >= 0) {
        (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_DRAIN, NULL);
    }
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_flush(struct audio_stream_out *stream) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    pthread_mutex_lock(&out->lock);
    if (!out->standby && out->pcm_fd >= 0) {
        (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_DROP, NULL);
        (void)ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_PREPARE, NULL);
    }
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static ssize_t out_write(struct audio_stream_out *stream, const void *buffer, size_t bytes) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    if (bytes == 0) {
        return 0;
    }
    if (!buffer || bytes > SSIZE_MAX || bytes % out->frame_size) {
        return -EINVAL;
    }
    size_t frames = bytes / out->frame_size;

    pthread_mutex_lock(&out->lock);
    if (out->pending_error) {
        int err = out->pending_error;
        out->pending_error = 0;
        pthread_mutex_unlock(&out->lock);
        return err;
    }
    if (out->standby) {
        pthread_mutex_lock(&out->adev->lock);
        remeizu_apply_output_routing(&out->adev->route, &out->adev->mixer_ops);
        bool bt_sco = out->adev->route.bt_sco_active ||
                      ((out->adev->route.out_devices & AUDIO_DEVICE_OUT_ALL_SCO) != 0);
        pthread_mutex_unlock(&out->adev->lock);

        if (bt_sco) {
            static const char *const sco_devs[] = {
                "/dev/snd/pcmC0D4p",
                "/dev/snd/pcmC0D0p",
            };
            out->pcm_fd = alsa_open_pcm_candidates(sco_devs, 2, out->sample_rate, REMEIZU_CHANNELS);
        } else {
            static const char *const pb_devs[] = {
                "/dev/snd/pcmC0D0p",
            };
            out->pcm_fd = alsa_open_pcm_candidates(pb_devs, 1, out->sample_rate, REMEIZU_CHANNELS);
        }
        if (out->pcm_fd < 0) {
            int err = out->pcm_fd;
            out->stats.fatal_errors++;
            pthread_mutex_unlock(&out->lock);
            return err;
        }
        pthread_mutex_lock(&out->adev->lock);
        out->adev->route.active_out_streams++;
        pthread_mutex_unlock(&out->adev->lock);
        out->dsp_frames_since_standby = 0;
        out->standby = false;
        out->paused = false;
    }

    ssize_t result = alsa_pcm_transfer(out->pcm_fd, false, (void *)buffer, frames,
                                       out->frame_size, &out->stats, &out->pending_error);
    if (result > 0) {
        size_t done = (size_t)result / out->frame_size;
        out->written_frames += done;
        out->dsp_frames_since_standby += done;
    }
    if (result < 0 || out->pending_error) {
        out_stop_locked(out);
    }
    pthread_mutex_unlock(&out->lock);
    return result;
}

static int out_get_render_position(const struct audio_stream_out *stream, uint32_t *dsp_frames) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    if (!dsp_frames) {
        return -EINVAL;
    }
    pthread_mutex_lock(&out->lock);
    *dsp_frames = (uint32_t)(out->dsp_frames_since_standby & 0xFFFFFFFFULL);
    pthread_mutex_unlock(&out->lock);
    return 0;
}

static int out_get_next_write_timestamp(const struct audio_stream_out *stream, int64_t *timestamp) {
    (void)stream;
    if (!timestamp) {
        return -EINVAL;
    }
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    *timestamp = ((int64_t)ts.tv_sec * 1000000LL) + ((int64_t)ts.tv_nsec / 1000LL);
    return 0;
}

static int out_get_presentation_position(const struct audio_stream_out *stream,
                                         uint64_t *frames, struct timespec *timestamp) {
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream;
    if (!frames || !timestamp) {
        return -EINVAL;
    }

    pthread_mutex_lock(&out->lock);
    uint64_t presented = out->written_frames;
    if (!out->standby && out->pcm_fd >= 0) {
        snd_pcm_sframes_t delay = 0;
        if (ioctl(out->pcm_fd, SNDRV_PCM_IOCTL_DELAY, &delay) == 0 && delay > 0) {
            if ((uint64_t)delay < presented) {
                presented -= (uint64_t)delay;
            } else {
                presented = 0;
            }
        }
    }
    clock_gettime(CLOCK_MONOTONIC, timestamp);
    *frames = presented;
    pthread_mutex_unlock(&out->lock);
    return 0;
}

/* ============================================================================
 * Stream In Callbacks
 * ============================================================================ */
static uint32_t in_get_sample_rate(const struct audio_stream *stream) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    return in->sample_rate;
}

static int in_set_sample_rate(struct audio_stream *stream, uint32_t rate) {
    (void)stream;
    return (rate == REMEIZU_SAMPLE_RATE) ? 0 : -EINVAL;
}

static size_t in_get_buffer_size(const struct audio_stream *stream) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    return REMEIZU_PERIOD_FRAMES * in->frame_size;
}

static uint32_t in_get_channels(const struct audio_stream *stream) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    return in->channel_mask;
}

static uint32_t in_get_format(const struct audio_stream *stream) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    return in->format;
}

static int in_set_format(struct audio_stream *stream, uint32_t format) {
    (void)stream;
    return (format == AUDIO_FORMAT_PCM_16_BIT) ? 0 : -EINVAL;
}

static uint32_t in_get_device(const struct audio_stream *stream) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    pthread_mutex_lock(&in->adev->lock);
    uint32_t dev = in->adev->route.in_devices;
    pthread_mutex_unlock(&in->adev->lock);
    return dev;
}

static int in_set_device(struct audio_stream *stream, uint32_t device) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    if (device == 0) {
        return 0;
    }
    pthread_mutex_lock(&in->adev->lock);
    in->adev->route.in_devices = device;
    remeizu_apply_input_routing(&in->adev->route, &in->adev->mixer_ops);
    pthread_mutex_unlock(&in->adev->lock);
    return 0;
}

static void in_stop_locked(struct remeizu_stream_in *in) {
    if (!in->standby) {
        if (in->pcm_fd >= 0) {
            (void)ioctl(in->pcm_fd, SNDRV_PCM_IOCTL_DROP, NULL);
            close(in->pcm_fd);
            in->pcm_fd = -1;
        }
        in->standby = true;

        pthread_mutex_lock(&in->adev->lock);
        if (in->adev->route.active_in_streams > 0) {
            in->adev->route.active_in_streams--;
        }
        pthread_mutex_unlock(&in->adev->lock);
    }
}

static int in_standby(struct audio_stream *stream) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    pthread_mutex_lock(&in->lock);
    in_stop_locked(in);
    in->pending_error = 0;
    pthread_mutex_unlock(&in->lock);
    return 0;
}

static int in_dump(const struct audio_stream *stream, int fd) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    dprintf(fd, "ReMeizu StreamIn: standby=%d rate=%u read=%lld lost=%u xruns=%u suspends=%u\n",
            in->standby ? 1 : 0,
            in->sample_rate,
            (long long)in->read_frames,
            in->frames_lost,
            in->stats.xrun_recoveries,
            in->stats.suspend_recoveries);
    return 0;
}

static int in_set_parameters(struct audio_stream *stream, const char *kv_pairs) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    pthread_mutex_lock(&in->adev->lock);
    (void)remeizu_parse_parameters(&in->adev->route,
                                   REMEIZU_PARAM_SCOPE_IN,
                                   kv_pairs,
                                   &in->adev->mixer_ops);
    pthread_mutex_unlock(&in->adev->lock);
    return 0;
}

static char *in_get_parameters(const struct audio_stream *stream, const char *keys) {
    const struct remeizu_stream_in *in = (const struct remeizu_stream_in *)stream;
    char buf[512];
    pthread_mutex_lock(&in->adev->lock);
    remeizu_format_parameters(&in->adev->route, REMEIZU_PARAM_SCOPE_IN, keys, buf, sizeof(buf));
    pthread_mutex_unlock(&in->adev->lock);
    return strdup(buf);
}

static int in_set_gain(struct audio_stream_in *stream, float gain) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    pthread_mutex_lock(&in->lock);
    in->gain = remeizu_clamp_unit(gain);
    pthread_mutex_unlock(&in->lock);
    return 0;
}

static ssize_t in_read(struct audio_stream_in *stream, void *buffer, size_t bytes) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    if (bytes == 0) {
        return 0;
    }
    if (!buffer || bytes > SSIZE_MAX || bytes % in->frame_size) {
        return -EINVAL;
    }
    size_t frames = bytes / in->frame_size;

    pthread_mutex_lock(&in->lock);
    if (in->pending_error) {
        int err = in->pending_error;
        in->pending_error = 0;
        pthread_mutex_unlock(&in->lock);
        return err;
    }
    if (in->standby) {
        pthread_mutex_lock(&in->adev->lock);
        remeizu_apply_input_routing(&in->adev->route, &in->adev->mixer_ops);
        bool bt_mic = in->adev->route.bt_sco_active ||
                      ((in->adev->route.in_devices & AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET) ==
                       AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET);
        pthread_mutex_unlock(&in->adev->lock);

        if (bt_mic) {
            static const char *const sco_cap[] = {
                "/dev/snd/pcmC0D4c",
                "/dev/snd/pcmC0D1c",
                "/dev/snd/pcmC0D3c",
            };
            in->pcm_fd = alsa_open_pcm_candidates(sco_cap, 3, in->sample_rate, REMEIZU_CHANNELS);
        } else {
            static const char *const cap_devs[] = {
                "/dev/snd/pcmC0D1c", /* Legacy MediaTek UL1_PCM */
                "/dev/snd/pcmC0D3c", /* Mainline 6.18 MT6797 Capture_1 */
            };
            in->pcm_fd = alsa_open_pcm_candidates(cap_devs, 2, in->sample_rate, REMEIZU_CHANNELS);
        }
        if (in->pcm_fd < 0) {
            int err = in->pcm_fd;
            in->stats.fatal_errors++;
            pthread_mutex_unlock(&in->lock);
            return err;
        }
        pthread_mutex_lock(&in->adev->lock);
        in->adev->route.active_in_streams++;
        pthread_mutex_unlock(&in->adev->lock);
        in->standby = false;
    }

    ssize_t result = alsa_pcm_transfer(in->pcm_fd, true, buffer, frames,
                                       in->frame_size, &in->stats, &in->pending_error);
    size_t done = result > 0 ? (size_t)result / in->frame_size : 0;
    if (done) {
        pthread_mutex_lock(&in->adev->lock);
        bool muted = in->adev->route.mic_mute;
        pthread_mutex_unlock(&in->adev->lock);
        if (muted) {
            memset(buffer, 0, (size_t)result);
        }
        in->read_frames += (int64_t)done;
    }
    if (result < 0 || in->pending_error) {
        in->frames_lost += (uint32_t)(frames - done);
        in_stop_locked(in);
    }
    pthread_mutex_unlock(&in->lock);
    return result;
}

static uint32_t in_get_input_frames_lost(struct audio_stream_in *stream) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    pthread_mutex_lock(&in->lock);
    uint32_t lost = in->frames_lost;
    in->frames_lost = 0;
    pthread_mutex_unlock(&in->lock);
    return lost;
}

static int in_get_capture_position(const struct audio_stream_in *stream,
                                   int64_t *frames, int64_t *time) {
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream;
    if (!frames || !time) {
        return -EINVAL;
    }
    struct timespec ts;
    pthread_mutex_lock(&in->lock);
    clock_gettime(CLOCK_MONOTONIC, &ts);
    *frames = in->read_frames;
    *time   = ((int64_t)ts.tv_sec * 1000000000LL) + (int64_t)ts.tv_nsec;
    pthread_mutex_unlock(&in->lock);
    return 0;
}

/* ============================================================================
 * Audio Hardware Device Callbacks (HAL 2.0 & 3.0)
 * ============================================================================ */
static uint32_t adev_get_supported_devices(const struct audio_hw_device *dev) {
    (void)dev;
    return AUDIO_DEVICE_OUT_EARPIECE |
           AUDIO_DEVICE_OUT_SPEAKER |
           AUDIO_DEVICE_OUT_WIRED_HEADSET |
           AUDIO_DEVICE_OUT_WIRED_HEADPHONE |
           AUDIO_DEVICE_OUT_ALL_SCO |
           AUDIO_DEVICE_IN_BUILTIN_MIC |
           AUDIO_DEVICE_IN_BACK_MIC |
           AUDIO_DEVICE_IN_WIRED_HEADSET |
           AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET |
           AUDIO_DEVICE_IN_VOICE_CALL;
}

static int adev_init_check(const struct audio_hw_device *dev) {
    (void)dev;
    return 0;
}

static int adev_set_voice_volume(struct audio_hw_device *dev, float volume) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    remeizu_apply_voice_volume(&adev->route, volume, &adev->mixer_ops);
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_set_master_volume(struct audio_hw_device *dev, float volume) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    adev->route.master_volume = remeizu_clamp_unit(volume);
    pthread_mutex_unlock(&adev->lock);
    /* Return -ENOSYS so AudioFlinger retains software master scaling */
    return -ENOSYS;
}

static int adev_get_master_volume(struct audio_hw_device *dev, float *volume) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    if (!volume) {
        return -EINVAL;
    }
    pthread_mutex_lock(&adev->lock);
    *volume = adev->route.master_volume;
    pthread_mutex_unlock(&adev->lock);
    return -ENOSYS;
}

static int adev_set_mode(struct audio_hw_device *dev, int mode) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    if (adev->route.mode != mode) {
        adev->route.mode = mode;
        remeizu_apply_output_routing(&adev->route, &adev->mixer_ops);
        if (remeizu_is_in_call(&adev->route)) {
            remeizu_apply_voice_volume(&adev->route, adev->route.voice_volume, &adev->mixer_ops);
        }
        alsa_update_voice_pcm_locked(adev);
    }
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_set_mic_mute(struct audio_hw_device *dev, bool state) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    if (adev->route.mic_mute != state) {
        adev->route.mic_mute = state;
        remeizu_apply_input_routing(&adev->route, &adev->mixer_ops);
    }
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_get_mic_mute(const struct audio_hw_device *dev, bool *state) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    if (!state) {
        return -EINVAL;
    }
    pthread_mutex_lock(&adev->lock);
    *state = adev->route.mic_mute;
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_set_parameters(struct audio_hw_device *dev, const char *kv_pairs) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    unsigned int changed = remeizu_parse_parameters(&adev->route,
                                                    REMEIZU_PARAM_SCOPE_DEVICE,
                                                    kv_pairs,
                                                    &adev->mixer_ops);
    if (changed & 0x04U) {
        alsa_update_voice_pcm_locked(adev);
    }
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static char *adev_get_parameters(const struct audio_hw_device *dev, const char *keys) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    char buf[512];
    pthread_mutex_lock(&adev->lock);
    remeizu_format_parameters(&adev->route, REMEIZU_PARAM_SCOPE_DEVICE, keys, buf, sizeof(buf));
    pthread_mutex_unlock(&adev->lock);
    return strdup(buf);
}

static size_t adev_get_input_buffer_size(const struct audio_hw_device *dev,
                                         const struct audio_config *config) {
    (void)dev;
    uint32_t ch = 2;
    if (config && config->channel_mask == AUDIO_CHANNEL_IN_MONO) {
        ch = 1;
    }
    return REMEIZU_PERIOD_FRAMES * ch * sizeof(int16_t);
}

static int adev_open_output_stream(struct audio_hw_device *dev, int handle, uint32_t devices,
                                   uint32_t flags, struct audio_config *config,
                                   struct audio_stream_out **stream_out, const char *address) {
    (void)handle;
    (void)flags;
    (void)address;

    if (!stream_out) {
        return -EINVAL;
    }

    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    struct remeizu_stream_out *out = calloc(1, sizeof(*out));
    if (!out) {
        return -ENOMEM;
    }

    pthread_mutex_init(&out->lock, NULL);
    out->adev         = adev;
    out->pcm_fd       = -1;
    out->standby      = true;
    out->sample_rate  = REMEIZU_SAMPLE_RATE;
    out->channel_mask = AUDIO_CHANNEL_OUT_STEREO;
    out->format       = AUDIO_FORMAT_PCM_16_BIT;
    out->frame_size   = REMEIZU_FRAME_SIZE;
    out->vol_left     = 1.0f;
    out->vol_right    = 1.0f;

    pthread_mutex_lock(&adev->lock);
    if (devices != 0) {
        adev->route.out_devices = devices;
    }
    pthread_mutex_unlock(&adev->lock);

    out->stream.common.get_sample_rate     = out_get_sample_rate;
    out->stream.common.set_sample_rate     = out_set_sample_rate;
    out->stream.common.get_buffer_size     = out_get_buffer_size;
    out->stream.common.get_channels        = out_get_channels;
    out->stream.common.get_format          = out_get_format;
    out->stream.common.set_format          = out_set_format;
    out->stream.common.standby             = out_standby;
    out->stream.common.dump                = out_dump;
    out->stream.common.get_device          = out_get_device;
    out->stream.common.set_device          = out_set_device;
    out->stream.common.set_parameters      = out_set_parameters;
    out->stream.common.get_parameters      = out_get_parameters;
    out->stream.common.add_audio_effect    = out_add_audio_effect;
    out->stream.common.remove_audio_effect = out_remove_audio_effect;

    out->stream.get_latency                = out_get_latency;
    out->stream.set_volume                 = out_set_volume;
    out->stream.write                      = out_write;
    out->stream.get_render_position        = out_get_render_position;
    out->stream.get_next_write_timestamp   = out_get_next_write_timestamp;
    out->stream.pause                      = out_pause;
    out->stream.resume                     = out_resume;
    out->stream.drain                      = out_drain;
    out->stream.flush                      = out_flush;
    out->stream.get_presentation_position  = out_get_presentation_position;

    if (config) {
        config->sample_rate  = out->sample_rate;
        config->channel_mask = out->channel_mask;
        config->format       = out->format;
        config->frame_count  = REMEIZU_PERIOD_FRAMES;
    }

    *stream_out = &out->stream;
    return 0;
}

static void adev_close_output_stream(struct audio_hw_device *dev,
                                     struct audio_stream_out *stream_out) {
    (void)dev;
    if (!stream_out) {
        return;
    }
    struct remeizu_stream_out *out = (struct remeizu_stream_out *)stream_out;
    out_standby(&stream_out->common);
    pthread_mutex_destroy(&out->lock);
    free(out);
}

static int adev_open_input_stream(struct audio_hw_device *dev, int handle, uint32_t devices,
                                  struct audio_config *config,
                                  struct audio_stream_in **stream_in, uint32_t flags,
                                  const char *address, uint32_t source) {
    (void)handle;
    (void)flags;
    (void)address;

    if (!stream_in) {
        return -EINVAL;
    }

    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    struct remeizu_stream_in *in = calloc(1, sizeof(*in));
    if (!in) {
        return -ENOMEM;
    }

    pthread_mutex_init(&in->lock, NULL);
    in->adev         = adev;
    in->pcm_fd       = -1;
    in->standby      = true;
    in->sample_rate  = REMEIZU_SAMPLE_RATE;
    in->channel_mask = AUDIO_CHANNEL_IN_STEREO;
    in->format       = AUDIO_FORMAT_PCM_16_BIT;
    in->frame_size   = REMEIZU_FRAME_SIZE;
    in->gain         = 1.0f;

    pthread_mutex_lock(&adev->lock);
    if (devices != 0) {
        adev->route.in_devices = devices;
    }
    adev->route.input_source = source;
    pthread_mutex_unlock(&adev->lock);

    in->stream.common.get_sample_rate     = in_get_sample_rate;
    in->stream.common.set_sample_rate     = in_set_sample_rate;
    in->stream.common.get_buffer_size     = in_get_buffer_size;
    in->stream.common.get_channels        = in_get_channels;
    in->stream.common.get_format          = in_get_format;
    in->stream.common.set_format          = in_set_format;
    in->stream.common.standby             = in_standby;
    in->stream.common.dump                = in_dump;
    in->stream.common.get_device          = in_get_device;
    in->stream.common.set_device          = in_set_device;
    in->stream.common.set_parameters      = in_set_parameters;
    in->stream.common.get_parameters      = in_get_parameters;
    in->stream.common.add_audio_effect    = out_add_audio_effect;
    in->stream.common.remove_audio_effect = out_remove_audio_effect;

    in->stream.set_gain                   = in_set_gain;
    in->stream.read                       = in_read;
    in->stream.get_input_frames_lost      = in_get_input_frames_lost;
    in->stream.get_capture_position       = in_get_capture_position;

    if (config) {
        config->sample_rate  = in->sample_rate;
        config->channel_mask = in->channel_mask;
        config->format       = in->format;
        config->frame_count  = REMEIZU_PERIOD_FRAMES;
    }

    *stream_in = &in->stream;
    return 0;
}

static void adev_close_input_stream(struct audio_hw_device *dev,
                                    struct audio_stream_in *stream_in) {
    (void)dev;
    if (!stream_in) {
        return;
    }
    struct remeizu_stream_in *in = (struct remeizu_stream_in *)stream_in;
    in_standby(&stream_in->common);
    pthread_mutex_destroy(&in->lock);
    free(in);
}

static int adev_get_microphones(const struct audio_hw_device *dev,
                                struct audio_microphone_characteristic_t *mic_array,
                                size_t *mic_count) {
    (void)dev;
    (void)mic_array;
    if (mic_count) {
        *mic_count = 0;
    }
    return -ENOSYS;
}

static int adev_dump(const struct audio_hw_device *dev, int fd) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    dprintf(fd,
            "ReMeizu Open Audio HAL:\n"
            "  out_devices=0x%08x in_devices=0x%08x mode=%d call_state=%d\n"
            "  mic_mute=%d master_mute=%d screen_on=%d bt_sco=%d bt_nrec=%d bt_wbs=%d\n"
            "  has_smartpa=%d smartpa_profile=%d voice_volume=%.2f\n",
            adev->route.out_devices,
            adev->route.in_devices,
            adev->route.mode,
            adev->route.call_state,
            adev->route.mic_mute ? 1 : 0,
            adev->route.master_mute ? 1 : 0,
            adev->route.screen_on ? 1 : 0,
            adev->route.bt_sco_active ? 1 : 0,
            adev->route.bt_nrec ? 1 : 0,
            adev->route.bt_wbs ? 1 : 0,
            adev->route.has_smartpa ? 1 : 0,
            adev->route.smartpa_profile,
            adev->route.voice_volume);
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_set_master_mute(struct audio_hw_device *dev, bool mute) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    adev->route.master_mute = mute;
    pthread_mutex_unlock(&adev->lock);
    return -ENOSYS;
}

static int adev_get_master_mute(struct audio_hw_device *dev, bool *mute) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    if (!mute) {
        return -EINVAL;
    }
    pthread_mutex_lock(&adev->lock);
    *mute = adev->route.master_mute;
    pthread_mutex_unlock(&adev->lock);
    return -ENOSYS;
}

static int adev_create_audio_patch(struct audio_hw_device *dev,
                                   unsigned int num_sources,
                                   const struct audio_port_config *sources,
                                   unsigned int num_sinks,
                                   const struct audio_port_config *sinks,
                                   int *handle) {
    (void)sources;
    (void)sinks;
    if (!handle || num_sources == 0 || num_sinks == 0) {
        return -EINVAL;
    }

    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    int slot = -1;
    for (int i = 0; i < REMEIZU_MAX_AUDIO_PATCHES; i++) {
        if (!adev->active_patches[i]) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        pthread_mutex_unlock(&adev->lock);
        return -ENOSPC;
    }
    adev->active_patches[slot] = true;
    *handle = slot + 1;
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_release_audio_patch(struct audio_hw_device *dev, int handle) {
    if (handle <= 0 || handle > REMEIZU_MAX_AUDIO_PATCHES) {
        return -EINVAL;
    }
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)dev;
    pthread_mutex_lock(&adev->lock);
    adev->active_patches[handle - 1] = false;
    pthread_mutex_unlock(&adev->lock);
    return 0;
}

static int adev_close(hw_device_t *device) {
    struct remeizu_audio_device *adev = (struct remeizu_audio_device *)device;
    if (!adev) {
        return 0;
    }
    pthread_mutex_lock(&adev->lock);
    if (adev->voice_pcm_fd >= 0) {
        (void)ioctl(adev->voice_pcm_fd, SNDRV_PCM_IOCTL_DROP, NULL);
        close(adev->voice_pcm_fd);
        adev->voice_pcm_fd = -1;
    }
    if (adev->ctl_fd >= 0) {
        close(adev->ctl_fd);
        adev->ctl_fd = -1;
    }
    pthread_mutex_unlock(&adev->lock);
    pthread_mutex_destroy(&adev->lock);
    free(adev);
    return 0;
}

static int adev_open(const hw_module_t *module, const char *name, hw_device_t **device) {
    if (!name || strcmp(name, AUDIO_HARDWARE_INTERFACE) != 0 || !device) {
        return -EINVAL;
    }

    struct remeizu_audio_device *adev = calloc(1, sizeof(*adev));
    if (!adev) {
        return -ENOMEM;
    }

    pthread_mutex_init(&adev->lock, NULL);
    adev->ctl_fd = -1;
    adev->voice_pcm_fd = -1;
    adev->mixer_ops.set_ctl = alsa_mixer_set_ctl;
    adev->mixer_ops.ctx = adev;

    bool has_smartpa = alsa_detect_smartpa_locked(adev);
    remeizu_route_state_init(&adev->route, has_smartpa);

    adev->hw_dev.common.tag     = HARDWARE_DEVICE_TAG;
    adev->hw_dev.common.version = AUDIO_DEVICE_API_VERSION_3_0;
    adev->hw_dev.common.module  = (hw_module_t *)module;
    adev->hw_dev.common.close   = adev_close;

    adev->hw_dev.get_supported_devices = adev_get_supported_devices;
    adev->hw_dev.init_check            = adev_init_check;
    adev->hw_dev.set_voice_volume      = adev_set_voice_volume;
    adev->hw_dev.set_master_volume     = adev_set_master_volume;
    adev->hw_dev.get_master_volume     = adev_get_master_volume;
    adev->hw_dev.set_mode              = adev_set_mode;
    adev->hw_dev.set_mic_mute          = adev_set_mic_mute;
    adev->hw_dev.get_mic_mute          = adev_get_mic_mute;
    adev->hw_dev.set_parameters        = adev_set_parameters;
    adev->hw_dev.get_parameters        = adev_get_parameters;
    adev->hw_dev.get_input_buffer_size = adev_get_input_buffer_size;
    adev->hw_dev.open_output_stream    = adev_open_output_stream;
    adev->hw_dev.close_output_stream   = adev_close_output_stream;
    adev->hw_dev.open_input_stream     = adev_open_input_stream;
    adev->hw_dev.close_input_stream    = adev_close_input_stream;
    adev->hw_dev.get_microphones       = adev_get_microphones;
    adev->hw_dev.dump                  = adev_dump;
    adev->hw_dev.set_master_mute       = adev_set_master_mute;
    adev->hw_dev.get_master_mute       = adev_get_master_mute;
    adev->hw_dev.create_audio_patch    = adev_create_audio_patch;
    adev->hw_dev.release_audio_patch   = adev_release_audio_patch;

    *device = &adev->hw_dev.common;
    return 0;
}

static struct hw_module_methods_t hal_module_methods = {
    .open = adev_open,
};

__attribute__((visibility("default")))
struct hw_module_t HAL_MODULE_INFO_SYM = {
    .tag                = HARDWARE_MODULE_TAG,
    .module_api_version = AUDIO_MODULE_API_VERSION_0_1,
    .hal_api_version    = HARDWARE_HAL_API_VERSION,
    .id                 = AUDIO_HARDWARE_MODULE_ID,
    .name               = "ReMeizu Open-Source MediaTek ALSA Audio HAL",
    .author             = "ReMeizu Open Source Project",
    .methods            = &hal_module_methods,
};

/* libhardware resolves this literal symbol with dlsym(). */
_Static_assert(sizeof(HMI) == sizeof(hw_module_t), "missing audio HMI");
