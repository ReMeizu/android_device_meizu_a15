/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_audio_routing.h - Shared Audio Routing State Machine, Parameter Parser,
 *                           and Mixer Control Planner for ReMeizu Open Audio HAL
 *
 * Designed to be included by both:
 *   - audio_hw_remeizu_open.c (Android NDK / AOSP shared HAL library)
 *   - tests/test_audio_routing.c (host-side unit tests with mock mixer backend)
 */

#ifndef REMEIZU_AUDIO_ROUTING_H
#define REMEIZU_AUDIO_ROUTING_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * Android Audio Device & Mode Constants (hardware/audio.h + system/audio.h)
 * ============================================================================ */
#define AUDIO_DEVICE_NONE                       0x00000000U
#define AUDIO_DEVICE_BIT_IN                     0x80000000U

/* Output devices */
#define AUDIO_DEVICE_OUT_EARPIECE               0x00000001U
#define AUDIO_DEVICE_OUT_SPEAKER                0x00000002U
#define AUDIO_DEVICE_OUT_WIRED_HEADSET          0x00000004U
#define AUDIO_DEVICE_OUT_WIRED_HEADPHONE        0x00000008U
#define AUDIO_DEVICE_OUT_BLUETOOTH_SCO          0x00000010U
#define AUDIO_DEVICE_OUT_BLUETOOTH_SCO_HEADSET  0x00000020U
#define AUDIO_DEVICE_OUT_BLUETOOTH_SCO_CARKIT   0x00000040U
#define AUDIO_DEVICE_OUT_ALL_SCO                (AUDIO_DEVICE_OUT_BLUETOOTH_SCO | \
                                                 AUDIO_DEVICE_OUT_BLUETOOTH_SCO_HEADSET | \
                                                 AUDIO_DEVICE_OUT_BLUETOOTH_SCO_CARKIT)
#define AUDIO_DEVICE_OUT_ALL_WIRED_HP           (AUDIO_DEVICE_OUT_WIRED_HEADSET | \
                                                 AUDIO_DEVICE_OUT_WIRED_HEADPHONE)

/* Input devices */
#define AUDIO_DEVICE_IN_COMMUNICATION           (AUDIO_DEVICE_BIT_IN | 0x00000001U)
#define AUDIO_DEVICE_IN_AMBIENT                 (AUDIO_DEVICE_BIT_IN | 0x00000002U)
#define AUDIO_DEVICE_IN_BUILTIN_MIC             (AUDIO_DEVICE_BIT_IN | 0x00000004U)
#define AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET   (AUDIO_DEVICE_BIT_IN | 0x00000008U)
#define AUDIO_DEVICE_IN_WIRED_HEADSET           (AUDIO_DEVICE_BIT_IN | 0x00000010U)
#define AUDIO_DEVICE_IN_VOICE_CALL              (AUDIO_DEVICE_BIT_IN | 0x00000040U)
#define AUDIO_DEVICE_IN_BACK_MIC                (AUDIO_DEVICE_BIT_IN | 0x00000080U)

/* Audio modes */
#define AUDIO_MODE_NORMAL                       0
#define AUDIO_MODE_RINGTONE                     1
#define AUDIO_MODE_IN_CALL                      2
#define AUDIO_MODE_IN_COMMUNICATION             3

/* Call state values (used by set_parameters("call_state=...")) */
#define REMEIZU_CALL_INACTIVE                   0
#define REMEIZU_CALL_ACTIVE                     1
#define REMEIZU_CALL_HOLD                       2

/* TFA98xx SmartPA profiles (Meizu MX6 / MT6797 tfa98xx/tfa989x) */
#define TFA98XX_PROFILE_MUSIC                   0
#define TFA98XX_PROFILE_VOICE                   1
#define TFA98XX_PROFILE_RECEIVER                2
#define TFA98XX_PROFILE_MUTE                    3

/* Mixer value bounds (MT6328 / MT6351 ZCD playback PGA: 0..18, UL PGA: 0..4) */
#define REMEIZU_VOICE_PGA_MAX                   18L
#define REMEIZU_MIC_PGA_DEFAULT                 3L /* 18dB */

/* ============================================================================
 * Pluggable Mixer Backend Callback (ALSA UAPI on target, mock on host tests)
 * ============================================================================ */
typedef int (*remeizu_mixer_set_fn)(void *ctx, const char *ctl_name, long value);

struct remeizu_mixer_ops {
    remeizu_mixer_set_fn set_ctl;
    void *ctx;
};

/* ============================================================================
 * Routing State Structure
 * ============================================================================ */
struct remeizu_audio_route_state {
    uint32_t out_devices;
    uint32_t in_devices;
    uint32_t input_source;
    int      mode;
    int      call_state;
    bool     mic_mute;
    bool     master_mute;
    bool     screen_on;
    bool     bt_sco_active;
    bool     bt_nrec;
    bool     bt_wbs;
    bool     has_smartpa;      /* MX6 TFA98xx SmartPA detected or enabled */
    int      smartpa_profile;  /* TFA98XX_PROFILE_* */
    float    voice_volume;     /* [0.0f, 1.0f] */
    float    master_volume;    /* [0.0f, 1.0f] */
    uint32_t active_out_streams;
    uint32_t active_in_streams;
};

static inline void remeizu_route_state_init(struct remeizu_audio_route_state *st, bool has_smartpa) {
    memset(st, 0, sizeof(*st));
    st->out_devices     = AUDIO_DEVICE_OUT_SPEAKER;
    st->in_devices      = AUDIO_DEVICE_IN_BUILTIN_MIC;
    st->mode            = AUDIO_MODE_NORMAL;
    st->call_state      = REMEIZU_CALL_INACTIVE;
    st->mic_mute        = false;
    st->master_mute     = false;
    st->screen_on       = true;
    st->bt_sco_active   = false;
    st->bt_nrec         = true;
    st->bt_wbs          = false;
    st->has_smartpa     = has_smartpa;
    st->smartpa_profile = TFA98XX_PROFILE_MUSIC;
    st->voice_volume    = 0.8f;
    st->master_volume   = 1.0f;
}

static inline float remeizu_clamp_unit(float v) {
    if (v < 0.0f) {
        return 0.0f;
    }
    if (v > 1.0f) {
        return 1.0f;
    }
    return v;
}

/* Convert normalized [0.0..1.0] volume into integer mixer step [0..max_step]. */
static inline long remeizu_volume_to_step(float vol, long max_step) {
    float c = remeizu_clamp_unit(vol);
    long step = (long)(c * (float)max_step + 0.5f);
    if (step < 0) {
        step = 0;
    }
    if (step > max_step) {
        step = max_step;
    }
    return step;
}

static inline bool remeizu_is_in_call(const struct remeizu_audio_route_state *st) {
    return (st->mode == AUDIO_MODE_IN_CALL) || (st->call_state == REMEIZU_CALL_ACTIVE);
}

static inline void remeizu_emit_ctl(const struct remeizu_mixer_ops *ops,
                                    const char *name, long val) {
    if (ops && ops->set_ctl && name) {
        (void)ops->set_ctl(ops->ctx, name, val);
    }
}

/* ============================================================================
 * Output Routing & SmartPA / Voice MD1 / BT SCO Control Application
 *
 * Emits both:
 *  - Legacy MediaTek 3.18/4.4/4.9 mt-snd-card controls (MT6328/MT6351)
 *  - Mainline Linux 6.18 ASoC MT6797/MT6351 + tfa989x controls
 * Missing controls on a given kernel return -ENOENT from ALSA and are safely ignored.
 * ============================================================================ */
static inline void remeizu_apply_output_routing(struct remeizu_audio_route_state *st,
                                                const struct remeizu_mixer_ops *ops) {
    bool in_call = remeizu_is_in_call(st);
    bool bt_sco  = st->bt_sco_active || ((st->out_devices & AUDIO_DEVICE_OUT_ALL_SCO) != 0);
    bool spk     = !bt_sco && ((st->out_devices & AUDIO_DEVICE_OUT_SPEAKER) != 0);
    bool hp      = !bt_sco && ((st->out_devices & AUDIO_DEVICE_OUT_ALL_WIRED_HP) != 0);
    bool ep      = !bt_sco && ((st->out_devices & AUDIO_DEVICE_OUT_EARPIECE) != 0);
    bool spk_hp  = spk && hp;

    /* If voice call active and no explicit output chosen, default to earpiece */
    if (in_call && !bt_sco && !spk && !hp && !ep) {
        ep = true;
    }

    /* 1. Modem MD1 Speech Path (legacy & 6.18 mainline ASoC DAI links) */
    remeizu_emit_ctl(ops, "Speech_MD_Usage", in_call ? 1 : 0);
    remeizu_emit_ctl(ops, "Speech_MD_USAGE", in_call ? 1 : 0);
    remeizu_emit_ctl(ops, "Audio_Mode_Switch", in_call ? 2 : (st->mode == AUDIO_MODE_RINGTONE ? 1 : 0));
    remeizu_emit_ctl(ops, "PCM_1_PB_CH1 ADDA_UL_CH1", in_call ? 1 : 0);
    remeizu_emit_ctl(ops, "PCM_1_PB_CH2 ADDA_UL_CH2", in_call ? 1 : 0);

    /* 2. BT SCO Interface Routing */
    if (bt_sco) {
        remeizu_emit_ctl(ops, "Audio_Speaker_Amp_Switch", 0);
        remeizu_emit_ctl(ops, "Speaker_Amp_Switch", 0);
        remeizu_emit_ctl(ops, "Ext_Speaker_Amp_Switch", 0);
        remeizu_emit_ctl(ops, "Headset_Speaker_Amp_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_Amp_L_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_Amp_R_Switch", 0);
        remeizu_emit_ctl(ops, "Voice_Amp_Switch", 0);
        remeizu_emit_ctl(ops, "Receiver_Speaker_Switch", 0);
        /* Mainline MT6351 DAPM muxes off */
        remeizu_emit_ctl(ops, "LOL Mux", 0);
        remeizu_emit_ctl(ops, "HPL Mux", 0);
        remeizu_emit_ctl(ops, "HPR Mux", 0);
        remeizu_emit_ctl(ops, "RCV Mux", 0);
        /* Enable CONNSYS / BTIF PCM SCO stub */
        remeizu_emit_ctl(ops, "BT_SCO_Enable", 1);
        remeizu_emit_ctl(ops, "Audio_BT_SCO_Switch", 1);
        remeizu_emit_ctl(ops, "cmb stub Audio Control", st->bt_wbs ? 3 : 2);
        remeizu_emit_ctl(ops, "BT_NREC_Switch", st->bt_nrec ? 1 : 0);
    } else {
        remeizu_emit_ctl(ops, "BT_SCO_Enable", 0);
        remeizu_emit_ctl(ops, "Audio_BT_SCO_Switch", 0);

        /* Legacy MT6328 / MT6351 ASoC analog switches */
        remeizu_emit_ctl(ops, "Headset_Speaker_Amp_Switch", spk_hp ? 1 : 0);
        remeizu_emit_ctl(ops, "Audio_Speaker_Amp_Switch", spk ? 1 : 0);
        remeizu_emit_ctl(ops, "Speaker_Amp_Switch", spk ? 1 : 0);
        remeizu_emit_ctl(ops, "Ext_Speaker_Amp_Switch", spk ? 1 : 0);
        remeizu_emit_ctl(ops, "Audio_Amp_L_Switch", hp ? 1 : 0);
        remeizu_emit_ctl(ops, "Audio_Amp_R_Switch", hp ? 1 : 0);
        remeizu_emit_ctl(ops, "Voice_Amp_Switch", ep ? 1 : 0);
        remeizu_emit_ctl(ops, "Receiver_Speaker_Switch", ep ? 1 : 0);

        /* Mainline Linux 6.18 MT6351 DAPM MUX controls:
         *   LOL Mux: 0=Open, 1=Mute, 2=Playback
         *   HPL/HPR Mux: 0=Open, 1=LoudSPK Playback, 2=Audio Playback
         *   RCV Mux: 0=Open, 1=Mute, 2=Voice Playback
         */
        remeizu_emit_ctl(ops, "LOL Mux", spk ? 2 : 0);
        remeizu_emit_ctl(ops, "HPL Mux", hp ? 2 : 0);
        remeizu_emit_ctl(ops, "HPR Mux", hp ? 2 : 0);
        remeizu_emit_ctl(ops, "RCV Mux", ep ? 2 : 0);
    }

    /* 3. MX6 TFA98xx / tfa989x SmartPA Controls */
    if (st->has_smartpa) {
        int profile = TFA98XX_PROFILE_MUTE;
        bool pa_on = false;
        if (spk) {
            pa_on = true;
            profile = in_call ? TFA98XX_PROFILE_VOICE : TFA98XX_PROFILE_MUSIC;
        } else if (ep) {
            /* TFA9897/TFA98xx receiver bypass mode if wired on MX6 */
            pa_on = false;
            profile = TFA98XX_PROFILE_RECEIVER;
        }
        st->smartpa_profile = profile;
        remeizu_emit_ctl(ops, "SmartPA_Amp_Switch", pa_on ? 1 : 0);
        remeizu_emit_ctl(ops, "TFA98xx Profile", profile);
        remeizu_emit_ctl(ops, "TFA98xx_Profile", profile);
        /* Mainline 6.18 sound/soc/codecs/tfa989x.c controls */
        remeizu_emit_ctl(ops, "Mode", ep ? 1 : 0); /* 0=Speaker, 1=Receiver */
        remeizu_emit_ctl(ops, "Amp Input", 0);     /* 0=Left */
    }
}

/* ============================================================================
 * Input (Microphone) Routing & Mute Control Application
 * ============================================================================ */
static inline void remeizu_apply_input_routing(const struct remeizu_audio_route_state *st,
                                               const struct remeizu_mixer_ops *ops) {
    bool bt_mic = st->bt_sco_active ||
                  ((st->in_devices & AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET) ==
                   AUDIO_DEVICE_IN_BLUETOOTH_SCO_HEADSET);
    bool hs_mic = !bt_mic &&
                  ((st->in_devices & AUDIO_DEVICE_IN_WIRED_HEADSET) ==
                   AUDIO_DEVICE_IN_WIRED_HEADSET);
    bool back_mic = !bt_mic && !hs_mic &&
                    ((st->in_devices & AUDIO_DEVICE_IN_BACK_MIC) ==
                     AUDIO_DEVICE_IN_BACK_MIC);

    if (bt_mic) {
        remeizu_emit_ctl(ops, "Audio_ADC_1_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_ADC_2_Switch", 0);
        remeizu_emit_ctl(ops, "BT_SCO_Enable", 1);
        remeizu_emit_ctl(ops, "Audio_BT_SCO_Switch", 1);
    } else if (hs_mic) {
        /* Headset mic on ADC1 / Preamp1 = IN_ADC2 (index 2) */
        remeizu_emit_ctl(ops, "Audio_MicSource1_Setting", 1);
        remeizu_emit_ctl(ops, "Audio_ADC_1_Switch", 1);
        remeizu_emit_ctl(ops, "Audio_ADC_2_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_Preamp1_Switch", 2);
        remeizu_emit_ctl(ops, "Audio_Preamp2_Switch", 0);
        /* Mainline 6.18 MT6351 ADC muxes */
        remeizu_emit_ctl(ops, "ADC L Mux", 2); /* AIN1 / Headset */
        remeizu_emit_ctl(ops, "ADC R Mux", 0);
    } else if (back_mic) {
        /* Secondary/back mic on ADC2 */
        remeizu_emit_ctl(ops, "Audio_MicSource1_Setting", 1);
        remeizu_emit_ctl(ops, "Audio_ADC_1_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_ADC_2_Switch", 1);
        remeizu_emit_ctl(ops, "Audio_Preamp1_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_Preamp2_Switch", 1);
        remeizu_emit_ctl(ops, "ADC L Mux", 0);
        remeizu_emit_ctl(ops, "ADC R Mux", 1);
    } else {
        /* Main built-in microphone on ADC1 */
        remeizu_emit_ctl(ops, "Audio_MicSource1_Setting", 0);
        remeizu_emit_ctl(ops, "Audio_ADC_1_Switch", 1);
        remeizu_emit_ctl(ops, "Audio_ADC_2_Switch", 0);
        remeizu_emit_ctl(ops, "Audio_Preamp1_Switch", 1);
        remeizu_emit_ctl(ops, "Audio_Preamp2_Switch", 0);
        remeizu_emit_ctl(ops, "ADC L Mux", 1); /* AIN0 / Main Mic */
        remeizu_emit_ctl(ops, "ADC R Mux", 0);
    }

    long pga = st->mic_mute ? 0L : REMEIZU_MIC_PGA_DEFAULT;
    remeizu_emit_ctl(ops, "Audio_Mic_Mute", st->mic_mute ? 1 : 0);
    remeizu_emit_ctl(ops, "Audio_PGA1_Setting", pga);
    remeizu_emit_ctl(ops, "Audio_PGA2_Setting", pga);
    remeizu_emit_ctl(ops, "PGA Volume", pga);
}

/* ============================================================================
 * Voice Volume Control Application
 * ============================================================================ */
static inline void remeizu_apply_voice_volume(struct remeizu_audio_route_state *st,
                                              float volume,
                                              const struct remeizu_mixer_ops *ops) {
    st->voice_volume = remeizu_clamp_unit(volume);
    long pga_step = remeizu_volume_to_step(st->voice_volume, REMEIZU_VOICE_PGA_MAX);

    bool hp  = (st->out_devices & AUDIO_DEVICE_OUT_ALL_WIRED_HP) != 0;
    bool spk = (st->out_devices & AUDIO_DEVICE_OUT_SPEAKER) != 0;

    if (hp) {
        remeizu_emit_ctl(ops, "Headset_PGAL_GAIN", pga_step);
        remeizu_emit_ctl(ops, "Headset_PGAR_GAIN", pga_step);
        remeizu_emit_ctl(ops, "Headphone Volume", pga_step);
    } else if (spk) {
        remeizu_emit_ctl(ops, "Lineout_PGAL_GAIN", pga_step);
        remeizu_emit_ctl(ops, "Lineout_PGAR_GAIN", pga_step);
        remeizu_emit_ctl(ops, "Lineout Volume", pga_step);
        if (st->has_smartpa) {
            remeizu_emit_ctl(ops, "TFA98xx_Volume", pga_step);
        }
    } else {
        remeizu_emit_ctl(ops, "Handset_PGA_GAIN", pga_step);
        remeizu_emit_ctl(ops, "Handset_PGA_Gain", pga_step);
        remeizu_emit_ctl(ops, "Handset Volume", pga_step);
    }
}

/* ============================================================================
 * Key-Value Parameter Parser & Formatter (set_parameters / get_parameters)
 * ============================================================================ */
enum remeizu_param_scope {
    REMEIZU_PARAM_SCOPE_DEVICE = 0,
    REMEIZU_PARAM_SCOPE_OUT    = 1,
    REMEIZU_PARAM_SCOPE_IN     = 2,
};

/*
 * Parse semicolon-separated key=value pairs (e.g. "routing=2;screen_state=on").
 * Tolerates bare keys without values (Android 9+ sends "bottom=;routing=...").
 * Returns bitmask of applied categories:
 *   bit 0 (0x01): output routing changed
 *   bit 1 (0x02): input routing changed
 *   bit 2 (0x04): call/mode state changed
 */
static inline unsigned int remeizu_parse_parameters(struct remeizu_audio_route_state *st,
                                                    enum remeizu_param_scope scope,
                                                    const char *kv_pairs,
                                                    const struct remeizu_mixer_ops *ops) {
    if (!st || !kv_pairs || kv_pairs[0] == '\0') {
        return 0U;
    }

    unsigned int changed = 0U;
    const char *p = kv_pairs;

    while (*p != '\0') {
        const char *semi = strchr(p, ';');
        size_t len = semi ? (size_t)(semi - p) : strlen(p);

        if (len > 0 && len < 256) {
            char entry[256];
            memcpy(entry, p, len);
            entry[len] = '\0';

            char *eq = strchr(entry, '=');
            if (eq != NULL && eq[1] != '\0') {
                *eq = '\0';
                const char *key = entry;
                const char *val = eq + 1;

                if (strcmp(key, "routing") == 0) {
                    char *endp = NULL;
                    unsigned long dev = strtoul(val, &endp, 0);
                    if (endp != val && dev != 0UL) {
                        uint32_t d = (uint32_t)dev;
                        if (scope == REMEIZU_PARAM_SCOPE_IN || (d & AUDIO_DEVICE_BIT_IN)) {
                            st->in_devices = d;
                            changed |= 0x02U;
                        } else {
                            st->out_devices = d;
                            changed |= 0x01U;
                        }
                    }
                } else if (strcmp(key, "screen_state") == 0) {
                    if (strcmp(val, "on") == 0 || strcmp(val, "1") == 0) {
                        st->screen_on = true;
                    } else if (strcmp(val, "off") == 0 || strcmp(val, "0") == 0) {
                        st->screen_on = false;
                    }
                } else if (strcmp(key, "call_state") == 0) {
                    int new_cs = st->call_state;
                    if (strcmp(val, "active") == 0 || strcmp(val, "1") == 0) {
                        new_cs = REMEIZU_CALL_ACTIVE;
                    } else if (strcmp(val, "hold") == 0 || strcmp(val, "2") == 0) {
                        new_cs = REMEIZU_CALL_HOLD;
                    } else if (strcmp(val, "inactive") == 0 || strcmp(val, "0") == 0) {
                        new_cs = REMEIZU_CALL_INACTIVE;
                    }
                    if (new_cs != st->call_state) {
                        st->call_state = new_cs;
                        changed |= 0x05U;
                    }
                } else if (strcmp(key, "BT_SCO") == 0) {
                    bool on = (strcmp(val, "on") == 0 || strcmp(val, "1") == 0);
                    if (on != st->bt_sco_active) {
                        st->bt_sco_active = on;
                        changed |= 0x03U;
                    }
                } else if (strcmp(key, "bt_headset_nrec") == 0) {
                    st->bt_nrec = (strcmp(val, "on") == 0 || strcmp(val, "1") == 0);
                    changed |= 0x01U;
                } else if (strcmp(key, "bt_wbs") == 0) {
                    st->bt_wbs = (strcmp(val, "on") == 0 || strcmp(val, "1") == 0);
                    changed |= 0x01U;
                } else if (strcmp(key, "tfa98xx_smartpa") == 0) {
                    st->has_smartpa = (strcmp(val, "on") == 0 || strcmp(val, "1") == 0);
                    changed |= 0x01U;
                } else if (strcmp(key, "input_source") == 0) {
                    st->input_source = (uint32_t)strtoul(val, NULL, 0);
                }
            }
        }

        if (!semi) {
            break;
        }
        p = semi + 1;
    }

    if (changed & 0x01U) {
        remeizu_apply_output_routing(st, ops);
    }
    if (changed & 0x02U) {
        remeizu_apply_input_routing(st, ops);
    }

    return changed;
}

/*
 * Format requested semicolon-separated keys into out_buf (e.g. "routing;screen_state").
 * Returns length written (excluding NUL).
 */
static inline size_t remeizu_format_parameters(const struct remeizu_audio_route_state *st,
                                               enum remeizu_param_scope scope,
                                               const char *keys,
                                               char *out_buf,
                                               size_t out_cap) {
    if (!out_buf || out_cap == 0) {
        return 0;
    }
    out_buf[0] = '\0';
    if (!st || !keys || keys[0] == '\0') {
        return 0;
    }

    size_t pos = 0;
    const char *p = keys;

    while (*p != '\0') {
        const char *semi = strchr(p, ';');
        size_t len = semi ? (size_t)(semi - p) : strlen(p);

        if (len > 0 && len < 128) {
            char key[128];
            memcpy(key, p, len);
            key[len] = '\0';
            /* Strip optional trailing '=' if caller passed "routing=" */
            char *eq = strchr(key, '=');
            if (eq) {
                *eq = '\0';
            }

            char kv[160];
            kv[0] = '\0';

            if (strcmp(key, "routing") == 0) {
                uint32_t dev = (scope == REMEIZU_PARAM_SCOPE_IN) ? st->in_devices : st->out_devices;
                snprintf(kv, sizeof(kv), "routing=%u", dev);
            } else if (strcmp(key, "screen_state") == 0) {
                snprintf(kv, sizeof(kv), "screen_state=%s", st->screen_on ? "on" : "off");
            } else if (strcmp(key, "call_state") == 0) {
                const char *cs = (st->call_state == REMEIZU_CALL_ACTIVE) ? "active" :
                                 (st->call_state == REMEIZU_CALL_HOLD)   ? "hold"   : "inactive";
                snprintf(kv, sizeof(kv), "call_state=%s", cs);
            } else if (strcmp(key, "BT_SCO") == 0) {
                snprintf(kv, sizeof(kv), "BT_SCO=%s", st->bt_sco_active ? "on" : "off");
            } else if (strcmp(key, "bt_headset_nrec") == 0) {
                snprintf(kv, sizeof(kv), "bt_headset_nrec=%s", st->bt_nrec ? "on" : "off");
            } else if (strcmp(key, "bt_wbs") == 0) {
                snprintf(kv, sizeof(kv), "bt_wbs=%s", st->bt_wbs ? "on" : "off");
            } else if (strcmp(key, "tfa98xx_smartpa") == 0) {
                snprintf(kv, sizeof(kv), "tfa98xx_smartpa=%s", st->has_smartpa ? "on" : "off");
            } else if (strcmp(key, "sup_sampling_rates") == 0) {
                snprintf(kv, sizeof(kv), "sup_sampling_rates=48000");
            } else if (strcmp(key, "sup_channels") == 0) {
                snprintf(kv, sizeof(kv), "sup_channels=%s",
                         (scope == REMEIZU_PARAM_SCOPE_IN) ? "AUDIO_CHANNEL_IN_STEREO"
                                                           : "AUDIO_CHANNEL_OUT_STEREO");
            } else if (strcmp(key, "sup_formats") == 0) {
                snprintf(kv, sizeof(kv), "sup_formats=AUDIO_FORMAT_PCM_16_BIT");
            }

            if (kv[0] != '\0') {
                int w = snprintf(out_buf + pos, out_cap - pos, "%s%s",
                                 (pos > 0) ? ";" : "", kv);
                if (w > 0 && (size_t)w < (out_cap - pos)) {
                    pos += (size_t)w;
                }
            }
        }

        if (!semi) {
            break;
        }
        p = semi + 1;
    }

    return pos;
}

/* ============================================================================
 * ALSA PCM Transfer + Underrun/Suspend Recovery Helper (EPIPE / ESTRPIPE)
 *
 * Testable via mock ioctl callbacks on host, directly calls ALSA UAPI on target.
 * ============================================================================ */
typedef int (*remeizu_pcm_xfer_fn)(void *ctx, void *buf, size_t frames, size_t *done_frames);
typedef int (*remeizu_pcm_ctrl_fn)(void *ctx);

struct remeizu_pcm_io_ops {
    remeizu_pcm_xfer_fn xfer;    /* returns 0 on success, or negative -errno */
    remeizu_pcm_ctrl_fn prepare; /* SNDRV_PCM_IOCTL_PREPARE */
    remeizu_pcm_ctrl_fn resume;  /* SNDRV_PCM_IOCTL_RESUME */
    void *ctx;
};

struct remeizu_pcm_recovery_stats {
    uint32_t xrun_recoveries;
    uint32_t suspend_recoveries;
    uint32_t fatal_errors;
};

static inline int remeizu_pcm_transfer_with_recovery(const struct remeizu_pcm_io_ops *ops,
                                                     void *buf,
                                                     size_t total_frames,
                                                     size_t frame_bytes,
                                                     struct remeizu_pcm_recovery_stats *stats) {
    if (!ops || !ops->xfer || !buf || frame_bytes == 0) {
        return -EINVAL;
    }
    if (total_frames == 0) {
        return 0;
    }

    uint8_t *ptr = (uint8_t *)buf;
    size_t remaining = total_frames;
    int retries = 0;
    const int max_retries = 4;

    while (remaining > 0) {
        size_t done = 0;
        int rc = ops->xfer(ops->ctx, ptr, remaining, &done);
        if (rc == 0) {
            if (done == 0) {
                /* Guard against zero-progress spin */
                if (++retries > max_retries) {
                    if (stats) {
                        stats->fatal_errors++;
                    }
                    return -EIO;
                }
                continue;
            }
            if (done > remaining) {
                done = remaining;
            }
            ptr += done * frame_bytes;
            remaining -= done;
            retries = 0;
            continue;
        }

        if (rc == -EINTR) {
            continue;
        }

        if (rc == -EPIPE) {
            /* Buffer underrun (playback) or overrun (capture): re-prepare */
            if (stats) {
                stats->xrun_recoveries++;
            }
            if (++retries > max_retries) {
                if (stats) {
                    stats->fatal_errors++;
                }
                return rc;
            }
            if (ops->prepare && ops->prepare(ops->ctx) < 0) {
                if (stats) {
                    stats->fatal_errors++;
                }
                return -EIO;
            }
            continue;
        }

        if (rc == -ESTRPIPE) {
            /* PCM stream suspended by PM: resume or fall back to prepare */
            if (stats) {
                stats->suspend_recoveries++;
            }
            if (++retries > max_retries) {
                if (stats) {
                    stats->fatal_errors++;
                }
                return rc;
            }
            int rrc = ops->resume ? ops->resume(ops->ctx) : -ENOSYS;
            if (rrc == -EAGAIN) {
                continue;
            }
            if (rrc < 0) {
                if (!ops->prepare || ops->prepare(ops->ctx) < 0) {
                    if (stats) {
                        stats->fatal_errors++;
                    }
                    return -EIO;
                }
            }
            continue;
        }

        if (stats) {
            stats->fatal_errors++;
        }
        return rc;
    }

    return 0;
}

#endif /* REMEIZU_AUDIO_ROUTING_H */
