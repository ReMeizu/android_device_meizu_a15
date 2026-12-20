/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_at_modem.c - MediaTek modem bring-up and session state machine.
 *
 * The vendor init sequence (extracted from mtk-ril.so, see
 * REVERSE_ENGINEERING_NOTES.md) has ~25 commands. The important ones and why:
 *
 *   ATE0Q0V1      echo/quiet/verbose off; every parser downstream depends on
 *                 "no echo", so this must come first and must succeed.
 *   ATS0=0        no auto-answer (Android answers itself via RIL_REQUEST_ANSWER)
 *   AT+CMEE=1     numeric +CME errors: the error table in remeizu_at_ril.c keys
 *                 on the number, and text errors break slot accounting
 *   AT+ESSP=1     MediaTek "extended supplementary service"; without it
 *                 +CUSD formatting differs
 *   AT+CREG=3     / AT+CGREG=3 / AT+CEREG=3: unsolicited registration *with*
 *                 location info, which is what RIL registration needs
 *   AT+CCWA=1     call waiting URCs
 *   AT+ECPI=4294967295  MediaTek: disable per-call-info URCs we do not parse
 *   AT+CSSN=1,1   supplementary service notifications
 *   AT+COLP=1     connected line presentation (CLIP for MO calls)
 *   AT+CSCS="UCS2" operator/alpha fields arrive as UCS-2 hex
 *   AT+CUSD=1     USSD result URCs
 *   AT+EIUSD=2,4,1,"","",0  MediaTek USSD defaults
 *   AT+CGEREP=1,0 PDP activation URCs (+CGREG style events)
 *   AT+CMGF=0     PDU mode SMS - the only mode the framework speaks
 *   AT+CTZR=1     network time zone URCs (NITZ)
 *
 * Commands the vendor sends that we deliberately do NOT send:
 *   AT+EFS?/AT+EPBSE/AT+EMSR/FD timers  - vendor book-keeping with no effect
 *                                         on call/data correctness
 *   AT+EIMS*      - IMS registration state; this RIL has no IMS path, so
 *                   enabling IMS URCs would only produce unparseable noise
 *
 * The state machine exists because modem bring-up is not synchronous: the AT
 * port answers before the baseband is ready, and AT+CFUN=1 can take seconds.
 * We therefore queue init commands one at a time and advance on each final
 * result, with a per-command timeout that triggers a modem reset.
 */

#define _GNU_SOURCE 1

#include "remeizu_at_modem.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <termios.h>
#include <unistd.h>

/* ------------------------------------------------------------------------- */
/* Init script                                                               */
/* ------------------------------------------------------------------------- */

struct rm_init_step {
    const char *cmd;
    int timeout_ms;
    int critical; /* failure aborts the sequence */
};

/*
 * Order matters. The first three are prerequisites for everything else, so
 * they are marked critical; the rest are best-effort, because a baseband that
 * rejects (say) AT+ECPI still works fine.
 */
static const struct rm_init_step k_init_script[] = {
    { "ATE0Q0V1", 3000, 1 },
    { "ATS0=0", 3000, 0 },
    { "AT+CMEE=1", 3000, 1 },
    { "AT+ESSP=1", 3000, 0 },
    { "AT+CREG=3", 3000, 0 },
    { "AT+CGREG=3", 3000, 0 },
    { "AT+CEREG=3", 3000, 0 },
    { "AT+CCWA=1", 3000, 0 },
    { "AT+ECPI=4294967295", 3000, 0 },
    { "AT+CSSN=1,1", 3000, 0 },
    { "AT+COLP=1", 3000, 0 },
    { "AT+CSCS=\"UCS2\"", 3000, 0 },
    { "AT+CUSD=1", 3000, 0 },
    { "AT+EIUSD=2,4,1,\"\",\"\",0", 3000, 0 },
    { "AT+CGEREP=1,0", 3000, 0 },
    { "AT+CMGF=0", 3000, 0 },
    { "AT+CTZR=1", 3000, 0 },
    { "AT+CNMI=1,2,2,1,1", 3000, 0 },
    { "AT+CSMS=1", 3000, 0 },
    { "AT+CPMS=\"SM\",\"SM\",\"SM\"", 3000, 0 },
    { "AT+EFUN=1", 5000, 0 },
};

#define RM_INIT_STEPS (sizeof(k_init_script) / sizeof(k_init_script[0]))

static const char *const k_refresh_script[] = {
    "AT+CPIN?",
    "AT+CREG?",
    "AT+CGREG?",
    "AT+CEREG?",
    "AT+COPS=3,0",
    "AT+COPS?",
    "AT+CSQ",
};

#define RM_REFRESH_STEPS (sizeof(k_refresh_script) / sizeof(k_refresh_script[0]))

/* ------------------------------------------------------------------------- */
/* Session state                                                             */
/* ------------------------------------------------------------------------- */

enum rm_session {
    RM_SESSION_CLOSED = 0,
    RM_SESSION_PROBING,   /* sent ATE0, waiting for OK                        */
    RM_SESSION_INITING,   /* running k_init_script                            */
    RM_SESSION_REFRESH,   /* asking CPIN/CREG/COPS/CSQ                        */
    RM_SESSION_READY,
};

enum rm_job_kind {
    RM_JOB_NONE = 0,
    RM_JOB_INIT,
    RM_JOB_POWER_OFF,
    RM_JOB_POWER_ON,
    RM_JOB_REFRESH,
};

struct rm_modem {
    struct rm_modem_config cfg;
    struct rm_modem_ops ops;
    struct at_engine *engine;
    int fd;
    int owns_fd;
    char at_path[64];

    enum rm_session session;
    enum rm_job_kind job;
    int job_slot;
    int job_seq;

    /* init script cursor */
    size_t init_index;
    size_t refresh_index;
    int init_started;
    int init_failures;

    /* power state we have asked for */
    int want_radio_on;
    int radio_on;

    /* health */
    int consecutive_errors;
    int started_ms;
    long long job_deadline_ms;   /* 0 = no watchdog armed for job_slot */

    /* ready-state housekeeping */
    long long last_refresh_ms;

    /* re-entrancy guard: never free m->engine while inside remeizu_at_feed() */
    int in_feed;
    int restart_pending;
};

/* Re-read registration/operator/signal once the session is ready. */
#define RM_REFRESH_INTERVAL_MS 30000
/* A bring-up step that gets no final result is abandoned after this long. */
#define RM_JOB_TIMEOUT_MS 8000

/* monotonic milliseconds */
static long long rm_now_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (long long)ts.tv_sec * 1000LL + (long long)ts.tv_nsec / 1000000LL;
}

static struct rm_clock {
    long long offset_ms;
} g_rm_clock;

static long long rm_clock_ms(void)
{
    return rm_now_ms() + g_rm_clock.offset_ms;
}

/* Test-only: push the state machine's clock forward. */
static void rm_clock_advance(long long delta_ms)
{
    g_rm_clock.offset_ms += delta_ms;
}

int rm_act_to_radio_tech(int act)
{
    switch (act) {
        case 0:
        case 1:
            return 1; /* GPRS */
        case 2:
            return 3; /* UMTS */
        case 3:
            return 2; /* EDGE */
        case 4:
            return 9; /* HSDPA */
        case 5:
            return 10; /* HSUPA */
        case 6:
            return 11; /* HSPA */
        case 7:
            return 14; /* LTE */
        case 11:
            return 19; /* LTE CA */
        case 13:
            return 20; /* NR */
        default:
            return 0;
    }
}

int rm_modem_radio_state(const struct rm_modem *m)
{
    if (m == NULL) {
        return 0;
    }
    if (m->session == RM_SESSION_CLOSED || m->session == RM_SESSION_PROBING) {
        return 0;
    }
    if (m->session == RM_SESSION_READY) {
        return 10;
    }
    return 1; /* initialising -> RADIO_STATE_UNAVAILABLE */
}

int rm_modem_ready(const struct rm_modem *m)
{
    return m != NULL && m->session == RM_SESSION_READY;
}

int rm_modem_is_open(const struct rm_modem *m)
{
    return m != NULL && m->fd >= 0;
}

int rm_modem_fd(const struct rm_modem *m)
{
    return m ? m->fd : -1;
}

struct at_engine *rm_modem_engine(struct rm_modem *m)
{
    return m ? m->engine : NULL;
}

/* ------------------------------------------------------------------------- */
/* Engine callbacks -> ops                                                   */
/* ------------------------------------------------------------------------- */

static void rm_on_final(void *ctx, int slot, enum at_result res, int err);
static void rm_on_response(void *ctx, int slot, const char *line);
static void rm_on_unknown_urc(void *ctx, const char *line);

/* Tell the owner the session state changed (closed/probing/init/refresh/ready). */
static void rm_set_session(struct rm_modem *m, enum rm_session next)
{
    enum rm_session prev = m->session;
    if (prev == next) {
        return;
    }
    m->session = next;
    if (m->ops.on_session && prev < RM_SESSION_READY && next >= RM_SESSION_READY) {
        m->ops.on_session(m->ops.ctx, 1);
    } else if (m->ops.on_session && prev >= RM_SESSION_READY && next < RM_SESSION_READY) {
        m->ops.on_session(m->ops.ctx, 0);
    }
}

static void rm_on_sms(void *ctx, const struct at_sms *sms)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_sms) {
        m->ops.on_sms(m->ops.ctx, sms);
    }
}

static void rm_on_ussd(void *ctx, const struct at_ussd *ussd)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_ussd) {
        m->ops.on_ussd(m->ops.ctx, ussd);
    }
}

static void rm_on_call_state(void *ctx)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_call_state) {
        m->ops.on_call_state(m->ops.ctx);
    }
}

static void rm_on_network_state(void *ctx)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_registration) {
        m->ops.on_registration(m->ops.ctx);
    }
}

static void rm_on_signal(void *ctx)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_signal) {
        m->ops.on_signal(m->ops.ctx);
    }
}

static void rm_on_time(void *ctx, const struct at_time_report *t)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m && m->ops.on_time) {
        m->ops.on_time(m->ops.ctx, t);
    }
}

/* ------------------------------------------------------------------------- */
/* Session helpers                                                           */
/* ------------------------------------------------------------------------- */

static void rm_queue_init_step(struct rm_modem *m, size_t index)
{
    struct at_engine *e = m->engine;
    int slot;

    if (index >= RM_INIT_STEPS) {
        m->job = RM_JOB_NONE;
        rm_set_session(m, RM_SESSION_REFRESH);
        m->radio_on = 1;
        rm_modem_refresh_all(m);
        return;
    }
    m->init_index = index;
    m->job = RM_JOB_INIT;
    m->job_seq = (int)index;
    rm_set_session(m, RM_SESSION_INITING);
    slot = remeizu_at_send(e, k_init_script[index].cmd, NULL);
    if (slot < 0) {
        m->consecutive_errors++;
        if (m->consecutive_errors > RM_MODEM_MAX_STALL) {
            rm_modem_restart_session(m);
            return;
        }
        m->job = RM_JOB_NONE;
        m->job_deadline_ms = 0;
        return;
    }
    m->job_slot = slot;
    m->job_deadline_ms = rm_clock_ms() + RM_JOB_TIMEOUT_MS;
}

static void rm_queue_refresh_step(struct rm_modem *m, size_t index)
{
    struct at_engine *e = m->engine;
    int slot;

    if (index >= RM_REFRESH_STEPS) {
        m->job = RM_JOB_NONE;
        m->job_deadline_ms = 0;
        if (m->session == RM_SESSION_REFRESH) {
            rm_set_session(m, RM_SESSION_READY);
        }
        return;
    }
    m->refresh_index = index;
    m->job = RM_JOB_REFRESH;
    m->job_seq = (int)index;
    slot = remeizu_at_send(e, k_refresh_script[index], NULL);
    if (slot < 0) {
        m->job = RM_JOB_NONE;
        m->job_deadline_ms = 0;
        if (m->session == RM_SESSION_REFRESH) {
            rm_set_session(m, RM_SESSION_READY);
        }
        return;
    }
    m->job_slot = slot;
    m->job_deadline_ms = rm_clock_ms() + RM_JOB_TIMEOUT_MS;
}

void rm_modem_refresh_all(struct rm_modem *m)
{
    if (m == NULL || m->engine == NULL || m->fd < 0) {
        return;
    }
    m->last_refresh_ms = rm_clock_ms();
    rm_queue_refresh_step(m, 0);
}

static void rm_close_engine(struct rm_modem *m)
{
    if (m->engine != NULL) {
        remeizu_at_cancel_all(m->engine);
        remeizu_at_engine_destroy(m->engine);
        m->engine = NULL;
    }
    if (m->fd >= 0) {
        if (m->owns_fd) {
            close(m->fd);
        }
        m->fd = -1;
        m->owns_fd = 0;
    }
}

void rm_modem_restart_session(struct rm_modem *m)
{
    if (m == NULL) {
        return;
    }
    if (m->in_feed > 0) {
        /* Defer teardown until remeizu_at_feed() unwinds to avoid engine UAF. */
        m->restart_pending = 1;
        return;
    }
    m->restart_pending = 0;
    /* Drop the channel and start over; the poll loop reopens it. */
    rm_close_engine(m);
    rm_set_session(m, RM_SESSION_CLOSED);
    m->job = RM_JOB_NONE;
    m->init_index = 0;
    m->init_started = 0;
    m->init_failures = 0;
    m->consecutive_errors = 0;
    m->radio_on = 0;
    m->job_deadline_ms = 0;
    m->last_refresh_ms = 0;
}

int rm_modem_set_radio_state(struct rm_modem *m, int on)
{
    struct at_engine *e;
    int slot;

    if (m == NULL) {
        return -1;
    }
    m->want_radio_on = on ? 1 : 0;
    if (m->engine == NULL || m->fd < 0) {
        /* Not up yet: remember the wish and let open() apply it. */
        return 0;
    }
    e = m->engine;
    /* Cancel anything queued: power transitions must not interleave. */
    remeizu_at_cancel_all(e);
    m->job = RM_JOB_NONE;
    slot = remeizu_at_send(e, on ? "AT+EFUN=1" : "AT+EFUN=0", NULL);
    if (slot < 0) {
        return -1;
    }
    m->job = on ? RM_JOB_POWER_ON : RM_JOB_POWER_OFF;
    m->job_slot = slot;
    m->job_deadline_ms = rm_clock_ms() + RM_JOB_TIMEOUT_MS;
    if (!on) {
        m->radio_on = 0;
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Open/close                                                                */
/* ------------------------------------------------------------------------- */

/* Send the alive probe ("AT"). Any final result, even ERROR because the port
 * was busy, means the AT parser is running; the init script follows on it. */
static int rm_modem_probe(struct rm_modem *m)
{
    int slot;

    if (m == NULL || m->engine == NULL) {
        return 0;
    }
    remeizu_at_cancel_all(m->engine);
    slot = remeizu_at_send(m->engine, "AT", NULL);
    if (slot < 0) {
        return 0;
    }
    m->job = RM_JOB_NONE;
    m->job_slot = slot;
    m->job_deadline_ms = rm_clock_ms() + RM_JOB_TIMEOUT_MS;
    rm_set_session(m, RM_SESSION_PROBING);
    return 1;
}

int rm_modem_open(struct rm_modem *m)
{
    struct at_callbacks cb;

    if (m == NULL) {
        return -1;
    }
    if (m->fd >= 0) {
        return 0;
    }
    m->fd = open(m->at_path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (m->fd < 0) {
        return -1;
    }
    m->owns_fd = 1;
    /* Raw 115200 8N1, matching the vendor stack. */
    struct termios tio;
    if (tcgetattr(m->fd, &tio) == 0) {
        cfmakeraw(&tio);
        cfsetispeed(&tio, B115200);
        cfsetospeed(&tio, B115200);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
        tio.c_cflag |= CS8;
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        (void)tcsetattr(m->fd, TCSANOW, &tio);
        (void)tcflush(m->fd, TCIOFLUSH);
    }

    memset(&cb, 0, sizeof(cb));
    cb.ctx = m;
    cb.on_response = rm_on_response;
    cb.on_final = rm_on_final;
    cb.on_sms = rm_on_sms;
    cb.on_ussd = rm_on_ussd;
    cb.on_call_state = rm_on_call_state;
    cb.on_network_state = rm_on_network_state;
    cb.on_signal = rm_on_signal;
    cb.on_time = rm_on_time;
    cb.on_unknown_urc = rm_on_unknown_urc;
    m->engine = remeizu_at_engine_create(m->fd, &cb);
    if (m->engine == NULL) {
        close(m->fd);
        m->fd = -1;
        return -1;
    }
    m->session = RM_SESSION_PROBING;
    m->started_ms = (int)rm_clock_ms();
    m->consecutive_errors = 0;
    if (!rm_modem_probe(m)) {
        rm_close_engine(m);
        return -1;
    }
    return 0;
}

void rm_modem_close(struct rm_modem *m)
{
    if (m == NULL) {
        return;
    }
    rm_close_engine(m);
    m->session = RM_SESSION_CLOSED;
    m->job = RM_JOB_NONE;
}

/* ------------------------------------------------------------------------- */
/* Creation                                                                  */
/* ------------------------------------------------------------------------- */

struct rm_modem *rm_modem_create(const struct rm_modem_config *cfg,
                                 const struct rm_modem_ops *ops)
{
    struct rm_modem *m = calloc(1, sizeof(*m));

    if (m == NULL) {
        return NULL;
    }
    if (cfg != NULL) {
        m->cfg = *cfg;
    } else {
        m->cfg.at_path = "/dev/ttyC0";
        m->cfg.data_name = "ccmni0";
        m->cfg.enable_media_tek_init = 1;
        m->cfg.apn_default_cid = 1;
    }
    if (m->cfg.at_path == NULL) {
        m->cfg.at_path = "/dev/ttyC0";
    }
    if (m->cfg.data_name == NULL) {
        m->cfg.data_name = "ccmni0";
    }
    if (m->cfg.apn_default_cid <= 0) {
        m->cfg.apn_default_cid = 1;
    }
    snprintf(m->at_path, sizeof(m->at_path), "%s", m->cfg.at_path);
    if (ops != NULL) {
        m->ops = *ops;
    }
    m->fd = -1;
    m->session = RM_SESSION_CLOSED;
    return m;
}

void rm_modem_destroy(struct rm_modem *m)
{
    if (m == NULL) {
        return;
    }
    rm_modem_close(m);
    free(m);
}

struct at_engine *rm_modem_attach(struct rm_modem *m, int fd)
{
    struct at_callbacks cb;

    if (m == NULL || fd < 0) {
        return NULL;
    }
    rm_close_engine(m);
    m->fd = fd;
    m->owns_fd = 0;
    memset(&cb, 0, sizeof(cb));
    cb.ctx = m;
    cb.on_response = rm_on_response;
    cb.on_final = rm_on_final;
    cb.on_sms = rm_on_sms;
    cb.on_ussd = rm_on_ussd;
    cb.on_call_state = rm_on_call_state;
    cb.on_network_state = rm_on_network_state;
    cb.on_signal = rm_on_signal;
    cb.on_time = rm_on_time;
    cb.on_unknown_urc = rm_on_unknown_urc;
    m->engine = remeizu_at_engine_create(fd, &cb);
    if (m->engine == NULL) {
        m->fd = -1;
        return NULL;
    }
    rm_set_session(m, RM_SESSION_READY);
    m->radio_on = 1;
    return m->engine;
}

void rm_modem_set_ops(struct rm_modem *m, const struct rm_modem_ops *ops)
{
    if (m == NULL) {
        return;
    }
    m->ops = (ops != NULL) ? *ops : (struct rm_modem_ops){ 0 };
    /* Context belongs to whoever installed the callbacks. */
    if (m->engine != NULL) {
        struct at_callbacks cb;
        memset(&cb, 0, sizeof(cb));
        cb.ctx = m;
        cb.on_response = rm_on_response;
        cb.on_final = rm_on_final;
        cb.on_sms = rm_on_sms;
        cb.on_ussd = rm_on_ussd;
        cb.on_call_state = rm_on_call_state;
        cb.on_network_state = rm_on_network_state;
        cb.on_signal = rm_on_signal;
        cb.on_time = rm_on_time;
        cb.on_unknown_urc = rm_on_unknown_urc;
        remeizu_at_engine_set_callbacks(m->engine, &cb);
    }
}

void rm_modem_set_sim_status(struct rm_modem *m, int status)
{
    if (m != NULL && m->engine != NULL) {
        remeizu_at_set_sim_status(m->engine, status);
        if (m->ops.on_sim_status) {
            m->ops.on_sim_status(m->ops.ctx);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Response/final handling                                                   */
/* ------------------------------------------------------------------------- */

static void rm_on_response(void *ctx, int slot, const char *line)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m == NULL) {
        return;
    }
    if (m->ops.on_command_response) {
        m->ops.on_command_response(m->ops.ctx, slot, line);
    }
    /* +CPIN? answered anywhere refreshes the SIM cache. */
    if (strncmp(line, "+CPIN", 5) == 0) {
        int st = remeizu_at_parse_cpin(line);
        remeizu_at_set_sim_status(m->engine, st);
        if (m->ops.on_sim_status) {
            m->ops.on_sim_status(m->ops.ctx);
        }
    }
}

static void rm_on_final(void *ctx, int slot, enum at_result res, int err)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    enum rm_job_kind job;

    (void)err;
    if (m == NULL) {
        return;
    }
    job = m->job;
    if (slot != m->job_slot) {
        /* Not the command the state machine is waiting for: hand it to the
         * owner (the RIL) and leave the session alone. */
        if (m->ops.on_command_final) {
            m->ops.on_command_final(m->ops.ctx, slot, res, err);
        }
        return;
    }
    /* A bring-up step finished: the owner may still have state to update
     * (e.g. the SIM cache), but the session machine owns the transition. */
    if (m->ops.on_command_final) {
        m->ops.on_command_final(m->ops.ctx, slot, res, err);
    }

    if (res == AT_RESULT_OK || res == AT_RESULT_CME_ERROR || res == AT_RESULT_ERROR) {
        if (res == AT_RESULT_OK) {
            m->consecutive_errors = 0;
        } else {
            m->consecutive_errors++;
        }
    }

    switch (job) {
        case RM_JOB_INIT: {
            const struct rm_init_step *step = &k_init_script[m->job_seq];
            int ok = (res == AT_RESULT_OK);
            if (!ok && step->critical) {
                m->init_failures++;
                if (m->init_failures >= 3) {
                    rm_modem_restart_session(m);
                    return;
                }
                /* Restart the script from the top. */
                rm_queue_init_step(m, 0);
                return;
            }
            rm_queue_init_step(m, (size_t)m->job_seq + 1);
            break;
        }
        case RM_JOB_POWER_ON:
            m->radio_on = (res == AT_RESULT_OK);
            m->job = RM_JOB_NONE;
            m->job_deadline_ms = 0;
            if (m->cfg.enable_media_tek_init) {
                rm_set_session(m, RM_SESSION_REFRESH);
                rm_modem_refresh_all(m);
            } else {
                rm_set_session(m, RM_SESSION_READY);
            }
            break;
        case RM_JOB_POWER_OFF:
            m->radio_on = 0;
            m->job = RM_JOB_NONE;
            rm_set_session(m, RM_SESSION_PROBING);
            break;
        case RM_JOB_REFRESH:
            rm_queue_refresh_step(m, (size_t)m->job_seq + 1);
            break;
        case RM_JOB_NONE:
        default:
            m->job = RM_JOB_NONE;
            m->job_deadline_ms = 0;
            if (m->session == RM_SESSION_REFRESH) {
                rm_set_session(m, RM_SESSION_READY);
            } else if (m->session == RM_SESSION_PROBING) {
                /* The probe answered; the port is alive. Start the real init. */
                rm_queue_init_step(m, 0);
            }
            break;
    }
    if (m->session == RM_SESSION_READY) {
        m->job_deadline_ms = 0;
    }
}

/* ------------------------------------------------------------------------- */
/* Feed / poll                                                               */
/* ------------------------------------------------------------------------- */

void rm_modem_feed(struct rm_modem *m, const uint8_t *data, size_t len)
{
    if (m == NULL || m->engine == NULL) {
        return;
    }
    m->in_feed++;
    (void)remeizu_at_feed(m->engine, data, len);
    m->in_feed--;
    if (m->in_feed == 0 && m->restart_pending) {
        rm_modem_restart_session(m);
    }
}

int rm_modem_poll(struct rm_modem *m)
{
    if (m == NULL) {
        return 100;
    }
    if (m->fd < 0) {
        /* Reopen lazily; the RIL reader loop will notice the new fd. */
        if (rm_modem_open(m) != 0) {
            return 500;
        }
    }
    if (m->consecutive_errors > RM_MODEM_MAX_STALL) {
        rm_modem_restart_session(m);
        return 500;
    }
    /* Abandon a bring-up step the modem never answered. This is the only way
     * out of a wedged init sequence: the port itself stays writable. */
    if (m->job != RM_JOB_NONE && m->job_deadline_ms != 0 &&
        rm_clock_ms() > m->job_deadline_ms) {
        if (m->engine != NULL && remeizu_at_slot_active(m->engine, m->job_slot)) {
            remeizu_at_cancel(m->engine, m->job_slot);
        }
        m->job = RM_JOB_NONE;
        m->job_deadline_ms = 0;
        m->consecutive_errors++;
        if (m->consecutive_errors > RM_MODEM_MAX_STALL) {
            rm_modem_restart_session(m);
            return 500;
        }
        if (m->session == RM_SESSION_INITING) {
            /* Skip to the next step rather than restarting the whole script
             * for one silent command. */
            rm_queue_init_step(m, m->init_index + 1);
        } else if (m->session == RM_SESSION_REFRESH) {
            rm_queue_refresh_step(m, m->refresh_index + 1);
        }
    }
    if (m->session == RM_SESSION_READY &&
        rm_clock_ms() - m->last_refresh_ms > RM_REFRESH_INTERVAL_MS) {
        rm_modem_refresh_all(m);
    }
    switch (m->session) {
        case RM_SESSION_PROBING:
        case RM_SESSION_INITING:
        case RM_SESSION_REFRESH:
            return 20;
        case RM_SESSION_READY:
        default:
            return 250;
    }
}

static void rm_on_unknown_urc(void *ctx, const char *line)
{
    struct rm_modem *m = (struct rm_modem *)ctx;
    if (m != NULL && m->ops.on_unknown_urc) {
        m->ops.on_unknown_urc(m->ops.ctx, line);
    }
}

void rm_modem_feed_str(struct rm_modem *m, const char *text)
{
    if (m == NULL || text == NULL) {
        return;
    }
    rm_modem_feed(m, (const uint8_t *)text, strlen(text));
}

void rm_modem_expire_job(struct rm_modem *m)
{
    if (m != NULL) {
        rm_clock_advance(RM_JOB_TIMEOUT_MS * 4);
    }
}

int rm_modem_current_slot(const struct rm_modem *m)
{
    if (m == NULL || m->job == RM_JOB_NONE) {
        return -1;
    }
    return m->job_slot;
}

int rm_modem_pending_or_zero(const struct rm_modem *m)
{
    if (m == NULL || m->engine == NULL) {
        return 0;
    }
    return remeizu_at_pending_count(m->engine);
}

int rm_modem_session_state(const struct rm_modem *m)
{
    return m ? (int)m->session : 0;
}

int rm_modem_run_init(struct rm_modem *m, int fd, int timeout_ms)
{
    long long deadline = rm_clock_ms() + timeout_ms;
    char buf[512];

    if (m == NULL || fd < 0) {
        return -1;
    }
    if (m->engine == NULL) {
        m->fd = fd;
        m->owns_fd = 0;
        struct at_callbacks cb;
        memset(&cb, 0, sizeof(cb));
        cb.ctx = m;
        cb.on_response = rm_on_response;
        cb.on_final = rm_on_final;
        cb.on_sms = rm_on_sms;
        cb.on_ussd = rm_on_ussd;
        cb.on_call_state = rm_on_call_state;
        cb.on_network_state = rm_on_network_state;
        cb.on_signal = rm_on_signal;
        cb.on_time = rm_on_time;
        cb.on_unknown_urc = rm_on_unknown_urc;
        m->engine = remeizu_at_engine_create(fd, &cb);
        if (m->engine == NULL) {
            m->fd = -1;
            return -1;
        }
    } else {
        m->fd = fd;
        m->owns_fd = 0;
        remeizu_at_engine_set_fd(m->engine, fd);
    }
    m->job = RM_JOB_NONE;
    m->consecutive_errors = 0;
    m->init_index = 0;
    m->refresh_index = 0;
    m->init_started = 0;
    m->init_failures = 0;
    /* Kick off the probe; the loop below advances one step at a time. */
    if (!rm_modem_probe(m)) {
        return -1;
    }
    while (m->session != RM_SESSION_READY) {
        long long now = rm_clock_ms();
        if (now >= deadline) {
            break;
        }
        long long rem = deadline - now;
        int wait_ms = (rem > 20) ? 20 : (int)rem;
        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        int prc = poll(&pfd, 1, wait_ms);
        if (prc > 0 && (pfd.revents & POLLIN)) {
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n > 0) {
                rm_modem_feed(m, (const uint8_t *)buf, (size_t)n);
                if (m->session == RM_SESSION_READY) {
                    return 0;
                }
                (void)rm_modem_poll(m);
                continue;
            }
            if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) {
                break;
            }
        } else if (prc > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            break;
        }
        (void)rm_modem_poll(m);
    }
    return (m->session == RM_SESSION_READY) ? 0 : -1;
}
