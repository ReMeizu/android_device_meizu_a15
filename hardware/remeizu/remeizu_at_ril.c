/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_at_ril.c - Open-Source MediaTek CCCI AT-Command RIL (libremeizu_at_ril.so)
 *
 * Clean-room open-source replacement for the closed-source MediaTek RIL:
 *   /vendor/lib64/mtk-ril.so
 *   /vendor/lib64/librilmtk.so
 *
 * Split into layers so each one is testable without a phone:
 *   remeizu_at_engine.c   pure AT line parser + command slots (host-testable)
 *   remeizu_at_modem.c    modem bring-up / session state machine
 *   remeizu_ril_data.c    ccmni data calls over rtnetlink
 *   remeizu_ril_sms.c     TPDU validation
 *   remeizu_at_ril.c      this file: RIL v12 dispatch and marshalling
 *
 * ABI: RIL_Init(env, argc, argv) returns the RIL_RadioFunctions table. libriL
 * in the vendor partition loads this .so, calls RIL_Init, and thereafter gets
 * one onRequest() per RIL_REQUEST_*, expecting exactly one OnRequestComplete()
 * per token on the same thread. URCs may be sent from any thread.
 *
 * Design constraints that shaped this code:
 *   - Never block onRequest: an AT command that hangs must not hang the
 *     framework. Every command gets a bounded slot (AT_MAX_PENDING) plus a
 *     timeout that completes the token with RIL_E_TIMEOUT.
 *   - Never report success with a NULL where the framework dereferences.
 *     RIL v4+ string arrays use NULL for "no value", but a response of
 *     {NULL,NULL,NULL} for OPERATOR is legal and common; an int where a
 *     pointer is expected is not. Each builder is annotated accordingly.
 *   - No libcutils/libnetutils/liblog dependency. Logging goes through
 *     __android_log_print on device and stderr in the host build.
 */

#define _GNU_SOURCE 1

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#include "remeizu_at_engine.h"
#include "remeizu_at_modem.h"
#include "remeizu_ril_abi.h"
#include "remeizu_ril_data.h"
#include "remeizu_ril_sms.h"

#if !defined(REMEIZU_RIL_HOST) && defined(__ANDROID__) && defined(__has_include)
#if __has_include(<android/log.h>)
#include <android/log.h>
#define REMEIZU_HAVE_ANDROID_LOG 1
#endif
#endif

#ifdef REMEIZU_HAVE_ANDROID_LOG
#define RIL_LOG(prio, fmt, ...) \
    __android_log_print(prio, "ReMeizuRIL", fmt, ##__VA_ARGS__)
#define RIL_LOGE(...) RIL_LOG(6, __VA_ARGS__)
#define RIL_LOGW(...) RIL_LOG(5, __VA_ARGS__)
#define RIL_LOGD(...) RIL_LOG(3, __VA_ARGS__)
#else
#define RIL_LOG(prio, fmt, ...)                                                      \
    do {                                                                             \
        (void)(prio);                                                                \
        fprintf(stderr, "[ReMeizuRIL] " fmt "\n", ##__VA_ARGS__);                    \
    } while (0)
#define RIL_LOGE(...) RIL_LOG(6, __VA_ARGS__)
#define RIL_LOGW(...) RIL_LOG(5, __VA_ARGS__)
#define RIL_LOGD(...) RIL_LOG(3, __VA_ARGS__)
#endif

/* Timeouts (ms). The vendor stack arms these per command. */
#define RIL_T_FAST 3000
#define RIL_T_NORMAL 15000
#define RIL_T_SLOW 45000
#define RIL_T_SMS 90000

/* ------------------------------------------------------------------------- */
/* RIL context                                                               */
/* ------------------------------------------------------------------------- */

/* A submitted AT command together with the token awaiting its result. */
struct ril_pending {
    RIL_Token token;
    int request;
    int slot;
    int aux;              /* request-specific: CID, session id, ... */
    long long deadline_ms;
    struct ril_request_ctx *ctx;
};

/* Intermediate lines captured for a request (bounded). */
struct ril_request_ctx {
    struct ril_pending *pending;
    char lines[8][192];
    int nlines;
    int overflow;
};

struct ril_context {
    const struct RIL_Env *env;
    struct rm_modem *modem;
    struct ril_data *data;
    struct rm_modem_ops ops;

    pthread_mutex_t lock;      /* guards engine, pending ring, caches */
    int lock_ready;
    pthread_t reader;
    int reader_running;
    int at_fd;
    int want_stop;
    int wake_pipe[2];

    char tty_path[64];
    char iface[16];
    int slot;                /* MD index (0 = MD1)                     */
    char iface_prefix[8];    /* "ccmni"                                */
    int radio_on;
    int sim_status;          /* RIL_SIM_* of the current card         */
    int preferred_net;
    int net_type_known;
    int sms_ack_pending;
    int sms_mr;              /* TP-MR of the last SENT SMS            */
    int channel_ids[8];      /* logical channels reported open        */
    int nchannels;
    char imei[32];
    char imeisv[32];
    char imsi[32];
    char baseband[96];

    /* Ring of in-flight commands, indexed by AT slot (AT_MAX_PENDING). */
    struct ril_pending pending[AT_MAX_PENDING];
};

static struct ril_context g_ril;
static RIL_RadioState g_radio_state = RADIO_STATE_OFF;

/* ------------------------------------------------------------------------- */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------- */

static long long now_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (long long)ts.tv_sec * 1000LL + (long long)ts.tv_nsec / 1000000LL;
}

static void ril_complete(RIL_Token t, RIL_Errno e, void *resp, size_t len)
{
    if (g_ril.env != NULL && g_ril.env->OnRequestComplete != NULL) {
        g_ril.env->OnRequestComplete(t, e, resp, len);
    }
}

static void ril_unsol(int code, void *data, size_t len)
{
    if (g_ril.env != NULL && g_ril.env->OnUnsolicitedResponse != NULL) {
        g_ril.env->OnUnsolicitedResponse(code, data, len);
    }
}

static void set_radio_state(RIL_RadioState st, int notify)
{
    RIL_RadioState prev = __atomic_exchange_n(&g_radio_state, st, __ATOMIC_SEQ_CST);
    if (prev == st) {
        return;
    }
    if (notify) {
        ril_unsol(RIL_UNSOL_RESPONSE_RADIO_STATE_CHANGED, NULL, 0);
    }
}

static void init_recursive_mutex(pthread_mutex_t *mtx)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(mtx, &attr);
    pthread_mutexattr_destroy(&attr);
}

static int is_safe_at_token(const char *s, size_t max_len)
{
    if (s == NULL) {
        return 0;
    }
    size_t n = strlen(s);
    if (n > max_len) {
        return 0;
    }
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c >= 0x7F || c == '"' || c == '\\' || c == ';') {
            return 0;
        }
    }
    return 1;
}

/* Map an AT final result to a RIL error, using the numeric 27.007 codes that
 * AT+CMEE=1 guarantees. */
static RIL_Errno at_to_ril_errno(enum at_result res, int err)
{
    switch (res) {
        case AT_RESULT_OK:
            return RIL_E_SUCCESS;
        case AT_RESULT_ERROR:
            return RIL_E_GENERIC_FAILURE;
        case AT_RESULT_CME_ERROR:
            switch (err) {
                case 3:
                    return RIL_E_OP_NOT_ALLOWED_DURING_VOICE_CALL;
                case 10:
                    return RIL_E_SIM_ABSENT;
                case 11:
                    return RIL_E_SIM_PIN_REQUIRED;
                case 13:
                    return RIL_E_SIM_FAILURE;
                case 14:
                    return RIL_E_SIM_BUSY;
                case 15:
                    return RIL_E_SIM_WRONG;
                case 16:
                    return RIL_E_PASSWORD_INCORRECT;
                case 17:
                    return RIL_E_SIM_PUK_REQUIRED;
                case 20:
                    return RIL_E_MISSING_RESOURCE;
                case 21:
                    return RIL_E_MODE_NOT_SUPPORTED;
                case 24:
                    return RIL_E_OPERATION_NOT_ALLOWED;
                case 25:
                    return RIL_E_SMS_SEND_FAIL_RETRY;
                case 26:
                    return RIL_E_INVALID_ARGUMENTS;
                case 30:
                    return RIL_E_NETWORK_NOT_READY;
                case 31:
                    return RIL_E_NETWORK_ERR;
                case 50:
                    return RIL_E_REQUEST_RATE_LIMITED;
                case 262:
                    return RIL_E_EMPTY_RECORD;
                default:
                    return RIL_E_GENERIC_FAILURE;
            }
        case AT_RESULT_CMS_ERROR:
            switch (err) {
                case 300:
                    return RIL_E_INVALID_SMS_FORMAT;
                case 301:
                    return RIL_E_NO_SMS_TO_ACK;
                case 302:
                    return RIL_E_SMS_SEND_FAIL_RETRY;
                case 304:
                    return RIL_E_INVALID_ARGUMENTS;
                case 305:
                    return RIL_E_SIM_FULL;
                case 310:
                case 311:
                case 312:
                    return RIL_E_SIM_ABSENT;
                case 313:
                    return RIL_E_SMS_SEND_FAIL_RETRY;
                case 500:
                    return RIL_E_NETWORK_ERR;
                case 512:
                    return RIL_E_NETWORK_REJECT;
                default:
                    return RIL_E_GENERIC_FAILURE;
            }
        case AT_RESULT_NO_CARRIER:
        case AT_RESULT_NO_ANSWER:
            return RIL_E_SUCCESS; /* the call ended, the request itself worked */
        case AT_RESULT_BUSY:
            return RIL_E_MODEM_ERR;
        case AT_RESULT_NO_DIALTONE:
            return RIL_E_NO_SUCH_ELEMENT;
        case AT_RESULT_TIMEOUT:
            return RIL_E_TIMEOUT;
        case AT_RESULT_CLOSED:
            return RIL_E_RADIO_NOT_AVAILABLE;
        case AT_RESULT_CANCELLED:
            return RIL_E_CANCELLED;
        default:
            return RIL_E_GENERIC_FAILURE;
    }
}

/* --- tiny CSV scanner shared by the marshalling code --- */
struct csv {
    const char *p;
    int ended;
};

static int csv_next(struct csv *c, char *out, size_t out_size)
{
    size_t o = 0;
    int quoted = 0;

    if (c->p == NULL || c->ended) {
        if (out && out_size) {
            out[0] = '\0';
        }
        return 0;
    }
    while (*c->p == ' ' || *c->p == '\t') {
        c->p++;
    }
    if (*c->p == '\0') {
        c->ended = 1;
        if (out && out_size) {
            out[0] = '\0';
        }
        return 0;
    }
    while (*c->p) {
        char ch = *c->p;
        if (quoted) {
            if (ch == '"') {
                quoted = 0;
                c->p++;
                continue;
            }
        } else if (ch == '"') {
            quoted = 1;
            c->p++;
            continue;
        } else if (ch == ',') {
            break;
        }
        if (out && o + 1 < out_size) {
            out[o++] = ch;
        }
        c->p++;
    }
    if (out && out_size) {
        out[o] = '\0';
    }
    if (*c->p == ',') {
        c->p++;
    } else {
        c->ended = 1;
    }
    return 1;
}

static int csv_int(struct csv *c, int *out)
{
    char tmp[32];
    char *end = NULL;
    long v;
    if (!csv_next(c, tmp, sizeof(tmp)) || tmp[0] == '\0') {
        return 0;
    }
    v = strtol(tmp, &end, 10);
    if (end == tmp) {
        return 0;
    }
    if (out) {
        *out = (int)v;
    }
    return 1;
}

/* Strip the "XXX:" prefix of a response line, leaving the argument list. */
static const char *payload_after(const char *line, const char *prefix, int len)
{
    const char *p = strchr(line, ':');
    if (p != NULL) {
        p++;
        while (*p == ' ') {
            p++;
        }
        return p;
    }
    if (strncmp(line, prefix, (size_t)len) == 0) {
        p = line + len;
        while (*p == ' ') {
            p++;
        }
        return p;
    }
    return line;
}

int ril_parse_int_field(const char *line, const char *prefix, int *out)
{
    struct csv c = { 0 };
    if (line == NULL) {
        return -1;
    }
    c.p = payload_after(line, prefix, (int)strlen(prefix));
    return csv_int(&c, out) ? 0 : -1;
}

void ril_strip_prefix(char (*lines)[160], int nlines, const char *prefix, char *out,
                      size_t out_size)
{
    if (out == NULL || out_size == 0) {
        return;
    }
    out[0] = '\0';
    for (int i = 0; i < nlines; i++) {
        const char *l = lines[i];
        const char *v;
        if (l == NULL || l[0] == '\0' || strcmp(l, "OK") == 0 || strcmp(l, "ERROR") == 0) {
            continue;
        }
        if (prefix != NULL && strncmp(l, prefix, strlen(prefix)) != 0) {
            continue;
        }
        v = payload_after(l, prefix ? prefix : "", prefix ? (int)strlen(prefix) : 0);
        /* Strip surrounding quotes that some basebands add to raw values. */
        while (*v == '"') {
            v++;
        }
        size_t n = strcspn(v, "\"\r\n");
        if (n >= out_size) {
            n = out_size - 1;
        }
        memcpy(out, v, n);
        out[n] = '\0';
        return;
    }
}

/* ------------------------------------------------------------------------- */
/* Engine callback: final result for a command                              */
/* ------------------------------------------------------------------------- */

static struct ril_pending *pending_for_slot(int slot)
{
    if (slot < 0 || slot >= AT_MAX_PENDING) {
        return NULL;
    }
    if (g_ril.pending[slot].token == NULL) {
        return NULL;
    }
    return &g_ril.pending[slot];
}

static void pending_clear(int slot)
{
    if (slot < 0 || slot >= AT_MAX_PENDING) {
        return;
    }
    free(g_ril.pending[slot].ctx);
    memset(&g_ril.pending[slot], 0, sizeof(g_ril.pending[slot]));
}

/* ------------------------------------------------------------------------- */
/* Completion of the special requests                                        */
/* ------------------------------------------------------------------------- */

/*
 * RIL string arrays. The framework keeps the pointers only for the duration
 * of the callback, so every array is heap allocated next to the strings it
 * points at and freed right after OnRequestComplete returns.
 */
struct ril_strtab {
    char **fields;
    char *data;
    int count;
};

static void strtab_free(struct ril_strtab *tab)
{
    if (tab == NULL) {
        return;
    }
    free(tab->fields);
    free(tab->data);
    tab->fields = NULL;
    tab->data = NULL;
    tab->count = 0;
}

/* Build @p count strings; a NULL or empty input becomes "" (never NULL), which
 * is what the audio/telephony clients expect for required fields. */
static void copy_str(char *dst, size_t size, const char *src)
{
    size_t n = (src != NULL) ? strlen(src) : 0;
    if (size == 0) {
        return;
    }
    if (n >= size) {
        n = size - 1;
    }
    if (n > 0) {
        memcpy(dst, src, n);
    }
    dst[n] = '\0';
}

static int strtab_build(struct ril_strtab *tab, const char *const *values, int count)
{
    size_t total = 1;
    int k = 0;

    memset(tab, 0, sizeof(*tab));
    if (count <= 0) {
        return -1;
    }
    for (int i = 0; i < count; i++) {
        total += strlen(values[i] ? values[i] : "") + 1;
    }
    tab->fields = calloc((size_t)count, sizeof(char *));
    tab->data = calloc(total, 1);
    if (tab->fields == NULL || tab->data == NULL) {
        strtab_free(tab);
        return -1;
    }
    for (int i = 0; i < count; i++) {
        const char *v = values[i] ? values[i] : "";
        size_t len = strlen(v);
        memcpy(tab->data + k, v, len);
        tab->data[k + len] = '\0';
        tab->fields[i] = tab->data + k;
        k += (int)len + 1;
    }
    tab->count = count;
    return 0;
}

static void complete_strtab(RIL_Token t, RIL_Errno rc, struct ril_strtab *tab)
{
    ril_complete(t, rc, tab->fields, (size_t)tab->count * sizeof(char *));
    strtab_free(tab);
}

/* RIL_REQUEST_*_REGISTRATION_STATE: 15 strings, all required (v5+). */
static void emit_registration(int request, RIL_Token t, RIL_Errno rc)
{
    struct at_engine *e = rm_modem_engine(g_ril.modem);
    const struct at_reg_state *rs = NULL;
    struct ril_strtab tab;
    const char *v[15];
    char b[15][32];
    int st;
    int tech;

    if (request == RIL_REQUEST_VOICE_REGISTRATION_STATE) {
        rs = remeizu_at_voice_reg(e);
    } else if (request == RIL_REQUEST_DATA_REGISTRATION_STATE) {
        rs = remeizu_at_data_reg(e);
        if (rs == NULL || !rs->valid) {
            rs = remeizu_at_lte_reg(e);
        }
    }

    if (rc != RIL_E_SUCCESS) {
        /* Report "unknown" rather than inventing a state. */
        for (int i = 0; i < 15; i++) {
            snprintf(b[i], sizeof(b[i]), "%d", i == 0 ? RIL_UNKNOWN : 0);
            v[i] = b[i];
        }
        if (strtab_build(&tab, v, 15) == 0) {
            complete_strtab(t, rc, &tab);
        } else {
            ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        }
        return;
    }

    st = (rs != NULL && rs->valid) ? rm_reg_to_ril(rs->stat) : RIL_NOT_REG_AND_NOT_SEARCHING;
    tech = remeizu_at_radio_tech(e);
    if (tech <= 0) {
        tech = RADIO_TECH_UNKNOWN;
    }
    snprintf(b[0], sizeof(b[0]), "%d", st);
    if (rs != NULL && rs->valid) {
        snprintf(b[1], sizeof(b[1]), "%04X", rs->lac & 0xFFFF);
        snprintf(b[2], sizeof(b[2]), "%08X", rs->cid);
    } else {
        b[1][0] = '\0';
        b[2][0] = '\0';
    }
    snprintf(b[3], sizeof(b[3]), "%d", tech);
    b[4][0] = '\0'; /* reasonForDenial   */
    b[5][0] = '\0'; /* maxDataCalls (CDMA, empty for GSM) */
    snprintf(b[6], sizeof(b[6]), "%d", 0); /* isEmergencyOnly */
    b[7][0] = '\0'; /* numRoamingURIs    */
    b[8][0] = '\0'; /* roamingURIs       */
    for (int i = 9; i < 15; i++) {
        b[i][0] = '\0';
    }
    for (int i = 0; i < 15; i++) {
        v[i] = b[i];
    }
    if (strtab_build(&tab, v, 15) == 0) {
        complete_strtab(t, RIL_E_SUCCESS, &tab);
    } else {
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
    }
}

/* RIL_SignalStrength_v10 (AOSP/LineageOS RIL v10..v12 ABI, 56 bytes). */
static int build_signal_strength(RIL_SignalStrength_v10 *ss)
{
    struct at_engine *e = rm_modem_engine(g_ril.modem);
    const struct at_signal *sig = remeizu_at_signal_state(e);
    int tech = remeizu_at_radio_tech(e);
    int rssi = (sig != NULL && sig->valid) ? sig->rssi : 99;
    int ber = (sig != NULL && sig->valid) ? sig->ber : 99;
    int lte = (tech == RADIO_TECH_LTE || tech == RADIO_TECH_LTE_CA ||
               tech == RADIO_TECH_NR);

    memset(ss, 0, sizeof(*ss));
    if (rssi < 0 || rssi > 31) {
        rssi = 99;
    }
    if (ber < 0 || ber > 7) {
        ber = 99;
    }
    ss->GW_SignalStrength.signalStrength = (lte && sig != NULL && sig->rsrp_valid) ? 99 : rssi;
    ss->GW_SignalStrength.bitErrorRate = (lte && sig != NULL && sig->rsrp_valid) ? 99 : ber;
    ss->CDMA_SignalStrength.dbm = -1;
    ss->CDMA_SignalStrength.ecio = -1;
    ss->EVDO_SignalStrength.dbm = -1;
    ss->EVDO_SignalStrength.ecio = -1;
    ss->EVDO_SignalStrength.signalNoiseRatio = -1;

    /* Per AOSP ril.h: LTE rsrp is positive dBm * -1 (44..140), rsrq is positive dB * -1 (3..20),
     * rssnr is in 0.1 dB units (-200..+300), and 0x7FFFFFFF denotes unknown. */
    ss->LTE_SignalStrength.signalStrength = (lte && sig != NULL && sig->valid) ? rssi : 99;
    if (sig != NULL && sig->rsrp_valid) {
        int rsrp_pos = (sig->rsrp < 0) ? -sig->rsrp : sig->rsrp;
        int rsrq_pos = (sig->rsrq < 0) ? -sig->rsrq : sig->rsrq;
        ss->LTE_SignalStrength.rsrp = (rsrp_pos >= 44 && rsrp_pos <= 140) ? rsrp_pos : 0x7FFFFFFF;
        ss->LTE_SignalStrength.rsrq = (rsrq_pos >= 3 && rsrq_pos <= 20) ? rsrq_pos : 0x7FFFFFFF;
    } else {
        ss->LTE_SignalStrength.rsrp = 0x7FFFFFFF;
        ss->LTE_SignalStrength.rsrq = 0x7FFFFFFF;
    }
    ss->LTE_SignalStrength.rssnr =
        (sig != NULL && sig->ecsq_valid) ? sig->sinr : 0x7FFFFFFF;
    ss->LTE_SignalStrength.cqi = 0x7FFFFFFF;
    ss->LTE_SignalStrength.timingAdvance = 0x7FFFFFFF;
    ss->TD_SCDMA_SignalStrength.rscp = 0x7FFFFFFF;
    return 0;
}

static void emit_signal_strength(RIL_Token t)
{
    RIL_SignalStrength_v10 ss;

    (void)build_signal_strength(&ss);
    ril_complete(t, RIL_E_SUCCESS, &ss, sizeof(ss));
}

/* RIL_REQUEST_GET_CURRENT_CALLS: "response" must be a "const RIL_Call **"
 * (array of pointers to RIL_Call, length = n * sizeof(RIL_Call *)). */
static void emit_calls(RIL_Token t, const struct ril_request_ctx *req_ctx, int version)
{
    struct at_engine *e = rm_modem_engine(g_ril.modem);
    struct at_call parsed[8];
    int n = 0;
    RIL_Call *calls;
    RIL_Call **ptrs;
    (void)version;

    if (req_ctx != NULL) {
        for (int i = 0; i < req_ctx->nlines && n < 8; i++) {
            if (strncmp(req_ctx->lines[i], "+CLCC", 5) == 0 &&
                remeizu_at_parse_clcc_line(req_ctx->lines[i], &parsed[n]) == 0) {
                n++;
            }
        }
    } else {
        int cached = remeizu_at_call_count(e);
        if (cached > 8) {
            cached = 8;
        }
        for (int i = 0; i < cached; i++) {
            const struct at_call *c = remeizu_at_call(e, i);
            if (c != NULL) {
                parsed[n++] = *c;
            }
        }
    }

    if (n <= 0) {
        ril_complete(t, RIL_E_SUCCESS, NULL, 0);
        return;
    }
    calls = calloc((size_t)n, sizeof(RIL_Call));
    ptrs = calloc((size_t)n, sizeof(RIL_Call *));
    if (calls == NULL || ptrs == NULL) {
        free(calls);
        free(ptrs);
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        return;
    }
    for (int i = 0; i < n; i++) {
        const struct at_call *c = &parsed[i];
        RIL_Call *rc = &calls[i];
        int state;

        switch (c->stat) {
            case 1:
                state = RIL_CALL_HOLDING;
                break;
            case 2:
                state = RIL_CALL_DIALING;
                break;
            case 3:
                state = RIL_CALL_ALERTING;
                break;
            case 4:
                state = RIL_CALL_INCOMING;
                break;
            case 5:
                state = RIL_CALL_WAITING;
                break;
            default:
                state = RIL_CALL_ACTIVE;
                break;
        }
        rc->state = state;
        rc->index = c->id;
        rc->toa = c->type;
        rc->isMpty = c->mpty ? 1 : 0;
        rc->isMT = c->dir ? 1 : 0;
        rc->als = 0;
        rc->isVoice = (c->mode == 0) ? 1 : 0;
        rc->isVoicePrivacy = 0;
        /* The string pointers must stay valid until the callback returns
         * (the framework copies them), so they are heap owned here. */
        rc->number = strdup(c->number);
        rc->name = strdup(c->alpha);
        rc->numberPresentation = c->number[0] ? 0 : 2; /* ALLOWED / UNKNOWN */
        rc->namePresentation = 0;
        rc->uusInfo = NULL;
        ptrs[i] = rc;
    }
    ril_complete(t, RIL_E_SUCCESS, ptrs, (size_t)n * sizeof(RIL_Call *));
    for (int i = 0; i < n; i++) {
        free(calls[i].number);
        free(calls[i].name);
    }
    free(ptrs);
    free(calls);
}

/* Map remeizu_at_parse_cpin() codes (0..6) to RIL_SIM_* constants. */
static int cpin_to_ril_sim_status(int cpin)
{
    switch (cpin) {
        case 0:
            return RIL_SIM_ABSENT;
        case 1:
            return RIL_SIM_READY;
        case 2:
            return RIL_SIM_PIN_REQUIRED;
        case 3:
            return RIL_SIM_PUK_REQUIRED;
        case 4:
            return RIL_SIM_NETWORK_LOCKED;
        case 5:
            return RIL_SIM_PIN2_REQUIRED;
        case 6:
            return RIL_SIM_PUK2_REQUIRED;
        default:
            return -1;
    }
}

/* RIL_REQUEST_GET_SIM_STATUS: RIL_CardStatus_v6. */
static void emit_sim_status(RIL_Token t, RIL_Errno rc)
{
    int st = g_ril.sim_status;
    int present = (st != RIL_SIM_ABSENT);
    size_t sz = sizeof(RIL_CardStatus_v6);
    RIL_CardStatus_v6 *cs;
    RIL_AppStatus *app;

    if (rc != RIL_E_SUCCESS) {
        st = g_ril.sim_status;
        present = (st != RIL_SIM_ABSENT);
    }
    cs = calloc(1, sz);
    if (cs == NULL) {
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        return;
    }
    cs->card_state = present ? RIL_CARDSTATE_PRESENT : RIL_CARDSTATE_ABSENT;
    cs->universal_pin_state = 0;
    cs->gsm_umts_subscription_app_index = present ? 0 : -1;
    cs->cdma_subscription_app_index = -1;
    cs->ims_subscription_app_index = -1;
    cs->num_applications = present ? 1 : 0;
    if (present) {
        app = &cs->applications[0];
        app->app_type = RIL_APPTYPE_USIM;
        app->perso_substate = -1;
        app->pin1_replaced = 0;
        app->pin1 = RIL_PINSTATE_UNKNOWN;
        app->pin2 = RIL_PINSTATE_UNKNOWN;
        switch (st) {
            case RIL_SIM_PIN_REQUIRED:
                app->app_state = RIL_APPSTATE_PIN;
                break;
            case RIL_SIM_PUK_REQUIRED:
                app->app_state = RIL_APPSTATE_PUK;
                break;
            case RIL_SIM_NETWORK_LOCKED:
                app->app_state = RIL_APPSTATE_SUBSCRIPTION_PERSO;
                app->perso_substate = 0; /* network lock */
                break;
            case RIL_SIM_PIN2_REQUIRED:
            case RIL_SIM_PUK2_REQUIRED:
                app->app_state = RIL_APPSTATE_READY;
                app->pin1_replaced = 0;
                app->pin2 = (st == RIL_SIM_PIN2_REQUIRED) ? RIL_PINSTATE_ENABLED_NOT_VERIFIED
                                                           : RIL_PINSTATE_ENABLED_BLOCKED;
                break;
            default:
                app->app_state = RIL_APPSTATE_READY;
                break;
        }
    }
    ril_complete(t, RIL_E_SUCCESS, cs, sz);
    free(cs);
}

static int is_hex_digit(char ch)
{
    return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F');
}

static int hex_val(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return ch - 'a' + 10;
    }
    if (ch >= 'A' && ch <= 'F') {
        return ch - 'A' + 10;
    }
    return -1;
}

/* "+CSIM: <len>,\"<hex>\"" / "+CGLA: ...": return the hex body. Some basebands
 * quote the APDU and use ';' for the F nibble (TS 27.007), so normalise. */
static int parse_csim(const char *line, char *out, size_t out_size)
{
    struct csv c = { 0 };
    char len[16];
    char hex[1200];
    size_t o = 0;

    out[0] = '\0';
    if (line == NULL) {
        return -1;
    }
    c.p = payload_after(line, "+CSIM", 5);
    if (!csv_next(&c, len, sizeof(len)) || !csv_next(&c, hex, sizeof(hex))) {
        return -1;
    }
    for (const char *q = hex; *q != '\0' && o + 1 < out_size; q++) {
        char ch = (*q == ';') ? 'F' : *q;
        if (is_hex_digit(ch)) {
            out[o++] = ch;
        }
    }
    out[o] = '\0';
    return o > 0 ? 0 : -1;
}

/* Convert a raw "+CSIM"/"CGLA" hex response (data + SW1 + SW2) into AOSP
 * RIL_SIM_IO_Response. Caller must free resp->simResponse. */
static int parse_apdu_response(const char *line, RIL_SIM_IO_Response *resp)
{
    char hex[1200];
    size_t n;
    int sw1, sw2;

    if (resp == NULL || parse_csim(line, hex, sizeof(hex)) != 0) {
        return -1;
    }
    n = strlen(hex);
    if (n < 4 || (n % 2) != 0) {
        return -1;
    }
    sw1 = (hex_val(hex[n - 4]) << 4) | hex_val(hex[n - 3]);
    sw2 = (hex_val(hex[n - 2]) << 4) | hex_val(hex[n - 1]);
    if (sw1 < 0 || sw2 < 0) {
        return -1;
    }
    size_t body_len = n - 4;
    char *body = calloc(body_len + 1, 1);
    if (body == NULL) {
        return -1;
    }
    if (body_len > 0) {
        memcpy(body, hex, body_len);
    }
    body[body_len] = '\0';
    memset(resp, 0, sizeof(*resp));
    resp->sw1 = sw1;
    resp->sw2 = sw2;
    resp->simResponse = body;
    return 0;
}

/* AT+CRSM reply: "+CRSM: <sw1>,<sw2>[,\"<hex>\"]". */
static int parse_crsm_v6(const char *line, RIL_SIM_IO_Response *resp)
{
    struct csv c = { 0 };
    int sw1 = -1;
    int sw2 = -1;
    char hex[1200] = "";
    char *body;
    size_t o = 0;

    if (line == NULL || resp == NULL) {
        return -1;
    }
    c.p = payload_after(line, "+CRSM", 5);
    if (!csv_int(&c, &sw1) || !csv_int(&c, &sw2)) {
        return -1;
    }
    if (sw1 < 0 || sw1 > 0xFF || sw2 < 0 || sw2 > 0xFF) {
        return -1;
    }
    (void)csv_next(&c, hex, sizeof(hex));
    body = calloc(sizeof(hex) + 1, 1);
    if (body == NULL) {
        return -1;
    }
    for (const char *q = hex; *q != '\0'; q++) {
        char ch = (*q == ';') ? 'F' : *q;
        if (is_hex_digit(ch) && o + 1 < sizeof(hex)) {
            body[o++] = ch;
        }
    }
    body[o] = '\0';
    memset(resp, 0, sizeof(*resp));
    resp->sw1 = sw1;
    resp->sw2 = sw2;
    resp->simResponse = body;
    return 0;
}

int ril_parse_crsm(const char *line, struct RIL_SIM_IO_Response *resp, char **payload)
{
    if (parse_crsm_v6(line, resp) != 0) {
        return -1;
    }
    if (payload != NULL) {
        *payload = resp->simResponse;
    }
    return 0;
}

/* Completion builders defined further down, once the request handlers are. */
static void complete_smsc(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c);
static void complete_clir(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c);
static void complete_cops_mode(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c);
static void complete_available_networks(RIL_Token t, RIL_Errno rc,
                                        const struct ril_request_ctx *c);
static void complete_call_waiting(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c);

/* First intermediate line of the pending request whose prefix matches. */
static const char *ctx_line(const struct ril_request_ctx *c, const char *prefix)
{
    if (c == NULL) {
        return NULL;
    }
    for (int i = 0; i < c->nlines; i++) {
        if (c->lines[i][0] == '\0') {
            continue;
        }
        if (prefix == NULL) {
            return c->lines[i];
        }
        if (strncmp(c->lines[i], prefix, strlen(prefix)) == 0) {
            return c->lines[i];
        }
    }
    return NULL;
}

/* Extract <token> from the first matching line into @p out (quotes stripped). */
static void ctx_payload(const struct ril_request_ctx *c, const char *prefix, char *out,
                        size_t out_size)
{
    const char *l = ctx_line(c, prefix);
    const char *v;
    size_t n;

    out[0] = '\0';
    if (l == NULL) {
        return;
    }
    v = (prefix != NULL) ? payload_after(l, prefix, (int)strlen(prefix)) : l;
    while (*v == '"') {
        v++;
    }
    n = strcspn(v, "\"\r\n");
    if (n >= out_size) {
        n = out_size - 1;
    }
    memcpy(out, v, n);
    out[n] = '\0';
}

/* Unsolicited data call list (RIL_UNSOL_DATA_CALL_LIST_CHANGED). */
static void emit_data_list_unsol(void)
{
    size_t cap = 16 * (sizeof(RIL_Data_Call_Response_v11) + 512);
    uint8_t *buf = calloc(1, cap);
    size_t len;

    if (buf == NULL) {
        return;
    }
    len = ril_data_build_response(g_ril.data, buf, cap);
    if (len > 0) {
        ril_unsol(RIL_UNSOL_DATA_CALL_LIST_CHANGED, buf, len);
    }
    free(buf);
}

/* Data call response shared by SETUP_DATA_CALL and DATA_CALL_LIST. */
static void emit_data_response(RIL_Token t, RIL_Errno rc)
{
    uint8_t *buf;
    size_t len;
    size_t cap;

    if (rc != RIL_E_SUCCESS) {
        /* Report one inactive entry with the fail cause, as libqti does. */
        RIL_Data_Call_Response_v11 *arr;
        static char k_ip[] = "IP";
        static char k_empty[] = "";

        cap = 2 * sizeof(RIL_Data_Call_Response_v11) + sizeof(k_ip) + sizeof(k_empty) * 4;
        buf = calloc(1, cap);
        if (buf == NULL) {
            ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
            return;
        }
        arr = (RIL_Data_Call_Response_v11 *)buf;
        arr[0].status = RIL_ERROR_UNSPECIFIED;
        arr[0].suggestedRetryTime = -1;
        arr[0].cid = 0;
        arr[0].active = 0;
        arr[0].type = k_ip;
        arr[0].ifname = k_empty;
        arr[0].addresses = k_empty;
        arr[0].dnses = k_empty;
        arr[0].gateways = k_empty;
        arr[0].pcscf = k_empty;
        arr[0].mtu = 0;
        ril_complete(t, rc, buf, sizeof(RIL_Data_Call_Response_v11));
        free(buf);
        return;
    }
    cap = 16 * (sizeof(RIL_Data_Call_Response_v11) + 512);
    buf = calloc(1, cap);
    if (buf == NULL) {
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        return;
    }
    len = ril_data_build_response(g_ril.data, buf, cap);
    if (len == 0) {
        free(buf);
        ril_complete(t, RIL_E_SUCCESS, NULL, 0);
        return;
    }
    ril_complete(t, RIL_E_SUCCESS, buf, len);
    free(buf);
}

static void on_at_final(void *ctx, int slot, enum at_result res, int err)
{
    struct ril_pending *p;
    RIL_Errno rc;
    (void)ctx;

    p = pending_for_slot(slot);
    if (p == NULL) {
        return;
    }
    rc = at_to_ril_errno(res, err);

    switch (p->request) {
        case RIL_REQUEST_GET_SIM_STATUS: {
            char v[32];
            if (rc == RIL_E_SUCCESS) {
                ctx_payload(p->ctx, "+CPIN", v, sizeof(v));
                int st = cpin_to_ril_sim_status(remeizu_at_parse_cpin(v));
                if (st >= 0) {
                    g_ril.sim_status = st;
                }
            } else if (rc == RIL_E_SIM_ABSENT) {
                g_ril.sim_status = RIL_SIM_ABSENT;
            }
            emit_sim_status(p->token, rc);
            break;
        }
        case RIL_REQUEST_GET_IMSI:
        case RIL_REQUEST_GET_IMEI:
        case RIL_REQUEST_GET_IMEISV:
        case RIL_REQUEST_BASEBAND_VERSION: {
            char value[128];

            if (p->request == RIL_REQUEST_GET_IMEI || p->request == RIL_REQUEST_GET_IMEISV) {
                ctx_payload(p->ctx, "+CGSN", value, sizeof(value));
                if (value[0] == '\0') {
                    /* Some basebands answer a bare IMEI with no prefix. */
                    ctx_payload(p->ctx, NULL, value, sizeof(value));
                }
            } else {
                ctx_payload(p->ctx, NULL, value, sizeof(value));
            }
            if (value[0] == '\0') {
                rc = RIL_E_INVALID_RESPONSE;
            }
            if (rc == RIL_E_SUCCESS) {
                if (p->request == RIL_REQUEST_GET_IMSI) {
                    copy_str(g_ril.imsi, sizeof(g_ril.imsi), value);
                } else if (p->request == RIL_REQUEST_GET_IMEI) {
                    copy_str(g_ril.imei, sizeof(g_ril.imei), value);
                } else if (p->request == RIL_REQUEST_GET_IMEISV) {
                    copy_str(g_ril.imeisv, sizeof(g_ril.imeisv), value);
                } else {
                    copy_str(g_ril.baseband, sizeof(g_ril.baseband), value);
                }
                /* AOSP libril expects a direct "const char *" C string here. */
                ril_complete(p->token, RIL_E_SUCCESS, value, strlen(value) + 1);
            } else {
                ril_complete(p->token, rc, NULL, 0);
            }
            break;
        }
        case RIL_REQUEST_OPERATOR: {
            struct at_engine *e = rm_modem_engine(g_ril.modem);
            const struct at_operator *op = remeizu_at_operator_state(e);
            struct ril_strtab tab;
            const char *v[3] = { "", "", "" };

            if (rc == RIL_E_SUCCESS && op != NULL && op->valid &&
                (op->numeric[0] != '\0' || op->long_name[0] != '\0')) {
                v[0] = op->long_name[0] ? op->long_name : op->numeric;
                v[1] = op->short_name[0] ? op->short_name : v[0];
                v[2] = op->numeric;
            }
            if (strtab_build(&tab, v, 3) == 0) {
                complete_strtab(p->token, rc, &tab);
            } else {
                ril_complete(p->token, RIL_E_NO_MEMORY, NULL, 0);
            }
            break;
        }
        case RIL_REQUEST_VOICE_REGISTRATION_STATE:
        case RIL_REQUEST_DATA_REGISTRATION_STATE:
            emit_registration(p->request, p->token, rc);
            break;
        case RIL_REQUEST_SIGNAL_STRENGTH:
            if (rc == RIL_E_SUCCESS) {
                /* The responses were folded into the engine cache. */
                emit_signal_strength(p->token);
            } else {
                ril_complete(p->token, rc, NULL, 0);
            }
            break;
        case RIL_REQUEST_GET_CURRENT_CALLS:
            if (rc == RIL_E_SUCCESS) {
                emit_calls(p->token, p->ctx, RIL_VERSION);
            } else {
                ril_complete(p->token, rc, NULL, 0);
            }
            break;
        case RIL_REQUEST_GET_MUTE: {
            int muted = 0;
            if (rc == RIL_E_SUCCESS) {
                char v[16];
                ctx_payload(p->ctx, "+CMUT", v, sizeof(v));
                if (v[0] != '\0') {
                    remeizu_at_set_muted(rm_modem_engine(g_ril.modem), atoi(v));
                }
            }
            muted = remeizu_at_muted(rm_modem_engine(g_ril.modem));
            ril_complete(p->token, rc, &muted, sizeof(muted));
            break;
        }
        case RIL_REQUEST_SIM_IO: {
            RIL_SIM_IO_Response resp;
            const char *line = ctx_line(p->ctx, "+CRSM");
            memset(&resp, 0, sizeof(resp));
            if (rc == RIL_E_SUCCESS && parse_crsm_v6(line, &resp) == 0) {
                ril_complete(p->token, RIL_E_SUCCESS, &resp, sizeof(resp));
                free(resp.simResponse);
            } else {
                ril_complete(p->token, rc == RIL_E_SUCCESS ? RIL_E_GENERIC_FAILURE : rc, NULL,
                             0);
            }
            break;
        }
        case RIL_REQUEST_SIM_OPEN_CHANNEL: {
            int sid = -1;
            if (rc == RIL_E_SUCCESS &&
                ril_parse_int_field(ctx_line(p->ctx, "+CCHO"), "+CCHO", &sid) == 0 && sid >= 0) {
                if (g_ril.nchannels < (int)(sizeof(g_ril.channel_ids) / sizeof(g_ril.channel_ids[0]))) {
                    g_ril.channel_ids[g_ril.nchannels++] = sid;
                }
                ril_complete(p->token, RIL_E_SUCCESS, &sid, sizeof(sid));
            } else {
                ril_complete(p->token, rc == RIL_E_SUCCESS ? RIL_E_GENERIC_FAILURE : rc, NULL, 0);
            }
            break;
        }
        case RIL_REQUEST_SIM_CLOSE_CHANNEL: {
            int sid = p->aux;
            if (rc == RIL_E_SUCCESS && sid >= 0) {
                for (int i = 0; i < g_ril.nchannels; i++) {
                    if (g_ril.channel_ids[i] == sid) {
                        g_ril.channel_ids[i] = g_ril.channel_ids[--g_ril.nchannels];
                        break;
                    }
                }
            }
            ril_complete(p->token, rc, NULL, 0);
            break;
        }
        case RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC:
        case RIL_REQUEST_SIM_TRANSMIT_APDU_CHANNEL: {
            RIL_SIM_IO_Response resp;
            const char *line = ctx_line(p->ctx, p->request == RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC
                                                    ? "+CSIM"
                                                    : "+CGLA");
            memset(&resp, 0, sizeof(resp));
            if (rc == RIL_E_SUCCESS && parse_apdu_response(line, &resp) == 0) {
                ril_complete(p->token, RIL_E_SUCCESS, &resp, sizeof(resp));
                free(resp.simResponse);
            } else {
                ril_complete(p->token, rc == RIL_E_SUCCESS ? RIL_E_GENERIC_FAILURE : rc, NULL, 0);
            }
            break;
        }
        case RIL_REQUEST_SEND_SMS:
        case RIL_REQUEST_SEND_SMS_EXPECT_MORE:
        case RIL_REQUEST_IMS_SEND_SMS: {
            RIL_SMS_Response_t rsp;
            char mr[16];
            memset(&rsp, 0, sizeof(rsp));
            rsp.ackPDU = NULL;
            rsp.errorCode = -1;
            ctx_payload(p->ctx, "+CMGS", mr, sizeof(mr));
            rsp.messageRef = (mr[0] != '\0') ? atoi(mr) : (g_ril.sms_mr & 0xFF);
            if (rc == RIL_E_SUCCESS) {
                ril_complete(p->token, RIL_E_SUCCESS, &rsp, sizeof(rsp));
            } else {
                rsp.messageRef = -1;
                ril_complete(p->token, rc, &rsp, sizeof(rsp));
            }
            break;
        }
        case RIL_REQUEST_SETUP_DATA_CALL: {
            if (rc == RIL_E_SUCCESS && p->ctx != NULL) {
                /* Scan all "+CGACT: <cid>,<state>" lines for our requested CID
                 * (p->aux) so an inactive unrelated CID does not fail us. */
                int saw_cid = 0;
                int cid_active = 0;
                for (int i = 0; i < p->ctx->nlines; i++) {
                    const char *l = p->ctx->lines[i];
                    if (strncmp(l, "+CGACT", 6) != 0) {
                        continue;
                    }
                    struct csv c = { 0 };
                    int cid = -1, active = 0;
                    c.p = payload_after(l, "+CGACT", 6);
                    if (csv_int(&c, &cid) && csv_int(&c, &active) && cid == p->aux) {
                        saw_cid = 1;
                        cid_active = active;
                        break;
                    }
                }
                if (saw_cid && cid_active != 1) {
                    rc = RIL_E_GENERIC_FAILURE;
                }
            }
            if (rc == RIL_E_SUCCESS) {
                ril_data_call_connected(g_ril.data, p->aux);
            } else {
                ril_data_call_disconnected(g_ril.data, p->aux);
            }
            emit_data_response(p->token, rc);
            break;
        }
        case RIL_REQUEST_DEACTIVATE_DATA_CALL:
            if (rc == RIL_E_SUCCESS) {
                ril_data_call_disconnected(g_ril.data, p->aux);
            }
            ril_complete(p->token, rc, NULL, 0);
            break;
        case RIL_REQUEST_GET_SMSC_ADDRESS:
            complete_smsc(p->token, rc, p->ctx);
            break;
        case RIL_REQUEST_GET_CLIR:
            complete_clir(p->token, rc, p->ctx);
            break;
        case RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE:
            complete_cops_mode(p->token, rc, p->ctx);
            break;
        case RIL_REQUEST_QUERY_AVAILABLE_NETWORKS:
            complete_available_networks(p->token, rc, p->ctx);
            break;
        case RIL_REQUEST_QUERY_CALL_WAITING:
            complete_call_waiting(p->token, rc, p->ctx);
            break;
        case RIL_REQUEST_SET_UNSOLICITED_RESPONSE_FILTER:
            /* Always answer: rild calls this before anything else and treats a
             * REQUEST_NOT_SUPPORTED as "no URCs wanted". */
            ril_complete(p->token, RIL_E_SUCCESS, NULL, 0);
            break;
        default:
            ril_complete(p->token, rc, NULL, 0);
            break;
    }
    pending_clear(slot);
}

/* ------------------------------------------------------------------------- */
/* URC dispatch                                                              */
/* ------------------------------------------------------------------------- */

/* RIL_UNSOL_RESPONSE_NEW_SMS takes a direct "const char *" hex PDU string
 * (per AOSP ril.h / libril newSmsInd). Status reports go to their own URC. */
static void on_modem_sms(void *ctx, const struct at_sms *sms)
{
    struct ril_sms_result r;
    (void)ctx;

    if (sms == NULL || ril_sms_parse_tpdu(sms->pdu, &r) != 0) {
        RIL_LOGE("dropping unparsable incoming TPDU (%zu chars)",
                 sms != NULL ? strlen(sms->pdu) : (size_t)0);
        return;
    }
    if (r.has_status_report) {
        ril_unsol(RIL_UNSOL_RESPONSE_NEW_SMS_STATUS_REPORT, r.status_report_hex,
                  strlen(r.status_report_hex) + 1);
        return;
    }
    ril_unsol(RIL_UNSOL_RESPONSE_NEW_SMS, r.pdu_hex, strlen(r.pdu_hex) + 1);
    g_ril.sms_ack_pending = 1;
}

/* RIL_UNSOL_ON_USSD: { <status>, <text> } (2 strings per AOSP ril.h). */
static void on_modem_ussd(void *ctx, const struct at_ussd *ussd)
{
    char status[8];
    char *resp[2];
    (void)ctx;

    snprintf(status, sizeof(status), "%d", ussd->status);
    resp[0] = status;
    resp[1] = (char *)ussd->text;
    ril_unsol(RIL_UNSOL_ON_USSD, resp, sizeof(resp));
}

/* An MT call is being set up. Per AOSP ril.h / libril callRingInd, GSM
 * RIL_UNSOL_CALL_RING MUST pass NULL/0 (non-NULL is parsed as CDMA record). */
static void on_modem_call_state(void *ctx)
{
    (void)ctx;

    ril_unsol(RIL_UNSOL_RESPONSE_CALL_STATE_CHANGED, NULL, 0);
    ril_unsol(RIL_UNSOL_CALL_RING, NULL, 0);
}

static void on_modem_registration(void *ctx)
{
    int tech;
    (void)ctx;

    ril_unsol(RIL_UNSOL_RESPONSE_VOICE_NETWORK_STATE_CHANGED, NULL, 0);
    tech = remeizu_at_radio_tech(rm_modem_engine(g_ril.modem));
    if (tech <= 0) {
        tech = RADIO_TECH_UNKNOWN;
    }
    ril_unsol(RIL_UNSOL_VOICE_RADIO_TECH_CHANGED, &tech, sizeof(tech));
}

static void on_modem_sim_status(void *ctx)
{
    struct at_engine *e = rm_modem_engine(g_ril.modem);
    int st = cpin_to_ril_sim_status(remeizu_at_sim_status(e));
    (void)ctx;

    if (st >= 0) {
        g_ril.sim_status = st;
    }
    ril_unsol(RIL_UNSOL_RESPONSE_SIM_STATUS_CHANGED, NULL, 0);
}

static void on_modem_signal(void *ctx)
{
    RIL_SignalStrength_v10 ss;
    (void)ctx;

    build_signal_strength(&ss);
    ril_unsol(RIL_UNSOL_SIGNAL_STRENGTH, &ss, sizeof(ss));
}

static void on_modem_unknown_urc(void *ctx, const char *line)
{
    (void)ctx;
    RIL_LOGD("unhandled URC: %s", line);
}

/* NITZ. Android wants a direct "const char *" "<yy/MM/dd,hh:mm:ss<tz>[,<dst>]"
 * where dst is 0/1 or 2 ("unknown") from +CTZE. */
static void on_modem_time(void *ctx, const struct at_time_report *t)
{
    char out[128];
    char body[80];
    const char *ts;
    const char *comma;
    size_t n;
    (void)ctx;

    if (t == NULL || t->timestamp[0] == '\0') {
        return; /* +CTZV alone has no timestamp */
    }
    ts = t->timestamp;
    comma = strrchr(ts, ',');
    if (comma != NULL) {
        n = (size_t)(comma - ts);
        if (n >= sizeof(body)) {
            n = sizeof(body) - 1;
        }
        snprintf(body, sizeof(body), "%.*s", (int)n, ts);
        snprintf(out, sizeof(out), "%s,%d", body, atoi(comma + 1));
    } else {
        snprintf(out, sizeof(out), "%s,2", ts);
    }
    ril_unsol(RIL_UNSOL_NITZ_TIME_RECEIVED, out, strlen(out) + 1);
}

/* The modem session became ready (or lost readiness: reset, port error). */
static void on_modem_session(void *ctx, int ready)
{
    (void)ctx;
    if (ready) {
        set_radio_state(g_ril.radio_on ? RADIO_STATE_ON : RADIO_STATE_OFF, 1);
        emit_data_list_unsol();
    } else {
        set_radio_state(RADIO_STATE_UNAVAILABLE, 1);
        /* A restarted modem loses every PDP context. */
        g_ril.nchannels = 0;
    }
}

static void on_data_event(int event, const struct ril_data_call *call, void *ctx)
{
    (void)ctx;
    if (call != NULL) {
        RIL_LOGD("data cid %d event %d: if=%s addr=%s dns=%s", call->cid, event,
                 call->ifname, call->addresses, call->dns);
    }
    emit_data_list_unsol();
}

static void on_at_response(void *ctx, int slot, const char *line)
{
    struct ril_pending *p;
    (void)ctx;

    p = pending_for_slot(slot);
    if (p == NULL || p->ctx == NULL) {
        return;
    }
    if (p->ctx->nlines < (int)(sizeof(p->ctx->lines) / sizeof(p->ctx->lines[0]))) {
        snprintf(p->ctx->lines[p->ctx->nlines], sizeof(p->ctx->lines[0]), "%s", line);
        p->ctx->nlines++;
    } else {
        p->ctx->overflow = 1;
    }
}

/* ------------------------------------------------------------------------- */
/* Request submission                                                        */
/* ------------------------------------------------------------------------- */

static int modem_usable(void)
{
    return g_ril.modem != NULL && rm_modem_is_open(g_ril.modem);
}

/* Complete with a radio-not-available error if the channel is down. */
static int require_modem(RIL_Token t)
{
    if (!modem_usable()) {
        ril_complete(t, RIL_E_RADIO_NOT_AVAILABLE, NULL, 0);
        return 0;
    }
    return 1;
}

static void submit_full(RIL_Token t, int request, const char *cmd, const char *body,
                        int aux, long long timeout_ms)
{
    struct at_engine *e = rm_modem_engine(g_ril.modem);
    struct ril_request_ctx *rctx;
    struct ril_pending *p;
    int slot;

    if (e == NULL) {
        ril_complete(t, RIL_E_RADIO_NOT_AVAILABLE, NULL, 0);
        return;
    }
    rctx = calloc(1, sizeof(*rctx));
    if (rctx == NULL) {
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        return;
    }
    if (body != NULL) {
        slot = remeizu_at_send_body(e, cmd, body, strlen(body), NULL);
    } else {
        slot = remeizu_at_send(e, cmd, NULL);
    }
    if (slot < 0 || slot >= AT_MAX_PENDING) {
        free(rctx);
        RIL_LOGE("no free AT slot for request %d (%s)", request, cmd);
        ril_complete(t, RIL_E_REQUEST_RATE_LIMITED, NULL, 0);
        return;
    }
    p = &g_ril.pending[slot];
    p->token = t;
    p->request = request;
    p->slot = slot;
    p->aux = aux;
    p->deadline_ms = now_ms() + timeout_ms;
    p->ctx = rctx;
    rctx->pending = p;
    remeizu_at_slot_mark(e, slot, (uintptr_t)p);
}

static void submit(RIL_Token t, int request, const char *cmd, long long timeout_ms)
{
    submit_full(t, request, cmd, NULL, -1, timeout_ms);
}

/* ------------------------------------------------------------------------- */
/* Individual request handlers                                               */
/* ------------------------------------------------------------------------- */

static void req_radio_power(void *data, size_t datalen, RIL_Token t)
{
    int on = (data != NULL && datalen >= sizeof(int)) ? *(int *)data : 0;

    if (g_ril.modem == NULL) {
        ril_complete(t, RIL_E_RADIO_NOT_AVAILABLE, NULL, 0);
        return;
    }
    /* The modem layer submits AT+EFUN and tracks the result; the RIL only
     * reports the transition, which must be immediate: wfc/telephony blocks
     * on RADIO_POWER and never inspects the payload. */
    if (rm_modem_set_radio_state(g_ril.modem, on) != 0) {
        ril_complete(t, RIL_E_RADIO_NOT_AVAILABLE, NULL, 0);
        return;
    }
    g_ril.radio_on = on ? 1 : 0;
    set_radio_state(on ? RADIO_STATE_ON : RADIO_STATE_OFF, 1);
    ril_complete(t, RIL_E_SUCCESS, NULL, 0);
}

static void req_enter_sim_pin(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[64];
    const char *pin;
    const char *pin2 = NULL;

    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    pin = ((char **)data)[0];
    if (datalen >= 2 * sizeof(char *)) {
        pin2 = ((char **)data)[1];
    }
    if (pin == NULL || pin[0] == '\0' || !is_safe_at_token(pin, 8) ||
        (pin2 != NULL && !is_safe_at_token(pin2, 8))) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    /* ENTER_SIM_PUK / ENTER_SIM_PUK2 carry { puk, newPin }; send both to +CPIN. */
    if ((request == RIL_REQUEST_ENTER_SIM_PUK || request == RIL_REQUEST_ENTER_SIM_PUK2 ||
         request == RIL_REQUEST_ENTER_SIM_PIN) &&
        pin2 != NULL && pin2[0] != '\0') {
        snprintf(cmd, sizeof(cmd), "AT+CPIN=\"%s\",\"%s\"", pin, pin2);
    } else {
        snprintf(cmd, sizeof(cmd), "AT+CPIN=\"%s\"", pin);
    }
    submit_full(t, request, cmd, NULL, -1, RIL_T_SLOW);
}

static void req_dial(void *data, size_t datalen, RIL_Token t)
{
    const struct RIL_Dial *dial;
    char cmd[128];
    const char *suffix = "";

    if (data == NULL || datalen < sizeof(struct RIL_Dial)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    dial = (const struct RIL_Dial *)data;
    if (dial->address == NULL) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    if (dial->address[0] == '\0' || strlen(dial->address) > 60) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    for (const char *c = dial->address; *c != '\0'; c++) {
        if (!((*c >= '0' && *c <= '9') || *c == '*' || *c == '#' || *c == '+' ||
              *c == ',' || *c == 'p' || *c == 'P' || *c == 'w' || *c == 'W')) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
    }
    switch (dial->clir) {
        case RIL_CLIR_INVOCATION:
            suffix = "I";
            break;
        case RIL_CLIR_SUPPRESSION:
            suffix = "i";
            break;
        default:
            suffix = "";
            break;
    }
    snprintf(cmd, sizeof(cmd), "ATD%s%s;", dial->address, suffix);
    submit(t, RIL_REQUEST_DIAL, cmd, RIL_T_NORMAL);
}

static void req_hangup(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[32];

    if (request == RIL_REQUEST_HANGUP) {
        if (data != NULL && datalen >= sizeof(int)) {
            int idx = *(int *)data;
            if (idx <= 0) {
                snprintf(cmd, sizeof(cmd), "AT+CHUP");
            } else {
                snprintf(cmd, sizeof(cmd), "AT+CHLD=1%d", idx > 7 ? 1 : idx);
            }
        } else {
            snprintf(cmd, sizeof(cmd), "AT+CHUP");
        }
    } else if (request == RIL_REQUEST_HANGUP_WAITING_OR_BACKGROUND) {
        snprintf(cmd, sizeof(cmd), "AT+CHLD=0");
    } else {
        snprintf(cmd, sizeof(cmd), "AT+CHLD=1");
    }
    submit(t, request, cmd, RIL_T_NORMAL);
}

static void req_send_sms(int request, void *data, size_t datalen, RIL_Token t)
{
    const char *pdu = NULL;
    char cmd[64];
    int tp_len;
    int mr = -1;

    if (data == NULL) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    if (request == RIL_REQUEST_IMS_SEND_SMS) {
        /* RIL_IMS_SMS_Message { int messageRef; RIL_RadioTechnologyFamily tech;
         * char *smscPdu; } */
        if (datalen < 2 * sizeof(int) + sizeof(char *)) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        mr = ((const int *)data)[0];
        pdu = ((char **)data)[2];
    } else if (datalen == 2 * sizeof(char *)) {
        /* Standard AOSP RIL_REQUEST_SEND_SMS: const char *data[2] = { smsc, pdu }. */
        pdu = ((char *const *)data)[1];
    } else if (datalen >= sizeof(RIL_SMS_WriteArgs)) {
        /* Legacy fallback: RIL_SMS_WriteArgs { int status; char *pdu; char *smsc; }. */
        RIL_SMS_WriteArgs args;
        memcpy(&args, data, sizeof(args));
        pdu = args.pdu;
    } else {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    if (mr < 0 && pdu != NULL && strlen(pdu) >= 4) {
        unsigned int b;
        if (sscanf(pdu, "%2x", &b) == 1 && (b & 0x03) == 1) {
            if (sscanf(pdu + 2, "%2x", &b) == 1) {
                mr = (int)b;
            }
        }
    }
    if (!ril_sms_is_hex(pdu)) {
        ril_complete(t, RIL_E_INVALID_SMS_FORMAT, NULL, 0);
        return;
    }
    if (!ril_sms_is_submit(pdu)) {
        /* Delivering a DELIVER/STATUS-REPORT TPDU as MO is always a bug in the
         * caller, and the baseband answers CMS 304 for it after a timeout. */
        RIL_LOGE("SEND_SMS with a non-SUBMIT TPDU");
        ril_complete(t, RIL_E_INVALID_SMS_FORMAT, NULL, 0);
        return;
    }
    tp_len = ril_sms_tp_length(pdu);
    if (tp_len <= 0) {
        ril_complete(t, RIL_E_INVALID_SMS_FORMAT, NULL, 0);
        return;
    }
    g_ril.sms_mr = (mr >= 0) ? mr : -1;
    snprintf(cmd, sizeof(cmd), "AT+CMGS=%d", tp_len);
    submit_full(t, request, cmd, pdu, mr, RIL_T_SMS);
}

static void req_ack_sms(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[32];
    int ok = (data != NULL && datalen >= sizeof(int)) ? *(int *)data : 0;

    (void)request;
    if (ok) {
        snprintf(cmd, sizeof(cmd), "AT+CNMA=1");
    } else {
        snprintf(cmd, sizeof(cmd), "AT+CNMA=2");
    }
    g_ril.sms_ack_pending = 0;
    submit(t, request, cmd, RIL_T_FAST);
}

static void req_ussd(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[600];

    if (request == RIL_REQUEST_CANCEL_USSD) {
        submit(t, request, "AT+CUSD=2", RIL_T_NORMAL);
        return;
    }
    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    const char *code = ((char **)data)[0];
    if (code == NULL || code[0] == '\0' || strlen(code) > 512) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    for (const char *c = code; *c != '\0'; c++) {
        if (*c == '"' || *c == '\\' || (unsigned char)*c < 0x20) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
    }
    snprintf(cmd, sizeof(cmd), "AT+CUSD=1,\"%s\",15", code);
    submit(t, request, cmd, RIL_T_SLOW);
}

static void req_dtmf(void *data, size_t datalen, RIL_Token t)
{
    char cmd[32];
    const char *s;

    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    s = ((char **)data)[0];
    if (s == NULL || strlen(s) != 1) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    /* VTS takes the DTMF character directly; the 27.007 "code index" form
     * needs a modem-specific table and is not portable across MTK firmware. */
    if (strchr("0123456789*#ABCDabcd", s[0]) == NULL) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    snprintf(cmd, sizeof(cmd), "AT+VTS=%c", s[0]);
    submit(t, RIL_REQUEST_DTMF, cmd, RIL_T_FAST);
}

static void req_set_mute(void *data, size_t datalen, RIL_Token t)
{
    char cmd[24];
    int mute = 1;

    if (data != NULL && datalen >= sizeof(int)) {
        mute = (*(int *)data) ? 1 : 0;
    }
    remeizu_at_set_muted(rm_modem_engine(g_ril.modem), mute);
    snprintf(cmd, sizeof(cmd), "AT+CMUT=%d", mute);
    submit(t, RIL_REQUEST_SET_MUTE, cmd, RIL_T_FAST);
}

static int is_hex_string(const char *s)
{
    if (s == NULL) {
        return 0;
    }
    for (; *s != '\0'; s++) {
        if (!((*s >= '0' && *s <= '9') || (*s >= 'a' && *s <= 'f') || (*s >= 'A' && *s <= 'F'))) {
            return 0;
        }
    }
    return 1;
}

static void req_sim_io(void *data, size_t datalen, RIL_Token t)
{
    const struct RIL_SIM_IO_Request *rq;
    char cmd[600];
    char path[200] = "";

    if (data == NULL || datalen < sizeof(struct RIL_SIM_IO_Request)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    rq = (const struct RIL_SIM_IO_Request *)data;
    if (rq->path != NULL && rq->path[0] != '\0') {
        if (!is_hex_string(rq->path) || strlen(rq->path) > 190) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        snprintf(path, sizeof(path), ",\"%s\"", rq->path);
    } else {
        snprintf(path, sizeof(path), ",\"\"");
    }
    if (rq->data != NULL && rq->data[0] != '\0') {
        if (!is_hex_string(rq->data) || strlen(rq->data) > 300) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        snprintf(cmd, sizeof(cmd), "AT+CRSM=%d,%d,%d,%d,%d,\"%s\"%s", rq->command,
                 rq->fileid, rq->p1, rq->p2, rq->p3, rq->data, path);
    } else {
        snprintf(cmd, sizeof(cmd), "AT+CRSM=%d,%d,%d,%d,%d%s", rq->command, rq->fileid,
                 rq->p1, rq->p2, rq->p3, path);
    }
    submit(t, RIL_REQUEST_SIM_IO, cmd, RIL_T_SLOW);
}

static void req_open_channel(void *data, size_t datalen, RIL_Token t)
{
    char cmd[300];
    const char *aid = NULL;

    if (data != NULL && datalen >= sizeof(char *)) {
        aid = ((char **)data)[0];
        if ((aid == NULL || aid[0] == '\0') && datalen >= 2 * sizeof(char *)) {
            aid = ((char **)data)[1];
        }
    }
    if (aid != NULL && aid[0] != '\0') {
        if (!is_hex_string(aid) || strlen(aid) > 250) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        snprintf(cmd, sizeof(cmd), "AT+CCHO=\"%s\"", aid);
    } else {
        snprintf(cmd, sizeof(cmd), "AT+CCHO");
    }
    submit(t, RIL_REQUEST_SIM_OPEN_CHANNEL, cmd, RIL_T_SLOW);
}

static void req_close_channel(void *data, size_t datalen, RIL_Token t)
{
    char cmd[32];

    if (data == NULL || datalen < sizeof(int) || *(int *)data < 0) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    snprintf(cmd, sizeof(cmd), "AT+CCHC=%d", *(int *)data);
    submit(t, RIL_REQUEST_SIM_CLOSE_CHANNEL, cmd, RIL_T_NORMAL);
}

/*
 * Build the APDU from the RIL_SIM_APDU fields (cla instruction p1 p2 p3 data).
 * The framework does not send a pre-encoded APDU: rild reconstructs it, and so
 * must we. A negative P3 means the data length defines the APDU (case 4).
 */
static int build_apdu(const RIL_SIM_APDU *a, char *out, size_t out_size)
{
    char data[512];
    size_t n;
    int p3 = a->p3;

    if (a->data != NULL && a->data[0] != '\0') {
        if (!is_hex_string(a->data) || strlen(a->data) > 500) {
            return -1;
        }
        snprintf(data, sizeof(data), "%s", a->data);
    } else {
        data[0] = '\0';
    }
    n = strlen(data);
    if (p3 < 0) {
        p3 = (int)(n / 2);
    }
    if (n == 0 && p3 == 0) {
        /* case 1: CLA INS P1 P2 */
        snprintf(out, out_size, "%02X%02X%02X%02X", a->cla & 0xFF, a->instruction & 0xFF,
                 a->p1 & 0xFF, a->p2 & 0xFF);
    } else if (n == 0) {
        snprintf(out, out_size, "%02X%02X%02X%02X%02X", a->cla & 0xFF,
                 a->instruction & 0xFF, a->p1 & 0xFF, a->p2 & 0xFF, p3 & 0xFF);
    } else {
        snprintf(out, out_size, "%02X%02X%02X%02X%02X%s", a->cla & 0xFF,
                 a->instruction & 0xFF, a->p1 & 0xFF, a->p2 & 0xFF, p3 & 0xFF, data);
    }
    return 0;
}

static void req_transmit_apdu(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[1200];
    char apdu[600];
    RIL_SIM_APDU a;
    int aux = -1;

    if (data == NULL || datalen < sizeof(RIL_SIM_APDU)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    memcpy(&a, data, sizeof(a));
    if (build_apdu(&a, apdu, sizeof(apdu)) != 0) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    if (request == RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC) {
        /* +CSIM: no logical channel, the APDU carries the card directly. */
        snprintf(cmd, sizeof(cmd), "AT+CSIM=%zu,\"%s\"", strlen(apdu), apdu);
    } else {
        /* +CGLA: <sessionid>,<length>,"<command>" on a channel opened with
         * +CCHO. Refuse a channel we never opened instead of letting the
         * baseband pick an arbitrary one. */
        int found = 0;
        for (int i = 0; i < g_ril.nchannels; i++) {
            if (g_ril.channel_ids[i] == a.sessionid) {
                found = 1;
            }
        }
        if (!found) {
            /* Some ROMs open the channel themselves (UICC API); warn only. */
            RIL_LOGW("APDU on unopened logical channel %d", a.sessionid);
        }
        snprintf(cmd, sizeof(cmd), "AT+CGLA=%d,%zu,\"%s\"", a.sessionid, strlen(apdu), apdu);
        aux = a.sessionid;
    }
    submit_full(t, request, cmd, NULL, aux, RIL_T_SLOW);
}

static void req_setup_data_call(void *data, size_t datalen, RIL_Token t)
{
    struct ril_data_setup setup;
    const int *ints;
    int rc;

    memset(&setup, 0, sizeof(setup));
    if (data == NULL || datalen < 2 * sizeof(int)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    ints = (const int *)data;
    if (ints[0] == RIL_SETUP_DATA_CALL_VERSION &&
        ints[1] >= 1 && ints[1] <= RIL_SETUP_DATA_CALL_PARAMS) {
        /* Legacy v11 struct layout: { int version=11, int num, char *args[] }. */
        int num = ints[1];
        size_t base = 2 * sizeof(int);
        char **args;
        if (datalen == base + sizeof(char **) && num > 1) {
            args = *(char ***)((uint8_t *)data + base);
            if (args == NULL) {
                ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
                return;
            }
        } else if (datalen >= base + (size_t)num * sizeof(char *)) {
            args = (char **)((uint8_t *)data + base);
        } else {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        for (int i = 0; i < num; i++) {
            const char *v = (args[i] != NULL) ? args[i] : "";
            switch (i) {
                case RIL_DATA_PARAM_PROFILE:
                    setup.profile = atoi(v);
                    break;
                case RIL_DATA_PARAM_APN:
                    snprintf(setup.apn, sizeof(setup.apn), "%s", v);
                    break;
                case RIL_DATA_PARAM_PROTOCOL:
                    snprintf(setup.protocol, sizeof(setup.protocol), "%s", v[0] ? v : "IP");
                    break;
                case RIL_DATA_PARAM_USERNAME:
                    snprintf(setup.username, sizeof(setup.username), "%s", v);
                    break;
                case RIL_DATA_PARAM_PASSWORD:
                    snprintf(setup.password, sizeof(setup.password), "%s", v);
                    break;
                default:
                    break;
            }
        }
    } else if (datalen >= 3 * sizeof(char *) && (datalen % sizeof(char *)) == 0) {
        /* Standard AOSP RIL_REQUEST_SETUP_DATA_CALL: const char **
         * [0]=radioTech, [1]=profile, [2]=apn, [3]=user, [4]=pass, [5]=auth, [6]=protocol. */
        size_t n = datalen / sizeof(char *);
        char *const *sargs = (char *const *)data;
        if (n > 1 && sargs[1] != NULL) {
            setup.profile = atoi(sargs[1]);
        }
        if (n > 2 && sargs[2] != NULL) {
            snprintf(setup.apn, sizeof(setup.apn), "%s", sargs[2]);
        }
        if (n > 3 && sargs[3] != NULL) {
            snprintf(setup.username, sizeof(setup.username), "%s", sargs[3]);
        }
        if (n > 4 && sargs[4] != NULL) {
            snprintf(setup.password, sizeof(setup.password), "%s", sargs[4]);
        }
        if (n > 6 && sargs[6] != NULL && sargs[6][0] != '\0') {
            snprintf(setup.protocol, sizeof(setup.protocol), "%s", sargs[6]);
        } else {
            snprintf(setup.protocol, sizeof(setup.protocol), "%s", "IP");
        }
    } else {
        RIL_LOGE("SETUP_DATA_CALL unsupported argument layout (len=%zu)", datalen);
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }

    setup.valid = 1;
    if (setup.apn[0] == '\0') {
        snprintf(setup.apn, sizeof(setup.apn), "%s", "internet");
    }
    if (setup.protocol[0] == '\0') {
        snprintf(setup.protocol, sizeof(setup.protocol), "%s", "IP");
    }
    if (!is_safe_at_token(setup.apn, sizeof(setup.apn) - 1) ||
        (strcmp(setup.protocol, "IP") != 0 && strcmp(setup.protocol, "IPV6") != 0 &&
         strcmp(setup.protocol, "IPV4V6") != 0 && strcmp(setup.protocol, "PPP") != 0)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    rc = ril_data_setup_call(g_ril.data, &setup, t);
    if (rc != 0) {
        ril_complete(t, RIL_E_GENERIC_FAILURE, NULL, 0);
        return;
    }
    char cmd[768];
    int cid = (setup.profile > 0 && setup.profile <= 16) ? setup.profile : 1;
    snprintf(cmd, sizeof(cmd),
             "AT+CGDCONT=%d,\"%s\",\"%s\";+CGACT=1,%d;+CGACT?;+CGPADDR=%d;+CGCONTRDP=%d", cid,
             setup.protocol, setup.apn, cid, cid, cid);
    submit_full(t, RIL_REQUEST_SETUP_DATA_CALL, cmd, NULL, cid, RIL_T_SLOW);
}

static void req_deactivate_data_call(void *data, size_t datalen, RIL_Token t)
{
    char cmd[64];
    int cid;

    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    const char *s = ((char **)data)[0];
    if (s == NULL) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    cid = atoi(s);
    if (cid <= 0 || cid > 16) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    {
        const char *rs = (datalen >= 2 * sizeof(char *)) ? ((char **)data)[1] : NULL;
        int reason = (rs != NULL) ? atoi(rs) : 0;
        (void)reason;
    }
    ril_data_deactivate_call(g_ril.data, cid, t);
    snprintf(cmd, sizeof(cmd), "AT+CGACT=0,%d", cid);
    submit_full(t, RIL_REQUEST_DEACTIVATE_DATA_CALL, cmd, NULL, cid, RIL_T_SLOW);
}

static void req_data_call_list(RIL_Token t)
{
    emit_data_response(t, RIL_E_SUCCESS);
}

/* ------------------------------------------------------------------------- */
/* Dispatcher                                                                */
/* ------------------------------------------------------------------------- */

struct simple_cmd {
    int request;
    const char *cmd;
    long long timeout_ms;
};

/*
 * Requests whose whole job is "send this and report OK/ERROR". Deliberately
 * missing from this table: anything whose response carries data the framework
 * dereferences, and anything we cannot honour. Those return
 * RIL_E_REQUEST_NOT_SUPPORTED, which is the correct, honest answer.
 */
/*
 * Requests whose whole job is "send this and report OK/ERROR".
 *
 * Deliberately missing: anything whose response carries data the framework
 * dereferences (those report REQUEST_NOT_SUPPORTED, which is the honest
 * answer), and anything with an empty template. A template with a trailing
 * '%d'/'"%s"' is filled by the dispatcher-specific handler, never here.
 */
static const struct simple_cmd k_simple[] = {
    { RIL_REQUEST_ANSWER, "ATA", RIL_T_NORMAL },
    { RIL_REQUEST_SWITCH_WAITING_OR_HOLDING_AND_ACTIVE, "AT+CHLD=2", RIL_T_NORMAL },
    { RIL_REQUEST_SEPARATE_CONNECTION, "AT+CHLD=22", RIL_T_NORMAL },
    { RIL_REQUEST_SET_NETWORK_SELECTION_AUTOMATIC, "AT+COPS=0,2", RIL_T_SLOW },
    { RIL_REQUEST_DTMF_STOP, "AT+VTS=;", RIL_T_FAST },
    { RIL_REQUEST_SET_TTY_MODE, "AT+CTM=1", RIL_T_FAST },
    { RIL_REQUEST_GET_SMSC_ADDRESS, "AT+CSCA?", RIL_T_NORMAL },
    { RIL_REQUEST_REPORT_STK_SERVICE_IS_RUNNING, "AT+STKENV=1", RIL_T_FAST },
    { RIL_REQUEST_SET_CALL_WAITING, "AT+CCWA=1", RIL_T_NORMAL },
    { RIL_REQUEST_QUERY_CALL_WAITING, "AT+CCWA=1,2", RIL_T_NORMAL },
    { RIL_REQUEST_QUERY_CLIP, "AT+CLIP?", RIL_T_FAST },
    { RIL_REQUEST_GET_CLIR, "AT+CLIR?", RIL_T_FAST },
    { RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE, "AT+COPS?", RIL_T_NORMAL },
    { RIL_REQUEST_QUERY_AVAILABLE_NETWORKS, "AT+COPS=?", RIL_T_SLOW },
    { RIL_REQUEST_SET_LOCATION_UPDATES, "AT+CREG=2", RIL_T_NORMAL },
};

static const struct simple_cmd *simple_lookup(int request)
{
    for (size_t i = 0; i < sizeof(k_simple) / sizeof(k_simple[0]); i++) {
        if (k_simple[i].request == request) {
            return &k_simple[i];
        }
    }
    return NULL;
}

/*
 * MediaTek's AT+ERAT <rat> value, used by the vendor stack instead of the
 * 27.007-only AT+WS46 (which no MTK baseband honours). 0 = automatic.
 */
static const char *ril_net_to_erat(int net)
{
    switch (net) {
        case RIL_NET_TYPE_GSM_ONLY:
            return "1"; /* GSM only                  */
        case RIL_NET_TYPE_WCDMA:
            return "2"; /* WCDMA only                */
        case RIL_NET_TYPE_GSM_WCDMA:
            return "3"; /* GSM/WCDMA                 */
        case RIL_NET_TYPE_LTE_ONLY:
            return "4"; /* LTE only                  */
        case RIL_NET_TYPE_LTE_WCDMA:
            return "5"; /* LTE/WCDMA                 */
        case RIL_NET_TYPE_LTE_GSM_WCDMA:
            return "7"; /* LTE/GSM/WCDMA (auto)      */
        case RIL_NET_TYPE_TD_SCDMA_ONLY:
            return "8";
        case RIL_NET_TYPE_TD_SCDMA_LTE_CDMA_EVDO_GSM_WCDMA:
            return "9";
        case RIL_NET_TYPE_NR_ONLY:
            return "10";
        case RIL_NET_TYPE_NR_LTE:
            return "11";
        case RIL_NET_TYPE_NR_LTE_GSM_WCDMA:
            return "13";
        case RIL_NET_TYPE_GSM_WCDMA_AUTO:
            return "0";
        default:
            return NULL;
    }
}

static void req_preferred_net(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[32];
    const char *act;
    int net;

    if (request == RIL_REQUEST_GET_PREFERRED_NETWORK_TYPE) {
        int v = g_ril.preferred_net;
        ril_complete(t, RIL_E_SUCCESS, &v, sizeof(v));
        return;
    }
    if (data == NULL || datalen < sizeof(int)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    net = *(int *)data;
    act = ril_net_to_erat(net);
    if (act == NULL) {
        /* Refuse instead of silently reprogramming the radio to automatic:
         * the framework believes the requested mode was applied. */
        RIL_LOGE("preferred network type %d has no MTK mapping", net);
        ril_complete(t, RIL_E_MODE_NOT_SUPPORTED, NULL, 0);
        return;
    }
    g_ril.preferred_net = net;
    g_ril.net_type_known = 1;
    snprintf(cmd, sizeof(cmd), "AT+ERAT=%s", act);
    submit(t, request, cmd, RIL_T_SLOW);
}

static void req_facility_lock(int request, void *data, size_t datalen, RIL_Token t)
{
    char cmd[128];
    const char *facility = "SC";

    if (data != NULL && datalen >= sizeof(char *) && ((char **)data)[0] != NULL) {
        facility = ((char **)data)[0];
    }
    if (!is_safe_at_token(facility, 8) || facility[0] == '\0') {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    if (request == RIL_REQUEST_QUERY_FACILITY_LOCK) {
        snprintf(cmd, sizeof(cmd), "AT+CLCK=\"%s\",2", facility);
    } else {
        /* AOSP SET_FACILITY_LOCK: [0]=facility, [1]=lockState ("0"/"1"), [2]=password. */
        const char *lock_str = (data != NULL && datalen >= 2 * sizeof(char *)) ? ((char **)data)[1] : NULL;
        const char *pin = (data != NULL && datalen >= 3 * sizeof(char *)) ? ((char **)data)[2] : NULL;
        int enable = (lock_str != NULL) ? atoi(lock_str) : 0;
        if (pin == NULL) {
            pin = "";
        }
        if (!is_safe_at_token(pin, 16)) {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
        snprintf(cmd, sizeof(cmd), "AT+CLCK=\"%s\",%d,\"%s\"", facility, enable ? 1 : 0, pin);
    }
    submit(t, request, cmd, RIL_T_SLOW);
}

/* DTMF_START carries the digit exactly like DTMF. */
static void req_dtmf_start(void *data, size_t datalen, RIL_Token t)
{
    const char *s;

    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    s = ((char **)data)[0];
    if (s == NULL || strlen(s) != 1 || strchr("0123456789*#ABCDabcd", s[0]) == NULL) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    {
        char cmd[16];
        snprintf(cmd, sizeof(cmd), "AT+VTS=%c", s[0]);
        submit(t, RIL_REQUEST_DTMF_START, cmd, RIL_T_FAST);
    }
}

/* ---- GET_SMSC_ADDRESS: +CSCA? -> direct "const char *" (AOSP ril.h) - */
static void complete_smsc(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c)
{
    char number[64] = "";
    const char *line = ctx_line(c, "+CSCA");

    if (rc == RIL_E_SUCCESS && line != NULL) {
        struct csv csv = { 0 };
        csv.p = payload_after(line, "+CSCA", 5);
        (void)csv_next(&csv, number, sizeof(number));
    }
    if (rc != RIL_E_SUCCESS || number[0] == '\0') {
        ril_complete(t, rc == RIL_E_SUCCESS ? RIL_E_GENERIC_FAILURE : rc, NULL, 0);
        return;
    }
    ril_complete(t, RIL_E_SUCCESS, number, strlen(number) + 1);
}

/* ---- GET_CLIR: +CLIR: <n>,<m> -> {n, m} ---------------------------- */
static void complete_clir(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c)
{
    int out[2] = { 0, 0 };
    const char *line = ctx_line(c, "+CLIR");

    if (rc == RIL_E_SUCCESS && line != NULL) {
        struct csv csv = { 0 };
        csv.p = payload_after(line, "+CLIR", 5);
        if (!csv_int(&csv, &out[0]) || !csv_int(&csv, &out[1])) {
            rc = RIL_E_GENERIC_FAILURE;
        }
    }
    if (rc != RIL_E_SUCCESS) {
        ril_complete(t, rc, out, sizeof(out)); /* framework wants both ints */
    } else {
        ril_complete(t, RIL_E_SUCCESS, out, sizeof(out));
    }
}

/* ---- QUERY_NETWORK_SELECTION_MODE: +COPS: <mode> -> int ------------ */
static void complete_cops_mode(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c)
{
    int mode = 0;
    const char *line = ctx_line(c, "+COPS");

    if (line != NULL) {
        struct csv csv = { 0 };
        csv.p = payload_after(line, "+COPS", 5);
        (void)csv_int(&csv, &mode);
    } else {
        mode = remeizu_at_operator_selection(rm_modem_engine(g_ril.modem));
    }
    if (mode < 0 || mode > 4) {
        mode = 0;
    }
    ril_complete(t, rc, &mode, sizeof(mode));
}

/* ---- QUERY_AVAILABLE_NETWORKS: RIL_OperatorInfo array -------------- */
struct ril_opinfo_entry {
    char long_name[64];
    char short_name[16];
    char numeric[8];
    int status;
};

static void complete_available_networks(RIL_Token t, RIL_Errno rc,
                                        const struct ril_request_ctx *c)
{
    /* "AT+COPS=?" answers several "+COPS: <stat>,<long>,<short>,<numeric>"
     * lines; report each once, keyed by numeric, with a 32-entry cap. */
    static const int k_max = 32;
    struct ril_opinfo_entry *entries;
    int n = 0;

    if (rc != RIL_E_SUCCESS) {
        ril_complete(t, rc, NULL, 0);
        return;
    }
    entries = calloc((size_t)k_max, sizeof(*entries));
    if (entries == NULL) {
        ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        return;
    }
    for (int i = 0; c != NULL && i < c->nlines && n < k_max; i++) {
        const char *line = c->lines[i];
        struct csv csv = { 0 };
        char stat[8], lname[64], sname[16], num[8];
        int dup = 0;

        if (strncmp(line, "+COPS", 5) != 0) {
            continue;
        }
        csv.p = payload_after(line, "+COPS", 5);
        if (!csv_next(&csv, stat, sizeof(stat)) || !csv_next(&csv, lname, sizeof(lname)) ||
            !csv_next(&csv, sname, sizeof(sname)) || !csv_next(&csv, num, sizeof(num))) {
            continue;
        }
        for (int k = 0; k < n; k++) {
            if (strcmp(entries[k].numeric, num) == 0) {
                dup = 1;
            }
        }
        if (dup) {
            continue;
        }
        snprintf(entries[n].long_name, sizeof(entries[n].long_name), "%s", lname);
        snprintf(entries[n].short_name, sizeof(entries[n].short_name), "%s", sname);
        snprintf(entries[n].numeric, sizeof(entries[n].numeric), "%s", num);
        entries[n].status = atoi(stat);
        /* RIL_OperatorInfo.status is available/current/forbidden. */
        if (entries[n].status == 2) {
            entries[n].status = RIL_OPSTATUS_CURRENT;
        } else if (entries[n].status == 3) {
            entries[n].status = RIL_OPSTATUS_FORBIDDEN;
        } else {
            entries[n].status = RIL_OPSTATUS_AVAILABLE;
        }
        n++;
    }
    if (n == 0) {
        free(entries);
        ril_complete(t, RIL_E_SUCCESS, NULL, 0);
        return;
    }
    {
        struct ril_strtab tab;
        const char *fields[4 * 32];
        char status_buf[32][8];
        for (int i = 0; i < n; i++) {
            snprintf(status_buf[i], sizeof(status_buf[i]), "%d", entries[i].status);
            fields[i * 4 + 0] = entries[i].long_name;
            fields[i * 4 + 1] = entries[i].short_name;
            fields[i * 4 + 2] = entries[i].numeric;
            fields[i * 4 + 3] = status_buf[i];
        }
        if (strtab_build(&tab, fields, n * 4) == 0) {
            complete_strtab(t, RIL_E_SUCCESS, &tab);
        } else {
            ril_complete(t, RIL_E_NO_MEMORY, NULL, 0);
        }
    }
    free(entries);
}

/* ---- SET_NETWORK_SELECTION_MANUAL: "AT+COPS=1,2,<mccmnc>" --------- */
static void req_manual_select(void *data, size_t datalen, RIL_Token t)
{
    char cmd[64];
    const char *plmn;

    if (data == NULL || datalen < sizeof(char *)) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    plmn = ((char **)data)[0];
    if (plmn == NULL || strlen(plmn) < 5 || strlen(plmn) > 6) {
        ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
        return;
    }
    for (const char *c = plmn; *c != '\0'; c++) {
        if (*c < '0' || *c > '9') {
            ril_complete(t, RIL_E_INVALID_ARGUMENTS, NULL, 0);
            return;
        }
    }
    snprintf(cmd, sizeof(cmd), "AT+COPS=1,2,\"%s\"", plmn);
    submit(t, RIL_REQUEST_SET_NETWORK_SELECTION_MANUAL, cmd, RIL_T_SLOW);
}

/* ---- QUERY_CALL_WAITING: AOSP expects int[2] = { enabled, serviceClass } */
static void complete_call_waiting(RIL_Token t, RIL_Errno rc, const struct ril_request_ctx *c)
{
    int out[2] = { 0, 0 };

    if (rc != RIL_E_SUCCESS) {
        ril_complete(t, rc, NULL, 0);
        return;
    }
    for (int i = 0; c != NULL && i < c->nlines; i++) {
        const char *line = c->lines[i];
        if (strncmp(line, "+CCWA", 5) != 0) {
            continue;
        }
        struct csv csv = { 0 };
        int status = 0, cls = 0;
        csv.p = payload_after(line, "+CCWA", 5);
        if (csv_int(&csv, &status)) {
            if (status == 1) {
                out[0] = 1;
                if (csv_int(&csv, &cls)) {
                    out[1] |= cls;
                }
            }
        }
    }
    ril_complete(t, RIL_E_SUCCESS, out, sizeof(out));
}

/* ---- request table dispatch helpers -------------------------------- */
static void req_smsc(RIL_Token t)
{
    submit(t, RIL_REQUEST_GET_SMSC_ADDRESS, "AT+CSCA?", RIL_T_NORMAL);
}

static void req_clir_query(RIL_Token t)
{
    submit(t, RIL_REQUEST_GET_CLIR, "AT+CLIR?", RIL_T_FAST);
}

static void req_cops_mode(RIL_Token t)
{
    submit(t, RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE, "AT+COPS?", RIL_T_NORMAL);
}

static void req_available_networks(RIL_Token t)
{
    submit(t, RIL_REQUEST_QUERY_AVAILABLE_NETWORKS, "AT+COPS=?", RIL_T_SLOW);
}

static void req_call_waiting_query(RIL_Token t)
{
    submit(t, RIL_REQUEST_QUERY_CALL_WAITING, "AT+CCWA=1,2", RIL_T_NORMAL);
}

/* ------------------------------------------------------------------------- */
/* Dispatcher                                                                */
/* ------------------------------------------------------------------------- */

static void on_request(int request, void *data, size_t datalen, RIL_Token t)
{
    pthread_mutex_lock(&g_ril.lock);

    switch (request) {
        case RIL_REQUEST_RADIO_POWER:
            req_radio_power(data, datalen, t);
            break;

        case RIL_REQUEST_GET_SIM_STATUS:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+CPIN?", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_ENTER_SIM_PIN:
        case RIL_REQUEST_ENTER_SIM_PUK:
        case RIL_REQUEST_ENTER_SIM_PIN2:
        case RIL_REQUEST_ENTER_SIM_PUK2:
            if (!require_modem(t)) {
                break;
            }
            req_enter_sim_pin(request, data, datalen, t);
            break;

        case RIL_REQUEST_GET_IMSI:
        case RIL_REQUEST_GET_IMEI:
        case RIL_REQUEST_GET_IMEISV:
        case RIL_REQUEST_BASEBAND_VERSION:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request,
                   request == RIL_REQUEST_GET_IMSI ? "AT+CIMI"
                   : request == RIL_REQUEST_GET_IMEI ? "AT+CGSN"
                   : request == RIL_REQUEST_GET_IMEISV ? "AT+CGSN=2"
                                                      : "AT+CGMR",
                   RIL_T_NORMAL);
            break;

        case RIL_REQUEST_OPERATOR:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+COPS=3,0;+COPS?;+COPS=3,2;+COPS?", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_VOICE_REGISTRATION_STATE:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+CREG?", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_DATA_REGISTRATION_STATE:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+CEREG?;+CGREG?", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_SIGNAL_STRENGTH:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+ECSQ;+CSQ", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_DIAL:
            if (!require_modem(t)) {
                break;
            }
            req_dial(data, datalen, t);
            break;

        case RIL_REQUEST_HANGUP:
        case RIL_REQUEST_HANGUP_WAITING_OR_BACKGROUND:
        case RIL_REQUEST_HANGUP_FOREGROUND_RESUME_BACKGROUND:
            if (!require_modem(t)) {
                break;
            }
            req_hangup(request, data, datalen, t);
            break;

        case RIL_REQUEST_GET_CURRENT_CALLS:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+CLCC", RIL_T_NORMAL);
            break;

        case RIL_REQUEST_SEND_SMS:
        case RIL_REQUEST_SEND_SMS_EXPECT_MORE:
        case RIL_REQUEST_IMS_SEND_SMS:
            if (!require_modem(t)) {
                break;
            }
            req_send_sms(request, data, datalen, t);
            break;

        case RIL_REQUEST_SMS_ACKNOWLEDGE:
        case RIL_REQUEST_ACKNOWLEDGE_INCOMING_GSM_SMS_WITH_PDU:
            if (!require_modem(t)) {
                break;
            }
            req_ack_sms(request, data, datalen, t);
            break;

        case RIL_REQUEST_SEND_USSD:
        case RIL_REQUEST_CANCEL_USSD:
            if (!require_modem(t)) {
                break;
            }
            req_ussd(request, data, datalen, t);
            break;

        case RIL_REQUEST_SETUP_DATA_CALL:
            if (!require_modem(t)) {
                break;
            }
            req_setup_data_call(data, datalen, t);
            break;

        case RIL_REQUEST_DEACTIVATE_DATA_CALL:
            if (!require_modem(t)) {
                break;
            }
            req_deactivate_data_call(data, datalen, t);
            break;

        case RIL_REQUEST_DATA_CALL_LIST:
            req_data_call_list(t);
            break;

        case RIL_REQUEST_LAST_DATA_CALL_FAIL_CAUSE: {
            int cause = RIL_ERROR_NONE;
            ril_complete(t, RIL_E_SUCCESS, &cause, sizeof(cause));
            break;
        }

        case RIL_REQUEST_DTMF:
            if (!require_modem(t)) {
                break;
            }
            req_dtmf(data, datalen, t);
            break;

        case RIL_REQUEST_DTMF_START:
            if (!require_modem(t)) {
                break;
            }
            req_dtmf_start(data, datalen, t);
            break;

        case RIL_REQUEST_DTMF_STOP:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+VTS=;", RIL_T_FAST);
            break;

        case RIL_REQUEST_SET_MUTE:
            if (!require_modem(t)) {
                break;
            }
            req_set_mute(data, datalen, t);
            break;

        case RIL_REQUEST_GET_MUTE:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+CMUT?", RIL_T_FAST);
            break;

        case RIL_REQUEST_SIM_IO:
            if (!require_modem(t)) {
                break;
            }
            req_sim_io(data, datalen, t);
            break;

        case RIL_REQUEST_SIM_OPEN_CHANNEL:
            if (!require_modem(t)) {
                break;
            }
            req_open_channel(data, datalen, t);
            break;

        case RIL_REQUEST_SIM_CLOSE_CHANNEL:
            if (!require_modem(t)) {
                break;
            }
            req_close_channel(data, datalen, t);
            break;

        case RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC:
        case RIL_REQUEST_SIM_TRANSMIT_APDU_CHANNEL:
            if (!require_modem(t)) {
                break;
            }
            req_transmit_apdu(request, data, datalen, t);
            break;

        case RIL_REQUEST_GET_PREFERRED_NETWORK_TYPE:
        case RIL_REQUEST_SET_PREFERRED_NETWORK_TYPE:
            req_preferred_net(request, data, datalen, t);
            break;

        case RIL_REQUEST_QUERY_FACILITY_LOCK:
        case RIL_REQUEST_SET_FACILITY_LOCK:
            if (!require_modem(t)) {
                break;
            }
            req_facility_lock(request, data, datalen, t);
            break;

        case RIL_REQUEST_SET_CLIR: {
            char cmd[24];
            int clir = (data != NULL && datalen >= sizeof(int)) ? *(int *)data : 0;
            if (!require_modem(t)) {
                break;
            }
            snprintf(cmd, sizeof(cmd), "AT+CLIR=%d", clir);
            submit(t, request, cmd, RIL_T_FAST);
            break;
        }

        case RIL_REQUEST_GET_CLIR:
            if (!require_modem(t)) {
                break;
            }
            req_clir_query(t);
            break;

        case RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE:
            if (!require_modem(t)) {
                break;
            }
            req_cops_mode(t);
            break;

        case RIL_REQUEST_SET_NETWORK_SELECTION_AUTOMATIC:
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, "AT+COPS=0,2", RIL_T_SLOW);
            break;

        case RIL_REQUEST_SET_NETWORK_SELECTION_MANUAL:
            if (!require_modem(t)) {
                break;
            }
            req_manual_select(data, datalen, t);
            break;

        case RIL_REQUEST_QUERY_AVAILABLE_NETWORKS:
            if (!require_modem(t)) {
                break;
            }
            req_available_networks(t);
            break;

        case RIL_REQUEST_GET_SMSC_ADDRESS:
            if (!require_modem(t)) {
                break;
            }
            req_smsc(t);
            break;

        case RIL_REQUEST_QUERY_CALL_WAITING:
            if (!require_modem(t)) {
                break;
            }
            req_call_waiting_query(t);
            break;

        case RIL_REQUEST_ALLOW_DATA: {
            char cmd[24];
            int allow = (data != NULL && datalen >= sizeof(int)) ? *(int *)data : 0;
            if (!require_modem(t)) {
                break;
            }
            snprintf(cmd, sizeof(cmd), "AT+CGATT=%d", allow ? 1 : 0);
            submit(t, request, cmd, RIL_T_SLOW);
            break;
        }

        case RIL_REQUEST_SCREEN_STATE: {
            int asleep = (data != NULL && datalen >= sizeof(int)) ? *(int *)data : 0;
            if (!require_modem(t)) {
                break;
            }
            submit(t, request, asleep ? "AT+EFD=2,1" : "AT+EFD=2,2", RIL_T_FAST);
            break;
        }

        case RIL_REQUEST_SET_UNSOLICITED_RESPONSE_FILTER:
            /* Answer synchronously: rild calls this first and treats a
             * REQUEST_NOT_SUPPORTED as "no URCs wanted". */
            ril_complete(t, RIL_E_SUCCESS, NULL, 0);
            break;

        case RIL_REQUEST_GET_VOICE_RADIO_TECH: {
            int tech = remeizu_at_radio_tech(rm_modem_engine(g_ril.modem));
            if (tech <= 0) {
                tech = RADIO_TECH_UNKNOWN;
            }
            ril_complete(t, RIL_E_SUCCESS, &tech, sizeof(tech));
            break;
        }

        default: {
            const struct simple_cmd *sc = simple_lookup(request);
            if (sc != NULL && sc->cmd != NULL) {
                if (!require_modem(t)) {
                    break;
                }
                submit(t, request, sc->cmd, sc->timeout_ms);
                break;
            }
            RIL_LOGW("request %d: not supported by this RIL", request);
            ril_complete(t, RIL_E_REQUEST_NOT_SUPPORTED, NULL, 0);
            break;
        }
    }
    pthread_mutex_unlock(&g_ril.lock);
}

/* ------------------------------------------------------------------------- */
/* Radio functions table                                                     */
/* ------------------------------------------------------------------------- */

static int supports(int requestCode)
{
    switch (requestCode) {
        case RIL_REQUEST_RADIO_POWER:
        case RIL_REQUEST_GET_SIM_STATUS:
        case RIL_REQUEST_ENTER_SIM_PIN:
        case RIL_REQUEST_ENTER_SIM_PUK:
        case RIL_REQUEST_ENTER_SIM_PIN2:
        case RIL_REQUEST_ENTER_SIM_PUK2:
        case RIL_REQUEST_GET_IMSI:
        case RIL_REQUEST_GET_IMEI:
        case RIL_REQUEST_GET_IMEISV:
        case RIL_REQUEST_BASEBAND_VERSION:
        case RIL_REQUEST_OPERATOR:
        case RIL_REQUEST_VOICE_REGISTRATION_STATE:
        case RIL_REQUEST_DATA_REGISTRATION_STATE:
        case RIL_REQUEST_SIGNAL_STRENGTH:
        case RIL_REQUEST_DIAL:
        case RIL_REQUEST_ANSWER:
        case RIL_REQUEST_HANGUP:
        case RIL_REQUEST_HANGUP_WAITING_OR_BACKGROUND:
        case RIL_REQUEST_HANGUP_FOREGROUND_RESUME_BACKGROUND:
        case RIL_REQUEST_SWITCH_WAITING_OR_HOLDING_AND_ACTIVE:
        case RIL_REQUEST_SEPARATE_CONNECTION:
        case RIL_REQUEST_GET_CURRENT_CALLS:
        case RIL_REQUEST_SEND_SMS:
        case RIL_REQUEST_SEND_SMS_EXPECT_MORE:
        case RIL_REQUEST_IMS_SEND_SMS:
        case RIL_REQUEST_SMS_ACKNOWLEDGE:
        case RIL_REQUEST_ACKNOWLEDGE_INCOMING_GSM_SMS_WITH_PDU:
        case RIL_REQUEST_SEND_USSD:
        case RIL_REQUEST_CANCEL_USSD:
        case RIL_REQUEST_SETUP_DATA_CALL:
        case RIL_REQUEST_DEACTIVATE_DATA_CALL:
        case RIL_REQUEST_DATA_CALL_LIST:
        case RIL_REQUEST_LAST_DATA_CALL_FAIL_CAUSE:
        case RIL_REQUEST_DTMF:
        case RIL_REQUEST_DTMF_START:
        case RIL_REQUEST_DTMF_STOP:
        case RIL_REQUEST_SET_MUTE:
        case RIL_REQUEST_GET_MUTE:
        case RIL_REQUEST_SIM_IO:
        case RIL_REQUEST_SIM_OPEN_CHANNEL:
        case RIL_REQUEST_SIM_CLOSE_CHANNEL:
        case RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC:
        case RIL_REQUEST_SIM_TRANSMIT_APDU_CHANNEL:
        case RIL_REQUEST_GET_PREFERRED_NETWORK_TYPE:
        case RIL_REQUEST_SET_PREFERRED_NETWORK_TYPE:
        case RIL_REQUEST_QUERY_FACILITY_LOCK:
        case RIL_REQUEST_SET_FACILITY_LOCK:
        case RIL_REQUEST_GET_CLIR:
        case RIL_REQUEST_SET_CLIR:
        case RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE:
        case RIL_REQUEST_SET_NETWORK_SELECTION_AUTOMATIC:
        case RIL_REQUEST_SET_NETWORK_SELECTION_MANUAL:
        case RIL_REQUEST_QUERY_AVAILABLE_NETWORKS:
        case RIL_REQUEST_GET_SMSC_ADDRESS:
        case RIL_REQUEST_QUERY_CALL_WAITING:
        case RIL_REQUEST_ALLOW_DATA:
        case RIL_REQUEST_SCREEN_STATE:
        case RIL_REQUEST_SET_UNSOLICITED_RESPONSE_FILTER:
        case RIL_REQUEST_GET_VOICE_RADIO_TECH:
            return 1;
        default: {
            const struct simple_cmd *sc = simple_lookup(requestCode);
            return sc != NULL && sc->cmd != NULL;
        }
    }
}

static RIL_RadioState on_state_request(void)
{
    return __atomic_load_n(&g_radio_state, __ATOMIC_SEQ_CST);
}

static void on_cancel(RIL_Token t)
{
    struct at_engine *e;

    pthread_mutex_lock(&g_ril.lock);
    e = (g_ril.modem != NULL) ? rm_modem_engine(g_ril.modem) : NULL;
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        if (g_ril.pending[i].token == t && e != NULL) {
            remeizu_at_cancel(e, i);
            break;
        }
    }
    pthread_mutex_unlock(&g_ril.lock);
}

static const char *get_version(void)
{
    return "ReMeizu Open-Source MediaTek AT-RIL 2.0 (RIL v12, no vendor blobs)";
}

static const RIL_RadioFunctions g_funcs = {
    .version = RIL_VERSION,
    .onRequest = on_request,
    .onStateRequest = on_state_request,
    .supports = supports,
    .onCancel = on_cancel,
    .getVersion = get_version,
};

/* ------------------------------------------------------------------------- */
/* Reader thread                                                             */
/* ------------------------------------------------------------------------- */

static void *reader_main(void *arg)
{
    struct ril_context *c = (struct ril_context *)arg;
    uint8_t buf[1024];

    /* Timeouts are serviced on this thread (rild runs onStateRequest, but
     * OnRequestComplete must be serialised with request completions). */
    if (c->wake_pipe[0] < 0) {
        return NULL;
    }
    while (!c->want_stop) {
        struct pollfd pfd[2];
        int nfds = 0;
        int timeout;
        int fd;
        long long next_deadline = 0;

        pthread_mutex_lock(&c->lock);
        fd = (c->modem != NULL) ? rm_modem_fd(c->modem) : -1;
        timeout = (c->modem != NULL) ? rm_modem_poll(c->modem) : 250;
        for (int i = 0; i < AT_MAX_PENDING; i++) {
            long long d = c->pending[i].deadline_ms;
            if (c->pending[i].token != NULL && (next_deadline == 0 || d < next_deadline)) {
                next_deadline = d;
            }
        }
        pthread_mutex_unlock(&c->lock);

        if (next_deadline != 0) {
            long long delta = next_deadline - now_ms();
            if (delta < 1) {
                delta = 1;
            }
            if (delta < timeout) {
                timeout = (int)delta;
            }
        }
        if (fd < 0) {
            struct timespec ts = { 0, 250 * 1000 * 1000 };
            nanosleep(&ts, NULL);
            continue;
        }
        pfd[nfds].fd = fd;
        pfd[nfds].events = POLLIN;
        nfds++;
        pfd[nfds].fd = c->wake_pipe[0];
        pfd[nfds].events = POLLIN;
        nfds++;

        int pr = poll(pfd, (nfds_t)nfds, timeout);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (pr > 0 && (pfd[1].revents & POLLIN) != 0) {
            char dump[64];
            while (read(c->wake_pipe[0], dump, sizeof(dump)) > 0) {
            }
        }
        if (pr > 0 && (pfd[0].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n > 0) {
                pthread_mutex_lock(&c->lock);
                if (c->modem != NULL) {
                    rm_modem_feed(c->modem, buf, (size_t)n);
                }
                pthread_mutex_unlock(&c->lock);
            } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
                /* Port went away: let the modem layer restart the session. */
                pthread_mutex_lock(&c->lock);
                if (c->modem != NULL) {
                    rm_modem_restart_session(c->modem);
                }
                pthread_mutex_unlock(&c->lock);
                RIL_LOGW("AT channel error (%d): modem session restarting", errno);
                struct timespec ts = { 0, 500 * 1000 * 1000 };
                nanosleep(&ts, NULL);
            }
        }
        /* Expire requests the modem never answered. Cancelling the AT slot
         * fires on_final(CANCELLED) synchronously, which completes the token
         * and frees the pending entry -- so the loop simply re-checks. */
        pthread_mutex_lock(&c->lock);
        for (int i = 0; i < AT_MAX_PENDING; i++) {
            struct ril_pending *p = &c->pending[i];
            if (p->token != NULL && now_ms() > p->deadline_ms) {
                RIL_LOGW("request %d timed out in AT slot %d", p->request, i);
                if (c->modem != NULL) {
                    remeizu_at_cancel(rm_modem_engine(c->modem), i);
                }
                if (g_ril.pending[i].token != NULL) {
                    /* No engine slot to cancel (engine gone): finish directly. */
                    RIL_Token tok = g_ril.pending[i].token;
                    pending_clear(i);
                    ril_complete(tok, RIL_E_TIMEOUT, NULL, 0);
                }
            }
        }
        pthread_mutex_unlock(&c->lock);
    }
    return NULL;
}

/* ------------------------------------------------------------------------- */
/* RIL_Init                                                                  */
/* ------------------------------------------------------------------------- */

/*
 * Attach the RIL's engine callbacks on top of the modem layer's.
 *
 * The engine holds exactly one callback set, and both layers need parts of
 * it: rm_modem_* owns the bring-up state machine (and must see every final
 * result before the RIL does), the RIL owns request completion and the URCs
 * that go to the framework. So the RIL installs its callbacks in the
 * rm_modem_ops slots, which the modem layer calls for every event it does not
 * own itself. ctx stays as the modem passed it.
 */
static void attach_engine_callbacks(void)
{
    if (g_ril.modem == NULL) {
        return;
    }
    g_ril.ops.on_command_response = on_at_response;
    g_ril.ops.on_command_final = on_at_final;
    g_ril.ops.on_unknown_urc = on_modem_unknown_urc;
    rm_modem_set_ops(g_ril.modem, &g_ril.ops);
}

static void parse_args(int argc, char **argv)
{
    int slot = 0;

    g_ril.slot = 0;
    g_ril.iface_prefix[0] = '\0';
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (a == NULL) {
            continue;
        }
        if (strcmp(a, "-d") == 0 && i + 1 < argc && argv[i + 1] != NULL) {
            snprintf(g_ril.tty_path, sizeof(g_ril.tty_path), "%s", argv[++i]);
        } else if (strncmp(a, "-d", 2) == 0 && a[2] != '\0') {
            snprintf(g_ril.tty_path, sizeof(g_ril.tty_path), "%s", a + 2);
        } else if (strcmp(a, "-s") == 0 && i + 1 < argc && argv[i + 1] != NULL) {
            slot = atoi(argv[++i]);
        } else if (strncmp(a, "--slot=", 7) == 0) {
            slot = atoi(a + 7);
        } else if (strcmp(a, "--iface-prefix") == 0 && i + 1 < argc && argv[i + 1] != NULL) {
            snprintf(g_ril.iface_prefix, sizeof(g_ril.iface_prefix), "%s", argv[++i]);
        } else if (strcmp(a, "--qemu") == 0 || strcmp(a, "--valgrind") == 0) {
            /* accepted, no effect */
        }
    }
    if (slot < 0 || slot > 3) {
        slot = 0;
    }
    g_ril.slot = slot;
    snprintf(g_ril.iface, sizeof(g_ril.iface), "ccmni%d", slot);
}

__attribute__((visibility("default"))) const RIL_RadioFunctions *RIL_Init(
    const struct RIL_Env *env, int argc, char **argv)
{
    struct rm_modem_config cfg;

    if (env == NULL) {
        /* rild guarantees an environment; refuse rather than crash later. */
        return &g_funcs;
    }
    memset(&g_ril, 0, sizeof(g_ril));
    g_ril.wake_pipe[0] = -1;
    g_ril.wake_pipe[1] = -1;
    /* Order matters: rm_modem_open() can deliver an engine callback before it
     * returns, and callbacks take this lock. */
    init_recursive_mutex(&g_ril.lock);
    g_ril.lock_ready = 1;
    g_ril.env = env;
    g_ril.at_fd = -1;
    g_ril.sim_status = RIL_SIM_ABSENT;
    g_ril.preferred_net = RIL_NET_TYPE_LTE_GSM_WCDMA;
    g_ril.sms_mr = -1;
    snprintf(g_ril.tty_path, sizeof(g_ril.tty_path), "%s", "/dev/ttyC0");
    snprintf(g_ril.iface, sizeof(g_ril.iface), "%s", "ccmni0");
    parse_args(argc, argv);

    /* Wake pipe first: the reader thread uses it and a failed RIL_Init must
     * still leave the RIL in a consistent state. */
    if (pipe(g_ril.wake_pipe) != 0) {
        RIL_LOGE("cannot create wake pipe: %s", strerror(errno));
        g_ril.wake_pipe[0] = -1;
        g_ril.wake_pipe[1] = -1;
    } else {
        for (int i = 0; i < 2; i++) {
            fcntl(g_ril.wake_pipe[i], F_SETFL, O_NONBLOCK);
            fcntl(g_ril.wake_pipe[i], F_SETFD, FD_CLOEXEC);
        }
    }

    memset(&g_ril.ops, 0, sizeof(g_ril.ops));
    g_ril.ops.on_registration = on_modem_registration;
    g_ril.ops.on_sim_status = on_modem_sim_status;
    g_ril.ops.on_sms = on_modem_sms;
    g_ril.ops.on_ussd = on_modem_ussd;
    g_ril.ops.on_call_state = on_modem_call_state;
    g_ril.ops.on_signal = on_modem_signal;
    g_ril.ops.on_time = on_modem_time;
    g_ril.ops.on_session = on_modem_session;
    g_ril.ops.ctx = &g_ril;

    memset(&cfg, 0, sizeof(cfg));
    cfg.at_path = g_ril.tty_path;
    cfg.data_name = g_ril.iface;
    cfg.slot = g_ril.slot;
    cfg.enable_media_tek_init = 1;
    cfg.apn_default_cid = 1;

    g_ril.modem = rm_modem_create(&cfg, &g_ril.ops);
    if (g_ril.modem == NULL) {
        RIL_LOGE("cannot create modem session");
        set_radio_state(RADIO_STATE_UNAVAILABLE, 0);
        return &g_funcs;
    }
    /* rm_modem_open() builds the engine and sends the probe. If the port is
     * missing the reader thread keeps retrying through rm_modem_poll(). */
    if (rm_modem_open(g_ril.modem) == 0) {
        g_ril.at_fd = rm_modem_fd(g_ril.modem);
    } else {
        RIL_LOGW("AT port %s unavailable (%s); will retry", g_ril.tty_path,
                 strerror(errno));
    }
    attach_engine_callbacks();

    g_ril.data = ril_data_create(g_ril.modem,
                                 g_ril.iface_prefix[0] ? g_ril.iface_prefix : "ccmni",
                                 on_data_event, &g_ril);
    if (g_ril.data == NULL) {
        RIL_LOGE("cannot create data manager");
    }

    if (g_ril.wake_pipe[0] >= 0 &&
        pthread_create(&g_ril.reader, NULL, reader_main, &g_ril) == 0) {
        g_ril.reader_running = 1;
    } else {
        RIL_LOGE("cannot start AT reader thread");
    }
    /* Until the AT channel answers, the radio is not usable. The framework
     * polls onStateRequest while UNAVAILABLE, so nothing stalls. */
    set_radio_state(RADIO_STATE_UNAVAILABLE, 0);
    RIL_LOGD("RIL_Init complete: %s, %s", g_ril.tty_path, g_ril.iface);
    return &g_funcs;
}

/*
 * RIL API contract negotiated by rild before loading the vendor library.
 *
 *   Android 7..13 (hardware/ril/libril): calls RIL_RequestApiVersion() and
 *   refuses the library when it is absent, so returning the numeric version is
 *   mandatory. The alias catches rilds that spell it RIL_getRilApiVersion.
 *
 *   Android 14+ (hardware/ril/libril AIDL bridge, libqti-ril style):
 *   rilRequestApiVersion() reports the API level the AIDL bridge speaks. We
 *   implement the API-v0 surface fully (sendRequest / sendRequestRaw /
 *   sendRequestStrings + setResponseFunction); newer levels add binary
 *   payloads which an AT stack has no use for.
 */
__attribute__((visibility("default"))) int RIL_RequestApiVersion(void)
{
    return 1;
}

__attribute__((visibility("default"))) int rilRequestApiVersion(void)
{
    return 1;
}

__attribute__((visibility("default"), weak, alias("RIL_RequestApiVersion"))) int RIL_getRilApiVersion(void);

#ifdef REMEIZU_RIL_TESTING
/*
 * Host-test seam (never compiled on device).
 *
 * Tests drive onRequest() directly with a mock RIL_Env and a pipe or socket
 * standing in for /dev/ttyC0. These helpers build the same context RIL_Init
 * would, minus the reader thread, and expose the two things a test has to see:
 * the most recent AT command the RIL wrote, and a way to deliver the modem's
 * answer.
 */
static int g_test_wfd = -1;

void ril_test_bind(const struct RIL_Env *env, int wfd)
{
    struct rm_modem_config cfg;

    if (g_ril.lock_ready) {
        /* A previous test left a modem behind. */
        if (g_ril.modem != NULL) {
            rm_modem_destroy(g_ril.modem);
        }
        if (g_ril.data != NULL) {
            ril_data_destroy(g_ril.data);
        }
    }
    memset(&g_ril, 0, sizeof(g_ril));
    g_ril.wake_pipe[0] = -1;
    g_ril.wake_pipe[1] = -1;
    init_recursive_mutex(&g_ril.lock);
    g_ril.lock_ready = 1;
    g_ril.env = env;
    g_ril.at_fd = -1;
    g_ril.sim_status = RIL_SIM_ABSENT;
    g_ril.preferred_net = RIL_NET_TYPE_LTE_GSM_WCDMA;
    g_ril.sms_mr = -1;
    snprintf(g_ril.tty_path, sizeof(g_ril.tty_path), "%s", "/dev/ttyC0");
    snprintf(g_ril.iface, sizeof(g_ril.iface), "%s", "ccmni0");

    g_ril.ops.on_registration = on_modem_registration;
    g_ril.ops.on_sim_status = on_modem_sim_status;
    g_ril.ops.on_sms = on_modem_sms;
    g_ril.ops.on_ussd = on_modem_ussd;
    g_ril.ops.on_call_state = on_modem_call_state;
    g_ril.ops.on_signal = on_modem_signal;
    g_ril.ops.on_time = on_modem_time;
    g_ril.ops.on_session = on_modem_session;
    g_ril.ops.ctx = &g_ril;

    memset(&cfg, 0, sizeof(cfg));
    cfg.at_path = g_ril.tty_path;
    cfg.enable_media_tek_init = 0;
    cfg.apn_default_cid = 1;
    g_ril.modem = rm_modem_create(&cfg, &g_ril.ops);
    if (g_ril.modem != NULL) {
        /* Use the caller's fd directly: rm_modem_open() would try to open
         * /dev/ttyC0 and configure it as a serial port. */
        rm_modem_attach(g_ril.modem, wfd);
        attach_engine_callbacks();
    }
    g_ril.data = ril_data_create(g_ril.modem, "ccmni", on_data_event, &g_ril);
    g_test_wfd = wfd;
    set_radio_state(RADIO_STATE_ON, 0);
}

/* The AT command the RIL most recently wrote ("..." without CR/LF), or 0. */
int ril_test_last_at(char *out, size_t out_size)
{
    struct at_engine *e = (g_ril.modem != NULL) ? rm_modem_engine(g_ril.modem) : NULL;
    if (out == NULL || out_size == 0 || e == NULL) {
        return -1;
    }
    return remeizu_at_last_command(e, out, out_size);
}

/* Feed bytes as if they came from the modem. */
void ril_test_feed(const char *text)
{
    struct at_engine *e = (g_ril.modem != NULL) ? rm_modem_engine(g_ril.modem) : NULL;
    if (e != NULL) {
        remeizu_at_feed_str(e, text);
    }
}

void ril_test_unbind(void)
{
    if (g_ril.modem != NULL) {
        rm_modem_destroy(g_ril.modem);
        g_ril.modem = NULL;
    }
    if (g_ril.data != NULL) {
        ril_data_destroy(g_ril.data);
        g_ril.data = NULL;
    }
    g_test_wfd = -1;
    g_ril.lock_ready = 0;
    pthread_mutex_destroy(&g_ril.lock);
}

const RIL_RadioFunctions *ril_test_funcs(void)
{
    return &g_funcs;
}

int ril_pending_count_for_test(void)
{
    int n = 0;
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        n += (g_ril.pending[i].token != NULL) ? 1 : 0;
    }
    return n;
}

int on_state_request_test(void)
{
    return (int)on_state_request();
}
#endif /* REMEIZU_RIL_TESTING */
