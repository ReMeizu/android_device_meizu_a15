/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_at_engine.c - parser and command engine for MediaTek AT modems.
 *
 * See remeizu_at_engine.h for the contract. This file is deliberately free of
 * Android and of any global mutable state: one engine == one AT channel, so a
 * multi-slot build can run one engine per modem.
 *
 * Threading: an engine is not internally locked. The RIL serialises access
 * with its own mutex, exactly like the reference AT stack does (the vendor
 * stack calls it "pending too long, assert!!!" when a caller bypasses it).
 */

#include "remeizu_at_engine.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* Errors returned by the command-submission helpers. */
#define AT_ERR_NO_SLOT (-100)
#define AT_ERR_INVALID (-101)
#define AT_ERR_IO (-102)

/* ------------------------------------------------------------------------- */
/* small utilities                                                           */
/* ------------------------------------------------------------------------- */

/* Copy at most dst_size-1 bytes, always terminating. */
static void at_strcpy(char *dst, size_t dst_size, const char *src)
{
    if (dst == NULL || dst_size == 0) {
        return;
    }
    if (src == NULL) {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n > dst_size - 1) {
        n = dst_size - 1;
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static char at_toupper(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

/* Copy one response field: skip the tag separator, spaces, and surrounding
 * double quotes that some basebands add ("+CTZV: "+32""). */
static void at_copy_field(const char *src, char *dst, size_t dst_size)
{
    size_t n;

    if (dst == NULL || dst_size == 0) {
        return;
    }
    while (src != NULL && (*src == ':' || *src == ' ' || *src == '\t')) {
        src++;
    }
    while (src != NULL && *src == '"') {
        src++;
    }
    n = (src != NULL) ? strcspn(src, "\"\r\n") : 0;
    if (n >= dst_size) {
        n = dst_size - 1;
    }
    if (n > 0) {
        memcpy(dst, src, n);
    }
    dst[n] = '\0';
}

/* Skip a leading '+' so "+CPIN:"-style literals in parsers match whether the
 * caller passes the whole line or the text after the tag. */
static const char *at_skip_plus(const char *p)
{
    while (p != NULL && (*p == '+' || *p == ' ')) {
        p++;
    }
    return p;
}

/* Case-insensitive prefix test. An empty prefix never matches: callers use
 * the result to decide whether a line carries a given tag, and "" would make
 * every line look like every tag. */
static int at_starts_with(const char *s, const char *prefix)
{
    if (s == NULL || prefix == NULL || *prefix == '\0') {
        return 0;
    }
    while (*prefix) {
        if (at_toupper(*s) != at_toupper(*prefix)) {
            return 0;
        }
        s++;
        prefix++;
    }
    return 1;
}

static int at_is_crlf_only(const char *s)
{
    for (; *s; s++) {
        if (*s != '\r' && *s != '\n' && *s != ' ') {
            return 0;
        }
    }
    return 1;
}

/* Strip leading whitespace, a trailing CR/LF and surrounding double quotes. */
static const char *at_trim(const char *s)
{
    while (s && (*s == ' ' || *s == '\t' || *s == ':')) {
        if (*s == ':') {
            s++;
            break;
        }
        s++;
    }
    return s;
}

/* ------------------------------------------------------------------------- */
/* Quote-aware CSV scanner (TS 27.007 string arguments)                      */
/* ------------------------------------------------------------------------- */

struct at_csv {
    const char *p;
    int started;
    int ended;
};

static void at_csv_init(struct at_csv *csv, const char *line)
{
    csv->p = line;
    csv->started = 0;
    csv->ended = 0;
}

/* Extract the next element. Returns 1 if an element was produced, 0 if the
 * input is exhausted. Elements are unquoted; an empty element yields "". */
static int at_csv_next(struct at_csv *csv, char *out, size_t out_size)
{
    if (csv->p == NULL || out == NULL || out_size == 0 || csv->ended) {
        return 0;
    }
    size_t o = 0;
    int quoted = 0;

    if (!csv->started) {
        csv->started = 1;
        /*
         * 27.007 responses look like "+COPS: <a>,<b>". Strip a leading "+TAG:"
         * or ":" separator once, before reading field 0. Never strip '+' on
         * subsequent fields, or unquoted "+7916..." phone numbers get eaten.
         */
        if (*csv->p == '+') {
            const char *colon = strchr(csv->p, ':');
            if (colon != NULL) {
                csv->p = colon + 1;
            }
        } else if (*csv->p == ':') {
            csv->p++;
        }
        while (*csv->p == ' ' || *csv->p == '\t') {
            csv->p++;
        }
        if (*csv->p == '\0') {
            csv->ended = 1;
            out[0] = '\0';
            return 0;
        }
    } else {
        while (*csv->p == ' ' || *csv->p == '\t') {
            csv->p++;
        }
    }

    while (*csv->p) {
        char c = *csv->p;
        if (quoted) {
            if (c == '"') {
                quoted = 0;
                csv->p++;
                continue;
            }
            if (c == '\\' && csv->p[1]) {
                csv->p++;
                c = *csv->p;
            }
        } else if (c == '"') {
            quoted = 1;
            csv->p++;
            continue;
        } else if (c == ',') {
            break;
        }
        if (o + 1 < out_size) {
            out[o++] = c;
        }
        csv->p++;
    }
    out[o] = '\0';

    if (*csv->p == ',') {
        csv->p++;
    } else {
        csv->ended = 1;
    }
    return 1;
}

/* Read a comma-separated integer, leaving *out untouched on failure. */
static int at_csv_int(struct at_csv *csv, int *out)
{
    char tmp[32];
    char *end = NULL;
    if (!at_csv_next(csv, tmp, sizeof(tmp))) {
        return 0;
    }
    if (tmp[0] == '\0') {
        return 0;
    }
    long v = strtol(tmp, &end, 10);
    if (end == tmp) {
        return 0;
    }
    if (out) {
        *out = (int)v;
    }
    return 1;
}

static int at_hexval(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

/* ------------------------------------------------------------------------- */
/* UCS-2 <-> UTF-8 (AT+CSCS="UCS2" reports hex-encoded UCS-2 code units)     */
/* ------------------------------------------------------------------------- */

static size_t at_ucs2_hex_to_utf8(const char *hex, char *out, size_t out_size)
{
    size_t o = 0;
    if (out == NULL || out_size == 0) {
        return 0;
    }
    if (hex == NULL) {
        out[0] = '\0';
        return 0;
    }
    for (const char *p = hex; p[0] && p[1] && p[2] && p[3]; p += 4) {
        int hi = at_hexval(p[0]);
        int lo = at_hexval(p[1]);
        int hi2 = at_hexval(p[2]);
        int lo2 = at_hexval(p[3]);
        if (hi < 0 || lo < 0 || hi2 < 0 || lo2 < 0) {
            break;
        }
        uint32_t ch = (uint32_t)((hi << 12) | (lo << 8) | (hi2 << 4) | lo2);
        if (ch == 0) {
            break;
        }
        /* Surrogate pairs: combine into one code point; reject unpaired surrogates. */
        if (ch >= 0xD800 && ch <= 0xDBFF) {
            if (!(p[4] && p[5] && p[6] && p[7])) {
                break;
            }
            int a = at_hexval(p[4]), b = at_hexval(p[5]);
            int c = at_hexval(p[6]), d = at_hexval(p[7]);
            if (a < 0 || b < 0 || c < 0 || d < 0) {
                break;
            }
            uint32_t low = (uint32_t)((a << 12) | (b << 8) | (c << 4) | d);
            if (low < 0xDC00 || low > 0xDFFF) {
                break;
            }
            ch = 0x10000 + ((ch - 0xD800) << 10) + (low - 0xDC00);
            p += 4;
        } else if (ch >= 0xDC00 && ch <= 0xDFFF) {
            break;
        }
        if (ch < 0x80) {
            if (o + 1 >= out_size) {
                break;
            }
            out[o++] = (char)ch;
        } else if (ch < 0x800) {
            if (o + 2 >= out_size) {
                break;
            }
            out[o++] = (char)(0xC0 | (ch >> 6));
            out[o++] = (char)(0x80 | (ch & 0x3F));
        } else if (ch < 0x10000) {
            if (o + 3 >= out_size) {
                break;
            }
            out[o++] = (char)(0xE0 | (ch >> 12));
            out[o++] = (char)(0x80 | ((ch >> 6) & 0x3F));
            out[o++] = (char)(0x80 | (ch & 0x3F));
        } else {
            if (o + 4 >= out_size) {
                break;
            }
            out[o++] = (char)(0xF0 | (ch >> 18));
            out[o++] = (char)(0x80 | ((ch >> 12) & 0x3F));
            out[o++] = (char)(0x80 | ((ch >> 6) & 0x3F));
            out[o++] = (char)(0x80 | (ch & 0x3F));
        }
    }
    out[o] = '\0';
    out[out_size - 1] = (char)0;
    return o;
}

size_t remeizu_at_ucs2_to_utf8(const char *hex, char *out, size_t out_size)
{
    return at_ucs2_hex_to_utf8(hex, out, out_size);
}

/* ------------------------------------------------------------------------- */
/* Engine state                                                              */
/* ------------------------------------------------------------------------- */

struct at_slot {
    int active;
    void *params;
    uintptr_t tag;
    unsigned int seq;
    int sent_body;
};

struct at_engine {
    int wfd;
    struct at_callbacks cb;

    /* line assembly */
    char line[AT_MAX_LINE];
    size_t line_len;
    int discard_until_eol;      /* run of oversized input */
    int swallow_result;         /* seen '+'; hold back "OK" until next line */

    /* command slots */
    struct at_slot slots[AT_MAX_PENDING];
    char last_cmd[AT_MAX_LINE];
    unsigned int sequence;

    /* caches */
    struct at_reg_state creg;
    struct at_reg_state cgreg;
    struct at_reg_state cereg;
    struct at_signal signal;
    struct at_operator oper;
    struct at_time_report time_report;
    struct at_call calls[8];
    int call_count;
    struct at_pdp pdp[8];
    int pdp_count;
    int sim_status;
    int radio_tech;
    int muted;
    int cme_error;
    int cms_error;
    int sreg_valid;
    int sreg;
    int ciev_bars;   /* +CIEV <ind>,<val> for batc/signal */
    int sms_pending; /* saw "+CMT:", TPDU is the next line */
    unsigned char sms_concat_ref[8];
};

/* ------------------------------------------------------------------------- */
/* Slot helpers                                                              */
/* ------------------------------------------------------------------------- */

static int at_any_pending(const struct at_engine *e)
{
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        if (e->slots[i].active) {
            return 1;
        }
    }
    return 0;
}

static void at_discard_slot(struct at_engine *e, int idx)
{
    e->slots[idx].params = NULL;
    e->slots[idx].tag = 0;
}

/* ------------------------------------------------------------------------- */
/* URC handlers                                                              */
/* ------------------------------------------------------------------------- */

static int at_parse_reg_line(const char *line, const char *prefix, struct at_reg_state *out)
{
    struct at_csv csv;
    int stat = -1;
    char buf[32];

    if (!at_starts_with(line, prefix)) {
        return 0;
    }
    /*
     * Solicited response: "+CREG: <n>,<stat>[,"<lac>","<ci>"[,<AcT>]]"
     * Unsolicited URC:    "+CREG: <stat>[,"<lac>","<ci>"[,<AcT>]]"
     * Distinguish the two by checking whether the second token is quoted
     * (i.e. "<lac>") or an unquoted <stat> integer (0..5).
     */
    at_csv_init(&csv, line + strlen(prefix));
    {
        struct at_csv look = csv;
        int first = -1;
        int second = -1;
        int second_is_stat = 0;

        if (!at_csv_int(&look, &first)) {
            return 0;
        }
        const char *p2 = look.p;
        while (p2 && (*p2 == ' ' || *p2 == '\t')) {
            p2++;
        }
        if (!look.ended && p2 && *p2 != '"' && *p2 != '\0' && *p2 != ',') {
            struct at_csv look2 = look;
            if (at_csv_int(&look2, &second) && second >= 0 && second <= 5) {
                second_is_stat = 1;
            }
        }
        (void)at_csv_int(&csv, &first);
        if (second_is_stat) {
            (void)at_csv_int(&csv, &second);
            stat = second;
        } else {
            stat = first;
        }
    }
    if (stat < 0 || stat > 5) {
        return 0;
    }
    out->stat = stat;
    out->valid = 1;

    if (at_csv_next(&csv, buf, sizeof(buf)) && buf[0]) {
        char *end = NULL;
        unsigned long lac = strtoul(buf, &end, 16);
        if (end != buf) {
            out->lac = (int)(lac & 0xFFFF);
        }
    }
    if (at_csv_next(&csv, buf, sizeof(buf)) && buf[0]) {
        char *end = NULL;
        unsigned long cid = strtoul(buf, &end, 16);
        if (end != buf) {
            out->cid = (uint32_t)cid;
        }
    }
    int act = 0;
    if (at_csv_int(&csv, &act) && act >= 0) {
        out->act = act;
    }
    return 1;
}

static void at_map_act(struct at_engine *e, int act)
{
    switch (act) {
        case 0:
        case 1:
            e->radio_tech = 1; /* GPRS */
            break;
        case 2:
            e->radio_tech = 3; /* UMTS */
            break;
        case 3:
            e->radio_tech = 2; /* EDGE */
            break;
        case 4:
            e->radio_tech = 9; /* HSDPA */
            break;
        case 5:
            e->radio_tech = 10; /* HSUPA */
            break;
        case 6:
            e->radio_tech = 11; /* HSPA */
            break;
        case 7:
            e->radio_tech = 14; /* LTE */
            break;
        case 11:
            e->radio_tech = 19; /* LTE CA */
            break;
        case 13:
            e->radio_tech = 20; /* NR */
            break;
        default:
            break;
    }
}

/* Decode an operator name that may be UCS-2 hex (AT+CSCS="UCS2") or ASCII. */
static void at_decode_text(const char *in, char *out, size_t out_size)
{
    if (out_size == 0) {
        return;
    }
    if (in == NULL) {
        out[0] = '\0';
        return;
    }
    size_t len = strlen(in);
    int all_hex = (len >= 4 && (len % 4) == 0);
    for (size_t i = 0; all_hex && i < len; i++) {
        if (at_hexval(in[i]) < 0) {
            all_hex = 0;
        }
    }
    if (all_hex) {
        size_t decoded = at_ucs2_hex_to_utf8(in, out, out_size);
        if (decoded > 0) {
            return;
        }
    }
    at_strcpy(out, out_size, in);
}

/* +COPS: <stat>,<format>,[<oper>],[<act>] */
static void at_handle_cops(struct at_engine *e, const char *p)
{
    struct at_csv csv;
    char mode[8], format[8], name[128], act[8];

    while (*p == ' ' || *p == ':') {
        p++;
    }
    e->oper.valid = 1;
    at_csv_init(&csv, p);
    if (at_csv_int(&csv, &e->oper.mode)) {
        /* stored */
    }
    if (!at_csv_int(&csv, &e->oper.format)) {
        return;
    }
    name[0] = '\0';
    act[0] = '\0';
    if (!at_csv_next(&csv, name, sizeof(name))) {
        return;
    }
    if (e->oper.format == 0) {
        at_decode_text(name, e->oper.long_name, sizeof(e->oper.long_name));
        at_strcpy(e->oper.short_name, sizeof(e->oper.short_name), e->oper.long_name);
    } else if (e->oper.format == 2) {
        at_strcpy(e->oper.numeric, sizeof(e->oper.numeric), name);
    }
    (void)act;
    (void)mode;
    (void)format;
}

static void at_handle_csq(struct at_engine *e, const char *p)
{
    struct at_csv csv;
    int rssi = 99, ber = 99;
    at_csv_init(&csv, p);
    (void)at_csv_int(&csv, &rssi);
    (void)at_csv_int(&csv, &ber);
    e->signal.rssi = rssi;
    e->signal.ber = ber;
    e->signal.valid = 1;
}

/* +ECSQ: <rssi>,<ber>,<rsrp>,<rsrq>,<sinr> (MediaTek extension). */
static void at_handle_ecsq(struct at_engine *e, const char *p)
{
    struct at_csv csv;
    int rssi = 99, ber = 99, rsrp = 0, rsrq = 0, sinr = 0;

    at_csv_init(&csv, p);
    (void)at_csv_int(&csv, &rssi);
    (void)at_csv_int(&csv, &ber);
    (void)at_csv_int(&csv, &rsrp);
    (void)at_csv_int(&csv, &rsrq);
    (void)at_csv_int(&csv, &sinr);
    e->signal.rssi = rssi;
    e->signal.ber = ber;
    /* Negative RSRP is a real measurement; 0 means "not reported". */
    e->signal.rsrp_valid = (rsrp < 0);
    e->signal.rsrp = rsrp;
    e->signal.rsrq = rsrq;
    e->signal.sinr = sinr;
    e->signal.ecsq_valid = 1;
    e->signal.valid = 1;
}

/* +CUSD: <m>,<str>[,<dcs>] */
static void at_handle_ussd(struct at_engine *e, const char *p)
{
    struct at_ussd u;
    struct at_csv csv;
    char status[16], text[AT_MAX_USSD_LEN + 1], dcs[16];

    memset(&u, 0, sizeof(u));
    u.dcs = 15;
    at_csv_init(&csv, p);
    if (at_csv_next(&csv, status, sizeof(status))) {
        u.status = atoi(status);
    }
    if (!at_csv_next(&csv, text, sizeof(text))) {
        text[0] = '\0';
    }
    if (at_csv_next(&csv, dcs, sizeof(dcs))) {
        u.dcs = atoi(dcs);
        if (u.dcs <= 0) {
            u.dcs = 15;
        }
    }
    if (u.dcs == 72 || u.dcs == 68 || u.dcs == 8 || u.dcs == 4 ||
        (((u.dcs & 0xC0) == 0x00) && ((u.dcs & 0x0C) == 0x08))) {
        at_decode_text(text, u.text, sizeof(u.text));
    } else {
        at_strcpy(u.text, sizeof(u.text), text);
    }
    if (e->cb.on_ussd) {
        e->cb.on_ussd(e->cb.ctx, &u);
    }
}

/* +CTZE: <tz>,<dst>,"<time>" (TS 27.007 §8.41) or single "<yy/MM/dd,hh:mm:ss+zz>" */
static void at_handle_ctze(struct at_engine *e, const char *p)
{
    struct at_csv csv;
    char f0[40] = "", f1[16] = "", f2[40] = "";

    at_csv_init(&csv, p);
    if (!at_csv_next(&csv, f0, sizeof(f0)) || f0[0] == '\0') {
        return;
    }
    if (at_csv_next(&csv, f1, sizeof(f1)) && at_csv_next(&csv, f2, sizeof(f2)) && f2[0] != '\0') {
        at_strcpy(e->time_report.tz, sizeof(e->time_report.tz), f0);
        snprintf(e->time_report.timestamp, sizeof(e->time_report.timestamp),
                 "%.24s%.8s,%.4s", f2, f0, f1);
    } else {
        at_strcpy(e->time_report.timestamp, sizeof(e->time_report.timestamp), f0);
    }
    e->time_report.valid = 1;
}

/* +CMT: [,<alpha>,]<stat>,<length> ... TPDU arrives on the following line. */
static void at_handle_sms(struct at_engine *e, const char *p)
{
    struct at_sms sms;

    memset(&sms, 0, sizeof(sms));
    sms.storage_index = -1;
    at_strcpy(sms.pdu, sizeof(sms.pdu), p);
    if (e->cb.on_sms) {
        e->cb.on_sms(e->cb.ctx, &sms);
    }
}

/* ------------------------------------------------------------------------- */
/* Line dispatch                                                             */
/* ------------------------------------------------------------------------- */

/* Recognise a command final result. Returns 1 and fills the out-params. */
static int at_is_final(const char *line, enum at_result *res, int *err)
{
    if (strcmp(line, "OK") == 0) {
        *res = AT_RESULT_OK;
        return 1;
    }
    if (strcmp(line, "ERROR") == 0) {
        *res = AT_RESULT_ERROR;
        return 1;
    }
    if (at_starts_with(line, "+CME ERROR")) {
        *res = AT_RESULT_CME_ERROR;
        *err = atoi(at_trim(line + strlen("+CME ERROR")));
        return 1;
    }
    if (at_starts_with(line, "+CMS ERROR")) {
        *res = AT_RESULT_CMS_ERROR;
        *err = atoi(at_trim(line + strlen("+CMS ERROR")));
        return 1;
    }
    if (strcmp(line, "NO CARRIER") == 0) {
        *res = AT_RESULT_NO_CARRIER;
        return 1;
    }
    if (strcmp(line, "BUSY") == 0) {
        *res = AT_RESULT_BUSY;
        return 1;
    }
    if (strcmp(line, "NO ANSWER") == 0) {
        *res = AT_RESULT_NO_ANSWER;
        return 1;
    }
    if (strcmp(line, "NO DIALTONE") == 0) {
        *res = AT_RESULT_NO_DIALTONE;
        return 1;
    }
    return 0;
}

/* Unsolicited-notification handler. Returns 1 when the line was consumed. */
static int at_dispatch_urc(struct at_engine *e, const char *line)
{
    if (strcmp(line, "RING") == 0 || at_starts_with(line, "+CRING")) {
        if (e->cb.on_call_state) {
            e->cb.on_call_state(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+CLIP")) {
        /* Incoming call with a presented number: always refresh call state. */
        if (e->cb.on_call_state) {
            e->cb.on_call_state(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+CREG")) {
        if (at_parse_reg_line(line, "+CREG", &e->creg)) {
            at_map_act(e, e->creg.act);
            if (e->cb.on_network_state) {
                e->cb.on_network_state(e->cb.ctx);
            }
        }
        return 1;
    }
    if (at_starts_with(line, "+CGREG")) {
        if (at_parse_reg_line(line, "+CGREG", &e->cgreg)) {
            at_map_act(e, e->cgreg.act);
            if (e->cb.on_network_state) {
                e->cb.on_network_state(e->cb.ctx);
            }
        }
        return 1;
    }
    if (at_starts_with(line, "+CEREG")) {
        if (at_parse_reg_line(line, "+CEREG", &e->cereg)) {
            at_map_act(e, e->cereg.act);
            if (e->cb.on_network_state) {
                e->cb.on_network_state(e->cb.ctx);
            }
        }
        return 1;
    }
    if (at_starts_with(line, "+COPS")) {
        at_handle_cops(e, line + strlen("+COPS"));
        if (e->cb.on_network_state) {
            e->cb.on_network_state(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+CSQ")) {
        at_handle_csq(e, line + strlen("+CSQ"));
        if (e->cb.on_signal) {
            e->cb.on_signal(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+ECSQ")) {
        at_handle_ecsq(e, line + strlen("+ECSQ"));
        if (e->cb.on_signal) {
            e->cb.on_signal(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+CUSD") || at_starts_with(line, "+ECUSD") ||
        at_starts_with(line, "+EIUSD")) {
        const char *p = strchr(line, ':');
        at_handle_ussd(e, p ? p + 1 : "");
        return 1;
    }
    if (at_starts_with(line, "+CMT") || at_starts_with(line, "+CBM") ||
        at_starts_with(line, "+CDS")) {
        /* The TPDU arrives on the following line; remember that. */
        e->sms_pending = 1;
        return 1;
    }
    if (at_starts_with(line, "+CTZV")) {
        at_copy_field(line + strlen("+CTZV"), e->time_report.tz,
                      sizeof(e->time_report.tz));
        e->time_report.valid = 1;
        if (e->cb.on_time) {
            e->cb.on_time(e->cb.ctx, &e->time_report);
        }
        return 1;
    }
    if (at_starts_with(line, "+CTZE")) {
        at_handle_ctze(e, line + strlen("+CTZE"));
        if (e->cb.on_time && e->time_report.valid) {
            e->cb.on_time(e->cb.ctx, &e->time_report);
        }
        return 1;
    }
    if (at_starts_with(line, "+CIEV")) {
        struct at_csv csv;
        int ind = -1, val = 0;
        at_csv_init(&csv, line + strlen("+CIEV"));
        if (at_csv_int(&csv, &ind) && at_csv_int(&csv, &val)) {
            if (ind == 1) {
                e->ciev_bars = val;
            } else if (ind == 2) {
                e->sreg_valid = 1;
                e->sreg = val;
            }
        }
        if (e->cb.on_signal) {
            e->cb.on_signal(e->cb.ctx);
        }
        return 1;
    }
    if (at_starts_with(line, "+EIND") || at_starts_with(line, "+EMDSTATUS")) {
        if (e->cb.on_network_state) {
            e->cb.on_network_state(e->cb.ctx);
        }
        return 1;
    }
    return 0;
}

static struct at_pdp *at_upsert_pdp(struct at_engine *e, int cid)
{
    for (int i = 0; i < e->pdp_count; i++) {
        if (e->pdp[i].cid == cid) {
            return &e->pdp[i];
        }
    }
    if (e->pdp_count >= (int)(sizeof(e->pdp) / sizeof(e->pdp[0]))) {
        return NULL;
    }
    struct at_pdp *p = &e->pdp[e->pdp_count++];
    memset(p, 0, sizeof(*p));
    p->cid = cid;
    return p;
}

/* An informational line that updates a cached value even when it belongs to
 * a command that is still in flight (e.g. the reply to AT+CREG?). */
static void at_cache_informational(struct at_engine *e, const char *line)
{
    if (at_starts_with(line, "RING") || at_starts_with(line, "+CRING") ||
        at_starts_with(line, "+CLIP")) {
        if (e->cb.on_call_state) {
            e->cb.on_call_state(e->cb.ctx);
        }
        return;
    }
    if (at_starts_with(line, "+CUSD") || at_starts_with(line, "+ECUSD") ||
        at_starts_with(line, "+EIUSD")) {
        const char *p = strchr(line, ':');
        at_handle_ussd(e, p ? p + 1 : line);
        return;
    }
    if (at_starts_with(line, "+CMT") || at_starts_with(line, "+CBM") ||
        at_starts_with(line, "+CDS")) {
        /* The PDU that follows is handled as an unsolicited SMS delivery. */
        e->sms_pending = 1;
        return;
    }
    if (at_starts_with(line, "+CREG")) {
        if (at_parse_reg_line(line, "+CREG", &e->creg)) {
            at_map_act(e, e->creg.act);
        }
    } else if (at_starts_with(line, "+CGREG")) {
        if (at_parse_reg_line(line, "+CGREG", &e->cgreg)) {
            at_map_act(e, e->cgreg.act);
        }
    } else if (at_starts_with(line, "+CEREG")) {
        if (at_parse_reg_line(line, "+CEREG", &e->cereg)) {
            at_map_act(e, e->cereg.act);
        }
    } else if (at_starts_with(line, "+COPS")) {
        at_handle_cops(e, line + strlen("+COPS"));
    } else if (at_starts_with(line, "+CSQ")) {
        at_handle_csq(e, line + strlen("+CSQ"));
    } else if (at_starts_with(line, "+ECSQ")) {
        at_handle_ecsq(e, line + strlen("+ECSQ"));
    } else if (at_starts_with(line, "+CPIN")) {
        int st = remeizu_at_parse_cpin(line);
        e->sim_status = st;
    } else if (at_starts_with(line, "+CGCONTRDP")) {
        struct at_pdp tmp;
        if (remeizu_at_parse_pdp_line(line, &tmp) == 0 && tmp.cid > 0) {
            struct at_pdp *slot = at_upsert_pdp(e, tmp.cid);
            if (slot != NULL) {
                if (tmp.local_v4[0] == '\0' && slot->local_v4[0] != '\0') {
                    at_strcpy(tmp.local_v4, sizeof(tmp.local_v4), slot->local_v4);
                }
                if (tmp.local_v6[0] == '\0' && slot->local_v6[0] != '\0') {
                    at_strcpy(tmp.local_v6, sizeof(tmp.local_v6), slot->local_v6);
                }
                *slot = tmp;
            }
        }
    } else if (at_starts_with(line, "+CGPADDR")) {
        int cid = -1;
        char ip[64];
        if (remeizu_at_parse_cgpaddr_line(line, &cid, ip, sizeof(ip)) == 0 && cid > 0 &&
            ip[0] != '\0') {
            struct at_pdp *slot = at_upsert_pdp(e, cid);
            if (slot != NULL) {
                if (strchr(ip, ':') != NULL) {
                    at_strcpy(slot->local_v6, sizeof(slot->local_v6), ip);
                } else {
                    at_strcpy(slot->local_v4, sizeof(slot->local_v4), ip);
                }
                slot->valid = 1;
            }
        }
    } else if (at_starts_with(line, "+CTZV")) {
        at_copy_field(line + strlen("+CTZV"), e->time_report.tz,
                      sizeof(e->time_report.tz));
        e->time_report.valid = 1;
    } else if (at_starts_with(line, "+CTZE")) {
        at_handle_ctze(e, line + strlen("+CTZE"));
    }
}

/* Oldest active command slot (the one the next final result completes). */
static int at_oldest_slot(const struct at_engine *e)
{
    int slot = -1;
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        if (e->slots[i].active && (slot < 0 || e->slots[i].seq < e->slots[slot].seq)) {
            slot = i;
        }
    }
    return slot;
}

/* Slot an intermediate response line belongs to. Multiplexed commands
 * ("AT+CREG?;+CGREG?") share one slot, and the modem answers them in order, so
 * a plain "+XXX:" response belongs to the oldest outstanding command. Nothing
 * is ever attributed to a free slot. */
static int at_slot_for_line(struct at_engine *e)
{
    return at_oldest_slot(e);
}

static int at_is_hex_line(const char *line)
{
    size_t n = strlen(line);
    if (n == 0 || (n % 2) != 0 || n > AT_MAX_PDU_HEX) {
        return 0;
    }
    for (size_t i = 0; i < n; i++) {
        char c = line[i];
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) {
            return 0;
        }
    }
    return 1;
}

static void at_emit_final(struct at_engine *e, int slot, enum at_result res, int err)
{
    if (slot >= 0 && slot < AT_MAX_PENDING) {
        e->slots[slot].active = 0;
        e->slots[slot].seq = 0;
        e->slots[slot].sent_body = 0;
        /* params/tag stay until the slot is reused, so callbacks can read
         * them without racing another allocation. */
    }
    if (e->cb.on_final) {
        e->cb.on_final(e->cb.ctx, slot, res, err);
    }
}

static void at_process_line(struct at_engine *e, const char *line_in)
{
    char line[AT_MAX_LINE];
    enum at_result res = AT_RESULT_NONE;
    int err = 0;
    size_t len;

    at_strcpy(line, sizeof(line), line_in);
    len = strlen(line);
    while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }
    if (at_is_crlf_only(line)) {
        return;
    }

    if (at_is_final(line, &res, &err)) {
        if (res == AT_RESULT_CME_ERROR) {
            e->cme_error = err;
        } else if (res == AT_RESULT_CMS_ERROR) {
            e->cms_error = err;
        }
        if (at_any_pending(e)) {
            int slot = -1;
            for (int i = 0; i < AT_MAX_PENDING; i++) {
                if (e->slots[i].active &&
                    (slot < 0 || e->slots[i].seq < e->slots[slot].seq)) {
                    slot = i;
                }
            }
            at_emit_final(e, slot, res, err);
            return;
        }
        /* No command waiting: an unsolicited NO CARRIER ends a call. */
        if (res == AT_RESULT_NO_CARRIER || res == AT_RESULT_BUSY ||
            res == AT_RESULT_NO_ANSWER) {
            if (e->cb.on_call_state) {
                e->cb.on_call_state(e->cb.ctx);
            }
        }
        return;
    }

    /* The TPDU following a +CMT/+CBM/+CDS header is never a command response,
     * even when a command happens to be in flight (which is the normal case:
     * the RIL keeps the AT channel busy). Check it before anything else. */
    if (e->sms_pending) {
        e->sms_pending = 0;
        /*
         * The line after a +CMT/+CBM/+CDS header is the TPDU. Anything that is
         * not plausible hex is a desynchronised modem; drop it rather than pass
         * a corrupt PDU to the framework (which trusts its length field).
         * Never forward unsolicited SMS PDUs into an unrelated in-flight
         * command's on_response callback.
         */
        if (at_is_hex_line(line)) {
            at_handle_sms(e, line);
            return;
        }
        if (e->cb.on_unknown_urc) {
            e->cb.on_unknown_urc(e->cb.ctx, line);
        }
    }

    /*
     * A +CMT/+CBM/+CDS header is followed by a TPDU that belongs to the
     * notification, never to the command in flight. Record that before the
     * "is a command waiting?" branch below, or a busy AT channel loses incoming SMS.
     */
    if (at_starts_with(line, "+CMT") || at_starts_with(line, "+CBM") ||
        at_starts_with(line, "+CDS")) {
        e->sms_pending = 1;
        return;
    }

    if (at_any_pending(e)) {
        int slot = at_slot_for_line(e);
        /*
         * Caches are keyed by response tag, not by slot: a multiplexed command
         * ("AT+CEREG?;+CGREG?") produces several different tags from one slot,
         * and a tag also has to be recognised when it arrives completely
         * unsolicited while some other command waits. Always refresh the
         * cache, then hand the line to the command owner.
         */
        at_cache_informational(e, line);
        if (e->cb.on_response) {
            e->cb.on_response(e->cb.ctx, slot, line);
        }
        return;
    }

    /* Nothing in flight: parse as a URC, including bare-text ones. */
    if (at_dispatch_urc(e, line)) {
        return;
    }
    if (line[0] != '+' && e->cb.on_unknown_urc) {
        e->cb.on_unknown_urc(e->cb.ctx, line);
        return;
    }
    if (line[0] == '+' && e->cb.on_unknown_urc) {
        e->cb.on_unknown_urc(e->cb.ctx, line);
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                               */
/* ------------------------------------------------------------------------- */

struct at_engine *remeizu_at_engine_create(int wfd, const struct at_callbacks *cb)
{
    struct at_engine *e = calloc(1, sizeof(*e));
    if (e == NULL) {
        return NULL;
    }
    e->wfd = wfd;
    if (cb != NULL) {
        e->cb = *cb;
    }
    e->sim_status = -1;
    e->radio_tech = 0;
    e->cme_error = 0;
    e->cms_error = 0;
    e->oper.mode = -1;
    e->oper.format = -1;
    return e;
}

void remeizu_at_engine_destroy(struct at_engine *e)
{
    free(e);
}

void remeizu_at_engine_set_callbacks(struct at_engine *e, const struct at_callbacks *cb)
{
    if (e == NULL) {
        return;
    }
    memset(&e->cb, 0, sizeof(e->cb));
    if (cb != NULL) {
        e->cb = *cb;
    }
}

void remeizu_at_engine_set_fd(struct at_engine *e, int wfd)
{
    if (e) {
        e->wfd = wfd;
    }
}

int remeizu_at_engine_get_fd(const struct at_engine *e)
{
    return e ? e->wfd : -1;
}

static int at_write_all(int fd, const char *data, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = write(fd, data + sent, len - sent);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        sent += (size_t)n;
    }
    return 0;
}

static int at_alloc_slot(struct at_engine *e, const void *params)
{
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        if (!e->slots[i].active) {
            e->slots[i].active = 1;
            e->slots[i].params = (void *)params;
            e->slots[i].tag = 0;
            e->slots[i].sent_body = 0;
            e->slots[i].seq = ++e->sequence;
            if (e->slots[i].seq == 0) {
                e->slots[i].seq = ++e->sequence;
            }
            return i;
        }
    }
    return AT_ERR_NO_SLOT;
}

int remeizu_at_send_body(struct at_engine *e, const char *cmd, const char *body,
                         size_t body_len, const void *params)
{
    char prefix[AT_MAX_LINE + 2];
    int slot;
    size_t n;

    if (e == NULL || cmd == NULL || e->wfd < 0) {
        return AT_ERR_INVALID;
    }
    n = strlen(cmd);
    if (n + 2 > sizeof(prefix)) {
        return AT_ERR_INVALID;
    }
    memcpy(prefix, cmd, n);
    prefix[n++] = '\r';

    slot = at_alloc_slot(e, params);
    if (slot < 0) {
        return slot;
    }
    at_strcpy(e->last_cmd, sizeof(e->last_cmd), cmd);
    if (at_write_all(e->wfd, prefix, n) != 0) {
        at_discard_slot(e, slot);
        e->slots[slot].active = 0;
        return AT_ERR_IO;
    }
    if (body != NULL) {
        const char ctrlz = (char)0x1A;
        if (at_write_all(e->wfd, body, body_len) != 0 ||
            at_write_all(e->wfd, &ctrlz, 1) != 0) {
            at_discard_slot(e, slot);
            e->slots[slot].active = 0;
            return AT_ERR_IO;
        }
        e->slots[slot].sent_body = 1;
    }
    return slot;
}

int remeizu_at_last_command(const struct at_engine *e, char *out, size_t out_size)
{
    if (e == NULL || out == NULL || out_size == 0) {
        return -1;
    }
    if (e->last_cmd[0] == '\0') {
        out[0] = '\0';
        return -1;
    }
    at_strcpy(out, out_size, e->last_cmd);
    return 0;
}

int remeizu_at_send(struct at_engine *e, const char *cmd, const void *params)
{
    return remeizu_at_send_body(e, cmd, NULL, 0, params);
}

int remeizu_at_pending_count(const struct at_engine *e)
{
    int c = 0;
    if (!e) {
        return 0;
    }
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        c += e->slots[i].active ? 1 : 0;
    }
    return c;
}

int remeizu_at_slot_active(const struct at_engine *e, int slot)
{
    if (!e || slot < 0 || slot >= AT_MAX_PENDING) {
        return 0;
    }
    return e->slots[slot].active;
}

const void *remeizu_at_slot_params(const struct at_engine *e, int slot)
{
    if (!e || slot < 0 || slot >= AT_MAX_PENDING) {
        return NULL;
    }
    return e->slots[slot].params;
}

void remeizu_at_cancel(struct at_engine *e, int slot)
{
    if (!e || slot < 0 || slot >= AT_MAX_PENDING || !e->slots[slot].active) {
        return;
    }
    e->slots[slot].active = 0;
    e->slots[slot].seq = 0;
    if (e->cb.on_final) {
        e->cb.on_final(e->cb.ctx, slot, AT_RESULT_CANCELLED, 0);
    }
}

void remeizu_at_cancel_all(struct at_engine *e)
{
    if (!e) {
        return;
    }
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        remeizu_at_cancel(e, i);
    }
}

int remeizu_at_find_slot(const struct at_engine *e, const void *params)
{
    if (!e || params == NULL) {
        return -1;
    }
    for (int i = 0; i < AT_MAX_PENDING; i++) {
        if (e->slots[i].active &&
            (e->slots[i].params == params || e->slots[i].tag == (uintptr_t)params)) {
            return i;
        }
    }
    return -1;
}

int remeizu_at_slot_mark(struct at_engine *e, int slot, uintptr_t tag)
{
    if (!e || slot < 0 || slot >= AT_MAX_PENDING) {
        return -1;
    }
    e->slots[slot].tag = tag;
    return 0;
}

uintptr_t remeizu_at_slot_tag(const struct at_engine *e, int slot)
{
    if (!e || slot < 0 || slot >= AT_MAX_PENDING) {
        return 0;
    }
    return e->slots[slot].tag;
}

int remeizu_at_feed(struct at_engine *e, const uint8_t *data, size_t len)
{
    if (e == NULL) {
        return -1;
    }
    if (data == NULL) {
        return 0;
    }
    for (size_t i = 0; i < len; i++) {
        char c = (char)data[i];

        if (c == '\r' || c == '\n') {
            if (e->line_len > 0) {
                e->line[e->line_len] = '\0';
                at_process_line(e, e->line);
                e->line_len = 0;
            }
            if (e->discard_until_eol) {
                e->discard_until_eol = 0;
            }
            continue;
        }
        if (e->discard_until_eol) {
            continue;
        }
        if (e->line_len + 1 >= sizeof(e->line)) {
            /* Oversized line: drop it whole rather than truncating into a
             * half-parsed response that might look valid. */
            e->line_len = 0;
            e->discard_until_eol = 1;
            continue;
        }
        /* Modems emit NUL padding after a reset; ignore it. */
        if (c == '\0') {
            continue;
        }
        e->line[e->line_len++] = c;
    }
    return 0;
}

int remeizu_at_feed_str(struct at_engine *e, const char *text)
{
    if (text == NULL) {
        return 0;
    }
    return remeizu_at_feed(e, (const uint8_t *)text, strlen(text));
}

const struct at_reg_state *remeizu_at_voice_reg(const struct at_engine *e)
{
    return e ? &e->creg : NULL;
}

const struct at_reg_state *remeizu_at_data_reg(const struct at_engine *e)
{
    return e ? &e->cgreg : NULL;
}

const struct at_reg_state *remeizu_at_lte_reg(const struct at_engine *e)
{
    return e ? &e->cereg : NULL;
}

const struct at_signal *remeizu_at_signal_state(const struct at_engine *e)
{
    return e ? &e->signal : NULL;
}

const struct at_operator *remeizu_at_operator_state(const struct at_engine *e)
{
    return e ? &e->oper : NULL;
}

const struct at_time_report *remeizu_at_time_report(const struct at_engine *e)
{
    return e ? &e->time_report : NULL;
}

int remeizu_at_sim_status(const struct at_engine *e)
{
    return e ? e->sim_status : -1;
}

int remeizu_at_sim_ready(const struct at_engine *e)
{
    return e && e->sim_status == 1;
}

void remeizu_at_set_sim_status(struct at_engine *e, int status)
{
    if (e) {
        e->sim_status = status;
    }
}

int remeizu_at_call_count(const struct at_engine *e)
{
    return e ? e->call_count : 0;
}

const struct at_call *remeizu_at_call(const struct at_engine *e, int index)
{
    if (!e || index < 0 || index >= e->call_count) {
        return NULL;
    }
    return &e->calls[index];
}

int remeizu_at_pdp_count(const struct at_engine *e)
{
    return e ? e->pdp_count : 0;
}

const struct at_pdp *remeizu_at_pdp(const struct at_engine *e, int index)
{
    if (!e || index < 0 || index >= e->pdp_count) {
        return NULL;
    }
    return &e->pdp[index];
}

const struct at_pdp *remeizu_at_find_pdp(const struct at_engine *e, int cid)
{
    if (!e) {
        return NULL;
    }
    for (int i = 0; i < e->pdp_count; i++) {
        if (e->pdp[i].cid == cid) {
            return &e->pdp[i];
        }
    }
    return NULL;
}

int remeizu_at_last_cme_error(const struct at_engine *e)
{
    return e ? e->cme_error : 0;
}

int remeizu_at_last_cms_error(const struct at_engine *e)
{
    return e ? e->cms_error : 0;
}

int remeizu_at_radio_tech(const struct at_engine *e)
{
    return e ? e->radio_tech : 0;
}

void remeizu_at_set_radio_tech(struct at_engine *e, int tech)
{
    if (e) {
        e->radio_tech = tech;
    }
}

int remeizu_at_muted(const struct at_engine *e)
{
    return e ? e->muted : 0;
}

void remeizu_at_set_muted(struct at_engine *e, int muted)
{
    if (e) {
        e->muted = muted;
    }
}

int remeizu_at_operator_selection(const struct at_engine *e)
{
    return e ? e->oper.mode : -1;
}

void remeizu_at_reset_state(struct at_engine *e)
{
    if (!e) {
        return;
    }
    memset(&e->creg, 0, sizeof(e->creg));
    memset(&e->cgreg, 0, sizeof(e->cgreg));
    memset(&e->cereg, 0, sizeof(e->cereg));
    memset(&e->signal, 0, sizeof(e->signal));
    memset(&e->time_report, 0, sizeof(e->time_report));
    memset(e->calls, 0, sizeof(e->calls));
    memset(e->pdp, 0, sizeof(e->pdp));
    e->call_count = 0;
    e->pdp_count = 0;
    e->sim_status = -1;
    e->radio_tech = 0;
    e->muted = 0;
    e->sreg_valid = 0;
    e->sreg = 0;
    e->ciev_bars = 0;
    e->oper.valid = 0;
    e->oper.long_name[0] = '\0';
    e->oper.short_name[0] = '\0';
    e->oper.numeric[0] = '\0';
    e->line_len = 0;
    e->discard_until_eol = 0;
    e->sms_pending = 0;
}

/* ------------------------------------------------------------------------- */
/* Response parsers used by the RIL and tests                                */
/* ------------------------------------------------------------------------- */

int remeizu_at_parse_cpin(const char *line)
{
    /* 0 absent, 1 ready, 2 PIN, 3 PUK, 5 PIN2, 6 PUK2, 4/-1 other */
    if (line == NULL) {
        return -1;
    }
    const char *p = at_skip_plus(line);
    if (at_starts_with(p, "CPIN:")) {
        p += strlen("CPIN");
    }
    while (*p == ' ' || *p == ':') {
        p++;
    }
    if (at_starts_with(p, "READY")) {
        return 1;
    }
    /* Longest first: "SIM PIN" is a prefix of "SIM PIN2". */
    if (at_starts_with(p, "SIM PIN2")) {
        return 5;
    }
    if (at_starts_with(p, "SIM PUK2")) {
        return 6;
    }
    if (at_starts_with(p, "SIM PIN")) {
        return 2;
    }
    if (at_starts_with(p, "SIM PUK")) {
        return 3;
    }
    if (at_starts_with(p, "PH-SIM PIN") || at_starts_with(p, "PH-NET PIN") ||
        at_starts_with(p, "PH-NETSUB PIN") || at_starts_with(p, "PH-SP PIN") ||
        at_starts_with(p, "PH-CORP PIN")) {
        return 4;
    }
    if (at_starts_with(p, "NOT INSERTED") || at_starts_with(p, "SIM NOT INSERTED") ||
        at_starts_with(p, "SIM REMOVED") || at_starts_with(p, "ABSENT") ||
        at_starts_with(p, "NO SIM")) {
        return 0;
    }
    if (at_starts_with(p, "CME ERROR")) {
        /* 27.007: CME 10 = SIM not inserted. */
        int code = atoi(at_trim(p + strlen("CME ERROR")));
        return (code == 10) ? 0 : -1;
    }
    return -1;
}

int remeizu_at_parse_csq(const char *line, int *rssi_dbm, int *ber)
{
    struct at_csv csv;
    int rssi = 99, ber_val = 99;

    if (line == NULL) {
        return -1;
    }
    line = at_skip_plus(line);
    if (at_starts_with(line, "CSQ")) {
        line += strlen("CSQ");
    }
    at_csv_init(&csv, line);
    if (!at_csv_int(&csv, &rssi)) {
        return -1;
    }
    (void)at_csv_int(&csv, &ber_val);
    if (rssi_dbm) {
        /* 27.007: rssi 0..31 == -113..-51 dBm, 2 dBm per step, 99/out-of-range == unknown. */
        *rssi_dbm = (rssi >= 0 && rssi <= 31) ? (-113 + 2 * rssi) : 0x7FFFFFFF;
    }
    if (ber) {
        *ber = (ber_val >= 0 && ber_val <= 7) ? ber_val : 99;
    }
    return 0;
}

/* Parse one AT+CLCC entry. Returns 0 on success. */
int remeizu_at_parse_clcc_line(const char *line, struct at_call *out)
{
    struct at_csv csv;
    char f[64];
    int idx = 0;
    int v = 0;

    if (line == NULL || out == NULL) {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    line = at_skip_plus(line);
    if (at_starts_with(line, "CLCC")) {
        line += strlen("CLCC");
    }
    at_csv_init(&csv, line);
    /* <idx>,<dir>,<stat>,<mode>,<mpty>,[<number>],[<type>],[<alpha>] */
    if (!at_csv_int(&csv, &idx)) {
        return -1;
    }
    out->id = idx;
    if (!at_csv_int(&csv, &v)) {
        return -1;
    }
    out->dir = v;
    if (!at_csv_int(&csv, &v)) {
        return -1;
    }
    out->stat = v;
    if (!at_csv_int(&csv, &v)) {
        return -1;
    }
    out->mode = v;
    if (!at_csv_int(&csv, &v)) {
        return -1;
    }
    out->mpty = v;
    if (at_csv_next(&csv, f, sizeof(f))) {
        at_strcpy(out->number, sizeof(out->number), f);
    }
    if (at_csv_int(&csv, &v)) {
        out->type = v;
    }
    if (at_csv_next(&csv, f, sizeof(f))) {
        char utf[64];
        if (at_ucs2_hex_to_utf8(f, utf, sizeof(utf)) == 0) {
            at_strcpy(utf, sizeof(utf), f);
        }
        at_strcpy(out->alpha, sizeof(out->alpha), utf);
    }
    return 0;
}

/* Parse +CGCONTRDP / +CGPADDR style "<cid>,<bearer>,<apn>,..." line. */
/*
 * Split a +CGCONTRDP address field into IPv4 address and mask. Accepts
 *   "10.1.2.3/24"          (27.007 /slash form)
 *   "10.1.2.3"             (no mask)
 *   "10.1.2.3.255.255.255.0" (MTK dotted-mask form)
 * Returns 0 when the field is IPv4 and fills @p addr; -1 otherwise.
 */
static int at_split_v4_and_mask(const char *in, char *addr, size_t addr_size,
                                char *mask, size_t mask_size)
{
    unsigned int a, b, c, d;
    char tail[64];

    if (addr == NULL || addr_size == 0 || in == NULL) {
        return -1;
    }
    if (sscanf(in, "%u.%u.%u.%u.%63s", &a, &b, &c, &d, tail) == 5) {
        /* Dotted mask: the remainder must itself be "x.x.x.x". */
        unsigned int m1, m2, m3, m4;
        char extra[16];
        if (sscanf(tail, "%u.%u.%u.%u%15s", &m1, &m2, &m3, &m4, extra) == 4 &&
            a < 256 && b < 256 && c < 256 && d < 256 &&
            m1 < 256 && m2 < 256 && m3 < 256 && m4 < 256) {
            snprintf(addr, addr_size, "%u.%u.%u.%u", a, b, c, d);
            if (mask != NULL && mask_size > 0) {
                snprintf(mask, mask_size, "%u.%u.%u.%u", m1, m2, m3, m4);
            }
            return 0;
        }
    }
    if (sscanf(in, "%u.%u.%u.%u", &a, &b, &c, &d) == 4 &&
        a < 256 && b < 256 && c < 256 && d < 256) {
        snprintf(addr, addr_size, "%u.%u.%u.%u", a, b, c, d);
        if (mask != NULL && mask_size > 0) {
            mask[0] = '\0';
        }
        return 0;
    }
    return -1;
}

int remeizu_at_parse_pdp_line(const char *line, struct at_pdp *out)
{
    struct at_csv csv;
    char buf[128];
    int v = 0;

    if (line == NULL || out == NULL) {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    /* Accept the line with or without the "+CGCONTRDP:" tag. */
    line = at_skip_plus(line);
    if (at_starts_with(line, "CGCONTRDP")) {
        line += strlen("CGCONTRDP");
    }
    while (*line == ':' || *line == ' ') {
        line++;
    }

    /*
     * TS 27.007 +CGCONTRDP:
     *   <cid>,<bearer_id>,<apn>[,<local_addr and subnet_mask>[,<gw_addr>
     *   [,<DNS_prim_addr>[,<DNS_sec_addr>...]]]]
     *
     * The address fields are not plain addresses: <local_addr and
     * subnet_mask> is "10.0.0.5/24" for v4 or "1::2/64" for v6, and the DNS
     * list may carry up to four entries. The scanner has already stripped the
     * "+CGCONTRDP:" tag, so start at <cid>.
     */
    at_csv_init(&csv, line);
    if (!at_csv_int(&csv, &out->cid)) {
        return -1;
    }
    (void)at_csv_int(&csv, &out->bearer_id);
    if (at_csv_next(&csv, buf, sizeof(buf))) {
        at_strcpy(out->apn, sizeof(out->apn), buf);
    }
    if (at_csv_next(&csv, buf, sizeof(buf)) && buf[0]) {
        /* "<addr>[/<prefix>]" for v6 and most firmwares, but some MTK builds
         * emit the whole 4-part dotted mask ("10.1.2.3.255.255.255.0"); keep
         * only the 3-part address prefix in that case. */
        char v4[64];
        if (at_split_v4_and_mask(buf, v4, sizeof(v4), NULL, 0) == 0) {
            at_strcpy(out->local_v4, sizeof(out->local_v4), v4);
        } else {
            char *slash = strchr(buf, '/');
            if (slash != NULL) {
                *slash = '\0';
            }
            if (strchr(buf, ':') != NULL) {
                at_strcpy(out->local_v6, sizeof(out->local_v6), buf);
            } else {
                at_strcpy(out->local_v4, sizeof(out->local_v4), buf);
            }
        }
    }
    if (at_csv_next(&csv, buf, sizeof(buf)) && buf[0]) {
        char *slash = strchr(buf, '/');
        if (slash != NULL) {
            *slash = '\0';
        }
        if (strchr(buf, ':') != NULL) {
            if (out->local_v6[0] == '\0') {
                at_strcpy(out->local_v6, sizeof(out->local_v6), buf);
            }
        } else {
            at_strcpy(out->gw_v4, sizeof(out->gw_v4), buf);
        }
    }
    char *dns[4] = { out->dns1, out->dns2, out->dns3, out->dns4 };
    size_t dns_size[4] = { sizeof(out->dns1), sizeof(out->dns2), sizeof(out->dns3),
                           sizeof(out->dns4) };
    for (int i = 0; i < 4; i++) {
        if (!at_csv_next(&csv, buf, sizeof(buf)) || buf[0] == '\0') {
            break;
        }
        at_strcpy(dns[i], dns_size[i], buf);
    }
    out->valid = 1;
    (void)v;
    return 0;
}

int remeizu_at_parse_cgpaddr_line(const char *line, int *cid, char *ip, size_t ip_size)
{
    struct at_csv csv;
    int c = -1;
    char buf[128];

    if (line == NULL) {
        return -1;
    }
    line = at_skip_plus(line);
    if (at_starts_with(line, "CGPADDR")) {
        line += strlen("CGPADDR");
    }
    at_csv_init(&csv, line);
    if (!at_csv_int(&csv, &c)) {
        return -1;
    }
    buf[0] = '\0';
    (void)at_csv_next(&csv, buf, sizeof(buf));
    if (cid) {
        *cid = c;
    }
    if (ip && ip_size) {
        at_strcpy(ip, ip_size, buf);
    }
    return 0;
}

size_t remeizu_at_bcd_swap(const char *digits, char *out, size_t out_size, int final_type)
{
    size_t n;
    size_t o = 0;

    if (out == NULL || out_size == 0) {
        return 0;
    }
    if (digits == NULL) {
        out[0] = '\0';
        return 0;
    }
    n = strlen(digits);
    for (size_t i = 0; i + 1 < n + 1 && i < n; i += 2) {
        char a = digits[i];
        char b = (i + 1 < n) ? digits[i + 1] : 'F';
        /* TS 24.008 semi-octets: low nibble first. */
        if (b == 'F') {
            if (o + 1 < out_size) {
                out[o++] = a;
            }
            break;
        }
        if (o + 2 < out_size) {
            out[o++] = b;
            out[o++] = a;
        }
    }
    (void)final_type;
    out[o] = '\0';
    return o;
}

const char *remeizu_at_result_name(enum at_result res)
{
    switch (res) {
        case AT_RESULT_OK:
            return "OK";
        case AT_RESULT_ERROR:
            return "ERROR";
        case AT_RESULT_CME_ERROR:
            return "CME_ERROR";
        case AT_RESULT_CMS_ERROR:
            return "CMS_ERROR";
        case AT_RESULT_NO_CARRIER:
            return "NO_CARRIER";
        case AT_RESULT_BUSY:
            return "BUSY";
        case AT_RESULT_NO_ANSWER:
            return "NO_ANSWER";
        case AT_RESULT_NO_DIALTONE:
            return "NO_DIALTONE";
        case AT_RESULT_TIMEOUT:
            return "TIMEOUT";
        case AT_RESULT_CLOSED:
            return "CLOSED";
        case AT_RESULT_CANCELLED:
            return "CANCELLED";
        case AT_RESULT_NONE:
        default:
            return "NONE";
    }
}

const char *remeizu_at_itoa(long value)
{
    static char buf[32];
    snprintf(buf, sizeof(buf), "%ld", value);
    return buf;
}

const char *remeizu_at_str(const char *s)
{
    return (s != NULL) ? s : "";
}
