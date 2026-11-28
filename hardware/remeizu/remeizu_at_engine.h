/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_at_engine.h - Parser + command engine for MediaTek AT modems.
 *
 * This is the piece that must be right: everything the RIL reports to
 * Android is ultimately derived from bytes arriving on /dev/ttyC0. The engine
 * is split from the RIL so the host tests can drive it over a socketpair with
 * no device, no root and no ptys.
 *
 * Design rules:
 *   - No I/O in the parser. Feed bytes with remeizu_at_feed(); callbacks fire.
 *   - No malloc in the hot path; all buffers are caller-owned and bounded.
 *   - Every public string field is NUL-terminated, always.
 *   - A dizzying number of MediaTek URCs are known; unknown ones are reported
 *     to an optional hook and otherwise ignored.
 *
 * Modem conventions handled (see REVERSE_ENGINEERING_NOTES.md):
 *   - final results: CRLF "OK", "ERROR", "+CME ERROR: n", "+CMS ERROR: n",
 *     "NO CARRIER", "BUSY", "NO ANSWER", "NO DIALTONE";
 *   - response prefix "+XXX:" lines, followed by the final result;
 *   - URCs: +CMT/+CBM/+CDS (SMS PDU), +CUSD/+ECUSD, +CRING/RING, +CLIP,
 *     +CREG/+CGREG/+CEREG, +CTZV/+CTZE, +CIEV, +ECSQ, +EMDSTATUS, +EIND.
 */
#ifndef REMEIZU_AT_ENGINE_H
#define REMEIZU_AT_ENGINE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Tunables ------------------------------------------------------------ */
#define AT_MAX_LINE 1024           /* longest accepted response/URC line    */
#define AT_MAX_RESPONSES 24        /* intermediate lines per command        */
#define AT_MAX_PDU_HEX (2 * 256)   /* 256-octet SMS-SUBMIT/TPDU, hex encoded */
#define AT_MAX_USSD_LEN 512
#define AT_MAX_TEXT_LEN 256
#define AT_MAX_PENDING 4           /* concurrent command slots              */

/* Final result codes of a command. */
enum at_result {
    AT_RESULT_NONE = 0,     /* not finished yet                    */
    AT_RESULT_OK,
    AT_RESULT_ERROR,
    AT_RESULT_CME_ERROR,    /* +CME ERROR: <n>, value in err_code  */
    AT_RESULT_CMS_ERROR,    /* +CMS ERROR: <n>, value in err_code  */
    AT_RESULT_NO_CARRIER,
    AT_RESULT_BUSY,
    AT_RESULT_NO_ANSWER,
    AT_RESULT_NO_DIALTONE,
    AT_RESULT_TIMEOUT,      /* synthesized by the caller           */
    AT_RESULT_CLOSED,       /* channel went away                   */
    AT_RESULT_CANCELLED,
};

/* Character set a response line is expressed in. */
enum at_charset {
    AT_CHARSET_ASCII = 0,
    AT_CHARSET_UCS2 = 1, /* AT+CSCS="UCS2": hex-encoded UCS-2 BE text */
};

/* Registration statistics. */
struct at_reg_state {
    int valid;
    int stat;       /* 0..5 per TS 27.007, -1 unknown */
    int lac;        /* TAC for LTE */
    uint32_t cid;
    int act;        /* AcT reported by +CREG/+CGREG <AcT> */
};

/* Signal strength snapshot. */
struct at_signal {
    int valid;
    int rssi;       /* 0..31 or 99 (unknown), +CSQ <rssi>     */
    int ber;        /* 0..7 or 99 (+CSQ <ber>)                */
    int rsrp;       /* dBm (negative), valid iff rsrp_valid   */
    int rsrp_valid;
    int rsrq;       /* dB (typically negative)                */
    int sinr;       /* dB * 10 in AT+ECSQ convention          */
    int ecsq_valid;
};

/* One voice call as reported by AT+CLCC. */
struct at_call {
    int id;
    int dir;        /* 0 MO, 1 MT   */
    int stat;       /* 0 active, 1 held, 2 dialing, 3 alerting, 4 incoming, 5 waiting */
    int mode;       /* 0 voice, 1 data, 2 fax */
    int mpty;       /* 0/1 multiparty */
    char number[64];
    int type;       /* 0x81 unknown, 0x91 international, 0xA1 national... */
    char alpha[64];
};

/* Network operator from AT+COPS?. */
struct at_operator {
    int valid;
    int mode;
    int format;
    char long_name[64];
    char short_name[16];
    char numeric[8];
};

/* PDP context (AT+CGCONTRDP / AT+CGPADDR). */
struct at_pdp {
    int valid;
    int cid;
    int bearer_id;
    char apn[128];
    char local_v4[48];   /* dotted quad, empty if none */
    char local_v6[64];   /* compressed textual form, empty if none */
    char gw_v4[48];
    char dns1[48];
    char dns2[48];
    char dns3[48];
    char dns4[48];
};

/* SMS URC payload: TPDU already hex, no SMSC prefix unless present. */
struct at_sms {
    int storage_index;   /* +CMTI/+CMT storage index, -1 unknown */
    char pdu[AT_MAX_PDU_HEX + 1];
};

struct at_ussd {
    int status;          /* 0 not active, 1 further action needed, 2 terminated */
    int dcs;             /* data coding scheme, default 15 (7-bit) */
    char text[AT_MAX_USSD_LEN + 1];   /* decoded (or raw ascii) */
};

struct at_clip {
    int valid;
    char number[64];
    int type;
    int ntype;           /* clip validity, 0 = no CLI */
};

struct at_time_report {
    int valid;
    char tz[32];         /* +CTZV timezone in quarters of hours */
    char timestamp[40];  /* +CTZE "yy/MM/dd,hh:mm:ss+zz" */
};

/* Engine-owned state, inspectable by tests and by the RIL. */
struct at_engine;

/* -------- Callbacks --------------------------------------------------------
 * Line-related callbacks run on the thread calling remeizu_at_feed() or
 * remeizu_at_execute(). They must not block and must not call back into the
 * engine except through remeizu_at_* write helpers on the same slot.
 */
struct at_callbacks {
    /* An intermediate response line of the in-flight command (raw, no CRLF). */
    void (*on_response)(void *ctx, int slot, const char *line);
    /* Command finished; @p result_code set, err_code filled for CME/CMS. */
    void (*on_final)(void *ctx, int slot, enum at_result result, int err_code);
    /* Incoming SMS PDU (+CMT / +CMT <index>). */
    void (*on_sms)(void *ctx, const struct at_sms *sms);
    /* USSD notification. */
    void (*on_ussd)(void *ctx, const struct at_ussd *ussd);
    /* Call state changed (RING, +CLCC, NO CARRIER, ...). */
    void (*on_call_state)(void *ctx);
    /* Network registration / operator changed. */
    void (*on_network_state)(void *ctx);
    /* Signal strength URC. */
    void (*on_signal)(void *ctx);
    /* Time report URC. */
    void (*on_time)(void *ctx, const struct at_time_report *t);
    /* Unhandled URC line, for logging. */
    void (*on_unknown_urc)(void *ctx, const char *line);
    void *ctx;
};

/* -------- Engine lifecycle ------------------------------------------------- */

/**
 * Create an engine. @p wfd is the file descriptor written to by
 * remeizu_at_execute(); pass -1 to build a pure parser.
 * Returns NULL on allocation failure.
 */
struct at_engine *remeizu_at_engine_create(int wfd, const struct at_callbacks *cb);
void remeizu_at_engine_destroy(struct at_engine *e);

/** Replace all engine callbacks (used when a modem session is re-created). */
void remeizu_at_engine_set_callbacks(struct at_engine *e, const struct at_callbacks *cb);

/**
 * Copy the most recent command written by remeizu_at_send()/send_body() into
 * @p out (no CR, no body). Returns 0 on success, -1 if nothing was sent yet or
 * the buffer is too small. Diagnostics and host tests only.
 */
int remeizu_at_last_command(const struct at_engine *e, char *out, size_t out_size);

/** Replace the write fd (used after a modem reset reopens the port). */
void remeizu_at_engine_set_fd(struct at_engine *e, int wfd);
int remeizu_at_engine_get_fd(const struct at_engine *e);

/* -------- Command submission ----------------------------------------------- */

/**
 * Send a command and let a later remeizu_at_feed() complete it asynchronously.
 *
 * The command is written as "<cmd>\r". With @p body the wire form is
 * "<cmd>\r" immediately followed by the body and a 0x1A terminator, which is
 * AT+CMGS submission style.
 *
 * NOTE: a real baseband answers the command line with "> " and only then
 * accepts the body. The engine does not wait for that prompt - the RIL calls
 * this only after the prompt has been seen (it keeps AT+CMGS synchronous for
 * exactly this reason). Writing body and terminator back to back is what the
 * vendor stack does when the prompt is already buffered.
 *
 * @return slot index >= 0, or a negative AT_ERR_* value.
 * @p params is stored verbatim next to the slot for the RIL's convenience.
 */
int remeizu_at_send(struct at_engine *e, const char *cmd, const void *params);
int remeizu_at_send_body(struct at_engine *e, const char *cmd, const char *body,
                         size_t body_len, const void *params);
/** Number of slots currently awaiting a final result. */
int remeizu_at_pending_count(const struct at_engine *e);
/** Parameters previously stored for @p slot (NULL if the slot is free). */
const void *remeizu_at_slot_params(const struct at_engine *e, int slot);
int remeizu_at_slot_active(const struct at_engine *e, int slot);
/** Cancel a slot (its on_final fires with AT_RESULT_CANCELLED). */
void remeizu_at_cancel(struct at_engine *e, int slot);
/** Cancel every pending slot. */
void remeizu_at_cancel_all(struct at_engine *e);
/** Find a slot for which @p params matches. Returns -1 if none. */
int remeizu_at_find_slot(const struct at_engine *e, const void *params);
/**
 * Bind an arbitrary identifier to a slot, so the RIL can correlate a slot
 * with a RIL_Token without storing the token in engine memory.
 */
int remeizu_at_slot_mark(struct at_engine *e, int slot, uintptr_t tag);
uintptr_t remeizu_at_slot_tag(const struct at_engine *e, int slot);

/* -------- Byte stream ------------------------------------------------------- */

/**
 * Push raw bytes from the modem. Must be called with all bytes from a single
 * read(); partial lines are buffered across calls.
 * Returns <0 on engine failure (never on malformed modem data).
 */
int remeizu_at_feed(struct at_engine *e, const uint8_t *data, size_t len);

/**
 * Convenience for tests and CLI: treat @p text as one complete exchange.
 * Lines are parsed exactly as remeizu_at_feed() would.
 */
int remeizu_at_feed_str(struct at_engine *e, const char *text);

/* -------- Cached modem state ------------------------------------------------ */
const struct at_reg_state *remeizu_at_voice_reg(const struct at_engine *e);
const struct at_reg_state *remeizu_at_data_reg(const struct at_engine *e);
const struct at_reg_state *remeizu_at_lte_reg(const struct at_engine *e);
const struct at_signal *remeizu_at_signal_state(const struct at_engine *e);
const struct at_operator *remeizu_at_operator_state(const struct at_engine *e);
const struct at_time_report *remeizu_at_time_report(const struct at_engine *e);
int remeizu_at_sim_status(const struct at_engine *e); /* AT+CPIN? result  */
int remeizu_at_sim_ready(const struct at_engine *e);
void remeizu_at_set_sim_status(struct at_engine *e, int status);
int remeizu_at_call_count(const struct at_engine *e);
const struct at_call *remeizu_at_call(const struct at_engine *e, int index);
int remeizu_at_pdp_count(const struct at_engine *e);
const struct at_pdp *remeizu_at_pdp(const struct at_engine *e, int index);
const struct at_pdp *remeizu_at_find_pdp(const struct at_engine *e, int cid);
int remeizu_at_last_cme_error(const struct at_engine *e);
int remeizu_at_last_cms_error(const struct at_engine *e);
/** Radio technology inferred from the most recent registration reports. */
int remeizu_at_radio_tech(const struct at_engine *e);
void remeizu_at_set_radio_tech(struct at_engine *e, int tech);
/** Muted state from AT+CMUT. */
int remeizu_at_muted(const struct at_engine *e);
void remeizu_at_set_muted(struct at_engine *e, int muted);
/** Cached operator selection mode from AT+COPS? and AT+COPS=. */
int remeizu_at_operator_selection(const struct at_engine *e);

/** Reset parsed caches (after a modem reset or SIM hot-swap). */
void remeizu_at_reset_state(struct at_engine *e);

/* -------- Stateless response parsers (used by the RIL and the tests) ------- */

/**
 * Decode an AT+CSCS="UCS2" hex string into UTF-8.
 * @return number of bytes written (excluding the NUL).
 */
size_t remeizu_at_ucs2_to_utf8(const char *hex, char *out, size_t out_size);

/** Map an AT+CPIN? value to RIL_SimStatus: 1 ready, 2 PIN, 3 PUK, 5 PIN2,
 *  6 PUK2, 4 other lock, 0 absent, -1 unknown. */
int remeizu_at_parse_cpin(const char *line);

/** Parse "+CSQ: rssi,ber" into dBm (0x7FFFFFFF when unknown). */
int remeizu_at_parse_csq(const char *line, int *rssi_dbm, int *ber);

/** Parse one "+CLCC: ..." intermediate line. */
int remeizu_at_parse_clcc_line(const char *line, struct at_call *out);

/** Parse a "+CGCONTRDP: ..." or "+CGPADDR: ..." line. */
int remeizu_at_parse_pdp_line(const char *line, struct at_pdp *out);

/** Parse "+CGPADDR: <cid>[,<addr>]" (also accepts "1.2.3.4,2.3.4.5"). */
int remeizu_at_parse_cgpaddr_line(const char *line, int *cid, char *ip, size_t ip_size);

/** Typed escape for a nullable string (never NULL). */
const char *remeizu_at_str(const char *s);

/** NUL-terminated human name of a final result (diagnostics only). */
const char *remeizu_at_result_name(enum at_result res);

/** Thread-unsafe integer formatter for diagnostics only. */
const char *remeizu_at_itoa(long value);

#ifdef __cplusplus
}
#endif

#endif /* REMEIZU_AT_ENGINE_H */
