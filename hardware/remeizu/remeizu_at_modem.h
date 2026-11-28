/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_at_modem.h - modem bring-up/session layer over the AT engine.
 *
 * This layer owns *what* gets sent to the MediaTek baseband and in which
 * order. The sequences come from the vendor mtk-ril.so init table (see
 * REVERSE_ENGINEERING_NOTES.md) so that AT+ESSP / AT+ECPI / AT+EINFO and the
 * rest of the MediaTek-specific configuration is applied exactly as the stock
 * stack does; a stock modem behaves subtly differently without it.
 *
 * Everything here is driven by an explicit state machine (radio off, radio on
 * pending, ready) instead of assuming the modem answered.
 */
#ifndef REMEIZU_AT_MODEM_H
#define REMEIZU_AT_MODEM_H

#include <stddef.h>
#include <stdint.h>

#include "remeizu_at_engine.h"

/* ---- Modem control results ------------------------------------------------- */
enum rm_ctl_result {
    RM_CTL_OK = 0,
    RM_CTL_ERROR = 1,
    RM_CTL_TIMEOUT = 2,
    RM_CTL_NOT_READY = 3,
    RM_CTL_UNSUPPORTED = 4,
};

/* ---- Registration helpers -------------------------------------------------- */

/** True if registration state @p st means "registered" (home or roaming). */
static inline int rm_reg_is_registered(int st)
{
    return st == 1 || st == 5;
}

/** Map a 27.007 registration <stat> field to a RIL_RegistrationState. */
static inline int rm_reg_to_ril(int st)
{
    switch (st) {
        case 0:
            return 0; /* not registered, not searching        */
        case 1:
            return 1; /* registered, home network             */
        case 2:
            return 2; /* not registered, searching            */
        case 3:
            return 3; /* registration denied                  */
        case 5:
            return 5; /* registered, roaming                  */
        default:
            return 4; /* unknown                              */
    }
}

/** Map an AT <AcT> value to a RIL_RadioTechnology. */
int rm_act_to_radio_tech(int act);

/* ---- Plane selection for AT+EFUN ------------------------------------------- */
/*
 * MediaTek's AT+EFUN takes a bitmask-ish value, not a raw 27.007 <n>:
 *   0 = RF off, 1 = RF on (both planes), 2 = ??? (vendor uses it for
 *   "airplane with PS retained"), 3 = RF on with PS retained.
 * We only use 0 and 1 in production: anything else needs a modem that has
 * proven it understands it, and a wrong value bricks data silently.
 */
#define RM_EFUN_OFF 0
#define RM_EFUN_ON 1

/* ---- Modem session --------------------------------------------------------- */

struct rm_modem;

struct rm_modem_ops {
    /* Called whenever registration/operator state changed. */
    void (*on_registration)(void *ctx);
    /* SIM status changed (AT+CPIN? result re-evaluated). */
    void (*on_sim_status)(void *ctx);
    void (*on_sms)(void *ctx, const struct at_sms *sms);
    void (*on_ussd)(void *ctx, const struct at_ussd *ussd);
    void (*on_call_state)(void *ctx);
    void (*on_signal)(void *ctx);
    void (*on_time)(void *ctx, const struct at_time_report *t);
    /* Session became ready (1) or lost readiness (0).  */
    void (*on_session)(void *ctx, int ready);
    void *ctx;

    /*
     * Command-level hooks. These come straight from the AT engine and are how
     * the RIL learns that a *request* (not a bring-up step) finished.
     *
     * on_command_response fires for every intermediate line; @p slot is the
     * engine slot the line belongs to. on_command_final fires when a slot
     * completes, including slots the modem layer did not create.
     *
     * Both run on the thread that called rm_modem_feed().
     */
    void (*on_command_response)(void *ctx, int slot, const char *line);
    void (*on_command_final)(void *ctx, int slot, enum at_result res, int err);
    void (*on_unknown_urc)(void *ctx, const char *line);
};

struct rm_modem_config {
    const char *at_path;      /* default /dev/ttyC0            */
    const char *data_name;    /* default ccmni0               */
    int slot;                 /* MD id (0 == MD1)             */
    int enable_media_tek_init;/* apply the MediaTek init table*/
    int apn_default_cid;      /* PDP context to use, default 1*/
};

/* Create/destroy. Does not open the AT port. */
struct rm_modem *rm_modem_create(const struct rm_modem_config *cfg,
                                 const struct rm_modem_ops *ops);
void rm_modem_destroy(struct rm_modem *m);

/** Open (or reopen after reset) the AT channel. */
int rm_modem_open(struct rm_modem *m);
/** Close the AT channel and drop in-flight commands. */
void rm_modem_close(struct rm_modem *m);
int rm_modem_is_open(const struct rm_modem *m);
int rm_modem_fd(const struct rm_modem *m);

/**
 * Build the engine on an existing, already-open channel (a passed fd, a
 * socketpair, a pty) without touching termios. Used by bring-up tooling and
 * host tests. Returns the engine or NULL.
 */
struct at_engine *rm_modem_attach(struct rm_modem *m, int fd);

/**
 * Replace the owner callbacks after creation. The modem layer keeps owning the
 * engine callbacks (it must see bring-up results first); these ops are called
 * for everything the session machine does not consume itself.
 */
void rm_modem_set_ops(struct rm_modem *m, const struct rm_modem_ops *ops);

/** Underlying engine, for advanced callers/tests. */
struct at_engine *rm_modem_engine(struct rm_modem *m);

/**
 * Feed bytes read from the AT port. Safe to call with partial lines.
 * Also drives the session state machine (queues the init script on OK).
 */
void rm_modem_feed(struct rm_modem *m, const uint8_t *data, size_t len);

/**
 * Run one timed step of the state machine: pump timeouts and queue the next
 * pending command. Call roughly every 10 ms. Returns the poll() timeout that
 * suits the current state.
 */
int rm_modem_poll(struct rm_modem *m);

/** Power the radio on or off (synchronous kick; completion is in poll). */
int rm_modem_set_radio_state(struct rm_modem *m, int on);
/** Current state the RIL should report. */
int rm_modem_radio_state(const struct rm_modem *m);
/** True when the init script has completed at least once. */
int rm_modem_ready(const struct rm_modem *m);

/** Detected that the modem is unresponsive: restart the session. */
void rm_modem_restart_session(struct rm_modem *m);

/** Refresh the cached registration once the modem is up. */
void rm_modem_refresh_all(struct rm_modem *m);

/** Update the engine with the current SIM status (called from the response). */
void rm_modem_set_sim_status(struct rm_modem *m, int status);

/** How many consecutive AT errors/unanswered commands before a reset. */
#define RM_MODEM_MAX_STALL 6

/**
 * Run the whole init script synchronously against a live channel, feeding
 * bytes from @p fd until the script completes or @p timeout_ms expires.
 * Used by bring-up tooling and by the host tests against a socketpair.
 * Returns 0 when the modem reached RM_SESSION_READY.
 */
int rm_modem_run_init(struct rm_modem *m, int fd, int timeout_ms);

/** Feed one complete "response text" and process it (tests/bring-up). */
void rm_modem_feed_str(struct rm_modem *m, const char *text);

/**
 * Force the current bring-up step's watchdog to expire now. Production code
 * never calls this; it lets tests exercise the timeout/reset path without
 * sleeping for seconds.
 */
void rm_modem_expire_job(struct rm_modem *m);

/** Slot of the bring-up command currently in flight, or -1. */
int rm_modem_current_slot(const struct rm_modem *m);
/** Number of AT commands the modem layer has outstanding right now. */
int rm_modem_pending_or_zero(const struct rm_modem *m);

/** Session state for diagnostics/tests: 0 closed, 1 probing, 2 initing,
 *  3 refreshing, 4 ready. */
int rm_modem_session_state(const struct rm_modem *m);

#endif /* REMEIZU_AT_MODEM_H */
