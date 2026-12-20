/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ril_data.h - ccmni data-call plumbing for the ReMeizu AT RIL.
 *
 * MediaTek exposes one ccmniN interface per PDP context. Bringing a call up
 * therefore means three things on three different planes:
 *
 *   1. modem:  AT+CGDCONT / AT+CGACT / AT+CGPADDR / AT+CGCONTRDP
 *   2. kernel: the interface exists (created by the ccci driver), carries
 *              IPv4/IPv6 addresses and a default route
 *   3. HAL:    the RIL_SETUP_DATA_CALL response and later
 *              RIL_UNSOL_DATA_CALL_LIST_CHANGED
 *
 * The vendor stack does step 2 with libnetutils (ifc_*); we talk rtnetlink
 * directly, which removes the libcutils/libnetutils dependency and works the
 * same on any kernel once the ccmni device exists.
 *
 * NOTE ON LINK CONFIGURATION: addresses for ccmni are normally installed by
 * the framework's netd from the SETUP_DATA_CALL result, so this module only
 * *reports* addresses and never races netd by configuring them itself. The
 * configure_links() helper exists for bring-up debugging and tests.
 */
#ifndef REMEIZU_RIL_DATA_H
#define REMEIZU_RIL_DATA_H

#include <stddef.h>
#include <stdint.h>

#include "remeizu_ril_abi.h"

struct rm_modem;
struct ril_data;

/* SETUP_DATA_CALL v11 parameter indices (see ril.h). */
enum {
    RIL_DATA_PARAM_PROFILE = 0,
    RIL_DATA_PARAM_APN = 1,
    RIL_DATA_PARAM_PROTOCOL = 2,
    RIL_DATA_PARAM_USERNAME = 3,
    RIL_DATA_PARAM_PASSWORD = 4,
    RIL_DATA_PARAM_AUTH_TYPE = 5,
};

/* RIL v11 SETUP_DATA_CALL input: <version>, <num params>, params... */
#define RIL_DATA_SETUP_VERSION 11
#define RIL_SETUP_DATA_CALL_PARAMS 6
/* Old callers spelled the parameter count this way. */
#define RIL_DATA_SETUP_PARAMS RIL_SETUP_DATA_CALL_PARAMS

struct ril_data_setup {
    int valid;
    int profile;
    char apn[128];
    char protocol[16];   /* "IP", "IPV6", "IPV4V6" */
    char username[64];
    char password[64];
};

struct ril_data_call {
    int cid;
    int active;
    int state;           /* RIL_DataCallState */
    int fail_cause;
    int tech;            /* RIL_RadioTechnology */
    char ifname[16];
    char addresses[256];
    char gateways[256];
    char dns[256];
    char pcscf[64];
    char apn[128];
    char protocol[16];
};

/* Notification of a data-call state change (feeds RIL_UNSOL_DATA_CALL_LIST_CHANGED). */
typedef void (*ril_data_event_cb)(int event, const struct ril_data_call *call, void *ctx);
#define RIL_DATA_EVENT_UP 1
#define RIL_DATA_EVENT_DOWN 2

/**
 * Create the data manager. @p modem is borrowed; @p iface_prefix defaults to
 * "ccmni". @p event may be NULL.
 */
struct ril_data *ril_data_create(struct rm_modem *modem, const char *iface_prefix,
                                 ril_data_event_cb event, void *ctx);
void ril_data_destroy(struct ril_data *d);

/** Handle RIL_REQUEST_SETUP_DATA_CALL. */
int ril_data_setup_call(struct ril_data *d, const struct ril_data_setup *setup, RIL_Token t);
/** Handle RIL_REQUEST_DEACTIVATE_DATA_CALL. */
int ril_data_deactivate_call(struct ril_data *d, int cid, RIL_Token t);
/**
 * Build the RIL v11 response for SETUP_DATA_CALL / DATA_CALL_LIST into
 * @p buf: an array of @p n RIL_Data_Call_Response_v11 structs, with strings
 * packed in the tail of @p buf after the array. Returns
 * `n * sizeof(RIL_Data_Call_Response_v11)` (exact struct array byte length
 * required by libril's dataCallListLenOk), or 0 when no calls exist or @p buf
 * is too small.
 */
size_t ril_data_build_response(struct ril_data *d, uint8_t *buf, size_t buf_size);

/** Current list (borrowed, valid until the next call). Sets *n to the count. */
const struct ril_data_call *ril_data_snapshot(struct ril_data *d, int *n);

/** Look one call up by CID (borrowed), or NULL. */
const struct ril_data_call *ril_data_find(struct ril_data *d, int cid);

/**
 * Mark an entry connected and re-read its kernel-side addresses. Call after
 * the AT sequence for a context succeeded.
 */
int ril_data_call_connected(struct ril_data *d, int cid);
/** Mark a call disconnected (state DOWN) and drop its addresses. */
void ril_data_call_disconnected(struct ril_data *d, int cid);


/* ---- link/link-address helpers (rtnetlink, no libcutils) ------------------ */

/** Return the (first) IPv4 address of @p ifname, dotted quad, 0 on failure. */
int ril_data_get_ifaddr4(const char *ifname, char *out, size_t out_size);
/** Return the IPv6 address of @p ifname (link-local included), 0 on failure. */
int ril_data_get_ifaddr6(const char *ifname, char *out, size_t out_size);
/** Return the interface index, or -1. */
int ril_data_ifindex(const char *ifname);
/** True when the interface exists and has carrier. */
int ril_data_if_up(const char *ifname);
/**
 * Configure @p ifname with @p addr (and default route through @p gw when
 * non-NULL). Used by bring-up tests; returns 0 on success.
 */
int ril_data_configure(const char *ifname, const char *addr, const char *gw);

/* Multicast group used to follow link changes (RTMGRP_LINK|RTMGRP_IPV4_IFADDR). */
int ril_data_open_monitor(void);

/* ------------------------------------------------------------------------ */
/* Small shared RIL helpers (definition in remeizu_at_ril.c)                */
/* ------------------------------------------------------------------------ */

/** Parse "+XXX: n" / "+XXX: n,..." and store the first integer field. */
int ril_parse_int_field(const char *line, const char *prefix, int *out);

/** Copy the first line's payload (after ':' / prefix) into @p out. */
void ril_strip_prefix(char (*lines)[160], int nlines, const char *prefix,
                      char *out, size_t out_size);

/** Parse "+CRSM: <sw1>,<sw2>[,"<resp>"]" and return the hex body (malloc'd). */
int ril_parse_crsm(const char *line, struct RIL_SIM_IO_Response *resp, char **payload);

#endif /* REMEIZU_RIL_DATA_H */
