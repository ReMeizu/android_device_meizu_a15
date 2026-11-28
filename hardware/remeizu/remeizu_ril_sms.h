/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ril_sms.h - SMS TPDU validation for the ReMeizu AT RIL.
 *
 * The RIL never *builds* a TPDU: the framework hands us a complete one and we
 * only have to forward it. What it does have to do is refuse garbage before it
 * reaches AT+CMGS, because a malformed body with an accurate TP-Length makes
 * MediaTek basebands either reject the command or, worse, wedge the SMS AT
 * channel until restart (the vendor stack's answer is a 60 s watchdog).
 *
 * Likewise for the receive path: +CMT arrives as bare hex, and a truncated
 * delivery must never be handed to the framework, which would then crash on
 * a negative length deep inside GsmSmsAddress parsing.
 */
#ifndef REMEIZU_RIL_SMS_H
#define REMEIZU_RIL_SMS_H

#include <stddef.h>

#define RIL_SMS_MAX_TPDU_BYTES 176
#define RIL_SMS_MAX_HEX (2 * RIL_SMS_MAX_TPDU_BYTES)

struct ril_sms_result {
    /* TPDU as delivered (without SMSC), exactly what RIL_UNSOL_RESPONSE_NEW_SMS
     * and RIL_REQUEST_SEND_SMS exchange as a string. */
    char pdu_hex[RIL_SMS_MAX_HEX + 1];
    char status_report_hex[RIL_SMS_MAX_HEX + 1];
    int has_status_report;
    int storage_index;   /* -1 when unknown */
    int mti;             /* first octet MTI: 0 SMS-DELIVER, 1 SUBMIT/STATUS-REPORT */
    int deliver_len;     /* SMS-DELIVER length in septets/octets */
};

/** Validate a hex TPDU delivered by AT+CMT. Returns 0 on success. */
int ril_sms_parse_tpdu(const char *hex, struct ril_sms_result *out);

/** Validate an SMS-STATUS-REPORT TPDU. Returns 0 on success. */
int ril_sms_parse_status_report(const char *hex, struct ril_sms_result *out);

/** Validate a hex string is even-length and within bounds. */
int ril_sms_is_hex(const char *s);

/**
 * Number of octets to pass to AT+CMGS=<n> for a SUBMIT TPDU (the whole TPDU,
 * TP-UDL included), or -1 if the TPDU is malformed. The vendor stack used
 * strlen()/2 here, which is right only when the PDU has no VP; deriving the
 * length keeps the modem's own consistency check happy.
 */
int ril_sms_tp_length(const char *hex);

/** Decode the originating address of an SMS-DELIVER TPDU into @p out
 *  ("+7916...", or digits only for non-international numbers). */
int ril_sms_deliver_sender(const char *hex, size_t octets, char *out, size_t out_size);

/** True when the TPDU is an SMS-SUBMIT/SUBMIT-REPORT (MO), i.e. valid input
 *  for AT+CMGS. */
int ril_sms_is_submit(const char *hex);

#endif /* REMEIZU_RIL_SMS_H */
