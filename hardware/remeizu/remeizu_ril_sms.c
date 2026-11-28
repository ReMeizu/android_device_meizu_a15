/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ril_sms.c - SMS TPDU validation (3GPP TS 23.040 subset).
 *
 * The RIL never *builds* a TPDU and never rewrites one: the framework hands us
 * a hex TPDU and expects the same string back (RIL_REQUEST_SEND_SMS,
 * RIL_UNSOL_RESPONSE_NEW_SMS). What this file does is refuse garbage before it
 * reaches the modem or the framework, with an exact length check:
 *
 *   - a SUBMIT truncated after its address, sent with an accurate TP length,
 *     wedges the MediaTek SMS channel until restart;
 *   - a DELIVER with a bogus TP-UDL crashes GsmSmsAddress parsing in the
 *     frameworks/base SMS decoder on a negative length.
 *
 * Layout reminders (all octets, addresses are (2n+1)/2):
 *
 *   SMS-DELIVER   FO OA-LEN OA(<n>+1) PID DCS SCTS(7) UDL UD(..)
 *   SMS-SUBMIT    FO MR DA-LEN DA(<n>+1) PID DCS VP UDL UD(..)
 *   SMS-STATUS-REPORT
 *                 FO MR RA(<n>+1) SCTS(7) DT(7) ST [PI TPDU]
 *
 * The first octet MTI is: 0 = DELIVER, 1 = SUBMIT *or* STATUS-REPORT
 * (disambiguated by bit 5, TP-SRQ), 2 = SUBMIT-REPORT (obsolete), 3 = reserved.
 */

#include "remeizu_ril_sms.h"

#include <string.h>

#define TP_MTI_DELIVER 0
#define TP_MTI_SUBMIT 1
#define TP_MTI_STATUS_REPORT 2

/* SMS-DELIVER / SUBMIT first-octet flags. */
#define TP_DELIVER_UDHI 0x40
#define TP_SUBMIT_UDHI 0x40
#define TP_SUBMIT_VPF 0x18
#define TP_SUBMIT_SRR 0x20
#define TP_SR_SRQ 0x20

#define SCTS_OCTETS 7

static int hex_nibble(char c)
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

int ril_sms_is_hex(const char *s)
{
    size_t n;

    if (s == NULL) {
        return 0;
    }
    n = strlen(s);
    if (n == 0 || (n % 2) != 0 || n > RIL_SMS_MAX_HEX) {
        return 0;
    }
    for (size_t i = 0; i < n; i++) {
        if (hex_nibble(s[i]) < 0) {
            return 0;
        }
    }
    return 1;
}

static int hex_byte(const char *s, size_t index)
{
    int hi = hex_nibble(s[index * 2]);
    int lo = hex_nibble(s[index * 2 + 1]);
    if (hi < 0 || lo < 0) {
        return -1;
    }
    return (hi << 4) | lo;
}

/* Copy the TPDU verbatim, normalising hex digits to upper case like the
 * framework expects from a RIL. */
static void copy_hex(const char *src, char *dst, size_t dst_size)
{
    size_t n = strlen(src);
    if (n >= dst_size) {
        n = dst_size - 1;
    }
    for (size_t i = 0; i < n; i++) {
        char c = src[i];
        if (c >= 'a' && c <= 'f') {
            c = (char)(c - 'a' + 'A');
        }
        dst[i] = c;
    }
    dst[n] = '\0';
}

/* True when the status report carries optional parameters (TP-PI bits 0..2:
 * PID, DCS, UDL per 3GPP TS 23.040 §9.2.3.27). */
static int status_report_has_pdu(int tp_pi)
{
    return (tp_pi & 0x07) != 0;
}

/*
 * Validate one of the three bare TPDU types (no SCA prefix) and compute where
 * its user data lives. Returns 0 on success, -1 on any structural error.
 */
static int sms_check_tpdu(const char *hex, size_t octets, int *mti_out, size_t *udl_offset)
{
    int fo, mti;

    if (octets < 1) {
        return -1;
    }
    fo = hex_byte(hex, 0);
    if (fo < 0) {
        return -1;
    }
    mti = fo & 0x03;
    if (mti_out != NULL) {
        *mti_out = mti;
    }

    if (mti == TP_MTI_DELIVER) {
        size_t addr_octets, pid, dcs, scts, udl, ud_octets;
        int udhi = (fo & TP_DELIVER_UDHI) != 0;
        int oa_len;

        if (octets < 2) {
            return -1;
        }
        oa_len = hex_byte(hex, 1);
        if (oa_len < 0) {
            return -1;
        }
        /* FO(0) <OA-LEN>(1) <TON>(2) <digits...>: OA-LEN counts semi-octets. */
        addr_octets = 1 + 1 + 1 + ((size_t)oa_len + 1) / 2;
        pid = addr_octets;
        dcs = pid + 1;
        scts = dcs + 1;
        udl = scts + SCTS_OCTETS;
        if (udl + 1 > octets) {
            return -1;
        }
        int dcs_val = hex_byte(hex, dcs);
        int udl_val = hex_byte(hex, udl);
        if (dcs_val < 0 || udl_val < 0) {
            return -1;
        }
        /* GSM 7-bit: UDL is septets, so the octets are ceil(udl*7/8). */
        ud_octets = ((dcs_val & 0x0C) == 0x00) ? ((size_t)udl_val * 7 + 7) / 8
                                               : (size_t)udl_val;
        if (udhi) {
            ud_octets += 1; /* one UDH octet is part of UD */
        }
        if (udl + 1 + ud_octets > octets) {
            return -1;
        }
        if (udl_offset != NULL) {
            *udl_offset = udl;
        }
        return 0;
    }

    if (mti == TP_MTI_STATUS_REPORT || (mti == TP_MTI_SUBMIT && (fo & TP_SR_SRQ))) {
        /* SMS-STATUS-REPORT (TS 23.040 §9.2.2.3): FO MR RA SCTS DT ST [PI ...] */
        size_t end;
        if (octets < 3) {
            return -1;
        }
        int ra_len = hex_byte(hex, 2);
        if (ra_len < 0) {
            return -1;
        }
        /* FO(0) MR(1) <RA-LEN>(2) <TON>(3) <digits> SCTS(7) DT(7) ST(1) */
        end = 2 + 1 + 1 + ((size_t)ra_len + 1) / 2 + SCTS_OCTETS + SCTS_OCTETS + 1;
        if (end > octets) {
            return -1;
        }
        if (end < octets) {
            int pi = hex_byte(hex, end);
            size_t rest = octets - end - 1;
            if (pi < 0) {
                return -1;
            }
            if (!status_report_has_pdu(pi) && rest > 0) {
                /* Unused trailing octets are a sign of a corrupt PDU. */
                return -1;
            }
        }
        return 0;
    }

    if (mti == TP_MTI_SUBMIT) {
        /* SMS-SUBMIT: FO MR DA-LEN DA PID DCS VP UDL UD */
        size_t da, pid, dcs, vp, udl, ud_octets;
        int da_len, dcs_val, udl_val;
        int vpf, udhi;

        if (octets < 3) {
            return -1;
        }
        da_len = hex_byte(hex, 2);
        if (da_len < 0) {
            return -1;
        }
        da = 2;
        pid = da + 2 + ((size_t)da_len + 1) / 2;
        dcs = pid + 1;
        vpf = (fo & TP_SUBMIT_VPF) >> 3;
        vp = dcs + 1;
        /* TP-VPF: 0 = none, 2 = relative (1 octet), 1 = enhanced (7 octets),
         * 3 = absolute (7 octets). */
        if (vpf == 2) {
            vp += 1;
        } else if (vpf == 1 || vpf == 3) {
            vp += SCTS_OCTETS;
        }
        udl = vp;
        if (udl + 1 > octets) {
            return -1;
        }
        dcs_val = hex_byte(hex, dcs);
        udl_val = hex_byte(hex, udl);
        if (dcs_val < 0 || udl_val < 0) {
            return -1;
        }
        udhi = (fo & TP_SUBMIT_UDHI) != 0;
        ud_octets = ((dcs_val & 0x0C) == 0x00) ? ((size_t)udl_val * 7 + 7) / 8
                                               : (size_t)udl_val;
        if (udhi) {
            ud_octets += 1;
        }
        if (udl + 1 + ud_octets > octets) {
            return -1;
        }
        if (udl_offset != NULL) {
            *udl_offset = udl;
        }
        return 0;
    }

    /* MTI 3 (reserved). */
    return -1;
}

/*
 * Validate either a bare TPDU or a TS 27.005 PDU prefixed with an SMSC address
 * (<sca_len><sca_octets><TPDU>, where <sca_len> is 0..12 and non-empty SCA
 * starts with a TON/NPI octet with bit 7 set per TS 24.011).
 */
static int sms_check(const char *hex, size_t octets, int *mti_out, size_t *udl_offset)
{
    if (sms_check_tpdu(hex, octets, mti_out, udl_offset) == 0) {
        return 0;
    }
    if (octets >= 2) {
        int sca_len = hex_byte(hex, 0);
        if (sca_len >= 0 && sca_len <= 12 && (size_t)(1 + sca_len) < octets) {
            int sca_ok = (sca_len == 0) || ((hex_byte(hex, 1) & 0x80) != 0);
            if (sca_ok) {
                size_t skip = (size_t)(1 + sca_len);
                if (sms_check_tpdu(hex + skip * 2, octets - skip, mti_out, udl_offset) == 0) {
                    return 0;
                }
            }
        }
    }
    return -1;
}

int ril_sms_parse_tpdu(const char *hex, struct ril_sms_result *out)
{
    int mti = -1;

    if (out == NULL) {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    out->storage_index = -1;
    if (!ril_sms_is_hex(hex)) {
        return -1;
    }
    if (sms_check(hex, strlen(hex) / 2, &mti, NULL) != 0) {
        return -1;
    }
    out->mti = mti;
    if (mti == TP_MTI_DELIVER) {
        copy_hex(hex, out->pdu_hex, sizeof(out->pdu_hex));
    } else {
        copy_hex(hex, out->status_report_hex, sizeof(out->status_report_hex));
        out->has_status_report = 1;
        /* A status report that embeds the original SUBMIT also yields it, so
         * the framework can match it against the sent message. */
    }
    return 0;
}

int ril_sms_parse_status_report(const char *hex, struct ril_sms_result *out)
{
    struct ril_sms_result tmp;
    int rc;

    if (out == NULL) {
        return -1;
    }
    rc = ril_sms_parse_tpdu(hex, &tmp);
    if (rc != 0 || !tmp.has_status_report) {
        memset(out, 0, sizeof(*out));
        out->storage_index = -1;
        return -1;
    }
    *out = tmp;
    return 0;
}

int ril_sms_is_submit(const char *hex)
{
    int fo;

    if (!ril_sms_is_hex(hex)) {
        return 0;
    }
    fo = hex_byte(hex, 0);
    if (fo < 0) {
        return 0;
    }
    /* MTI 1 without TP-SRQ is SMS-SUBMIT; with TP-SRQ it is a status report. */
    return (fo & 0x03) == TP_MTI_SUBMIT && (fo & TP_SR_SRQ) == 0;
}

int ril_sms_tp_length(const char *hex)
{
    int mti = -1;
    size_t octets;

    if (!ril_sms_is_hex(hex)) {
        return -1;
    }
    octets = strlen(hex) / 2;
    if (sms_check(hex, octets, &mti, NULL) != 0) {
        return -1;
    }
    /* AT+CMGS=<length> counts every octet of the TPDU, TP-UDL included. */
    return (int)octets;
}

int ril_sms_deliver_sender(const char *hex, size_t octets, char *out, size_t out_size)
{
    int fo, oa_len, ton;
    const char *tpdu = hex;
    size_t tpdu_octets = octets;
    const char *digits;
    size_t n, digit_octets, o = 0;

    if (out == NULL || out_size == 0) {
        return -1;
    }
    out[0] = '\0';
    if (hex == NULL || octets < 3) {
        return -1;
    }
    /* Skip optional SMSC address prefix (TS 27.005 +CMT format). */
    if (sms_check_tpdu(hex, octets, NULL, NULL) != 0) {
        int sca_len = hex_byte(hex, 0);
        if (sca_len >= 0 && sca_len <= 12 && (size_t)(1 + sca_len) < octets &&
            (sca_len == 0 || (hex_byte(hex, 1) & 0x80) != 0)) {
            size_t skip = (size_t)(1 + sca_len);
            tpdu = hex + skip * 2;
            tpdu_octets = octets - skip;
        }
    }
    if (tpdu_octets < 3) {
        return -1;
    }
    fo = hex_byte(tpdu, 0);
    oa_len = hex_byte(tpdu, 1);
    if (fo < 0 || oa_len < 0 || (fo & 0x03) != TP_MTI_DELIVER || oa_len == 0) {
        return -1;
    }
    ton = hex_byte(tpdu, 2);
    if (ton < 0) {
        return -1;
    }
    digit_octets = ((size_t)oa_len + 1) / 2;
    if (3 + digit_octets > tpdu_octets) {
        return -1;
    }
    digits = tpdu + 6; /* skip FO (0), OA-LEN (1), TON (2) */
    n = (size_t)oa_len;
    if ((ton & 0x70) == 0x10 && o + 1 < out_size) {
        out[o++] = '+';
    }
    for (size_t i = 0; i < digit_octets; i++) {
        char pair[2];
        pair[0] = digits[i * 2];
        pair[1] = digits[i * 2 + 1];
        for (int k = 1; k >= 0; k--) {
            char d = pair[k];
            if (d == '\0' || d == 'F' || d == 'f') {
                continue;
            }
            if (!((d >= '0' && d <= '9') || d == '*' || d == '#' || d == 'a' ||
                  d == 'b' || d == 'c')) {
                return -1;
            }
            if (o + 1 >= out_size) {
                return -1;
            }
            out[o++] = d;
        }
    }
    (void)n;
    out[o] = '\0';
    return 0;
}
