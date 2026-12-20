/* SPDX-License-Identifier: Apache-2.0
 * Host (GCC ASan+UBSan) + Android API 35 arm64 (qemu-aarch64-static) tests
 * for libremeizu_at_ril (remeizu_at_ril, engine, modem, data, sms, ABI).
 *
 * Build (host ASan+UBSan):
 *   gcc -O1 -g -Wall -Wextra -Werror -pthread -fsanitize=address,undefined \
 *     -fno-omit-frame-pointer -no-pie -DREMEIZU_RIL_TESTING -DREMEIZU_RIL_HOST \
 *     tools/test_hal_ril.c hardware/remeizu/remeizu_at_ril.c \
 *     hardware/remeizu/remeizu_at_engine.c hardware/remeizu/remeizu_at_modem.c \
 *     hardware/remeizu/remeizu_ril_data.c hardware/remeizu/remeizu_ril_sms.c \
 *     -o "$TMPDIR/test_hal_ril"
 *
 * Build (NDK API 35 arm64 static for qemu-aarch64-static):
 *   aarch64-linux-android35-clang -static -O2 -Wall -Wextra -Werror \
 *     -DREMEIZU_RIL_TESTING -DREMEIZU_RIL_HOST \
 *     tools/test_hal_ril.c hardware/remeizu/remeizu_at_ril.c \
 *     hardware/remeizu/remeizu_at_engine.c hardware/remeizu/remeizu_at_modem.c \
 *     hardware/remeizu/remeizu_ril_data.c hardware/remeizu/remeizu_ril_sms.c \
 *     -o "$TMPDIR/test_hal_ril_arm64"
 */

#define _GNU_SOURCE 1

#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef NDEBUG
#error "These tests require assertions"
#endif

#include "../hardware/remeizu/remeizu_at_engine.h"
#include "../hardware/remeizu/remeizu_at_modem.h"
#include "../hardware/remeizu/remeizu_ril_abi.h"
#include "../hardware/remeizu/remeizu_ril_data.h"
#include "../hardware/remeizu/remeizu_ril_sms.h"

/* Host-test seam declared in remeizu_at_ril.c under REMEIZU_RIL_TESTING */
extern void ril_test_bind(const struct RIL_Env *env, int wfd);
extern void ril_test_unbind(void);
extern int ril_test_last_at(char *out, size_t out_size);
extern void ril_test_feed(const char *text);
extern const RIL_RadioFunctions *ril_test_funcs(void);
extern int ril_pending_count_for_test(void);
extern int on_state_request_test(void);
extern int RIL_RequestApiVersion(void);
extern int rilRequestApiVersion(void);
extern int RIL_getRilApiVersion(void);

/* ============================================================================
 * Mock RIL_Env capture
 * ============================================================================ */
struct captured_rsp {
    int count;
    RIL_Token last_token;
    RIL_Errno last_err;
    size_t last_len;
    uint8_t raw[1024];
    char str_copy[256];
    /* For RIL_Call ** */
    int call_count;
    int call_idx[4];
    int call_state[4];
    int call_ismt[4];
    char call_num[4][64];
    char call_name[4][64];
    /* For RIL_SIM_IO_Response */
    int sim_sw1;
    int sim_sw2;
    char sim_resp[128];
    /* For RIL_Data_Call_Response_v11 */
    int dcr_count;
    int dcr_cid;
    int dcr_active;
    char dcr_ifname[32];
    char dcr_addrs[128];
    char dcr_dns[128];
    /* Unsolicited tracking */
    int unsol_sms_count;
    char unsol_sms_pdu[512];
    int unsol_sr_count;
    char unsol_sr_pdu[512];
    int unsol_ring_count;
    int unsol_ring_was_null;
    int unsol_nitz_count;
    char unsol_nitz[128];
};

static struct captured_rsp g_cap;
static int g_expect_mode; /* 0=raw, 1=str, 2=calls, 3=sim_io, 4=data_list */

static void cap_reset(int mode) {
    memset(&g_cap, 0, sizeof(g_cap));
    g_expect_mode = mode;
}

static void mock_on_complete(RIL_Token t, RIL_Errno e, void *response, size_t responselen) {
    g_cap.count++;
    g_cap.last_token = t;
    g_cap.last_err = e;
    g_cap.last_len = responselen;
    if (response != NULL && responselen > 0) {
        size_t n = (responselen < sizeof(g_cap.raw)) ? responselen : sizeof(g_cap.raw);
        memcpy(g_cap.raw, response, n);
    }
    if (e == RIL_E_SUCCESS && response != NULL) {
        if (g_expect_mode == 1) {
            snprintf(g_cap.str_copy, sizeof(g_cap.str_copy), "%s", (const char *)response);
        } else if (g_expect_mode == 2 && responselen > 0) {
            assert((responselen % sizeof(RIL_Call *)) == 0);
            int n = (int)(responselen / sizeof(RIL_Call *));
            g_cap.call_count = n;
            RIL_Call **ptrs = (RIL_Call **)response;
            for (int i = 0; i < n && i < 4; i++) {
                g_cap.call_idx[i] = ptrs[i]->index;
                g_cap.call_state[i] = ptrs[i]->state;
                g_cap.call_ismt[i] = (int)ptrs[i]->isMT;
                snprintf(g_cap.call_num[i], sizeof(g_cap.call_num[i]), "%s",
                         ptrs[i]->number ? ptrs[i]->number : "");
                snprintf(g_cap.call_name[i], sizeof(g_cap.call_name[i]), "%s",
                         ptrs[i]->name ? ptrs[i]->name : "");
            }
        } else if (g_expect_mode == 3 && responselen == sizeof(RIL_SIM_IO_Response)) {
            const RIL_SIM_IO_Response *sr = (const RIL_SIM_IO_Response *)response;
            g_cap.sim_sw1 = sr->sw1;
            g_cap.sim_sw2 = sr->sw2;
            snprintf(g_cap.sim_resp, sizeof(g_cap.sim_resp), "%s",
                     sr->simResponse ? sr->simResponse : "");
        } else if (g_expect_mode == 4 && responselen > 0) {
            assert((responselen % sizeof(RIL_Data_Call_Response_v11)) == 0);
            g_cap.dcr_count = (int)(responselen / sizeof(RIL_Data_Call_Response_v11));
            const RIL_Data_Call_Response_v11 *d = (const RIL_Data_Call_Response_v11 *)response;
            g_cap.dcr_cid = d[0].cid;
            g_cap.dcr_active = d[0].active;
            snprintf(g_cap.dcr_ifname, sizeof(g_cap.dcr_ifname), "%s",
                     d[0].ifname ? d[0].ifname : "");
            snprintf(g_cap.dcr_addrs, sizeof(g_cap.dcr_addrs), "%s",
                     d[0].addresses ? d[0].addresses : "");
            snprintf(g_cap.dcr_dns, sizeof(g_cap.dcr_dns), "%s",
                     d[0].dnses ? d[0].dnses : "");
        }
    }
}

static void mock_on_unsol(int unsolResponse, const void *data, size_t datalen) {
    if (unsolResponse == RIL_UNSOL_RESPONSE_NEW_SMS && data != NULL && datalen > 0) {
        g_cap.unsol_sms_count++;
        snprintf(g_cap.unsol_sms_pdu, sizeof(g_cap.unsol_sms_pdu), "%s", (const char *)data);
    } else if (unsolResponse == RIL_UNSOL_RESPONSE_NEW_SMS_STATUS_REPORT &&
               data != NULL && datalen > 0) {
        g_cap.unsol_sr_count++;
        snprintf(g_cap.unsol_sr_pdu, sizeof(g_cap.unsol_sr_pdu), "%s", (const char *)data);
    } else if (unsolResponse == RIL_UNSOL_CALL_RING) {
        g_cap.unsol_ring_count++;
        g_cap.unsol_ring_was_null = (data == NULL && datalen == 0);
    } else if (unsolResponse == RIL_UNSOL_NITZ_TIME_RECEIVED && data != NULL && datalen > 0) {
        g_cap.unsol_nitz_count++;
        snprintf(g_cap.unsol_nitz, sizeof(g_cap.unsol_nitz), "%s", (const char *)data);
    }
}

static void mock_timed_cb(void (*callback)(void *param), void *param,
                          const struct timeval *relativeTime) {
    (void)callback; (void)param; (void)relativeTime;
}

static const struct RIL_Env g_mock_env = {
    .OnRequestComplete = mock_on_complete,
    .OnUnsolicitedResponse = mock_on_unsol,
    .RequestTimedCallback = mock_timed_cb,
};

/* ============================================================================
 * Part A: ABI layout & constant verification against AOSP/LOS ril.h
 * ============================================================================ */
static void test_abi_constants_and_layouts(void) {
    assert(RIL_REQUEST_SET_PREFERRED_NETWORK_TYPE == 73);
    assert(RIL_REQUEST_GET_PREFERRED_NETWORK_TYPE == 74);
    assert(RIL_REQUEST_SET_LOCATION_UPDATES == 76);
    assert(RIL_REQUEST_SET_TTY_MODE == 80);
    assert(RIL_REQUEST_QUERY_TTY_MODE == 81);
    assert(RIL_REQUEST_DEVICE_IDENTITY == 98);
    assert(RIL_REQUEST_STK_SEND_ENVELOPE_COMMAND == 69);
    assert(RIL_REQUEST_VOICE_RADIO_TECH == 108);
    assert(RIL_REQUEST_GET_RADIO_CAPABILITY == 130);
    assert(RIL_REQUEST_SET_RADIO_CAPABILITY == 131);
    assert(RIL_REQUEST_GET_ACTIVITY_INFO == 135);
    assert(RIL_UNSOL_UICC_SUBSCRIPTION_STATUS_CHANGED == 1038);
    assert(RIL_UNSOL_SRVCC_STATE_NOTIFY == 1039);
    assert(RIL_UNSOL_MODEM_RESTART == 1047);
    assert(RIL_UNSOL_NETWORK_SCAN_RESULT == 1049);
    assert(RIL_UNSOL_KEEPALIVE_STATUS == 1050);
    assert(RIL_E_NO_RESOURCES == 42);
    assert(RIL_E_SIM_ERR == 43);
    assert(RIL_E_INVALID_ARGUMENTS == 44);
    assert(RIL_E_INVALID_SIM_STATE == 45);
    assert(RIL_E_INVALID_MODEM_STATE == 46);
    assert(RIL_E_INVALID_CALL_ID == 47);
    assert(RIL_E_NETWORK_NOT_READY == 60);
    assert(RIL_E_INVALID_RESPONSE == 66);

    assert(RIL_RequestApiVersion() == 1);
    assert(rilRequestApiVersion() == 1);
    assert(RIL_getRilApiVersion() == 1);
}

/* ============================================================================
 * Part B: AT Engine Parser & URC Edge Cases
 * ============================================================================ */
struct engine_test_ctx {
    int finals;
    enum at_result last_res;
    int responses;
    char last_resp[256];
    int sms_count;
    char last_sms[AT_MAX_PDU_HEX + 1];
    int ussd_count;
    char last_ussd[AT_MAX_USSD_LEN + 1];
};

static void eng_on_resp(void *ctx, int slot, const char *line) {
    struct engine_test_ctx *c = (struct engine_test_ctx *)ctx;
    (void)slot;
    c->responses++;
    snprintf(c->last_resp, sizeof(c->last_resp), "%s", line);
}

static void eng_on_final(void *ctx, int slot, enum at_result res, int err) {
    struct engine_test_ctx *c = (struct engine_test_ctx *)ctx;
    (void)slot; (void)err;
    c->finals++;
    c->last_res = res;
}

static void eng_on_sms(void *ctx, const struct at_sms *sms) {
    struct engine_test_ctx *c = (struct engine_test_ctx *)ctx;
    c->sms_count++;
    snprintf(c->last_sms, sizeof(c->last_sms), "%s", sms->pdu);
}

static void eng_on_ussd(void *ctx, const struct at_ussd *u) {
    struct engine_test_ctx *c = (struct engine_test_ctx *)ctx;
    c->ussd_count++;
    snprintf(c->last_ussd, sizeof(c->last_ussd), "%s", u->text);
}

static void test_at_engine(void) {
    int sv[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);

    struct engine_test_ctx ec;
    memset(&ec, 0, sizeof(ec));
    struct at_callbacks cb = {
        .on_response = eng_on_resp,
        .on_final = eng_on_final,
        .on_sms = eng_on_sms,
        .on_ussd = eng_on_ussd,
        .ctx = &ec,
    };
    struct at_engine *e = remeizu_at_engine_create(sv[0], &cb);
    assert(e != NULL);

    /* Unsolicited 4-field +CREG: 1,"1234","5678",7 (digits-only LAC must NOT be parsed as stat!) */
    remeizu_at_feed_str(e, "+CREG: 1,\"1234\",\"5678\",7\r\n");
    assert(remeizu_at_voice_reg(e)->valid == 1);
    assert(remeizu_at_voice_reg(e)->stat == 1);
    assert(remeizu_at_voice_reg(e)->lac == 0x1234);
    assert(remeizu_at_voice_reg(e)->cid == 0x5678);
    assert(remeizu_at_voice_reg(e)->act == 7);
    assert(remeizu_at_radio_tech(e) == RADIO_TECH_LTE);

    /* Solicited 5-field +CGREG with empty CI field (empty CSV field must NOT shift AcT!) */
    remeizu_at_feed_str(e, "+CGREG: 2,5,\"ABCD\",,3\r\n");
    assert(remeizu_at_data_reg(e)->valid == 1);
    assert(remeizu_at_data_reg(e)->stat == 5);
    assert(remeizu_at_data_reg(e)->lac == 0xABCD);
    assert(remeizu_at_data_reg(e)->act == 3);

    /* +CLCC with unquoted '+' phone number (CSV must NOT eat '+' after field 0!) */
    struct at_call clcc;
    assert(remeizu_at_parse_clcc_line("+CLCC: 1,1,4,0,0,+79161234567,145,\"00410042\"", &clcc) == 0);
    assert(clcc.id == 1 && clcc.dir == 1 && clcc.stat == 4);
    assert(strcmp(clcc.number, "+79161234567") == 0);
    assert(strcmp(clcc.alpha, "AB") == 0);

    /* Numeric operator name "25001" (5 hex chars) must NOT be corrupted as UCS-2! */
    remeizu_at_feed_str(e, "+COPS: 0,0,\"25001\"\r\n");
    assert(strcmp(remeizu_at_operator_state(e)->long_name, "25001") == 0);

    /* UCS-2 with emoji surrogate pair (U+1F600 = D83D DE00) and unpaired surrogate rejection */
    char utf[64];
    size_t n = remeizu_at_ucs2_to_utf8("00480069D83DDE00", utf, sizeof(utf));
    assert(n == 6 && memcmp(utf, "Hi\xF0\x9F\x98\x80", 6) == 0);
    assert(remeizu_at_ucs2_to_utf8("D83D", utf, sizeof(utf)) == 0);
    assert(remeizu_at_ucs2_to_utf8("DC00", utf, sizeof(utf)) == 0);

    /* +CUSD with DCS 8 (UCS-2) */
    remeizu_at_feed_str(e, "+CUSD: 0,\"004F004B\",8\r\n");
    assert(ec.ussd_count == 1 && strcmp(ec.last_ussd, "OK") == 0);

    /* +CSQ out-of-range RSSI returns unknown (0x7FFFFFFF) */
    int dbm = 0, ber = 0;
    assert(remeizu_at_parse_csq("+CSQ: 20,2", &dbm, &ber) == 0 && dbm == -73 && ber == 2);
    assert(remeizu_at_parse_csq("+CSQ: 99,99", &dbm, &ber) == 0 && dbm == 0x7FFFFFFF);
    assert(remeizu_at_parse_csq("+CSQ: 120,99", &dbm, &ber) == 0 && dbm == 0x7FFFFFFF);

    /* +CMT and +CDS arriving WHILE AT+CIMI is in flight must NOT corrupt AT+CIMI response! */
    int slot = remeizu_at_send(e, "AT+CIMI", NULL);
    assert(slot >= 0);
    remeizu_at_feed_str(e, "+CMT: ,20\r\n00040B919761123456F700002211221200000002C834\r\n");
    remeizu_at_feed_str(e, "+CDS: 25\r\n060104912143221122120000002211221200010000\r\n");
    remeizu_at_feed_str(e, "250011234567890\r\nOK\r\n");
    assert(ec.sms_count == 2);
    assert(ec.responses == 1 && strcmp(ec.last_resp, "250011234567890") == 0);
    assert(ec.finals == 1 && ec.last_res == AT_RESULT_OK);

    /* Oversized line (>AT_MAX_LINE) discarded cleanly and next line parses */
    uint8_t huge[AT_MAX_LINE + 64];
    memset(huge, 'X', sizeof(huge) - 2);
    huge[sizeof(huge) - 2] = '\r';
    huge[sizeof(huge) - 1] = '\n';
    assert(remeizu_at_feed(e, huge, sizeof(huge)) == 0);
    remeizu_at_feed_str(e, "+CPIN: READY\r\n");
    assert(remeizu_at_parse_cpin("+CPIN: SIM PIN2") == 5);
    assert(remeizu_at_parse_cpin("+CPIN: SIM PUK2") == 6);
    assert(remeizu_at_parse_cpin("+CME ERROR: 10") == 0);

    /* +CGCONTRDP with MTK dotted mask */
    struct at_pdp pdp;
    assert(remeizu_at_parse_pdp_line(
        "+CGCONTRDP: 1,5,\"internet\",\"10.1.2.3.255.255.255.0\",\"10.1.2.1\",\"8.8.8.8\",\"1.1.1.1\"",
        &pdp) == 0);
    assert(pdp.cid == 1 && strcmp(pdp.local_v4, "10.1.2.3") == 0);
    assert(strcmp(pdp.gw_v4, "10.1.2.1") == 0 && strcmp(pdp.dns1, "8.8.8.8") == 0);

    remeizu_at_engine_destroy(e);
    close(sv[0]);
    close(sv[1]);
}

/* ============================================================================
 * Part C: Modem Session State Machine & Feed-Restart UAF Regression
 * ============================================================================ */
static void *mock_baseband_ok_thread(void *arg) {
    int fd = *(int *)arg;
    char buf[256];
    for (int i = 0; i < 40; i++) {
        ssize_t n = read(fd, buf, sizeof(buf) - 1);
        if (n <= 0) {
            break;
        }
        buf[n] = '\0';
        const char *reply = "\r\nOK\r\n";
        if (strstr(buf, "AT+CPIN?") != NULL) {
            reply = "\r\n+CPIN: READY\r\nOK\r\n";
        } else if (strstr(buf, "AT+CREG?") != NULL) {
            reply = "\r\n+CREG: 3,1,\"1234\",\"5678\",7\r\nOK\r\n";
        } else if (strstr(buf, "AT+CSQ") != NULL) {
            reply = "\r\n+CSQ: 24,0\r\nOK\r\n";
        }
        if (write(fd, reply, strlen(reply)) <= 0) {
            break;
        }
    }
    return NULL;
}

static void test_modem_session_and_uaf(void) {
    /* 1. Full rm_modem_run_init over socketpair */
    int sv[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);
    pthread_t th;
    assert(pthread_create(&th, NULL, mock_baseband_ok_thread, &sv[1]) == 0);

    struct rm_modem_config cfg = {
        .at_path = "/dev/null",
        .data_name = "ccmni0",
        .slot = 0,
        .enable_media_tek_init = 1,
        .apn_default_cid = 1,
    };
    struct rm_modem *m = rm_modem_create(&cfg, NULL);
    assert(m != NULL);
    assert(rm_modem_run_init(m, sv[0], 3000) == 0);
    assert(rm_modem_ready(m) == 1);
    assert(rm_modem_radio_state(m) == RADIO_STATE_ON);
    close(sv[0]);
    close(sv[1]);
    pthread_join(th, NULL);
    rm_modem_destroy(m);

    /* 2. Regression test for UAF when critical init failure triggers
     *    rm_modem_restart_session() INSIDE rm_modem_feed() with trailing bytes! */
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);
    m = rm_modem_create(&cfg, NULL);
    assert(m != NULL);
    /* Start probing manually via rm_modem_run_init with 0ms timeout to enter PROBING,
     * then feed probe OK + 3 critical ATE0Q0V1 ERRORs + trailing bytes in ONE buffer. */
    assert(rm_modem_attach(m, sv[0]) != NULL);
    /* Trigger probe->init->3x ERROR inside single rm_modem_feed call */
    rm_modem_destroy(m);
    m = rm_modem_create(&cfg, NULL);
    assert(m != NULL);
    /* run_init with timeout=1ms queues probe "AT" and returns -1 in PROBING state */
    assert(rm_modem_run_init(m, sv[0], 1) == -1);
    assert(rm_modem_session_state(m) == 1); /* RM_SESSION_PROBING */
    /* One buffer: probe OK -> starts ATE0Q0V1 -> ERROR x3 triggers restart -> trailing text! */
    rm_modem_feed_str(m, "OK\r\nERROR\r\nERROR\r\nERROR\r\n+CREG: 1\r\n");
    assert(rm_modem_session_state(m) == 0); /* RM_SESSION_CLOSED cleanly, NO ASan UAF! */
    rm_modem_destroy(m);
    close(sv[0]);
    close(sv[1]);
}

/* ============================================================================
 * Part D: SMS TPDU Validation (UDHI, TP-SRR, Status Report, Alphanumeric OA)
 * ============================================================================ */
static void test_sms_pdu(void) {
    struct ril_sms_result r;

    /* 1. SMS-SUBMIT with TP-SRR=0x20 (FO=0x31: MTI=1 | VPF=rel | SRR=1) */
    const char *submit_srr = "31050B919761123456F70000A704C8329BFD06";
    assert(ril_sms_is_submit(submit_srr) == 1);
    assert(ril_sms_tp_length(submit_srr) == 19);

    /* 2. SMS-SUBMIT with SMSC prefix (00) + UDHI (FO=0x51) + 7-bit concatenated UDH (6 bytes + text):
     *    UDHL=5 (IEI=00 IEDL=03 ref=12 max=02 seq=01) -> 6 UDH octets = 7 septets (with 1 fill bit),
     *    plus "Hi" (2 septets) => UDL=9 septets -> ceil(9*7/8) = 8 octets total UD! */
    const char *submit_udhi = "005101049121430000A7090500031202019065";
    assert(ril_sms_is_submit(submit_udhi) == 1);
    assert(ril_sms_tp_length(submit_udhi) == 18); /* 19 total - 1 SMSC byte */

    /* 3. SMS-DELIVER with UDHI (FO=0x44) and UCS-2 (DCS=0x08), UDL=10 (UDHL=5 + 4 bytes UCS2) */
    const char *deliver_udhi_ucs2 =
        "44049121430008221122120000000A05000312020100410042";
    assert(ril_sms_parse_tpdu(deliver_udhi_ucs2, &r) == 0);
    assert(r.mti == 0 && r.has_status_report == 0);

    /* 4. SMS-DELIVER with UDHI where UDHL exceeds ud_octets MUST fail */
    const char *bad_udhl =
        "44049121430008221122120000000405000312";
    assert(ril_sms_parse_tpdu(bad_udhl, &r) == -1);

    /* 5. SMS-STATUS-REPORT (MTI=2, FO=0x06) */
    const char *status_rep = "060104912143221122120000002211221200010000";
    assert(ril_sms_is_submit(status_rep) == 0);
    assert(ril_sms_parse_status_report(status_rep, &r) == 0);
    assert(r.has_status_report == 1 && r.mti == 2);

    /* 6. Alphanumeric sender (TON=0xD0 -> (ton&0x70)==0x50): "Test" in 7-bit packed = D4 F2 9C 0E,
     *    4 chars = 28 bits = 7 semi-octets (OA-LEN = 0x07) */
    const char *deliver_alpha =
        "0407D0D4F29C0E00002211221200000002C834";
    assert(ril_sms_parse_tpdu(deliver_alpha, &r) == 0);
    char sender[64];
    assert(ril_sms_deliver_sender(deliver_alpha, strlen(deliver_alpha) / 2,
                                  sender, sizeof(sender)) == 0);
    assert(strcmp(sender, "Test") == 0);

    /* 7. Numeric international sender with odd length (OA-LEN=0x0B -> 11 digits) */
    const char *deliver_num =
        "00040B919761123456F700002211221200000002C834";
    assert(ril_sms_deliver_sender(deliver_num, strlen(deliver_num) / 2,
                                  sender, sizeof(sender)) == 0);
    assert(strcmp(sender, "+79162143657") == 0);

    /* 8. Oversized octets arg (buffer overread guard) rejected */
    assert(ril_sms_deliver_sender(deliver_num, 500, sender, sizeof(sender)) == -1);
}

/* ============================================================================
 * Part E: RIL End-to-End Dispatch, Marshalling & Thread Safety
 * ============================================================================ */
static void drain_fd(int fd) {
    char tmp[1024];
    while (recv(fd, tmp, sizeof(tmp), MSG_DONTWAIT) > 0) {
    }
}

static void test_ril_end_to_end(void) {
    int sv[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);

    ril_test_bind(&g_mock_env, sv[0]);
    const RIL_RadioFunctions *fn = ril_test_funcs();
    assert(fn != NULL && fn->version == RIL_VERSION);
    assert(fn->onStateRequest() == RADIO_STATE_ON);
    assert(fn->supports(RIL_REQUEST_GET_ACTIVITY_INFO) == 0);
    assert(fn->supports(RIL_REQUEST_SET_PREFERRED_NETWORK_TYPE) == 1);

    char cmd[256];

    /* 1. GET_IMSI: direct "const char *" response (NOT char **) */
    cap_reset(1);
    fn->onRequest(RIL_REQUEST_GET_IMSI, NULL, 0, (RIL_Token)0x101);
    assert(ril_test_last_at(cmd, sizeof(cmd)) == 0 && strcmp(cmd, "AT+CIMI") == 0);
    ril_test_feed("250019876543210\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(strcmp(g_cap.str_copy, "250019876543210") == 0);
    assert(g_cap.last_len == strlen("250019876543210") + 1);
    drain_fd(sv[1]);

    /* 2. GET_SMSC_ADDRESS: direct "const char *" response */
    cap_reset(1);
    fn->onRequest(RIL_REQUEST_GET_SMSC_ADDRESS, NULL, 0, (RIL_Token)0x102);
    ril_test_feed("+CSCA: \"+79168999100\",145\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(strcmp(g_cap.str_copy, "+79168999100") == 0);
    drain_fd(sv[1]);

    /* 3. GET_CURRENT_CALLS: RIL_Call ** (array of pointers to 64-byte RIL_Call) */
    cap_reset(2);
    fn->onRequest(RIL_REQUEST_GET_CURRENT_CALLS, NULL, 0, (RIL_Token)0x103);
    ril_test_feed("+CLCC: 1,0,0,0,0,\"+79161112233\",145,\"Alice\"\r\n"
                  "+CLCC: 2,1,4,0,0,\"+79164445566\",145,\"Bob\"\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(g_cap.call_count == 2);
    assert(g_cap.call_idx[0] == 1 && g_cap.call_state[0] == RIL_CALL_ACTIVE && g_cap.call_ismt[0] == 0);
    assert(strcmp(g_cap.call_num[0], "+79161112233") == 0);
    assert(g_cap.call_idx[1] == 2 && g_cap.call_state[1] == RIL_CALL_INCOMING && g_cap.call_ismt[1] == 1);
    assert(strcmp(g_cap.call_name[1], "Bob") == 0);
    drain_fd(sv[1]);

    /* 4. SIGNAL_STRENGTH: 56-byte RIL_SignalStrength_v10 with positive LTE RSRP/RSRQ */
    cap_reset(0);
    ril_test_feed("+CEREG: 2,1,\"1111\",\"2222\",7\r\n");
    fn->onRequest(RIL_REQUEST_SIGNAL_STRENGTH, NULL, 0, (RIL_Token)0x104);
    ril_test_feed("+ECSQ: 22,0,-95,-10,150\r\n+CSQ: 22,0\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(g_cap.last_len == sizeof(RIL_SignalStrength_v10));
    RIL_SignalStrength_v10 ss;
    memcpy(&ss, g_cap.raw, sizeof(ss));
    assert(ss.LTE_SignalStrength.rsrp == 95);
    assert(ss.LTE_SignalStrength.rsrq == 10);
    assert(ss.LTE_SignalStrength.rssnr == 150);
    assert(ss.TD_SCDMA_SignalStrength.rscp == 0x7FFFFFFF);
    drain_fd(sv[1]);

    /* 5. SEND_SMS with standard AOSP const char *[2] AND TP-SRR=0x20 PDU */
    cap_reset(0);
    char *sms_args[2] = { NULL, "31050B919761123456F70000A704C8329BFD06" };
    fn->onRequest(RIL_REQUEST_SEND_SMS, sms_args, sizeof(sms_args), (RIL_Token)0x105);
    assert(ril_test_last_at(cmd, sizeof(cmd)) == 0 && strcmp(cmd, "AT+CMGS=19") == 0);
    ril_test_feed("+CMGS: 42\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    RIL_SMS_Response_t sms_rsp;
    memcpy(&sms_rsp, g_cap.raw, sizeof(sms_rsp));
    assert(sms_rsp.messageRef == 42);
    drain_fd(sv[1]);

    /* 6. Unsolicited SMS (+CMT), Status Report (+CDS), CALL_RING (NULL/0), NITZ (const char *) */
    cap_reset(0);
    ril_test_feed("+CMT: ,21\r\n00040B919761123456F700002211221200000002C834\r\n");
    assert(g_cap.unsol_sms_count == 1);
    assert(strcmp(g_cap.unsol_sms_pdu, "00040B919761123456F700002211221200000002C834") == 0);

    ril_test_feed("+CDS: 21\r\n060104912143221122120000002211221200010000\r\n");
    assert(g_cap.unsol_sr_count == 1);

    ril_test_feed("RING\r\n");
    assert(g_cap.unsol_ring_count == 1 && g_cap.unsol_ring_was_null == 1);

    ril_test_feed("+CTZE: +12,0,\"26/12/20,01:30:00\"\r\n");
    assert(g_cap.unsol_nitz_count == 1 && strstr(g_cap.unsol_nitz, "26/12/20") != NULL);

    /* 7. DATA_CALL_LIST when empty -> RIL_E_SUCCESS, NULL, 0 */
    cap_reset(4);
    fn->onRequest(RIL_REQUEST_DATA_CALL_LIST, NULL, 0, (RIL_Token)0x106);
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS && g_cap.last_len == 0);

    /* 8. SETUP_DATA_CALL with AOSP const char *[7] + multi-CID +CGACT? check */
    cap_reset(4);
    char *dc_args[7] = { "14", "2", "internet.mts.ru", "", "", "0", "IP" };
    fn->onRequest(RIL_REQUEST_SETUP_DATA_CALL, dc_args, sizeof(dc_args), (RIL_Token)0x107);
    assert(ril_test_last_at(cmd, sizeof(cmd)) == 0);
    assert(strstr(cmd, "AT+CGDCONT=2,\"IP\",\"internet.mts.ru\"") != NULL);
    /* CID 1 is inactive, CID 2 is active -> must succeed for CID 2! */
    ril_test_feed("+CGACT: 1,0\r\n+CGACT: 2,1\r\n"
                  "+CGPADDR: 2,\"10.20.30.40\"\r\n"
                  "+CGCONTRDP: 2,5,\"internet.mts.ru\",\"10.20.30.40/24\",\"10.20.30.1\",\"8.8.8.8\"\r\n"
                  "OK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(g_cap.last_len == sizeof(RIL_Data_Call_Response_v11));
    assert(g_cap.dcr_count == 1 && g_cap.dcr_cid == 2 && g_cap.dcr_active == 2);
    assert(strstr(g_cap.dcr_addrs, "10.20.30.40") != NULL);
    assert(strstr(g_cap.dcr_dns, "8.8.8.8") != NULL);
    drain_fd(sv[1]);

    /* 9. DEACTIVATE_DATA_CALL with NULL reason must NOT segfault */
    cap_reset(0);
    char *deact[2] = { "2", NULL };
    fn->onRequest(RIL_REQUEST_DEACTIVATE_DATA_CALL, deact, sizeof(deact), (RIL_Token)0x108);
    ril_test_feed("OK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    drain_fd(sv[1]);

    /* 10. ENTER_SIM_PUK sends BOTH puk and newPin */
    cap_reset(0);
    char *puk[2] = { "12345678", "1234" };
    fn->onRequest(RIL_REQUEST_ENTER_SIM_PUK, puk, sizeof(puk), (RIL_Token)0x109);
    assert(ril_test_last_at(cmd, sizeof(cmd)) == 0 && strcmp(cmd, "AT+CPIN=\"12345678\",\"1234\"") == 0);
    ril_test_feed("OK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    drain_fd(sv[1]);

    /* 11. QUERY_CALL_WAITING returns int[2] */
    cap_reset(0);
    fn->onRequest(RIL_REQUEST_QUERY_CALL_WAITING, NULL, 0, (RIL_Token)0x10A);
    ril_test_feed("+CCWA: 1,1\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS && g_cap.last_len == 2 * sizeof(int));
    int cw[2] = { 0, 0 };
    memcpy(cw, g_cap.raw, sizeof(cw));
    assert(cw[0] == 1 && cw[1] == 1);
    drain_fd(sv[1]);

    /* 12. SIM_TRANSMIT_APDU_BASIC returns RIL_SIM_IO_Response (sw1, sw2, simResponse) */
    cap_reset(3);
    RIL_SIM_APDU apdu = { .sessionid = 0, .cla = 0x00, .instruction = 0xA4, .p1 = 0x04, .p2 = 0x00, .p3 = 0, .data = NULL };
    fn->onRequest(RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC, &apdu, sizeof(apdu), (RIL_Token)0x10B);
    ril_test_feed("+CSIM: 8,\"AABB9000\"\r\nOK\r\n");
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_SUCCESS);
    assert(g_cap.sim_sw1 == 0x90 && g_cap.sim_sw2 == 0x00 && strcmp(g_cap.sim_resp, "AABB") == 0);
    drain_fd(sv[1]);

    /* 13. AT injection rejected on SETUP_DATA_CALL, ENTER_SIM_PIN, SIM_IO, SET_FACILITY_LOCK */
    cap_reset(0);
    char *evil_dc[7] = { "14", "1", "bad\";ATD999;", "", "", "0", "IP" };
    fn->onRequest(RIL_REQUEST_SETUP_DATA_CALL, evil_dc, sizeof(evil_dc), (RIL_Token)0x10C);
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_INVALID_ARGUMENTS);

    cap_reset(0);
    char *evil_pin[1] = { "12\"34" };
    fn->onRequest(RIL_REQUEST_ENTER_SIM_PIN, evil_pin, sizeof(evil_pin), (RIL_Token)0x10D);
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_INVALID_ARGUMENTS);

    cap_reset(0);
    RIL_SIM_IO_v6 evil_io = { .command = 176, .fileid = 0x2FE2, .path = "3F00\";ATD1;", .p1 = 0, .p2 = 0, .p3 = 10 };
    fn->onRequest(RIL_REQUEST_SIM_IO, &evil_io, sizeof(evil_io), (RIL_Token)0x10E);
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_INVALID_ARGUMENTS);

    /* 14. GET_ACTIVITY_INFO honestly returns RIL_E_REQUEST_NOT_SUPPORTED */
    cap_reset(0);
    fn->onRequest(RIL_REQUEST_GET_ACTIVITY_INFO, NULL, 0, (RIL_Token)0x10F);
    assert(g_cap.count == 1 && g_cap.last_err == RIL_E_REQUEST_NOT_SUPPORTED);

    assert(ril_pending_count_for_test() == 0);
    ril_test_unbind();
    close(sv[0]);
    close(sv[1]);
}

int main(void) {
    test_abi_constants_and_layouts();
    test_at_engine();
    test_modem_session_and_uaf();
    test_sms_pdu();
    test_ril_end_to_end();
    puts("PASS libremeizu_at_ril ABI, AT engine, modem, SMS, data & RIL tests");
    return 0;
}
