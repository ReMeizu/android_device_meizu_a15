/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ril_abi.h - Minimal, self-contained description of the Android
 * Radio Interface Layer vendor ABI that remeizu_at_ril.c implements.
 *
 * Only the pieces this RIL actually needs are declared. Values are taken from
 * hardware/ril/include/telephony/ril.h (RIL_VERSION 12 family) and are kept
 * here so the RIL library and the host tests compile without the AOSP tree.
 *
 * IMPORTANT: the request/unsolicited numbers below are ABI. Never renumber
 * them; they are what libril sends across the function pointer table.
 */
#ifndef REMEIZU_RIL_ABI_H
#define REMEIZU_RIL_ABI_H

#include <stddef.h>
#include <stdint.h>
#include <sys/time.h>

#define REMEIZU_RIL_VERSION 12
#define RIL_VERSION 12

typedef void *RIL_Token;

typedef enum {
    RIL_E_SUCCESS = 0,
    RIL_E_RADIO_NOT_AVAILABLE = 1,
    RIL_E_GENERIC_FAILURE = 2,
    RIL_E_PASSWORD_INCORRECT = 3,
    RIL_E_SIM_PIN2 = 4,
    RIL_E_SIM_PUK2 = 5,
    RIL_E_SIM_PUK = 5,
    RIL_E_REQUEST_NOT_SUPPORTED = 6,
    RIL_E_CANCELLED = 7,
    RIL_E_OP_NOT_ALLOWED_DURING_VOICE_CALL = 8,
    RIL_E_OP_NOT_ALLOWED_BEFORE_REG_TO_NW = 9,
    RIL_E_SMS_SEND_FAIL_RETRY = 10,
    RIL_E_SIM_ABSENT = 11,
    RIL_E_SUBSCRIPTION_NOT_AVAILABLE = 12,
    RIL_E_MODE_NOT_SUPPORTED = 13,
    RIL_E_FDN_CHECK_FAILURE = 14,
    RIL_E_ILLEGAL_SIM_OR_ME = 15,
    RIL_E_MISSING_RESOURCE = 16,
    RIL_E_NO_SUCH_ELEMENT = 17,
    RIL_E_DIAL_MODIFIED_TO_USSD = 18,
    RIL_E_DIAL_MODIFIED_TO_SS = 19,
    RIL_E_DIAL_MODIFIED_TO_DIAL = 20,
    RIL_E_USSD_MODIFIED_TO_DIAL = 21,
    RIL_E_USSD_MODIFIED_TO_SS = 22,
    RIL_E_USSD_MODIFIED_TO_USSD = 23,
    RIL_E_SS_MODIFIED_TO_DIAL = 24,
    RIL_E_SS_MODIFIED_TO_USSD = 25,
    RIL_E_SUBSCRIPTION_NOT_SUPPORTED = 26,
    RIL_E_SS_MODIFIED_TO_SS = 27,
    RIL_E_LCE_NOT_SUPPORTED = 36,
    RIL_E_NO_MEMORY = 37,
    RIL_E_INTERNAL_ERR = 38,
    RIL_E_SYSTEM_ERR = 39,
    RIL_E_MODEM_ERR = 40,
    RIL_E_INVALID_STATE = 41,
    RIL_E_NO_RESOURCES = 42,
    RIL_E_SIM_ERR = 43,
    RIL_E_SIM_FAILURE = 43,
    RIL_E_INVALID_ARGUMENTS = 44,
    RIL_E_INVALID_SIM_STATE = 45,
    RIL_E_SIM_PIN_REQUIRED = 45,
    RIL_E_SIM_PUK_REQUIRED = 45,
    RIL_E_INVALID_MODEM_STATE = 46,
    RIL_E_INVALID_CALL_ID = 47,
    RIL_E_NO_SMS_TO_ACK = 48,
    RIL_E_NETWORK_ERR = 49,
    RIL_E_REQUEST_RATE_LIMITED = 50,
    RIL_E_SIM_BUSY = 51,
    RIL_E_SIM_FULL = 52,
    RIL_E_NETWORK_REJECT = 53,
    RIL_E_OPERATION_NOT_ALLOWED = 54,
    RIL_E_EMPTY_RECORD = 55,
    RIL_E_INVALID_SMS_FORMAT = 56,
    RIL_E_ENCODING_ERR = 57,
    RIL_E_INVALID_SMSC_ADDRESS = 58,
    RIL_E_NO_SUCH_ENTRY = 59,
    RIL_E_NETWORK_NOT_READY = 60,
    RIL_E_MODEM_NOT_READY = 60,
    RIL_E_NOT_PROVISIONED = 61,
    RIL_E_NO_SUBSCRIPTION = 62,
    RIL_E_NO_SUCH_SUBSCRIPTION = 62,
    RIL_E_NO_NETWORK_FOUND = 63,
    RIL_E_DEVICE_IN_USE = 64,
    RIL_E_ABORTED = 65,
    RIL_E_INVALID_RESPONSE = 66,
    RIL_E_SIM_WRONG = 43,
    /* Internal, not part of the ABI: this RIL synthesises a timeout when a
     * modem command does not finish. Mapped before crossing the binder link. */
    RIL_E_TIMEOUT = 200,
} RIL_Errno;

typedef enum {
    RADIO_STATE_OFF = 0,
    RADIO_STATE_UNAVAILABLE = 1,
    RADIO_STATE_ON = 10,
} RIL_RadioState;

/* ---- Requests ---- */
#define RIL_REQUEST_GET_SIM_STATUS 1
#define RIL_REQUEST_ENTER_SIM_PIN 2
#define RIL_REQUEST_ENTER_SIM_PUK 3
#define RIL_REQUEST_ENTER_SIM_PIN2 4
#define RIL_REQUEST_ENTER_SIM_PUK2 5
#define RIL_REQUEST_GET_CURRENT_CALLS 9
#define RIL_REQUEST_DIAL 10
#define RIL_REQUEST_GET_IMSI 11
#define RIL_REQUEST_HANGUP 12
#define RIL_REQUEST_HANGUP_WAITING_OR_BACKGROUND 13
#define RIL_REQUEST_HANGUP_FOREGROUND_RESUME_BACKGROUND 14
#define RIL_REQUEST_SWITCH_WAITING_OR_HOLDING_AND_ACTIVE 15
#define RIL_REQUEST_SIGNAL_STRENGTH 19
#define RIL_REQUEST_VOICE_REGISTRATION_STATE 20
#define RIL_REQUEST_DATA_REGISTRATION_STATE 21
#define RIL_REQUEST_OPERATOR 22
#define RIL_REQUEST_RADIO_POWER 23
#define RIL_REQUEST_DTMF 24
#define RIL_REQUEST_SEND_SMS 25
#define RIL_REQUEST_SEND_SMS_EXPECT_MORE 26
#define RIL_REQUEST_SETUP_DATA_CALL 27
#define RIL_REQUEST_SIM_IO 28
#define RIL_REQUEST_SEND_USSD 29
#define RIL_REQUEST_CANCEL_USSD 30
#define RIL_REQUEST_GET_CLIR 31
#define RIL_REQUEST_SET_CLIR 32
#define RIL_REQUEST_QUERY_CALL_FORWARD_STATUS 33
#define RIL_REQUEST_SET_CALL_FORWARD 34
#define RIL_REQUEST_QUERY_CALL_WAITING 35
#define RIL_REQUEST_SET_CALL_WAITING 36
#define RIL_REQUEST_SMS_ACKNOWLEDGE 37
#define RIL_REQUEST_GET_IMEI 38
#define RIL_REQUEST_GET_IMEISV 39
#define RIL_REQUEST_ANSWER 40
#define RIL_REQUEST_DEACTIVATE_DATA_CALL 41
#define RIL_REQUEST_QUERY_FACILITY_LOCK 42
#define RIL_REQUEST_SET_FACILITY_LOCK 43
#define RIL_REQUEST_CHANGE_BARRING_PASSWORD 44
#define RIL_REQUEST_ENTER_NETWORK_DEPERSONALIZATION 8
#define RIL_REQUEST_SEND_SMS_EXPECT_MORE_INTERNAL 26
#define RIL_REQUEST_QUERY_NETWORK_SELECTION_MODE 45
#define RIL_REQUEST_SET_NETWORK_SELECTION_AUTOMATIC 46
#define RIL_REQUEST_SET_NETWORK_SELECTION_MANUAL 47
#define RIL_REQUEST_QUERY_AVAILABLE_NETWORKS 48
#define RIL_REQUEST_DTMF_START 49
#define RIL_REQUEST_DTMF_STOP 50
#define RIL_REQUEST_BASEBAND_VERSION 51
#define RIL_REQUEST_SEPARATE_CONNECTION 52
#define RIL_REQUEST_SET_MUTE 53
#define RIL_REQUEST_GET_MUTE 54
#define RIL_REQUEST_QUERY_CLIP 55
#define RIL_REQUEST_SCREEN_STATE 61
#define RIL_REQUEST_LAST_DATA_CALL_FAIL_CAUSE 56
#define RIL_REQUEST_DATA_CALL_LIST 57
#define RIL_REQUEST_STK_SEND_ENVELOPE_COMMAND 69
#define RIL_REQUEST_SET_PREFERRED_NETWORK_TYPE 73
#define RIL_REQUEST_GET_PREFERRED_NETWORK_TYPE 74
#define RIL_REQUEST_GET_NEIGHBORING_CELL_IDS 75
#define RIL_REQUEST_SET_LOCATION_UPDATES 76
#define RIL_REQUEST_CDMA_SET_SUBSCRIPTION_SOURCE 77
#define RIL_REQUEST_CDMA_SET_ROAMING_PREFERENCE 78
#define RIL_REQUEST_CDMA_QUERY_ROAMING_PREFERENCE 79
#define RIL_REQUEST_SET_TTY_MODE 80
#define RIL_REQUEST_QUERY_TTY_MODE 81
#define RIL_REQUEST_CDMA_BURST_DTMF 85
#define RIL_REQUEST_CDMA_SEND_SMS 87
#define RIL_REQUEST_CDMA_SMS_ACKNOWLEDGE 88
#define RIL_REQUEST_GSM_GET_BROADCAST_SMS_CONFIG 89
#define RIL_REQUEST_GSM_SET_BROADCAST_SMS_CONFIG 90
#define RIL_REQUEST_GSM_SMS_BROADCAST_ACTIVATION 91
#define RIL_REQUEST_CDMA_GET_BROADCAST_SMS_CONFIG 92
#define RIL_REQUEST_CDMA_SET_BROADCAST_SMS_CONFIG 93
#define RIL_REQUEST_CDMA_SMS_BROADCAST_ACTIVATION 94
#define RIL_REQUEST_CDMA_SUBSCRIPTION 95
#define RIL_REQUEST_CDMA_WRITE_SMS_TO_RUIM 96
#define RIL_REQUEST_CDMA_DELETE_SMS_ON_RUIM 97
#define RIL_REQUEST_DEVICE_IDENTITY 98
#define RIL_REQUEST_EXIT_EMERGENCY_CALLBACK_MODE 99
#define RIL_REQUEST_GET_SMSC_ADDRESS 100
#define RIL_REQUEST_SET_SMSC_ADDRESS 101
#define RIL_REQUEST_REPORT_SMS_MEMORY_STATUS 102
#define RIL_REQUEST_REPORT_STK_SERVICE_IS_RUNNING 103
#define RIL_REQUEST_CDMA_GET_SUBSCRIPTION_SOURCE 104
#define RIL_REQUEST_ISIM_AUTHENTICATION 105
#define RIL_REQUEST_ACKNOWLEDGE_INCOMING_GSM_SMS_WITH_PDU 106
#define RIL_REQUEST_VOICE_RADIO_TECH 108
#define RIL_REQUEST_GET_VOICE_RADIO_TECH 108
#define RIL_REQUEST_SET_INITIAL_ATTACH_APN 111
#define RIL_REQUEST_IMS_REGISTRATION_STATE 112
#define RIL_REQUEST_IMS_SEND_SMS 113
#define RIL_REQUEST_SIM_TRANSMIT_APDU_BASIC 114
#define RIL_REQUEST_SIM_OPEN_CHANNEL 115
#define RIL_REQUEST_SIM_CLOSE_CHANNEL 116
#define RIL_REQUEST_SIM_TRANSMIT_APDU_CHANNEL 117
#define RIL_REQUEST_NV_READ_ITEM 118
#define RIL_REQUEST_NV_WRITE_ITEM 119
#define RIL_REQUEST_NV_WRITE_CDMA_PRL 120
#define RIL_REQUEST_NV_RESET_CONFIG 121
#define RIL_REQUEST_SET_UICC_SUBSCRIPTION 122
#define RIL_REQUEST_ALLOW_DATA 123
#define RIL_REQUEST_GET_HARDWARE_CONFIG 124
#define RIL_REQUEST_SIM_AUTHENTICATION 125
#define RIL_REQUEST_GET_DC_RT_INFO 126
#define RIL_REQUEST_SET_DC_RT_INFO_RATE 127
#define RIL_REQUEST_SET_DATA_PROFILE 128
#define RIL_REQUEST_SHUTDOWN 129
#define RIL_REQUEST_GET_RADIO_CAPABILITY 130
#define RIL_REQUEST_SET_RADIO_CAPABILITY 131
#define RIL_REQUEST_GET_ACTIVITY_INFO 135
#define RIL_REQUEST_SET_CARRIER_RESTRICTIONS 136
#define RIL_REQUEST_SEND_DEVICE_STATE 138
#define RIL_REQUEST_SET_UNSOLICITED_RESPONSE_FILTER 139
#define RIL_REQUEST_SET_CARRIER_INFO_IMSI_ENCRYPTION 141
#define RIL_REQUEST_START_NETWORK_SCAN 142
#define RIL_REQUEST_STOP_NETWORK_SCAN 143
#define RIL_REQUEST_START_KEEPALIVE 144
#define RIL_REQUEST_STOP_KEEPALIVE 145

/* ---- Unsolicited responses ---- */
#define RIL_UNSOL_RESPONSE_RADIO_STATE_CHANGED 1000
#define RIL_UNSOL_RESPONSE_CALL_STATE_CHANGED 1001
#define RIL_UNSOL_RESPONSE_VOICE_NETWORK_STATE_CHANGED 1002
#define RIL_UNSOL_RESPONSE_NEW_SMS 1003
#define RIL_UNSOL_RESPONSE_NEW_SMS_STATUS_REPORT 1004
#define RIL_UNSOL_RESPONSE_NEW_SMS_ON_SIM 1005
#define RIL_UNSOL_ON_USSD 1006
#define RIL_UNSOL_ON_USSD_REQUEST 1007
#define RIL_UNSOL_NITZ_TIME_RECEIVED 1008
#define RIL_UNSOL_SIGNAL_STRENGTH 1009
#define RIL_UNSOL_DATA_CALL_LIST_CHANGED 1010
#define RIL_UNSOL_SUPP_SVC_NOTIFICATION 1011
#define RIL_UNSOL_STK_SESSION_END 1012
#define RIL_UNSOL_STK_PROACTIVE_COMMAND 1013
#define RIL_UNSOL_STK_EVENT_NOTIFY 1014
#define RIL_UNSOL_STK_CALL_SETUP 1015
#define RIL_UNSOL_SIM_SMS_STORAGE_FULL 1016
#define RIL_UNSOL_SIM_REFRESH 1017
#define RIL_UNSOL_CALL_RING 1018
#define RIL_UNSOL_RESPONSE_SIM_STATUS_CHANGED 1019
#define RIL_UNSOL_RESPONSE_CDMA_NEW_SMS 1020
#define RIL_UNSOL_RESPONSE_NEW_BROADCAST_SMS 1021
#define RIL_UNSOL_CDMA_RUIM_SMS_STORAGE_FULL 1022
#define RIL_UNSOL_RESTRICTED_STATE_CHANGED 1023
#define RIL_UNSOL_ENTER_EMERGENCY_CALLBACK_MODE 1024
#define RIL_UNSOL_CDMA_CALL_WAITING 1025
#define RIL_UNSOL_CDMA_OTA_PROVISION_STATUS 1026
#define RIL_UNSOL_CDMA_INFO_REC 1027
#define RIL_UNSOL_OEM_HOOK_RAW 1028
#define RIL_UNSOL_RINGBACK_TONE 1029
#define RIL_UNSOL_RESEND_INCALL_MUTE 1030
#define RIL_UNSOL_CDMA_SUBSCRIPTION_SOURCE_CHANGED 1031
#define RIL_UNSOL_CDMA_PRL_CHANGED 1032
#define RIL_UNSOL_EXIT_EMERGENCY_CALLBACK_MODE 1033
#define RIL_UNSOL_RIL_CONNECTED 1034
#define RIL_UNSOL_VOICE_RADIO_TECH_CHANGED 1035
#define RIL_UNSOL_CELL_INFO_LIST 1036
#define RIL_UNSOL_RESPONSE_IMS_NETWORK_STATE_CHANGED 1037
#define RIL_UNSOL_UICC_SUBSCRIPTION_STATUS_CHANGED 1038
#define RIL_UNSOL_SRVCC_STATE_NOTIFY 1039
#define RIL_UNSOL_HARDWARE_CONFIG_CHANGED 1040
#define RIL_UNSOL_MODEM_RESTART 1047
#define RIL_UNSOL_NETWORK_SCAN_RESULT 1049
#define RIL_UNSOL_KEEPALIVE_STATUS 1050

/* Responses use NULL for "no value" in RIL string arrays. */
#define RIL_SIM_ABSENT 0
#define RIL_SIM_PIN_REQUIRED 1
#define RIL_SIM_PUK_REQUIRED 2
#define RIL_SIM_PIN2_REQUIRED 5
#define RIL_SIM_PUK2_REQUIRED 6
#define RIL_SIM_NETWORK_LOCKED 7
#define RIL_SIM_READY 10

#define RIL_APPTYPE_UNKNOWN 0
#define RIL_APPTYPE_SIM 1
#define RIL_APPTYPE_USIM 2
#define RIL_APPTYPE_RUIM 3
#define RIL_APPTYPE_CSIM 4
#define RIL_APPTYPE_ISIM 5

#define RIL_CARD_PRESENT 1
#define RIL_CARDSTATE_ABSENT 0
#define RIL_CARDSTATE_PRESENT 1

#define RIL_RESTRICTED_STATE_NONE 0x00
#define RIL_RESTRICTED_STATE_CS_EMERGENCY 0x01
#define RIL_RESTRICTED_STATE_CS_NORMAL 0x02
#define RIL_RESTRICTED_STATE_CS_ALL 0x04
#define RIL_RESTRICTED_STATE_PS_ALL 0x10

#define RIL_CLIR_SUPPRESSION 2
#define RIL_CLIR_INVOCATION 1

/* RIL_Call.state values (TS 27.007 AT+CLCC <stat>) */
enum {
    RIL_CALL_ACTIVE = 0,
    RIL_CALL_HOLDING = 1,
    RIL_CALL_DIALING = 2,
    RIL_CALL_ALERTING = 3,
    RIL_CALL_INCOMING = 4,
    RIL_CALL_WAITING = 5,
};

struct RIL_Env {
    void (*OnRequestComplete)(RIL_Token t, RIL_Errno e, void *response, size_t responselen);
    void (*OnUnsolicitedResponse)(int unsolResponse, const void *data, size_t datalen);
    void (*RequestTimedCallback)(void (*callback)(void *param), void *param,
                                 const struct timeval *relativeTime);
};

typedef struct {
    int version;
    void (*onRequest)(int request, void *data, size_t datalen, RIL_Token t);
    RIL_RadioState (*onStateRequest)(void);
    int (*supports)(int requestCode);
    void (*onCancel)(RIL_Token t);
    const char *(*getVersion)(void);
} RIL_RadioFunctions;

typedef struct {
    char *aidPtr; /* hex string, optional */
} RIL_SIM_APDU_OpenChannel;

typedef struct {
    int sessionId;
} RIL_SIM_APDU_CloseChannel;

typedef struct {
    int sessionId;
    int p1;
    int p2;
    int p3;
    char *data; /* hex string, optional */
} RIL_SIM_APDU_Transmit;

typedef struct {
    int p2;     /* pin2 flag */
    char *aid;  /* ICC application id */
} RIL_SimAPDU_OpenChannelExt;

/* RIL_SIM_APDU: sessionid, cla, instruction, p1, p2, p3, data. */
typedef struct {
    int sessionid;
    int cla;
    int instruction;
    int p1;
    int p2;
    int p3;
    char *data;
} RIL_SIM_APDU;

/* SIM_IO request, RIL v6. */
typedef struct RIL_SIM_IO_v6 {
    int command;
    int fileid;
    char *path;  /* "pathid" hex, always provided by the framework */
    int p1;
    int p2;
    int p3;
    char *data;  /* may be NULL */
    char *pin2;  /* may be NULL */
    char *aidPtr;/* may be NULL */
} RIL_SIM_IO_v6;
#define RIL_SIM_IO_Request RIL_SIM_IO_v6

struct RIL_SIM_IO_Response {
    int sw1;
    int sw2;
    char *simResponse;
};
typedef struct RIL_SIM_IO_Response RIL_SIM_IO_Response;

/* --- response structures (RIL v12, hardware/ril/include/telephony/ril.h) ---
 *
 * The framework interprets the response buffer as these exact C layouts, so
 * field order and types are ABI. They are reproduced here verbatim in size
 * and alignment so the RIL can be built and tested outside the AOSP tree.
 */

struct RIL_UUS_Info {
    int uusType;    /* RIL_UUS_TYPE1_IMPLICIT ... */
    int uusDcs;     /* RIL_UUS_DCS_*              */
    int uusLength;  /* Length of UUS Data         */
    char *uusData;  /* UUS Data                   */
};

struct RIL_Dial {
    char *address;
    int clir; /* 0=default, 1=invoke, 2=suppress, see RIL_CLIR_* */
    struct RIL_UUS_Info *uusInfo;
};

typedef struct {
    int32_t signalStrength; /* GSM: 0..31 or 99 */
    int32_t bitErrorRate;   /* GSM: 0..7  or 99 */
} RIL_GW_SignalStrength;

typedef struct {
    int32_t dbm;
    int32_t ecio;
} RIL_CDMA_SignalStrength;

typedef struct {
    int32_t dbm;
    int32_t ecio;
    int32_t signalNoiseRatio;
} RIL_EVDO_SignalStrength;

typedef struct {
    int32_t signalStrength; /* 0..31 or 99 */
    int32_t rsrp;           /* positive dBm * -1 (44..140), 0x7FFFFFFF unknown */
    int32_t rsrq;           /* positive dB * -1 (3..20), 0x7FFFFFFF unknown */
    int32_t rssnr;          /* 0.1 dB (-200..+300), 0x7FFFFFFF unknown */
    int32_t cqi;            /* 0..15, 0x7FFFFFFF unknown */
    int32_t timingAdvance;  /* 0..0x7FFFFFFE, 0x7FFFFFFF unknown */
} RIL_LTE_SignalStrength_v8;

typedef struct {
    int32_t rscp;           /* 25..120, 0x7FFFFFFF unknown */
} RIL_TD_SCDMA_SignalStrength;

typedef struct {
    RIL_GW_SignalStrength GW_SignalStrength;
    RIL_CDMA_SignalStrength CDMA_SignalStrength;
    RIL_EVDO_SignalStrength EVDO_SignalStrength;
    RIL_LTE_SignalStrength_v8 LTE_SignalStrength;
    RIL_TD_SCDMA_SignalStrength TD_SCDMA_SignalStrength;
} RIL_SignalStrength_v10;
typedef RIL_SignalStrength_v10 RIL_SignalStrength_v12;

/* RIL_Call (matches AOSP hardware/ril/include/telephony/ril.h verbatim). */
typedef struct {
    int32_t state;
    int32_t index;
    int32_t toa;
    char isMpty;
    char isMT;
    char als;
    char isVoice;
    char isVoicePrivacy;
    char *number;
    int32_t numberPresentation;
    char *name;
    int32_t namePresentation;
    struct RIL_UUS_Info *uusInfo;
} RIL_Call;

/* RIL_AppStatus.app_state */
#define RIL_APPSTATE_UNKNOWN 0
#define RIL_APPSTATE_DETECTED 1
#define RIL_APPSTATE_PIN 2
#define RIL_APPSTATE_PUK 3
#define RIL_APPSTATE_SUBSCRIPTION_PERSO 4
#define RIL_APPSTATE_READY 5

/* RIL_AppStatus.pin1 / pin2 */
#define RIL_PINSTATE_UNKNOWN 0
#define RIL_PINSTATE_ENABLED_NOT_VERIFIED 1
#define RIL_PINSTATE_ENABLED_VERIFIED 2
#define RIL_PINSTATE_DISABLED 3
#define RIL_PINSTATE_ENABLED_BLOCKED 4
#define RIL_PINSTATE_ENABLED_PERM_BLOCKED 5

/* Card status (v6: one application per block, ISIM included). */
#define RIL_CARD_MAX_APPS 8

typedef struct {
    int32_t app_type;
    int32_t app_state;
    int32_t perso_substate;   /* RIL_PERSOSUBSTATE_*, -1 none */
    char *aid_ptr;
    char *app_label_ptr;
    int32_t pin1_replaced;
    int32_t pin1;
    int32_t pin2;
} RIL_AppStatus;

typedef struct {
    int32_t card_state;  /* RIL_CARDSTATE_* */
    int32_t universal_pin_state;
    int32_t gsm_umts_subscription_app_index; /* -1 if none */
    int32_t cdma_subscription_app_index;     /* -1 if none */
    int32_t ims_subscription_app_index;      /* -1 if none */
    int32_t num_applications;
    RIL_AppStatus applications[RIL_CARD_MAX_APPS]; /* num_applications used */
} RIL_CardStatus_v6;

/* SETUP_DATA_CALL v11 request: two ints then RIL_setup_data_call_params
 * strings. */
#define RIL_SETUP_DATA_CALL_VERSION 11
#define RIL_SETUP_DATA_CALL_PARAMS 6

/* SETUP_DATA_CALL / DATA_CALL_LIST response (RIL_VERSION >= 12): an array of
 * these, terminated by an entry with type == NULL and active == 0. (There is
 * no version member; that belongs to the v13+ RIL_SetupDataCallResult.) */
#define RIL_DATA_CALL_MAX_ADDRESSES 16

typedef struct {
    int32_t status;             /* RIL_DataCallFailCause, 0 = none */
    int32_t suggestedRetryTime; /* -1 = no opinion */
    int32_t cid;
    int32_t active;             /* 0 down, 1 link down, 2 link up */
    char *type;                 /* "IP", "IPV6", "IPV4V6" */
    char *ifname;
    char *addresses;            /* space separated, optional /prefix */
    char *dnses;                /* space separated */
    char *gateways;             /* space separated */
    char *pcscf;
    int32_t mtu;                /* <= 0 = unknown */
} RIL_Data_Call_Response_v11;

/* SMS response. */
typedef struct {
    int32_t messageRef;
    char *ackPDU;  /* or NULL */
    int32_t errorCode;
} RIL_SMS_Response_t;

/* RIL_REQUEST_SEND_SMS input (RIL_SMS_WriteArgs). */
typedef struct {
    int status;
    char *pdu;
    char *smsc;
} RIL_SMS_WriteArgs;

/* RIL_OperatorInfo for QUERY_AVAILABLE_NETWORKS. */
#define RIL_OPSTATUS_UNKNOWN 0
#define RIL_OPSTATUS_AVAILABLE 1
#define RIL_OPSTATUS_CURRENT 2
#define RIL_OPSTATUS_FORBIDDEN 3

/* RIL_CallForwardInfo (call forwarding / call waiting queries). */
typedef struct {
    int32_t status;
    int32_t reason;
    int32_t serviceClass;
    int32_t toa;
    char *number;
    int32_t timeSeconds;
} RIL_CallForwardInfo;

/* SMS acknowledgement codes. */
#define RIL_SMS_ACK_NO_SMS_TO_ACK 0
#define RIL_SMS_ACK_OK_AND_BROADCAST 1
#define RIL_SMS_ACK_OK 2
#define RIL_SMS_ACK_OK_NO_BROADCAST 3

/* DataRegistrationState enums (RIL_DataRegistrationState). */
enum {
    RIL_NOT_REG_AND_NOT_SEARCHING = 0,
    RIL_REG_HOME = 1,
    RIL_NOT_REG_AND_SEARCHING = 2,
    RIL_REG_DENIED = 3,
    RIL_UNKNOWN = 4,
    RIL_REG_ROAMING = 5,
    RIL_NOT_REG_AND_EMERGENCY_AVAILABLE_AND_NOT_SEARCHING = 10,
    RIL_NOT_REG_AND_EMERGENCY_AVAILABLE_AND_SEARCHING = 12,
    RIL_REG_DENIED_AND_EMERGENCY_AVAILABLE = 13,
    RIL_UNKNOWN_AND_EMERGENCY_AVAILABLE = 14,
};

/* Radio technology (RIL_RadioTechnology). */
enum {
    RADIO_TECH_UNKNOWN = 0,
    RADIO_TECH_GPRS = 1,
    RADIO_TECH_EDGE = 2,
    RADIO_TECH_UMTS = 3,
    RADIO_TECH_IS95A = 4,
    RADIO_TECH_IS95B = 5,
    RADIO_TECH_1xRTT = 6,
    RADIO_TECH_EVDO_0 = 7,
    RADIO_TECH_EVDO_A = 8,
    RADIO_TECH_HSDPA = 9,
    RADIO_TECH_HSUPA = 10,
    RADIO_TECH_HSPA = 11,
    RADIO_TECH_EVDO_B = 12,
    RADIO_TECH_EHRPD = 13,
    RADIO_TECH_LTE = 14,
    RADIO_TECH_HSPAP = 15,
    RADIO_TECH_GSM = 16,
    RADIO_TECH_TD_SCDMA = 17,
    RADIO_TECH_LTE_CA = 19,
    RADIO_TECH_NR = 20,
};

/* Preferred network types (RIL_PreferredNetworkType). */
#define RIL_NET_TYPE_GSM 0
#define RIL_NET_TYPE_GSM_WCDMA 0
#define RIL_NET_TYPE_GSM_ONLY 1
#define RIL_NET_TYPE_CDMA 4
#define RIL_NET_TYPE_LTE 11
#define RIL_NET_TYPE_WCDMA 2
#define RIL_NET_TYPE_GSM_WCDMA_AUTO 3
#define RIL_NET_TYPE_CDMA_EVDO_AUTO 4
#define RIL_NET_TYPE_LTE_CDMA_EVDO 10
#define RIL_NET_TYPE_LTE_ONLY 11
#define RIL_NET_TYPE_LTE_WCDMA 12
#define RIL_NET_TYPE_LTE_GSM_WCDMA 9
#define RIL_NET_TYPE_TD_SCDMA_ONLY 15
#define RIL_NET_TYPE_TD_SCDMA_WCDMA 16
#define RIL_NET_TYPE_TD_SCDMA_LTE_CDMA_EVDO_GSM_WCDMA 22
#define RIL_NET_TYPE_NR_ONLY 23
#define RIL_NET_TYPE_NR_LTE 24
#define RIL_NET_TYPE_NR_LTE_GSM_WCDMA 26
#define RIL_NET_TYPE_NR_LTE_CDMA_EVDO_GSM_WCDMA 27
#define RIL_NET_TYPE_NR_LTE_CDMA_EVDO 29

/* RIL_DataCallFailCause values used by this RIL. */
#define RIL_ERROR_NONE 0
#define RIL_ERROR_UNSPECIFIED 1
#define RIL_ERROR_OPERATOR_DETERMINED_BARRING 8
#define RIL_ERROR_NO_DATA_CONNECTION 27
#define RIL_ERROR_CONNECTION_FAILURE 41

/* Environment entry points implemented by the shared RIL library. */
extern const RIL_RadioFunctions *RIL_Init(const struct RIL_Env *env, int argc, char **argv);

/* Compile-time ABI checks against AOSP/LineageOS ril.h (LP64 / aarch64 & x86_64). */
#if defined(__LP64__)
_Static_assert(sizeof(RIL_RadioFunctions) == 48, "RIL_RadioFunctions LP64 size");
_Static_assert(sizeof(struct RIL_UUS_Info) == 24, "RIL_UUS_Info LP64 size");
_Static_assert(sizeof(struct RIL_Dial) == 24, "RIL_Dial LP64 size");
_Static_assert(sizeof(RIL_GW_SignalStrength) == 8, "RIL_GW_SignalStrength size");
_Static_assert(sizeof(RIL_CDMA_SignalStrength) == 8, "RIL_CDMA_SignalStrength size");
_Static_assert(sizeof(RIL_EVDO_SignalStrength) == 12, "RIL_EVDO_SignalStrength size");
_Static_assert(sizeof(RIL_LTE_SignalStrength_v8) == 24, "RIL_LTE_SignalStrength_v8 size");
_Static_assert(sizeof(RIL_TD_SCDMA_SignalStrength) == 4, "RIL_TD_SCDMA_SignalStrength size");
_Static_assert(sizeof(RIL_SignalStrength_v10) == 56, "RIL_SignalStrength_v10 size");
_Static_assert(sizeof(RIL_Call) == 64, "RIL_Call LP64 size");
_Static_assert(offsetof(RIL_Call, number) == 24, "RIL_Call.number LP64 offset");
_Static_assert(offsetof(RIL_Call, name) == 40, "RIL_Call.name LP64 offset");
_Static_assert(offsetof(RIL_Call, uusInfo) == 56, "RIL_Call.uusInfo LP64 offset");
_Static_assert(sizeof(RIL_AppStatus) == 48, "RIL_AppStatus LP64 size");
_Static_assert(sizeof(RIL_CardStatus_v6) == 408, "RIL_CardStatus_v6 LP64 size");
_Static_assert(sizeof(RIL_Data_Call_Response_v11) == 72, "RIL_Data_Call_Response_v11 LP64 size");
_Static_assert(sizeof(RIL_SMS_Response_t) == 24, "RIL_SMS_Response LP64 size");
_Static_assert(sizeof(RIL_SMS_WriteArgs) == 24, "RIL_SMS_WriteArgs LP64 size");
_Static_assert(sizeof(RIL_CallForwardInfo) == 32, "RIL_CallForwardInfo LP64 size");
_Static_assert(sizeof(RIL_SIM_IO_v6) == 56, "RIL_SIM_IO_v6 LP64 size");
_Static_assert(sizeof(RIL_SIM_IO_Response) == 16, "RIL_SIM_IO_Response LP64 size");
_Static_assert(sizeof(RIL_SIM_APDU) == 32, "RIL_SIM_APDU LP64 size");
#endif

#endif /* REMEIZU_RIL_ABI_H */
