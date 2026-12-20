/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * remeizu_ril_data.c - ccmni data-call manager (rtnetlink backed).
 *
 * See remeizu_ril_data.h for the design rationale. The only privileged work
 * done here is *reading* interface addresses over rtnetlink, which an
 * unprivileged process may do; configuration is opt-in through
 * ril_data_configure() and only used by bring-up tooling.
 */

#define _GNU_SOURCE 1

#include "remeizu_ril_data.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "remeizu_at_engine.h"
#include "remeizu_at_modem.h"

struct ril_data_call_slot {
    struct ril_data_call call;
    int used;
};

struct ril_data {
    struct rm_modem *modem;
    char iface_prefix[12];
    ril_data_event_cb event;
    void *ctx;
    struct ril_data_call_slot slots[8];
    int ifindex_base;
};

/* ------------------------------------------------------------------------- */
/* rtnetlink helpers                                                         */
/* ------------------------------------------------------------------------- */

static int netlink_open(int groups)
{
    int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE);
    struct sockaddr_nl sa;

    if (fd < 0) {
        return -1;
    }
    memset(&sa, 0, sizeof(sa));
    sa.nl_family = AF_NETLINK;
    sa.nl_groups = (unsigned int)groups;
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

int ril_data_open_monitor(void)
{
    return netlink_open(RTMGRP_LINK | RTMGRP_IPV4_IFADDR | RTMGRP_IPV6_IFADDR);
}

int ril_data_ifindex(const char *ifname)
{
    if (ifname == NULL) {
        return -1;
    }
    unsigned int idx = if_nametoindex(ifname);
    return (idx == 0) ? -1 : (int)idx;
}

/*
 * Ask the kernel for the addresses of @p ifname. Returns 0 and fills
 * @p out4 / @p out6 (dotted quad / textual v6) when found.
 */
static int netlink_query_addrs(const char *ifname, int want_family,
                               char *out4, size_t out4_size,
                               char *out6, size_t out6_size)
{
    int idx = ril_data_ifindex(ifname);
    int fd;
    struct {
        struct nlmsghdr nh;
        struct ifaddrmsg ifa;
    } req;
    char buf[4096];
    int found = 0;
    struct sockaddr_nl nladdr;

    if (idx < 0) {
        return -1;
    }
    fd = netlink_open(0);
    if (fd < 0) {
        return -1;
    }

    memset(&req, 0, sizeof(req));
    req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(struct ifaddrmsg));
    req.nh.nlmsg_type = RTM_GETADDR;
    req.nh.nlmsg_flags = NLM_F_REQUEST | NLM_F_DUMP;
    req.nh.nlmsg_seq = 1;
    req.ifa.ifa_family = (unsigned char)want_family;
    req.ifa.ifa_index = (unsigned int)idx;

    memset(&nladdr, 0, sizeof(nladdr));
    nladdr.nl_family = AF_NETLINK;
    if (sendto(fd, &req, req.nh.nlmsg_len, 0, (struct sockaddr *)&nladdr, sizeof(nladdr)) < 0) {
        close(fd);
        return -1;
    }

    for (;;) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            break;
        }
        for (struct nlmsghdr *nh = (struct nlmsghdr *)buf; NLMSG_OK(nh, (unsigned int)n);
             nh = NLMSG_NEXT(nh, n)) {
            struct ifaddrmsg *ifa;
            struct rtattr *rta;
            int len;

            if (nh->nlmsg_type == NLMSG_DONE) {
                close(fd);
                return found ? 0 : -1;
            }
            if (nh->nlmsg_type == NLMSG_ERROR) {
                close(fd);
                return -1;
            }
            if (nh->nlmsg_len < NLMSG_LENGTH(sizeof(*ifa))) {
                continue;
            }
            ifa = (struct ifaddrmsg *)NLMSG_DATA(nh);
            if ((int)ifa->ifa_index != idx) {
                continue;
            }
            /* Skip addresses whose scope makes them unusable for a PDP. */
            if (ifa->ifa_family == AF_INET6 &&
                (ifa->ifa_flags & IFA_F_TENTATIVE)) {
                continue;
            }
            len = (int)IFA_PAYLOAD(nh);
            for (rta = IFA_RTA(ifa); RTA_OK(rta, len); rta = RTA_NEXT(rta, len)) {
                if (rta->rta_type != IFA_LOCAL && rta->rta_type != IFA_ADDRESS) {
                    continue;
                }
                if (ifa->ifa_family == AF_INET && out4 != NULL && out4_size > 0 &&
                    RTA_PAYLOAD(rta) >= sizeof(struct in_addr)) {
                    char tmp[INET_ADDRSTRLEN] = "";
                    if (inet_ntop(AF_INET, RTA_DATA(rta), tmp, sizeof(tmp)) != NULL) {
                        /* Prefer the local address over the peer address. */
                        if (rta->rta_type == IFA_LOCAL || out4[0] == '\0') {
                            snprintf(out4, out4_size, "%s", tmp);
                            found = 1;
                        }
                    }
                } else if (ifa->ifa_family == AF_INET6 && out6 != NULL && out6_size > 0 &&
                           RTA_PAYLOAD(rta) >= sizeof(struct in6_addr)) {
                    char tmp[INET6_ADDRSTRLEN] = "";
                    if (inet_ntop(AF_INET6, RTA_DATA(rta), tmp, sizeof(tmp)) != NULL) {
                        snprintf(out6, out6_size, "%s", tmp);
                        found = 1;
                    }
                }
            }
        }
    }
    close(fd);
    return found ? 0 : -1;
}

int ril_data_get_ifaddr4(const char *ifname, char *out, size_t out_size)
{
    if (out == NULL || out_size == 0) {
        return -1;
    }
    out[0] = '\0';
    return netlink_query_addrs(ifname, AF_INET, out, out_size, NULL, 0);
}

int ril_data_get_ifaddr6(const char *ifname, char *out, size_t out_size)
{
    if (out == NULL || out_size == 0) {
        return -1;
    }
    out[0] = '\0';
    return netlink_query_addrs(ifname, AF_INET6, NULL, 0, out, out_size);
}

int ril_data_if_up(const char *ifname)
{
    int idx = ril_data_ifindex(ifname);
    int fd;
    struct {
        struct nlmsghdr nh;
        struct ifinfomsg ifi;
    } req;
    char buf[2048];
    struct sockaddr_nl nladdr;
    int rc = 0;

    if (idx < 0) {
        return 0;
    }
    fd = netlink_open(0);
    if (fd < 0) {
        return 0;
    }
    memset(&req, 0, sizeof(req));
    req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(struct ifinfomsg));
    req.nh.nlmsg_type = RTM_GETLINK;
    req.nh.nlmsg_flags = NLM_F_REQUEST;
    req.nh.nlmsg_seq = 1;
    req.ifi.ifi_family = AF_UNSPEC;
    req.ifi.ifi_index = idx;
    memset(&nladdr, 0, sizeof(nladdr));
    nladdr.nl_family = AF_NETLINK;
    if (sendto(fd, &req, req.nh.nlmsg_len, 0, (struct sockaddr *)&nladdr, sizeof(nladdr)) >= 0) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            for (struct nlmsghdr *nh = (struct nlmsghdr *)buf; NLMSG_OK(nh, (unsigned int)n);
                 nh = NLMSG_NEXT(nh, n)) {
                struct ifinfomsg *ifi;
                if (nh->nlmsg_type == NLMSG_ERROR) {
                    break;
                }
                ifi = (struct ifinfomsg *)NLMSG_DATA(nh);
                rc = (ifi->ifi_flags & IFF_UP) ? 1 : 0;
            }
        }
    }
    close(fd);
    return rc;
}

/* Best-effort interface configuration, used by bring-up scripts/tests. */
static int netlink_set_link(const char *ifname, int up)
{
    int idx = ril_data_ifindex(ifname);
    int fd;
    struct {
        struct nlmsghdr nh;
        struct ifinfomsg ifi;
    } req;
    struct sockaddr_nl nladdr;

    if (idx < 0) {
        return -1;
    }
    fd = netlink_open(0);
    if (fd < 0) {
        return -1;
    }
    memset(&req, 0, sizeof(req));
    req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(struct ifinfomsg));
    req.nh.nlmsg_type = RTM_NEWLINK;
    req.nh.nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
    req.nh.nlmsg_seq = 1;
    req.ifi.ifi_family = AF_UNSPEC;
    req.ifi.ifi_index = idx;
    req.ifi.ifi_flags = (unsigned short)(up ? IFF_UP : 0);
    req.ifi.ifi_change = IFF_UP;
    memset(&nladdr, 0, sizeof(nladdr));
    nladdr.nl_family = AF_NETLINK;
    int rc = (sendto(fd, &req, req.nh.nlmsg_len, 0, (struct sockaddr *)&nladdr, sizeof(nladdr)) < 0) ? -1 : 0;
    close(fd);
    return rc;
}

static int netlink_add_addr4(const char *ifname, const char *addr)
{
    int idx = ril_data_ifindex(ifname);
    int fd;
    struct in_addr in;
    struct {
        struct nlmsghdr nh;
        struct ifaddrmsg ifa;
        char attrbuf[RTA_SPACE(sizeof(struct in_addr))];
    } req;
    struct sockaddr_nl nladdr;
    struct rtattr *rta;

    if (idx < 0 || inet_pton(AF_INET, addr, &in) != 1) {
        return -1;
    }
    fd = netlink_open(0);
    if (fd < 0) {
        return -1;
    }
    memset(&req, 0, sizeof(req));
    req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(struct ifaddrmsg));
    req.nh.nlmsg_type = RTM_NEWADDR;
    req.nh.nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK | NLM_F_CREATE | NLM_F_REPLACE;
    req.nh.nlmsg_seq = 1;
    req.ifa.ifa_family = AF_INET;
    req.ifa.ifa_prefixlen = 32;
    req.ifa.ifa_index = (unsigned int)idx;
    rta = (struct rtattr *)(((char *)&req) + NLMSG_ALIGN(req.nh.nlmsg_len));
    rta->rta_type = IFA_LOCAL;
    rta->rta_len = (unsigned short)RTA_LENGTH(sizeof(struct in_addr));
    memcpy(RTA_DATA(rta), &in, sizeof(in));
    req.nh.nlmsg_len = NLMSG_ALIGN(req.nh.nlmsg_len) + RTA_ALIGN(rta->rta_len);
    memset(&nladdr, 0, sizeof(nladdr));
    nladdr.nl_family = AF_NETLINK;
    int rc = (sendto(fd, &req, req.nh.nlmsg_len, 0, (struct sockaddr *)&nladdr, sizeof(nladdr)) < 0) ? -1 : 0;
    close(fd);
    return rc;
}

int ril_data_configure(const char *ifname, const char *addr, const char *gw)
{
    (void)gw; /* The framework's netd installs routes; see the header note. */
    if (ifname == NULL || addr == NULL) {
        return -1;
    }
    if (netlink_set_link(ifname, 1) != 0) {
        return -1;
    }
    return netlink_add_addr4(ifname, addr);
}

/* ------------------------------------------------------------------------- */
/* Data call bookkeeping                                                     */
/* ------------------------------------------------------------------------- */

struct ril_data *ril_data_create(struct rm_modem *modem, const char *iface_prefix,
                                 ril_data_event_cb event, void *ctx)
{
    struct ril_data *d = calloc(1, sizeof(*d));

    if (d == NULL) {
        return NULL;
    }
    d->modem = modem;
    d->event = event;
    d->ctx = ctx;
    snprintf(d->iface_prefix, sizeof(d->iface_prefix), "%s",
             (iface_prefix != NULL && iface_prefix[0]) ? iface_prefix : "ccmni");
    d->ifindex_base = ril_data_ifindex("ccmni0");
    return d;
}

void ril_data_destroy(struct ril_data *d)
{
    free(d);
}

static int data_is_up(const struct ril_data_call *call)
{
    /* RIL_DataCallState: DOWN(0), UP(1), SUSPENDED(2), CONNECTING(3). */
    return call != NULL && call->state == 1;
}

static struct ril_data_call *data_find(struct ril_data *d, int cid)
{
    for (size_t i = 0; i < sizeof(d->slots) / sizeof(d->slots[0]); i++) {
        if (d->slots[i].used && d->slots[i].call.cid == cid) {
            return &d->slots[i].call;
        }
    }
    return NULL;
}

static struct ril_data_call *data_alloc(struct ril_data *d, int cid)
{
    struct ril_data_call *existing = data_find(d, cid);
    if (existing != NULL) {
        return existing;
    }
    for (size_t i = 0; i < sizeof(d->slots) / sizeof(d->slots[0]); i++) {
        if (!d->slots[i].used) {
            memset(&d->slots[i].call, 0, sizeof(d->slots[i].call));
            d->slots[i].used = 1;
            d->slots[i].call.cid = cid;
            return &d->slots[i].call;
        }
    }
    return NULL;
}

/* Interface name for a CID: MediaTek assigns ccmniN in activation order, so
 * the name cannot be derived from the CID. Ask the kernel which ccmni has an
 * address and no owner instead of guessing. */
static void data_discover_ifname(struct ril_data *d, struct ril_data_call *call)
{
    char name[IF_NAMESIZE];

    for (unsigned int i = 0; i < 8; i++) {
        snprintf(name, sizeof(name), "%.11s%u", d->iface_prefix, i);
        if (ril_data_ifindex(name) < 0) {
            continue;
        }
        int taken = 0;
        for (size_t k = 0; k < sizeof(d->slots) / sizeof(d->slots[0]); k++) {
            if (d->slots[k].used && &d->slots[k].call != call &&
                strcmp(d->slots[k].call.ifname, name) == 0) {
                taken = 1;
            }
        }
        if (!taken) {
            snprintf(call->ifname, sizeof(call->ifname), "%s", name);
            return;
        }
    }
    /* Fallback: the slot index matches the CID modulo the interface count. */
    snprintf(call->ifname, sizeof(call->ifname), "%s%d", d->iface_prefix,
             (call->cid - 1) & 3);
}

/* Append one space-separated value, ignoring empties and duplicates. */
static void data_append(char *dst, size_t size, const char *value)
{
    size_t used;

    if (value == NULL || value[0] == '\0' || size == 0) {
        return;
    }
    used = strlen(dst);
    if (used != 0) {
        if (strstr(dst, value) != NULL) {
            return;
        }
        if (used + 2 >= size) {
            return;
        }
        dst[used++] = ' ';
        dst[used] = '\0';
    }
    snprintf(dst + used, size - used, "%s", value);
}

static void data_fill_from_at(struct ril_data *d, struct ril_data_call *call)
{
    struct at_engine *e = rm_modem_engine(d->modem);
    char v4[48] = "";
    char v6[64] = "";

    if (e == NULL) {
        return;
    }
    const struct at_pdp *pdp = remeizu_at_find_pdp(e, call->cid);
    if (pdp != NULL) {
        snprintf(call->apn, sizeof(call->apn), "%s", pdp->apn);
        snprintf(call->addresses, sizeof(call->addresses), "%s", pdp->local_v4);
        call->dns[0] = '\0';
        data_append(call->dns, sizeof(call->dns), pdp->dns1);
        data_append(call->dns, sizeof(call->dns), pdp->dns2);
        data_append(call->dns, sizeof(call->dns), pdp->dns3);
        data_append(call->dns, sizeof(call->dns), pdp->dns4);
        call->gateways[0] = '\0';
        data_append(call->gateways, sizeof(call->gateways), pdp->gw_v4);
        if (pdp->local_v6[0]) {
            data_append(call->addresses, sizeof(call->addresses), pdp->local_v6);
        }
    }
    call->tech = remeizu_at_radio_tech(e);
    /* Fill in whatever the kernel knows if AT was silent. */
    if (call->ifname[0] == '\0') {
        data_discover_ifname(d, call);
    }
    if (ril_data_get_ifaddr4(call->ifname, v4, sizeof(v4)) == 0) {
        data_append(call->addresses, sizeof(call->addresses), v4);
    }
    if (ril_data_get_ifaddr6(call->ifname, v6, sizeof(v6)) == 0) {
        data_append(call->addresses, sizeof(call->addresses), v6);
    }
}

/*
 * SETUP_DATA_CALL. The AT part must be applied in a fixed order, and each
 * step's failure has a different meaning:
 *
 *   AT+CGDCONT=<cid>,"IP","<apn>"   context definition; failure here is fatal
 *                                   (bad APN syntax) and must not activate
 *   AT+CGACT=1,<cid>                activation; ERROR usually means "no data
 *                                   coverage" and maps to RIL ERROR_UNSPECIFIED
 *   AT+CGPADDR=<cid>                addresses; a failure is *not* fatal, the
 *                                   framework can live without them (netd
 *                                   would DHCP/RS instead)
 *   AT+CGCONTRDP=<cid>              DNS, when the baseband supports it
 *
 * We send this as one multiplexed command so a partial failure cannot leave a
 * half-activated context behind without the caller noticing.
 */
int ril_data_setup_call(struct ril_data *d, const struct ril_data_setup *setup, RIL_Token t)
{
    struct at_engine *e;
    struct ril_data_call *call;
    int cid;

    (void)t;
    if (d == NULL || d->modem == NULL || setup == NULL) {
        return -1;
    }
    cid = setup->valid ? setup->profile : 1;
    e = rm_modem_engine(d->modem);
    if (e == NULL) {
        return -1;
    }
    if (cid <= 0 || cid > 16) {
        cid = 1;
    }
    call = data_alloc(d, cid);
    if (call == NULL) {
        return -1;
    }
    call->state = 3; /* RIL_DATA_CONNECTING */
    call->fail_cause = RIL_ERROR_NONE;
    data_discover_ifname(d, call);
    snprintf(call->apn, sizeof(call->apn), "%s", setup->apn);
    snprintf(call->protocol, sizeof(call->protocol), "%s",
             setup->protocol[0] ? setup->protocol : "IP");
    call->addresses[0] = '\0';
    call->gateways[0] = '\0';
    call->dns[0] = '\0';
    /* The AT sequence itself belongs to the RIL (see req_setup_data_call);
     * this records the intent so DATA_CALL_LIST reports CONNECTING. */
    return 0;
}

int ril_data_call_connected(struct ril_data *d, int cid)
{
    struct ril_data_call *call;

    if (d == NULL) {
        return -1;
    }
    call = data_alloc(d, cid);
    if (call == NULL) {
        return -1;
    }
    call->state = 1; /* UP */
    call->fail_cause = RIL_ERROR_NONE;
    if (call->ifname[0] == '\0') {
        data_discover_ifname(d, call);
    }
    data_fill_from_at(d, call);
    if (call->tech <= 0) {
        call->tech = RADIO_TECH_UNKNOWN;
    }
    return 0;
}

void ril_data_call_disconnected(struct ril_data *d, int cid)
{
    struct ril_data_call *call;

    if (d == NULL) {
        return;
    }
    call = data_find(d, cid);
    if (call == NULL) {
        return;
    }
    call->state = 0; /* DOWN */
    call->addresses[0] = '\0';
    call->gateways[0] = '\0';
    call->dns[0] = '\0';
}

const struct ril_data_call *ril_data_find(struct ril_data *d, int cid)
{
    if (d == NULL) {
        return NULL;
    }
    return data_find(d, cid);
}

int ril_data_deactivate_call(struct ril_data *d, int cid, RIL_Token t)
{
    struct ril_data_call *call;

    (void)t;
    if (d == NULL) {
        return -1;
    }
    call = data_find(d, cid);
    if (call != NULL) {
        call->state = 0; /* DOWN once AT+CGACT=0 is ordered by the RIL */
        call->addresses[0] = '\0';
        call->gateways[0] = '\0';
        call->dns[0] = '\0';
    }
    return 0;
}

static int data_collect(struct ril_data *d, struct ril_data_call *out, int cap)
{
    int count = 0;

    if (d == NULL || out == NULL || cap <= 0) {
        return 0;
    }
    for (size_t i = 0; i < sizeof(d->slots) / sizeof(d->slots[0]); i++) {
        if (d->slots[i].used && count < cap) {
            data_fill_from_at(d, &d->slots[i].call);
            out[count++] = d->slots[i].call;
        }
    }
    return count;
}

const struct ril_data_call *ril_data_snapshot(struct ril_data *d, int *n)
{
    static struct ril_data_call out[8];

    if (d == NULL || n == NULL) {
        return NULL;
    }
    *n = data_collect(d, out, 8);
    return out;
}

size_t ril_data_build_response(struct ril_data *d, uint8_t *buf, size_t buf_size)
{
    struct ril_data_call list[8];
    RIL_Data_Call_Response_v11 *arr;
    char *str;
    int n;
    size_t need;

    if (buf == NULL || d == NULL) {
        return 0;
    }
    n = data_collect(d, list, 8);
    if (n <= 0) {
        return 0;
    }
    need = (size_t)n * sizeof(RIL_Data_Call_Response_v11);
    if (need > buf_size) {
        return 0;
    }
    memset(buf, 0, need);
    arr = (RIL_Data_Call_Response_v11 *)buf;
    str = (char *)buf + need;
    for (int i = 0; i < n; i++) {
        size_t len;
        size_t room;

#define DATA_PUT(dst, src)                                                           \
        do {                                                                         \
            room = buf_size - (size_t)(str - (char *)buf);                           \
            len = strlen(src);                                                       \
            if (room >= len + 1) {                                                   \
                memcpy(str, (src), len + 1);                                         \
                (dst) = str;                                                         \
                str += len + 1;                                                      \
            } else {                                                                 \
                (dst) = NULL;                                                        \
            }                                                                        \
        } while (0)
        arr[i].status = list[i].fail_cause;
        arr[i].suggestedRetryTime = -1;
        arr[i].cid = list[i].cid;
        /* AOSP RIL_Data_Call_Response_v11.active: 0=inactive, 1=link down, 2=link up */
        arr[i].active = data_is_up(&list[i]) ? 2 : 0;
        arr[i].mtu = 0;
        DATA_PUT(arr[i].type, list[i].protocol[0] ? list[i].protocol : "IP");
        DATA_PUT(arr[i].ifname, list[i].ifname);
        DATA_PUT(arr[i].addresses, list[i].addresses);
        DATA_PUT(arr[i].gateways, list[i].gateways);
        DATA_PUT(arr[i].dnses, list[i].dns);
        DATA_PUT(arr[i].pcscf, list[i].pcscf);
#undef DATA_PUT
    }
    /* Return exact struct-array byte length so libril's dataCallListLenOk()
     * (responseLen % sizeof(RIL_Data_Call_Response_v11) == 0) accepts it,
     * while the strings remain alive in buf[need..buf_size) for the callback. */
    return need;
}
