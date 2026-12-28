// SPDX-License-Identifier: Apache-2.0
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <android/log.h>

#include "libqrtr.h"
#include "voice.h"

#define LOG(...) __android_log_print(ANDROID_LOG_INFO, "qrild-voice", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "qrild-voice", __VA_ARGS__)

#define QMI_VOICE 0x09

#define VOICE_INDICATION_REGISTER 0x0003
#define VOICE_DIAL_CALL 0x0020
#define VOICE_END_CALL 0x0021
#define VOICE_ANSWER_CALL 0x0022
#define VOICE_BURST_DTMF 0x0028
#define VOICE_START_CONT_DTMF 0x0029
#define VOICE_STOP_CONT_DTMF 0x002A
#define VOICE_ALL_CALL_STATUS_IND 0x002E
#define VOICE_GET_ALL_CALL_INFO 0x002F
#define VOICE_MANAGE_CALLS 0x0031
#define VOICE_ANSWER_USSD 0x003B
#define VOICE_CANCEL_USSD 0x003C
#define VOICE_RELEASE_USSD_IND 0x003D
#define VOICE_USSD_IND 0x003E
#define VOICE_ORIG_USSD_NO_WAIT 0x0043
#define VOICE_BIND_SUBSCRIPTION 0x0044

#define SUPS_RELEASE_HELD_OR_WAITING 0x01
#define SUPS_RELEASE_ACTIVE_ACCEPT_HELD 0x02
#define SUPS_HOLD_ACTIVE_ACCEPT_WAITING 0x03
#define SUPS_HOLD_ALL_EXCEPT_SPECIFIED 0x04
#define SUPS_MAKE_CONFERENCE_CALL 0x05

#define QMI_REQ 0
#define QMI_RESP 2
#define QMI_IND 4
#define QMI_HDR_LEN 7

#define CALL_FAIL_NORMAL 16
#define CALL_FAIL_BUSY 17
#define CALL_FAIL_NO_USER_RESPONDING 18
#define CALL_FAIL_CALL_REJECTED 21
#define CALL_FAIL_UNOBTAINABLE_NUMBER 1
#define CALL_FAIL_ERROR_UNSPECIFIED 0xffff

struct qmi_msg {
    uint8_t data[2048];
    size_t len;
};

struct voice_slot {
    int slot;
    int sock;
    uint32_t node;
    uint32_t port;
    uint16_t txn;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    uint16_t wait_txn;
    bool rx_done;
    uint8_t rx_buf[2048];
    size_t rx_len;
    bool muted;
    bool ussd_pending;
    int last_fail_cause;
};

static struct voice_callbacks g_cb;
static int g_num_slots = 1;
static struct voice_slot g_slots[2] = {
    {.slot = 0, .sock = -1, .lock = PTHREAD_MUTEX_INITIALIZER, .cond = PTHREAD_COND_INITIALIZER,
     .last_fail_cause = CALL_FAIL_NORMAL},
    {.slot = 1, .sock = -1, .lock = PTHREAD_MUTEX_INITIALIZER, .cond = PTHREAD_COND_INITIALIZER,
     .last_fail_cause = CALL_FAIL_NORMAL},
};

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static void msg_init(struct qmi_msg *m, uint16_t id)
{
    m->data[0] = QMI_REQ;
    put16(m->data + 1, 0);
    put16(m->data + 3, id);
    put16(m->data + 5, 0);
    m->len = QMI_HDR_LEN;
}

static void msg_add(struct qmi_msg *m, uint8_t type, const void *val, uint16_t len)
{
    if (m->len + 3 + len > sizeof(m->data))
        return;
    m->data[m->len] = type;
    put16(m->data + m->len + 1, len);
    if (val && len)
        memcpy(m->data + m->len + 3, val, len);
    m->len += 3 + len;
    put16(m->data + 5, (uint16_t)(m->len - QMI_HDR_LEN));
}

static void msg_add8(struct qmi_msg *m, uint8_t type, uint8_t v)
{
    msg_add(m, type, &v, 1);
}

static const uint8_t *buf_find_tlv(const uint8_t *buf, size_t len, uint8_t type, uint16_t *tlen)
{
    size_t off = QMI_HDR_LEN;

    while (off + 3 <= len) {
        uint16_t l = get16(buf + off + 1);

        if (off + 3 + l > len)
            break;
        if (buf[off] == type) {
            if (tlen)
                *tlen = l;
            return buf + off + 3;
        }
        off += 3 + l;
    }
    return NULL;
}

static int voice_transact(struct voice_slot *s, struct qmi_msg *req, struct qmi_msg *resp,
                          int timeout_ms)
{
    struct timespec ts;
    uint16_t txn, tlen = 0;
    const uint8_t *res;
    int rc = 0;

    if (!s || s->sock < 0)
        return -ENODEV;

    pthread_mutex_lock(&s->lock);
    txn = ++s->txn;
    if (!txn)
        txn = ++s->txn;
    put16(req->data + 1, txn);
    s->wait_txn = txn;
    s->rx_done = false;

    if (qrtr_sendto(s->sock, s->node, s->port, req->data, (unsigned int)req->len) < 0) {
        s->wait_txn = 0;
        pthread_mutex_unlock(&s->lock);
        return -EIO;
    }

    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    while (!s->rx_done) {
        if (pthread_cond_timedwait(&s->cond, &s->lock, &ts) == ETIMEDOUT) {
            rc = -ETIMEDOUT;
            break;
        }
    }
    s->wait_txn = 0;
    if (!rc && resp) {
        memcpy(resp->data, s->rx_buf, s->rx_len);
        resp->len = s->rx_len;
    }
    res = !rc ? buf_find_tlv(s->rx_buf, s->rx_len, 0x02, &tlen) : NULL;
    if (!rc)
        rc = (res && tlen >= 4) ? (get16(res) ? (int)get16(res + 2) : 0) : -EPROTO;
    pthread_mutex_unlock(&s->lock);
    return rc;
}

static int map_qmi_state(uint8_t qmi_state)
{
    switch (qmi_state) {
    case 0x03: /* CONVERSATION */
        return 0; /* ACTIVE */
    case 0x06: /* HOLD */
        return 1; /* HOLDING */
    case 0x01: /* ORIGINATION */
    case 0x04: /* CC_IN_PROGRESS */
        return 2; /* DIALING */
    case 0x05: /* ALERTING */
        return 3; /* ALERTING */
    case 0x02: /* INCOMING */
    case 0x0A: /* SETUP */
    case 0x0B: /* PRE_ALERTING */
        return 4; /* INCOMING */
    case 0x07: /* WAITING */
        return 5; /* WAITING */
    default:
        return -1;
    }
}

static int map_qmi_presentation(uint8_t pi)
{
    switch (pi) {
    case 0x00:
        return 0; /* ALLOWED */
    case 0x01:
        return 1; /* RESTRICTED */
    case 0x04:
        return 3; /* PAYPHONE */
    default:
        return 2; /* UNKNOWN */
    }
}

static int map_end_reason(uint16_t reason)
{
    switch (reason) {
    case 200: /* NORMAL_CALL_CLEARING */
    case 1002:
    case 6:   /* RELEASE_NORMAL */
    case 10:  /* CLIENT_END */
        return CALL_FAIL_NORMAL;
    case 201: /* USER_BUSY */
        return CALL_FAIL_BUSY;
    case 202: /* NO_USER_RESPONDING */
        return CALL_FAIL_NO_USER_RESPONDING;
    case 204: /* CALL_REJECTED */
        return CALL_FAIL_CALL_REJECTED;
    case 196: /* UNASSIGNED_NUMBER */
        return CALL_FAIL_UNOBTAINABLE_NUMBER;
    default:
        return CALL_FAIL_NORMAL;
    }
}

static void decode_ussd_str(const uint8_t *tlv, uint16_t tlen, const uint8_t *u16, uint16_t u16_len,
                            char *out, size_t out_len)
{
    size_t k = 0;

    out[0] = '\0';
    if (u16 && u16_len >= 1) {
        uint8_t count = u16[0];
        const uint8_t *p = u16 + 1;
        size_t avail = (size_t)(u16_len - 1) / 2;
        size_t i;

        if (count < avail)
            avail = count;
        for (i = 0; i < avail && k + 4 < out_len; i++) {
            uint16_t cp = get16(p + i * 2);
            if (cp < 0x80) {
                out[k++] = (char)cp;
            } else if (cp < 0x800) {
                out[k++] = (char)(0xc0 | (cp >> 6));
                out[k++] = (char)(0x80 | (cp & 0x3f));
            } else {
                out[k++] = (char)(0xe0 | (cp >> 12));
                out[k++] = (char)(0x80 | ((cp >> 6) & 0x3f));
                out[k++] = (char)(0x80 | (cp & 0x3f));
            }
        }
        out[k] = '\0';
        return;
    }

    if (!tlv || tlen < 2)
        return;
    {
        uint8_t dcs = tlv[0];
        uint8_t dlen = tlv[1];
        const uint8_t *d = tlv + 2;

        if ((size_t)dlen + 2 > tlen)
            dlen = (uint8_t)(tlen - 2);
        if (dcs == 0x03) { /* UCS2 big-endian */
            size_t i;
            for (i = 0; i + 1 < dlen && k + 4 < out_len; i += 2) {
                uint16_t cp = (uint16_t)((d[i] << 8) | d[i + 1]);
                if (cp < 0x80) {
                    out[k++] = (char)cp;
                } else if (cp < 0x800) {
                    out[k++] = (char)(0xc0 | (cp >> 6));
                    out[k++] = (char)(0x80 | (cp & 0x3f));
                } else {
                    out[k++] = (char)(0xe0 | (cp >> 12));
                    out[k++] = (char)(0x80 | ((cp >> 6) & 0x3f));
                    out[k++] = (char)(0x80 | (cp & 0x3f));
                }
            }
        } else {
            size_t n = dlen < out_len - 1 ? dlen : out_len - 1;
            memcpy(out, d, n);
            k = n;
        }
        out[k] = '\0';
    }
}

static void handle_indication(struct voice_slot *s, const uint8_t *buf, size_t len)
{
    uint16_t id = get16(buf + 3);
    uint16_t tlen = 0, ulen = 0;

    if (id == VOICE_ALL_CALL_STATUS_IND) {
        const uint8_t *er = buf_find_tlv(buf, len, 0x19, &tlen);
        if (er && tlen >= 4 && er[0] > 0) {
            uint16_t reason = get16(er + 2);
            s->last_fail_cause = map_end_reason(reason);
        }
        LOG("slot%d all_call_status_ind", s->slot + 1);
        if (g_cb.call_state_changed)
            g_cb.call_state_changed(s->slot);
    } else if (id == VOICE_USSD_IND) {
        uint16_t ua_len = 0;
        const uint8_t *ua = buf_find_tlv(buf, len, 0x01, &ua_len);
        const uint8_t *uss = buf_find_tlv(buf, len, 0x10, &tlen);
        const uint8_t *u16 = buf_find_tlv(buf, len, 0x11, &ulen);
        char text[512];
        int mode = (ua && ua_len >= 1 && ua[0] == 2) ? 1 : 0; /* REQUEST : NOTIFY */

        s->ussd_pending = (mode == 1);
        decode_ussd_str(uss, tlen, u16, ulen, text, sizeof(text));
        LOG("slot%d ussd_ind mode=%d len=%zu", s->slot + 1, mode, strlen(text));
        if (g_cb.on_ussd)
            g_cb.on_ussd(s->slot, mode, text);
    } else if (id == VOICE_ORIG_USSD_NO_WAIT) {
        uint16_t err_len = 0;
        const uint8_t *err = buf_find_tlv(buf, len, 0x10, &err_len);
        const uint8_t *uss = buf_find_tlv(buf, len, 0x12, &tlen);
        const uint8_t *u16 = buf_find_tlv(buf, len, 0x14, &ulen);
        char text[512];

        s->ussd_pending = false;
        decode_ussd_str(uss, tlen, u16, ulen, text, sizeof(text));
        if (text[0]) {
            if (g_cb.on_ussd)
                g_cb.on_ussd(s->slot, 0 /* NOTIFY */, text);
        } else if (err && err_len >= 2 && get16(err) != 0) {
            if (g_cb.on_ussd)
                g_cb.on_ussd(s->slot, 2 /* NW_RELEASE */, "");
        }
    } else if (id == VOICE_RELEASE_USSD_IND) {
        s->ussd_pending = false;
        if (g_cb.on_ussd)
            g_cb.on_ussd(s->slot, 2 /* NW_RELEASE */, "");
    }
}

static void *voice_rx_loop(void *arg)
{
    struct voice_slot *s = arg;
    uint8_t buf[2048];
    uint32_t node, port;

    for (;;) {
        int n = qrtr_recvfrom(s->sock, buf, (unsigned int)sizeof(buf), &node, &port);

        if (n < 0) {
            if (errno == EINTR)
                continue;
            usleep(100000);
            continue;
        }
        if ((size_t)n < QMI_HDR_LEN || node != s->node || port != s->port)
            continue;
        if (buf[0] == QMI_IND) {
            handle_indication(s, buf, (size_t)n);
        } else if (buf[0] == QMI_RESP) {
            uint16_t txn = get16(buf + 1);
            pthread_mutex_lock(&s->lock);
            if (s->wait_txn && txn == s->wait_txn) {
                memcpy(s->rx_buf, buf, (size_t)n);
                s->rx_len = (size_t)n;
                s->rx_done = true;
                pthread_cond_signal(&s->cond);
            }
            pthread_mutex_unlock(&s->lock);
        }
    }
    return NULL;
}

static int voice_open_slot(struct voice_slot *s)
{
    struct qrtr_packet pkt;
    struct sockaddr_qrtr sq;
    socklen_t sl;
    char buf[256];
    int found = 0, n;
    int lsock = qrtr_open(0);
    pthread_t th;
    struct qmi_msg req, resp;
    int rc;

    if (lsock < 0)
        return -ENODEV;
    if (qrtr_new_lookup(lsock, QMI_VOICE, 0, 0) < 0) {
        qrtr_close(lsock);
        return -ENODEV;
    }
    while (!found && qrtr_poll(lsock, 3000) > 0) {
        sl = sizeof(sq);
        n = (int)recvfrom(lsock, buf, sizeof(buf), 0, (struct sockaddr *)&sq, &sl);
        if (n < 0 || qrtr_decode(&pkt, buf, (size_t)n, &sq) || pkt.type != QRTR_TYPE_NEW_SERVER)
            continue;
        if (!pkt.service && !pkt.node && !pkt.port)
            break;
        s->node = pkt.node;
        s->port = pkt.port;
        found = 1;
    }
    qrtr_close(lsock);
    if (!found)
        return -ENODEV;

    s->sock = qrtr_open(0);
    if (s->sock < 0)
        return -ENODEV;
    if (pthread_create(&th, NULL, voice_rx_loop, s) == 0)
        pthread_detach(th);

    if (s->slot > 0) {
        msg_init(&req, VOICE_BIND_SUBSCRIPTION);
        msg_add8(&req, 0x01, (uint8_t)s->slot);
        rc = voice_transact(s, &req, &resp, 5000);
        LOG("slot%d voice bind: %d", s->slot + 1, rc);
    }

    msg_init(&req, VOICE_INDICATION_REGISTER);
    msg_add8(&req, 0x12, 1);
    msg_add8(&req, 0x13, 1);
    msg_add8(&req, 0x16, 1);
    rc = voice_transact(s, &req, &resp, 5000);
    LOG("slot%d voice ready (ind reg=%d)", s->slot + 1, rc);
    return 0;
}

static struct voice_slot *get_slot(int slot)
{
    if (slot < 0 || slot >= g_num_slots || slot >= 2)
        return NULL;
    return &g_slots[slot];
}

int voice_init(const struct voice_callbacks *cb, int num_slots)
{
    int i;

    if (cb)
        g_cb = *cb;
    g_num_slots = num_slots > 1 ? 2 : 1;
    for (i = 0; i < g_num_slots; i++) {
        if (voice_open_slot(&g_slots[i]))
            LOGE("slot%d voice service unavailable", i + 1);
    }
    return 0;
}

int voice_get_calls(int slot, struct voice_call *out, int max_calls)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    const uint8_t *ci, *rn;
    uint16_t ci_len = 0, rn_len = 0;
    int rc, count = 0;

    if (!s || s->sock < 0 || !out || max_calls <= 0)
        return 0;

    msg_init(&req, VOICE_GET_ALL_CALL_INFO);
    rc = voice_transact(s, &req, &resp, 5000);
    if (rc)
        return 0;

    ci = buf_find_tlv(resp.data, resp.len, 0x10, &ci_len);
    if (ci && ci_len >= 1) {
        uint8_t n = ci[0];
        size_t off = 1;
        uint8_t i;

        for (i = 0; i < n && off + 7 <= ci_len && count < max_calls; i++, off += 7) {
            int st = map_qmi_state(ci[off + 1]);
            struct voice_call *c;

            if (st < 0)
                continue;
            c = &out[count++];
            memset(c, 0, sizeof(*c));
            c->id = ci[off];
            c->state = st;
            c->is_voice = (ci[off + 2] == 0x00 || ci[off + 2] == 0x02 || ci[off + 2] == 0x09);
            c->is_mt = (ci[off + 3] == 0x02);
            c->is_mpty = (ci[off + 5] != 0);
            c->als = ci[off + 6];
            c->num_pres = 2; /* UNKNOWN */
        }
    }

    rn = buf_find_tlv(resp.data, resp.len, 0x11, &rn_len);
    if (rn && rn_len >= 1 && count > 0) {
        uint8_t n = rn[0];
        size_t off = 1;
        uint8_t i;

        for (i = 0; i < n && off + 3 <= rn_len; i++) {
            uint8_t id = rn[off];
            uint8_t pi = rn[off + 1];
            uint8_t slen = rn[off + 2];
            int j;

            off += 3;
            if (off + slen > rn_len)
                break;
            for (j = 0; j < count; j++) {
                if (out[j].id == (int)id) {
                    size_t copy = slen < sizeof(out[j].number) - 1 ? slen : sizeof(out[j].number) - 1;
                    memcpy(out[j].number, rn + off, copy);
                    out[j].number[copy] = '\0';
                    out[j].num_pres = map_qmi_presentation(pi);
                    break;
                }
            }
            off += slen;
        }
    }
    return count;
}

static int find_call_by_state(int slot, int target_state)
{
    struct voice_call calls[VOICE_MAX_CALLS];
    int n = voice_get_calls(slot, calls, VOICE_MAX_CALLS);
    int i;

    for (i = 0; i < n; i++) {
        if (target_state < 0 || calls[i].state == target_state)
            return calls[i].id;
    }
    return n > 0 ? calls[0].id : 0;
}

int voice_dial(int slot, const char *number, bool emergency)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    int rc;

    if (!s || !number || !number[0])
        return -EINVAL;

    s->last_fail_cause = CALL_FAIL_NORMAL;
    msg_init(&req, VOICE_DIAL_CALL);
    msg_add(&req, 0x01, number, (uint16_t)strlen(number));
    if (emergency)
        msg_add8(&req, 0x10, 0x09); /* EMERGENCY */
    rc = voice_transact(s, &req, &resp, 15000);
    LOG("slot%d dial (%s): %d", slot + 1, emergency ? "emerg" : "voice", rc);
    if (rc)
        s->last_fail_cause = CALL_FAIL_ERROR_UNSPECIFIED;
    return rc;
}

int voice_answer(int slot)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    int id, rc;

    if (!s)
        return -EINVAL;

    id = find_call_by_state(slot, 4 /* INCOMING */);
    if (!id)
        id = find_call_by_state(slot, 5 /* WAITING */);
    if (!id)
        id = 1;
    msg_init(&req, VOICE_ANSWER_CALL);
    msg_add8(&req, 0x01, (uint8_t)id);
    rc = voice_transact(s, &req, &resp, 10000);
    LOG("slot%d answer id=%d: %d", slot + 1, id, rc);
    return rc;
}

int voice_hangup(int slot, int call_id)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    int rc;

    if (!s)
        return -EINVAL;

    msg_init(&req, VOICE_END_CALL);
    msg_add8(&req, 0x01, (uint8_t)call_id);
    rc = voice_transact(s, &req, &resp, 10000);
    LOG("slot%d hangup id=%d: %d", slot + 1, call_id, rc);
    return rc;
}

static int manage_calls(int slot, uint8_t sups_type, int call_id)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    int rc;

    if (!s)
        return -EINVAL;

    msg_init(&req, VOICE_MANAGE_CALLS);
    msg_add8(&req, 0x01, sups_type);
    if (call_id > 0)
        msg_add8(&req, 0x10, (uint8_t)call_id);
    rc = voice_transact(s, &req, &resp, 10000);
    LOG("slot%d manage_calls type=%u id=%d: %d", slot + 1, sups_type, call_id, rc);
    return rc;
}

int voice_reject(int slot)
{
    int id = find_call_by_state(slot, 4 /* INCOMING */);
    int rc;

    if (!id)
        id = find_call_by_state(slot, 5 /* WAITING */);
    rc = manage_calls(slot, SUPS_RELEASE_HELD_OR_WAITING, 0);
    if (rc && id > 0)
        rc = voice_hangup(slot, id);
    return rc;
}

int voice_hangup_waiting_or_bg(int slot)
{
    return manage_calls(slot, SUPS_RELEASE_HELD_OR_WAITING, 0);
}

int voice_hangup_fg_resume_bg(int slot)
{
    return manage_calls(slot, SUPS_RELEASE_ACTIVE_ACCEPT_HELD, 0);
}

int voice_switch_calls(int slot)
{
    return manage_calls(slot, SUPS_HOLD_ACTIVE_ACCEPT_WAITING, 0);
}

int voice_separate(int slot, int call_id)
{
    return manage_calls(slot, SUPS_HOLD_ALL_EXCEPT_SPECIFIED, call_id);
}

int voice_conference(int slot)
{
    return manage_calls(slot, SUPS_MAKE_CONFERENCE_CALL, 0);
}

int voice_send_dtmf(int slot, const char *digits)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    uint8_t payload[64];
    size_t n;
    int id;

    if (!s || !digits || !digits[0])
        return -EINVAL;

    n = strlen(digits);
    if (n > sizeof(payload) - 2)
        n = sizeof(payload) - 2;
    id = find_call_by_state(slot, 0 /* ACTIVE */);
    payload[0] = id > 0 ? (uint8_t)id : 0xff;
    payload[1] = (uint8_t)n;
    memcpy(payload + 2, digits, n);

    msg_init(&req, VOICE_BURST_DTMF);
    msg_add(&req, 0x01, payload, (uint16_t)(2 + n));
    return voice_transact(s, &req, &resp, 5000);
}

int voice_start_dtmf(int slot, char digit)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    uint8_t payload[2];
    int id;

    if (!s || !digit)
        return -EINVAL;

    id = find_call_by_state(slot, 0 /* ACTIVE */);
    payload[0] = id > 0 ? (uint8_t)id : 0xff;
    payload[1] = (uint8_t)digit;

    msg_init(&req, VOICE_START_CONT_DTMF);
    msg_add(&req, 0x01, payload, sizeof(payload));
    return voice_transact(s, &req, &resp, 5000);
}

int voice_stop_dtmf(int slot)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    int id;

    if (!s)
        return -EINVAL;

    id = find_call_by_state(slot, 0 /* ACTIVE */);
    msg_init(&req, VOICE_STOP_CONT_DTMF);
    msg_add8(&req, 0x01, id > 0 ? (uint8_t)id : 0xff);
    return voice_transact(s, &req, &resp, 5000);
}

int voice_send_ussd(int slot, const char *ussd)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;
    uint8_t payload[184];
    size_t n;
    uint16_t cmd;

    if (!s || !ussd || !ussd[0])
        return -EINVAL;

    n = strlen(ussd);
    if (n > sizeof(payload) - 2)
        n = sizeof(payload) - 2;
    payload[0] = 0x01; /* ASCII */
    payload[1] = (uint8_t)n;
    memcpy(payload + 2, ussd, n);

    cmd = s->ussd_pending ? VOICE_ANSWER_USSD : VOICE_ORIG_USSD_NO_WAIT;
    s->ussd_pending = false;
    msg_init(&req, cmd);
    msg_add(&req, 0x01, payload, (uint16_t)(2 + n));
    return voice_transact(s, &req, &resp, 15000);
}

int voice_cancel_ussd(int slot)
{
    struct voice_slot *s = get_slot(slot);
    struct qmi_msg req, resp;

    if (!s)
        return -EINVAL;

    s->ussd_pending = false;
    msg_init(&req, VOICE_CANCEL_USSD);
    return voice_transact(s, &req, &resp, 5000);
}

int voice_get_last_fail_cause(int slot)
{
    struct voice_slot *s = get_slot(slot);
    return s ? s->last_fail_cause : CALL_FAIL_NORMAL;
}

void voice_set_mute(int slot, bool mute)
{
    struct voice_slot *s = get_slot(slot);
    if (s)
        s->muted = mute;
}

bool voice_get_mute(int slot)
{
    struct voice_slot *s = get_slot(slot);
    return s ? s->muted : false;
}
