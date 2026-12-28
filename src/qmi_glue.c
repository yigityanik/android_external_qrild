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

#include "libqril.h"
#include "qmi_dms.h"
#include "qmi_nas.h"
#include "qmi_uim.h"
#include "qmi_wms.h"

#include "qmi_glue.h"

#define QMI_DMS_BIND_SUBSCRIPTION 0x0054
#define QMI_NAS_BIND_SUBSCRIPTION 0x0045
#define QMI_WMS_BIND_SUBSCRIPTION 0x004c

struct sub_chan {
	int sock;
	uint32_t node;
	uint32_t port;
	uint16_t txn;
	pthread_mutex_t lock;
	pthread_cond_t cond;
	bool shared_rx;
	uint16_t wait_txn;
	bool rx_done;
	uint8_t rx_buf[1024];
	size_t rx_len;
};

static struct glue_callbacks callbacks;
static uint32_t sms_transaction_id[2];
static bool sms_needs_ack[2];
static int glue_num_slots = 1;
static int active_slot;

static struct sub_chan sub1_dms = {
	.sock = -1,
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static struct sub_chan sub1_nas = {
	.sock = -1,
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static struct sub_chan sub1_nas_ind = {
	.sock = -1,
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static struct sub_chan sub1_wms = {
	.sock = -1,
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static pthread_t sub1_thread;
static pthread_mutex_t plmn_lock = PTHREAD_MUTEX_INITIALIZER;

static int64_t now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int qmi_buf_result(const uint8_t *buf, size_t len)
{
	size_t off = sizeof(struct qmi_header);

	while (off + 3 <= len) {
		uint8_t type = buf[off];
		uint16_t tlen = (uint16_t)(buf[off + 1] | (buf[off + 2] << 8));

		if (off + 3 + tlen > len)
			break;
		if (type == 0x02 && tlen >= 4) {
			uint16_t res = (uint16_t)(buf[off + 3] | (buf[off + 4] << 8));
			uint16_t err = (uint16_t)(buf[off + 5] | (buf[off + 6] << 8));

			return res ? (int)err : 0;
		}
		off += 3 + tlen;
	}
	return -EPROTO;
}

static int sub_open(struct sub_chan *c, uint32_t service)
{
	struct qrtr_packet pkt;
	struct sockaddr_qrtr sq;
	socklen_t sl;
	char buf[256];
	int found = 0, n;
	int sock = qrtr_open(0);

	if (sock < 0)
		return -ENODEV;
	if (qrtr_new_lookup(sock, service, 0, 0) < 0) {
		qrtr_close(sock);
		return -ENODEV;
	}
	while (!found && qrtr_poll(sock, 2000) > 0) {
		sl = sizeof(sq);
		n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&sq, &sl);
		if (n < 0 || qrtr_decode(&pkt, buf, (size_t)n, &sq) ||
		    pkt.type != QRTR_TYPE_NEW_SERVER)
			continue;
		if (!pkt.service && !pkt.node && !pkt.port)
			break;
		c->node = pkt.node;
		c->port = pkt.port;
		found = 1;
	}
	qrtr_close(sock);
	if (!found)
		return -ENODEV;
	c->sock = qrtr_open(0);
	return c->sock < 0 ? -ENODEV : 0;
}

static int sub_transact_raw(struct sub_chan *c, uint8_t *tx, size_t tx_len,
			    uint8_t *rx, size_t rx_max, size_t *rx_len)
{
	struct qmi_header *thdr = (struct qmi_header *)tx;
	uint16_t txn;
	int rc;

	pthread_mutex_lock(&c->lock);
	if (c->sock < 0) {
		pthread_mutex_unlock(&c->lock);
		return -ENODEV;
	}
	txn = ++c->txn ? c->txn : ++c->txn;
	thdr->txn_id = txn;

	if (c->shared_rx) {
		struct timespec ts;
		bool got;

		c->wait_txn = txn;
		c->rx_done = false;
		if (qrtr_sendto(c->sock, c->node, c->port, tx, (unsigned int)tx_len) < 0) {
			c->wait_txn = 0;
			pthread_mutex_unlock(&c->lock);
			return -EIO;
		}
		clock_gettime(CLOCK_REALTIME, &ts);
		ts.tv_sec += 5;
		while (!c->rx_done) {
			if (pthread_cond_timedwait(&c->cond, &c->lock, &ts) == ETIMEDOUT)
				break;
		}
		got = c->rx_done;
		if (got) {
			size_t copy = c->rx_len < rx_max ? c->rx_len : rx_max;

			memcpy(rx, c->rx_buf, copy);
			*rx_len = copy;
		}
		c->wait_txn = 0;
		c->rx_done = false;
		pthread_mutex_unlock(&c->lock);
		return got ? 0 : -ETIMEDOUT;
	}

	if (qrtr_sendto(c->sock, c->node, c->port, tx, (unsigned int)tx_len) < 0) {
		pthread_mutex_unlock(&c->lock);
		return -EIO;
	}
	{
		int64_t end = now_ms() + 5000;

		for (;;) {
			int64_t left = end - now_ms();
			uint32_t node, port;
			struct qmi_header *rhdr;
			int n;

			if (left <= 0) {
				rc = -ETIMEDOUT;
				break;
			}
			if (qrtr_poll(c->sock, (unsigned int)left) <= 0) {
				rc = -ETIMEDOUT;
				break;
			}
			n = qrtr_recvfrom(c->sock, rx, (unsigned int)rx_max, &node, &port);
			if (n < 0) {
				rc = -errno;
				break;
			}
			if (node != c->node || port != c->port ||
			    (size_t)n < sizeof(struct qmi_header))
				continue;
			rhdr = (struct qmi_header *)rx;
			if (rhdr->type == QMI_RESPONSE && rhdr->txn_id == txn) {
				*rx_len = (size_t)n;
				rc = 0;
				break;
			}
		}
	}
	pthread_mutex_unlock(&c->lock);
	return rc;
}

static int sub_bind(struct sub_chan *c, uint16_t msg_id, const void *val, uint16_t vlen)
{
	uint8_t tx[32], rx[256];
	struct qmi_header *hdr = (struct qmi_header *)tx;
	size_t rx_len = 0;
	int rc;

	hdr->type = QMI_REQUEST;
	hdr->txn_id = 0;
	hdr->msg_id = msg_id;
	hdr->msg_len = (uint16_t)(3 + vlen);
	tx[sizeof(*hdr)] = 0x01;
	tx[sizeof(*hdr) + 1] = (uint8_t)(vlen & 0xff);
	tx[sizeof(*hdr) + 2] = (uint8_t)(vlen >> 8);
	memcpy(tx + sizeof(*hdr) + 3, val, vlen);

	rc = sub_transact_raw(c, tx, sizeof(*hdr) + 3 + vlen, rx, sizeof(rx), &rx_len);
	if (rc < 0)
		return rc;
	return qmi_buf_result(rx, rx_len);
}

static int sub_send_msg(struct sub_chan *c, struct qmi_message_header *req,
			struct qmi_message_header *resp)
{
	uint8_t tx[1024], rx[1024];
	size_t rx_len = 0;
	ssize_t tx_len, drc;
	int rc, qmi_rc;

	if (!c || c->sock < 0)
		return -ENODEV;
	tx_len = qmi_encode_message2(tx, sizeof(tx), 1, req);
	if (tx_len < 0)
		return (int)tx_len;
	rc = sub_transact_raw(c, tx, (size_t)tx_len, rx, sizeof(rx), &rx_len);
	if (rc < 0)
		return rc;
	qmi_rc = qmi_buf_result(rx, rx_len);
	if (resp) {
		drc = qmi_decode_message2(rx, rx_len, resp);
		if (drc < 0 && !qmi_rc)
			return (int)drc;
	}
	return qmi_rc;
}

static struct sub_chan *sub1_chan_for(enum qmi_service service)
{
	switch (service) {
	case QMI_SERVICE_DMS:
		return &sub1_dms;
	case QMI_SERVICE_NAS:
		return &sub1_nas;
	case QMI_SERVICE_WMS:
		return &sub1_wms;
	default:
		return NULL;
	}
}

static int send_msg_sync(int slot, struct qmi_message_header *req,
			 struct qmi_message_header *resp)
{
	if (slot <= 0)
		return libqril_send_message_sync(req, resp);
	return sub_send_msg(sub1_chan_for(req->service), req, resp);
}

static int send_basic_sync(int slot, enum qmi_service service, uint16_t msg_id,
			   struct qmi_message_header *resp)
{
	struct qmi_message_header req = {
		.qmi_header = { QMI_REQUEST, 0, msg_id, 0 },
		.service = service,
	};

	if (slot <= 0)
		return libqril_send_basic_request_sync(service, msg_id, resp);
	return sub_send_msg(sub1_chan_for(service), &req, resp);
}

static int send_ack_sync(int slot, struct qmi_message_header *req)
{
	if (slot <= 0)
		return libqril_send_message_ack_sync(req);
	return sub_send_msg(sub1_chan_for(req->service), req, NULL);
}

static uint8_t slot_gw_session(int slot)
{
	if (glue_num_slots <= 1)
		return QMI_UIM_SESSION_TYPE_PRIMARY_GW_PROVISIONING;
	return slot == 1 ? QMI_UIM_SESSION_TYPE_SECONDARY_GW_PROVISIONING
			 : QMI_UIM_SESSION_TYPE_PRIMARY_GW_PROVISIONING;
}

static uint8_t slot_card_session(int slot)
{
	if (glue_num_slots <= 1)
		return active_slot == 1 ? 7 : 6;
	return slot == 1 ? 7 : 6;
}

static void handle_wms_event(int slot, struct qmi_header *hdr, size_t len)
{
	struct wms_event_report_ind *ind = WMS_EVENT_REPORT_IND_NEW;
	int rc;

	memset((char *)ind + sizeof(ind->hdr), 0, sizeof(*ind) - sizeof(ind->hdr));
	rc = qmi_decode_message2(hdr, len, &ind->hdr);
	if (rc < 0 || !ind->transfer_route_valid) {
		log_error("WMS event report without a transferred message (%d)", rc);
		free(ind);
		return;
	}

	sms_transaction_id[slot] = ind->transfer_route.transaction_id;
	sms_needs_ack[slot] = ind->transfer_route.ack_indicator == 0;
	log_info("slot%d new SMS: fmt %u, %u bytes, transaction %u, ack %d", slot + 1,
		 ind->transfer_route.format, ind->transfer_route.data_len,
		 sms_transaction_id[slot], sms_needs_ack[slot]);
	if (callbacks.new_sms)
		callbacks.new_sms(slot, ind->transfer_route.data, (int)ind->transfer_route.data_len);
	free(ind);
}

static void copy_str(char *dst, int len, const char *src, uint32_t src_len)
{
	uint32_t n = src_len < (uint32_t)(len - 1) ? src_len : (uint32_t)(len - 1);

	memcpy(dst, src, n);
	dst[n] = '\0';
}

static void on_indication(void *data, enum qmi_service service, struct qmi_header *hdr,
			  size_t len)
{
	int i;

	if (service == QMI_SERVICE_NAS) {
		if (hdr->msg_id == QMI_NAS_SERVING_SYSTEM_REPORT && callbacks.serving_changed)
			callbacks.serving_changed(0);
		else if (hdr->msg_id == QMI_NAS_SIGNAL_INFO_REPORT && callbacks.signal_changed)
			callbacks.signal_changed(0);
	} else if (service == QMI_SERVICE_WMS) {
		if (hdr->msg_id == QMI_WMS_EVENT_REPORT)
			handle_wms_event(0, hdr, len);
	} else if (service == QMI_SERVICE_UIM) {
		if (callbacks.sim_changed) {
			for (i = 0; i < glue_num_slots; i++)
				callbacks.sim_changed(i);
		}
	}
}

static void *sub1_ind_loop(void *arg)
{
	struct pollfd fds[2];
	uint8_t buf[1024];

	(void)arg;
	for (;;) {
		int nfds = 0;

		if (sub1_nas_ind.sock >= 0) {
			fds[nfds].fd = sub1_nas_ind.sock;
			fds[nfds].events = POLLIN;
			nfds++;
		}
		if (sub1_wms.sock >= 0) {
			fds[nfds].fd = sub1_wms.sock;
			fds[nfds].events = POLLIN;
			nfds++;
		}
		if (!nfds)
			break;
		if (poll(fds, (nfds_t)nfds, -1) <= 0)
			continue;

		for (int i = 0; i < nfds; i++) {
			uint32_t node, port;
			struct qmi_header *hdr;
			int n;

			if (!(fds[i].revents & POLLIN))
				continue;
			n = qrtr_recvfrom(fds[i].fd, buf, sizeof(buf), &node, &port);
			if (n < (int)sizeof(struct qmi_header))
				continue;
			hdr = (struct qmi_header *)buf;

			if (fds[i].fd == sub1_nas_ind.sock) {
				if (hdr->type != QMI_INDICATION)
					continue;
				if (hdr->msg_id == QMI_NAS_SERVING_SYSTEM_REPORT &&
				    callbacks.serving_changed)
					callbacks.serving_changed(1);
				else if (hdr->msg_id == QMI_NAS_SIGNAL_INFO_REPORT &&
					 callbacks.signal_changed)
					callbacks.signal_changed(1);
			} else if (fds[i].fd == sub1_wms.sock) {
				if (hdr->type == QMI_INDICATION &&
				    hdr->msg_id == QMI_WMS_EVENT_REPORT) {
					handle_wms_event(1, hdr, (size_t)n);
				} else if (hdr->type == QMI_RESPONSE) {
					pthread_mutex_lock(&sub1_wms.lock);
					if (sub1_wms.wait_txn &&
					    hdr->txn_id == sub1_wms.wait_txn) {
						memcpy(sub1_wms.rx_buf, buf, (size_t)n);
						sub1_wms.rx_len = (size_t)n;
						sub1_wms.rx_done = true;
						pthread_cond_signal(&sub1_wms.cond);
					}
					pthread_mutex_unlock(&sub1_wms.lock);
				}
			}
		}
	}
	return NULL;
}

static struct libqril_events events = {
	.on_qmi_indication = on_indication,
};

static int register_nas_indications(struct sub_chan *chan)
{
	struct nas_register_indications_req *req = NAS_REGISTER_INDICATIONS_REQ_NEW;
	int rc;

	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	req->serving_system_events = true;
	req->signal_info = true;
	req->current_plmn_name = true;
	req->subscription_info = true;
	req->network_time = true;

	rc = chan ? sub_send_msg(chan, &req->hdr, NULL) : libqril_send_message_ack_sync(&req->hdr);
	free(req);
	return rc;
}

static int setup_sms(int slot)
{
	struct wms_set_routes_req *routes = WMS_SET_ROUTES_REQ_NEW;
	struct wms_set_event_report_req *ev = WMS_SET_EVENT_REPORT_REQ_NEW;
	int rc, i;

	memset((char *)routes + sizeof(routes->hdr), 0, sizeof(*routes) - sizeof(routes->hdr));
	routes->routes_len = 5;
	for (i = 0; i < 5; i++) {
		routes->routes[i].message_type = 0;
		routes->routes[i].message_class = i;
		routes->routes[i].storage = QMI_WMS_STORAGE_TYPE_NONE;
		routes->routes[i].receipt_action = QMI_WMS_RECEIPT_ACTION_TRANSFER_ONLY;
	}
	routes->transfer_status_report_valid = true;
	routes->transfer_status_report = 1;
	rc = send_ack_sync(slot, &routes->hdr);
	if (rc)
		log_error("slot%d failed to set SMS routes: %d", slot + 1, rc);
	free(routes);

	memset((char *)ev + sizeof(ev->hdr), 0, sizeof(*ev) - sizeof(ev->hdr));
	ev->new_mt_message_indicator_valid = true;
	ev->new_mt_message_indicator = 1;
	rc = send_ack_sync(slot, &ev->hdr);
	if (rc)
		log_error("slot%d failed to enable SMS event reports: %d", slot + 1, rc);
	free(ev);
	return rc;
}

static int register_uim_indications(void)
{
	struct uim_event_registration_req *req = UIM_EVENT_REGISTRATION_REQ_NEW;
	int rc;

	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	req->event_mask = 0x01;
	rc = libqril_send_message_ack_sync(&req->hdr);
	free(req);
	return rc;
}

static void init_secondary_sub(void)
{
	uint32_t dms_sub2 = 2;
	uint32_t wms_sub2 = 1;
	uint8_t sub1_u8 = 1;
	int rc;

	if (sub_open(&sub1_dms, QMI_SERVICE_DMS) == 0) {
		rc = sub_bind(&sub1_dms, QMI_DMS_BIND_SUBSCRIPTION, &dms_sub2, sizeof(dms_sub2));
		log_info("sub1 DMS bind: %d", rc);
	}
	if (sub_open(&sub1_nas, QMI_SERVICE_NAS) == 0) {
		rc = sub_bind(&sub1_nas, QMI_NAS_BIND_SUBSCRIPTION, &sub1_u8, sizeof(sub1_u8));
		log_info("sub1 NAS bind: %d", rc);
		rc = glue_set_mode_pref_lte(1);
		if (rc)
			log_error("slot2 failed to set mode preference: %d", rc);
	}
	if (sub_open(&sub1_nas_ind, QMI_SERVICE_NAS) == 0) {
		rc = sub_bind(&sub1_nas_ind, QMI_NAS_BIND_SUBSCRIPTION, &sub1_u8, sizeof(sub1_u8));
		if (!rc)
			rc = register_nas_indications(&sub1_nas_ind);
		if (rc)
			log_error("slot2 failed to register NAS indications: %d", rc);
	}
	if (sub_open(&sub1_wms, QMI_SERVICE_WMS) == 0) {
		rc = sub_bind(&sub1_wms, QMI_WMS_BIND_SUBSCRIPTION, &wms_sub2, sizeof(wms_sub2));
		log_info("sub1 WMS bind: %d", rc);
		if (!rc)
			setup_sms(1);
		sub1_wms.shared_rx = true;
	}
	if (sub1_nas_ind.sock >= 0 || sub1_wms.sock >= 0) {
		if (pthread_create(&sub1_thread, NULL, sub1_ind_loop, NULL) == 0)
			pthread_detach(sub1_thread);
	}
}

int glue_init(const struct glue_callbacks *cb, int num_slots)
{
	struct glue_card card;
	int rc, i;

	callbacks = *cb;
	glue_num_slots = num_slots > 1 ? 2 : 1;
	libqril_init();
	libqril_wait_for_service_discovery();
	libqril_register_event_handlers(&events, NULL);

	rc = glue_set_online(true);
	if (rc)
		log_error("Failed to bring the modem online: %d", rc);

	rc = glue_set_mode_pref_lte(0);
	if (rc)
		log_error("Failed to set the mode preference: %d", rc);

	rc = register_nas_indications(NULL);
	if (rc)
		log_error("Failed to register NAS indications: %d", rc);

	rc = register_uim_indications();
	if (rc)
		log_error("Failed to register UIM indications: %d", rc);

	setup_sms(0);

	if (glue_num_slots > 1)
		init_secondary_sub();

	for (i = 0; i < glue_num_slots; i++)
		glue_get_card(i, &card);

	return 0;
}

int glue_set_online(bool online)
{
	struct dms_set_operating_mode_req *req = DMS_SET_OPERATING_MODE_REQ_NEW;
	int rc, tries;

	req->mode = online ? 0 : 1;
	for (tries = 0; tries < 20; tries++) {
		rc = libqril_send_message_ack_sync(&req->hdr);
		if (rc >= 0)
			break;
		usleep(500000);
	}
	free(req);
	return rc;
}

int glue_get_online(bool *online)
{
	struct dms_get_operating_mode_resp *resp = DMS_GET_OPERATING_MODE_RESP_NEW;
	int rc;

	rc = libqril_send_basic_request_sync(QMI_SERVICE_DMS, QMI_DMS_GET_OPERATING_MODE,
					     &resp->hdr);
	if (!rc)
		*online = resp->mode == 0;
	free(resp);
	return rc;
}

int glue_set_mode_pref_lte(int slot)
{
	struct nas_set_system_prefs *req = NAS_SET_SYSTEM_PREFS_NEW;
	int rc;

	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	req->mode_preference_valid = true;
	req->mode_preference = 0x04 | 0x08 | 0x10;
	rc = send_ack_sync(slot, &req->hdr);
	free(req);
	return rc;
}

int glue_get_ids(int slot, char *imei, char *imeisv, int len)
{
	struct dms_get_ids_resp *resp = DMS_GET_IDS_RESP_NEW;
	int rc;

	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = send_basic_sync(slot, QMI_SERVICE_DMS, QMI_DMS_GET_IDS, &resp->hdr);
	if (!rc) {
		snprintf(imei, len, "%s", resp->imei);
		snprintf(imeisv, len, "%s", resp->imei_ver);
	}
	free(resp);
	return rc;
}

int glue_get_revision(char *rev, int len)
{
	struct dms_get_revision_resp *resp = DMS_GET_REVISION_RESP_NEW;
	int rc;

	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = libqril_send_basic_request_sync(QMI_SERVICE_DMS, QMI_DMS_GET_REVISION, &resp->hdr);
	if (!rc)
		snprintf(rev, len, "%s", resp->revision);
	free(resp);
	return rc;
}

static int read_ef_imsi(int slot, uint8_t df_lo, uint8_t df_hi, char *imsi, int len)
{
	static const char digits[] = "0123456789";
	struct uim_read_transparent_req *req = UIM_READ_TRANSPARENT_REQ_NEW;
	struct uim_read_transparent_resp *resp = UIM_READ_TRANSPARENT_RESP_NEW;
	int rc, i, n = 0;

	imsi[0] = '\0';
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session.type = slot_gw_session(slot);
	req->file.file_id = 0x6f07;
	req->file.path_len = 4;
	req->file.path[0] = 0x00;
	req->file.path[1] = 0x3f;
	req->file.path[2] = df_lo;
	req->file.path[3] = df_hi;

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (!rc && resp->read_result_valid && resp->read_result_len >= 2) {
		int nbytes = resp->read_result[0];

		if (nbytes >= 1 && 1 + nbytes <= (int)resp->read_result_len) {
			uint8_t d0 = resp->read_result[1] >> 4;

			if (d0 < 10 && n < len - 1)
				imsi[n++] = digits[d0];
			for (i = 2; i <= nbytes && n < len - 1; i++) {
				uint8_t lo = resp->read_result[i] & 0xf;
				uint8_t hi = resp->read_result[i] >> 4;

				if (lo < 10 && n < len - 1)
					imsi[n++] = digits[lo];
				if (hi < 10 && n < len - 1)
					imsi[n++] = digits[hi];
			}
			imsi[n] = '\0';
		}
	}
	free(req);
	free(resp);
	return (!rc && imsi[0]) ? 0 : (rc ? rc : -ENODATA);
}

int glue_get_imsi(int slot, char *imsi, int len)
{
	struct dms_uim_get_imsi *resp;
	int rc;

	if (read_ef_imsi(slot, 0xff, 0x7f, imsi, len) == 0)
		return 0;
	if (read_ef_imsi(slot, 0x20, 0x7f, imsi, len) == 0)
		return 0;

	resp = DMS_UIM_GET_IMSI_NEW;
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = send_basic_sync(slot, QMI_SERVICE_DMS, QMI_DMS_UIM_GET_IMSI, &resp->hdr);
	if (!rc)
		snprintf(imsi, len, "%s", resp->imsi);
	free(resp);
	return rc;
}

int glue_get_iccid(int slot, char *iccid, int len)
{
	static const char digits[] = "0123456789";
	struct uim_read_transparent_req *req = UIM_READ_TRANSPARENT_REQ_NEW;
	struct uim_read_transparent_resp *resp = UIM_READ_TRANSPARENT_RESP_NEW;
	int rc, i, n = 0;

	iccid[0] = '\0';
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	req->session.type = slot_card_session(slot);
	req->file.file_id = 0x2fe2;
	req->file.path_len = 2;
	req->file.path[0] = 0x00;
	req->file.path[1] = 0x3f;

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (!rc && resp->read_result_valid) {
		for (i = 0; i < (int)resp->read_result_len && n < len - 2; i++) {
			uint8_t lo = resp->read_result[i] & 0xf, hi = resp->read_result[i] >> 4;

			if (lo < 10)
				iccid[n++] = digits[lo];
			if (hi < 10)
				iccid[n++] = digits[hi];
		}
		iccid[n] = '\0';
	}
	free(req);
	free(resp);
	return rc;
}

int glue_get_msisdn(char *msisdn, int len)
{
	struct dms_get_msisdn *resp = DMS_GET_MSISDN_NEW;
	int rc;

	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = libqril_send_basic_request_sync(QMI_SERVICE_DMS, QMI_DMS_GET_MSISDN, &resp->hdr);
	if (!rc)
		snprintf(msisdn, len, "%s", resp->msisdn);
	free(resp);
	return rc;
}

int glue_get_signal(int slot, struct glue_signal *s)
{
	struct nas_get_signal_info *resp = NAS_GET_SIGNAL_INFO_NEW;
	int rc;

	memset(s, 0, sizeof(*s));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = send_basic_sync(slot, QMI_SERVICE_NAS, QMI_NAS_GET_SIGNAL_INFO, &resp->hdr);
	if (!rc) {
		s->gsm_valid = resp->gsm_valid;
		s->gsm_rssi = resp->gsm;
		s->wcdma_valid = resp->wcdma_valid;
		s->wcdma_rssi = resp->wcdma.rssi;
		s->wcdma_ecio = resp->wcdma.ecio;
		s->lte_valid = resp->lte_valid;
		s->lte_rssi = resp->lte.rssi;
		s->lte_rsrq = resp->lte.rsrq;
		s->lte_rsrp = resp->lte.rsrp;
		s->lte_snr = resp->lte.snr;
	}
	free(resp);
	return rc;
}

static bool is_printable_ascii(const char *s)
{
	const unsigned char *p = (const unsigned char *)s;

	if (!*p)
		return false;
	for (; *p; p++) {
		if (*p < 0x20 || *p > 0x7e)
			return false;
	}
	return true;
}

static void decode_gsm7(char *dst, int len, const uint8_t *src, size_t src_len)
{
	int max_chars = (int)(src_len * 8 / 7);
	int i, n = 0;

	for (i = 0; i < max_chars && n < len - 1; i++) {
		size_t bit = (size_t)i * 7;
		size_t bi = bit / 8;
		unsigned int sh = bit % 8;
		uint8_t v = (src[bi] >> sh) & 0x7f;

		if (sh > 1 && bi + 1 < src_len)
			v |= (src[bi + 1] << (8 - sh)) & 0x7f;
		if (v == 0x0d || v == 0x00)
			break;
		if (v >= 0x20 && v <= 0x7e)
			dst[n++] = (char)v;
	}
	while (n > 0 && dst[n - 1] == ' ')
		n--;
	dst[n] = '\0';
}

int glue_get_serving(int slot, struct glue_serving *s)
{
	struct nas_serving_system_resp *resp = NAS_SERVING_SYSTEM_RESP_NEW;
	int rc;

	memset(s, 0, sizeof(*s));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = send_basic_sync(slot, QMI_SERVICE_NAS, QMI_NAS_SERVING_SYSTEM_REPORT, &resp->hdr);
	if (!rc) {
		if (resp->system_valid) {
			s->reg_state = resp->system.registration_state;
			s->cs_attached = resp->system.cs_attach_state;
			s->ps_attached = resp->system.ps_attach_state;
			s->rat = resp->system.radio_interfaces_len ? resp->system.radio_interfaces[0]
								   : GLUE_RAT_NONE;
		}
		s->plmn_valid = resp->plmn_valid;
		if (resp->plmn_valid) {
			s->mcc = resp->plmn.mcc;
			s->mnc = resp->plmn.mnc;
			if (is_printable_ascii(resp->plmn.description)) {
				snprintf(s->description, sizeof(s->description), "%s",
					 resp->plmn.description);
			} else {
				char short_name[65];

				glue_get_plmn_name(slot, s->mcc, s->mnc, s->description, short_name,
						   sizeof(s->description));
				if (!s->description[0] && resp->plmn.description[0])
					decode_gsm7(s->description, sizeof(s->description),
						    (const uint8_t *)resp->plmn.description,
						    strlen(resp->plmn.description));
			}
		}
		s->lac_valid = resp->lac_valid;
		s->lac = resp->lac;
		s->cid_valid = resp->cid_valid;
		s->cid = (int)resp->cid;
	}
	free(resp);
	return rc;
}

static int find_gw_app(const struct uim_card_status_cards *card)
{
	int i, fallback = -1;

	for (i = 0; i < card->applications_len && i < 4; i++) {
		if (card->applications[i].type == 2)
			return i;
		if (card->applications[i].type == 1 && fallback < 0)
			fallback = i;
	}
	return fallback >= 0 ? fallback : (card->applications_len ? 0 : -1);
}

static int provision_gw_app(int card_idx, uint8_t session_type,
			    const struct uim_card_status_cards_applications *app)
{
	struct uim_change_provisioning_session_req *req = UIM_CHANGE_PROVISIONING_SESSION_REQ_NEW;
	struct uim_change_provisioning_session_resp *resp = UIM_CHANGE_PROVISIONING_SESSION_RESP_NEW;
	uint8_t aid_len = app->application_identifier_value_len;
	int rc;

	if (aid_len > sizeof(req->application_information.application_identifier_value))
		aid_len = sizeof(req->application_information.application_identifier_value);
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session_change_valid = true;
	req->session_change.session_type = session_type;
	req->session_change.activate = 1;
	req->application_information_valid = true;
	req->application_information.slot = (uint8_t)(card_idx + 1);
	req->application_information.application_identifier_value_len = aid_len;
	memcpy(req->application_information.application_identifier_value,
	       app->application_identifier_value, aid_len);

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	log_info("provision card %d session %u: rc=%d", card_idx + 1, session_type, rc);
	free(req);
	free(resp);
	return rc;
}

int glue_get_card(int slot, struct glue_card *c)
{
	struct uim_get_card_status_resp *resp = UIM_GET_CARD_STATUS_RESP_NEW;
	struct uim_card_status_cards *card;
	struct uim_card_status_cards_applications *app;
	uint16_t gw_idx;
	uint8_t session_type;
	int rc, i, card_idx = 0, app_idx;

	memset(c, 0, sizeof(*c));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = libqril_send_basic_request_sync(QMI_SERVICE_UIM, QMI_UIM_GET_CARD_STATUS, &resp->hdr);
	if (rc || !resp->status_valid || !resp->status.cards_len) {
		free(resp);
		return rc ? rc : -ENODEV;
	}

	if (glue_num_slots <= 1) {
		for (i = 0; i < resp->status.cards_len && i < 2; i++) {
			if (resp->status.cards[i].card_state == QMI_UIM_CARD_STATE_PRESENT) {
				card_idx = i;
				break;
			}
		}
		active_slot = card_idx;
		gw_idx = resp->status.index_gw_primary;
		session_type = QMI_UIM_SESSION_TYPE_PRIMARY_GW_PROVISIONING;
	} else {
		if (slot < 0 || slot >= resp->status.cards_len || slot >= 2) {
			free(resp);
			return 0;
		}
		card_idx = slot;
		gw_idx = slot == 1 ? resp->status.index_gw_secondary
				   : resp->status.index_gw_primary;
		session_type = slot_gw_session(slot);
	}

	card = &resp->status.cards[card_idx];
	app_idx = find_gw_app(card);

	if (card->card_state == QMI_UIM_CARD_STATE_PRESENT && app_idx >= 0 &&
	    gw_idx == 0xffff &&
	    card->applications[app_idx].state == QMI_UIM_CARD_APPLICATION_STATE_DETECTED &&
	    provision_gw_app(card_idx, session_type, &card->applications[app_idx]) == 0) {
		usleep(200000);
		memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
		if (libqril_send_basic_request_sync(QMI_SERVICE_UIM, QMI_UIM_GET_CARD_STATUS,
						    &resp->hdr) == 0 &&
		    resp->status_valid && card_idx < resp->status.cards_len) {
			card = &resp->status.cards[card_idx];
			app_idx = find_gw_app(card);
		}
	}

	c->card_state = card->card_state;
	c->present = card->card_state == QMI_UIM_CARD_STATE_PRESENT;
	c->upin_state = card->upin_state;
	if (app_idx >= 0) {
		app = &card->applications[app_idx];
		c->app_type = app->type;
		c->app_state = app->state;
		c->perso_state = app->personalization_state;
		c->pin1_state = app->pin1_state;
		c->pin2_state = app->pin2_state;
		c->upin_replaces_pin1 = app->upin_replaces_pin1;
		for (i = 0; i < app->application_identifier_value_len && i < 16; i++)
			sprintf(c->aid + 2 * i, "%02x", app->application_identifier_value[i]);
	}
	free(resp);
	return 0;
}

static size_t copy_pin_bytes(uint8_t *dst, size_t max, const char *src)
{
	size_t n = strlen(src);

	if (n > max)
		n = max;
	memcpy(dst, src, n);
	return n;
}

int glue_verify_pin(int slot, int pin_id, const char *pin, int *retries)
{
	struct uim_verify_pin_req *req = UIM_VERIFY_PIN_REQ_NEW;
	struct uim_pin_resp *resp = UIM_PIN_RESP_NEW(QMI_UIM_VERIFY_PIN);
	int rc;

	*retries = -1;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session.type = slot_gw_session(slot);
	req->info.pin_id = (uint8_t)pin_id;
	req->info.pin_len = (uint8_t)copy_pin_bytes(req->info.pin, sizeof(req->info.pin), pin);

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (resp->retries_valid)
		*retries = resp->retries.verify_left;
	free(req);
	free(resp);
	return rc;
}

int glue_unblock_pin(int slot, int pin_id, const char *puk, const char *new_pin, int *retries)
{
	struct uim_unblock_pin_req *req = UIM_UNBLOCK_PIN_REQ_NEW;
	struct uim_pin_resp *resp = UIM_PIN_RESP_NEW(QMI_UIM_UNBLOCK_PIN);
	int rc;

	*retries = -1;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session.type = slot_gw_session(slot);
	req->info.pin_id = (uint8_t)pin_id;
	req->info.puk_len = (uint8_t)copy_pin_bytes(req->info.puk, sizeof(req->info.puk), puk);
	req->info.new_pin_len =
		(uint8_t)copy_pin_bytes(req->info.new_pin, sizeof(req->info.new_pin), new_pin);

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (resp->retries_valid)
		*retries = resp->retries.unblock_left;
	free(req);
	free(resp);
	return rc;
}

int glue_change_pin(int slot, int pin_id, const char *old_pin, const char *new_pin, int *retries)
{
	struct uim_change_pin_req *req = UIM_CHANGE_PIN_REQ_NEW;
	struct uim_pin_resp *resp = UIM_PIN_RESP_NEW(QMI_UIM_CHANGE_PIN);
	int rc;

	*retries = -1;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session.type = slot_gw_session(slot);
	req->info.pin_id = (uint8_t)pin_id;
	req->info.old_pin_len =
		(uint8_t)copy_pin_bytes(req->info.old_pin, sizeof(req->info.old_pin), old_pin);
	req->info.new_pin_len =
		(uint8_t)copy_pin_bytes(req->info.new_pin, sizeof(req->info.new_pin), new_pin);

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (resp->retries_valid)
		*retries = resp->retries.verify_left;
	free(req);
	free(resp);
	return rc;
}

int glue_set_pin_protection(int slot, int pin_id, bool enable, const char *pin, int *retries)
{
	struct uim_set_pin_protection_req *req = UIM_SET_PIN_PROTECTION_REQ_NEW;
	struct uim_pin_resp *resp = UIM_PIN_RESP_NEW(QMI_UIM_SET_PIN_PROTECTION);
	int rc;

	*retries = -1;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->session.type = slot_gw_session(slot);
	req->info.pin_id = (uint8_t)pin_id;
	req->info.pin_operation = enable ? 1 : 0;
	req->info.pin_len = (uint8_t)copy_pin_bytes(req->info.pin, sizeof(req->info.pin), pin);

	rc = libqril_send_message_sync(&req->hdr, &resp->hdr);
	if (resp->retries_valid)
		*retries = resp->retries.verify_left;
	free(req);
	free(resp);
	return rc;
}

static void decode_name(char *dst, int len, uint8_t enc, const uint8_t *src, uint8_t src_len)
{
	int i, n = 0;

	if (enc == 1) {
		for (i = 0; i + 1 < src_len && n < len - 1; i += 2)
			dst[n++] = src[i + 1] ? '?' : (char)src[i];
	} else {
		for (i = 0; i < src_len && n < len - 1; i++)
			dst[n++] = (char)src[i];
	}
	dst[n] = '\0';
}

int glue_get_plmn_name(int slot, int mcc, int mnc, char *long_name, char *short_name, int len)
{
	static int cached_mcc[2] = { -1, -1 }, cached_mnc[2] = { -1, -1 };
	static char cached_long[2][128], cached_short[2][128];
	struct nas_get_plmn_name_req *req;
	struct nas_get_plmn_name_resp *resp;
	int s = slot == 1 ? 1 : 0;
	int rc;

	pthread_mutex_lock(&plmn_lock);
	if (mcc == cached_mcc[s] && mnc == cached_mnc[s]) {
		snprintf(long_name, len, "%s", cached_long[s]);
		snprintf(short_name, len, "%s", cached_short[s]);
		pthread_mutex_unlock(&plmn_lock);
		return 0;
	}
	pthread_mutex_unlock(&plmn_lock);

	req = NAS_GET_PLMN_NAME_REQ_NEW;
	resp = NAS_GET_PLMN_NAME_RESP_NEW;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->plmn.mcc = mcc;
	req->plmn.mnc = mnc;
	rc = send_msg_sync(s, &req->hdr, &resp->hdr);

	pthread_mutex_lock(&plmn_lock);
	if (!rc && resp->plmn_name_valid) {
		struct nas_eons_plmn_name *n = &resp->plmn_name;

		decode_name(cached_long[s], sizeof(cached_long[s]), n->long_name_encoding,
			    n->long_name, n->long_name_len);
		decode_name(cached_short[s], sizeof(cached_short[s]), n->short_name_encoding,
			    n->short_name, n->short_name_len);
		if (!cached_long[s][0])
			decode_name(cached_long[s], sizeof(cached_long[s]), n->sp_name_encoding,
				    n->sp_name, n->sp_name_len);
		if (!cached_short[s][0])
			snprintf(cached_short[s], sizeof(cached_short[s]), "%s", cached_long[s]);
		cached_mcc[s] = mcc;
		cached_mnc[s] = mnc;
		log_info("slot%d PLMN %d-%d name '%s' / '%s'", s + 1, mcc, mnc, cached_long[s],
			 cached_short[s]);
	} else if (!rc) {
		rc = -ENODATA;
	}
	snprintf(long_name, len, "%s",
		 cached_mcc[s] == mcc && cached_mnc[s] == mnc ? cached_long[s] : "");
	snprintf(short_name, len, "%s",
		 cached_mcc[s] == mcc && cached_mnc[s] == mnc ? cached_short[s] : "");
	pthread_mutex_unlock(&plmn_lock);

	free(req);
	free(resp);
	return rc;
}

int glue_sms_send(int slot, const uint8_t *pdu, int len, int *message_ref, int *cause)
{
	struct wms_raw_send_req *req = WMS_RAW_SEND_REQ_NEW;
	struct wms_raw_send_resp *resp = WMS_RAW_SEND_RESP_NEW;
	int rc;

	if (len > (int)sizeof(req->msg.data)) {
		free(req);
		free(resp);
		return -EINVAL;
	}

	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	req->msg.format = QMI_WMS_MESSAGE_FORMAT_GSM_WCDMA_POINT_TO_POINT;
	req->msg.data_len = len;
	memcpy(req->msg.data, pdu, len);

	rc = send_msg_sync(slot, &req->hdr, &resp->hdr);
	*message_ref = resp->message_id_valid ? resp->message_id : 0;
	*cause = resp->cause_code_valid ? resp->cause_code : -1;
	log_info("slot%d SMS send: rc %d ref %d cause %d", slot + 1, rc, *message_ref, *cause);
	free(req);
	free(resp);
	return rc;
}

int glue_sms_ack(int slot, bool success)
{
	struct wms_send_ack_req *req;
	int s = slot == 1 ? 1 : 0;
	int rc;

	if (!sms_needs_ack[s])
		return 0;

	req = WMS_SEND_ACK_REQ_NEW;
	memset((char *)req + sizeof(req->hdr), 0, sizeof(*req) - sizeof(req->hdr));
	req->information.transaction_id = sms_transaction_id[s];
	req->information.message_protocol = QMI_WMS_MESSAGE_PROTOCOL_WCDMA;
	req->information.success = success;
	if (!success) {
		req->failure_cause_valid = true;
		req->failure_cause = 3;
	}
	rc = send_ack_sync(s, &req->hdr);
	sms_needs_ack[s] = false;
	free(req);
	return rc;
}

int glue_get_smsc(int slot, char *smsc, int len)
{
	struct wms_get_smsc_address_resp *resp = WMS_GET_SMSC_ADDRESS_RESP_NEW;
	int rc;

	smsc[0] = '\0';
	memset((char *)resp + sizeof(resp->hdr), 0, sizeof(*resp) - sizeof(resp->hdr));
	rc = send_basic_sync(slot, QMI_SERVICE_WMS, QMI_WMS_GET_SMSC_ADDRESS, &resp->hdr);
	if (!rc && resp->smsc_valid)
		copy_str(smsc, len, (const char *)resp->smsc.address, resp->smsc.address_len);
	free(resp);
	return rc;
}
