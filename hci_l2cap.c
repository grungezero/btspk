#include <sys/types.h>
#include <sys/ioctl.h>
#include <dev/usb/usb.h>

#include <err.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "btspk.h"

/* State private to the HCI and L2CAP layers. */
static int pump_active;
static int disconnecting;
static uint8_t event_buf[EVBUF_SIZE];
static int event_len;
static int watch_usb;			/* off while the patch resets it */
static struct acl_frag txq[ACL_QUEUE_LEN];
static int txq_head, txq_count;
static struct acl_pending acl_pending[ACL_DEFERRED_LEN];
static int acl_pending_head, acl_pending_count;
static int acl_mtu = HCI_ACL_MIN_LEN;
static int acl_credits = 1;
static int acl_credits_max = 1;
static int acl_outstanding;
static int acl_credits_min = -1;	/* lowest since the last report */
static unsigned int acl_wait_ms, acl_waits;	/* time and count of waits */
static uint16_t acl_handle;
static int connection_done;
static int authentication_done;
static int encryption_done;
static int rejected_link_key;
static int key_delete_done;
static int key_delete_status;
static int inquiry_done;
static int remote_name_done;
static int conn_status;
static int auth_status;
static int enc_status;
static char remote_name[HCI_NAME_LEN + 1];
static struct inquiry_result inquiry_results[MAX_INQUIRY_RESULTS];
static int inquiry_count;
static uint8_t sig_id;

static int		 acl_nfrags(int);
static int		 hci_cmd_send(uint16_t, const void *, int);
static void		 acl_enqueue(const uint8_t *, int, int);
static int		 acl_defer(const uint8_t *, int, int);
static void		 acl_deferred_flush(void);
static void		 acl_flush(void);
static void		 acl_wait_step(unsigned int *, int64_t *);
static void		 acl_wait_idle(unsigned int *, int64_t *);
static void		 acl_send(const uint8_t *, int, int);
static void		 sig_send(uint8_t, uint8_t, const uint8_t *, int);
static struct chan	*chan_by_cid(unsigned int);
static int		 config_options(struct chan *, const uint8_t *, int,
    uint8_t *, int *);
static uint8_t		 next_sig_id(void);
static int		 reply_room(void);
static void		 sig_reply(uint8_t, uint8_t, const uint8_t *, int);
static void		 config_request(struct chan *, const uint8_t *, int);
static void		 sig_input(const uint8_t *, int);
static void		 l2cap_input(const uint8_t *, int);
static const char	*conn_failure(struct chan *);
static void		 wait_connect(struct chan *, int);
static void		 inquiry_result_event(const uint8_t *, int);
static void		 link_key_request(const uint8_t *);
static int		 is_remote(const uint8_t *, int);
static int		 is_acl_handle(const uint8_t *);
static void		 remote_name_event(const uint8_t *, int);
static void		 command_complete(const uint8_t *, int);
static void		 packets_completed(const uint8_t *, int);
static void		 link_key_notify(const uint8_t *, int);
static void		 handle_event(int, const uint8_t *, int);
static void		 patch_event(int, const uint8_t *, int);
static void		 acl_input(const uint8_t *, int);
static int		 bulk_take(uint8_t *);
static void		 bulk_parse(void);
static void		 check_usb(int);
static void		 pump_events(void);
static void		 check_rejected_key(void);

/* Returns -1 with errno set if the USB request fails. */
static int
hci_cmd_send(uint16_t op, const void *p, int plen)
{
	struct usb_ctl_request ur;
	uint8_t buf[HCI_CMD_MAX];
	int r;

	if (plen < 0 || plen > 255 ||
	    (plen > 0 && p == NULL))
		errx(1, "invalid HCI command length %d", plen);
	put_le16(buf, op);
	buf[2] = plen;
	if (plen > 0)
		memcpy(buf + HCI_CMD_HDR_LEN, p, plen);
	trace("cmd", op, p, op == HCI_CMD_LINK_KEY_REPLY ? BDADDR_LEN : plen);

	usb_request(&ur, BT_USB_REQTYPE_CMD, BT_USB_REQ_CMD, 0, buf,
	    HCI_CMD_HDR_LEN + plen);
	r = usb_do_request(&ur);
	explicit_bzero(buf, sizeof(buf));
	return r;
}

void
hci_cmd(uint16_t op, const void *p, int plen)
{
	if (hci_cmd_send(op, p, plen) == -1)
		err(1, "hci command %04x", op);
}

void
check_interrupt(void)
{
	if (quit)
		errx(1, "interrupted");
}

int
wait_flag(int *flag, int ms)
{
	int64_t end;

	end = now_ms() + ms;
	while (!*flag && !quit && now_ms() < end)
		pump(TMO_POLL);
	return *flag;
}

/*
 * Send a command and wait for its reply.  Returns the status in the reply,
 * -1 if none arrived in time, or -2 if the USB request failed and
 * HCI_X_SOFT said that is not fatal.
 */
int
hci_exchange(uint16_t op, const void *p, int plen, int ms, int flags)
{
	int64_t end;
	int done;

	waiting_opcode = op;
	command_done = 0;
	command_reply_len = 0;
	if (flags & HCI_X_SOFT) {
		if (hci_cmd_send(op, p, plen) == -1) {
			waiting_opcode = -1;
			return -2;
		}
	} else
		hci_cmd(op, p, plen);
	if (flags & HCI_X_NOQUIT) {
		end = now_ms() + ms;
		while (!command_done && now_ms() < end) {
			pump(TMO_POLL);
			/* pump() can return at once when the USB is gone. */
			if (!command_done)
				msleep(10);
		}
		done = command_done;
	} else
		done = wait_flag(&command_done, ms);
	waiting_opcode = -1;
	return done ? command_status : -1;
}

int
hci_cmd_try(uint16_t op, const void *p, int plen, int ms)
{
	return hci_exchange(op, p, plen, ms, 0);
}

int
hci_cmd_wait(uint16_t op, const void *p, int plen)
{
	int status;

	if ((status = hci_cmd_try(op, p, plen, TMO_CMD)) == -1) {
		check_interrupt();
		errx(1, "hci command %04x timed out", op);
	}
	return status;
}

void
hci_must(uint16_t op, const void *p, int plen, const char *failure)
{
	if (hci_cmd_wait(op, p, plen) != HCI_STATUS_OK)
		errx(1, "%s", failure);
}

static int
acl_nfrags(int len)
{
	if (acl_mtu <= 0)
		return -1;
	return (len + acl_mtu - 1) / acl_mtu;
}

static void
acl_enqueue(const uint8_t *pdu, int len, int flushable)
{
	struct acl_frag *f;
	int off, n, pb;

	pb = flushable ? ACL_PB_START_FLUSH : ACL_PB_START_NOFLUSH;
	for (off = 0; off < len; off += n) {
		n = len - off < acl_mtu ? len - off : acl_mtu;
		f = &txq[(txq_head + txq_count++) % ACL_QUEUE_LEN];
		put_le16(f->data, (acl_handle & ACL_HANDLE_MASK) |
		    pb << ACL_PB_SHIFT);
		put_le16(f->data + 2, n);
		memcpy(f->data + ACL_HDR_LEN, pdu + off, n);
		f->len = ACL_HDR_LEN + n;
		pb = ACL_PB_CONT;
	}
}

static int
acl_defer(const uint8_t *pdu, int len, int flushable)
{
	struct acl_pending *p;

	if (acl_pending_count == ACL_DEFERRED_LEN) {
		QWARNX("deferred ACL queue full; aborting connection");
		quit = 1;
		return 0;
	}
	p = &acl_pending[(acl_pending_head + acl_pending_count) %
	    ACL_DEFERRED_LEN];
	memcpy(p->data, pdu, len);
	p->len = len;
	p->flushable = flushable;
	acl_pending_count++;
	return 1;
}

static void
acl_deferred_flush(void)
{
	struct acl_pending *p;
	int nfrags;

	while (connected && acl_pending_count > 0) {
		p = &acl_pending[acl_pending_head];
		nfrags = acl_nfrags(p->len);
		if (nfrags < 1 || nfrags > ACL_QUEUE_LEN) {
			QWARNX("invalid deferred ACL packet length %d", p->len);
			quit = 1;
			break;
		}
		if (ACL_QUEUE_LEN - txq_count < nfrags)
			break;
		acl_enqueue(p->data, p->len, p->flushable);
		explicit_bzero(p, sizeof(*p));
		acl_pending_head = (acl_pending_head + 1) % ACL_DEFERRED_LEN;
		acl_pending_count--;
	}
	if (!connected) {
		explicit_bzero(acl_pending, sizeof(acl_pending));
		acl_pending_head = acl_pending_count = 0;
	}
}

static unsigned int acl_sent;	/* fragments written so far */

static void
acl_flush(void)
{
	struct acl_frag *f;
	ssize_t n;

	while (connected && txq_count > 0 && acl_credits > 0) {
		f = &txq[txq_head];
		set_timeout(TMO_USB_WRITE);
		if ((n = write(fd_bulk, f->data, f->len)) == -1 &&
		    errno == EINTR)		/* Ctrl-C: try once more */
			n = write(fd_bulk, f->data, f->len);
		if (n != f->len) {
			txq_count = 0;	/* don't retry during cleanup */
			err(1, "acl write");
		}
		txq_head = (txq_head + 1) % ACL_QUEUE_LEN;
		txq_count--;
		acl_credits--;
		if (acl_credits_min < 0 || acl_credits < acl_credits_min)
			acl_credits_min = acl_credits;
		acl_outstanding++;
		acl_sent++;
	}
	if (!connected) {
		txq_count = 0;
		acl_deferred_flush();
	}
}

/* One step of a wait on the controller; give up if nothing moves. */
static void
acl_wait_step(unsigned int *seen, int64_t *end)
{
	int64_t start;

	start = now_ms();
	pump(20);
	acl_wait_ms += now_ms() - start;
	acl_waits++;
	if (acl_sent != *seen) {
		*seen = acl_sent;
		*end = now_ms() + TMO_ACL_STALL;
	} else if (connected && !quit && now_ms() >= *end)
		errx(1, "controller stopped returning ACL credits");
}

/* Wait until everything queued has been written to the controller. */
static void
acl_wait_idle(unsigned int *seen, int64_t *end)
{
	while ((acl_pending_count > 0 || txq_count > 0) && connected && !quit)
		acl_wait_step(seen, end);
}

static void
acl_send(const uint8_t *pdu, int len, int flushable)
{
	unsigned int seen;
	int64_t end;
	int nfrags;

	if (!connected || len <= 0 || len > L2CAP_PDU_MAX || pdu == NULL)
		return;
	if ((nfrags = acl_nfrags(len)) < 1 || nfrags > ACL_QUEUE_LEN) {
		QWARNX("invalid ACL packet length %d (MTU %d)", len, acl_mtu);
		return;
	}

	seen = acl_sent;
	end = now_ms() + TMO_ACL_STALL;

	/* Event handlers must never wait for the pump they are running in. */
	if (pump_active || acl_pending_count > 0) {
		if (!acl_defer(pdu, len, flushable) || pump_active)
			return;
		acl_deferred_flush();
		acl_flush();
		acl_wait_idle(&seen, &end);
		return;
	}

	while (connected && ACL_QUEUE_LEN - txq_count < nfrags && !quit)
		acl_wait_step(&seen, &end);
	/* On quit, still send if there is room (AVDTP CLOSE follows Ctrl-C). */
	if (!connected || ACL_QUEUE_LEN - txq_count < nfrags)
		return;

	/* A pump above may have generated a response that must go first. */
	if (acl_pending_count > 0) {
		if (!acl_defer(pdu, len, flushable))
			return;
		acl_deferred_flush();
	} else
		acl_enqueue(pdu, len, flushable);
	acl_flush();
	acl_wait_idle(&seen, &end);
}

/*
 * Report, then reset, how long we waited for the controller to return
 * ACL credits, and how low the credits fell.  For the -v heartbeat.
 */
void
acl_stats(unsigned int *wait_ms, unsigned int *waits, int *min_credits,
    int *max_credits)
{
	*wait_ms = acl_wait_ms;
	*waits = acl_waits;
	*min_credits = acl_credits_min < 0 ? acl_credits : acl_credits_min;
	*max_credits = acl_credits_max;
	acl_wait_ms = acl_waits = 0;
	acl_credits_min = -1;
}

/* Let queued data reach the controller and be acknowledged. */
void
acl_drain(int ms)
{
	int64_t end;

	end = now_ms() + ms;
	while (connected && (acl_outstanding > 0 || txq_count > 0 ||
	    acl_pending_count > 0) && now_ms() < end)
		pump(20);
}

void
l2cap_send(struct chan *c, const uint8_t *d, int len)
{
	uint8_t pdu[L2CAP_PDU_MAX];

	if (c->state != CHAN_OPEN || len < 0 ||
	    len > (int)sizeof(pdu) - L2CAP_HDR_LEN || (len > 0 && d == NULL))
		return;
	put_le16(pdu, len);
	put_le16(pdu + 2, c->remote_cid);
	if (len > 0)
		memcpy(pdu + L2CAP_HDR_LEN, d, len);

	acl_send(pdu, len + L2CAP_HDR_LEN, c == &channels[CH_MEDIA]);
}

static void
sig_send(uint8_t code, uint8_t id, const uint8_t *d, int len)
{
	uint8_t pdu[L2CAP_SIG_MAX];
	const int hdr = L2CAP_HDR_LEN + L2CAP_CMD_HDR_LEN;

	if (len < 0 || len > (int)sizeof(pdu) - hdr ||
	    (len > 0 && d == NULL))
		return;
	put_le16(pdu, len + L2CAP_CMD_HDR_LEN);
	put_le16(pdu + 2, L2CAP_CID_SIGNALLING);
	pdu[4] = code;
	pdu[5] = id;
	put_le16(pdu + 6, len);
	if (len > 0)
		memcpy(pdu + hdr, d, len);
	trace("l2cap-tx", code, d, len);
	acl_send(pdu, len + hdr, 0);
}

static struct chan *
chan_by_cid(unsigned int cid)
{
	int i;

	for (i = 0; i < CH_COUNT; i++)
		if (channels[i].local_cid == cid)
			return &channels[i];
	return NULL;
}

static int
config_options(struct chan *c, const uint8_t *opt, int len,
    uint8_t *unknown, int *unknown_len)
{
	int o, ol, type;
	unsigned int mtu;

	*unknown_len = 0;
	for (o = 0; o < len; o += 2 + ol) {
		if (len - o < 2)
			return -1;
		ol = opt[o + 1];
		if (ol > len - o - 2)
			return -1;
		type = opt[o] & L2CAP_OPT_TYPE_MASK;
		if (type == L2CAP_OPT_FLUSH_TO &&
		    ol == L2CAP_OPT_FLUSH_TO_LEN)
			continue;	/* known: we flush by HCI timeout */
		if (type != L2CAP_OPT_MTU) {
			/* Hints may be ignored; mandatory ones are returned. */
			if ((opt[o] & 0x80) == 0) {
				if (2 + ol > L2CAP_SIG_MAX - L2CAP_HDR_LEN -
				    L2CAP_CMD_HDR_LEN - 6 - *unknown_len)
					return -1;
				memcpy(unknown + *unknown_len, opt + o, 2 + ol);
				*unknown_len += 2 + ol;
			}
			continue;
		}
		if (ol != L2CAP_OPT_MTU_LEN)
			return -1;
		mtu = get_le16(opt + o + 2);
		if (mtu < L2CAP_HDR_LEN)
			return -1;
		if (mtu > L2CAP_PDU_MAX - L2CAP_HDR_LEN)
			mtu = L2CAP_PDU_MAX - L2CAP_HDR_LEN;
		c->out_mtu = mtu;
	}
	return *unknown_len != 0 ? 1 : 0;
}

static uint8_t
next_sig_id(void)
{
	if (++sig_id == 0)
		++sig_id;
	return sig_id;
}

/*
 * Replies a peer can provoke at will are dropped once the deferred queue is
 * half full, so a flood cannot exhaust it and abort the connection.
 */
static int
reply_room(void)
{
	return acl_pending_count < ACL_DEFERRED_LEN / 2;
}

/* Send our Configuration Request, with the given options (if any). */
static void
config_request(struct chan *c, const uint8_t *opts, int olen)
{
	uint8_t d[4 + 4];

	put_le16(d, c->remote_cid);
	put_le16(d + 2, 0);
	if (olen > 0)
		memcpy(d + 4, opts, olen);
	c->config_id = next_sig_id();
	sig_send(L2CAP_CMD_CONFIG_REQ, c->config_id, d, 4 + olen);
}

/* Answer a request from the peer, unless replies are piling up. */
static void
sig_reply(uint8_t code, uint8_t id, const uint8_t *d, int len)
{
	if (reply_room())
		sig_send(code, id, d, len);
}

static void
sig_input(const uint8_t *p, int n)
{
	uint8_t r[L2CAP_SIG_MAX], unknown[L2CAP_SIG_MAX];
	struct chan *c;
	const uint8_t *d;
	uint8_t code, id;
	int len, flags, nunknown, opt_result;

	while (n >= L2CAP_CMD_HDR_LEN) {
		code = p[0];
		id = p[1];
		len = get_le16(p + 2);
		d = p + L2CAP_CMD_HDR_LEN;
		if (L2CAP_CMD_HDR_LEN + len > n)
			break;
		trace("l2cap-rx", code, d, len);
		switch (code) {
		case L2CAP_CMD_CONN_RSP:
			c = len < 8 ? NULL : chan_by_cid(get_le16(d + 2));
			if (c == NULL || c->state != CHAN_CONNECTING ||
			    id != c->conn_id)
				break;
			c->result = get_le16(d + 4);
			if (c->result == L2CAP_CONN_OK) {
				c->remote_cid = get_le16(d);
				c->state = c->remote_cid >= L2CAP_CID_FIRST ?
				    CHAN_OPEN : CHAN_FAILED;
			} else if (c->result != L2CAP_CONN_PENDING)
				c->state = CHAN_FAILED;
			break;
		case L2CAP_CMD_CONFIG_REQ:
			c = len < 4 ? NULL : chan_by_cid(get_le16(d));
			if (c == NULL || c->state != CHAN_OPEN)
				break;
			flags = get_le16(d + 2);
			/* Bit 0 is continuation; reserved are ignored. */
			opt_result = config_options(c, d + 4, len - 4,
			    unknown, &nunknown);
			if (opt_result == -1)
				break;
			put_le16(r, c->remote_cid);
			put_le16(r + 2, flags & L2CAP_CONFIG_CONT);
			put_le16(r + 4, opt_result == 1 ?
			    L2CAP_CONFIG_UNKNOWN : L2CAP_CONFIG_OK);
			if (opt_result == 1)
				memcpy(r + 6, unknown, nunknown);
			sig_send(L2CAP_CMD_CONFIG_RSP, id, r, 6 +
			    (opt_result == 1 ? nunknown : 0));
			if (opt_result == 0 &&
			    (flags & L2CAP_CONFIG_CONT) == 0)
				c->config_in = 1;
			break;
		case L2CAP_CMD_CONFIG_RSP:
			c = len < 6 ? NULL : chan_by_cid(get_le16(d));
			if (c == NULL || c->state != CHAN_OPEN ||
			    id != c->config_id)
				break;
			flags = get_le16(d + 2);
			if (get_le16(d + 4) == L2CAP_CONFIG_OK) {
				if (flags & L2CAP_CONFIG_CONT) {
					/* More options; ask for the rest. */
					config_request(c, NULL, 0);
				} else
					c->config_out = 1;
			} else if (get_le16(d + 4) != L2CAP_CONFIG_PENDING)
				c->state = CHAN_FAILED;
			break;
		case L2CAP_CMD_DISCONN_REQ:
			if (len < 4)
				break;
			memcpy(r, d, 4);
			sig_reply(L2CAP_CMD_DISCONN_RSP, id, r, 4);
			if ((c = chan_by_cid(get_le16(d))) != NULL)
				c->state = CHAN_FAILED;
			break;
		case L2CAP_CMD_CONN_REQ:
			if (len < 4)
				break;
			put_le16(r, 0);
			put_le16(r + 2, get_le16(d + 2));
			put_le16(r + 4, L2CAP_CONN_BAD_PSM);
			put_le16(r + 6, 0);
			sig_reply(L2CAP_CMD_CONN_RSP, id, r, 8);
			break;
		case L2CAP_CMD_ECHO_REQ:
			sig_reply(L2CAP_CMD_ECHO_RSP, id, d,
			    len > L2CAP_ECHO_MAX ? L2CAP_ECHO_MAX : len);
			break;
		case L2CAP_CMD_INFO_REQ:
			if (len < 2)
				break;
			memcpy(r, d, 2);
			put_le16(r + 2, L2CAP_INFO_UNSUPPORTED);
			sig_reply(L2CAP_CMD_INFO_RSP, id, r, 4);
			break;
		case L2CAP_CMD_ECHO_RSP:
		case L2CAP_CMD_REJECT:
		case L2CAP_CMD_DISCONN_RSP:
		case L2CAP_CMD_INFO_RSP:
			break;
		default:
			put_le16(r, L2CAP_REJECT_NOT_UNDERSTOOD);
			sig_reply(L2CAP_CMD_REJECT, id, r, 2);
		}
		p += L2CAP_CMD_HDR_LEN + len;
		n -= L2CAP_CMD_HDR_LEN + len;
	}
}

static void
l2cap_input(const uint8_t *pdu, int len)
{
	struct chan *sig;
	const uint8_t *msg;
	uint8_t rej[AVDTP_HDR_LEN];
	unsigned int cid;
	int plen, mtype;

	sig = &channels[CH_SIGNALLING];
	if (len < L2CAP_HDR_LEN)
		return;
	plen = len - L2CAP_HDR_LEN;
	if (get_le16(pdu) != (unsigned int)plen)
		return;

	msg = pdu + L2CAP_HDR_LEN;
	cid = get_le16(pdu + 2);
	if (cid == L2CAP_CID_SIGNALLING) {
		sig_input(msg, plen);
		return;
	}
	if (cid != sig->local_cid || sig->state != CHAN_OPEN ||
	    plen < AVDTP_HDR_LEN)
		return;
	trace("avdtp-rx", msg[1], msg, plen);
	mtype = msg[0] & AVDTP_MSG_MASK;
	if (mtype == AVDTP_MSG_COMMAND) {
		rej[0] = (msg[0] & AVDTP_LABEL_MASK) | AVDTP_MSG_GENERAL_REJECT;
		rej[1] = msg[1];
		if (reply_room())
			l2cap_send(sig, rej, sizeof(rej));
	} else if (av_waiting && plen <= (int)sizeof(av_rsp) &&
	    (msg[0] >> 4) == av_wait_label &&
	    (msg[0] & AVDTP_PKT_MASK) == 0 &&
	    (mtype == AVDTP_MSG_GENERAL_REJECT ||
	    ((mtype == AVDTP_MSG_ACCEPT || mtype == AVDTP_MSG_REJECT) &&
	    msg[1] == av_wait_sig))) {
		memcpy(av_rsp, msg, plen);
		av_rsp_len = plen;
		av_reply_ready = 1;
	}
}

static const char *
conn_failure(struct chan *c)
{
	switch (c->result) {
	case L2CAP_CONN_PENDING:
		return "still pending (authorization?)";
	case L2CAP_CONN_BAD_PSM:
		return "PSM not supported";
	case L2CAP_CONN_SECURITY:
		return "security block (link not encrypted or authenticated)";
	case L2CAP_CONN_NO_RESOURCES:
		return "no resources";
	}
	return c->state == CHAN_FAILED ? "refused" : "no response";
}

static void
wait_connect(struct chan *c, int ms)
{
	int64_t end;

	end = now_ms() + ms;
	while (c->state == CHAN_CONNECTING && !quit && now_ms() < end)
		pump(TMO_POLL);
}

int
l2cap_connect(int idx, unsigned int psm)
{
	struct chan *c;
	uint8_t d[8];
	int64_t end;
	int att;

	c = &channels[idx];
	memset(c, 0, sizeof(*c));
	c->local_cid = L2CAP_CID_FIRST + idx;
	c->out_mtu = L2CAP_MTU;
	c->state = CHAN_CONNECTING;
	put_le16(d, psm);
	put_le16(d + 2, c->local_cid);

	for (att = 0; att < 3 && c->state == CHAN_CONNECTING; att++) {
		c->conn_id = next_sig_id();
		sig_send(L2CAP_CMD_CONN_REQ, c->conn_id, d, 4);
		wait_connect(c, TMO_L2CAP_REQUEST);
		if (c->state == CHAN_CONNECTING &&
		    c->result == L2CAP_CONN_PENDING) {
			wait_connect(c, TMO_L2CAP_PENDING);
			break;
		}
	}
	if (c->state != CHAN_OPEN) {
		check_interrupt();
		QWARNX("L2CAP connect to PSM 0x%04x failed: %s (result %d)",
		    psm, conn_failure(c), c->result);
		return -1;
	}

	d[0] = L2CAP_OPT_MTU;
	d[1] = L2CAP_OPT_MTU_LEN;
	put_le16(d + 2, L2CAP_MTU);
	config_request(c, d, 4);
	end = now_ms() + TMO_L2CAP_CONFIG;
	while (!(c->config_in && c->config_out) && c->state == CHAN_OPEN &&
	    !quit && now_ms() < end)
		pump(TMO_POLL);
	if (c->config_in && c->config_out && c->state == CHAN_OPEN) {
		if (verbose)
			SAY(stderr, "L2CAP PSM 0x%04x: cid 0x%04x/0x%04x, "
			    "configuration complete\n", psm, c->local_cid,
			    c->remote_cid);
		return 0;
	}
	QWARNX("L2CAP PSM 0x%04x configuration failed "
	    "(incoming %d, outgoing %d, state %d)", psm,
	    c->config_in, c->config_out, c->state);
	return -1;
}

static void
inquiry_result_event(const uint8_t *p, int n)
{
	const uint8_t *addr, *cod;
	int i, j, num;

	if (n < 1)
		return;
	num = p[0];
	if (n < 1 + num * HCI_INQ_ENTRY_LEN)
		return;
	for (i = 0; i < num && inquiry_count < MAX_INQUIRY_RESULTS; i++) {
		addr = p + 1 + i * HCI_INQ_ENTRY_LEN;
		cod = addr + HCI_INQ_COD_OFF;
		for (j = 0; j < inquiry_count; j++)
			if (memcmp(inquiry_results[j].bdaddr, addr,
			    BDADDR_LEN) == 0)
				break;
		if (j < inquiry_count)
			continue;
		memcpy(inquiry_results[j].bdaddr, addr, BDADDR_LEN);
		inquiry_results[j].class_of_device = cod[0] | cod[1] << 8 |
		    cod[2] << 16;
		inquiry_count++;
	}
}

static void
link_key_request(const uint8_t *addr)
{
	uint8_t r[BDADDR_LEN + HCI_LINK_KEY_LEN];

	memcpy(r, addr, BDADDR_LEN);
	if (key_load(addr, r + BDADDR_LEN))
		hci_cmd(HCI_CMD_LINK_KEY_REPLY, r, sizeof(r));
	else
		hci_cmd(HCI_CMD_LINK_KEY_NEG, r, BDADDR_LEN);
	explicit_bzero(r, sizeof(r));
}

static int
is_remote(const uint8_t *p, int n)
{
	return n >= BDADDR_LEN && memcmp(p, remote_bdaddr, BDADDR_LEN) == 0;
}

static int
is_acl_handle(const uint8_t *p)
{
	return connected && (get_le16(p) & ACL_HANDLE_MASK) == acl_handle;
}

static void
remote_name_event(const uint8_t *p, int n)
{
	int len;

	if (n < 1 + BDADDR_LEN || !is_remote(p + 1, n - 1))
		return;
	memset(remote_name, 0, sizeof(remote_name));
	if (p[0] == HCI_STATUS_OK) {
		len = n - 1 - BDADDR_LEN;
		if (len > HCI_NAME_LEN)
			len = HCI_NAME_LEN;
		memcpy(remote_name, p + 1 + BDADDR_LEN, len);
		/* The device chooses this text: keep it off the terminal. */
		for (len = 0; remote_name[len] != '\0'; len++)
			if ((unsigned char)remote_name[len] < 0x20 ||
			    (unsigned char)remote_name[len] >= 0x7f)
				remote_name[len] = '?';
	}
	remote_name_done = 1;
}

static void
command_complete(const uint8_t *p, int n)
{
	int op;

	if (n < 4)
		return;
	op = get_le16(p + 1);
	if (op == HCI_CMD_DELETE_STORED_KEY) {
		key_delete_status = n < 6 ? -1 : p[3];
		key_delete_done = 1;
		return;
	}
	if (op != waiting_opcode)
		return;
	command_status = p[3];
	command_reply_len = n - 3 < CMD_RET_MAX ? n - 3 : CMD_RET_MAX;
	memcpy(command_reply, p + 3, command_reply_len);
	command_done = 1;
}

static void
packets_completed(const uint8_t *p, int n)
{
	int i, num, completed;

	if (n < 1 || n < 1 + 4 * p[0])
		return;
	num = p[0];
	for (i = 0; i < num; i++) {
		const uint8_t *entry = p + 1 + 4 * i;	/* handle, count */

		if (!is_acl_handle(entry))
			continue;
		completed = get_le16(entry + 2);
		if (completed > acl_outstanding) {
			QWARNX("controller completed %d ACL packets, had %d",
			    completed, acl_outstanding);
			completed = acl_outstanding;
		}
		acl_outstanding -= completed;
		acl_credits += completed;
	}
}

static void
link_key_notify(const uint8_t *p, int n)
{
	uint8_t del[BDADDR_LEN + 1] = { 0 };
	int saved, type;

	if (n < BDADDR_LEN + HCI_LINK_KEY_LEN + 1 || !is_remote(p, n))
		return;
	type = p[BDADDR_LEN + HCI_LINK_KEY_LEN];
	if (type == HCI_KEY_UNAUTH_COMBINATION ||
	    type == HCI_KEY_UNAUTH_COMBINATION_P256) {
		saved = key_save(p, p + BDADDR_LEN, type);
		QWARNX("paired with Just Works; link key %s "
		    "(no MITM protection)", saved ? "saved" : "was not saved");
		return;
	}
	memcpy(del, p, BDADDR_LEN);
	rejected_link_key = 1;
	key_delete_done = 0;
	key_delete_status = -1;
	hci_cmd(HCI_CMD_DELETE_STORED_KEY, del, sizeof(del));
	explicit_bzero(del, sizeof(del));
	key_save(p, NULL, 0);
}

static int link_secured;	/* encryption was turned on by link_up() */

static void
handle_event(int code, const uint8_t *p, int n)
{
	uint8_t r[BDADDR_LEN + 3];

	switch (code) {
	case HCI_EVT_INQUIRY_DONE:
		inquiry_done = 1;
		break;
	case HCI_EVT_INQUIRY_RESULT:
		inquiry_result_event(p, n);
		break;
	case HCI_EVT_CONN_COMPLETE:
		if (n < HCI_CONN_COMPLETE_LEN ||
		    !is_remote(p + HCI_CONN_ADDR_OFF, n - HCI_CONN_ADDR_OFF))
			break;
		if (p[0] == HCI_STATUS_OK &&
		    p[HCI_CONN_LINK_OFF] != HCI_LINK_ACL)
			break;
		conn_status = p[0];
		if (p[0] == HCI_STATUS_OK) {
			acl_handle = get_le16(p + 1) & ACL_HANDLE_MASK;
			acl_outstanding = 0;
			acl_credits = acl_credits_max;
			connected = 1;
		}
		connection_done = 1;
		break;
	case HCI_EVT_DISCONN:
		if (n >= HCI_DISCONN_LEN && p[0] == HCI_STATUS_OK &&
		    is_acl_handle(p + 1)) {
			connected = 0;
			acl_outstanding = 0;
			acl_credits = acl_credits_max;
			SAY(stderr, "link down (reason 0x%02x)\n", p[3]);
		}
		break;
	case HCI_EVT_AUTH_COMPLETE:
		if (n < 3 || !is_acl_handle(p + 1))
			break;
		auth_status = p[0];
		authentication_done = 1;
		break;
	case HCI_EVT_REMOTE_NAME:
		remote_name_event(p, n);
		break;
	case HCI_EVT_ENCRYPT_CHANGE:
		if (n < 4 || !is_acl_handle(p + 1))
			break;
		if (p[0] != HCI_STATUS_OK)
			enc_status = p[0];
		else if (p[3] == 0)
			enc_status = 0x100;
		else
			enc_status = HCI_STATUS_OK;
		if (link_secured && enc_status != HCI_STATUS_OK)
			errx(1, "link encryption was lost");
		encryption_done = 1;
		break;
	case HCI_EVT_CMD_COMPLETE:
		command_complete(p, n);
		break;
	case HCI_EVT_CMD_STATUS:
		if (n < 4 || get_le16(p + 2) != (unsigned int)waiting_opcode)
			break;
		command_status = p[0];
		command_done = 1;
		break;
	case HCI_EVT_NUM_COMPLETED:
		packets_completed(p, n);
		break;
	case HCI_EVT_LINK_KEY_REQ:
		if (is_remote(p, n))
			link_key_request(p);
		break;
	case HCI_EVT_LINK_KEY_NOTIFY:
		link_key_notify(p, n);
		break;
	case HCI_EVT_IO_CAP_REQ:
		if (!is_remote(p, n))
			break;
		memcpy(r, p, BDADDR_LEN);
		r[6] = HCI_IO_NO_INPUT_OUTPUT;
		r[7] = HCI_OOB_NONE;
		r[8] = HCI_AUTH_BONDING_NOMITM;
		hci_cmd(HCI_CMD_IO_CAP_REPLY, r, 9);
		explicit_bzero(r, sizeof(r));
		break;
	case HCI_EVT_USER_CONFIRM:
		if (n < BDADDR_LEN + 4 || !is_remote(p, n))
			break;

		hci_cmd(HCI_CMD_USER_CONFIRM, p, BDADDR_LEN);
		break;
	case HCI_EVT_SSP_COMPLETE:
		if (n < 1 + BDADDR_LEN || !is_remote(p + 1, n - 1))
			break;
		if (p[0])
			SAY(stderr, "pairing failed (status 0x%02x)\n",
			    p[0]);
		break;
	}
}

static void
patch_event(int code, const uint8_t *p, int n)
{
	if (patch_want == NULL || patch_result != 0 || code != patch_want[0])
		return;
	patch_result = n == patch_want[1] &&
	    memcmp(p, patch_want + 2, n) == 0 ? 1 : -1;
}

static void
acl_input(const uint8_t *p, int n)
{
	static uint8_t buf[L2CAP_PDU_MAX];
	static int have, need;
	int pb, len;

	if (n < ACL_HDR_LEN || !is_acl_handle(p)) {
		have = need = 0;
		return;
	}
	pb = (get_le16(p) >> ACL_PB_SHIFT) & ACL_PB_MASK;
	p += ACL_HDR_LEN;
	len = n - ACL_HDR_LEN;

	if (pb == ACL_PB_START_FLUSH || pb == ACL_PB_START_NOFLUSH) {
		have = need = 0;
		if (len < L2CAP_HDR_LEN)
			return;
		need = L2CAP_HDR_LEN + get_le16(p);
		if (need > (int)sizeof(buf) || len > need) {
			need = 0;
			return;
		}
		memcpy(buf, p, len);
		have = len;
	} else if (pb == ACL_PB_CONT && have > 0 && len > 0 &&
	    len <= need - have) {
		memcpy(buf + have, p, len);
		have += len;
	} else {
		have = need = 0;
		return;
	}
	if (have == need) {
		l2cap_input(buf, need);
		have = need = 0;
	}
}

static int
bulk_take(uint8_t *pkt)
{
	int len = 0;

	pthread_mutex_lock(&bulk_mutex);
	if (bulk_len >= ACL_HDR_LEN) {
		len = ACL_HDR_LEN + get_le16(bulk_buf + 2);
		if (len > ACL_HDR_LEN + ACL_DATA_MAX)
			bulk_len = len = 0;	/* lost sync */
		else if (len > bulk_len)
			len = 0;		/* incomplete */
		else {
			memcpy(pkt, bulk_buf, len);
			bulk_len -= len;
			memmove(bulk_buf, bulk_buf + len, bulk_len);
		}
	}
	pthread_mutex_unlock(&bulk_mutex);
	return len;
}

static void
bulk_parse(void)
{
	uint8_t pkt[ACL_HDR_LEN + ACL_DATA_MAX];
	int len;

	while ((len = bulk_take(pkt)) > 0)
		acl_input(pkt, len);
	explicit_bzero(pkt, sizeof(pkt));
}

static void
check_usb(int failed)
{
	static int errors;

	errors = failed ? errors + 1 : 0;
	if (watch_usb && (errors >= USB_ERROR_LIMIT || bulk_failed)) {
		connected = 0;		/* nothing left to disconnect with */
		errx(1, "lost the USB adapter");
	}
}

static void
pump_events(void)
{
	int l;

	while (event_len >= HCI_EVT_HDR_LEN &&
	    event_len >= HCI_EVT_HDR_LEN + event_buf[1]) {
		l = event_buf[1];
		/* Not NUM_COMPLETED: it arrives all through streaming. */
		if (event_buf[0] != HCI_EVT_NUM_COMPLETED)
			trace("evt", event_buf[0], event_buf + HCI_EVT_HDR_LEN,
			    event_buf[0] == HCI_EVT_LINK_KEY_NOTIFY ?
			    BDADDR_LEN : l);
		patch_event(event_buf[0], event_buf + HCI_EVT_HDR_LEN, l);
		handle_event(event_buf[0], event_buf + HCI_EVT_HDR_LEN, l);
		l += HCI_EVT_HDR_LEN;
		event_len -= l;
		memmove(event_buf, event_buf + l, event_len);
		explicit_bzero(event_buf + event_len, l);
	}
}

void
pump(int ms)
{
	struct pollfd pfd[2];
	uint8_t tmp[1024];
	ssize_t n;
	int failed, nfd;

	nfd = 1;

	if (pump_active)
		return;
	pump_active = 1;
	pfd[0].fd = fd_event;
	pfd[0].events = POLLIN;
	pfd[0].revents = 0;
	if (wake_pipe[0] != -1) {
		pfd[1].fd = wake_pipe[0];
		pfd[1].events = POLLIN;
		nfd = 2;
	}
	if (poll(pfd, nfd, ms) == -1 && errno != EINTR)
		err(1, "poll");
	if (nfd == 2)
		while (read(wake_pipe[0], tmp, sizeof(tmp)) > 0)
			;

	failed = (pfd[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0;
	while ((n = read(fd_event, tmp, sizeof(tmp))) > 0) {
		if (event_len + n > (int)sizeof(event_buf))
			pump_events();	/* make room instead of dropping */
		if (event_len + n > (int)sizeof(event_buf)) {
			explicit_bzero(event_buf, sizeof(event_buf));
			event_len = 0;
		}
		memcpy(event_buf + event_len, tmp, n);
		event_len += n;
	}
	check_usb(failed || usb_read_failed(n));
	pump_events();

	if (bulk_thread_started) {
		bulk_parse();
	} else {
		set_timeout(2);
		while ((n = read(fd_bulk, tmp, sizeof(tmp))) > 0)
			bulk_append(tmp, n);
		bulk_parse();
	}
	check_usb(0);
	acl_flush();
	acl_deferred_flush();
	acl_flush();
	explicit_bzero(tmp, sizeof(tmp));
	pump_active = 0;
}

void
hci_event_mask(uint8_t *p)
{
	static const uint8_t events[] = {
		HCI_EVT_INQUIRY_DONE, HCI_EVT_INQUIRY_RESULT,
		HCI_EVT_CONN_COMPLETE, HCI_EVT_DISCONN, HCI_EVT_AUTH_COMPLETE,
		HCI_EVT_REMOTE_NAME, HCI_EVT_ENCRYPT_CHANGE,
		HCI_EVT_CMD_COMPLETE, HCI_EVT_CMD_STATUS,
		HCI_EVT_NUM_COMPLETED, HCI_EVT_LINK_KEY_REQ,
		HCI_EVT_LINK_KEY_NOTIFY, HCI_EVT_IO_CAP_REQ,
		HCI_EVT_USER_CONFIRM, HCI_EVT_SSP_COMPLETE
	};
	uint64_t m = 0;
	int i;

	for (i = 0; i < (int)sizeof(events); i++)
		m |= HCI_EVT_BIT(events[i]);
	for (i = 0; i < HCI_EVT_MASK_LEN; i++)
		p[i] = m >> (8 * i);
}

void
hci_init(void)
{
	uint8_t p[HCI_EVT_MASK_LEN];
	int st;

	bulk_start();
	hci_must(HCI_CMD_RESET, NULL, 0, "controller reset failed");

	hci_event_mask(p);
	hci_must(HCI_CMD_SET_EVENT_MASK, p, HCI_EVT_MASK_LEN,
	    "could not enable required HCI events");

	p[0] = HCI_SSP_ENABLE;
	hci_must(HCI_CMD_WRITE_SSP_MODE, p, 1,
	    "controller refused Secure Simple Pairing; "
	    "refusing to continue in insecure mode");

	/* The 7260 may predate Secure Connections; SSP is still required. */
	p[0] = 1;
	st = hci_cmd_wait(HCI_CMD_WRITE_SECURE_CONNECTIONS, p, 1);
	if (st == HCI_STATUS_UNKNOWN_CMD || st == HCI_STATUS_UNSUPPORTED)
		QWARNX("no Secure Connections on this controller; "
		    "using Secure Simple Pairing");
	else if (st != HCI_STATUS_OK)
		errx(1, "could not enable Secure Connections (0x%02x)", st);

	if (hci_cmd_wait(HCI_CMD_READ_BUF_SIZE, NULL, 0) != HCI_STATUS_OK ||
	    command_reply_len < 7)
		errx(1, "could not read valid controller buffer sizes");
	acl_mtu = get_le16(command_reply + 1);
	acl_credits_max = get_le16(command_reply + 4);
	if (acl_mtu < HCI_ACL_MIN_LEN || acl_credits_max < 1)
		errx(1, "implausible buffer sizes from the controller");
	if (acl_mtu > ACL_DATA_MAX)
		acl_mtu = ACL_DATA_MAX;
	acl_credits = acl_credits_max;
	watch_usb = 1;
}

void
scan(void)
{
	static const uint8_t giac[HCI_LAP_LEN] = HCI_LAP_GIAC;
	struct inquiry_result *ir;
	uint8_t p[10];
	int i;

	memset(p, 0, sizeof(p));
	memcpy(p, giac, HCI_LAP_LEN);
	p[3] = HCI_INQUIRY_LEN;
	p[4] = HCI_INQUIRY_UNLIMITED;
	hci_must(HCI_CMD_INQUIRY, p, 5, "inquiry failed");
	SAY(stderr, "scanning...\n");
	wait_flag(&inquiry_done, TMO_INQUIRY);

	for (i = 0; i < inquiry_count; i++) {
		ir = &inquiry_results[i];
		memset(p, 0, sizeof(p));
		memcpy(p, ir->bdaddr, BDADDR_LEN);
		p[6] = HCI_PSRM_R1;
		memcpy(remote_bdaddr, ir->bdaddr, BDADDR_LEN);
		remote_name_done = 0;
		remote_name[0] = '\0';
		if (hci_cmd_wait(HCI_CMD_REMOTE_NAME, p, 10) == 0)
			wait_flag(&remote_name_done, TMO_NAME);
		SAY(stdout, "%s  class %06x%s  %s\n", bd_ntoa(ir->bdaddr),
		    ir->class_of_device,
		    HCI_COD_MAJOR(ir->class_of_device) == HCI_COD_MAJOR_AUDIO ?
		    " (audio)" : "", remote_name);
	}
	if (inquiry_count == 0)
		SAY(stdout, "no devices found; is it in pairing mode?\n");
}

void
disconnect(void)
{
	uint8_t p[3];
	int i;

	if (disconnecting)
		return;
	disconnecting = 1;
	if (connected && (fd_usb_helper != -1 || fd_control != -1)) {
		put_le16(p, acl_handle);
		p[2] = HCI_REASON_USER_TERM;
		hci_cmd(HCI_CMD_DISCONNECT, p, 3);
		for (i = 0; i < 40 && connected; i++)
			pump(TMO_DISCONNECT_POLL);
	}
	if (bulk_thread_started) {
		pthread_cancel(bulk_thread);
		pthread_join(bulk_thread, NULL);
		bulk_thread_started = 0;
	}
	if (fd_event != -1) {
		close(fd_event);
		fd_event = -1;
	}
	if (fd_bulk != -1) {
		close(fd_bulk);
		fd_bulk = -1;
	}
	if (fd_control != -1) {
		close(fd_control);
		fd_control = -1;
	}
	if (wake_pipe[0] != -1) {
		close(wake_pipe[0]);
		wake_pipe[0] = -1;
	}
	if (wake_pipe[1] != -1) {
		close(wake_pipe[1]);
		wake_pipe[1] = -1;
	}
	if (fd_usb_helper != -1) {
		close(fd_usb_helper);
		fd_usb_helper = -1;
	}
	explicit_bzero(event_buf, sizeof(event_buf));
	explicit_bzero(bulk_buf, sizeof(bulk_buf));
	explicit_bzero(txq, sizeof(txq));
	explicit_bzero(command_reply, sizeof(command_reply));
	explicit_bzero(remote_bdaddr, sizeof(remote_bdaddr));
	explicit_bzero(remote_name, sizeof(remote_name));
}

static void
check_rejected_key(void)
{
	if (!rejected_link_key)
		return;
	if (!wait_flag(&key_delete_done, TMO_CMD) || key_delete_status !=
	    HCI_STATUS_OK) {
		rejected_link_key = 0;
		errx(1, "could not remove rejected link key from controller");
	}
	rejected_link_key = 0;
	errx(1, "controller returned a non-Just-Works link key");
}

void
link_up(void)
{
	uint8_t p[13];
	int st;

	memcpy(p, remote_bdaddr, BDADDR_LEN);
	put_le16(p + 6, HCI_PKT_TYPES_ACL);
	p[8] = HCI_PSRM_R1;
	p[9] = 0;
	put_le16(p + 10, 0);
	p[12] = HCI_NO_ROLE_SWITCH;
	connection_done = 0;
	hci_must(HCI_CMD_CREATE_CONN, p, 13, "create connection refused");
	if (!wait_flag(&connection_done, TMO_CONNECT)) {
		check_interrupt();
		errx(1, "the device did not answer; is it on and in range?");
	}
	if (conn_status)
		errx(1, "connection failed (status 0x%02x)", conn_status);

	put_le16(p, acl_handle);
	authentication_done = 0;
	hci_must(HCI_CMD_AUTH_REQUESTED, p, 2,
	    "authentication request refused");
	if (!wait_flag(&authentication_done, TMO_AUTH)) {
		check_interrupt();
		errx(1, "authentication timed out");
	}
	if (auth_status) {
		if (auth_status == HCI_STATUS_KEY_MISSING)
			key_save(remote_bdaddr, NULL, 0);
		errx(1, "authentication failed (0x%02x): hold the device's "
		    "Bluetooth button until it blinks, then run again",
		    auth_status);
	}
	check_rejected_key();

	put_le16(p, acl_handle);
	p[2] = HCI_ENCRYPT_ON;
	encryption_done = 0;
	hci_must(HCI_CMD_SET_ENCRYPTION, p, 3, "encryption request refused");
	if (!wait_flag(&encryption_done, TMO_ENCRYPT) || enc_status) {
		check_interrupt();
		errx(1, "could not turn encryption on");
	}
	link_secured = 1;
	check_rejected_key();

	st = hci_cmd_wait(HCI_CMD_READ_ENCRYPTION_KEY_SIZE, p, 2);
	if (st != HCI_STATUS_OK)
		errx(1, "cannot read the encryption key size (0x%02x)", st);
	if (command_reply_len < 4 || command_reply[3] < HCI_LINK_KEY_LEN)
		errx(1, "encryption key is shorter than 128 bits");
	pump(TMO_LINK_SETUP);
	check_rejected_key();
}

void
set_flush_timeout(void)
{
	uint8_t p[4];

	if (flush_ms == 0)
		return;
	put_le16(p, acl_handle);
	put_le16(p + 2, HCI_SLOTS_PER_MS(flush_ms));
	hci_cmd_try(HCI_CMD_WRITE_FLUSH_TO, p, 4, TMO_CMD_SHORT);
}
