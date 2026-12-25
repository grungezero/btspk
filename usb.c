#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <dev/usb/usb.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "btspk.h"

/* USB unit chosen with -u. */
static int ugen_unit;

static int	 usb_helper_send(int, const void *, size_t);
static int	 usb_helper_recv(int, void *, size_t);
static int	 usb_helper_call(struct usb_helper_msg *);
static int	 usb_bulk_ioctl(unsigned long, int *);
static void	 usb_clear_halt(int);
static void	 usb_close_endpoints(void);
static int	 ugen_open(int, int);
static int	 ugen_try(int, int);
static void	 usb_setup_endpoints(void);
static void	 usb_open_endpoints(void);
static void	*bulk_reader(void *);
static int	 usb_hci_command_allowed(uint16_t, int);
static int	 usb_hci_params_allowed(uint16_t, const uint8_t *);
static int	 helper_request(struct usb_helper_msg *);
static int	 helper_ioctl(struct usb_helper_msg *);
static void	 usb_helper_loop(int);

#ifndef UGEN_PATH_FMT
#define UGEN_PATH_FMT	"/dev/ugen%d.%02d"
#endif

static int
usb_helper_send(int sock, const void *buf, size_t len)
{
	ssize_t n;

	do {
		n = send(sock, buf, len, 0);
	} while (n == -1 && errno == EINTR);
	if (n == -1)
		return -1;
	if ((size_t)n != len) {
		errno = EIO;
		return -1;
	}
	return 0;
}

static int
usb_helper_recv(int sock, void *buf, size_t len)
{
	struct msghdr hdr;
	struct iovec iov;
	ssize_t n;

	memset(&hdr, 0, sizeof(hdr));
	iov.iov_base = buf;
	iov.iov_len = len;
	hdr.msg_iov = &iov;
	hdr.msg_iovlen = 1;
	do {
		n = recvmsg(sock, &hdr, 0);
	} while (n == -1 && errno == EINTR);
	if (n == -1)
		return -1;
	if (n == 0) {
		errno = EPIPE;
		return -1;
	}
	if ((size_t)n != len || (hdr.msg_flags & MSG_TRUNC)) {
		errno = EPROTO;
		return -1;
	}
	return 0;
}

static int
usb_helper_call(struct usb_helper_msg *msg)
{
	struct usb_helper_reply reply;
	int e = 0;

	if (fd_usb_helper == -1)
		e = EBADF;
	else if (usb_helper_send(fd_usb_helper, msg, sizeof(*msg)) == -1 ||
	    usb_helper_recv(fd_usb_helper, &reply, sizeof(reply)) == -1)
		e = errno;
	else if (reply.result == -1)
		e = reply.error > 0 ? reply.error : EIO;
	else if (reply.result != 0 || reply.error != 0)
		e = EPROTO;
	explicit_bzero(msg, sizeof(*msg));
	if (e == 0)
		return 0;
	errno = e;
	return -1;
}

int
usb_do_request(struct usb_ctl_request *ur)
{
	struct usb_helper_msg msg;
	int len;

	if (fd_usb_helper == -1)
		return ioctl(fd_control, USB_DO_REQUEST, ur);

	memset(&msg, 0, sizeof(msg));
	len = UGETW(ur->ucr_request.wLength);
	if (len > (int)sizeof(msg.data) ||
	    (len != 0 && ur->ucr_data == NULL)) {
		errno = EINVAL;
		return -1;
	}
	msg.op = USB_HELPER_REQUEST;
	msg.len = len;
	msg.ur = *ur;
	msg.ur.ucr_data = NULL;
	if (len != 0)
		memcpy(msg.data, ur->ucr_data, len);
	return usb_helper_call(&msg);
}

static int
usb_bulk_ioctl(unsigned long request, int *value)
{
	struct usb_helper_msg msg;

	if (fd_usb_helper == -1)
		return ioctl(fd_bulk, request, value);
	memset(&msg, 0, sizeof(msg));
	msg.op = USB_HELPER_BULK_IOCTL;
	msg.request = request;
	msg.value = *value;
	return usb_helper_call(&msg);
}

void
set_timeout(int ms)
{
	if (!bulk_thread_started)
		usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
}

void
usb_request(struct usb_ctl_request *ur, int type, int request, int index,
    void *data, int len)
{
	memset(ur, 0, sizeof(*ur));
	ur->ucr_request.bmRequestType = type;
	ur->ucr_request.bRequest = request;
	USETW(ur->ucr_request.wValue, 0);	/* also FEAT_EP_HALT */
	USETW(ur->ucr_request.wIndex, index);
	USETW(ur->ucr_request.wLength, len);
	ur->ucr_data = data;
}

static void
usb_clear_halt(int ep)
{
	struct usb_ctl_request ur;

	usb_request(&ur, BT_USB_REQTYPE_EP, BT_USB_REQ_CLEAR_FEATURE, ep,
	    NULL, 0);
	if (usb_do_request(&ur) == -1 && verbose)
		QWARN("clear halt on endpoint %02x", ep);
}

static int
ugen_open(int endpoint, int flags)
{
	char path[32];
	int fd;

	snprintf(path, sizeof(path), UGEN_PATH_FMT, ugen_unit,
	    BT_USB_EPNUM(endpoint));
	if ((fd = open(path, flags)) == -1)
		err(1, "%s", path);
	return fd;
}

static void
usb_close_endpoints(void)
{
	close(fd_control);
	close(fd_event);
	close(fd_bulk);
	fd_control = fd_event = fd_bulk = -1;
}

/* Like ugen_open(), but quiet and not fatal. */
static int
ugen_try(int endpoint, int flags)
{
	char path[32];

	snprintf(path, sizeof(path), UGEN_PATH_FMT, ugen_unit,
	    BT_USB_EPNUM(endpoint));
	return open(path, flags);
}

static void
usb_setup_endpoints(void)
{
	int one = 1, ms = TMO_USB_WRITE;

	usb_bulk_ioctl(USB_SET_SHORT_XFER, &one);
	usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
	usb_clear_halt(BT_USB_EP_EVENT);
	usb_clear_halt(BT_USB_EP_ACL_IN);
	usb_clear_halt(BT_USB_EP_ACL_OUT);
}

static void
usb_open_endpoints(void)
{
	fd_event = ugen_open(BT_USB_EP_EVENT, O_RDONLY | O_NONBLOCK);
	fd_bulk = ugen_open(BT_USB_EP_ACL_OUT, O_RDWR);
	usb_setup_endpoints();
}

/* The device is gone once the kernel revokes our descriptors. */
int
usb_alive(void)
{
	usb_device_descriptor_t dd;

	return fd_control != -1 &&
	    ioctl(fd_control, USB_GET_DEVICE_DESC, &dd) == 0;
}

/*
 * The controller leaves the USB bus when it resets.  Drop the revoked
 * descriptors and open the Intel device again if it is back; -1 if not yet.
 */
int
usb_reopen(void)
{
	usb_device_descriptor_t dd;

	usb_close_endpoints();
	if ((fd_control = ugen_try(BT_USB_EP_CTRL, O_RDWR)) == -1)
		return -1;
	if (ioctl(fd_control, USB_GET_DEVICE_DESC, &dd) == -1 ||
	    UGETW(dd.idVendor) != BT_USB_VENDOR_INTEL ||
	    (fd_event = ugen_try(BT_USB_EP_EVENT,
	    O_RDONLY | O_NONBLOCK)) == -1 ||
	    (fd_bulk = ugen_try(BT_USB_EP_ACL_OUT, O_RDWR)) == -1) {
		usb_close_endpoints();
		return -1;
	}
	usb_setup_endpoints();
	return 0;
}

void
usb_open(int unit)
{
	ugen_unit = unit;
	fd_control = ugen_open(BT_USB_EP_CTRL, O_RDWR);
	usb_open_endpoints();
}

void
bulk_append(const uint8_t *p, int n)
{
	if (n < 0 || n > (int)sizeof(bulk_buf) - bulk_len) {
		bulk_len = 0;
		bulk_failed = 1;
		return;
	}
	memcpy(bulk_buf + bulk_len, p, n);
	bulk_len += n;
}

int
usb_read_failed(ssize_t n)
{
	return n == 0 || (n == -1 && errno != EAGAIN && errno != EINTR &&
	    errno != ETIMEDOUT);
}

static void *
bulk_reader(void *arg)
{
	uint8_t tmp[1024];
	sigset_t all;
	ssize_t n;
	int errors = 0;

	(void)arg;
	sigfillset(&all);
	pthread_sigmask(SIG_BLOCK, &all, NULL);
	for (;;) {
		if ((n = read(fd_bulk, tmp, sizeof(tmp))) <= 0) {
			if (n == -1 && errno == ETIMEDOUT)
				continue;	/* idle link */
			if (!usb_read_failed(n))
				errors = 0;
			else if (++errors >= USB_ERROR_LIMIT) {
				bulk_failed = 1;
				(void)!write(wake_pipe[1], "x", 1);
				break;
			}
			usleep(10000);
			continue;
		}
		errors = 0;
		pthread_mutex_lock(&bulk_mutex);
		bulk_append(tmp, n);
		pthread_mutex_unlock(&bulk_mutex);
		explicit_bzero(tmp, sizeof(tmp));
		(void)!write(wake_pipe[1], "x", 1);
	}
	return NULL;
}

void
bulk_start(void)
{
	int i, ms = TMO_USB_WRITE;

	if (bulk_thread_started)
		return;
	if (pipe(wake_pipe) == -1)
		err(1, "pipe");
	for (i = 0; i < 2; i++)
		if (fcntl(wake_pipe[i], F_SETFL, O_NONBLOCK) == -1)
			err(1, "fcntl");
	/* Finite timeout: zero would let a stuck transfer block forever. */
	usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
	if ((i = pthread_create(&bulk_thread, NULL, bulk_reader, NULL)))
		errx(1, "pthread_create: %s", strerror(i));
	bulk_thread_started = 1;
}

static int
usb_hci_command_allowed(uint16_t op, int len)
{
	static const struct {
		uint16_t	op;
		uint8_t		len;
	} ok[] = {
		{ HCI_CMD_INQUIRY, 5 },
		{ HCI_CMD_CREATE_CONN, 13 },
		{ HCI_CMD_DISCONNECT, 3 },
		{ HCI_CMD_LINK_KEY_REPLY, BDADDR_LEN + HCI_LINK_KEY_LEN },
		{ HCI_CMD_LINK_KEY_NEG, BDADDR_LEN },
		{ HCI_CMD_DELETE_STORED_KEY, BDADDR_LEN + 1 },
		{ HCI_CMD_AUTH_REQUESTED, 2 },
		{ HCI_CMD_SET_ENCRYPTION, 3 },
		{ HCI_CMD_REMOTE_NAME, 10 },
		{ HCI_CMD_IO_CAP_REPLY, 9 },
		{ HCI_CMD_USER_CONFIRM, BDADDR_LEN },
		{ HCI_CMD_SET_EVENT_MASK, HCI_EVT_MASK_LEN },
		{ HCI_CMD_RESET, 0 },
		{ HCI_CMD_READ_BUF_SIZE, 0 },
		{ HCI_CMD_WRITE_FLUSH_TO, 4 },
		{ HCI_CMD_WRITE_SSP_MODE, 1 },
		{ HCI_CMD_WRITE_SECURE_CONNECTIONS, 1 },
		{ HCI_CMD_READ_ENCRYPTION_KEY_SIZE, 2 }
	};
	size_t i;

	for (i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (ok[i].op == op)
			return ok[i].len == len;
	return 0;
}

static int
usb_hci_params_allowed(uint16_t op, const uint8_t *p)
{
	static const uint8_t inquiry[] = { 0x33, 0x8b, 0x9e,
	    HCI_INQUIRY_LEN, HCI_INQUIRY_UNLIMITED };
	static const uint8_t connect[] = { HCI_PKT_TYPES_ACL & 0xff,
	    HCI_PKT_TYPES_ACL >> 8, HCI_PSRM_R1, 0, 0, 0, HCI_NO_ROLE_SWITCH };
	static const uint8_t name[] = { HCI_PSRM_R1, 0, 0, 0 };
	static const uint8_t io_cap[] = { HCI_IO_NO_INPUT_OUTPUT,
	    HCI_OOB_NONE, HCI_AUTH_BONDING_NOMITM };
	uint8_t mask[HCI_EVT_MASK_LEN];

	switch (op) {
	case HCI_CMD_INQUIRY:
		return memcmp(p, inquiry, sizeof(inquiry)) == 0;
	case HCI_CMD_CREATE_CONN:
		return memcmp(p + BDADDR_LEN, connect, sizeof(connect)) == 0;
	case HCI_CMD_REMOTE_NAME:
		return memcmp(p + BDADDR_LEN, name, sizeof(name)) == 0;
	case HCI_CMD_IO_CAP_REPLY:
		return memcmp(p + BDADDR_LEN, io_cap, sizeof(io_cap)) == 0;
	case HCI_CMD_DELETE_STORED_KEY:
		return p[BDADDR_LEN] == 0;	/* never "delete all" */
	case HCI_CMD_DISCONNECT:
		return p[2] == HCI_REASON_USER_TERM;
	case HCI_CMD_SET_ENCRYPTION:
		return p[2] == HCI_ENCRYPT_ON;
	case HCI_CMD_WRITE_SSP_MODE:
	case HCI_CMD_WRITE_SECURE_CONNECTIONS:
		return p[0] == 1;		/* never switch security off */
	case HCI_CMD_SET_EVENT_MASK:
		hci_event_mask(mask);
		return memcmp(p, mask, sizeof(mask)) == 0;
	default:
		return 1;
	}
}

static int
helper_request(struct usb_helper_msg *msg)
{
	struct usb_ctl_request ur = msg->ur;
	unsigned int len = UGETW(ur.ucr_request.wLength);
	unsigned int value = UGETW(ur.ucr_request.wValue);
	unsigned int index = UGETW(ur.ucr_request.wIndex);
	int type = ur.ucr_request.bmRequestType;
	int request = ur.ucr_request.bRequest;

	if (msg->request != 0 || msg->value != 0 || len != msg->len ||
	    msg->len > sizeof(msg->data))
		goto refuse;
	if (type == BT_USB_REQTYPE_CMD && request == BT_USB_REQ_CMD &&
	    value == 0 && index == 0 && len >= HCI_CMD_HDR_LEN &&
	    msg->data[2] == len - HCI_CMD_HDR_LEN &&
	    usb_hci_command_allowed(get_le16(msg->data), msg->data[2]) &&
	    usb_hci_params_allowed(get_le16(msg->data),
	    msg->data + HCI_CMD_HDR_LEN))
		ur.ucr_data = msg->data;
	else if (!(type == BT_USB_REQTYPE_EP &&
	    request == BT_USB_REQ_CLEAR_FEATURE &&
	    value == BT_USB_FEAT_EP_HALT && len == 0 &&
	    (index == BT_USB_EP_EVENT || index == BT_USB_EP_ACL_IN ||
	    index == BT_USB_EP_ACL_OUT)))
		goto refuse;
	return ioctl(fd_control, USB_DO_REQUEST, &ur);
refuse:
	errno = EINVAL;
	return -1;
}

static int
helper_ioctl(struct usb_helper_msg *msg)
{
	const usb_device_request_t *r = &msg->ur.ucr_request;
	int boolean = msg->value == 0 || msg->value == 1;
	int valid;

	valid = msg->len == 0 && r->bmRequestType == 0 && r->bRequest == 0 &&
	    UGETW(r->wValue) == 0 && UGETW(r->wIndex) == 0 &&
	    UGETW(r->wLength) == 0 &&
	    ((msg->request == USB_SET_TIMEOUT &&
	    msg->value >= 0 && msg->value <= 60000) ||
	    (msg->request == USB_SET_SHORT_XFER && boolean));
	if (!valid) {
		errno = EINVAL;
		return -1;
	}
	return ioctl(fd_bulk, msg->request, &msg->value);
}

static void
usb_helper_loop(int sock)
{
	struct usb_helper_msg msg;
	struct usb_helper_reply reply;
	int result, clean;

	close(fd_event);
	fd_event = -1;
	while (usb_helper_recv(sock, &msg, sizeof(msg)) == 0) {
		clean = msg.ur.ucr_data == NULL && msg.ur.ucr_addr == 0 &&
		    msg.ur.ucr_flags == 0 && msg.ur.ucr_actlen == 0;
		errno = EINVAL;
		if (clean && msg.op == USB_HELPER_REQUEST)
			result = helper_request(&msg);
		else if (clean && msg.op == USB_HELPER_BULK_IOCTL)
			result = helper_ioctl(&msg);
		else
			result = -1;
		memset(&reply, 0, sizeof(reply));
		if (result == -1) {
			reply.result = -1;
			reply.error = errno;
		}
		explicit_bzero(&msg, sizeof(msg));
		if (usb_helper_send(sock, &reply, sizeof(reply)) == -1)
			break;
	}
	explicit_bzero(&msg, sizeof(msg));
	close(fd_control);
	close(fd_bulk);
	close(sock);
	_exit(0);
}

void
usb_helper_start(void)
{
	int sv[2];
	pid_t pid;

	if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) == -1)
		err(1, "socketpair USB helper");
	if (fcntl(sv[0], F_SETFD, FD_CLOEXEC) == -1 ||
	    fcntl(sv[1], F_SETFD, FD_CLOEXEC) == -1)
		err(1, "fcntl USB helper");
	if ((pid = fork()) == -1) {
		close(sv[0]);
		close(sv[1]);
		err(1, "fork USB helper");
	}
	if (pid == 0) {
		close(sv[0]);
		/* ugen ioctls are not available under pledge(2). */
		usb_helper_loop(sv[1]);
	}
	close(sv[1]);
	fd_usb_helper = sv[0];
	close(fd_control);
	fd_control = -1;
}
