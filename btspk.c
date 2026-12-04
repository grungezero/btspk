/*
 * btspk - play audio from sndio on a Bluetooth A2DP device.
 *
 * Uses HCI over ugen(4), implements L2CAP and AVDTP, and encodes audio
 * with libsbc.  Intel firmware loading is based on FreeBSD's iwmbtfw(8),
 * Copyright Adrian Chadd and Vladimir Kondratyev (BSD-2-Clause).
 *
 * btspk [-Eqv] [-f firmware.sfi] [-u unit] info | reset | scan | upload
 * btspk [-qv] [-F ms] [-b ms] [-d device] [-n frames] [-u unit] play bdaddr
 */

/* System and library interfaces. */
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/uio.h>

#include <dev/usb/usb.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <pwd.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <sbc/sbc.h>
#include <sndio.h>

/* USB transport and ioctl broker. */
#define BT_USB_VENDOR_INTEL	0x8087
#define BT_USB_EP_CTRL		0x00
#define BT_USB_EP_EVENT		0x81
#define BT_USB_EP_ACL_IN	0x82
#define BT_USB_EP_ACL_OUT	0x02
#define BT_USB_EPNUM(ep)	((ep) & 0x0f)
#define BT_USB_REQTYPE_CMD	0x20
#define BT_USB_REQ_CMD		0x00
#define BT_USB_REQTYPE_EP	0x02
#define BT_USB_REQ_CLEAR_FEATURE	0x01
#define BT_USB_FEAT_EP_HALT	0x0000

/* HCI commands, events and packet fields. */
#define BDADDR_LEN		6
#define HCI_LINK_KEY_LEN	16
#define HCI_NAME_LEN		248
#define HCI_CMD_HDR_LEN		3
#define HCI_CMD_MAX		260

#define USB_HELPER_REQUEST	1
#define USB_HELPER_BULK_IOCTL	2
#define USB_HELPER_DATA_MAX	HCI_CMD_MAX
#define HCI_EVT_HDR_LEN		2
#define HCI_ACL_MIN_LEN		27

#define HCI_OPCODE(ogf, ocf)	(((ogf) << 10) | (ocf))
#define HCI_OGF_LINK_CTL	0x01
#define HCI_OGF_HOST_CTL	0x03
#define HCI_OGF_INFO		0x04
#define HCI_OGF_STATUS		0x05
#define HCI_OGF_VENDOR		0x3f

#define HCI_CMD_INQUIRY		HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0001)
#define HCI_CMD_CREATE_CONN	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0005)
#define HCI_CMD_DISCONNECT	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0006)
#define HCI_CMD_LINK_KEY_REPLY	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x000b)
#define HCI_CMD_LINK_KEY_NEG	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x000c)
#define HCI_CMD_DELETE_STORED_KEY	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0012)
#define HCI_CMD_AUTH_REQUESTED	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0011)
#define HCI_CMD_SET_ENCRYPTION	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0013)
#define HCI_CMD_REMOTE_NAME	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0019)
#define HCI_CMD_IO_CAP_REPLY	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x002b)
#define HCI_CMD_USER_CONFIRM	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x002c)
#define HCI_CMD_SET_EVENT_MASK	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0001)
#define HCI_CMD_RESET		HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0003)
#define HCI_CMD_WRITE_FLUSH_TO	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0028)
#define HCI_CMD_WRITE_SSP_MODE	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0056)
#define HCI_CMD_WRITE_SECURE_CONNECTIONS	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x007a)
#define HCI_CMD_READ_BUF_SIZE	HCI_OPCODE(HCI_OGF_INFO, 0x0005)
#define HCI_CMD_READ_ENCRYPTION_KEY_SIZE	HCI_OPCODE(HCI_OGF_STATUS, 0x0008)

#define HCI_EVT_INQUIRY_DONE	0x01
#define HCI_EVT_INQUIRY_RESULT	0x02
#define HCI_EVT_CONN_COMPLETE	0x03
#define HCI_EVT_DISCONN		0x05
#define HCI_EVT_AUTH_COMPLETE	0x06
#define HCI_EVT_REMOTE_NAME	0x07
#define HCI_EVT_ENCRYPT_CHANGE	0x08
#define HCI_EVT_CMD_COMPLETE	0x0e
#define HCI_EVT_CMD_STATUS	0x0f
#define HCI_EVT_NUM_COMPLETED	0x13
#define HCI_EVT_LINK_KEY_REQ	0x17
#define HCI_EVT_LINK_KEY_NOTIFY	0x18
#define HCI_EVT_IO_CAP_REQ	0x31
#define HCI_EVT_USER_CONFIRM	0x33
#define HCI_EVT_SSP_COMPLETE	0x36
#define HCI_EVT_VENDOR		0xff

#define HCI_EVT_BIT(evt)	(1ULL << ((evt) - 1))
#define HCI_EVT_MASK_LEN	8

#define HCI_STATUS_OK		0x00
#define HCI_STATUS_KEY_MISSING	0x06
#define HCI_REASON_USER_TERM	0x13
#define HCI_LAP_GIAC		{ 0x33, 0x8b, 0x9e }
#define HCI_LAP_LEN		3
#define HCI_INQUIRY_LEN		8
#define HCI_INQUIRY_UNLIMITED	0
#define HCI_PSRM_R1		0x01
#define HCI_NO_ROLE_SWITCH	0x00
#define HCI_ENCRYPT_ON		0x01
#define HCI_IO_NO_INPUT_OUTPUT	0x03
#define HCI_OOB_NONE		0x00
#define HCI_AUTH_BONDING_NOMITM	0x04
#define HCI_KEY_UNAUTH_COMBINATION	0x04
#define HCI_KEY_UNAUTH_COMBINATION_P256	0x07
#define HCI_COD_MAJOR_AUDIO	0x04
#define HCI_COD_MAJOR(cod)	(((cod) >> 8) & 0x1f)
#define HCI_PKT_TYPES_ACL	0xcc18
#define HCI_SLOTS_PER_MS(ms)	((ms) * 16 / 10)
#define HCI_SSP_ENABLE		0x01

#define HCI_INQ_ENTRY_LEN	14
#define HCI_INQ_COD_OFF		9
#define HCI_CONN_COMPLETE_LEN	11
#define HCI_CONN_ADDR_OFF	3
#define HCI_DISCONN_LEN		4

/* ACL and L2CAP packet formats. */
#define ACL_HDR_LEN		4
#define ACL_HANDLE_MASK		0x0fff
#define ACL_PB_SHIFT		12
#define ACL_PB_MASK		0x03
#define ACL_PB_START_NOFLUSH	0x00
#define ACL_PB_CONT		0x01
#define ACL_PB_START_FLUSH	0x02
#define ACL_DATA_MAX		1100

#define L2CAP_HDR_LEN		4
#define L2CAP_CMD_HDR_LEN	4
#define L2CAP_CID_SIGNALLING	0x0001
#define L2CAP_CID_FIRST		0x0040
#define L2CAP_MTU		672
#define L2CAP_PDU_MAX		1100
#define L2CAP_SIG_MAX		128
#define L2CAP_ECHO_MAX		64

#define L2CAP_CMD_REJECT	0x01
#define L2CAP_CMD_CONN_REQ	0x02
#define L2CAP_CMD_CONN_RSP	0x03
#define L2CAP_CMD_CONFIG_REQ	0x04
#define L2CAP_CMD_CONFIG_RSP	0x05
#define L2CAP_CMD_DISCONN_REQ	0x06
#define L2CAP_CMD_DISCONN_RSP	0x07
#define L2CAP_CMD_ECHO_REQ	0x08
#define L2CAP_CMD_ECHO_RSP	0x09
#define L2CAP_CMD_INFO_REQ	0x0a
#define L2CAP_CMD_INFO_RSP	0x0b

#define L2CAP_CONN_OK		0x0000
#define L2CAP_CONN_PENDING	0x0001
#define L2CAP_CONN_BAD_PSM	0x0002
#define L2CAP_CONN_SECURITY	0x0003
#define L2CAP_CONN_NO_RESOURCES	0x0004
#define L2CAP_CONFIG_OK		0x0000
#define L2CAP_CONFIG_UNKNOWN	0x0003
#define L2CAP_CONFIG_PENDING	0x0004
#define L2CAP_CONFIG_CONT		0x0001
#define L2CAP_INFO_UNSUPPORTED	0x0001
#define L2CAP_REJECT_NOT_UNDERSTOOD	0x0000

#define L2CAP_OPT_MTU		0x01
#define L2CAP_OPT_MTU_LEN	2
#define L2CAP_OPT_TYPE_MASK	0x7f

/* AVDTP signalling and SBC media format. */
#define PSM_AVDTP		0x0019

#define CH_SIGNALLING		0
#define CH_MEDIA		1
#define CH_COUNT		2

enum chan_state {
	CHAN_FAILED = -1,
	CHAN_IDLE,
	CHAN_CONNECTING,
	CHAN_OPEN
};

#define AVDTP_LABEL_MASK	0xf0
#define AVDTP_LABEL(n)		(((n) & 0x0f) << 4)
#define AVDTP_PKT_MASK		0x0c
#define AVDTP_MSG_MASK		0x03
#define AVDTP_MSG_COMMAND	0x00
#define AVDTP_MSG_GENERAL_REJECT	0x01
#define AVDTP_MSG_ACCEPT	0x02
#define AVDTP_HDR_LEN		2

#define AVDTP_DISCOVER		0x01
#define AVDTP_GET_CAPABILITIES	0x02
#define AVDTP_SET_CONFIGURATION	0x03
#define AVDTP_OPEN		0x06
#define AVDTP_START		0x07
#define AVDTP_CLOSE		0x08

#define AVDTP_SEID_SHIFT	2
#define AVDTP_SEP_INUSE		0x02
#define AVDTP_SEP_TSEP_SINK	0x08
#define AVDTP_SEP_MEDIA_SHIFT	4
#define AVDTP_MEDIA_AUDIO	0x00
#define AVDTP_SEP_INFO_LEN	2
#define AVDTP_LOCAL_SEID	1

#define AVDTP_CAP_TRANSPORT	0x01
#define AVDTP_CAP_CODEC		0x07
#define AVDTP_CODEC_INFO_LEN	6
#define AVDTP_CODEC_SBC		0x00

#define A2DP_FREQ_44100		0x20
#define A2DP_FREQ_48000		0x10
#define A2DP_MODE_JOINT		0x01
#define A2DP_MODE_STEREO	0x02
#define A2DP_BLOCKS_16		0x10
#define A2DP_SUBBANDS_8		0x04
#define A2DP_ALLOC_LOUDNESS	0x01
#define A2DP_BITPOOL_MIN	2
#define A2DP_BITPOOL_MAX	53
#define A2DP_SAMPLES_PER_FRAME	128

#define RTP_HDR_LEN		12
#define RTP_VERSION_2		0x80
#define RTP_PT_DYNAMIC		0x60
#define SBC_PAYLOAD_HDR_LEN	1
#define MEDIA_HDR_LEN		(RTP_HDR_LEN + SBC_PAYLOAD_HDR_LEN)
#define MEDIA_MAX_FRAMES	15
#define SBC_OUT_MAX		1024
#define USB_ERROR_LIMIT		100	/* consecutive failures */
#define ACL_QUEUE_LEN		64	/* holds the largest PDU at any MTU */

/* Intel controller firmware interface. */
#define INTEL_CMD_RESET		HCI_OPCODE(HCI_OGF_VENDOR, 0x0001)
#define INTEL_CMD_READ_VERSION	HCI_OPCODE(HCI_OGF_VENDOR, 0x0005)
#define INTEL_CMD_SECURE_SEND	HCI_OPCODE(HCI_OGF_VENDOR, 0x0009)
#define INTEL_CMD_READ_BOOT	HCI_OPCODE(HCI_OGF_VENDOR, 0x000d)
#define INTEL_CMD_WRITE_BOOT	HCI_OPCODE(HCI_OGF_VENDOR, 0x000e)
#define INTEL_CMD_SET_EVT_MASK	HCI_OPCODE(HCI_OGF_VENDOR, 0x0052)

#define INTEL_EVT_BOOTUP	0x02
#define INTEL_EVT_SECURE_RESULT	0x06

#define INTEL_TLV_FORMAT_ARG	0xff
#define INTEL_TLV_IMAGE_TYPE	0x1c
#define INTEL_IMG_BOOTLOADER	1
#define INTEL_IMG_OPERATIONAL	3
#define INTEL_LEGACY_VER_LEN	10
#define INTEL_FW_BOOTLOADER	0x06
#define INTEL_FW_OPERATIONAL	0x23

#define INTEL_FRAG_CSS		0x00
#define INTEL_FRAG_PAYLOAD	0x01
#define INTEL_FRAG_SIGNATURE	0x02
#define INTEL_FRAG_PUBKEY	0x03
#define INTEL_FRAG_MAX		0xfc
#define INTEL_FRAG_ALIGN	4
#define INTEL_CSS_LEN		0x80
#define INTEL_RSA_CHUNK		0x80
#define INTEL_RSA_KEY1_OFF	0x80
#define INTEL_RSA_KEY2_OFF	0x100
#define INTEL_RSA_SIG1_OFF	0x184
#define INTEL_RSA_SIG2_OFF	0x204
#define INTEL_RSA_HDR_LEN	644
#define INTEL_ECDSA_CHUNK	0x60
#define INTEL_ECDSA_KEY_OFF	0x80
#define INTEL_ECDSA_SIG_OFF	0xe0
#define INTEL_ECDSA_HDR_LEN	320
#define INTEL_BOOT_ACK_MAX	256

#define INTEL_BOOT_LEN		23
#define INTEL_BOOT_DEV_REVID	4
#define INTEL_BOOT_SECURE	6
#define INTEL_BOOT_KEY_TYPE	8
#define INTEL_BOOT_LIMITED_CCE	21

#define INTEL_RESET_BOOT	{ 0x00, 0x00, 0x00, 0x01 }
#define INTEL_RESET_BOOTLOADER	{ 0x01, 0x01, 0x01, 0x00, 0, 0, 0, 0 }
#define INTEL_RESET_LEN		8
#define INTEL_EVENT_MASK	{ 0x87, 0x0c, 0, 0, 0, 0, 0, 0 }

/* Timeouts, buffer limits and stream defaults. */
#define TMO_CMD			5000
#define TMO_CMD_SHORT		2000
#define TMO_INQUIRY		15000
#define TMO_NAME		5000
#define TMO_CONNECT		20000
#define TMO_AUTH		30000
#define TMO_ENCRYPT		10000
#define TMO_DISCONNECT_POLL	50
#define TMO_L2CAP_REQUEST	3000
#define TMO_L2CAP_PENDING	10000
#define TMO_L2CAP_CONFIG	5000
#define TMO_AVDTP		5000
#define TMO_USB_WRITE		1000
#define TMO_INTEL_ACK		2000
#define TMO_INTEL_DONE		5000
#define TMO_INTEL_BOOT		3000
#define TMO_LINK_SETUP		500
#define TMO_POLL		50

#define EVBUF_SIZE		1024
#define RXBUF_SIZE		4096
#define CMD_RET_MAX		256
#define MAX_INQUIRY_RESULTS	32
#define KEY_LINE_MAX		128
#define KEY_FILE_MAX		(64 * 1024)
#define INTEL_FW_MAX_SIZE	(16 * 1024 * 1024)
#define ADDR_STR_LEN		18

#define STREAM_FRAMES_DEFAULT	2
#define STREAM_BUFFER_MS	30
#define STREAM_BLOCK_MS		5
#define STREAM_NICE		-15
#define STREAM_FLUSH_MS		100

#define BTSPK_VERSION		"0.1"

/* Protocol and controller state. */
struct chan {
	uint16_t	local_cid;
	uint16_t	remote_cid;
	uint16_t	out_mtu;
	enum chan_state	state;
	int		config_in;
	int		config_out;
	int		result;
	uint8_t		conn_id;
	uint8_t		config_id;
};

struct inquiry_result {
	uint8_t		bdaddr[BDADDR_LEN];
	uint32_t	class_of_device;
};

struct frag {
	uint8_t		type;
	uint16_t	off, len;
};

struct a2dp {
	int		sample_rate;
	int		sbc_mode;
	int		sbc_bitpool;
	uint8_t		remote_seid;
	uint8_t		codec_info[4];
};

static void	pump(int);

static volatile sig_atomic_t quit;
static int verbose;
static int quiet;
static int flush_ms = STREAM_FLUSH_MS;
static int pump_active;
static int disconnecting;

/* Quiet-aware diagnostics. */
#define SAY(fp, ...)	do { if (!quiet) fprintf(fp, __VA_ARGS__); } while (0)
#define QWARN(...)	do { if (!quiet) warn(__VA_ARGS__); } while (0)
#define QWARNX(...)	do { if (!quiet) warnx(__VA_ARGS__); } while (0)

static int fd_control = -1;
static int fd_event = -1;
static int fd_bulk = -1;
static int fd_usb_helper = -1;

struct usb_helper_msg {
	uint32_t		op;
	unsigned long	request;
	int32_t		value;
	uint32_t		len;
	struct usb_ctl_request ur;
	uint8_t		data[USB_HELPER_DATA_MAX];
};

struct usb_helper_reply {
	int32_t		result;
	int32_t		error;
};
static int ugen_unit;
static uint8_t event_buf[EVBUF_SIZE];
static uint8_t bulk_buf[RXBUF_SIZE];
static int event_len;
static int bulk_len;
static int bulk_read_ahead;
static int bulk_raw_mode;
static pthread_mutex_t bulk_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_t bulk_thread;
static int bulk_thread_started;
static atomic_int bulk_failed;		/* set by the reader thread */
static int watch_usb;			/* off while firmware reboots it */
static int wake_pipe[2] = { -1, -1 };

/* Outgoing ACL fragments waiting for controller buffer credits. */
static struct acl_frag {
	int	len;
	uint8_t	data[ACL_HDR_LEN + ACL_DATA_MAX];
} txq[ACL_QUEUE_LEN];
static int txq_head, txq_count;

static int acl_mtu = HCI_ACL_MIN_LEN;
static int acl_credits = 1;
static int acl_credits_max = 1;
static uint16_t acl_handle;
static int connected;
static uint8_t remote_bdaddr[BDADDR_LEN];

static int waiting_opcode = -1;
static int command_status;
static uint8_t command_reply[CMD_RET_MAX];
static int command_reply_len;
static int command_done;
static int connection_done;
static int authentication_done;
static int encryption_done;
static int rejected_link_key;
static int key_delete_done;
static int key_delete_status;
static int inquiry_done;
static int remote_name_done;
static int av_reply_ready;
static int conn_status;
static int auth_status;
static int enc_status;
static char remote_name[HCI_NAME_LEN + 1];

static int vendor_secure_done;
static int vendor_secure_status;
static int vendor_boot_done;

static struct inquiry_result inquiry_results[MAX_INQUIRY_RESULTS];
static int inquiry_count;

static struct chan channels[CH_COUNT];
static uint8_t sig_id;
static uint8_t av_rsp[256];
static int av_rsp_len;
static int av_waiting;
static uint8_t av_wait_label;
static uint8_t av_wait_sig;

/* Byte order, time and Bluetooth addresses. */
static unsigned int
get_le16(const uint8_t *p)
{
	return p[0] | p[1] << 8;
}

static void
put_le16(uint8_t *p, unsigned int v)
{
	p[0] = v;
	p[1] = v >> 8;
}

static void
put_be16(uint8_t *p, unsigned int v)
{
	p[0] = v >> 8;
	p[1] = v;
}

static void
put_be32(uint8_t *p, uint32_t v)
{
	put_be16(p, v >> 16);
	put_be16(p + 2, v & 0xffff);
}

static int64_t
now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int
hexval(int c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -1;
}

static int
bd_aton(const char *s, uint8_t *addr)
{
	int hi, lo, i;

	if (strlen(s) != ADDR_STR_LEN - 1)
		return -1;
	for (i = 0; i < BDADDR_LEN; i++) {
		if (i > 0 && s[i * 3 - 1] != ':')
			return -1;
		hi = hexval((unsigned char)s[i * 3]);
		lo = hexval((unsigned char)s[i * 3 + 1]);
		if (hi == -1 || lo == -1)
			return -1;
		addr[BDADDR_LEN - 1 - i] = hi << 4 | lo;
	}
	return 0;
}

static const char *
bd_ntoa(const uint8_t *a)
{
	static char buf[ADDR_STR_LEN];

	snprintf(buf, sizeof(buf), "%02x:%02x:%02x:%02x:%02x:%02x",
	    a[5], a[4], a[3], a[2], a[1], a[0]);
	return buf;
}

/* -v log: each line is built first and written with a single call. */
static void
trace(const char *tag, unsigned int code, const uint8_t *p, int n)
{
	char line[800];
	int i, len;

	if (!verbose || quiet)
		return;
	if (code == HCI_EVT_USER_CONFIRM && n > BDADDR_LEN)
		n = BDADDR_LEN;		/* don't log the confirmation value */
	len = snprintf(line, sizeof(line), "%s %04x:", tag, code);
	for (i = 0; i < n && i < 255; i++)
		len += snprintf(line + len, sizeof(line) - len, " %02x", p[i]);
	line[len++] = '\n';
	fwrite(line, 1, len, stderr);
}

static char key_dir[PATH_MAX];
static char key_file[PATH_MAX];

/* Persistent Just Works link keys. */
static void
keypath_init(void)
{
	struct passwd *pw;
	struct stat st;

	if ((pw = getpwuid(getuid())) == NULL || pw->pw_dir == NULL)
		errx(1, "cannot determine the user's home directory");
	if (snprintf(key_dir, sizeof(key_dir), "%s/.btspk",
	    pw->pw_dir) >= (int)sizeof(key_dir) ||
	    snprintf(key_file, sizeof(key_file), "%s/keys",
	    key_dir) >= (int)sizeof(key_file))
		errx(1, "btspk key path is too long");

	if (mkdir(key_dir, 0700) == -1 && errno != EEXIST)
		err(1, "mkdir %s", key_dir);
	if (lstat(key_dir, &st) == -1)
		err(1, "lstat %s", key_dir);
	if (!S_ISDIR(st.st_mode) || st.st_uid != geteuid() ||
	    (st.st_mode & (S_IRWXG | S_IRWXO)))
		errx(1, "%s: directory must be private to the user", key_dir);
}

static void
sndio_path(const struct passwd *pw, char *path, size_t size)
{
	if (pw->pw_dir == NULL || snprintf(path, size, "%s/.sndio",
	    pw->pw_dir) >= (int)size)
		errx(1, "sndio path is too long");
}

/* Make sure ~/.sndio exists and is ours.  Call after dropping privileges. */
static void
sndio_dir_init(void)
{
	struct passwd *pw;
	struct stat st;
	char path[PATH_MAX];

	if ((pw = getpwuid(getuid())) == NULL)
		errx(1, "cannot determine the user's home directory");
	sndio_path(pw, path, sizeof(path));
	if (mkdir(path, 0700) == -1 && errno != EEXIST)
		err(1, "mkdir %s", path);
	if (lstat(path, &st) == -1)
		err(1, "lstat %s", path);
	if (!S_ISDIR(st.st_mode) || st.st_uid != pw->pw_uid ||
	    (st.st_mode & (S_IWGRP | S_IWOTH)))
		errx(1, "%s: unsafe directory ownership or permissions", path);
}

static FILE *
key_fopen(const char *path)
{
	struct stat st;
	FILE *f;
	int fd;

	if ((fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK)) == -1)
		return NULL;
	if (fstat(fd, &st) == -1 || !S_ISREG(st.st_mode) ||
	    st.st_uid != geteuid() || (st.st_mode & (S_IRWXG | S_IRWXO)) ||
	    st.st_size > KEY_FILE_MAX) {
		close(fd);
		QWARNX("%s: ignoring key file, it must be a private file "
		    "of yours", path);
		errno = EACCES;
		return NULL;
	}
	if ((f = fdopen(fd, "r")) == NULL)
		close(fd);
	return f;
}

static int
key_load(const uint8_t *addr, uint8_t *key)
{
	char line[KEY_LINE_MAX], a[ADDR_STR_LEN];
	char k[2 * HCI_LINK_KEY_LEN + 1], kt[3];
	uint8_t t[BDADDR_LEN];
	const char *path;
	FILE *f;
	int i, hi, lo, type, ok, used;

	ok = 0;

	if (*(path = key_file) == '\0' || (f = key_fopen(path)) == NULL)
		return 0;
	while (!ok && fgets(line, sizeof(line), f) != NULL) {
		if (strchr(line, '\n') == NULL && !feof(f)) {
			while (fgets(line, sizeof(line), f) != NULL &&
			    strchr(line, '\n') == NULL)
				;
			continue;
		}
		used = 0;
		if (sscanf(line, "%17s %32s %2s %n", a, k, kt,
		    &used) != 3 || used == 0 || line[used] != '\0' ||
		    strlen(k) != sizeof(k) - 1 || strlen(kt) != 2 ||
		    (type = hexval((unsigned char)kt[0])) == -1 ||
		    (hi = hexval((unsigned char)kt[1])) == -1)
			continue;
		type = type << 4 | hi;
		if ((type != HCI_KEY_UNAUTH_COMBINATION &&
		    type != HCI_KEY_UNAUTH_COMBINATION_P256) ||
		    bd_aton(a, t) == -1 || memcmp(t, addr, BDADDR_LEN) != 0)
			continue;
		for (i = 0; i < HCI_LINK_KEY_LEN; i++) {
			hi = hexval((unsigned char)k[2 * i]);
			lo = hexval((unsigned char)k[2 * i + 1]);
			if (hi == -1 || lo == -1)
				break;
			key[i] = hi << 4 | lo;
		}
		ok = i == HCI_LINK_KEY_LEN;
	}
	fclose(f);
	explicit_bzero(line, sizeof(line));
	explicit_bzero(k, sizeof(k));
	explicit_bzero(kt, sizeof(kt));
	return ok;
}

/* Rewrite the key file without addr, then append the new key if given. */
static int
key_save(const uint8_t *addr, const uint8_t *key, int type)
{
	char tmp[PATH_MAX + 16], line[KEY_LINE_MAX], a[ADDR_STR_LEN];
	uint8_t t[BDADDR_LEN];
	FILE *in, *out = NULL;
	int fd, dfd, i, ok = 0;

	if (*key_file == '\0') {
		QWARNX("cannot determine home directory; link key not saved");
		return 0;
	}
	if ((in = key_fopen(key_file)) == NULL && errno != ENOENT)
		return 0;
	snprintf(tmp, sizeof(tmp), "%s.XXXXXXXXXX", key_file);
	if ((fd = mkstemp(tmp)) == -1) {
		QWARN("%s", tmp);
		goto done;
	}
	if ((out = fdopen(fd, "w")) == NULL) {
		QWARN("%s", tmp);
		close(fd);
		goto remove;
	}
	ok = 1;
	while (in != NULL && fgets(line, sizeof(line), in) != NULL) {
		if (sscanf(line, "%17s", a) == 1 && bd_aton(a, t) == 0 &&
		    memcmp(t, addr, BDADDR_LEN) == 0)
			continue;
		if (fputs(line, out) == EOF)
			ok = 0;
	}
	if (in != NULL && ferror(in))
		ok = 0;
	if (key != NULL && ok) {
		fprintf(out, "%s ", bd_ntoa(addr));
		for (i = 0; i < HCI_LINK_KEY_LEN; i++)
			fprintf(out, "%02x", key[i]);
		fprintf(out, " %02x\n", type);
	}
	if (fflush(out) == EOF || ferror(out) || fsync(fd) == -1)
		ok = 0;
	if (fclose(out) == EOF)
		ok = 0;
	if (ok && rename(tmp, key_file) == 0) {
		dfd = open(key_dir, O_RDONLY | O_DIRECTORY);
		if (dfd == -1 || fsync(dfd) == -1) {
			QWARN("fsync %s", key_dir);
			ok = 0;
		}
		if (dfd != -1)
			close(dfd);
		goto done;
	}
	QWARN("could not write %s", key_file);
	ok = 0;
remove:
	unlink(tmp);
done:
	if (in != NULL)
		fclose(in);
	explicit_bzero(line, sizeof(line));
	return ok;
}

/* USB requests, direct or through the helper process. */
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

static int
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

/* USB endpoint access. */
static void
set_timeout(int ms)
{
	if (!bulk_read_ahead && !bulk_thread_started)
		usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
}

/* Fill in a USB control request. */
static void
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

	snprintf(path, sizeof(path), "/dev/ugen%d.%02d", ugen_unit,
	    BT_USB_EPNUM(endpoint));
	if ((fd = open(path, flags)) == -1)
		err(1, "%s", path);
	return fd;
}

static void
usb_open_endpoints(void)
{
	int one = 1, ms = TMO_USB_WRITE;

	fd_event = ugen_open(BT_USB_EP_EVENT, O_RDONLY | O_NONBLOCK);
	fd_bulk = ugen_open(BT_USB_EP_ACL_OUT, O_RDWR);
	usb_bulk_ioctl(USB_SET_SHORT_XFER, &one);
#ifdef USB_SET_BULK_RA
	if (usb_bulk_ioctl(USB_SET_BULK_RA, &one) == 0)
		bulk_read_ahead = 1;
#endif
	usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
	usb_clear_halt(BT_USB_EP_EVENT);
	usb_clear_halt(BT_USB_EP_ACL_IN);
	usb_clear_halt(BT_USB_EP_ACL_OUT);
}

static void
usb_open(int unit)
{
	ugen_unit = unit;
	fd_control = ugen_open(BT_USB_EP_CTRL, O_RDWR);
	usb_open_endpoints();
}

static void
usb_reopen(void)
{
	close(fd_event);
	close(fd_bulk);
	event_len = bulk_len = 0;
	usb_open_endpoints();
}

/* Asynchronous ACL input. */
static void
bulk_append(const uint8_t *p, int n)
{
	if (bulk_len + n > (int)sizeof(bulk_buf))
		bulk_len = 0;
	memcpy(bulk_buf + bulk_len, p, n);
	bulk_len += n;
}

static int
usb_read_failed(ssize_t n)
{
	return n == -1 && errno != EAGAIN && errno != EINTR &&
	    errno != ETIMEDOUT;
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

static void
bulk_start(void)
{
	int i, ms = TMO_USB_WRITE;

	if (bulk_read_ahead || bulk_thread_started)
		return;
	if (pipe(wake_pipe) == -1)
		err(1, "pipe");
	for (i = 0; i < 2; i++)
		if (fcntl(wake_pipe[i], F_SETFL, O_NONBLOCK) == -1)
			err(1, "fcntl");
	/* Keep a finite timeout: zero would let a stuck transfer block forever. */
	usb_bulk_ioctl(USB_SET_TIMEOUT, &ms);
	if ((i = pthread_create(&bulk_thread, NULL, bulk_reader, NULL)))
		errx(1, "pthread_create: %s", strerror(i));
	bulk_thread_started = 1;
}

/* HCI command transport. */
static void
hci_cmd(uint16_t op, const void *p, int plen)
{
	struct usb_ctl_request ur;
	uint8_t buf[HCI_CMD_MAX];

	if (plen < 0 || plen > 255 ||
	    (plen > 0 && p == NULL))
		errx(1, "invalid HCI command length %d", plen);
	put_le16(buf, op);
	buf[2] = plen;
	if (plen > 0)
		memcpy(buf + HCI_CMD_HDR_LEN, p, plen);
	trace("cmd", op, p, op == HCI_CMD_LINK_KEY_REPLY ? BDADDR_LEN : plen);

	if (op == INTEL_CMD_SECURE_SEND) {
		set_timeout(TMO_USB_WRITE);
		if (write(fd_bulk, buf, HCI_CMD_HDR_LEN + plen) !=
		    HCI_CMD_HDR_LEN + plen)
			err(1, "bulk write of hci command %04x", op);
		explicit_bzero(buf, sizeof(buf));
		return;
	}
	usb_request(&ur, BT_USB_REQTYPE_CMD, BT_USB_REQ_CMD, 0, buf,
	    HCI_CMD_HDR_LEN + plen);
	if (usb_do_request(&ur) == -1)
		err(1, "hci command %04x", op);
	explicit_bzero(buf, sizeof(buf));
}

/* Call when a wait fails, so that Ctrl-C isn't reported as a device fault. */
static void
check_interrupt(void)
{
	if (quit)
		errx(1, "interrupted");
}

static int
wait_flag(int *flag, int ms)
{
	int64_t end = now_ms() + ms;

	while (!*flag && !quit && now_ms() < end)
		pump(TMO_POLL);
	return *flag;
}

static int
hci_cmd_try(uint16_t op, const void *p, int plen, int ms)
{
	int done;

	waiting_opcode = op;
	command_done = 0;
	command_reply_len = 0;
	hci_cmd(op, p, plen);
	done = wait_flag(&command_done, ms);
	waiting_opcode = -1;
	return done ? command_status : -1;
}

static int
hci_cmd_wait(uint16_t op, const void *p, int plen)
{
	int status;

	if ((status = hci_cmd_try(op, p, plen, TMO_CMD)) == -1) {
		check_interrupt();
		errx(1, "hci command %04x timed out", op);
	}
	return status;
}

/* Run a command that must succeed. */
static void
hci_must(uint16_t op, const void *p, int plen, const char *failure)
{
	if (hci_cmd_wait(op, p, plen) != HCI_STATUS_OK)
		errx(1, "%s", failure);
}

/* ACL and L2CAP transport. */
/* Send queued fragments while the controller has room.  Never blocks on it. */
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
	}
	if (!connected)
		txq_count = 0;
}

/*
 * Queue a whole PDU, so that fragments are never lost or interleaved.  Outside
 * pump(), also wait until it has gone out.  Inside pump(), where we cannot
 * wait, pump() sends the rest as credits return.
 */
static void
acl_send(const uint8_t *pdu, int len, int flushable)
{
	struct acl_frag *f;
	int off, n, pb;

	while (connected &&
	    ACL_QUEUE_LEN - txq_count < (len + acl_mtu - 1) / acl_mtu) {
		if (pump_active || quit) {
			QWARNX("outgoing queue full; packet dropped");
			return;
		}
		pump(20);
	}
	if (!connected)
		return;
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
	acl_flush();
	while (!pump_active && txq_count > 0 && connected && !quit)
		pump(20);
}

static void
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

/* L2CAP channel setup and signalling. */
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
		if (type != L2CAP_OPT_MTU) {
			/* Hint options may be ignored; mandatory ones are returned. */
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
			/* Bit zero is continuation; reserved bits are ignored. */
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
					/* Peer has more options; solicit the next part. */
					put_le16(r, c->remote_cid);
					put_le16(r + 2, 0);
					c->config_id = next_sig_id();
					sig_send(L2CAP_CMD_CONFIG_REQ, c->config_id,
					    r, 4);
				} else
					c->config_out = 1;
			} else if (get_le16(d + 4) != L2CAP_CONFIG_PENDING)
				c->state = CHAN_FAILED;
			break;
		case L2CAP_CMD_DISCONN_REQ:
			if (len < 4)
				break;
			memcpy(r, d, 4);
			sig_send(L2CAP_CMD_DISCONN_RSP, id, r, 4);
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
			sig_send(L2CAP_CMD_CONN_RSP, id, r, 8);
			break;
		case L2CAP_CMD_ECHO_REQ:
			sig_send(L2CAP_CMD_ECHO_RSP, id, d,
			    len > L2CAP_ECHO_MAX ? L2CAP_ECHO_MAX : len);
			break;
		case L2CAP_CMD_INFO_REQ:
			if (len < 2)
				break;
			memcpy(r, d, 2);
			put_le16(r + 2, L2CAP_INFO_UNSUPPORTED);
			sig_send(L2CAP_CMD_INFO_RSP, id, r, 4);
			break;
		case L2CAP_CMD_ECHO_RSP:
		case L2CAP_CMD_REJECT:
		case L2CAP_CMD_DISCONN_RSP:
		case L2CAP_CMD_INFO_RSP:
			break;
		default:
			put_le16(r, L2CAP_REJECT_NOT_UNDERSTOOD);
			sig_send(L2CAP_CMD_REJECT, id, r, 2);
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
	int plen;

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
	if ((msg[0] & AVDTP_MSG_MASK) == AVDTP_MSG_COMMAND) {
		rej[0] = (msg[0] & AVDTP_LABEL_MASK) | AVDTP_MSG_GENERAL_REJECT;
		rej[1] = msg[1];
		l2cap_send(sig, rej, sizeof(rej));
	} else if (av_waiting && plen <= (int)sizeof(av_rsp) &&
	    (msg[0] >> 4) == av_wait_label &&
	    (msg[0] & AVDTP_PKT_MASK) == 0 &&
	    ((msg[0] & AVDTP_MSG_MASK) == AVDTP_MSG_GENERAL_REJECT ||
	    ((msg[0] & AVDTP_MSG_MASK) == AVDTP_MSG_ACCEPT &&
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
	int64_t end = now_ms() + ms;

	while (c->state == CHAN_CONNECTING && !quit && now_ms() < end)
		pump(TMO_POLL);
}

static int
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

	put_le16(d, c->remote_cid);
	put_le16(d + 2, 0);
	d[4] = L2CAP_OPT_MTU;
	d[5] = L2CAP_OPT_MTU_LEN;
	put_le16(d + 6, L2CAP_MTU);
	c->config_id = next_sig_id();
	sig_send(L2CAP_CMD_CONFIG_REQ, c->config_id, d, 8);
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

/* HCI event handling and receive loop. */
static void
remote_name_event(const uint8_t *p, int n)
{
	int len;

	if (n < 1 + BDADDR_LEN || !is_remote(p + 1, n - 1))
		return;
	len = n - 1 - BDADDR_LEN;
	if (len > HCI_NAME_LEN)
		len = HCI_NAME_LEN;
	memset(remote_name, 0, sizeof(remote_name));
	memcpy(remote_name, p + 1 + BDADDR_LEN, len);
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
	if (op != waiting_opcode &&
	    !(op == 0 && waiting_opcode == INTEL_CMD_SECURE_SEND))
		return;
	command_status = p[3];
	command_reply_len = n - 3 < CMD_RET_MAX ? n - 3 : CMD_RET_MAX;
	memcpy(command_reply, p + 3, command_reply_len);
	command_done = 1;
}

/* The controller returns ACL buffer credits. */
static void
packets_completed(const uint8_t *p, int n)
{
	int i, num;

	if (n < 1 || n < 1 + 4 * p[0])
		return;
	num = p[0];
	for (i = 0; i < num; i++) {
		const uint8_t *entry = p + 1 + 4 * i;	/* handle, count */

		if (!is_acl_handle(entry))
			continue;
		acl_credits += get_le16(entry + 2);
		if (acl_credits > acl_credits_max)
			acl_credits = acl_credits_max;
	}
}

/* Keep Just Works keys; delete any other kind. */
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
		    !is_remote(p + HCI_CONN_ADDR_OFF, n))
			break;
		conn_status = p[0];
		if (p[0] == HCI_STATUS_OK) {
			acl_handle = get_le16(p + 1) & ACL_HANDLE_MASK;
			connected = 1;
		}
		connection_done = 1;
		break;
	case HCI_EVT_DISCONN:
		if (n >= HCI_DISCONN_LEN && is_acl_handle(p + 1)) {
			connected = 0;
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
	case HCI_EVT_VENDOR:
		if (n < 2)
			break;
		if (p[0] == INTEL_EVT_SECURE_RESULT) {
			vendor_secure_status = p[1];
			vendor_secure_done = 1;
		} else if (p[0] == INTEL_EVT_BOOTUP)
			vendor_boot_done = 1;
		break;
	}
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

/* Move the next complete ACL packet out of the input buffer. */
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

/* Handlers may write to USB or exit, so they run without the lock. */
static void
bulk_parse(void)
{
	uint8_t pkt[ACL_HDR_LEN + ACL_DATA_MAX];
	int len;

	while ((len = bulk_take(pkt)) > 0)
		acl_input(pkt, len);
	explicit_bzero(pkt, sizeof(pkt));
}

/* Count consecutive event endpoint failures and give up on a dead adapter. */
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
pump(int ms)
{
	struct pollfd pfd[2];
	uint8_t tmp[1024];
	ssize_t n;
	int failed, l, nfd;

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
		if (event_len + n > (int)sizeof(event_buf)) {
			explicit_bzero(event_buf, sizeof(event_buf));
			event_len = 0;
		}
		memcpy(event_buf + event_len, tmp, n);
		event_len += n;
	}
	check_usb(failed || usb_read_failed(n));
	while (event_len >= HCI_EVT_HDR_LEN &&
	    event_len >= HCI_EVT_HDR_LEN + event_buf[1]) {
		l = event_buf[1];
		/* Not NUM_COMPLETED: it arrives all through streaming. */
		if (event_buf[0] != HCI_EVT_NUM_COMPLETED)
			trace("evt", event_buf[0], event_buf + HCI_EVT_HDR_LEN,
			    event_buf[0] == HCI_EVT_LINK_KEY_NOTIFY ?
			    BDADDR_LEN : l);
		handle_event(event_buf[0], event_buf + HCI_EVT_HDR_LEN, l);
		l += HCI_EVT_HDR_LEN;
		event_len -= l;
		memmove(event_buf, event_buf + l, event_len);
		explicit_bzero(event_buf + event_len, l);
	}

	if (bulk_thread_started) {
		bulk_parse();
	} else if (!bulk_raw_mode) {
		set_timeout(2);
		while ((n = read(fd_bulk, tmp, sizeof(tmp))) > 0)
			bulk_append(tmp, n);
		bulk_parse();
	}
	acl_flush();
	explicit_bzero(tmp, sizeof(tmp));
	pump_active = 0;
}

/* AVDTP command exchange. */
static int
av_cmd(uint8_t sig, const uint8_t *p, int plen, uint8_t *out)
{
	static uint8_t label;
	uint8_t buf[64];
	int n;

	if (plen > (int)sizeof(buf) - AVDTP_HDR_LEN)
		return -1;
	label = (label + 1) & 0x0f;
	buf[0] = AVDTP_LABEL(label) | AVDTP_MSG_COMMAND;
	buf[1] = sig;
	if (plen > 0)
		memcpy(buf + AVDTP_HDR_LEN, p, plen);
	av_reply_ready = 0;
	av_wait_label = label;
	av_wait_sig = sig;
	av_waiting = 1;
	l2cap_send(&channels[CH_SIGNALLING], buf, AVDTP_HDR_LEN + plen);
	if (!wait_flag(&av_reply_ready, TMO_AVDTP)) {
		av_waiting = 0;
		if (sig != AVDTP_CLOSE)		/* CLOSE follows Ctrl-C */
			check_interrupt();
		return -1;
	}
	av_waiting = 0;
	if ((av_rsp[0] & AVDTP_MSG_MASK) != AVDTP_MSG_ACCEPT ||
	    av_rsp_len < AVDTP_HDR_LEN || av_rsp[1] != sig)
		return -1;
	n = av_rsp_len - AVDTP_HDR_LEN;
	if (out != NULL && n > 0)
		memcpy(out, av_rsp + AVDTP_HDR_LEN, n);
	return n;
}

/* Intel firmware loading. */
static void
hexline(const uint8_t *p, int n)
{
	while (n-- > 0)
		SAY(stdout, " %02x", *p++);
	SAY(stdout, "\n");
}

static int
intel_version(int show)
{
	uint8_t arg = INTEL_TLV_FORMAT_ARG, *r = command_reply;
	int i, st, len, img = -1;

	if ((st = hci_cmd_wait(INTEL_CMD_READ_VERSION, &arg, 1))) {
		QWARNX("intel read version failed (status 0x%02x)", st);
		return -1;
	}
	len = command_reply_len;
	for (i = 1; i + 2 <= len && i + 2 + r[i + 1] <= len;
	    i += 2 + r[i + 1]) {
		if (show) {
			SAY(stdout, "tlv %02x len %d:", r[i], r[i + 1]);
			hexline(r + i + 2, r[i + 1]);
		}
		if (r[i] == INTEL_TLV_IMAGE_TYPE && r[i + 1] >= 1)
			img = r[i + 2];
	}
	if (img >= 0 || len != INTEL_LEGACY_VER_LEN) {
		if (img < 0 && show) {
			SAY(stdout, "no image type in the reply (%d bytes):",
			    len);
			hexline(r, len);
		}
		return img;
	}

	if (show)
		SAY(stdout, "hw variant %u rev %u, fw variant %02x rev %u, build "
		    "%u week %u/%u, firmware likely ibt-%u-%u-%u.sfi\n",
		    r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[2], r[3],
		    r[5]);
	if (r[4] == INTEL_FW_BOOTLOADER)
		return INTEL_IMG_BOOTLOADER;
	if (r[4] == INTEL_FW_OPERATIONAL)
		return INTEL_IMG_OPERATIONAL;
	return -1;
}

static int
intel_boot_params(void)
{
	uint8_t *r;

	r = command_reply;
	if (hci_cmd_wait(INTEL_CMD_READ_BOOT, NULL, 0) ||
	    command_reply_len < INTEL_BOOT_LEN) {
		QWARNX("could not read the boot parameters");
		return -1;
	}
	SAY(stderr, "boot params: dev_revid %u secure_boot %u "
	    "key_type %u limited_cce %u\n", get_le16(r + INTEL_BOOT_DEV_REVID),
	    r[INTEL_BOOT_SECURE], r[INTEL_BOOT_KEY_TYPE],
	    r[INTEL_BOOT_LIMITED_CCE]);
	return r[INTEL_BOOT_SECURE] != 0;
}

/* Return 0 for an unrelated event, 1 for this fragment's ACK, -1 on error. */
static int
check_fragment_ack(uint8_t type, const uint8_t *b, int n)
{
	unsigned int op;

	if (n < 6 || b[0] != HCI_EVT_CMD_COMPLETE || b[1] < 4 ||
	    b[1] > n - HCI_EVT_HDR_LEN)
		return 0;
	op = get_le16(b + 3);
	if (op != INTEL_CMD_SECURE_SEND)
		return 0;
	if (b[5] != HCI_STATUS_OK) {
		QWARNX("download fragment %02x failed (status 0x%02x)",
		    type, b[5]);
		return -1;
	}
	return 1;
}

static void
intel_fragment(uint8_t type, const uint8_t *d, size_t len)
{
	uint8_t p[1 + INTEL_FRAG_MAX], b[INTEL_BOOT_ACK_MAX];
	int64_t end;
	ssize_t n;

	p[0] = type;
	memcpy(p + 1, d, len);
	waiting_opcode = INTEL_CMD_SECURE_SEND;
	command_done = 0;
	hci_cmd(INTEL_CMD_SECURE_SEND, p, len + 1);

	end = now_ms() + TMO_INTEL_ACK;
	for (;;) {
		set_timeout(TMO_POLL);
		if ((n = read(fd_bulk, b, sizeof(b))) > 0) {
			int ack = check_fragment_ack(type, b, n);
			if (ack < 0)
				errx(1, "controller rejected download fragment %02x",
				    type);
			if (ack > 0)
				break;
		}
		pump(1);
		if (command_done) {
			if (command_status != HCI_STATUS_OK)
				errx(1, "download fragment %02x failed "
				    "(status 0x%02x)", type, command_status);
			break;
		}
		if (vendor_secure_done && vendor_secure_status)
			errx(1, "the controller rejected the firmware "
			    "(result 0x%02x)", vendor_secure_status);
		if (quit)
			exit(1);
		if (now_ms() > end)
			errx(1, "no acknowledgment for download fragment %02x",
			    type);
	}
	waiting_opcode = -1;
}

static uint8_t *
firmware_read(const char *path, size_t *sizep)
{
	struct stat st;
	uint8_t *fw;
	FILE *f;
	int fd;

	if ((fd = open(path, O_RDONLY | O_NOFOLLOW)) == -1)
		err(1, "%s", path);
	if (fstat(fd, &st) == -1)
		err(1, "%s", path);
	if (!S_ISREG(st.st_mode) || st.st_size > INTEL_FW_MAX_SIZE)
		errx(1, "%s: not a usable firmware file", path);
	*sizep = st.st_size;
	if ((fw = malloc(*sizep)) == NULL)
		err(1, NULL);
	if ((f = fdopen(fd, "r")) == NULL)
		err(1, "%s", path);
	if (fread(fw, 1, *sizep, f) != *sizep)
		errx(1, "%s: short read", path);
	fclose(f);
	return fw;
}

static void
intel_boot(const char *path, int ecdsa)
{
	static const uint8_t reset_boot[4] = INTEL_RESET_BOOT;
	static const uint8_t evt_mask[8] = INTEL_EVENT_MASK;
	static const struct frag ecdsa_hdr[] = {
		{ INTEL_FRAG_PUBKEY, INTEL_ECDSA_KEY_OFF, INTEL_ECDSA_CHUNK },
		{ INTEL_FRAG_SIGNATURE, INTEL_ECDSA_SIG_OFF, INTEL_ECDSA_CHUNK },
		{ 0, 0, 0 }
	}, rsa_hdr[] = {
		{ INTEL_FRAG_PUBKEY, INTEL_RSA_KEY1_OFF, INTEL_RSA_CHUNK },
		{ INTEL_FRAG_PUBKEY, INTEL_RSA_KEY2_OFF, INTEL_RSA_CHUNK },
		{ INTEL_FRAG_SIGNATURE, INTEL_RSA_SIG1_OFF, INTEL_RSA_CHUNK },
		{ INTEL_FRAG_SIGNATURE, INTEL_RSA_SIG2_OFF, INTEL_RSA_CHUNK },
		{ 0, 0, 0 }
	};
	const struct frag *f;
	uint8_t *fw, rp[INTEL_RESET_LEN];
	size_t size, sent, ready;
	size_t hdr, off;
	uint32_t boot;
	int boot_found;

	hdr = ecdsa ? INTEL_ECDSA_HDR_LEN : INTEL_RSA_HDR_LEN;
	boot = 0;
	boot_found = 0;

	fw = firmware_read(path, &size);
	if (size < hdr)
		errx(1, "%s: too small to be an Intel firmware file", path);
	if ((size - hdr) % INTEL_FRAG_ALIGN != 0)
		errx(1, "%s: firmware payload is not four-byte aligned", path);
	for (off = hdr; off < size; ) {
		const uint8_t *cmd = fw + off;
		size_t clen;

		if (size - off < HCI_CMD_HDR_LEN)
			errx(1, "%s: truncated firmware command", path);
		clen = HCI_CMD_HDR_LEN + cmd[2];
		if (clen > size - off)
			errx(1, "%s: truncated firmware command", path);
		if (get_le16(cmd) == INTEL_CMD_WRITE_BOOT) {
			if (cmd[2] < 4)
				errx(1, "%s: invalid boot address command", path);
			boot = cmd[3] | cmd[4] << 8 | cmd[5] << 16 |
			    (uint32_t)cmd[6] << 24;
			boot_found = 1;
		}
		off += clen;
	}
	if (!boot_found)
		errx(1, "%s: no boot address in the firmware", path);

	if (intel_boot_params() != 1)
		errx(1, "Intel secure boot is not enabled");
	SAY(stderr, "loading %s (%zu bytes, %s header)\n", path, size,
	    ecdsa ? "ECDSA" : "RSA");
	vendor_secure_done = 0;
	bulk_raw_mode = 1;

	intel_fragment(INTEL_FRAG_CSS, fw, INTEL_CSS_LEN);
	for (f = ecdsa ? ecdsa_hdr : rsa_hdr; f->len != 0; f++)
		intel_fragment(f->type, fw + f->off, f->len);

	sent = hdr;
	ready = 0;
	while (size - sent - ready >= HCI_CMD_HDR_LEN) {
		const uint8_t *cmd = fw + sent + ready;

		if (cmd[2] > size - sent - ready - HCI_CMD_HDR_LEN)
			errx(1, "%s: truncated firmware file", path);
		if (get_le16(cmd) == INTEL_CMD_WRITE_BOOT && cmd[2] >= 4) {
			boot = cmd[3] | cmd[4] << 8 | cmd[5] << 16 |
			    (uint32_t)cmd[6] << 24;
			boot_found = 1;
		}
		ready += HCI_CMD_HDR_LEN + cmd[2];
		while (ready >= INTEL_FRAG_MAX) {
			intel_fragment(INTEL_FRAG_PAYLOAD, fw + sent,
			    INTEL_FRAG_MAX);
			sent += INTEL_FRAG_MAX;
			ready -= INTEL_FRAG_MAX;
		}
		if (ready > 0 && ready % INTEL_FRAG_ALIGN == 0) {
			intel_fragment(INTEL_FRAG_PAYLOAD, fw + sent, ready);
			sent += ready;
			ready = 0;
		}
	}
	bulk_raw_mode = 0;
	if (!boot_found)
		errx(1, "%s: no boot address in the firmware", path);
	if (sent + ready != size || ready != 0) {
		free(fw);
		errno = EINVAL;
		err(1, "%s: trailing or unaligned firmware data", path);
	}
	free(fw);

	if (!wait_flag(&vendor_secure_done, TMO_INTEL_DONE))
		errx(1, "the controller never confirmed the download");
	if (vendor_secure_status)
		errx(1, "the controller rejected the firmware (result 0x%02x)",
		    vendor_secure_status);

	memcpy(rp, reset_boot, sizeof(reset_boot));
	rp[4] = boot;
	rp[5] = boot >> 8;
	rp[6] = boot >> 16;
	rp[7] = boot >> 24;
	vendor_boot_done = 0;
	hci_cmd(INTEL_CMD_RESET, rp, INTEL_RESET_LEN);
	if (wait_flag(&vendor_boot_done, TMO_INTEL_BOOT))
		SAY(stderr, "firmware running\n");
	else
		QWARNX("no boot event; if the device came back under a new "
		    "ugen unit, run again with that unit");
	pump(300);

	usb_reopen();
	hci_cmd_try(INTEL_CMD_SET_EVT_MASK, evt_mask, sizeof(evt_mask),
	    TMO_CMD_SHORT);
}

/* Controller reset and firmware upload commands. */
static void
intel_reset(void)
{
	static const uint8_t rp[INTEL_RESET_LEN] = INTEL_RESET_BOOTLOADER;

	hci_cmd(INTEL_CMD_RESET, rp, INTEL_RESET_LEN);
	pump(500);
	SAY(stderr, "reset sent; wait a few seconds and check dmesg for "
	    "the ugen unit it comes back as\n");
}

static void
intel_setup(const char *fw, int ecdsa, int info)
{
	int img;

	img = intel_version(info);
	if (info) {
		intel_boot_params();
		return;
	}
	if (img == INTEL_IMG_OPERATIONAL)
		return;
	if (img != INTEL_IMG_BOOTLOADER)
		errx(1, "unexpected Intel image type %d, try btspk info", img);
	if (fw == NULL)
		errx(1, "the controller needs firmware: btspk -f ibt-XX.sfi");
	intel_boot(fw, ecdsa);
}

static void
upload(const char *fw, int ecdsa)
{
	int img;

	if (fw == NULL)
		errx(1, "upload requires a firmware file: "
		    "btspk -f ibt-XX.sfi upload");
	img = intel_version(0);
	if (img != INTEL_IMG_BOOTLOADER)
		errx(1, "the controller is not in the bootloader "
		    "(image type %d)", img);
	intel_boot(fw, ecdsa);
}

/* Build the mask of events we ask the controller to report. */
static void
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

static void
hci_init(void)
{
	uint8_t p[HCI_EVT_MASK_LEN];

	bulk_start();
	hci_must(HCI_CMD_RESET, NULL, 0, "controller reset failed");

	hci_event_mask(p);
	hci_must(HCI_CMD_SET_EVENT_MASK, p, HCI_EVT_MASK_LEN,
	    "could not enable required HCI events");

	p[0] = HCI_SSP_ENABLE;
	hci_must(HCI_CMD_WRITE_SSP_MODE, p, 1,
	    "controller refused Secure Simple Pairing; "
	    "refusing to continue in insecure mode");

	p[0] = 1;
	hci_must(HCI_CMD_WRITE_SECURE_CONNECTIONS, p, 1,
	    "controller refused Secure Connections; refusing to "
	    "continue in insecure mode");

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

static void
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
		SAY(stdout, "no devices found; is the device in pairing mode?\n");
}

/* Link teardown. */
static void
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

/* Pairing, authentication and encrypted link setup. */
static void
link_up(void)
{
	uint8_t p[13];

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
	check_rejected_key();

	if (hci_cmd_wait(HCI_CMD_READ_ENCRYPTION_KEY_SIZE, p, 2) !=
	    HCI_STATUS_OK || command_reply_len < 4 ||
	    command_reply[3] < HCI_LINK_KEY_LEN)
		errx(1, "encryption key is shorter than 128 bits");
	pump(TMO_LINK_SETUP);
	check_rejected_key();
}

static void
set_flush_timeout(void)
{
	uint8_t p[4];

	if (flush_ms == 0)
		return;
	put_le16(p, acl_handle);
	put_le16(p + 2, HCI_SLOTS_PER_MS(flush_ms));
	hci_cmd_try(HCI_CMD_WRITE_FLUSH_TO, p, 4, TMO_CMD_SHORT);
}

/* A2DP sink negotiation and audio streaming. */
/* Return the first free audio sink endpoint. */
static int
a2dp_find_sink(void)
{
	uint8_t r[256];
	int i, n;

	if ((n = av_cmd(AVDTP_DISCOVER, NULL, 0, r)) < AVDTP_SEP_INFO_LEN)
		errx(1, "AVDTP discover failed");
	for (i = 0; i + AVDTP_SEP_INFO_LEN <= n; i += AVDTP_SEP_INFO_LEN)
		if ((r[i + 1] >> AVDTP_SEP_MEDIA_SHIFT) == AVDTP_MEDIA_AUDIO &&
		    (r[i + 1] & AVDTP_SEP_TSEP_SINK) &&
		    !(r[i] & AVDTP_SEP_INUSE) && r[i] >> AVDTP_SEID_SHIFT)
			return r[i] >> AVDTP_SEID_SHIFT;
	errx(1, "no free A2DP sink on the device");
}

/* Choose SBC settings from the sink's four capability bytes. */
static void
a2dp_choose_sbc(struct a2dp *a, const uint8_t *caps)
{
	const int need = A2DP_BLOCKS_16 | A2DP_SUBBANDS_8 | A2DP_ALLOC_LOUDNESS;
	int freq, mode;

	if (caps[0] & A2DP_FREQ_48000)
		freq = A2DP_FREQ_48000;
	else if (caps[0] & A2DP_FREQ_44100)
		freq = A2DP_FREQ_44100;
	else
		errx(1, "no usable sample rate");
	if (caps[0] & A2DP_MODE_JOINT)
		mode = A2DP_MODE_JOINT;
	else if (caps[0] & A2DP_MODE_STEREO)
		mode = A2DP_MODE_STEREO;
	else
		errx(1, "no stereo mode");
	if ((caps[1] & need) != need)
		errx(1, "the device lacks 16 blocks, 8 subbands or loudness");
	if (caps[2] < A2DP_BITPOOL_MIN || caps[3] < caps[2])
		errx(1, "bad SBC bitpool range");

	a->sample_rate = freq == A2DP_FREQ_44100 ? 44100 : 48000;
	a->sbc_mode = mode == A2DP_MODE_JOINT ? SBC_MODE_JOINT_STEREO :
	    SBC_MODE_STEREO;
	a->sbc_bitpool = caps[3] < A2DP_BITPOOL_MAX ? caps[3] :
	    A2DP_BITPOOL_MAX;
	if (a->sbc_bitpool < caps[2])
		errx(1, "unusable SBC bitpool range");
	a->codec_info[0] = freq | mode;
	a->codec_info[1] = need;
	a->codec_info[2] = caps[2];
	a->codec_info[3] = a->sbc_bitpool;
}

static void
a2dp_negotiate(struct a2dp *a)
{
	uint8_t r[256], p[12] = { 0 };
	int i, n, len;

	a->remote_seid = a2dp_find_sink();
	p[0] = a->remote_seid << AVDTP_SEID_SHIFT;
	if ((n = av_cmd(AVDTP_GET_CAPABILITIES, p, 1, r)) < 0)
		errx(1, "AVDTP get capabilities failed");
	for (i = 0; ; i += 2 + len) {
		if (n - i < 2)
			errx(1, "the device offers no SBC");
		if ((len = r[i + 1]) > n - i - 2)
			errx(1, "bad AVDTP capability length");
		if (r[i] == AVDTP_CAP_CODEC && len >= AVDTP_CODEC_INFO_LEN &&
		    r[i + 3] == AVDTP_CODEC_SBC)
			break;
	}
	a2dp_choose_sbc(a, r + i + 4);

	p[1] = AVDTP_LOCAL_SEID << AVDTP_SEID_SHIFT;
	p[2] = AVDTP_CAP_TRANSPORT;
	p[4] = AVDTP_CAP_CODEC;
	p[5] = AVDTP_CODEC_INFO_LEN;
	p[6] = AVDTP_MEDIA_AUDIO;
	p[7] = AVDTP_CODEC_SBC;
	memcpy(p + 8, a->codec_info, 4);
	if (av_cmd(AVDTP_SET_CONFIGURATION, p, sizeof(p), NULL) < 0)
		errx(1, "the device rejected the configuration");
	if (av_cmd(AVDTP_OPEN, p, 1, NULL) < 0)
		errx(1, "the device would not open the stream");
}

static void
sbc_setup(sbc_t *sbc, const struct a2dp *a)
{
	if (sbc_init(sbc, 0) == -1)
		errx(1, "sbc_init failed");
	sbc->frequency = a->sample_rate == 44100 ? SBC_FREQ_44100 :
	    SBC_FREQ_48000;
	sbc->blocks = SBC_BLK_16;
	sbc->subbands = SBC_SB_8;
	sbc->mode = a->sbc_mode;
	sbc->allocation = SBC_AM_LOUDNESS;
	sbc->bitpool = a->sbc_bitpool;
	sbc->endian = SBC_LE;
}

/* How many SBC frames go into each media packet. */
static int
frames_per_packet(size_t framelen, int wanted)
{
	int mtu = channels[CH_MEDIA].out_mtu;
	int n = (mtu - MEDIA_HDR_LEN) / framelen;

	if (n > (int)(SBC_OUT_MAX / framelen))
		n = SBC_OUT_MAX / framelen;
	if (n > wanted)
		n = wanted;
	if (n > MEDIA_MAX_FRAMES)
		n = MEDIA_MAX_FRAMES;
	if ((size_t)mtu < MEDIA_HDR_LEN + framelen || n < 1)
		errx(1, "the device's L2CAP MTU is too small");
	return n;
}

static struct sio_hdl *
audio_open(const char *dev, int rate, int bufms, struct sio_par *par)
{
	struct sio_hdl *hdl;

	if ((hdl = sio_open(dev, SIO_REC, 0)) == NULL)
		errx(1, "cannot open sndio device %s", dev);
	if (pledge("stdio unix audio", NULL) == -1)
		err(1, "pledge stdio unix audio");
	sio_initpar(par);
	par->bits = 16;
	par->sig = 1;
	par->le = 1;
	par->rchan = 2;
	par->rate = rate;
	par->round = rate * STREAM_BLOCK_MS / 1000;
	par->appbufsz = rate * bufms / 1000;
	if (par->appbufsz < 2 * par->round)
		par->appbufsz = 2 * par->round;
	if (!sio_setpar(hdl, par) || !sio_getpar(hdl, par) ||
	    par->bits != 16 || par->sig != 1 || par->le != 1 ||
	    par->rchan != 2 || par->rate != (unsigned int)rate)
		errx(1, "sndio will not give %d Hz 16 bit stereo", rate);
	if (!sio_start(hdl))
		errx(1, "sio_start failed");
	return hdl;
}

/* Capture, encode and send until interrupted or disconnected. */
static void
stream(const struct a2dp *a, const char *dev, int wanted, int bufms)
{
	struct sio_hdl *hdl;
	struct sio_par par;
	sbc_t sbc;
	uint8_t *pcm, pkt[MEDIA_HDR_LEN + SBC_OUT_MAX], *out;
	size_t codesize, framelen, want, have = 0, n;
	ssize_t written;
	uint32_t ts = 0, ssrc = arc4random();
	uint16_t seq = 0;
	int nf, i;

	sbc_setup(&sbc, a);
	codesize = sbc_get_codesize(&sbc);
	framelen = sbc_get_frame_length(&sbc);
	if (codesize == 0 || framelen == 0 || framelen > SBC_OUT_MAX)
		errx(1, "unexpected SBC frame size");
	nf = frames_per_packet(framelen, wanted);
	want = codesize * nf;
	if ((pcm = malloc(want)) == NULL)
		err(1, NULL);
	hdl = audio_open(dev, a->sample_rate, bufms, &par);
	SAY(stderr, "streaming %d Hz, %d frames per packet, %u ms "
	    "buffer (Ctrl-C to stop)\n", a->sample_rate, nf,
	    par.appbufsz * 1000 / par.rate);

	out = pkt + MEDIA_HDR_LEN;
	while (!quit && connected) {
		if ((n = sio_read(hdl, pcm + have, want - have)) == 0) {
			if (!sio_eof(hdl))
				errx(1, "sndio read failed");
			break;
		}
		if ((have += n) < want)
			continue;
		have = 0;
		for (i = 0; i < nf; i++)
			if (sbc_encode(&sbc, pcm + i * codesize, codesize,
			    out + i * framelen, framelen, &written) < 0 ||
			    written != (ssize_t)framelen)
				errx(1, "sbc_encode failed");
		pkt[0] = RTP_VERSION_2;
		pkt[1] = RTP_PT_DYNAMIC;
		put_be16(pkt + 2, seq++);
		put_be32(pkt + 4, ts);
		put_be32(pkt + 8, ssrc);
		pkt[RTP_HDR_LEN] = nf;
		ts += nf * A2DP_SAMPLES_PER_FRAME;
		l2cap_send(&channels[CH_MEDIA], pkt,
		    MEDIA_HDR_LEN + nf * framelen);
		pump(0);
	}
	sio_close(hdl);
	sbc_finish(&sbc);
	explicit_bzero(pkt, sizeof(pkt));
	explicit_bzero(pcm, want);
	free(pcm);
}

static void
play(const char *addr, const char *dev, int nframes, int bufms)
{
	struct a2dp a;
	uint8_t p[1];

	if (bd_aton(addr, remote_bdaddr) == -1)
		errx(1, "%s: not a Bluetooth address", addr);
	link_up();
	set_flush_timeout();

	if (l2cap_connect(CH_SIGNALLING, PSM_AVDTP) == -1)
		errx(1, "could not establish the AVDTP signalling channel");
	a2dp_negotiate(&a);
	if (l2cap_connect(CH_MEDIA, PSM_AVDTP) == -1)
		errx(1, "could not establish the AVDTP media channel");
	p[0] = a.remote_seid << AVDTP_SEID_SHIFT;
	if (av_cmd(AVDTP_START, p, 1, NULL) < 0)
		errx(1, "the device would not start the stream");
	stream(&a, dev, nframes, bufms);
	av_cmd(AVDTP_CLOSE, p, 1, NULL);
}

/* Filesystem restrictions and the USB helper process. */
static void
unveil_must(const char *path, const char *mode)
{
	if (unveil(path, mode) == -1)
		err(1, "unveil %s", path ? path : "lock");
}

static void
sandbox(const char *dev)
{
	struct passwd *pw;
	char path[PATH_MAX];

	if (dev != NULL) {
		if ((pw = getpwuid(getuid())) == NULL)
			err(1, "cannot determine the user's home directory");
		sndio_path(pw, path, sizeof(path));
		unveil_must(path, "rwc");
		unveil_must(key_dir, "rwc");
		unveil_must("/tmp/sndio", "w");
	}
	unveil_must(NULL, NULL);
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

/* Fields that never vary must have the values this program sends. */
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

/* Forward an allowlisted HCI command or clear-halt request. */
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

/* Forward an allowlisted ioctl on the bulk endpoint. */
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
#ifdef USB_SET_BULK_RA
	    (msg->request == USB_SET_BULK_RA && boolean) ||
#endif
	    (msg->request == USB_SET_SHORT_XFER && boolean));
	if (!valid) {
		errno = EINVAL;
		return -1;
	}
	return ioctl(fd_bulk, msg->request, &msg->value);
}

/*
 * Keep USB ioctls in a separate process.  pledge(2) cannot permit the ugen
 * ioctls used here, so the helper relies on pre-opened descriptors and a
 * strict request allowlist instead.
 */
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

static void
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

/* Process restrictions and privilege handling. */
static void
pledge_main(int play_mode)
{
	const char *promises;

	if (play_mode)
		promises = "stdio rpath wpath cpath unix tty audio";
	else
		promises = "stdio unix";
	if (pledge(promises, NULL) == -1)
		err(1, "pledge %s", promises);
}

static void
drop_privileges(void)
{
	struct passwd *pw;
	const char *user;

	if (geteuid() != 0)
		return;
	if ((user = getenv("DOAS_USER")) == NULL)
		errx(1, "must be run through doas when invoked as root");
	if ((pw = getpwnam(user)) == NULL)
		errx(1, "%s: unknown user", user);
	if (initgroups(pw->pw_name, pw->pw_gid) == -1 ||
	    setresgid(pw->pw_gid, pw->pw_gid, pw->pw_gid) == -1 ||
	    setresuid(pw->pw_uid, pw->pw_uid, pw->pw_uid) == -1)
		err(1, "cannot drop privileges");
	setenv("HOME", pw->pw_dir, 1);
}

static void
onsig(int sig)
{
	(void)sig;
	quit = 1;
}

/* Command-line interface. */
static int
number(int opt, const char *s, int lo, int hi)
{
	const char *errstr;
	int v = strtonum(s, lo, hi, &errstr);

	if (errstr != NULL)
		errx(1, "-%c %s: %s", opt, s, errstr);
	return v;
}

static void
signals_init(void)
{
	struct sigaction sa;

	memset(&sa, 0, sizeof(sa));
	sigemptyset(&sa.sa_mask);
	sa.sa_handler = onsig;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	sa.sa_handler = SIG_IGN;
	sigaction(SIGPIPE, &sa, NULL);
}

static __dead void
usage(void)
{
	fprintf(stderr,
	    "usage: %s [-Eqv] [-f firmware.sfi] [-u unit] "
	    "info | reset | scan | upload\n"
	    "       %s [-qv] [-F ms] [-b ms] [-d device] [-n frames] "
	    "[-u unit] play bdaddr\n", getprogname(), getprogname());
	exit(1);
}

static int
valid_command(int argc, char *argv[])
{
	uint8_t addr[BDADDR_LEN];

	if (strcmp(argv[0], "play") == 0) {
		if (argc != 2)
			return 0;
		if (bd_aton(argv[1], addr) == -1)
			errx(1, "%s: not a Bluetooth address", argv[1]);
		return 1;
	}
	return argc == 1 && (strcmp(argv[0], "info") == 0 ||
	    strcmp(argv[0], "reset") == 0 || strcmp(argv[0], "scan") == 0 ||
	    strcmp(argv[0], "upload") == 0);
}

/* Select a controller operation and start the protocol. */
int
main(int argc, char *argv[])
{
	usb_device_descriptor_t dd;
	const char *dev = "snd/mon", *fwpath = NULL;
	int nframes = STREAM_FRAMES_DEFAULT, bufms = STREAM_BUFFER_MS;
	int c, unit = 0, ecdsa = 0, playing, scanning, info;

	while ((c = getopt(argc, argv, "EF:b:d:f:n:qu:v")) != -1) {
		switch (c) {
		case 'E':
			ecdsa = 1;
			break;
		case 'F':
			flush_ms = number(c, optarg, 0, 1000);
			break;
		case 'b':
			bufms = number(c, optarg, STREAM_BLOCK_MS * 2, 60000);
			break;
		case 'd':
			dev = optarg;
			break;
		case 'f':
			fwpath = optarg;
			break;
		case 'n':
			nframes = number(c, optarg, 1, MEDIA_MAX_FRAMES);
			break;
		case 'q':
			quiet = 1;
			break;
		case 'u':
			unit = number(c, optarg, 0, INT_MAX);
			break;
		case 'v':
			verbose = 1;
			break;
		default:
			usage();
		}
	}
	argc -= optind;
	argv += optind;
	if (argc < 1)
		usage();
	if (!valid_command(argc, argv))
		usage();
	playing = strcmp(argv[0], "play") == 0;
	scanning = strcmp(argv[0], "scan") == 0;
	info = strcmp(argv[0], "info") == 0;
	if (playing) {
		if (strncmp(dev, "snd/", 4) != 0)
			errx(1, "unsupported sndio device %s (use snd/)", dev);
		QWARNX("using Just Works pairing; it has no MITM protection");
	}
	if (verbose)
		SAY(stderr, "btspk %s, built %s %s\n", BTSPK_VERSION,
		    __DATE__, __TIME__);
	umask(077);
	signals_init();
	atexit(disconnect);

	usb_open(unit);
	if (ioctl(fd_control, USB_GET_DEVICE_DESC, &dd) == 0 &&
	    UGETW(dd.idVendor) == BT_USB_VENDOR_INTEL) {
		if (strcmp(argv[0], "reset") == 0) {
			intel_reset();
			return 0;
		}
		if (strcmp(argv[0], "upload") == 0) {
			upload(fwpath, ecdsa);
			return 0;
		}
		intel_setup(fwpath, ecdsa, info);
		if (info)
			return 0;
	} else if (info || strcmp(argv[0], "reset") == 0 ||
	    strcmp(argv[0], "upload") == 0)
		errx(1, "not an Intel controller");

	if (playing)
		setpriority(PRIO_PROCESS, 0, STREAM_NICE);	/* needs root */
	drop_privileges();
	if (playing) {
		sndio_dir_init();
		keypath_init();
	}
	if (playing || scanning)
		sandbox(playing ? dev : NULL);
	usb_helper_start();
	pledge_main(playing);

	hci_init();
	if (scanning)
		scan();
	else
		play(argv[1], dev, nframes, bufms);
	return 0;
}
