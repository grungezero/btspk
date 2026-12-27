#ifndef _BTSPK_H_
#define _BTSPK_H_

/*
 * btspk - play audio from sndio on a Bluetooth A2DP device.
 *
 * Uses HCI over ugen(4), implements L2CAP and AVDTP, and encodes audio
 * with libsbc.  It handles the Intel legacy ROM controllers (7260, 7265)
 * that take a .bseq patch; the sequence follows Linux btintel.c.
 *
 * btspk [-qv] [-f patch.bseq] [-u unit] info | reset | scan | upload
 * btspk [-qv] [-F ms] [-b ms] [-d device] [-f patch.bseq] [-n frames]
 *     [-p bitpool] [-u unit] play bdaddr
 */

#include <sys/types.h>
#include <sys/ioctl.h>

#include <dev/usb/usb.h>

#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>

struct passwd;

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
#define HCI_CMD_DELETE_STORED_KEY	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0012)
#define HCI_CMD_AUTH_REQUESTED	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0011)
#define HCI_CMD_SET_ENCRYPTION	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0013)
#define HCI_CMD_REMOTE_NAME	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x0019)
#define HCI_CMD_IO_CAP_REPLY	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x002b)
#define HCI_CMD_USER_CONFIRM	HCI_OPCODE(HCI_OGF_LINK_CTL, 0x002c)
#define HCI_CMD_SET_EVENT_MASK	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0001)
#define HCI_CMD_RESET		HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0003)
#define HCI_CMD_WRITE_FLUSH_TO	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0028)
#define HCI_CMD_WRITE_SSP_MODE	HCI_OPCODE(HCI_OGF_HOST_CTL, 0x0056)
#define HCI_CMD_WRITE_SECURE_CONNECTIONS \
				HCI_OPCODE(HCI_OGF_HOST_CTL, 0x007a)
#define HCI_CMD_READ_BUF_SIZE	HCI_OPCODE(HCI_OGF_INFO, 0x0005)
#define HCI_CMD_READ_ENCRYPTION_KEY_SIZE \
				HCI_OPCODE(HCI_OGF_STATUS, 0x0008)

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

#define HCI_EVT_BIT(evt)	(1ULL << ((evt) - 1))
#define HCI_EVT_MASK_LEN	8

#define HCI_STATUS_OK		0x00
#define HCI_STATUS_UNKNOWN_CMD	0x01
#define HCI_STATUS_UNSUPPORTED	0x11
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
#define HCI_CONN_LINK_OFF	9
#define HCI_LINK_ACL		0x01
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
#define L2CAP_OPT_FLUSH_TO	0x02
#define L2CAP_OPT_FLUSH_TO_LEN	2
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
#define AVDTP_MSG_REJECT	0x03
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
#define ACL_QUEUE_LEN		64	/* fits largest PDU at any MTU */
#define ACL_DEFERRED_LEN	64	/* PDUs made while pumping events */

/* Intel legacy ROM (7260, 7265) patch interface. */
#define INTEL_CMD_READ_VERSION	HCI_OPCODE(HCI_OGF_VENDOR, 0x0005)
#define INTEL_CMD_MFG_MODE	HCI_OPCODE(HCI_OGF_VENDOR, 0x0011)
#define INTEL_CMD_PATCH_DATA	HCI_OPCODE(HCI_OGF_VENDOR, 0x008e)
#define INTEL_CMD_SET_EVT_MASK	HCI_OPCODE(HCI_OGF_VENDOR, 0x0052)

#define INTEL_VER_LEN		10
#define INTEL_VER_PLATFORM	1
#define INTEL_VER_VARIANT	2
#define INTEL_VER_PATCH_NUM	9
#define INTEL_PLATFORM		0x37
#define INTEL_VARIANT_WP	0x07	/* 7260 */
#define INTEL_VARIANT_STP	0x08	/* 7265 */

#define INTEL_MFG_ON		0x01
#define INTEL_MFG_OFF		0x00
#define INTEL_MFG_KEEP		0x00	/* leave without a reset */
#define INTEL_MFG_DEACTIVATE	0x01	/* reset, patches off */
#define INTEL_MFG_ACTIVATE	0x02	/* reset, patches on */

#define BSEQ_COMMAND		0x01
#define BSEQ_EVENT		0x02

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
#define TMO_PATCH		10000
#define TMO_RESET_REPLY		2000	/* may not reply if it resets */
#define TMO_RESTART		1000	/* one version request after a reset */
#define INTEL_RESTART_TRIES	10
#define INTEL_DETACH_TRIES	100
#define INTEL_DETACH_REPLIED	10
#define INTEL_DETACH_MS		100
#define INTEL_RESTART_MS	300
#define TMO_LINK_SETUP		500
#define TMO_POLL		50
#define STREAM_REPORT_MS	5000
#define HCI_X_NOQUIT		0x01	/* keep waiting after Ctrl-C */
#define HCI_X_SOFT		0x02	/* a failed USB request is not fatal */
#define TMO_ACL_DRAIN		500
#define TMO_ACL_STALL		25000	/* above the 20 s supervision timeout */

#define EVBUF_SIZE		1024
#define RXBUF_SIZE		4096
#define CMD_RET_MAX		256
#define MAX_INQUIRY_RESULTS	32
#define KEY_LINE_MAX		128
#define KEY_FILE_MAX		(64 * 1024)
#define INTEL_FW_MAX_SIZE	(1024 * 1024)
#define ADDR_STR_LEN		18

#define STREAM_FRAMES_DEFAULT	4
#define STREAM_BUFFER_MS	60
#define STREAM_BLOCK_MS		10
#define STREAM_QUEUE_SLOTS	8
#define STREAM_NICE		-5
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

struct a2dp {
	int		sample_rate;
	int		sbc_mode;
	int		sbc_bitpool;
	uint8_t		remote_seid;
	uint8_t		codec_info[4];
};

extern volatile sig_atomic_t quit;
extern int verbose;
extern int quiet;
extern int flush_ms;

/* Quiet-aware diagnostics. */
#define SAY(fp, ...)	do { if (!quiet) fprintf(fp, __VA_ARGS__); } while (0)
#define QWARN(...)	do { if (!quiet) warn(__VA_ARGS__); } while (0)
#define QWARNX(...)	do { if (!quiet) warnx(__VA_ARGS__); } while (0)

extern int fd_control;
extern int fd_event;
extern int fd_bulk;
extern int fd_usb_helper;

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

extern uint8_t bulk_buf[RXBUF_SIZE];
extern int bulk_len;
extern pthread_mutex_t bulk_mutex;
extern pthread_t bulk_thread;
extern int bulk_thread_started;
extern atomic_int bulk_failed;		/* set by the reader thread */
extern int wake_pipe[2];

/* Outgoing ACL fragments waiting for controller buffer credits. */
struct acl_frag {
	int	len;
	uint8_t	data[ACL_HDR_LEN + ACL_DATA_MAX];
};

struct acl_pending {
	int	len;
	int	flushable;
	uint8_t	data[L2CAP_PDU_MAX];
};

extern char key_dir[PATH_MAX];

extern int connected;
extern uint8_t remote_bdaddr[BDADDR_LEN];

extern int waiting_opcode;
extern int command_status;
extern uint8_t command_reply[CMD_RET_MAX];
extern int command_reply_len;
extern int command_done;
extern int av_reply_ready;

/* Event the current patch command must produce: code, length, parameters. */
extern const uint8_t *patch_want;
extern int patch_result;		/* 0 waiting, 1 matched, -1 differs */

extern struct chan channels[CH_COUNT];
extern uint8_t av_rsp[256];
extern int av_rsp_len;
extern int av_waiting;
extern uint8_t av_wait_label;
extern uint8_t av_wait_sig;

/* Byte order, time and Bluetooth addresses. */

/* Internal interfaces. */
unsigned int	 get_le16(const uint8_t *);
void		 put_le16(uint8_t *, unsigned int);
void		 put_be16(uint8_t *, unsigned int);
void		 put_be32(uint8_t *, uint32_t);
int64_t		 now_ms(void);
void		 msleep(int);
int		 bd_aton(const char *, uint8_t *);
const char	*bd_ntoa(const uint8_t *);
void		 trace(const char *, unsigned int, const uint8_t *, int);
void		 keypath_init(void);
void		 sndio_path(const struct passwd *, char *, size_t);
void		 sndio_dir_init(void);
int		 key_load(const uint8_t *, uint8_t *);
int		 key_save(const uint8_t *, const uint8_t *, int);
int		 usb_do_request(struct usb_ctl_request *);
void		 set_timeout(int);
void		 usb_request(struct usb_ctl_request *, int, int, int, void *,
    int);
int		 usb_alive(void);
int		 usb_reopen(void);
void		 usb_open(int);
void		 bulk_append(const uint8_t *, int);
int		 usb_read_failed(ssize_t);
void		 bulk_start(void);
int		 hci_exchange(uint16_t, const void *, int, int, int);
void		 hci_cmd(uint16_t, const void *, int);
void		 check_interrupt(void);
int		 wait_flag(int *, int);
int		 hci_cmd_try(uint16_t, const void *, int, int);
int		 hci_cmd_wait(uint16_t, const void *, int);
void		 hci_must(uint16_t, const void *, int, const char *);
void		 acl_drain(int);
void		 acl_stats(unsigned int *, unsigned int *, int *, int *);
void		 l2cap_send(struct chan *, const uint8_t *, int);
int		 l2cap_connect(int, unsigned int);
void		 pump(int);
int		 av_cmd(uint8_t, const uint8_t *, int, uint8_t *);
void		 intel_setup(const char *, const char *);
void		 hci_event_mask(uint8_t *);
void		 hci_init(void);
void		 scan(void);
void		 disconnect(void);
void		 link_up(void);
void		 set_flush_timeout(void);
void		 play(const char *, const char *, int, int, int);
void		 usb_helper_start(void);

#endif /* _BTSPK_H_ */
