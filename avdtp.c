#include <err.h>
#include <stdint.h>
#include <string.h>

#include "btspk.h"

int
av_cmd(uint8_t sig, const uint8_t *p, int plen, uint8_t *out)
{
	static uint8_t label;
	uint8_t buf[64];
	int n, code;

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
	trace("avdtp-tx", sig, buf, AVDTP_HDR_LEN + plen);
	l2cap_send(&channels[CH_SIGNALLING], buf, AVDTP_HDR_LEN + plen);
	if (!wait_flag(&av_reply_ready, TMO_AVDTP)) {
		av_waiting = 0;
		if (sig != AVDTP_CLOSE)		/* CLOSE follows Ctrl-C */
			check_interrupt();
		return -1;
	}
	av_waiting = 0;
	if (av_rsp_len >= AVDTP_HDR_LEN &&
	    (av_rsp[0] & AVDTP_MSG_MASK) == AVDTP_MSG_REJECT) {
		/* These two name the failed item before the error code. */
		code = sig == AVDTP_SET_CONFIGURATION || sig == AVDTP_START ?
		    3 : 2;
		if (av_rsp_len > code)
			QWARNX("AVDTP command 0x%02x rejected (error 0x%02x)",
			    sig, av_rsp[code]);
		return -1;
	}
	if ((av_rsp[0] & AVDTP_MSG_MASK) != AVDTP_MSG_ACCEPT ||
	    av_rsp_len < AVDTP_HDR_LEN || av_rsp[1] != sig)
		return -1;
	n = av_rsp_len - AVDTP_HDR_LEN;
	if (out != NULL && n > 0)
		memcpy(out, av_rsp + AVDTP_HDR_LEN, n);
	return n;
}
