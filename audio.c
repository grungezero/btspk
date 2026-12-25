#include <sys/types.h>

#include <err.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <sbc/sbc.h>
#include <sndio.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "btspk.h"

static int		 a2dp_find_sink(void);
static void		 a2dp_choose_sbc(struct a2dp *, const uint8_t *, int);
static void		 a2dp_negotiate(struct a2dp *, int);
static void		 sbc_setup(sbc_t *, const struct a2dp *);
static int		 frames_per_packet(size_t, int);
static struct sio_hdl	*audio_open(const char *, int, int, struct sio_par *);
static void		*audio_capture(void *);
static void		 stream(const struct a2dp *, const char *, int, int);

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

static void
a2dp_choose_sbc(struct a2dp *a, const uint8_t *caps, int bitpool)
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
	if (bitpool > 0) {
		if (bitpool < caps[2] || bitpool > caps[3])
			errx(1, "the device accepts bitpool %d to %d",
			    caps[2], caps[3]);
		a->sbc_bitpool = bitpool;
	}
	a->codec_info[0] = freq | mode;
	a->codec_info[1] = need;
	a->codec_info[2] = caps[2];
	a->codec_info[3] = a->sbc_bitpool;
}

static void
a2dp_negotiate(struct a2dp *a, int bitpool)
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
	a2dp_choose_sbc(a, r + i + 4, bitpool);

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

static int
frames_per_packet(size_t framelen, int wanted)
{
	int mtu = channels[CH_MEDIA].out_mtu;
	int n;

	if ((size_t)mtu < MEDIA_HDR_LEN + framelen)
		errx(1, "the device's L2CAP MTU is too small");
	n = (mtu - MEDIA_HDR_LEN) / framelen;
	if (n > (int)(SBC_OUT_MAX / framelen))
		n = SBC_OUT_MAX / framelen;
	if (n > wanted)
		n = wanted;
	if (n > MEDIA_MAX_FRAMES)
		n = MEDIA_MAX_FRAMES;
	return n;
}

static struct sio_hdl *
audio_open(const char *dev, int rate, int bufms, struct sio_par *par)
{
	struct sio_hdl *hdl;

	if ((hdl = sio_open(dev, SIO_REC, 1)) == NULL)
		errx(1, "cannot open sndio device %s", dev);
	/* File access stays: link keys can be requested or saved mid-stream. */
	if (pledge("stdio rpath wpath cpath unix audio", NULL) == -1)
		err(1, "pledge after sio_open");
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

struct audio_queue {
	pthread_mutex_t	mutex;
	pthread_cond_t	ready;
	struct sio_hdl	*hdl;
	uint8_t		*data;
	size_t		want;
	int		count;
	int		head;
	int		tail;
	int		done;
	int		stop;
	int		failed;
	int		stopfd;		/* readable when shutting down */
};

/* Keep capture running while Bluetooth waits for ACL credits. */
static void *
audio_capture(void *arg)
{
	struct audio_queue *q = arg;
	struct pollfd *pfd = NULL;
	uint8_t *buf = NULL;
	size_t have, n;
	int stop, nfds, revents;

	if ((buf = malloc(q->want)) == NULL ||
	    (pfd = calloc(sio_nfds(q->hdl) + 1, sizeof(*pfd))) == NULL)
		goto fail;
	for (;;) {
		pthread_mutex_lock(&q->mutex);
		stop = q->stop;
		pthread_mutex_unlock(&q->mutex);
		if (stop)
			break;

		have = 0;
		while (have < q->want) {
			nfds = sio_pollfd(q->hdl, pfd, POLLIN);
			pfd[nfds].fd = q->stopfd;
			pfd[nfds].events = POLLIN;
			pfd[nfds].revents = 0;
			if (poll(pfd, nfds + 1, -1) == -1) {
				if (errno == EINTR)
					continue;
				goto fail;
			}
			if (pfd[nfds].revents)
				goto finished;
			revents = sio_revents(q->hdl, pfd);
			if (revents & POLLHUP)
				goto fail;
			if (!(revents & POLLIN))
				continue;
			n = sio_read(q->hdl, buf + have, q->want - have);
			if (n == 0 && sio_eof(q->hdl))
				goto fail;
			have += n;
		}

		pthread_mutex_lock(&q->mutex);
		while (q->count == STREAM_QUEUE_SLOTS && !q->stop)
			pthread_cond_wait(&q->ready, &q->mutex);
		if (q->stop) {
			pthread_mutex_unlock(&q->mutex);
			break;
		}
		memcpy(q->data + q->tail * q->want, buf, q->want);
		q->tail = (q->tail + 1) % STREAM_QUEUE_SLOTS;
		q->count++;
		pthread_cond_broadcast(&q->ready);
		pthread_mutex_unlock(&q->mutex);
	}
	goto finished;

fail:
	pthread_mutex_lock(&q->mutex);
	q->failed = 1;
	pthread_mutex_unlock(&q->mutex);
finished:
	pthread_mutex_lock(&q->mutex);
	q->done = 1;
	pthread_cond_broadcast(&q->ready);
	pthread_mutex_unlock(&q->mutex);
	if (buf != NULL) {
		explicit_bzero(buf, q->want);
		free(buf);
	}
	free(pfd);
	return NULL;
}

static void
stream(const struct a2dp *a, const char *dev, int wanted, int bufms)
{
	struct sio_hdl *hdl;
	struct sio_par par;
	struct audio_queue q;
	pthread_condattr_t attr;
	struct timespec deadline;
	int stop_pipe[2];
	pthread_t capture;
	sbc_t sbc;
	uint8_t *pcm, pkt[MEDIA_HDR_LEN + SBC_OUT_MAX], *out;
	size_t codesize, framelen, want;
	ssize_t written;
	uint32_t ts = 0, ssrc;
	uint16_t seq = 0;
	int64_t report;
	unsigned int sent = 0, idle = 0, acl_ms, acl_n;
	int acl_min, acl_max;
	int nf, i, e, have_packet;

	ssrc = arc4random();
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
	memset(&q, 0, sizeof(q));
	q.hdl = hdl;
	q.want = want;
	if ((q.data = calloc(STREAM_QUEUE_SLOTS, want)) == NULL)
		err(1, NULL);
	if ((e = pthread_mutex_init(&q.mutex, NULL)) != 0)
		errno = e, err(1, "pthread_mutex_init");
	if ((e = pthread_condattr_init(&attr)) != 0 ||
	    (e = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC)) != 0 ||
	    (e = pthread_cond_init(&q.ready, &attr)) != 0)
		errno = e, err(1, "pthread_cond_init");
	pthread_condattr_destroy(&attr);
	if (pipe(stop_pipe) == -1)
		err(1, "pipe");
	q.stopfd = stop_pipe[0];
	if ((e = pthread_create(&capture, NULL, audio_capture, &q)) != 0)
		errno = e, err(1, "pthread_create audio capture");

	SAY(stderr, "streaming %d Hz, bitpool %d, %d frames per packet, "
	    "%u ms capture buffer, %d queued packets (Ctrl-C to stop)\n",
	    a->sample_rate, a->sbc_bitpool, nf,
	    par.appbufsz * 1000 / par.rate, STREAM_QUEUE_SLOTS);
	out = pkt + MEDIA_HDR_LEN;
	report = now_ms() + STREAM_REPORT_MS;
	for (;;) {
		/* The speaker can close this channel and keep the link up. */
		if (channels[CH_MEDIA].state != CHAN_OPEN) {
			SAY(stderr, "media channel closed by the device\n");
			break;
		}
		pthread_mutex_lock(&q.mutex);
		if (q.count == 0 && !q.done && !quit && connected) {
			/* Bounded wait: HCI events and Ctrl-C need service. */
			clock_gettime(CLOCK_MONOTONIC, &deadline);
			deadline.tv_nsec += 20 * 1000000;
			if (deadline.tv_nsec >= 1000000000) {
				deadline.tv_sec++;
				deadline.tv_nsec -= 1000000000;
			}
			pthread_cond_timedwait(&q.ready, &q.mutex, &deadline);
		}
		have_packet = q.count > 0;
		if (have_packet) {
			memcpy(pcm, q.data + q.head * q.want, q.want);
			q.head = (q.head + 1) % STREAM_QUEUE_SLOTS;
			q.count--;
			pthread_cond_broadcast(&q.ready);
		}
		e = q.failed;
		if (e && !have_packet) {
			pthread_mutex_unlock(&q.mutex);
			errx(1, "sndio read failed");
		}
		if (!have_packet && (q.done || quit || !connected)) {
			pthread_mutex_unlock(&q.mutex);
			break;
		}
		pthread_mutex_unlock(&q.mutex);
		if (verbose && now_ms() >= report) {
			acl_stats(&acl_ms, &acl_n, &acl_min, &acl_max);
			SAY(stderr, "stream: %u packets sent, %u idle waits; "
			    "ACL: waited %u ms (%u), credits min %d of %d\n",
			    sent, idle, acl_ms, acl_n, acl_min, acl_max);
			sent = idle = 0;
			report = now_ms() + STREAM_REPORT_MS;
		}
		if (!have_packet) {
			idle++;
			pump(0);
			continue;
		}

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
		sent++;
		pump(0);
	}

	pthread_mutex_lock(&q.mutex);
	q.stop = 1;
	pthread_cond_broadcast(&q.ready);
	pthread_mutex_unlock(&q.mutex);
	(void)!write(stop_pipe[1], "x", 1);
	pthread_join(capture, NULL);
	close(stop_pipe[0]);
	close(stop_pipe[1]);
	sio_close(hdl);
	pthread_cond_destroy(&q.ready);
	pthread_mutex_destroy(&q.mutex);
	sbc_finish(&sbc);
	explicit_bzero(pkt, sizeof(pkt));
	explicit_bzero(pcm, want);
	explicit_bzero(q.data, STREAM_QUEUE_SLOTS * want);
	free(q.data);
	free(pcm);
}

void
play(const char *addr, const char *dev, int nframes, int bufms,
    int bitpool)
{
	struct a2dp a;
	uint8_t p[1];

	if (bd_aton(addr, remote_bdaddr) == -1)
		errx(1, "%s: not a Bluetooth address", addr);
	link_up();
	set_flush_timeout();

	if (l2cap_connect(CH_SIGNALLING, PSM_AVDTP) == -1)
		errx(1, "could not establish the AVDTP signalling channel");
	a2dp_negotiate(&a, bitpool);
	if (l2cap_connect(CH_MEDIA, PSM_AVDTP) == -1)
		errx(1, "could not establish the AVDTP media channel");
	p[0] = a.remote_seid << AVDTP_SEID_SHIFT;
	if (av_cmd(AVDTP_START, p, 1, NULL) < 0)
		errx(1, "the device would not start the stream");
	stream(&a, dev, nframes, bufms);
	av_cmd(AVDTP_CLOSE, p, 1, NULL);
	acl_drain(TMO_ACL_DRAIN);
}
