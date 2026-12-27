#include <sys/types.h>
#include <sys/stat.h>

#include <err.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "btspk.h"

static void		 intel_read_version(uint8_t *);
static const char	*intel_patch_name(const uint8_t *);
static uint8_t		*firmware_read(const char *, size_t *);
static size_t		 bseq_record(const uint8_t *, size_t, const uint8_t **);
static int		 patch_command(const uint8_t *, const uint8_t *);
static int		 intel_mfg(int, int);
static int		 intel_restart_wait(uint8_t *, int);
static void		 intel_patch(const char *);
static void		 intel_event_mask(void);
static void		 intel_reset(void);
static void		 intel_check_name(const char *, const uint8_t *);

static void
intel_read_version(uint8_t *v)
{
	int st;

	if ((st = hci_cmd_wait(INTEL_CMD_READ_VERSION, NULL, 0)))
		errx(1, "intel read version failed (status 0x%02x)", st);
	if (command_reply_len != INTEL_VER_LEN ||
	    command_reply[INTEL_VER_PLATFORM] != INTEL_PLATFORM)
		errx(1, "unexpected reply to the Intel version request");
	switch (command_reply[INTEL_VER_VARIANT]) {
	case INTEL_VARIANT_WP:		/* legacy ROM: 7260 */
	case INTEL_VARIANT_STP:		/* legacy ROM: 7265 */
		break;
	case 0x0b:			/* 8260 */
	case 0x0c:			/* 8265 */
	case 0x11:			/* 9560 */
	case 0x12:			/* 9260 */
		errx(1, "Intel hardware variant 0x%02x needs the bootloader "
		    "firmware flow, which is not supported yet",
		    command_reply[INTEL_VER_VARIANT]);
	default:
		errx(1, "unsupported Intel hardware variant 0x%02x",
		    command_reply[INTEL_VER_VARIANT]);
	}
	memcpy(v, command_reply, INTEL_VER_LEN);
}

static const char *
intel_patch_name(const uint8_t *v)
{
	static char name[64];

	snprintf(name, sizeof(name),
	    "ibt-hw-%x.%x.%x-fw-%x.%x.%x.%x.%x.bseq",
	    v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
	return name;
}

static uint8_t *
firmware_read(const char *path, size_t *sizep)
{
	struct stat st;
	uint8_t *fw;
	FILE *f;
	int fd;

	if ((fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK)) == -1)
		err(1, "%s", path);
	if (fstat(fd, &st) == -1) {
		close(fd);
		err(1, "%s", path);
	}
	if (!S_ISREG(st.st_mode) || st.st_size < 1 ||
	    st.st_size > INTEL_FW_MAX_SIZE) {
		close(fd);
		errx(1, "%s: not a usable firmware file", path);
	}
	*sizep = st.st_size;
	if ((fw = malloc(*sizep)) == NULL) {
		close(fd);
		err(1, NULL);
	}
	if ((f = fdopen(fd, "r")) == NULL) {
		close(fd);
		free(fw);
		err(1, "%s", path);
	}
	if (fread(fw, 1, *sizep, f) != *sizep) {
		fclose(f);
		explicit_bzero(fw, *sizep);
		free(fw);
		errx(1, "%s: short read", path);
	}
	if (fclose(f) == EOF) {
		explicit_bzero(fw, *sizep);
		free(fw);
		err(1, "%s", path);
	}
	return fw;
}

static size_t
bseq_record(const uint8_t *p, size_t left, const uint8_t **evt)
{
	size_t off;

	*evt = NULL;
	if (left < 1 + HCI_CMD_HDR_LEN || p[0] != BSEQ_COMMAND)
		return 0;
	off = 1 + HCI_CMD_HDR_LEN + p[3];
	while (off < left && p[off] == BSEQ_EVENT) {
		if (left - off < 1 + HCI_EVT_HDR_LEN ||
		    left - off - 1 - HCI_EVT_HDR_LEN < p[off + 2])
			return 0;
		*evt = p + off + 1;
		off += 1 + HCI_EVT_HDR_LEN + p[off + 2];
	}
	return *evt != NULL && off <= left ? off : 0;
}

static int
patch_command(const uint8_t *rec, const uint8_t *evt)
{
	int64_t end;

	patch_want = evt;
	patch_result = 0;
	hci_cmd(get_le16(rec + 1), rec + 1 + HCI_CMD_HDR_LEN, rec[3]);
	end = now_ms() + TMO_PATCH;
	while (patch_result == 0 && !quit && now_ms() < end)
		pump(TMO_POLL);
	patch_want = NULL;
	return patch_result == 1 ? 0 : -1;
}

static int
intel_mfg(int on, int how)
{
	uint8_t p[2];
	int status;

	p[0] = on;
	p[1] = how;
	/* Finish this exchange even after Ctrl-C. */
	status = hci_exchange(INTEL_CMD_MFG_MODE, p, sizeof(p),
	    on == 0 && how != INTEL_MFG_KEEP ? TMO_RESET_REPLY : TMO_PATCH,
	    HCI_X_NOQUIT);
	if (status == -1)
		return -2;	/* no reply */
	return status == HCI_STATUS_OK ? 0 : -1;
}

/*
 * A controller that resets may never answer the command that reset it.
 * Poll until it answers a version request and return that reply in v.
 */
static int
intel_restart_wait(uint8_t *v, int replied)
{
	int i, tries;

	SAY(stderr, "waiting for the controller to restart\n");
	/*
	 * Send nothing while it resets: a control request to a controller
	 * that is about to leave the USB bus can block for good.
	 */
	tries = replied ? INTEL_DETACH_REPLIED : INTEL_DETACH_TRIES;
	for (i = 0; i < tries && usb_alive(); i++) {
		msleep(INTEL_DETACH_MS);
		check_interrupt();
	}
	if (verbose)
		SAY(stderr, i < tries ?
		    "controller left the USB bus\n" :
		    "controller stayed on the USB bus\n");
	for (i = 0; i < INTEL_RESTART_TRIES; i++) {
		msleep(INTEL_RESTART_MS);
		check_interrupt();
		/* It usually leaves the USB bus and comes back. */
		if (!usb_alive()) {
			if (usb_reopen() == -1)
				continue;
			if (verbose)
				SAY(stderr, "controller is back on the bus\n");
		}
		if (hci_exchange(INTEL_CMD_READ_VERSION, NULL, 0, TMO_RESTART,
		    HCI_X_SOFT) == HCI_STATUS_OK &&
		    command_reply_len == INTEL_VER_LEN) {
			memcpy(v, command_reply, INTEL_VER_LEN);
			return 0;
		}
	}
	return -1;
}

static void
intel_patch(const char *path)
{
	const uint8_t *evt;
	uint8_t *fw, v[INTEL_VER_LEN];
	size_t size, off, len;
	int how = INTEL_MFG_KEEP, r;

	/* Check the whole file before touching the controller. */
	fw = firmware_read(path, &size);
	for (off = 0; off < size; off += len) {
		if ((len = bseq_record(fw + off, size - off, &evt)) == 0)
			errx(1, "%s: not a valid .bseq file (offset %zu)",
			    path, off);
		/* This runs as root: a patch may only use vendor commands. */
		if (get_le16(fw + off + 1) >> 10 != HCI_OGF_VENDOR)
			errx(1, "%s: non-vendor command 0x%04x (offset %zu)",
			    path, get_le16(fw + off + 1), off);
		/* A file without patch data needs no activation. */
		if (get_le16(fw + off + 1) == INTEL_CMD_PATCH_DATA)
			how = INTEL_MFG_ACTIVATE;
	}

	SAY(stderr, "loading %s (%zu bytes)\n", path, size);
	if (intel_mfg(INTEL_MFG_ON, 0) != 0) {
		/* "On" may have taken effect without a usable reply. */
		intel_mfg(INTEL_MFG_OFF, INTEL_MFG_KEEP);
		check_interrupt();
		errx(1, "could not enter manufacturer mode");
	}
	for (off = 0; off < size; off += len) {
		len = bseq_record(fw + off, size - off, &evt);
		if (patch_command(fw + off, evt) == -1) {
			intel_mfg(INTEL_MFG_OFF, INTEL_MFG_DEACTIVATE);
			check_interrupt();
			errx(1, "patch failed at offset %zu (%s); patches "
			    "deactivated", off, patch_result ? "unexpected "
			    "reply" : "no reply");
		}
	}
	free(fw);
	r = intel_mfg(INTEL_MFG_OFF, how);
	if (r == -1 || (r == -2 && how == INTEL_MFG_KEEP))
		errx(1, "could not leave manufacturer mode");
	if (how == INTEL_MFG_ACTIVATE) {
		if (intel_restart_wait(v, r == 0) == -1)
			errx(1, "no answer after activation");
		if (v[INTEL_VER_PATCH_NUM] == 0)
			errx(1, "patch activation failed; still unpatched ROM");
		SAY(stderr, "patch 0x%02x activated\n",
		    v[INTEL_VER_PATCH_NUM]);
	} else
		SAY(stderr, "patch file applied\n");
}

static void
intel_event_mask(void)
{
	static const uint8_t mask[8] = INTEL_EVENT_MASK;

	if (intel_mfg(INTEL_MFG_ON, 0) != 0) {
		QWARNX("could not set the Intel event mask");
		intel_mfg(INTEL_MFG_OFF, INTEL_MFG_KEEP);
		return;
	}
	if (hci_cmd_try(INTEL_CMD_SET_EVT_MASK, mask, sizeof(mask),
	    TMO_CMD_SHORT) != HCI_STATUS_OK)
		QWARNX("Intel event-mask command failed");
	if (intel_mfg(INTEL_MFG_OFF, INTEL_MFG_KEEP) != 0)
		errx(1, "could not leave manufacturer mode");
}

static void
intel_reset(void)
{
	uint8_t v[INTEL_VER_LEN];
	int r;

	if (intel_mfg(INTEL_MFG_ON, 0) != 0) {
		intel_mfg(INTEL_MFG_OFF, INTEL_MFG_KEEP);
		errx(1, "reset failed");
	}
	r = intel_mfg(INTEL_MFG_OFF, INTEL_MFG_DEACTIVATE);
	if (r == -1)
		errx(1, "reset failed");
	if (intel_restart_wait(v, r == 0) == -1)
		errx(1, "no answer from the controller after reset");
	if (v[INTEL_VER_PATCH_NUM] != 0)
		errx(1, "reset failed; patch 0x%02x is still active",
		    v[INTEL_VER_PATCH_NUM]);
	SAY(stderr, "controller reset, patches deactivated\n");
}

/* Warn if the file name is not the one this controller asks for. */
static void
intel_check_name(const char *path, const uint8_t *v)
{
	const char *base;
	char generic[32];

	base = (base = strrchr(path, '/')) != NULL ? base + 1 : path;
	snprintf(generic, sizeof(generic), "ibt-hw-%x.%x.bseq", v[1], v[2]);
	if (strcmp(base, intel_patch_name(v)) != 0 &&
	    strcmp(base, generic) != 0)
		QWARNX("warning: %s does not match this controller "
		    "(expected %s)", base, intel_patch_name(v));
}

void
intel_setup(const char *cmd, const char *fw)
{
	uint8_t v[INTEL_VER_LEN];

	/* These ROMs can mishandle the first command unless it is a reset. */
	hci_must(HCI_CMD_RESET, NULL, 0, "controller reset failed");
	intel_read_version(v);
	if (strcmp(cmd, "info") == 0) {
		SAY(stdout, "hw %x.%x.%x, fw %x.%x build %x.%x.%x, patch "
		    "0x%02x\npatch file: %s\n", v[1], v[2], v[3], v[4], v[5],
		    v[6], v[7], v[8], v[INTEL_VER_PATCH_NUM],
		    intel_patch_name(v));
		return;
	}
	if (strcmp(cmd, "reset") == 0) {
		intel_reset();
		return;
	}
	if (strcmp(cmd, "upload") == 0 && fw == NULL)
		errx(1, "upload requires a patch file: -f %s",
		    intel_patch_name(v));
	if (v[INTEL_VER_PATCH_NUM] != 0) {
		if (fw != NULL)
			SAY(stderr, "already patched (0x%02x)\n",
			    v[INTEL_VER_PATCH_NUM]);
	} else if (fw != NULL) {
		intel_check_name(fw, v);
		intel_patch(fw);
	} else
		QWARNX("running unpatched ROM; use -f %s", intel_patch_name(v));
	intel_event_mask();
}
