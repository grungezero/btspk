#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <dev/usb/usb.h>

#include <err.h>
#include <grp.h>
#include <limits.h>
#include <pwd.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "btspk.h"

static void		 unveil_must(const char *, const char *);
static void		 sandbox(const char *);
static void		 pledge_main(int);
static void		 drop_privileges(void);
static void		 onsig(int);
static int		 number(int, const char *, int, int);
static void		 signals_init(void);
static __dead void	 usage(void);
static int		 valid_command(int, char *[]);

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

static int
number(int opt, const char *s, int lo, int hi)
{
	const char *errstr;
	int v;

	v = strtonum(s, lo, hi, &errstr);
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
	sigaction(SIGHUP, &sa, NULL);
	sa.sa_handler = SIG_IGN;
	sigaction(SIGPIPE, &sa, NULL);
}

static __dead void
usage(void)
{
	fprintf(stderr,
	    "usage: %s [-qv] [-f patch.bseq] [-u unit] "
	    "info | reset | scan | upload\n"
	    "       %s [-qv] [-F ms] [-b ms] [-d device] [-f patch.bseq]\n"
	    "           [-n frames] [-p bitpool] [-u unit] play bdaddr\n",
	    getprogname(), getprogname());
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

int
main(int argc, char *argv[])
{
	usb_device_descriptor_t dd;
	const char *dev = "snd/mon", *fwpath = NULL;
	int nframes = STREAM_FRAMES_DEFAULT, bufms = STREAM_BUFFER_MS;
	int bitpool = 0;
	int c, unit = 0, playing, scanning;

	while ((c = getopt(argc, argv, "F:b:d:f:n:p:qu:v")) != -1) {
		switch (c) {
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
		case 'p':
			bitpool = number(c, optarg, A2DP_BITPOOL_MIN,
			    A2DP_BITPOOL_MAX);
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
	if (ioctl(fd_control, USB_GET_DEVICE_DESC, &dd) == -1)
		err(1, "USB_GET_DEVICE_DESC");
	if (UGETW(dd.idVendor) != BT_USB_VENDOR_INTEL)
		errx(1, "not an Intel Bluetooth controller");
	intel_setup(argv[0], fwpath);
	if (!playing && !scanning)
		return 0;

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
		play(argv[1], dev, nframes, bufms, bitpool);
	return 0;
}
