#include <sys/types.h>
#include <sys/stat.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pwd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "btspk.h"

/* Where link keys are kept. */
static char key_file[PATH_MAX];

static int	 hexval(int);
static FILE	*key_fopen(const char *);

void
msleep(int ms)
{
	struct timespec ts;

	ts.tv_sec = ms / 1000;
	ts.tv_nsec = (ms % 1000) * 1000000L;
	nanosleep(&ts, NULL);
}

unsigned int
get_le16(const uint8_t *p)
{
	return p[0] | p[1] << 8;
}

void
put_le16(uint8_t *p, unsigned int v)
{
	p[0] = v;
	p[1] = v >> 8;
}

void
put_be16(uint8_t *p, unsigned int v)
{
	p[0] = v >> 8;
	p[1] = v;
}

void
put_be32(uint8_t *p, uint32_t v)
{
	put_be16(p, v >> 16);
	put_be16(p + 2, v & 0xffff);
}

int64_t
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

int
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

const char *
bd_ntoa(const uint8_t *a)
{
	static char buf[ADDR_STR_LEN];

	snprintf(buf, sizeof(buf), "%02x:%02x:%02x:%02x:%02x:%02x",
	    a[5], a[4], a[3], a[2], a[1], a[0]);
	return buf;
}

void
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

void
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

void
sndio_path(const struct passwd *pw, char *path, size_t size)
{
	if (pw->pw_dir == NULL || snprintf(path, size, "%s/.sndio",
	    pw->pw_dir) >= (int)size)
		errx(1, "sndio path is too long");
}

void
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

int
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

int
key_save(const uint8_t *addr, const uint8_t *key, int type)
{
	char tmp[PATH_MAX + 16], line[KEY_LINE_MAX], a[ADDR_STR_LEN];
	uint8_t t[BDADDR_LEN];
	FILE *in, *out = NULL;
	int fd, dfd, i, ok = 0, partial = 0;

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
		partial = strchr(line, '\n') == NULL;
	}
	if (in != NULL && ferror(in))
		ok = 0;
	if (key != NULL && ok) {
		if (partial)	/* don't append to an unterminated line */
			fputc('\n', out);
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
