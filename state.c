#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>

#include "btspk.h"

volatile sig_atomic_t quit;
int verbose;
int quiet;
int flush_ms = STREAM_FLUSH_MS;
int fd_control = -1;
int fd_event = -1;
int fd_bulk = -1;
int fd_usb_helper = -1;
uint8_t bulk_buf[RXBUF_SIZE];
int bulk_len;
pthread_mutex_t bulk_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_t bulk_thread;
int bulk_thread_started;
atomic_int bulk_failed;		/* set by the reader thread */
int wake_pipe[2] = { -1, -1 };
char key_dir[PATH_MAX];
int connected;
uint8_t remote_bdaddr[BDADDR_LEN];
int waiting_opcode = -1;
int command_status;
uint8_t command_reply[CMD_RET_MAX];
int command_reply_len;
int command_done;
int av_reply_ready;
const uint8_t *patch_want;
int patch_result;		/* 0 waiting, 1 matched, -1 differs */
struct chan channels[CH_COUNT];
uint8_t av_rsp[256];
int av_rsp_len;
int av_waiting;
uint8_t av_wait_label;
uint8_t av_wait_sig;
