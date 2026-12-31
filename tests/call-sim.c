// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * call-sim - runs the service ccci-speech against a simulated sound card and modem, for tests/test-params.py.
 *
 * Contains the whole service (src/ccci-speech.c), with its device accesses replaced: controls of the sound card,
 * hostless PCMs, shared memory areas and the speech channel. Commands on stdin, one per line:
 *   route <device>    controls as the UCM verb sets them: receiver, speaker, speaker-dsp (through the audio DSP),
 *                     headset, headphones, bluetooth, off
 *   fallback <0|1>    1 = the kernel leads the speaker directly although the audio DSP is chosen
 *   again <device>    the route goes off and comes back at once, as when a call follows directly on another
 *   volume <n>        volume control 0..40
 *   mute <0|1>        1 = microphone muted
 *   modem <id> <p16>  mailbox message of the modem
 *   early <id> <p16>  the same, but right before the modem acknowledges the next "speech on"
 *   restart           the modem closes the speech channel
 * On stdout each command and after it what the service sent: "<id> <p16>" for a mailbox message (hex),
 * "<id> <packet> <crc>" for a speech info packet (hex) with the CRC-32 of the parameter block it announces, and
 * "receiver-analog <dB>" when the analog gain of the receiver changed. The journal of the service goes to stderr.
 *
 *   call-sim <parameter file>
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>
#include <sound/asound.h>
#include <sound/tlv.h>

static int sim_open(const char *path, int flags, ...);
static int sim_ioctl(int fd, unsigned long request, ...);
static ssize_t sim_write(int fd, const void *data, size_t n);

#define main service_main
#define open sim_open
#define ioctl sim_ioctl
#define write sim_write
#include "../src/ccci-speech.c"
#undef main
#undef open
#undef ioctl
#undef write

#define SETTLE_MS	350	/* longer than the debounce time of the service */
#define RESTART_MS	1500	/* longer than its retry time */
#define AGAIN_MS	50	/* much shorter than its debounce time */
#define ANALOG_MIN	(-60)	/* dB */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int card_fd = -1, modem_fd = -1;		/* our ends of the control device and of the speech channel */
static volatile uint32_t *sim_usip;
static uint32_t early[4];
static int have_early;

static struct control {
	const char *name;
	const char *items[3];	/* enumerated */
	int missing;		/* not there until the service adds it, or a route needs it */
	long value;
} controls[] = {
	{ .name = WATCH }, { .name = WATCH_MEM }, { .name = CTL_SPEAKER },
	{ .name = CTL_HP_MUX, .items = { "Open", "Audio Playback" } },
	{ .name = CTL_HS_MIC, .items = { "AIN0", "AIN1" } },
	{ .name = CTL_SPEAKER_DSP, .items = { "Off", "Media", "Call" }, .missing = 1 },
	{ .name = CTL_DSP_STATE, .items = { "Unprotected", "Direct" }, .missing = 1 },
	{ .name = CTL_RECEIVER_GAIN, .value = 0 },
	{ .name = VOL_NAME, .missing = 1 }, { .name = MUTE_NAME, .missing = 1 },
};
#define CONTROLS (sizeof(controls) / sizeof(controls[0]))

static struct control *control(const void *name)
{
	unsigned int i;

	for (i = 0; i < CONTROLS; i++)
		if (!strcmp(controls[i].name, name))
			return &controls[i];
	return NULL;
}

static uint32_t crc(volatile uint32_t *d, unsigned int words)
{
	uint32_t c = 0xffffffff;
	unsigned int i, k;

	for (i = 0; i < words; i++)
		for (c ^= d[i], k = 0; k < 32; k++)
			c = c & 1 ? 0xedb88320 ^ (c >> 1) : c >> 1;
	return ~c;
}

static int shared_memory(unsigned int len)
{
	int fd = memfd_create("call-sim", MFD_CLOEXEC);

	if (fd >= 0 && ftruncate(fd, len)) {
		close(fd);
		return -1;
	}
	return fd;
}

static int sim_open(const char *path, int flags, ...)
{
	int s[2], fd;

	if (!strcmp(path, CCCI_DEV) || !strcmp(path, "/dev/snd/controlC0")) {
		if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, s) || fcntl(s[0], F_SETFL, O_NONBLOCK))
			return -1;
		pthread_mutex_lock(&lock);
		if (!strcmp(path, CCCI_DEV)) {
			if (modem_fd >= 0)
				close(modem_fd);
			modem_fd = s[1];
		} else {
			card_fd = s[1];
		}
		pthread_mutex_unlock(&lock);
		return s[0];
	}
	if (!strcmp(path, USIP_DEV)) {
		fd = shared_memory(SP_USIP_SIZE);
		if (sim_usip)
			munmap((void *)sim_usip, SP_USIP_SIZE);
		sim_usip = smem_map(fd, SP_USIP_SIZE, PROT_READ);
		return fd;
	}
	if (!strcmp(path, AUDIO_SMEM_DEV)) {
		uint32_t v = 0x3000;

		fd = shared_memory(AUDIO_SMEM_MIN);
		if (pwrite(fd, &v, sizeof(v), AUDIO_SMEM_VER) != sizeof(v))
			return -1;
		return fd;
	}
	if (!strncmp(path, "/dev/snd/pcm", 12))
		return open("/dev/null", flags);
	if (!strncmp(path, "/dev/", 5)) {
		errno = ENOENT;
		return -1;
	}
	return open(path, flags);
}

static int sim_ioctl(int fd, unsigned long request, ...)
{
	struct snd_ctl_elem_value *v;
	struct snd_ctl_elem_info *info;
	struct snd_ctl_tlv *tlv;
	struct control *c;
	va_list ap;
	void *arg;
	int r = 0;

	(void)fd;
	va_start(ap, request);
	arg = va_arg(ap, void *);
	va_end(ap);
	pthread_mutex_lock(&lock);
	switch (request) {
	case CCCI_IOC_SMEM_LEN:
		*(unsigned int *)arg = SP_USIP_SIZE;
		break;
	case SNDRV_CTL_IOCTL_CARD_INFO:
		strcpy((char *)((struct snd_ctl_card_info *)arg)->driver, CARD_DRIVER);
		break;
	case SNDRV_CTL_IOCTL_PCM_NEXT_DEVICE:
		*(int *)arg = -1;
		break;
	case SNDRV_CTL_IOCTL_ELEM_READ:
	case SNDRV_CTL_IOCTL_ELEM_WRITE:
		v = arg;
		c = control(v->id.name);
		if (!c || c->missing) {
			r = -1;
		} else if (request == SNDRV_CTL_IOCTL_ELEM_WRITE) {
			c->value = v->value.integer.value[0];
			if (!strcmp(c->name, CTL_RECEIVER_GAIN))
				printf("receiver-analog %ld\n", c->value + ANALOG_MIN);
		} else if (c->items[0]) {
			v->value.enumerated.item[0] = c->value;
		} else {
			v->value.integer.value[0] = c->value;
		}
		break;
	case SNDRV_CTL_IOCTL_ELEM_INFO:
		info = arg;
		c = control(info->id.name);
		if (!c || c->missing) {
			r = -1;
		} else if (c->items[0]) {
			info->type = SNDRV_CTL_ELEM_TYPE_ENUMERATED;
			strcpy(info->value.enumerated.name, c->items[info->value.enumerated.item]);
		} else {
			info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
			info->access = SNDRV_CTL_ELEM_ACCESS_TLV_READ;
			info->count = 1;
			info->value.integer.min = 0;
			info->value.integer.max = -2 * ANALOG_MIN;
		}
		break;
	case SNDRV_CTL_IOCTL_ELEM_ADD:
		c = control(((struct snd_ctl_elem_info *)arg)->id.name);
		if (c)
			c->missing = 0;
		else
			r = -1;
		break;
	case SNDRV_CTL_IOCTL_TLV_READ:
		tlv = arg;
		tlv->tlv[0] = SNDRV_CTL_TLVT_DB_SCALE;
		tlv->tlv[1] = 8;
		tlv->tlv[2] = ANALOG_MIN * 100;
		tlv->tlv[3] = 100;
		break;
	}
	pthread_mutex_unlock(&lock);
	if (r)
		errno = ENOENT;
	return r;
}

/* with the lock held */
static void modem_send(uint16_t id, uint16_t p16)
{
	uint32_t h[4] = { MAILBOX_MAGIC, (uint32_t)id << 16 | p16, CCCI_PCM_TX, 0 };

	if (modem_fd < 0 || send(modem_fd, h, sizeof(h), MSG_NOSIGNAL) != sizeof(h))
		fprintf(stderr, "call-sim: speech channel closed, message 0x%04x lost\n", id);
}

/* message of the service: print it, acknowledge it as the modem does */
static ssize_t sim_write(int fd, const void *data, size_t n)
{
	const uint8_t *b = data;
	uint32_t h[4];
	uint16_t id;

	if (fd != ccci)
		return write(fd, data, n);
	memcpy(h, data, sizeof(h));
	pthread_mutex_lock(&lock);
	if (h[0] == MAILBOX_MAGIC) {
		id = h[1] >> 16;
		printf("%04x %04x\n", id, h[1] & 0xffff);
	} else {
		uint32_t index;
		size_t i;

		id = h[3] >> 16;
		printf("%04x ", id);
		for (i = 22; i < n; i++)
			printf("%02x", b[i]);
		memcpy(&index, b + 22 + 0x18, 4);
		printf(" %08x\n", crc(sim_usip + (SP_USIP_RING + index) / 4, SP_BLOCK_SIZE / 4));
	}
	if (id == MSG_SPEECH_ON && have_early) {
		have_early = 0;
		modem_send(early[0], early[1]);
	}
	if (id == MSG_SPEECH_ON || id == MSG_SPEECH_OFF || id == MSG_SPEECH_DEVICE || id == MSG_SPEECH_PARAMS)
		modem_send(MSG_ACK | id, 0);
	pthread_mutex_unlock(&lock);
	return n;
}

static void set_route(const char *device)
{
	int off = !strcmp(device, "off"), bt = !strcmp(device, "bluetooth"), hs = !strcmp(device, "headset");

	control(WATCH)->value = !off && !bt;
	control(WATCH_MEM)->value = bt;
	control(CTL_SPEAKER)->value = !strcmp(device, "speaker");
	/* a kernel without this way has no such control; outside a call the verb "HiFi" sets it to "Media" */
	if (!strcmp(device, "speaker-dsp"))
		control(CTL_SPEAKER_DSP)->missing = control(CTL_DSP_STATE)->missing = 0;
	control(CTL_SPEAKER_DSP)->value = !strcmp(device, "speaker-dsp") ? 2 : off;
	control(CTL_HP_MUX)->value = hs || !strcmp(device, "headphones");
	control(CTL_HS_MIC)->value = hs;
}

static void *service(void *arg)
{
	char *argv[] = { "ccci-speech", "-x", arg, NULL };

	return (void *)(intptr_t)service_main(3, argv);
}

int main(int argc, char **argv)
{
	struct snd_ctl_event event = { 0 };
	char line[128], word[32];
	unsigned int id, p16;
	pthread_t thread;
	sigset_t set;
	void *status;
	long value;

	if (argc != 2)
		return 2;
	setvbuf(stdout, NULL, _IOLBF, 0);
	sigemptyset(&set);
	sigaddset(&set, SIGTERM);
	pthread_sigmask(SIG_BLOCK, &set, NULL);
	if (pthread_create(&thread, NULL, service, argv[1]))
		return 2;
	usleep(SETTLE_MS * 1000);
	while (fgets(line, sizeof(line), stdin)) {
		int ms = SETTLE_MS, changed = 1;

		pthread_mutex_lock(&lock);
		printf("> %s", line);
		if (sscanf(line, "route %31s", word) == 1) {
			set_route(word);
		} else if (sscanf(line, "again %31s", word) == 1) {
			set_route("off");
			if (send(card_fd, &event, sizeof(event), MSG_NOSIGNAL) < 0)
				return 2;
			pthread_mutex_unlock(&lock);
			usleep(AGAIN_MS * 1000);
			pthread_mutex_lock(&lock);
			set_route(word);
		} else if (sscanf(line, "volume %ld", &value) == 1) {
			control(VOL_NAME)->value = value;
		} else if (sscanf(line, "fallback %ld", &value) == 1) {
			control(CTL_DSP_STATE)->value = value;
		} else if (sscanf(line, "mute %ld", &value) == 1) {
			control(MUTE_NAME)->value = !value;
		} else {
			changed = 0;
			if (sscanf(line, "modem %x %x", &id, &p16) == 2) {
				modem_send(id, p16);
			} else if (sscanf(line, "early %x %x", &id, &p16) == 2) {
				early[0] = id;
				early[1] = p16;
				have_early = 1;
			} else if (!strncmp(line, "restart", 7) && modem_fd >= 0) {
				close(modem_fd);
				modem_fd = -1;
				ms = RESTART_MS;
			} else {
				fprintf(stderr, "call-sim: command %s", line);
				return 2;
			}
		}
		pthread_mutex_unlock(&lock);
		if (changed && send(card_fd, &event, sizeof(event), MSG_NOSIGNAL) < 0)
			return 2;
		usleep(ms * 1000);
	}
	kill(getpid(), SIGTERM);
	pthread_join(thread, &status);
	return (int)(intptr_t)status;
}
