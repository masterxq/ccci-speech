// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ccci-speech - speech path of the modem during a call (MediaTek MT6785 with the mt6785_mt6359 sound card,
 * modem messages over the CCCI port /dev/ccci_aud).
 *
 * The service watches the ALSA controls of the card. The UCM verb "Voice Call" (selected by WirePlumber while
 * ModemManager reports a dialing, ringing-out, active or held call) switches on the route WATCH. Then: speech on
 * (MSG_SPEECH_ON, normal call, 48 kHz), open and start the hostless PCM HOSTLESS_NAME in both directions. When the
 * route goes off: close the PCMs, MSG_SPEECH_OFF. Idle: blocks in poll() without timers (control events, or
 * inotify on /dev/snd while there is no card).
 *
 * Calls over IMS (VoLTE) and circuit switched calls are the same here: the modem carries the speech of both on the
 * same path, with the same messages. The start signal is the state of the call in ModemManager, whoever sets up the
 * call. An outgoing call is dialing before the network knows of it, so speech is on before the first tone.
 *
 * Echo cancellation and noise reduction: the modem runs them itself with the speech parameters of the device,
 * which come ready made from the parameter file (PARAMS_FILE or -x, format in speech-params.h). With the file the
 * service writes the parameter block for the output device and the volume step into the shared memory area USIP
 * (/dev/ccci_raw_usip) before speech on, sends the speech info packet of the file, and writes a new block and
 * announces it when the output device changes during the call (MSG_SPEECH_DEVICE) or the volume step changes
 * (MSG_SPEECH_PARAMS). The output device comes from the controls the verb sets (speaker route or speaker
 * through the audio DSP, headphone mux, headset microphone). The service does not start without a valid
 * parameter file: it names the file and the
 * reason in the journal and ends with EXIT_PARAMS (the unit does not restart on it). Without the USIP node, with
 * a modem version that does not fit the file or when the modem does not acknowledge a parameter message, the
 * call runs with the defaults of the modem: the packet carries only application and rate, no further parameter
 * messages; the gains still come from the file.
 *
 * Bluetooth headset or hands-free set: the verb "Voice Call Bluetooth" connects PCM 2 with two memory interfaces
 * instead of the codec, PipeWire carries the speech between them and the Bluetooth device. The service
 * recognises it at the control WATCH_MEM, opens no hostless PCM there (the PipeWire streams run PCM 2), and gives
 * the modem the parameters of the headset at the loudest step with unity uplink gain; the volume is set on the
 * Bluetooth device.
 *
 * Volume and mute of the call: the speech data never passes PipeWire, so its software volume and mute have no
 * effect on it. The service adds two user controls to the card, VOL_NAME (0..40, shown as -40..0 dB) and
 * MUTE_NAME (off = microphone muted). The UCM verb "Voice Call" names them as hardware volume and mute of its
 * devices, so the volume and mute of PipeWire (and every phone application on top of it) end up here, and the
 * service passes them to the modem during a call. The volume selects the volume step (0..40 spread over the steps
 * of the file); the service sends the modem the digital downlink and uplink gain of device, step and speech band
 * from the gain tables of the file, again whenever one of them changes; the band comes from the network message
 * of the modem. On the receiver the service also sets its analog gain (CTL_RECEIVER_GAIN) from the same tables;
 * the other devices keep the analog gains of the UCM verb.
 *
 * Overrides of the speech info packet: the file OVERRIDE_FILE, read at the start of every call, with lines
 * "ext=<n>" and "mic=<ms>" (external device and reference delay in the packet, for every device) and "param=0"
 * (packet without parameter block, the modem uses its defaults; the gains still come from the file, so the file
 * is needed for this too). Each line is optional; the journal shows the values in use.
 *
 * Usage: ccci-speech [-v] [-x <file>]          service (-x: parameter file other than PARAMS_FILE)
 *        ccci-speech [-x <file>] test <s>      speech and hostless PCM on for s seconds (without the verb)
 *        ccci-speech [-x <file>] check         load and check the parameter file (exit 1 if missing or broken)
 *        ccci-speech [-x <file>] [-z <n>] block <device> <step> <out>
 *        ccci-speech [-x <file>] [-i <index>] [-e] packet <device> <out>
 *        ccci-speech [-x <file>] [-i <index>] [-z <n>] usip <device> <step> <out>
 *            parameter block, speech info packet, or an image of the USIP area as the service writes it, into a
 *            file (no modem needed); device: receiver, speaker, headset, headphones; -e: packet with the
 *            amplifier as external echo reference (ext 3); -i: position in the parameter ring; -z: build count
 *            in the block
 *        ccci-speech [-x <file>] gains <device> <step> <band>
 *            downlink and uplink gain the modem gets (1/4 dB, decimal), band 0.. or NB/WB/SWB/FB; for the
 *            receiver also its analog gain (dB)
 *        ccci-speech dump <out>                copy the USIP area (0x30000 bytes) into a file, outside a call
 */
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/signalfd.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <sound/asound.h>
#include <sound/tlv.h>

#include "speech-params.h"

/*
 * Speech messages on /dev/ccci_aud. A mailbox message is four u32: MAILBOX_MAGIC, id << 16 | p16, channel, p32.
 * A payload message is four u32 (0, total length, channel, id << 16 | payload length) followed by the payload:
 * u16 PAYLOAD_SYNC, u16 type, u16 data length, data.
 */
#define CCCI_DEV		"/dev/ccci_aud"
#define MAILBOX_MAGIC		0xffffffffu
#define CCCI_PCM_TX		5	/* CCCI channel of the speech messages to the modem */
#define PAYLOAD_SYNC		0xa2a2
#define PAYLOAD_SPEECH_INFO	25	/* payload type: speech info packet (SP_PACKET_SIZE bytes) */
/* messages to the modem */
#define MSG_DL_GAIN		0x2f00	/* mailbox, p16: downlink digital gain (signed, 1/4 dB) */
#define MSG_UL_GAIN		0x2f01	/* mailbox, p16: uplink digital gain (signed, 1/4 dB) */
#define MSG_UL_MUTE		0x2f02	/* mailbox, p16: 1 = uplink muted */
#define MSG_SPEECH_ON		0x2f20	/* payload speech info: speech path on; acknowledged */
#define MSG_SPEECH_OFF		0x2f21	/* mailbox: speech path off; acknowledged */
#define MSG_SPEECH_DEVICE	0x2f2b	/* payload speech info: output device changed during the call, new block */
#define MSG_SPEECH_PARAMS	0x2f7b	/* payload speech info: new block for the same device (volume step) */
/* messages from the modem */
#define MSG_ACK			0x8000	/* MSG_ACK | id acknowledges message id */
#define MSG_MD_DATA_REQUEST	0xaf70	/* not answered: an answer makes the modem send it again */
#define MSG_MD_NETWORK		0xaf75	/* mailbox, p16: network and speech band of the call; not answered */
#define MSG_MD_POWER_OFF	0xaf78	/* answered */
#define MSG_MD_NETWORK_CODEC	0xaf90	/* answered */
#define MSG_MD_READY		0xafa0	/* answered */
#define MSG_ANSWER_MASK		0x7fff	/* answer to a modem message: id & MSG_ANSWER_MASK, as mailbox */
#define NET_BAND_FORMAT		0x8000	/* network message p16: set = band in bits 4..5, else in bits 3..5 */
#define NET_INDEX_MASK		0xf	/* with NET_BAND_FORMAT: network, 0 = circuit switched, 3 = VoLTE */
#define APP_NORMAL		0	/* speech info byte 0: normal call */
#define RATE			48000
#define RATE_ENUM		3	/* speech info byte 2: 0 = 8k, 1 = 16k, 2 = 32k, 3 = 48k */
#define ACK_SPEECH_ON_MS	3000
#define ACK_MS			1500

/* sound card */
#define CARD_DRIVER		"mt6785"
#define WATCH			"PCM_2_PB_CH1 ADDA_UL_CH1"
/* call through the memory interfaces (Bluetooth): PipeWire feeds DL2 to the modem and reads PCM 2 from UL2 */
#define WATCH_MEM		"PCM_2_PB_CH1 DL2_CH1"
#define HOSTLESS_NAME		"Hostless_Speech"
#define HOSTLESS_DEV		8	/* when the card does not name its PCMs */
#define HOSTLESS_PERIOD		960	/* frames */
#define HOSTLESS_PERIODS	4
#define DEBOUNCE_MS		200
#define RETRY_MS		1000
#define RETRIES			5
/* controls of the verb "Voice Call" that show the output device */
#define CTL_SPEAKER		"I2S3_CH1 PCM_2_CAP_CH1"	/* on: speaker, directly */
#define CTL_SPEAKER_DSP		"Speaker DSP Mode"		/* "Call": speaker through the audio DSP */
#define CTL_DSP_STATE		"Speaker DSP State"		/* "Direct": the kernel fell back to the direct way */
#define CTL_HP_MUX		"HP Mux"			/* not "Open": headphones */
#define CTL_HS_MIC		"PGA_L_Mux"			/* "AIN1": headset microphone */
/* analog gain of the receiver in a call (codec, dB scale), set together with the modem gains */
#define CTL_RECEIVER_GAIN	"Handset Volume"

/* speech parameters */
#ifndef PARAMS_FILE
#define PARAMS_FILE		"/etc/ccci-speech/parameters.bin"
#endif
#ifndef EXAMPLE_FILE
#define EXAMPLE_FILE		"/usr/share/ccci-speech/parameters-example.bin"
#endif
#ifndef OVERRIDE_FILE
#define OVERRIDE_FILE		"/run/ccci-speech.override"
#endif
#define USIP_DEV		"/dev/ccci_raw_usip"
#define AUDIO_SMEM_DEV		"/dev/ccci_raw_audio"
#define AUDIO_SMEM_VER		0x78	/* u16: speech version the modem reports */
#define AUDIO_SMEM_MIN		4096
#define CCCI_IOC_SMEM_LEN	_IOR('C', 49, unsigned int)
/* USIP layout: guard patterns of 32 bytes 0x0a; after the first one the offsets of the modem part and the ring */
#define USIP_GUARD		0xc00
#define USIP_GUARD_END		0x2ffe0
#define USIP_GUARD_LEN		32
#define USIP_GUARD_BYTE		0x0a
#define USIP_MODEM		0xc28

/* user controls for the call (element "Modem Voice") */
#define VOL_NAME		"Modem Voice Playback Volume"
#define MUTE_NAME		"Modem Voice Capture Switch"
#define VOL_MIN_DB		(-40)
#define VOL_STEPS		40	/* 0..40 = -40..0 dB */
/* gains of the modem: 1/4 dB steps */
#define GAIN_STEPS_PER_DB	4
#define GAIN_UNKNOWN		0x10000	/* not sent yet */
/* exit status without a valid parameter file (EX_CONFIG; the unit does not restart on it) */
#define EXIT_PARAMS		78

static int verbose;
static int ccci = -1, pcm_p = -1, pcm_c = -1, ctl = -1, card = -1;
static int hostless_dev = HOSTLESS_DEV;
static int active;		/* verb on and speech path set up */
static int retries;
static int have_user_ctls;	/* user controls on the card */
static int sent_mute = -1;	/* last value the modem got in this call */
static int sent_dl = GAIN_UNKNOWN, sent_ul = GAIN_UNKNOWN;
static int sent_analog = GAIN_UNKNOWN;	/* analog receiver gain of the call (dB), for the journal */
/* speech parameters */
static const char *params_path = PARAMS_FILE;
static struct sp_file *params;	/* loaded parameter file (the service does not run without it) */
static int use_params;		/* this call runs with the parameter blocks */
static int blocked;		/* parameters failed in this call: modem defaults until it ends */
static int cur_device, cur_step;	/* device and volume step of the call */
static int cur_ext = -1;	/* external device for the packet, -1 = as in the file */
static int cur_mem;		/* speech through the memory interfaces (no hostless PCM) */
/*
 * Speech band of the network (index of the tables). The modem reports it when it has both speech on and a speech
 * channel of the network: some 40 ms after speech on in a call that was answered here, seconds later in one that is
 * being dialled, in some calls never, and again when the network or the codec changes during the call. Until then
 * the last one stays in use, also from an earlier call.
 */
static int band;
static int reported = -1;	/* last network message of this call (p16), -1 = none yet */
static long long speech_since = -1;	/* when speech on was sent, -1 = not in this call */
static int ovr_ext = -1, ovr_mic = -1, ovr_no_block;	/* overrides of this call */
static volatile uint32_t *usip;	/* mapping of the USIP area during a call */
static int usip_fd = -1;
static unsigned int ring;	/* write index in the parameter ring */
static unsigned int build_count;	/* blocks built, written into the block */

static void logm(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
}

static long long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

/* ---- speech channel of the modem ---- */
static int mailbox_param(uint16_t id, uint16_t p16, uint32_t p32)
{
	uint32_t h[4] = { MAILBOX_MAGIC, (uint32_t)id << 16 | p16, CCCI_PCM_TX, p32 };

	if (write(ccci, h, sizeof(h)) != sizeof(h)) {
		logm("ccci: message 0x%04x: %s", id, strerror(errno));
		return -1;
	}
	if (verbose)
		logm("ccci: tx 0x%04x p16 0x%04x p32 0x%x", id, p16, p32);
	return 0;
}

static int mailbox(uint16_t id)
{
	return mailbox_param(id, 0, 0);
}

static int payload(uint16_t id, uint16_t type, const uint8_t *d, uint16_t n)
{
	uint8_t b[16 + 6 + 256];
	uint32_t h[4];
	uint16_t len = n + 6;

	if (n > 256)
		return -1;
	h[0] = 0;
	h[1] = 16 + len;
	h[2] = CCCI_PCM_TX;
	h[3] = ((uint32_t)id << 16) | len;
	memcpy(b, h, 16);
	b[16] = PAYLOAD_SYNC & 0xff; b[17] = PAYLOAD_SYNC >> 8;
	b[18] = type & 0xff; b[19] = type >> 8;
	b[20] = n & 0xff; b[21] = n >> 8;
	memcpy(b + 22, d, n);
	if (write(ccci, b, 22 + n) != 22 + n) {
		logm("ccci: message 0x%04x: %s", id, strerror(errno));
		return -1;
	}
	if (verbose)
		logm("ccci: tx 0x%04x (%u bytes of data)", id, n);
	return 0;
}

/*
 * Network message of the modem: speech band (index of the gain tables NB, WB, SWB); the gains follow in the call.
 * A band above those of the tables gets the gains of their highest one. The network does not select anything: the
 * parameter block holds the parameters of all networks and bands, the modem takes the ones it needs.
 */
static void network_band(unsigned int p16)
{
	int b = p16 & NET_BAND_FORMAT ? (p16 >> 4) & 3 : (p16 >> 3) & 7;
	char net[24] = "", since[40] = "";

	if ((int)p16 == reported)
		return;
	reported = p16;
	if (b >= SP_BANDS) {
		logm("network: unknown speech band %d (0x%04x), band %s stays", b, p16, sp_band_name(band));
		return;
	}
	band = b < sp_bands(params) ? b : sp_bands(params) - 1;
	if (p16 & NET_BAND_FORMAT)
		snprintf(net, sizeof(net), "network %u, ", p16 & NET_INDEX_MASK);
	if (speech_since >= 0)
		snprintf(since, sizeof(since), ", %lld ms after speech on", now_ms() - speech_since);
	logm("network: %sspeech band %s (0x%04x), gains of %s%s", net, sp_band_name(b), p16, sp_band_name(band), since);
}

/* read one message and answer modem messages: id, 0 = nothing there, -1 = error (modem gone) */
static int ccci_read(void)
{
	uint8_t b[4096];
	uint32_t h[4];
	ssize_t r = read(ccci, b, sizeof(b));
	uint16_t id;

	if (r < 0 && errno == EAGAIN)
		return 0;
	if (r < 16)
		return -1;
	memcpy(h, b, 16);
	id = h[0] == MAILBOX_MAGIC ? h[1] >> 16 : h[3] >> 16;
	if (verbose)
		logm("ccci: rx 0x%04x (%zd bytes)", id, r);
	switch (id) {
	case MSG_MD_READY:
	case MSG_MD_POWER_OFF:
	case MSG_MD_NETWORK_CODEC:
		mailbox(id & MSG_ANSWER_MASK);
		break;
	case MSG_MD_NETWORK:
		if (h[0] == MAILBOX_MAGIC)
			network_band(h[1] & 0xffff);
		break;
	}
	return id;
}

static int ccci_wait(uint16_t want, int ms)
{
	long long end = now_ms() + ms;
	int r;

	while (now_ms() < end) {
		struct pollfd p = { ccci, POLLIN, 0 };
		long long left = end - now_ms();

		if (poll(&p, 1, left > 0 ? (int)left : 0) <= 0)
			continue;
		r = ccci_read();
		if (r < 0)
			return -1;
		if (r == want)
			return 0;
	}
	return -1;
}

static void ccci_close(void)
{
	if (ccci >= 0)
		close(ccci);
	ccci = -1;
}

/* ---- shared memory of the modem: mapped uncached, so only aligned 32 bit accesses ---- */
static void smem_put(volatile uint32_t *m, unsigned int off, const uint8_t *src, unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4) {
		uint32_t v;

		memcpy(&v, src + i, 4);
		m[(off + i) / 4] = v;
	}
}

static int smem_equal(volatile uint32_t *m, unsigned int off, const uint8_t *src, unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4) {
		uint32_t v;

		memcpy(&v, src + i, 4);
		if (m[(off + i) / 4] != v)
			return 0;
	}
	return 1;
}

/* prepare the USIP area: guard patterns and offsets of modem part and ring (kept until the modem restarts) */
static void usip_format(volatile uint32_t *m)
{
	uint8_t guard[USIP_GUARD_LEN], offs[8];

	memset(guard, USIP_GUARD_BYTE, sizeof(guard));
	offs[0] = USIP_MODEM & 0xff; offs[1] = USIP_MODEM >> 8; offs[2] = 0; offs[3] = 0;
	offs[4] = SP_USIP_RING & 0xff; offs[5] = SP_USIP_RING >> 8; offs[6] = 0; offs[7] = 0;
	if (smem_equal(m, USIP_GUARD, guard, USIP_GUARD_LEN) &&
	    smem_equal(m, USIP_GUARD + USIP_GUARD_LEN, offs, 8) &&
	    smem_equal(m, USIP_GUARD_END, guard, USIP_GUARD_LEN))
		return;
	smem_put(m, USIP_GUARD, guard, USIP_GUARD_LEN);
	smem_put(m, USIP_GUARD + USIP_GUARD_LEN, offs, 8);
	smem_put(m, USIP_GUARD_END, guard, USIP_GUARD_LEN);
	if (verbose)
		logm("USIP formatted");
}

static volatile uint32_t *smem_map(int fd, unsigned int len, int prot)
{
	void *p = mmap(NULL, len, prot, MAP_SHARED, fd, 0);

	return p == MAP_FAILED ? NULL : p;
}

static void usip_close(void)
{
	if (usip)
		munmap((void *)usip, SP_USIP_SIZE);
	usip = NULL;
	if (usip_fd >= 0)
		close(usip_fd);
	usip_fd = -1;
}

static int usip_open(void)
{
	unsigned int len = 0;

	usip_fd = open(USIP_DEV, O_RDWR | O_CLOEXEC);
	if (usip_fd < 0) {
		logm("%s: %s: modem defaults", USIP_DEV, strerror(errno));
		return -1;
	}
	if (ioctl(usip_fd, CCCI_IOC_SMEM_LEN, &len) || len < SP_USIP_SIZE ||
	    !(usip = smem_map(usip_fd, SP_USIP_SIZE, PROT_READ | PROT_WRITE))) {
		logm("%s: length 0x%x / mapping: %s: modem defaults", USIP_DEV, len, strerror(errno));
		usip_close();
		return -1;
	}
	usip_format(usip);
	return 0;
}

/* speech version the modem reports; -1 = unknown */
static int modem_version(void)
{
	unsigned int len = 0;
	volatile uint32_t *m;
	int fd, v = -1;

	fd = open(AUDIO_SMEM_DEV, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -1;
	if (!ioctl(fd, CCCI_IOC_SMEM_LEN, &len) && len >= AUDIO_SMEM_MIN &&
	    (m = smem_map(fd, AUDIO_SMEM_MIN, PROT_READ))) {
		v = m[AUDIO_SMEM_VER / 4] & 0xffff;
		munmap((void *)m, AUDIO_SMEM_MIN);
	}
	close(fd);
	return v;
}

/* load the parameter file: 1 = valid; else an error message (the service does not run without it) */
static int params_load(void)
{
	char err[256], info[384];

	params = sp_load(params_path, err, sizeof(err));
	if (!params) {
		logm("ERROR speech parameters: %s", err);
		logm("The service needs a valid parameter file %s (format: speech-params.h; example without "
		     "parameter blocks: %s, option -x). The service does not start without it.",
		     params_path, EXAMPLE_FILE);
		return 0;
	}
	sp_info(params, info, sizeof(info));
	logm("speech parameters from %s (%s)", params_path, info);
	return 1;
}

/* ---- controls ---- */
static void elem_id(struct snd_ctl_elem_id *id, const char *name)
{
	memset(id, 0, sizeof(*id));
	id->iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	snprintf((char *)id->name, sizeof(id->name), "%s", name);
}

/* value of a control, -1 = missing */
static long elem_get(const char *name)
{
	struct snd_ctl_elem_value v;

	memset(&v, 0, sizeof(v));
	elem_id(&v.id, name);
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_READ, &v) < 0)
		return -1;
	return v.value.integer.value[0];
}

/* 1 = enumerated control is set to text, 0 = other, -1 = missing */
static int elem_enum_is(const char *name, const char *text)
{
	struct snd_ctl_elem_value v;
	struct snd_ctl_elem_info info;

	memset(&v, 0, sizeof(v));
	elem_id(&v.id, name);
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_READ, &v) < 0)
		return -1;
	memset(&info, 0, sizeof(info));
	elem_id(&info.id, name);
	info.value.enumerated.item = v.value.enumerated.item[0];
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0 || info.type != SNDRV_CTL_ELEM_TYPE_ENUMERATED)
		return -1;
	return !strcmp(info.value.enumerated.name, text);
}

/*
 * Set a control with a dB scale (TLV DB_SCALE) to the value for db, limited to its range; written only if it
 * differs. Returns the dB value set, GAIN_UNKNOWN = control missing or without dB scale.
 */
static int elem_set_db(const char *name, int db)
{
	struct snd_ctl_elem_info info;
	struct snd_ctl_elem_value v;
	struct {
		struct snd_ctl_tlv hdr;
		unsigned int data[4];
	} tlv;
	long min, step, w;

	memset(&info, 0, sizeof(info));
	elem_id(&info.id, name);
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0 || info.type != SNDRV_CTL_ELEM_TYPE_INTEGER ||
	    !(info.access & SNDRV_CTL_ELEM_ACCESS_TLV_READ))
		return GAIN_UNKNOWN;
	memset(&tlv, 0, sizeof(tlv));
	tlv.hdr.numid = info.id.numid;
	tlv.hdr.length = sizeof(tlv.data);
	if (ioctl(ctl, SNDRV_CTL_IOCTL_TLV_READ, &tlv) < 0 || tlv.data[0] != SNDRV_CTL_TLVT_DB_SCALE)
		return GAIN_UNKNOWN;
	min = (int)tlv.data[2];				/* 1/100 dB */
	step = tlv.data[3] & SNDRV_CTL_TLVD_DB_SCALE_MASK;
	if (!step)
		return GAIN_UNKNOWN;
	w = info.value.integer.min + (db * 100L - min) / step;
	if (w < info.value.integer.min)
		w = info.value.integer.min;
	if (w > info.value.integer.max)
		w = info.value.integer.max;
	memset(&v, 0, sizeof(v));
	v.id = info.id;
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_READ, &v) < 0)
		return GAIN_UNKNOWN;
	if (v.value.integer.value[0] != w) {
		unsigned int i;

		for (i = 0; i < info.count && i < 128; i++)
			v.value.integer.value[i] = w;
		if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_WRITE, &v) < 0) {
			logm("control '%s': %s", name, strerror(errno));
			return GAIN_UNKNOWN;
		}
	}
	return (int)((min + (w - info.value.integer.min) * step) / 100);
}

/* output device from the controls of the verb */
static int mem_route(void)
{
	return elem_get(WATCH_MEM) > 0;
}

static int read_device(void)
{
	/*
	 * Speech through the memory interfaces goes to a Bluetooth headset or hands-free set: like a wired
	 * headset it brings its own microphone and receiver, the modem gets the parameters of the headset.
	 */
	if (mem_route())
		return SP_HEADSET;
	if (elem_get(CTL_SPEAKER) > 0 || elem_enum_is(CTL_SPEAKER_DSP, "Call") == 1)
		return SP_SPEAKER;
	if (elem_enum_is(CTL_HP_MUX, "Open") == 0)
		return elem_enum_is(CTL_HS_MIC, "AIN1") == 1 ? SP_HEADSET : SP_HEADPHONES;
	return SP_RECEIVER;
}

/*
 * Behind the audio DSP the speech comes later and changed, so the kernel gives the modem the output of the DSP as
 * echo reference and the packet has to announce it, with the reference delay of the file. Not on the direct way:
 * there the modem uses its own reference.
 */
static int read_ext(void)
{
	if (mem_route() || elem_enum_is(CTL_SPEAKER_DSP, "Call") != 1 || elem_enum_is(CTL_DSP_STATE, "Direct") == 1)
		return -1;
	return SP_EXT_REFERENCE;
}

/* volume step of the parameters from the volume control (0..40 spread over the steps) */
static int read_step(void)
{
	int n = sp_steps(params);
	long vol = have_user_ctls ? elem_get(VOL_NAME) : -1;

	/* Bluetooth: the volume is set on the headset (HFP), the modem stays at its loudest step */
	if (mem_route())
		return n - 1;

	if (vol < 0)
		return (n - 1) / 2;
	if (vol > VOL_STEPS)
		vol = VOL_STEPS;
	return (int)((vol * (n - 1) + VOL_STEPS / 2) / VOL_STEPS);
}

/* read the overrides (head of this file); without the file all off */
static void read_overrides(void)
{
	char z[64];
	FILE *f = fopen(OVERRIDE_FILE, "re");

	ovr_ext = ovr_mic = -1;
	ovr_no_block = 0;
	if (!f)
		return;
	while (fgets(z, sizeof(z), f)) {
		int v;

		if (sscanf(z, "ext=%d", &v) == 1 && v >= 0 && v <= 0xffff)
			ovr_ext = v;
		else if (sscanf(z, "mic=%d", &v) == 1 && v >= 0 && v <= 64)
			ovr_mic = v;
		else if (sscanf(z, "param=%d", &v) == 1)
			ovr_no_block = !v;
	}
	fclose(f);
	logm("overrides %s: ext %d, mic %d%s", OVERRIDE_FILE, ovr_ext, ovr_mic,
	     ovr_no_block ? ", no parameter block" : "");
}

/* ---- parameter block and speech info ---- */
static void fill_info(uint8_t *info, unsigned int index)
{
	struct sp_packet_args a = { cur_device, ovr_ext >= 0 ? ovr_ext : cur_ext, ovr_mic, RATE_ENUM, index };

	sp_packet(params, &a, info);
}

/* echo reference fields of the packet, for the journal */
static const char *info_text(const uint8_t *info)
{
	static char t[48];

	snprintf(t, sizeof(t), "ext %u, mic %u ms", info[0x0a] | info[0x0b] << 8, info[0x10]);
	return t;
}

/* write a new block for cur_device/cur_step into the ring, speech info for it; 0 = ok */
static int write_block(uint8_t *info)
{
	static uint8_t b[SP_BLOCK_SIZE];
	char err[256];
	unsigned int idx;

	if (sp_block(params, cur_device, cur_step, build_count++ & 0xff, b, err, sizeof(err))) {
		logm("speech parameters: %s", err);
		return -1;
	}
	idx = sp_ring(&ring);
	smem_put(usip, SP_USIP_RING + idx, b, SP_BLOCK_SIZE);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	fill_info(info, idx);
	return 0;
}

/* announce a new block and speech info during the call; 0 = acknowledged */
static int announce_block(uint16_t id)
{
	uint8_t info[SP_PACKET_SIZE];

	if (write_block(info) || payload(id, PAYLOAD_SPEECH_INFO, info, sizeof(info)) ||
	    ccci_wait(MSG_ACK | id, ACK_MS)) {
		logm("speech parameters 0x%04x: no acknowledgement", id);
		return -1;
	}
	logm("speech parameters: %s, step %d (%s)", sp_device_name(cur_device), cur_step, info_text(info));
	return 0;
}

static int speech_on(void)
{
	uint8_t info[SP_PACKET_SIZE] = { 0 };

	ccci = open(CCCI_DEV, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (ccci < 0) {
		logm("%s: %s", CCCI_DEV, strerror(errno));
		return -1;
	}
	/* what the modem sent since the last call; a band among it counts, but is not reported for this call */
	speech_since = -1;
	while (ccci_read() > 0)
		;
	if (use_params) {
		ring = 0;	/* every call starts at the front of the ring */
		if (write_block(info))
			goto fail;
	} else {
		info[0] = APP_NORMAL;
		info[2] = RATE_ENUM;
	}
	reported = -1;
	speech_since = now_ms();
	if (payload(MSG_SPEECH_ON, PAYLOAD_SPEECH_INFO, info, sizeof(info)) ||
	    ccci_wait(MSG_ACK | MSG_SPEECH_ON, ACK_SPEECH_ON_MS)) {
		logm("speech on: no acknowledgement");
		goto fail;
	}
	if (use_params)
		logm("speech on (%d Hz, speech parameters %s, step %d, %s)", RATE, sp_device_name(cur_device),
		     cur_step, info_text(info));
	else
		logm("speech on (%d Hz, modem defaults)", RATE);
	return 0;
fail:
	ccci_close();
	if (use_params)
		blocked = 1;	/* next attempt without parameter blocks */
	return -1;
}

static void speech_off(void)
{
	if (ccci < 0)
		return;
	if (!mailbox(MSG_SPEECH_OFF) && !ccci_wait(MSG_ACK | MSG_SPEECH_OFF, ACK_MS))
		logm("speech off");
	else
		logm("speech off: no acknowledgement");
	ccci_close();
}

/* ---- hostless PCM (carries no data, only keeps the DPCM paths running) ---- */
static void hw_any(struct snd_pcm_hw_params *p)
{
	int i;

	memset(p, 0, sizeof(*p));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++)
		memset(&p->masks[i], 0xff, sizeof(p->masks[i]));
	for (i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++) {
		p->intervals[i].min = 0;
		p->intervals[i].max = ~0u;
	}
	p->rmask = ~0u;
	p->info = ~0u;
}

static void hw_mask(struct snd_pcm_hw_params *p, int par, unsigned int val)
{
	struct snd_mask *m = &p->masks[par - SNDRV_PCM_HW_PARAM_FIRST_MASK];

	memset(m, 0, sizeof(*m));
	m->bits[val >> 5] |= 1u << (val & 31);
}

static void hw_int(struct snd_pcm_hw_params *p, int par, unsigned int val)
{
	struct snd_interval *i = &p->intervals[par - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];

	i->min = i->max = val;
	i->integer = 1;
}

static int pcm_open(int dev, int capture)
{
	char path[64];
	struct snd_pcm_hw_params hw;
	struct snd_pcm_sw_params sw;
	int fd;

	snprintf(path, sizeof(path), "/dev/snd/pcmC%dD%d%c", card, dev, capture ? 'c' : 'p');
	fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (fd < 0) {
		logm("%s: %s", path, strerror(errno));
		return -1;
	}
	hw_any(&hw);
	hw_mask(&hw, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	hw_mask(&hw, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
	hw_mask(&hw, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
	hw_int(&hw, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	hw_int(&hw, SNDRV_PCM_HW_PARAM_RATE, RATE);
	hw_int(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, HOSTLESS_PERIOD);
	hw_int(&hw, SNDRV_PCM_HW_PARAM_PERIODS, HOSTLESS_PERIODS);
	if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hw) < 0) {
		logm("%s: hw_params: %s", path, strerror(errno));
		goto err;
	}
	memset(&sw, 0, sizeof(sw));
	sw.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
	sw.period_step = 1;
	sw.avail_min = 1;
	sw.start_threshold = 1;
	sw.boundary = HOSTLESS_PERIOD * HOSTLESS_PERIODS;
	while (sw.boundary * 2 <= 0x7fffffffUL - HOSTLESS_PERIOD * HOSTLESS_PERIODS)
		sw.boundary *= 2;
	sw.stop_threshold = ~0UL;	/* never stop: no data flows through a hostless PCM */
	if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sw) < 0) {
		logm("%s: sw_params: %s", path, strerror(errno));
		goto err;
	}
	if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0 || ioctl(fd, SNDRV_PCM_IOCTL_START) < 0) {
		logm("%s: prepare/start: %s", path, strerror(errno));
		goto err;
	}
	return fd;
err:
	close(fd);
	return -1;
}

static void pcm_close(int *fd)
{
	if (*fd < 0)
		return;
	ioctl(*fd, SNDRV_PCM_IOCTL_DROP);
	close(*fd);
	*fd = -1;
}

/* PCM device of the card with this name (stream name of the link), -1 = none */
static int pcm_find(const char *name)
{
	size_t l = strlen(name);
	int dev = -1;

	for (;;) {
		struct snd_pcm_info pi;
		const char *n[2];
		int i;

		if (ioctl(ctl, SNDRV_CTL_IOCTL_PCM_NEXT_DEVICE, &dev) < 0 || dev < 0)
			return -1;
		memset(&pi, 0, sizeof(pi));
		pi.device = dev;
		pi.stream = SNDRV_PCM_STREAM_PLAYBACK;
		if (ioctl(ctl, SNDRV_CTL_IOCTL_PCM_INFO, &pi) < 0)
			continue;
		n[0] = (const char *)pi.id;
		n[1] = (const char *)pi.name;
		for (i = 0; i < 2; i++)
			if (!strncmp(n[i], name, l) && (n[i][l] == 0 || n[i][l] == ' '))
				return dev;
	}
}

static int ctl_open(void)
{
	char path[32];
	int c;

	for (c = 0; c < 32; c++) {
		struct snd_ctl_card_info ci;
		int fd, on = 1;

		snprintf(path, sizeof(path), "/dev/snd/controlC%d", c);
		fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
		if (fd < 0)
			continue;
		if (!ioctl(fd, SNDRV_CTL_IOCTL_CARD_INFO, &ci) && strstr((char *)ci.driver, CARD_DRIVER) &&
		    !ioctl(fd, SNDRV_CTL_IOCTL_SUBSCRIBE_EVENTS, &on)) {
			card = c;
			return fd;
		}
		close(fd);
	}
	return -1;
}

/* PCM number of the hostless front end by name (else HOSTLESS_DEV) */
static void find_pcms(void)
{
	int d = pcm_find(HOSTLESS_NAME);

	hostless_dev = d >= 0 ? d : HOSTLESS_DEV;
}

/* 1 = verb active, 0 = off, -1 = control missing (other card, or a kernel without speech routes) */
static int route_on(void)
{
	long v = elem_get(WATCH);

	return v < 0 ? -1 : v || mem_route() ? 1 : 0;
}

/* ---- volume and mute of the call (user controls of the card) ---- */
/*
 * Add a user control if it is missing (after a restart of the service it is already there). The kernel locks a
 * new element for the process that added it: set dB scale and initial value, then unlock it so that PipeWire
 * can write it.
 */
static int user_ctl(const char *name, int boolean, long def)
{
	struct snd_ctl_elem_info info;
	struct snd_ctl_elem_value v;
	struct {
		struct snd_ctl_tlv hdr;
		unsigned int data[4];
	} tlv;

	memset(&info, 0, sizeof(info));
	elem_id(&info.id, name);
	if (!ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_INFO, &info))
		return 0;
	memset(&info, 0, sizeof(info));
	elem_id(&info.id, name);
	info.count = 1;
	if (boolean) {
		info.type = SNDRV_CTL_ELEM_TYPE_BOOLEAN;
		info.access = SNDRV_CTL_ELEM_ACCESS_READWRITE;
		info.value.integer.min = 0;
		info.value.integer.max = 1;
	} else {
		info.type = SNDRV_CTL_ELEM_TYPE_INTEGER;
		info.access = SNDRV_CTL_ELEM_ACCESS_READWRITE | SNDRV_CTL_ELEM_ACCESS_TLV_WRITE;
		info.value.integer.min = 0;
		info.value.integer.max = VOL_STEPS;
		info.value.integer.step = 1;
	}
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_ADD, &info) < 0) {
		logm("adding control '%s': %s", name, strerror(errno));
		return -1;
	}
	memset(&info, 0, sizeof(info));
	elem_id(&info.id, name);
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0)
		return -1;
	if (!boolean) {
		/* dB scale: minimum and step in 1/100 dB */
		memset(&tlv, 0, sizeof(tlv));
		tlv.hdr.numid = info.id.numid;
		tlv.hdr.length = 4 * sizeof(unsigned int);
		tlv.data[0] = SNDRV_CTL_TLVT_DB_SCALE;
		tlv.data[1] = 2 * sizeof(unsigned int);
		tlv.data[2] = (unsigned int)(VOL_MIN_DB * 100);
		tlv.data[3] = 100;
		if (ioctl(ctl, SNDRV_CTL_IOCTL_TLV_WRITE, &tlv) < 0)
			logm("control '%s': dB scale: %s", name, strerror(errno));
	}
	memset(&v, 0, sizeof(v));
	v.id = info.id;
	v.value.integer.value[0] = def;
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_WRITE, &v) < 0)
		logm("control '%s': initial value: %s", name, strerror(errno));
	if (ioctl(ctl, SNDRV_CTL_IOCTL_ELEM_UNLOCK, &info.id) < 0)
		logm("control '%s': unlock: %s", name, strerror(errno));
	logm("control '%s' added", name);
	return 0;
}

static void user_ctls_add(void)
{
	have_user_ctls = !user_ctl(VOL_NAME, 0, VOL_STEPS) && !user_ctl(MUTE_NAME, 1, 1);
}

/*
 * Analog gain of the receiver from the same tables, together with the modem gains. The control is checked every
 * time (not only on a change) because the UCM device sets it to its fixed value when it is enabled. Other
 * devices keep the analog gain of the UCM verb.
 */
static void send_analog_gain(void)
{
	int db, set;

	if (cur_device != SP_RECEIVER ||
	    sp_analog_gain(params, cur_device, cur_step, band, &db) != SP_ANALOG_RECEIVER)
		return;
	set = elem_set_db(CTL_RECEIVER_GAIN, db);
	if (set != GAIN_UNKNOWN && set != sent_analog) {
		sent_analog = set;
		logm("gain receiver analog, step %d, band %s: %d dB", cur_step, sp_band_name(band), set);
	}
}

/* gains from the tables to the modem, downlink first; only changed values */
static void send_gains(int force)
{
	int dl, ul, changed = 0;

	send_analog_gain();
	if (sp_gains(params, cur_device, cur_step, band, &dl, &ul))
		return;
	/*
	 * Bluetooth: the uplink arrives as digital audio at the level the headset sends; the gain of the headset
	 * table compensates an analog microphone and would overdrive it. Unity gain.
	 */
	if (cur_mem)
		ul = 0;
	if ((force || dl != sent_dl) && !mailbox_param(MSG_DL_GAIN, (uint16_t)(int16_t)dl, 0)) {
		sent_dl = dl;
		changed = 1;
	}
	if (ul != SP_NO_GAIN && (force || ul != sent_ul) &&
	    !mailbox_param(MSG_UL_GAIN, (uint16_t)(int16_t)ul, 0)) {
		sent_ul = ul;
		changed = 1;
	}
	if (!changed)
		return;
	if (ul == SP_NO_GAIN)
		logm("gain %s, step %d, band %s: downlink %.2f dB, uplink modem default", sp_device_name(cur_device),
		     cur_step, sp_band_name(band), (double)dl / GAIN_STEPS_PER_DB);
	else
		logm("gain %s, step %d, band %s: downlink %.2f dB, uplink %.2f dB", sp_device_name(cur_device),
		     cur_step, sp_band_name(band), (double)dl / GAIN_STEPS_PER_DB,
		     (double)ul / GAIN_STEPS_PER_DB);
}

/* volume, gains and mute to the modem while the speech path is up (force: also unchanged values) */
static void call_controls(int force)
{
	long sw;

	if (!active || ccci < 0)
		return;
	send_gains(force);
	if (!have_user_ctls)
		return;
	sw = elem_get(MUTE_NAME);
	if (sw >= 0 && (force || (!sw) != sent_mute)) {
		if (!mailbox_param(MSG_UL_MUTE, !sw, 0)) {
			sent_mute = !sw;
			logm("microphone %s", sw ? "on" : "muted");
		}
	}
}

/*
 * Hostless PCMs for the hardware path (receiver, speaker, headphones). Through the memory interfaces the PipeWire
 * streams run PCM 2; the hostless playback has no back end there.
 */
static int hostless_open(void)
{
	if (cur_mem || (pcm_p >= 0 && pcm_c >= 0))
		return 0;
	if (pcm_p < 0)
		pcm_p = pcm_open(hostless_dev, 0);
	if (pcm_c < 0)
		pcm_c = pcm_open(hostless_dev, 1);
	if (pcm_p < 0 || pcm_c < 0) {
		pcm_close(&pcm_p);
		pcm_close(&pcm_c);
		return -1;
	}
	return 0;
}

/* release everything that belongs to the call (no message to the modem) */
static void call_teardown(void)
{
	pcm_close(&pcm_p);
	pcm_close(&pcm_c);
	usip_close();
	active = 0;
	cur_mem = 0;
	use_params = 0;
	sent_mute = -1;
	sent_dl = sent_ul = sent_analog = GAIN_UNKNOWN;
}

static void call_off(void)
{
	retries = 0;
	if (!active)
		return;
	pcm_close(&pcm_p);
	pcm_close(&pcm_c);
	speech_off();
	if (reported < 0)
		logm("network: no speech band reported in this call, gains of %s", sp_band_name(band));
	call_teardown();
	logm("speech path closed");
}

/* 0 = speech path up, -1 = speech on failed (try again) */
static int call_on(void)
{
	if (active)
		return 0;
	use_params = 0;
	read_overrides();
	cur_mem = mem_route();
	cur_device = read_device();
	cur_ext = read_ext();
	cur_step = read_step();
	/* gains from the tables also when the parameter block does not work */
	if (!sp_has_block(params, cur_device))
		logm("speech parameters: no parameter block for %s in the file: modem defaults",
		     sp_device_name(cur_device));
	else if (!blocked && !ovr_no_block) {
		int v = modem_version();

		if (v > 0 && !sp_version_fits(params, v)) {
			logm("modem reports speech version 0x%04x, the parameters do not fit: modem defaults", v);
		} else if (!usip_open()) {
			if (v <= 0)
				logm("speech version of the modem unknown, parameters by file version");
			use_params = 1;
		}
	}
	if (speech_on()) {
		usip_close();
		use_params = 0;
		return -1;
	}
	if (hostless_open()) {
		/* no usable path without both directions: undo everything, try again later */
		speech_off();
		call_teardown();
		return -1;
	}
	active = 1;
	logm(cur_mem ? "speech path open (memory interfaces, Bluetooth)" :
	     "speech path open (hostless playback/capture)");
	call_controls(1);
	return 0;
}

/*
 * During the call: follow device and volume step. Device change: new block, then gains; step change: gains, then
 * new block. -1 = the modem did not acknowledge a parameter message, call path released (set up again without
 * parameter blocks).
 */
static int call_update(void)
{
	int g, ext, st;

	if (!active)
		return 0;
	if (mem_route() != cur_mem) {
		cur_mem = !cur_mem;
		if (cur_mem) {
			pcm_close(&pcm_p);
			pcm_close(&pcm_c);
			logm("speech path through the memory interfaces (Bluetooth)");
		} else if (hostless_open()) {
			logm("hostless PCM: switching back to the devices failed");
			call_off();
			return -1;
		} else {
			logm("speech path through hostless (devices)");
		}
	}
	g = read_device();
	ext = read_ext();
	st = read_step();
	if (g != cur_device || ext != cur_ext) {
		cur_device = g;
		cur_ext = ext;
		cur_step = st;
		if (use_params && !sp_has_block(params, g)) {
			logm("speech parameters: no parameter block for %s in the file", sp_device_name(g));
			goto fallback;
		}
		if (use_params && announce_block(MSG_SPEECH_DEVICE))
			goto fallback;
	} else if (st != cur_step) {
		cur_step = st;
		call_controls(0);
		if (use_params && announce_block(MSG_SPEECH_PARAMS))
			goto fallback;
	}
	call_controls(0);
	return 0;
fallback:
	logm("speech parameters: modem defaults for the rest of this call");
	call_off();
	blocked = 1;
	return -1;
}

static void ctl_lost(void)
{
	call_off();
	if (ctl >= 0)
		close(ctl);
	ctl = -1;
	card = -1;
}

/* ---- without a modem: block, speech info, USIP image into a file ---- */
static int write_file(const char *name, const uint8_t *d, size_t n)
{
	FILE *f = fopen(name, "wb");

	if (!f || fwrite(d, 1, n, f) != n || fclose(f)) {
		fprintf(stderr, "%s: %s\n", name, strerror(errno));
		return 1;
	}
	return 0;
}

/* read the USIP area of the modem into a file (outside a call; the service holds it during one) */
static int dump(const char *name)
{
	static uint8_t b[SP_USIP_SIZE];
	unsigned int len = 0, i;
	volatile uint32_t *m;
	int fd = open(USIP_DEV, O_RDONLY | O_CLOEXEC);

	if (fd < 0 || ioctl(fd, CCCI_IOC_SMEM_LEN, &len) || len < SP_USIP_SIZE ||
	    !(m = smem_map(fd, SP_USIP_SIZE, PROT_READ))) {
		fprintf(stderr, "%s: length 0x%x: %s\n", USIP_DEV, len, strerror(errno));
		return 1;
	}
	for (i = 0; i < SP_USIP_SIZE; i += 4) {
		uint32_t v = m[i / 4];

		memcpy(b + i, &v, 4);
	}
	munmap((void *)m, SP_USIP_SIZE);
	close(fd);
	return write_file(name, b, SP_USIP_SIZE);
}

static int offline(int argc, char **argv, unsigned int index, unsigned int count, int echo)
{
	static uint8_t b[SP_BLOCK_SIZE];
	const char *cmd = argv[0];
	char err[256], info[384];
	int need = !strcmp(cmd, "check") ? 1 : !strcmp(cmd, "packet") ? 3 : 4, g = -1, st = 0, rc;

	if (!strcmp(cmd, "dump") && argc == 2)
		return dump(argv[1]);
	if (strcmp(cmd, "check") && strcmp(cmd, "block") && strcmp(cmd, "packet") && strcmp(cmd, "usip") &&
	    strcmp(cmd, "gains"))
		return -1;
	if (argc != need || (need > 1 && (g = sp_device(argv[1])) < 0)) {
		fprintf(stderr, "%s: wrong arguments (see the head of ccci-speech.c)\n", cmd);
		return 2;
	}
	params = sp_load(params_path, err, sizeof(err));
	if (!params) {
		fprintf(stderr, "%s\n", err);
		return 1;
	}
	if (need == 4) {
		char *e;

		st = (int)strtol(argv[2], &e, 0);
		if (*e || st < 0 || st >= sp_steps(params)) {
			fprintf(stderr, "step %s out of 0..%d\n", argv[2], sp_steps(params) - 1);
			return 2;
		}
	}
	if (!strcmp(cmd, "check")) {
		sp_info(params, info, sizeof(info));
		printf("%s: %s, checked\n", params_path, info);
		return 0;
	}
	if (!strcmp(cmd, "packet")) {
		struct sp_packet_args a = { g, echo ? 3 : -1, -1, RATE_ENUM, index };

		sp_packet(params, &a, b);
		return write_file(argv[2], b, SP_PACKET_SIZE);
	}
	if (!strcmp(cmd, "gains")) {
		int bd, dl, ul, ana;
		char *e;

		for (bd = 0; bd < sp_bands(params); bd++)
			if (!strcmp(sp_band_name(bd), argv[3]))
				break;
		if (bd == sp_bands(params)) {
			bd = (int)strtol(argv[3], &e, 0);
			if (*e || bd < 0 || bd >= sp_bands(params)) {
				fprintf(stderr, "band %s unknown\n", argv[3]);
				return 2;
			}
		}
		if (sp_gains(params, g, st, bd, &dl, &ul))
			return 1;
		if (ul == SP_NO_GAIN)
			printf("dl %d ul -", dl);
		else
			printf("dl %d ul %d", dl, ul);
		if (sp_analog_gain(params, g, st, bd, &ana) == SP_ANALOG_RECEIVER)
			printf(" receiver-analog %d", ana);
		printf("\n");
		return 0;
	}
	if (sp_block(params, g, st, count, b, err, sizeof(err))) {
		fprintf(stderr, "%s\n", err);
		return 1;
	}
	if (!strcmp(cmd, "block"))
		return write_file(argv[3], b, SP_BLOCK_SIZE);
	/* usip: the same write path as in a call, mapped onto a file */
	{
		volatile uint32_t *m;
		int fd = open(argv[3], O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);

		if (fd < 0 || ftruncate(fd, SP_USIP_SIZE) ||
		    !(m = smem_map(fd, SP_USIP_SIZE, PROT_READ | PROT_WRITE))) {
			fprintf(stderr, "%s: %s\n", argv[3], strerror(errno));
			return 1;
		}
		ring = index;
		usip_format(m);
		smem_put(m, SP_USIP_RING + sp_ring(&ring), b, SP_BLOCK_SIZE);
		rc = munmap((void *)m, SP_USIP_SIZE) | close(fd);
		return rc ? 1 : 0;
	}
}

int main(int argc, char **argv)
{
	sigset_t ss;
	int sfd, ino, want, opt, echo = 0;
	unsigned int index = 0, count = 0;
	long long due = -1;	/* next check (debounce/retry), -1 = none */

	setvbuf(stderr, NULL, _IOLBF, 0);
	while ((opt = getopt(argc, argv, "+vx:i:z:e")) != -1) {
		switch (opt) {
		case 'v':
			verbose = 1;
			break;
		case 'x':
			params_path = optarg;
			break;
		case 'i':
			index = strtoul(optarg, NULL, 0);
			break;
		case 'z':
			count = strtoul(optarg, NULL, 0);
			break;
		case 'e':
			echo = 1;
			break;
		default:
			return 2;
		}
	}
	if (optind < argc && strcmp(argv[optind], "test")) {
		int rc = offline(argc - optind, argv + optind, index, count, echo);

		if (rc < 0) {
			fprintf(stderr, "unknown command %s\n", argv[optind]);
			return 2;
		}
		return rc;
	}

	sigemptyset(&ss);
	sigaddset(&ss, SIGTERM);
	sigaddset(&ss, SIGINT);
	sigaddset(&ss, SIGHUP);
	sigprocmask(SIG_BLOCK, &ss, NULL);
	sfd = signalfd(-1, &ss, SFD_CLOEXEC);

	if (!params_load())
		return EXIT_PARAMS;
	if (optind + 1 < argc && !strcmp(argv[optind], "test")) {
		verbose = 1;
		ctl = ctl_open();
		if (ctl < 0)
			return 1;
		find_pcms();
		if (call_on())
			return 1;
		sleep(atoi(argv[optind + 1]));
		call_off();
		return 0;
	}

	ino = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
	if (ino < 0 || inotify_add_watch(ino, "/dev/snd", IN_CREATE | IN_ATTRIB) < 0)
		logm("inotify /dev/snd: %s", strerror(errno));

	for (;;) {
		struct pollfd p[4];
		int n = 0, r, timeout = -1, i_ctl = -1, i_ino = -1, i_ccci = -1;

		if (ctl < 0) {
			ctl = ctl_open();
			if (ctl >= 0) {
				logm("watching card %d (%s)", card, WATCH);
				find_pcms();
				user_ctls_add();
				due = now_ms();
			}
		}
		p[n++] = (struct pollfd){ sfd, POLLIN, 0 };
		if (ctl >= 0) {
			i_ctl = n;
			p[n++] = (struct pollfd){ ctl, POLLIN, 0 };
		} else if (ino >= 0) {
			i_ino = n;
			p[n++] = (struct pollfd){ ino, POLLIN, 0 };
		}
		if (ccci >= 0) {
			i_ccci = n;
			p[n++] = (struct pollfd){ ccci, POLLIN, 0 };
		}
		if (due >= 0) {
			long long d = due - now_ms();

			timeout = d > 0 ? (int)d : 0;
		}
		r = poll(p, n, timeout);
		if (r < 0 && errno != EINTR)
			break;
		if (r > 0 && p[0].revents)
			break;
		if (r > 0 && i_ino >= 0 && p[i_ino].revents) {
			char buf[4096];

			while (read(ino, buf, sizeof(buf)) > 0)
				;
		}
		if (r > 0 && i_ctl >= 0 && p[i_ctl].revents) {
			struct snd_ctl_event ev;

			if (p[i_ctl].revents & (POLLERR | POLLHUP | POLLNVAL)) {
				logm("card gone");
				ctl_lost();
				due = -1;
				continue;
			}
			while (read(ctl, &ev, sizeof(ev)) > 0)
				;
			due = now_ms() + DEBOUNCE_MS;
		}
		if (r > 0 && i_ccci >= 0 && p[i_ccci].revents) {
			if (ccci_read() < 0) {
				/* modem restarted or channel closed: release the speech path, set up again below */
				logm("ccci: channel gone (modem restarted?)");
				ccci_close();
				call_teardown();
				retries = 0;
				due = now_ms() + RETRY_MS;	/* verb still on: set up the path again */
			} else {
				call_controls(0);	/* new speech band: follow the gains */
			}
		}
		if (due >= 0 && now_ms() >= due) {
			due = -1;
			want = route_on();
			if (want < 0) {
				logm("control '%s' missing, card without speech routes", WATCH);
				ctl_lost();
				break;
			}
			if (!want) {
				call_off();
				blocked = 0;
			} else if (!active) {
				if (call_on()) {
					if (++retries <= RETRIES)
						due = now_ms() + RETRY_MS;
					else
						logm("speech on: given up");
				}
			} else if (call_update()) {
				/* parameters rejected: set up again without them right away */
				due = now_ms();
			}
		}
	}
	call_off();
	return 0;
}
