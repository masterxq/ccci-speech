// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Speech enhancement parameters for the modem.
 *
 * Loads the parameter file (format and run time fields: speech-params.h), checks every field, and hands out
 * blocks, packets and gains with the run time fields filled in. Nothing is derived here: what the file holds
 * goes to the modem as it is.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "speech-params.h"

/* ---- file format 2 ---- */
#define MAGIC		"LSPRACHE"
#define FORMAT		2
#define HEADER		0x60
#define DESCR		0x28		/* description, 48 bytes */
#define DESCR_LEN	48
#define FIELDS		0x58		/* run time fields of a block: 3 offsets */
#define NO_FIELD	0xffff
#define RECORD		0x400		/* device record */
#define DEVICES		4
#define STEPS		64
#define BANDS		4
#define BLOCKS		255
#define NO_BLOCK	0xff
#define MAX_FILE	(HEADER + DEVICES * RECORD + BLOCKS * SP_BLOCK_SIZE)
#define GAIN_MAX	400		/* 1/4 dB */
#define ANALOG_MAX	60		/* dB */
#define DELAY_MAX	64		/* ms */
/* run time fields of a block (index into the offsets of the header) */
enum { F_COUNT, F_DEVICE, F_STEP, F_NUM };
static const char *const field_names[F_NUM] = { "build count", "device", "step" };
/* run time fields of the packet */
#define P_RATE		0x02
#define P_EXT		0x0a
#define P_MIC		0x10
#define P_INDEX		0x18

/* device names in the order of the records (SP_RECEIVER .. SP_HEADPHONES) */
static const char *const device_names[DEVICES] = { "receiver", "speaker", "headset", "headphones" };
/* fields of a device record */
#define R_UL		0x008
#define R_BLOCK		0x040
#define R_DL		0x080
#define R_ANALOG	0x280
#define R_PACKET	0x380
/* speech bands as the modem numbers them */
static const char *const band_names[BANDS] = { "NB", "WB", "SWB", "FB" };

struct device_record {
	unsigned int value;		/* device value for the block */
	int analog;			/* SP_ANALOG_* */
	unsigned int ref_delay;		/* ms */
	int has_block;
	uint8_t block[STEPS];
	int16_t dl[BANDS][STEPS], ul[BANDS];
	int8_t analog_gain[BANDS][STEPS];
	uint8_t packet[SP_PACKET_SIZE];
};

struct sp_file {
	unsigned int version, mask, crc;
	char descr[DESCR_LEN + 1];
	int steps, bands, blocks;
	unsigned int field[F_NUM];	/* offsets of the run time fields in a block, NO_FIELD = none */
	struct device_record dev[DEVICES];	/* in the order of device_names[] */
	uint8_t *data;			/* the whole file */
	const uint8_t *block;		/* first block in data */
};

static void set_error(char *err, size_t n, const char *fmt, ...)
{
	va_list ap;

	if (!err || !n)
		return;
	va_start(ap, fmt);
	vsnprintf(err, n, fmt, ap);
	va_end(ap);
}

static unsigned int get16(const uint8_t *b, unsigned int o)
{
	return b[o] | b[o + 1] << 8;
}

static uint32_t get32(const uint8_t *b, unsigned int o)
{
	return get16(b, o) | (uint32_t)get16(b, o + 2) << 16;
}

static void put16(uint8_t *b, unsigned int o, unsigned int v)
{
	b[o] = v & 0xff;
	b[o + 1] = (v >> 8) & 0xff;
}

static void put32(uint8_t *b, unsigned int o, uint32_t v)
{
	put16(b, o, v & 0xffff);
	put16(b, o + 2, v >> 16);
}

static uint32_t crc32(const uint8_t *d, size_t n)
{
	static uint32_t tab[256];
	uint32_t c = 0xffffffff;
	size_t i;

	if (!tab[1])
		for (i = 0; i < 256; i++) {
			uint32_t x = i;
			int k;

			for (k = 0; k < 8; k++)
				x = x & 1 ? 0xedb88320 ^ (x >> 1) : x >> 1;
			tab[i] = x;
		}
	for (i = 0; i < n; i++)
		c = tab[(c ^ d[i]) & 0xff] ^ (c >> 8);
	return c ^ 0xffffffff;
}

static int all_zero(const uint8_t *b, size_t n)
{
	while (n--)
		if (*b++)
			return 0;
	return 1;
}

static int device_index(int device)
{
	return device >= 0 && device < DEVICES ? device : -1;
}

/* offsets of the run time fields of a block (header 0x58); 0 = ok */
static int check_fields(struct sp_file *s, const uint8_t *d, char *err, size_t errlen)
{
	int i, j;

	for (i = 0; i < F_NUM; i++) {
		unsigned int f = get16(d, FIELDS + 2 * i);

		s->field[i] = f;
		if (f == NO_FIELD)
			continue;
		if (!s->blocks || f > SP_BLOCK_SIZE - 2) {
			set_error(err, errlen, "run time field %s at 0x%x outside the block", field_names[i], f);
			return -1;
		}
		for (j = 0; j < i; j++)
			if (s->field[j] != NO_FIELD && (f + 2 > s->field[j] && s->field[j] + 2 > f)) {
				set_error(err, errlen, "run time fields %s and %s overlap", field_names[j], field_names[i]);
				return -1;
			}
	}
	return 0;
}

/* device record g at r; 0 = ok */
static int check_record(struct sp_file *s, const uint8_t *r, int g, char *err, size_t errlen)
{
	struct device_record *x = &s->dev[g];
	const char *name = device_names[g];
	int b, st;

	if (r[2] > 2 || r[3] > DELAY_MAX || !all_zero(r + 4, 4) || !all_zero(r + 0x10, R_BLOCK - 0x10)) {
		set_error(err, errlen, "record %s: analog output, delay or reserved bytes out of range", name);
		return -1;
	}
	x->analog = r[2] == 1 ? SP_ANALOG_RECEIVER : r[2] == 2 ? SP_ANALOG_HEADPHONES : SP_ANALOG_NONE;
	x->ref_delay = r[3];
	x->has_block = r[R_BLOCK] != NO_BLOCK;
	for (st = 0; st < STEPS; st++) {
		unsigned int i = r[R_BLOCK + st];

		x->block[st] = i;
		if (st >= s->steps ? i != 0 : x->has_block ? i >= (unsigned int)s->blocks : i != NO_BLOCK) {
			set_error(err, errlen, "record %s: block %u for step %d", name, i, st);
			return -1;
		}
	}
	x->value = get16(r, 0);
	if (x->value && (!x->has_block || s->field[F_DEVICE] == NO_FIELD)) {
		set_error(err, errlen, "record %s: device value 0x%x without block or without device field", name,
		      x->value);
		return -1;
	}
	memcpy(x->packet, r + R_PACKET, SP_PACKET_SIZE);
	if (x->packet[P_RATE] || get32(x->packet, P_INDEX) || x->packet[P_MIC] > DELAY_MAX ||
	    (!x->has_block && (x->ref_delay || !all_zero(x->packet, SP_PACKET_SIZE)))) {
		set_error(err, errlen, "record %s: packet not as the format requires", name);
		return -1;
	}
	for (b = 0; b < BANDS; b++) {
		int ul = (int16_t)get16(r, R_UL + 2 * b);

		if (b < s->bands ? ul != SP_NO_GAIN && (ul < -GAIN_MAX || ul > GAIN_MAX) : ul != 0) {
			set_error(err, errlen, "record %s: uplink gain of band %d out of range", name, b);
			return -1;
		}
		x->ul[b] = ul;
		for (st = 0; st < STEPS; st++) {
			int dl = (int16_t)get16(r, R_DL + 2 * (b * STEPS + st));
			int ana = (int8_t)r[R_ANALOG + b * STEPS + st];

			if (b < s->bands && st < s->steps ?
			    dl < -GAIN_MAX || dl > GAIN_MAX || ana < -ANALOG_MAX || ana > ANALOG_MAX : dl || ana) {
				set_error(err, errlen, "record %s: gain of band %d step %d out of range", name, b, st);
				return -1;
			}
			x->dl[b][st] = dl;
			x->analog_gain[b][st] = ana;
		}
	}
	return 0;
}

static int check(struct sp_file *s, const uint8_t *d, size_t n, char *err, size_t errlen)
{
	unsigned int off_r, off_b;
	int used[BLOCKS] = { 0 };
	int i, st, f;

	if (n < HEADER || memcmp(d, MAGIC, 8)) {
		set_error(err, errlen, "not a parameter file");
		return -1;
	}
	if (get16(d, 0x08) != FORMAT) {
		set_error(err, errlen, "unknown format version %u (expected %d)", get16(d, 0x08), FORMAT);
		return -1;
	}
	if (get16(d, 0x0a) != HEADER || get32(d, 0x0c) != n) {
		set_error(err, errlen, "wrong header or file size (file %zu bytes, header says %u)", n, get32(d, 0x0c));
		return -1;
	}
	s->crc = get32(d, 0x10);
	if (crc32(d + 0x14, n - 0x14) != s->crc) {
		set_error(err, errlen, "checksum mismatch");
		return -1;
	}
	s->version = get16(d, 0x14);
	s->mask = get16(d, 0x16);
	s->steps = d[0x19];
	s->bands = d[0x1a];
	s->blocks = d[0x1b];
	off_r = get32(d, 0x20);
	off_b = get32(d, 0x24);
	if ((s->version & ~s->mask) || d[0x18] != DEVICES || s->steps < 1 || s->steps > STEPS ||
	    s->bands < 1 || s->bands > BANDS || s->blocks > BLOCKS || get32(d, 0x1c) != SP_BLOCK_SIZE ||
	    off_r != HEADER || off_b != HEADER + DEVICES * RECORD || n != off_b + (size_t)s->blocks * SP_BLOCK_SIZE ||
	    get16(d, FIELDS + 2 * F_NUM)) {
		set_error(err, errlen, "header out of format");
		return -1;
	}
	/* description: printable ASCII, then NUL to the end of the field */
	for (i = 0; i < DESCR_LEN && d[DESCR + i] >= 0x20 && d[DESCR + i] < 0x7f; i++)
		s->descr[i] = d[DESCR + i];
	s->descr[i] = 0;
	if (!all_zero(d + DESCR + i, DESCR_LEN - i)) {
		set_error(err, errlen, "description in the header not printable");
		return -1;
	}
	if (check_fields(s, d, err, errlen))
		return -1;
	for (i = 0; i < DEVICES; i++)
		if (check_record(s, d + off_r + i * RECORD, i, err, errlen))
			return -1;
	for (i = 0; i < DEVICES; i++)
		for (st = 0; st < s->steps && s->dev[i].has_block; st++)
			used[s->dev[i].block[st]] = 1;
	s->block = d + off_b;
	for (i = 0; i < s->blocks; i++) {
		const uint8_t *b = s->block + (size_t)i * SP_BLOCK_SIZE;

		if (!used[i]) {
			set_error(err, errlen, "block %d unused", i);
			return -1;
		}
		for (f = 0; f < F_NUM; f++)
			if (s->field[f] != NO_FIELD && get16(b, s->field[f])) {
				set_error(err, errlen, "block %d: run time field %s not 0", i, field_names[f]);
				return -1;
			}
	}
	return 0;
}

struct sp_file *sp_load(const char *path, char *err, size_t errlen)
{
	struct sp_file *s = calloc(1, sizeof(*s));
	struct stat st;
	ssize_t r;
	int fd;

	if (!s) {
		set_error(err, errlen, "out of memory");
		return NULL;
	}
	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		set_error(err, errlen, "%s: %s", path, strerror(errno));
		free(s);
		return NULL;
	}
	if (fstat(fd, &st) || st.st_size < HEADER || st.st_size > MAX_FILE || !(s->data = malloc(st.st_size))) {
		set_error(err, errlen, "%s: size %lld out of format", path, (long long)st.st_size);
		goto fail;
	}
	r = read(fd, s->data, st.st_size);
	if (r != st.st_size) {
		set_error(err, errlen, "%s: short read", path);
		goto fail;
	}
	{
		char reason[160];

		if (check(s, s->data, st.st_size, reason, sizeof(reason))) {
			set_error(err, errlen, "%s: %s", path, reason);
			goto fail;
		}
	}
	close(fd);
	return s;
fail:
	close(fd);
	sp_free(s);
	return NULL;
}

void sp_free(struct sp_file *s)
{
	if (!s)
		return;
	free(s->data);
	free(s);
}

int sp_steps(const struct sp_file *s)
{
	return s->steps;
}

int sp_has_block(const struct sp_file *s, int device)
{
	int g = device_index(device);

	return g >= 0 && s->dev[g].has_block;
}

void sp_info(const struct sp_file *s, char *buf, size_t n)
{
	size_t l;
	int i;

	l = snprintf(buf, n, "\"%s\", format %d, CRC %08x, %d steps, %d bands, %d blocks, modem version "
		     "0x%04x/0x%04x, parameter block:", s->descr, FORMAT, s->crc, s->steps, s->bands, s->blocks,
		     s->version, s->mask);
	for (i = 0; i < DEVICES && l < n; i++)
		l += snprintf(buf + l, n - l, " %s %s", device_names[i],
			      s->dev[i].has_block ? "yes" : "no (modem defaults)");
}

int sp_version_fits(const struct sp_file *s, unsigned int v)
{
	return (v & s->mask) == s->version;
}

int sp_block(const struct sp_file *s, int device, int step, unsigned int count, uint8_t *b, char *err,
	     size_t errlen)
{
	int g = device_index(device);

	if (g < 0 || step < 0 || step >= s->steps) {
		set_error(err, errlen, "device 0x%x / step %d unknown", device, step);
		return -1;
	}
	if (!s->dev[g].has_block) {
		set_error(err, errlen, "no parameter block for %s", device_names[g]);
		return -1;
	}
	memcpy(b, s->block + (size_t)s->dev[g].block[step] * SP_BLOCK_SIZE, SP_BLOCK_SIZE);
	if (s->field[F_COUNT] != NO_FIELD)
		put16(b, s->field[F_COUNT], count & 0xff);
	if (s->field[F_DEVICE] != NO_FIELD)
		put16(b, s->field[F_DEVICE], s->dev[g].value);
	if (s->field[F_STEP] != NO_FIELD)
		put16(b, s->field[F_STEP], step);
	return 0;
}

static int clamp_band(const struct sp_file *s, int band)
{
	return band < 0 ? 0 : band >= s->bands ? s->bands - 1 : band;
}

int sp_gains(const struct sp_file *s, int device, int step, int band, int *dl, int *ul)
{
	int g = device_index(device);

	if (g < 0 || step < 0 || step >= s->steps)
		return -1;
	band = clamp_band(s, band);
	*dl = s->dev[g].dl[band][step];
	*ul = s->dev[g].ul[band];
	return 0;
}

int sp_analog_gain(const struct sp_file *s, int device, int step, int band, int *db)
{
	int g = device_index(device);

	if (g < 0 || step < 0 || step >= s->steps || s->dev[g].analog == SP_ANALOG_NONE)
		return SP_ANALOG_NONE;
	*db = s->dev[g].analog_gain[clamp_band(s, band)][step];
	return s->dev[g].analog;
}

int sp_bands(const struct sp_file *s)
{
	return s->bands;
}

const char *sp_band_name(const struct sp_file *s, int band)
{
	return s && band >= 0 && band < s->bands ? band_names[band] : "?";
}

void sp_packet(const struct sp_file *s, const struct sp_packet_args *a, uint8_t *p)
{
	int g = device_index(a->device);

	memset(p, 0, SP_PACKET_SIZE);
	p[P_RATE] = a->rate;
	if (g < 0 || !s->dev[g].has_block)
		return;		/* modem defaults: application and rate only */
	memcpy(p, s->dev[g].packet, SP_PACKET_SIZE);
	p[P_RATE] = a->rate;
	put32(p, P_INDEX, a->index);
	if (a->ext >= 0 || a->mic >= 0) {
		unsigned int ext = a->ext >= 0 ? (unsigned int)a->ext : get16(p, P_EXT), mic;

		/* 3, 4 and 7 announce an amplifier as external echo reference, which comes with its delay */
		if (a->mic >= 0)
			mic = (unsigned int)a->mic;
		else
			mic = ext == 3 || ext == 4 || ext == 7 ? s->dev[g].ref_delay : 0;
		put16(p, P_EXT, ext);
		p[P_MIC] = mic > DELAY_MAX ? DELAY_MAX : mic;
	}
}

unsigned int sp_ring(unsigned int *w)
{
	unsigned int i;

	if (*w > SP_USIP_RING_SIZE || SP_USIP_RING_SIZE - *w < SP_BLOCK_SIZE)
		*w = 0;
	i = *w;
	*w += SP_BLOCK_SIZE;
	if (*w == SP_USIP_RING_SIZE)
		*w = 0;
	return i;
}

int sp_device(const char *name)
{
	int i;

	for (i = 0; i < DEVICES; i++)
		if (!strcmp(device_names[i], name))
			return i;
	return -1;
}

const char *sp_device_name(int device)
{
	int g = device_index(device);

	return g < 0 ? NULL : device_names[g];
}
