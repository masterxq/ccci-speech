/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Speech enhancement parameters for the modem.
 *
 * The modem runs echo cancellation and noise reduction itself, with the tuning of the device. It takes the tuning
 * as a 48 KiB parameter block from the shared memory area USIP, announced by the 128 byte speech info packet. Block
 * contents, packets and the call gains come ready made from a parameter file; this part only loads that file,
 * checks it strictly and fills in the few fields that change at run time. tools/ccci-speech-params.py writes a
 * file from a text description (blocks as raw data, gain tables as numbers). data/parameters-example.txt
 * describes an example without blocks: the modem uses its own speech enhancement defaults; downlink -40..0 dB in
 * 1 dB steps over the volume, no uplink gain.
 *
 * Parameter file, format 2 (little endian; any check failing = load error, nothing is used):
 *   0x00 char[8]  "LSPRACHE"
 *   0x08 u16      format version: 2 (any other: load error)
 *   0x0a u16      header size: 0x60
 *   0x0c u32      file size (must be the size of the file)
 *   0x10 u32      CRC-32 (IEEE 802.3, as zlib's crc32) of bytes 0x14 to the end
 *   0x14 u16      speech version value, 0x16 u16 mask: the version v the modem reports fits if (v & mask) == value
 *                 (mask 0: any version)
 *   0x18 u8       devices: 4; 0x19 u8 volume steps: 1..64; 0x1a u8 speech bands: 1..4; 0x1b u8 blocks: 0..255
 *   0x1c u32      block size: 0xc000
 *   0x20 u32      offset of the device records: 0x60; 0x24 u32 offset of the blocks: 0x60 + devices x 0x400
 *   0x28 char[48] description (printable ASCII, NUL to the end of the field)
 *   0x58 u16[3]   run time fields of a block: offset in the block of the build count, of the device and of the
 *                 volume step, each field a u16; 0xffff = not filled in. The fields lie inside the block and do
 *                 not overlap; a file without blocks has 0xffff for all three
 *   0x5e u16      0
 *   device records in this order: receiver, speaker, headset, headphones; 0x400 bytes each:
 *     +0x000 u16       device value written into the device field of the block (0 if the device has no block or
 *                      the blocks have no device field)
 *     +0x002 u8        analog output the analog gains are for: 0 none, 1 receiver amplifier, 2 headphone amplifier
 *     +0x003 u8        reference delay (ms, 0..64) the packet carries when it announces an external reference
 *     +0x004..0x007    0
 *     +0x008 s16[4]    uplink gain per band (1/4 dB, -400..400, or -32768 = none: no uplink gain is sent)
 *     +0x010..0x03f    0
 *     +0x040 u8[64]    block per volume step: index into the blocks, or 0xff for every step = no block for this
 *                      device (then the packet below must be all 0 and the reference delay 0)
 *     +0x080 s16[4][64] downlink gain per band and step (1/4 dB, -400..400)
 *     +0x280 s8[4][64]  analog downlink gain per band and step (dB, -60..60)
 *     +0x380 u8[128]   speech info packet for this device
 *     unused steps and bands: 0
 *   blocks, 0xc000 bytes each, every one used by a device record
 *   Bands are numbered as the modem reports them: 0 narrow band, 1 wide band, 2 super wide band, 3 full band.
 * Filled in at run time (stored as 0, checked when loading):
 *   block   at the offsets the header names: build count (0..255, blocks built so far modulo 256), device value of
 *           the device record, volume step (0..steps - 1)
 *   packet  u8 at 0x02 sample rate (0/1/2/3 = 8/16/32/48 kHz), u32 at 0x18 position of the block in the ring;
 *           only with an external echo reference or an override: u16 at 0x0a external device, u8 at 0x10 reference
 *           delay (ms)
 * A call that starts on a device without block runs with the modem defaults throughout (packet: application and
 * rate only, no parameter messages); switching to such a device during a call with block goes back to the
 * modem defaults for the rest of the call. The gains always come from the file.
 */
#ifndef CCCI_SPEECH_PARAMS_H
#define CCCI_SPEECH_PARAMS_H

#include <stddef.h>
#include <stdint.h>

#define SP_BLOCK_SIZE	0xc000		/* parameter block */
#define SP_PACKET_SIZE	128		/* speech info packet */
#define SP_USIP_SIZE	0x30000		/* USIP area used by the speech path */
#define SP_USIP_RING	0x4000		/* start of the parameter ring in USIP */
#define SP_USIP_RING_SIZE 0x2bfe0	/* size of the parameter ring */

/* output devices (order of the device records in the parameter file) */
#define SP_RECEIVER	0
#define SP_SPEAKER	1
#define SP_HEADSET	2		/* headphones with the headset microphone */
#define SP_HEADPHONES	3		/* headphones with the built-in microphones */

struct sp_file;

/* load and check the parameter file; NULL on error (text in err) */
struct sp_file *sp_load(const char *path, char *err, size_t errlen);
void sp_free(struct sp_file *s);
/* number of volume steps */
int sp_steps(const struct sp_file *s);
/* 1 = the file has a parameter block for this device, 0 = the modem uses its defaults with it */
int sp_has_block(const struct sp_file *s, int device);
/* one line about the loaded file (description, steps, bands, blocks, version, checksum) */
void sp_info(const struct sp_file *s, char *buf, size_t n);
/* 1 = the speech version the modem reports fits the parameters, 0 = not */
int sp_version_fits(const struct sp_file *s, unsigned int modem_version);
/* parameter block for device and volume step; count = running build count (0..255); 0 = ok, -1 = error */
int sp_block(const struct sp_file *s, int device, int step, unsigned int count, uint8_t *out,
	     char *err, size_t errlen);

/*
 * gains of the call for device, step and band (index, see sp_band_name) in 1/4 dB; ul = SP_NO_GAIN: no uplink
 * gain to send; 0 = ok, -1 = unknown
 */
#define SP_NO_GAIN		(-32768)
int sp_gains(const struct sp_file *s, int device, int step, int band, int *dl, int *ul);
/*
 * analog downlink gain (dB) for device, step and band; returns the analog output it is for, SP_ANALOG_NONE if
 * the device has none (db unchanged)
 */
#define SP_ANALOG_NONE		(-1)
#define SP_ANALOG_RECEIVER	0	/* receiver amplifier of the codec */
#define SP_ANALOG_HEADPHONES	1	/* headphone amplifier of the codec */
int sp_analog_gain(const struct sp_file *s, int device, int step, int band, int *db);
/* speech bands: all there are, how many of them the gain tables have (from the lowest), names (NB, WB, SWB, FB) */
#define SP_BANDS		4
int sp_bands(const struct sp_file *s);
const char *sp_band_name(int band);

#define SP_EXT_REFERENCE 3		/* external device in the packet: echo reference of one channel behind the amplifier path */
struct sp_packet_args {
	int device;
	/* both -1 = packet as in the parameter file */
	int ext;		/* external device in the packet, -1 = as in the file */
	int mic;		/* reference delay (ms), -1 = that of the device with ext 3/4/7, else 0 */
	unsigned int rate;	/* 0/1/2/3 = 8/16/32/48 kHz */
	unsigned int index;	/* position of the block in the ring */
};
/* speech info packet for a block just written */
void sp_packet(const struct sp_file *s, const struct sp_packet_args *a, uint8_t *out);
/* next position in the parameter ring for a block (moves the write index) */
unsigned int sp_ring(unsigned int *wr);
/* device name (receiver, speaker, headset, headphones) <-> value; -1 / NULL if unknown */
int sp_device(const char *name);
const char *sp_device_name(int device);

#endif
