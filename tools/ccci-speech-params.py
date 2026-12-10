#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# ccci-speech-params.py - write a parameter file for ccci-speech (format 2, head of src/speech-params.h) from a
# text description. Checks the same limits as the service when it loads the file.
#
#   python3 -I ccci-speech-params.py <description.txt> <output.bin>
#
# Text description: one statement per line, '#' to the end of the line is a comment.
#   description <text>           up to 48 ASCII characters; the service logs it at start
#   version <value> <mask>       speech version the blocks fit (default 0 0: any)
#   steps <n>                    volume steps 1..64 (the service spreads its volume 0..40 over them)
#   bands <n>                    speech bands of the gains 1..4 (0 narrow, 1 wide, 2 super wide, 3 full)
#   block <name> <file>          parameter block as raw data (0xc000 bytes, path relative to the text file); its
#                                run time fields must be 0
#   runtime-fields <count> <device> <step>
#                                offsets of the fields in the block the service fills in (u16 each; - = none);
#                                default - - -; without blocks only - - -
#   device <name>                the following statements apply to receiver, speaker, headset, headphones or
#                                all; every device needs blocks, uplink and downlink
#   blocks <name> ... | -        block per step (one name: for all steps); - = no block (modem defaults)
#   device-value <value>         value the service writes into the device field of the block (0..0xffff,
#                                default 0; only with block and device field)
#   uplink <value|-> ...         per band, 1/4 dB (-400..400); - = no uplink gain (modem default)
#   downlink <band> <value> ...  per step, 1/4 dB (-400..400)
#   analog <none|receiver|headphones>   output the analog-gain statements are for (default none)
#   analog-gain <band> <value> ...      per step, dB (-60..60)
#   reference-delay <ms>         delay of an external reference in the packet (0..64, default 0)
#   packet <hex> ...             speech info packet (128 bytes, hex, spaces allowed; default: no packet = 0)
import os
import struct
import sys
import zlib

DEVICES = ('receiver', 'speaker', 'headset', 'headphones')     # order of the records
ANALOG = {'none': 0, 'receiver': 1, 'headphones': 2}
BLOCK, HEADER, RECORD, STEPS, BANDS = 0xc000, 0x60, 0x400, 64, 4
FORMAT, NO_FIELD = 2, 0xffff
NO_GAIN = -32768


class Error(Exception):
    pass


def number(t, lo, hi, where):
    try:
        v = int(t, 0)
    except ValueError:
        raise Error('%s: %r is not a number' % (where, t))
    if not lo <= v <= hi:
        raise Error('%s: %d out of %d..%d' % (where, v, lo, hi))
    return v


def parse(path):
    d = {'description': '', 'version': (0, 0), 'steps': None, 'bands': None, 'blocks': {}, 'devices': {},
         'fields': [NO_FIELD] * 3}
    current = []
    for nr, line in enumerate(open(path, encoding='ascii'), 1):
        w = line.split('#', 1)[0].split()
        if not w:
            continue
        k, a, where = w[0], w[1:], '%s:%d' % (path, nr)
        try:
            if k == 'description':
                d['description'] = line.split('#', 1)[0].strip()[len(k):].strip()
            elif k == 'version':
                d['version'] = (number(a[0], 0, 0xffff, where), number(a[1], 0, 0xffff, where))
            elif k in ('steps', 'bands'):
                d[k] = number(a[0], 1, STEPS if k == 'steps' else BANDS, where)
            elif k == 'block':
                b = open(os.path.join(os.path.dirname(path), a[1]), 'rb').read()
                if len(b) != BLOCK:
                    raise Error('%s: block %s is not 0xc000 bytes' % (where, a[0]))
                d['blocks'][a[0]] = b
            elif k == 'runtime-fields':
                if len(a) != 3:
                    raise Error('%s: runtime-fields needs three values' % where)
                d['fields'] = [NO_FIELD if x == '-' else number(x, 0, BLOCK - 2, where) for x in a]
            elif k == 'device':
                if a[0] != 'all' and a[0] not in DEVICES:
                    raise Error('%s: unknown device %s' % (where, a[0]))
                current = list(DEVICES) if a[0] == 'all' else [a[0]]
                for g in current:
                    d['devices'].setdefault(g, {'value': 0, 'analog': 0, 'ref': 0, 'packet': bytes(128), 'dl': {},
                                                'ana': {}})
            elif not current:
                raise Error('%s: %s before the first device statement' % (where, k))
            else:
                for g in current:
                    e = d['devices'][g]
                    if k == 'blocks':
                        e['blocks'] = a
                    elif k == 'device-value':
                        e['value'] = number(a[0], 0, 0xffff, where)
                    elif k == 'uplink':
                        e['ul'] = [NO_GAIN if x == '-' else number(x, -400, 400, where) for x in a]
                    elif k in ('downlink', 'analog-gain'):
                        limit = 400 if k == 'downlink' else 60
                        e['dl' if k == 'downlink' else 'ana'][number(a[0], 0, BANDS - 1, where)] = \
                            [number(x, -limit, limit, where) for x in a[1:]]
                    elif k == 'analog':
                        if a[0] not in ANALOG:
                            raise Error('%s: unknown analog output %s' % (where, a[0]))
                        e['analog'] = ANALOG[a[0]]
                    elif k == 'reference-delay':
                        e['ref'] = number(a[0], 0, 64, where)
                    elif k == 'packet':
                        p = bytes.fromhex(''.join(a))
                        if len(p) != 128:
                            raise Error('%s: packet has %d instead of 128 bytes' % (where, len(p)))
                        e['packet'] = p
                    else:
                        raise Error('%s: unknown statement %s' % (where, k))
        except (IndexError, ValueError) as x:
            raise Error('%s: %s incomplete (%s)' % (where, k, x))
    return d


def build(d):
    st, bd = d['steps'], d['bands']
    if st is None or bd is None:
        raise Error('steps and bands missing')
    t = d['description'].encode('ascii')
    if len(t) > 48 or any(c < 0x20 or c > 0x7e for c in t):
        raise Error('description: at most 48 printable ASCII characters')
    names = list(d['blocks'])
    fields = d['fields']
    used_fields = [f for f in fields if f != NO_FIELD]
    if used_fields and not names:
        raise Error('runtime-fields without blocks')
    if any(abs(a - b) < 2 for i, a in enumerate(used_fields) for b in used_fields[:i]):
        raise Error('runtime-fields overlap')
    for n in names:
        if any(d['blocks'][n][f:f + 2] != bytes(2) for f in used_fields):
            raise Error('block %s: run time fields not 0' % n)
    used = set()
    r = bytearray()
    for g in DEVICES:
        e = d['devices'].get(g)
        if not e or 'blocks' not in e or 'ul' not in e:
            raise Error('%s: blocks or uplink missing' % g)
        s = bytearray(RECORD)
        if e['blocks'] == ['-']:
            if any(e['packet']) or e['ref']:
                raise Error('%s: without block, packet and reference delay must be 0' % g)
            idx = [0xff] * st
        else:
            b = e['blocks'] * st if len(e['blocks']) == 1 else e['blocks']
            if len(b) != st or any(x not in d['blocks'] for x in b):
                raise Error('%s: blocks does not name a known block for every step' % g)
            idx = [names.index(x) for x in b]
            used.update(b)
            p = e['packet']
            if p[0x02] or any(p[0x18:0x1c]) or p[0x10] > 64:
                raise Error('%s: run time fields of the packet not 0' % g)
        if e['value'] and (e['blocks'] == ['-'] or fields[1] == NO_FIELD):
            raise Error('%s: device-value only with block and device field' % g)
        if len(e['ul']) != bd:
            raise Error('%s: uplink needs %d values' % (g, bd))
        struct.pack_into('<HBB', s, 0, e['value'], e['analog'], e['ref'])
        struct.pack_into('<%dh' % bd, s, 0x008, *e['ul'])
        s[0x040:0x040 + st] = bytes(idx)
        for b in range(bd):
            dl, ana = e['dl'].get(b), e['ana'].get(b, [0] * st)
            if dl is None or len(dl) != st or len(ana) != st:
                raise Error('%s: downlink/analog-gain of band %d needs %d values' % (g, b, st))
            struct.pack_into('<%dh' % st, s, 0x080 + 2 * b * STEPS, *dl)
            struct.pack_into('<%db' % st, s, 0x280 + b * STEPS, *ana)
        s[0x380:0x400] = e['packet']
        r += s
    if set(names) != used or len(names) > 255:
        raise Error('every block must be used (at most 255)')
    off_b = HEADER + len(r)
    h = bytearray(HEADER)
    h[0:8] = b'LSPRACHE'
    struct.pack_into('<HHI', h, 8, FORMAT, HEADER, off_b + len(names) * BLOCK)
    v, m = d['version']
    if v & ~m:
        raise Error('version: value has bits outside the mask')
    struct.pack_into('<HHBBBBIII', h, 0x14, v, m, len(DEVICES), st, bd, len(names), BLOCK, HEADER, off_b)
    h[0x28:0x28 + len(t)] = t
    struct.pack_into('<3H', h, 0x58, *fields)
    data = bytes(h) + bytes(r) + b''.join(d['blocks'][x] for x in names)
    return data[:0x10] + struct.pack('<I', zlib.crc32(data[0x14:]) & 0xffffffff) + data[0x14:]


def main():
    if len(sys.argv) != 3:
        print('usage: ccci-speech-params.py <description.txt> <output.bin>', file=sys.stderr)
        return 2
    try:
        data = build(parse(sys.argv[1]))
    except (Error, OSError, UnicodeError) as e:
        print('ERROR: %s' % e, file=sys.stderr)
        return 1
    with open(sys.argv[2], 'wb') as f:
        f.write(data)
    return 0


if __name__ == '__main__':
    sys.exit(main())
