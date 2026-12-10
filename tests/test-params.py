#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# test-params.py - checks the parameter file loader of ccci-speech and the tool that writes such files (no modem
# needed).
#
# Builds ccci-speech natively (gcc -Wall -Wextra -Werror, with --asan also with ASan/UBSan) unless --prog names a
# built program, and checks loader and tool (src/speech-params.c, tools/ccci-speech-params.py) against the format
# in the head of src/speech-params.h:
#   1. example file (data/parameters-example.txt): check, gains of all steps, no block, packet with application and
#      rate only
#   2. pattern file from the tool (random blocks and packets, run time fields at random offsets, own device values):
#      all blocks, packets (with and without echo reference, three ring positions), USIP images and gains byte for
#      byte as the format defines them; also a pattern file whose blocks have no build count
#   3. load errors: missing, truncated, corrupted file, wrong format version, values out of range; "check" exits
#      with status 1 and the reason, the service itself with status 78 (does not start)
#   4. with --params <file> (any parameter file): check, and every block in the USIP dumps under --dumps (files
#      usip.bin from "ccci-speech dump") byte for byte equal to what device, step and build count give at the
#      offsets the file names for the run time fields; guard patterns and ring offset
#
#   python3 -I tests/test-params.py [--prog <ccci-speech>] [--asan] [--params <file>] [--dumps <dir>]
import argparse
import glob
import hashlib
import os
import random
import struct
import subprocess
import sys
import tempfile
import zlib

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
SRC = os.path.join(REPO, 'src')
TOOL = os.path.join(REPO, 'tools', 'ccci-speech-params.py')
EXAMPLE_TXT = os.path.join(REPO, 'data', 'parameters-example.txt')
DEVICES = ('receiver', 'speaker', 'headset', 'headphones')     # order of the records
BLOCK, USIP, RING = 0xc000, 0x30000, 0x4000
HEADER, RECORD, FIELDS, NO_FIELD = 0x60, 0x400, 0x58, 0xffff
RATE_ENUM = 3
EXIT_PARAMS = 78

failures = 0


def ok(cond, text):
    global failures
    print('  [%s] %s' % ('ok' if cond else 'FAIL', text))
    if not cond:
        failures += 1
    return cond


def run(prog, path, *args, rc=0):
    r = subprocess.run([prog, '-x', path] + [str(a) for a in args], capture_output=True, text=True, timeout=60)
    if rc is not None and r.returncode != rc:
        raise RuntimeError('%s %s: status %d: %s' % (os.path.basename(prog), ' '.join(map(str, args)),
                                                     r.returncode, r.stderr.strip()))
    return r


def output(prog, path, tmp, *args):
    out = os.path.join(tmp, 'out.bin')
    run(prog, path, *(list(args) + [out]))
    return open(out, 'rb').read()


def tool(text, out):
    return subprocess.run([sys.executable, '-I', TOOL, text, out], capture_output=True, text=True, timeout=60)


def part1(prog, tmp):
    print('Example file:')
    example = os.path.join(tmp, 'example.bin')
    r = tool(EXAMPLE_TXT, example)
    if not ok(r.returncode == 0, 'ccci-speech-params.py %s %s' % (EXAMPLE_TXT, r.stderr.strip())):
        return None
    out = run(prog, example, 'check').stdout.strip()
    ok('41 steps, 1 bands, 0 blocks' in out and out.count('no (modem defaults)') == 4, out)
    lines = all(run(prog, example, 'gains', n, st, 0).stdout.split() == ['dl', str((st - 40) * 4), 'ul', '-']
                for n in DEVICES for st in range(41))
    d = open(example, 'rb').read()
    ok(struct.unpack_from('<4H', d, FIELDS) == (NO_FIELD,) * 3 + (0,), 'format 2, no run time fields without blocks')
    ok(lines, 'gains of all devices and steps: downlink -40..0 dB in 1 dB steps, no uplink, no analog gain')
    r = run(prog, example, 'block', 'receiver', 3, os.path.join(tmp, 'x'), rc=None)
    ok(r.returncode == 1 and 'no parameter block' in r.stderr, 'no block: %s' % r.stderr.strip())
    p = output(prog, example, tmp, '-i', '0xc000', '-e', 'packet', 'speaker')
    ok(p == bytes(2) + bytes([RATE_ENUM]) + bytes(125), 'packet without block: application (0) and rate only')
    return example


# ---- pattern file: random blocks and values, through the tool ----
class Pattern:
    def __init__(self, tmp, steps=8, bands=3, seed=1, no_count=False):
        z = random.Random(seed)
        self.steps, self.bands = steps, bands
        self.blocks = []
        # run time fields at random, non-overlapping offsets (one at the end of the block), own device values
        self.fields = [z.randrange(0, 0x5ffe), z.randrange(0x6000, BLOCK - 4) & ~1 | 1, BLOCK - 2]
        if no_count:
            self.fields[0] = None
        self.values = [z.randrange(1, 0x10000) for _ in DEVICES]
        text = ['description Pattern file of the test', 'version 0x3000 0xff00', 'steps %d' % steps,
                'bands %d' % bands,
                'runtime-fields ' + ' '.join('-' if f is None else hex(f) for f in self.fields)]
        for i in range(5):
            b = bytearray(z.randbytes(BLOCK))
            for f in self.fields:
                if f is not None:
                    b[f:f + 2] = bytes(2)
            self.blocks.append(bytes(b))
            open(os.path.join(tmp, 'b%d.bin' % i), 'wb').write(b)
            text.append('block b%d b%d.bin' % (i, i))
        self.records = {}
        for i, name in enumerate(DEVICES):
            s = {'analog': (1, 0, 0, 2)[i], 'ref': (0, 22, 0, 7)[i],
                 'block': [(i + st) % len(self.blocks) for st in range(steps)],
                 'dl': [[z.randint(-400, 400) for _ in range(steps)] for _ in range(bands)],
                 'ana': [[z.randint(-60, 60) for _ in range(steps)] for _ in range(bands)],
                 'ul': [z.randint(-400, 400) for _ in range(bands)]}
            if name == 'headset':
                s['ul'][1] = None
            p = bytearray(z.randbytes(128))
            p[0x02] = 0
            p[0x18:0x1c] = bytes(4)
            p[0x0a:0x0c] = struct.pack('<H', (0, 0, 6, 6)[i])
            p[0x10] = 0
            s['packet'] = bytes(p)
            self.records[name] = s
            text += ['device %s' % name, 'device-value %d' % self.values[i],
                     'analog %s' % ('none', 'receiver', 'headphones')[s['analog']],
                     'reference-delay %d' % s['ref'], 'blocks ' + ' '.join('b%d' % x for x in s['block']),
                     'uplink ' + ' '.join('-' if x is None else str(x) for x in s['ul']),
                     'packet ' + s['packet'].hex()]
            for b in range(bands):
                text.append('downlink %d %s' % (b, ' '.join(map(str, s['dl'][b]))))
                text.append('analog-gain %d %s' % (b, ' '.join(map(str, s['ana'][b]))))
        t = os.path.join(tmp, 'pattern.txt')
        open(t, 'w').write('\n'.join(text) + '\n')
        self.path = os.path.join(tmp, 'pattern.bin')
        r = tool(t, self.path)
        if r.returncode:
            raise RuntimeError('ccci-speech-params.py: %s' % r.stderr.strip())
        self.data = open(self.path, 'rb').read()

    def block(self, g, st, z):
        b = bytearray(self.blocks[self.records[g]['block'][st]])
        for f, v in zip(self.fields, (z & 0xff, self.values[DEVICES.index(g)], st)):
            if f is not None:
                struct.pack_into('<H', b, f, v)
        return bytes(b)

    def packet(self, g, index, echo):
        s = self.records[g]
        p = bytearray(s['packet'])
        p[0x02] = RATE_ENUM
        struct.pack_into('<I', p, 0x18, index)
        if echo:
            struct.pack_into('<H', p, 0x0a, 3)
            p[0x10] = s['ref']
        return bytes(p)

    def changed(self, change, crc=True):
        d = bytearray(self.data)
        change(d)
        if crc:
            d[0x10:0x14] = struct.pack('<I', zlib.crc32(bytes(d[0x14:])) & 0xffffffff)
        return bytes(d)


def usip_image(block, index):
    u = bytearray(USIP)
    u[0xc00:0xc20] = b'\x0a' * 32
    struct.pack_into('<II', u, 0xc20, 0xc28, RING)
    u[0x2ffe0:0x30000] = b'\x0a' * 32
    u[RING + index:RING + index + BLOCK] = block
    return bytes(u)


def part2(prog, tmp):
    print('Pattern file from ccci-speech-params.py:')
    m = Pattern(tmp)
    path = m.path
    out = run(prog, path, 'check').stdout.strip()
    ok('"Pattern file of the test"' in out and '8 steps, 3 bands, 5 blocks' in out and ' no' not in out, out)
    ok(struct.unpack_from('<3H', m.data, FIELDS) == tuple(m.fields), 'run time fields in the block at %s' %
       ' '.join(hex(f) for f in m.fields))
    for name in DEVICES:
        same = all(output(prog, path, tmp, '-z', z, 'block', name, st) == m.block(name, st, z)
                   for st in range(m.steps) for z in (0, 0x1ff))
        ok(same, 'block %-10s all steps, build count 0/0x1ff (run time fields at the offsets of the file)' % name)
        same = all(output(prog, path, tmp, '-i', hex(i), *(['-e'] if e else []), 'packet', name) ==
                   m.packet(name, i, e) for i in (0, 0xc000, 0x18000) for e in (0, 1))
        ok(same, 'packet %-10s ring 0/0xc000/0x18000, with/without echo reference' % name)
        s, lines = m.records[name], []
        for st in range(m.steps):
            for b in range(m.bands + 1):
                r = run(prog, path, 'gains', name, st, b if b < m.bands else 'NB').stdout.split()
                bb = b if b < m.bands else 0
                want = ['dl', str(s['dl'][bb][st]), 'ul', '-' if s['ul'][bb] is None else str(s['ul'][bb])]
                if s['analog'] == 1:
                    want += ['receiver-analog', str(s['ana'][bb][st])]
                lines.append(r == want)
        ok(all(lines), 'gains %-10s all steps and bands (analog gain only for the receiver amplifier)' % name)
    for name, st, i, z in (('speaker', 5, 0x18000, 3), ('receiver', 2, 0, 0), ('headphones', 7, 0x24000, 255)):
        c = output(prog, path, tmp, '-i', hex(i), '-z', z, 'usip', name, st)
        ok(c == usip_image(m.block(name, st, z), i if i < 0x24000 else 0),
           'USIP image %s step %d ring 0x%x' % (name, st, i))
    r = run(prog, path, 'block', 'receiver', 8, os.path.join(tmp, 'x'), rc=None)
    ok(r.returncode == 2, 'step out of range rejected (%s)' % r.stderr.strip())
    m2 = Pattern(tmp, seed=2, no_count=True)
    same = all(output(prog, m2.path, tmp, '-z', z, 'block', name, st) == m2.block(name, st, z)
               for name in DEVICES for st in (0, 7) for z in (0, 5))
    ok(same and struct.unpack_from('<H', m2.data, FIELDS)[0] == NO_FIELD,
       'pattern file without build count: blocks without count, device and step at their offsets')
    return m


def part3(prog, tmp, m, example_path):
    print('Load errors (check: status 1 with reason; service: status %d, does not start):' % EXIT_PARAMS)

    def put(off, fmt, v):
        return lambda d: struct.pack_into(fmt, d, off, v)

    r0, r2 = HEADER, HEADER + 2 * RECORD
    good = m.data
    example = open(example_path, 'rb').read()

    def ex(change):
        d = bytearray(example)
        change(d)
        d[0x10:0x14] = struct.pack('<I', zlib.crc32(bytes(d[0x14:])) & 0xffffffff)
        return bytes(d)

    cases = [
        ('missing', None, 'No such file'),
        ('empty', b'', 'size'),
        ('truncated', good[:-1], 'file size'),
        ('one byte more', good + b'\0', 'file size'),
        ('wrong magic', m.changed(put(0, '8s', b'LSPRACHX')), 'not a parameter file'),
        ('format version 1', m.changed(put(8, '<H', 1)), 'unknown format version 1'),
        ('format version 3', m.changed(put(8, '<H', 3)), 'unknown format version 3'),
        ('byte in a block changed', m.changed(lambda d: d.__setitem__(len(d) - 100, d[-100] ^ 1), False),
         'checksum'),
        ('checksum changed', m.changed(lambda d: d.__setitem__(0x10, d[0x10] ^ 0x80), False), 'checksum'),
        ('65 steps', m.changed(put(0x19, 'B', 65)), 'header'),
        ('5 bands', m.changed(put(0x1a, 'B', 5)), 'header'),
        ('block size', m.changed(put(0x1c, '<I', 0x8000)), 'header'),
        ('reserved header field', m.changed(put(0x5e, 'B', 1)), 'header'),
        ('run time field behind the block', m.changed(put(FIELDS, '<H', BLOCK - 1)), 'outside the block'),
        ('run time fields overlap', m.changed(put(FIELDS + 2, '<H', m.fields[0] + 1)), 'overlap'),
        ('version outside the mask', m.changed(put(0x14, '<H', 0x3001)), 'header'),
        ('description not printable', m.changed(put(0x2a, 'B', 0x07)), 'description'),

        ('block index out of range', m.changed(put(r0 + 0x40, 'B', 5)), 'block 5'),
        ('no block for one step only', m.changed(put(r0 + 0x40, 'B', 0xff)), 'for step 1'),
        ('downlink out of range', m.changed(put(r0 + 0x80, '<h', 401)), 'gain of band'),
        ('analog out of range', m.changed(put(r0 + 0x280, '<b', -61)), 'gain of band'),
        ('unused gain not 0', m.changed(put(r0 + 0x80 + 2 * 8, '<h', 1)), 'gain of band'),
        ('uplink out of range', m.changed(put(r0 + 0x08, '<h', -401)), 'uplink'),
        ('delay out of range', m.changed(put(r0 + 3, 'B', 65)), 'delay'),
        ('ring position in the packet', m.changed(put(r2 + 0x380 + 0x18, 'B', 1)), 'packet'),
        ('build count in a block', m.changed(put(HEADER + 4 * RECORD + m.fields[0], 'B', 1)), 'build count not 0'),
        ('step in the last block', m.changed(put(len(m.data) - 1, 'B', 1)), 'step not 0'),
        ('example: run time field without blocks', ex(put(FIELDS + 2, '<H', 0x100)), 'outside the block'),
        ('example: device value without block', ex(put(r0 + RECORD, '<H', 2)), 'device value'),
        ('example: packet without block not 0', ex(put(r2 + 0x380 + 0x40, 'B', 1)), 'packet'),
        ('example: 42 steps', ex(put(0x19, 'B', 42)), 'step 41'),
    ]
    for name, d, reason in cases:
        path = os.path.join(tmp, 'broken.bin')
        if os.path.exists(path):
            os.unlink(path)
        if d is not None:
            open(path, 'wb').write(d)
        r = run(prog, path, 'check', rc=None)
        d2 = run(prog, path, rc=None)
        ok(r.returncode == 1 and reason in r.stderr and d2.returncode == EXIT_PARAMS and path in d2.stderr and
           'does not start' in d2.stderr,
           '%-40s check %d, service %d: %s' % (name, r.returncode, d2.returncode,
                                               r.stderr.strip().split(': ', 1)[-1]))


def part4(prog, tmp, path, root):
    print('Parameter file %s:' % path)
    out = run(prog, path, 'check').stdout.strip()
    ok(True, out)
    steps = int(out.split(' steps')[0].rsplit(' ', 1)[1])
    p = open(path, 'rb').read()
    fields = struct.unpack_from('<3H', p, FIELDS)
    names = {struct.unpack_from('<H', p, HEADER + i * RECORD)[0]: n for i, n in enumerate(DEVICES)
             if p[HEADER + i * RECORD + 0x40] != 0xff}
    if NO_FIELD in fields:
        print('file without all three run time fields: no comparison with dumps')
        return
    ok(True, 'run time fields in the block (count, device, step) at %s' % ' '.join(hex(f) for f in fields))
    if not os.path.isdir(root or ''):
        print('no dumps: no comparison')
        return
    print('USIP dumps: %s' % root)
    seen, n = set(), 0
    for f in sorted(glob.glob(os.path.join(root, '**', 'usip.bin'), recursive=True)):
        d = open(f, 'rb').read()
        h = hashlib.sha256(d).hexdigest()
        if h in seen or len(d) < USIP:
            continue
        seen.add(h)
        rel = os.path.relpath(f, root)
        ok(d[0xc00:0xc20] == b'\x0a' * 32 and d[0x2ffe0:0x30000] == b'\x0a' * 32 and
           struct.unpack_from('<II', d, 0xc20) == (0xc28, RING), '%s: guard patterns and ring offset' % rel)
        for idx in (0, 0xc000, 0x18000):
            blk = d[RING + idx:RING + idx + BLOCK]
            z, g, st = (struct.unpack_from('<H', blk, f)[0] for f in fields)
            if g not in names or st >= steps or z > 0xff:
                # no block of this service at this ring position (empty or old contents)
                print('  [--] %s ring 0x%05x: no block (header %04x %04x %04x)' % (rel, idx, z, g, st))
                continue
            c = output(prog, path, tmp, '-z', z, 'block', names[g], st)
            diff = [i for i in range(BLOCK) if c[i] != blk[i]]
            ok(not diff, '%s ring 0x%05x: %s step %d (count %d) %s' % (rel, idx, names[g], st, z,
               'equal' if not diff else '%d bytes differ from 0x%x' % (len(diff), diff[0])))
            n += 1
    ok(n > 0, '%d blocks from dumps compared' % n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--prog', help='built ccci-speech to test (default: build it here)')
    ap.add_argument('--asan', action='store_true', help='also build and test with ASan/UBSan')
    ap.add_argument('--params', help='a parameter file to check (part 4)')
    ap.add_argument('--dumps', help='folder with USIP dumps usip.bin (part 4, optional)')
    a = ap.parse_args()
    builds = [] if a.prog else [('native', ['-O2'])]
    if a.asan:
        builds.append(('ASan/UBSan', ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                                      '-fno-omit-frame-pointer']))
    with tempfile.TemporaryDirectory() as tmp:
        progs = [('given', os.path.abspath(a.prog))] if a.prog else []
        for name, flags in builds:
            prog = os.path.join(tmp, 'ccci-speech-' + name.split('/')[0].lower())
            r = subprocess.run(['gcc'] + flags + ['-Wall', '-Wextra', '-Werror', '-o', prog,
                                os.path.join(SRC, 'ccci-speech.c'), os.path.join(SRC, 'speech-params.c')],
                               capture_output=True, text=True)
            print('Build %s:' % name)
            if not ok(r.returncode == 0, 'gcc -Wall -Wextra -Werror%s' % ('' if not r.stderr else ': ' + r.stderr)):
                return 1
            progs.append((name, prog))
        for name, prog in progs:
            print('Program %s (%s):' % (name, prog))
            try:
                example = part1(prog, tmp)
                m = part2(prog, tmp)
                if example:
                    part3(prog, tmp, m, example)
                if a.params:
                    part4(prog, tmp, a.params, a.dumps)
            except RuntimeError as e:
                ok(False, str(e))
    print('TEST %s' % ('PASSED' if not failures else 'FAILED (%d failures)' % failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
