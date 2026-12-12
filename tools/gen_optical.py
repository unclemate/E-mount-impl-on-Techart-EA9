#!/usr/bin/env python3
"""Generate a message 0x3B optical file (LF) for a given focal length and exit pupil.

Same layout and size (296 bytes) as optical_file[] in src/optical_file.c, which
is the Yongnuo 50 DF file trimmed to one aperture (tools/mk_optical.py): one
zoom point, 8 focus points, aperture 0 plus the end marker, two focus rows
(index 0 = closest, index 7 = infinity) per block.  Only the values change:

  focus axis   index 7 = 0x700 (infinity); indices 0..6 at extensions
               4.5 mm * (7-i)/7, so index 0 is the closest focus at full
               extension.  Distance u = f*(f+x)/x and the code
               384 + 64*log2(u m) are computed exactly as src/focus_dist.c
               does, so the axis lines up with what the adapter reports.
               Extension steps are equal, so the body's index-linear fill of
               indices 1..6 reproduces type 0 exactly.
  type 0       all six columns: infinity row = XPD * 15, closest row =
               (XPD + 4.5) * 15 (XPD in mm; i.e. 0.1 mm units x 1.5).
  type 1       column 0 = f/1.8 (= LC[3]); column 5 = f/1.8 * (6 - 0.06*f),
               with f clamped to 30..70 mm for this formula only; columns 1..4 follow the shape of
               the Yongnuo 50 DF infinity row, in counts (256 per stop).
               No bellows factor: closest row = infinity row.
  type 2       same, scaled so its rise keeps the Yongnuo ratio to type 1.
  end-marker   aperture 2645: type 0 as above, type 1/2 the Yongnuo values.
  LC           [1, 848, 1008, LC3, 3195, 0]: LC[3] = f/1.8, the rest Yongnuo
               (meaning UNKNOWN, msg_0x3B.md 1.5).
  check word   XOR of every u32 LE word before it.

    gen_optical.py --focal 50 --xpd 48.3              table + C array
    gen_optical.py --focal 50                         XPD chosen by auto_xpd()
    gen_optical.py --focal 35 --xpd 34 --bin out.bin
    gen_optical.py --focal 50 --xpd 48.3 --name optical_file_50 > f50.inc
    gen_optical.py --focal 50 --xpd 48.3 --write src/optical_file.c
    gen_optical.py --selftest

TYPE0_OVERRIDE pins hardware-calibrated exit-pupil values per focal:
the 35 mm swept to 650 counts (~40.6 mm) on an A7M3, three independent
rounds agreeing, so its rows are generated from 650 rather than the
auto_xpd guess.

--table writes the whole 28-preset lens table (src/lens_table.c).
"""
import argparse
import math
import re
import struct
import sys

TRAVEL_UM = 4500                 # src/focus_dist.h FOCUS_TRAVEL_UM
NF = 8
INF = 0x700
AP_END = 2645
def lc3_for(fnum):
    """Type 1 column 0's effective aperture, on the 512-per-stop scale."""
    return round(512 * math.log2(fnum))


LC3 = lc3_for(1.8)                           # 434 = f/1.8
LC_REST = (1, 848, 1008, None, 3195, 0)
MODEL = 0x9140
VERSION = 0x0b

# Yongnuo 50 DF, aperture 0, infinity row (what the adapter has been sending).
YN_T1 = (382, 440, 528, 645, 803, 1008)
YN_T2 = (382, 384, 397, 426, 473, 541)
YN_END_T1 = ((2646,) * 6, (2572,) * 6)       # (closest, infinity) rows
YN_END_T2 = YN_END_T1
SHAPE1 = [(v - YN_T1[0]) / (YN_T1[5] - YN_T1[0]) for v in YN_T1]
SHAPE2 = [(v - YN_T2[0]) / (YN_T1[5] - YN_T1[0]) for v in YN_T2]


def log2_q6(x):
    """src/focus_dist.c focus_log2_q6, bit for bit."""
    if x == 0:
        return 0
    e = x.bit_length() - 1
    m = x << (14 - e) if e <= 14 else x >> (e - 14)
    frac = 0
    for _ in range(7):
        m = (m * m) >> 14
        frac <<= 1
        if m >= (2 << 14):
            m >>= 1
            frac |= 1
    return ((e << 7) + frac + 1) >> 1


def dist_code(x_um, focal_mm10):
    """src/focus_dist.c focus_distance_code, from an extension in um."""
    if x_um == 0:
        return INF
    f_mm, f_um = focal_mm10 // 10, focal_mm10 * 100
    d_mm = f_mm * (f_um + x_um) // x_um
    code = 384 + log2_q6(d_mm) - 638
    return min(max(code, 0), INF)


def focus_axis(focal_mm10):
    xs = [(TRAVEL_UM * (NF - 1 - i) + (NF - 1) // 2) // (NF - 1) for i in range(NF)]
    return [dist_code(x, focal_mm10) for x in xs], xs


VIG_MIN, VIG_MAX = 30, 70       # the edge formula's focal range; clamped outside it
# The updater's drop-down, mm: 20 to 80 in 2.5 mm steps (OpticalFile.XpdChoices,
# kept there in 0.1 mm).
XPD_CHOICES = tuple(20 + 2.5 * i for i in range(25))


def auto_xpd(focal):
    """The exit pupil the updater preselects for a focal length."""
    for limit, xpd in ((30, 30), (35, 35), (40, 40), (50, 45), (60, 50)):
        if focal <= limit:
            return xpd
    return 60


# The focal lengths of the 27 lens presets, one per selectable third stop
# from f/1.4 to f/28.  The rule the user follows: set the camera's aperture
# to focal / 10, on the nearest third stop.  f/32 (0x1A00) is not a preset:
# it is the exit-pupil calibration entry gesture (src/lens_cal.h).
LENS_FOCALS = (14, 15, 18, 21, 24, 25, 28, 32, 35, 40, 45, 50, 56, 60, 75, 85,
               90, 100, 105, 135, 140, 160, 180, 200, 220, 250, 280)

# Focals whose dial stop is NOT the nearest third stop of focal / 10: the
# dial only offers the standard third-stop series, and these common M
# focal lengths claim a stop whose x10 neighbour does not exist as a lens.
# Values are the dial's f-number (f/7.1 serves the 75 mm, and so on).
STOP_OVERRIDE = {15: 1.6, 21: 2.0, 24: 2.2, 60: 6.3, 75: 7.1, 85: 8.0, 105: 11.0, 135: 13.0}

# Hardware-calibrated type 0 values, overriding auto_xpd for these focals.
TYPE0_OVERRIDE = {35: 650}


def select_av(dial_f):
    """The camera's dial code (u16, 256 x AV + 4096) for a dial f-number (the
    third stop a preset is bound to: focal / 10, or STOP_OVERRIDE's stop).
    Third stops sit at AV = n/3, so av = 4096 + (256*n)/3 truncated, with
    n = round(6*log2(F)).  This reproduces every code a body was logged
    sending (f/2.8 = 0x1300 through f/6.3 = 0x1555, the old AP_SEL), and
    f/2.5 = 0x12AA falls out of the truncation -- the rounding variant would
    give 0x12AB, which no body sends.  Below f/2.5 no body has been logged;
    those codes are the same series continued, confirmed only on hardware
    (spec: Review Focus 1)."""
    n = round(6 * math.log2(dial_f))
    return 4096 + (256 * n) // 3


def rows(focal, xpd, lc3=LC3):
    if focal in TYPE0_OVERRIDE:
        # hardware-calibrated exit pupil: the value replaces xpd*15, and
        # the closest row keeps the generated 4.5 mm extension gap
        # (x 15), exactly what optical_patch writes at run time.
        t0_inf = [TYPE0_OVERRIDE[focal]] * 6
        t0_near = [TYPE0_OVERRIDE[focal] + 67] * 6
    else:
        t0_inf = [round(xpd * 15)] * 6
        t0_near = [round((xpd + TRAVEL_UM / 1000) * 15)] * 6
    k = 6 - 0.06 * min(max(focal, VIG_MIN), VIG_MAX)
    rise = 512 * math.log2(k)
    t1 = [round(lc3 + rise * s) for s in SHAPE1]
    t2 = [round(lc3 + rise * s) for s in SHAPE2]
    return t0_near, t0_inf, t1, t2, k


def build(focal, xpd, lc3=LC3):
    fm10 = round(focal * 10)
    axis, _ = focus_axis(fm10)
    t0n, t0i, t1, t2, _ = rows(focal, xpd, lc3)

    def block(near, inf):
        return struct.pack('<5H', 1, 2, 0, 0, NF - 1) + struct.pack('<12H', *near, *inf)

    ed = struct.pack('<4H', 6, 1, NF, 2)
    ed += block(t0n, t0i) + block(t1, t1) + block(t2, t2)
    ed += block(t0n, t0i) + block(*YN_END_T1) + block(*YN_END_T2)
    cs = struct.pack('<4H', 1, NF, 2, 0) + struct.pack('<%dH' % NF, *axis) + struct.pack('<2H', 0, AP_END)
    lc = struct.pack('<6H', *(lc3 if v is None else v for v in LC_REST))
    body = b''.join(t + struct.pack('<HI', 8, len(d)) + d
                    for t, d in ((b'ED', ed), (b'CS', cs), (b'LC', lc)))
    f = b'LF' + struct.pack('<HIII', 16, len(body) + 4, VERSION, MODEL) + body
    return f + struct.pack('<I', check_word(f))


def check_word(b):
    x = 0
    for w in struct.unpack('<%dI' % (len(b) // 4), b):
        x ^= w
    return x


def c_array(f):
    return '\n'.join('\t/* +0x%03x */ %s,' % (i, ', '.join('0x%02x' % b for b in f[i:i + 12]))
                     for i in range(0, len(f), 12))


def show(focal, xpd):
    fm10 = round(focal * 10)
    axis, xs = focus_axis(fm10)
    t0n, t0i, t1, t2, k = rows(focal, xpd)
    print('focal %.1f mm, XPD %.1f mm (closest %.1f mm)' % (focal, xpd, xpd + TRAVEL_UM / 1000))
    print('focus axis (index: extension -> code = distance):')
    for i, (x, c) in enumerate(zip(xs, axis)):
        d = 'inf' if c >= INF else '%.3f m' % 2 ** ((c - 384) / 64)
        print('  %d: %5.3f mm -> %4d = %s' % (i, x / 1000, c, d))
    print('type 0  closest %s\n        inf     %s' % (t0n, t0i))
    print('type 1  %s   f/%.2f -> f/%.2f (x%.2f)' % (t1, 2 ** (t1[0] / 512), 2 ** (t1[5] / 512), k))
    print('type 2  %s' % t2)
    print('LC[3] %d = f/%.3f' % (LC3, 2 ** (LC3 / 512)))


def write_table(prefix, fnum):
    """--table --write PREFIX: emit PREFIX.h and PREFIX.c, the 28 focal-coded
    presets src/lens_cfg.c serves.  The dial code, the focal and the name
    travel with each optical file so the firmware keeps them in step."""
    h = ['/* lens_table.h -- the %d focal-coded lens presets.' % len(LENS_FOCALS),
         ' * GENERATED by tools/gen_optical.py --table; do not edit.',
         ' *',
         ' * The camera\'s aperture dial selects the entry whose code is the',
         ' * third stop nearest focal / 10: set f/5.0 for the 50 mm, f/2.8 for',
         ' * the 28 mm.  Every code on the dial from f/1.4 to f/32 picks an',
         ' * entry -- the dial is a selector, not an exposure control.',
         ' * Generated from src/optical_file.c\'s layout, one build(focal,',
         ' * auto_xpd(focal)) per entry. */',
         '#ifndef LENS_TABLE_H', '#define LENS_TABLE_H', '',
         '#include <stdint.h>', '',
         '#define LENS_TABLE_N %du' % len(LENS_FOCALS), '',
         'struct lens_entry {',
         '\tuint16_t select_av;  /* the 0x1B aperture value that selects it */',
         '\tuint16_t focal_mm;',
         '\tchar     name[64];   /* NUL-padded, as 0x3F pl[1..63] wants */',
         '\tuint8_t  optical[296];  /* OPTICAL_FILE_LEN, message 0x3B */',
         '};', '',
         'extern const struct lens_entry lens_table[LENS_TABLE_N];', '',
         '#endif /* LENS_TABLE_H */']
    open(prefix + '.h', 'w').write('\n'.join(h) + '\n')

    seen_av = set()
    c = ['/* lens_table.c -- the %d focal-coded lens presets.' % len(LENS_FOCALS),
         ' * GENERATED by tools/gen_optical.py --table; do not edit. */',
         '#include "lens_table.h"', '',
         'const struct lens_entry lens_table[LENS_TABLE_N] = {']
    for fl in LENS_FOCALS:
        dial = STOP_OVERRIDE.get(fl, fl / 10)
        av = select_av(dial)
        # The code must equal this focal's assigned dial stop (the nearest
        # third stop of focal / 10, or STOP_OVERRIDE): fail generation on a
        # mismatch, or the dial would pick a neighbour.
        f_code = 2 ** ((av - 4096) / 512)
        assert abs(math.log2(f_code / dial)) <= 1 / 6, (fl, hex(av))
        assert av not in seen_av, (fl, hex(av), seen_av)
        seen_av.add(av)
        f = build(fl, auto_xpd(fl), lc3_for(fnum))
        # no compiled-in name: an unset lens reports an empty 0x3F name
        # until the host writes one into the NAM2 table
        c.append('\t{ 0x%04Xu, %du, "", {' % (av, fl))
        c.append(c_array(f))
        c.append('\t} },')
    c.append('};')
    open(prefix + '.c', 'w').write('\n'.join(c) + '\n')


def current_file():
    import os
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'optical_file.c')
    s = open(p).read().split('optical_file[OPTICAL_FILE_LEN] = {')[1].split('};')[0]
    s = re.sub(r'/\*.*?\*/', '', s)
    return bytes(int(x, 16) for x in re.findall(r'0x[0-9a-fA-F]{2}', s))


def selftest():
    import os
    old = current_file()
    new = build(50, 48.3)
    assert len(new) == len(old) == 296, (len(new), len(old))
    # Layout: every byte that is not a value (axis, row, LC[3], check word) must match.
    vals = set()
    def mark(o, n):
        vals.update(range(o, o + 2 * n))
    p = 16 + 8 + 8
    for _ in range(6):
        mark(p + 10, 12); p += 34
    p += 8 + 8; mark(p, NF); p += 2 * NF + 4
    p += 8; mark(p + 6, 1)
    vals.update(range(len(old) - 4, len(old)))
    bad = [i for i in range(len(old)) if i not in vals and old[i] != new[i]]
    assert not bad, 'layout differs at %s' % bad
    assert check_word(new[:-4]) == struct.unpack_from('<I', new, len(new) - 4)[0]
    assert check_word(old[:-4]) == struct.unpack_from('<I', old, len(old) - 4)[0]
    # The distance code must equal the C implementation's for spot values.
    assert dist_code(4500, 500) == 384 + log2_q6(50 * 54500 // 4500) - 638
    # The selection codes: every value a body was logged sending, plus the
    # two ends.  Truncation, not rounding -- f/2.5 must come out 0x12AA.
    for f, av in ((1.4, 0x1100), (1.6, 0x1155), (1.8, 0x11AA), (2.0, 0x1200),
                  (2.2, 0x1255), (2.5, 0x12AA), (2.8, 0x1300), (3.2, 0x1355),
                  (3.5, 0x13AA), (4.0, 0x1400), (4.5, 0x1455), (5.0, 0x14AA),
                  (5.6, 0x1500), (6.3, 0x1555), (32.0, 0x1A00)):
        assert select_av(f) == av, (f, hex(select_av(f)))
    avs = [select_av(STOP_OVERRIDE.get(f, f / 10)) for f in LENS_FOCALS]
    assert all(a < b for a, b in zip(avs, avs[1:])), 'codes not increasing'
    # The rule the user follows: the code is the focal's assigned stop.
    for f, a in zip(LENS_FOCALS, avs):
        stop = STOP_OVERRIDE.get(f, f / 10)
        f_code = 2 ** ((a - 4096) / 512)
        assert abs(math.log2(f_code / stop)) <= 1 / 6, (f, hex(a))
    # the calibrated 35 mm preset: its rows are the sweep's winner
    f35 = build(35, auto_xpd(35))
    i = f35.find(struct.pack('<12H', *((717,) * 6 + (650,) * 6)))
    assert i == 42, i   # ED data 26 + header 8 + block pre 10 - 2: the file
    # interleaves a per-row lead word pair, measured, not derived
    near = struct.unpack_from('<6H', f35, i)
    inf = struct.unpack_from('<6H', f35, i + 12)
    assert near == (717,) * 6 and inf == (650,) * 6, (near, inf)
    print('selftest OK: 296 bytes, layout identical to src/optical_file.c, check word valid')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--focal', type=float, help='focal length, mm')
    ap.add_argument('--xpd', type=float, help='exit pupil distance from the sensor at infinity, mm '
                    '(default: auto_xpd)')
    ap.add_argument('--table', action='store_true',
                    help='write the 28 lens presets to --write PREFIX.h/.c')
    ap.add_argument('--fnumber', type=float, default=1.8,
                    help='effective aperture that type 1 column 0 declares '
                         '(A/B experiment against the hunting signature)')
    ap.add_argument('--bin', help='write the raw file here')
    ap.add_argument('--name', help='print a complete C array definition with this name')
    ap.add_argument('--write', metavar='OPTICAL_FILE_C', help='replace optical_file[] in this source')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        selftest()
        return
    if a.table:
        if not a.write:
            ap.error('--table needs --write PREFIX')
        write_table(a.write, a.fnumber)
        return
    if a.focal is None:
        ap.error('--focal is required')
    if a.xpd is None:
        a.xpd = auto_xpd(a.focal)
    f = build(a.focal, a.xpd)
    if a.bin:
        open(a.bin, 'wb').write(f)
    if a.write:
        src = open(a.write).read()
        src, n = re.subn(r'(const uint8_t optical_file\[OPTICAL_FILE_LEN\] = \{\n).*?(\n\};)',
                         lambda m: m.group(1) + c_array(f) + m.group(2), src, count=1, flags=re.S)
        assert n == 1
        open(a.write, 'w').write(src)
    if a.name:
        print('/* gen_optical.py --focal %g --xpd %g */' % (a.focal, a.xpd))
        print('const uint8_t %s[%d] = {\n%s\n};' % (a.name, len(f), c_array(f)))
    elif not (a.bin or a.write):
        show(a.focal, a.xpd)
        print('%d bytes, check word %08x' % (len(f), check_word(f[:-4])))
        print(c_array(f))
    else:
        show(a.focal, a.xpd)


if __name__ == '__main__':
    main()
