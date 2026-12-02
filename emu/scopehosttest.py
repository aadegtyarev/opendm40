#!/usr/bin/env python3
"""opendm40 scope host commands in the emulator: TIMebase:OFFSet (running:
the trigger position; stopped: a pan of the stored record) against the
scope input model's sine, read back through WAV:PREamble? / WAV:DATA?; the
CUR tab's cursors (CURSor:*) against the screen (DBG:LCD?).

  cd firmware && ./build.sh --dev
  emu/scopehosttest.py --app firmware/dm40_opendm40_v<version>-dev.bin \\
      [--base FLASH.bin --otp OTP.BIN --uid UID.BIN --disk DISK.bin]

Checks (USBTMC over USB/IP; the input a 1 kHz sine, 1 Vpp, the trigger on
0 V rising, Auto, 1 ms/div = 25 us per engine column):
  * running: TIM:OFFS? 0 at the start; TIM:OFFS 1.25 ms puts the trigger
    point on engine column 150 (the screen preamble's xorig -3.75 ms, and
    the sine's rising crossing nearest t = 0 in the screen data within 1.5
    columns of it, where it is not without the offset: 1.25 ms is not a
    whole period); a value snaps to the nearest column (1.26 ms -> 1.25,
    1.265 -> 1.275); +-1 s clamp to the screen's edges (+-5 ms); a timebase
    change keeps the trigger's column (the offset scales with it);
  * stopped (DIGitize): TIM:OFFS? 0; TIM:OFFS 2.25 ms pans the record (the
    query, the screen preamble's xorig and the crossing at t = 0 in the
    re-rendered screen agree); +-1 s stop at the record's ends (its
    preamble: the screen centre 5 div inside them); zoomed out past the
    record (2 ms/div) TIM:OFFS 1.5 ms and -2 ms the same way; the record
    itself is not changed (its preamble before / after); RUN: the trigger
    position is where it was;
  * untriggered (the level above the sine): DIGitize with the trigger
    position at 1.25 ms keeps the screen's axis (TIM:OFFS? 1.25 ms: time
    zero under the T marker); TIM:OFFS 1 ms, -2 ms, 1 ms again: the same
    window as the first time (preamble and data), the record's time zero
    not moved;
  * roll (200 ms/div): TIM:OFFS is "Settings conflict" running; STOP keeps
    the screen's axis (xorig -1 s, TIM:OFFS? 0), TIM:OFFS 0 changes
    nothing, TIM:OFFS -0.5 s pans, the record's preamble stays;
  * cursors (running, 1 ms/div: 39 graph columns a division, 0.2 V/div:
    141 / 4 rows a division): CURSor:MODE? OFF and TYPE? TIME at the
    start; CAX 1 ms turns the time cursors on (MODE? MAN, TYPE? TIME) on
    graph column 234 (CAX? 1 ms); CBX -2 ms; XDELta? -3 ms, IXDELta? 333 Hz;
    snapping to columns (1.01 ms -> column 234, 1.02 ms -> 235), the graph's
    edges (columns 1 / 389 in, 0 / 390 "Data out of range", nothing
    changed); the screen shows the two lines at x 118 / 235 (pixels that
    turn C_FRAME grey against a capture with the cursors off) and nothing
    else; a cursor keeps its column over TIM:OFFS / TIM:SCAL (the values
    follow the axis); CAY 0.5 V / CBY -0.3 V: the amplitude cursors alone
    (TYPE? AMPL) on the nearest rows, YDELta? -0.8 V, the lines at those
    rows on the screen, 0.8 V "Data out of range"; TYPE TIME / MODE OFF /
    MODE MAN as the CUR tab (MODE MAN keeps the amplitude cursors);
    CAX = CBX: IXDELta? 9.91E37; stopped, after a pan, CAX? = TIM:OFFS? +
    (234 - 195) columns and a set snaps on the shown window's axis.
  With --shots DIR: PNG screenshots of the cursor steps.
The comparator trigger is switched off (DBG:HWTRIG:ENABLE 0, as wavtest.py).
Exit status 0 = all passed.
"""
import argparse
import os
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--app', required=True, help='opendm40 developer image / ELF')
ap.add_argument('--port', type=int, default=24150, help='USB/IP port (default 24150)')
ap.add_argument('--mips', default='200')
for o in ('--base', '--otp', '--uid', '--disk'):
    ap.add_argument(o, help='passed to run.py')
ap.add_argument('--shots', help='directory for PNG screenshots of the cursor steps')
A = ap.parse_args()
os.environ['USBIP_PORT'] = str(A.port)
sys.path.insert(0, HERE)
import usbip_client as uc  # noqa: E402

HZ, VPP = 1000.0, 1.0
FAIL = []


def check(ok, what):
    print('  %s %s' % ('ok  ' if ok else 'FAIL', what), flush=True)
    if not ok:
        FAIL.append(what)


if uc.port_busy(A.port):
    sys.exit('scopehosttest: port %d is in use (another emulator?)' % A.port)
tag = 'scopehost-%d' % A.port
cmd = [sys.executable, os.path.join(HERE, 'run.py'), 'fwrs', '--mips', A.mips, '--app', A.app,
       '--usbip', '0.01', '--usbip-port', str(A.port), '--run-for', '3000',
       '--name', tag, '--log', os.path.join(HERE, 'out', tag + '.log'),
       '--scope', 'sine,%g,%g' % (HZ, VPP)]
for o in ('base', 'otp', 'uid', 'disk'):
    if getattr(A, o):
        cmd += ['--' + o, getattr(A, o)]
emu = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)


def block(b):
    """#<d><len><data>'\\n' -> data."""
    assert b[:1] == b'#', b[:16]
    d = int(b[1:2])
    n = int(b[2:2 + d]) if d else 0
    data = b[2 + d:]
    assert len(data) == n + 1 and data[-1:] == b'\n', (len(data), n, data[-4:])
    return data[:n]


class T:
    def __init__(self, u):
        self.u = u

    def w(self, line):
        self.u.write(line)

    def qraw(self, line, maxlen=4096, timeout=20):
        self.u.write(line)
        return self.u.read(maxlen=maxlen, timeout=timeout)

    def q(self, line):
        return self.qraw(line).decode(errors='replace').strip()

    def f(self, line):
        return float(self.q(line))

    def err(self):
        return self.q('SYST:ERR?')

    def vtime(self):
        return int(self.q('DBG:PING?').split(',')[0]) / 1000.0

    def until(self, dt):
        """`dt` seconds of device time."""
        v = self.vtime()
        while self.vtime() < v + dt:
            time.sleep(0.05)

    def wait_stop(self, s=10, wall=180):
        t0, v0 = time.time(), self.vtime()
        while time.time() - t0 < wall and self.vtime() - v0 < s:
            if self.q('TRIG:STAT?') == 'STOP':
                return True
            time.sleep(0.2)
        return False


def connect():
    for _ in range(150):
        try:
            return T(uc.Usbtmc(uc.Dev('1-0')))
        except Exception:
            time.sleep(2)
    sys.exit('scopehosttest: no USB/IP device on port %d' % A.port)


def pre(t):
    f = t.q('WAV:PRE?').split(',')
    assert len(f) == 10, f
    return dict(fmt=int(f[0]), type=int(f[1]), n=int(f[2]), xinc=float(f[4]), xorig=float(f[5]),
                yinc=float(f[7]), yorig=float(f[8]), yref=float(f[9]))


def screen(t):
    """The screen (SCReen, BYTE): its preamble and volts per column."""
    p = pre(t)
    d = block(t.qraw('WAV:DATA?'))
    return p, [(c - p['yref']) * p['yinc'] + p['yorig'] for c in d]


def rising(v, mid=0.0, hyst=0.1):
    """Rising crossings of `mid` (fractional indices, interpolated)."""
    out, armed = [], False
    for i, x in enumerate(v):
        if x < mid - hyst:
            armed = True
        elif armed and x >= mid and i > 0:
            a = v[i - 1]
            out.append(i - 1 + ((mid - a) / (x - a) if x != a else 0))
            armed = False
    return out


def cross0(p, v):
    """Time (s) of the sine's rising crossing nearest t = 0 on the
    preamble's axis (None: no crossing)."""
    ts = [i * p['xinc'] + p['xorig'] for i in rising(v)]
    return min(ts, key=abs) if ts else None


def pan_check(t, what, off, col, cross=True):
    """Stopped: TIM:OFFS `off` read back, the screen preamble centred on it
    and (`cross`) the sine's crossing at t = 0 in the re-rendered screen."""
    t.w('TIM:OFFS %r' % off)
    q = t.f('TIM:OFFS?')
    t.until(0.5)
    p, v = screen(t)
    check(abs(q - off) < col / 100 and abs(p['xorig'] + 200 * p['xinc'] - q) < col / 100,
          '%s: TIM:OFFS %g ms -> %r, screen xorig %r, centre = TIM:OFFS?' % (what, off * 1e3, q, p['xorig']))
    if cross:
        c = cross0(p, v)
        check(c is not None and abs(c) < 1.5 * p['xinc'], '%s, at %g ms: the crossing nearest t = 0 at %s us' % (what, off * 1e3, c and round(c * 1e6, 1)))
    return p, v


def rec_pre(t):
    """The stored record's preamble (MAXimum, WORD); back to SCReen, BYTE."""
    t.w('WAV:POIN MAX')
    t.w('WAV:FORM WORD')
    r = pre(t)
    t.w('WAV:POIN SCR')
    t.w('WAV:FORM BYTE')
    return r


C_FRAME = (0xA8, 0xA8, 0xA8)  # scope_ui C_FRAME 0xad55 as DBG:LCD? decodes it


def lcd(t, y0=0, h=320, x0=0, w=480):
    """Panel rows as RGB rows (lcd.rs read_span's decode, as
    chartreltest.py): px[y - y0][x - x0]."""
    px = []
    for y in range(y0, y0 + h, 4):
        rows = min(4, y0 + h - y)
        n = (w * rows * 3 + 1) // 2 + 1
        d = block(t.qraw('DBG:LCD? %d,%d,%d,%d,%d' % (x0, y, w, rows, n)))
        bs = bytearray()
        for i in range(2, len(d) - 1, 2):
            v = d[i] | d[i + 1] << 8
            bs += bytes([v >> 8, v & 0xFF])
        for r in range(rows):
            px.append([(bs[3 * (r * w + i)] & 0xF8, bs[3 * (r * w + i) + 1] & 0xFC, bs[3 * (r * w + i) + 2] & 0xF8)
                       for i in range(w)])
    return px


def shot(px, name):
    if not A.shots:
        return
    from PIL import Image
    os.makedirs(A.shots, exist_ok=True)
    im = Image.new('RGB', (len(px[0]), len(px)))
    im.putdata([c for row in px for c in row])
    path = os.path.join(A.shots, name + '.png')
    im.save(path)
    print('    screenshot %s' % path, flush=True)


def new_grey(on, off):
    """Inside the graph (x 1..389, y 21..299): per column and per row, the
    pixels C_FRAME grey in `on` that were not in `off`."""
    cols, rows = {}, {}
    for y in range(21, 300):
        for x in range(1, 390):
            if on[y][x] == C_FRAME and off[y][x] != C_FRAME:
                cols[x] = cols.get(x, 0) + 1
                rows[y] = rows.get(y, 0) + 1
    return cols, rows


def lines(counts, least):
    return sorted(k for k, n in counts.items() if n >= least)


def cursor_checks(t):
    px = 1e-3 / 39  # s per graph column at 1 ms/div
    row = 4 * 0.2 / 141  # V per row at 0.2 V/div

    def near(q, want, tol=1e-9):
        return abs(q - want) <= tol

    def errs():
        e = t.err()
        return e
    # The scope page on the screen (the scope commands run the scope behind
    # the meter's page): MENU, the Oscilloscope tile (as wavtest.py).
    t.w('DBG:KEY 0')
    t.until(0.5)
    t.w('DBG:TAP 341,107')
    t.until(1.5)
    view = t.q('DBG:VIEW?')
    check(view.startswith('Oscilloscope'), 'the scope page shown (%s)' % view)
    check(t.q('CURS:MODE?') == 'OFF' and t.q('CURS:MAN:TYPE?') == 'TIME' and t.q('CURS:MAN:SOUR?') == 'CHAN1',
          'cursors: MODE? OFF, TYPE? TIME, SOUR? CHAN1 at the start')
    t.until(0.5)
    off = lcd(t)
    t.w('CURS:MAN:CAX 1E-3')
    t.w('CURS:MAN:CBX -2E-3')
    q = (t.q('CURS:MODE?'), t.q('CURS:MAN:TYPE?'), t.f('CURS:MAN:CAX?'), t.f('CURS:MAN:CBX?'))
    check(q[:2] == ('MAN', 'TIME') and near(q[2], 1e-3, 1e-7) and near(q[3], -2e-3, 1e-7), 'CAX 1 ms, CBX -2 ms: %s' % (q,))
    dx, ix = t.f('CURS:MAN:XDEL?'), t.f('CURS:MAN:IXDEL?')
    check(near(dx, -3e-3, 1e-7) and near(ix, 1 / 3e-3, 0.01), 'XDELta? %r, IXDELta? %r' % (dx, ix))
    t.until(0.5)
    on = lcd(t)
    shot(on, '1-time-cursors')
    cols, _ = new_grey(on, off)
    ln = lines(cols, 80)
    check(ln == [118, 235], 'the screen: time cursor lines at x %s (want 118, 235; new grey pixels %s)' % (ln, [cols.get(x) for x in ln]))
    for s, want in (('1.01E-3', 1e-3), ('1.02E-3', 1e-3 + px), ('4.97E-3', -5e-3 + 389 * px), ('-4.98E-3', -5e-3 + px)):
        t.w('CURS:MAN:CAX ' + s)
        q = t.f('CURS:MAN:CAX?')
        check(near(q, want, 1e-8), 'CAX %s -> %r (want %r)' % (s, q, want))
    e = errs()
    check(e.startswith('0,'), 'cursors: no error (%s)' % e)
    for s in ('5E-3', '-5E-3', '1'):
        t.w('CURS:MAN:CAX ' + s)
        e = errs()
        q = t.f('CURS:MAN:CAX?')
        check(e.startswith('-222,') and near(q, -5e-3 + px, 1e-8), 'CAX %s off the graph: %s, CAX? still %r' % (s, e, q))
    t.w('CURS:MAN:CAX 1E-3')
    t.w('TIM:OFFS 1E-3')
    q = t.f('CURS:MAN:CAX?')
    check(near(q, 2e-3, 1e-7), 'TIM:OFFS 1 ms: the cursor keeps its column, CAX? %r' % q)
    t.w('TIM:SCAL 2E-3')
    q = t.f('CURS:MAN:CAX?')
    check(near(q, -8e-3 + 234 * 2e-3 / 39, 1e-7), 'TIM:SCAL 2 ms: CAX? %r (column 234 on the new axis)' % q)
    t.w('TIM:SCAL 1E-3')
    t.w('TIM:OFFS 0')
    t.w('CURS:MAN:CAY 0.5')
    t.w('CURS:MAN:CBY -0.3')
    q = (t.q('CURS:MODE?'), t.q('CURS:MAN:TYPE?'), t.f('CURS:MAN:CAY?'), t.f('CURS:MAN:CBY?'), t.f('CURS:MAN:YDEL?'))
    check(q[:2] == ('MAN', 'AMPL') and near(q[2], 0.5, row / 2) and near(q[3], -0.3, row / 2) and near(q[4], -0.8, row),
          'CAY 0.5, CBY -0.3: %s' % (q,))
    t.until(0.5)
    on = lcd(t)
    shot(on, '2-amplitude-cursors')
    cols, rows = new_grey(on, off)
    ya, yb = 21 + round(140 - 0.5 / row), 21 + round(140 + 0.3 / row)
    ln, lc = lines(rows, 80), lines(cols, 80)
    check(ln == [ya, yb] and not lc, 'the screen: amplitude cursor lines at y %s (want %d, %d), no time cursor line (%s)' % (ln, ya, yb, lc))
    t.w('CURS:MAN:CAY 0.8')
    e = errs()
    check(e.startswith('-222,'), 'CAY 0.8 V off the graph: %s' % e)
    t.w('CURS:MAN:TYPE TIME')
    check(t.q('CURS:MAN:TYPE?') == 'TIME' and t.q('CURS:MODE?') == 'MAN', 'TYPE TIME: the time cursors')
    t.w('CURS:MODE OFF')
    check(t.q('CURS:MODE?') == 'OFF', 'MODE OFF')
    t.until(0.5)
    on = lcd(t)
    cols, rows = new_grey(on, off)
    check(not lines(cols, 80) and not lines(rows, 80), 'MODE OFF: no cursor line on the screen')
    t.w('CURS:MODE MAN')
    check(t.q('CURS:MODE?') == 'MAN' and t.q('CURS:MAN:TYPE?') == 'TIME', 'MODE MAN from off: the time cursors')
    t.w('CURS:MAN:CAY 0.5')
    t.w('CURS:MODE MAN')
    check(t.q('CURS:MODE?') == 'MAN' and t.q('CURS:MAN:TYPE?') == 'AMPL', 'MODE MAN with the amplitude cursors on: TYPE? still AMPL')
    t.w('CURS:MAN:CAX 1E-3')
    t.w('CURS:MAN:CBX 1E-3')
    dx, ix = t.f('CURS:MAN:XDEL?'), t.q('CURS:MAN:IXDEL?')
    check(dx == 0 and float(ix) == 9.91e37, 'CAX = CBX: XDELta? %r, IXDELta? %s' % (dx, ix))
    t.w('DIG')
    check(t.wait_stop(), 'DIGitize ends in STOP')
    t.w('TIM:OFFS 2.25E-3')
    o, q = t.f('TIM:OFFS?'), t.f('CURS:MAN:CAX?')
    check(near(q - o, 39 * px, 1e-7), 'stopped, panned: CAX? %r = TIM:OFFS? %r + 39 columns' % (q, o))
    t.w('CURS:MAN:CAX 3E-3')
    q = t.f('CURS:MAN:CAX?')
    check(near(q, -2.75e-3 + 224 * px, 1e-7), 'stopped: CAX 3 ms on the shown axis -> %r (column 224)' % q)
    t.until(0.5)
    shot(lcd(t), '3-stopped-panned')
    e = errs()
    check(e.startswith('0,'), 'cursors: no error left (%s)' % e)
    t.w('CURS:MODE OFF')
    t.w('TIM:OFFS 0')
    t.w('RUN')


def offset_checks(t):
    col = 1e-3 * 10 / 400
    check(abs(t.f('TIM:OFFS?')) < 1e-9, 'running: TIM:OFFS? 0 at the start')
    p, v = screen(t)
    c = cross0(p, v)
    check(c is not None and abs(c) < 1.5 * col, 'running, offset 0: the rising crossing nearest t = 0 at %s us' % (c and round(c * 1e6, 1)))
    t.w('TIM:OFFS 1.25E-3')
    q = t.f('TIM:OFFS?')
    check(abs(q - 1.25e-3) < 1e-9, 'running: TIM:OFFS 1.25 ms -> %r' % q)
    t.until(0.5)
    p, v = screen(t)
    check(abs(p['xorig'] + 150 * col) < 1e-9 and abs(p['xorig'] + 200 * p['xinc'] - q) < 1e-9,
          'running: screen xorig %r (trigger on column 150), centre = TIM:OFFS?' % p['xorig'])
    c = cross0(p, v)
    check(c is not None and abs(c) < 1.5 * col, 'running, offset 1.25 ms: the crossing nearest t = 0 at %s us' % (c and round(c * 1e6, 1)))
    # Without the offset in the frame the crossings would sit on columns
    # 0 mod 40, here 30 mod 40: t = 0 is 10 columns from any of them.
    for s, want in (('1.26E-3', 1.25e-3), ('1.265E-3', 1.275e-3), ('1', 5e-3), ('-1', -5e-3), ('-1.25E-3', -1.25e-3)):
        t.w('TIM:OFFS ' + s)
        q = t.f('TIM:OFFS?')
        check(abs(q - want) < 1e-9, 'running: TIM:OFFS %s -> %r (want %g)' % (s, q, want))
    t.w('TIM:SCAL 2E-3')
    q = t.f('TIM:OFFS?')
    check(abs(q + 2.5e-3) < 1e-9, 'running: 2 ms/div keeps the trigger column: TIM:OFFS? %r' % q)
    t.w('TIM:SCAL 1E-3')
    t.w('TIM:OFFS 0')
    e = t.err()
    check(e.startswith('0,'), 'running: no error (%s)' % e)

    # Stopped: a pan of the stored record.
    t.w('DIG')
    check(t.wait_stop(), 'DIGitize ends in STOP')
    t.w('WAV:POIN MAX')
    t.w('WAV:FORM WORD')
    r0 = pre(t)
    t.w('WAV:POIN SCR')
    t.w('WAV:FORM BYTE')
    end0, end1 = r0['xorig'], r0['xorig'] + r0['n'] * r0['xinc']
    print('    record: %d samples, %.3f .. %.3f ms' % (r0['n'], end0 * 1e3, end1 * 1e3), flush=True)
    q = t.f('TIM:OFFS?')
    check(abs(q) < col / 2, 'stopped: TIM:OFFS? %r (about 0)' % q)
    t.w('TIM:OFFS 2.25E-3')
    q = t.f('TIM:OFFS?')
    check(abs(q - 2.25e-3) < 1e-7, 'stopped: TIM:OFFS 2.25 ms -> %r' % q)
    t.until(0.5)
    p, v = screen(t)
    check(abs(p['xorig'] + 200 * p['xinc'] - q) < 1e-7, 'stopped: screen xorig %r, centre = TIM:OFFS?' % p['xorig'])
    c = cross0(p, v)
    check(c is not None and abs(c) < 1.5 * col, 'stopped, panned 2.25 ms: the crossing nearest t = 0 at %s us' % (c and round(c * 1e6, 1)))
    t.w('TIM:OFFS 1')
    q = t.f('TIM:OFFS?')
    check(abs(q - (end1 - 5e-3)) < col, 'stopped: TIM:OFFS 1 stops at the record end: %r (end %r - 5 div)' % (q, end1))
    t.w('TIM:OFFS -1')
    q = t.f('TIM:OFFS?')
    check(abs(q - (end0 + 5e-3)) < col, 'stopped: TIM:OFFS -1 stops at the record start: %r (start %r + 5 div)' % (q, end0))
    # Zoomed out: 2 ms/div spans 20 ms, more than the record.
    t.w('TIM:SCAL 2E-3')
    for off in (1.5e-3, -2e-3):
        pan_check(t, 'stopped, zoomed out (2 ms/div)', off, 2 * col)
    t.w('TIM:SCAL 1E-3')
    t.until(0.5)
    r1 = rec_pre(t)
    check((r1['n'], r1['xorig'], r1['xinc']) == (r0['n'], r0['xorig'], r0['xinc']), 'stopped: the record is not changed by the pans')
    t.w('RUN')
    t.until(0.5)
    q = t.f('TIM:OFFS?')
    check(abs(q) < 1e-9, 'RUN: the trigger position as before the stop: TIM:OFFS? %r' % q)
    e = t.err()
    check(e.startswith('0,'), 'stopped: no error (%s)' % e)

    # Untriggered (the level above the sine's 0.5 V peak): time zero under
    # the T marker of the screen stopped on, fixed by the pans.
    t.w('TRIG:LEV 0.7')
    t.w('TIM:OFFS 1.25E-3')
    t.until(0.5)
    t.w('DIG')
    check(t.wait_stop(), 'untriggered: DIGitize ends in STOP')
    st = t.q('TRIG:STAT?')
    r0 = rec_pre(t)
    q = t.f('TIM:OFFS?')
    check(abs(q - 1.25e-3) < col / 2, 'untriggered: TIM:OFFS? %r after the STOP (the trigger position 1.25 ms)' % q)
    p1, _ = pan_check(t, 'untriggered', 1e-3, col, cross=False)
    d1 = t.qraw('WAV:DATA?')
    pan_check(t, 'untriggered', -2e-3, col, cross=False)
    p2, _ = pan_check(t, 'untriggered', 1e-3, col, cross=False)
    d2 = t.qraw('WAV:DATA?')
    check(p2['xorig'] == p1['xorig'] and d2 == d1, 'untriggered: TIM:OFFS 1 ms twice, the same window (xorig %r / %r, data equal %s)' % (p1['xorig'], p2['xorig'], d2 == d1))
    r1 = rec_pre(t)
    check(r1['xorig'] == r0['xorig'] and abs(r0['xorig'] + r0['n'] * r0['xinc'] / 2) < 0.2 * r0['n'] * r0['xinc'],
          'untriggered: the record (%d samples) from %.3f ms, not moved by the pans' % (r0['n'], r0['xorig'] * 1e3))
    e = t.err()
    check(e.startswith('0,'), 'untriggered (%s): no error (%s)' % (st, e))
    t.w('RUN')
    t.w('TRIG:LEV 0')
    t.w('TIM:OFFS 0')

    # Roll: no trigger position; stopped, a record panned as the others.
    rcol = 0.2 * 10 / 400
    t.w('TIM:SCAL 0.2')
    t.until(3.0)
    st = t.q('TRIG:STAT?')
    t.w('TIM:OFFS 1E-3')
    e = t.err()
    check(st == 'RUN' and e.startswith('-221,'), 'roll (%s): TIM:OFFS -> %s' % (st, e))
    t.w('STOP')
    check(t.wait_stop(), 'roll: STOP')
    p = pre(t)
    q = t.f('TIM:OFFS?')
    check(abs(p['xorig'] + 1.0) < rcol and abs(q) < rcol, 'roll, stopped: the axis kept: screen xorig %r (-1 s), TIM:OFFS? %r' % (p['xorig'], q))
    r0 = rec_pre(t)
    p0, _ = pan_check(t, 'roll, stopped', 0.0, rcol, cross=False)
    check(abs(p0['xorig'] - p['xorig']) < rcol / 100, 'roll, stopped: TIM:OFFS 0 keeps the window (xorig %r)' % p0['xorig'])
    pan_check(t, 'roll, stopped', -0.5, rcol, cross=False)
    r1 = rec_pre(t)
    check(r1['xorig'] == r0['xorig'], 'roll, stopped: the record\'s preamble kept (xorig %r)' % r0['xorig'])
    e = t.err()
    check(e.startswith('0,'), 'roll, stopped: no error (%s)' % e)
    t.w('TIM:OFFS 0')
    t.w('TIM:SCAL 1E-3')
    t.w('RUN')


try:
    t = connect()
    print('*IDN?', t.q('*IDN?'), flush=True)
    t.w('DBG:HWTRIG:ENABLE 0')
    for c in ('*CLS', 'CHAN1:COUP DC', 'CHAN1:SCAL 0.2', 'CHAN1:OFFS 0', 'TIM:SCAL 1E-3', 'TIM:OFFS 0', 'TRIG:SWE AUTO',
              'TRIG:SLOP POS', 'TRIG:LEV 0', 'WAV:POIN SCR', 'WAV:FORM BYTE', 'RUN'):
        t.w(c)
    t.until(1.0)
    e = t.err()
    check(e.startswith('0,'), 'set-up accepted (%s)' % e)
    offset_checks(t)
    cursor_checks(t)
finally:
    try:
        os.killpg(emu.pid, 15)
    except Exception:
        pass
    emu.wait()

print('FAIL: %d checks' % len(FAIL) if FAIL else 'PASS')
sys.exit(1 if FAIL else 0)
