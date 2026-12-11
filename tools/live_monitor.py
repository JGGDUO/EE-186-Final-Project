#!/usr/bin/env python3
"""Live terminal monitor for the haptic drumsticks: both sticks (and optionally hub/STM32) at once.

Works with the normal firmware (`[stick N] ... a(g)=... g(dps)=... cal=C` once a second) and
with the test builds (`TEST BOOT ...` / `STAT ...`, see TESTING.md). Only stdlib + pyserial:

    ~/.platformio/penv/bin/python tools/live_monitor.py                      # default stick ports
    ~/.platformio/penv/bin/python tools/live_monitor.py --left /dev/cu.usbmodem101 --right /dev/cu.usbmodem2101
    ~/.platformio/penv/bin/python tools/live_monitor.py --plain > sticks.log  # interleaved lines, no redraw
    ~/.platformio/penv/bin/python tools/live_monitor.py --selftest

Ctrl-C quits.
"""

import argparse
import collections
import datetime
import os
import re
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pipeline_test import Reader, parse_line  # noqa: E402  (same folder)

DEFAULT_LEFT = '/dev/cu.usbmodem101'
DEFAULT_RIGHT = '/dev/cu.usbmodem2101'
KNOWN_MAC = {'left': 'AC:27:6E:7D:6C:A4', 'right': '1C:DB:D4:EA:E6:68'}
LABEL = {'left': 'LEFT ', 'right': 'RIGHT', 'hub': 'HUB  ', 'stm': 'STM  '}
STALE_S = 2.0

RED, YEL, GRN, DIM, BOLD, RST = '\x1b[31;1m', '\x1b[33m', '\x1b[32m', '\x1b[2m', '\x1b[1m', '\x1b[0m'

# Normal firmware lines ---------------------------------------------------------------------
_NUM = r'(-?(?:\d+(?:\.\d*)?|nan|inf))'
RE_DEBUG = re.compile(r'\[stick (\d+)\]\s+seq=(\d+)\s+sent=(\d+)\s+ok=(\d+)\s+fail=(\d+)')
RE_ERR = re.compile(r'\berr=(\d+)')
RE_I2C_ERR = re.compile(r'\bi2c_err=(\d+)')
RE_ACC = re.compile(r'a\(g\)=' + _NUM + r'\s+' + _NUM + r'\s+' + _NUM)
RE_AMAG = re.compile(r'\|a\|=' + _NUM)
RE_GYRO = re.compile(r'g\(dps\)=' + _NUM + r'\s+' + _NUM + r'\s+' + _NUM)
RE_CAL = re.compile(r'\bcal=(\d+)')
RE_HITS = re.compile(r'hits rx=(\d+)')
RE_BOOT = re.compile(r'=== Drumstick sender boot, STICK_ID=(\d+) \((left|right)\) ===')
RE_MYMAC = re.compile(r'\[stick\] my MAC ([0-9A-Fa-f:]{17})')
RE_TOHUB = re.compile(r'\[stick\] sending to hub ([0-9A-Fa-f:]{17})')
RE_IMU_MISSING = re.compile(r'Could not find a valid MPU6050 sensor|Could not find the MPU6500')
RE_IMU_FOUND = re.compile(r'MPU6[05]00 found|\[stick\] MPU6[05]00 OK')
RE_DRV_MISSING = re.compile(r'Could not find DRV2605L')
RE_DRV_OK = re.compile(r'\[stick\] DRV2605L OK')
RE_PEER_FAIL = re.compile(r'Failed to add peer|Error initializing ESP-NOW')


def _f(s):
    try:
        return float(s)
    except ValueError:
        return float('nan')


class Board:
    """What we know about one port, updated line by line."""

    def __init__(self, role, port, clock=time.monotonic):
        self.role, self.port, self.clock = role, port, clock
        self.lock = threading.Lock()
        self.connected = False
        self.ever_connected = False
        self.last_rx = None
        self.raw = collections.deque(maxlen=3)
        self.mode = None                # 'normal' or 'test'
        self.boot = {}                  # TEST BOOT fields
        self.ident = {}                 # from normal firmware: id, side, mac, hub
        self.imu_missing = False
        self.drv_missing = False
        self.peer_fail = False
        self.dbg = {}                   # last normal [stick N] line
        self.stat = None                # last STAT dict
        self.rates = {}                 # derived from the last two STAT lines
        self._prev_stat = None

    # -- input ------------------------------------------------------------------------
    def handle_line(self, text):
        with self.lock:
            self.last_rx = self.clock()
            self.raw.append(text)
            p = parse_line(text)
            if p and p[0] == 'boot':
                self.mode = 'test'
                self.boot = dict(p[1])
                self.imu_missing = p[1].get('imu') == 'missing'
                self.drv_missing = p[1].get('drv') == 'missing'
                self.peer_fail = p[1].get('peer') not in (None, 'ok')
                return
            if p and p[0] == 'stat':
                self.mode = 'test'
                self._on_stat(p[1])
                return
            m = RE_BOOT.search(text)
            if m:
                self.ident = {'id': int(m.group(1)), 'side': m.group(2)}
                self.imu_missing = self.drv_missing = self.peer_fail = False
                self.dbg = {}
                return
            m = RE_MYMAC.search(text)
            if m:
                self.ident['mac'] = m.group(1).upper()
            m = RE_TOHUB.search(text)
            if m:
                self.ident['hub'] = m.group(1).upper()
            if RE_IMU_MISSING.search(text):
                self.imu_missing = True
            elif RE_IMU_FOUND.search(text):
                self.imu_missing = False
            if RE_DRV_MISSING.search(text):
                self.drv_missing = True
            elif RE_DRV_OK.search(text):
                self.drv_missing = False
            if RE_PEER_FAIL.search(text):
                self.peer_fail = True
            m = RE_DEBUG.search(text)
            if m:
                self.mode = 'normal'
                d = {'id': int(m.group(1)), 'seq': int(m.group(2)), 'sent': int(m.group(3)),
                     'ok': int(m.group(4)), 'fail': int(m.group(5))}
                rest = text[m.end():]
                for key, rx in (('err', RE_ERR), ('i2c_err', RE_I2C_ERR), ('hits', RE_HITS), ('cal', RE_CAL)):
                    mm = rx.search(rest)
                    if mm:
                        d[key] = int(mm.group(1))
                mm = RE_ACC.search(rest)
                if mm:
                    d['acc'] = tuple(_f(x) for x in mm.groups())
                mm = RE_AMAG.search(rest)
                if mm:
                    d['amag'] = _f(mm.group(1))
                mm = RE_GYRO.search(rest)
                if mm:
                    d['gyro'] = tuple(_f(x) for x in mm.groups())
                self.dbg = d
                self.imu_missing = False       # samples are flowing
                self.ident.setdefault('id', d['id'])

    def _on_stat(self, d):
        prev, self._prev_stat = self._prev_stat, d
        self.stat = d
        if d.get('imu') == 'synthetic':
            self.imu_missing = True
        elif d.get('imu') == 'ok':
            self.imu_missing = False
        r = {}
        if prev and isinstance(prev.get('t_ms'), int) and isinstance(d.get('t_ms'), int) \
                and prev.get('_kind') == d.get('_kind'):
            dt = (d['t_ms'] - prev['t_ms']) / 1000.0

            def delta(k):
                a, b = prev.get(k), d.get(k)
                if isinstance(a, int) and isinstance(b, int) and b >= a:
                    return b - a
                return None
            if dt > 0:
                for k in ('sent', 'send_ok', 'send_fail', 'echo_rx', 'L_rx', 'R_rx', 'L_miss', 'R_miss',
                          'fwd', 'good', 'crc', 'icrc', 'qdrop', 'uart_skip'):
                    v = delta(k)
                    if v is not None:
                        r[k] = v / dt
        self.rates = r

    def set_connected(self, c):
        with self.lock:
            self.connected = c
            self.ever_connected = self.ever_connected or c

    # -- output -----------------------------------------------------------------------
    def status(self):
        now = self.clock()
        if not self.connected:
            return ('port missing' if not self.ever_connected else 'disconnected'), RED
        if self.last_rx is None:
            return 'connected, no data yet', YEL
        age = now - self.last_rx
        if age > STALE_S:
            return 'no data for %.0f s' % age, YEL
        return 'connected', GRN

    def summary(self):
        """Plain dict of the displayed values (used by the selftest and render)."""
        with self.lock:
            s = {'mode': self.mode, 'imu_missing': self.imu_missing, 'raw': list(self.raw)}
            if self.boot:
                s['boot'] = dict(self.boot)
            if self.ident:
                s['ident'] = dict(self.ident)
            if self.dbg:
                d = self.dbg
                s['pkt_s'] = d['sent']
                done = d['ok'] + d['fail']
                s['ok_pct'] = 100.0 * d['ok'] / done if done else None
                for k in ('acc', 'amag', 'gyro', 'cal'):
                    if k in d:
                        s[k] = d[k]
            if self.stat:
                st, r = self.stat, self.rates
                s['kind'] = st.get('_kind')
                if 'sent' in r:
                    s['pkt_s'] = r['sent']
                done = r.get('send_ok', 0) + r.get('send_fail', 0)
                if done:
                    s['ok_pct'] = 100.0 * r['send_ok'] / done
                if r.get('send_ok'):
                    s['echo_pct'] = 100.0 * r.get('echo_rx', 0) / r['send_ok']
                for k in ('rtt_us_avg', 'burst', 'bursts', 'imu'):
                    if k in st:
                        s[k] = st[k]
                s['stat'] = dict(st)
                s['rates'] = dict(r)
            return s

    def render(self, color=True):
        c = (lambda code, txt: code + txt + RST) if color else (lambda code, txt: txt)
        st_txt, st_col = self.status()
        s = self.summary()
        out = [c(BOLD, '%s %s' % (LABEL[self.role].strip(), self.port)) + '  [' + c(st_col, st_txt) + ']'
               + ('  ' + c(DIM, 'test build') if s['mode'] == 'test' else '')
               + ('  ' + c(DIM, 'normal build') if s['mode'] == 'normal' else '')]
        warn = []
        if 'boot' in s:
            b = s['boot']
            out.append('  boot:   ' + '  '.join('%s=%s' % (k, b[k]) for k in
                                                 ('role', 'id', 'mac', 'hub', 'peer', 'imu', 'drv', 'i2c', 'ch', 'uart')
                                                 if k in b))
            side, sid, mac = str(b.get('role', '')).lower(), b.get('id'), str(b.get('mac', '')).upper()
        elif 'ident' in s:
            i = s['ident']
            out.append('  ident:  ' + '  '.join('%s=%s' % (k, i[k]) for k in ('id', 'side', 'mac', 'hub') if k in i))
            sid, mac = i.get('id'), str(i.get('mac', '')).upper()
            side = i.get('side') or {0: 'left', 1: 'right'}.get(sid, '')
        else:
            side = sid = mac = None
        if self.role in ('left', 'right'):
            want_id = 0 if self.role == 'left' else 1
            if sid is not None and sid != want_id:
                warn.append('this port has STICK_ID=%s (%s), expected %d' % (sid, side, want_id))
            if mac and mac != KNOWN_MAC[self.role] and mac in KNOWN_MAC.values():
                warn.append('MAC %s is the other stick: ports swapped?' % mac)
        if self.role in ('left', 'right') and ('pkt_s' in s or 'stat' in s):
            parts = []
            if 'pkt_s' in s:
                parts.append('%5.1f pkt/s' % s['pkt_s'])
            if s.get('ok_pct') is not None:
                parts.append('send ok %5.1f%%' % s['ok_pct'])
            if 'echo_pct' in s:
                parts.append('echo %5.1f%%' % s['echo_pct'])
            if s.get('rtt_us_avg'):
                parts.append('rtt avg %.1f ms' % (s['rtt_us_avg'] / 1000.0))
            if 'burst' in s:
                parts.append('burst %s (%s so far)' % (s['burst'], s.get('bursts', '?')))
            if 'imu' in s:
                parts.append('imu %s' % s['imu'])
            out.append('  radio:  ' + '  '.join(parts))
            if s.get('ok_pct') is not None and s['ok_pct'] < 50:
                out.append('          ' + c(YEL, 'sends are not ACKed: hub off, wrong hub MAC or channel?'))
        if 'acc' in s or 'gyro' in s:
            a, g = s.get('acc'), s.get('gyro')
            line = '  imu:    '
            if a:
                line += 'a(g) %+6.2f %+6.2f %+6.2f  |a| %5.2f' % (a[0], a[1], a[2], s.get('amag', float('nan')))
            if g:
                line += '   gyro(dps) %+6.0f %+6.0f %+6.0f' % g
            if 'cal' in s:
                line += '   CAL ' + (c(BOLD, 'PRESSED') if s['cal'] else 'up')
            out.append(line)
        if self.role == 'hub' and 'stat' in s:
            st, r = s['stat'], s['rates']
            out.append('  rx:     L %5.1f/s  R %5.1f/s  miss L+%s R+%s (total)  fwd %5.1f/s  both_2ms=%s' % (
                r.get('L_rx', 0), r.get('R_rx', 0), st.get('L_miss', '?'), st.get('R_miss', '?'),
                r.get('fwd', 0), st.get('both_2ms', '?')))
            out.append('  health: qdrop=%s uart_skip=%s uart_min_free=%s hap_bad=%s echo=%s peers L=%s R=%s' % (
                st.get('qdrop', '?'), st.get('uart_skip', '?'), st.get('uart_min_free', '?'), st.get('hap_bad', '?'),
                st.get('echo', '?'), st.get('L_peer', '?'), st.get('R_peer', '?')))
        if self.role == 'stm' and 'stat' in s:
            st, r = s['stat'], s['rates']
            out.append('  rx:     good %5.1f/s  L %s R %s  crc=%s icrc=%s qdrop=%s hap_drop=%s hits L=%s R=%s' % (
                r.get('good', 0), st.get('L_rx', '?'), st.get('R_rx', '?'), st.get('crc', '?'), st.get('icrc', '?'),
                st.get('qdrop', '?'), st.get('hap_drop', '?'), st.get('hits_L', '?'), st.get('hits_R', '?')))
        if self.role in ('left', 'right'):
            if s['imu_missing']:
                warn.insert(0, 'IMU NOT FOUND (check wiring)' + (' -- test build sends synthetic samples'
                                                                 if s['mode'] == 'test' else ''))
            if self.drv_missing:
                warn.append('DRV2605L not found (no haptics)')
            if self.peer_fail:
                warn.append('ESP-NOW peer setup failed')
        for w in warn:
            out.append('  ' + c(RED, '!! ' + w))
        for line in s['raw']:
            out.append('  ' + c(DIM, '> ' + line[:150]))
        return out


class BoardSink:
    """Stands in for PortLog so pipeline_test.Reader can feed us: splits bytes into lines."""

    def __init__(self, board, on_line=None):
        self.board, self.on_line = board, on_line
        self.disconnects = []
        self.open_error = None
        self._buf = b''

    def feed(self, data, t):
        self.board.set_connected(True)
        self._buf += data
        while b'\n' in self._buf:
            line, _, self._buf = self._buf.partition(b'\n')
            text = line.decode('utf-8', 'replace').replace('\x00', '').strip()
            if text:
                self.board.handle_line(text)
                if self.on_line:
                    self.on_line(self.board, text)
        if len(self._buf) > 4096:
            self._buf = b''

    def note(self, t, text):
        if text.startswith('disconnected') or text.startswith('open failed'):
            self.board.set_connected(False)
        elif text == 'reconnected':
            self.board.set_connected(True)


def run(args):
    try:
        import serial  # noqa: F401
    except ImportError:
        print('pyserial is missing: run with ~/.platformio/penv/bin/python', file=sys.stderr)
        return 2
    ports = [(r, getattr(args, r)) for r in ('left', 'right', 'hub', 'stm') if getattr(args, r)]
    boards = [Board(r, p) for r, p in ports]
    out_lock = threading.Lock()

    def plain(board, text):
        with out_lock:
            ts = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
            sys.stdout.write('%s [%s] %s\n' % (ts, LABEL[board.role], text))
            sys.stdout.flush()

    t0 = time.monotonic()
    readers = []
    for b in boards:
        sink = BoardSink(b, plain if args.plain else None)
        r = Reader(sink, b.port, args.baud, t0)     # ser=None: the thread keeps trying to open the port
        readers.append(r)
        r.start()

    # connection state follows the reader's port handle
    def sync_connected():
        for b, r in zip(boards, readers):
            b.set_connected(r.ser is not None)

    tty = sys.stdout.isatty() and not args.plain
    try:
        if args.reboot:
            end = time.monotonic() + 3
            while time.monotonic() < end and not all(r.ser is not None for r in readers):
                time.sleep(0.1)
            for b, r in zip(boards, readers):
                if b.role in ('left', 'right', 'hub') and r.pulse_reset():
                    msg = 'reset pulse sent'
                    if args.plain:
                        plain(b, '### ' + msg)
        if tty:
            sys.stdout.write('\x1b[?25l\x1b[2J')       # hide cursor, clear once
        while True:
            sync_connected()
            if args.plain:
                time.sleep(0.5)
                continue
            lines = ['%sDrumstick live monitor%s  %s  (Ctrl-C to quit)' % (
                BOLD if tty else '', RST if tty else '', datetime.datetime.now().strftime('%H:%M:%S')), '']
            for b in boards:
                lines += b.render(color=tty)
                lines.append('')
            if tty:
                sys.stdout.write('\x1b[H' + ''.join(l + '\x1b[K\n' for l in lines) + '\x1b[J')
            else:
                sys.stdout.write('\n'.join(lines) + '\n')
            sys.stdout.flush()
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if tty:
            sys.stdout.write('\x1b[?25h\n')
            sys.stdout.flush()
        for r in readers:
            r.stop.set()
        for r in readers:
            r.join(timeout=1.0)
    return 0


# ---- selftest ---------------------------------------------------------------------------
def selftest():
    fails = []

    def check(name, cond):
        print('%-60s %s' % (name, 'ok' if cond else 'MISMATCH'))
        if not cond:
            fails.append(name)

    clock = [100.0]
    tick = lambda: clock[0]  # noqa: E731

    # normal firmware, left stick
    b = Board('left', DEFAULT_LEFT, clock=tick)
    b.set_connected(True)
    for line in ['ESP-ROM:esp32c3-api1-20210207',
                 '=== Drumstick sender boot, STICK_ID=0 (left) ===',
                 'I2C started SDA=6 SCL=7',
                 '[stick] my MAC AC:27:6E:7D:6C:A4, wifi channel 1',
                 '[stick] sending to hub B0:3F:D3:51:EC:AC',
                 'MPU6050 found', '[stick] MPU6050 OK', '[stick] DRV2605L OK',
                 '[stick 0] seq=17 sent=100 ok=99 fail=1 err=0 i2c_err=0 | hits rx=2 other=0 badcrc=0 | '
                 'a(g)=0.01 -0.02 1.00 |a|=1.00  g(dps)=-1 0 -0  raw a=20 -41 2048 g=-16 0 0 | cal=1']:
        b.handle_line(line)
    s = b.summary()
    check('normal: identity id=0 side=left', s.get('ident', {}).get('id') == 0 and s['ident'].get('side') == 'left')
    check('normal: MAC and hub MAC', s['ident'].get('mac') == 'AC:27:6E:7D:6C:A4' and s['ident'].get('hub') == 'B0:3F:D3:51:EC:AC')
    check('normal: accel (0.01, -0.02, 1.00), |a| 1.00', s.get('acc') == (0.01, -0.02, 1.0) and s.get('amag') == 1.0)
    check('normal: gyro (-1, 0, -0)', s.get('gyro') == (-1.0, 0.0, 0.0))
    check('normal: CAL pressed, 100 pkt/s, 99% ok', s.get('cal') == 1 and s.get('pkt_s') == 100 and abs(s['ok_pct'] - 99.0) < 1e-9)
    check('normal: mode normal, IMU ok', s['mode'] == 'normal' and not s['imu_missing'])
    check('normal: last 3 raw lines kept', len(s['raw']) == 3 and s['raw'][-1].startswith('[stick 0] seq=17'))
    check('normal: status connected', b.status()[0] == 'connected')
    clock[0] += 3.0
    check('normal: status no data for >2 s', b.status()[0].startswith('no data for'))
    txt = '\n'.join(b.render(color=False))
    check('normal: render shows a(g) and CAL PRESSED', 'a(g)' in txt and 'CAL PRESSED' in txt and '!!' not in txt)

    # normal firmware, IMU missing, on the right port
    b = Board('right', DEFAULT_RIGHT, clock=tick)
    b.set_connected(True)
    for line in ['=== Drumstick sender boot, STICK_ID=1 (right) ===',
                 'Could not find a valid MPU6050 sensor (FastIMU init error 1), check wiring!',
                 'Could not find a valid MPU6050 sensor (FastIMU init error 1), check wiring!']:
        b.handle_line(line)
    s = b.summary()
    check('imu missing: flagged', s['imu_missing'] and s['ident']['id'] == 1)
    txt = '\n'.join(b.render(color=False))
    check('imu missing: render shows IMU NOT FOUND (check wiring)', 'IMU NOT FOUND (check wiring)' in txt)
    b.handle_line('=== Drumstick sender boot, STICK_ID=1 (right) ===')
    b.handle_line('MPU6050 found')
    check('imu missing: cleared after reboot + found', not b.summary()['imu_missing'])

    # wrong stick on a port
    b = Board('left', DEFAULT_LEFT, clock=tick)
    b.set_connected(True)
    b.handle_line('=== Drumstick sender boot, STICK_ID=1 (right) ===')
    b.handle_line('[stick] my MAC 1C:DB:D4:EA:E6:68, wifi channel 1')
    txt = '\n'.join(b.render(color=False))
    check('swap: warns STICK_ID and MAC on the wrong port', 'expected 0' in txt and 'ports swapped' in txt)

    # test build, IMU missing (synthetic), with garbage between lines
    b = Board('right', DEFAULT_RIGHT, clock=tick)
    b.set_connected(True)
    for line in ['TEST BOOT role=RIGHT id=1 mac=1C:DB:D4:EA:E6:68 hub=B0:3F:D3:51:EC:AC ch=1 peer=ok imu=missing drv=ok i2c=0x5A',
                 'STAT stick=R t_ms=1000 sent=100 send_ok=100 send_fail=0 send_err=0 echo_rx=99 rtt_us_min=1800 '
                 'rtt_us_avg=2600 rtt_us_max=9000 hit_rx=0 bursts=0 burst=idle imu=synthetic i2c_err=0',
                 '�� garbage STATUS',
                 'STAT stick=R t_ms=2000 sent=200 send_ok=198 send_fail=2 send_err=0 echo_rx=196 rtt_us_min=1800 '
                 'rtt_us_avg=2500 rtt_us_max=9000 hit_rx=0 bursts=1 burst=active imu=synthetic i2c_err=0']:
        b.handle_line(line)
    s = b.summary()
    check('test: boot fields', s.get('boot', {}).get('role') == 'RIGHT' and s['boot'].get('imu') == 'missing')
    check('test: 100 pkt/s, send ok 98%, echo 98.98%',
          abs(s['pkt_s'] - 100) < 1e-9 and abs(s['ok_pct'] - 98.0) < 1e-9 and abs(s['echo_pct'] - 97 / 0.98) < 1e-9)
    check('test: rtt 2500 us, burst active, imu synthetic',
          s['rtt_us_avg'] == 2500 and s['burst'] == 'active' and s['imu'] == 'synthetic' and s['imu_missing'])
    txt = '\n'.join(b.render(color=False))
    check('test: render shows radio line and IMU NOT FOUND', 'pkt/s' in txt and 'echo' in txt and 'IMU NOT FOUND' in txt)

    # test build, IMU ok
    b = Board('left', DEFAULT_LEFT, clock=tick)
    b.handle_line('TEST BOOT role=LEFT id=0 mac=AC:27:6E:7D:6C:A4 hub=B0:3F:D3:51:EC:AC ch=1 peer=ok imu=ok drv=ok i2c=0x5A,0x68')
    b.handle_line('STAT stick=L t_ms=1000 sent=100 send_ok=0 send_fail=100 send_err=0 echo_rx=0 rtt_us_min=0 '
                  'rtt_us_avg=0 rtt_us_max=0 hit_rx=0 bursts=0 burst=idle imu=ok i2c_err=0')
    s = b.summary()
    check('test ok: imu ok, not missing; status port missing (never connected)',
          s['imu'] == 'ok' and not s['imu_missing'] and b.status()[0] == 'port missing')

    # hub STAT
    b = Board('hub', '/dev/cu.hub', clock=tick)
    b.set_connected(True)
    b.handle_line('STAT hub t_ms=1000 L_rx=100 L_gap=0 L_miss=0 L_dup=0 L_peer=ok R_rx=100 R_gap=0 R_miss=0 R_dup=0 '
                  'R_peer=ok both_2ms=37 qdrop=0 fwd=200 uart_skip=0 uart_min_free=900 echo=on echo_tx=200 echo_err=0 '
                  'hap_from_stm=0 hap_relay_L=0 hap_relay_R=0 hap_bad=0 bursts=0')
    b.handle_line('STAT hub t_ms=2000 L_rx=200 L_gap=0 L_miss=0 L_dup=0 L_peer=ok R_rx=199 R_gap=1 R_miss=1 R_dup=0 '
                  'R_peer=ok both_2ms=70 qdrop=0 fwd=399 uart_skip=0 uart_min_free=900 echo=on echo_tx=399 echo_err=0 '
                  'hap_from_stm=0 hap_relay_L=0 hap_relay_R=0 hap_bad=0 bursts=0')
    s = b.summary()
    check('hub: L 100/s R 99/s fwd 199/s', s['rates'].get('L_rx') == 100 and s['rates'].get('R_rx') == 99 and s['rates'].get('fwd') == 199)
    txt = '\n'.join(b.render(color=False))
    check('hub: render has rx and health lines', 'fwd' in txt and 'qdrop=0' in txt)

    # bytes through the sink (partial lines)
    b = Board('left', DEFAULT_LEFT, clock=tick)
    sink = BoardSink(b)
    data = b'[stick 0] seq=1 sent=100 ok=100 fail=0 err=0 i2c_err=0 | hits rx=0 other=0 badcrc=0 | a(g)=0.10 0.20 0.98 |a|=1.00  g(dps)=5 6 7  raw a=1 2 3 g=4 5 6 | cal=0\r\n'
    sink.feed(data[:30], 0)
    sink.feed(data[30:], 0)
    s = b.summary()
    check('sink: partial line reassembled', s.get('acc') == (0.1, 0.2, 0.98) and s.get('gyro') == (5.0, 6.0, 7.0) and s.get('cal') == 0)

    print('SELFTEST %s' % ('PASSED' if not fails else 'FAILED: ' + ', '.join(fails)))
    return 0 if not fails else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description='Live dashboard for both drumsticks (normal or test firmware).')
    ap.add_argument('--left', default=DEFAULT_LEFT, help='left stick port (default %s)' % DEFAULT_LEFT)
    ap.add_argument('--right', default=DEFAULT_RIGHT, help='right stick port (default %s)' % DEFAULT_RIGHT)
    ap.add_argument('--hub', help='hub (disk1) port, optional')
    ap.add_argument('--stm', help='STM32 ST-Link port, optional')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--reboot', action='store_true', help='reset the sticks/hub with an RTS pulse after opening')
    ap.add_argument('--plain', action='store_true', help='no redraw: interleaved timestamped lines, for logs')
    ap.add_argument('--selftest', action='store_true', help='check the line parser on built-in samples')
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
