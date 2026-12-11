#!/usr/bin/env python3
"""Pipeline test for the haptic drumsticks (TESTING.md section 6).

Reads the `TEST BOOT ...` and once-a-second `STAT ...` lines that the test builds print
on USB serial (left stick, right stick, hub "disk1", STM32), runs a steady-state window
and an optional 500 Hz burst, and prints one PASS/FAIL/SKIP/INFO row per check.

Only the standard library and pyserial are used. Run with PlatformIO's Python:
    ~/.platformio/penv/bin/python tools/pipeline_test.py --left PORT --right PORT --hub PORT --burst --reboot
    ~/.platformio/penv/bin/python tools/pipeline_test.py --selftest

Exit code: 0 if no check FAILs, 1 if any FAIL, 2 on a usage error.
"""

import argparse
import datetime
import json
import os
import random
import re
import sys
import threading
import time
from collections import namedtuple

# ---- constants from TESTING.md -------------------------------------------------------
BURST_N = 200                                   # packets per burst
BURST_PERIOD_US = 2000                          # 500 Hz during a burst
BURST_S = BURST_N * BURST_PERIOD_US / 1e6       # 0.4 s of burst
BURST_SETTLE_S = 2.0                            # "post" STAT is the first one >= 2 s after `b`
NOMINAL_HZ = 100.0                              # one IMU packet every 10 ms

ROLES = ('left', 'right', 'hub', 'stm')
STICKS = (('left', 'L', 'LEFT', 0), ('right', 'R', 'RIGHT', 1))
ESP_ROLES = ('left', 'right', 'hub')            # boards reset by the RTS pulse (not the ST-Link)

Row = namedtuple('Row', 'check result measured criterion')

# Keys every STAT line of a kind must carry (TESTING.md sections 3-5). Lines missing any of
# them (truncated or garbled on the wire) are not used for restart detection.
CONTRACT_KEYS = {
    'L': ('t_ms', 'sent', 'send_ok', 'send_fail', 'send_err', 'echo_rx', 'rtt_us_min', 'rtt_us_avg',
          'rtt_us_max', 'hit_rx', 'bursts', 'burst', 'imu', 'i2c_err'),
    'hub': ('t_ms', 'L_rx', 'L_gap', 'L_miss', 'L_dup', 'L_peer', 'R_rx', 'R_gap', 'R_miss', 'R_dup',
            'R_peer', 'both_2ms', 'qdrop', 'fwd', 'uart_skip', 'uart_min_free', 'echo', 'echo_tx',
            'echo_err', 'hap_from_stm', 'hap_relay_L', 'hap_relay_R', 'hap_bad', 'bursts'),
    'stm': ('t_ms', 'rx_bytes', 'good', 'crc', 'icrc', 'type', 'id', 'qdrop', 'L_rx', 'R_rx', 'L_gap',
            'L_miss', 'R_gap', 'R_miss', 'rst', 'hits_L', 'hits_R', 'hap_sent', 'hap_drop', 'play_kick',
            'play_snare', 'play_hat', 'play_tom', 'play_crash', 'play_double'),
}
CONTRACT_KEYS['R'] = CONTRACT_KEYS['L']


def complete(d):
    keys = CONTRACT_KEYS.get(d.get('_kind'), ())
    return bool(keys) and all(k in d for k in keys) and isinstance(d.get('t_ms'), int)


# ---- parsing ----------------------------------------------------------------------------
_TAG_RE = re.compile(r'(?:^|[^A-Za-z0-9_])(TEST BOOT|STAT)\s+')
_INT_RE = re.compile(r'^-?\d+$')


def _value(s):
    return int(s) if _INT_RE.match(s) else s


def parse_line(text):
    """Parse one text line. Returns ('boot', dict), ('stat', dict) or None.

    The last `TEST BOOT`/`STAT` tag in the line is used, so boot-ROM noise or the tail of a
    broken previous line in front of it is ignored. Tokens without `=` are skipped. STAT
    dicts get `_kind` = 'L', 'R', 'hub' or 'stm' from the first token.
    """
    matches = list(_TAG_RE.finditer(text))
    if not matches:
        return None
    m = matches[-1]
    tag = m.group(1)
    toks = text[m.end():].split()
    if not toks:
        return None
    d = {}
    if tag == 'STAT':
        first = toks[0]
        if first in ('stick=L', 'stick=R'):
            d['_kind'] = first[-1]
        elif first in ('hub', 'stm'):
            d['_kind'] = first
        else:
            return None
        toks = toks[1:]
    for t in toks:
        k, sep, v = t.partition('=')
        if sep and k and v:
            d[k] = _value(v)
    if tag == 'TEST BOOT':
        if 'role' not in d:
            return None
        return ('boot', d)
    return ('stat', d)


class PortLog:
    """Everything one port produced: raw bytes, text lines and parsed events, host-timestamped."""

    def __init__(self, role, port=None):
        self.role = role
        self.port = port
        self.raw = bytearray()
        self.lines = []          # (t, text)
        self.events = []         # (t, 'boot'|'stat', dict)
        self.notes = []          # (t, text) port events: open errors, disconnects, reconnects
        self.disconnects = []    # t of each disconnect
        self.open_error = None   # set if the port never opened
        self._buf = b''
        self._lock = threading.Lock()

    def feed(self, data, t):
        with self._lock:
            self.raw += data
            self._buf += data
            while b'\n' in self._buf:
                line, _, self._buf = self._buf.partition(b'\n')
                self._add_line(t, line)
            if len(self._buf) > 4096:            # no newline for a long time: garbage
                self._add_line(t, self._buf)
                self._buf = b''

    def _add_line(self, t, line):
        text = line.decode('utf-8', 'replace').replace('\x00', '').strip()
        if not text:
            return
        self.lines.append((t, text))
        p = parse_line(text)
        if p:
            self.events.append((t, p[0], p[1]))

    def note(self, t, text):
        with self._lock:
            self.notes.append((t, text))

    def stats(self):
        return [(t, d) for (t, k, d) in self.events if k == 'stat']

    def boots(self):
        return [(t, d) for (t, k, d) in self.events if k == 'boot']


# ---- evaluation helpers -----------------------------------------------------------------
def _has_ints(d, keys):
    return all(isinstance(d.get(k), int) for k in keys)


def _segment(ss, keys):
    """Keep the stats after the last counter restart (t_ms or any counter going backwards)."""
    start = 0
    for i in range(1, len(ss)):
        a, b = ss[i - 1][1], ss[i][1]
        if any(b[k] < a[k] for k in ('t_ms',) + tuple(keys)):
            start = i
    return ss[start:]


def window(log, t0, t1, keys):
    """First and last usable STAT in [t0, t1] -> dict(dt, a, b, d) or None."""
    if log is None:
        return None
    keys = tuple(keys)
    ss = [(t, d) for (t, d) in log.stats() if t0 <= t <= t1 and complete(d) and _has_ints(d, keys)]
    ss = _segment(ss, keys)
    if len(ss) < 2:
        return None
    a, b = ss[0][1], ss[-1][1]
    dt = (b['t_ms'] - a['t_ms']) / 1000.0
    if dt <= 0:
        return None
    return {'dt': dt, 'a': a, 'b': b, 'n': len(ss), 'd': {k: b[k] - a[k] for k in keys}}


def burst_pair(log, tb, keys):
    """Last STAT before `b` was sent and first STAT >= BURST_SETTLE_S after it."""
    if log is None or tb is None:
        return None
    keys = tuple(keys)
    ss = [(t, d) for (t, d) in log.stats() if complete(d) and _has_ints(d, keys)]
    pre = [x for x in ss if x[0] <= tb]
    post = [x for x in ss if x[0] >= tb + BURST_SETTLE_S]
    if not pre or not post:
        return None
    a, b = pre[-1][1], post[0][1]
    if any(b[k] < a[k] for k in ('t_ms',) + keys):
        return None                                  # board restarted or counters reset
    dt = (b['t_ms'] - a['t_ms']) / 1000.0
    if dt <= 0:
        return None
    return {'dt': dt, 'a': a, 'b': b, 'd': {k: b[k] - a[k] for k in keys}}


def last_stat(log, keys=(), t1=None):
    if log is None:
        return None
    for t, d in reversed(log.stats()):
        if (t1 is None or t <= t1) and all(k in d for k in keys):
            return d
    return None


def session_counter(log, key, meta):
    """Growth of a health counter over the whole run, plus its last cumulative value.

    If the board printed TEST BOOT before its first STAT in this run (we saw it boot),
    the baseline is 0 so counts from the first second after boot are included.
    """
    ss = [(t, d) for (t, d) in log.stats() if complete(d) and _has_ints(d, (key,))]
    if not ss:
        return None, None
    seg = _segment(ss, (key,))
    boots = log.boots()
    booted_first = boots and boots[0][0] <= ss[0][0] and seg[0] is ss[0]
    base = 0 if booted_first else seg[0][1][key]
    total = seg[-1][1][key]
    return total - base, total


def _pct(x):
    return '%.2f%%' % (100.0 * x)


# ---- the checks -------------------------------------------------------------------------
def evaluate(logs, meta):
    """logs: role -> PortLog (None or missing = port not given). meta: run timeline."""
    rows = []

    def add(check, result, measured, criterion):
        rows.append(Row(check, result, str(measured), criterion))

    t0, t1 = meta['t0'], meta['t1']
    tb = meta.get('burst_t')
    present = {}

    # ports ------------------------------------------------------------------------------
    for role in ROLES:
        log = logs.get(role)
        crit = 'port opens, STAT lines arrive, no reset/disconnect during the run'
        present[role] = False
        if log is None:
            add('port.' + role, 'SKIP', 'not attached', crit)
            continue
        if log.open_error and not log.stats():
            add('port.' + role, 'FAIL', 'cannot open %s: %s' % (log.port, log.open_error), crit)
            continue
        ss = log.stats()
        if not ss:
            hint = ('is DIAG_STATS 1 and LPUART1 on this port?' if role == 'stm'
                    else 'is the test build flashed (pio run -e %s -t upload)?' % (
                        {'left': 'left_stick_test', 'right': 'right_stick_test', 'hub': 'hub_test'}[role]))
            add('port.' + role, 'FAIL', 'no STAT lines (%d text lines); %s' % (len(log.lines), hint), crit)
            continue
        full = [(t, d) for t, d in ss if complete(d)]
        if not full:
            kind = ss[-1][1].get('_kind')
            lack = [k for k in CONTRACT_KEYS.get(kind, ()) if k not in ss[-1][1]]
            add('port.' + role, 'FAIL', '%d STAT lines, none complete; missing keys: %s' % (
                len(ss), ' '.join(lack) or '?'), crit)
            continue
        present[role] = True
        problems = []
        tms = [d['t_ms'] for _, d in full]
        restarts = sum(1 for i in range(1, len(tms)) if tms[i] < tms[i - 1])
        if restarts:
            problems.append('board restarted %dx during the run' % restarts)
        rb = meta.get('reboot_t')
        unexpected = [t for t in log.disconnects if not (rb is not None and rb <= t <= rb + 10)]
        if unexpected:
            problems.append('port disconnected at ' + ', '.join('+%.1fs' % t for t in unexpected))
        if ss[-1][0] < meta['end'] - 3.0:
            problems.append('STAT lines stopped at +%.1fs' % ss[-1][0])
        m = '%d STAT lines' % len(full) + (' (+%d incomplete)' % (len(ss) - len(full)) if len(ss) > len(full) else '')
        add('port.' + role, 'FAIL' if problems else 'PASS', m + ('; ' + '; '.join(problems) if problems else ''), crit)

    L, R, H, S = (logs.get(r) if present[r] else None for r in ROLES)
    stick_logs = {'left': L, 'right': R}

    # identity ---------------------------------------------------------------------------
    boot = {}
    for role, kind, want_role, want_id in STICKS:
        crit = 'boot role=%s id=%d (and STAT stick=%s)' % (want_role, want_id, kind)
        log = stick_logs[role]
        if log is None:
            add('identity.' + role, 'SKIP', 'not attached', crit)
            continue
        kinds = sorted({d.get('_kind') for _, d in log.stats()})
        bs = log.boots()
        b = bs[-1][1] if bs else None
        if b is not None:
            boot[role] = b
        problems = []
        if kinds != [kind]:
            problems.append('STAT says stick=%s' % '/'.join(str(k) for k in kinds))
        if b is None:
            if problems:
                add('identity.' + role, 'FAIL', '; '.join(problems), crit)
            else:
                add('identity.' + role, 'SKIP', 'no TEST BOOT line seen (use --reboot); STAT says stick=%s' % kind, crit)
            continue
        if b.get('role') != want_role or b.get('id') != want_id:
            problems.insert(0, 'wrong identity')
        add('identity.' + role, 'FAIL' if problems else 'PASS',
            'role=%s id=%s' % (b.get('role'), b.get('id')) + ('; ' + '; '.join(problems) if problems else ''), crit)

    bl, br = boot.get('left'), boot.get('right')
    crit = 'left mac != right mac'
    if bl and br:
        ml, mr = str(bl.get('mac', '')).upper(), str(br.get('mac', '')).upper()
        ok = ml and mr and ml != mr
        add('identity.macs_distinct', 'PASS' if ok else 'FAIL', 'L=%s R=%s' % (ml or '?', mr or '?'), crit)
    else:
        add('identity.macs_distinct', 'SKIP', 'need TEST BOOT from both sticks', crit)

    crit = "both sticks' hub= equal the hub's mac="
    hub_boot = H.boots()[-1][1] if H is not None and H.boots() else None
    stick_hubs = {r: str(b.get('hub', '')).upper() for r, b in boot.items() if b}
    if not stick_hubs:
        add('identity.hub_mac', 'SKIP', 'no stick TEST BOOT line', crit)
    elif hub_boot is not None:
        hm = str(hub_boot.get('mac', '')).upper()
        bad = [r for r, v in stick_hubs.items() if v != hm]
        missing = [r for r, _, _, _ in STICKS if r not in stick_hubs]
        m = 'hub mac=%s; ' % hm + ' '.join('%s hub=%s' % (r, v) for r, v in sorted(stick_hubs.items()))
        if bad:
            add('identity.hub_mac', 'FAIL', m, crit)
        elif missing:
            add('identity.hub_mac', 'SKIP', m + '; no boot line from ' + ','.join(missing), crit)
        else:
            add('identity.hub_mac', 'PASS', m, crit)
    else:
        vals = sorted(set(stick_hubs.values()))
        m = ' '.join('%s hub=%s' % (r, v) for r, v in sorted(stick_hubs.items()))
        if len(vals) > 1:
            add('identity.hub_mac', 'FAIL', m + ' (sticks point at different hubs)', crit)
        else:
            why = 'hub not attached' if H is None else 'no hub TEST BOOT line'
            add('identity.hub_mac', 'INFO', m + ' (%s, not verified)' % why, crit)

    # peers ------------------------------------------------------------------------------
    crit = 'peer=ok on both sticks'
    if not boot:
        add('peers.sticks', 'SKIP', 'no stick TEST BOOT line', crit)
    else:
        m = ' '.join('%s peer=%s' % (r, b.get('peer')) for r, b in sorted(boot.items()))
        bad = any(b.get('peer') != 'ok' for b in boot.values())
        if bad:
            add('peers.sticks', 'FAIL', m, crit)
        elif len(boot) < 2:
            add('peers.sticks', 'SKIP', m + ' (only one stick)', crit)
        else:
            add('peers.sticks', 'PASS', m, crit)

    crit = 'hub L_peer=ok and R_peer=ok'
    hs = last_stat(H, ('L_peer', 'R_peer'))
    if hs is None:
        add('peers.hub', 'SKIP', 'hub not attached' if H is None else 'no L_peer/R_peer in hub STAT', crit)
    else:
        ok = hs['L_peer'] == 'ok' and hs['R_peer'] == 'ok'
        add('peers.hub', 'PASS' if ok else 'FAIL', 'L_peer=%s R_peer=%s' % (hs['L_peer'], hs['R_peer']), crit)

    # stick hardware and radio (INFO) ----------------------------------------------------
    stick_rate = {}
    stick_ok_ratio = {}
    for role, kind, _, _ in STICKS:
        log = stick_logs[role]
        if log is None:
            continue
        b = boot.get(role) or {}
        st = last_stat(log, ('imu',)) or {}
        i2c_err = session_counter(log, 'i2c_err', meta)[0]
        m = 'boot imu=%s drv=%s i2c=%s; STAT imu=%s; i2c_err +%s' % (
            b.get('imu', '?'), b.get('drv', '?'), b.get('i2c', '?'), st.get('imu', '?'),
            '?' if i2c_err is None else i2c_err)
        if st.get('imu') == 'synthetic' or b.get('imu') == 'missing':
            m += ' -- IMU not found, stick sends synthetic samples (radio path still tested)'
        add('hw.' + role, 'INFO', m, 'IMU/DRV2605L present (informational)')

        w = window(log, t0, t1, ('sent', 'send_ok', 'send_fail', 'send_err'))
        crit = 'stick send rate ~100/s; send_ok/send_fail from ESP-NOW callback'
        if w is None:
            add('radio.' + kind, 'INFO', 'not enough STAT lines in the window', crit)
            continue
        d = w['d']
        stick_rate[role] = d['sent'] / w['dt']
        done = d['send_ok'] + d['send_fail']
        ok_ratio = d['send_ok'] / done if done else 0.0
        stick_ok_ratio[role] = ok_ratio
        m = 'sent %.1f/s, send_ok %s, send_fail %s, send_err +%d' % (
            stick_rate[role], _pct(ok_ratio), _pct(1 - ok_ratio) if done else 'n/a', d['send_err'])
        if done and ok_ratio < 0.5:
            if H is None:
                m += ' -- expected if no hub is powered: ESP-NOW unicast gets no ACK, so every send "fails"'
            else:
                m += ' -- hub attached but not ACKing: check hub MAC / channel / power'
        add('radio.' + kind, 'INFO', m, crit)

    # steady rate and loss (hub) ---------------------------------------------------------
    hw = window(H, t0, t1, ('L_rx', 'R_rx', 'L_miss', 'R_miss', 'both_2ms', 'fwd'))
    hub_rate = {}
    for kind in ('L', 'R'):
        crit = 'hub %s_rx grows 90..110 /s' % kind
        if H is None:
            add('rate.' + kind, 'SKIP', 'hub not attached', crit)
        elif hw is None:
            add('rate.' + kind, 'FAIL', 'not enough hub STAT lines in the window', crit)
        else:
            r = hub_rate[kind] = hw['d'][kind + '_rx'] / hw['dt']
            add('rate.' + kind, 'PASS' if 90 <= r <= 110 else 'FAIL', '%.1f/s over %.1fs' % (r, hw['dt']), crit)

    crit = '(L_miss+R_miss)/(L_rx+R_rx+L_miss+R_miss) < 1%'
    if H is None:
        add('loss', 'SKIP', 'hub not attached', crit)
    elif hw is None:
        add('loss', 'FAIL', 'not enough hub STAT lines in the window', crit)
    else:
        d = hw['d']
        miss = d['L_miss'] + d['R_miss']
        tot = d['L_rx'] + d['R_rx'] + miss
        if tot <= 0:
            add('loss', 'FAIL', 'no packets reached the hub', crit)
        else:
            frac = miss / tot
            add('loss', 'PASS' if frac < 0.01 else 'FAIL',
                '%s (L_miss +%d, R_miss +%d of %d)' % (_pct(frac), d['L_miss'], d['R_miss'], tot), crit)

    # echo -------------------------------------------------------------------------------
    hub_echo = (last_stat(H, ('echo',)) or {}).get('echo') if H is not None else None
    for role, kind, _, _ in STICKS:
        crit = 'echo_rx/send_ok >= 98% and rtt_us_avg < 10000'
        log = stick_logs[role]
        if log is None:
            add('echo.' + kind, 'SKIP', 'stick not attached', crit)
            continue
        w = window(log, t0, t1, ('send_ok', 'echo_rx', 'rtt_us_avg'))
        if w is None:
            add('echo.' + kind, 'FAIL', 'not enough STAT lines in the window', crit)
            continue
        d = w['d']
        if H is None and stick_ok_ratio.get(role, 0) < 0.5:
            add('echo.' + kind, 'SKIP', 'no hub answering (send_ok %s)' % _pct(stick_ok_ratio.get(role, 0)), crit)
            continue
        ratio = d['echo_rx'] / d['send_ok'] if d['send_ok'] else 0.0
        b = w['b']
        m = 'echo %s (+%d/+%d), rtt avg %d us (min %s, max %s)' % (
            _pct(ratio), d['echo_rx'], d['send_ok'], b['rtt_us_avg'], b.get('rtt_us_min', '?'), b.get('rtt_us_max', '?'))
        if hub_echo == 'off':
            m += ' -- hub echo is off (type e on the hub port)'
        ok = ratio >= 0.98 and 0 < b['rtt_us_avg'] < 10000
        add('echo.' + kind, 'PASS' if ok else 'FAIL', m, crit)

    # burst ------------------------------------------------------------------------------
    via = meta.get('burst_via')
    crit_hub = 'hub {}_rx extra >= 95% of BURST_N (' + str(int(0.95 * BURST_N)) + ') vs steady rate'
    if tb is None:
        why = ('requested, but b could not be sent to any port' if meta.get('burst_requested')
               else 'not requested (--burst)')
        for kind in ('L', 'R'):
            add('burst.' + kind, 'SKIP', why, crit_hub.format(kind))
        add('burst.collisions', 'SKIP', why, 'both_2ms grows during the burst')
        for role, kind, _, _ in STICKS:
            add('burst.stick.' + kind, 'SKIP', why, 'stick bursts +1, sent extra >= 95% of BURST_N')
    else:
        bp = burst_pair(H, tb, ('L_rx', 'R_rx', 'L_miss', 'R_miss', 'both_2ms', 'bursts'))
        for kind in ('L', 'R'):
            crit = crit_hub.format(kind)
            if H is None:
                add('burst.' + kind, 'SKIP', 'hub not attached', crit)
            elif bp is None:
                add('burst.' + kind, 'FAIL', 'no hub STAT before and >= %.0fs after the burst' % BURST_SETTLE_S, crit)
            else:
                rate = hub_rate.get(kind, NOMINAL_HZ)
                extra = bp['d'][kind + '_rx'] - rate * (bp['dt'] - BURST_S)
                ok = extra >= 0.95 * BURST_N
                add('burst.' + kind, 'PASS' if ok else 'FAIL',
                    'extra %.0f of %d (%s_rx +%d in %.2fs, %s_miss +%d)' % (
                        extra, BURST_N, kind, bp['d'][kind + '_rx'], bp['dt'], kind, bp['d'][kind + '_miss']), crit)
        crit = 'both_2ms grows during the burst'
        if H is None:
            add('burst.collisions', 'SKIP', 'hub not attached', crit)
        elif bp is None:
            add('burst.collisions', 'FAIL', 'no hub STAT around the burst', crit)
        else:
            dd = bp['d']['both_2ms']
            steady = (hw['d']['both_2ms'] / hw['dt'] * bp['dt']) if hw else None
            m = 'both_2ms +%d in %.2fs' % (dd, bp['dt']) + (' (steady rate would give ~%.0f)' % steady if steady is not None else '')
            if via == 'hub':
                m += '; hub bursts +%d' % bp['d']['bursts']
            add('burst.collisions', 'PASS' if dd > 0 else 'FAIL', m, crit)
        for role, kind, _, _ in STICKS:
            crit = 'stick bursts +1, sent extra >= 95% of BURST_N (' + str(int(0.95 * BURST_N)) + ')'
            log = stick_logs[role]
            if log is None:
                add('burst.stick.' + kind, 'SKIP', 'stick not attached', crit)
                continue
            sp = burst_pair(log, tb, ('sent', 'send_ok', 'send_fail', 'bursts'))
            if sp is None:
                add('burst.stick.' + kind, 'FAIL', 'no stick STAT before and >= %.0fs after the burst' % BURST_SETTLE_S, crit)
                continue
            rate = stick_rate.get(role, NOMINAL_HZ)
            extra = sp['d']['sent'] - rate * (sp['dt'] - BURST_S)
            ok = sp['d']['bursts'] >= 1 and extra >= 0.95 * BURST_N
            add('burst.stick.' + kind, 'PASS' if ok else 'FAIL',
                'bursts +%d, sent extra %.0f (sent +%d, send_ok +%d, send_fail +%d in %.2fs)' % (
                    sp['d']['bursts'], extra, sp['d']['sent'], sp['d']['send_ok'], sp['d']['send_fail'], sp['dt']), crit)

    # hub health -------------------------------------------------------------------------
    for key in ('qdrop', 'uart_skip', 'hap_bad'):
        crit = '%s = 0 during the run' % key
        if H is None:
            add('hub.' + key, 'SKIP', 'hub not attached', crit)
            continue
        grow, total = session_counter(H, key, meta)
        if grow is None:
            add('hub.' + key, 'FAIL', 'no %s in hub STAT' % key, crit)
        else:
            add('hub.' + key, 'PASS' if grow == 0 else 'FAIL', '+%d (cumulative %d)' % (grow, total), crit)
    if H is not None:
        hs = last_stat(H) or {}
        ee = session_counter(H, 'echo_err', meta)[0]
        add('hub.info', 'INFO', 'uart_min_free=%s echo=%s echo_err +%s fwd %s' % (
            hs.get('uart_min_free', '?'), hs.get('echo', '?'), '?' if ee is None else ee,
            ('%.1f/s' % (hw['d']['fwd'] / hw['dt'])) if hw else '?'), 'informational')

    # STM32 ------------------------------------------------------------------------------
    crit = 'stm good/s within 1% of hub fwd/s'
    sw = window(S, t0, t1, ('good', 'L_rx', 'R_rx', 'L_miss', 'R_miss'))
    if S is None:
        add('stm.fwd_match', 'SKIP', 'STM32 not attached', crit)
    elif sw is None:
        add('stm.fwd_match', 'FAIL', 'not enough stm STAT lines in the window', crit)
    elif H is None or hw is None:
        add('stm.fwd_match', 'SKIP', 'good %.1f/s; hub not attached to compare' % (sw['d']['good'] / sw['dt']), crit)
    else:
        g = sw['d']['good'] / sw['dt']
        f = hw['d']['fwd'] / hw['dt']
        dev = abs(g - f) / f if f > 0 else 1.0
        add('stm.fwd_match', 'PASS' if f > 0 and dev <= 0.01 else 'FAIL',
            'good %.1f/s vs fwd %.1f/s (%s apart)' % (g, f, _pct(dev)), crit)
    for check, keys in (('stm.crc', ('crc', 'icrc')), ('stm.qdrop', ('qdrop',)), ('stm.hap_drop', ('hap_drop',))):
        crit = ' = '.join(keys) + ' = 0 during the run'
        if S is None:
            add(check, 'SKIP', 'STM32 not attached', crit)
            continue
        parts, bad, missing = [], False, False
        for k in keys:
            grow, total = session_counter(S, k, meta)
            if grow is None:
                missing = True
                parts.append('%s missing' % k)
            else:
                bad = bad or grow != 0
                parts.append('%s +%d (cumulative %d)' % (k, grow, total))
        add(check, 'FAIL' if bad or missing else 'PASS', ', '.join(parts), crit)
    if S is not None:
        parts = []
        for k in ('type', 'id', 'rst'):
            grow, total = session_counter(S, k, meta)
            parts.append('%s +%s' % (k, '?' if grow is None else grow))
        if sw:
            parts.append('L_rx %.1f/s R_rx %.1f/s L_miss +%d R_miss +%d' % (
                sw['d']['L_rx'] / sw['dt'], sw['d']['R_rx'] / sw['dt'], sw['d']['L_miss'], sw['d']['R_miss']))
        add('stm.info', 'INFO', ', '.join(parts), 'informational')

    # haptics (only counts if someone hits during the run) -------------------------------
    parts = []
    if S is not None:
        st = last_stat(S) or {}
        parts.append('stm hits_L=%s hits_R=%s hap_sent=%s' % (st.get('hits_L', '?'), st.get('hits_R', '?'), st.get('hap_sent', '?')))
    if H is not None:
        st = last_stat(H) or {}
        parts.append('hub hap_from_stm=%s relay_L=%s relay_R=%s' % (
            st.get('hap_from_stm', '?'), st.get('hap_relay_L', '?'), st.get('hap_relay_R', '?')))
    for role, kind, _, _ in STICKS:
        if stick_logs[role] is not None:
            parts.append('%s hit_rx=%s' % (kind, (last_stat(stick_logs[role]) or {}).get('hit_rx', '?')))
    if parts:
        add('haptics', 'INFO', '; '.join(parts), 'cumulative, informational')

    return rows


def format_report(rows):
    heads = ('check', 'result', 'measured', 'criterion')
    w = [max(len(h), *(len(getattr(r, h)) for r in rows)) for h in heads[:2]]
    wm = min(90, max(len('measured'), *(len(r.measured) for r in rows)))
    out = []
    line = '%-*s | %-*s | %-*s | %s' % (w[0], 'check', w[1], 'result', wm, 'measured', 'criterion')
    out.append(line)
    out.append('-' * min(len(line) + 40, 200))
    for r in rows:
        out.append('%-*s | %-*s | %-*s | %s' % (w[0], r.check, w[1], r.result, wm, r.measured, r.criterion))
    counts = {k: sum(1 for r in rows if r.result == k) for k in ('PASS', 'FAIL', 'SKIP', 'INFO')}
    verdict = 'FAIL' if counts['FAIL'] else 'PASS'
    fails = [r.check for r in rows if r.result == 'FAIL']
    out.append('')
    out.append('SUMMARY: %s -- %d PASS, %d FAIL, %d SKIP, %d INFO%s' % (
        verdict, counts['PASS'], counts['FAIL'], counts['SKIP'], counts['INFO'],
        (' (failed: ' + ', '.join(fails) + ')') if fails else ''))
    return '\n'.join(out)


# ---- live run ---------------------------------------------------------------------------
class Reader(threading.Thread):
    """One thread per port. Reopens the port if it disappears (ESP32-C3 USB re-enumerates on reset)."""

    def __init__(self, log, port, baud, t_start):
        super().__init__(daemon=True)
        self.log, self.port, self.baud, self.t_start = log, port, baud, t_start
        self.ser = None
        self.stop = threading.Event()
        self.lock = threading.Lock()

    def now(self):
        return time.monotonic() - self.t_start

    def _open(self):
        import serial
        s = serial.Serial()
        s.port = self.port
        s.baudrate = self.baud
        s.timeout = 0.1
        s.dtr = False   # DTR/RTS low: no reset, no download mode (ESP32 auto-reset / USB-JTAG)
        s.rts = False
        s.open()
        return s

    def open_first(self):
        try:
            self.ser = self._open()
            return True
        except Exception as e:  # noqa: BLE001
            self.log.open_error = str(e)
            self.log.note(self.now(), 'open failed: %s' % e)
            return False

    def run(self):
        while not self.stop.is_set():
            if self.ser is None:
                try:
                    s = self._open()
                except Exception:  # noqa: BLE001
                    time.sleep(0.25)
                    continue
                with self.lock:
                    self.ser = s
                self.log.note(self.now(), 'reconnected')
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:  # noqa: BLE001
                t = self.now()
                self.log.disconnects.append(t)
                self.log.note(t, 'disconnected: %s' % e)
                with self.lock:
                    try:
                        self.ser.close()
                    except Exception:  # noqa: BLE001
                        pass
                    self.ser = None
                time.sleep(0.25)
                continue
            if data:
                self.log.feed(data, self.now())
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:  # noqa: BLE001
                    pass
                self.ser = None

    def write(self, data):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write(data)
                self.ser.flush()
                return True
            except Exception as e:  # noqa: BLE001
                self.log.note(self.now(), 'write failed: %s' % e)
                return False

    def pulse_reset(self):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.dtr = False
                self.ser.rts = True
                time.sleep(0.1)
                self.ser.rts = False
                return True
            except Exception as e:  # noqa: BLE001
                self.log.note(self.now(), 'reset pulse failed: %s' % e)
                return False


def _wait(cond, timeout, step=0.1):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


def run_live(args):
    try:
        import serial  # noqa: F401
    except ImportError:
        print('pyserial is missing: run with ~/.platformio/penv/bin/python', file=sys.stderr)
        return 2
    t_start = time.monotonic()
    now = lambda: time.monotonic() - t_start  # noqa: E731
    logs, readers = {}, {}
    for role in ROLES:
        port = getattr(args, role)
        if not port:
            continue
        log = logs[role] = PortLog(role, port)
        r = Reader(log, port, args.baud, t_start)
        if r.open_first():
            readers[role] = r
            r.start()
            print('opened %-5s %s' % (role, port))
        else:
            print('could not open %-5s %s: %s' % (role, port, log.open_error))
    meta = {'reboot_t': None, 'burst_t': None, 'burst_via': None}

    def got_stat(roles):
        return all(logs[r].stats() for r in roles)

    try:
        if args.reboot:
            esp = [r for r in ESP_ROLES if r in readers]
            meta['reboot_t'] = now()
            for r in esp:
                readers[r].pulse_reset()
            print('reset pulse sent to: %s; waiting for TEST BOOT lines...' % (', '.join(esp) or 'none'))
            _wait(lambda: all(any(t >= meta['reboot_t'] for t, _ in logs[r].boots()) for r in esp), 10)
            _wait(lambda: got_stat(readers), 5)
            time.sleep(2.0)     # let the hub learn both sticks
        else:
            _wait(lambda: got_stat(readers), 5)
            time.sleep(1.0)
        for role, log in logs.items():
            for t, b in log.boots():
                print('  %-5s TEST BOOT %s' % (role, ' '.join('%s=%s' % kv for kv in b.items())))

        meta['t0'] = now()
        print('steady state: %d s ...' % args.duration)
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            time.sleep(min(5.0, max(0.0, end - time.monotonic())))
            print('  +%4.0fs  STAT lines: %s' % (now() - meta['t0'], ' '.join(
                '%s=%d' % (r, len(l.stats())) for r, l in logs.items())))
        meta['t1'] = now()

        if args.burst:
            meta['burst_requested'] = True
            if 'hub' in readers:
                targets, meta['burst_via'] = ['hub'], 'hub'
            else:
                targets, meta['burst_via'] = [r for r in ('left', 'right') if r in readers], 'sticks'
            meta['burst_t'] = now()
            sent = [r for r in targets if readers[r].write(b'b')]
            print('burst: sent b to %s; waiting %.0f s for counters...' % (', '.join(sent) or 'nobody', BURST_SETTLE_S))
            if not sent:
                meta['burst_t'] = None
            else:
                tb = meta['burst_t']
                _wait(lambda: all(any(t >= tb + BURST_SETTLE_S for t, _ in logs[r].stats()) for r in readers),
                      BURST_SETTLE_S + 4)
        meta['end'] = now()
    except KeyboardInterrupt:
        print('interrupted, evaluating what was captured')
        meta.setdefault('t0', now())
        meta.setdefault('t1', now())
        meta['end'] = now()
    finally:
        for r in readers.values():
            r.stop.set()
        for r in readers.values():
            r.join(timeout=1.0)

    rows = evaluate(logs, meta)
    report = format_report(rows)
    print()
    print(report)

    logdir = args.logdir or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs',
                                         datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
    try:
        os.makedirs(logdir, exist_ok=True)
        for role, log in logs.items():
            with open(os.path.join(logdir, role + '.raw'), 'wb') as f:
                f.write(bytes(log.raw))
            with open(os.path.join(logdir, role + '.log'), 'w') as f:
                f.write('# port %s\n' % log.port)
                items = [(t, '    ' + s) for t, s in log.lines] + [(t, '### ' + s) for t, s in log.notes]
                for t, s in sorted(items, key=lambda x: x[0]):
                    f.write('[+%8.3f] %s\n' % (t, s))
        with open(os.path.join(logdir, 'report.txt'), 'w') as f:
            f.write(report + '\n')
        with open(os.path.join(logdir, 'meta.json'), 'w') as f:
            json.dump({'args': vars(args), 'meta': meta}, f, indent=1, default=str)
        print('logs: %s' % logdir)
    except OSError as e:
        print('could not write logs to %s: %s' % (logdir, e), file=sys.stderr)
    return 1 if any(r.result == 'FAIL' for r in rows) else 0


# ---- selftest ---------------------------------------------------------------------------
MAC_L, MAC_R, MAC_HUB = 'AC:27:6E:7D:6C:A4', '1C:DB:D4:EA:E6:68', 'B0:3F:D3:51:EC:AC'


def synth_run(cfg):
    """Build PortLogs from synthetic serial text, fed in random chunks like a real port."""
    rng = random.Random(cfg.get('seed', 1))
    boards = cfg['boards']
    T_END = 30.0
    meta = {'reboot_t': 0.3 if cfg.get('boot', True) else None, 't0': 4.0, 't1': 24.0,
            'burst_t': 24.5 if cfg.get('burst', True) else None,
            'burst_via': ('hub' if 'hub' in boards else 'sticks') if cfg.get('burst', True) else None,
            'end': T_END}
    tb = meta['burst_t']
    boot_t = 0.5 if cfg.get('boot', True) else -100.0     # without --reboot: booted long ago
    loss = cfg.get('loss', 0.0)
    burst_loss = cfg.get('burst_loss', 0.0)
    hub_on_air = cfg.get('hub_on_air', True)

    def sent_at(t):
        steady = max(0.0, t - boot_t) * NOMINAL_HZ
        burst = 0.0
        if tb is not None and t > tb + 0.05:
            frac = min(1.0, (t - tb - 0.05) / BURST_S)
            steady -= frac * BURST_S * NOMINAL_HZ       # burst replaces the 10 ms stream
            burst = frac * BURST_N
        return steady, burst

    lines = {r: [] for r in boards}
    # boot noise, boot lines (printed twice, as the firmware does)
    for role, kind, want_role, want_id in STICKS:
        if role not in boards:
            continue
        lines[role].append((0.45, 'ESP-ROM:esp32c3-api1-20210207\r\nbuild:Mar 01 2021\xff\xfe'))
        if cfg.get('boot', True):
            rid = cfg.get(role + '_id', want_id)
            mac = cfg.get(role + '_mac', MAC_L if role == 'left' else MAC_R)
            hubm = cfg.get(role + '_hub', MAC_HUB)
            imu = cfg.get(role + '_imu', 'ok')
            b = 'TEST BOOT role=%s id=%d mac=%s hub=%s ch=1 peer=ok imu=%s drv=ok i2c=0x5A,0x68' % (
                want_role, rid, mac, hubm, imu)
            lines[role].append((0.6, b))
            lines[role].append((3.6, b))
        lines[role].append((1.0, '[stick] ESP-NOW ready, stats print once a second'))
    if 'hub' in boards and cfg.get('boot', True):
        lines['hub'].append((0.7, 'rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)'))
        lines['hub'].append((0.8, 'TEST BOOT role=HUB mac=%s ch=1 uart=460800' % MAC_HUB))

    phase = {'left': 0.13, 'right': 0.61, 'hub': 0.37, 'stm': 0.82}
    for role in boards:
        k = 0
        while True:
            t = max(boot_t, 0.0) + 1.0 + k + phase[role] + rng.uniform(-0.02, 0.02)
            k += 1
            if t > T_END:
                break
            t_ms = int((t - boot_t) * 1000) + rng.randint(-3, 3)
            sl, bl = sent_at(t)
            sent = int(sl + bl)
            if role in ('left', 'right'):
                kind = 'L' if role == 'left' else 'R'
                if cfg.get('swap_kind') and role == 'right':
                    kind = 'L'
                if hub_on_air:
                    fail = int(sent * 0.001)
                else:
                    fail = sent
                ok = sent - fail
                echo = int(int(sl) * (1 - fail / max(sent, 1)) * cfg.get('echo_ratio', 0.995)) if hub_on_air else 0
                rtt = cfg.get('rtt', 2600) if echo else 0
                active = tb is not None and tb + 0.05 < t < tb + 0.05 + BURST_S
                bursts = 1 if tb is not None and t > tb + 0.05 else 0
                imu = 'synthetic' if cfg.get(role + '_imu') == 'missing' else 'ok'
                lines[role].append((t, 'STAT stick=%s t_ms=%d sent=%d send_ok=%d send_fail=%d send_err=0 echo_rx=%d '
                                       'rtt_us_min=%d rtt_us_avg=%d rtt_us_max=%d hit_rx=0 bursts=%d burst=%s imu=%s i2c_err=0'
                                    % (kind, t_ms, sent, ok, fail, echo, rtt and 1800, rtt, rtt and 9000, bursts,
                                       'active' if active else 'idle', imu)))
            elif role == 'hub':
                f = {}
                for kind in ('L', 'R'):
                    rx = int(sl * (1 - loss) + bl * (1 - burst_loss))
                    f[kind + '_rx'] = rx
                    f[kind + '_miss'] = sent - rx
                    f[kind + '_gap'] = (sent - rx) // 2
                both = int(max(0.0, t - boot_t) * 38 + (bl * 0.9))
                qdrop = cfg.get('qdrop', 0) if t > 12 else 0
                fwd = f['L_rx'] + f['R_rx'] - qdrop
                lines[role].append((t, 'STAT hub t_ms=%d L_rx=%d L_gap=%d L_miss=%d L_dup=0 L_peer=ok '
                                       'R_rx=%d R_gap=%d R_miss=%d R_dup=0 R_peer=ok both_2ms=%d qdrop=%d fwd=%d '
                                       'uart_skip=0 uart_min_free=900 echo=on echo_tx=%d echo_err=0 hap_from_stm=0 '
                                       'hap_relay_L=0 hap_relay_R=0 hap_bad=0 bursts=%d'
                                    % (t_ms, f['L_rx'], f['L_gap'], f['L_miss'], f['R_rx'], f['R_gap'], f['R_miss'],
                                       both, qdrop, fwd, fwd, 1 if tb is not None and t > tb else 0)))
            elif role == 'stm':
                rx = int(sl * (1 - loss) + bl * (1 - burst_loss))
                good = 2 * rx - cfg.get('qdrop', 0) * (t > 12)
                crc = cfg.get('stm_crc', 0) if t > 15 else 0
                lines[role].append((t, 'STAT stm t_ms=%d rx_bytes=%d good=%d crc=%d icrc=0 type=0 id=0 qdrop=0 '
                                       'L_rx=%d R_rx=%d L_gap=0 L_miss=0 R_gap=0 R_miss=0 rst=1 hits_L=0 hits_R=0 '
                                       'hap_sent=0 hap_drop=0 play_kick=0 play_snare=0 play_hat=0 play_tom=0 '
                                       'play_crash=0 play_double=0\r'
                                    % (t_ms, good * 21, good, crc, rx, rx)))
            if k == 6:      # garbage: debug text, a truncated STAT line, a lookalike word
                lines[role].append((t + 0.01, 'STATUS: debug line that is not a stat'))
                lines[role].append((t + 0.02, 'STAT hub t_ms=99999 L_rx=' if role == 'hub' else 'STAT stick=Q x=1'))
                lines[role].append((t + 0.03, '\x00\x00\x7f garbage \xc3\x28'))

    logs = {}
    for role in ROLES:
        if role not in boards:
            continue
        log = logs[role] = PortLog(role, '/dev/selftest-' + role)
        for t, text in sorted(lines[role], key=lambda x: x[0]):
            data = (text + '\n').encode('utf-8', 'replace')
            cuts = sorted(rng.sample(range(1, len(data)), min(2, len(data) - 1)))
            prev = 0
            for c in cuts + [len(data)]:
                log.feed(data[prev:c], t)
                prev = c
    return logs, meta


SELFTEST_CASES = [
    ('healthy, all four boards, burst via hub',
     {'boards': ROLES},
     {'port.left': 'PASS', 'port.right': 'PASS', 'port.hub': 'PASS', 'port.stm': 'PASS',
      'identity.left': 'PASS', 'identity.right': 'PASS', 'identity.macs_distinct': 'PASS',
      'identity.hub_mac': 'PASS', 'peers.sticks': 'PASS', 'peers.hub': 'PASS',
      'rate.L': 'PASS', 'rate.R': 'PASS', 'loss': 'PASS', 'echo.L': 'PASS', 'echo.R': 'PASS',
      'burst.L': 'PASS', 'burst.R': 'PASS', 'burst.collisions': 'PASS',
      'burst.stick.L': 'PASS', 'burst.stick.R': 'PASS',
      'hub.qdrop': 'PASS', 'hub.uart_skip': 'PASS', 'hub.hap_bad': 'PASS',
      'stm.fwd_match': 'PASS', 'stm.crc': 'PASS', 'stm.qdrop': 'PASS', 'stm.hap_drop': 'PASS'},
     True),
    ('unhealthy: right id=0, 5% loss, qdrop=3, echo 90%, 20% burst loss, stm crc=2',
     {'boards': ROLES, 'right_id': 0, 'loss': 0.05, 'qdrop': 3, 'echo_ratio': 0.90,
      'burst_loss': 0.20, 'stm_crc': 2},
     {'identity.left': 'PASS', 'identity.right': 'FAIL', 'rate.L': 'PASS', 'rate.R': 'PASS',
      'loss': 'FAIL', 'echo.L': 'FAIL', 'echo.R': 'FAIL', 'burst.L': 'FAIL', 'burst.R': 'FAIL',
      'hub.qdrop': 'FAIL', 'hub.uart_skip': 'PASS', 'stm.crc': 'FAIL', 'stm.fwd_match': 'PASS'},
     False),
    ('sticks only, no hub on the air, burst typed on the sticks, right IMU missing',
     {'boards': ('left', 'right'), 'hub_on_air': False, 'right_imu': 'missing'},
     {'port.hub': 'SKIP', 'port.stm': 'SKIP', 'identity.left': 'PASS', 'identity.right': 'PASS',
      'identity.macs_distinct': 'PASS', 'identity.hub_mac': 'INFO', 'peers.sticks': 'PASS',
      'radio.L': 'INFO', 'radio.R': 'INFO', 'hw.right': 'INFO', 'rate.L': 'SKIP', 'loss': 'SKIP',
      'echo.L': 'SKIP', 'echo.R': 'SKIP', 'burst.L': 'SKIP', 'burst.stick.L': 'PASS',
      'burst.stick.R': 'PASS', 'hub.qdrop': 'SKIP', 'stm.fwd_match': 'SKIP'},
     True),
    ('misconfigured: both sticks same MAC, right hub= wrong, right port prints stick=L',
     {'boards': ('left', 'right', 'hub'), 'right_mac': MAC_L, 'right_hub': '11:22:33:44:55:66',
      'swap_kind': True},
     {'identity.left': 'PASS', 'identity.right': 'FAIL', 'identity.macs_distinct': 'FAIL',
      'identity.hub_mac': 'FAIL', 'rate.L': 'PASS'},
     False),
    ('no --reboot (no boot lines), no burst, sticks + hub',
     {'boards': ('left', 'right', 'hub'), 'boot': False, 'burst': False},
     {'identity.left': 'SKIP', 'identity.right': 'SKIP', 'identity.macs_distinct': 'SKIP',
      'identity.hub_mac': 'SKIP', 'peers.sticks': 'SKIP', 'peers.hub': 'PASS', 'rate.L': 'PASS',
      'loss': 'PASS', 'echo.L': 'PASS', 'burst.L': 'SKIP', 'hub.qdrop': 'PASS'},
     True),
]


def selftest():
    # parser unit checks
    bad = 0
    p = parse_line('\x00junk STAT stick=L t_ms=5 sent=10 imu=ok i2c=0x5A,0x68 broken')
    if not (p and p[0] == 'stat' and p[1]['_kind'] == 'L' and p[1]['sent'] == 10 and p[1]['i2c'] == '0x5A,0x68'):
        print('parser check 1 failed: %r' % (p,))
        bad += 1
    if parse_line('STATUS ok') is not None or parse_line('STAT stick=Q a=1') is not None:
        print('parser check 2 failed')
        bad += 1
    p = parse_line('rst:0x1 TEST BOOT role=HUB mac=B0:3F:D3:51:EC:AC ch=1 uart=460800')
    if not (p and p[0] == 'boot' and p[1]['role'] == 'HUB' and p[1]['uart'] == 460800):
        print('parser check 3 failed: %r' % (p,))
        bad += 1

    for name, cfg, expect, no_fail in SELFTEST_CASES:
        logs, meta = synth_run(cfg)
        rows = evaluate(logs, meta)
        got = {r.check: r.result for r in rows}
        mism = [(k, v, got.get(k)) for k, v in expect.items() if got.get(k) != v]
        any_fail = any(r.result == 'FAIL' for r in rows)
        if no_fail and any_fail:
            mism.append(('(no FAIL expected)', 'none', ','.join(r.check for r in rows if r.result == 'FAIL')))
        if not no_fail and not any_fail:
            mism.append(('(FAIL expected)', 'some', 'none'))
        print('=== selftest: %s' % name)
        print(format_report(rows))
        if mism:
            bad += 1
            for k, want, have in mism:
                print('!!! MISMATCH %s: expected %s, got %s' % (k, want, have))
        else:
            print('--- case OK (%d expected outcomes matched)' % len(expect))
        print()
    print('SELFTEST %s' % ('PASSED' if bad == 0 else 'FAILED (%d problems)' % bad))
    return 0 if bad == 0 else 1


# ---- main -------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description='Haptic drumstick pipeline test (TESTING.md section 6).')
    ap.add_argument('--left', help='left stick serial port (left_stick_test build)')
    ap.add_argument('--right', help='right stick serial port (right_stick_test build)')
    ap.add_argument('--hub', help='hub (disk1) serial port (hub_test build)')
    ap.add_argument('--stm', help='STM32 ST-Link virtual COM port (DIAG_STATS 1)')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--duration', type=float, default=20.0, help='steady-state window in seconds (default 20)')
    ap.add_argument('--burst', action='store_true',
                    help='after steady state send b to the hub (or to each stick if no hub port)')
    ap.add_argument('--reboot', action='store_true',
                    help='reset the sticks and hub with an RTS pulse first, to capture TEST BOOT lines')
    ap.add_argument('--logdir', help='where to save raw per-port logs (default tools/logs/<timestamp>/)')
    ap.add_argument('--selftest', action='store_true', help='run the parser/evaluator on synthetic logs')
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if not any(getattr(args, r) for r in ROLES):
        ap.error('give at least one of --left/--right/--hub/--stm (or --selftest)')
    if args.duration < 3:
        ap.error('--duration must be at least 3 s (STAT lines come once a second)')
    return run_live(args)


if __name__ == '__main__':
    sys.exit(main())
