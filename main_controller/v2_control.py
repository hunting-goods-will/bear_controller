"""Controller v2 control logic (V2_ARCHITECTURE v1.5 §4-§7, amended by STAGE2_SPECS v1.0).
PURE: no bus, no I/O, no clock.

v2.1 (Dec 4, Opus; V2_1_SPEC v1.0, OK'd by Sam "yes to all"; Claude Code reviews):
  1. R_hat is unchanged (A5: 0 above the highest stored reading). The LIFT law caps the model
     term so that a lift approaching that angle at its present speed reaches 0 there falling
     at TOP_FALL_NM_S (V2_1_SPEC's K_TOP taper failed S-a; see V2_1_BUILD).
  2. HOLD starts from a pick-up prior: integ0 = min(ceiling, max(SETTLE command, P0)),
     P0 = prediction at the anchor - MARGIN - PICKUP_UNDER (beyond the stored readings it tapers
     at K_TOP_NM_PER_DEG: Learner.pickup_predict), from today's readings, else from the
     wearer's earlier-day learner file (Controller(prior=...), same probe level only). Any
     load-change event, or evidence that the file predicts > LOAD_DROP_NM more than a reading /
     an upper bound today, switches the earlier-day prior off for the day (saved as 'prior_off').
  3. With a prior, the integral's input saturates at INTEG_SAT_PRIOR_DEG once PICKUP_FULL_INTEG_S
     after HOLD entry (the discarded creep cycle); before that it keeps >= P0 (PICKUP_FLOOR), and
     the creep eases in from CREEP_START_S (all holds). The speed rule counts
     LOWER_SPEED_COUNT_S of the last LOWER_SPEED_S.
  4. A sag-rule LOWER fades at SAG_FADE_NM_S; one sample past SAG_FADE_FAST_RAD_S down (or past
     LATCH_ON_RAD_S up) switches it to 0 (run_v2's 20 N m/s fall limit). Other LOWERs: 0 at once.
  5. After the reading, the mean of u_meas over the last whole creep period (checked every
     DROP_CHECK_S) is an upper bound: observe_upper(..., 'hold_drop').
  6. Latch debounce (LATCH_OFF_DEBOUNCE_S, LATCH_ON_DEBOUNCE_S).
  Interface additions: Controller(..., prior=None); prior_note; LOG_FIELDS + 'prior';
  events ('prior', ...) and ('fade', ...); learner_state() adds 'level' and 'prior_off'.
  A resume file recording a different probe level is not loaded (v2.0 files have no level: loaded).
v2.1.1 (Dec 4, after Claude Code's review): the earlier-day prior is also judged by its pick-up
prediction, and an UNLOAD of a hold started from it switches it off; the slow fade never asks for
more than u_prev; SETTLE -> LIFT also latches at once past LATCH_ON_FAST_RAD_S (a fast re-lift
inside the 30 ms debounce could trip the 1 rad/s upward-speed check); bench hooks reset
off_frozen and fade_slow.

STAGE2 (Nov 29, Opus; Fable no longer available, Claude Code reviews): the learner is the
residual envelope (1a) and the lift law works in G-space with the PROBE's level (1b). No level
identification from holds, no arm value A, no RIG or sin(vest) in any control term. Readings
take cycles 2-3 (~12 s). Interface changes: Controller(..., level=0) takes the probe's level
(0 = unknown); LOG_FIELDS and the learner events changed (see below); learner files are v2.
The rest of this contract (states, hold law, creep, UNLOAD, checks 1-6) is unchanged.

INTERFACE CONTRACT (fixed by run_v2.py; written Nov 11 by Opus, implemented by Fable; V2 v1.5)
--------------------------------------------------------------------------------------------
run_v2.py owns: the bus, sensing (position-derived velocity/acceleration), every V2 §8
trip, the shaping chain (rate limit on the final output, taper, thermal derate, command
cap), FAULT (= the run ends), logging. This module owns everything else: the state
machine (IDLE, LIFT, SETTLE, HOLD, LOWER; never FAULT), the hold law with anchor, creep
and UNLOAD, the reading and its six checks, the learner (residual envelope, load-change
clear, margin) and the assist law.

    Controller(cap_a: float, alpha: float, resume: dict | None = None)
        cap_a: the run's command cap (5.5 or 8.0 A); alpha in v2_params.ALPHA_STEPS.
        resume: what learner_state() returned at the end of an earlier run today (same
        wearer), or None. Only the learner's readings carry over (v2 format; the level comes
        from the probe each run); the state machine always starts in IDLE. Must tolerate a malformed or
        empty dict by starting fresh (never raise).
        alpha == 0 is the hold-only session: LIFT requests zero torque (no k_f help either);
        the learner still runs and reports events (shadow mode).

    LOG_FIELDS: tuple of str   # names of the floats in Out.log, fixed for the run; must
                               # include 'level' (probe level, 0 = unknown), 'n_read',
                               # 'band_u', 'anchor_deg', 'sp_deg', 'integ', 'R_hat'

    step(m: dict) -> Out       # called once per 2 ms cycle (worn, and bench 'ctrl' phases)
        m['t']        s since enable (monotonic)          m['dt']      s, this cycle (2-10 ms)
        m['act_deg']  actuator angle, deg                 m['vest_deg'] = act_deg + 72
        m['vel']      rad/s, position-derived, filtered 10 ms, + = up
        m['acc']      rad/s^2, same filter on the derivative
        m['u_meas']   KT * measured iq, N m
        m['u_prev']   the torque ACTUALLY output last cycle after shaping, N m (use it for
                      the bumpless SETTLE freeze and the HOLD start)
        (readings use m['u_meas']: the tables and the Nov 10 bias were measured from
         present_iq, so the reading must be too; V2 §6.1)
        m['derate']   thermal derate factor 0..1 (for the effective ceiling)
        m['cap_a']    = cap_a

    Out = namedtuple('Out', 'tau state log events')
        tau     requested torque, N m, finite and >= 0 (run_v2 trips on anything else)
        state   one of v2_params.IDLE/LIFT/SETTLE/HOLD/LOWER
        log     tuple of floats, len(LOG_FIELDS)
        events  list of tuples (kind: str, data: dict) for this cycle, e.g.
                ('transition', {'from':..,'to':..,'why':..}),
                ('reading', {'vest_deg':.., 'u':.., 'accepted':bool, 'failed':[check numbers]}),
                ('load_change', {...}), ('resume', {...}), ('unload', {...})

    learner_state() -> dict             # JSON-serialisable; run_v2 saves it after every run

    bench_begin_hold(m: dict) -> None   # bench only: enter HOLD now, anchor = m['vest_deg'],
                                        # bumpless from m['u_prev'] (no up-stroke on the bench)
    bench_end_hold() -> None            # bench only: leave HOLD -> IDLE, discard a reading
                                        # in progress; the learner keeps its readings

Rules the run loop relies on: step() never raises on finite inputs; never returns a
negative or non-finite tau; never returns a state outside the five above; does not
implement any V2 §8 trip; reads every number from v2_params (no literals).

IMPLEMENTATION NOTES (Fable, Nov 11) -- where the spec left a choice:
  * One reading per hold (cycles 4-6 of the creep). The creep keeps running for the rest
    of the hold (the regime the bench proved and the UNLOAD thresholds were set on).
  * Creep = anchor + env * amp * sin(2 pi f tau); feedforward = env * gain * f_ref *
    sign(cos), slewed at 4 N m/s both ways: the bench instrument's waveform
    (hold_bench_test.py), upward-only here.
  * Travel (check 2) per averaged cycle: up = max(theta) - anchor, down = anchor - min(theta).
  * Headroom (check 5) is judged on every sample of cycles 4-6, on the larger of the
    request and the torque actually output.
  * SETTLE -> LIFT when the latch fires again (not in the V2 §4 table; without it a wearer
    who resumes a lift within 1 s would be in SETTLE with a frozen positive command, where
    the 1 rad/s cuff-lost trip applies). [proposal]
  * w(theta_dot) is the Phase 1 blend (controller.blend) over LATCH_OFF..BLEND_HI.
"""
import math
from collections import deque, namedtuple

from main_controller import v2_params as P
from main_controller.controller import blend, KT

Out = namedtuple('Out', 'tau state log events')

NAN = float('nan')
D2R = math.pi / 180.0


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _level_of(d):
    """The probe level a learner file records: 1-3, 0 (unknown), None (v2.0 file: not recorded),
    or False (malformed)."""
    if 'level' not in d:
        return None
    lv = d['level']
    if isinstance(lv, bool) or not isinstance(lv, int) or lv not in (0,) + tuple(P.LEVELS):
        return False
    return lv


# =============================================================================================
# Learner (V2 §6.2-6.5). Same logic as sim/nov8/learner_final.py + the C1 margin.
# =============================================================================================
class Learner:
    """Residual envelope (STAGE2_SPECS v1.0 1a/1b). No level identification, no arm value.

    readings: accepted (vest_deg, u), newest last, <= STORE_N.
    level:    the PROBE's level (0 = unknown). It never comes from holds.
    """

    def __init__(self, resume=None, level=0):
        self.readings = []
        self.level = int(level) if level in P.LEVELS else 0
        self.resumed = False
        self.load_note = 'none'
        if resume is not None:
            self.resumed = self._load(resume)

    # -- persistence ---------------------------------------------------------------------
    def state(self):
        return {'version': 2, 'level': self.level,
                'readings': [[float(t), float(u)] for t, u in self.readings]}

    def _load(self, d):
        """True if d was a valid v2 learner state; anything else (v1 included) starts fresh.
        v2.1: a file that records a different known probe level is not loaded (its readings were
        taken on another spring); a v2.0 file (no level) loads as before."""
        self.load_note = 'invalid'
        try:
            if not isinstance(d, dict) or d.get('version') != 2:
                return False
            lv = _level_of(d)
            if lv is False:
                return False
            if lv and self.level and lv != self.level:
                self.load_note = f'level changed (file L{lv}, probe L{self.level})'
                return False
            r = d.get('readings')
            if not isinstance(r, list) or len(r) > P.STORE_N:
                return False
            lo, hi = P.WINDOW_VEST_DEG
            out = []
            for x in r:
                if not (isinstance(x, (list, tuple)) and len(x) == 2 and _num(x[0]) and _num(x[1])):
                    return False
                if not lo <= x[0] <= hi or abs(x[1]) > 50.0:
                    return False
                out.append((float(x[0]), float(x[1])))
            self.readings = out
            self.load_note = 'ok' if lv is not None else 'ok (no level recorded)'
            return True
        except Exception:                                    # noqa: BLE001
            self.readings = []
            return False

    @staticmethod
    def _band(vest_deg):
        return int((vest_deg - P.WINDOW_VEST_DEG[0]) // P.BIN_DEG)

    # -- the update: one accepted reading ----------------------------------------------------
    def add(self, vest_deg, u):
        """Returns a list of events."""
        ev = []
        b = self._band(vest_deg)
        # Load change (STAGE2 1a, amendment A4): the new reading sits more than LOAD_DROP_NM
        # below what the stored readings predict at its angle (its band's value, or the
        # envelope's prediction there), so a tool was set down: clear every band.
        pred = [x for x in (self.band_value(b), self._predict(vest_deg)) if x is not None]
        if pred and u < max(pred) - P.LOAD_DROP_NM:
            ev.append(('load_change', {'band': b, 'vest_deg': round(vest_deg, 2), 'u': round(u, 3),
                                       'predicted': round(max(pred), 3),
                                       'cleared': len(self.readings)}))
            self.readings = []
        self.readings.append((float(vest_deg), float(u)))
        self.readings = self.readings[-P.STORE_N:]
        return ev

    def observe_upper(self, vest_deg, u_upper, why):
        """Evidence that the residual at vest_deg is at most u_upper (a hold that did not slide
        down; an UNLOAD). If the stored readings predict more than u_upper + LOAD_DROP_NM
        there, the load has dropped (tool set down): clear every band (amendment A6)."""
        pred = [x for x in (self.band_value(self._band(vest_deg)), self._predict(vest_deg))
                if x is not None]
        # An UNLOAD always clears: the arm rose because the load fell (a tool put down, a press
        # let go), wherever the hold was. A hold that could not slide down clears only if the
        # stored readings predict clearly more there.
        if self.readings and (why == 'unload'
                              or (pred and max(pred) > u_upper + P.LOAD_DROP_NM)):
            n = len(self.readings)
            self.readings = []
            return [('load_change', {'why': why, 'vest_deg': round(vest_deg, 2),
                                     'u_upper': round(u_upper, 3),
                                     'predicted': round(max(pred), 3) if pred else None,
                                     'cleared': n})]
        return []

    def band_value(self, b):
        """Highest stored reading in band b (no margin), or None."""
        vals = [u for t, u in self.readings if self._band(t) == b]
        return max(vals) if vals else None

    def envelope(self):
        """[(vest_deg, u)] the highest reading per band, sorted by angle (no margin)."""
        best = {}
        for t, u in self.readings:
            b = self._band(t)
            if b not in best or u > best[b][1]:
                best[b] = (t, u)
        return [best[b] for b in sorted(best)]

    # -- what the assist and the hold ceiling use --------------------------------------------
    def _predict(self, vest_deg):
        """The stored readings' value at an angle, NO margin, or None where they say nothing
        (level unknown and outside the read range, or no readings)."""
        r = self._estimate(vest_deg, 0.0)
        return r

    def pickup_predict(self, vest_deg):
        """v2.1 item 2 (pick-up prior only, never the assist or the ceiling): as _predict, but
        beyond the stored readings it tapers at K_TOP_NM_PER_DEG instead of saying nothing.
        None only with no readings."""
        return self._estimate(vest_deg, 0.0, taper=True)

    def top_deg(self):
        """The highest envelope point's angle (R_hat is 0 above it), or None."""
        env = self.envelope()
        return env[-1][0] if env else None

    def R_hat(self, vest_deg):
        r = self._estimate(vest_deg, P.MARGIN_NM)
        return 0.0 if r is None else max(0.0, r)

    def _estimate(self, vest_deg, margin, taper=False):
        """The residual estimate for the lift law, N m, >= 0 (before alpha and g_low).

        Points: the envelope minus MARGIN_NM (reading units).
        Level known (probe): in G-space G = u + y_L. Linear between points; below the lowest
        point G is held (R = G_low - y_L(vest)); nothing above the highest point (amendment
        A5: near the top a rigid arm's residual falls ~0.45 N m per degree, so holding it even
        2 degrees higher over-states it; S-a, Nov 29).
        Level unknown: u-space, linear between points, only inside the read range; 0 outside.
        taper=True (v2.1, the pick-up prior only): beyond the stored readings (above the top;
        both ends with the level unknown) it tapers at K_TOP_NM_PER_DEG instead of None.
        """
        env = [(t, u - margin) for t, u in self.envelope()]
        if not env:
            return None
        th = [t for t, _ in env]
        us = [u for _, u in env]
        L = self.level
        if vest_deg > th[-1]:
            if not taper:
                return None
            r = us[-1] - P.K_TOP_NM_PER_DEG * (vest_deg - th[-1])
        elif L:
            G = [u + P.y_table(L, t) for t, u in env]
            if vest_deg <= th[0]:
                r = G[0] - P.y_table(L, vest_deg)
            else:
                r = _interp(vest_deg, th, G) - P.y_table(L, vest_deg)
        elif vest_deg < th[0]:
            if not taper:
                return None
            r = us[0] - P.K_TOP_NM_PER_DEG * (th[0] - vest_deg)
        else:
            r = _interp(vest_deg, th, us)
        return r if math.isfinite(r) else None


def _interp(x, xs, ys):
    """Linear interpolation on sorted xs (one point: its value)."""
    if len(xs) == 1 or x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            w = (x - xs[i - 1]) / (xs[i] - xs[i - 1]) if xs[i] > xs[i - 1] else 1.0
            return ys[i - 1] + w * (ys[i] - ys[i - 1])
    return ys[-1]


# =============================================================================================
# One hold's creep reading (V2 §6.1)
# =============================================================================================
class _Cycle:
    __slots__ = ('su', 'nu', 'sd', 'nd', 'hi', 'lo', 'headroom_bad')

    def __init__(self):
        self.su = self.sd = 0.0
        self.nu = self.nd = 0
        self.hi, self.lo = -1e9, 1e9
        self.headroom_bad = False


class Controller:
    LOG_FIELDS = ('level', 'n_read', 'band_u', 'anchor_deg', 'sp_deg', 'integ', 'e_deg',
                  'ceiling', 'creep_cycle', 'R_hat', 'prior')

    def __init__(self, cap_a, alpha, resume=None, level=0, prior=None):
        """level: the pre-donning probe's level (1-3), or 0 = unknown (no probe file).
        prior (v2.1): the wearer's latest earlier-day learner state, or None. Used ONLY for the
        hold's pick-up (item 2), only if it records the same known probe level, and only until
        a load-change event this day (then 'prior_off' is saved with today's learner state)."""
        self.cap_a = float(cap_a)
        self.alpha = float(alpha)
        self.learner = Learner(resume, level)
        self._pending = []
        if resume is not None:
            self._pending.append(('resume', {'ok': self.learner.resumed,
                                             'level': self.learner.level,
                                             'n_read': len(self.learner.readings),
                                             'note': self.learner.load_note}))
        # earlier-day prior (pick-up only)
        self.prior_off = bool(self.learner.resumed and isinstance(resume, dict)
                              and resume.get('prior_off') is True)
        self.prior_learner = None
        if prior is None:
            self.prior_note = 'none'
        elif self.prior_off:
            self.prior_note = "not used: switched off earlier today (a load change)"
        elif not self.learner.level:
            self.prior_note = 'not used: level unknown (no probe)'
        else:
            lv = _level_of(prior) if isinstance(prior, dict) else False
            if lv != self.learner.level:
                self.prior_note = ('not used: the file records no level' if lv is None else
                                   'not used: not a valid learner file' if lv is False else
                                   f'not used: the file records level {lv}, probe L{self.learner.level}')
            else:
                pl = Learner(prior, self.learner.level)
                if pl.resumed and pl.readings:
                    self.prior_learner = pl
                    self.prior_note = f'{len(pl.readings)} readings, L{pl.level}'
                else:
                    self.prior_note = f'not used: {pl.load_note if not pl.resumed else "no readings"}'
        if prior is not None:
            self._pending.append(('prior', {'used': self.prior_learner is not None,
                                            'note': self.prior_note}))
        self.state = P.IDLE
        self.t_state = 0.0
        # latch
        self.latch_on_t = 0.0
        self.block_until = -1.0
        self.t_slow = 0.0             # s below LATCH_OFF in a row (LIFT -> SETTLE debounce)
        self.t_fast = 0.0             # s above LATCH_ON in a row (SETTLE -> LIFT debounce)
        self.off_frozen = None        # LIFT: the output held while the latch-off debounce runs
        # speed rules: the lowering window [(t, dt, below -LOWER_SPEED_RAD_S)], the upward timer
        self.down_win = deque()
        self.t_up = 0.0
        # SETTLE
        self.frozen = 0.0
        self.still = deque()
        # LOWER
        self.fade_slow = False
        self.fade_from = 0.0
        # HOLD
        self._clear_hold()

    def learner_state(self):
        d = self.learner.state()
        d['prior_off'] = bool(self.prior_off)
        return d

    # -- helpers -----------------------------------------------------------------------------
    def _clear_hold(self):
        self.anchor = None            # vest deg
        self.t_hold = 0.0
        self.amp = 0.0                # creep amplitude, deg
        self.f_ref = 0.0
        self.integ = 0.0
        self.ff = 0.0
        self.cycles = {}
        self.read_done = False
        self.sp = NAN
        self.e_deg = NAN
        self.ceiling = NAN
        self.cyc = NAN
        self.prior_nm = NAN           # P0 used at this hold's start (NaN: none)
        self.prior_mode = False
        self.prior_src = None         # 'today' / 'earlier' / None
        self.drop_win = deque()       # after the reading: (t, dt, u_meas) over one creep period
        self.drop_sum = self.drop_dt = 0.0
        self.t_read = self.drop_last = 0.0

    def _go(self, new, why, ev, m):
        ev.append(('transition', {'from': self.state, 'to': new, 'why': why,
                                  'vest_deg': round(m['vest_deg'], 2)}))
        if self.state == P.HOLD:
            self._clear_hold()
        self.state = new
        self.t_state = m['t']
        self.down_win.clear()
        self.t_up = 0.0
        self.t_slow = self.t_fast = 0.0
        self.off_frozen = None
        self.fade_slow = False

    def _pickup_prior(self, anchor):
        """(P0, source) (v2.1 item 2): the stored readings' prediction at the anchor - MARGIN -
        UNDER, from today's readings ('today'), else the earlier-day file ('earlier');
        (None, None) if neither has readings."""
        for lr, src in ((self.learner, 'today'), (self.prior_learner, 'earlier')):
            if lr is not None and lr.readings:
                pred = lr.pickup_predict(anchor)
                if pred is None:
                    return None, None
                return max(0.0, pred - P.MARGIN_NM - P.PICKUP_UNDER_NM), src
        return None, None

    def _prior_evidence(self, vest_deg, u_upper, why, ev):
        """Evidence that the load at vest_deg is at most u_upper (an accepted reading, an UNLOAD, a
        hold that could not slide down, a hold drop): if the earlier-day file predicts clearly more
        there (the learner's own LOAD_DROP_NM rule), it is switched off for the day."""
        pl = self.prior_learner
        if pl is None:
            return
        # v2.1.1 (Claude Code finding 1): pickup_predict too, since that is what makes P0; band
        # value and _predict say nothing a band above the file's highest reading
        pred = [x for x in (pl.band_value(pl._band(vest_deg)), pl._predict(vest_deg),
                            pl.pickup_predict(vest_deg)) if x is not None]
        if pred and max(pred) > u_upper + P.LOAD_DROP_NM:
            self._prior_switch_off(f'{why} {u_upper:.2f} N m at {vest_deg:.1f} vs the '
                                   f'file\'s {max(pred):.2f}', ev)

    def _prior_switch_off(self, note, ev):
        self.prior_off = True
        if self.prior_learner is not None:
            self.prior_learner = None
            ev.append(('prior', {'used': False, 'note': 'switched off: ' + note}))

    def _begin_hold(self, m, start_u, use_prior=True):
        level = self.learner.level
        self.anchor = m['vest_deg']
        self.t_hold = m['t']
        self.f_ref = float(P.friction(level, self.anchor))
        lo, hi = P.CREEP_DEG_RANGE
        self.amp = min(hi, max(lo, P.CREEP_DEG_PER_NM * self.f_ref))
        start = max(0.0, float(start_u))
        self.prior_nm, self.prior_mode, self.prior_src = NAN, False, None
        self.drop_win = deque()
        self.drop_sum = self.drop_dt = 0.0
        self.t_read = self.drop_last = 0.0
        p0, src = self._pickup_prior(self.anchor) if use_prior else (None, None)
        if p0 is not None:
            self.prior_nm, self.prior_src = p0, src
            self.prior_mode = p0 > 0.0
            start = min(self._ceiling(m)[0], max(start, p0))
        self.integ = start
        self.ff = 0.0
        self.cycles = {}
        self.read_done = False

    def _ceiling(self, m):
        """(request limit, delivered limit), N m (V2 §5 / §6.1 check 5; Nov 14 fix W2).

        The REQUEST is limited to cap x KT, and once the hold's band has a stored reading
        to that reading + f + 1.0 (STAGE2 1a; bounds a press wind-up).
        No taper and no thermal derate here: run_v2 applies both to the output ONCE
        (before Nov 14 both were applied twice inside the taper band: 1.30 vs 1.92 N m).
        The DELIVERED limit is what run_v2 can put out at this angle and temperature:
        taper(now) x derate x the request limit. Check 5 is judged against it."""
        req = self.cap_a * KT
        bv = self.learner.band_value(self.learner._band(self.anchor))
        if bv is not None:
            req = min(req, bv + self.f_ref + P.HOLD_CEILING_MARGIN_NM)
        req = max(0.0, req)
        return req, req * P.taper_up(m['act_deg']) * m['derate']

    def _lowering(self, t, dt, vel):
        """The speed rule (v2.1 item 3): downward speed past LOWER_SPEED_RAD_S for at least
        LOWER_SPEED_COUNT_S of the last LOWER_SPEED_S (v2.0: all of it, in a row)."""
        w = self.down_win
        w.append((t, dt, vel < -P.LOWER_SPEED_RAD_S))
        while w and w[0][0] <= t - P.LOWER_SPEED_S:
            w.popleft()
        return sum(d for _, d, f in w if f) >= P.LOWER_SPEED_COUNT_S - 1e-9

    # -- bench hooks -------------------------------------------------------------------------
    def bench_begin_hold(self, m):
        if self.state == P.HOLD:
            self._clear_hold()
        self._pending.append(('transition', {'from': self.state, 'to': P.HOLD,
                                             'why': 'bench_begin_hold',
                                             'vest_deg': round(m['vest_deg'], 2)}))
        self.state = P.HOLD
        self.t_state = m['t']
        self.down_win.clear()
        self.t_up = self.t_slow = self.t_fast = 0.0
        self.off_frozen, self.fade_slow = None, False
        self._begin_hold(m, m['u_prev'], use_prior=False)   # bench: bumpless, as v2.0

    def bench_end_hold(self):
        if self.state == P.HOLD:
            self._clear_hold()
        self._pending.append(('transition', {'from': self.state, 'to': P.IDLE,
                                             'why': 'bench_end_hold'}))
        self.state = P.IDLE
        self.down_win.clear()
        self.t_up = self.t_slow = self.t_fast = 0.0
        self.off_frozen, self.fade_slow = None, False

    # -- one cycle -----------------------------------------------------------------------------
    def step(self, m):
        ev, self._pending = self._pending, []
        t, dt, vest, vel = m['t'], m['dt'], m['vest_deg'], m['vel']
        # timers shared by the speed rules and the latch
        lowering = self._lowering(t, dt, vel)
        self.t_up = self.t_up + dt if vel > P.UNLOAD_SPEED_RAD_S else 0.0
        self.t_slow = self.t_slow + dt if vel < P.LATCH_OFF_RAD_S else 0.0
        self.t_fast = self.t_fast + dt if vel > P.LATCH_ON_RAD_S else 0.0

        # ---- transitions. Priority: LOWER -> UNLOAD (HOLD) -> latch (trips are run_v2's) ----
        s = self.state
        if s == P.HOLD:
            if vest < self.anchor - P.LOWER_BELOW_ANCHOR_DEG:
                u0 = m['u_prev']
                self._go(P.LOWER, 'sag > 2 deg below the anchor', ev, m)
                self.fade_slow, self.fade_from = True, max(0.0, u0)     # item 4
            elif lowering:
                self._go(P.LOWER, 'downward speed', ev, m)
            elif (vest > self.anchor + self.amp + P.UNLOAD_ABOVE_CREEP_DEG
                  or self.t_up >= P.UNLOAD_SPEED_S):
                why = ('position' if vest > self.anchor + self.amp + P.UNLOAD_ABOVE_CREEP_DEG
                       else 'upward speed')
                ev.append(('unload', {'why': why, 'vest_deg': round(vest, 2),
                                      'anchor_deg': round(self.anchor, 2),
                                      'u_prev': round(m['u_prev'], 3)}))
                # the arm rose: the load is now below what the hold was giving (A6)
                ev.extend(self.learner.observe_upper(self.anchor, max(0.0, m['u_prev']), 'unload'))
                self._prior_evidence(self.anchor, max(0.0, m['u_prev']), 'unload', ev)
                if self.prior_src == 'earlier':
                    # v2.1.1: a hold that started from the earlier-day file and pushed the arm up
                    # switches the file off, whatever it predicts (as A6 clears today's store)
                    self._prior_switch_off('UNLOAD of a hold started from the file', ev)
                self._go(P.IDLE, 'UNLOAD: ' + why, ev, m)
                self.block_until = t + P.UNLOAD_LIFT_BLOCK_S
        elif s == P.LIFT:
            if lowering:
                self._go(P.LOWER, 'downward speed', ev, m)
            elif vel < P.LATCH_OFF_RAD_S and t - self.latch_on_t >= P.LATCH_MIN_ON_S:
                # item 6: hold the output of the first slow sample (v2.0 froze it here) while
                # the debounce runs; SETTLE then freezes that same value
                if self.off_frozen is None:
                    self.off_frozen = max(0.0, m['u_prev'])
                if self.t_slow >= P.LATCH_OFF_DEBOUNCE_S - 1e-9:
                    self.frozen = self.off_frozen
                    self.still.clear()
                    self._go(P.SETTLE, 'latch off', ev, m)
            else:
                self.off_frozen = None
        elif s == P.SETTLE:
            self.still.append((t, vest))
            while self.still and t - self.still[0][0] > P.STILL_WINDOW_S:
                self.still.popleft()
            full = t - self.t_state >= P.STILL_WINDOW_S
            span = (max(x[1] for x in self.still) - min(x[1] for x in self.still))
            if lowering:
                self._go(P.LOWER, 'downward speed', ev, m)
            elif full and span < P.STILL_SPAN_DEG and vest > P.HOLD_MIN_VEST_DEG:
                self._go(P.HOLD, 'still after an up-stroke', ev, m)
                self._begin_hold(m, self.frozen)
                if self.prior_nm == self.prior_nm:
                    ev.append(('pickup', {'prior': round(self.prior_nm, 3),
                                          'frozen': round(self.frozen, 3),
                                          'integ0': round(self.integ, 3)}))
            elif ((self.t_fast >= P.LATCH_ON_DEBOUNCE_S - 1e-9 or vel > P.LATCH_ON_FAST_RAD_S)
                  and t >= self.block_until):
                self.latch_on_t = t
                self._go(P.LIFT, 'latch on again', ev, m)
            elif t - self.t_state >= P.SETTLE_TIMEOUT_S:
                self._go(P.IDLE, 'settle timeout', ev, m)
        elif s == P.LOWER:
            # the slow fade ends (20 N m/s) when the arm moves fast down, or moves up (the wearer
            # has taken it: no torque is needed, and the 1 rad/s upward-speed trip applies here)
            if self.fade_slow and (vel < -P.SAG_FADE_FAST_RAD_S or vel > P.LATCH_ON_RAD_S):
                self.fade_slow = False
                ev.append(('fade', {'to': 'fast', 'vest_deg': round(vest, 2),
                                    'vel': round(vel, 3), 'u_prev': round(m['u_prev'], 3)}))
            if m['u_prev'] <= 0.0:
                self._go(P.IDLE, 'faded to zero', ev, m)
        else:                                                   # IDLE
            if vel > P.LATCH_ON_RAD_S and t >= self.block_until:
                self.latch_on_t = t
                self._go(P.LIFT, 'latch on', ev, m)

        # ---- command ---------------------------------------------------------------------
        s = self.state
        if s == P.HOLD:
            tau = self._hold(m, ev)
        elif s == P.LIFT:
            tau = self.off_frozen if self.off_frozen is not None else self._lift(m)
        elif s == P.SETTLE:
            tau = self.frozen
        elif s == P.LOWER and self.fade_slow:
            tau = max(0.0, min(m['u_prev'], self.fade_from - P.SAG_FADE_NM_S * (t - self.t_state)))
        else:                                                   # IDLE, LOWER: fade to zero
            tau = 0.0
        if not math.isfinite(tau) or tau < 0.0:
            tau = 0.0
        # any load-change evidence today switches the earlier-day prior off (v2.1 item 2)
        if any(e[0] == 'load_change' for e in ev) and not self.prior_off:
            self._prior_switch_off('load change', ev)
        L = self.learner
        bv = None if self.anchor is None else L.band_value(L._band(self.anchor))
        log = (float(L.level), float(len(L.readings)), NAN if bv is None else bv,
               NAN if self.anchor is None else self.anchor, self.sp, self.integ, self.e_deg,
               self.ceiling, self.cyc, L.R_hat(vest), self.prior_nm)
        return Out(tau, s, log, ev)

    # -- LIFT (V2 §7) ----------------------------------------------------------------------
    def _lift(self, m):
        if self.alpha <= 0.0:
            return 0.0
        vest, L = m['vest_deg'], self.learner
        w = blend(m['vel'], P.LATCH_OFF_RAD_S, P.BLEND_HI_RAD_S)
        hi = P.Y_VALID_LO[L.level] if L.level else min(P.Y_VALID_LO.values())
        g_low = min(1.0, max(0.0, (vest - (hi - P.G_LOW_SPAN_DEG)) / P.G_LOW_SPAN_DEG))
        f = float(P.friction(L.level, vest)) if L.level else P.friction_min(vest)
        rh = max(0.0, L.R_hat(vest))
        # v2.1 item 1: R_hat ends at the highest stored reading (A5). A lift approaching that
        # angle at speed vel gets there in t_left s; the model term is capped so it could fall
        # to 0 by then at TOP_FALL_NM_S (< run_v2's 20 N m/s fall limit, so the DELIVERED output
        # follows it and never sits above alpha R_hat + k_f f; W2 A1 failure: a step at the top)
        top = L.top_deg()
        if rh > 0.0 and top is not None and m['vel'] > 0.0:
            t_left = max(0.0, top - vest) * D2R / m['vel']
            rh = min(rh, P.TOP_FALL_NM_S * t_left / self.alpha)
        return w * (self.alpha * rh * g_low + P.KF * f)

    # -- HOLD (V2 §5, §6.1) ------------------------------------------------------------------
    def _hold(self, m, ev):
        dt, vest = m['dt'], m['vest_deg']
        tau_c = m['t'] - self.t_hold                    # s since HOLD entry
        ph = 2.0 * math.pi * P.CREEP_HZ * tau_c
        # ease in over cycle 1, from CREEP_START_S (v2.1: the pick-up's first 1.5 s without creep)
        x = min(1.0, max(0.0, (tau_c - P.CREEP_START_S) * P.CREEP_HZ
                         / (P.CREEP_EASE_CYCLES - P.CREEP_START_S * P.CREEP_HZ)))
        env = x * x * (3.0 - 2.0 * x)
        up_leg = math.cos(ph) > 0.0
        sp = self.anchor + env * self.amp * math.sin(ph)
        # feedforward: a square wave slewed at the rise limit in BOTH directions (the bench
        # instrument's symmetric 4 N m/s limit made it this trapezoid; with v2's faster fall
        # the two reversals would be unequal and the creep lopsided)
        ff_t = env * P.CREEP_FF_GAIN * self.f_ref * (1.0 if up_leg else -1.0)
        step = P.RATE_UP_NM_S * dt
        self.ff = min(self.ff + step, max(self.ff - step, ff_t))
        ff = self.ff
        e = (sp - vest) * D2R                           # rad, + = arm below the setpoint
        ceiling, delivered = self._ceiling(m)

        # integral: its input saturates INTEG_SAT_BELOW_DEG below the setpoint (bounds what a
        # slow lowering can wind up before the 2 deg release; v1.3's freeze beyond 0.3 deg
        # could not pick up a relaxing wearer). Anti-windup = clamp to [0, ceiling] (V2 §5).
        # No extra rule for the rate limit: pausing integration while the 4 N m/s rise limit
        # held the output back left the creep 0.3 deg low and asymmetric on the fake.
        # v2.1 item 3: a hold that started from a prior saturates at INTEG_SAT_PRIOR_DEG once
        # PICKUP_FULL_INTEG_S after entry (it starts near its need, so a slow lowering meets less).
        sat = P.INTEG_SAT_BELOW_DEG
        if self.prior_mode and tau_c >= P.PICKUP_FULL_INTEG_S:
            sat = P.INTEG_SAT_PRIOR_DEG
        self.integ += P.KI * min(e, sat * D2R) * dt
        self.integ = min(max(self.integ, 0.0), ceiling)
        if P.PICKUP_FLOOR and self.prior_mode and tau_c < P.PICKUP_FULL_INTEG_S:
            # v2.1: during the pick-up the integral keeps at least the prior (which starts UNDER
            # the need): a wearer still carrying the arm while it ramps up does not unwind it
            self.integ = max(self.integ, min(self.prior_nm, ceiling))
        raw = P.KP * e + self.integ - P.KD * m['vel'] + ff
        tau = min(max(raw, 0.0), ceiling)

        self.sp, self.e_deg, self.ceiling = sp, e / D2R, delivered
        k = int(tau_c * P.CREEP_HZ)                     # 0-based creep cycle
        self.cyc = float(k + 1)
        first, n = P.CREEP_CYCLES_DISCARD, P.CREEP_CYCLES_READ
        if not self.read_done:
            if first <= k < first + n:
                c = self.cycles.get(k)
                if c is None:
                    c = self.cycles[k] = _Cycle()
                if up_leg:
                    c.su += m['u_meas']
                    c.nu += 1
                else:
                    c.sd += m['u_meas']
                    c.nd += 1
                c.hi, c.lo = max(c.hi, vest), min(c.lo, vest)
                # check 5 (Nov 14): the request touching its limit (the hold ceiling), or
                # the torque actually delivered touching what run_v2 can deliver here
                if (tau > ceiling - P.HEADROOM_NM
                        or m['u_prev'] > delivered - P.HEADROOM_NM):
                    c.headroom_bad = True
            elif k >= first + n:
                self.read_done = True
                self.t_read = m['t']
                self._finish_reading(ev)
                # the learner may have just lowered R_hat: apply the new ceiling this cycle
                ceiling, delivered = self._ceiling(m)
                self.integ = min(self.integ, ceiling)
                tau = min(tau, ceiling)
                self.ceiling = delivered
        if self.read_done:
            self._watch_drop(m['t'], dt, m['u_meas'], ev)
        return tau

    def _watch_drop(self, t, dt, u_meas, ev):
        """v2.1 item 5: after the reading, the time-weighted mean of u_meas over the last full creep
        period (the reading's estimator over one cycle; any whole period of the creep has the same
        mean) is an upper bound on the load here. Checked every DROP_CHECK_S once a whole period
        is in: observe_upper(..., 'hold_drop') clears the store if the readings predict clearly
        more (A6 rule), and the earlier-day prior is checked the same way."""
        w = self.drop_win
        w.append((t, dt, u_meas))
        self.drop_sum += dt * u_meas
        self.drop_dt += dt
        period = 1.0 / P.CREEP_HZ
        while w and t - w[0][0] >= period:
            _, d0, u0 = w.popleft()
            self.drop_sum -= d0 * u0
            self.drop_dt -= d0
        if t - self.t_read < period or t - self.drop_last < P.DROP_CHECK_S:
            return
        self.drop_last = t
        if self.drop_dt <= 0.0:
            return
        value = self.drop_sum / self.drop_dt
        if self.learner.readings:
            ev.extend(self.learner.observe_upper(self.anchor, value, 'hold_drop'))
        self._prior_evidence(self.anchor, value, 'hold drop', ev)

    def _finish_reading(self, ev):
        first, n = P.CREEP_CYCLES_DISCARD, P.CREEP_CYCLES_READ
        cyc = [self.cycles.get(k) for k in range(first, first + n)]
        data = {'vest_deg': round(self.anchor, 3), 'accepted': False, 'failed': [], 'u': None}
        if any(c is None or c.nu == 0 or c.nd == 0 for c in cyc):
            data['failed'] = [6]                         # cycles missing: not a finished creep
            ev.append(('reading', data))
            return
        ups = [c.su / c.nu for c in cyc]
        dns = [c.sd / c.nd for c in cyc]
        per = [(a + b) / 2.0 for a, b in zip(ups, dns)]
        u = sum(per) / n
        split = sum((a - b) / 2.0 for a, b in zip(ups, dns)) / n
        t_up = [c.hi - self.anchor for c in cyc]
        t_dn = [self.anchor - c.lo for c in cyc]
        failed = []
        lo, hi = P.WINDOW_VEST_DEG
        if not lo <= self.anchor <= hi:
            failed.append(1)
        if any(a < P.TRAVEL_MIN_DEG or b < P.TRAVEL_MIN_DEG
               or abs(a - b) > P.TRAVEL_ASYM_MAX_DEG for a, b in zip(t_up, t_dn)):
            failed.append(2)
        if not P.SPLIT_BAND[0] * self.f_ref <= split <= P.SPLIT_BAND[1] * self.f_ref:
            failed.append(3)
        if max(per) - min(per) > P.CYCLE_AGREE_NM:
            failed.append(4)
        if any(c.headroom_bad for c in cyc):
            failed.append(5)
        data.update(u=round(u, 4), failed=failed, accepted=not failed,
                    split=round(split, 3), f_ref=round(self.f_ref, 3),
                    per_cycle=[round(x, 3) for x in per],
                    travel_up=[round(x, 2) for x in t_up],
                    travel_down=[round(x, 2) for x in t_dn])
        ev.append(('reading', data))
        if not failed:
            ev.extend(self.learner.add(self.anchor, u))
            self._prior_evidence(self.anchor, u, 'reading', ev)
        elif 2 in failed and min(t_dn) < P.TRAVEL_MIN_DEG:
            # the creep could not slide the arm DOWN: the relaxed residual is below about
            # friction here (V2 §5), an upper bound the stored readings must respect (A6)
            ev.extend(self.learner.observe_upper(self.anchor, self.f_ref, 'no slide down'))
            self._prior_evidence(self.anchor, self.f_ref, 'no slide down', ev)