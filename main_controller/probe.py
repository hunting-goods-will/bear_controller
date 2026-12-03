"""Pre-donning probe logic (STAGE2_SPECS v1.0 1c). PURE: no bus, no I/O, no clock.

run_probe.py owns the bus, Position Mode, the loop and its aborts; this module owns the
motion plan, the per-sample checks, the reading and the level decision, and the probe file.

The probe is a short sweep of the EMPTY vest arm, at PROBE_SPEED_RAD_S, in Position Mode with
the table sweeps' gains and limits: down from where the arm rests (top region) to the
turnaround PROBE_TURN_ACT_DEG (below the read band), a short dwell, back up to the rest angle.
theta_p (PROBE_ACT_DEG) only places the read band. The reading is the sweep-table method itself:
y = -(mean torque on the down leg + mean torque on the up leg) / 2 over the read band,
compared with y_L at the band's mean vest angle. Torque + = up, N m; angles in degrees.
"""
import json
import math
import os
import time

from main_controller import v2_params as P
from main_controller.controller import PHI_DEG

TABLE_TOP_VEST = {L: float(P._clean(L, P.Y)[0][-1]) for L in P.LEVELS}


def table_ok():
    """theta_p's read band must lie inside every level's measured table."""
    hi = P.PROBE_ACT_DEG + P.PROBE_READ_DEG[1] + PHI_DEG
    lo = P.PROBE_ACT_DEG + P.PROBE_READ_DEG[0] + PHI_DEG
    return all(P._clean(L, P.Y)[0][0] <= lo and hi <= TABLE_TOP_VEST[L] + 2.5 for L in P.LEVELS)


def ramp_ok():
    """The setpoint must move at constant speed while the arm crosses the read band:
    - the down leg's start ramp ends above the band's top for the LOWEST allowed rest
      (Claude Code review, Nov 30);
    - A13 (Dec 1): the down leg's stop ramp starts below the band's bottom by the design lag
      (PROBE_LAG_DOWN_DEG; the arm lags up to 5.7 deg at L3), so the lagging arm has left the
      band before the setpoint slows;
    - so the up leg's start ramp (from the turnaround) also ends below the band's bottom.
    The up leg's top end is covered per probe: samples in either stop ramp are not read."""
    ramp_deg = 0.5 * math.degrees(P.PROBE_SPEED_RAD_S) * P.PROBE_RAMP_S
    lo = P.PROBE_ACT_DEG + P.PROBE_READ_DEG[0]
    return (P.PROBE_READ_DEG[1] + ramp_deg < P.PROBE_ABOVE_DEG
            and P.PROBE_TURN_ACT_DEG + ramp_deg + P.PROBE_LAG_DOWN_DEG <= lo)   # also covers the
    # up leg's start ramp (it ends at turnaround + ramp_deg, below the band)


class Plan:
    """Trapezoid-velocity legs: rest -> turnaround, dwell, turnaround -> rest."""

    def __init__(self, rest_act_deg):
        self.rest = float(rest_act_deg)
        self.tp = P.PROBE_TURN_ACT_DEG                      # the turnaround (A13), not theta_p
        v = math.degrees(P.PROBE_SPEED_RAD_S)               # deg/s
        self.v, self.r = v, P.PROBE_RAMP_S
        d = self.rest - self.tp
        self.leg = d / v + self.r                           # trapezoid: cruise + one ramp
        self.total = 2.0 * self.leg + P.PROBE_DWELL_S

    @staticmethod
    def refuse(rest_act_deg):
        """None if the arm may be probed from here, else the reason."""
        if not math.isfinite(rest_act_deg):
            return "position unreadable"
        if rest_act_deg < P.PROBE_ACT_DEG + P.PROBE_ABOVE_DEG:
            return (f"arm at act {rest_act_deg:.1f} deg, not in the top region (needs >= "
                    f"{P.PROBE_ACT_DEG + P.PROBE_ABOVE_DEG:g}): is the arm in the cuff?")
        if rest_act_deg >= P.PROBE_REST_MAX_DEG:
            return f"arm at act {rest_act_deg:.1f} deg, above {P.PROBE_REST_MAX_DEG:g}: check the homing"
        return None

    def _dist(self, tau):
        """Distance travelled tau s into a leg of length self.rest - self.tp."""
        d, v, r = self.rest - self.tp, self.v, self.r
        if tau <= 0.0:
            return 0.0
        if tau >= self.leg:
            return d
        a = v / r
        if tau < r:
            return 0.5 * a * tau * tau
        if tau <= self.leg - r:
            return 0.5 * v * r + v * (tau - r)
        t2 = self.leg - tau
        return d - 0.5 * a * t2 * t2

    def goal(self, t):
        """(goal act deg, phase) at t s after the start of motion. Phases: 'down', 'down_stop'
        (the down leg's final stop ramp), 'dwell', 'up', 'up_stop', and 'done' at the end. Only
        'down' and 'up' samples are read (A13)."""
        if t < self.leg:
            return self.rest - self._dist(t), ('down' if t < self.leg - self.r else 'down_stop')
        if t < self.leg + P.PROBE_DWELL_S:
            return self.tp, 'dwell'
        t3 = t - self.leg - P.PROBE_DWELL_S
        if t3 < self.leg:
            return self.tp + self._dist(t3), ('up' if t3 < self.leg - self.r else 'up_stop')
        return self.rest, 'done'


def band(act_deg):
    """(lo, hi) allowed measured torque, N m, at an actuator angle (STAGE2 1c aborts)."""
    vest = act_deg + PHI_DEG
    lo = -(P.y_table(3, vest) + P.friction(3, vest) + P.PROBE_BAND_DOWN_NM)
    if vest > min(TABLE_TOP_VEST.values()):
        hi = P.PROBE_BAND_UP_ABOVE_TABLES_NM
    else:
        hi = -(P.y_table(1, vest) - P.friction(1, vest) - P.PROBE_BAND_UP_NM)
    return lo, hi


class Reading:
    """Collects (act_deg, torque) on the down and up legs inside the read band."""

    def __init__(self):
        self.s = {'down': [0.0, 0.0, 0], 'up': [0.0, 0.0, 0]}   # sum u, sum vest, n

    def add(self, phase, act_deg, u):
        lo = P.PROBE_ACT_DEG + P.PROBE_READ_DEG[0]
        hi = P.PROBE_ACT_DEG + P.PROBE_READ_DEG[1]
        if phase in self.s and lo <= act_deg <= hi and math.isfinite(u):
            a = self.s[phase]
            a[0] += u
            a[1] += act_deg + PHI_DEG
            a[2] += 1

    def result(self):
        """dict: level (0 = none), y, vest, split, per-level distances, reason."""
        d, u = self.s['down'], self.s['up']
        out = {'level': 0, 'n_down': d[2], 'n_up': u[2]}
        if d[2] < P.PROBE_MIN_SAMPLES or u[2] < P.PROBE_MIN_SAMPLES:
            out['reason'] = f"too few read samples (down {d[2]}, up {u[2]})"
            return out
        md, mu = d[0] / d[2], u[0] / u[2]
        vest = (d[1] + u[1]) / (d[2] + u[2])
        y = -(md + mu) / 2.0
        split = (mu - md) / 2.0
        dist = {L: abs(y - P.y_table(L, vest)) for L in P.LEVELS}
        ok = [L for L in P.LEVELS if dist[L] <= P.PROBE_TOL_NM]
        out.update(y=round(y, 4), vest=round(vest, 3), split=round(split, 4),
                   dist={str(L): round(v, 4) for L, v in dist.items()})
        if len(ok) == 1:
            f_tab = P.friction(ok[0], vest)
            out['split_table'] = round(f_tab, 4)
            if abs(split - f_tab) > P.PROBE_SPLIT_TOL_NM:      # A13.1: a hand or load on one leg
                out['reason'] = (f"y fits L{ok[0]}, but the friction split {split:.3f} N m is "
                                 f"{split - f_tab:+.3f} from the table's {f_tab:.3f} (tolerance "
                                 f"{P.PROBE_SPLIT_TOL_NM:g}): a hand or a load on one leg?")
                return out
            out['level'] = ok[0]
            out['reason'] = 'match'
        elif not ok:
            out['reason'] = (f"y {y:.3f} N m fits no level within {P.PROBE_TOL_NM:g} "
                             f"(out-of-scope dial, a load in the cuff, or a hand)")
        else:
            out['reason'] = f"y {y:.3f} N m fits levels {ok}: ambiguous"
        return out


# ---- the probe file ------------------------------------------------------------------------
def write_probe_file(path, result, extra):
    d = {'version': 1, 'level': int(result.get('level', 0)), 'time': time.time(),
         'tables': P.tables_hash(), 'result': result}
    d.update(extra)
    with open(path, 'w') as f:
        json.dump(d, f, indent=1)
    return d


def load_probe_file(path, now=None):
    """(level, note). Anything wrong -> (0, why): the controller then runs level-unknown."""
    if not path:
        return 0, "no probe file: level unknown"
    now = time.time() if now is None else now
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError) as e:
        return 0, f"probe file unreadable ({e!r}): level unknown"
    try:
        if not isinstance(d, dict) or d.get('version') != 1:
            return 0, "probe file: wrong version: level unknown"
        lvl, t, tab = d.get('level'), d.get('time'), d.get('tables')
        if isinstance(lvl, bool) or lvl not in (0,) + tuple(P.LEVELS):
            return 0, f"probe file: bad level {lvl!r}: level unknown"
        if not isinstance(t, (int, float)) or not math.isfinite(t):
            return 0, "probe file: bad time: level unknown"
        age = now - t
        if age < -60.0 or age > P.PROBE_FILE_MAX_AGE_S:
            return 0, f"probe file {age / 3600:.1f} h old (max {P.PROBE_FILE_MAX_AGE_S / 3600:g} h): level unknown"
        if tab != P.tables_hash():
            return 0, "probe file built on other tables: level unknown"
        name = os.path.basename(path)
        if lvl == 0:
            return 0, f"{name}: the probe found no level: level unknown"
        return int(lvl), f"{name}: L{lvl}, {age / 60:.0f} min old"
    except Exception as e:                                # noqa: BLE001
        return 0, f"probe file: {e!r}: level unknown"