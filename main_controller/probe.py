"""Pre-donning probe logic (STAGE2_SPECS v1.0 1c). PURE: no bus, no I/O, no clock.

run_probe.py owns the bus, Position Mode, the loop and its aborts; this module owns the
motion plan, the per-sample checks, the reading and the level decision, and the probe file.

The probe is a short sweep of the EMPTY vest arm, at PROBE_SPEED_RAD_S, in Position Mode with
the table sweeps' gains and limits: down from where the arm rests (top region) to theta_p,
a short dwell, back up to the rest angle. The reading is the sweep-table method itself:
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
    """Both legs must be at constant speed across the whole read band: the down leg's start
    ramp ends below the band's top for the LOWEST allowed rest, and the bottom ramp (around
    theta_p) ends below the band's bottom (Claude Code review, Nov 30)."""
    ramp_deg = 0.5 * math.degrees(P.PROBE_SPEED_RAD_S) * P.PROBE_RAMP_S
    return (P.PROBE_READ_DEG[1] + ramp_deg < P.PROBE_ABOVE_DEG
            and ramp_deg < P.PROBE_READ_DEG[0])


class Plan:
    """Trapezoid-velocity legs: rest -> theta_p, dwell, theta_p -> rest."""

    def __init__(self, rest_act_deg):
        self.rest = float(rest_act_deg)
        self.tp = P.PROBE_ACT_DEG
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
        """(goal act deg, phase) at t s after the start of motion; phase 'done' at the end."""
        if t < self.leg:
            return self.rest - self._dist(t), 'down'
        if t < self.leg + P.PROBE_DWELL_S:
            return self.tp, 'dwell'
        t3 = t - self.leg - P.PROBE_DWELL_S
        if t3 < self.leg:
            return self.tp + self._dist(t3), 'up'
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