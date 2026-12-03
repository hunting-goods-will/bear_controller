"""run_probe.py -- the pre-donning probe (STAGE2_SPECS v1.0 1c, amended Nov 29: Position Mode).

Run it with the vest OFF (cuff empty), right after power-on. It finds the spring level in
under 10 s and writes it to logs/phase2/v2/probe_<wearer>_<YYYYmmdd_HHMMSS>.json (and
probe_<wearer>_latest.json); run_v2.py --probe-file <that file> then uses the level.

    cd ~/projects/bear_controller
    sudo chrt -f 80 taskset -c 3 venv/bin/python3 -m main_controller.run_probe --wearer sam

WHAT IT DOES (STAGE2 1c; numbers in v2_params PROBE_*):
  1. Reads only: disabled, no error, temperature < 50 C, pack >= 21.6 V, the probe angle
     inside the tables. Then waits for the arm to be still (span < 0.1 deg over 0.5 s); the
     10 s budget starts here. The arm must rest in the top region (act >= theta_p + 6.5):
     a vest arm resting there means the cuff is empty.
     It refuses, before any write, if the sweep can't finish inside the budget.
  2. Reads every setting it will change (and the mode). Writes the table sweeps' Position-Mode
     settings (gains, velocity 1, acc 5, position limits turnaround - 10 .. 125 deg), each
     written and read back in turn, then limit_i_max 10 A (set_current_limit). Enables
     Position Mode at the rest angle once the setpoint has settled, and checks the budget again.
  3. A short sweep: down to the turnaround (act 91.5) at 0.15 rad/s, a 0.3 s dwell, back up to
     the rest angle. Each 4 ms: goal write, one bulk read (position, velocity, iq, temperatures,
     voltage). A13 (Dec 1): the arm lags the setpoint by up to ~6 deg, so the legs turn and end
     beyond the read band, and samples in a leg's stop ramp are not read.
  4. Disables (confirmed; Ctrl-C is ignored from here to the end), then restores EVERY
     setting it changed, and the mode, to the value it found (Claude Code review, Nov 30:
     run_v2 must never start on Position-Mode settings; run_v2 also refuses unless the
     actuator reads its power-up configuration, v2_params.POWERUP_CONFIG).
  5. Reading = the sweep-table method on the read band; level = the one table within
     0.5 N m, and only if the friction split is within 0.4 N m of that level's table
     friction (A13.1: a hand or load on one leg). Prints DONE (level) or NO LEVEL (why)
     and the time used.

WHY POSITION MODE (amendment to 1c's Mode 0 PI, Nov 29): the probe then IS a table sweep
(same firmware loop, gains, limits, speed method), so its reading needs no new controller.
The 10 ms watchdog only acts in Mode 0; here a hung Pi leaves the EMPTY arm held at its
last goal by the firmware, at <= 10 A. The e-stop works in every mode.

ABORTS -> disable at once (the spring returns the empty arm to the top, as when you let go
of it), NO LEVEL, the reason in the file: error byte or e-stop bit; a failed read; |iq| >=
9.8 A once or >= 9.5 A x3; tracking error > 8 deg (A13); position-derived speed > 0.3 rad/s; the
20 ms mean torque outside the band (an arm or a hand: probe.band); temperature >= 50 C;
a loop gap > 10 ms; the 9.9 s loop stop; Ctrl-C. A NaN read counts as a failed read.

A STEADY moderate pull or push on the arm during the read band looks like another spring
(the same limit as C2) and can't be told apart; STAGE2 S-a covers a probe one level too weak.
"""
import sys

if sys.version_info < (3, 6):
    raise SystemExit("python 3.6+")

import argparse
import csv
import math
import os
import signal
import time

from main_controller.bear_interface import BearInterface
from main_controller.config import LOG_DIR, SAFETY_CHECKS_CONFIRMED
from main_controller.controller import KT, PHI_DEG
from main_controller import v2_params as P
from main_controller import probe as PR

LOG_SUBDIR = os.path.join(LOG_DIR, 'phase2', 'v2')
LOOP_S = 0.004                       # 250 Hz: one goal write + one bulk read per cycle
MIN_SLEEP_S = 0.0005
LOOP_GAP_TRIP_S = 0.010
IQ_ABORT_A, IQ_ABORT_N = P.PROBE_I_MAX_A - 0.5, 3
IQ_TRIP_A = P.PROBE_I_MAX_A - 0.2
BAND_MEAN_N = 5                      # 20 ms mean of the torque for the band check
LIMIT_POS_MIN_DEG = P.PROBE_TURN_ACT_DEG - 10.0     # A13: 10 deg below the lowest goal
LIMIT_POS_MAX_DEG = 125.0
READ_REGS = BearInterface.LOOP_READ_REGS_V      # pos, vel, iq, temp_w, temp_p, voltage
# The table sweeps' Position-Mode settings (observer_excitation.py, Oct-Nov)
SETTINGS = [
    ('p_gain_iq', 0.02), ('i_gain_iq', 0.02), ('d_gain_iq', 0.0),
    ('p_gain_id', 0.02), ('i_gain_id', 0.02), ('d_gain_id', 0.0),
    ('p_gain_velocity', 4.5), ('i_gain_velocity', 0.001), ('d_gain_velocity', 0.0),
    ('p_gain_position', 5.0), ('i_gain_position', 0.0), ('d_gain_position', 0.2),
    ('limit_velocity_max', 1.0), ('limit_acc_max', 5.0),
    ('limit_position_min', math.radians(LIMIT_POS_MIN_DEG)),
    ('limit_position_max', math.radians(LIMIT_POS_MAX_DEG)),
]
RB_RTOL, RB_ATOL = 1e-4, 1e-6
# limit_i_max is NOT in SETTINGS: it goes through iface.set_current_limit (which keeps the
# software clamp in step with the firmware limit).


def set_confirmed(bear, i, name, val, tries=3):
    """Write one register and read it back, up to `tries` times. Returns the attempts used.
    Raises RuntimeError if it never reads back (None and NaN never match)."""
    rb = None
    for attempt in range(1, tries + 1):
        getattr(bear, 'set_' + name)((i, val))
        (rb,), _ = getattr(bear, 'get_' + name)(i)[0]
        if P.close(rb, val, RB_RTOL, RB_ATOL):
            return attempt
    raise RuntimeError(f"{name} read back {rb}, wrote {val} ({tries} attempts)")


class SigInt:
    """SIGINT handler from the first write on (Claude Code reviews, Nov 30). It NEVER raises: it
    only records the request. The probe checks it at fixed points (after each setting write,
    after the limit, before motion, every loop) and aborts there with a synchronous
    KeyboardInterrupt. So no Ctrl-C, at any moment, can land inside the disable or the restore:
    there is no window to time. Installed before the first write; the old handler comes back in
    a finally. Ctrl-\\ and kill still work."""

    def __init__(self):
        self.requested = False
        self.count = 0          # SIGINTs received
        self.acted = 0          # 1 once a check point has aborted on one

    def __call__(self, signum, frame):
        self.count += 1
        self.requested = True

    def check(self):
        """Call at a safe point: abort (into the cleanup) if Ctrl-C was pressed."""
        if self.requested and not self.acted:
            self.acted = 1
            raise KeyboardInterrupt


def install_sigint(handler):
    """Returns the old handler, or None if it can't be installed (not the main thread)."""
    try:
        return signal.signal(signal.SIGINT, handler)
    except (ValueError, OSError):
        return None


def restore_sigint(old):
    if old is not None:
        try:
            signal.signal(signal.SIGINT, old)
        except (ValueError, OSError):
            pass


class Abort(Exception):
    pass


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--wearer', required=True, help='letters, digits, _ (names the probe file)')
    ap.add_argument('--note', default='')
    a = ap.parse_args(argv)
    if not a.wearer.replace('_', '').isalnum():
        ap.error("--wearer: letters, digits, _ only")
    return a


def bulk(iface):
    values, err = iface.bear.bulk_read([iface.id], READ_REGS)[0]
    if err is None or any(v is None or v != v for v in values):     # NaN = a failed read
        raise Abort("read failed")
    return values, err


def main(argv=None):
    a = parse(argv)
    if SAFETY_CHECKS_CONFIRMED is not True:
        raise SystemExit("REFUSED: SAFETY_CHECKS_CONFIRMED is not True in config.py")
    if not PR.table_ok():
        raise SystemExit(f"REFUSED: theta_p act {P.PROBE_ACT_DEG:g} deg's read band is outside "
                         f"the tables in v2_params.")
    if not PR.ramp_ok():
        raise SystemExit("REFUSED: the read band overlaps a leg's speed ramp (v2_params PROBE_*).")
    os.makedirs(LOG_SUBDIR, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    base = os.path.join(LOG_SUBDIR, f"probe_{a.wearer}_{stamp}")
    iface = BearInterface()
    bear, i = iface.bear, iface.id
    rows, notes = [], []
    result = {'level': 0, 'reason': 'not started'}
    t0 = None
    armed = False
    found = {}                     # every register the probe changes, as read before any write
    t_done = None
    old_sigint = None
    sigint = SigInt()
    t_disabled = None
    try:
        # ---- 1. reads only --------------------------------------------------------------
        (te,), err = bear.get_torque_enable(i)[0]
        if te != 0 or err != 0x80:
            raise SystemExit(f"REFUSED: torque_enable={te}, error byte "
                             f"{err if err is None else hex(err)}; need 0 and 0x80.")
        (lim,), _ = bear.get_limit_i_max(i)[0]
        if not (lim is not None and 0.0 < lim <= P.I_MAX_RESTORE_A):     # NaN fails too
            raise SystemExit(f"REFUSED: limit_i_max reads {lim}; power-cycle the actuator.")
        found['limit_i_max'] = lim
        for name in ['mode'] + [n for n, _ in SETTINGS]:
            (v,), _ = getattr(bear, 'get_' + name)(i)[0]
            if v is None or v != v:                                    # None / NaN
                raise SystemExit(f"REFUSED: could not read {name} ({v}).")
            found[name] = v
        values, err = bulk(iface)
        pos, vel, iq, tw, tp, volts = values
        if max(tw, tp) >= P.PROBE_TEMP_MAX_C:
            raise SystemExit(f"REFUSED: temperature {max(tw, tp):.1f} C >= {P.PROBE_TEMP_MAX_C:g} C.")
        if not volts >= P.V_START_MIN:
            raise SystemExit(f"REFUSED: pack {volts:.2f} V < {P.V_START_MIN:g} V (charge it).")
        notes.append(f"start: act {math.degrees(pos):.2f} deg, {volts:.2f} V, "
                     f"{max(tw, tp):.1f} C; found {found}")
        print("PROBE: hands off the vest arm.")

        # ---- stillness; the budget starts here ------------------------------------------
        t0 = time.monotonic()
        win = []
        while True:
            now = time.monotonic()
            if now - t0 > P.PROBE_ABORT_S:
                raise Abort("the arm never came to rest (budget)")
            values, err = bulk(iface)
            if err != 0x80:
                raise Abort(f"error byte {hex(err)}")
            win.append((now, math.degrees(values[0])))
            while win and now - win[0][0] > P.PROBE_STILL_S:
                win.pop(0)
            if now - t0 >= P.PROBE_STILL_S and win:
                angles = [x for _, x in win]
                if max(angles) - min(angles) < P.PROBE_STILL_SPAN_DEG:
                    break
            time.sleep(LOOP_S)
        rest = sum(angles) / len(angles)
        why = PR.Plan.refuse(rest)
        if why:
            raise Abort(why)
        plan = PR.Plan(rest)
        notes.append(f"rest act {rest:.2f} deg; plan {plan.total:.2f} s of motion; "
                     f"stillness took {time.monotonic() - t0:.2f} s")
        # A8: never start a probe that cannot finish inside the budget. Checked before any
        # write, and again once the setpoint has settled, so a late start ends with the arm
        # never moved instead of a cut-off sweep.
        if time.monotonic() - t0 + plan.total > P.PROBE_ABORT_S:
            raise Abort(f"not enough time left: {time.monotonic() - t0:.2f} s used, the sweep needs "
                        f"{plan.total:.2f} s (loops stop at {P.PROBE_ABORT_S} s); the arm was not moved")

        # ---- 2. settings (each read back), Position Mode at the rest angle ---------------
        old_sigint = install_sigint(sigint)        # before the first write: see SigInt
        armed = True
        retried = []
        for name, val in SETTINGS:              # each written and read back in turn
            try:
                if set_confirmed(bear, i, name, val) > 1:
                    retried.append(name)
            except RuntimeError as e:
                raise Abort(f"setting not confirmed: {e}")
            sigint.check()
        try:
            iface.set_current_limit(P.PROBE_I_MAX_A)   # firmware limit + software clamp together
        except (RuntimeError, ValueError) as e:
            raise Abort(f"limit_i_max not confirmed: {e}")
        sigint.check()
        if (getattr(iface, 'last_limit_attempts', 1) or 1) > 1:
            retried.append('limit_i_max')
        if retried:
            notes.append(f"lost writes retried: {retried}")
        iface.enable_position_mode(math.radians(rest), settle_reads=3)   # setpoint settled, not passing through
        t_settled = time.monotonic()
        if (getattr(iface, 'last_mode_attempts', 1) or 1) > 1:
            notes.append(f"lost mode write retried ({iface.last_mode_attempts} attempts)")
        notes.append(f"setpoint settled {t_settled - t0:.2f} s after the stillness start")
        sigint.check()                             # before any motion
        if t_settled - t0 + plan.total > P.PROBE_ABORT_S:
            raise Abort(f"not enough time left after the setpoint settled ({t_settled - t0:.2f} s used, "
                        f"the sweep needs {plan.total:.2f} s); the arm was held, not moved")

        # ---- 3. the sweep -----------------------------------------------------------------
        reading = PR.Reading()
        tm0 = time.monotonic()
        nxt = tm0
        t_prev = tm0
        # pos_prev starts at the FIRST loop reading, not at the stillness angle: at L1 the free
        # arm can creep ~1 deg during the setpoint settle, and seeding the speed filter with
        # the old angle read as a +1.3 rad/s jump (Nov 30 S-c, case 871).
        pos_prev, v_f = None, 0.0
        over = 0
        u_hist = []
        while True:
            sigint.check()
            now = time.monotonic()
            if now - t0 > P.PROBE_ABORT_S:
                raise Abort(f"10 s budget reached ({now - t0:.2f} s; loops stop at {P.PROBE_ABORT_S} s)")
            g, ph = plan.goal(now - tm0)
            bear.set_goal_position((i, math.radians(g)))
            values, err = bulk(iface)
            t_now = time.monotonic()
            gap = t_now - t_prev
            t_prev = t_now
            pos, vel_reg, iq, tw, tp, volts = values
            act = math.degrees(pos)
            h = max(gap, 1e-4)
            if pos_prev is not None:
                v_f += ((pos - pos_prev) / h - v_f) * h / (P.VEL_FILTER_S + h)
            pos_prev = pos
            u = KT * iq
            u_hist = (u_hist + [u])[-BAND_MEAN_N:]
            lo, hi = PR.band(act)
            rows.append([round(t_now - t0, 4), ph, round(g, 3), round(act, 3), round(iq, 4),
                         round(u, 4), round(v_f, 4), round(volts, 3), round(lo, 3),
                         round(hi, 3), err])
            if err & iface.WATCHDOG_BIT:
                raise Abort(f"e-stop / watchdog bit (error {hex(err)})")
            if err != 0x80:
                raise Abort(f"error byte {hex(err)}")
            if gap > LOOP_GAP_TRIP_S:
                raise Abort(f"loop gap {gap * 1000:.1f} ms")
            if abs(iq) >= IQ_TRIP_A:
                raise Abort(f"|iq| {abs(iq):.2f} A >= {IQ_TRIP_A:g} A")
            over = over + 1 if abs(iq) >= IQ_ABORT_A else 0
            if over >= IQ_ABORT_N:
                raise Abort(f"|iq| >= {IQ_ABORT_A:g} A x{IQ_ABORT_N}")
            if abs(g - act) > P.PROBE_TRACK_DEG:
                raise Abort(f"tracking error {g - act:+.2f} deg at act {act:.1f}")
            if abs(v_f) > P.PROBE_SPEED_TRIP_RAD_S:
                raise Abort(f"speed {v_f:+.2f} rad/s")
            um = sum(u_hist) / len(u_hist)
            if len(u_hist) == BAND_MEAN_N and not lo <= um <= hi:
                raise Abort(f"torque {um:+.2f} N m outside [{lo:.2f}, {hi:+.2f}] at act {act:.1f} "
                            f"(an arm or a hand on the vest arm?)")
            if max(tw, tp) >= P.PROBE_TEMP_MAX_C:
                raise Abort(f"temperature {max(tw, tp):.1f} C")
            reading.add(ph, act, u)
            if ph == 'done':
                break
            nxt += LOOP_S
            time.sleep(max(MIN_SLEEP_S, nxt - time.monotonic()))
        result = reading.result()
        t_done = time.monotonic() - t0
    except Abort as e:
        result = {'level': 0, 'reason': f"ABORT: {e}"}
        t_done = None if t0 is None else time.monotonic() - t0
    except KeyboardInterrupt:
        result = {'level': 0, 'reason': 'ABORT: Ctrl-C'}
        t_done = None if t0 is None else time.monotonic() - t0
    except SystemExit:
        raise                                   # refusals before any write: no probe file
    except Exception as e:                      # noqa: BLE001  anything else: NO LEVEL, logged
        result = {'level': 0, 'reason': f"ABORT: unexpected {e!r}"}
        t_done = None if t0 is None else time.monotonic() - t0
    finally:
        ok = True
        if armed:                                  # Ctrl-C here is only counted (SigInt never raises)
            ok = False
            for _attempt in range(3):
                try:
                    ok = iface.disable()           # never raises Exception; Ctrl-C is ignored now,
                    break                          # and a stray one (non-main thread) is retried
                except KeyboardInterrupt:
                    continue
            if ok and t0 is not None:
                t_disabled = time.monotonic() - t0     # measured, not inferred from the margin
            if ok:
                bad = []
                try:
                    lim = found.get('limit_i_max')
                    if lim is not None:
                        iface.set_current_limit(lim)
                        if (getattr(iface, 'last_limit_attempts', 1) or 1) > 1:
                            notes.append("restore: a lost limit_i_max write was retried")
                except Exception as e:                    # noqa: BLE001
                    bad.append(f"limit_i_max ({e!r})")
                for name, _ in SETTINGS + [('mode', None)]:   # mode last
                    if name not in found:
                        continue
                    try:
                        if set_confirmed(bear, i, name, found[name]) > 1:
                            notes.append(f"restore: a lost {name} write was retried")
                    except Exception as e:                # noqa: BLE001
                        bad.append(f"{name} ({e!r})")
                if bad:
                    ok = False
                    notes.append(f"RESTORE FAILED: {bad}")
                    print(f"WARNING: restore failed for {bad}: power-cycle the actuator before "
                          f"wearing the vest.")
                else:
                    notes.append("restored every changed setting and the mode to the values found")
            else:
                print("WARNING: disable NOT confirmed. Cut actuator power.")
                notes.append("disable NOT confirmed")
    try:
        if t_done is not None and t_done > P.PROBE_BUDGET_S:
            result = {'level': 0, 'reason': f"over budget ({t_done:.2f} s)", 'late_result': result}
        elif t_disabled is not None and t_disabled > P.PROBE_BUDGET_S:
            result = {'level': 0, 'reason': f"disabled only at {t_disabled:.2f} s (over budget)",
                      'late_result': result}
        if not ok:
            result = {'level': 0, 'reason': 'exit not clean (see notes)', 'result_was': result}
        extra = {'wearer': a.wearer, 'note': a.note, 'seconds': None if t_done is None else round(t_done, 3),
                 'disabled_at_s': None if t_disabled is None else round(t_disabled, 3),
                 'ctrl_c_seen': sigint.count, 'ctrl_c_ignored': sigint.count - sigint.acted,
                 'theta_p_act': P.PROBE_ACT_DEG, 'turn_act': P.PROBE_TURN_ACT_DEG, 'notes': notes, 'csv': os.path.basename(base) + '.csv'}
        d = PR.write_probe_file(base + '.json', result, extra)
        PR.write_probe_file(os.path.join(LOG_SUBDIR, f"probe_{a.wearer}_latest.json"), result, extra)
        with open(base + '.csv', 'w', newline='') as f:
            w = csv.writer(f)
            for n in notes:
                f.write(f"# {n}\n")
            f.write(f"# result {result}\n")
            w.writerow(['t', 'phase', 'goal_act', 'act', 'iq', 'u', 'vel', 'volts', 'band_lo',
                        'band_hi', 'err'])
            w.writerows(rows)
        uid, gid = os.environ.get('SUDO_UID'), os.environ.get('SUDO_GID')
        if uid and gid:
            for p in (base + '.json', base + '.csv',
                      os.path.join(LOG_SUBDIR, f"probe_{a.wearer}_latest.json")):
                try:
                    os.chown(p, int(uid), int(gid))
                except OSError:
                    pass
        secs = '' if t_done is None else f" in {t_done:.2f} s"
        if d['level']:
            print(f"\nDONE: Level {d['level']}{secs}. Put the vest on.")
        else:
            print(f"\nNO LEVEL{secs}: {result.get('reason')}. The controller will run "
                  f"level-unknown (no model assist outside the read bands).")
        print(f"Probe file: {base}.json (also probe_{a.wearer}_latest.json)")
    finally:
        restore_sigint(old_sigint)     # even if writing the probe file raises
    return 0 if d['level'] else 1


if __name__ == '__main__':
    sys.exit(main())