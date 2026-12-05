"""Controller v2 parameters: V2_ARCHITECTURE v1.5 as amended by STAGE2_SPECS v1.0 (Nov 29, 2026)
and V2_1_SPEC v1.0 (v2.1, Dec 4, 2026; items 1-7; item 8's 0.25 Hz creep unchanged until its bench test).

One place for every number the v2 run loop (run_v2.py) and the v2 controller
(v2_control.py) use. Pure data and small pure functions: no bus, no I/O.
Change a value here only together with V2_ARCHITECTURE (the doc wins).

Units: torque N m (+ = up), angles in DEGREES unless the name ends in _rad,
vest angle = actuator angle + PHI_DEG.
"""
import math

import numpy as np

from main_controller.controller import KT, PHI_DEG

# ---- Tables (STAGE2_SPECS v1.0; Project doc TABLES_NOV29) -----------------------------
# y_L(vest) = spring - rig gravity, f_L(vest) = sliding friction, N m, Low zone, healthy unit
# on the Nov 29 bracket (cable fixed), provisional homing (top stop 116.5 act).
# [verified, sweep_tables method, raw-data 1843f40]: L1 bare 231437+231516; L2 bare
# 231706+231733 at 135-170, below that the L2 plate sweep 232040 + the plate fit
# 1.994 sin(vest - 42.8); L3 = the plate sweeps 232242+232316 + the same plate fit.
# The controller works in G-space (G = u + y), so RIG, the arm value and sin(vest) are gone
# (STAGE2_SPECS section 0): a +-3 deg frame error does not enter any control term.
# Above 170: the Nov 30 probe-range bare sweeps (0.15 rad/s, 2-deg bins, the mean of every
# complete sweep per level: L1 002352+002407; L2 002236+002250+011050+011118; L3 000914+000939
# +011319+011350; PROBE_RANGE_RESULTS_NOV30). Used by the probe; the hold window ends at 170.
VEST_GRID = np.concatenate([np.arange(105.0, 171.0, 5.0), [172.0, 174.0, 176.0, 178.0]])
NAN_ = float('nan')
Y = {
    1: np.array([1.735, 1.650, 1.620, 1.551, 1.461, 1.367, 1.277, 1.219, 1.126, 1.049,
                 1.013, 0.975, 0.937, 0.928, 0.954, 0.938, 0.975, 0.948]),
    2: np.array([4.155, 3.971, 3.900, 3.812, 3.663, 3.479, 3.465, 3.185, 2.994, 2.835,
                 2.742, 2.671, 2.587, 2.534, 2.533, 2.483, 2.506, 2.360]),
    3: np.array([NAN_, NAN_, NAN_, NAN_, 6.161, 5.780, 5.496, 5.261, 4.992, 4.754,
                 4.619, 4.531, 4.422, 4.341, 4.231, 4.093, 3.845, 3.323]),
}
FRICTION = {
    1: np.array([0.864, 0.934, 0.960, 0.984, 0.983, 0.982, 0.979, 0.970, 0.953, 0.937,
                 0.935, 0.924, 0.942, 0.940, 0.834, 0.855, 0.837, 0.840]),
    2: np.array([1.158, 1.337, 1.356, 1.367, 1.335, 1.319, 1.098, 1.239, 1.209, 1.167,
                 1.158, 1.129, 1.112, 1.085, 1.055, 1.050, 1.038, 0.943]),
    3: np.array([NAN_, NAN_, NAN_, NAN_, 1.188, 1.445, 1.404, 1.397, 1.374, 1.333,
                 1.336, 1.322, 1.300, 1.295, 1.227, 1.171, 0.923, 0.868]),
}
LEVELS = (1, 2, 3)
# Lowest measured vest angle per level. Below it the table is held flat (np.interp clamps)
# and the model term of the lift law is tapered to zero over G_LOW_SPAN_DEG (as V2 v1.5's
# g_low did below 105): a held-flat y under-states a spring that grows downward.
Y_VALID_LO = {1: 105.0, 2: 105.0, 3: 125.0}


def tables_hash():
    """12-hex fingerprint of the y and f tables: a probe file built on other tables is refused."""
    import hashlib
    h = hashlib.sha256()
    for tab in (Y, FRICTION):
        for L in LEVELS:
            h.update(np.round(np.nan_to_num(tab[L], nan=-999.0), 4).tobytes())
    h.update(VEST_GRID.tobytes())
    return h.hexdigest()[:12]


# ---- Pack voltage (STAGE2_SPECS 2.3; CNHL 6S, Nov 22 battery note) ------------------------
V_START_MIN = 21.6                 # refuse to start below this (at rest)
V_WARN = 21.6                      # filtered voltage: log a warning once
V_END = 21.0                       # filtered voltage: fade and end the run
V_FILTER_S = 2.0                   # low-pass on the in-loop reading (it sags under load)
V_MIN_FIRMWARE = 19.2              # min_voltage written per run (3.2 V/cell), never saved
PROBE_FILE_MAX_AGE_S = 12 * 3600.0


def _clean(level, tab):
    m = ~np.isnan(tab[level])
    return VEST_GRID[m], tab[level][m]


def y_table(level, vest_deg):
    """y_L at a vest angle (held flat outside the measured range)."""
    g, v = _clean(level, Y)
    return float(np.interp(vest_deg, g, v))


def _f(level, vest_deg):
    g, v = _clean(level, FRICTION)
    return float(np.interp(vest_deg, g, v))


def friction(level, vest_deg):
    """f_L at a vest angle; level None or 0 -> the mean of the three (creep, checks)."""
    if level in LEVELS:
        return _f(level, vest_deg)
    return sum(_f(L, vest_deg) for L in LEVELS) / len(LEVELS)


def friction_min(vest_deg):
    return min(_f(L, vest_deg) for L in LEVELS)


# ---- Current numbers (V2 §7). The cap is per run: 5.5 (first worn runs) or 8.0 A. -----
CAP_CHOICES_A = (5.5, 8.0)
TRIP_3X_ABOVE_CAP_A = 0.2          # over-current: cap + 0.2 A for 3 samples
TRIP_1X_ABOVE_CAP_A = 0.5          # or cap + 0.5 A once
LIMIT_ABOVE_CAP_A = 0.7            # firmware limit_i_max = cap + 0.7 (8.7 A at 8.0)
I_MAX_RESTORE_A = 5.5              # the highest limit_i_max a script may START from (preflight).
                                   # Scripts restore the value they FOUND (the Nov 29 dump reads
                                   # 5.0 at power-up; config.MAX_IQ says 5.5: Sam to reconcile).

# ---- Shaping (V2 §7) ------------------------------------------------------------------
RATE_UP_NM_S = 4.0                 # applied to the FINAL output (review #14, Nov 11)
RATE_DOWN_NM_S = 20.0
TAPER_ACT_LO_DEG, TAPER_ACT_HI_DEG = 90.0, 105.0   # = config MODE0 taper (vest 162-177)


def taper_up(act_deg):
    """Upward-torque joint-limit scale at an actuator angle (same as joint_limit_scale)."""
    return min(1.0, max(0.0, (TAPER_ACT_HI_DEG - act_deg) / (TAPER_ACT_HI_DEG - TAPER_ACT_LO_DEG)))


def effective_ceiling(vest_deg, cap_a, derate):
    """Command cap x KT x taper(at that vest angle) x thermal derate, N m (V2 §6.1 check 5).
    Pass the vest angle at the creep's TOP."""
    return cap_a * KT * taper_up(vest_deg - PHI_DEG) * derate


# ---- Sensing (V2 §3) ------------------------------------------------------------------
VEL_FILTER_S = 0.010               # first-order filter on the position derivative
ACC_FILTER_S = 0.010               # and on the derivative of that
PERIOD_S = 0.002                   # 500 Hz

# ---- States (V2 §4) --------------------------------------------------------------------
IDLE, LIFT, SETTLE, HOLD, LOWER, FAULT = 'IDLE', 'LIFT', 'SETTLE', 'HOLD', 'LOWER', 'FAULT'
STATES = (IDLE, LIFT, SETTLE, HOLD, LOWER, FAULT)
STATE_CODE = {s: i for i, s in enumerate(STATES)}

LATCH_ON_RAD_S, LATCH_OFF_RAD_S, LATCH_MIN_ON_S = 0.15, 0.08, 0.150
# v2.1 item 6 (V2_1_SPEC, OK'd by Sam Dec 4): debounce. LIFT -> SETTLE needs the speed below
# LATCH_OFF for this long (after LATCH_MIN_ON_S); the command is held at the output of the
# first slow sample meanwhile (the value v2.0 froze). SETTLE -> LIFT needs above LATCH_ON this long.
# IDLE -> LIFT is not debounced (latency of a real lift).
LATCH_OFF_DEBOUNCE_S, LATCH_ON_DEBOUNCE_S = 0.060, 0.030
LATCH_ON_FAST_RAD_S = 0.5          # v2.1.1: SETTLE -> LIFT at once above this (no flicker is this fast;
                                   # a fast re-lift must latch before run_v2's 1 rad/s upward trip)
STILL_SPAN_DEG, STILL_WINDOW_S, HOLD_MIN_VEST_DEG = 0.1, 0.3, 120.0
SETTLE_TIMEOUT_S = 1.0
LOWER_BELOW_ANCHOR_DEG = 2.0
LOWER_SPEED_RAD_S, LOWER_SPEED_S = 0.15, 0.050
LOWER_SPEED_COUNT_S = 0.040        # v2.1 item 3: downward speed > LOWER_SPEED_RAD_S in at least
                                   # this much of the last LOWER_SPEED_S (v2.0: all 50 ms in a row,
                                   # which stick-slip lowerings kept restarting)
SAG_FADE_NM_S = 6.0                # v2.1 item 4 (D2): a LOWER entered by the sag rule fades at this
                                   # rate (~0.9 s from 5.36 N m); one downward sample past
                                   # SAG_FADE_FAST_RAD_S during it switches to RATE_DOWN_NM_S
SAG_FADE_FAST_RAD_S = 0.5          # V2_1_SPEC said 0.15 rad/s or the speed rule: a relaxed overloaded arm
                                   # passes that within ~0.1 s, so the slow fade changed nothing (fake
                                   # wearer: fell 18.8 deg vs v2.0's 19.7). At 0.5 rad/s, no speed rule:
                                   # 14.7 deg; deliberate fast lowerings unchanged (V2_1_BUILD F4)
UNLOAD_ABOVE_CREEP_DEG = 1.0       # theta > theta_a + creep amplitude + this
UNLOAD_SPEED_RAD_S, UNLOAD_SPEED_S = 0.15, 0.100
UNLOAD_LIFT_BLOCK_S = 1.0

# ---- Hold law (V2 §5) -----------------------------------------------------------------
KP, KI, KD = 40.0, 60.0, 1.5
INTEG_SAT_BELOW_DEG = 1.0          # the integral's input saturates this far below the setpoint
                                   # (V2 v1.4; v1.3 froze it beyond 0.3 deg: no pick-up)
HOLD_CEILING_MARGIN_NM = 1.0       # once the hold's band has a value: band value + f + 1.0
CREEP_HZ = 0.25
CREEP_DEG_PER_NM = 1.0             # amplitude = 1.0 deg x f_ref / 1 N m (as --creep-scale-f 1)
CREEP_DEG_RANGE = (0.5, 2.0)
CREEP_FF_GAIN = 0.7                # x f_ref [proposal, Nov 11; bench 0.8 x the true f]
CREEP_CYCLES_DISCARD, CREEP_CYCLES_READ = 1, 2   # read = cycles 2-3 (~12 s; STAGE2 1a; was 4-6)
CREEP_EASE_CYCLES = 1.0            # amplitude and feedforward ease in over cycle 1 (STAGE2 1a;
                                   # v1.4 used cycles 1-2), so cycles 2-3 run at full amplitude
# v2.1 items 2-3 (D1): the hold starts from a pick-up prior = the stored readings' prediction at
# the anchor - MARGIN_NM - PICKUP_UNDER_NM (today's readings, else the wearer's latest earlier-day
# learner file at the same probe level; pick-up only, never the assist or the ceiling).
PICKUP_UNDER_NM = 0.3
INTEG_SAT_PRIOR_DEG = 0.3          # with a prior, the integral's input saturates here instead ...
PICKUP_FULL_INTEG_S = CREEP_CYCLES_DISCARD / CREEP_HZ
                                   # ... once the discarded creep cycle is over (4 s; 0 = the spec's
                                   # version, 0.3 deg from entry). The prior starts ~0.7 N m UNDER the
                                   # need and the wearer may still carry part of the arm for a second
                                   # or two: the full-rate integral fills that gap (fake wearer: with
                                   # 0.3 deg from entry or from 1 s, a wearer relaxing over 2 s sagged out)
PICKUP_FLOOR = True                # ... and until then the integral keeps >= P0, so a wearer who still
                                   # carries the arm while the hold ramps up does not unwind it
CREEP_START_S = 1.5                # the creep (and its feedforward) eases in from here to the end of
                                   # cycle 1 (v2.0: from 0), all holds: the pick-up's first 1.5 s has no
                                   # down-leg. Cycles 2-3 (the reading) are unchanged. Fake wearer
                                   # (V2_1_BUILD): pick-up kept 10/10 with both, 7/10 with neither, v2.0 0/10.
assert 0.0 <= CREEP_START_S * CREEP_HZ < CREEP_EASE_CYCLES

# ---- Reading checks (V2 §6.1) ---------------------------------------------------------
WINDOW_VEST_DEG = (130.0, 170.0)  # STAGE2 1a (was 150-170)
TRAVEL_MIN_DEG, TRAVEL_ASYM_MAX_DEG = 0.5, 0.5
SPLIT_BAND = (0.25, 1.4)           # x f_ref
CYCLE_AGREE_NM = 0.2                # STAGE2 1a (was 0.1): a rising pair reads low (safe side)
HEADROOM_NM = 0.15

# ---- Learner v2: residual envelope (STAGE2_SPECS v1.0 1a) ------------------------------
STORE_N = 8                        # accepted readings kept (newest last)
BIN_DEG = 4.0                      # envelope bands, from WINDOW_VEST_DEG[0]
LOAD_DROP_NM = 0.5                 # a reading this far below its band's value clears every band
DROP_CHECK_S = 0.1                 # v2.1 item 5: how often a hold, after its reading, checks the mean
                                   # torque over its last whole creep period against the stored readings
MARGIN_NM = 0.40                   # reading units, applied to every value used (upward bench bias
                                   # +0.16 plus drift; BENCH_D, V2 v1.5)
K_TOP_NM_PER_DEG = 0.5             # v2.1 item 2: the pick-up prior's taper beyond the stored readings
                                   # (pick-up only). NOT the assist: as R_hat's taper (V2_1_SPEC item 1)
                                   # it failed S-a at 0.35 (stale tool readings above the top, L3).
TOP_FALL_NM_S = 10.0               # v2.1 item 1: approaching the highest stored reading, the LIFT model
                                   # term is capped to reach 0 there falling at this rate at the
                                   # present speed (< RATE_DOWN_NM_S, so the delivered output follows;
                                   # the 2x margin covers a lift that speeds up on the way)

# ---- Assist (V2 §7) -------------------------------------------------------------------
ALPHA_STEPS = (0.0, 0.10, 0.20, 0.35)    # 0 = hold-only session (no LIFT torque). 0.50 removed
                                         # Nov 30: S-a FAILS at 0.5 (L3, tool set down between holds,
                                         # 0.023 > 0.01); passes at 0.35. Re-add only after a fix passes S-a.
KF = 0.75
G_LOW_SPAN_DEG = 10.0              # model term tapered 0 -> 1 over the 10 deg below Y_VALID_LO
BLEND_HI_RAD_S = 0.45              # w(theta_dot): 0 at LATCH_OFF, 1 at this (Phase 1 V_HI)

# ---- Trips (V2 §8; every trip -> FAULT: zero, confirmed disable, run ends) -------------
TRIP_SPEED_UP_RAD_S = 1.0          # every state except LIFT, command > 0
TRIP_ACC_UP_RAD_S2, TRIP_ACC_COUNT = 120.0, 3   # LIFT, SETTLE, LOWER, command > 0
TRIP_LOOP_DT_S = 0.010
RUN_CAP_WORN_S = 60.0

# ---- Pre-donning probe (STAGE2_SPECS v1.0 1c, as amended Nov 29: Position Mode) ----------
# The probe is a short sweep, run with the cuff EMPTY, in the same Position Mode, gains and
# limits as observer_excitation.py's table sweeps, so its reading is the table method itself.
PROBE_ACT_DEG = 98.0               # theta_p, act (vest 170): DEFINES the read band (vest 171.5-175.5).
                                   # PROBE_RANGE_RESULTS_NOV30 v1.1 (A10, OK'd by Sam Nov 30): min
                                   # gap 1.56 N m, and the band stays below L3's drop above vest
                                   # 176, so a +-2 deg frame shift moves L3's reading <= 0.24.
PROBE_SPEED_RAD_S = 0.15
PROBE_RAMP_S = 0.2                 # soft start / stop of each leg
PROBE_DWELL_S = 0.3
PROBE_STILL_S, PROBE_STILL_SPAN_DEG = 0.5, 0.1
PROBE_ABOVE_DEG = 6.5              # the rest angle must be >= theta_p + this. 6.5 keeps the
                                   # read band's top (+5.5) above the down leg's start ramp
                                   # (0.86 deg at 0.15 rad/s, 0.2 s): 5.5 + 0.86 < 6.5
                                   # (Claude Code review, Nov 30; probe.py asserts it).
PROBE_REST_MAX_DEG = 118.0         # ... and below MAX_ANGLE (homing sanity)
PROBE_BUDGET_S = 10.0              # stillness check start -> DONE / NO LEVEL (Sam, Nov 29)
PROBE_ABORT_S = 9.9                # the loops abort here, so the disable is done inside 10.0 s
                                   # (Nov 30 S-c: aborts at > 10.0 logged 10.000-10.003 s)
PROBE_READ_DEG = (1.5, 5.5)        # read band: this far ABOVE theta_p, constant-speed parts
PROBE_TOL_NM = 0.5                 # |y_probe - y_L| to accept level L
PROBE_BAND_DOWN_NM = 0.8           # torque band: u >= -(y_L3 + f_L3 + this)
PROBE_BAND_UP_NM = 0.5             #              u <= -(y_L1 - f_L1 - this) inside the tables.
                                   # A13.2 (Dec 2): was 0.3. On the Nov 30 L1 sweeps' up leg the
                                   # 20 ms mean came within 0.006 / 0.022 N m of the 0.3 limit at
                                   # act 101-103 (inside the read band), 4-10 windows per sweep
                                   # within 0.05 [Claude Code + Opus], so blind L1 probes would
                                   # often end NO LEVEL (a B2 failure). One-leg hands are now
                                   # caught by the friction-split check; a steady load stays A2.
PROBE_BAND_UP_ABOVE_TABLES_NM = 1.0   # above the tables' top: u <= +this (y unknown there)
PROBE_TRACK_DEG = 8.0               # |goal - position|. A13 (Dec 1): the Nov 30 probe-range sweeps
                                   # (same gains, 0.15 rad/s) lag on the down leg by up to 3.5 / 4.6
                                   # / 5.7 deg at L1 / L2 / L3, and up to 3.4 on the up leg. The old
                                   # 4.0 (from 1.4 deg at 0.10 rad/s) aborted SH-3 at 1.56 s.
# A13 (Dec 1): the legs turn and end OUTSIDE the read band, so the LAGGING arm crosses the whole
# band while the setpoint still moves at constant speed (the Nov 30 sweeps turned at act 85).
PROBE_TURN_ACT_DEG = 91.5          # down leg's turnaround (vest 163.5). Band bottom 99.5 - design
                                   # lag 7.0 - the stop ramp 0.86 = 91.64 >= 91.5 (probe.ramp_ok).
                                   # L3's down leg draws 8.8-8.9 A in act 91.5-98 vs 8.65-8.8 A
                                   # above (Claude Code, Dec 2), and 9.0-9.08 A in the 0.3 s after
                                   # the setpoint stops: ~0.3 A more than turning at 98.
PROBE_LAG_DOWN_DEG = 7.0           # design down-leg lag for probe.ramp_ok (measured max 5.7)
PROBE_SPLIT_TOL_NM = 0.4           # A13.1 (Dec 2): the friction split (half the up-minus-down
                                   # torque difference) must be within this of the matched level's
                                   # table friction. Nov 30 sweeps, read band: within +-0.035 at
                                   # every level. A hand on ONE leg skews it (Claude Code: L1 with
                                   # +3 N m on the down leg read L2, split 2.35 vs 0.85); with an 8
                                   # deg tracking limit, tracking no longer catches that hand. A
                                   # wrong level needs y off by >= 0.7, i.e. the split off by >= 0.7.
# The up leg still ends at the rest angle (lifting the empty arm above its rest would need
# upward torque close to the torque band's +1.0 limit at L1). Samples taken while either leg's
# setpoint is in its final stop ramp are NOT read (phases 'down_stop' / 'up_stop'), so a lagging
# arm is read only at constant setpoint speed. At L1 (rest ~108.5, up lag <= 2.7 deg measured)
# the arm leaves the band 1.5 deg before the up leg's stop ramp; at L2/L3 the arm rests on the
# stop (~115.8). Too few samples -> NO LEVEL, never a guess.
PROBE_SPEED_TRIP_RAD_S = 0.30
PROBE_I_MAX_A = 10.0               # aborts 9.5 A x3, trip 9.8 A (observer_excitation's rule)
PROBE_TEMP_MAX_C = 50.0
PROBE_MIN_SAMPLES = 40             # per leg in the read band (the 250 Hz probe loop gets ~116)


# ---- Power-up configuration (Nov 29 config dumps, id 1; identical before and after the re-home)
# run_v2 refuses unless the actuator reads these: Position-Mode settings left in RAM by a sweep
# or a probe (gains, velocity/acceleration limits, position limits) must never reach a worn run.
# Changed flash -> update these from a fresh config_dump.py, never loosen the check.
POWERUP_CONFIG = {
    'p_gain_iq': 0.02, 'i_gain_iq': 0.02, 'd_gain_iq': 0.0,
    'p_gain_id': 0.02, 'i_gain_id': 0.02, 'd_gain_id': 0.0,
    'p_gain_velocity': 1.0, 'i_gain_velocity': 0.01, 'd_gain_velocity': 0.0,
    'p_gain_position': 0.0, 'i_gain_position': 0.0, 'd_gain_position': 0.0,
    'limit_velocity_max': 1000.0, 'limit_acc_max': 50.0,
    'limit_position_min': -50.26548385620117, 'limit_position_max': 50.26548385620117,
}
POWERUP_RTOL, POWERUP_ATOL = 1e-4, 1e-6     # float32 read-backs


def close(read, want, rtol=POWERUP_RTOL, atol=POWERUP_ATOL):
    """True only if read is a finite number within tolerance of want (None and NaN fail)."""
    try:
        return abs(float(read) - want) <= atol + rtol * abs(want)
    except (TypeError, ValueError):
        return False