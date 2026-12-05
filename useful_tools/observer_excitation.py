"""
Observer excitation harness. The ACTUATOR drives the arm in Position Mode; the
script logs a fixed-rate record of goal, position, velocity and current for
fitting a state observer offline.

USAGE
-----
    python3 useful_tools/observer_excitation.py --mode sweep \\
        --arm-mass-kg 0 --arm-com-m 0.2739
    python3 useful_tools/observer_excitation.py --mode sine \\
        --freq-hz 0.3 --arm-mass-kg 1.5025 --arm-com-m 0.2739
    python3 useful_tools/observer_excitation.py --mode sine --j-sine \\
        --arm-mass-kg 0 --arm-com-m 0 --center-deg 65 --amp-deg 5 \\
        --freq-hz 2.5 --cycles 14 --velocity 0.10 --soft-start-s 0.3

--i-max A (Oct 28): per-run current limit (limit_i_max), 5.5 (default) to
config.IQ_CEILING (10 A), for stronger spring settings. The aborts scale with it
(sustained abort A - 0.5, one-sample trip A - 0.2, park release A - 0.5; defaults
5.0 / 5.3 / 5.0). Restored to 5.5 after a confirmed disable.
--bottom-deg D (Oct 28): lowest point of the sweep, 30 (default) to 60 deg. The
down-leg current peaks near the bottom, so a stronger spring needs a higher one.
(Nov 29, STAGE2_SPECS 2.1: up to 95 deg, for the short probe-range sweeps.)

--top-deg T (Nov 29, STAGE2_SPECS 2.1): highest point of the sweep, 100 (default)
to 112 deg, sweep only. The probe-range tables (vest ~157-184) need bare sweeps
up near the top stop (provisional homing: stop 116.5, the L1 arm can rest at
~108.5). The sweep envelope's top follows T; every other mode keeps 100. Goals
stay clamped to MAX_ANGLE (118), and the park stays at 110 (HIGH) or 24 (LOW).

--no-spring (Nov 5, STATE 8 #37): the friction map. Bare rig with NO spring
installed, sweep only. Without a spring the released arm DROPS to the bottom
bracket stop (~0 deg) instead of rising, so: the arm must start resting low
(NO_SPRING_START_MIN_DEG..NO_SPRING_START_MAX_DEG; resting high means the spring
is still in), the approach may start below MIN_ANGLE, the firmware
limit_position_min is the flash value (-5 deg) instead of MIN_ANGLE so the arm
resting on the stop doesn't latch Joint Limit, the park is LOW at
NO_SPRING_PARK_DEG, and --bottom-deg may go down to 20. Goals after the
approach are still clamped to MIN_ANGLE..MAX_ANGLE; aborts and --i-max
unchanged (5.5 A). The CSV header says no_spring=True; sweep_tables() refuses
it unless asked (allow_no_spring), so a hold script can't use it as a spring table.

--mirror (Dec 4, LEFT_MIRROR_PIN S2): the left vest arm's actuator is mounted MIRRORED
(raising the arm DEcreases its raw angle). The bus object is wrapped in
useful_tools/mirror_bear.MirrorBear right after the port opens, so every read, goal and
firmware position limit is sign-flipped and the script works in its usual frame (arm up =
angle up, top stop +116.5 after homing with set_posi(-2.0333)). Sweep mode only; refused with
--mode sine, --no-spring and --j-sine. The CSV header records mirror=True; every CSV value is
in the script's frame. A mirrored unit run without --mirror (or --mirror on an unmirrored unit)
reads about -116.5 deg at the top and is refused by the start check before any write.

--park auto|high|low (Nov 8): which stop to park toward before the release.
auto (default) decides from the torque model below, which uses the Level 1
spring table and puts the load on the arm line. With a load fitted that model
can pick the wrong stop (Nov 8, Claude Code: a 1.137 kg plate at Level 2 would
have parked LOW at 24 deg and sprung ~90 deg into the top stop), so a run with
--arm-mass-kg > 0 must say --park high or --park low; auto is refused before the
port opens. Choose from a same-session bare sweep: if spring - rig - load stays
positive up to the top, the released arm rises, so --park high. The header
records the choice and what the model would have said. --no-spring parks LOW
and refuses --park high.

--j-sine (Oct 15): the J sine test (fit_j_sine.py). Bare rig, small fast sines;
raises limit_velocity_max to 2 rad/s and limit_acc_max to 30 rad/s^2 for that
run only (see the J_SINE_* constants). Aborts and current limits unchanged.

Real-time priority (sudo chrt -f 80) is deliberately deferred: the position
loop runs in the actuator firmware, so host jitter only delays goal updates
and samples -- it cannot destabilise the loop -- and every row logs loop_dt
so the jitter is visible in the data.

--arm-mass-kg / --arm-com-m are REQUIRED, no defaults, and parsed before
BearInterface() opens the port -- same rule as validate_model.py. They are
written into every CSV row.

MODES
-----
sweep  validate_model.py's constant-velocity legs: approach to SWEEP_TOP_DEG,
       down to SWEEP_BOTTOM_DEG, dwell, up to SWEEP_TOP_DEG, at --velocity.
sine   goal = center + A * env(t) * sin(2*pi*f*t), sent every loop, for
       --cycles cycles. env() is a smoothstep that ramps the amplitude IN over
       the first cycle and OUT over the last, so the goal starts and ends at
       center with zero velocity (--cycles >= 3 gives at least one full-
       amplitude cycle). Before the sine, the arm is brought to center with a
       constant-velocity approach leg at --velocity.

Both modes park before disabling, toward the stop the arm goes to when
released, chosen from the torque model at the low park angle:
net = tau_spring - tau_gravity_total (controller.py, with the given load).
net > 0 (spring wins) parks HIGH (PARK_HIGH_DEG); otherwise LOW (PARK_LOW_DEG,
as validate_model.py), unless --park overrides it. Net and the choice are
printed before the port opens, again before the Enter prompt, and written to
the CSV header. The park ends only when the ARM is within PARK_ARRIVE_DEG of
PARK_DEG (Nov 8, STATE 8 #25: it used to end when the goal got there, so a
lagging arm was released mid-range and logged as "parked"). It is monitored and
releases at once (the arm may move) if |present_iq| > PARK_IQ_ABORT_A for
PARK_IQ_COUNT consecutive samples or > IQ_TRIP_A on one sample, the arm has
not moved PARK_PROGRESS_DEG toward PARK_DEG within PARK_STALL_S, the arm is
still more than PARK_ARRIVE_DEG away PARK_ARRIVE_S after the goal got there,
or at PARK_DEADLINE_S. Every early release is written to the CSV with its
reason; an error byte seen during the park is logged, not released on (the run
usually ended because of it). Park samples are logged with phase='park'.

--soft-start-s sets the ramp time at each end of a constant-velocity leg. In
sweep mode the constant-velocity span of each leg is printed before the port
opens and the script refuses if it is < MIN_CONST_SPAN_DEG.

ENVELOPE (checked BEFORE enabling; the script refuses to start if violated)
--------
  * the excitation trajectory stays inside actuator ENVELOPE_MIN_DEG ..
    ENVELOPE_MAX_DEG (20..100 deg; a sweep's top may be raised to --top-deg,
    <= 112, Nov 29). The only motion outside it is the
    approach from the rest position (the load rests on the top stop at
    115-119 deg and cannot be repositioned by hand -- same handling as
    validate_model.py) down to the start of the trajectory.
  * peak goal velocity <= MAX_GOAL_VELOCITY (A*2*pi*f for sine; --velocity
    for sweep and for the approach leg).
  * planned run time, including the approach, <= RUN_CAP_S.

RUNTIME ABORTS (all park, then disable)
--------------
  |present_iq| > IQ_ABORT_A for IQ_ABORT_COUNT consecutive samples, or
  > IQ_TRIP_A on any single sample; |goal - pos| > TRACKING_ABORT; error byte
  != 128; effective temperature >= TEMP_MAX; elapsed since enable > RUN_CAP_S;
  Ctrl-C.

NO TORQUE IS COMMANDED DIRECTLY. Position Mode does the driving.
"""
import argparse
import csv
import math
import os
import sys
import time

from main_controller.bear_interface import BearInterface
from main_controller.controller import (
    actuator_to_vest_deg, tau_gravity_total, tau_spring)
from main_controller.config import (
    LOG_DIR, MIN_ANGLE, MAX_ANGLE, TEMP_WARN, TEMP_MAX, SAFETY_CHECKS_CONFIRMED, IQ_CEILING)

# --- Envelope ----------------------------------------------------------------
ENVELOPE_MIN_DEG = 20.0      # the excitation trajectory must stay inside this
ENVELOPE_MAX_DEG = 100.0
MAX_GOAL_VELOCITY = 0.8      # rad/s, peak goal velocity anywhere in the run
RUN_CAP_S = 120.0            # s, enable-to-end (park not included)
# Current aborts. Set from MEASURED bare-rig current, not a friction-free
# estimate: the first run (observer_sweep_bare_20260930_144400) tripped the
# old 4.0 A threshold at 4.095 A, act 59.6 deg, on a normal down leg.
# August bare sweeps model_validation_20260820_234335 / _235718, steady-state
# down leg, max |iq| per 10 deg bin: 20 deg 4.76/4.82, 30 deg 4.65/4.67,
# 40 deg 4.51/4.53, 60 deg 4.20/4.43 A (down legs overall 3.2-4.8 A; up legs
# <= 3.1 A). Wrench up leg predicted ~4.5 A with friction. Firmware
# limit_i_max stays 5.5 A (LIMIT_I_MAX below).
IQ_ABORT_A = 5.0             # A, |present_iq| sustained abort threshold...
IQ_ABORT_COUNT = 3           # ...for this many consecutive samples
IQ_TRIP_A = 5.3              # A, |present_iq| immediate abort (one sample)
MIN_SOFT_START_S = 0.3       # s, floor on --soft-start-s
MIN_CONST_SPAN_DEG = 20.0    # deg, sweep legs must have this much at full speed
SWEEP_TOP_DEFAULT_DEG = 100.0  # --top-deg default (the Oct-Nov sweeps)
SWEEP_TOP_MAX_DEG = 112.0      # Nov 29: >= 4.5 deg below the provisional top stop (116.5)
SWEEP_BOTTOM_MAX_DEG = 95.0    # Nov 29: short probe-range sweeps (was 60)

# --- J sine test (--j-sine; PLAN Block 4b, pinned 2026-10-15) -------------------
# Small, fast sines on the BARE rig to identify J from how the in-phase motor
# torque grows with frequency^2 (fit_j_sine.py). The default limits below
# (1 rad/s, 5 rad/s^2) would flatten a 2.5 Hz sine, so --j-sine raises the
# Position-Mode velocity/acceleration limits FOR THIS MODE ONLY. Current limits
# (limit_i_max 5.5 A) and every abort (IQ_ABORT_A, IQ_TRIP_A, TRACKING_ABORT,
# temperature, run cap, park) are unchanged.
J_SINE_MAX_GOAL_VELOCITY = 1.5    # rad/s, sampled sine goal (default modes 0.8)
J_SINE_MAX_GOAL_ACC = 27.0        # rad/s^2, sampled sine goal (90% of the limit)
J_SINE_LIMIT_VELOCITY_MAX = 2.0   # rad/s, firmware limit_velocity_max (default 1.0)
J_SINE_LIMIT_ACC_MAX = 30.0       # rad/s^2, firmware limit_acc_max (default 5.0)
J_SINE_MAX_AMP_DEG = 6.0          # deg
J_SINE_CENTER_MIN_DEG = 60.0      # deg (actuator); keeps the spring loading the
J_SINE_CENTER_MAX_DEG = 90.0      #   gears one way and current under the aborts
J_SINE_MAX_FREQ_HZ = 3.0

# --- No-spring friction map (--no-spring; Nov 5) ----------------------------
NO_SPRING_START_MIN_DEG = -3.0     # deg: the arm rests on the bottom bracket stop (~0)
NO_SPRING_START_MAX_DEG = 30.0     # deg: resting higher means the spring is still in
NO_SPRING_PARK_DEG = 10.0          # deg: park low; the release drops <= 10 deg onto the stop
NO_SPRING_BOTTOM_MIN_DEG = 20.0    # deg: lowest --bottom-deg (the envelope minimum)
FIRMWARE_POSITION_MIN_NO_SPRING = math.radians(-5.0)  # flash value (STATE 2.2)

# --- Arguments: parsed and checked BEFORE BearInterface() opens the port ----
_ap = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
_ap.add_argument('--mode', choices=('sweep', 'sine'), required=True)
_ap.add_argument('--arm-mass-kg', type=float, required=True,
                 help='mass of the load actually fitted, kg (0 for bare rig)')
_ap.add_argument('--arm-com-m', type=float, required=True,
                 help='distance from pivot to the load CoM, m')
_ap.add_argument('--velocity', type=float, default=0.10,
                 help='sweep leg / approach velocity, rad/s (default 0.10)')
_ap.add_argument('--soft-start-s', type=float, default=1.5,
                 help=f'leg ramp time at each end, s (default 1.5, '
                      f'min {MIN_SOFT_START_S})')
_ap.add_argument('--freq-hz', type=float, default=None,
                 help='sine frequency, Hz (required for --mode sine)')
_ap.add_argument('--amp-deg', type=float, default=20.0,
                 help='sine amplitude, deg (default 20)')
_ap.add_argument('--center-deg', type=float, default=60.0,
                 help='sine center, actuator deg (default 60)')
_ap.add_argument('--cycles', type=int, default=5,
                 help='sine cycles incl. ramp-in and ramp-out (default 5, min 3)')
_ap.add_argument('--i-max', type=float, default=5.5,
                 help='per-run current limit, 5.5-10 A (aborts scale with it)')
_ap.add_argument('--bottom-deg', type=float, default=30.0,
                 help='lowest point of the sweep, 30-95 deg (default 30)')
_ap.add_argument('--top-deg', type=float, default=100.0,
                 help='highest point of the sweep, 100-112 deg (default 100; sweep only)')
_ap.add_argument('--no-spring', action='store_true',
                 help='friction map: bare rig, NO spring installed, sweep only '
                      '(arm starts low, parks low, --bottom-deg down to 20)')
_ap.add_argument('--j-sine', action='store_true',
                 help='J sine test: bare rig, sine only, amp <= '
                      f'{J_SINE_MAX_AMP_DEG:g} deg, centre {J_SINE_CENTER_MIN_DEG:g}-'
                      f'{J_SINE_CENTER_MAX_DEG:g} deg, <= {J_SINE_MAX_FREQ_HZ:g} Hz; '
                      'raises limit_velocity_max / limit_acc_max for this run only')
_ap.add_argument('--mirror', action='store_true',
                 help='the actuator is mounted MIRRORED (the left arm): sign-flip every read, '
                      'goal and position limit (useful_tools/mirror_bear.py); sweep only')
_ap.add_argument('--park', choices=('auto', 'high', 'low'), default='auto',
                 help='stop to park toward before the release: auto (torque model; '
                      'bare rig only), high or low (required with a load)')
_args = _ap.parse_args()

if not SAFETY_CHECKS_CONFIRMED:
    raise SystemExit("REFUSED: config.SAFETY_CHECKS_CONFIRMED is False. Trace "
                     "the ESTOP wiring, check the bench fixture, confirm real "
                     "tunables, then have a human set it.")
# NaN compares False against everything, so it would slip through every
# envelope check below. Reject non-finite values first.
for _name in ('arm_mass_kg', 'arm_com_m', 'velocity', 'soft_start_s',
              'freq_hz', 'amp_deg', 'center_deg', 'i_max', 'bottom_deg', 'top_deg'):
    _v = getattr(_args, _name)
    if _v is not None and not math.isfinite(_v):
        _ap.error(f"--{_name.replace('_', '-')} must be finite")
if _args.arm_mass_kg < 0 or _args.arm_com_m < 0:
    _ap.error("--arm-mass-kg and --arm-com-m must be >= 0")
I_MAX_DEFAULT = 5.5
if not I_MAX_DEFAULT <= _args.i_max <= IQ_CEILING:
    _ap.error(f"--i-max must be {I_MAX_DEFAULT}-{IQ_CEILING} A (config.IQ_CEILING)")
NO_SPRING = _args.no_spring
if NO_SPRING:
    if _args.mode != 'sweep':
        _ap.error("--no-spring needs --mode sweep")
    if _args.arm_mass_kg != 0.0:
        _ap.error("--no-spring is for the bare rig only (--arm-mass-kg 0)")
    if _args.i_max != I_MAX_DEFAULT:
        _ap.error("--no-spring keeps --i-max at its default (5.5 A)")
    if _args.park == 'high':
        _ap.error("--no-spring parks LOW (the released arm drops); --park high refused")
MIRROR = _args.mirror
if MIRROR:
    if _args.mode != 'sweep':
        _ap.error("--mirror is for --mode sweep only (LEFT_MIRROR_PIN S2)")
    if NO_SPRING:
        _ap.error("--mirror is not for the --no-spring friction map")
    if _args.j_sine:
        _ap.error("--mirror is not for --j-sine")
    from mirror_bear import MirrorBear     # useful_tools/, next to this script; before the port opens
if _args.arm_mass_kg > 0 and _args.park == 'auto':
    _ap.error("a load is fitted (--arm-mass-kg > 0): give --park high or --park low. "
              "The auto choice uses the Level 1 spring table and an on-axis load and "
              "can pick the wrong stop (Nov 8). Pick from a same-session bare sweep: "
              "spring - rig - load > 0 up to the top -> high.")
_BOTTOM_MIN = NO_SPRING_BOTTOM_MIN_DEG if NO_SPRING else 30.0
if not _BOTTOM_MIN <= _args.bottom_deg <= SWEEP_BOTTOM_MAX_DEG:
    _ap.error(f"--bottom-deg must be {_BOTTOM_MIN:g}-{SWEEP_BOTTOM_MAX_DEG:g} deg")
if _args.mode != 'sweep' and _args.bottom_deg != 30.0:
    _ap.error("--bottom-deg only applies to --mode sweep")
if not SWEEP_TOP_DEFAULT_DEG <= _args.top_deg <= SWEEP_TOP_MAX_DEG:
    _ap.error(f"--top-deg must be {SWEEP_TOP_DEFAULT_DEG:g}-{SWEEP_TOP_MAX_DEG:g} deg")
if _args.mode != 'sweep' and _args.top_deg != SWEEP_TOP_DEFAULT_DEG:
    _ap.error("--top-deg only applies to --mode sweep")
if NO_SPRING and _args.top_deg != SWEEP_TOP_DEFAULT_DEG:
    _ap.error("--top-deg is for the spring tables, not the --no-spring friction map")
if _args.top_deg <= _args.bottom_deg:
    _ap.error("--top-deg must be above --bottom-deg")
# Current aborts scale with the per-run limit (defaults: 5.0 / 5.3 / 5.0 A).
IQ_ABORT_A = _args.i_max - 0.5
IQ_TRIP_A = _args.i_max - 0.2
LIMIT_RAISED = _args.i_max > I_MAX_DEFAULT
ARM_MASS_KG = _args.arm_mass_kg
ARM_COM_M = _args.arm_com_m
MODE = _args.mode
VELOCITY = _args.velocity
if not 0.0 < VELOCITY <= MAX_GOAL_VELOCITY:
    _ap.error(f"--velocity must be in (0, {MAX_GOAL_VELOCITY}] rad/s")
SOFT_START = _args.soft_start_s   # s to ramp velocity up at the start of a leg
if not SOFT_START >= MIN_SOFT_START_S:
    _ap.error(f"--soft-start-s must be >= {MIN_SOFT_START_S}")

J_SINE = _args.j_sine
if J_SINE:
    if MODE != 'sine':
        _ap.error("--j-sine needs --mode sine")
    if ARM_MASS_KG != 0.0:
        _ap.error("--j-sine is for the bare rig only (--arm-mass-kg 0)")
    if _args.freq_hz is None or not 0.0 < _args.freq_hz <= J_SINE_MAX_FREQ_HZ:
        _ap.error(f"--j-sine needs 0 < --freq-hz <= {J_SINE_MAX_FREQ_HZ:g}")
    if not 0.0 < _args.amp_deg <= J_SINE_MAX_AMP_DEG:
        _ap.error(f"--j-sine needs 0 < --amp-deg <= {J_SINE_MAX_AMP_DEG:g}")
    if not J_SINE_CENTER_MIN_DEG <= _args.center_deg <= J_SINE_CENTER_MAX_DEG:
        _ap.error(f"--j-sine needs {J_SINE_CENTER_MIN_DEG:g} <= --center-deg <= "
                  f"{J_SINE_CENTER_MAX_DEG:g}")
# Peak goal velocity allowed for the sine itself. The approach leg (--velocity)
# keeps MAX_GOAL_VELOCITY in every mode (checked above).
SINE_GOAL_V_CAP = J_SINE_MAX_GOAL_VELOCITY if J_SINE else MAX_GOAL_VELOCITY

# --- Sweep (validate_model.py's legs, clipped to the envelope) --------------
SWEEP_TOP_DEG = _args.top_deg       # default 100 (Nov 29: up to 112 for the probe range)
SWEEP_BOTTOM_DEG = _args.bottom_deg   # default 30; was 20: bare down-leg |iq| peaks ~4.8 A at 20
                             # deg vs ~4.65 A at 30 (see IQ_ABORT_A)
DECEL_RAD = VELOCITY * SOFT_START   # distance over which to decelerate
RAMP_FLOOR = 0.15            # minimum ramp; without it the step decays to zero
ARRIVE_EPS = math.radians(0.5)
DWELL_AT_END = 2.0           # s hold between legs (logged and monitored)

# --- Gains: same block as validate_model.py ---------------------------------
IQ_P, IQ_I, IQ_D = 0.02, 0.02, 0.0
VEL_P, VEL_I, VEL_D = 4.5, 0.001, 0.0
POS_P, POS_I, POS_D = 5.0, 0.0, 0.2
LIMIT_I_MAX = _args.i_max   # 5.5 default; --i-max raises it for this run
LIMIT_VELOCITY_MAX = J_SINE_LIMIT_VELOCITY_MAX if J_SINE else 1.0
LIMIT_ACC_MAX = J_SINE_LIMIT_ACC_MAX if J_SINE else 5.0

TRACKING_ABORT = math.radians(15.0)   # goal vs actual divergence

# Firmware top position limit (limit_position_max). NOT the goal clamp: every
# goal this script sends is still clamped to MAX_ANGLE (118 deg) in software.
# The firmware latches a Joint Limit error (0x90, torque_enable reads 3) whenever
# the arm passes this limit, even when disabled. The released bare arm hits the
# top stop (~116.3-117.2 deg) and bounces past it (Oct 15: up to 120.18 deg), so
# at 118 deg the park release left the actuator latched (Oct 28, after H0;
# hold_bench_test refused to start). 125 deg = the flash value, so after a run the
# actuator is left as after a power-up; same choice as j_release_test (LEGACY #59).
FIRMWARE_POSITION_MAX = math.radians(125.0)   # 2.1817 rad

# Written in this order, then every one read back and compared before enabling.
SETTINGS = [
    ('p_gain_iq', IQ_P), ('i_gain_iq', IQ_I), ('d_gain_iq', IQ_D),
    ('p_gain_id', IQ_P), ('i_gain_id', IQ_I), ('d_gain_id', IQ_D),
    ('p_gain_velocity', VEL_P), ('i_gain_velocity', VEL_I),
    ('d_gain_velocity', VEL_D), ('p_gain_position', POS_P),
    ('i_gain_position', POS_I), ('d_gain_position', POS_D),
    ('limit_i_max', LIMIT_I_MAX),
    ('limit_velocity_max', LIMIT_VELOCITY_MAX),
    ('limit_acc_max', LIMIT_ACC_MAX),
    # --no-spring: the arm starts on the bottom stop (~0 deg), below MIN_ANGLE, and the
    # firmware latches Joint Limit whenever the arm is past this limit, even disabled.
    ('limit_position_min', FIRMWARE_POSITION_MIN_NO_SPRING if NO_SPRING else MIN_ANGLE),
    ('limit_position_max', FIRMWARE_POSITION_MAX),
]

# Registers are float32; anything further off than this did not take.
READBACK_RTOL, READBACK_ATOL = 1e-4, 1e-6

# Start above MAX_ANGLE with a load: same handling as validate_model.py.
HARD_STOP_DEG = 119.5

# Park before disabling, TOWARD THE STOP THE ARM GOES TO WHEN RELEASED, so the
# release is a short move into the stop it would reach anyway:
#  * net = tau_spring - tau_gravity_total at the LOW park angle (controller.py
#    torque model, with the load given on the command line).
#  * net > 0: the spring wins, a released arm rises into the top stop
#    (115-119 deg). Park HIGH.
#  * net <= 0: the load wins, a released arm drops into the bottom stop.
#    Park LOW, as validate_model.py does.
# Decided from the model, not from arm_mass_kg == 0: light payloads (278 g /
# 431 g / 709 g wrenches, m*g*r ~0.7-1.95 Nm) can still lose to the spring at
# the low park, and would park low and spring the full range into the top
# stop -- as the bare arm did on the first run (observer_sweep_bare_
# 20260930_144400: parked at 24 deg, drawing up to -4.8 A against the spring).
PARK_HIGH_DEG = 110.0        # below MAX_ANGLE (118)
PARK_LOW_DEG = NO_SPRING_PARK_DEG if NO_SPRING else 24.0
PARK_LOW_VEST_DEG = actuator_to_vest_deg(math.radians(PARK_LOW_DEG))  # 96 (82 no spring)
PARK_SPRING_NM = 0.0 if NO_SPRING else tau_spring(PARK_LOW_VEST_DEG)
if PARK_SPRING_NM is None:
    # Outside the characterized table: no model answer, so no park direction.
    raise SystemExit(f"REFUSED: vest {PARK_LOW_VEST_DEG:.1f} deg (low park) is "
                     f"outside TAU_SPRING_TABLE; cannot choose a park direction.")
PARK_GRAVITY_NM = tau_gravity_total(PARK_LOW_VEST_DEG, ARM_MASS_KG, ARM_COM_M)
PARK_NET_NM = PARK_SPRING_NM - PARK_GRAVITY_NM
PARK_MODEL = 'HIGH' if PARK_NET_NM > 0 else 'LOW'      # what the torque model says
PARK_CHOICE = PARK_MODEL if _args.park == 'auto' else _args.park.upper()
if PARK_CHOICE == 'HIGH':
    PARK_DEG, PARK_DIR = PARK_HIGH_DEG, +1.0
    PARK_WHY = "spring wins at the low park, a released arm RISES into the top stop"
else:
    PARK_DEG, PARK_DIR = PARK_LOW_DEG, -1.0
    PARK_WHY = ("no spring installed" if NO_SPRING else "load wins at the low park") + \
        ", a released arm DROPS into the bottom stop"
if _args.park != 'auto':
    PARK_WHY = (f"chosen with --park {_args.park} (the torque model said {PARK_MODEL}; "
                f"it uses the Level 1 table and an on-axis load)")
PARK_SUMMARY = (
    f"{PARK_CHOICE} at {PARK_DEG:.0f} deg -- net = "
    f"tau_spring {PARK_SPRING_NM:.3f} - tau_gravity {PARK_GRAVITY_NM:.3f} = "
    f"{PARK_NET_NM:+.3f} Nm at act {PARK_LOW_DEG:.0f} / vest "
    f"{PARK_LOW_VEST_DEG:.0f} deg ({ARM_MASS_KG} kg @ {ARM_COM_M} m): {PARK_WHY}")
print(f"Park: {PARK_SUMMARY}")
PARK_VELOCITY = 0.15
PARK_DEADLINE_S = 20.0       # s, give up and release (validate_model: 60)
PARK_IQ_ABORT_A = IQ_ABORT_A  # A (5.0 default), release if |present_iq| exceeds this...
PARK_IQ_COUNT = 3            # ...for this many consecutive samples
PARK_PROGRESS_DEG = 1.0      # deg toward PARK_DEG that must happen...
PARK_STALL_S = 2.0           # ...within this long, or release
PARK_ARRIVE_DEG = 3.0        # the ARM must be this close to PARK_DEG to count as parked
                             # (Level 2 bare parks stopped 1.8-2.5 deg short of 110)...
PARK_ARRIVE_S = 5.0          # ...within this long after the goal got there, or release

# --- Loop timing --------------------------------------------------------------
LOOP_PERIOD_S = 0.005        # 200 Hz target; actual spacing is logged as loop_dt
MIN_SLEEP_S = 0.0005         # always sleep at least this, even on overrun


def sine_envelope(t, freq, cycles):
    """Smoothstep amplitude ramp: 0 -> 1 over the first cycle, 1 -> 0 over the
    last. Keeps |d goal / dt| <= A*2*pi*f throughout (checked numerically
    below), with zero velocity at both ends."""
    x = max(0.0, min(1.0, t * freq, cycles - t * freq))
    return x * x * (3.0 - 2.0 * x)


def sine_goal(t, center, amp, freq, cycles):
    return center + amp * sine_envelope(t, freq, cycles) * math.sin(
        2.0 * math.pi * freq * t)


def leg_time(dist_rad, velocity):
    """Conservative leg duration: cruise plus both soft ramps."""
    return dist_rad / velocity + 2.0 * SOFT_START


# --- Envelope checks (pure, before any hardware) -----------------------------
ENV_MIN = math.radians(ENVELOPE_MIN_DEG)
ENV_MAX = math.radians(ENVELOPE_MAX_DEG)
if not (MIN_ANGLE < ENV_MIN < ENV_MAX < MAX_ANGLE):
    raise SystemExit("REFUSED: envelope is not inside config MIN/MAX_ANGLE.")
if not MIN_ANGLE < math.radians(PARK_DEG) < MAX_ANGLE:
    raise SystemExit(f"REFUSED: park target {PARK_DEG} deg is not strictly "
                     f"inside MIN_ANGLE..MAX_ANGLE.")

if MODE == 'sine':
    if _args.freq_hz is None:
        _ap.error("--freq-hz is required for --mode sine")
    FREQ_HZ = _args.freq_hz
    AMP_DEG = _args.amp_deg
    CENTER_DEG = _args.center_deg
    CYCLES = _args.cycles
    if FREQ_HZ <= 0 or AMP_DEG <= 0:
        _ap.error("--freq-hz and --amp-deg must be > 0")
    if CYCLES < 3:
        _ap.error("--cycles must be >= 3 (ramp-in, >=1 full, ramp-out)")
    if (CENTER_DEG - AMP_DEG < ENVELOPE_MIN_DEG
            or CENTER_DEG + AMP_DEG > ENVELOPE_MAX_DEG):
        _ap.error(f"sine spans {CENTER_DEG - AMP_DEG:.1f}..{CENTER_DEG + AMP_DEG:.1f}"
                  f" deg, outside envelope {ENVELOPE_MIN_DEG:.0f}.."
                  f"{ENVELOPE_MAX_DEG:.0f} deg")
    peak_v = math.radians(AMP_DEG) * 2.0 * math.pi * FREQ_HZ
    if peak_v > SINE_GOAL_V_CAP:
        _ap.error(f"peak goal velocity A*2*pi*f = {peak_v:.3f} rad/s exceeds "
                  f"{SINE_GOAL_V_CAP} rad/s")
    EXCITE_S = CYCLES / FREQ_HZ
    # Backstop: sample the exact goal function that will be sent and check it
    # (span, peak velocity, and for --j-sine peak acceleration, which must stay
    # under the firmware limit_acc_max so the setpoint profile does not clip it).
    _dt = min(1e-3, 1.0 / (FREQ_HZ * 2000.0))
    _prev = _prev_v = None
    _lo, _hi, _vmax, _amax = float('inf'), float('-inf'), 0.0, 0.0
    for _i in range(int(EXCITE_S / _dt) + 1):
        _g = sine_goal(_i * _dt, math.radians(CENTER_DEG), math.radians(AMP_DEG),
                       FREQ_HZ, CYCLES)
        _lo, _hi = min(_lo, _g), max(_hi, _g)
        if _prev is not None:
            _v = (_g - _prev) / _dt
            _vmax = max(_vmax, abs(_v))
            if _prev_v is not None:
                _amax = max(_amax, abs(_v - _prev_v) / _dt)
            _prev_v = _v
        _prev = _g
    if _lo < ENV_MIN or _hi > ENV_MAX or _vmax > SINE_GOAL_V_CAP:
        raise SystemExit(f"REFUSED: sampled sine goal spans "
                         f"{math.degrees(_lo):.2f}..{math.degrees(_hi):.2f} deg, "
                         f"peak {_vmax:.3f} rad/s")
    if J_SINE and _amax > J_SINE_MAX_GOAL_ACC:
        raise SystemExit(f"REFUSED: sampled sine goal peak acceleration "
                         f"{_amax:.1f} rad/s^2 > {J_SINE_MAX_GOAL_ACC} rad/s^2")
    peak_a = _amax
    START_DEG = CENTER_DEG
    CONST_SPAN_DEG = None    # sine has no constant-velocity legs to check
else:
    if _args.freq_hz is not None:
        _ap.error("--freq-hz only applies to --mode sine")
    FREQ_HZ = AMP_DEG = CENTER_DEG = CYCLES = None
    if not (ENVELOPE_MIN_DEG <= SWEEP_BOTTOM_DEG < SWEEP_TOP_DEG
            <= max(ENVELOPE_MAX_DEG, SWEEP_TOP_MAX_DEG)):
        raise SystemExit("REFUSED: sweep endpoints outside the envelope.")
    # Deceleration occupies the last VELOCITY*SOFT_START of each leg (DECEL_RAD);
    # the accel ramp covers about half that. Charge a full VELOCITY*SOFT_START to
    # both ends, so this under-reports the span rather than over-reporting it.
    _leg_rad = math.radians(SWEEP_TOP_DEG - SWEEP_BOTTOM_DEG)
    CONST_SPAN_DEG = math.degrees(_leg_rad - 2.0 * VELOCITY * SOFT_START)
    print(f"Constant-velocity span per sweep leg: {CONST_SPAN_DEG:.1f} deg of "
          f"{SWEEP_TOP_DEG - SWEEP_BOTTOM_DEG:.0f} deg "
          f"(--velocity {VELOCITY}, --soft-start-s {SOFT_START}; "
          f"min {MIN_CONST_SPAN_DEG:.0f})")
    if CONST_SPAN_DEG < MIN_CONST_SPAN_DEG:
        _ap.error(f"constant-velocity span {CONST_SPAN_DEG:.1f} deg < "
                  f"{MIN_CONST_SPAN_DEG:.0f} deg; lower --velocity or "
                  f"--soft-start-s")
    peak_v = VELOCITY
    peak_a = None
    EXCITE_S = (2.0 * leg_time(math.radians(SWEEP_TOP_DEG - SWEEP_BOTTOM_DEG),
                               VELOCITY) + DWELL_AT_END)
    START_DEG = SWEEP_TOP_DEG

if EXCITE_S > RUN_CAP_S:
    _ap.error(f"planned excitation {EXCITE_S:.1f}s exceeds the {RUN_CAP_S:.0f}s "
              f"run cap")

LOAD_LABEL = ('bare_nospring' if NO_SPRING else 'bare') if ARM_MASS_KG == 0 else 'wrench'
log_path = os.path.join(
    LOG_DIR, 'phase2', 'observer_csvs',
    f"observer_{'jsine' if J_SINE else MODE}_{LOAD_LABEL}"
    f"{f'_{FREQ_HZ:g}Hz' if J_SINE else ''}_{time.strftime('%Y%m%d_%H%M%S')}.csv")


class Abort(RuntimeError):
    """A runtime safety check tripped. Caught at top level -> park, disable."""


iface = BearInterface()
if MIRROR:
    iface.bear = MirrorBear(iface.bear)    # before any read: the script only ever sees the flip
S = {}   # loop state: t_enable, t_prev, next, n, temps, warned


def read():
    """Three single reads, ~1 ms apart. Each reply's arrival time is kept in S
    (t_pos, t_vel, t_iq) and logged, so analysis can line up position and
    current exactly (fit_j_sine.py); reads only, no extra bus traffic."""
    pos, err = iface.bear.get_present_position(iface.id)[0]
    S['t_pos'] = time.monotonic()
    vel, _ = iface.bear.get_present_velocity(iface.id)[0]
    S['t_vel'] = time.monotonic()
    iq, _ = iface.bear.get_present_iq(iface.id)[0]
    S['t_iq'] = time.monotonic()
    return pos[0], vel[0], iq[0], err


def thermal_ok(w, p):
    eff = max(w, p)
    if eff >= TEMP_MAX:
        raise Abort(f"Effective temp {eff:.1f}C >= TEMP_MAX")
    return eff


def log_row(writer, now, goal, pos, vel, iq, phase):
    """One CSV row. Also used by the park loop, so t and loop_dt run on
    continuously from the excitation into the park."""
    loop_dt = now - S['t_prev']
    S['t_prev'] = now
    temps = S['temps']
    writer.writerow([
        f"{now - S['t_enable']:.6f}", f"{loop_dt:.6f}", f"{goal:.6f}",
        f"{pos:.6f}", f"{vel:.6f}", f"{iq:.5f}",
        f"{temps['w']:.1f}", f"{temps['p']:.1f}", MODE, phase,
        f"{FREQ_HZ:.5f}" if FREQ_HZ is not None else '',
        f"{AMP_DEG:.3f}" if AMP_DEG is not None else '',
        f"{CENTER_DEG:.3f}" if CENTER_DEG is not None else '',
        f"{VELOCITY:.4f}", f"{SOFT_START:.3f}",
        f"{ARM_MASS_KG:.4f}", f"{ARM_COM_M:.4f}",
        f"{S['t_pos'] - S['t_enable']:.6f}", f"{S['t_vel'] - S['t_enable']:.6f}",
        f"{S['t_iq'] - S['t_enable']:.6f}",
    ])
    return loop_dt


def tick(writer, goal, phase, now):
    """One control cycle: send goal, read, log, check, sleep to the deadline.
    Logged before checking, so the sample that trips an abort is in the CSV."""
    iface.bear.set_goal_position((iface.id, goal))
    pos, vel, iq, err = read()
    S['n'] += 1
    loop_dt = log_row(writer, now, goal, pos, vel, iq, phase)

    if err != 128:
        raise Abort(f"Error byte {err}")
    if abs(iq) > IQ_TRIP_A:
        raise Abort(f"|present_iq| {abs(iq):.3f} A > {IQ_TRIP_A} A at "
                    f"{math.degrees(pos):.1f} deg (immediate trip)")
    S['iq_over'] = S['iq_over'] + 1 if abs(iq) > IQ_ABORT_A else 0
    if S['iq_over'] >= IQ_ABORT_COUNT:
        raise Abort(f"|present_iq| > {IQ_ABORT_A} A for {S['iq_over']} "
                    f"consecutive samples (last {abs(iq):.3f} A at "
                    f"{math.degrees(pos):.1f} deg)")
    if abs(goal - pos) > TRACKING_ABORT:
        raise Abort(f"Position loop diverged: goal {math.degrees(goal):.1f} vs "
                    f"actual {math.degrees(pos):.1f} deg")
    if now - S['t_enable'] > RUN_CAP_S:
        raise Abort(f"Run cap {RUN_CAP_S:.0f}s exceeded")

    temps = S['temps']
    if now - temps['t'] > 1.0:
        w, _ = iface.bear.get_winding_temperature(iface.id)[0]
        p, _ = iface.bear.get_powerstage_temperature(iface.id)[0]
        temps.update(w=w[0], p=p[0], t=now)
        eff = thermal_ok(temps['w'], temps['p'])
        if eff >= TEMP_WARN and not S['warned']:
            print(f"  WARNING: effective temp {eff:.1f}C >= TEMP_WARN "
                  f"({TEMP_WARN}C). Aborts at {TEMP_MAX}C.")
            S['warned'] = True

    if S['n'] % 200 == 0:
        print(f"  {phase:8s} goal {math.degrees(goal):6.2f}  act "
              f"{math.degrees(pos):6.2f}  vel {vel:+6.3f}  iq {iq:+6.3f}  "
              f"dt {loop_dt * 1000:5.2f}ms  {temps['w']:.0f}/{temps['p']:.0f}C")

    # Fixed-rate loop that always sleeps. On overrun, resync rather than try
    # to catch up with back-to-back cycles.
    S['next'] += LOOP_PERIOD_S
    delay = S['next'] - time.monotonic()
    if delay < MIN_SLEEP_S:
        delay = MIN_SLEEP_S
        S['next'] = time.monotonic() + MIN_SLEEP_S
    time.sleep(delay)


def run_leg(writer, phase, start, target):
    """validate_model.py's constant-velocity leg, at --velocity."""
    direction = 1.0 if target > start else -1.0
    goal = start
    t0 = time.monotonic()
    t_prev = t0
    print(f"\n--- {phase.upper()}: {math.degrees(start):.1f} -> "
          f"{math.degrees(target):.1f} deg at {VELOCITY:.2f} rad/s ---")

    while True:
        now = time.monotonic()
        dt = now - t_prev
        t_prev = now
        elapsed = now - t0

        remaining = abs(target - goal)
        ramp = min(1.0, elapsed / SOFT_START, remaining / DECEL_RAD)
        ramp = max(ramp, RAMP_FLOOR)
        goal += direction * VELOCITY * ramp * dt
        # Lower clamp MIN_ANGLE, or the start if lower: --no-spring approaches from the
        # bottom stop (~0 deg) and must not jump to MIN_ANGLE. Every other leg starts
        # above MIN_ANGLE (start checks), so for them this is MIN_ANGLE as before.
        goal = max(min(MIN_ANGLE, start), min(goal, MAX_ANGLE))
        arrived = (goal - target) * direction >= 0 or remaining < ARRIVE_EPS
        if arrived:
            goal = target
        tick(writer, goal, phase, now)
        if arrived:
            return goal


def hold(writer, phase, goal, duration):
    """Hold a fixed goal, still logging and checking every cycle."""
    t0 = time.monotonic()
    while True:
        now = time.monotonic()
        tick(writer, goal, phase, now)
        if now - t0 >= duration:
            return


def run_sine(writer):
    center = math.radians(CENTER_DEG)
    amp = math.radians(AMP_DEG)
    duration = CYCLES / FREQ_HZ
    print(f"\n--- SINE: {CENTER_DEG:.1f} +/- {AMP_DEG:.1f} deg at {FREQ_HZ:.3f} Hz, "
          f"{CYCLES} cycles ({duration:.1f}s), peak {peak_v:.3f} rad/s ---")
    t0 = time.monotonic()
    while True:
        now = time.monotonic()
        t = now - t0
        if t >= duration:
            tick(writer, center, 'sine', now)
            return center
        goal = sine_goal(t, center, amp, FREQ_HZ, CYCLES)
        goal = max(ENV_MIN, min(goal, ENV_MAX))
        tick(writer, goal, 'sine', now)


def park_and_disable(f, writer):
    """Move under control toward the stop the arm goes to when released
    (PARK_DIR: up for a bare rig, down with a load), THEN disable, so the
    release is a short move into that stop. Runs on every exit path once
    enable was attempted. If the arm is already at or past PARK_DEG in
    PARK_DIR it releases directly -- driving it back would only lengthen the
    move into the stop. Parked means the ARM is within PARK_ARRIVE_DEG of
    PARK_DEG, not just the goal (STATE 8 #25). The park is monitored and
    disables IMMEDIATELY -- the arm may move into its stop -- if:
      * |present_iq| > PARK_IQ_ABORT_A for PARK_IQ_COUNT consecutive samples,
      * |present_iq| > IQ_TRIP_A on one sample,
      * the arm has not moved PARK_PROGRESS_DEG toward PARK_DEG in PARK_STALL_S,
      * the goal is at PARK_DEG but the arm is still more than PARK_ARRIVE_DEG
        away after PARK_ARRIVE_S,
      * PARK_DEADLINE_S passes,
      * a read/write fails (a comm failure may be why we are exiting), or
      * Ctrl-C arrives mid-park.
    Samples are logged with phase='park' when a log is open."""
    release = None
    parked = False
    park_err = None                   # first error byte != 128 seen during the park
    try:
        pos, vel, iq, _ = read()
        target = math.radians(PARK_DEG)
        # Signed distance still to travel toward the target, in PARK_DIR.
        if (target - pos) * PARK_DIR <= math.radians(1.0):
            print(f"Already at/past the park target ({PARK_DEG:.0f} deg, "
                  f"{'up' if PARK_DIR > 0 else 'down'}). Releasing.")
            parked = True
        else:
            print(f"Parking {'UP' if PARK_DIR > 0 else 'DOWN'} from "
                  f"{math.degrees(pos):.1f} to {PARK_DEG:.0f} deg before "
                  f"release...")
            goal = pos
            now = time.monotonic()
            t_prev = now
            deadline = now + PARK_DEADLINE_S
            ref_pos, ref_t = pos, now     # progress-watchdog reference
            iq_over = 0
            t_goal_there = None           # when the goal reached the target
            while True:
                now = time.monotonic()
                dt = now - t_prev
                t_prev = now
                goal += PARK_DIR * PARK_VELOCITY * dt
                if (goal - target) * PARK_DIR >= 0:    # never step past target
                    goal = target
                iface.bear.set_goal_position((iface.id, goal))
                pos, vel, iq, err = read()
                if writer is not None:
                    log_row(writer, now, goal, pos, vel, iq, 'park')

                if err != 128 and park_err is None:
                    # Logged, not a release: the run usually ended BECAUSE of an
                    # error byte, and it persists. Releasing on it would turn every
                    # error-byte abort into a spring-driven snap from mid-range; if
                    # the firmware has really stopped (fault, ESTOP), the stall check
                    # releases within PARK_STALL_S anyway.
                    park_err = err
                if abs(iq) > IQ_TRIP_A:
                    release = (f"|present_iq| {abs(iq):.3f} A > {IQ_TRIP_A} A during park "
                               f"(immediate trip)")
                    break
                iq_over = iq_over + 1 if abs(iq) > PARK_IQ_ABORT_A else 0
                if iq_over >= PARK_IQ_COUNT:
                    release = (f"|present_iq| > {PARK_IQ_ABORT_A} A for "
                               f"{iq_over} consecutive samples during park")
                    break
                if goal == target:
                    if abs(target - pos) <= math.radians(PARK_ARRIVE_DEG):
                        print(f"Parked (arm at {math.degrees(pos):.1f} deg).")
                        parked = True
                        break
                    if t_goal_there is None:
                        t_goal_there = now
                    elif now - t_goal_there > PARK_ARRIVE_S:
                        release = (f"arm did not arrive: {math.degrees(abs(target - pos)):.1f} "
                                   f"deg short of {PARK_DEG:.0f} deg "
                                   f"{PARK_ARRIVE_S:.0f}s after the goal got there")
                        break
                if (pos - ref_pos) * PARK_DIR > math.radians(PARK_PROGRESS_DEG):
                    ref_pos, ref_t = pos, now
                elif now - ref_t > PARK_STALL_S:
                    release = (f"no {PARK_PROGRESS_DEG:.0f} deg of progress "
                               f"toward {PARK_DEG:.0f} deg in {PARK_STALL_S:.0f}s "
                               f"(stuck at {math.degrees(pos):.1f} deg)")
                    break
                if now > deadline:
                    release = f"park deadline {PARK_DEADLINE_S:.0f}s passed"
                    break
                time.sleep(0.005)
    except Exception as e:
        release = f"park failed ({e})"
    finally:
        if not parked and release is None:
            release = "park interrupted"
        if release is not None:
            print(f"\nRELEASING EARLY: {release}.\n"
                  f"{'THE ARM MAY SPRING UP INTO THE TOP STOP' if PARK_DIR > 0 else 'THE LOAD MAY DROP INTO THE BOTTOM STOP'}"
                  f" -- support the arm.")
        # Disable before touching the log: a failed write must not block it.
        S['disabled_ok'] = iface.disable()
        if f is not None:
            try:
                f.write(f"# PARK: {'released early -- ' + release if release else 'parked'}"
                        f"{'' if park_err is None else f' (error byte {park_err} seen during the park)'}\n")
            except Exception:
                pass


enable_attempted = False
f = writer = None
end_note = 'unhandled exception'   # overwritten on every handled path
try:
    pos, vel, iq, err = read()
    w, _ = iface.bear.get_winding_temperature(iface.id)[0]
    p, _ = iface.bear.get_powerstage_temperature(iface.id)[0]
    S['temps'] = {'w': w[0], 'p': p[0], 't': time.monotonic()}
    S['warned'] = False

    print("=" * 74)
    print(f"  OBSERVER EXCITATION -- mode {MODE}, Position Mode drives")
    print(f"  load {ARM_MASS_KG:.4f} kg at {ARM_COM_M * 1000:.1f} mm ({LOAD_LABEL})")
    if NO_SPRING:
        print("  NO SPRING (friction map): starts low, parks LOW, released arm drops to the stop")
    if MIRROR:
        print("  MIRRORED actuator (--mirror): reads, goals and position limits are sign-flipped")
    print("=" * 74)
    print(f"pos {math.degrees(pos):.2f} deg  err {err}  "
          f"w {S['temps']['w']:.1f}C  p {S['temps']['p']:.1f}C")

    if err != 128:
        raise Abort(f"Error byte {err} before enabling")
    if max(S['temps']['w'], S['temps']['p']) >= TEMP_WARN:
        raise Abort(f"Already at/above TEMP_WARN ({TEMP_WARN}C) before "
                    f"enabling. Let it cool.")
    if NO_SPRING:
        if not NO_SPRING_START_MIN_DEG <= math.degrees(pos) <= NO_SPRING_START_MAX_DEG:
            raise SystemExit(
                f"--no-spring: the arm rests at {math.degrees(pos):.2f} deg. With no spring "
                f"it should rest low ({NO_SPRING_START_MIN_DEG:g} to "
                f"{NO_SPRING_START_MAX_DEG:g} deg). Is the spring still installed? If not, "
                f"lower the arm onto the bottom stop by hand (motor is off) and run again.")
    elif pos <= MIN_ANGLE:
        raise SystemExit("Start position below MIN_ANGLE.")
    if pos >= math.radians(HARD_STOP_DEG):
        raise SystemExit(
            f"Start position {math.degrees(pos):.2f} deg is above the expected "
            f"hard stop ({HARD_STOP_DEG} deg). Check the homing offset.")
    if pos >= MAX_ANGLE:
        print(f"\nNote: resting at {math.degrees(pos):.2f} deg, above MAX_ANGLE "
              f"({math.degrees(MAX_ANGLE):.1f}). Position Mode will grab here "
              f"(firmware limit {math.degrees(FIRMWARE_POSITION_MAX):.0f} deg) and "
              f"the first goal is clamped to {math.degrees(MAX_ANGLE):.0f} deg, a "
              f"small step down. This is expected -- the load cannot be "
              f"repositioned by hand.")

    approach_s = leg_time(abs(pos - math.radians(START_DEG)), VELOCITY)
    planned_s = approach_s + EXCITE_S
    if planned_s > RUN_CAP_S:
        raise Abort(f"Planned run {planned_s:.1f}s (approach {approach_s:.1f}s) "
                    f"exceeds the {RUN_CAP_S:.0f}s run cap")

    S['limit_written'] = LIMIT_RAISED      # from here on, a confirmed exit restores it
    for name, val in SETTINGS:
        getattr(iface.bear, 'set_' + name)((iface.id, val))

    readback = []
    print(f"\n{'register':>20}{'set':>12}{'readback':>14}")
    for name, val in SETTINGS:
        rb, _ = getattr(iface.bear, 'get_' + name)(iface.id)[0]
        rb = rb[0]
        readback.append((name, val, rb))
        ok = rb is not None and abs(rb - val) <= READBACK_ATOL + READBACK_RTOL * abs(val)
        print(f"{name:>20}{val:12.6f}{rb if rb is None else f'{rb:14.6f}'}"
              f"{'' if ok else '   <-- MISMATCH'}")
        if not ok:
            raise Abort(f"Readback mismatch on {name}: set {val}, read {rb}")

    print(f"\nPlanned run {planned_s:.0f}s (approach {approach_s:.0f}s + "
          f"{MODE} {EXCITE_S:.0f}s), cap {RUN_CAP_S:.0f}s. Peak goal velocity "
          f"{peak_v:.3f} rad/s"
          f"{'' if peak_a is None else f', peak goal acceleration {peak_a:.1f} rad/s^2'}."
          f"{' J SINE: limit_velocity_max ' + str(LIMIT_VELOCITY_MAX) + ', limit_acc_max ' + str(LIMIT_ACC_MAX) + ' for this run.' if J_SINE else ''}"
          f"\nKeep a hand near the arm but do NOT support it.")
    print(f"\nPARK then disable: {PARK_SUMMARY}.")
    input("Press Enter to enable and begin: ")

    # Re-read: the arm may have moved while waiting at the prompt, and
    # enabling at a stale position would lurch to it.
    pos, _, _, err = read()
    if err != 128:
        raise Abort(f"Error byte {err} before enabling")
    if NO_SPRING:
        _start_ok = NO_SPRING_START_MIN_DEG <= math.degrees(pos) <= NO_SPRING_START_MAX_DEG
    else:
        _start_ok = MIN_ANGLE < pos < math.radians(HARD_STOP_DEG)
    if not _start_ok:
        raise SystemExit(f"Position {math.degrees(pos):.2f} deg out of range "
                         f"at enable.")

    os.makedirs(os.path.dirname(log_path), exist_ok=True)
    # Not a `with` block: the file stays open through the park (finally
    # below), so park samples land in the same log.
    f = open(log_path, 'w', newline='')
    f.write(f"# observer_excitation.py  started {time.strftime('%Y-%m-%dT%H:%M:%S%z')}\n")
    f.write(f"# argv: {' '.join(sys.argv)}\n")
    f.write(f"# mode={MODE} arm_mass_kg={ARM_MASS_KG} arm_com_m={ARM_COM_M} "
            f"velocity={VELOCITY} soft_start_s={SOFT_START} freq_hz={FREQ_HZ} "
            f"amp_deg={AMP_DEG} center_deg={CENTER_DEG} cycles={CYCLES} "
            f"j_sine={J_SINE} i_max={LIMIT_I_MAX:g} bottom_deg={SWEEP_BOTTOM_DEG:g} "
            f"top_deg={SWEEP_TOP_DEG:g} "
            f"no_spring={NO_SPRING}{' mirror=True' if MIRROR else ''}\n")
    f.write(f"# units: t s since the enable command (time.monotonic), taken at "
            f"the start of the cycle (before the goal write); loop_dt s; "
            f"goal_pos, pos rad; vel rad/s (present_velocity register); "
            f"present_iq A; w_temp, p_temp C (sampled ~1 Hz, not refreshed "
            f"during park); t_pos, t_vel, t_iq s since the enable command, "
            f"each taken right after that register's reply arrived\n")
    f.write(f"# envelope_deg={ENVELOPE_MIN_DEG}..{ENVELOPE_MAX_DEG} "
            f"max_goal_velocity={SINE_GOAL_V_CAP if MODE == 'sine' else MAX_GOAL_VELOCITY} "
            f"peak_goal_acc={'' if peak_a is None else f'{peak_a:.2f}'} "
            f"limit_velocity_max={LIMIT_VELOCITY_MAX} limit_acc_max={LIMIT_ACC_MAX} "
            f"run_cap_s={RUN_CAP_S} "
            f"iq_abort_a={IQ_ABORT_A}x{IQ_ABORT_COUNT} iq_trip_a={IQ_TRIP_A} "
            f"tracking_abort_deg={math.degrees(TRACKING_ABORT):.1f} "
            f"loop_period_s={LOOP_PERIOD_S} const_span_deg="
            f"{'' if CONST_SPAN_DEG is None else f'{CONST_SPAN_DEG:.1f}'}\n")
    f.write(f"# park: deg={PARK_DEG} dir={'up' if PARK_DIR > 0 else 'down'} "
            f"park_arg={_args.park} model={PARK_MODEL} "
            f"arrive={PARK_ARRIVE_DEG}deg/{PARK_ARRIVE_S}s "
            f"velocity={PARK_VELOCITY} "
            f"deadline_s={PARK_DEADLINE_S} iq_abort_a={PARK_IQ_ABORT_A}x"
            f"{PARK_IQ_COUNT} progress={PARK_PROGRESS_DEG}deg/{PARK_STALL_S}s "
            f"net_nm={PARK_NET_NM:+.4f} tau_spring_nm={PARK_SPRING_NM:.4f} "
            f"tau_gravity_nm={PARK_GRAVITY_NM:.4f} "
            f"at_vest_deg={PARK_LOW_VEST_DEG:.1f}\n")
    f.write(f"# park choice: {PARK_SUMMARY}\n")
    f.write(f"# start_pos_deg={math.degrees(pos):.3f} "
            f"start_w_temp={S['temps']['w']:.1f} "
            f"start_p_temp={S['temps']['p']:.1f} "
            f"planned_s={planned_s:.1f}\n")
    f.write("# readback (register=set/read): " + " ".join(
        f"{n}={v:.6g}/{rb:.6g}" for n, v, rb in readback) + "\n")
    writer = csv.writer(f)
    writer.writerow(['t', 'loop_dt', 'goal_pos', 'pos', 'vel', 'present_iq',
                     'w_temp', 'p_temp', 'mode', 'phase', 'freq_hz',
                     'amp_deg', 'center_deg', 'velocity', 'soft_start_s',
                     'arm_mass_kg', 'arm_com_m', 't_pos', 't_vel', 't_iq'])

    # Loop state is initialised BEFORE the enable command, so the park can
    # always log even if enabling itself fails part-way.
    now = time.monotonic()
    S.update(t_enable=now, t_prev=now, next=now, n=0, iq_over=0)
    enable_attempted = True
    iface.enable_position_mode(pos)

    start = math.radians(START_DEG)
    cur = run_leg(writer, 'approach', pos, start)
    if MODE == 'sweep':
        cur = run_leg(writer, 'down', cur, math.radians(SWEEP_BOTTOM_DEG))
        print(f"\nHolding {DWELL_AT_END:.0f}s before the up leg...")
        hold(writer, 'dwell', cur, DWELL_AT_END)
        run_leg(writer, 'up', cur, math.radians(SWEEP_TOP_DEG))
    else:
        run_sine(writer)
    end_note = 'complete'
    print("\nComplete.")

except Abort as e:
    end_note = f"abort -- {e}"
    print(f"\nABORT: {e}")
    exit_code = 1
except KeyboardInterrupt:
    end_note = "abort -- Ctrl-C"
    print("\nInterrupted.")
    exit_code = 130
else:
    exit_code = 0
finally:
    if f is not None:
        try:
            f.write(f"# END: {end_note}\n")
        except Exception:
            pass
    try:
        if enable_attempted:
            print("Parking before release.")
            park_and_disable(f, writer)
        else:
            # Never enabled: nothing to park. Still leave it zeroed and disabled.
            S['disabled_ok'] = iface.disable()
    finally:
        # In its own finally (Claude Code, Oct 28): a second Ctrl-C during the
        # park re-raises out of park_and_disable() AFTER its disable(), and used
        # to skip the restore and the file close silently.
        if S.get('limit_written'):
            # Put the default limit back, only after a CONFIRMED disable (no writes
            # after an unconfirmed one). RAM only: a power cycle also restores it.
            if S.get('disabled_ok'):
                try:
                    _rb = iface.set_current_limit(I_MAX_DEFAULT)
                    _msg = f"limit_i_max restored to {_rb} A"
                except Exception as e:                 # noqa: BLE001
                    _msg = (f"limit_i_max NOT restored ({e}); power-cycle the actuator "
                            f"(flash holds {I_MAX_DEFAULT} A) before any other script")
            else:
                _msg = (f"limit_i_max left at {LIMIT_I_MAX:g} A (disable not confirmed; a power "
                        f"cycle restores {I_MAX_DEFAULT} A)")
            print(_msg)
            if f is not None:
                try:
                    f.write(f"# {_msg}\n")
                except Exception:
                    pass
        if f is not None:
            f.close()
            print(f"Raw data: {log_path}")

sys.exit(exit_code)