"""
mirror_bear.py -- MirrorBear: a strict sign-flipping wrapper around a PyBEAR object, for an
actuator mounted MIRRORED (LEFT_MIRROR_PIN v1.0 S1, Dec 4).

The left vest arm's actuator turns the other way: raising the arm DEcreases its raw angle
(LEFT_L1_RESULTS_DEC4: top -2186.31 deg, bottom stop -2068.18 deg). The sweep script assumes
raising INcreases it. Wrapping the bus object makes the script see the arm-up-positive frame
without changing any of its logic:

  * present_position / present_velocity / present_iq / goal_position / goal_velocity / goal_iq:
    negated on read and on write;
  * limit_position_min / limit_position_max: a read or write of one goes to the OTHER one,
    negated (script min m and max M become raw min -M and raw max -m);
  * gains, limit_i_max, limit_velocity_max, limit_acc_max, mode, torque_enable: unchanged both ways;
  * temperatures, input_voltage, watchdog_timeout, min/max_voltage, temp limits, id: read
    unchanged, writes refused;
  * ping: unchanged;
  * ANYTHING ELSE (homing_offset, set_posi, save_config, set_id, bulk reads/writes, unknown
    names): refused with RuntimeError before anything reaches the bus.

Replies are PyBEAR's [([v, ...], err), ...]: numbers are negated, None stays None. Any other
reply shape raises; nothing is ever passed through un-negated.

Homing for a mirrored unit: set_posi((id, -2.0333, 0.0)) on the top stop, so the raw angle there
is -116.5 deg and the wrapped angle +116.5 deg (done by Claude Code, not through this wrapper).
"""

NEGATE = frozenset({'present_position', 'present_velocity', 'present_iq',
                    'goal_position', 'goal_velocity', 'goal_iq'})
SWAP = {'limit_position_min': 'limit_position_max',
        'limit_position_max': 'limit_position_min'}
_GAINS = frozenset(f"{k}_gain_{loop}" for k in ('p', 'i', 'd')
                   for loop in ('id', 'iq', 'velocity', 'position', 'force'))
NEUTRAL_RW = _GAINS | {'limit_i_max', 'limit_velocity_max', 'limit_acc_max', 'mode', 'torque_enable'}
NEUTRAL_READ_ONLY = frozenset({'winding_temperature', 'powerstage_temperature', 'input_voltage',
                               'watchdog_timeout', 'min_voltage', 'max_voltage',
                               'temp_limit_low', 'temp_limit_high', 'id'})
# PyBEAR attributes the script setup touches on the raw object (BearInterface sets them before
# the wrap); forwarded so a later assignment still reaches PyBEAR.
FORWARD_ATTRS = frozenset({'single_timeout', 'single_try_num'})


def _neg(v):
    if v is None:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise RuntimeError(f"MirrorBear: non-numeric value {v!r} in a sign-flipped register")
    return -v


def _negate_reply(res, name):
    """PyBEAR reply [([v, ...], err), ...] with every number negated. Anything else raises."""
    if not isinstance(res, list):
        raise RuntimeError(f"MirrorBear: unexpected reply to get_{name}: {res!r}")
    out = []
    for item in res:
        if not (isinstance(item, tuple) and len(item) == 2 and isinstance(item[0], (list, tuple))):
            raise RuntimeError(f"MirrorBear: unexpected reply item to get_{name}: {item!r}")
        vals, err = item
        out.append(([_neg(v) for v in vals], err))
    return out


class MirrorBear:
    def __init__(self, bear):
        object.__setattr__(self, '_bear', bear)

    def __setattr__(self, name, value):
        if name in FORWARD_ATTRS:
            setattr(self._bear, name, value)
            return
        raise RuntimeError(f"MirrorBear: refused attribute write {name}")

    def ping(self, *ids):
        return self._bear.ping(*ids)

    def __getattr__(self, attr):
        if attr in FORWARD_ATTRS:
            return getattr(self._bear, attr)
        if attr.startswith('get_'):
            name = attr[4:]
            if name in NEGATE:
                raw = getattr(self._bear, attr)
                return lambda *ids: _negate_reply(raw(*ids), name)
            if name in SWAP:
                raw = getattr(self._bear, 'get_' + SWAP[name])
                return lambda *ids: _negate_reply(raw(*ids), name)
            if name in NEUTRAL_RW or name in NEUTRAL_READ_ONLY:
                return getattr(self._bear, attr)
        elif attr.startswith('set_'):
            name = attr[4:]
            if name in NEGATE:
                raw = getattr(self._bear, attr)
                return lambda *pairs: raw(*[(i, _neg(v)) for i, v in pairs])
            if name in SWAP:
                raw = getattr(self._bear, 'set_' + SWAP[name])
                return lambda *pairs: raw(*[(i, _neg(v)) for i, v in pairs])
            if name in NEUTRAL_RW:
                return getattr(self._bear, attr)
        raise RuntimeError(f"MirrorBear: refused call {attr} (not on the mirror's list; "
                           f"LEFT_MIRROR_PIN S1)")