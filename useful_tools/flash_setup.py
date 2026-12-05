"""
flash_setup.py -- set one actuator's flash configuration and/or its ID. WRITES FLASH (one save).

For the left (sticky) unit (LEFT_ARM_PLAN, Dec 1): its flash still holds the sweep's
Position-Mode settings (Oct 6 readback: position gains 5/0/0.2, velocity gains 4.5/0.001,
velocity 1, acc 5, position limits -5..125 deg, limit_i_max 5.5). Those latch Joint Limit
outside -5..125 deg and fail run_v2's power-up check, so --reset-config writes the right
unit's power-up configuration (v2_params.POWERUP_CONFIG, Nov 29 dumps) plus limit_i_max
FLASH_LIMIT_I_MAX. --new-id N changes the ID (SDK 1.2.0 p.26: set_id((old, new)), then
save_config(new)). Either or both; ONE save_config at the very end, so any failure before
it leaves flash untouched (a power cycle restores everything).

save_config saves ALL of RAM, so the tool also refuses unless the registers it never writes
hold the known flash values (KNOWN_FLASH), and, without --reset-config, unless the registers
--reset-config would write already hold the power-up values (no sweep or probe leftovers).

--clear-joint-limit (only with --reset-config): if the unit powered up with its Joint Limit
latched (torque_enable 3, error 0x90: its output outside the old -5..125 deg flash limits),
the new position limits are written first, then torque_enable 0 (a disable; never an enable),
and the tool goes on only if the error byte then reads 0x80. The dump and the live unit must
both show that latch (same torque_enable and error byte), or it refuses.
  !! Clearing the latch REMOVES ITS DAMPING: the output turns freely from that moment. Before
  !! typing WRITE: the output unloaded (cuff empty) or supported (arm resting on its stop, or
  !! held), and hands clear of the bracket, cuff and spring. The WRITE prompt asks for this.

Never enables torque, never writes mode, homing, baud rate, voltage or temperature limits,
watchdog, force gains or any other status register. Never calls set_posi.

  1. Power-cycle the actuator. ONLY this unit on the bus (the other unit's pack unplugged AND
     its bus connector off). Nothing else run since.
  2. venv/bin/python3 useful_tools/config_dump.py --id 1 --label "left, fresh power-up"
  3. venv/bin/python3 useful_tools/flash_setup.py --dump logs/phase2/config/<that file> \\
         --reset-config [--new-id 2] [--clear-joint-limit]
     It checks (no writes otherwise): the dump is a config_dump file < 15 min old; exactly
     one actuator answers on IDs 1-10 and it is the dump's ID; the new ID is free (2-10);
     the dump is not of a known other unit (homing_offset); the never-written registers hold
     the known flash values; torque_enable 0 and error 0x80 (or the Joint Limit latch, with
     --clear-joint-limit), the same as in the dump; every config register in RAM equals the
     dump; 20 repeated reads
     of id and homing_offset agree. Then it lists every write and asks you to type WRITE
     at the terminal.
  4. Power-cycle, then:
     venv/bin/python3 useful_tools/flash_setup.py --verify logs/phase2/config/flash_setup_<..>.json
     (read-only: pings, then compares every config register with what was saved).

Exit: 0 done / verified; 1 refused or cancelled (nothing written); 2 a write or the save
failed, or Ctrl-C during the writes (see the message: power-cycle before anything else);
3 verify FAILED; 4 SAVED to flash, but the record file couldn't be written (Ctrl-C or a file
error after the save): the record is printed instead; save it to a file and --verify it.
v3.1 (Dec 4, Claude Code's v3 review): any error escaping after the writes began exits 2/4/0 by
how far it got, never 1; --verify refuses (exit 1) an unreadable record instead of a traceback;
the printed record is one key per line; a failed record write leaves no .tmp.
"""
import argparse
import json
import math
import os
import sys
import time
from datetime import datetime

CFG_RTOL, CFG_ATOL = 1e-4, 1e-6
DUMP_MAX_AGE_S = 15 * 60
SCAN_IDS = range(1, 11)
NEW_IDS = range(2, 11)          # only IDs the scan covers, so "free" and --verify mean something
FLASH_LIMIT_I_MAX = 5.0         # the right unit's flash value (every dump since Nov 7). Sam's call.
ERR_OK, ERR_JOINT_LIMIT = 0x80, 0x90
CONSISTENCY_READS = 20
# Registers this tool never writes, at the values both units' flash holds (right: every dump
# since Nov 7; left: Oct 6 readback and Nov 5 dump). save_config saves RAM, so they must match.
KNOWN_FLASH = {'mode': 0, 'baudrate': 8000000, 'watchdog_timeout': 0,
               'min_voltage': 6.0, 'max_voltage': 60.0,
               'temp_limit_low': 80.0, 'temp_limit_high': 100.0,
               'p_gain_force': 0.0, 'i_gain_force': 0.0, 'd_gain_force': 0.0}
NEVER_WRITE = set(KNOWN_FLASH) | {'id', 'homing_offset'}
# homing_offset of units this tool must never touch (Claude Code review, Dec 1: two units on
# one ID can't be told apart by ping; this catches a dump or reply from the right unit).
# UPDATE THIS ON ANY RE-HOME OF THE RIGHT UNIT (add the new value; keep the old ones).
OTHER_UNITS = {
    'the right arm (Nov 8 - Nov 29 dumps)': -49.03046417236328,
    'the right arm (Dec 1 and Dec 2 dumps)': -49.82781982421875,
}
HOMING_SAME_ATOL = 1e-3          # rad
LATCH_PROMPT = ("\nClearing the latch REMOVES ITS DAMPING: the output turns freely from then on."
                "\nOutput unloaded or supported (cuff empty, arm on its stop or held), and hands "
                "clear of the bracket, cuff and spring?\nThen type WRITE to go ahead (anything "
                "else cancels): ")
WRITE_PROMPT = "\nType WRITE to go ahead (anything else cancels): "
# What main() reports if a Ctrl-C reaches it: set as setup() moves past each point.
PHASE = {'writing': False, 'saving': False, 'saved': False, 'record': None, 'record_path': None,
         'out': None}


class Refuse(Exception):
    pass


class WriteFailed(Exception):
    pass


def close(a, b):
    try:
        a, b = float(a), float(b)
    except (TypeError, ValueError):
        return False
    return math.isfinite(a) and abs(a - b) <= CFG_ATOL + CFG_RTOL * abs(b)


def ping_ok(bear, aid):
    try:
        res = bear.ping(aid)[0]
        (data,), err = res
    except Exception:                                  # noqa: BLE001  (None, timeout, bad shape)
        return False
    return data is not None and err is not None


def read_reg(bear, aid, name):
    try:
        (v,), err = bear.single_read(aid, [name])
    except Exception:                                  # noqa: BLE001
        return None, None
    return v, err


def reset_targets():
    from main_controller import v2_params as P
    t = dict(P.POWERUP_CONFIG)
    t['limit_i_max'] = FLASH_LIMIT_I_MAX
    assert not (set(t) & NEVER_WRITE)
    return t


def write_confirmed(bear, aid, name, val, tries=3):
    rb = None
    for attempt in range(1, tries + 1):
        getattr(bear, 'set_' + name)((aid, val))
        rb, _ = read_reg(bear, aid, name)
        if close(rb, val):
            return attempt
    raise WriteFailed(f"{name}: wrote {val}, read back {rb} ({tries} attempts)")


def clear_latch(bear, aid, tries=3):
    """torque_enable 0 (a disable) after the new position limits are in RAM; confirmed by reading
    torque_enable 0 AND error 0x80. Never writes any other value to torque_enable."""
    te = err = None
    for attempt in range(1, tries + 1):
        bear.set_torque_enable((aid, 0))
        time.sleep(0.02)
        te, err = read_reg(bear, aid, 'torque_enable')
        if te == 0 and err == ERR_OK:
            return attempt
    raise WriteFailed(f"Joint Limit latch not cleared: torque_enable {te}, error "
                      f"{err if err is None else hex(err)} after {tries} attempts")


def ask(prompt, answer_fn=None):
    if answer_fn is not None:
        return answer_fn(prompt)
    try:                                               # the terminal only, never stdin (Nov 29: a
        with open('/dev/tty') as tty:                  # heredoc gave input() an EOF; Dec 1 review:
            print(prompt, end='', flush=True)          # piped input must not supply WRITE)
            return tty.readline().strip()
    except OSError:
        raise Refuse("can't open the terminal (/dev/tty); run this from an interactive terminal")


def other_unit(homing):
    try:
        homing = float(homing)
    except (TypeError, ValueError):
        homing = float('nan')
    if not math.isfinite(homing):
        raise Refuse(f"the dump's homing_offset {homing!r} is not a number; can't check which "
                     f"unit this is")
    for name, h in OTHER_UNITS.items():
        if abs(homing - h) <= HOMING_SAME_ATOL:
            return name
    return None


def load_dump(path, now, allow_latch=False):
    with open(path) as f:
        d = json.load(f)
    if not isinstance(d, dict) or d.get('script') != 'config_dump.py':
        raise Refuse("not a config_dump.py file")
    if d.get('unreadable'):
        raise Refuse(f"the dump has unreadable registers: {d['unreadable']}")
    try:
        t = datetime.strptime(d['time'], '%Y%m%d_%H%M%S').timestamp()
    except (KeyError, ValueError):
        raise Refuse("the dump has no valid time")
    if not 0 <= now - t <= DUMP_MAX_AGE_S:
        raise Refuse(f"the dump is {(now - t) / 60:.1f} min old; take a fresh one right after a "
                     f"power cycle (max {DUMP_MAX_AGE_S / 60:g} min)")
    state = (d.get('torque_enable'), d.get('error_byte'))
    if state != (0, ERR_OK) and not (allow_latch and state == (3, ERR_JOINT_LIMIT)):
        hint = (" (that is the Joint Limit latch: add --clear-joint-limit with --reset-config)"
                if state == (3, ERR_JOINT_LIMIT) else "")
        raise Refuse(f"the dump shows torque_enable {state[0]}, error {state[1]}; need 0 and "
                     f"0x80{hint}")
    return d


def setup(bear, dump, reset, new_id, log_dir, answer_fn=None, now=None, allow_latch=False):
    now = time.time() if now is None else now
    cur = int(dump['id'])
    cfg = dump['config']
    # ---- reads only --------------------------------------------------------------------------
    answering = [i for i in SCAN_IDS if ping_ok(bear, i)]
    if answering != [cur]:
        raise Refuse(f"IDs answering on 1-{max(SCAN_IDS)}: {answering}; need exactly [{cur}] "
                     f"(only this unit on the bus)")
    if new_id is not None and (new_id not in NEW_IDS or new_id == cur):
        raise Refuse(f"--new-id {new_id}: must be {min(NEW_IDS)}-{max(NEW_IDS)} and differ from {cur}")
    who = other_unit(cfg.get('homing_offset'))
    if who:
        raise Refuse(f"the dump's homing_offset {cfg.get('homing_offset')} is {who}'s. This tool "
                     f"must not write that unit: unplug it and dump the unit you mean")
    wrong = [f"{n}: {cfg.get(n)!r} (known flash {v!r})" for n, v in KNOWN_FLASH.items()
             if not close(cfg.get(n), v)]
    if wrong:
        raise Refuse("registers this tool never writes aren't at their known flash values, and "
                     "save_config would save them. Not a fresh power-up, or this unit's flash "
                     "differs: " + '; '.join(wrong))
    if not reset:
        left = [f"{n}: {cfg.get(n)!r} (power-up {v!r})" for n, v in reset_targets().items()
                if not close(cfg.get(n), v)]
        if left:
            raise Refuse("RAM holds non-power-up values and save_config would save them. "
                         "Power-cycle and dump again, or add --reset-config: " + '; '.join(left))
    te, err = read_reg(bear, cur, 'torque_enable')
    latched = (te, err) == (3, ERR_JOINT_LIMIT)
    if (te, err) != (0, ERR_OK) and not (latched and allow_latch):
        raise Refuse(f"torque_enable {te}, error {err if err is None else hex(err)}; need 0 and "
                     f"0x80" + (" (the Joint Limit latch: add --clear-joint-limit)" if latched else ""))
    # Claude Code review (Dec 3): the latch is accepted only if the dump and the live unit agree.
    dump_state = (dump.get('torque_enable'), dump.get('error_byte'))
    if (te, err) != dump_state:
        raise Refuse(f"the unit now reads torque_enable {te}, error "
                     f"{err if err is None else hex(err)}, but the dump shows {dump_state[0]}, "
                     f"{dump_state[1] if dump_state[1] is None else hex(dump_state[1])}: "
                     f"something changed since the dump. Power-cycle and dump again")
    diff = []
    for name, want in cfg.items():
        v, _ = read_reg(bear, cur, name)
        if not close(v, want):
            diff.append(f"{name}: RAM {v}, dump {want}")
    if diff:
        raise Refuse("RAM differs from the fresh dump (something ran since the power-up, or the "
                     "dump is of another unit): " + '; '.join(diff))
    for k in range(CONSISTENCY_READS):              # a second unit's replies would show up here
        for name in ('id', 'homing_offset'):
            v, _ = read_reg(bear, cur, name)
            if not close(v, cfg[name]):
                raise Refuse(f"read {k + 1} of {name} gave {v}, dump {cfg[name]}: inconsistent "
                             f"replies. Is a second unit on the bus?")
    # ---- the plan ----------------------------------------------------------------------------
    plan = []
    if reset:
        targets = reset_targets()
        order = ([n for n in ('limit_position_min', 'limit_position_max') if n in targets] +
                 [n for n in targets if n not in ('limit_position_min', 'limit_position_max')])
        for name in order:
            if name not in cfg:
                raise Refuse(f"{name} is not in the dump")
            if not close(cfg[name], targets[name]):
                plan.append((name, cfg[name], targets[name]))
    if not plan and new_id is None and not latched:
        print("Nothing to change: the flash already has these values. Nothing written.")
        return 0, None
    target = cur if new_id is None else new_id
    print(f"\nActuator ID {cur}: will write, then save ONCE to flash:")
    n_lim = sum(1 for n, _, _ in plan if n.startswith('limit_position_'))
    for k, (name, old, val) in enumerate(plan):
        print(f"   {name:20s} {old!r} -> {val!r}")
        if latched and k == n_lim - 1:
            print(f"   {'torque_enable':20s} 3 -> 0   (clears the Joint Limit latch; a disable)")
    if latched and n_lim == 0:
        print(f"   {'torque_enable':20s} 3 -> 0   (clears the Joint Limit latch; a disable)")
    if new_id is not None:
        print(f"   {'id':20s} {cur} -> {new_id}")
    print(f"   then save_config({target})")
    print("\nCHECK: ONLY this unit is on the bus (the other unit's pack unplugged AND its bus "
          "connector off).\nTwo units on one ID can't be told apart, and both would be written.")
    if ask(LATCH_PROMPT if latched else WRITE_PROMPT, answer_fn) != 'WRITE':
        print("Cancelled. Nothing written.")
        return 1, None
    # ---- writes (RAM only until the single save) ------------------------------------------------
    expected = dict(cfg)
    retried = []
    cleared = False
    PHASE['writing'] = True
    try:
        for k, (name, _, val) in enumerate(plan):
            if write_confirmed(bear, cur, name, val) > 1:
                retried.append(name)
            expected[name] = val
            if latched and not cleared and k == n_lim - 1:
                if clear_latch(bear, cur) > 1:
                    retried.append('torque_enable')
                cleared = True
        if latched and not cleared:
            if clear_latch(bear, cur) > 1:
                retried.append('torque_enable')
            cleared = True
        if new_id is not None:
            bear.set_id((cur, new_id))
            time.sleep(0.05)
            if not ping_ok(bear, new_id) or ping_ok(bear, cur):
                raise WriteFailed(f"after set_id: ID {new_id} answers {ping_ok(bear, new_id)}, "
                                  f"ID {cur} answers {ping_ok(bear, cur)}")
            rb, _ = read_reg(bear, new_id, 'id')
            if rb != new_id:
                raise WriteFailed(f"id reads {rb} on the new ID")
            expected['id'] = new_id
        te, err = read_reg(bear, target, 'torque_enable')
        if (te, err) != (0, ERR_OK):
            raise WriteFailed(f"before the save, torque_enable {te}, error {err}")
        for name, want in expected.items():          # the whole config, just before the save
            v, _ = read_reg(bear, target, name)
            if not close(v, want):
                raise WriteFailed(f"before the save, {name} reads {v}, expected {want}")
    except BaseException as e:                       # noqa: BLE001  WriteFailed, a bus error, Ctrl-C
        print(f"\nFAILED before the save: {e!r}\nNothing was saved. POWER-CYCLE the actuator now: "
              f"it restores the old flash values (and ID {cur}).")
        return 2, None
    # The record is built BEFORE the save, so a Ctrl-C or a file error after it can't lose it
    # (Claude Code review, Dec 3).
    stamp = datetime.fromtimestamp(now).strftime('%Y%m%d_%H%M%S')
    out = os.path.join(log_dir, f"flash_setup_id{cur}to{target}_{stamp}.json")
    record = {'script': 'flash_setup.py', 'time': stamp, 'from_id': cur, 'id': target,
              'dump_time': dump['time'], 'writes': [[n, o, v] for n, o, v in plan],
              'new_id': new_id, 'cleared_joint_limit': cleared, 'retried': retried,
              'expected': expected}
    PHASE['record'] = record
    PHASE['out'] = out                               # the intended record path, for main()'s messages
    PHASE['saving'] = True
    try:
        bear.save_config(target)
    except BaseException as e:                       # noqa: BLE001
        ids = f"--id {target} and --id {cur}, and send both" if target != cur else f"--id {cur}, and send it"
        print(f"\nsave_config interrupted ({e!r}). Flash state unknown: POWER-CYCLE, then "
              f"config_dump.py {ids} before anything else.")
        return 2, None
    PHASE['saved'] = True
    written = False
    try:
        write_record(record, out)
        written = True
        PHASE['record_path'] = out
        time.sleep(0.5)
    except BaseException as e:                       # noqa: BLE001  Ctrl-C, a full disk, permissions
        if not written:
            print_unwritten(record, out, e)
            return 4, None
    print(f"\nSaved to flash on ID {target}. Record: {out}\nNow POWER-CYCLE the actuator, then:\n"
          f"   venv/bin/python3 useful_tools/flash_setup.py --verify {out}")
    return 0, out


def write_record(record, out):
    """Write to a temporary file, then rename: the record file is either complete or absent.
    v3.1 (Claude Code review, Dec 4): a failed write removes its .tmp; the directory is fsynced
    after the rename so the record survives a Pi power loss right after."""
    d = os.path.dirname(out)
    os.makedirs(d, exist_ok=True)
    tmp = out + '.tmp'
    try:
        with open(tmp, 'w') as f:
            json.dump(record, f, indent=1)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, out)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    try:
        fd = os.open(d, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass                                         # the record is written; durability best effort


def print_unwritten(record, out, why):
    # v3.1: one key per short line (indent=1), so a terminal that hard-wraps long lines when copied
    # (tmux, some SSH clients) can't split a number or a string (Claude Code review, Dec 4)
    print(f"\nSAVED to flash on ID {record['id']}, but the record file was NOT written ({why!r})."
          f"\nCopy the lines between the markers into a file (e.g. {out}); then POWER-CYCLE and run"
          f"\n   venv/bin/python3 useful_tools/flash_setup.py --verify <that file>"
          f"\n-----BEGIN RECORD-----\n{json.dumps(record, indent=1)}\n-----END RECORD-----", flush=True)


def load_record(path):
    """A flash_setup record for --verify; Refuse (exit 1, no traceback) if it can't be used."""
    try:
        with open(path) as f:
            r = json.load(f)
    except (OSError, ValueError) as e:
        raise Refuse(f"can't read the record {path}: {e}. If it was copied from the screen, check "
                     f"that every line between BEGIN/END RECORD came across whole")
    if not isinstance(r, dict) or r.get('script') != 'flash_setup.py':
        raise Refuse(f"{path} is not a flash_setup.py record")
    try:
        int(r['id']), int(r['from_id'])
        if not isinstance(r['expected'], dict) or not r['expected']:
            raise TypeError('empty')
    except (KeyError, TypeError, ValueError) as e:
        raise Refuse(f"the record {path} is missing id / from_id / expected ({e!r})")
    return r


def verify(bear, record):
    target = int(record['id'])
    answering = [i for i in SCAN_IDS if ping_ok(bear, i)]
    bad = []
    if target not in answering:
        bad.append(f"ID {target} does not answer (answering: {answering})")
    else:
        te, err = read_reg(bear, target, 'torque_enable')
        if te != 0 or err != ERR_OK:
            bad.append(f"torque_enable {te}, error {err}")
        for name, want in record['expected'].items():
            v, _ = read_reg(bear, target, name)
            if not close(v, want):
                bad.append(f"{name}: reads {v}, saved {want}")
    if record['from_id'] != target and record['from_id'] in answering:
        bad.append(f"old ID {record['from_id']} still answers")
    if bad:
        print("VERIFY FAILED:\n   " + '\n   '.join(bad))
        return 3
    print(f"VERIFY OK: ID {target} answers, and all {len(record['expected'])} config registers "
          f"match what was saved (after a power cycle, so this is flash).")
    return 0


def main(argv=None, bear=None, answer_fn=None, now=None, log_dir=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--dump', help='a config_dump.py JSON taken right after a power cycle')
    g.add_argument('--verify', help='a flash_setup_*.json record, after the power cycle')
    ap.add_argument('--reset-config', action='store_true')
    ap.add_argument('--new-id', type=int)
    ap.add_argument('--clear-joint-limit', action='store_true',
                    help='with --reset-config: the unit powered up with Joint Limit latched')
    a = ap.parse_args(argv)
    PHASE.update(writing=False, saving=False, saved=False, record=None, record_path=None)
    if a.dump and not a.reset_config and a.new_id is None:
        ap.error("nothing to do: give --reset-config and/or --new-id")
    if a.clear_joint_limit and not (a.dump and a.reset_config):
        ap.error("--clear-joint-limit needs --dump and --reset-config (the new position limits "
                 "are what clears the latch)")
    if bear is None:
        from pybear import Manager
        from main_controller.config import PORT, BAUDRATE, COMM_TIMEOUT, COMM_TRY_NUM
        bear = Manager.BEAR(port=PORT, baudrate=BAUDRATE)
        bear.single_timeout = COMM_TIMEOUT
        bear.single_try_num = COMM_TRY_NUM
    if log_dir is None:
        from main_controller.config import LOG_DIR
        log_dir = os.path.join(LOG_DIR, 'phase2', 'config')
    try:
        if a.verify:
            return verify(bear, load_record(a.verify))
        dump = load_dump(a.dump, time.time() if now is None else now, a.clear_joint_limit)
        rc, _ = setup(bear, dump, a.reset_config, a.new_id, log_dir, answer_fn, now,
                      a.clear_joint_limit)
        return rc
    except Refuse as e:
        print(f"REFUSED (nothing written): {e}")
        return 1
    except BaseException as e:   # noqa: BLE001  a second Ctrl-C inside a handler, or (v3.1) any
        return late_exit(e)      # error escaping one, e.g. stdout gone (SSH dropped): BrokenPipeError


def _say(msg):
    try:
        print(msg, flush=True)
    except BaseException:        # noqa: BLE001  stdout may be the thing that failed
        pass


def late_exit(e):
    """Exit code (and, if stdout works, the message) for an exception that reached main(), decided
    by how far setup() got (PHASE), never by the exception: after a save it is never 'nothing written'."""
    if PHASE['saved']:
        if PHASE['record_path']:
            _say(f"\n{type(e).__name__} after the save. SAVED to flash; the record is "
                 f"{PHASE['record_path']}: POWER-CYCLE, then --verify it.")
            return 0
        try:
            print_unwritten(PHASE['record'], PHASE['out'], e)
        except BaseException:    # noqa: BLE001
            _say("\nSAVED to flash, but neither the record file nor the printed record got out. "
                 "POWER-CYCLE, then config_dump.py the unit and send it.")
        return 4
    if PHASE['saving']:
        _say(f"\n{type(e).__name__} during save_config. Flash state unknown: POWER-CYCLE, then "
             f"config_dump.py on the old and the new ID before anything else.")
        return 2
    if PHASE['writing']:
        _say(f"\n{type(e).__name__} during the writes. Nothing was saved. POWER-CYCLE the actuator now.")
        return 2
    if isinstance(e, KeyboardInterrupt):
        _say("\nCancelled (Ctrl-C). Nothing written.")
        return 1
    raise e                      # before any write: an unexpected error keeps its traceback


if __name__ == '__main__':
    sys.exit(main())