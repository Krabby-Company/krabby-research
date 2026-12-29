"""Host-side routines the bus owner runs (P2 B4a, decision 1).

A routine is a small state machine on the bus owner's thread: its constructor checks the
arguments (``ValueError`` refuses the start), and ``tick`` returns the next 6x3 grid of wire
duties, or ``None`` at its own planned end. A tick must never block: it runs on the thread
that makes every stop.

The bus owner, not the routine, enforces the time limit, the stale, fault and reboot guards,
the boards the routine may drive (every other board's row is sent as zero) and the duty cap.
A grid with a value that isn't a finite number counts as an error in the routine.

P3a adds (A1 to A4):

- **Config, through the owner.** Before its first tick a routine gets ``self.ctx``, a small
  context: ``ctx.config(leg, op, page, field, value)`` queues one CONFIG_REQUEST and returns a
  handle, and ``ctx.reply(handle)`` returns its ``ConfigReply`` once it has arrived (None until
  then). Both return at once. ``ctx.boards`` names the boards the routine drives. The owner
  sends the request between ticks, one per board at a time, and sends that board's row as zero
  from the tick the request is queued until its reply is taken. A request the owner refuses (the board showing NO_CONFIG to a routine that isn't
  commissioning it, a latch, applied duty not 0 within 0.5 s, no reply within 0.5 s) ends the
  routine, latched. A non-OK reply (BUSY_ARMED, RANGE_MODE, ...) is the routine's to handle.
- **VREF before drive.** A routine drives a joint only once it has, in this run, SET that
  joint's ``current_vref_mv`` with an OK reply and the board's STATUS, received after the
  reply, shows the DAC code for it: ``ctx.vref_ready(leg, joint)``. The owner checks it on
  every nonzero duty it sends, and a grid that breaks it is an error in the routine.
- **Commissioned joints only.** Every routine grid is sent with zero for any joint the
  calibration file doesn't list, or whose board shows NO_CONFIG. The one exception is a
  commissioning routine (``commissioning = True``) on the joints its ``commissioning_joints``
  names; it may also send config to a board showing NO_CONFIG that holds one of them.
- **Two caps.** Routine grids are clamped to the routine ceiling (``--stm-routine-max-duty``),
  not the sticks' cap.

- **How it ended.** ``result()`` is read once at the routine's end, whatever ended it, and kept
  as the state's ``last_routine`` (with the run number, the reason and whether it latched) and as
  the next routine's ``ctx.previous``. ``ctx.calibration`` is the calibration file as loaded
  (``ctx.calibration_state`` its state), and
  ``ctx.write_calibration(changes, what)`` proposes and confirms a change on the store's writer
  thread, returning a Future at once: only a routine whose operator has already confirmed may
  call it (P3a A5, A6).

P3b adds knee homes: ``ctx.knee_home(leg)`` is the knee's raw hall count at its curl end if it was
homed this boot (else None), ``ctx.set_knee_home(leg, count)`` keeps a new one and
``ctx.drop_knee_home(leg, why)`` forgets it. The owner drops a home itself when it stops holding
(``bus_owner``'s docstring says when), so read it when it's needed rather than keeping a copy.

P2 ships zero-hold: it sends zero duty, proves the stops, and is the template for P3's and P4's
routines. P3a adds ``commission`` (A6) and ``stroke`` (A7's strokes and A8's seek search), and P3b
``home`` (a knee's curl end, and the board's travel limits from it) and ``press`` (one hard push of
a homed knee against the leg's stop, and its back-off), below.
A routine may raise ``RoutineLatch`` from ``tick`` to end itself latched (a stroke's distance
limit, a push whose leg gives).
"""

from __future__ import annotations

import math
from typing import Any, Callable, ClassVar, Iterable, Iterator, Mapping, Protocol, Sequence

from firmware.stm import calibration_file as calfile
from firmware.stm import control_msgs as msgs
from firmware.stm import ids

Grid = Sequence[Sequence[float]]

ZERO_GRID: tuple[tuple[float, float, float], ...] = tuple((0.0, 0.0, 0.0) for _ in range(6))


class RoutineContext(Protocol):
    """What the bus owner gives a routine (``Routine.ctx``); every call returns at once."""

    @property
    def boards(self) -> tuple[int, ...]:
        """The boards this routine drives (present and fresh at its start)."""

    def config(self, leg_id: int, op: int, page: int = 0, field: int = 0, value: int = 0) -> Any:
        """Queue one CONFIG_REQUEST to *leg_id* (a board the routine drives); a handle."""

    def reply(self, handle: Any) -> Any:
        """The handle's ``mcu_can.ConfigReply`` once it has arrived, else None."""

    def vref_ready(self, leg_id: int, joint_id: int) -> bool:
        """True once this run has set the joint's VREF and the board's STATUS shows its code."""

    def knee_home(self, leg_id: int) -> int | None:
        """The knee's home, its raw hall count at the curl end, or None if it isn't homed."""

    def set_knee_home(self, leg_id: int, count: int) -> None:
        """Keep *count* as the knee's home (a board the routine drives, with no config pending)."""

    def drop_knee_home(self, leg_id: int, why: str) -> None:
        """Forget the knee's home, if it has one; *why* goes in the run log."""

    @property
    def owner(self) -> str:
        """The commander that started this routine."""

    @property
    def previous(self) -> dict[str, Any] | None:
        """How the routine before this one ended (the state's ``last_routine``), or None."""

    @property
    def calibration(self) -> calfile.Calibration:
        """The calibration file as loaded now."""

    @property
    def calibration_state(self) -> str:
        """The calibration file's state: ``unset``, ``missing``, ``bad`` or ``ok``."""

    def write_calibration(self, changes: Iterable[calfile.Change], what: str) -> Any:
        """Propose and confirm *changes*; a Future of the ``WriteResult``, at once."""


class Routine:
    """Base class. Subclasses set ``name`` and ``max_limit_s`` and implement ``tick``."""

    name: ClassVar[str] = ""
    # The longest time limit a start may ask for, in seconds.
    max_limit_s: ClassVar[float] = 0.0
    # Only a commissioning routine may drive a joint that isn't commissioned (the ones
    # ``commissioning_joints`` names) and send config to a board showing NO_CONFIG.
    commissioning: ClassVar[bool] = False

    def __init__(self, args: Mapping[str, Any]) -> None:
        self.args = dict(args)
        self.ctx: RoutineContext | None = None

    def bind(self, ctx: RoutineContext) -> None:
        """Called once by the bus owner, before the first tick."""
        self.ctx = ctx

    def commissioning_joints(self) -> frozenset[tuple[int, int]]:
        """(leg_id, joint_id) this routine commissions; read only when ``commissioning``."""
        return frozenset()

    def tick(self, now: float, elapsed: float, state: dict[str, Any]) -> Grid | None:
        raise NotImplementedError

    def describe(self) -> dict[str, Any]:
        """The arguments as plain JSON types, for the state and the run log."""
        return dict(self.args)

    def result(self) -> Any:
        """What the routine found, as plain JSON types: read once when it ends (any end)."""
        return None


class RoutineLatch(Exception):
    """Raised from a routine's ``tick`` to end it latched with this reason (not "an error in the
    routine"): a limit the routine itself watches, such as a stroke's distance limit (P3a A7)."""


def _positive_seconds(args: Mapping[str, Any], key: str) -> float:
    if key not in args:
        raise ValueError(f"missing argument {key!r}")
    value = args[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{key} must be a number of seconds, got {value!r}")
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{key} must be a finite number above 0, got {value!r}")
    return value


class ZeroHold(Routine):
    """Streams zero duty for ``hold_s`` seconds, then ends (its planned end, no latch)."""

    name = "zero_hold"
    max_limit_s = 900.0  # G6's 10-minute holds fit

    def __init__(self, args: Mapping[str, Any]) -> None:
        unknown = set(args) - {"hold_s"}
        if unknown:
            raise ValueError(f"unknown argument(s) {sorted(unknown)}")
        super().__init__(args)
        self.hold_s = _positive_seconds(args, "hold_s")

    def tick(self, now: float, elapsed: float, state: dict[str, Any]) -> Grid | None:
        if elapsed >= self.hold_s:
            return None
        return ZERO_GRID


# --- commissioning (P3a A6, decision 2) -----------------------------------------------------

# Each actuator type's feedback (``feedback_source``: 0 the pot, 1 the hall count).
COMMISSION_TYPES: dict[str, tuple[str, int]] = {"sla08": ("pot", 0), "yh8": ("hall", 1)}
HIP_TYPE = "sla08"  # the hips' actuator, read on its pot
COMMISSION_VREF_DEFAULT_MV = 500
COMMISSION_VREF_MAX_MV = 1000  # A6's cap (and A7's)
PULSE_DUTY = 0.3
PULSE_S = 0.4
SETTLE_S = 0.3  # zero after each pulse, still watching, so a coast shows
STILL_COUNTS = {"pot": 3, "hall": 1}  # a count that stays within this of its start is still (A7)
VREF_READY_WITHIN_S = 1.0  # the board's STATUS shows a new DAC code within 50 ms
PREVIOUS_WITHIN_S = 600.0  # a save follows its pulse within this
COMMISSION_FIELDS = ("feedback_source", "output_reversed", "travel_limits_enabled", "current_vref_mv")
TRACE_COLUMNS = ("t_s", "pot", "hall", "current_ma", "duty")

_SET, _GET = ids.CONFIG_OP_SET, ids.CONFIG_OP_GET


def _field(name: str) -> int:
    return ids.config_field_index(1, name)


def _int_arg(args: Mapping[str, Any], key: str, allowed: Iterable[int], default: int | None = None) -> int:
    value = args.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int) or value not in allowed:
        if isinstance(allowed, range):
            raise ValueError(f"{key} must be an integer {allowed.start}..{allowed.stop - 1}, got {value!r}")
        raise ValueError(f"{key} must be one of {sorted(allowed)}, got {value!r}")
    return value


def record_fields(record: calfile.JointRecord) -> dict[str, int]:
    """The board fields a joint's record says commissioning saved: its ``fields`` (name ->
    value), or for a record without them only ``current_vref_mv`` (its ``saved_vref_mv``)."""
    fields = record.record.get("fields")
    if fields is None:
        return {"current_vref_mv": record.saved_vref_mv}
    if not isinstance(fields, Mapping) or not fields:
        raise ValueError(f"joint {record.leg_id}.{record.joint_id}'s record: 'fields' is not a field map")
    out = {}
    for name, value in fields.items():
        if name not in ids.CONFIG_MOTOR_FIELD_NAMES or isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"joint {record.leg_id}.{record.joint_id}'s record: field {name!r} = {value!r}")
        out[name] = value
    return out


class Commission(Routine):
    """Commission one joint (P3a A6), in two phases the tool runs with the operator between
    them, and a third for a hip's travel limits (one registered name, so the allow-list needs only
    ``commission``):

    - ``phase: "pulse"`` sets the type's feedback source, the reversal asked for, travel limits
      off and the commissioning VREF (``vref_mv``, default 500, at most 1000), waits for the
      board's STATUS to show its DAC code, pulses +0.3 for 0.4 s and -0.3 for 0.4 s (each then
      0.3 s at zero), and puts the board's config back with a LOAD (decision 4). Its result holds
      the pot, hall and current through each pulse, whether each left the feedback count still,
      and which way the count went.
    - ``phase: "save"``, after the operator named the joint that moved and said + extended
      (``moved``, ``plus_extends``) and confirmed the boot VREF the tool showed
      (``boot_vref_mv``, refused if the file now gives another), follows a clean pulse of the same joint, type, VREF and
      reversal by the same commander, with no reboot between. It takes the board back to what it
      boots with (LOAD, or DEFAULTS on a board showing NO_CONFIG), checks the board's other
      joints match their records (an uncommissioned one is as it boots), sets the fields, SAVEs,
      LOADs the saved page back and GETs each field, and refuses unless each is the value it
      set. Only then does it write the joint's record. The boot-default VREF it saves is the
      type's ``seek_vref_mv`` if the file records one, else the commissioning VREF.
    - ``phase: "limits"`` (P3b's hip plan) saves a commissioned hip's travel limits, so its board
      stops it short of both ends from its next boot on. Its arguments are ``leg``, ``joint`` (2),
      the hip's ``model`` (100 or 80), its two end counts ``pot_lo`` and ``pot_hi``, and the
      ``limit_lo`` and ``limit_hi`` the operator confirmed: refused unless they are what
      ``control_msgs.hip_limits`` works out from the ends. It drives nothing. It LOADs, which drops
      a homed knee's limits (they are in RAM only) so they aren't saved with the hip's; checks every
      commissioned joint of the board, this hip included, against its record; then sets, SAVEs and
      reads back as ``save`` does. The hip's record then holds the limits in its ``fields`` and the
      model, ends and limits in ``hip_limits``, and ``commissioned`` keeps the ``date``, ``commit``
      and ``run_log`` commissioning stamped. Voiding or commissioning the hip again removes them.

    ``pulse`` and ``save`` refuse a joint that has a record (void it first: ``cal void``), and every
    phase a calibration file that is unset or bad (the record couldn't be written). So a joint being
    commissioned is always uncommissioned and masked to the sticks, whatever its RAM config is left
    as when a routine is stopped. A refusal is the routine's planned end with ``ok`` false and the
    reason in its result; one after the routine's first SET LOADs the board's config back first. A
    pulse refusal leaves nothing saved, a save refusal leaves the joint without a record, and a limits
    refusal leaves the hip's record as it was.
    """

    name = "commission"
    max_limit_s = 60.0
    commissioning = True

    def __init__(self, args: Mapping[str, Any]) -> None:
        self.phase = args.get("phase")
        if self.phase not in ("pulse", "save", "limits"):
            raise ValueError(f"phase must be 'pulse', 'save' or 'limits', got {self.phase!r}")
        limits = self.phase == "limits"
        unknown = set(args) - {"phase", "leg", "joint"} - (
            {"model", "pot_lo", "pot_hi", "limit_lo", "limit_hi"} if limits
            else {"type", "vref_mv", "reversed", "moved", "plus_extends", "boot_vref_mv"}
        )
        if unknown:
            raise ValueError(f"unknown argument(s) {sorted(unknown)}")
        super().__init__(args)
        self.leg = _int_arg(args, "leg", ids.LEG_IDS)
        self.joint = _int_arg(args, "joint", (ids.JOINT_H,) if limits else ids.JOINT_IDS)
        self.type = HIP_TYPE if limits else args.get("type")
        if self.type not in COMMISSION_TYPES:
            raise ValueError(f"type must be one of {sorted(COMMISSION_TYPES)}, got {self.type!r}")
        self.feedback, self.feedback_source = COMMISSION_TYPES[self.type]
        self.vref_mv = _int_arg(args, "vref_mv", range(1, COMMISSION_VREF_MAX_MV + 1), COMMISSION_VREF_DEFAULT_MV)
        self.reversed = _int_arg(args, "reversed", (0, 1), 0)
        self.key = calfile.joint_key(self.leg, self.joint)
        if limits:
            self.hip = {k: args.get(k) for k in ("model", "pot_lo", "pot_hi", "limit_lo", "limit_hi")}
            want = msgs.hip_limits(self.hip["model"], self.hip["pot_lo"], self.hip["pot_hi"])
            if (self.hip["limit_lo"], self.hip["limit_hi"]) != want:
                raise ValueError(
                    f"limits: these ends give {want[0]} and {want[1]}, not the {self.hip['limit_lo']} and {self.hip['limit_hi']} you confirmed"
                )
        elif self.phase == "save":
            if args.get("moved") != self.key:
                raise ValueError(f"save: the joint the operator saw move must be {self.key!r}, got {args.get('moved')!r}")
            if args.get("plus_extends") is not True:
                raise ValueError("save: the operator must have seen + extend (plus_extends true)")
            self.boot_vref_mv = _int_arg(args, "boot_vref_mv", range(1, COMMISSION_VREF_MAX_MV + 1))
        elif {"moved", "plus_extends", "boot_vref_mv"} & set(args):
            raise ValueError("moved, plus_extends and boot_vref_mv belong to the save phase")
        self._result: dict[str, Any] = {"ok": False, "phase": self.phase, "joint": self.key, "reason": "not run"}
        self._program: Iterator[Grid] | None = None
        self._now = 0.0
        self._state: dict[str, Any] = {}

    def commissioning_joints(self) -> frozenset[tuple[int, int]]:
        # The limits phase drives nothing and refuses a board showing NO_CONFIG: it needs no exception.
        return frozenset() if self.phase == "limits" else frozenset({(self.leg, self.joint)})

    def bind(self, ctx: RoutineContext) -> None:
        super().bind(ctx)
        if self.leg not in ctx.boards:
            raise ValueError(f"board {self.leg} isn't present and fresh (boards {list(ctx.boards)})")
        self._program = {"pulse": self._pulse, "save": self._save, "limits": self._limits}[self.phase]()

    def tick(self, now: float, elapsed: float, state: dict[str, Any]) -> Grid | None:
        self._now, self._state = now, state
        assert self._program is not None, "bind() first"
        try:
            return next(self._program)
        except StopIteration:
            return None

    def result(self) -> dict[str, Any]:
        return self._result

    # -- helpers (generators yield the grid to send while they wait) --

    def _fail(self, reason: str) -> None:
        self._result.update(ok=False, reason=reason)

    def _refuse_file(self) -> str | None:
        """Why the calibration file couldn't take a record now, or None."""
        state = self.ctx.calibration_state
        if state in ("unset", "bad"):
            return f"the calibration file is {state}, so no record could be written (cal show)"
        return None

    def _refuse_start(self) -> str | None:
        """Why this joint can't be commissioned now, before any config request; or None."""
        why = self._refuse_file()
        if why:
            return why
        if (self.leg, self.joint) in self.ctx.calibration.joints:
            return (
                f"joint {self.key} has a record: void it first (cal void {self.leg} {self.joint}), "
                "so it stays masked while it is commissioned"
            )
        return None

    def _put_back(self, why: str) -> Iterator[Grid]:
        """Refuse with *why* after LOADing the board's config back (a refusal after a SET)."""
        reply = yield from self._ask(ids.CONFIG_OP_LOAD)
        self._result["put_back"] = reply.result_name
        return self._fail(why)

    def _ask(self, op: int, page: int = 0, field: int = 0, value: int = 0) -> Iterator[Grid]:
        assert self.ctx is not None
        handle = self.ctx.config(self.leg, op, page, field, value)
        while (reply := self.ctx.reply(handle)) is None:
            yield ZERO_GRID
        return reply

    def _set_fields(self, fields: Mapping[str, int]) -> Iterator[Grid]:
        """SET each field on this joint; the first failure's reason, or None."""
        for name, value in fields.items():
            reply = yield from self._ask(_SET, self.joint, _field(name), value)
            if not reply.ok or reply.value != value:
                return f"SET {name} {value} on joint {self.key}: {reply.result_name} (the board has {reply.value})"
        return None

    def _board(self) -> dict[str, Any]:
        return next((b for b in self._state.get("boards", []) if b.get("leg_id") == self.leg), {})

    def _sample(self, t0: float) -> list[Any]:
        joints = self._board().get("joints") or []
        joint = joints[self.joint - 1] if len(joints) >= self.joint else {}
        return [round(self._now - t0, 3), joint.get("pot"), joint.get("hall"), joint.get("current_ma"), joint.get("duty")]

    def _grid(self, duty: float) -> Grid:
        rows = [[0.0, 0.0, 0.0] for _ in range(6)]
        rows[self.leg - 1][self.joint - 1] = duty
        return rows

    # -- phase 1: pulse --

    def _pulse(self) -> Iterator[Grid]:
        self._result.update(
            type=self.type, feedback=self.feedback, vref_mv=self.vref_mv, reversed=self.reversed,
            trace_columns=list(TRACE_COLUMNS), reason="setting the config",
        )
        why = self._refuse_start()
        if why:
            return self._fail(why)
        fields = {
            "feedback_source": self.feedback_source,
            "output_reversed": self.reversed,
            "travel_limits_enabled": 0,
            "current_vref_mv": self.vref_mv,
        }
        why = yield from self._set_fields(fields)
        if why:
            return (yield from self._put_back(why))
        waited_from = self._now
        while not self.ctx.vref_ready(self.leg, self.joint):
            if self._now - waited_from >= VREF_READY_WITHIN_S:
                return (yield from self._put_back(f"the board's STATUS didn't show the DAC code for {self.vref_mv} mV"))
            yield ZERO_GRID
        pulses = []
        for sign in (1, -1):
            self._result["reason"] = f"pulsing {'+' if sign > 0 else '-'}"
            pulse = yield from self._one_pulse(sign)
            pulses.append(pulse)
        self._result["pulses"] = pulses
        reply = yield from self._ask(ids.CONFIG_OP_LOAD)  # put the board's config back (decision 4)
        self._result["put_back"] = reply.result_name
        tol = STILL_COUNTS[self.feedback]
        still = [p["sign"] for p in pulses if not p["moved"]]
        plus, minus = pulses[0]["delta"][self.feedback], pulses[1]["delta"][self.feedback]
        self._result.update(
            still=still,
            plus_feedback="rises" if plus > tol else "falls" if plus < -tol else "still",
            minus_feedback="falls" if minus < -tol else "rises" if minus > tol else "still",
            reboots=int(self._board().get("reboots") or 0),
        )
        if reply.result not in (ids.CONFIG_RESULT_OK, ids.CONFIG_RESULT_NO_SAVED_CONFIG):
            return self._fail(f"LOAD to put the config back: {reply.result_name}")
        self._result.update(ok=True, reason="pulsed")

    def _one_pulse(self, sign: int) -> Iterator[Grid]:
        t0 = self._now
        trace = [self._sample(t0)]  # the newest reading before the drive
        while self._now - t0 < PULSE_S:
            yield self._grid(sign * PULSE_DUTY)
            trace.append(self._sample(t0))
        while self._now - t0 < PULSE_S + SETTLE_S:
            yield ZERO_GRID
            trace.append(self._sample(t0))
        column = {"pot": 1, "hall": 2}
        fb = column[self.feedback]
        rows = [r for r in trace if r[fb] is not None]
        start, end = (rows[0], rows[-1]) if rows else (trace[0], trace[-1])
        excursion = max((abs(r[fb] - start[fb]) for r in rows), default=0)
        currents = [r[3] for r in trace if r[3] is not None]
        delta = {
            name: (end[i] - start[i]) if end[i] is not None and start[i] is not None else 0
            for name, i in column.items()
        }
        return {
            "sign": sign,
            "duty": sign * PULSE_DUTY,
            "start": {"pot": start[1], "hall": start[2]},
            "end": {"pot": end[1], "hall": end[2]},
            "delta": delta,
            "excursion": excursion,
            "moved": excursion > STILL_COUNTS[self.feedback],
            "peak_ma": max(currents, default=None),
            "trace": trace,
        }

    # -- phase 2: save --

    def _previous_mismatch(self) -> str | None:
        """Why the routine before this one isn't the clean pulse this save follows, or None."""
        prev = self.ctx.previous
        if prev is None:
            return "no commissioning pulse came before this save"
        args, res = prev.get("args") or {}, prev.get("result") or {}
        want = {"phase": "pulse", "leg": self.leg, "joint": self.joint, "type": self.type, "vref_mv": self.vref_mv, "reversed": self.reversed}
        got = {k: args.get(k, {"vref_mv": COMMISSION_VREF_DEFAULT_MV, "reversed": 0}.get(k)) for k in want}
        if prev.get("name") != self.name or got != want:
            return f"the routine before this save wasn't its pulse ({prev.get('name')} {got}, not {want})"
        if not prev.get("planned") or not res.get("ok"):
            return f"its pulse didn't end cleanly ({prev.get('reason')}; {res.get('reason')})"
        if prev.get("owner") != self.ctx.owner:
            return f"its pulse was {prev.get('owner')}'s, not {self.ctx.owner}'s"
        if res.get("still"):
            return "its pulse left the count still"
        if res.get("plus_feedback") != "rises" or res.get("minus_feedback") != "falls":
            return f"its pulse's feedback didn't rise on + and fall on - ({res.get('plus_feedback')}, {res.get('minus_feedback')})"
        if prev.get("ended_age_s", math.inf) > PREVIOUS_WITHIN_S:
            return f"its pulse ended more than {PREVIOUS_WITHIN_S:g} s ago"
        if res.get("reboots") != int(self._board().get("reboots") or 0):
            return f"board {self.leg} rebooted since its pulse"
        return None

    def _saved_vref(self, calibration: calfile.Calibration) -> int:
        """The boot-default VREF to save: the type's seek VREF if recorded, else the commissioning
        VREF (decision 2)."""
        record = calibration.doc.get("types", {}).get(self.type) or {}
        if "seek_vref_mv" not in record:
            return self.vref_mv
        value = record["seek_vref_mv"]
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= COMMISSION_VREF_MAX_MV:
            raise ValueError(f"types[{self.type!r}].seek_vref_mv must be an integer 1..{COMMISSION_VREF_MAX_MV}, got {value!r}")
        return value

    def _save(self) -> Iterator[Grid]:
        self._result.update(type=self.type, feedback=self.feedback, reason="checking its pulse")
        why = self._refuse_start() or self._previous_mismatch()
        if why:
            return self._fail(why)
        previous = self.ctx.previous or {}
        calibration = self.ctx.calibration
        try:
            saved_vref = self._saved_vref(calibration)
            others = {
                k: record_fields(calibration.joints[(self.leg, k)])
                for k in ids.JOINT_IDS
                if k != self.joint and (self.leg, k) in calibration.joints
            }
        except ValueError as exc:
            return self._fail(f"the calibration file: {exc}")
        if saved_vref != self.boot_vref_mv:
            return self._fail(
                f"the boot VREF to save is now {saved_vref} mV, not the {self.boot_vref_mv} mV you confirmed "
                "(the file changed): run commission again"
            )
        # 1. Back to what the board boots with, so an uncommissioned joint SAVEs as it was.
        no_config = (self._board().get("node_flags") or {}).get("NO_CONFIG")
        self._result["reason"] = "resetting the board's config to what it boots with"
        if no_config:
            reply = yield from self._ask(ids.CONFIG_OP_DEFAULTS, ids.CONFIG_PAGE_ALL)
        else:
            reply = yield from self._ask(ids.CONFIG_OP_LOAD)
        if not reply.ok:
            return self._fail(f"{'DEFAULTS' if no_config else 'LOAD'} before the save: {reply.result_name}")
        # 2. The board's other joints match their records (a SAVE writes the whole page).
        self._result["reason"] = "checking the board's other joints"
        why = yield from self._check_joints(others)
        if why:
            return self._fail(why)
        # 3. Set, SAVE, and read the saved page back.
        fields = {
            "feedback_source": self.feedback_source,
            "output_reversed": self.reversed,
            "travel_limits_enabled": 0,
            "current_vref_mv": saved_vref,
        }
        self._result.update(saved_vref_mv=saved_vref)
        if not (yield from self._save_fields(fields)):
            return
        # 4. The record.
        pulse = previous.get("result") or {}
        record = {
            "type": self.type,
            "feedback": self.feedback,
            "saved_vref_mv": saved_vref,
            "commissioning_vref_mv": self.vref_mv,
            "fields": fields,
            "operator": {"moved": self.key, "plus_extends": True},
            "pulse_run": previous.get("run"),
            "pulses": [
                {k: p.get(k) for k in ("sign", "duty", "start", "end", "delta", "peak_ma")}
                for p in pulse.get("pulses") or []
            ],
        }
        yield from self._write_record(record, f"commission {self.key} ({self.type})")

    # -- what save and limits share --

    def _check_joints(self, joints: Mapping[int, Mapping[str, int]]) -> Iterator[Grid]:
        """GET each joint's fields (joint -> name -> the value its record holds): the first that differs
        on the board, or None."""
        for k, want in joints.items():
            for name, value in want.items():
                reply = yield from self._ask(_GET, k, _field(name))
                if not reply.ok:
                    return f"GET {name} on joint {self.leg}.{k}: {reply.result_name}"
                if reply.value != value:
                    return (
                        f"joint {self.leg}.{k}'s {name} is {reply.value} on the board but {value} in its "
                        f"record, and a SAVE writes the whole board: void its record (cal void {self.leg} {k}) "
                        "and commission it again"
                    )
        return None

    def _save_fields(self, fields: Mapping[str, int]) -> Iterator[Grid]:
        """SET this joint's *fields*, SAVE the board, LOAD the saved page back and GET each one: True if
        every one reads as set, else the result says why not."""
        self._result.update(fields=dict(fields), reason="setting the config")
        why = yield from self._set_fields(fields)
        if why:
            yield from self._put_back(why)
            return False
        self._result["reason"] = "saving"
        reply = yield from self._ask(ids.CONFIG_OP_SAVE)
        if not reply.ok:
            yield from self._put_back(f"SAVE: {reply.result_name}")
            return False
        reply = yield from self._ask(ids.CONFIG_OP_LOAD)
        if not reply.ok:
            self._fail(f"LOAD after the SAVE: {reply.result_name}")
            return False
        readback, wrong = {}, []
        for name, value in fields.items():
            reply = yield from self._ask(_GET, self.joint, _field(name))
            readback[name] = reply.value if reply.ok else None
            if not reply.ok or reply.value != value:
                wrong.append(f"{name} reads {readback[name]} ({reply.result_name}), set {value}")
        self._result["readback"] = readback
        if wrong:
            self._fail("read-back after the SAVE: " + "; ".join(wrong) + " (no record written)")
            return False
        return True

    def _write_record(self, record: dict[str, Any], what: str) -> Iterator[Grid]:
        """Write this joint's record, the last thing a save does; the result says how it went."""
        self._result["reason"] = "writing the record"
        future = self.ctx.write_calibration([calfile.Change("joints", self.key, record)], what=what)
        while not future.done():
            yield ZERO_GRID
        written = future.result()
        self._result.update(path=written.path, backup=written.backup)
        if not written.ok:
            return self._fail(f"the record wasn't written: {written.reason}")
        self._result.update(ok=True, reason="saved", record=record)

    # -- phase 3: a hip's travel limits --

    def _limits(self) -> Iterator[Grid]:
        self._result.update(hip_limits=dict(self.hip), reason="checking its record")
        joints = self.ctx.calibration.joints
        hip = joints.get((self.leg, self.joint))
        why = self._refuse_file()
        if why is None and (hip is None or hip.record.get("type") != self.type):
            why = f"joint {self.key} isn't a commissioned hip ({self.type}): commission it first"
        if why is None and (self._board().get("node_flags") or {}).get("NO_CONFIG"):
            why = f"board {self.leg} shows NO_CONFIG, so it doesn't hold what its records say: void them and commission its joints again"
        if why:
            return self._fail(why)
        try:
            records = {k: record_fields(joints[(self.leg, k)]) for k in ids.JOINT_IDS if (self.leg, k) in joints}
        except ValueError as exc:
            return self._fail(f"the calibration file: {exc}")
        # What commissioning saved for the hip stays as it is. Its limits are what this phase sets.
        kept = {name: records[self.joint].get(name) for name in ("feedback_source", "output_reversed", "current_vref_mv")}
        if kept["feedback_source"] != self.feedback_source or None in kept.values():
            return self._fail(f"joint {self.key}'s record doesn't hold what commissioning saves for a hip: void it and commission it again")
        records[self.joint] = kept
        # The LOAD first: a SAVE writes the whole board, and a homed knee's limits are in its RAM.
        self._result["reason"] = "resetting the board's config to what it boots with"
        reply = yield from self._ask(ids.CONFIG_OP_LOAD)
        if not reply.ok:
            return self._fail(f"LOAD before the save: {reply.result_name}")
        self._result["reason"] = "checking the board's joints"
        why = yield from self._check_joints(records)
        if why:
            return self._fail(why)
        saved = yield from self._save_fields({
            **kept,
            "normalized_limits": 0,  # with it on, the board would read the limits on another scale
            "lower_limit": self.hip["limit_lo"],
            "upper_limit": self.hip["limit_hi"],
            "travel_limits_enabled": 1,
        })
        if not saved:
            return
        if self.ctx.calibration.joints.get((self.leg, self.joint)) != hip:
            return self._fail("its record changed while the board was saving (voided?), so nothing was written to it")
        record = {k: v for k, v in calfile.plain(hip.record).items() if k not in calfile.PROVENANCE}
        record.setdefault("commissioned", {k: hip.record[k] for k in calfile.PROVENANCE})
        record.update(fields=self._result["fields"], hip_limits=dict(self.hip))
        yield from self._write_record(record, f"limits of {self.key}")


# --- strokes and the seek search (P3a A7, A8) -----------------------------------------------

STROKE_VREF_MAX_MV = COMMISSION_VREF_MAX_MV  # A7: P3a refuses a stroke VREF above 1000 mV
STALL_S = 0.3  # a count still (STILL_COUNTS) this long is a stall
DWELL_S = 1.0  # the stall-dwell limit: driven this long at a stall that isn't an end
FLOOR_S = 0.3  # at zero before each stroke, reading the channel's no-drive current floor
SWITCH_MARGIN_MA = 150  # an end's current at most the floor plus this is a switch end
STUCK_FRACTION = 0.9  # a + stall short of this share of the expected span is "stuck"
DISTANCE_LIMIT = 1.1  # a leg past this share of the expected span latches (A7)
SEEK_DUTY = 0.5  # A8: fw3's validated speed
SEEK_VREFS_MV = tuple(range(200, 1000, 100))  # 200..900: a pair needs its lower step by 800 mV
SEEK_MARGIN_MV = 200  # the seek VREF is the lowest clean step of a clean pair plus this
CLEAN_TRAVEL = 0.02  # a clean step's travel is within this share of the reference stroke's
END_CLASSES = ("switch", "mechanical")
STROKE_TYPES = {"sla08": "pot", "yh8": "hall"}  # COMMISSION_TYPES' feedback
AT_LIMIT = "at a board limit"  # a leg's outcome: stalled while the board shows LOWER or UPPER


def _median(values: Sequence[float]) -> float | None:
    ordered = sorted(values)
    if not ordered:
        return None
    mid = len(ordered) // 2
    return float(ordered[mid]) if len(ordered) % 2 else (ordered[mid - 1] + ordered[mid]) / 2.0


def type_span_counts(calibration: calfile.Calibration, type_name: str) -> int | None:
    """The type's expected end-to-end count from its recorded scale (``counts_per_mm`` times
    the nameplate ``stroke_mm``), or None if it has no scale yet; ``ValueError`` if malformed."""
    record = calibration.doc.get("types", {}).get(type_name) or {}
    if "counts_per_mm" not in record and "stroke_mm" not in record:
        return None
    scale, stroke = record.get("counts_per_mm"), record.get("stroke_mm")
    for key, value in (("counts_per_mm", scale), ("stroke_mm", stroke)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"types[{type_name!r}].{key} must be a number above 0, got {value!r}")
    return int(round(float(scale) * float(stroke)))


class Stroke(Routine):
    """A7's strokes and A8's seek search, under one registered name (sitting 1's allow-list is
    ``commission,stroke,zero_hold``). The joint must be commissioned: its record gives the type
    and the feedback count (the pot for an SLA08, the hall count for a YH8).

    ``mode: "stroke"`` (``vref_mv`` 1..1000, or 2500 for a hip's lift, below, ``duty`` above 0 to
    1.0, at most one of ``to_count`` and ``minus_only``, optional ``span_counts``): SETs the joint's
    VREF and waits for the board's STATUS to show it, reads the channel's no-drive current for 0.3 s
    (its floor), drives - to its end, then + to its end, or + until the count reaches ``to_count``,
    or (``minus_only``) stops at the - end. At a normal end it SETs the VREF commissioning saved back.

    ``mode: "seek"`` (``ref``: the reference stroke's run, travel, end classes and + end count):
    from the reference stroke's + end, at duty 0.5, steps the VREF 200, 300, ... mV, one stroke
    each way per step (- then +), and scores each step clean when both legs reach their far end
    with the reference's end classes and travel within 2% of the reference's. The seek VREF is the
    lowest clean step whose next step is also clean, plus 200 mV; with no such pair by 800 mV it
    proposes nothing (stop and ask). It stops at the first pair, or once none can come.

    Each leg (A7):
    - **An end** is a position stall, the count still (pot +-3, hall +-1) for 0.3 s, classed by
      the median current over that 0.3 s: a switch end at most the floor plus 150 mA, a
      mechanical end above it.
    - **Not an end:** a + leg that never left its start "did not move"; a + stall short of 90% of
      the expected span is "stuck". The routine keeps driving it until 1 s at the stall (the
      stall-dwell limit): if it frees, the leg goes on. A - leg that never left its start (at
      once at a switch's current, else after 1 s) may be the joint already at its - end: a
      provisional end (``at_start``), accepted only if the + leg then leaves its start, so a
      joint that moves neither way (no current, a blown fuse, below its no-load current) is
      "did not move", never "end to end".
      The - leg starts wherever the joint is, so only the + leg (from the - end) can be judged
      short; the expected span is ``span_counts``, else the type's recorded scale times its
      nameplate stroke, or the seek's reference travel. With none, a + stall after moving is an
      end.
      A stall while the board shows the joint at a travel limit (LOWER or UPPER) is "at a board
      limit", never an end: the board cut the drive, which is still and draws nothing, as a
      switch end is.
    - **Limits:** a leg past 110% of the expected span latches (``RoutineLatch``); the owner's
      time limit latches. A pot reading 0 (an open wiper; nothing inhibits a - drive then) ends
      the stroke at once.
    - **A hip's lift** (P3b): ``minus_only`` on a hip, above 1000 mV. Only the board's inner limit
      stops it short of the actuator's own end, so it is refused, with nothing changed, unless the
      board answers that it holds that limit, on, as the hip's record gives it. A stall is then never
      the - end: it ends not ok, and may leave the leg loaded.

    A did-not-move, stuck, at-a-board-limit or pot-0 leg ends a stroke (the routine's planned end,
    its result saying so); in the seek search it scores the step not clean and the search goes on.
    The result holds the floor and threshold, each leg's start and end count, travel, outcome, end
    class and current, speed and its span on the run log's clock (``t0``, ``t1``), and the seek's
    steps and proposal. Its traces are in the run log (``run_log_reader <dir> stroke``).
    """

    name = "stroke"
    max_limit_s = 1800.0  # the seek search's ~16 strokes at duty 0.5
    lift_to: int | None = None  # a hip's lift: the board's inner limit, once it is checked

    def __init__(self, args: Mapping[str, Any]) -> None:
        super().__init__(args)
        self.mode = args.get("mode", "stroke")
        common = {"mode", "leg", "joint"}
        allowed = common | ({"vref_mv", "duty", "to_count", "minus_only", "span_counts"} if self.mode == "stroke" else {"ref"})
        if self.mode not in ("stroke", "seek"):
            raise ValueError(f"mode must be 'stroke' or 'seek', got {self.mode!r}")
        unknown = set(args) - allowed
        if unknown:
            raise ValueError(f"unknown argument(s) for mode {self.mode!r}: {sorted(unknown)}")
        self.leg = _int_arg(args, "leg", ids.LEG_IDS)
        self.joint = _int_arg(args, "joint", ids.JOINT_IDS)
        self.key = calfile.joint_key(self.leg, self.joint)
        self.to_count: int | None = None
        self.minus_only = False
        self.span: int | None = None
        self.ref: dict[str, Any] | None = None
        if self.mode == "stroke":
            vref = args.get("vref_mv")
            most = msgs.HIP_LIFT_VREF_MAX_MV if self.joint == ids.JOINT_H and args.get("minus_only") is True else STROKE_VREF_MAX_MV
            if isinstance(vref, bool) or not isinstance(vref, int) or not 1 <= vref <= most:
                raise ValueError(f"vref_mv must be an integer 1..{most}, got {vref!r}")
            self.vref_mv = vref
            duty = args.get("duty")
            if isinstance(duty, bool) or not isinstance(duty, (int, float)) or not math.isfinite(duty) or not 0.0 < duty <= 1.0:
                raise ValueError(f"duty must be a number above 0 and at most 1.0, got {duty!r}")
            self.duty = float(duty)
            if "to_count" in args:
                self.to_count = _int_arg(args, "to_count", range(-1_000_000, 1_000_001))
            minus_only = args.get("minus_only", False)
            if not isinstance(minus_only, bool):
                raise ValueError(f"minus_only must be true or false, got {minus_only!r}")
            self.minus_only = minus_only
            if self.minus_only and self.to_count is not None:
                raise ValueError("to_count and minus_only exclude each other")
            if "span_counts" in args:
                self.span = _int_arg(args, "span_counts", range(1, 1_000_001))
        else:
            self.duty = SEEK_DUTY
            self.ref = self._check_ref(args.get("ref"))
            self.span = self.ref["travel"]
        self._result: dict[str, Any] = {"ok": False, "mode": self.mode, "joint": self.key, "reason": "not run"}
        self._program: Iterator[Grid] | None = None
        self._now = 0.0
        self._state: dict[str, Any] = {}
        self.feedback = "hall"
        self.tol = STILL_COUNTS["hall"]

    @staticmethod
    def _check_ref(ref: Any) -> dict[str, Any]:
        if not isinstance(ref, Mapping):
            raise ValueError(f"seek: ref must be the reference stroke's summary, got {ref!r}")
        out = {}
        for key in ("run", "travel", "high_count"):
            value = ref.get(key)
            if isinstance(value, bool) or not isinstance(value, int):
                raise ValueError(f"seek: ref.{key} must be an integer, got {value!r}")
            out[key] = value
        if out["travel"] <= 0:
            raise ValueError(f"seek: ref.travel must be above 0, got {out['travel']}")
        for key in ("low_class", "high_class"):
            if ref.get(key) not in END_CLASSES:
                raise ValueError(f"seek: ref.{key} must be one of {END_CLASSES}, got {ref.get(key)!r}")
            out[key] = ref[key]
        unknown = set(ref) - {"run", "travel", "high_count", "low_class", "high_class"}
        if unknown:
            raise ValueError(f"seek: unknown ref key(s) {sorted(unknown)}")
        return out

    def bind(self, ctx: RoutineContext) -> None:
        super().bind(ctx)
        if self.leg not in ctx.boards:
            raise ValueError(f"board {self.leg} isn't present and fresh (boards {list(ctx.boards)})")
        record = ctx.calibration.joints.get((self.leg, self.joint))
        if record is None:
            raise ValueError(f"joint {self.key} isn't commissioned (commission it first)")
        self.saved_vref_mv = record.saved_vref_mv
        self.type = record.record.get("type")
        if self.type not in STROKE_TYPES:
            raise ValueError(f"joint {self.key}'s record has type {self.type!r}, not one of {sorted(STROKE_TYPES)}")
        self.feedback = STROKE_TYPES[self.type]
        self.tol = STILL_COUNTS[self.feedback]
        if self.span is None:
            self.span = type_span_counts(ctx.calibration, self.type)
        self._program = self._start()

    def _start(self) -> Iterator[Grid]:
        return self._stroke() if self.mode == "stroke" else self._seek()

    def tick(self, now: float, elapsed: float, state: dict[str, Any]) -> Grid | None:
        self._now, self._state = now, state
        assert self._program is not None, "bind() first"
        try:
            return next(self._program)
        except StopIteration:
            return None

    def result(self) -> dict[str, Any]:
        return self._result

    # -- helpers --

    def _board(self) -> dict[str, Any]:
        return next((b for b in self._state.get("boards", []) if b.get("leg_id") == self.leg), {})

    def _joint_reading(self, joint: int | None = None) -> dict[str, Any]:
        joint = self.joint if joint is None else joint
        joints = self._board().get("joints") or []
        return joints[joint - 1] if len(joints) >= joint else {}

    def _count(self) -> int:
        value = self._joint_reading().get(self.feedback)
        if value is None:
            raise ValueError(f"joint {self.key} has no {self.feedback} reading")
        return int(value)

    def _current(self) -> float:
        value = self._joint_reading().get("current_ma")
        return 0.0 if value is None else float(value)

    def _grid(self, duty: float) -> Grid:
        rows = [[0.0, 0.0, 0.0] for _ in range(6)]
        rows[self.leg - 1][self.joint - 1] = duty
        return rows

    def _ask(self, op: int, page: int = 0, field: int = 0, value: int = 0) -> Iterator[Grid]:
        handle = self.ctx.config(self.leg, op, page, field, value)
        while (reply := self.ctx.reply(handle)) is None:
            yield ZERO_GRID
        return reply

    def _zero_for(self, seconds: float) -> Iterator[Grid]:
        t0 = self._now
        while self._now - t0 < seconds:
            yield ZERO_GRID

    def _set_vref(self, vref_mv: int) -> Iterator[Grid]:
        """SET the joint's VREF and wait for the board's STATUS to show it; why not, or None."""
        reply = yield from self._ask(_SET, self.joint, _field("current_vref_mv"), vref_mv)
        if not reply.ok or reply.value != vref_mv:
            return f"SET current_vref_mv {vref_mv} on joint {self.key}: {reply.result_name} (the board has {reply.value})"
        waited_from = self._now
        while not self.ctx.vref_ready(self.leg, self.joint):
            if self._now - waited_from >= VREF_READY_WITHIN_S:
                return f"the board's STATUS didn't show the DAC code for {vref_mv} mV"
            yield ZERO_GRID
        return None

    def _floor(self) -> Iterator[Grid]:
        """The channel's no-drive current: the highest reading over FLOOR_S at zero."""
        t0, readings = self._now, []
        while True:
            readings.append(self._current())
            if self._now - t0 >= FLOOR_S:
                break
            yield ZERO_GRID
        return max(readings)

    def _put_back(self) -> Iterator[Grid]:
        """SET the joint's VREF back to the saved one (decision 4). Not a LOAD: that would replace
        the whole board's config, and with it a homed knee's travel limits. True if the board took
        it; else the result's reason says so."""
        reply = yield from self._ask(_SET, self.joint, _field("current_vref_mv"), self.saved_vref_mv)
        self._result["put_back"] = reply.result_name
        if reply.ok and reply.value == self.saved_vref_mv:
            return True
        self._result["reason"] = (
            f"{self._result.get('reason')}; SET to put the VREF back to {self.saved_vref_mv} mV: "
            f"{reply.result_name} (the board has {reply.value})"
        )
        return False

    def _leg(self, sign: int, threshold: float, target: int | None = None, to_stop: bool = False) -> Iterator[Grid]:
        """Drive one way until an end, a not-an-end at the dwell limit, or *target*; the leg's
        summary. Raises ``RoutineLatch`` past the distance limit. *to_stop*: a + leg whose end can be
        anywhere (a knee's curl, to the leg's own stop), so a + stall is judged as a - leg's is."""
        t0 = self._now
        start = self._count()
        samples: list[tuple[float, int, float]] = []
        anchor_count, anchor_t = start, t0
        left_start = at_start = False
        outcome, end_class, end_ma, still = None, None, None, 0.0
        while True:
            count, current = self._count(), self._current()
            samples.append((self._now, count, current))
            if self.feedback == "pot" and count == 0:
                outcome = "pot reads 0"
                break
            moved = abs(count - start)
            left_start = left_start or moved > self.tol
            if self.span is not None and moved > DISTANCE_LIMIT * self.span:
                raise RoutineLatch(
                    f"distance limit: joint {self.key} went {moved} counts {'+' if sign > 0 else '-'}, past "
                    f"{DISTANCE_LIMIT:.0%} of its expected {self.span}"
                )
            if target is not None and (count - target) * sign >= 0:
                outcome = "to count"
                break
            if abs(count - anchor_count) > self.tol:
                anchor_count, anchor_t = count, self._now
            still = self._now - anchor_t
            if still >= STALL_S:
                window = [i for t, _c, i in samples if t >= self._now - STALL_S]
                end_ma = _median(window)
                end_class = "switch" if end_ma <= threshold else "mechanical"
                joint = self._joint_reading()
                # A lift's leg can sag a count back off the limit each time the board cuts the drive,
                # so a reading may not show it: this close is at it.
                if joint.get("lower") or joint.get("upper") or (self.lift_to is not None and abs(count - self.lift_to) <= self.tol):
                    outcome = AT_LIMIT
                elif not left_start:
                    # Never left its start. On the - leg that may be the joint already at its -
                    # end (at once at a switch's current, after the dwell at a stop's): a
                    # provisional end, which the stroke accepts only if the + leg then moves. A
                    # + leg starts at the - end, so there it is "did not move", but for *to_stop*.
                    if (sign < 0 or to_stop) and (end_class == "switch" or still >= DWELL_S):
                        outcome, at_start = "end", True
                    elif still >= DWELL_S:
                        outcome = "did not move"
                elif sign > 0 and not to_stop and self.span is not None and moved < STUCK_FRACTION * self.span:
                    if still >= DWELL_S:
                        outcome = "stuck"
                else:
                    outcome = "end"
                if outcome is not None:
                    break
            yield self._grid(sign * self.duty)
        end = samples[-1][1]
        leg = {
            "sign": sign,
            "duty": sign * self.duty,
            "outcome": outcome,
            "start": start,
            "end": end,
            "travel": end - start,
            "left_start": left_start,
            "end_class": end_class if outcome == "end" else None,
            "end_ma": None if end_ma is None else round(end_ma, 1),
            "peak_ma": max((i for _t, _c, i in samples), default=None),
            "speed_cps": self._speed(samples),
            "stalled_s": round(still, 3),
            "t0": round(t0, 6),
            "t1": round(self._now, 6),
        }
        if outcome != "end" and end_ma is not None:
            leg["stall_class"] = end_class  # the current class where it stalled, for the record
        if at_start:
            leg["at_start"] = True  # an end only if the + leg then leaves its start
        return leg

    @staticmethod
    def _speed(samples: list[tuple[float, int, float]]) -> float | None:
        """Counts per second between 10% and 90% of the leg's travel, or None if it barely moved."""
        if len(samples) < 3:
            return None
        start, end = samples[0][1], samples[-1][1]
        travel = end - start
        if abs(travel) < 20:
            return None
        lo, hi = start + 0.1 * travel, start + 0.9 * travel
        crossed = lambda level: next((t for t, c, _i in samples if (c - level) * travel >= 0), None)  # noqa: E731
        t_lo, t_hi = crossed(lo), crossed(hi)
        if t_lo is None or t_hi is None or t_hi <= t_lo:
            return None
        return round(0.8 * abs(travel) / (t_hi - t_lo), 1)

    # -- mode: stroke --

    def _limit_not_held(self) -> Iterator[Grid]:
        """Why the board isn't shown to hold the inner limit in this hip's record, or None."""
        record = self.ctx.calibration.joints[(self.leg, self.joint)]
        ends = record.record.get("hip_limits")
        set_them = f"set the hip's limits first (commission {self.leg} {self.joint} --limits)"
        if self.type != HIP_TYPE or not isinstance(ends, Mapping):
            return f"joint {self.key} has no hip's limits on file: {set_them}"
        try:
            lower, _upper = msgs.hip_limits(ends.get("model"), ends.get("pot_lo"), ends.get("pot_hi"))
            fields = record_fields(record)
        except ValueError as exc:
            return f"{exc}: {set_them}"
        want = {
            "feedback_source": COMMISSION_TYPES[HIP_TYPE][1],
            "output_reversed": fields.get("output_reversed"),  # the wrong way round, - would drive it out
            "normalized_limits": 0,
            "lower_limit": lower,
            "travel_limits_enabled": 1,
        }
        for name, value in want.items():
            reply = yield from self._ask(_GET, self.joint, _field(name))
            if not reply.ok or reply.value != value:
                return f"{name} is {reply.value} on the board ({reply.result_name}), not {value}: {set_them}"
        self.lift_to = lower
        return None

    def _stroke(self) -> Iterator[Grid]:
        self._result.update(
            type=self.type, feedback=self.feedback, vref_mv=self.vref_mv, duty=self.duty,
            to_count=self.to_count, minus_only=self.minus_only, span_counts=self.span, reason="setting the VREF",
        )
        lift = self.vref_mv > STROKE_VREF_MAX_MV
        if lift:
            self._result["reason"] = "checking the board's limits"
            why = yield from self._limit_not_held()
            if why:
                self._result.update(reason=why, put_back="not needed (nothing was changed)")
                return
        why = yield from self._set_vref(self.vref_mv)
        if why:
            self._result["reason"] = why
            return (yield from self._put_back())
        self._result["reason"] = "reading the floor"
        floor = yield from self._floor()
        threshold = floor + SWITCH_MARGIN_MA
        self._result.update(floor_ma=round(floor, 1), threshold_ma=round(threshold, 1), reason="driving -")
        legs = []
        self._result["legs"] = legs
        minus = yield from self._leg(-1, threshold)
        legs.append(minus)
        if minus["outcome"] == "end" and not self.minus_only:
            yield from self._zero_for(SETTLE_S)
            self._result["reason"] = "driving +"
            plus = yield from self._leg(1, threshold, self.to_count)
            legs.append(plus)
        yield from self._zero_for(SETTLE_S)
        self._result["final_count"] = self._count()  # after any coast
        ends = [leg for leg in legs if leg["outcome"] == "end"]
        # A provisional - end (at_start) is confirmed only by a + leg that left its start.
        confirmed = not minus.get("at_start") or (
            len(legs) > 1 and legs[1]["left_start"] and abs(legs[1]["travel"]) > self.tol
        )
        if minus["outcome"] != "end":
            self._result.update(reason=f"- leg: {minus['outcome']}")
        elif lift:
            self._result.update(
                reason=f"stalled at {minus['end']} ({minus['end_ma']} mA), not at the board's limit: take the leg as loaded"
            )
        elif self.minus_only and minus.get("at_start"):
            self._result.update(
                reason=f"- leg didn't leave its start ({minus['end_ma']} mA): already at the - end, or not driving"
            )
        elif self.minus_only:
            self._result.update(ok=True, reason="at the - end", low_end=minus["end"], low_class=minus["end_class"])
        else:
            plus = legs[1]
            self._result.update(low_end=minus["end"], low_class=minus["end_class"])
            if not confirmed:
                why = "+ leg: pot reads 0" if plus["outcome"] == "pot reads 0" else "did not move: neither leg left its start"
                self._result.update(reason=why, low_end=None, low_class=None)
            elif plus["outcome"] == "end":
                self._result.update(
                    ok=True, reason="end to end", high_end=plus["end"], high_class=plus["end_class"],
                    travel=plus["end"] - minus["end"],
                )
                if self.to_count is not None:
                    self._result["reason"] = f"reached the + end before count {self.to_count}"
            elif plus["outcome"] == "to count":
                self._result.update(ok=True, reason=f"at count {self.to_count}")
            else:
                self._result.update(reason=f"+ leg: {plus['outcome']}")
        if not confirmed:
            ends = []  # a + leg that ends without travel past the tolerance isn't an end either
        self._result["ends"] = len(ends)
        yield from self._put_back()

    # -- mode: seek --

    def _seek(self) -> Iterator[Grid]:
        ref = self.ref
        assert ref is not None
        self._result.update(type=self.type, feedback=self.feedback, duty=self.duty, ref=ref, steps=[], reason="checking the start")
        start = self._count()
        near = max(self.tol, int(CLEAN_TRAVEL * ref["travel"]))
        if abs(start - ref["high_count"]) > near:
            self._result["reason"] = (
                f"the joint is at count {start}, not at the reference stroke's + end ({ref['high_count']} +-{near}): "
                "stroke it to its + end first (a board reboot also moves the hall count's zero)"
            )
            return
        steps = self._result["steps"]
        for vref in SEEK_VREFS_MV:
            self._result["reason"] = f"step {vref} mV"
            why = yield from self._set_vref(vref)
            if why:
                self._result["reason"] = why
                return (yield from self._put_back())
            floor = yield from self._floor()
            threshold = floor + SWITCH_MARGIN_MA
            minus = yield from self._leg(-1, threshold)
            yield from self._zero_for(SETTLE_S)
            plus = yield from self._leg(1, threshold)
            yield from self._zero_for(SETTLE_S)
            why_not = self._unclean(minus, plus)
            steps.append({
                "vref_mv": vref, "floor_ma": round(floor, 1), "threshold_ma": round(threshold, 1),
                "clean": why_not is None, "why_not": why_not,
                "legs": [minus, plus],
            })
            proposal = self._proposal(steps)
            if proposal is not None:
                self._result.update(ok=True, seek_vref_mv=proposal, reason=f"seek VREF {proposal} mV")
                break
            if vref >= SEEK_VREFS_MV[-2] and why_not is not None:
                break  # no pair can still come by 800 mV
        if not self._result["ok"]:
            self._result.update(
                seek_vref_mv=None,
                reason=f"no two clean steps by {SEEK_VREFS_MV[-2]} mV: stop and ask (the seek VREF would pass {STROKE_VREF_MAX_MV} mV)",
            )
        yield from self._put_back()

    def _unclean(self, minus: dict[str, Any], plus: dict[str, Any]) -> str | None:
        ref = self.ref
        assert ref is not None
        for leg, want in ((minus, ref["low_class"]), (plus, ref["high_class"])):
            side = "-" if leg["sign"] < 0 else "+"
            if leg.get("at_start"):
                return f"{side} leg: did not move"
            if leg["outcome"] != "end":
                return f"{side} leg: {leg['outcome']}"
            if leg["end_class"] != want:
                return f"{side} end {leg['end_class']}, the reference's is {want}"
            off = abs(abs(leg["travel"]) - ref["travel"]) / ref["travel"]
            if off > CLEAN_TRAVEL:
                return f"{side} travel {abs(leg['travel'])}, {off:.1%} off the reference's {ref['travel']}"
        return None

    @staticmethod
    def _proposal(steps: list[dict[str, Any]]) -> int | None:
        """The lowest clean step whose next step is also clean, plus 200 mV, if at most 1000."""
        clean = {s["vref_mv"] for s in steps if s["clean"]}
        for vref in SEEK_VREFS_MV:
            if vref in clean and vref + 100 in clean and vref + SEEK_MARGIN_MV <= STROKE_VREF_MAX_MV:
                return vref + SEEK_MARGIN_MV
        return None


# --- a knee's home (P3b) ---------------------------------------------------------------------

HOME_TYPE = "yh8"  # the knees' actuator, read on its hall count
HIP_POT_MIN = 10  # a hip's pot under this can't be told from a broken wire
HIP_OUT_MAX_MM = 80  # the knee's whole stroke is clear with the hip at most this far above fully in
HIP_MOVED_MM = 5  # a hip this far from where it started has moved
HOME_MOVED_COUNTS = 150  # a curl shorter than this backs off this far and curls again
HOME_SHORT_COUNTS = 80  # a curl over this short of an earlier one met something
LIMIT_INSET_COUNTS = 50  # the board's travel limits sit this far inside each end


class _Refused(Exception):
    """A home's or a press's refusal, raised wherever it is found: the program catches it in the same
    tick, so that tick already sends zero."""


class Home(Stroke):
    """A knee's home (P3b): its raw hall count at the curl end, where + duty curls it (the count
    rises) against the leg's own stop, which holds the current up; its uncurl end is the actuator's
    switch. ``leg``; ``stroke`` (default false) also measures the travel between the two ends;
    ``vref_mv`` (1..1000) makes it a speed run, below. The joint must be commissioned as a YH8,
    whose recorded seek pair gives the VREF and the duty.

    - **Start.** The hip must have its ends on file (``commission``'s limits phase), its pot must read at
      least 10 and at most 80 mm above fully in, and any travel or range on file must be usable. A refusal
      here changes nothing (``changed`` false), so a home held stays held. Then the home is dropped,
      and only then the board's travel limits go off, so any end from here on leaves the knee not
      homed.
    - **Curl** at the seek pair to a mechanical end. A switch end is refused: the actuator ran out
      before the leg's stop, or it isn't driving. A curl that moved under 150 counts backs off 150
      and curls again, so every home follows real movement.
    - **With ``stroke``,** uncurl to the switch and curl again: the second curl's end is the home,
      and the travel, 1479..1638 counts both ways, is this run's.
    - **Refused as short:** a curl over 80 counts short of the run's curl before it, or of the last
      home accepted since the board booted. A deeper one is fine. The last home outlives the drop:
      it is ``ctx.knee_home`` at the start, else the ``last_home`` in the previous routine's result
      when that was a home of this leg on the same ``reboots`` count, and every result carries it.
    - **The hip** must stay in range and move less than 5 mm from its start on every tick that drives,
      both in mm between its own two ends, and once more before the home is accepted. The tick that sees otherwise sends zero.
    - **At the end** the VREF goes back, then with a travel (this run's, else the one on file) the
      board's limits go on, 50 counts inside each end. A ``curl_range`` on file (P3b2: a knee that
      can't make its travel) puts them on without a travel, and moves the lower one in: it is never
      further than that range from the home. With neither they stay off (``limits`` null). Setting the
      home is the last thing it does, so a homed knee with a travel or a range has its limits on.
    - **A speed run** (``vref_mv``) curls, and strokes if asked, at that VREF. A harder curl ends
      deeper, so it checks no last home and no travel band, sets no home, reports no travel and
      leaves the limits off.

    A refusal is the routine's planned end with ``ok`` false. Past the start it sends zero for the
    settle time, puts the VREF back and leaves the limits off.
    """

    name = "home"
    max_limit_s = 300.0

    def __init__(self, args: Mapping[str, Any]) -> None:
        unknown = set(args) - {"leg", "stroke", "vref_mv"}
        if unknown:
            raise ValueError(f"unknown argument(s) {sorted(unknown)}")
        Routine.__init__(self, args)  # not Stroke's: that checks a stroke's arguments
        self.leg = _int_arg(args, "leg", ids.LEG_IDS)
        self.joint = ids.JOINT_K
        self.key = calfile.joint_key(self.leg, self.joint)
        self.stroke = args.get("stroke", False)
        if not isinstance(self.stroke, bool):
            raise ValueError(f"stroke must be true or false, got {self.stroke!r}")
        self.speed_only = "vref_mv" in args
        if self.speed_only:
            self.vref_mv = _int_arg(args, "vref_mv", range(1, STROKE_VREF_MAX_MV + 1))
        self.span = msgs.CURL_TRAVEL_MAX  # a leg past 110% of it latches
        self._result: dict[str, Any] = {
            "ok": False, "reason": "not run", "joint": self.key, "stroke": self.stroke, "speed_only": self.speed_only,
            "changed": False, "legs": [], "home": None, "travel": None, "range": None, "limits": None,
            "limits_reason": "not turned off",
        }
        self._now = 0.0
        self._state: dict[str, Any] = {}
        self._hip_start = 0
        self._hip_ends = (0, 0)  # its own pot counts fully in and fully out, from its record

    def bind(self, ctx: RoutineContext) -> None:
        super().bind(ctx)
        if self.type != HOME_TYPE:
            raise ValueError(f"joint {self.key}'s record has type {self.type!r}: only a {HOME_TYPE} knee is homed")
        pair = ctx.calibration.doc.get("types", {}).get(HOME_TYPE) or {}
        vref, duty = pair.get("seek_vref_mv"), pair.get("seek_duty")
        if isinstance(vref, bool) or not isinstance(vref, int) or not 1 <= vref <= STROKE_VREF_MAX_MV:
            raise ValueError(f"types[{HOME_TYPE!r}].seek_vref_mv must be an integer 1..{STROKE_VREF_MAX_MV}, got {vref!r}")
        if isinstance(duty, bool) or not isinstance(duty, (int, float)) or not 0.0 < duty <= 1.0:
            raise ValueError(f"types[{HOME_TYPE!r}].seek_duty must be a number above 0 and at most 1.0, got {duty!r}")
        if not self.speed_only:
            self.vref_mv = vref
        self.duty = float(duty)
        previous = ctx.previous or {}
        before = (previous.get("result") or {}) if previous.get("name") == self.name else {}
        if (previous.get("args") or {}).get("leg") != self.leg:
            before = {}
        # Carried from here, so a run that is stopped before its first tick doesn't lose it.
        self._result.update(
            vref_mv=self.vref_mv, saved_vref_mv=self.saved_vref_mv, duty=self.duty,
            last_home=before.get("last_home"), reboots=before.get("reboots"),
        )

    def _start(self) -> Iterator[Grid]:
        return self._home()

    def _grid(self, duty: float) -> Grid:
        self._check_hip()
        return super()._grid(duty)

    # The same SETs, each reply checked, as a commissioning's.
    _set_fields = Commission._set_fields

    # -- the checks (each raises _Refused) --

    def _read_hip_ends(self) -> None:
        """The hip's own ends, from its record: what ``_check_hip`` measures it by."""
        hip = calfile.joint_key(self.leg, ids.JOINT_H)
        record = self.ctx.calibration.joints.get((self.leg, ids.JOINT_H))
        ends = None if record is None else record.record.get("hip_limits")
        set_them = f"set the hip's limits first (commission {self.leg} {ids.JOINT_H} --limits)"
        if not isinstance(ends, Mapping):
            raise _Refused(f"the hip ({hip}) has no ends on file, so how far out it is isn't known: {set_them}")
        try:
            msgs.hip_limits(ends.get("model"), ends.get("pot_lo"), ends.get("pot_hi"))
        except ValueError as exc:
            raise _Refused(f"the hip's ends in the calibration file ({hip}) aren't usable: {exc}. {set_them}") from None
        self._hip_ends = (ends["pot_lo"], ends["pot_hi"])

    def _check_hip(self) -> None:
        pot = self._joint_reading(ids.JOINT_H).get("pot")
        hip = calfile.joint_key(self.leg, ids.JOINT_H)
        fully_in, fully_out = self._hip_ends
        travel = fully_out - fully_in
        if pot is None or pot < HIP_POT_MIN or (pot - fully_in) * msgs.HIP_STROKE_MM > HIP_OUT_MAX_MM * travel:
            out = "" if pot is None else f" ({(pot - fully_in) * msgs.HIP_STROKE_MM / travel:.1f} mm above fully in)"
            raise _Refused(
                f"the hip's pot ({hip}) reads {pot}{out}: the knee's stroke is clear only from {HIP_POT_MIN} counts to "
                f"{HIP_OUT_MAX_MM} mm above fully in"
            )
        if abs(pot - self._hip_start) * msgs.HIP_STROKE_MM >= HIP_MOVED_MM * travel:
            raise _Refused(f"the hip ({hip}) moved: its pot reads {pot}, and read {self._hip_start} at the start")

    def _check_last_home(self, end: int) -> None:
        last = self._result["last_home"]
        if self.speed_only or last is None or end >= last - HOME_SHORT_COUNTS:
            return
        raise _Refused(
            f"the curl ended at {end}, {last - end} counts short of the last home ({last}): look at what is in the "
            "leg's way first. If the earlier home was the wrong one, reset the board (or restart the HAL) and run "
            "home --stroke to start over"
        )

    def _travel(self, curl: Mapping[str, Any], uncurl: Mapping[str, Any]) -> int | None:
        """The counts between a curl's end and an uncurl's, inside the band; None on a speed run."""
        if self.speed_only:
            return None
        travel = curl["end"] - uncurl["end"]
        if not msgs.curl_travel_ok(travel):
            raise _Refused(
                f"the travel is {travel} counts ({uncurl['end']} to {curl['end']}), not {msgs.CURL_TRAVEL_MIN}.."
                f"{msgs.CURL_TRAVEL_MAX}: something is in the way, or this actuator's stroke isn't what was measured"
            )
        return travel

    def _recorded_travel(self) -> int | None:
        """The travel in the knee's calibration record, or None if it has none."""
        record = self.ctx.calibration.joints[(self.leg, self.joint)].record
        if "curl_stroke" not in record:
            return None
        stroke = record["curl_stroke"]
        travel = stroke.get("travel") if isinstance(stroke, Mapping) else None
        if not msgs.curl_travel_ok(travel):
            raise _Refused(
                f"joint {self.key}'s curl_stroke in the calibration file has travel {travel!r}, not an integer "
                f"{msgs.CURL_TRAVEL_MIN}..{msgs.CURL_TRAVEL_MAX}: run home --stroke and record it again"
            )
        return travel

    def _recorded_range(self) -> int | None:
        """The range the knee's calibration record restricts it to, or None if it has none."""
        record = self.ctx.calibration.joints[(self.leg, self.joint)].record
        if "curl_range" not in record:
            return None
        found = record["curl_range"]
        counts = found.get("counts") if isinstance(found, Mapping) else None
        if not msgs.curl_range_ok(counts):
            raise _Refused(
                f"joint {self.key}'s curl_range in the calibration file has counts {counts!r}, not an integer "
                f"{msgs.CURL_RANGE_MIN}..{msgs.CURL_RANGE_MAX}: record the range again"
            )
        return counts

    # -- the legs --

    def _drive(self, sign: int, threshold: float, **how: Any) -> Iterator[Grid]:
        """One leg, kept in the result, then zero for the settle time."""
        self._result["reason"] = "curling" if sign > 0 else "uncurling"
        leg = yield from self._leg(sign, threshold, **how)
        self._result["legs"].append(leg)
        yield from self._zero_for(SETTLE_S)
        return leg

    def _curl(self, threshold: float, before: int | None = None) -> Iterator[Grid]:
        """Curl to the leg's stop; *before* is where this run's curl before it ended."""
        curl = yield from self._drive(1, threshold, to_stop=True)
        if curl["outcome"] != "end":
            raise _Refused(f"the curl stalled at {curl['end']}: {curl['outcome']}")
        if curl["end_class"] != "mechanical":
            raise _Refused(
                f"the curl ended at {curl['end']} with the current gone ({curl['end_ma']} mA), as at a switch: the "
                "actuator ran out before the leg's stop, or it isn't driving (a fuse, a plug, its VREF)"
            )
        if before is not None and curl["end"] < before - HOME_SHORT_COUNTS:
            raise _Refused(
                f"the second curl ended at {curl['end']}, {before - curl['end']} counts short of the first ({before}): "
                "look at what is in the leg's way"
            )
        return curl

    # -- the run --

    def _limits_off(self) -> Iterator[Grid]:
        """Turn the board's travel limits off. Until its answer comes, whether they are isn't known."""
        self._result["limits_reason"] = "not known: the run ended while they were being turned off"
        why = yield from self._set_fields({"travel_limits_enabled": 0})
        if why:
            self._result["limits_reason"] = "not known: the board refused to turn them off"
            raise _Refused(why)
        self._result["limits_reason"] = "off"

    def _threshold(self) -> Iterator[Grid]:
        """Read the channel's floor: the current at or under which an end is a switch."""
        self._result["reason"] = "reading the floor"
        floor = yield from self._floor()
        threshold = floor + SWITCH_MARGIN_MA
        self._result.update(floor_ma=round(floor, 1), threshold_ma=round(threshold, 1))
        return threshold

    def _curl_end(self) -> Iterator[Grid]:
        """From the limits going off to the last check: the home's count and this run's travel."""
        yield from self._limits_off()
        why = yield from self._set_vref(self.vref_mv)
        if why:
            raise _Refused(why)
        threshold = yield from self._threshold()
        curl = yield from self._curl(threshold)
        if curl["travel"] < HOME_MOVED_COUNTS:
            target = curl["end"] - HOME_MOVED_COUNTS
            back = yield from self._drive(-1, threshold, target=target)
            if back["outcome"] != "to count":
                raise _Refused(f"the back-off from {curl['end']} stalled at {back['end']}, short of {target}")
            curl = yield from self._curl(threshold, curl["end"])
        self._check_last_home(curl["end"])
        travel = None
        if self.stroke:
            uncurl = yield from self._drive(-1, threshold)
            if uncurl["outcome"] != "end" or uncurl["end_class"] != "switch" or uncurl.get("at_start"):
                raise _Refused(
                    f"the uncurl stalled at {uncurl['end']} ({uncurl['end_ma']} mA) without reaching the actuator's switch"
                )
            self._travel(curl, uncurl)
            curl = yield from self._curl(threshold, curl["end"])
            travel = self._travel(curl, uncurl)
            self._check_last_home(curl["end"])
        self._check_hip()
        return curl["end"], travel

    def _home(self) -> Iterator[Grid]:
        result = self._result
        reboots = int(self._board().get("reboots") or 0)
        last = self.ctx.knee_home(self.leg)
        if last is None and result["reboots"] == reboots:
            last = result["last_home"]
        self._hip_start = self._joint_reading(ids.JOINT_H).get("pot")
        result.update(last_home=last, reboots=reboots, hip_pot=self._hip_start)
        try:
            self._read_hip_ends()
            self._check_hip()
            on_file = None if self.stroke or self.speed_only else self._recorded_travel()
            counts = None if self.speed_only else self._recorded_range()
        except _Refused as exc:
            result["reason"] = str(exc)
            return
        result["changed"] = True
        self.ctx.drop_knee_home(self.leg, "homing again")
        refused = False
        try:
            home, travel = yield from self._curl_end()
            result["reason"] = "putting the VREF back"
        except _Refused as exc:
            refused = True
            result["reason"] = str(exc)
            yield from self._zero_for(SETTLE_S)
        put_back = yield from self._put_back()
        if refused or not put_back:
            return
        if self.speed_only:
            result.update(ok=True, reason="a speed run: no home set", limits_reason="a speed run leaves them off")
            return
        limits, span = None, travel if travel is not None else on_file
        lowers = ([] if span is None else [home - span + LIMIT_INSET_COUNTS]) + ([] if counts is None else [home - counts])
        if not lowers:
            result["limits_reason"] = "no travel is recorded for this knee (home --stroke measures it)"
        else:
            limits = [max(lowers), home - LIMIT_INSET_COUNTS]
            result["reason"] = "setting the board's limits"
            why = yield from self._set_limits(*limits)
            if why:
                result["reason"] = why
                return
            result["limits_reason"] = None
        self.ctx.set_knee_home(self.leg, home)
        result.update(ok=True, reason=f"homed at {home}", home=home, last_home=home, travel=travel, limits=limits, range=counts)

    def _set_limits(self, lower: int, upper: int) -> Iterator[Grid]:
        """SET the board's limits and turn them on; why not, or None. The board refuses a SET that
        leaves lower at or above upper, so the first of the two is the one that can't."""
        reply = yield from self._ask(_GET, self.joint, _field("upper_limit"))
        if not reply.ok:
            return f"GET upper_limit on joint {self.key}: {reply.result_name}"
        pair = [("lower_limit", lower), ("upper_limit", upper)]
        if reply.value <= lower:  # the old pair is wholly under the new one: upper first
            pair.reverse()
        self._result["limits_reason"] = "not known: the run ended while they were being set"
        why = yield from self._set_fields(dict([*pair, ("travel_limits_enabled", 1)]))
        if why:  # a SET can take and still answer an error, so they are turned off again
            still = yield from self._set_fields({"travel_limits_enabled": 0})
            self._result["limits_reason"] = "not known: the board refused the SETs" if still else "off"
        return why


# --- the current test: one push (P3b) --------------------------------------------------------

PRESS_VREF_MAX_MV = 3000  # the ceiling Nick set for the knee
PUSH_DUTY = 1.0  # the push's and the back-off's
PUSH_S = 1.0  # a push drives no longer than this, nor does a back-off above STROKE_VREF_MAX_MV
SLOW_BACK_OFF_S = 5.0  # a back-off at or under it (a home drives there for longer): 2.5 s at 400 mV on a dragging knee
PUSH_WINDOW_S = 0.3  # a push's current is the median over its last this long
PUSH_GIVE_COUNTS = 200  # over this far past the home, the leg is giving
CURL_PAST_COUNTS = 100  # a push's own curl over this far past the home: the home was short
BACK_OFF_COUNTS = 150  # a knee this far under its home has let the load go
PRESS_REST_S = 15.0  # at least this long between presses of a leg
TICK_S = 0.020  # the bus owner's tick


class Press(Home):
    """One push of the current test (P3b): curl a homed knee to the leg's own stop, push at duty 1.0
    for 1 s at ``vref_mv`` (1..3000), then back off. The actuator is a screw, so it holds a push's
    load after the motor stops, power off included: a push that isn't backed off leaves the leg
    loaded. ``leg``, ``vref_mv``, and ``release`` (default false) for the back-off alone.

    - **A push is refused at its start,** with nothing changed, when the routine before it was a press
      of this leg that wasn't backed off, or a press of this leg that ended under 15 s ago; when the
      knee isn't homed; and when the hip has no ends on file or is outside a home's range.
    - **The curl** is a home's, at the seek pair with the board's limits off. It never moves the home:
      over 80 counts short of it, over 100 past it, or an end as at a switch, is refused.
    - **The push** stops in the tick that sees the count over 200 past the home, or the hip out of
      range or moved 5 mm. Then it backs off, puts back what it changed, and latches.
      Its current is the median over its last 0.3 s; at or under the switch threshold, the actuator's
      own end switch cut it (``end_class`` "switch").
    - **The back-off** drives - at the push's own VREF and duty 1.0 until the count is 150 under where
      the push ended and 150 under the home: the home is itself pressed, and a push can end past it. It
      goes 150 at a time, each for at most 1 s, or 5 s at a VREF of 1000 or less, where a dragging knee
      is slow. The hip isn't watched: letting the load go may move it. Short of that it latches there,
      with the VREF as it is, so the joint stays masked to the sticks.
    - **At the end** the VREF goes back, and the board's limits go on again if they were on. The home
      is kept.
    - **A release** needs no home and leaves the limits off. Nothing about the hip stops it, neither its
      pot nor having no ends on file: it is the only way out for a loaded leg. With no home (a board reset, a HAL restart) it can only show 150
      counts of movement, not that the knee is under its stop.

    ``backed_off`` in the result is what the tool and the next press go by, so it holds at every tick:
    false from before the push first drives until the count has shown that, then true. A release,
    and a push refused because the leg is loaded, start with it false; any other push with null.
    ``pushed`` says whether this run's push drove.
    """

    name = "press"
    max_limit_s = 60.0

    def __init__(self, args: Mapping[str, Any]) -> None:
        unknown = set(args) - {"leg", "vref_mv", "release"}
        if unknown:
            raise ValueError(f"unknown argument(s) {sorted(unknown)}")
        Routine.__init__(self, args)  # not Home's: that checks a home's arguments
        self.leg = _int_arg(args, "leg", ids.LEG_IDS)
        self.joint = ids.JOINT_K
        self.key = calfile.joint_key(self.leg, self.joint)
        self.push_mv = _int_arg(args, "vref_mv", range(1, PRESS_VREF_MAX_MV + 1))
        self.release = args.get("release", False)
        if not isinstance(self.release, bool):
            raise ValueError(f"release must be true or false, got {self.release!r}")
        self.speed_only = False  # the curl is at the seek pair
        self.span = msgs.CURL_TRAVEL_MAX  # a curl past 110% of it latches
        self._before: Mapping[str, Any] = {}
        self._result: dict[str, Any] = {
            "ok": False, "reason": "not run", "joint": self.key, "release": self.release, "changed": False,
            "home": None, "legs": [], "pushed": False, "push": None, "back_off": None, "backed_off": None,
            "limits_were_on": None, "limits_reason": "not turned off",
        }
        self._now = 0.0
        self._state: dict[str, Any] = {}
        self._hip_start = 0
        self._hip_ends = (0, 0)  # its own pot counts fully in and fully out, from its record

    def bind(self, ctx: RoutineContext) -> None:
        super().bind(ctx)
        previous = ctx.previous or {}
        if previous.get("name") == self.name and (previous.get("args") or {}).get("leg") == self.leg:
            self._before = previous
        for key in ("duty", "last_home", "reboots"):  # a home's
            self._result.pop(key)
        self._result.update(vref_mv=self.push_mv, seek_vref_mv=self.vref_mv, seek_duty=self.duty)
        if self.release or self._left_loaded():
            self._result["backed_off"] = False

    def _start(self) -> Iterator[Grid]:
        return self._press()

    def _left_loaded(self) -> bool:
        """Whether the press of this leg just before this one wasn't backed off."""
        return bool(self._before) and (self._before.get("result") or {}).get("backed_off", False) is False

    def _check_start(self) -> None:
        if not self.release:
            if self._left_loaded():
                raise _Refused(f"the last press of leg {self.leg} wasn't backed off: run press {self.leg} --release first")
            age = self._before.get("ended_age_s", math.inf)
            if age < PRESS_REST_S:
                raise _Refused(f"the last press of leg {self.leg} ended {age:.1f} s ago: wait {PRESS_REST_S:g} s between them")
            if self._result["home"] is None:
                raise _Refused(f"the knee ({self.key}) isn't homed this boot: run home {self.leg} first")
            self._read_hip_ends()
            self._check_hip()

    # -- the legs --

    def _full(self, sign: int, done: Callable[[], bool], limit_s: float = PUSH_S) -> Iterator[Grid]:
        """Drive at duty 1.0 until *done* or, counted from this tick, *limit_s*; what each driven tick
        led to, as (time, count, current). The caller's next yield is the zero that ends it."""
        t0, samples = self._now, []
        # The last drive sent still runs until the next tick, so that one has to fit too.
        while not done() and self._now + TICK_S <= t0 + limit_s + 1e-6:
            yield Stroke._grid(self, sign * PUSH_DUTY)  # not Home's: its hip check would skip the back-off
            samples.append((self._now, self._count(), self._current()))
        return t0, samples

    def _push(self, threshold: float) -> Iterator[Grid]:
        """Push at the stop; why it was cut short, or None."""
        home, why = self._result["home"], None

        def giving() -> bool:
            nonlocal why
            past = self._count() - home
            if past > PUSH_GIVE_COUNTS:
                why = f"the knee went {past} counts past its home ({home}), over {PUSH_GIVE_COUNTS}: the leg is giving"
            else:
                try:
                    self._check_hip()
                except _Refused as exc:
                    why = str(exc)
            return why is not None

        self._check_hip()  # moved before the push: a refusal, with nothing to back off
        self._result.update(reason="pushing", pushed=True, backed_off=False)
        t0, samples = yield from self._full(1, giving)
        window = [ma for t, _count, ma in samples if t >= self._now - PUSH_WINDOW_S - 1e-6]
        current = _median(window)
        self._result["push"] = {
            "current_ma": current, "low_ma": min(window, default=None), "high_ma": max(window, default=None),
            "end_class": None if current is None else "switch" if current <= threshold else "mechanical",
            "end_count": self._count(), "past_home": max((c for _t, c, _ma in samples), default=self._count()) - home,
            "cut_short": why, "t0": round(t0, 6), "t1": round(self._now, 6),
        }
        return why

    def _back_off(self) -> Iterator[Grid]:
        """Drive - until the count is BACK_OFF_COUNTS under both where it starts and the home, if there is
        one. In drives of BACK_OFF_COUNTS, each with its own time limit; latches when one falls short."""
        start, home, t0 = self._count(), self._result["home"], self._now
        target = (start if home is None else min(start, home)) - BACK_OFF_COUNTS
        limit_s = SLOW_BACK_OFF_S if self.push_mv <= STROKE_VREF_MAX_MV else PUSH_S
        while True:
            goal = max(target, self._count() - BACK_OFF_COUNTS)
            began, _samples = yield from self._full(-1, lambda: self._count() <= goal, limit_s)
            end = self._count()
            if end <= target or end > goal:
                break
            yield from self._zero_for(SETTLE_S)
        self._result["back_off"] = {
            "start": start, "end": end, "counts": start - end, "t0": round(t0, 6), "t1": round(self._now, 6),
        }
        if end > target:
            self._result["reason"] += (
                f": the count shows {start - end} of {start - target}, the last drive {self._now - began:.2f} s at {self.push_mv} mV. "
                "The leg may still be loaded"
            )
            raise RoutineLatch(self._result["reason"])
        self._result["backed_off"] = True
        yield from self._zero_for(SETTLE_S)

    # -- the run --

    def _curl_and_push(self) -> Iterator[Grid]:
        """From the limits going off to the back-off; why the push was cut short, or None."""
        home = self._result["home"]
        yield from self._limits_off()
        why = yield from self._set_vref(self.vref_mv)
        if why:
            raise _Refused(why)
        threshold = yield from self._threshold()
        end = (yield from self._curl(threshold))["end"]
        if not -HOME_SHORT_COUNTS <= end - home <= CURL_PAST_COUNTS:
            raise _Refused(
                f"the curl ended at {end}, {abs(end - home)} counts {'short of' if end < home else 'past'} the home ({home}): "
                f"look at what is in the leg's way, then run home {self.leg}"
            )
        why = yield from self._set_vref(self.push_mv)
        if why:
            raise _Refused(why)
        cut = yield from self._push(threshold)
        yield from self._zero_for(SETTLE_S)
        self._result["reason"] = "backing off" if cut is None else f"the push was stopped: {cut}; backing off"
        yield from self._back_off()
        return cut

    def _let_go(self) -> Iterator[Grid]:
        """A release: the back-off alone, from where the knee is."""
        yield from self._limits_off()
        why = yield from self._set_vref(self.push_mv)
        if why:
            raise _Refused(why)
        self._result["reason"] = "backing off"
        yield from self._back_off()

    def _press(self) -> Iterator[Grid]:
        result = self._result
        self._hip_start = self._joint_reading(ids.JOINT_H).get("pot")
        result.update(home=self.ctx.knee_home(self.leg), hip_pot=self._hip_start)
        try:
            self._check_start()
        except _Refused as exc:
            result["reason"] = str(exc)
            return
        limits = yield from self._ask(_GET, self.joint, _field("travel_limits_enabled"))
        if not limits.ok:
            result["reason"] = f"GET travel_limits_enabled on joint {self.key}: {limits.result_name}"
            return
        result.update(changed=True, limits_were_on=bool(limits.value))
        cut, refused = None, False
        try:
            cut = yield from (self._let_go() if self.release else self._curl_and_push())
            result["reason"] = (
                f"the push was stopped: {cut}; it was backed off" if cut
                else f"backed off {result['back_off']['counts']} counts at {self.push_mv} mV" if self.release
                else f"pushed at {self.push_mv} mV and backed off"
            )
        except _Refused as exc:
            refused = True
            result["reason"] = str(exc)
            yield from self._zero_for(SETTLE_S)
        good = yield from self._put_back()
        if result["limits_were_on"] and not self.release:
            good = (yield from self._limits_on()) and good
        if cut:
            raise RoutineLatch(result["reason"])
        result["ok"] = good and not refused

    def _limits_on(self) -> Iterator[Grid]:
        """Turn the board's limits on again, as they still are in its RAM. True if it took it; else
        the result's reason says so."""
        self._result["limits_reason"] = "not known: the run ended while they were being turned on again"
        why = yield from self._set_fields({"travel_limits_enabled": 1})
        if why:
            self._result["limits_reason"] = "not known: the board refused to turn them on again"
            self._result["reason"] += f"; {why}"
            return False
        self._result["limits_reason"] = None
        return True


# Every routine the bus owner knows, by name. Starting one also needs its name on the
# allow-list (``KRABBY_ALLOWED_ROUTINES``), which is empty by default.
REGISTRY: dict[str, type[Routine]] = {
    ZeroHold.name: ZeroHold, Commission.name: Commission, Stroke.name: Stroke, Home.name: Home,
    Press.name: Press,
}
