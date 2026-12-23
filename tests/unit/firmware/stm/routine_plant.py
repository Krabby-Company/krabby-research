"""P3a's routines on a fake clock: the real ``Stroke`` ticked every 20 ms against the desk rig's
joint models (``JointModel``, A9), with no rig, bus, firmware or wall clock.

- ``FakeCtx``: a ``RoutineContext`` whose VREF readiness, previous routine, knee homes and file the
  test sets, over a board whose config answers as the firmware core's does (``core/config.c``): SET
  and GET act on the joints' fields in RAM (a SET that leaves the lower limit at or above the
  upper is refused), SAVE copies RAM to flash, LOAD copies flash to RAM
  (``NO_SAVED_CONFIG``, RAM untouched, when the flash holds none) and DEFAULTS resets its page's
  RAM, or every page's for ``CONFIG_PAGE_ALL`` (the node page isn't modelled). Only
  the fields a routine sets are modelled; the rest read 0. It records every config request.
- ``PlantCtx``: a ``FakeCtx`` over joint models, each driven at its joint's VREF in RAM.
- ``drive``: ticks a routine as the bus owner does, steps each joint with the duty the routine
  sent and the VREF its board would apply (through the board's DAC code), and gives the routine
  the joints' readings as TELEMETRY would, refreshed every 50 ms. A stall's 0.3 s and a dwell's
  1 s mean what they mean on the rig. A ``RoutineLatch`` propagates: the bus owner's latch (no
  put-back, the joint masked) is the rig's to test.
- ``Hal``: the HAL as the tool's link sees it. The tool's requests go to the HAL's own commanders
  over a stand-in bus owner, whose calibration is a real ``CalibrationStore``. Each routine is
  driven on the plant and kept by run number, as the bus owner keeps it, and its record is
  written to that store. Patch the tool's ``run_routine`` with ``Hal.run_routine``. With a
  *log_root* it has a real ``RunLog`` there, holding each routine's start and end as the bus
  owner logs them; ``clock`` is its fake time, which the routines and ``wait`` move on.
"""

from __future__ import annotations

import copy
import itertools
import os
import queue
from typing import Any

from firmware.sim.desk_rig import JointModel, vref_mv_from_dac_code
from firmware.stm import calibration_file as calfile
from firmware.stm import control_msgs as msgs
from firmware.stm import ids
from firmware.stm.control_link import Commanders
from firmware.stm.mcu_can import ConfigReply
from firmware.stm.routines import REGISTRY, RoutineLatch
from firmware.stm.run_log import open_run_log

TICK_S = 0.02  # the bus owner ticks a routine at 50 Hz
TELEMETRY_TICKS = (2, 5)  # a reading every 2.5 ticks: a board's TELEMETRY comes every 50 ms
SAVED_VREF_MV = 100  # the board's default, the VREF the test files' records save
VREF_FIELD = ids.config_field_index(1, "current_vref_mv")
LOWER_FIELD, UPPER_FIELD = (ids.config_field_index(1, f"{side}_limit") for side in ("lower", "upper"))


def default_joint() -> dict[int, int]:
    """A joint's fields as DEFAULTS sets them, of those a routine sets: VREF 100 mV, the upper limit
    4095, and the lower limit, feedback source, reversal and travel limits 0."""
    return {VREF_FIELD: SAVED_VREF_MV, UPPER_FIELD: 4095}


def empty_doc() -> dict[str, Any]:
    return {"schema": calfile.SCHEMA, "joints": {}, "types": {}, "units": {}}


class FakeCtx:
    """A ``RoutineContext`` whose VREF readiness, previous routine and file the test sets, over
    board 1's config: ``ram`` and ``flash`` (joint -> field -> value; ``flash`` None when the
    board holds no saved config). It records every config request; a SET of field *set_fails*
    fails, and ``alter_next_save`` = (joint, field, value) makes the next SAVE store that value."""

    def __init__(self, *, previous=None, doc=None, state="ok", set_fails=None, vref_ready=True) -> None:
        self.boards = {1: object()}
        self.owner = "tool-1"
        self.previous = previous
        doc = empty_doc() if doc is None else doc
        self.calibration = calfile.check(doc)
        self.calibration_state = state
        self.requests: list[tuple[int, int, int, int]] = []
        self._replies: dict[int, ConfigReply] = {}
        self.set_fails = set_fails
        self.ready = vref_ready
        self.writes: list[Any] = []
        self.ram = {j: default_joint() for j in ids.JOINT_IDS}
        self.flash: dict[int, dict[int, int]] | None = copy.deepcopy(self.ram)
        self.alter_next_save: tuple[int, int, int] | None = None
        self.homes: dict[int, int] = {}

    def knee_home(self, leg_id):
        return self.homes.get(leg_id)

    def set_knee_home(self, leg_id, count):
        self.homes[leg_id] = count

    def drop_knee_home(self, leg_id, why):
        self.homes.pop(leg_id, None)

    def config(self, leg_id, op, page=0, field=0, value=0):
        self.requests.append((op, page, field, value))
        result, out = ids.CONFIG_RESULT_OK, value
        if op == ids.CONFIG_OP_SET:
            if field == self.set_fails:
                result = next(c for c in ids.CONFIG_RESULT_NAMES if c != ids.CONFIG_RESULT_OK)
            else:
                joint = {**self.ram[page], field: value}
                if joint.get(LOWER_FIELD, 0) >= joint.get(UPPER_FIELD, 0):
                    result, out = ids.CONFIG_RESULT_RANGE_MODE, self.ram[page].get(field, 0)
                else:
                    self.ram[page] = joint
        elif op == ids.CONFIG_OP_GET:
            out = self.ram[page].get(field, 0)
        elif op == ids.CONFIG_OP_SAVE:
            self.flash = copy.deepcopy(self.ram)
            if self.alter_next_save is not None:
                joint, altered, to = self.alter_next_save
                self.flash[joint][altered] = to
                self.alter_next_save = None
        elif op == ids.CONFIG_OP_LOAD:
            if self.flash is None:
                result = ids.CONFIG_RESULT_NO_SAVED_CONFIG
            else:
                self.ram = copy.deepcopy(self.flash)
        elif op == ids.CONFIG_OP_DEFAULTS:
            for joint in ids.JOINT_IDS if page == ids.CONFIG_PAGE_ALL else (page,) if page in ids.JOINT_IDS else ():
                self.ram[joint] = default_joint()
        self._replies[len(self.requests)] = ConfigReply(0, op, page, field, result, out)
        return len(self.requests)

    def reply(self, handle):
        return self._replies[handle]

    def vref_ready(self, leg_id, joint_id):
        return self.ready

    def write_calibration(self, changes, what):
        self.writes.append(changes)
        raise AssertionError("no record write expected")


class PlantCtx(FakeCtx):
    """A ``FakeCtx`` over *joints* (joint models by joint id, on board 1), each at its VREF in RAM."""

    def __init__(self, joints: dict[int, JointModel], **kw: Any) -> None:
        super().__init__(**kw)
        self.joints = joints
        self.reboots = 0
        self.now = 0.0  # the fake time of the routine's last tick, from its start

    @property
    def vref_mv(self) -> dict[int, int]:
        """Each joint's VREF in RAM: the one its board applies."""
        return {joint: self.ram[joint][VREF_FIELD] for joint in self.joints}

    def readings(self) -> dict[str, Any]:
        """Board 1 as the state's ``boards`` gives it to a routine: its joints (at no travel limit,
        unless the model says so), and NO_CONFIG while it holds no saved config."""
        joints: list[dict[str, Any]] = [{}, {}, {}]
        for joint, model in self.joints.items():
            joints[joint - 1] = {
                "pot": model.pot, "hall": model.hall, "current_ma": model.current_ma,
                "lower": getattr(model, "lower", False), "upper": getattr(model, "upper", False),
            }
        flags = {"NO_CONFIG": self.flash is None}
        return {"boards": [{"leg_id": 1, "reboots": self.reboots, "node_flags": flags, "joints": joints}]}


def drive(routine: Any, ctx: PlantCtx, limit_s: float = 120.0) -> Any:
    """Bind *routine* to *ctx* and tick it every 20 ms of fake time until it ends: its result.
    A ``RoutineLatch`` propagates; a routine still running at *limit_s* fails the test."""
    routine.bind(ctx)
    per, every = TELEMETRY_TICKS
    tick, state = 0, ctx.readings()
    while (now := tick * TICK_S) < limit_s:
        if tick and tick * per // every != (tick - 1) * per // every:
            state = ctx.readings()
        ctx.now = now
        grid = routine.tick(now, now, state)
        if grid is None:
            return routine.result()
        for joint, model in ctx.joints.items():
            model.step(grid[0][joint - 1], TICK_S, vref_mv_from_dac_code(calfile.vref_dac_code(ctx.vref_mv[joint])))
        tick += 1
    raise AssertionError(f"{routine.name} didn't end in {limit_s} s")


class _Owner:
    """The bus owner as the commanders read it for the tool's link commands: its calibration
    store, its status's masks and its kept routine ends (*runs*)."""

    def __init__(self, store: calfile.CalibrationStore, runs: list[dict[str, Any]]) -> None:
        self.calibration = store
        self.runs = runs

    def status(self) -> dict[str, Any]:
        return {"calibration": {"masked": {}}}

    def routine_results(self, runs: Any = None) -> list[dict[str, Any]]:
        wanted = None if runs is None else set(runs)
        return [copy.deepcopy(r) for r in self.runs if wanted is None or r["run"] in wanted]


class Hal:
    """The HAL as the tool's link sees it, over the joint models *joints* and the calibration file
    at *path*.

    - ``request``: the HAL's own ``Commanders.handle``, so the command check and the
      ``routine_results``, ``calibration`` and ``calibration_record`` handlers are the HAL's. They
      run over a stand-in bus owner whose calibration is a real ``CalibrationStore``.
    - ``run_routine``: stands in for the tool's. The routine is driven on the plant: a latch ends
      it latched, with the VREF left where it was. It is kept as the bus owner keeps it, and sees
      the file and its state as the bus owner gives them; its record (a commission's save) is
      proposed and confirmed on the store as the bus owner does. No ``routine_start`` is sent,
      so its ``limit_s`` isn't applied.

    *path* None is an unset file.
    """

    def __init__(self, path: Any, joints: dict[int, JointModel], log_root: Any = None) -> None:
        self.store = calfile.CalibrationStore(None if path is None else str(path))
        self.joints = joints
        self.runs: list[dict[str, Any]] = []
        self.log = None if log_root is None else open_run_log(log_root, repo=log_root, floor_bytes=0)
        self.log_ends = True  # False: the HAL dies before it logs a routine's end
        self.clock = 0.0
        self.ended_at = 0.0
        self.confirmed = "confirmed"
        self.routine_cap = 1.0
        self.commanders = Commanders(_Owner(self.store, self.runs), run_log=self.log)
        self.ctx = PlantCtx(joints)
        self.ctx.owner = self.commanders.open("tool")
        self.ctx.write_calibration = self._write_calibration
        self._ids = itertools.count(1)

    def doc(self) -> dict[str, Any]:
        return calfile.plain(self.store.current.calibration.doc)

    def run_routine(self, link: Any, routine: str, args: dict[str, Any], *_rest: Any, **_kw: Any) -> tuple[int | None, dict[str, Any]]:
        assert link is self, "the tool drives this HAL"
        self.ctx.calibration = self.store.current.calibration
        self.ctx.calibration_state = self.store.current.state
        self.ctx.previous = {**self.runs[-1], "ended_age_s": self.clock - self.ended_at} if self.runs else None
        run = REGISTRY[routine](args)
        if self.log is not None:
            self.log.event("routine_start", name=routine, args=run.describe(), run=len(self.runs) + 1)
        try:
            drive(run, self.ctx)
            reason, latched = "planned end", False
        except RoutineLatch as exc:
            reason, latched = str(exc), True
        last = {
            "run": len(self.runs) + 1, "name": run.name, "owner": self.ctx.owner, "args": run.describe(),
            "reason": reason, "latched": latched, "planned": not latched, "result": copy.deepcopy(run.result()),
            "ended_age_s": 0.0,
        }
        self.runs.append(last)
        self.clock += self.ctx.now
        self.ended_at = self.clock
        if self.log is not None and self.log_ends:
            self.log.event("routine_end", **{k: last[k] for k in ("name", "run", "reason", "latched", "result")})
        return (1 if latched else None), copy.deepcopy(last)

    def _write_calibration(self, changes: Any, what: str) -> Any:
        changes = tuple(changes)
        self.ctx.writes.append(changes)
        future = self.store.confirm(self.store.propose(changes, what=what, source=f"routine run {len(self.runs) + 1}"))
        future.result(timeout=15.0)  # the writer thread's real time: the fake clock won't wait for it
        return future

    def request(self, name: str, timeout: float | None = None, **fields: Any) -> dict[str, Any] | None:
        replies: queue.Queue = queue.Queue()
        msg = msgs.cmd(name, f"c{next(self._ids)}", None, **fields)
        self.commanders.handle(
            self.ctx.owner, msg, 0.0, judge=lambda _sent: None, since_first=lambda: None,
            reply=replies.put, subscribe=lambda _on: None,
        )
        try:
            return replies.get(timeout=15.0)  # a record is acked from the store's writer thread
        except queue.Empty:
            return None  # as the link's request: no answer

    def wait(self, seconds: float) -> None:
        """Stands in for the tool's ``_wait``."""
        self.clock += max(0.0, seconds)

    def masked(self) -> dict[str, str]:
        """The bus owner's mask with no routine running: each joint not at its saved VREF."""
        out = {}
        for (leg, joint), record in self.store.current.calibration.joints.items():
            code, want = (calfile.vref_dac_code(v) for v in (self.ctx.ram[joint][VREF_FIELD], record.saved_vref_mv))
            if code != want:
                out[calfile.joint_key(leg, joint)] = f"DAC code {code}, not {want}"
        return out

    def wait_state(self, after_seq: int, timeout: float) -> tuple[int, dict[str, Any], float]:
        core = {
            "confirmed_off": {"state": self.confirmed}, "calibration": {"masked": self.masked()},
            "last_routine": self.runs[-1] if self.runs else None, "routine_cap": self.routine_cap,
        }
        return after_seq + 1, {"core": core}, 0.0

    def close(self) -> None:
        self.commanders.close()
        self.store.close()
        if self.log is not None:
            self.log.close()
            for fd in (self.log._sig_r, self.log._sig_w):  # it keeps them for a signal handler
                os.close(fd)
