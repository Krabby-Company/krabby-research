"""P3a's routines on a fake clock: the real ``Stroke`` ticked every 20 ms against the desk rig's
joint models (``JointModel``, A9), with no rig, bus, firmware or wall clock.

- ``FakeCtx``: a ``RoutineContext`` whose config replies, VREF readiness, previous routine and
  file the test sets; it records every config request.
- ``PlantCtx``: a ``FakeCtx`` over joint models. A SET of ``current_vref_mv`` sets that joint's
  VREF; a LOAD puts the saved one back (the board's default 100 mV, which the test files'
  records save).
- ``drive``: ticks a routine as the bus owner does, steps each joint with the duty the routine
  sent and the VREF its board would apply (through the board's DAC code), and gives the routine
  the joints' readings as TELEMETRY would, refreshed every 50 ms. A stall's 0.3 s and a dwell's
  1 s mean what they mean on the rig. A ``RoutineLatch`` propagates: the bus owner's latch (no
  put-back, the joint masked) is the rig's to test.
- ``Hal``: the HAL as the tool's link sees it. The tool's requests go to the HAL's own commanders
  over a stand-in bus owner, whose calibration is a real ``CalibrationStore``. Each routine is
  driven on the plant and kept by run number, as the bus owner keeps it. Patch the tool's
  ``run_routine`` with ``Hal.run_routine``.
"""

from __future__ import annotations

import copy
import itertools
import queue
from typing import Any

from firmware.sim.desk_rig import JointModel, vref_mv_from_dac_code
from firmware.stm import calibration_file as calfile
from firmware.stm import control_msgs as msgs
from firmware.stm import ids
from firmware.stm.control_link import Commanders
from firmware.stm.mcu_can import ConfigReply
from firmware.stm.routines import REGISTRY, RoutineLatch

TICK_S = 0.02  # the bus owner ticks a routine at 50 Hz
TELEMETRY_TICKS = (2, 5)  # a reading every 2.5 ticks: a board's TELEMETRY comes every 50 ms
SAVED_VREF_MV = 100  # the board's default, the VREF the test files' records save
VREF_FIELD = ids.config_field_index(1, "current_vref_mv")


def empty_doc() -> dict[str, Any]:
    return {"schema": calfile.SCHEMA, "joints": {}, "types": {}, "units": {}}


class FakeCtx:
    """A ``RoutineContext`` whose config replies, VREF readiness, previous routine and file the
    test sets; it records every config request."""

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

    def config(self, leg_id, op, page=0, field=0, value=0):
        self.requests.append((op, page, field, value))
        result = ids.CONFIG_RESULT_OK
        if op == ids.CONFIG_OP_SET and field == self.set_fails:
            result = next(c for c in ids.CONFIG_RESULT_NAMES if c != ids.CONFIG_RESULT_OK)
        self._replies[len(self.requests)] = ConfigReply(0, op, page, field, result, value)
        return len(self.requests)

    def reply(self, handle):
        return self._replies[handle]

    def vref_ready(self, leg_id, joint_id):
        return self.ready

    def write_calibration(self, changes, what):
        self.writes.append(changes)
        raise AssertionError("no record write expected")


class PlantCtx(FakeCtx):
    """A ``FakeCtx`` over *joints* (joint models by joint id, on board 1): a SET of
    ``current_vref_mv`` sets that joint's VREF, and a LOAD puts every joint's saved VREF back."""

    def __init__(self, joints: dict[int, JointModel], **kw: Any) -> None:
        super().__init__(**kw)
        self.joints = joints
        self.vref_mv = dict.fromkeys(joints, SAVED_VREF_MV)

    def config(self, leg_id, op, page=0, field=0, value=0):
        handle = super().config(leg_id, op, page, field, value)
        if self.reply(handle).ok:
            if op == ids.CONFIG_OP_SET and field == VREF_FIELD:
                self.vref_mv[page] = value
            elif op == ids.CONFIG_OP_LOAD:
                self.vref_mv = dict.fromkeys(self.joints, SAVED_VREF_MV)
        return handle

    def readings(self) -> dict[str, Any]:
        """Board 1's joints as the state's ``boards`` gives them to a routine."""
        joints: list[dict[str, Any]] = [{}, {}, {}]
        for joint, model in self.joints.items():
            joints[joint - 1] = {"pot": model.pot, "hall": model.hall, "current_ma": model.current_ma}
        return {"boards": [{"leg_id": 1, "reboots": 0, "joints": joints}]}


def drive(routine: Any, ctx: PlantCtx, limit_s: float = 120.0) -> Any:
    """Bind *routine* to *ctx* and tick it every 20 ms of fake time until it ends: its result.
    A ``RoutineLatch`` propagates; a routine still running at *limit_s* fails the test."""
    routine.bind(ctx)
    per, every = TELEMETRY_TICKS
    tick, state = 0, ctx.readings()
    while (now := tick * TICK_S) < limit_s:
        if tick and tick * per // every != (tick - 1) * per // every:
            state = ctx.readings()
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
      it latched, with the VREF left where it was. It is kept as the bus owner keeps it. No
      ``routine_start`` is sent, so its ``limit_s`` isn't applied.
    """

    def __init__(self, path: Any, joints: dict[int, JointModel]) -> None:
        self.store = calfile.CalibrationStore(str(path))
        self.joints = joints
        self.runs: list[dict[str, Any]] = []
        self.commanders = Commanders(_Owner(self.store, self.runs))
        self.ctx = PlantCtx(joints)
        self.ctx.owner = self.commanders.open("tool")
        self._ids = itertools.count(1)

    def doc(self) -> dict[str, Any]:
        return calfile.plain(self.store.current.calibration.doc)

    def run_routine(self, link: Any, routine: str, args: dict[str, Any], *_rest: Any, **_kw: Any) -> tuple[int | None, dict[str, Any]]:
        assert link is self, "the tool drives this HAL"
        self.ctx.calibration = self.store.current.calibration
        self.ctx.previous = self.runs[-1] if self.runs else None
        run = REGISTRY[routine](args)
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
        return (1 if latched else None), copy.deepcopy(last)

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

    def wait_state(self, after_seq: int, timeout: float) -> None:
        return None  # no state stream: a latched end's "confirmed off" says so

    def close(self) -> None:
        self.commanders.close()
        self.store.close()
