"""P3a A7 and A8: the tool's ``stroke`` (and ``stroke --seek``) and ``record``, and the run log's
trace summary; and P3b's ``home`` and ``press``, a stroke's legs on a knee.

On the in-process desk rig (``hal``), through the HAL's control socket, commanders and bus owner,
to the boards' own firmware core and the rig's joint model (A9): each command end to end, and
what only the bus owner or the firmware does (a routine's latch, STOP, the masks, the run log).
Every other case runs the same tool commands against the real ``Stroke`` on a fake clock, over
the same joint models (``plant``: ``routine_plant.Hal``), in milliseconds.

The rig's joints run at 2 strokes a second at full duty (the presets' 0.25 would make a stroke
take seconds): an SLA08 on M1 (pot, 3300 counts end to end) and a YH8 on M2 (hall, 1083 counts),
both with a switch at each end, unless a test says otherwise. The calibration file lists both as
commissioned at the board's default 100 mV, the VREF the boards boot with, so a stroke's SET puts
that back; ``test_rehearsal_on_the_rig`` commissions them from the tool instead, as sitting 1 does.
"""

from __future__ import annotations

import contextlib
import json
import os
import shutil
import tempfile
import threading
import time
from dataclasses import fields, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Iterator

import pytest

from firmware.sim.desk_rig import PRESETS, JointModel, JointModelParams
from firmware.stm import calibration_file as calfile
from firmware.stm import control_tool as tool
from firmware.stm import ids
from firmware.stm import run_log_reader
from firmware.stm.control_link import Commanders
from firmware.stm.control_socket import ControlSocket
from firmware.stm.robot_state import robot_state
from firmware.stm.routines import REGISTRY, Home, Press, RoutineLatch, Stroke

from tests.unit.firmware.stm.routine_plant import SAVED_VREF_MV, VREF_FIELD, Hal, PlantCtx
from tests.unit.firmware.stm.run_log_helpers import wait_for
from tests.unit.firmware.stm.test_bus_owner_rig import bench, grid

STAMP = {"date": "2026-12-17T00:00:00Z", "commit": "rig", "run_log": None}
FAST = 2.0  # strokes a second at full duty
SLA08 = replace(PRESETS["sla08"], vmax_stroke_s=FAST)
YH8 = replace(PRESETS["yh8"], vmax_stroke_s=FAST)
POT_SPAN = SLA08.pot_span  # 3300
HALL_SPAN = YH8.counts_per_stroke  # 1083
# (joint, type, the rig's model, end to end in counts, a VREF that moves it)
PATHS = {"pot": (1, "sla08", SLA08, POT_SPAN, 700), "hall": (2, "yh8", YH8, HALL_SPAN, 500)}


def joint_record(type_name: str, vref_mv: int = 100) -> dict[str, Any]:
    return {**STAMP, "saved_vref_mv": vref_mv, "type": type_name, "feedback": "pot" if type_name == "sla08" else "hall"}


def doc(types: dict[str, Any] | None = None, units: dict[str, Any] | None = None, commissioned: bool = True) -> dict[str, Any]:
    joints = {"1.1": joint_record("sla08"), "1.2": joint_record("yh8")} if commissioned else {}
    return {"schema": calfile.SCHEMA, "joints": joints, "types": types or {}, "units": units or {}}


@contextlib.contextmanager
def hal(
    tmp_path: Path, calibration: Any = None, *, x: float = 0.5, models: dict[int, Any] | None = None,
    routine_cap: float | None = 1.0,
) -> Iterator[Any]:
    """The bench behind the HAL's commanders and control socket, released to teleop, with
    the routine ceiling at 1.0 (the bench unit's; None is the code's default); ``b.path`` is the
    socket."""
    with bench(
        tmp_path, "one", allowed=("commission", "stroke", "zero_hold", "home", "press"), routine_cap=routine_cap,
        calibration=doc() if calibration is None else calibration,
    ) as b:
        commanders = Commanders(b.owner, robot_state=lambda: robot_state(b.sdk), run_log=b.log).start()
        folder = tempfile.mkdtemp(prefix="krs-")  # a socket path must be short
        server = ControlSocket(os.path.join(folder, "c.sock"), commanders).start()
        b.path = server.path
        for joint, params in {1: SLA08, 2: YH8, **(models or {})}.items():
            b.rig.boards.set_joint(1, joint - 1, params, x=x)
        b.release_and_override()
        try:
            yield b
        finally:
            server.close()
            commanders.close()
            shutil.rmtree(folder, ignore_errors=True)


def with_tool(b, fn) -> Any:
    if isinstance(b, Hal):
        return fn(b)
    link = tool.Link.open_socket(b.path)
    try:
        return fn(link)
    finally:
        link.close()


def stroke(b, joint: int, vref: int, duty: float, **kw: Any) -> int:
    return with_tool(b, lambda link: tool.cmd_stroke(link, 1, joint, vref, duty, **kw))


def seek(b, joint: int, ref_run: int, limit_s: float = tool.SEEK_LIMIT_S) -> int:
    return with_tool(b, lambda link: tool.cmd_seek(link, 1, joint, ref_run, limit_s))


def last(b) -> dict[str, Any]:
    return b.runs[-1] if isinstance(b, Hal) else b.owner.routine_results()[-1]


def dac(b, joint: int) -> int:
    return robot_state(b.sdk)["boards"][0]["joints"][joint - 1]["dac_code"]


def masked(b) -> dict[str, str]:
    return b.owner.status()["calibration"]["masked"]


def file_doc(b) -> dict[str, Any]:
    return b.doc() if isinstance(b, Hal) else calfile.plain(b.owner.calibration.current.calibration.doc)


def yes(_prompt: str) -> str:
    return "y"


@pytest.fixture
def plant(tmp_path, monkeypatch) -> Iterator[Callable[..., Hal]]:
    """Makes the HAL the tool's commands run against with no rig (``routine_plant.Hal``): the
    real ``Stroke`` on a fake clock over the rig's joint models (*x* and *models* as ``hal``
    takes them; a model may be a ``JointModel``), and the calibration file at *path* (written
    with ``doc()`` unless it exists)."""
    made: list[Hal] = []

    def make(*, x: float = 0.5, models: dict[int, Any] | None = None, path: Path | None = None, log_root: Any = None) -> Hal:
        path = path or tmp_path / "calibration.json"
        if not path.exists():
            path.write_text(json.dumps(doc()))
        joints = {j: m if isinstance(m, JointModel) else JointModel(m, x) for j, m in {1: SLA08, 2: YH8, **(models or {})}.items()}
        made.append(Hal(path, joints, log_root))
        monkeypatch.setattr(tool, "run_routine", made[-1].run_routine)
        monkeypatch.setattr(tool, "_wait", made[-1].wait)
        return made[-1]

    yield make
    for h in made:
        h.close()


def put_back(b: Hal, joint: int) -> bool:
    """The routine's last config request was the SET that put the joint's saved VREF back."""
    return b.ctx.requests[-1] == (ids.CONFIG_OP_SET, joint, VREF_FIELD, SAVED_VREF_MV) and b.ctx.vref_mv[joint] == SAVED_VREF_MV


# --- the routine's argument check (no rig) ---------------------------------------------------


def test_the_argument_check():
    ok = {"mode": "stroke", "leg": 1, "joint": 2, "vref_mv": 1000, "duty": 0.3}
    Stroke(ok)  # Nick's first M2 stroke, at P1's dose
    lift = {**ok, "vref_mv": 2500, "minus_only": True}
    Stroke(lift)
    for bad, why in (
        ({**ok, "vref_mv": 1001}, "vref_mv must be an integer 1..1000"),
        ({**ok, "vref_mv": 1001, "to_count": 5}, "vref_mv must be an integer 1..1000"),
        ({**lift, "vref_mv": 2501}, "vref_mv must be an integer 1..2500"),
        *(({**lift, "vref_mv": 1001, "joint": joint}, "vref_mv must be an integer 1..1000") for joint in (1, 3)),
        ({**ok, "vref_mv": 1000.0}, "vref_mv must be an integer"),
        ({**ok, "duty": 0.0}, "duty must be"),
        ({**ok, "duty": 1.01}, "duty must be"),
        ({**ok, "duty": True}, "duty must be"),
        ({**ok, "to_count": 5, "minus_only": True}, "exclude each other"),
        ({**ok, "span_counts": 0}, "span_counts"),
        ({**ok, "ref": {}}, "unknown argument"),
        ({"mode": "seek", "leg": 1, "joint": 2}, "ref must be"),
        ({"mode": "seek", "leg": 1, "joint": 2, "vref_mv": 500, "ref": {}}, "unknown argument"),
        ({"mode": "seek", "leg": 1, "joint": 2, "ref": {"run": 1, "travel": 0, "high_count": 5, "low_class": "switch", "high_class": "switch"}}, "travel must be above 0"),
        ({"mode": "seek", "leg": 1, "joint": 2, "ref": {"run": 1, "travel": 9, "high_count": 5, "low_class": "stuck", "high_class": "switch"}}, "low_class"),
        ({**ok, "mode": "sweep"}, "mode must be"),
    ):
        with pytest.raises(ValueError, match=why):
            Stroke(bad)
    for joint, vref, end in (("2", "1001", []), ("2", "1001", ["--to-count", "5"]), ("2", "2501", ["--minus-only"]), ("3", "1001", ["--minus-only"])):
        with pytest.raises(SystemExit):
            tool.parse_args(["--local", "stroke", "1", joint, "--vref", vref, "--duty", "0.3", *end])
    assert tool.parse_args(["--local", "stroke", "1", "2", "--vref", "2500", "--duty", "0.5", "--minus-only"]).vref == 2500
    with pytest.raises(SystemExit):
        tool.parse_args(["--local", "stroke", "1", "2", "--seek", "--ref-run", "3", "--vref", "500"])
    args = tool.parse_args(["--local", "stroke", "1", "2", "--vref", "1000", "--duty", "0.3"])
    assert args.limit == tool.STROKE_LIMIT_S
    assert tool.parse_args(["--local", "stroke", "1", "2", "--seek", "--ref-run", "3"]).limit == tool.SEEK_LIMIT_S


def test_an_uncommissioned_joint_is_refused():
    ctx = PlantCtx({2: JointModel(YH8)}, doc=doc(commissioned=False))
    with pytest.raises(ValueError, match="isn't commissioned"):
        Stroke({"mode": "stroke", "leg": 1, "joint": 2, "vref_mv": 500, "duty": 0.3}).bind(ctx)
    assert ctx.requests == [], "nothing sent"


# --- ends ------------------------------------------------------------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_switch_ends_end_to_end(tmp_path, capsys, path):
    joint, type_name, params, span, vref = PATHS[path]
    with hal(tmp_path) as b:
        code_before = dac(b, joint)
        assert stroke(b, joint, vref, 0.5) == 0
        out = capsys.readouterr().out
        end = last(b)
        wait_for(lambda: dac(b, joint) == code_before, 1.0)
        x = b.rig.boards.joint(1, joint - 1).x
        # The VREF was put back, so the sticks have the joint again.
        assert wait_for(lambda: f"1.{joint}" not in masked(b), 1.0)
        assert b.mode() == "teleop"
        log_dir = b.log.dir
    result = end["result"]
    assert end["planned"] and result["ok"] and result["reason"] == "end to end"
    assert result["low_class"] == result["high_class"] == "switch"
    assert result["travel"] == pytest.approx(span, abs=2)
    assert result["floor_ma"] == 0 and result["threshold_ma"] == 150
    assert result["put_back"] == "OK"
    assert [leg["outcome"] for leg in result["legs"]] == ["end", "end"]
    assert all(leg["end_ma"] == 0 and leg["speed_cps"] > 0 for leg in result["legs"])
    assert x == 1.0, "it ends at the + end"
    assert "floor 0.0 mA, switch threshold 150.0 mA" in out
    assert "ends: - " in out and "(switch)" in out and "run log:" in out
    # The trace summary reads the same ends back from the frames.
    strokes = run_log_reader.stroke_summary(run_log_reader.read_run(log_dir), end["run"])
    assert len(strokes) == 1
    legs = strokes[0]["legs"]
    assert [leg["end_class"] for leg in legs] == ["switch", "switch"]
    assert [leg["end"] for leg in legs] == [result["low_end"], result["high_end"]]
    assert all(leg["agrees"] for leg in legs)
    assert all(leg["max_duty_sent"] == pytest.approx(0.5) for leg in legs), "the routine ceiling, not the sticks' 0.3"
    lines = run_log_reader.stroke_lines(strokes)
    assert "agrees" in lines[1] and "DIFFERS" not in "\n".join(lines)
    assert run_log_reader.main([str(log_dir), "stroke", "--run", str(end["run"])]) == 0


def test_the_trace_summary_checks_the_duty_sent(tmp_path):
    joint, _type, params, span, vref = PATHS["hall"]
    with hal(tmp_path, x=0.2, routine_cap=None) as b:  # the code's default routine ceiling, 0.3
        stroke(b, joint, vref, 0.5, minus_only=True)  # one short leg
        end = last(b)
        log_dir = b.log.dir
    strokes = run_log_reader.stroke_summary(run_log_reader.read_run(log_dir), end["run"])
    legs = strokes[0]["legs"]
    assert all(leg["max_duty_sent"] == pytest.approx(0.3) for leg in legs), "the routine asked 0.5, the ceiling sent 0.3"
    assert not any(leg["duty_agrees"] or leg["agrees"] for leg in legs)
    assert "NOT the duty the routine asked for" in "\n".join(run_log_reader.stroke_lines(strokes))


def test_mechanical_ends(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    mech = replace(params, low_end="mechanical", high_end="mechanical")
    b = plant(models={joint: mech})
    assert stroke(b, joint, vref, 0.5) == 0
    result = last(b)["result"]
    assert result["low_class"] == result["high_class"] == "mechanical"
    limit = vref * mech.ma_per_vref_mv
    assert all(leg["end_ma"] == pytest.approx(limit, abs=2) for leg in result["legs"]), "held at the VREF limit"
    assert result["travel"] == pytest.approx(span, abs=2)


def test_stuck_mid_stroke_is_the_routines_end_with_its_result(tmp_path, capsys):
    joint, _type, params, span, vref = PATHS["hall"]
    with hal(tmp_path) as b:
        b.rig.boards.jam(1, joint - 1, 0.6)
        code_before = dac(b, joint)
        assert stroke(b, joint, vref, 0.5, expect_counts=span) == 1
        end = last(b)
        out = capsys.readouterr().out
        wait_for(lambda: dac(b, joint) == code_before, 1.0)
        assert b.mode() == "teleop", "not latched"
    result = end["result"]
    assert end["planned"] and not result["ok"]
    assert result["reason"] == "+ leg: stuck"
    plus = result["legs"][1]
    assert plus["outcome"] == "stuck" and plus["stall_class"] == "mechanical" and plus["end_class"] is None
    assert plus["travel"] == pytest.approx(0.6 * span, abs=3)
    assert plus["stalled_s"] == pytest.approx(1.0, abs=0.05), "driven at the stall to the 1 s dwell limit, no longer"
    assert result["put_back"] == "OK"
    assert "STUCK" in out


@pytest.mark.parametrize("path, vref, duty, stall_class", [
    ("pot", 300, 0.5, "mechanical"),  # an SLA08 needs 1.8 A, 545 mV: 300 mV holds it at the VREF limit
    ("hall", 40, 0.5, "switch"),  # 132 mA, under a YH8's 300 mA: under the switch threshold too
    ("hall", 500, 0.04, "switch"),  # inside the rig's deadband: no current at all (a blown fuse reads so)
])
def test_a_joint_that_does_not_move_is_not_an_end(plant, capsys, path, vref, duty, stall_class):
    joint, _type, params, span, _vref = PATHS[path]
    b = plant()
    assert stroke(b, joint, vref, duty, expect_counts=span) == 1
    end = last(b)
    out = capsys.readouterr().out
    assert not end["latched"] and put_back(b, joint)
    result = end["result"]
    assert end["planned"] and not result["ok"]
    assert result["reason"] == "did not move: neither leg left its start"
    assert result["low_end"] is None and result.get("travel") is None and result["ends"] == 0
    minus, plus = result["legs"]
    assert minus["at_start"] and minus["end_class"] == stall_class, "a provisional - end"
    assert plus["outcome"] == "did not move" and plus["stall_class"] == stall_class
    assert plus["stalled_s"] == pytest.approx(1.0, abs=0.05), "driven to the 1 s dwell limit"
    assert all(abs(leg["travel"]) <= 3 for leg in result["legs"])
    assert "DID NOT MOVE" in out.upper()


def test_a_stroke_from_the_minus_switch_end_is_at_that_end(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant(x=0.0)
    assert stroke(b, joint, vref, 0.5) == 0
    result = last(b)["result"]
    minus, plus = result["legs"]
    assert minus["outcome"] == "end" and minus["end_class"] == "switch" and minus["travel"] == 0
    assert minus["at_start"], "an end confirmed by the + leg"
    assert result["ok"] and result["reason"] == "end to end" and result["ends"] == 2
    assert plus["travel"] == pytest.approx(span, abs=2)


def test_a_to_count_already_reached_does_not_confirm_a_minus_end(plant):
    joint, _type, params, span, _vref = PATHS["hall"]
    b = plant()  # 40 mV doesn't move a YH8; count 1 is below where it starts
    assert stroke(b, joint, 40, 0.5, to_count=1) == 1
    result = last(b)["result"]
    minus, plus = result["legs"]
    assert minus["at_start"] and plus["outcome"] == "to count" and plus["travel"] == 0
    assert not result["ok"] and result["reason"] == "did not move: neither leg left its start"
    assert result["low_end"] is None and result["ends"] == 0


def test_a_plus_leg_that_moved_then_stuck_confirms_the_minus_end(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant(x=0.0)
    b.joints[joint].jam_x = 0.6
    assert stroke(b, joint, vref, 0.5, expect_counts=span) == 1
    result = last(b)["result"]
    minus, plus = result["legs"]
    assert minus["at_start"] and result["reason"] == "+ leg: stuck"
    assert result["ends"] == 1 and result["low_end"] == minus["end"] and result["low_class"] == "switch"


def test_a_stroke_from_a_mechanical_minus_end(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    mech = replace(params, low_end="mechanical", high_end="mechanical")
    b = plant(x=0.0, models={joint: mech})
    assert stroke(b, joint, vref, 0.5) == 0
    result = last(b)["result"]
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 0
    back = last(b)["result"]
    # From that stop, --minus-only can't tell the end from a joint that isn't driving.
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 1
    again = last(b)["result"]
    assert stroke(b, joint, vref, 0.5, to_count=result["low_end"] + span // 2) == 0
    minus = result["legs"][0]
    assert minus["at_start"] and minus["end_class"] == "mechanical" and minus["stalled_s"] >= 1.0
    assert result["reason"] == "end to end" and result["travel"] == pytest.approx(span, abs=2)
    assert back["reason"] == "at the - end" and back["low_class"] == "mechanical"
    assert not again["ok"] and "didn't leave its start" in again["reason"]


# --- limits ----------------------------------------------------------------------------------


def test_the_distance_limit_latches(tmp_path, capsys):
    joint, _type, params, span, vref = PATHS["hall"]
    with hal(tmp_path) as b:
        code_before = dac(b, joint)
        assert stroke(b, joint, vref, 0.5, expect_counts=400) == 1  # the - leg runs past 440
        end = last(b)
        out = capsys.readouterr()
        assert b.mode() == "stopped"
        assert dac(b, joint) != code_before, "a latched end doesn't put the VREF back"
        assert masked(b).get(f"1.{joint}"), "so the sticks don't get the joint"
    assert end["latched"] and end["reason"].startswith("distance limit") and "counts -," in end["reason"]
    assert "confirmed off:" in out.out and "masked to the sticks" in out.err


def test_the_distance_limit_latches_on_the_plus_leg(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant(x=0.0)  # at the - end: the - leg doesn't move, the + leg runs past 440
    assert stroke(b, joint, vref, 0.5, expect_counts=400) == 1
    end = last(b)
    assert b.ctx.vref_mv[joint] == vref, "a latched end doesn't put the VREF back"
    assert end["latched"] and "counts +," in end["reason"]
    assert [leg["outcome"] for leg in end["result"]["legs"]] == ["end"], "the + leg never ended"


class WiperOff(JointModel):
    """A pot whose wiper comes off once the joint is driven: it reads 0, as an open wiper does."""

    @property
    def pot(self) -> int:
        return 0 if self.duty else super().pot


def test_a_pot_reading_0_ends_the_stroke(plant):
    joint, _type, params, span, vref = PATHS["pot"]
    b = plant(models={joint: WiperOff(params, 0.5)})
    assert stroke(b, joint, vref, 0.5) == 1
    end = last(b)
    assert end["planned"] and end["result"]["reason"] == "- leg: pot reads 0"
    assert [leg["outcome"] for leg in end["result"]["legs"]] == ["pot reads 0"]
    assert end["result"]["put_back"] == "OK" and put_back(b, joint)


@pytest.mark.parametrize("plus_reading, reason, outcome, left_start", [
    # the pot reads 0 on the + leg's first reading (the rig's POT_STUCK latch can win that race)
    (lambda n: 0, "+ leg: pot reads 0", "pot reads 0", False),
    # one reading 5 counts off on a still + leg (second look, finding 1)
    (lambda n: 605 if n == 5 else 600, "did not move: neither leg left its start", "end", True),
])
def test_a_plus_leg_that_does_not_move_confirms_no_end(plus_reading, reason, outcome, left_start):
    """No rig: a stub board whose joint never moves, at a stop's current; *plus_reading* gives
    the pot on the + leg's n-th reading."""
    class Reply:
        ok, result_name = True, "OK"

        def __init__(self, value):
            self.value = value

    class Ctx:
        boards = (1,)
        calibration = SimpleNamespace(joints={(1, 1): SimpleNamespace(record={"type": "sla08"}, saved_vref_mv=100)}, doc={"types": {}})

        def config(self, leg, op, page=0, field=0, value=0):
            return value

        def reply(self, handle):
            return Reply(handle)

        def vref_ready(self, leg, joint):
            return True

    routine = Stroke({"mode": "stroke", "leg": 1, "joint": 1, "vref_mv": 500, "duty": 0.5})
    routine.bind(Ctx())
    now, duty, n = 0.0, 0.0, 0
    for _ in range(1000):
        n += duty > 0
        joint = {"pot": plus_reading(n) if duty > 0 else 600, "current_ma": 900.0 if duty else 0.0}
        grid = routine.tick(now, now, {"boards": [{"leg_id": 1, "joints": [joint, {}, {}]}]})
        if grid is None:
            break
        duty, now = grid[0][0], now + 0.02
    result = routine.result()
    assert result["low_end"] is None and result["ends"] == 0, "no - end confirmed"
    assert not result["ok"] and result["reason"] == reason
    minus, plus = result["legs"]
    assert minus["at_start"] and plus["outcome"] == outcome and plus["left_start"] is left_start


class Limited(JointModel):
    """A joint whose board holds travel limits at x 0.3 and 0.7: past one it cuts the drive, so the
    joint is still and draws nothing, as at a switch end, and the board shows LOWER or UPPER."""

    @property
    def lower(self) -> bool:
        return self.x <= 0.3

    @property
    def upper(self) -> bool:
        return self.x >= 0.7

    def step(self, duty, dt, vref_mv):
        super().step(0.0 if (self.lower and duty < 0) or (self.upper and duty > 0) else duty, dt, vref_mv)


@pytest.mark.parametrize("x, open_end, reason, outcomes", [
    (0.5, None, "- leg: at a board limit", ["at a board limit"]),
    (0.3, None, "- leg: at a board limit", ["at a board limit"]),  # parked at it: never leaves its start
    (0.5, "lower", "+ leg: at a board limit", ["end", "at a board limit"]),
])
def test_a_stall_at_a_board_limit_is_never_an_end(plant, monkeypatch, x, open_end, reason, outcomes):
    if open_end:  # no limit on that side, so the - leg reaches its switch
        monkeypatch.setattr(Limited, open_end, False)
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant(models={joint: Limited(params, x)})
    assert stroke(b, joint, vref, 0.5) == 1
    result = last(b)["result"]
    assert not result["ok"] and result["reason"] == reason
    assert [leg["outcome"] for leg in result["legs"]] == outcomes
    assert result["legs"][-1]["end_class"] is None and "high_end" not in result
    assert put_back(b, joint)


def test_a_stroke_keeps_another_joints_travel_limits(plant):
    """A homed knee's limits are in the board's RAM only: a LOAD would wipe them."""
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant()
    limits = {ids.config_field_index(3, name): value for name, value in (
        ("travel_limits_enabled", 1), ("lower_limit", 300), ("upper_limit", 1200))}
    b.ctx.ram[3].update(limits)
    knee = dict(b.ctx.ram[3])
    assert stroke(b, joint, vref, 0.5) == 0
    assert b.ctx.ram[3] == knee and put_back(b, joint)


# --- to a count, and to the - end -------------------------------------------------------------


def test_to_count(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant()
    assert stroke(b, joint, vref, 0.5) == 0
    low = last(b)["result"]["low_end"]
    target = low + span // 2
    assert stroke(b, joint, vref, 0.5, to_count=target) == 0
    result = last(b)["result"]
    assert result["reason"] == f"at count {target}"
    assert result["legs"][1]["outcome"] == "to count"
    assert target <= result["final_count"] <= target + 80, "stopped there, give or take a TELEMETRY period's coast"


def test_minus_only_stops_at_the_minus_end(plant):
    joint, _type, params, span, vref = PATHS["pot"]
    b = plant()
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 0
    result = last(b)["result"]
    x = b.joints[joint].x
    assert result["reason"] == "at the - end" and len(result["legs"]) == 1
    assert x == 0.0 and result["low_class"] == "switch"


# --- STOP mid-stroke: Nick's first M2 stroke at P1's dose -------------------------------------


def test_stop_from_the_tool_mid_stroke_at_p1s_dose(tmp_path, capsys):
    joint = 2
    slow = replace(YH8, vmax_stroke_s=0.5)
    with hal(tmp_path, models={joint: slow}) as b:
        def stop_mid_stroke() -> None:
            wait_for(lambda: b.routine() is not None and abs(b.rig.boards.joint(1, joint - 1).duty) > 0, 5.0)
            time.sleep(0.3)
            ack = with_tool(b, lambda link: link.request("stop"))
            assert ack and ack["ok"]

        stopper = threading.Thread(target=stop_mid_stroke, daemon=True)
        stopper.start()
        assert stroke(b, joint, 1000, 0.3) == 1
        stopper.join(5.0)
        end = last(b)
        out = capsys.readouterr().out
        assert b.mode() == "stopped"
        moving = b.rig.boards.joint(1, joint - 1).duty
    assert end["latched"] and end["reason"] == "STOP"
    assert end["args"]["vref_mv"] == 1000 and end["args"]["duty"] == 0.3
    assert "confirmed off: confirmed" in out
    assert moving == 0.0


# --- the seek search -------------------------------------------------------------------------


def test_seek_on_a_yh8(plant, capsys):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant()
    assert stroke(b, joint, vref, 0.5) == 0
    ref_run = last(b)["run"]
    assert seek(b, joint, ref_run) == 0
    end = last(b)
    out = capsys.readouterr().out
    assert put_back(b, joint)
    result = end["result"]
    assert end["planned"] and result["seek_vref_mv"] == 400, "200 and 300 both clean (a YH8 moves on 300 mA)"
    assert [s["vref_mv"] for s in result["steps"]] == [200, 300], "it stops at the first clean pair"
    assert all(s["clean"] for s in result["steps"])
    assert result["put_back"] == "OK"
    assert "proposed seek pair: 400 mV at duty 0.5" in out


def test_seek_scores_a_step_that_does_not_move_not_clean(plant, capsys):
    joint, _type, params, span, vref = PATHS["pot"]
    b = plant()
    assert stroke(b, joint, vref, 0.5) == 0
    ref_run = last(b)["run"]
    assert seek(b, joint, ref_run) == 0
    result = last(b)["result"]
    steps = {s["vref_mv"]: s for s in result["steps"]}
    # An SLA08 needs 1.8 A (545 mV): 200 to 500 mV don't move it.
    for vref_mv in (200, 300, 400, 500):
        assert not steps[vref_mv]["clean"] and steps[vref_mv]["why_not"] == "- leg: did not move"
    assert steps[600]["clean"] and steps[700]["clean"]
    assert result["seek_vref_mv"] == 800


def test_the_seek_search_stops_and_asks_at_its_cap(plant, capsys):
    joint = 2
    stiff = replace(YH8, no_load_ma=2900)  # needs 879 mV
    b = plant(models={joint: stiff})
    assert stroke(b, joint, 1000, 0.5) == 0
    ref_run = last(b)["run"]
    assert seek(b, joint, ref_run) == 1
    end = last(b)
    out = capsys.readouterr()
    result = end["result"]
    assert end["planned"] and result["seek_vref_mv"] is None
    assert [s["vref_mv"] for s in result["steps"]] == [200, 300, 400, 500, 600, 700, 800], "no pair can come once 800 isn't clean"
    assert not any(s["clean"] for s in result["steps"])
    assert "stop and ask" in result["reason"] and "stop and ask Nick" in out.err


def test_the_seek_search_can_end_on_its_900_mv_step(plant, capsys):
    """Pins what the code does where plan A8 reads two ways: a joint that first moves cleanly at
    800 mV runs the 900 mV step, and a clean pair at 800 and 900 proposes 1000 mV."""
    joint = 2
    stiff = replace(YH8, no_load_ma=2400)  # needs 727 mV
    b = plant(models={joint: stiff})
    assert stroke(b, joint, 1000, 0.5) == 0
    ref_run = last(b)["run"]
    assert seek(b, joint, ref_run) == 0
    result = last(b)["result"]
    out = capsys.readouterr().out
    steps = {s["vref_mv"]: s["clean"] for s in result["steps"]}
    assert steps == {200: False, 300: False, 400: False, 500: False, 600: False, 700: False, 800: True, 900: True}
    assert result["seek_vref_mv"] == 1000
    assert "proposed seek pair: 1000 mV at duty 0.5" in out


def test_a_latched_seek_says_the_joint_is_masked(tmp_path, capsys):
    joint, _type, params, span, vref = PATHS["pot"]
    with hal(tmp_path) as b:
        assert stroke(b, joint, vref, 0.5) == 0
        ref_run = last(b)["run"]
        assert seek(b, joint, ref_run, limit_s=1.5) == 1  # the 200 mV step's - leg is still dwelling
        end = last(b)
        out = capsys.readouterr()
        assert b.mode() == "stopped"
        assert masked(b).get(f"1.{joint}")
    assert end["latched"] and end["reason"].startswith("time limit")
    assert "confirmed off:" in out.out and "masked to the sticks" in out.err


def test_seek_refuses_away_from_the_reference_plus_end(plant):
    joint, _type, params, span, vref = PATHS["hall"]
    b = plant()
    assert stroke(b, joint, vref, 0.5) == 0
    ref_run = last(b)["run"]
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 0
    assert seek(b, joint, ref_run) == 1
    result = last(b)["result"]
    assert "not at the reference stroke's + end" in result["reason"] and result["steps"] == []


# --- record ----------------------------------------------------------------------------------


def calipers(low: int, count: int, k: float, base: float = 100.0) -> float:
    return base + (count - low) / k


def record_type(b, type_name: str, **kw: Any) -> int:
    return with_tool(b, lambda link: tool.cmd_record_type(link, type_name, yes, **kw))


def scale_strokes(b, joint: int, vref: int, span: int) -> tuple[int, int, int, int]:
    """The scale stroke, then a --to-count stroke to mid-stroke: (run, mid run, low, mid count)."""
    assert stroke(b, joint, vref, 0.5) == 0
    full = last(b)
    low = full["result"]["low_end"]
    assert stroke(b, joint, vref, 0.5, to_count=low + span // 2) == 0
    mid = last(b)
    return full["run"], mid["run"], low, mid["result"]["final_count"]


def test_record_type_writes_the_scale_and_seek_pair(plant, capsys):
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert stroke(b, joint, vref, 0.5) == 0  # back to the + end for the seek search
    assert seek(b, joint, run) == 0
    seek_run = last(b)["run"]
    code = record_type(
        b, type_name, run=run, mid_run=mid_run, stroke_mm=203.2, rod_minus=100.0,
        rod_plus=calipers(low, low + span, k), rod_mid=calipers(low, mid_count, k), seek_run=seek_run,
    )
    out = capsys.readouterr().out
    rec = file_doc(b)["types"][type_name]
    assert code == 0
    assert rec["counts_per_mm"] == pytest.approx(k, rel=0.005) and rec["stroke_mm"] == 203.2
    assert rec["seek_vref_mv"] == 400 and rec["seek_duty"] == 0.5
    assert rec["scale_stroke"]["low_class"] == rec["scale_stroke"]["high_class"] == "switch"
    assert rec["scale_stroke"]["run"] == run and rec["seek"]["run"] == seek_run
    assert rec["commit"] and rec["date"]
    assert "agrees" in out and "DISAGREES" not in out


def test_a_new_scale_drops_the_old_seek_pair(plant, capsys):
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert stroke(b, joint, vref, 0.5) == 0
    assert seek(b, joint, run) == 0
    seek_run = last(b)["run"]
    calipers_kw = dict(stroke_mm=203.2, rod_minus=100.0, rod_plus=calipers(low, low + span, k))
    assert record_type(b, type_name, run=run, mid_run=mid_run, rod_mid=calipers(low, mid_count, k), seek_run=seek_run, **calipers_kw) == 0
    # The same scale stroke again, a caliper reading corrected: the pair stays.
    capsys.readouterr()
    assert record_type(b, type_name, run=run, mid_run=mid_run, rod_mid=calipers(low, mid_count, k) + 0.01, **calipers_kw) == 0
    assert "drops the old seek pair" not in capsys.readouterr().out
    assert file_doc(b)["types"][type_name]["seek_vref_mv"] == 400
    # A second scale stroke, recorded without a seek search: the old pair goes.
    run2, mid_run2, low2, mid_count2 = scale_strokes(b, joint, vref, span)
    capsys.readouterr()
    assert record_type(b, type_name, run=run2, mid_run=mid_run2, rod_mid=calipers(low2, mid_count2, k), **calipers_kw) == 0
    out = capsys.readouterr().out
    rec = file_doc(b)["types"][type_name]
    # The old seek search ran against the old scale stroke: refused.
    assert record_type(b, type_name, seek_run=seek_run) == 1
    err = capsys.readouterr().err
    assert "seek_vref_mv" not in file_doc(b)["types"][type_name]
    assert rec["scale_stroke"]["run"] == run2 and not {"seek_vref_mv", "seek_duty", "seek"} & set(rec)
    assert "drops the old seek pair" in out
    assert f"ran against stroke run {run}" in err and f"not the scale stroke (run {run2}" in err


def test_record_type_checks_the_mid_point(plant, capsys):
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    calipers_kw = dict(run=run, stroke_mm=203.2, rod_minus=100.0, rod_plus=calipers(low, low + span, k))
    # The mid calipers 5% off the other two ways: stop and ask.
    rod_mid = 100.0 + (mid_count - low) / (k * 1.05)
    assert record_type(b, type_name, mid_run=mid_run, rod_mid=rod_mid, **calipers_kw) == 1
    out = capsys.readouterr()
    assert "DISAGREES" in out.out and "stop and ask Nick" in out.err
    # A --to-count stroke that reached the + end first is no mid point.
    assert stroke(b, joint, vref, 0.5, to_count=low + span + 50) == 0
    over = last(b)
    assert over["result"]["reason"].startswith("reached the + end before count")
    capsys.readouterr()
    assert record_type(b, type_name, mid_run=over["run"], rod_mid=calipers(low, mid_count, k), **calipers_kw) == 1
    out = capsys.readouterr()
    assert "isn't a planned --to-count stroke" in out.err and "DISAGREES" not in out.out, "refused as no mid point"
    assert file_doc(b)["types"] == {}


def test_a_seek_search_after_a_hal_restart_is_matched_by_its_stroke(tmp_path, capsys, plant):
    """Run numbers restart with the HAL: a seek search against the new HAL's run 1 isn't one
    against the recorded scale stroke's run 1, which was a different stroke."""
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    path = tmp_path / "calibration.json"
    path.write_text(json.dumps(doc()))
    b = plant(path=path)
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert record_type(
        b, type_name, run=run, mid_run=mid_run, stroke_mm=203.2, rod_minus=100.0,
        rod_plus=calipers(low, low + span, k), rod_mid=calipers(low, mid_count, k),
    ) == 0
    longer = replace(YH8, counts_per_stroke=HALL_SPAN + 60)
    b = plant(path=path, models={joint: longer})  # the HAL restarted: its runs count from 1 again
    assert stroke(b, joint, vref, 0.5) == 0
    assert last(b)["run"] == run, "the same run number, a different stroke"
    assert seek(b, joint, run) == 0
    seek_run = last(b)["run"]
    capsys.readouterr()
    assert record_type(b, type_name, seek_run=seek_run) == 1
    err = capsys.readouterr().err
    rec = file_doc(b)["types"][type_name]
    assert f"not the scale stroke (run {run}, {span} counts" in err
    assert "seek_vref_mv" not in rec


def test_record_type_stops_and_asks_when_the_two_ways_disagree(plant, capsys):
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    code = record_type(
        b, type_name, run=run, mid_run=mid_run, stroke_mm=190.0, rod_minus=100.0,  # 6.5% under the label
        rod_plus=calipers(low, low + span, k * 1.0), rod_mid=calipers(low, mid_count, k),
    )
    out = capsys.readouterr()
    rec = file_doc(b)["types"].get(type_name)
    assert code == 1 and rec is None
    assert "DISAGREES" in out.out and "stop and ask Nick" in out.err


def test_record_unit_checks_each_sla08_against_the_first(plant, capsys):
    joint, type_name, params, span, vref = PATHS["pot"]
    k = span / 200.0
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert record_type(
        b, type_name, run=run, mid_run=mid_run, stroke_mm=200.0, rod_minus=50.0,
        rod_plus=calipers(low, low + span, k, 50.0), rod_mid=calipers(low, mid_count, k, 50.0),
    ) == 0
    # The first SLA08 passes against itself, and is recorded under its label.
    assert with_tool(b, lambda link: tool.cmd_record_unit(link, "H1", run, 50.0, 250.0, yes)) == 0
    # A second unit: its pot spans 5% less, so it fails and is held off the robot.
    b.joints[joint] = JointModel(replace(SLA08, pot_span=int(POT_SPAN * 0.95)), 0.5)
    assert stroke(b, joint, vref, 0.5) == 0
    out = capsys.readouterr().out
    assert "sitting 2's unit check" in out and "unit: FAIL" in out
    h2 = last(b)["run"]
    assert with_tool(b, lambda link: tool.cmd_record_unit(link, "H2", h2, 50.0, 250.0, yes)) == 1
    out = capsys.readouterr()
    units = file_doc(b)["units"]
    assert set(units) == {"H1"}
    h1 = units["H1"]
    assert (h1["pot_low"], h1["pot_high"]) == (low, low + h1["travel"]) and h1["rod_mm"] == {"minus": 50.0, "plus": 250.0}
    assert h1["low_class"] == h1["high_class"] == "switch" and h1["check"] == "pass"
    assert "end to end" in out.out and "FAIL" in out.out and "hold it off the robot" in out.err


def test_a_stroke_from_the_minus_end_is_no_speed_reference(plant, capsys):
    joint, type_name, params, span, vref = PATHS["pot"]
    k = span / 200.0
    b = plant()
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 0
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)  # its - leg never moves
    calipers_kw = dict(stroke_mm=200.0, rod_minus=50.0, rod_plus=calipers(low, low + span, k, 50.0))
    assert record_type(b, type_name, run=run, mid_run=mid_run, rod_mid=calipers(low, mid_count, k, 50.0), **calipers_kw) == 1
    assert "minus leg has no speed" in capsys.readouterr().err and file_doc(b)["types"] == {}
    # From mid-stroke it is.
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert record_type(b, type_name, run=run, mid_run=mid_run, rod_mid=calipers(low, mid_count, k, 50.0), **calipers_kw) == 0
    assert all(file_doc(b)["types"][type_name]["scale_stroke"]["speed_cps"].values())
    # A unit stroked from its - end: not comparable, and not recorded.
    assert stroke(b, joint, vref, 0.5, minus_only=True) == 0
    capsys.readouterr()
    assert stroke(b, joint, vref, 0.5) == 0
    out = capsys.readouterr().out
    assert "unit: not comparable" in out and "unit: FAIL" not in out
    unit_run = last(b)["run"]
    assert with_tool(b, lambda link: tool.cmd_record_unit(link, "H1", unit_run, 50.0, 250.0, yes)) == 1
    assert "no speed" in capsys.readouterr().err and file_doc(b)["units"] == {}


@pytest.mark.parametrize("rule, unit, duty, failing", [
    ("speed", replace(SLA08, vmax_stroke_s=FAST * 1.8), 0.5, ["speed -", "speed +"]),
    ("end class", replace(SLA08, high_end="mechanical"), 0.5, ["end classes"]),
    ("dose", SLA08, 0.6, ["speed: not comparable"]),
])
def test_the_unit_check_rules(plant, capsys, rule, unit, duty, failing):
    joint, type_name, params, span, vref = PATHS["pot"]
    k = span / 200.0
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    assert record_type(
        b, type_name, run=run, mid_run=mid_run, stroke_mm=200.0, rod_minus=50.0,
        rod_plus=calipers(low, low + span, k, 50.0), rod_mid=calipers(low, mid_count, k, 50.0),
    ) == 0
    b.joints[joint] = JointModel(unit, 0.5)
    capsys.readouterr()
    stroke(b, joint, vref, duty)
    out = capsys.readouterr().out
    check = out[out.index("sitting 2's unit check"):].splitlines()[1:]
    fails = [line.strip() for line in check if line.endswith("FAIL")]
    assert len(fails) == len(failing) and all(f.startswith(w) for f, w in zip(fails, failing)), (rule, check)
    assert "unit: FAIL" in out


def test_record_writes_nothing_without_a_yes(plant):
    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    b = plant()
    run, mid_run, low, mid_count = scale_strokes(b, joint, vref, span)
    writes = []
    code = with_tool(b, lambda link: tool.cmd_record_type(
        link, type_name, lambda p: writes.append(p) or "n", run=run, mid_run=mid_run, stroke_mm=203.2,
        rod_minus=100.0, rod_plus=calipers(low, low + span, k), rod_mid=calipers(low, mid_count, k),
    ))
    assert code == 1 and writes and file_doc(b)["types"] == {}


# --- a knee's home (P3b) ----------------------------------------------------------------------

KNEE = PRESETS["knee"]
END = KNEE.counts_per_stroke  # 1545: the hall count at the curl end, with no offset
ENABLED, LOWER, UPPER = (ids.config_field_index(3, n) for n in ("travel_limits_enabled", "lower_limit", "upper_limit"))


class Knee(JointModel):
    """A knee that calls ``hook(self)`` after every step: what a test has happen mid-run."""

    hook = staticmethod(lambda knee: None)

    def step(self, duty, dt, vref_mv):
        super().step(duty, dt, vref_mv)
        self.hook(self)

    def jam(self, count: int | None) -> None:
        self.jam_x, self.jam_from = (None if count is None else count / self.params.counts_per_stroke), 0


# A hip of each model as its record holds it: 617 and 422 counts over 200 mm.
HIP_100 = {"model": 100, "pot_lo": 5, "pot_hi": 622, "limit_lo": 98, "limit_hi": 545}
HIP_80 = {"model": 80, "pot_lo": 9, "pot_hi": 431, "limit_lo": 72, "limit_hi": 378}


def hip(pot: int) -> JointModelParams:
    return JointModelParams(pot_low=pot, pot_span=0)


def home_doc(curl_stroke: Any = None, curl_range: Any = None, **seek: Any) -> dict[str, Any]:
    pair = {"seek_vref_mv": 400, "seek_duty": 0.5, "counts_per_mm": 10.58, "stroke_mm": 203.2, **seek}
    out = doc({"yh8": {**STAMP, **{k: v for k, v in pair.items() if v is not None}}})
    out["joints"].update({"1.2": {**joint_record("sla08"), "hip_limits": HIP_100}, "1.3": joint_record("yh8")})
    if curl_stroke is not None:
        out["joints"]["1.3"]["curl_stroke"] = curl_stroke if not isinstance(curl_stroke, int) else {**STAMP, "travel": curl_stroke}
    if curl_range is not None:
        out["joints"]["1.3"]["curl_range"] = {**STAMP, "counts": curl_range}
    return out


@pytest.fixture
def knee_plant(plant, tmp_path) -> Callable[..., Hal]:
    """Leg 1's knee on the fake clock at *x*, its hip's pot at *pot*, *ends* in the hip's record (None:
    no ends). The board holds travel limits that are on, and the knee is homed at *last* (None: not
    homed)."""

    def make(x: float = 0.5, *, travel: Any = None, held: Any = None, last: int | None = 1500, saved: int = SAVED_VREF_MV,
             pot: int = 178, ends: Any = HIP_100, log_root: Any = None, **params: Any) -> Hal:
        path = tmp_path / "calibration.json"
        file = home_doc(travel, held)
        file["joints"]["1.3"]["saved_vref_mv"] = saved
        file["joints"]["1.2"]["hip_limits"] = ends
        if ends is None:
            del file["joints"]["1.2"]["hip_limits"]
        path.write_text(json.dumps(file))
        b = plant(models={2: JointModel(hip(pot)), 3: Knee(replace(KNEE, **params), x)}, path=path, log_root=log_root)
        b.ctx.ram[3][ENABLED] = 1
        if last is not None:
            b.ctx.homes[1] = last
        return b

    return make


def belly_only(prompt: str) -> str:
    return "y" if "belly" in prompt else "n"


def home(b, ask: Callable[[str], str] = belly_only, **kw: Any) -> int:
    return with_tool(b, lambda link: tool.cmd_home(link, 1, ask=ask, **kw))


def signs(b: Hal) -> list[int]:
    return [leg["sign"] for leg in last(b)["result"]["legs"]]


def board_limits(b: Hal) -> tuple[int, int, int]:
    ram = b.ctx.ram[3]
    return ram.get(ENABLED, 0), ram.get(LOWER, 0), ram[UPPER]


def test_what_a_home_refuses_to_start_with(knee_plant):
    for bad, why in (
        ({"leg": 1, "joint": 3}, "unknown argument"),
        ({"leg": 7}, "leg must be"),
        ({"leg": 1, "stroke": 1}, "stroke must be"),
        ({"leg": 1, "vref_mv": 1001}, "vref_mv must be"),
    ):
        with pytest.raises(ValueError, match=why):
            Home(bad)
    unhomed = home_doc()
    del unhomed["joints"]["1.3"]
    hip_type = home_doc()
    hip_type["joints"]["1.3"] = joint_record("sla08")
    for calibration, args, why in (
        (home_doc(), {"leg": 2}, "isn't present"),
        (unhomed, {"leg": 1}, "isn't commissioned"),
        (hip_type, {"leg": 1}, "only a yh8"),
        *((home_doc(seek_vref_mv=v), {"leg": 1}, "seek_vref_mv") for v in (None, 0, 1001, 400.0)),
        *((home_doc(seek_duty=v), {"leg": 1}, "seek_duty") for v in (None, 0, 1.01, True)),
    ):
        ctx = PlantCtx({3: JointModel(KNEE)}, doc=calibration)
        with pytest.raises(ValueError, match=why):
            Home(args).bind(ctx)
        assert ctx.requests == []


@pytest.mark.parametrize("held", [299, 1479, 1000.0, True])
def test_a_range_on_file_that_isnt_usable_refuses_a_home(knee_plant, held):
    b = knee_plant(held=held)
    assert home(b) == 1
    result = last(b)["result"]
    assert "curl_range" in result["reason"] and not result["changed"] and b.ctx.requests == [] and b.ctx.homes == {1: 1500}


@pytest.mark.parametrize("pot, travel, ends, why", [
    (9, None, HIP_100, "pot"), (None, None, HIP_100, "pot"),
    (258, None, HIP_100, "82.0 mm above fully in"), (182, None, HIP_80, "82.0 mm above fully in"),
    (178, None, None, "no ends on file"), (178, None, {**HIP_100, "pot_hi": 431}, "aren't usable"), (178, None, [], "no ends on file"),
    (178, {**STAMP, "travel": 1478}, HIP_100, "curl_stroke"), (178, {**STAMP}, HIP_100, "curl_stroke"), (178, 5, HIP_100, "curl_stroke"),
])
def test_a_home_refused_at_its_start_changes_nothing(knee_plant, capsys, pot, travel, ends, why):
    b = knee_plant(travel=travel, ends=ends)
    if pot is None:
        del b.joints[2]  # no reading
    else:
        b.joints[2].params = hip(pot)
    assert home(b) == 1
    assert why in last(b)["result"]["reason"] and "Nothing changed" in capsys.readouterr().err
    assert b.ctx.homes == {1: 1500} and b.ctx.requests == [] and board_limits(b)[0] == 1
    assert b.joints[3].x == 0.5


def jam_once(when: Callable[[JointModel], bool], count: int) -> Callable[[Knee], None]:
    """A hook that jams the knee at *count* from the first step where *when* holds."""

    def hook(knee: Knee) -> None:
        if knee.jam_x is None and when(knee):
            knee.jam(count)

    return hook


def on_set(b: Hal, field: int, value: int, do: Callable[[Any], None]) -> None:
    """Call *do* with the request's handle once the board has taken the SET of *field* to *value*."""
    config = b.ctx.config

    def wrapped(leg, op, page=0, field_=0, value_=0):
        handle = config(leg, op, page, field_, value_)
        if (op, field_, value_) == (ids.CONFIG_OP_SET, field, value):
            do(handle)
        return handle

    b.ctx.config = wrapped


def answers_an_error(field: int, value: int) -> Callable[[Hal], None]:
    """The board takes that SET, and answers that it didn't."""

    def setup(b: Hal) -> None:
        on_set(b, field, value, lambda handle: b.ctx._replies.update(
            {handle: replace(b.ctx._replies[handle], result=ids.CONFIG_RESULT_HARDWARE)}))

    return setup


@pytest.mark.parametrize("make, setup, args, why", [
    pytest.param({"high_end": "switch"}, None, {}, "as at a switch", id="the curl ends at a switch"),
    pytest.param({"deadband": 0.6, "idle_ma": 0, "ma_per_duty": 0}, None, {}, "isn't driving", id="no current, no movement"),
    pytest.param({"low_end": "mechanical"}, None, {"stroke": True}, "without reaching the actuator's switch",
                 id="the uncurl doesn't end at a switch"),
    pytest.param({"counts_per_stroke": 1478, "last": None}, None, {"stroke": True}, "the travel is 1478", id="travel below the band"),
    pytest.param({"counts_per_stroke": 1639}, None, {"stroke": True}, "the travel is 1639", id="travel above the band"),
    pytest.param({"last": END + 81}, None, {}, "81 counts short of the last home", id="short of the last home"),
    pytest.param({"x": 1.0}, lambda b: b.joints[3].jam(END - 100), {}, "back-off", id="the back-off is blocked"),
    pytest.param({"x": 1.0}, lambda b: setattr(b.joints[3], "hook", jam_once(lambda k: k.hall <= END - 150, END - 81)), {},
                 "short of the first", id="the second curl is short"),
    pytest.param({"counts_per_stroke": 1600}, lambda b: setattr(b.joints[3], "hook", jam_once(lambda k: k.x == 0.0, 1600 - 81)),
                 {"stroke": True}, "short of the first", id="the curl after the uncurl is short"),
    pytest.param({"counts_per_stroke": 1638, "last": 1638 + 70}, lambda b: setattr(b.joints[3], "hook", jam_once(lambda k: k.x == 0.0, 1638 - 75)),
                 {"stroke": True}, "145 counts short of the last home", id="each curl a little shorter"),
    pytest.param({"travel": END}, lambda b: setattr(b.ctx, "set_fails", UPPER), {}, "SET upper_limit", id="the limits aren't taken"),
    pytest.param({"travel": END}, answers_an_error(ENABLED, 1), {}, "SET travel_limits_enabled 1", id="the limits go on with an error"),
    pytest.param({"travel": END}, answers_an_error(VREF_FIELD, SAVED_VREF_MV), {}, "to put the VREF back", id="the VREF isn't put back"),
])
def test_a_refused_home_leaves_no_home_and_the_limits_off(knee_plant, capsys, make, setup, args, why):
    b = knee_plant(**make)
    before = b.ctx.homes.get(1)
    if setup:
        setup(b)
    assert home(b, **args) == 1
    end = last(b)
    result = end["result"]
    assert end["planned"] and not result["ok"] and why in result["reason"], result["reason"]
    assert b.ctx.homes == {} and result["home"] is None and result["limits"] is None
    assert board_limits(b)[0] == 0 and result["limits_reason"] == "off" and b.ctx.vref_mv[3] == SAVED_VREF_MV
    assert result["last_home"] == before, "kept for the next run to compare with"
    assert "NOT homed" in capsys.readouterr().err


def test_a_home_drives_nothing_when_the_limits_wont_go_off(knee_plant):
    b = knee_plant()
    b.ctx.set_fails = ENABLED
    assert home(b) == 1
    assert "travel_limits_enabled" in last(b)["result"]["reason"]
    assert b.ctx.homes == {} and b.joints[3].x == 0.5


@pytest.mark.parametrize("ends, start, to, refused", [
    # Moved: 5 mm is 15.4 counts on a 100 and 10.6 on an 80. 245 and 173 are 78 mm out; 252 is over 80.
    (HIP_100, 178, 194, True), (HIP_100, 178, 162, True), (HIP_100, 178, 193, False), (HIP_100, 178, 163, False),
    (HIP_80, 120, 131, True), (HIP_80, 120, 109, True), (HIP_80, 120, 130, False), (HIP_80, 120, 110, False),
    (HIP_100, 245, 252, True), (HIP_100, 245, 251, False), (HIP_80, 173, 178, True), (HIP_80, 173, 177, False),
])
def test_a_hip_that_moves_stops_the_knee_in_that_tick(knee_plant, monkeypatch, ends, start, to, refused):
    b = knee_plant(pot=start, ends=ends)
    ticks: list[tuple[int, float]] = []  # the hip's pot as the routine saw it, the knee's duty it sent

    class Watched(Home):
        def tick(self, now, elapsed, state):
            grid = super().tick(now, elapsed, state)
            ticks.append((state["boards"][0]["joints"][1]["pot"], 0.0 if grid is None else grid[0][2]))
            return grid

    def move_hip(knee: Knee) -> None:
        if knee.x > 0.7:
            b.joints[2].params = hip(to)

    monkeypatch.setitem(REGISTRY, "home", Watched)
    b.joints[3].hook = move_hip
    assert home(b) == (1 if refused else 0)
    seen = next(i for i, (pot, _duty) in enumerate(ticks) if pot == to)
    assert ticks[seen - 1][1] == 0.5, "it moved while the knee was driven"
    if refused:
        assert all(duty == 0.0 for _pot, duty in ticks[seen:])
        assert b.ctx.homes == {} and board_limits(b)[0] == 0 and "hip" in last(b)["result"]["reason"]
    else:
        assert b.ctx.homes == {1: END}


def test_a_hip_that_moves_after_the_last_drive_is_refused_too(knee_plant):
    b = knee_plant()

    def move_hip(knee: Knee) -> None:
        if knee.x == 1.0 and knee.duty == 0.0:
            b.joints[2].params = hip(200)

    b.joints[3].hook = move_hip
    assert home(b) == 1
    assert "hip" in last(b)["result"]["reason"] and b.ctx.homes == {}


@pytest.mark.parametrize("x, legs", [(0.5, [1]), (1.0, [1, -1, 1]), (1.0 - 149 / END, [1, -1, 1]), (1.0 - 151 / END, [1])])
def test_a_home_follows_real_movement(knee_plant, x, legs):
    b = knee_plant(x)
    assert home(b) == 0
    result = last(b)["result"]
    assert signs(b) == legs and result["legs"][-1]["travel"] >= 150
    assert b.ctx.homes == {1: END} and result["home"] == result["last_home"] == END
    assert put_back(b, 3)


def test_each_accepted_home_is_the_one_the_next_is_judged_by(knee_plant, capsys):
    b = knee_plant(last=None)
    knee = b.joints[3]

    def home_against(stop: int | None, **kw: Any) -> int:
        knee.x = 0.5
        knee.jam(stop)
        return home(b, **kw)

    assert home_against(None) == 0 and b.ctx.homes == {1: END}
    assert home_against(END - 80) == 0 and b.ctx.homes == {1: END - 80}, "80 short is accepted, and replaces it"
    assert home_against(None) == 0 and b.ctx.homes == {1: END}, "so is a deeper one"
    for _ in range(2):  # the refusal dropped the home: the same one again is still refused
        assert home_against(END - 81) == 1 and b.ctx.homes == {}
        assert f"last home ({END})" in last(b)["result"]["reason"]
    assert home_against(None, vref_mv=1000) == 0 and b.ctx.homes == {}, "a speed run carries it too"
    assert home_against(END - 81) == 1 and b.ctx.homes == {}
    # A board reset restarts the count, so nothing from before it counts.
    b.ctx.reboots = 1
    assert home_against(END - 81) == 0 and b.ctx.homes == {1: END - 81}
    # Nor does another leg's: the refused run before it, made leg 2's.
    assert home_against(END - 162) == 1
    b.runs[-1]["args"]["leg"] = 2
    assert home_against(END - 162) == 0 and b.ctx.homes == {1: END - 162}


@pytest.mark.parametrize("saved, setting_limits, says, hides", [
    (100, False, ["limits: off", "masked to the sticks"], "can move it"),
    (400, False, ["limits: off", "the sticks can move it"], "masked"),  # the seek VREF, as commissioning saves it
    (100, True, ["limits: not known", "the sticks can move it"], "masked"),
])
def test_a_home_that_latches_says_what_it_left(knee_plant, capsys, saved, setting_limits, says, hides):
    b = knee_plant(saved=saved, travel=END)

    def stop(_: Any) -> None:
        raise RoutineLatch("STOP")

    if setting_limits:
        on_set(b, ENABLED, 1, stop)
    else:
        b.joints[3].hook = lambda knee: stop(knee) if knee.duty else None
    assert home(b) == 1
    err = capsys.readouterr().err
    assert last(b)["latched"] and b.ctx.homes == {} and "NOT homed" in err
    assert all(s in err for s in says) and hides not in err, err


@pytest.mark.parametrize("confirmed, says", [("confirmed", "can move it"), ("not_confirmed", "isn't known")])
def test_a_home_stopped_before_its_vref_goes_by_the_hals_mask(knee_plant, capsys, confirmed, says):
    """The seek VREF differs from the saved one, but the board never took it."""
    b = knee_plant()
    b.confirmed = confirmed

    def stop(_: Any) -> None:
        raise RoutineLatch("STOP")

    on_set(b, ENABLED, 0, stop)
    assert home(b) == 1
    err = capsys.readouterr().err
    assert "limits: not known" in err, "stopped before the board answered"
    assert says in err and "masked" not in err and ("can move it" in err) == (confirmed == "confirmed")


def test_a_speed_run_sets_no_home_and_records_no_travel(knee_plant):
    """At 1000 mV, with a travel out of the band and an end short of the last home."""
    b = knee_plant(counts_per_stroke=1400, last=1500, travel=END)
    before = b.doc()
    assert home(b, yes, vref_mv=1000, stroke=True) == 0
    result = last(b)["result"]
    assert signs(b) == [1, -1, 1] and result["vref_mv"] == 1000 and all(leg["speed_cps"] for leg in result["legs"])
    assert result["ok"] and result["home"] is None and result["travel"] is None and result["last_home"] == 1500
    assert b.ctx.homes == {} and board_limits(b)[0] == 0 and put_back(b, 3)
    assert b.doc() == before


@pytest.mark.parametrize("args, travel, span, zero, held", [
    ({}, 1500, 1500, 0, (0, 4095)),  # the defaults
    ({}, 1500, 1500, 0, (30, 1480)),  # a previous home's
    ({"stroke": True}, 1500, END, 2000, (0, 4095)),
    ({"stroke": True}, None, END, 2000, (-9000, -8000)),
    ({"stroke": True}, {**STAMP, "travel": 5}, END, 0, (8000, 9000)),  # a bad one on file: this is how it is replaced
    ({}, None, None, 0, (30, 1480)),  # nothing recorded and nothing measured
])
def test_the_boards_limits_are_off_while_it_drives_and_on_after(knee_plant, args, travel, span, zero, held):
    """*span*: the travel they are set from, the run's own before the one on file. *zero*: the count's
    offset, so the home is 1545 or -455. *held*: the limits the board had."""
    b = knee_plant(travel=travel, last=None)
    knee = b.joints[3]
    knee.hall_zero = zero
    b.ctx.ram[3].update({LOWER: held[0], UPPER: held[1]})
    driven_with = set()
    knee.hook = lambda k: driven_with.add(b.ctx.ram[3][ENABLED]) if k.duty else None
    assert home(b, **args) == 0
    assert driven_with == {0}
    count = END - zero
    assert b.ctx.homes == {1: count}
    if span is None:
        assert board_limits(b)[0] == 0 and last(b)["result"]["limits"] is None
    else:
        assert board_limits(b) == (1, count - span + 50, count - 50)


@pytest.mark.parametrize("counts", [1479, 1638])
def test_the_travel_goes_into_the_knees_record_only_on_a_yes(knee_plant, capsys, counts):
    """Both ends of the travel's band are accepted."""
    b = knee_plant(counts_per_stroke=counts, travel=1500, last=None)
    before = b.doc()
    assert home(b, stroke=True) == 0
    out = capsys.readouterr().out
    assert b.doc() == before and "1500 counts" in out and "this run's stroke" in out
    assert home(b, yes, stroke=True) == 0
    after = b.doc()
    wrote = after["joints"]["1.3"]["curl_stroke"]
    assert wrote["travel"] == counts and wrote["run"] == last(b)["run"] and wrote["date"] != STAMP["date"]
    after["joints"]["1.3"]["curl_stroke"] = before["joints"]["1.3"]["curl_stroke"]
    assert after == before, "nothing else in the file changed, the commissioning's own stamp included"
    assert home(b) == 0 and board_limits(b) == (1, 50, counts - 50), "a plain home uses it"


def test_no_home_starts_without_a_yes(knee_plant):
    b = knee_plant()
    asked: list[str] = []
    assert home(b, lambda prompt: asked.append(prompt) or "n") == 1
    assert len(asked) == 1 and "Leg 1" in asked[0] and "belly" in asked[0] and "toe" in asked[0]
    assert b.runs == [] and b.ctx.requests == [] and b.ctx.homes == {1: 1500}


@pytest.mark.parametrize("travel", [None, 1500])  # None: a knee that can't make its travel
def test_the_range_is_recorded_on_a_yes_and_the_next_home_uses_it(knee_plant, capsys, travel):
    b = knee_plant(travel=travel, last=None)
    before = b.doc()
    argv = ["record", "range", "1", "--counts"]
    for bad in ("299", "1479"):
        with pytest.raises(SystemExit):
            tool.parse_args(argv + [bad])
    counts = tool.parse_args(argv + ["1000"]).counts
    assert with_tool(b, lambda link: tool.cmd_record_range(link, 1, counts, lambda p: "n")) == 1 and b.doc() == before
    assert with_tool(b, lambda link: tool.cmd_record_range(link, 1, counts, yes)) == 0
    wrote = b.doc()["joints"]["1.3"]
    assert wrote.pop("curl_range")["counts"] == 1000 and wrote == before["joints"]["1.3"], "the rest of the record is kept"
    assert home(b) == 0 and last(b)["result"]["limits"] == [END - 1000, END - 50]
    assert board_limits(b) == (1, END - 1000, END - 50)
    assert "restricted to 1000 counts" in capsys.readouterr().out


@pytest.mark.parametrize("key, record", [
    ("1.2", {"curl_range": {"counts": 1000}}),  # a hip
    ("1.2", {"hip_limits": HIP_100}),  # only commissioning's limits phase writes a hip's
    ("1.3", {"curl_range": {"counts": 299}}),
    ("1.3", {"curl_range": {"counts": 1479}}),
    ("1.3", {"curl_range": {"counts": 1000.0}}),
    ("1.3", {"curl_range": 1000}),
    ("1.3", {"curl_range": {"counts": 1000}, "curl_stroke": {"travel": 1545}}),
    ("1.2", {"curl_stroke": {"travel": 1545}}),  # a hip
    ("1.3\n", {"curl_stroke": {"travel": 1545}}),
    ("1.3", {"curl_stroke": {"travel": 1478}}),
    ("1.3", {"curl_stroke": {"travel": 1639}}),
    ("1.3", {"curl_stroke": {"travel": 1545.0}}),
    ("1.3", {"curl_stroke": None}),
    ("1.3", {"curl_stroke": {"travel": 1545}, "saved_vref_mv": 3000}),
    ("1.3", {"saved_vref_mv": 3000}),
    ("2.3", {"curl_stroke": {"travel": 1545}}),  # well formed, but leg 2's knee has no record
])
def test_the_link_writes_nothing_else_to_a_joint(knee_plant, key, record):
    b = knee_plant()
    before = b.doc()
    ack = b.request("calibration_record", section="joints", key=key, record=record)
    assert ack is not None and not ack["ok"] and b.doc() == before


@contextlib.contextmanager
def knee_hal(tmp_path: Path, travel: int | None = None, held: int | None = None, **params: Any) -> Iterator[Any]:
    """``hal`` with leg 1's knee on M3 (its board reading the hall count, as commissioning saves)
    and its hip's pot at 178, inside the range a home needs."""
    with hal(tmp_path, home_doc(travel, held), models={3: replace(KNEE, vmax_stroke_s=FAST, **params)}) as b:
        b.rig.boards.set_pot(1, 1, 178)
        reply = b.sdk.config_set(1, 3, ids.config_field_index(3, "feedback_source"), 1)
        assert reply.ok, reply
        wait_for(lambda: robot_state(b.sdk)["boards"][0]["joints"][1]["pot"] == 178, 1.0)
        yield b


def knee_state(b) -> dict[str, Any]:
    return robot_state(b.sdk)["boards"][0]["joints"][2]


@pytest.mark.parametrize("held", [None, 1000])
def test_a_homes_limits_stop_the_sticks_at_both_ends_on_the_rig(tmp_path, held):
    """On the boards' own firmware core, with a home below 0 (the board booted with the knee past
    it), and homed again over the limits the first home left on. *held*: a range on file, which wins
    over the travel this home measures and the one it then has on file."""
    with knee_hal(tmp_path, held=held) as b:
        b.rig.boards.joint(1, 2).hall_zero = 2000
        assert home(b, yes, stroke=True) == 0
        result = last(b)["result"]
        assert result["home"] == pytest.approx(END - 2000, abs=2) and result["travel"] == pytest.approx(END, abs=2)
        lower, upper = result["limits"]
        assert [lower, upper] == [result["home"] - (held or result["travel"] - 50), result["home"] - 50]
        b.owner.teleop_override(False)  # a routine's end arms it again
        for duty, flag, limit in ((-0.15, "lower", lower), (0.15, "upper", upper)):
            x = (limit + 2000 + (100 if duty < 0 else -100)) / END
            b.teleop["cmd"] = [0.0, 0.0, duty] + [0.0] * 15
            b.rig.boards.joint(1, 2).x = x  # 100 counts from the limit
            wait_for(lambda: knee_state(b)[flag] and knee_state(b)["duty"] == 0.0, 5.0)
            time.sleep(0.2)
            stopped = knee_state(b)
            assert stopped["duty"] == 0.0
            assert 0 <= (stopped["hall"] - limit) * (1 if duty > 0 else -1) < 50, "at the limit, short of the end"
        b.teleop["cmd"] = None
        wait_for(lambda: b.confirmed() == "confirmed", 2.0)
        assert home(b) == 0, "the limits went off for the curl"
        state = knee_state(b)
        assert state["homed_this_boot"] is True and state["curl_home_count"] == last(b)["result"]["home"]
        assert last(b)["result"]["limits"] == pytest.approx([lower, upper], abs=2), "from the travel on file"


def test_a_stop_mid_home_leaves_no_home_on_the_rig(tmp_path, capsys):
    with knee_hal(tmp_path) as b:
        assert home(b) == 0
        held = last(b)["result"]["home"]
        assert knee_state(b)["curl_home_count"] == held

        def stop_mid_curl() -> None:
            wait_for(lambda: abs(b.rig.boards.joint(1, 2).duty) > 0, 5.0)
            ack = with_tool(b, lambda link: link.request("stop"))
            assert ack and ack["ok"]

        stopper = threading.Thread(target=stop_mid_curl, daemon=True)
        stopper.start()
        assert home(b) == 1
        stopper.join(5.0)
        end, state = last(b), knee_state(b)
        assert b.mode() == "stopped"
    out = capsys.readouterr()
    assert end["latched"] and end["reason"] == "STOP" and end["result"]["last_home"] == held
    assert state["homed_this_boot"] is False and state["curl_home_count"] is None
    assert "confirmed off:" in out.out and "NOT homed" in out.err and "wasn't put back" in out.err


# --- one push of the current test, and its ladder (P3b) ---------------------------------------


@pytest.fixture
def press_plant(knee_plant, tmp_path) -> Callable[..., Hal]:
    """``knee_plant`` near its curl end and homed there, with a run log. ``b.sent`` is every
    (duty, VREF) the knee was stepped with; the stop holds a push's load, as the real screw does."""

    def make(x: float = 0.95, *, last: int | None = END, **kw: Any) -> Hal:
        b = knee_plant(x, last=last, log_root=tmp_path / "logs", **{"screw_holds": True, **kw})
        b.sent = []
        b.also = lambda knee: None  # what else happens after each step

        def hook(knee: Knee) -> None:
            b.sent.append((knee.duty, b.ctx.vref_mv[3]))
            b.also(knee)

        b.joints[3].hook = hook
        return b

    return make


def push(b, vref_mv: int, **args: Any) -> dict[str, Any]:
    """One ``press`` run of leg 1, rested before it; how it ended."""
    b.wait(15.0)
    return b.run_routine(b, "press", {"leg": 1, "vref_mv": vref_mv, **args})[1]


def ladder(b, ask: Callable[[str], str] = yes) -> int:
    return with_tool(b, lambda link: tool.cmd_press_ladder(link, 1, ask))


def let_go(b, ask: Callable[[str], str] = yes) -> int:
    return with_tool(b, lambda link: tool.cmd_press_release(link, 1, ask))


def driven_s(b: Hal, duty: float) -> float:
    return sum(sent == duty for sent, _vref in b.sent) * 0.02


def stop_when(b: Hal, when: Callable[[Knee], bool]) -> None:
    """A STOP once, after the first step where *when* holds."""

    def also(knee: Knee) -> None:
        if when(knee):
            b.also = lambda knee: None
            raise RoutineLatch("STOP")

    b.also = also


def test_what_a_press_refuses_to_start_with(press_plant):
    for bad, why in (
        ({"leg": 7, "vref_mv": 400}, "leg must be"),
        ({"leg": 1}, "vref_mv must be"),
        ({"leg": 1, "vref_mv": 0}, "vref_mv must be"),
        ({"leg": 1, "vref_mv": 3001}, "vref_mv must be"),
        ({"leg": 1, "vref_mv": 400, "release": 1}, "release must be"),
        ({"leg": 1, "vref_mv": 400, "duty": 1.0}, "unknown argument"),
    ):
        with pytest.raises(ValueError, match=why):
            Press(bad)
    for homed, pot, ends, why in (
        (None, 178, HIP_100, "isn't homed"), (END, 9, HIP_100, "pot"), (END, 178, None, "no ends on file"),
        (END, 258, HIP_100, "82.0 mm above fully in"), (END, 182, HIP_80, "82.0 mm above fully in"),
    ):
        b = press_plant(last=homed, pot=pot, ends=ends)
        end = push(b, 400)
        assert end["planned"] and not end["result"]["ok"] and why in end["result"]["reason"]
        assert b.ctx.requests == [] and b.joints[3].x == 0.95 and not end["result"]["changed"]
        assert push(b, 400, release=True)["result"]["backed_off"] is True, "a release is the only way out"


@pytest.mark.parametrize("vref_mv, limits_on", [(400, 1), (3000, 1), (3000, 0)])
def test_a_push_backs_off_and_leaves_the_home_and_the_limits_as_they_were(press_plant, vref_mv, limits_on):
    b = press_plant(stop_give_counts_per_a=5.0)
    b.ctx.ram[3].update({ENABLED: limits_on, LOWER: 50, UPPER: 1495})
    limit = vref_mv * KNEE.ma_per_vref_mv

    def ripple(knee: Knee) -> None:  # 100 mA down every other step, and an inrush for the first 0.6 s
        assert not knee.duty or not b.ctx.ram[3][ENABLED], "driven with the board's limits on"
        if knee.duty == 1.0:
            low = len(b.sent) % 2 * 100
            knee._current_ma = 20_000 if driven_s(b, 1.0) < 0.6 else limit - low

    b.also = ripple
    end = push(b, vref_mv)
    result = end["result"]
    assert end["planned"] and result["ok"] and result["backed_off"] is True, result["reason"]
    assert driven_s(b, 1.0) == pytest.approx(1.0) and 0 < driven_s(b, -1.0) <= 1.0
    assert {vref for duty, vref in b.sent if abs(duty) == 1.0} == {vref_mv}
    assert {(duty, vref) for duty, vref in b.sent if 0 < abs(duty) < 1.0} == {(0.5, 400)}, "the curl"
    found = result["push"]
    assert found["low_ma"] == pytest.approx(limit - 100, abs=1) and found["high_ma"] == pytest.approx(limit, abs=1)
    assert found["low_ma"] <= found["current_ma"] <= found["high_ma"] and found["end_class"] == "mechanical"
    assert found["past_home"] == pytest.approx(5.0 * limit / 1000, abs=1) and found["end_count"] == END + found["past_home"]
    assert result["back_off"]["counts"] >= 150 and b.joints[3].hall <= found["end_count"] - 150
    assert b.ctx.homes == {1: END} and board_limits(b) == (limits_on, 50, 1495) and b.ctx.vref_mv[3] == SAVED_VREF_MV
    assert result["limits_reason"] == (None if limits_on else "off")


@pytest.mark.parametrize("make, why", [
    ({"last": END + 80}, None), ({"last": END + 81}, "81 counts short of the home"),
    ({"last": END - 100}, None), ({"last": END - 101}, "101 counts past the home"),
    ({"high_end": "switch"}, "as at a switch"),
])
def test_a_curl_that_doesnt_end_at_the_home_is_not_pushed(press_plant, make, why):
    b = press_plant(**make)
    result = push(b, 400)["result"]
    home_was = make.get("last", END)
    assert b.ctx.homes == {1: home_was} and board_limits(b)[0] == 1 and b.ctx.vref_mv[3] == SAVED_VREF_MV
    assert result["ok"] is result["pushed"] is (why is None)
    if why:
        assert why in result["reason"] and driven_s(b, 1.0) == 0 and result["backed_off"] is None
    else:  # from where the push ended, too, when that is short of the home
        assert result["backed_off"] is True and result["back_off"]["counts"] >= 150


def give(counts: float) -> dict[str, Any]:
    return {"stop_give_counts_per_a": counts / 9.9}  # 9.9 A at 3000 mV


@pytest.mark.parametrize("make, pot, why", [
    (give(150), None, None), (give(200), None, None), (give(201), None, "201 counts past its home"),
    ({}, 193, None), ({}, 194, "the hip (1.2) moved"), ({}, 162, "the hip (1.2) moved"), ({}, 258, "pot"),
    ({"ends": HIP_100, "pot": 245}, 230, None),  # from 78 mm out
    ({"ends": HIP_80, "pot": 173}, 163, None), ({"ends": HIP_80, "pot": 173}, 162, "the hip (1.2) moved"),
])
def test_a_push_that_gives_stops_in_that_tick_and_latches_backed_off(press_plant, monkeypatch, make, pot, why):
    b = press_plant(**make)
    ticks: list[tuple[int, int, float]] = []  # the count and the hip's pot as the routine saw them, the duty it sent

    class Watched(Press):
        def tick(self, now, elapsed, state):
            joints = state["boards"][0]["joints"]
            ticks.append((joints[2]["hall"], joints[1]["pot"], 0.0))
            grid = super().tick(now, elapsed, state)
            ticks[-1] = (*ticks[-1][:2], 0.0 if grid is None else grid[0][2])
            return grid

    def move_hip(knee: Knee) -> None:
        if pot is not None and driven_s(b, 1.0) > 0.5:
            b.joints[2].params = hip(pot)

    monkeypatch.setitem(REGISTRY, "press", Watched)
    b.also = move_hip
    end = push(b, 3000)
    result = end["result"]
    assert result["backed_off"] is True and b.joints[3].hall <= END - 150, "clear of the home, with the hip still out of place"
    assert b.ctx.homes == {1: END} and board_limits(b)[0] == 1 and b.ctx.vref_mv[3] == SAVED_VREF_MV
    if why is None:
        assert end["planned"] and result["ok"]
        return
    assert end["latched"] and why in end["reason"] and why in result["push"]["cut_short"] and not result["ok"]
    seen = next(i for i, (count, at, _duty) in enumerate(ticks) if count > END + 200 or at == pot)
    assert ticks[seen - 1][2] == 1.0 and ticks[seen][2] == 0.0
    assert all(duty <= 0.0 for _count, _pot, duty in ticks[seen:])


@pytest.mark.parametrize("vref_mv, limit_s", [(1000, 5.0), (1001, 1.0), (3000, 1.0)])
@pytest.mark.parametrize("release, a_hip", [(False, {}), (True, {}), (True, {"pot": 0, "ends": None})])  # a release never looks at the hip
@pytest.mark.parametrize("moves, covers", [(0, False), (149, False), (150, True)])
def test_a_back_off_short_of_150_latches_and_counts_as_loaded(press_plant, release, a_hip, moves, covers, vref_mv, limit_s):
    b = press_plant(1.0 if release else 0.95, screw_holds=False, **a_hip)

    def block(knee: Knee) -> None:
        if knee.duty < 0:  # an end of travel in its way: at the count it has covered *moves* at
            knee.x = max(knee.x, 1.0 - moves / END)

    b.also = block
    end = push(b, vref_mv, release=release)
    result = end["result"]
    assert end["latched"] is not covers and result["ok"] is covers and result["backed_off"] is covers
    if covers:
        return
    assert "may still be loaded" in end["reason"] and driven_s(b, -1.0) == pytest.approx(limit_s)
    assert b.ctx.vref_mv[3] == vref_mv, "so the joint is masked to the sticks"


def test_a_deep_push_that_only_comes_back_to_the_home_is_still_loaded(press_plant):
    """150 past the home, and stopped at it on the way back: that is 150 counts of movement, but the home
    is itself pressed."""
    b = press_plant(**give(150))
    b.also = lambda knee: setattr(knee, "x", max(knee.x, 1.0)) if knee.duty < 0 else None
    end = push(b, 3000)
    assert end["result"]["back_off"]["counts"] == pytest.approx(150, abs=1)
    assert end["latched"] and end["result"]["backed_off"] is False and "may still be loaded" in end["reason"]


def test_the_ladder_on_a_knee_as_slow_and_soft_as_the_robots(press_plant):
    """The front-right knee of 2026-12-27: over 2 s to come back 150 counts at 400 mV. Every push it
    survives ends clear of the home, and the first one past 200 stops, backs off and latches."""
    b = press_plant(last=None, **{f.name: getattr(PRESETS["dragging-knee"], f.name) for f in fields(KNEE)})
    assert home(b) == 0
    at = b.ctx.homes[1]
    for vref_mv in ALL:
        b.sent.clear()
        end = push(b, vref_mv)
        result = end["result"]
        assert result["backed_off"] is True and b.joints[3].hall <= at - 150, vref_mv
        if vref_mv == 400:
            assert 2.0 < driven_s(b, -1.0) < 5.0
        if end["latched"]:
            break
    assert "the leg is giving" in end["reason"] and result["push"]["past_home"] > 200 and vref_mv > 1000


def test_backed_off_is_true_to_the_leg_whatever_tick_a_stop_comes_at(press_plant):
    """A STOP after every third tick of a push: the result says loaded from the first tick it drives
    to the one that has seen the 150, and what the board's limits are."""
    seen = set()
    for stop_at in range(1, 3000, 3):
        b = press_plant()
        stop_when(b, lambda knee: len(b.sent) == stop_at)
        end = push(b, 1000)
        result = end["result"]
        pushed = driven_s(b, 1.0) > 0
        covered = END - b.joints[3].hall if driven_s(b, -1.0) else 0
        seen.add(result["backed_off"])
        assert result["pushed"] is pushed
        # The back-off's drive ends in the tick that has seen the 150, up to 50 ms after the knee is there.
        shown = covered >= 150 and b.sent[-1][0] == 0.0
        assert result["backed_off"] is (shown if pushed else None), stop_at
        assert {None: 1, "off": 0, "not turned off": 1}[result["limits_reason"]] == board_limits(b)[0]
        if end["planned"]:
            break
    assert end["planned"] and seen == {None, False, True}


def test_a_second_push_waits_and_never_follows_a_loaded_one(press_plant):
    b = press_plant()
    assert push(b, 700)["result"]["ok"]
    b.clock += 14.9
    soon = b.run_routine(b, "press", {"leg": 1, "vref_mv": 700})[1]["result"]
    assert not soon["ok"] and "14.9 s ago" in soon["reason"] and not soon["changed"]
    stop_when(b, lambda knee: knee.duty == 1.0)
    assert push(b, 2000)["latched"]
    for _ in range(2):  # the refusal is now the press before it: still refused
        refused = push(b, 400)["result"]
        assert not refused["ok"] and "--release first" in refused["reason"]
        assert refused["backed_off"] is False and not refused["pushed"] and not refused["changed"]
    # The HAL answers with the push that loaded the leg, not with the ones refused since.
    data = b.request("last_press", leg=1)["data"]
    assert data["push"]["vref_mv"] == 2000 and data["push"]["backed_off"] is False
    assert b.request("last_press", leg=2)["data"] == {"push": None, "age_s": None}
    b.also = lambda knee: setattr(knee, "x", 1.0)  # the release doesn't move it: still loaded
    assert let_go(b) == 1 and b.request("last_press", leg=1)["data"]["push"]["backed_off"] is False
    b.also = lambda knee: None
    assert let_go(b) == 0 and last(b)["args"]["vref_mv"] == 2000
    assert b.request("last_press", leg=1)["data"]["push"]["backed_off"] is True
    assert push(b, 700)["result"]["ok"]


@pytest.mark.parametrize("then", ["a STOP", "a board reset", "a HAL restart", "the HAL died mid-push"])
def test_a_loaded_leg_is_said_and_released_at_the_push_that_loaded_it(press_plant, tmp_path, monkeypatch, capsys, then):
    b = press_plant()
    stop_when(b, lambda knee: b.sent[-1] == (1.0, 700))
    asked: list[str] = []
    monkeypatch.setattr(tool, "PRESS_LADDER_MV", (700,))
    b.log_ends = then != "the HAL died mid-push"
    assert ladder(b) == 1
    err = capsys.readouterr().err
    assert "LOADED" in err and "press 1 --release" in err and "masked to the sticks" in err
    knee = b.joints[3]
    if then != "a STOP":  # the board's RAM goes back to its flash, or the HAL's memory is lost: so is the home
        if then == "a board reset":
            b.ctx.reboots += 1
            b.ctx.ram = {j: dict(f) for j, f in b.ctx.flash.items()}
            b.ctx.ram[3].update({ENABLED: 1, LOWER: 50, UPPER: 1495})  # saved on, for a count now gone
            knee.lose_encoder_zero()
            b.ctx.homes.clear()
        else:
            b.commanders.liveness.close()
            b = Hal(tmp_path / "calibration.json", b.joints, tmp_path / "logs")
            b.sent = []
            monkeypatch.setattr(tool, "run_routine", b.run_routine)
            monkeypatch.setattr(tool, "_wait", b.wait)
            knee.hook = lambda k: b.sent.append((k.duty, b.ctx.vref_mv[3]))
    try:
        runs, at = len(b.runs), knee.hall
        assert ladder(b, lambda p: asked.append(p) or "y") == 1
        assert asked == [] and len(b.runs) == runs, "refused before it asks or drives anything"
        assert let_go(b, lambda p: asked.append(p) or "n") == 1 and len(b.runs) == runs
        assert "700 mV" in asked[0] and "LOADED" in capsys.readouterr().err
        b.sent.clear()
        assert let_go(b) == 0
        said = capsys.readouterr()
        unhomed = then != "a STOP"
        assert ("still counts as LOADED" in said.err and "Nobody touches it" in said.err) is unhomed and ("the leg is backed off" in said.out) is not unhomed
        assert {s for s in b.sent if s[0]} == {(-1.0, 700)} and at - knee.hall >= 150
        assert last(b)["result"]["backed_off"] is True and board_limits(b)[0] == 0 and b.ctx.vref_mv[3] == SAVED_VREF_MV
        assert b.request("last_press", leg=1)["data"]["push"]["backed_off"] is True
    finally:
        if "HAL" in then:
            b.close()


def step_vrefs(b: Hal) -> list[int]:
    return [run["args"]["vref_mv"] for run in b.runs]


ALL = [400, 700, 1000, 1350, 1700, 2000, 2350, 2700, 3000]


def stalls_once(b: Hal) -> None:
    """The motor stalls at 5 A, and no longer once the 2000 mV step (6.6 A) is repeated."""
    b.also = lambda knee: setattr(knee, "params", replace(knee.params, stall_ma=5000 if len(b.runs) < 6 else None))


def switch_at(vref_mv: int) -> Callable[[Hal], None]:
    """The actuator's own end switch opens under that push."""

    def setup(b: Hal) -> None:
        def also(knee: Knee) -> None:
            if b.sent[-1] == (1.0, vref_mv):
                knee._current_ma = 0

        b.also = also

    return setup


@pytest.mark.parametrize("make, setup, code, vrefs, why", [
    ({}, None, 0, ALL, "it ran to 3000 mV"),
    ({"stall_ma": 5000}, None, 0, ALL[:6] + [2000], "the motor's own stall"),
    ({}, stalls_once, 0, ALL[:6] + ALL[5:], "it ran to 3000 mV"),
    ({}, switch_at(1350), 0, ALL[:4], "end switch cut"),
    ({}, lambda b: stop_when(b, lambda k: b.sent[-1] == (1.0, 1700)), 1, ALL[:5], "didn't end as planned"),
    (give(240), None, 1, ALL[:8], "didn't end as planned"),
    ({}, lambda b: setattr(b, "also", lambda k: len(b.runs) == 2 and setattr(b.joints[2], "params", hip(5))), 1, ALL[:3], "didn't end as planned"),
], ids=["to the top", "stall", "a repeat that rises", "end switch", "a STOP", "the leg gives", "a refusal"])
def test_how_the_ladder_ends(press_plant, monkeypatch, capsys, make, setup, code, vrefs, why):
    b = press_plant(**make)
    if setup:
        setup(b)
    starts, asked = [], []
    run = b.run_routine

    def timed(*args: Any, **kw: Any) -> Any:
        starts.append((b.clock, b.ended_at if b.runs else None))
        return run(*args, **kw)

    monkeypatch.setattr(tool, "run_routine", timed)
    assert ladder(b, lambda p: asked.append((p, len(b.runs))) or "y") == code
    out = capsys.readouterr()
    assert step_vrefs(b) == vrefs and why in out.out + out.err
    assert all(start - ended >= 15.0 for start, ended in starts[1:])
    # Two questions before the first, then one before each push above 1000 mV, repeats included.
    assert [n for _p, n in asked[:2]] == [0, 0]
    assert [n for _p, n in asked[2:]] == [n for n, vref in enumerate(vrefs) if vref > 1000]
    for prompt, n in asked[2:]:
        before = b.runs[n - 1]["result"]["push"]
        assert f"{before['current_ma']} mA" in prompt and f"{before['past_home']:+d} counts" in prompt and "mm" in prompt
    assert ("LOADED" in out.err) is (last(b)["result"]["backed_off"] is False)
    assert ("CUT SHORT" in out.out) is (make == give(240))


@pytest.mark.parametrize("no_at, vrefs, code", [(0, [], 1), (1, [], 1), (2, ALL[:3], 0), (3, ALL[:4], 0)])
def test_the_ladder_drives_nothing_past_a_no(press_plant, no_at, vrefs, code):
    b = press_plant()
    answers = iter(["y"] * no_at + ["n"])
    assert ladder(b, lambda _p: next(answers)) == code
    assert step_vrefs(b) == vrefs


def test_the_ladder_doesnt_start_on_a_hal_that_would_weaken_its_pushes(press_plant, capsys):
    b = press_plant()
    b.routine_cap = 0.3
    assert ladder(b, lambda _p: pytest.fail("asked")) == 1
    assert b.runs == [] and "caps a routine's duty at 0.3" in capsys.readouterr().err


@pytest.mark.parametrize("log", ["off", "down", "empty"])
def test_with_no_readable_log_nothing_is_pushed_or_released(press_plant, knee_plant, capsys, log):
    b = knee_plant(1.0, last=END) if log == "off" else press_plant(1.0)
    if log == "down":
        assert push(b, 400)["result"]["ok"]
        b.log._go_down("the disk is full")
    runs = len(b.runs)
    asked: list[str] = []
    assert let_go(b, lambda p: asked.append(p) or "y") == 1
    if log != "empty":  # no push in the logs is fine for a ladder
        assert ladder(b, lambda p: asked.append(p) or "y") == 1
    assert asked == [] and len(b.runs) == runs and "not started" in capsys.readouterr().err


def test_the_ladder_stops_when_the_log_goes_down_while_it_asks(press_plant, capsys):
    b = press_plant()
    asked: list[str] = []

    def ask(prompt: str) -> str:
        asked.append(prompt)
        if len(asked) == 3:
            b.log._go_down("events cap reached")
        return "y"

    assert ladder(b, ask) == 1
    assert step_vrefs(b) == ALL[:3] and "no push" in capsys.readouterr().err


@pytest.mark.parametrize("stopped, answers, says", [
    (True, True, "wasn't backed off"), (True, False, "isn't known"), (False, True, None),
])
def test_a_push_whose_end_isnt_seen_counts_as_loaded_unless_the_hal_says_otherwise(press_plant, monkeypatch, capsys, stopped, answers, says):
    """The connection closed, or the state didn't say: the tool has no result to go by."""
    b = press_plant()
    if stopped:
        stop_when(b, lambda knee: knee.duty == 1.0)
    request = b.request

    def unseen(*args: Any, **kw: Any) -> Any:
        b.run_routine(*args, **kw)
        if not answers:
            monkeypatch.setattr(b, "request", lambda name, **f: None if name == "last_press" else request(name, **f))
        return 1, None

    monkeypatch.setattr(tool, "run_routine", unseen)
    assert ladder(b) == 1
    err = capsys.readouterr().err
    assert ("LOADED" in err and says in err) if says else "LOADED" not in err


def test_record_full_writes_a_push_that_ended_ok_beside_the_seek_pair(press_plant):
    b = press_plant()
    stop_when(b, lambda knee: b.sent[-1] == (1.0, 1700))
    assert ladder(b) == 1
    before = b.doc()
    record = lambda vref, ask=yes: with_tool(b, lambda link: tool.cmd_record_full(link, vref, ask))  # noqa: E731
    assert record(1700) == 1 and record(1200) == 1 and record(1350, lambda _p: "n") == 1
    assert b.doc() == before
    assert record(700) == 0, "past the newest four results"
    wrote = b.doc()["types"]["yh8"]
    assert (wrote.pop("full_vref_mv"), wrote.pop("full_duty")) == (700, 1.0)
    full, run = wrote.pop("full"), b.runs[1]
    assert full["run"] == run["run"] and full["joint"] == "1.3" and full["current_ma"] == run["result"]["push"]["current_ma"]
    for doc_ in (wrote, before["types"]["yh8"]):
        for key in ("date", "commit", "run_log"):
            doc_.pop(key)
    assert wrote == before["types"]["yh8"]
    for bad in ("0", "3001"):
        with pytest.raises(SystemExit):
            tool.parse_args(["record", "full", "--vref", bad])


def test_a_push_then_a_stop_mid_push_and_its_release_on_the_rig(tmp_path, monkeypatch, capsys):
    """On the boards' own firmware core: the board's limits off for the push and on after it, the
    screw holding the stopped push's load through the latch, and the release from the log."""
    monkeypatch.setattr("firmware.stm.routines.PRESS_REST_S", 0.0)
    for name in ("PRESS_REST_S", "PRESS_REST_MARGIN_S"):
        monkeypatch.setattr(tool, name, 0.0)
    monkeypatch.setattr(tool, "PRESS_LADDER_MV", (1000,))
    with knee_hal(tmp_path, END, screw_holds=True, stop_give_counts_per_a=5.0) as b:
        knee = b.rig.boards.joint(1, 2)
        assert home(b) == 0
        homed = last(b)["result"]["home"]
        since = time.monotonic()
        assert ladder(b) == 0
        result = last(b)["result"]
        assert result["ok"] and result["backed_off"] and result["limits_were_on"] and result["limits_reason"] is None
        assert result["push"]["current_ma"] == pytest.approx(3300, abs=10)
        assert knee_state(b)["curl_home_count"] == homed
        assert b.sdk.config_get(1, 3, ENABLED).value == 1, "the board's own limits are on again"
        rows = [(r.mono, grid(r)[0][2]) for r in b.duty_rows() if r.mono >= since]
        for duty in (1.0, -1.0):
            first = next(i for i, (_t, d) in enumerate(rows) if d == duty)
            zero = next(t for t, d in rows[first:] if d == 0.0)
            assert zero - rows[first][0] <= 1.02, "the zero is out within 1 s of the first frame that drove"

        def stop_mid_push() -> None:
            wait_for(lambda: knee.duty == 1.0 and knee.state == "mechanical", 10.0)
            assert with_tool(b, lambda link: link.request("stop"))["ok"]

        stopper = threading.Thread(target=stop_mid_push, daemon=True)
        stopper.start()
        assert ladder(b) == 1
        stopper.join(5.0)
        assert last(b)["latched"] and last(b)["result"]["backed_off"] is False and knee.held_ma == pytest.approx(3300, abs=10)
        err = capsys.readouterr().err
        assert "LOADED" in err and "masked to the sticks" in err
        assert with_tool(b, lambda link: link.timed("release"))["ok"]
        assert ladder(b) == 1, "refused: the leg is loaded"
        assert let_go(b) == 0
        assert knee.held_ma == 0 and last(b)["args"] == {"leg": 1, "vref_mv": 1000, "release": True}
        assert b.mode() == "teleop"


# --- a hip's lift: inward, over the stroke's cap, to the board's inner limit (P3b) ------------

# A hip with its limits on the board as commissioning saves them, and in its record.
HIP_FIELDS = {"feedback_source": 0, "output_reversed": 0, "current_vref_mv": SAVED_VREF_MV, "normalized_limits": 0,
              "lower_limit": 98, "upper_limit": 545, "travel_limits_enabled": 1}


class Hip(JointModel):
    """A hip under its leg's weight: it moves only from 4.5 A. Its board stops it at the limits in its RAM."""

    def __init__(self) -> None:
        super().__init__(replace(PRESETS["hip"], pot_low=5, pot_span=617, no_load_ma=4500), x=0.27)
        self.ctx: Any = None
        self.holds = True  # whether the board's inner limit works
        self.sag = 0.0  # how far the leg's weight takes it back out when the board cuts the drive, in counts

    @property
    def lower(self) -> bool:
        ram = self.ctx.ram[2]
        return self.holds and bool(ram[ENABLED]) and self.pot <= ram[LOWER]

    def step(self, duty, dt, vref_mv):
        cut = self.lower and duty < 0
        super().step(0.0 if cut else duty, dt, vref_mv)
        if cut:
            self.x += self.sag / self.params.pot_span


@pytest.fixture
def hip_plant(plant, tmp_path) -> Callable[..., Hal]:
    """Leg 1's hip hanging its leg at pot 172; *board* and *record* change what each holds."""

    def make(board: Any = None, record: Any = None) -> Hal:
        file = doc()
        file["joints"]["1.2"] = {**joint_record("sla08"), "fields": HIP_FIELDS, "hip_limits": HIP_100, **(record or {})}
        path = tmp_path / "calibration.json"
        path.write_text(json.dumps(file))
        b = plant(models={2: Hip()}, path=path)
        b.ctx.ram[2] = {ids.config_field_index(2, name): v for name, v in {**HIP_FIELDS, **(board or {})}.items()}
        b.joints[2].ctx = b.ctx
        return b

    return make


@pytest.mark.parametrize("sag", [0, 1.0])
def test_a_hips_lift_stops_at_the_boards_limit(hip_plant, sag):
    """Also when the leg sags a count back each time the board cuts the drive, and no reading shows the limit."""
    b = hip_plant()
    b.joints[2].sag = sag
    assert stroke(b, 2, 1500, 0.5, minus_only=True) == 1
    result = last(b)["result"]
    assert result["reason"] == "- leg: at a board limit" and len(result["legs"]) == 1
    assert 90 <= result["final_count"] <= 99 and put_back(b, 2)


@pytest.mark.parametrize("board, record, why", [
    ({"travel_limits_enabled": 0}, {}, "travel_limits_enabled"),
    ({"lower_limit": 0}, {}, "lower_limit"),
    ({"normalized_limits": 1}, {}, "normalized_limits"),
    ({"output_reversed": 1}, {}, "output_reversed"),
    ({"feedback_source": 1}, {}, "feedback_source"),
    ({}, {"hip_limits": None}, "set the hip's limits"),
    ({}, {"hip_limits": {**HIP_100, "pot_hi": 431}}, "set the hip's limits"),
    ({}, {"fields": None}, "output_reversed"),
    ({}, {"type": "yh8", "feedback": "hall"}, "set the hip's limits"),
])
def test_a_hips_lift_is_refused_unless_its_board_holds_its_limits(hip_plant, board, record, why):
    b = hip_plant(board, record)
    x, ram = b.joints[2].x, dict(b.ctx.ram[2])
    assert stroke(b, 2, 1001, 0.5, minus_only=True) == 1
    result = last(b)["result"]
    assert why in result["reason"] and not result["ok"] and "legs" not in result
    assert b.joints[2].x == x and b.ctx.ram[2] == ram and all(op == ids.CONFIG_OP_GET for op, *_ in b.ctx.requests)


@pytest.mark.parametrize("vref, change", [(1100, {}), (1500, {"jam_x": 0.2}), (1500, {"holds": False})])
def test_a_hips_lift_that_stalls_is_not_at_its_end(hip_plant, vref, change):
    """It can't move the leg; it meets a jam on the way; the board's limit doesn't hold, and it runs on to its own end."""
    b = hip_plant()
    for name, value in change.items():
        setattr(b.joints[2], name, value)
    assert stroke(b, 2, vref, 0.5, minus_only=True) == 1
    result = last(b)["result"]
    assert "stalled" in result["reason"] and "loaded" in result["reason"] and not result["ok"] and "low_end" not in result
    assert result["legs"][0]["stalled_s"] <= 1.05 and put_back(b, 2)


# --- the rehearsal: sitting 1's tool commands, end to end --------------------------------------


@pytest.mark.timeout(240)  # about half a minute: two commissions, a scale and a seek search
def test_rehearsal_on_the_rig(tmp_path, capsys):
    """Commission both joints from the tool, scale the YH8 two ways, seek it, record it, and
    commission it again: its save now boots at the recorded seek VREF (PR 2's decision 2). Each
    YH8 save first checks the SLA08's fields on the board against its record (a SAVE writes the
    whole board): the one run of that check on the firmware."""
    from tests.unit.firmware.stm.test_commission_rig import Eye

    joint, type_name, params, span, vref = PATHS["hall"]
    k = span / 203.2
    with hal(tmp_path, doc(commissioned=False)) as b:
        b.eye = Eye(b)
        try:
            for j, t, v in ((1, "sla08", 600), (joint, type_name, 500)):
                b.eye.since = time.monotonic()
                assert with_tool(b, lambda link: tool.cmd_commission(link, 1, j, t, v, b.eye.ask)) == 0
            code_before = dac(b, joint)  # its saved boot VREF, 500 mV
            run, mid_run, low, mid_count = scale_strokes(b, joint, 1000, span)
            assert stroke(b, joint, 1000, 0.5) == 0
            assert seek(b, joint, run) == 0
            wait_for(lambda: dac(b, joint) == code_before, 1.0)  # the seek search put its VREF back
            seek_run = last(b)["run"]
            assert record_type(
                b, type_name, run=run, mid_run=mid_run, stroke_mm=203.2, rod_minus=100.0,
                rod_plus=calipers(low, low + span, k), rod_mid=calipers(low, mid_count, k), seek_run=seek_run,
            ) == 0
            types = file_doc(b)["types"]
            assert types["yh8"]["seek_vref_mv"] == 400
            # Commissioning pulses from mid-stroke: the seek search left the joint at its + end.
            assert stroke(b, joint, 500, 0.5, to_count=low + HALL_SPAN // 2) == 0
            assert with_tool(b, lambda link: tool.cmd_cal_void(link, 1, joint, b.eye.ask)) == 0
            b.eye.since = time.monotonic()
            assert with_tool(b, lambda link: tool.cmd_commission(link, 1, joint, type_name, 500, b.eye.ask)) == 0
            rec = file_doc(b)["joints"]["1.2"]
            prompts = list(b.eye.prompts)
        finally:
            b.eye.close()
    assert rec["saved_vref_mv"] == 400 and rec["commissioning_vref_mv"] == 500
    assert rec["fields"]["current_vref_mv"] == 400
    assert "boot VREF 400 mV (the yh8 seek VREF)" in prompts[-1]


def test_the_two_commands_are_checked():
    from firmware.stm import control_msgs as msgs

    good = msgs.cmd("calibration_record", "c1", 1.0, section="types", key="yh8", record={"counts_per_mm": 5.33})
    assert msgs.check_cmd(good) is None
    assert msgs.check_cmd({**good, "section": "joints", "key": "2.3", "record": {"curl_stroke": {"travel": 1545}}}) is None
    for bad in ({"section": "joints"}, {"key": ""}, {"record": [1]}):
        assert "malformed" in msgs.check_cmd({**good, **bad})
    runs = msgs.cmd("routine_results", "c2", 1.0, runs=[1, 2])
    assert msgs.check_cmd(runs) is None
    for bad in ([], [1, 2, 3, 4, 5], [True], ["1"], None):
        assert "malformed" in msgs.check_cmd({**runs, "runs": bad})
