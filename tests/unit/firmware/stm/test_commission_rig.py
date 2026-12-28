"""P3a A6 on the in-process desk rig: the tool's ``commission``, ``cal show`` and ``cal void``,
through the HAL's control socket, commanders and bus owner, to the boards' own firmware core and
the rig's joint model (A9). Each case runs on the pot path (an SLA08 on M1) and the hall path (a
YH8 on M2), as the plan's PR 2 asks.

The operator (``Eye``) answers the tool's questions as Nick would at the bench: from what the
rig's joints did, never from the board's sensors (only an eye catches a motor and sensor both
reversed). The bench harness is ``test_bus_owner_rig``'s; its calibration file starts with no
joint commissioned unless a test says otherwise.

The rig keeps what only the bus owner, the socket and the firmware core show: commissioning end
to end, a swap, the owner's record of whose pulse came before, a STOP mid-pulse, the file's state
as the owner gives it, and ``cal show``/``cal void``. The pulse's report, the operator's other
answers and the save's checks run on the plant (``plant``, ``routine_plant.Hal``): the same tool
and ``Commission`` on a fake clock over the rig's joint models, a board whose config answers as
the firmware core's, and the operator's answers scripted.
"""

from __future__ import annotations

import contextlib
import copy
import json
import os
import shutil
import tempfile
import threading
import time
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable, Iterator

import pytest

from firmware.sim.desk_rig import PRESETS, JointModel, JointModelParams
from firmware.stm import calibration_file as calfile
from firmware.stm import control_tool as tool
from firmware.stm import ids
from firmware.stm.control_link import Commanders
from firmware.stm.control_socket import ControlSocket
from firmware.stm.robot_state import robot_state
from firmware.stm.routines import COMMISSION_FIELDS, Commission

from tests.unit.firmware.stm.routine_plant import FakeCtx, Hal
from tests.unit.firmware.stm.run_log_helpers import wait_for
from tests.unit.firmware.stm.test_bus_owner_rig import bench, grid, log_events

STAMP = {"date": "2026-12-17T00:00:00Z", "commit": "rig", "run_log": None}
# (joint, type, the rig's model, the commissioning VREF that moves it)
PATHS = {
    "pot": (1, "sla08", PRESETS["sla08"], 600),  # an SLA08 needs 1.8 A: 500 mV is too little
    "hall": (2, "yh8", PRESETS["yh8"], 500),
}
LIMIT_FIELDS = ("normalized_limits", "lower_limit", "upper_limit")
FIELD = {name: ids.config_field_index(1, name) for name in COMMISSION_FIELDS + LIMIT_FIELDS}


def empty_doc(**joints: Any) -> dict[str, Any]:
    return {"schema": calfile.SCHEMA, "joints": dict(joints), "types": {}, "units": {}}


class Eye:
    """What the operator sees: every rig joint's position, sampled every 2 ms, and the duty the
    HAL commanded (the SET_DUTY capture), so "+ extended" is judged on the commanded sign."""

    def __init__(self, b) -> None:
        self.b = b
        self.samples: list[tuple[float, dict[tuple[int, int], float]]] = []
        self.prompts: list[str] = []
        self.since = time.monotonic()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        nodes = self.b.rig.boards.layout.nodes
        while not self._stop.is_set():
            xs = {(n, j): self.b.rig.boards.joint(n, j - 1).x for n in nodes for j in ids.JOINT_IDS}
            self.samples.append((time.monotonic(), xs))
            time.sleep(0.002)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(1.0)

    def _x(self, key: tuple[int, int], t: float) -> float:
        before = [xs[key] for when, xs in self.samples if when <= t]
        return before[-1] if before else self.samples[0][1][key]

    def moved(self) -> list[str]:
        out = []
        for key in self.samples[-1][1]:
            seen = [xs[key] for when, xs in self.samples if when >= self.since]
            if seen and max(seen) - min(seen) > 0.002:
                out.append(calfile.joint_key(*key))
        return out

    def plus_extended(self, leg: int, joint: int) -> bool:
        rows = [r for r in self.b.duty_rows() if r.mono >= self.since and grid(r)[leg - 1][joint - 1] > 0]
        assert rows, "no + duty commanded to that joint"
        return self._x((leg, joint), rows[-1].mono + 0.03) > self._x((leg, joint), rows[0].mono)

    def ask(self, prompt: str) -> str:
        self.prompts.append(prompt)
        if prompt.startswith("Which joint moved"):
            moved = self.moved()
            return moved[0] if len(moved) == 1 else "none"
        if prompt.startswith("Did + extend"):
            key = self.moved()[0]
            leg, joint = (int(v) for v in key.split("."))
            answer = "y" if self.plus_extended(leg, joint) else "n"
            self.since = time.monotonic()  # the next pulse is judged on its own
            return answer
        if prompt.startswith(("Save joint", "Save these limits", "Void joint")):
            return "y"
        raise AssertionError(f"unexpected question {prompt!r}")


@contextlib.contextmanager
def hal(tmp_path: Path, calibration: Any = None, **kw: Any) -> Iterator[Any]:
    """The bench (rig, SDK, run log, bus owner) behind the HAL's commanders and control socket,
    released to teleop; ``b.path`` is the socket, ``b.eye`` the operator."""
    doc = empty_doc() if calibration is None else calibration
    with bench(tmp_path, "one", allowed=("commission", "zero_hold"), calibration=doc, **kw) as b:
        commanders = Commanders(b.owner, robot_state=lambda: robot_state(b.sdk), run_log=b.log).start()
        folder = tempfile.mkdtemp(prefix="krc-")  # a socket path must be short
        server = ControlSocket(os.path.join(folder, "c.sock"), commanders).start()
        b.path = server.path
        for joint in (1, 2):
            b.rig.boards.set_joint(1, joint - 1, PATHS["pot" if joint == 1 else "hall"][2], x=0.5)
        b.release_and_override()
        b.eye = Eye(b)
        try:
            yield b
        finally:
            b.eye.close()
            server.close()
            commanders.close()
            shutil.rmtree(folder, ignore_errors=True)


class Operator:
    """The operator off the rig, from a script: the joint being commissioned moved (or *moved*),
    + extended it, and yes to the save."""

    def __init__(self) -> None:
        self.prompts: list[str] = []
        self.joint = ""
        self.moved: str | None = None

    def ask(self, prompt: str) -> str:
        self.prompts.append(prompt)
        if prompt.startswith("Which joint moved"):
            return self.moved or self.joint
        if prompt.startswith(("Did + extend", "Save joint", "Save these limits", "Void joint")):
            return "y"
        raise AssertionError(f"unexpected question {prompt!r}")


@pytest.fixture
def plant(tmp_path, monkeypatch) -> Iterator[Callable[..., Hal]]:
    """Makes the HAL the tool's commands run against with no rig (``routine_plant.Hal``): the
    real ``Commission`` on a fake clock over the rig's SLA08 (M1) and YH8 (M2) at mid-stroke
    (*models* replaces either), a board whose config answers as the firmware core's, and a
    calibration file holding *calibration* (none commissioned by default; *unset*: no file).
    ``b.eye`` is the scripted operator."""
    made: list[Hal] = []

    def make(calibration: Any = None, *, models: dict[int, JointModelParams] | None = None, unset: bool = False) -> Hal:
        path = None
        if not unset:
            path = tmp_path / "calibration.json"
            path.write_text(json.dumps(empty_doc() if calibration is None else calibration))
        params = {1: PATHS["pot"][2], 2: PATHS["hall"][2], **(models or {})}
        made.append(Hal(path, {joint: JointModel(p, 0.5) for joint, p in params.items()}))
        made[-1].eye = Operator()
        monkeypatch.setattr(tool, "run_routine", made[-1].run_routine)
        return made[-1]

    yield make
    for b in made:
        b.close()


def with_tool(b, fn) -> int:
    if isinstance(b, Hal):
        return fn(b)
    link = tool.Link.open_socket(b.path)
    try:
        return fn(link)
    finally:
        link.close()


def commission(b, joint: int, type_name: str, vref: int) -> int:
    if isinstance(b, Hal):
        b.eye.joint = f"1.{joint}"
    else:
        b.eye.since = time.monotonic()
    return with_tool(b, lambda link: tool.cmd_commission(link, 1, joint, type_name, vref, b.eye.ask))


def record(b, key: str) -> dict[str, Any] | None:
    store = b.store if isinstance(b, Hal) else b.owner.calibration
    return store.current.calibration.doc["joints"].get(key)


def masked(b) -> dict[str, str]:
    return b.owner.status()["calibration"]["masked"]


def saved_field(b, joint: int, name: str) -> int:
    if isinstance(b, Hal):
        return b.ctx.flash[joint].get(FIELD[name], 0)
    return b.rig.boards.saved_config(1)[joint][FIELD[name]]


def saves(b: Hal) -> int:
    """The SAVEs board 1 was asked for, on the plant."""
    return [r[0] for r in b.ctx.requests].count(ids.CONFIG_OP_SAVE)


def phases(b: Hal) -> list[str]:
    """The commission phases the tool ran, on the plant."""
    return [r["args"]["phase"] for r in b.runs]


def ok_record_fields(type_name: str, reversed_: int, vref: int) -> dict[str, int]:
    return {
        "feedback_source": 0 if type_name == "sla08" else 1,
        "output_reversed": reversed_,
        "travel_limits_enabled": 0,
        "current_vref_mv": vref,
    }


# --- commissioning, end to end ----------------------------------------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_commission_end_to_end(tmp_path, capsys, path):
    joint, type_name, _, vref = PATHS[path]
    key = f"1.{joint}"
    with hal(tmp_path) as b:
        assert key in masked(b) and masked(b)[key] == "not commissioned"
        writes = b.rig.boards.config_writes(1)
        assert commission(b, joint, type_name, vref) == 0
        out = capsys.readouterr().out
        rec = record(b, key)
        wait_for(lambda: key not in masked(b), 1.0)
        assert b.rig.boards.config_writes(1) == writes + 1, "one SAVE"
        saved = {name: saved_field(b, joint, name) for name in COMMISSION_FIELDS}
        dac = robot_state(b.sdk)["boards"][0]["joints"][joint - 1]["dac_code"]
        assert b.mode() == "teleop"
        log_dir = b.log.dir
    want = ok_record_fields(type_name, 0, vref)
    assert rec["fields"] == want and saved == want
    assert rec["saved_vref_mv"] == rec["commissioning_vref_mv"] == vref
    assert rec["type"] == type_name and rec["feedback"] == path
    assert rec["operator"] == {"moved": key, "plus_extends": True}
    assert [p["sign"] for p in rec["pulses"]] == [1, -1]
    assert rec["pulses"][0]["delta"][path] > 0 > rec["pulses"][1]["delta"][path]
    assert rec["commit"] == "unknown" and rec["date"]  # stamped by the store's writer
    assert dac == calfile.vref_dac_code(vref), "the board boots at the VREF the record says"
    assert "+0.3 pulse" in out and "-0.3 pulse" in out and "read back" in out and "saved and recorded" in out
    ends = log_events(log_dir, "routine_end")
    assert [(e["name"], e["latched"], e["result"]["phase"], e["result"]["ok"]) for e in ends] == [
        ("commission", False, "pulse", True),
        ("commission", False, "save", True),
    ]
    assert [e["what"] for e in log_events(log_dir, "calibration_write")] == ["confirmed"]


def test_the_pulse_reports_pot_hall_and_current_through_each_pulse(plant, capsys):
    b = plant()
    code = with_tool(
        b,
        lambda link: tool.run_commission_phase(
            link, {"phase": "pulse", "leg": 1, "joint": 2, "type": "yh8", "vref_mv": 500, "reversed": 0}, 15.0
        ),
    )
    assert code[0] is None
    result = code[1]["result"]
    assert result["ok"] and result["put_back"] == "OK"
    plus, minus = result["pulses"]
    for pulse in (plus, minus):
        assert pulse["moved"] and pulse["peak_ma"] > 0
        columns = result["trace_columns"]
        assert columns == ["t_s", "pot", "hall", "current_ma", "duty"]
        assert all(len(row) == 5 for row in pulse["trace"])
        assert pulse["trace"][-1][0] >= 0.7 - 0.03  # 0.4 s driven, 0.3 s at zero
    assert plus["delta"]["hall"] > 1 and minus["delta"]["hall"] < -1
    lines = tool.pulse_lines(result)
    assert any("STILL" not in line and "+0.3 pulse" in line for line in lines)


# --- a hip's travel limits (P3b's hip plan) -----------------------------------------------------

# Each model's hip on the rig, its two ends and the limits they give.
HIPS = {
    100: (replace(PRESETS["hip"], pot_low=5, pot_span=617), (5, 622), (98, 545)),
    80: (replace(PRESETS["hip"], pot_low=9, pot_span=422), (9, 431), (72, 378)),
}
LIMITS = {"phase": "limits", "leg": 1, "joint": 2, "model": 100, "pot_lo": 5, "pot_hi": 622, "limit_lo": 98, "limit_hi": 545}


def set_limits(b, model: int = 100, ends: tuple[int, int] | None = None, ask: Any = None) -> int:
    ends = HIPS[model][1] if ends is None else ends
    return with_tool(b, lambda link: tool.cmd_commission_limits(link, 1, model, *ends, ask or b.eye.ask))


def hip_fields(lower: int, upper: int, vref: int = 600) -> dict[str, int]:
    """What the board and the record hold for a hip with its limits set."""
    return {**ok_record_fields("sla08", 0, vref), "normalized_limits": 0, "lower_limit": lower, "upper_limit": upper, "travel_limits_enabled": 1}


@pytest.fixture
def hip_plant(plant) -> Callable[..., Hal]:
    """``plant`` with a hip on joint 2, 60 mm above fully in, commissioned at 600 mV unless *joints* says
    otherwise, and a YH8 knee on joint 3 (commissioned, with a seek pair) homed at 1500 with its limits
    on in the board's RAM only."""

    def make(model: int = 100, **joints: Any) -> Hal:
        doc = empty_doc(**{
            "1.2": {**STAMP, "type": "sla08", "saved_vref_mv": 600, "fields": ok_record_fields("sla08", 0, 600)},
            "1.3": {**STAMP, "type": "yh8", "saved_vref_mv": 100, "fields": ok_record_fields("yh8", 0, 100)}, **joints})
        doc["joints"] = {k: v for k, v in doc["joints"].items() if v is not None}
        doc["types"]["yh8"] = {**STAMP, "seek_vref_mv": 400, "seek_duty": 0.5}
        b = plant(doc, models={2: HIPS[model][0], 3: PRESETS["knee"]})
        b.joints[2].x = 0.3
        for joint, fields in ((2, {"current_vref_mv": 600}), (3, {"feedback_source": 1})):
            b.ctx.ram[joint].update({FIELD[k]: v for k, v in fields.items()})
        b.ctx.flash = copy.deepcopy(b.ctx.ram)
        b.ctx.ram[3].update({FIELD["travel_limits_enabled"]: 1, FIELD["lower_limit"]: 50, FIELD["upper_limit"]: 1495})
        return b

    return make


@pytest.mark.parametrize("model", [100, 80])
def test_a_hips_saved_limits_stop_the_sticks_at_both_ends_after_a_board_reset(tmp_path, capsys, model):
    """On the boards' own firmware core: commissioned, given its limits, the board reset, then driven
    into each limit by the sticks and back out of it."""
    params, ends, (lower, upper) = HIPS[model]
    with hal(tmp_path) as b:
        b.rig.boards.set_joint(1, 1, replace(params, vmax_stroke_s=1.0), x=0.5)
        assert commission(b, 2, "sla08", 600) == 0
        before = record(b, "1.2")
        assert set_limits(b, model) == 0
        out = capsys.readouterr().out
        assert f"inner limit: {lower} counts, 30 mm above fully in" in out and f"outer limit: {upper} counts, 25 mm short" in out
        rec = record(b, "1.2")
        assert rec["fields"] == hip_fields(lower, upper) == {name: saved_field(b, 2, name) for name in hip_fields(0, 1)}
        assert rec["hip_limits"] == {"model": model, "pot_lo": ends[0], "pot_hi": ends[1], "limit_lo": lower, "limit_hi": upper}
        assert rec["commissioned"] == {k: before[k] for k in calfile.PROVENANCE}
        assert {k: rec[k] for k in ("type", "saved_vref_mv", "pulses")} == {k: before[k] for k in ("type", "saved_vref_mv", "pulses")}

        b.rig.boards.reboot(1)
        reading = lambda: robot_state(b.sdk)["boards"][0]["joints"][1]  # noqa: E731
        wait_for(lambda: "1.2" not in masked(b) and robot_state(b.sdk)["boards"][0]["reboots"] == 1, 2.0)
        b.owner.teleop_override(False)
        for sign, flag, limit in ((-1, "lower", lower), (1, "upper", upper)):
            b.rig.boards.joint(1, 1).x = (limit - sign * 60 - ends[0]) / params.pot_span  # 60 counts from the limit
            b.teleop["cmd"] = [0.0, sign * 0.3, 0.0] + [0.0] * 15
            wait_for(lambda: reading()[flag] and reading()["duty"] == 0.0, 5.0)
            time.sleep(0.2)
            stopped = reading()
            assert stopped["duty"] == 0.0 and 0 <= (stopped["pot"] - limit) * sign < 20, "at the limit, the stick still held"
            b.teleop["cmd"] = [0.0, -sign * 0.3, 0.0] + [0.0] * 15
            wait_for(lambda: (limit - reading()["pot"]) * sign > 20 and not reading()[flag], 5.0)
        b.teleop["cmd"] = None


@pytest.mark.parametrize("model, ends, want", [
    (100, (5, 622), (98, 545)), (100, (6, 622), (98, 545)), (80, (9, 431), (72, 378)),
    (100, (0, 616), (92, 539)), (100, (20, 636), (112, 559)), (100, (-1, 615), None), (100, (21, 637), None),
    (100, (5, 5 + 586), (93, 518)), (100, (5, 5 + 585), None), (100, (5, 5 + 646), (102, 570)), (100, (5, 5 + 647), None),
    (80, (5, 5 + 404), (66, 358)), (80, (5, 5 + 403), None), (80, (5, 5 + 446), (72, 395)), (80, (5, 5 + 447), None),
    (100, (9, 431), None), (80, (5, 622), None),  # the other model's ends
    (100, (622, 5), None), (100, (True, 617), None), (100, (5.5, 622), None), (90, (5, 622), None),
])
def test_only_ends_that_fit_the_model_give_limits_and_nothing_else_is_saved(hip_plant, capsys, model, ends, want):
    b = hip_plant(80 if model == 80 else 100)
    before = b.doc(), copy.deepcopy(b.ctx.flash)
    assert set_limits(b, model, ends) == (1 if want is None else 0)
    if want is None:
        assert b.eye.prompts == [] and b.runs == [] and "Nothing saved" in capsys.readouterr().err
        assert (b.doc(), b.ctx.flash) == before
    else:
        assert (saved_field(b, 2, "lower_limit"), saved_field(b, 2, "upper_limit")) == want


@pytest.mark.parametrize("hip", [None, {**STAMP, "type": "yh8", "saved_vref_mv": 600, "fields": ok_record_fields("yh8", 0, 600)},
                                 {**STAMP, "type": "sla08", "saved_vref_mv": 600}])
def test_a_joint_that_isnt_a_commissioned_hip_gets_no_limits(hip_plant, hip):
    b = hip_plant(**{"1.2": hip})
    before = b.doc()
    assert set_limits(b) == 1
    assert b.ctx.requests == [] and b.doc() == before and "commission it" in b.runs[-1]["result"]["reason"]


def fails(op: int) -> Callable[[Hal], None]:
    """The board answers *op* with an error, and does nothing."""

    def setup(b: Hal) -> None:
        config = b.ctx.config

        def wrapped(leg, asked, *rest):
            before = copy.deepcopy(b.ctx.flash)
            handle = config(leg, asked, *rest)
            if asked == op:
                b.ctx.flash = before
                b.ctx._replies[handle] = replace(b.ctx._replies[handle], result=ids.CONFIG_RESULT_HARDWARE)
            return handle

        b.ctx.config = wrapped

    return setup


@pytest.mark.parametrize("setup, why, set_any", [
    (lambda b: setattr(b.ctx, "set_fails", FIELD["upper_limit"]), "SET upper_limit", True),
    (fails(ids.CONFIG_OP_SAVE), "SAVE: ", True),
    (fails(ids.CONFIG_OP_LOAD), "LOAD before the save", False),
    (lambda b: b.ctx.flash[2].update({FIELD["output_reversed"]: 1}), "joint 1.2's output_reversed is 1 on the board but 0", False),
    (lambda b: b.ctx.flash[3].update({FIELD["travel_limits_enabled"]: 1}), "joint 1.3's travel_limits_enabled is 1 on the board but 0", False),
    (lambda b: setattr(b.ctx, "flash", None), "board 1 shows NO_CONFIG", False),
    (lambda b: setattr(b.eye, "ask", lambda _p: "n"), None, False),
], ids=["a SET", "the SAVE", "the LOAD", "the hip isn't as recorded", "the knee isn't as recorded", "no config", "a no"])
def test_a_refused_limits_save_leaves_the_board_and_the_record_as_they_were(hip_plant, capsys, setup, why, set_any):
    b = hip_plant()
    setup(b)
    before = b.doc(), copy.deepcopy(b.ctx.flash)
    assert set_limits(b) == 1
    assert (b.doc(), b.ctx.flash) == before and b.ctx.writes == []
    assert any(r[0] == ids.CONFIG_OP_SET for r in b.ctx.requests) is set_any
    if set_any:
        assert b.ctx.requests[-1][0] == ids.CONFIG_OP_LOAD and b.ctx.ram == b.ctx.flash, "the board's RAM too"
    assert why is None or f"the limits refused: {why}" in capsys.readouterr().err


@pytest.mark.parametrize("setup, why", [
    (lambda b: setattr(b.ctx, "alter_next_save", (2, FIELD["lower_limit"], 0)), "lower_limit reads 0 (OK), set 98"),
    (lambda b: setattr(b.ctx, "_void_on_save", True), "its record changed while the board was saving"),
], ids=["the page doesn't hold", "voided meanwhile"])
def test_limits_the_board_took_go_in_no_record_unless_they_read_back_into_the_same_one(hip_plant, capsys, setup, why):
    b = hip_plant()
    setup(b)
    if hasattr(b.ctx, "_void_on_save"):
        config = b.ctx.config

        def wrapped(leg, op, *rest):
            if op == ids.CONFIG_OP_SAVE:
                assert b.request("calibration_void", leg=1, joint=2)["ok"]
                b.ctx.calibration = b.store.current.calibration
            return config(leg, op, *rest)

        b.ctx.config = wrapped
    assert set_limits(b) == 1
    assert why in capsys.readouterr().err and b.ctx.writes == []
    assert "hip_limits" not in (record(b, "1.2") or {})


def test_the_hips_limits_outlive_another_commissioning_and_never_take_the_knees_along(hip_plant):
    b = hip_plant()
    assert set_limits(b) == 0
    assert saved_field(b, 3, "travel_limits_enabled") == 0 and saved_field(b, 3, "lower_limit") == 0, "the knee's, in RAM only"
    limits, hip = {k: saved_field(b, 2, k) for k in hip_fields(0, 1)}, record(b, "1.2")
    assert limits == hip_fields(98, 545)
    assert commission(b, 1, "sla08", 600) == 0
    assert record(b, "1.1") is not None and record(b, "1.2") == hip
    assert {k: saved_field(b, 2, k) for k in limits} == limits


def test_voiding_or_commissioning_the_hip_again_takes_its_ends_so_home_refuses(hip_plant):
    b = hip_plant()

    def home() -> dict[str, Any]:
        return b.run_routine(b, "home", {"leg": 1})[1]["result"]

    assert "no ends on file" in home()["reason"]
    assert set_limits(b) == 0 and home()["ok"]
    assert tool.cmd_cal_void(b, 1, 2, b.eye.ask) == 0
    assert "no ends on file" in home()["reason"]
    assert commission(b, 2, "sla08", 600) == 0
    assert "hip_limits" not in record(b, "1.2") and saved_field(b, 2, "travel_limits_enabled") == 0
    assert "no ends on file" in home()["reason"]
    assert set_limits(b) == 0 and home()["ok"]


# --- the operator's answers -------------------------------------------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_plus_extending_while_the_feedback_falls_stops_and_asks(plant, capsys, path):
    joint, type_name, params, vref = PATHS[path]
    b = plant(models={joint: replace(params, **{f"{path}_sign": -1})})
    before = copy.deepcopy(b.ctx.flash)
    assert commission(b, joint, type_name, vref) == 1
    err = capsys.readouterr().err
    assert b.runs[-1]["result"]["plus_feedback"] == "falls"
    assert record(b, f"1.{joint}") is None
    assert saves(b) == 0, "no SAVE"
    assert b.ctx.flash == before
    assert f"+ extends but the {path} count falls on +" in err and "ask Nick" in err
    assert "swapping the encoder's A and B leads" in err
    assert len(b.eye.prompts) == 2, "it asked which joint and whether + extended, then stopped"
    assert phases(b) == ["pulse"]


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_a_pulse_that_leaves_the_count_still_refuses_to_ask(plant, capsys, path):
    joint, type_name, params, _ = PATHS[path]
    b = plant()
    # pot: an SLA08 at 500 mV (1650 mA, under its 1.8 A); hall: a YH8 at 50 mV (165 mA).
    vref = 500 if path == "pot" else 50
    assert commission(b, joint, type_name, vref) == 1
    err = capsys.readouterr().err
    assert b.runs[-1]["result"]["still"] == [1, -1]
    assert record(b, f"1.{joint}") is None
    assert b.eye.prompts == [], "nothing asked"
    assert phases(b) == ["pulse"]
    assert f"left the {path} count still, so there is nothing to ask" in err
    assert "re-run with a higher --vref, up to 1000" in err


def test_a_different_joint_moving_stops_without_saving(plant, capsys):
    b = plant()
    b.eye.moved = "1.2"
    code = commission(b, 1, "sla08", 600)
    err = capsys.readouterr().err
    assert code == 1 and record(b, "1.1") is None and saves(b) == 0
    assert len(b.eye.prompts) == 1 and phases(b) == ["pulse"]
    assert "you saw 1.2 move, not 1.1" in err


# --- the save's checks ------------------------------------------------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_a_read_back_mismatch_writes_no_record(plant, capsys, path):
    joint, type_name, _, vref = PATHS[path]
    b = plant()
    b.ctx.alter_next_save = (joint, FIELD["current_vref_mv"], 777)
    assert commission(b, joint, type_name, vref) == 1
    err = capsys.readouterr().err
    assert record(b, f"1.{joint}") is None
    assert "the save refused: read-back after the SAVE: current_vref_mv reads 777 (OK), set " + str(vref) in err
    assert "(no record written)" in err
    assert b.ctx.writes == []


def test_the_save_refuses_when_another_joint_differs_from_its_record(plant, capsys):
    b = plant(empty_doc(**{"1.3": {**STAMP, "saved_vref_mv": 777, "fields": {"current_vref_mv": 777}}}))
    assert commission(b, 1, "sla08", 600) == 1
    err = capsys.readouterr().err
    assert saves(b) == 0, "no SAVE"
    assert record(b, "1.1") is None
    assert "joint 1.3's current_vref_mv is 100 on the board but 777 in its record" in err
    assert "cal void 1 3" in err


def test_an_uncommissioned_joints_unsaved_change_is_not_saved(plant):
    """Joint 3's VREF changes in RAM between the pulse and the save (the pulse's put-back LOAD
    would have dropped an earlier one): the save's own LOAD drops it."""
    b = plant()
    vref = FIELD["current_vref_mv"]
    pulse = {"phase": "pulse", "leg": 1, "joint": 1, "type": "sla08", "vref_mv": 600, "reversed": 0}
    assert tool.run_commission_phase(b, pulse, 15.0)[0] is None
    b.ctx.ram[3][vref] = 900  # a SET with no SAVE
    code, last = tool.run_commission_phase(b, {**pulse, "phase": "save", "moved": "1.1", "plus_extends": True, "boot_vref_mv": 600}, 15.0)
    assert code is None and last["result"]["ok"], last["result"]
    assert saved_field(b, 3, "current_vref_mv") == 100, "joint 3's flash value, not its unsaved 900"
    assert b.ctx.ram[3][vref] == 100


def test_a_board_showing_no_config_is_commissioned_from_its_defaults(plant, capsys):
    b = plant()
    b.ctx.flash = None  # erased: the board shows NO_CONFIG, and a LOAD answers NO_SAVED_CONFIG
    b.ctx.ram[3][FIELD["current_vref_mv"]] = 900  # RAM not at the defaults
    assert commission(b, 2, "yh8", 500) == 0
    assert b.ctx.readings()["boards"][0]["node_flags"]["NO_CONFIG"] is False
    rec = record(b, "1.2")
    assert rec["fields"] == ok_record_fields("yh8", 0, 500)
    assert saved_field(b, 1, "current_vref_mv") == saved_field(b, 3, "current_vref_mv") == 100, "the others: defaults"


def test_the_saved_boot_vref_is_the_types_seek_vref_when_recorded(plant, capsys):
    doc = empty_doc()
    doc["types"]["yh8"] = {**STAMP, "seek_vref_mv": 700}
    b = plant(doc)
    assert commission(b, 2, "yh8", 500) == 0
    rec = record(b, "1.2")
    prompts = list(b.eye.prompts)
    assert rec["saved_vref_mv"] == 700 and rec["commissioning_vref_mv"] == 500
    assert rec["fields"]["current_vref_mv"] == 700
    assert "boot VREF 700 mV (the yh8 seek VREF)" in prompts[-1]


def test_a_save_runs_only_after_its_own_clean_pulse(tmp_path):
    """The save checks the routine before it as the bus owner kept it: here a clean pulse by
    another commander. Each rule's other cases: test_each_save_interlock_rule_refuses_before_any_config."""
    save = {"phase": "save", "leg": 1, "joint": 2, "type": "yh8", "vref_mv": 500, "reversed": 0, "moved": "1.2", "plus_extends": True, "boot_vref_mv": 500}
    with hal(tmp_path) as b:
        pulse = {"phase": "pulse", "leg": 1, "joint": 2, "type": "yh8", "vref_mv": 500, "reversed": 0}
        ack, _ = b.start("commission", pulse, owner="tool-1")
        assert ack.ok, ack
        wait_for(lambda: (b.owner.status()["last_routine"] or {}).get("planned"), 5.0)
        b.owner.teleop_override(False)
        ack, _ = b.start("commission", save, owner="tool-2")
        assert ack.ok, ack
        wait_for(lambda: (b.owner.status()["last_routine"] or {}).get("args", {}).get("phase") == "save", 3.0)
        last = b.owner.status()["last_routine"]
        writes = b.rig.boards.config_writes(1)
    assert last["planned"] and last["result"]["ok"] is False
    assert "its pulse was tool-1's, not tool-2's" in last["result"]["reason"]
    assert writes == 1, "only the bench's own SAVE before the owner started"


def test_bad_commission_arguments_refuse_the_start():
    for args, why in [
        ({"phase": "pulse", "leg": 1, "joint": 1, "type": "sla08", "vref_mv": 1001}, "vref_mv must be an integer 1..1000"),
        ({"phase": "pulse", "leg": 1, "joint": 1, "type": "z5d"}, "type"),
        ({"phase": "pulse", "leg": 1, "joint": True, "type": "sla08"}, "joint"),
        ({"phase": "save", "leg": 1, "joint": 1, "type": "sla08", "moved": "1.2", "plus_extends": True}, "saw move"),
        ({"phase": "save", "leg": 1, "joint": 1, "type": "sla08", "moved": "1.1"}, "plus_extends"),
        ({"phase": "save", "leg": 1, "joint": 1, "type": "sla08", "moved": "1.1", "plus_extends": True}, "boot_vref_mv"),
        ({"phase": "pulse", "leg": 1, "joint": 1, "type": "sla08", "boot_vref_mv": 500}, "belong to the save phase"),
        ({"phase": "pulse", "leg": 2, "joint": 1, "type": "sla08"}, "board 2 isn't present"),
        ({**LIMITS, "joint": 3}, "joint must be"),
        ({**LIMITS, "joint": 1}, "joint must be"),
        ({**LIMITS, "limit_lo": 97}, "these ends give 98 and 545, not the 97 and 545 you confirmed"),
        ({**LIMITS, "limit_hi": 546}, "you confirmed"),
        ({**LIMITS, "pot_hi": 431}, "off the 616 of a 100"),
        ({**LIMITS, "vref_mv": 500}, "unknown argument"),
    ]:
        with pytest.raises(ValueError) as refused:
            Commission(args).bind(FakeCtx())
        reason = str(refused.value)
        assert why in reason, (args, reason)
        assert len(reason) < 300, "a short reason, not every allowed value"


# --- cal show, cal void, and a swap -----------------------------------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_void_then_swap(tmp_path, capsys, path):
    """Sitting 2's order: commission a unit, void it before the swap (its joint then gets zero
    from the sticks), swap in a unit wired the other way, commission that one."""
    joint, type_name, params, vref = PATHS[path]
    key = f"1.{joint}"
    with hal(tmp_path) as b:
        assert commission(b, joint, type_name, vref) == 0
        assert record(b, key)["fields"]["output_reversed"] == 0
        wait_for(lambda: key not in masked(b), 1.0)
        capsys.readouterr()
        assert with_tool(b, tool.cmd_cal_show) == 0
        shown = capsys.readouterr().out
        assert with_tool(b, lambda link: tool.cmd_cal_void(link, 1, joint, b.eye.ask)) == 0
        out = capsys.readouterr().out
        assert record(b, key) is None
        wait_for(lambda: masked(b).get(key) == "not commissioned", 1.0)
        # The sticks now send the joint zero.
        b.owner.teleop_override(False)
        cmd = [0.0] * 18
        cmd[joint - 1] = 0.2
        b.teleop["cmd"] = tuple(cmd)
        since = time.monotonic()
        time.sleep(0.3)
        b.teleop["cmd"] = None
        rows = [r for r in b.duty_rows() if r.mono > since]
        assert rows and all(grid(r)[0][joint - 1] == 0 for r in rows)
        # The swap: a unit wired so + retracts, part-way along its stroke.
        b.rig.boards.set_joint(1, joint - 1, replace(params, drive_sign=-1), x=0.4)
        time.sleep(0.3)  # the idle zero
        asked = len(b.eye.prompts)
        assert commission(b, joint, type_name, vref) == 0
        swapped = capsys.readouterr().out
        prompts = b.eye.prompts[asked:]
        rec = record(b, key)
        reversed_saved = saved_field(b, joint, "output_reversed")
        backups = sorted(Path(b.owner.calibration.path).parent.glob("calibration.json.*.bak"))
    assert f'"{key}"' in shown and f"commissioned: {key}" in shown
    assert f"cal void {key}: ok" in out and "previous file kept as" in out
    assert "+ retracted: setting reversal 1 and pulsing again" in swapped
    assert [p.split("?")[0] for p in prompts[:4]] == ["Which joint moved", "Did + extend it"] * 2
    assert len(prompts) == 5 and f"Save joint {key}: {type_name}, feedback {path}, reversal 1," in prompts[4]
    assert rec["fields"]["output_reversed"] == 1 and reversed_saved == 1
    assert len(backups) == 3, "a backup before each of the three writes"


def test_cal_void_of_a_joint_with_no_record_is_refused(tmp_path, capsys):
    with hal(tmp_path) as b:
        assert with_tool(b, lambda link: tool.cmd_cal_void(link, 1, 3, b.eye.ask)) == 1
        assert "joint 1.3 has no record" in capsys.readouterr().err
        ack = with_tool(b, lambda link: link.request("calibration_void", leg=1, joint=3))
        assert not ack["ok"] and "joint 1.3 has no record" in ack["reason"]
        ack = with_tool(b, lambda link: link.request("calibration_void", leg=7, joint=1))
        assert not ack["ok"] and "malformed" in ack["reason"]
        assert b.eye.prompts == []


def test_cal_show_says_when_the_file_is_unset(tmp_path, capsys):
    with hal(tmp_path, calibration=None) as b:
        b.owner.calibration = calfile.CalibrationStore(None)
        assert with_tool(b, tool.cmd_cal_show) == 0
    out = capsys.readouterr().out
    assert "calibration file: unset (KRABBY_CALIBRATION_FILE unset)" in out


def test_commission_command_line():
    with pytest.raises(SystemExit):
        tool.parse_args(["--host", "bench-orin", "commission", "1", "1", "--type", "sla08", "--vref", "1001"])
    with pytest.raises(SystemExit):
        tool.parse_args(["commission", "1", "1", "--type", "sla08"])  # neither --host nor --local
    with pytest.raises(SystemExit):
        tool.parse_args(["--host", "bench-orin", "commission", "1", "4", "--type", "sla08"])
    args = tool.parse_args(["--host", "bench-orin", "commission", "1", "2", "--type", "yh8"])
    assert (args.leg, args.joint, args.actuator, args.vref) == (1, 2, "yh8", 500)
    args = tool.parse_args(["cal", "void", "1", "1", "--host", "bench-orin"])
    assert (args.cal_command, args.leg, args.joint, args.host) == ("void", 1, 1, "bench-orin")
    assert tool.parse_args(["cal", "show"]).cal_command == "show"
    ends = ["--limits", "--model", "100", "--in", "5", "--out", "622"]
    args = tool.parse_args(["--local", "commission", "2", "2", *ends])
    assert (args.limits, args.leg, args.model, args.fully_in, args.fully_out) == (True, 2, 100, 5, 622)
    for bad in (["2", "3", *ends], ["2", "2", *ends[:-2]], ["2", "2", *ends, "--type", "sla08"], ["2", "2", *ends, "--vref", "500"],
                ["2", "2", "--type", "sla08", *ends[1:]], ["2", "2"]):
        with pytest.raises(SystemExit):
            tool.parse_args(["--local", "commission", *bad])


# --- a joint with a record, and the file's state (review round 1) ------------------------------


@pytest.mark.parametrize("path", ["pot", "hall"])
def test_a_joint_with_a_record_must_be_voided_before_it_is_commissioned_again(plant, capsys, path):
    """A joint being commissioned is always uncommissioned, so the sticks never drive it with a
    half-set or stopped config: commissioning a joint that has a record refuses before any
    config request."""
    joint, type_name, _, vref = PATHS[path]
    key = f"1.{joint}"
    b = plant(empty_doc(**{key: {**STAMP, "saved_vref_mv": vref, "fields": ok_record_fields(type_name, 0, vref)}}))
    rec = record(b, key)
    assert commission(b, joint, type_name, vref) == 1
    err = capsys.readouterr().err
    assert b.ctx.requests == [], "no config request"
    assert saves(b) == 0 and record(b, key) == rec
    assert b.eye.prompts == []
    assert f"the pulse refused: joint {key} has a record: void it first (cal void 1 {joint})" in err


def test_a_stopped_pulse_leaves_the_joint_masked(tmp_path, capsys):
    """A STOP mid-pulse skips the pulse's put-back LOAD; the joint has no record (none is
    commissioned in this file), so the sticks still send it zero."""
    with hal(tmp_path) as b:
        b.owner.teleop_override(False)
        pulse = {"phase": "pulse", "leg": 1, "joint": 2, "type": "yh8", "vref_mv": 500, "reversed": 1}
        ack, started = b.start("commission", pulse)
        assert ack.ok, ack
        # Mid-pulse: its SETs are done (reversal 1 in RAM) and + duty is going out.
        wait_for(lambda: any(grid(r)[0][1] > 0 for r in b.duty_rows() if r.mono > started), 3.0)
        b.stop()
        wait_for(lambda: b.mode() == "stopped", 1.0)
        wait_for(lambda: b.confirmed() == "confirmed", 2.0)
        b.release_and_override()
        wait_for(lambda: masked(b).get("1.2") == "not commissioned", 1.0)
        cmd = [0.0] * 18
        cmd[1] = 0.2
        b.teleop["cmd"] = tuple(cmd)
        since = time.monotonic()
        time.sleep(0.3)
        b.teleop["cmd"] = None
        rows = [r for r in b.duty_rows() if r.mono > since]
        last = b.owner.status()["last_routine"]
    assert last["latched"] and last["result"]["ok"] is False
    assert rows and all(grid(r)[0][1] == 0 for r in rows)


def test_commissioning_refuses_a_file_it_could_not_write(tmp_path, capsys):
    """A bad file, as the bus owner gives the routine its state; an unset one:
    test_commissioning_refuses_an_unset_file."""
    with hal(tmp_path) as b:
        path = Path(b.owner.calibration.path)
        path.write_text("{broken")
        b.owner.calibration = calfile.CalibrationStore(path)
        writes = b.rig.boards.config_writes(1)
        configs = len(b.config_rows())
        assert commission(b, 2, "yh8", 500) == 1
        err = capsys.readouterr().err
        assert len(b.config_rows()) == configs and b.rig.boards.config_writes(1) == writes
    assert "the calibration file is bad, so no record could be written" in err


def test_commissioning_refuses_an_unset_file(plant, capsys):
    b = plant(unset=True)
    assert commission(b, 2, "yh8", 500) == 1
    err = capsys.readouterr().err
    assert b.ctx.requests == [] and saves(b) == 0
    assert "the pulse refused: the calibration file is unset, so no record could be written" in err


# --- the routine alone, on a scripted context ------------------------------------------------


def run_routine(routine: Commission, ctx: FakeCtx, seconds: float = 3.0) -> dict[str, Any]:
    routine.bind(ctx)
    now, state = 0.0, {"boards": [{"leg_id": 1, "reboots": 0, "joints": [{}, {}, {}]}]}
    while now < seconds:
        if routine.tick(now, now, state) is None:
            return routine.result()
        now += 0.02
    raise AssertionError("the routine didn't end")


PULSE = {"phase": "pulse", "leg": 1, "joint": 2, "type": "yh8", "vref_mv": 500, "reversed": 0}
SAVE = {**PULSE, "phase": "save", "moved": "1.2", "plus_extends": True, "boot_vref_mv": 500}


def clean_pulse(**changes: Any) -> dict[str, Any]:
    prev = {
        "name": "commission", "run": 1, "owner": "tool-1", "planned": True, "reason": "planned end",
        "ended_age_s": 5.0, "args": dict(PULSE),
        "result": {"ok": True, "reason": "pulsed", "still": [], "plus_feedback": "rises",
                   "minus_feedback": "falls", "reboots": 0, "pulses": []},
    }
    for key, value in changes.items():
        if key in prev["result"] and key not in ("ok", "reason"):
            prev["result"][key] = value
        else:
            prev[key] = value
    return prev


@pytest.mark.parametrize(
    "previous,why",
    [
        (clean_pulse(planned=False, reason="STOP"), "its pulse didn't end cleanly"),
        (clean_pulse(result={**clean_pulse()["result"], "ok": False, "reason": "LOAD"}), "its pulse didn't end cleanly"),
        (clean_pulse(still=[1]), "its pulse left the count still"),
        (clean_pulse(plus_feedback="falls"), "didn't rise on + and fall on -"),
        (clean_pulse(minus_feedback="rises"), "didn't rise on + and fall on -"),
        (clean_pulse(ended_age_s=601.0), "ended more than 600 s ago"),
        (clean_pulse(reboots=1), "board 1 rebooted since its pulse"),
        (clean_pulse(args={**PULSE, "vref_mv": 600}), "wasn't its pulse"),
        (clean_pulse(args={**PULSE, "reversed": 1}), "wasn't its pulse"),
        (clean_pulse(args={**PULSE, "type": "sla08"}), "wasn't its pulse"),
        (clean_pulse(args={**PULSE, "joint": 1}), "wasn't its pulse"),
        (clean_pulse(owner="tool-2"), "its pulse was tool-2's, not tool-1's"),
        (clean_pulse(name="zero_hold"), "wasn't its pulse"),
        (None, "no commissioning pulse came before this save"),
    ],
)
def test_each_save_interlock_rule_refuses_before_any_config(previous, why):
    ctx = FakeCtx(previous=previous)
    result = run_routine(Commission(SAVE), ctx)
    assert result["ok"] is False and why in result["reason"], result["reason"]
    assert ctx.requests == [] and ctx.writes == []


def test_the_save_refuses_a_boot_vref_other_than_the_one_confirmed():
    doc = empty_doc()
    doc["types"]["yh8"] = {**STAMP, "seek_vref_mv": 700}
    ctx = FakeCtx(previous=clean_pulse(), doc=doc)
    result = run_routine(Commission(SAVE), ctx)
    assert result["ok"] is False and "now 700 mV, not the 500 mV you confirmed" in result["reason"]
    assert ctx.requests == []


def test_a_pulse_refused_after_its_first_set_loads_the_config_back():
    ctx = FakeCtx(set_fails=FIELD["travel_limits_enabled"])
    result = run_routine(Commission(PULSE), ctx)
    assert result["ok"] is False and "SET travel_limits_enabled" in result["reason"]
    assert ctx.requests[-1][0] == ids.CONFIG_OP_LOAD and result["put_back"] == "OK"
    ctx = FakeCtx(vref_ready=False)
    result = run_routine(Commission(PULSE), ctx)
    assert result["ok"] is False and "didn't show the DAC code" in result["reason"]
    assert [r[0] for r in ctx.requests] == [ids.CONFIG_OP_SET] * 4 + [ids.CONFIG_OP_LOAD]


def test_a_save_refused_at_its_set_loads_the_config_back():
    ctx = FakeCtx(previous=clean_pulse(), set_fails=FIELD["output_reversed"])
    result = run_routine(Commission(SAVE), ctx)
    assert result["ok"] is False and "SET output_reversed" in result["reason"]
    assert ids.CONFIG_OP_SAVE not in [r[0] for r in ctx.requests]
    assert ctx.requests[-1][0] == ids.CONFIG_OP_LOAD and result["put_back"] == "OK"
