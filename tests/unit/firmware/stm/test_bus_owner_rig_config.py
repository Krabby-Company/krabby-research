"""P3a PR 1 on the in-process desk rig (the boards' real firmware core): config through the bus
owner (A1, A2), the commissioned-joint mask (A4) and the calibration file (A5), each where only the
firmware core shows it: the board's own DAC code, its POT_STUCK latch, the mask on every frame,
and a real store's write reaching the owner. The owner's refusals, the pending request at a
latching end and the caps run on ``test_bus_owner``'s simulated boards.

The harness is ``test_bus_owner_rig``'s: the bench SAVEs every board before the owner starts
(unless a test says not to) and gives the owner a calibration file listing every joint at the
boards' default 100 mV. Times are ``time.monotonic()``, the clock the SDK and the owner stamp
with; the capture sees each frame a little after it was sent.
"""

from __future__ import annotations

import json
import os
import time

from firmware.stm import calibration_file as calfile
from firmware.stm import codec, ids
from firmware.stm.bus_owner import VREF_FIELD
from firmware.stm.robot_state import robot_state

from tests.unit.firmware.stm.run_log_helpers import wait_for
from tests.unit.firmware.stm.test_bus_owner_rig import (
    BOUND_S,
    CAP,
    STEP_S,
    bench,
    calibration_doc,
    grid,
    is_zero,
    log_events,
)

SET = ids.CONFIG_OP_SET


def latch(b) -> str:
    return b.owner.status()["latch"]["reason"]


def duties_after(b, since: float) -> list:
    return [r for r in b.duty_rows() if r.mono >= since]


def near(a: float, b: float) -> bool:
    return abs(a - b) <= STEP_S


# --- config through the owner ----------------------------------------------------------------


def test_vref_set_then_drive_and_the_dac_code_the_board_shows(tmp_path):
    with bench(tmp_path, "one") as b:
        b.release_and_override()
        start = time.monotonic()
        ack, _ = b.start("pulse", {"vref_mv": 150, "hold_s": 30.0})
        assert ack.ok, ack
        wait_for(lambda: b.routine().drove_at is not None, 1.0)
        time.sleep(0.1)
        state = robot_state(b.sdk)["boards"][0]
        rows = b.config_rows()
        first_zero = min(r.mono for r in duties_after(b, start))
        log_dir = b.log.dir
    # The board's own code for 150 mV (its integer formula) is the one the owner waits for.
    assert [j["dac_code"] for j in state["joints"][:2]] == [calfile.vref_dac_code(150)] * 2
    reqs = [codec.decode_config_request(1, r.data) for r in rows]
    assert [(q["op"], q["page"], q["field"], q["value"]) for q in reqs] == [(SET, 1, VREF_FIELD, 150), (SET, 2, VREF_FIELD, 150)]
    assert rows[0].mono > first_zero, "after a zero row"
    replies = log_events(log_dir, "config_reply")
    assert [(e["result"], e["reply_value"]) for e in replies] == [("OK", 150), ("OK", 150)]
    sent = [e for e in log_events(log_dir, "config_request") if e["what"] == "sent"]
    assert len(sent) == 2


# --- a firmware latch on a driven joint ------------------------------------------------------


def test_pot_stuck_latches_on_a_driven_joint_and_ends_the_routine(tmp_path):
    with bench(tmp_path, "one") as b:
        b.release_and_override()
        ack, _ = b.start("pulse", {})
        assert ack.ok, ack
        wait_for(lambda: b.routine().drove_at is not None, 1.0)
        b.rig.boards.set_pot(1, 0, 0)  # the pot reads 0 while joint 1 drives
        wait_for(lambda: b.mode() == "stopped", 3.0)
        assert "board 1 faulted" in latch(b) and "pot_stuck" in latch(b)
        n = len(b.config_rows())
        time.sleep(0.3)
        assert len(b.config_rows()) == n == 2, "only the VREF writes before the drive"


# --- the mask (A4) ---------------------------------------------------------------------------


def test_zero_to_an_uncommissioned_joint_from_teleop_and_from_a_routine(tmp_path):
    with bench(tmp_path, "one", calibration=calibration_doc([(1, 1)])) as b:
        b.teleop["cmd"] = (0.2,) * 18
        b.release_and_override()
        time.sleep(0.2)
        g = grid(b.duty_rows()[-1])
        assert near(g[0][0], 0.2) and g[0][1:] == (0.0, 0.0), g
        assert b.owner.status()["calibration"]["masked"] == {"1.2": "not commissioned", "1.3": "not commissioned"}
        b.teleop["cmd"] = None
        time.sleep(0.3)
        ack, _ = b.start("pulse", {})
        assert ack.ok, ack
        wait_for(lambda: b.routine().drove_at is not None, 1.0)
        time.sleep(0.1)
        g = grid(b.duty_rows()[-1])
        assert near(g[0][0], CAP) and g[0][1:] == (0.0, 0.0), ("joint 2's -1.0 masked", g)
        assert all(grid(r)[0][1:] == (0.0, 0.0) for r in b.duty_rows()), "never anything on 1.2 or 1.3"


# --- the calibration file (A5) ---------------------------------------------------------------


def test_a_confirmed_write_unmasks_at_the_next_tick_and_nothing_is_written_before(tmp_path):
    path = tmp_path / "calibration.json"
    store = calfile.CalibrationStore(str(path), provenance=lambda: {"commit": "rig", "run_log": None})
    with bench(tmp_path, "one", calibration=store) as b:
        b.teleop["cmd"] = (0.2,) * 18
        b.release_and_override()
        time.sleep(0.2)
        assert all(is_zero(r) for r in b.duty_rows())
        pid = store.propose(
            [calfile.Change("joints", calfile.joint_key(1, j), {"saved_vref_mv": 100}) for j in ids.JOINT_IDS],
            what="commission leg 1",
            source="test",
        )
        time.sleep(0.1)
        assert not path.exists(), "no write without a confirm"
        result = store.confirm(pid).result(timeout=2.0)
        written = time.monotonic()
        assert result.ok and result.backup is None, result
        wait_for(lambda: not is_zero(b.duty_rows()[-1]), 1.0)
        first = min(r.mono for r in b.duty_rows() if r.mono >= written - 0.05 and not is_zero(r))
        assert first <= written + BOUND_S
        log_dir = b.log.dir
    assert json.loads(path.read_text())["joints"]["1.1"]["commit"] == "rig"
    states = [e["state"] for e in log_events(log_dir, "calibration")]
    assert states == ["missing", "ok"]
    assert not [n for n in os.listdir(tmp_path) if ".tmp-" in n]
