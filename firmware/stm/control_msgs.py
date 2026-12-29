"""The commanders' messages (P2 B4b, decision 2): one schema for the local page's data channels,
the HAL's control socket and the SSH tool. Standard library only, so the tool can import it on
any Python 3.10 or later without the HAL's packages.

Commander to robot: on ``krabby-control-v1`` beside main's ``control`` frames (the page), or one
JSON object a line on the control socket (the tool):

- ``cmd``: ``{"type": "cmd", "v": 1, "id": <str>, "name": <str>, "sent_ms": <number>, ...}``.
  The names are ``stop``, ``release``, ``routine_start`` (with ``routine``, ``args`` and
  ``limit_s``), ``routine_stop``, ``state`` (with ``on``, default true: the 10 Hz ``state``
  message, sent to this commander only), and the calibration file's two (P3a A6):
  ``calibration`` (its ack's ``data`` holds the file as loaded) and ``calibration_void`` (with
  ``leg`` and ``joint``: remove that joint's record, written through the file's propose and
  confirm; acked once the write is done), and P3a's record and strokes' two (A8):
  ``calibration_record`` (with ``section`` ``types`` or ``units``, ``key`` and ``record``: write that
  record, replacing any there, through the same propose and confirm; the tool sends it only after
  the operator's yes. P3b: with ``section`` ``joints``, only ``{"curl_stroke": {...}}`` or
  ``{"curl_range": {...}}`` for a knee (``"<leg>.3"``) that has a record: it is set inside that
  record, the rest kept) and
  ``routine_results`` (with ``runs``, a list of run numbers: its ack's ``data.results`` holds how
  each of those routines ended, from the bus owner's last 64), and P3b's ``last_press`` (with
  ``leg``: its ack's ``data.push`` is that leg's newest ``press`` that pushed, read back from the
  run logs, this HAL run's and those before it: its ``run``, ``log``, ``vref_mv`` and
  ``backed_off``, or null when the logs hold none; ``data.age_s`` is how long ago the leg's newest
  press of any kind ended, null when that was before the machine booted. Refused when the logs
  can't be read. The ack comes later, from a thread of its own).
  ``sent_ms`` is the sender's own clock in ms; any epoch
  will do, since only differences count. ``release`` and ``routine_start`` are refused without a
  usable ``sent_ms``; when it is stale by main's freshness rule (more than 250 ms past the
  running minimum of arrival minus send time); and with "no baseline yet" until the connection's
  first timed message (a heartbeat, a control frame, or a ``release`` or ``routine_start`` with a
  send time, this one included) arrived at least 250 ms before them. Once the transport reports a
  commander gone (its connection closed, or a page replaced by a newer offer), its commands other
  than ``stop`` and ``routine_stop`` are refused with "owner gone". STOP is never gated.
- ``heartbeat`` (the tool): ``{"type": "heartbeat", "v": 1, "sent_ms": <number>}`` every 0.1 s.
  The page's liveness frames are its 50 Hz ``control`` frames (``sent_browser_ms``).
- ``hello`` (the tool, first on its connection): ``{"type": "hello", "v": 1, "pid", "tty",
  "host", "via"}``, where ``via`` is ``relay`` (through ``ssh <host> ... relay``) or ``local``.

Robot to commander: on ``krabby-telemetry-v1`` (the page) or the socket (the tool):

- ``ack``, for every ``cmd``, unknown names and versions included:
  ``{"type": "ack", "v": 1, "id", "name", "ok", "reason", "warnings", "seq"}``, and ``data`` when
  the command answers with some (``routine_start``: ``{"run": n}``, the routine's run number in
  the state's ``core.routine`` and ``core.last_routine``; ``calibration``: the file).
- ``state``, every 0.1 s once asked: ``{"type": "state", "v": 1, "you", "core", "robot", "log",
  "owners", "freshness_dropped"}``. ``core`` is the bus owner's status (None with the control
  core off), ``robot`` the robot state, ``log`` the run log's health, ``owners`` each connected
  commander's liveness (its worst gap among them).

Liveness (decision 3): a commander that owns a routine is gone when nothing on time has arrived
from it for ``WINDOW_S``. A frame is on time when its arrival minus its send time is no more than
``WINDOW_S`` past the running minimum of that difference since the routine started; a frame with
no usable send time never counts.
"""

from __future__ import annotations

import json
import math
import re
from typing import Any

VERSION = 1
WINDOW_S = 0.5  # decision 3: the liveness window
FRESHNESS_MS = 250.0  # main's CONTROL_MAX_AGE_MS (hal/server/teleop_portal_signaling.py)
STATE_PERIOD_S = 0.1  # the state message's 10 Hz
HEARTBEAT_PERIOD_S = 0.1  # the tool's heartbeat: five in each window
MAX_LINE_BYTES = 64 * 1024  # one socket line

COMMANDS = (
    "stop", "release", "routine_start", "routine_stop", "state", "calibration", "calibration_void",
    "calibration_record", "routine_results", "last_press",
)
RECORD_SECTIONS = ("types", "units")
MAX_RESULT_RUNS = 4  # a seek search's result is about 5 KB: four fit one socket line  # calibration_record writes these; joints are commissioning's
NEEDS_SEND_TIME = ("release", "routine_start")
# A knee's travel from its curl end to its uncurl switch, in hall counts (P3b): the ``home``
# routine takes no other, and ``calibration_record`` writes no other.
CURL_TRAVEL_MIN, CURL_TRAVEL_MAX = 1479, 1638
# A range set for a knee that can't make that travel (P3b2), in counts from its curl end: under any
# full travel, and with room between the two limits it puts on the board.
CURL_RANGE_MIN, CURL_RANGE_MAX = 300, CURL_TRAVEL_MIN - 1
_KNEE_KEY = re.compile(r"[1-6]\.3")
# A hip's travel limits (P3b's hip plan), worked out in mm on the line between that hip's own two end
# counts. The SLA08 comes in two models, told apart by the counts its pot reads over the stroke: the
# 100 mm/s one and the 80 mm/s one (all six measured 2026-12-28).
HIP_STROKE_MM = 200
HIP_TRAVEL_COUNTS = {100: 616, 80: 425}
HIP_TRAVEL_OFF_PERCENT = 5  # ends further than this off their model's travel are refused
HIP_FULLY_IN_MAX = 20  # no hip reads over this fully in
HIP_LOWER_MM = 30  # the board stops a hip this far above fully in,
HIP_UPPER_MM = HIP_STROKE_MM - 25  # and 25 mm short of fully out
# The most a hip's inward stroke may have, to lift its leg (Nick, 2026-12-28). Every other stroke
# stops at 1000 mV. By that day's readings it is about 8.8 A, against the motor's 10 A maximum.
HIP_LIFT_VREF_MAX_MV = 2500


def send_time(value: Any) -> float | None:
    """*value* as a usable send time in ms (a finite number, not a bool), or None."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        value = float(value)
    except OverflowError:
        return None
    return value if math.isfinite(value) else None


def curl_travel_ok(value: Any) -> bool:
    """Whether *value* is an integer travel inside the knee's band, both ends allowed."""
    return isinstance(value, int) and not isinstance(value, bool) and CURL_TRAVEL_MIN <= value <= CURL_TRAVEL_MAX


def curl_range_ok(value: Any) -> bool:
    """Whether *value* is an integer range a knee may be restricted to, both ends allowed."""
    return isinstance(value, int) and not isinstance(value, bool) and CURL_RANGE_MIN <= value <= CURL_RANGE_MAX


def hip_limits(model: Any, fully_in: Any, fully_out: Any) -> tuple[int, int]:
    """The board's lower and upper limit, in counts, for a hip of *model* (100 or 80) that reads
    *fully_in* and *fully_out* at its ends; ``ValueError`` when no hip of that model has those ends."""
    for name, value in (("model", model), ("fully in", fully_in), ("fully out", fully_out)):
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"the hip's {name} must be an integer, got {value!r}")
    if model not in HIP_TRAVEL_COUNTS:
        raise ValueError(f"the hip's model must be one of {sorted(HIP_TRAVEL_COUNTS)}, got {model}")
    if not 0 <= fully_in <= HIP_FULLY_IN_MAX:
        raise ValueError(f"a hip reads 0 to {HIP_FULLY_IN_MAX} counts fully in, not {fully_in}")
    travel, usual = fully_out - fully_in, HIP_TRAVEL_COUNTS[model]
    if abs(travel - usual) * 100 > HIP_TRAVEL_OFF_PERCENT * usual:
        raise ValueError(
            f"{fully_in} to {fully_out} is {travel} counts of travel, over {HIP_TRAVEL_OFF_PERCENT}% off the {usual} of a {model}"
        )
    lower, upper = (round(fully_in + mm * travel / HIP_STROKE_MM) for mm in (HIP_LOWER_MM, HIP_UPPER_MM))
    return lower, upper


def _is_knee_write(key: Any, record: Any) -> bool:
    """Whether a ``joints`` write is one the link takes: a knee's ``curl_stroke`` with its ``travel``
    in the band, or its ``curl_range`` with usable ``counts``, nothing beside it. Everything else in a
    joint's record is commissioning's."""
    if not isinstance(key, str) or not _KNEE_KEY.fullmatch(key):
        return False
    if not isinstance(record, dict) or len(record) != 1:
        return False
    (into, value), = record.items()
    if not isinstance(value, dict):
        return False
    if into == "curl_stroke":
        return curl_travel_ok(value.get("travel"))
    return into == "curl_range" and curl_range_ok(value.get("counts"))


def check_cmd(msg: dict[str, Any]) -> str | None:
    """Why a ``cmd`` is refused before it reaches the bus owner, or None if it is well formed."""
    v = msg.get("v")
    if v != VERSION or isinstance(v, bool):
        return f"unsupported version {v!r} (this HAL speaks {VERSION})"
    name = msg.get("name")
    if name not in COMMANDS:
        return f"unknown cmd {name!r}"
    if name == "routine_start":
        if not isinstance(msg.get("routine"), str):
            return "malformed: routine_start needs a routine name"
        if not isinstance(msg.get("args", {}), dict):
            return "malformed: routine_start args must be an object"
    if name == "state" and not isinstance(msg.get("on", True), bool):
        return "malformed: state's on must be true or false"
    if name in ("calibration_void", "last_press"):
        for key, top in (("leg", 6), ("joint", 3)) if name == "calibration_void" else (("leg", 6),):
            value = msg.get(key)
            if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= top:
                return f"malformed: {name}'s {key} must be an integer 1..{top}"
    if name == "calibration_record":
        if msg.get("section") == "joints":
            if _is_knee_write(msg.get("key"), msg.get("record")):
                return None
            return (
                "malformed: calibration_record writes only a knee's curl_stroke in joints, its travel an "
                f"integer {CURL_TRAVEL_MIN}..{CURL_TRAVEL_MAX}, or its curl_range, its counts an integer "
                f"{CURL_RANGE_MIN}..{CURL_RANGE_MAX}"
            )
        if msg.get("section") not in RECORD_SECTIONS:
            return f"malformed: calibration_record's section must be one of {list(RECORD_SECTIONS)}"
        if not isinstance(msg.get("key"), str) or not msg["key"]:
            return "malformed: calibration_record's key must be a non-empty string"
        if not isinstance(msg.get("record"), dict):
            return "malformed: calibration_record's record must be an object"
    if name == "routine_results":
        runs = msg.get("runs")
        if not isinstance(runs, list) or not runs or len(runs) > MAX_RESULT_RUNS or any(
            isinstance(r, bool) or not isinstance(r, int) for r in runs
        ):
            return f"malformed: routine_results' runs must be a list of 1 to {MAX_RESULT_RUNS} run numbers"
    return None


def cmd(name: str, cmd_id: str, sent_ms: float | None = None, **fields: Any) -> dict[str, Any]:
    msg: dict[str, Any] = {"type": "cmd", "v": VERSION, "id": cmd_id, "name": name}
    if sent_ms is not None:
        msg["sent_ms"] = sent_ms
    msg.update(fields)
    return msg


def heartbeat(sent_ms: float) -> dict[str, Any]:
    return {"type": "heartbeat", "v": VERSION, "sent_ms": sent_ms}


def hello(*, pid: int, tty: str | None, host: str, via: str) -> dict[str, Any]:
    return {"type": "hello", "v": VERSION, "pid": pid, "tty": tty, "host": host, "via": via}


def ack(
    cmd_id: Any,
    name: Any,
    ok: bool,
    reason: str | None = None,
    warnings: Any = (),
    seq: int | None = None,
    data: Any = None,
) -> dict[str, Any]:
    msg = {
        "type": "ack",
        "v": VERSION,
        "id": cmd_id,
        "name": name,
        "ok": bool(ok),
        "reason": reason,
        "warnings": list(warnings),
        "seq": seq,
    }
    if data is not None:
        msg["data"] = data
    return msg


def _finite(value: Any) -> Any:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(v) for v in value]
    return value


def dumps(msg: dict[str, Any]) -> str:
    """Compact JSON a browser's ``JSON.parse`` reads: a non-finite number goes out as null."""
    try:
        return json.dumps(msg, separators=(",", ":"), allow_nan=False)
    except ValueError:
        return json.dumps(_finite(msg), separators=(",", ":"), allow_nan=False)
