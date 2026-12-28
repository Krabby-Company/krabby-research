#!/usr/bin/env python3
"""P6a2 PR D's check (plan section 4): sn3's table rise on the duty robot, with either servo, over the provisional bands.

**P6c PR 1 (2026-12-22): one rise loop for the teacher, the scoring and the training.** Loading this file builds the
scene once; each call of :func:`rise` is then one round with the robots, table and spots its seed draws, driven by
whatever the caller passes, with the privileged servo's duty for the state actually reached as the label every tick.
Run as a script it scores ``--servo`` over one round, as before. P6c's trainer loads it by path, with ``sys.argv`` set.
**The terrain mesh is built once per process,** from ``--seed``: a new round means new tiles and spots on that mesh. So
a round of seed S in a process started with another ``--seed`` has S's robots, tables, tiles and spots on other bumps:
score a seed in a process of its own (``--seed S``). On its own mesh, a later round of a seed draws the same robots as
the first and scores the same, but isn't the same bit for bit: PhysX carries a little over.

**P6b PR 1 (2026-12-20): the rise on the pipeline's terrain.** sn3's floor pads, the scene lift and sn3's per-leg
fitted floors are gone. The ground is SH's own field generator (the ``P2__S1_s18`` overlay's terrain keys, read from
H19's ``p2a.train.env``: flat, sparse and dense columns, difficulty 0.2-1.0 over the 10 rows) with the coarse ground
layer on (``KRABBY_FIELD_COARSE``, ``--coarse-mm`` at the top row, 0 at row 0). Every env stands on a FLAT column (the
fine +-2 cm roughness and the coarse layer; no bars, slabs or pits under the toes: Nick 12-20, "Keep blocks off",
after the pilot put block-tile robots' belly corners past G4 at the start, ``2026-12-20_p6b_bands/RECORD.md``; SH's
own spawn keeps blocks off its pad too). Each env's tile is pinned (curriculum frozen): the random envs draw a level
in ``--levels`` (0-9) and a flat column, the others sit on level 0 of a flat column; every env stands at a random
spot on its tile, at least ``XY_HALF_M`` clear of its seams. The table top is the drawn 22.5-24 in above the mean terrain under the six toes' start xy (as the tape read from
the floor), and its start slope is drawn from front-down through level to sn3's front-up (P6 DESIGN decision 4). The
toes' xy is read from a first placement high over the terrain; the table is then placed at its height, raised by
enough that no toe starts inside the terrain and lowered onto it at ``DESCENT_M_S`` after the settle (a toe that would
start below the terrain otherwise starts with a depenetration kick). The teacher's floor offsets are the terrain under
each toe's start xy, relative to their mean (the ray probe below), net of slop's toe drop as before.

Before P6b (the text below keeps PR D's and the slop PR's account): the scenario was sn3's
(``2026-12-09_sn3_real_stand``): ``sn3_kit.compose``'s table and pads, the robot on its belly on
the table at a hover, its floors placed below the hover toes at sn3's clearances (``sn3_res0.L1_CELL["clear"]`` plus
U(-25, 25) mm per leg, ``floor_clear_in`` at the env's table: world-fixed floors), table 22.5-24 in, rise 2-4 in at
5 mm/s, T_end 5 s at the top, then duty 0 for 3 s. Plant ``A15+B_hw1124_sla08`` in duty mode with the hip pin draws
and the observation contract armed (``KRABBY_DR_HIP_PINS=1``, ``KRABBY_OBS_CONTRACT=2`` and the body command frame it
needs); no leg slop (its constants are the hw1124 leg's; SLA08 slop is its own PR after PR D, Nick 12-18). The hover
is sn3's: the real robot's measured hover counts (``sn3_replay.HOVER``) plus sn3's U(-10, 10)-count draw per joint,
through sn3's count -> angle maps (``sn3_wrapper.CountMaps``) to joint angles, set on the SLA08 plant as they are (the
links are the same; without slop, so without sn3's hanging-sag offsets). The clearances were fitted from those hover
toes, so the floors come out near level; a uniform hover pose would instead put them up to 2.7 in apart (the first
run of this check did, and its legs over the lowest floors never touched down: the teacher ramps the floor offset in
only from a leg's touchdown).

Envs (``--set check``, the same rows and draws for either servo at one seed):
* ``random``: 256 draws from the provisional bands: the duty law, duty cap, delay and arc margin from
  ``DutyActuator``'s own draw, the pins from ``HipPinDR``'s, the sensors and bus from ``ContractSampler``'s, and sn3's
  scenario here (table, rise, table pitch and roll, floor clearances, mass);
* ``centre``: every band at its centre (sn3's nominal scenario: 23.0-in table, 3-in rise, 2.6 deg pitch, the fitted
  floors, 159.3 kg);
* ``corner``: the centre with one band at its low or high end, for every drawn band (``bands_draft.md``) whose ends
  differ: the law's parameters per joint type, the duty cap per type, the delay, the arc margin, the four pin offsets,
  every contract band (via ``contract_obs._band``'s uniform), and the six scenario bands;
* ``mount``: the centre on the measured mount (``hip_pin_dr.MEASURED_MOUNT_2026_12_18``, all six legs).

``--set sweep`` (the posture servo's gain and dead band): the centre at the four table / rise corners, per gain and
dead band in ``--sweep-gains`` x ``--sweep-bands``.

Servos (``--servo``): ``priv`` = ``duty_servo.PrivilegedServo`` (true rods, pins and law, on the teacher's per-leg
heights: the floor offsets and the tilt loop); ``posture`` = ``duty_servo.PostureServo`` (q(h_lim) alone, rods
read from ``ContractSampler.evaluate()``: the contract's delayed 20 Hz board frames through the nominal calibration);
``posture_floors`` = the same posture servo on the teacher's per-leg heights (``TeacherRule.heights``, as the
privileged servo uses them). ``--teacher-rule`` picks how the teacher brings in the floor offsets
(``duty_servo.TEACHER_RULES``: ``from_start`` by default, Nick 12-19; ``sn3``, the touchdown ramp, for the record's
earlier runs).
``--rods contract`` (P6c PR 1's gain test) gives the privileged servo the contract's delayed rods in place of the true
ones, everything else the same.
``--repeats K`` runs the centre, the mount and every corner K times (their verdicts' noise: the contract's own draws,
board phase and noise, differ between copies).

``--slop`` (the SLA08 slop PR, 2026-12-20) arms leg slop on the SLA08 plant from the provisional bands, through the
slop knobs (``band_table.SLOP_ENV``: kv, ratio, zeta, play, yaw, knee home, toe; no hip home, no slew gate). The random
envs keep the slop module's own draws; the centre, mount and corners sit at ``band_table.SLOP_CENTRE``, and each slop
band adds its own corners. The hover start is sn3's with its hanging sag: the hover counts are the ENCODER pose, and
the physical joints carry each env's drawn hidden offsets (``SlopDR.physical_targets``, as ``sn3_kit``'s
``physical_joints``), so the first re-sync reads the hover back. sn3's own per-env hw1124 slop values
(``sn3_kit.SLOP_ALLOC`` / ``override_slop``) are not used.
With slop the from_start teacher also gets each leg's drawn toe drop (its floor offsets are taken net of it) and
the true body height for its height loop (``TeacherRule.step``'s ``h_err``).

Each row also carries diagnostics (the slop PR's extra round): each phase's lowest belly corner and when the lowest
came, the corners and the legs' load at the start; and (P6b) its tile (level, column, kind, difficulty, the coarse
layer's amplitude there), its spot, the terrain under each toe relative to the mean, how far the table was lowered,
and each toe's height over the terrain at the rise's start.

The pass numbers and the verdict are ``check_gates.py``'s (G3 counted after lift-off, plus six legs loaded at the top:
Nick 12-18; G4's belly corners measured from the start, Nick 12-20, so each row carries every corner's lowest gap).
``--pre-lift-cap`` stays on by default (Nick 12-20: "Keep it on").

Writes ``check.json`` (per-env rows, the verdict per pass number) and ``trace.npz`` (a per-tick subsample).

``--hold-s`` (P6c PR 1) sets the powered hold at the top (5 s; P6b's long hold is 15 s, P6c also runs 45 and 60 s).
Each row carries P6b's two rocking measures (:func:`rocking`) and ``hold_reversals_per_s``: how often the commanded
duties change sign over the powered hold, zeros skipped, summed over the 12 hips and knees and divided by the hold.

``--servo net --ckpt PATH`` (P6c PR 2) scores a stand network (``2026-12-22_p6c_stand_net/scripts/stand_net.py``): it
drives from the stand observation and nothing else, its duties cut to the robot's own cap as the actuator cuts them. A
checkpoint trained with another contract version, action mode, bands, label gain or output order is refused;
``--knee-bands-before-12-27`` allows one trained before the knee's four bands widened, ``--hip-play-before-12-28`` one
trained before the hip pot's play reached 0.

``--knee-set fr|all`` (``2026-12-27_p6c_knee_range``, Nick 12-27) scores robots whose front right knee, or all six, may
uncurl to 94 mm (1,000 counts) from the curled end and no further. The other knees' lower limits come from the band
before 12-27, and every other draw stays the one it is without the option.

``--pre-lift-cap off`` (P6b) lifts the teacher's 0.05 m cap on ``I_h`` before the first lift-off (to ``h_max_m``).

  run under the shared GPU lock: python check_rise.py --out DIR --servo priv --headless
"""
import h5py  # noqa: F401
import argparse
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
EXPS = EXP.parent
REPO = EXPS.parents[4]
PARKOUR = REPO / "parkour"
SHARED = "/home/nickmagus/krabby/krabby-research/"
EVAL_ENV = EXPS / "2026-11-25_hw1124_full_retrain/results/H19/bake/student_play_hw1124.env"
#: SH's training env of record (the ``P2__S1_s18`` overlay on the hw1124 plant): its terrain keys are the rise's ground
SH_ENV = EXPS / "2026-11-25_hw1124_full_retrain/H19/envs/p2a.train.env"
TERRAIN_KEYS = ("KRABBY_FLAT_TERRAIN_MODE", "KRABBY_FLAT_TERRAIN_GEOM", "KRABBY_FLAT_TERRAIN_FLAT_FRAC",
                "KRABBY_FLAT_TERRAIN_DIFF", "KRABBY_FLAT_TERRAIN_CURRICULUM", "KRABBY_FIELD_PAD_R", "KRABBY_FIELD_BLOCKS",
                "KRABBY_FIELD_KINDS", "KRABBY_FIELD_EDGES")
SN3_DIR = EXPS / "2026-12-09_sn3_real_stand/scripts"
STAND_NET_PY = EXPS / "2026-12-22_p6c_stand_net/scripts/stand_net.py"
Q_JSON = EXPS / "2026-12-18_p6a2_duty_plant/results/q_sla08_nominal.json"
TASK = "Isaac-Crab-Hex-Omni-Walk-Play-v0"
IN = 0.0254
ROOT_ABOVE_BELLY_M = 0.15875
RATE_M_S, T_END_S, SETTLE_S, DUTY0_S = 0.005, 5.0, 0.8, 3.0
# P6b PR 1: the start on the terrain. The first placement sits this far over the highest terrain point near the spot
# (no toe can touch); the table is then raised so the lowest toe clears the terrain by DESCENT_CLEAR_M (the footpad's
# centre and corners probed), lowered at DESCENT_M_S after the settle, and the robot settles POST_DESCENT_S on it.
FIRST_PLACE_CLEAR_M, DESCENT_CLEAR_M, DESCENT_M_S, POST_DESCENT_S = 0.30, 0.01, 0.05, 0.5
#: The spot on the tile: uniform in +-XY_HALF_M about the tile's centre on both axes (10 m tiles: at least 2.0 m from a
#: seam, beyond the toes' 1.46 m reach and the table's 0.75 m half-length).
XY_HALF_M = 2.9
#: The pilot's top (P6b PR 1, RECORD.md): the random envs' highest level and the coarse layer's amplitude at row 9.
TOP_LEVEL_DEFAULT, COARSE_MM_DEFAULT = 9, 45.0
# sn3's scenario (sn3_res0.draw_plant / sn3_train): nominal and bands; P6b: the start slope from front-down to front-up
SCENARIO = {  # name: (centre, lo, hi): uniform draws; the centre is sn3's nominal
    "table_in": (23.0, 22.5, 24.0), "rise_in": (3.0, 2.0, 4.0), "tilt_pitch_deg": (2.6, -3.5, 3.5),
    "tilt_roll_deg": (0.0, -1.0, 1.0), "mass_kg": (159.3, 128.0, 159.3),
    "hover_d_counts": (0.0, -10.0, 10.0)}
# sn3's pass numbers (Nick 12-18: kept)

# ---------------------------------------------------------------------------------------------- env, before Kit
for k in [k for k in os.environ if k.startswith(("KRABBY_", "SH_", "SN_", "P2_", "RT_", "RSD_", "TP_", "HWC_"))]:
    del os.environ[k]
want = {}
for ln in EVAL_ENV.read_text().splitlines():
    ln = ln.strip()
    if ln and not ln.startswith("#"):
        k, v = ln.split("=", 1)
        want[k] = v
want.pop("KRABBY_HIP_ACTUATOR", None)
want.pop("KRABBY_OMNI_FACING_OBS_CLIP", None)
SH_TERRAIN = {}
for ln in SH_ENV.read_text().splitlines():
    ln = ln.strip()
    if ln and not ln.startswith("#") and ln.split("=", 1)[0] in TERRAIN_KEYS:
        SH_TERRAIN[ln.split("=", 1)[0]] = ln.split("=", 1)[1]
assert set(SH_TERRAIN) == set(TERRAIN_KEYS) and SH_TERRAIN["KRABBY_FLAT_TERRAIN_GEOM"] == "field", SH_TERRAIN
want.update(SH_TERRAIN)
_cm = sys.argv[sys.argv.index("--coarse-mm") + 1] if "--coarse-mm" in sys.argv[1:] else str(COARSE_MM_DEFAULT)
if float(_cm) > 0.0:
    want["KRABBY_FIELD_COARSE"] = f"{float(_cm) / 1000.0:g}"
want.update({"KRABBY_PLANT": "A15+B_hw1124_sla08", "KRABBY_LEG_GEOMETRY": "hw_2026_11_24_sla08",
             "KRABBY_HEX_SPAWN_Z": "0.964",
             "KRABBY_HEX_USD_PATH": str(REPO / "assets/variants/crab_simple__splay15_axis2p5in_body194lb_hw1124sla08.usda"),
             "KRABBY_ACTION_MODE": "duty", "KRABBY_DR_HIP_PINS": "1", "KRABBY_OBS_CONTRACT": "2",
             # the contract needs the body command frame (PR C's smoke_body.py knobs)
             "KRABBY_OMNI_COMMAND_FRAME": "body", "KRABBY_OMNI_BODY_ENVELOPE": "0.05:0.168:0.21",
             "KRABBY_OMNI_BODY_CAP": "0@0.21,0.22@0.105,0.3@0.065", "KRABBY_OMNI_FACING_OBS_ENCODING": "none"})
assert not [k for k in want if "SLOP" in k], "slop knobs in the env file"
_bt_spec = importlib.util.spec_from_file_location("_check_band_table", str(HERE / "band_table.py"))
BT = importlib.util.module_from_spec(_bt_spec)
_bt_spec.loader.exec_module(BT)
SLOP = "--slop" in sys.argv[1:]
SLOP_ENV = dict(BT.SLOP_ENV)
if "--slop-env" in sys.argv[1:]:          # a control run's slop knobs, in place of the provisional bands
    SLOP_ENV = dict(kv.split("=", 1) for kv in sys.argv[sys.argv.index("--slop-env") + 1].split(","))
if SLOP:
    want.update(SLOP_ENV)
os.environ.update(want)
dropped = [p for p in sys.path if p.startswith(SHARED)]
for p in dropped:
    sys.path.remove(p)
for p in (str(PARKOUR), str(PARKOUR / "parkour_tasks")):
    while p in sys.path:
        sys.path.remove(p)
    sys.path.insert(0, p)

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=4242)
ap.add_argument("--servo", choices=("priv", "posture", "posture_floors", "net"), required=True,
                help="posture_floors: the posture servo on the teacher's per-leg heights (floor offsets, tilt loop); "
                     "net: the stand network at --ckpt")
ap.add_argument("--ckpt", default=None, help="net: the checkpoint (P6c's train.py)")
ap.add_argument("--knee-bands-before-12-27", action="store_true",
                help="net: allow a checkpoint trained before the knee's four bands widened (stand_net.KNEE_BANDS_12_27)")
ap.add_argument("--hip-play-before-12-28", action="store_true",
                help="net: allow a checkpoint trained before the hip pot's play reached 0 (stand_net.HIP_PLAY_12_28)")
ap.add_argument("--knee-set", choices=("fr", "all"), default=None,
                help="hold the front right knee's lower limit, or all six, 94 mm from the curled end")
ap.add_argument("--teacher-rule", choices=("from_start", "sn3"), default="from_start",
                help="how the teacher brings in the floor offsets (priv and posture_floors): from the start (Nick "
                     "12-19) or sn3's ramp from touchdown")
ap.add_argument("--repeats", type=int, default=1,
                help="--set check: run the centre, the mount and every corner this many times (the noise of a verdict)")
ap.add_argument("--set", dest="rowset", choices=("check", "sweep"), default="check")
ap.add_argument("--slop", action="store_true", help="arm leg slop from band_table.SLOP_ENV (read before Kit)")
ap.add_argument("--slop-env", default=None, help="with --slop, a control run: VAR=lo:hi[,VAR=lo:hi] in place of "
                "band_table.SLOP_ENV (unnamed knobs off; fixed values are the controlled envs' centre)")
ap.add_argument("--n-random", type=int, default=256)
ap.add_argument("--kp", type=float, default=None, help="priv: kp (1/s); default duty_servo.PRIV_KP_PER_S")
ap.add_argument("--rods", choices=("true", "contract"), default="true",
                help="priv: the rods it reads, the true ones or the contract's (P6c PR 1's gain test)")
ap.add_argument("--cl-gain", type=float, default=None, help="the teacher's tilt gain per goal tick, a control run's; "
                "default the rule's own (duty_servo: from_start 0.05, sn3 0.3)")
ap.add_argument("--cl-kp", type=float, default=None, help="the teacher's proportional tilt term (m per m), a control "
                "run's; default the rule's own (duty_servo: from_start 0.5, sn3 0). --cl-gain 0.1 --cl-kp 0 is the "
                "teacher before P6b PR 2's fix")
ap.add_argument("--unwind-s", type=float, default=None, help="the time (s) over which the teacher's height and tilt sums "
                "give back what the rods aren't doing (P6c's labels); default: never")
ap.add_argument("--gain", type=float, default=None, help="posture: duty per m; default duty_servo.POSTURE_GAIN_PER_M")
ap.add_argument("--band-mm", type=float, default=None, help="posture: dead band; default POSTURE_DEAD_BAND_M")
ap.add_argument("--sweep-gains", default="50,100,200,400")
ap.add_argument("--sweep-bands", default="0.5,1,2")
ap.add_argument("--levels", default=f"0:{TOP_LEVEL_DEFAULT}",
                help="LO:HI, the rows the random envs' levels are drawn from (P6b PR 1's pilot sets the top)")
ap.add_argument("--coarse-mm", type=float, default=COARSE_MM_DEFAULT,
                help="the coarse ground layer's amplitude at row 9 (mm; 0 at row 0; read before Kit)")
ap.add_argument("--hold-s", type=float, default=T_END_S, help="the powered hold at the top (s)")
ap.add_argument("--pre-lift-cap", choices=("on", "off"), default="on",
                help="off: the teacher's I_h may reach h_max_m before the first lift-off (P6b's cap runs)")
from isaaclab.app import AppLauncher  # noqa: E402

AppLauncher.add_app_launcher_args(ap)
args = ap.parse_args()
if (args.servo == "net") != (args.ckpt is not None):
    ap.error("--servo net and --ckpt go together")
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import isaaclab_tasks  # noqa: E402,F401
import parkour_tasks  # noqa: E402,F401
from isaaclab.utils.math import quat_apply, quat_apply_inverse  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import contract_obs as co  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import duty_actuator as da  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import duty_servo as ds  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import hip_pin_dr as hpd  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import parkour_actions  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import slop_dr  # noqa: E402
from parkour_tasks.crab_hex_omni_task.config.crab_hex import pin_knobs as pk  # noqa: E402


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


KIT = _load(SN3_DIR / "sn3_kit.py", "_check_sn3_kit")
GATES = _load(HERE / "check_gates.py", "_check_gates")
SN = _load(STAND_NET_PY, "_check_stand_net")
assert set(ds.TEACHER_RULES) == {"from_start", "sn3"} and ds.TEACHER_RULE_DEFAULT == "from_start", ds.TEACHER_RULES
UNLOADED_FRAC, TOP_WINDOW_S = GATES.UNLOADED_FRAC, GATES.TOP_WINDOW_S
SN3W = _load(SN3_DIR / "sn3_wrapper.py", "_check_sn3_wrapper")
SN3RP = _load(SN3_DIR / "sn3_replay.py", "_check_sn3_replay")
imported = {n: str(Path(m.__file__).resolve()) for n, m in (
    ("parkour_actions", parkour_actions), ("duty_actuator", da), ("duty_servo", ds), ("hip_pin_dr", hpd),
    ("contract_obs", co), ("pin_knobs", pk), ("sn3_kit", KIT), ("sn3_wrapper", SN3W), ("sn3_replay", SN3RP),
    ("check_gates", GATES), ("stand_net", SN))}
shared_loaded = sorted({str(getattr(m, "__file__", "") or "") for m in list(sys.modules.values())
                        if str(getattr(m, "__file__", "") or "").startswith(SHARED)})
print("IMPORTED", json.dumps(imported, indent=1), "SHARED", shared_loaded, flush=True)
assert all(v.startswith(str(REPO) + "/") for v in imported.values()), imported
assert not shared_loaded, shared_loaded

out_dir = Path(args.out)
out_dir.mkdir(parents=True, exist_ok=True)

#: the field generator's columns (OMNI_FIELD_TERRAINS_CFG, FLAT_FRAC 0.5: the curriculum's column -> sub-terrain
#: rule over proportions 0.5 / 0.25 / 0.25); checked against the built generator's names below
N_ROWS, N_COLS, FLAT_COLS = 10, 20, tuple(range(10))
LEVEL_LO, LEVEL_HI = (int(x) for x in args.levels.split(":"))
assert 0 <= LEVEL_LO <= LEVEL_HI < N_ROWS, args.levels


# ---------------------------------------------------------------------------------------------- the env
# the band list is known from the module priors before the env exists: law priors from the plant's dims
from parkour_tasks.crab_hex_forward_task.mdp import crab_hex_dimensions as dims_mod  # noqa: E402

PRIORS = da.law_priors(dims_mod)
CONTRACT = co.load_contract()


def contract_bands(node, path=""):
    out = []
    if isinstance(node, dict):
        if "centre" in node and "lo" in node and "hi" in node:
            if float(node["hi"]) > float(node["lo"]):
                out.append((path, node))
            return out
        for k, v in node.items():
            out += contract_bands(v, f"{path}.{k}" if path else k)
    return out


CBANDS = [(p, b) for p, b in contract_bands(CONTRACT["sim"]) if p != "board.phase_s"]   # phase: uniform over a period
BANDS = []   # (name, kind, key, lo, hi)
for typ in da.TYPES:
    for name in da.LAW_PARAMS:
        c, lo, hi, _ = PRIORS[typ][name]
        if hi > lo:
            BANDS.append((f"law.{typ}.{name}", "law", (typ, name), lo, hi))
for t, typ in enumerate(da.TYPES):
    c, lo, hi, _ = da.ENV_PRIORS["duty_cap"]
    BANDS.append((f"env.duty_cap.{typ}", "cap", t, lo, hi))
for name in ("delay_s", "arc_margin_rad"):
    c, lo, hi, _ = da.ENV_PRIORS[name]
    BANDS.append((f"env.{name}", "env", name, lo, hi))
#: ``--knee-set``: the held knees; their lower limit from the uncurled end (the window's 146 mm less 94), and the others'
KNEE_SETS = {"fr": ("FR",), "all": tuple(KIT.LEGS)}
KNEE_LIMIT, KNEE_HELD_INSET_MM = "knee_hall.limit_lo_inset_mm", 52.0
KNEE_LIMIT_BEFORE_12_27 = {"lo": 5.0, "centre": 10.0, "hi": 20.0}
PIN_KEY = {"u_in": "du", "d_in": "dd", "r_in": "dr", "phase_deg": "dphase"}
for key in pk.SPEC_KEYS:
    h = float(pk.DEFAULT_HALF_WIDTHS[key])
    BANDS.append((f"pins.{key}", "pin", PIN_KEY[key], -h, h))
for path, b in CBANDS:
    if args.knee_set and path == KNEE_LIMIT:
        b = KNEE_LIMIT_BEFORE_12_27
    BANDS.append((f"contract.{path}", "contract", path, float(b["lo"]), float(b["hi"])))
for name, (c, lo, hi) in SCENARIO.items():
    BANDS.append((f"scenario.{name}", "scenario", name, lo, hi))
SLOP_BANDS = BT.slop_bands(SLOP_ENV) if SLOP else {}
for key, (c, lo, hi) in SLOP_BANDS.items():
    if hi > lo:
        BANDS.append((f"slop.{key}", "slop", key, lo, hi))


# ---------------------------------------------------------------------------------------------- the rows
def draw_rows(seed: int) -> list[dict]:
    """The round's rows (one per env): kinds and bands always the same, the draws from ``seed`` alone."""
    gen = torch.Generator(device="cpu")
    gen.manual_seed(seed + 17)
    #: P6b: the terrain draws (tile and spot) from their own stream, so the scenario draws keep #54's sequence
    gen_terrain = torch.Generator(device="cpu")
    gen_terrain.manual_seed(seed + 29)

    def U(lo, hi, shape=()):
        return lo + (hi - lo) * torch.rand(shape, generator=gen, dtype=torch.float64)

    def terrain_draw(random_env: bool) -> dict:
        """A random env: a level in ``--levels``; the others: level 0. Both: a flat column and a spot on the tile."""
        level = int(torch.randint(LEVEL_LO, LEVEL_HI + 1, (1,), generator=gen_terrain)) if random_env else 0
        col = FLAT_COLS[int(torch.randint(0, len(FLAT_COLS), (1,), generator=gen_terrain))]
        xy = (-XY_HALF_M + 2.0 * XY_HALF_M * torch.rand((2,), generator=gen_terrain, dtype=torch.float64)).tolist()
        return {"level": level, "col": col, "xy_off_m": [float(x) for x in xy]}

    def scen_centre():
        return {k: v[0] for k, v in SCENARIO.items()} | {"hover_d_counts": [0.0] * 12} | terrain_draw(False)

    rows = []
    if args.rowset == "check":
        for i in range(args.n_random):
            r = {"kind": "random", "band": None, "end": None,
                 "table_in": float(U(*SCENARIO["table_in"][1:])), "rise_in": float(U(*SCENARIO["rise_in"][1:])),
                 "tilt_pitch_deg": float(U(*SCENARIO["tilt_pitch_deg"][1:])),
                 "tilt_roll_deg": float(U(*SCENARIO["tilt_roll_deg"][1:]))}
            U(-25.0, 25.0, (6,))          # #54's floor-clearance draw, discarded: the draws after it stay #54's
            r.update({"mass_kg": float(U(*SCENARIO["mass_kg"][1:])),
                      "hover_d_counts": [float(x) for x in U(-10.0, 10.0, (12,))]})
            rows.append(r | terrain_draw(True))
        for rep_i in range(args.repeats):
            rows.append({"kind": "centre", "band": None, "end": None, "rep": rep_i, **scen_centre()})
            rows.append({"kind": "mount", "band": "pins.measured_mount", "end": None, "rep": rep_i, **scen_centre()})
    else:
        gains = [float(x) for x in args.sweep_gains.split(",")]
        bands = [float(x) for x in args.sweep_bands.split(",")]
        for g in gains:
            for b in bands:
                for t_in in (22.5, 24.0):
                    for r_in in (2.0, 4.0):
                        rows.append({"kind": "sweep", "band": None, "end": None, **scen_centre(), "table_in": t_in,
                                     "rise_in": r_in, "gain": g, "band_mm": b})
    # corners need the env's priors: the band list is known from the module priors before the env exists
    if args.rowset == "check":
        for rep_i in range(args.repeats):
            for name, kind, key, lo, hi in BANDS:
                for end, val in (("lo", lo), ("hi", hi)):
                    r = {"kind": "corner", "band": name, "end": end, "value": val, "rep": rep_i, **scen_centre()}
                    if kind == "scenario":
                        r[key] = [val] * 12 if key == "hover_d_counts" else val
                    rows.append(r)
    return rows


ROWS = draw_rows(args.seed)       # the kinds and bands, for the draw control below; each round draws its own
N = len(ROWS)
print(f"[CHECK] servo={args.servo} set={args.rowset} {N} envs ({len(BANDS)} bands)", flush=True)

torch.manual_seed(args.seed)
np.random.seed(args.seed)
env_cfg = parse_env_cfg(TASK, device=args.device, num_envs=N, use_fabric=True)
env_cfg.seed = args.seed
EPISODE_S = 120.0
notes = KIT.compose(env_cfg, episode_s=EPISODE_S, pads=False)
# P6b: SH's field, every env's tile pinned (the curriculum would move levels at each reset)
tg_cfg = env_cfg.scene.terrain.terrain_generator
env_cfg.parkours.base_parkour.freeze_terrain_levels = True
assert tg_cfg.curriculum and not tg_cfg.random_difficulty and (tg_cfg.num_rows, tg_cfg.num_cols) == (N_ROWS, N_COLS), \
    (tg_cfg.curriculum, tg_cfg.random_difficulty, tg_cfg.num_rows, tg_cfg.num_cols)
D_LO, D_HI = (float(x) for x in tg_cfg.difficulty_range)
TERRAIN_CFG = {"difficulty_range": [D_LO, D_HI], "size": list(tg_cfg.size),
               "sub_terrains": {k: {"proportion": float(v.proportion), "class": type(v).__name__,
                                    "clear_radius": float(v.clear_radius),
                                    "n_blocks": getattr(v, "n_blocks", None), "vertical_edges": getattr(v, "vertical_edges", None),
                                    "coarse_amp_m": float(v.coarse_amp_m), "coarse_spacing_m": float(v.coarse_spacing_m),
                                    "coarse_d_range": list(v.coarse_d_range), "noise_range": list(v.noise_range)}
                                for k, v in tg_cfg.sub_terrains.items()}}
print("[CHECK] terrain", json.dumps(TERRAIN_CFG), flush=True)
env = gym.make(TASK, cfg=env_cfg)
uw = env.unwrapped
dev = uw.device
terr = uw.scene.terrain
tile_names = terr.terrain_generator_class.terrain_names[..., 0]
assert tile_names.shape == (N_ROWS, N_COLS), tile_names.shape
assert all(tile_names[0, c] == "parkour_flat" for c in FLAT_COLS) and \
    not any(tile_names[0, c] == "parkour_flat" for c in range(N_COLS) if c not in FLAT_COLS), tile_names[0]
term = uw.action_manager.get_term("joint_pos")
duty, pin_dr, contract = term._duty, term._hip_pin_dr, term._contract
assert duty is not None and pin_dr is not None and contract is not None, "duty / pins / contract not armed"
slop = getattr(term, "_slop", None)
assert (slop is not None) == SLOP, "slop armed != --slop"
if SLOP:
    assert slop.geometry == "hw_2026_11_24_sla08" and slop.dL[0] is None and not slop.gate_on, slop.spec
lk = duty.linkage
assert lk.LEG_GEOMETRY == "hw_2026_11_24_sla08", lk.LEG_GEOMETRY
for typ in da.TYPES:
    for name in da.LAW_PARAMS:
        assert tuple(duty.priors[typ][name][:3]) == tuple(PRIORS[typ][name][:3]), (typ, name)
mount = getattr(term, "knee_mount", lk.DEFAULT_KNEE_MOUNT)
robot = uw.scene["robot"]
dt = float(uw.step_dt)
pdt = float(uw.physics_dt)
TRACE_S = 5 * dt               # the trace's and the rocking measures' sample time
A = uw.action_manager.total_action_dim
qmap = ds.QMap.from_json(Q_JSON, device=dev)
#: the teacher's servo (``--kp``): the label in every round, and ``--servo priv``'s driver
SERVO = ds.PrivilegedServo(lk, qmap, tick_s=dt, kp_per_s=ds.PRIV_KP_PER_S if args.kp is None else args.kp)


def net_config() -> dict:
    """What a stand network trained in this process depends on, and what scoring one must share (``stand_net.MUST_MATCH``):
    every band the robots, the terrain and the table are drawn from, among the rest."""
    def numbers(priors):
        return {k: [x for x in v if not isinstance(x, str)] for k, v in priors.items()}

    return {"contract_version": CONTRACT["version"], "action_mode": want["KRABBY_ACTION_MODE"], "label_gain": SERVO.kp,
            "label_unwind_s": args.unwind_s,
            "outputs": [f"{leg}_{joint}" for joint in ("hip", "knee") for leg in KIT.LEGS],
            "bands": {"law": {typ: numbers(p) for typ, p in PRIORS.items()}, "robot": numbers(da.ENV_PRIORS),
                      "pins": dict(pk.DEFAULT_HALF_WIDTHS),
                      "contract": {path: [b["centre"], b["lo"], b["hi"], *([b["shape"]] if "shape" in b else [])]
                                   for path, b in CBANDS},
                      "scenario": {k: list(v) for k, v in SCENARIO.items()}, "slop": SLOP_ENV if SLOP else None,
                      "terrain_levels": [LEVEL_LO, LEVEL_HI], "coarse_mm": args.coarse_mm}}


# ---------------------------------------------------------------------------------------------- draw control
ctl = [i for i, r in enumerate(ROWS) if r["kind"] != "random"]          # every non-random env sits at the centre ...
corner_of = {i: (r["band"], r["end"]) for i, r in enumerate(ROWS) if r["kind"] == "corner"}   # ... but its band
band_by_name = {b[0]: b for b in BANDS}
ctl_t = torch.tensor(ctl, dtype=torch.long)
_orig_duty_redraw = duty.redraw


def law_value(name, v):
    """A law parameter as the actuator would hold it: ``i_lim`` at most the board's 9.9 A (``DutyActuator``'s own cap)."""
    return min(float(v), da.I_LIM_MAX_A) if name == "i_lim" else float(v)


def duty_redraw(env_ids):
    u = _orig_duty_redraw(env_ids)
    ids = set(int(x) for x in torch.as_tensor(env_ids).reshape(-1).tolist())
    for i in ctl:
        if i not in ids:
            continue
        for typ in da.TYPES:
            for name in da.LAW_PARAMS:
                duty.laws[typ].p[name][i] = law_value(name, duty.priors[typ][name][0])
        duty.duty_cap[i] = float(da.ENV_PRIORS["duty_cap"][0])
        duty.delay_s[i] = float(da.ENV_PRIORS["delay_s"][0])
        duty.arc_margin[i] = float(da.ENV_PRIORS["arc_margin_rad"][0])
        if i in corner_of:
            name, end = corner_of[i]
            _, kind, key, lo, hi = band_by_name[name]
            v = lo if end == "lo" else hi
            if kind == "law":
                duty.laws[key[0]].p[key[1]][i] = law_value(key[1], v)
            elif kind == "cap":
                duty.duty_cap[i, key] = float(v)
            elif kind == "env" and key == "delay_s":
                duty.delay_s[i] = float(v)
            elif kind == "env":
                duty.arc_margin[i] = float(v)
    return u


duty.redraw = duty_redraw
_orig_pin_reset = pin_dr.reset
pin_refused = {}


def pin_reset(env_ids=None):
    _orig_pin_reset(env_ids)
    for i in ctl:
        r = ROWS[i]
        off = {"du": 0.0, "dd": 0.0, "dr": 0.0, "dphase": 0.0}
        if r["kind"] == "mount":
            off = dict(hpd.MEASURED_MOUNT_2026_12_18)
        elif i in corner_of and band_by_name[corner_of[i][0]][1] == "pin":
            name, end = corner_of[i]
            _, _, key, lo, hi = band_by_name[name]
            off[key] = lo if end == "lo" else hi
        try:
            pin_dr.set_offsets(torch.tensor([i]), off["du"], off["dd"], off["dr"], off["dphase"])
        except ValueError as exc:                        # a corner past the linkage's dead centre: report, keep nominal
            pin_refused[i] = str(exc)
            pin_dr.set_offsets(torch.tensor([i]))


pin_dr.reset = pin_reset
SL_STATE = {"ids": None}
if SLOP:
    _orig_slop_draw, _orig_slop_reset = slop.draw, slop.reset

    def slop_draw(k):
        """The slop module's draws, with the controlled envs set to the bands' centres (a slop corner: its end)."""
        d = _orig_slop_draw(k)
        pos = {int(e): j for j, e in enumerate(SL_STATE["ids"].tolist())}
        for i in ctl:
            if i not in pos:
                continue
            for key, (c, lo, hi) in SLOP_BANDS.items():
                v = c
                if i in corner_of and corner_of[i][0] == f"slop.{key}":
                    v = lo if corner_of[i][1] == "lo" else hi
                d[key][pos[i]] = float(v)
        return d

    def slop_reset(t, env_ids=None):
        SL_STATE["ids"] = (torch.arange(N) if env_ids is None
                           else torch.as_tensor(env_ids, dtype=torch.long).reshape(-1).cpu())
        try:
            return _orig_slop_reset(t, env_ids)
        finally:
            SL_STATE["ids"] = None

    slop.draw, slop.reset = slop_draw, slop_reset
_orig_band = co._band
_orig_credraw = contract.redraw
CB_STATE = {"ids": None}
# the sampler's own contract dicts (``build_obs_contract`` loads its copy): match them by path
cband_of = {id(b): path for path, b in contract_bands(contract.sim) if path != "board.phase_s"}
assert tuple(contract.legs) == tuple(KIT.LEGS), contract.legs
assert sorted(cband_of.values()) == sorted(p for p, _ in CBANDS), "the sampler's contract bands differ from the file's"


def band_patch(u, b):
    ids = CB_STATE["ids"]
    if ids is None or id(b) not in cband_of:
        return _orig_band(u, b)
    path = cband_of[id(b)]
    held = args.knee_set is not None and path == KNEE_LIMIT
    if held:
        b = KNEE_LIMIT_BEFORE_12_27
    lo, c, hi = float(b["lo"]), float(b["centre"]), float(b["hi"])
    uc = (c - lo) / (hi - lo) if hi > lo else 0.5
    u2 = u.clone()
    pos = {int(e): k for k, e in enumerate(ids.tolist())}
    name = "contract." + path
    for i in ctl:
        if i not in pos:
            continue
        val = uc
        if i in corner_of and corner_of[i][0] == name:
            val = 0.0 if corner_of[i][1] == "lo" else 1.0
        u2[pos[i]] = val
    out = _orig_band(u2, b)
    if held:
        out[:, [KIT.LEGS.index(leg) for leg in KNEE_SETS[args.knee_set]]] = KNEE_HELD_INSET_MM
    return out


def contract_redraw(ids, *a, **k):
    CB_STATE["ids"] = torch.as_tensor(ids).reshape(-1).cpu()
    try:
        return _orig_credraw(ids, *a, **k)
    finally:
        CB_STATE["ids"] = None


co._band = band_patch
contract.redraw = contract_redraw

# ---------------------------------------------------------------------------------------------- the light sn3 Scene
sc = object.__new__(KIT.Scene)
sc.torch, sc.env, sc.dev, sc.n = torch, uw, dev, N
sc.robot, sc.table = robot, uw.scene["sn3_table"]
assert not any(k.startswith("sn3_pad_") for k in uw.scene.rigid_objects), "pads in the scene"
bn = list(robot.body_names)
jn = list(robot.joint_names)
sc.foot_ids = [bn.index(f"{leg}_Footpad") for leg in KIT.LEGS]
sc.body_id = bn.index("body")
cs = uw.scene.sensors["contact_forces"]
sc.csens = cs
sc.foot_sids = [list(cs.body_names).index(f"{leg}_Footpad") for leg in KIT.LEGS]
sc.z_ground = torch.zeros(N, device=dev)
sc.front_sign, sc.left_sign, sc.corner_labels = 1.0, 1.0, ["?"] * 4
legs_term = [jn[j].split("_")[0] for j in term._pitch_joint_ids]
assert legs_term == list(KIT.LEGS), legs_term
hip_ids = [jn.index(f"{leg}_Hip_Femur_RevoluteJoint") for leg in KIT.LEGS]
knee_ids = [jn.index(f"{leg}_Femur_Tibia_RevoluteJoint") for leg in KIT.LEGS]
assert hip_ids == list(term._pitch_joint_ids) and knee_ids == list(term._knee_joint_ids)
fem_ids = [bn.index(f"{leg}_Femur") if f"{leg}_Femur" in bn else bn.index(f"{leg}_Hip") for leg in KIT.LEGS]
knee_sign = term._knee_sign
front = sc.calibrate_front()


def terrain_probe(xy):
    from isaaclab.sensors.ray_caster import RayCaster  # noqa: PLC0415
    from isaaclab.utils.warp import raycast_mesh  # noqa: PLC0415

    scanner = uw.scene.sensors.get("height_scanner")
    mesh = RayCaster.meshes.get(scanner.cfg.mesh_prim_paths[0] if scanner is not None else "/World/ground")
    starts = torch.zeros((int(xy.shape[0]), 3), dtype=torch.float32, device=xy.device)
    starts[:, :2] = xy.to(torch.float32)
    starts[:, 2] = 20.0
    dirs = torch.zeros_like(starts)
    dirs[:, 2] = -1.0
    z = raycast_mesh(starts.contiguous(), dirs.contiguous(), mesh=mesh)[0][:, 2]
    if not bool(torch.isfinite(z).all()):
        raise RuntimeError("terrain probe: a ray missed the terrain mesh")
    return z

masses = robot.root_physx_view.get_masses()
plant_total = masses.sum(dim=1).to(dev)
body_mass0 = masses[:, 0].clone().to(dev)


# ---------------------------------------------------------------------------------------------- one round
def reseed(seed: int) -> None:
    """Every generator the robots' draws and the bus noise come from, as a process started with ``--seed seed`` has it
    (the rows' own two are ``draw_rows``'s). The global generators are left alone: they feed the env's velocity command
    and gait clock, which nothing in the rise reads, and a trainer's own draws."""
    duty.gen.manual_seed(da.duty_seed(seed))
    pin_dr.gen.manual_seed(hpd.hip_pin_dr_seed(seed))
    contract.gen.manual_seed(co.contract_seed(seed))
    contract.gen_dev.manual_seed((co.contract_seed(seed) + 1) % (1 << 63))
    if SLOP:
        slop.gen.manual_seed(slop_dr.slop_dr_seed(seed))
    # The env step that resets the robots draws bus noise first, whenever a board or an IMU is due: from the clocks as
    # built (0), so that a later round's reset takes as many draws as the first one's
    for clock in (contract.t, contract.next_emit, contract.next_imu, contract.imu_truth["period"]):
        clock.zero_()


def duties(out: dict) -> tuple:
    """The hip and knee duties of a ``duty_servo`` servo's answer."""
    return out["hip"]["duty"], out["knee"]["duty"]


def rocking(roll, pitch, gap, lift_s: float, end_s: float) -> dict:
    """P6b's two rocking measures for a robot that lifted off at ``lift_s`` and is powered until ``end_s``, from its roll
    and pitch (deg) and lowest belly corner's gap (in) every ``TRACE_S`` (``2026-12-20_p6b_bands/rock_trace_report.md``,
    the words above section 1 and "Classes"): **swing**, the pitch peak to peak over the largest 4 s window from 2.5 s
    after lift-off, and the same over the hold's last 5 s; **a corner back on the table**, the lowest corner within
    0.15 in of the table and the tilt over 2 deg, both means over the hold's last second."""
    first = math.ceil(min(lift_s + 2.5, end_s - 1.0) / TRACE_S - 1e-6)
    last = min(math.ceil((end_s - 0.05) / TRACE_S - 1e-6), len(pitch))
    window = round(4.0 / TRACE_S)

    def swing(a, b):
        return float(np.ptp(pitch[a:min(b, last)])) if min(b, last) - a > 3 else 0.0

    end = slice(last - round(1.0 / TRACE_S), last)
    tilt, corner = max(abs(float(pitch[end].mean())), abs(float(roll[end].mean()))), float(gap[end].mean())
    return {"swing_deg": max(swing(a, a + window) for a in range(first, max(last - window, first + 1), 2)),
            "end_swing_deg": swing(last - round(5.0 / TRACE_S), last), "end_tilt_deg": tilt, "end_corner_gap_in": corner,
            "corner_on_table": corner < 0.15 and tilt > 2.0}


def rise(seed: int, driver, hold_s=T_END_S, start_hold_s=0.0, higher_in=0.0) -> dict:
    """One round of the table rise with the robots, table, tiles and spots ``seed`` draws; returns its rows and trace.

    ``driver(obs, s) -> (hip duty, knee duty)``, ``(N, 6)`` each in the action term's leg order (``KIT.LEGS``), once a
    50 Hz tick. ``obs`` is the contract's stand observation ``(N, 2635)``, all the robot has. ``s`` is the simulator's
    view of the same tick: ``t`` (s); ``phase`` ``(N,)`` (0 the start hold and the rise, 1 the powered hold, 2 duty 0:
    the driver's duty is replaced by 0); ``lifted`` ``(N,)``, the belly has left the table; ``h_lim``
    ``(N,)``; ``heights``, the teacher's per-leg heights; ``read_h`` / ``read_k``, the contract's rods; ``bits``, its stop bits; ``cap_h`` / ``cap_k``; ``teacher``; ``priv(rod_h, rod_k)``,
    the privileged servo's duties at these rods; and ``label``, its duties at the true ones, whoever drives.

    ``hold_s``: the powered hold at the top; ``start_hold_s``: a hold at the start height before the ramp. Each a number
    or ``(N,)`` per env. ``higher_in``: asked for on top of each row's rise, which is still what the row is scored on."""
    rows = draw_rows(seed)
    reseed(seed)
    lv_t = torch.tensor([r["level"] for r in rows], dtype=terr.terrain_levels.dtype, device=terr.terrain_levels.device)
    col_t = torch.tensor([r["col"] for r in rows], dtype=terr.terrain_types.dtype, device=terr.terrain_types.device)
    terr.terrain_levels[:] = lv_t
    terr.terrain_types[:] = col_t
    terr.env_origins[:] = terr.terrain_origins[lv_t, col_t]       # in place: the parkour term holds the same tensor
    for r in rows:
        r["tile"] = str(tile_names[r["level"], r["col"]])
        r["difficulty"] = D_LO + (D_HI - D_LO) * r["level"] / (N_ROWS - 1)
        sub = tg_cfg.sub_terrains[r["tile"]]
        lo_c, hi_c = sub.coarse_d_range
        r["coarse_amp_mm"] = 1000.0 * float(sub.coarse_amp_m) * min(max((r["difficulty"] - lo_c) / (hi_c - lo_c), 0.0), 1.0)
    assert all(r["tile"] == "parkour_flat" for r in rows), "an env off the flat columns"
    sc.origin = uw.scene.env_origins.clone()
    # P6b: the spot on the tile, and the first placement high over the terrain near it (the toes' xy is read from it)
    xy_off = torch.tensor([r["xy_off_m"] for r in rows], dtype=torch.float32, device=dev)
    spot = sc.origin[:, :2] + xy_off
    _g = torch.linspace(-1.8, 1.8, 19, device=dev)
    _gx, _gy = torch.meshgrid(_g, _g, indexing="ij")
    _pts = torch.stack([_gx.reshape(-1), _gy.reshape(-1)], dim=-1)
    z_near = terrain_probe((spot[:, None, :] + _pts[None]).reshape(-1, 2)).reshape(N, -1)
    z_first = z_near.max(dim=1).values + FIRST_PLACE_CLEAR_M
    sc.z_ground = z_first.clone()
    ground = {"near_spot_terrain_max_minus_min_m": [round(float(x), 4) for x in (z_near.max(dim=1).values
                                                                                 - z_near.min(dim=1).values).quantile(
        torch.tensor([0.0, 0.5, 1.0], device=dev))]}

    def col(key):
        return torch.tensor([r[key] for r in rows], dtype=torch.float32, device=dev)

    table_in, rise_in = col("table_in"), col("rise_in")
    mass_kg = col("mass_kg")
    h_start = table_in * IN + ROOT_ABOVE_BELLY_M
    h_cmd = h_start + (rise_in + higher_in) * IN
    assert float(h_cmd.max()) <= qmap.h_range[1]
    assert tuple(SN3W.LEGS) == tuple(KIT.LEGS), (SN3W.LEGS, KIT.LEGS)

    # sn3's hover: the robot's measured counts + the draw, through sn3's maps (hips; knees left convention)
    hover_counts = (torch.tensor([SN3RP.HOVER[j] for j in SN3W.JOINTS], dtype=torch.float64)[None, :]
                    + torch.tensor([r["hover_d_counts"] for r in rows], dtype=torch.float64))
    hover_ang = SN3W.CountMaps().angles_left(hover_counts).to(dev)
    th_start, tk_start = hover_ang[:, :6], hover_ang[:, 6:]
    if SLOP:
        # the reset's own slop draws, drawn ahead from a copy of the generator's state (the reset redraws them the same):
        # the hover counts are the encoder pose; the physical joints carry the hidden offsets (sn3's hanging sag)
        g_state, n_resets = slop.gen.get_state(), slop.resets
        slop.reset(None, None)
        pre = [None if t is None else t.clone() for t in (slop.off[0], slop.off[1], slop.dL[1])]
        from types import SimpleNamespace  # noqa: E402

        enc = SimpleNamespace(_hip_rod_len=lk.hip_actuator_length(th_start),
                              _knee_rod_len=lk.knee_actuator_length(th_start, tk_start, mount=mount), _hip_pin_dr=None)
        th_start, tk_start = slop.physical_targets(enc, th_start, tk_start, mount)
        slop.gen.set_state(g_state)
        slop.resets = n_resets
    jp = robot.data.default_joint_pos.clone()
    jp[:, hip_ids] = th_start.float()
    jp[:, knee_ids] = (tk_start * knee_sign).float()
    KIT.START.update({"z_ground": sc.z_ground.clone(), "xy_off": xy_off,
                      "q_table": sc.table_quat(col("tilt_pitch_deg").cpu(), col("tilt_roll_deg").cpu()),
                      "top_rel": table_in * IN, "joint_pos": jp,
                      "body_mass": body_mass0 + (mass_kg - plant_total)})
    zero = torch.zeros((N, A), device=dev)
    KIT.DONE["flag"] = torch.ones(N, dtype=torch.bool, device=dev)
    uw.step(zero)                                            # the reset: sn3_start_event places table and robot
    KIT.DONE["flag"] = torch.zeros(N, dtype=torch.bool, device=dev)
    mass_total = robot.root_physx_view.get_masses().sum(dim=1).to(dev)
    assert bool(((mass_total - mass_kg).abs() < 0.05).all()), "the mass draw did not land"
    assert bool(term._rod_sync_needed.all()), "the rods synced before the pins were set"
    pins = pin_dr.pins
    if SLOP:
        assert all((a is None and b is None) or torch.equal(a, b) for a, b in zip((slop.off[0], slop.off[1], slop.dL[1]), pre)), \
            "the reset's slop draws differ from the start's"

    # the controlled envs landed where asked
    for i in ctl[:3]:
        assert all(abs(float(duty.laws[t].p["v_max"][i, 0]) - float(duty.priors[t]["v_max"][0])) < 1e-5 or
                   corner_of.get(i, ("",))[0] == f"law.{t}.v_max" for t in da.TYPES), i

    def stall_force(p, cap):
        d0 = p["dead_band"]
        share = ((cap - d0) / (1.0 - d0)).clamp(0.0, 1.0)
        return torch.minimum(share * p["f_stall"], p["k_f"] * (p["i_lim"] - p["i_idle"]))

    # ---------------------------------------------------------------------------------------------- measurements
    def rod_loads():
        """The true rod loads (N) from what PhysX's implicit drive applied over the last substep: ``DutyActuator.
        _drive_torques``'s read, both of its corrections (P6b PR 3), without moving its ``_w_old`` on."""
        d = robot.data
        torque = d.applied_torque - d.joint_stiffness * pdt * d.joint_vel
        for typ, ids in (("hip", hip_ids), ("knee", knee_ids)):
            dw = d.joint_vel[:, ids] - duty._w_old[typ]
            torque[:, ids] -= d.joint_damping[:, ids] * torch.nan_to_num(dw)          # NaN: no substep since the reset
        th = d.joint_pos[:, hip_ids]
        tk = d.joint_pos[:, knee_ids] * knee_sign
        f_h, f_k = da.rod_forces(lk, th, tk, torque[:, hip_ids], torque[:, knee_ids] * knee_sign, mount, hip_pins=pins)
        return torch.nan_to_num(f_h), torch.nan_to_num(f_k)

    def pivots():
        """Each hip pivot's height from the body's tilt ``(N, 6)`` and its place on the body ``(N, 6, 2)`` (m)."""
        rq = robot.data.root_quat_w[:, None, :].expand(-1, 6, -1).reshape(-1, 4)
        rel = (robot.data.body_pos_w[:, fem_ids, :] - robot.data.root_pos_w[:, None, :]).reshape(-1, 3)
        pb = quat_apply_inverse(rq, rel)
        return (quat_apply(rq, pb)[:, 2] - pb[:, 2]).reshape(N, 6), pb[:, :2].reshape(N, 6, 2)

    def action(duty_h, duty_k):
        a = torch.zeros((N, A), device=dev)
        a[:, term._pitch_action_cols] = duty_h.float()
        a[:, term._knee_action_cols] = duty_k.float()
        return a

    def contract_rods():
        """The contract's rods (m) in the term's leg order, its stop bits (N,)."""
        raw, bits, _ = contract.evaluate()
        return (raw["hip_rod"][:, contract.inv_perm["hip"]], raw["knee_rod"][:, contract.inv_perm["knee"]], bits)

    q_table = KIT.START["q_table"]
    up_table = quat_apply(q_table, torch.tensor([0.0, 0.0, 1.0], device=dev).expand(N, 3))

    def place_table(z_ground_now):
        """The table's top at ``z_ground_now + table_in`` over the env's spot (sn3_kit.sn3_start_event's placement)."""
        top_c = torch.cat([spot, (z_ground_now + table_in * IN)[:, None]], dim=1)
        sc.table.write_root_pose_to_sim(torch.cat([top_c - 0.5 * KIT.TABLE_H * up_table, q_table], dim=-1))

    t_wall = time.time()
    for _ in range(int(round(SETTLE_S / dt))):                 # settled on the table, high over the terrain
        uw.step(zero)
    # P6b: the terrain under each toe's start xy (the ray probe at the toe's centre; the table only moves vertically from
    # here, so the xy is the start's). The ground is their mean: the table top sits table_in above it.
    toe_xy = robot.data.body_pos_w[:, sc.foot_ids, :2].clone()
    terr_toe = terrain_probe(toe_xy.reshape(-1, 2)).reshape(N, 6)
    z_final = terr_toe.mean(dim=1)
    f_leg = z_final[:, None] - terr_toe                       # + = this toe's terrain lower than the mean: it reaches further
    # the start: no toe inside the terrain (footpad centre and corners probed); the table is raised by what that needs and
    # lowered onto the terrain below
    _c = torch.tensor([[0.0, 0.0], [0.03, 0.03], [0.03, -0.03], [-0.03, 0.03], [-0.03, -0.03]], device=dev)
    terr_pad = terrain_probe((toe_xy[:, :, None, :] + _c[None, None]).reshape(-1, 2)).reshape(N, 6, 5).max(dim=2).values
    toe_at_final = sc.toe_bottom_z() - (z_first - z_final)[:, None]
    descent = ((terr_pad - toe_at_final).max(dim=1).values + DESCENT_CLEAR_M).clamp_min(0.0)
    z_hi = z_final + descent
    shift = (z_first - z_hi)[:, None]
    root = robot.data.root_link_pose_w.clone()
    root[:, 2] -= shift[:, 0]
    place_table(z_hi)
    robot.write_root_pose_to_sim(root)
    robot.write_root_velocity_to_sim(torch.zeros((N, 6), device=dev))
    n_desc = int(math.ceil(float(descent.max()) / DESCENT_M_S / dt)) + 1
    toe_moved = []          # the toes' xy drift from where the terrain was read: after the move, the descent, the settle
    for k in range(n_desc):
        uw.step(zero)
        if k == 0:
            toe_moved.append((robot.data.body_pos_w[:, sc.foot_ids, :2] - toe_xy).norm(dim=-1).max(dim=1).values)
        place_table(torch.maximum(z_final, z_hi - DESCENT_M_S * (k + 1) * dt))
    sc.z_ground = z_final.clone()
    KIT.START["z_ground"] = z_final.clone()
    toe_moved.append((robot.data.body_pos_w[:, sc.foot_ids, :2] - toe_xy).norm(dim=-1).max(dim=1).values)
    for _ in range(int(round(POST_DESCENT_S / dt))):
        uw.step(zero)
    toe_moved.append((robot.data.body_pos_w[:, sc.foot_ids, :2] - toe_xy).norm(dim=-1).max(dim=1).values)
    toe_moved = torch.stack(toe_moved, dim=1)
    print(f"[CHECK] toes' xy drift (max over legs; mm) after the move / descent / settle: p50 "
          f"{[round(1000 * float(x), 1) for x in toe_moved.median(dim=0).values]}, max "
          f"{[round(1000 * float(x), 1) for x in toe_moved.max(dim=0).values]}", flush=True)
    toe0 = sc.toe_bottom_z()
    toe0_terr = terrain_probe(robot.data.body_pos_w[:, sc.foot_ids, :2].reshape(-1, 2)).reshape(N, 6)
    i_cen = next((i for i, r in enumerate(rows) if r["kind"] == "centre"), 0)
    print(f"[CHECK] terrain under the toes vs their mean, centre env: {[round(-float(x) / IN, 2) for x in f_leg[i_cen]]} in; "
          f"lowered {float(descent.min()) * 1000:.0f}-{float(descent.max()) * 1000:.0f} mm "
          f"(median {float(descent.median()) * 1000:.0f}) in {n_desc} ticks", flush=True)

    teacher = ds.TeacherRule(N, dev, rule=args.teacher_rule,
                             **({} if args.pre_lift_cap == "on" else {"h_max_pre_lift_m": ds.TEACHER["h_max_m"]}),
                             **({} if args.cl_gain is None else {"cl_gain": args.cl_gain}),
                             **({} if args.cl_kp is None else {"cl_kp": args.cl_kp}), unwind_s=args.unwind_s)
    # the from_start teacher (SLA08 slop PR): floor offsets net of each leg's drawn toe drop (privileged), and a height
    # loop on the true body height, h_start plus the belly corners' mean gap gain (as G2 measures the rise)
    toe_drop_m = slop.toe_in * IN if SLOP and slop.toe_in is not None else None
    teacher.reset(slice(None), f_leg, toe_drop_m=toe_drop_m)
    z0 = robot.data.root_pos_w[:, 2].clone()
    g_start = sc.corner_gaps()
    gaps0 = g_start.mean(dim=1)
    lf_start = sc.load_frac(mass_total).sum(dim=1)      # the legs' load (shares) at the start, before the servo acts
    gap_min_ph = torch.full((N, 3), float("inf"), device=dev)   # each phase's lowest belly corner (rise, hold, duty 0)
    gap_min_t = torch.zeros(N, device=dev)
    r0, p0 = sc.roll_pitch()
    t0_ramp = torch.as_tensor(start_hold_s, dtype=torch.float64, device=dev).expand(N)
    hold = torch.as_tensor(hold_s, dtype=torch.float32, device=dev).expand(N)
    t_ramp = t0_ramp.float() + (h_cmd - h_start) / RATE_M_S
    t_end = t_ramp + hold

    def h_at(t):
        """The commanded height at time ``t``."""
        return torch.minimum(h_start + (RATE_M_S * (t - t0_ramp).clamp_min(0.0)).float(), h_cmd)

    def stand_obs(h_lim):
        """The contract's stand observation for ``(h_lim, q(h_lim))``: one angle for all six legs, the knee's in the
        left-leg convention (the posture map's and the contract's)."""
        q_hip, q_knee = qmap(h_lim)
        return contract.observe(torch.cat([h_lim[:, None], q_hip[:, None].expand(-1, 6), q_knee[:, None].expand(-1, 6)],
                                          dim=1), kind="stand")

    n_N = int(math.ceil(float(t_end.max()) / dt)) + 1
    n_0 = int(round(DUTY0_S / dt))
    assert (int(uw.episode_length_buf.max()) + n_N + n_0) * dt < EPISODE_S, "the round outlasts the episode's time-out"
    active = torch.ones(N, dtype=torch.bool, device=dev)
    unl_run = torch.zeros((N, 6), device=dev)
    unl_max = torch.zeros((N, 6), device=dev)
    unl_run_lo = torch.zeros((N, 6), device=dev)      # the same, counted only once the belly has left the table: G3
    unl_max_lo = torch.zeros((N, 6), device=dev)
    top_lf_min = torch.full((N, 6), float("inf"), device=dev)   # each leg's least load over the powered top's last 1 s
    tilt_abs = torch.zeros(N, device=dev)
    tilt_dev = torch.zeros(N, device=dev)
    gap_min = torch.full((N,), float("inf"), device=dev)
    gap_min_c = torch.full((N, 4), float("inf"), device=dev)   # each belly corner's lowest gap (G4, measured from the start)
    gapN = torch.full((N,), float("nan"), device=dev)
    z_end_N = torch.full((N,), float("nan"), device=dev)
    lift_t = torch.full((N,), float("nan"), device=dev)
    stop_ticks = torch.zeros(N, device=dev)
    stop_bits_seen = torch.zeros(N, dtype=torch.long, device=dev)
    ph_all = []
    err_h_all, err_k_all = [], []
    tr = {k: [] for k in ("t", "z", "roll", "pitch", "gap_mean", "h_lim", "duty_h", "duty_k", "rod_h", "rod_k", "tgt_h",
                          "tgt_k", "read_h", "read_k", "f_h", "f_k", "load_frac")}
    rock = []                                                   # roll, pitch, lowest belly corner, every TRACE_S
    sign_last = torch.zeros((N, 12), device=dev)                # each duty's last sign in the powered hold (0: none yet)
    reversals = torch.zeros(N, device=dev)
    knee_lowest = torch.full((N, 6), float("inf"), device=dev)  # each knee rod's shortest under power: furthest uncurled
    nan_seen = False
    contract.restart(slice(None))       # the robot's runner starts with the rise: its first build fills the past
    for kt in range(n_N + n_0):
        t = kt * dt
        lf = sc.load_frac(mass_total)
        gaps = sc.corner_gaps()
        lifted = (gaps > 0.1 * IN).all(dim=1)
        lift_t = torch.where(torch.isnan(lift_t) & lifted, torch.full_like(lift_t, t), lift_t)
        h_lim = h_at(t + dt)
        h_true = h_start + (gaps.mean(dim=1) - gaps0)
        tilt_dz, pivot_xy = pivots()
        short_m = None if args.unwind_s is None else ds.rods_short_m(
            lk, qmap, teacher.heights(h_lim, t), term._hip_rod_len, term._knee_rod_len, pins, mount)
        teacher.step(t, lf, lifted, tilt_dz, h_err=h_lim - h_true, short_m=short_m, pivot_xy=pivot_xy)
        f_h, f_k = rod_loads()
        read_h, read_k, bits = contract_rods()
        h_lim_next = h_at(t + 2 * dt)
        cap_h, cap_k = duty.duty_cap[:, 0:1], duty.duty_cap[:, 1:2]
        ending = active & (t >= t_end)
        if bool(ending.any()):
            z_end_N = torch.where(ending, robot.data.root_pos_w[:, 2], z_end_N)
            gapN = torch.where(ending, gaps.mean(dim=1), gapN)
            active = active & ~ending
        phase = torch.where(active, torch.where(t < t_ramp, 0, 1), 2)

        def priv(rod_h, rod_k):
            return SERVO.duty(teacher.heights(h_lim, t), teacher.heights(h_lim_next, t + dt), rod_h, rod_k, f_h, f_k,
                              duty.laws["hip"].p, duty.laws["knee"].p, cap_h, cap_k, hip_pins=pins, mount=mount)

        out = priv(term._hip_rod_len, term._knee_rod_len)
        dh_raw, dk_raw = driver(stand_obs(h_lim), {
            "t": t, "phase": phase, "lifted": torch.isfinite(lift_t), "h_lim": h_lim,
            "heights": teacher.heights(h_lim, t), "read_h": read_h, "read_k": read_k, "bits": bits, "cap_h": cap_h, "cap_k": cap_k, "teacher": teacher,
            "priv": lambda rod_h, rod_k: duties(priv(rod_h, rod_k)), "label": duties(out)})
        knee_lowest = torch.where(active[:, None], torch.minimum(knee_lowest, term._knee_rod_len.float()), knee_lowest)
        sat_h, sat_k = dh_raw.abs() >= cap_h, dk_raw.abs() >= cap_k
        on = active[:, None]
        dh = torch.where(on, dh_raw, torch.zeros_like(dh_raw))
        dk = torch.where(on, dk_raw, torch.zeros_like(dk_raw))
        sign = torch.where(phase[:, None] == 1, torch.sign(torch.cat([dh, dk], dim=1).float()), torch.zeros_like(sign_last))
        reversals += (sign * sign_last < 0).sum(dim=1)
        sign_last = torch.where(sign != 0, sign, sign_last)
        ph_all.append((phase.cpu(), f_h.abs().cpu(), f_k.abs().cpu(), (sat_h & on).cpu(), (sat_k & on).cpu()))
        err_h_all.append(torch.where(on, read_h - term._hip_rod_len, torch.full_like(read_h, float("nan"))).float().cpu())
        err_k_all.append(torch.where(on, read_k - term._knee_rod_len, torch.full_like(read_k, float("nan"))).float().cpu())
        stop_ticks += (active & (bits != 0)).float()
        stop_bits_seen |= torch.where(active, bits, torch.zeros_like(bits))
        uw.step(action(dh, dk))
        # the Orin's builder starts its history and memory afresh after a stop (the env's own reset on one is off here);
        # a tick the bus owner missed built nothing there, so it stopped nothing
        contract.restart((bits != 0) & ~contract.last_missed)
        lf = sc.load_frac(mass_total)
        touched = torch.isfinite(teacher.t_td)
        unl_run = torch.where(active[:, None] & touched & (lf < UNLOADED_FRAC), unl_run + dt, torch.zeros_like(unl_run))
        unl_max = torch.maximum(unl_max, unl_run)
        after_lo = active[:, None] & torch.isfinite(lift_t)[:, None] & (lf < UNLOADED_FRAC)   # touched down yet or not
        unl_run_lo = torch.where(after_lo, unl_run_lo + dt, torch.zeros_like(unl_run_lo))
        unl_max_lo = torch.maximum(unl_max_lo, unl_run_lo)
        in_top = (active & (t + dt >= t_end - TOP_WINDOW_S))[:, None]
        top_lf_min = torch.where(in_top, torch.minimum(top_lf_min, lf), top_lf_min)
        rr, pp = sc.roll_pitch()
        tilt_abs = torch.maximum(tilt_abs, torch.maximum(rr.abs(), pp.abs()))
        tilt_dev = torch.where(active, torch.maximum(tilt_dev, torch.maximum((rr - r0).abs(), (pp - p0).abs())), tilt_dev)
        gmin = sc.corner_gaps()
        gm1 = gmin.min(dim=1).values
        gap_min_t = torch.where(gm1 < gap_min, torch.full_like(gap_min_t, t), gap_min_t)
        gap_min = torch.minimum(gap_min, gm1)
        gap_min_c = torch.minimum(gap_min_c, gmin)
        ph_now = torch.where(active, torch.where(t < t_ramp, 0, 1), 2)
        gap_min_ph = torch.minimum(gap_min_ph, torch.where(torch.arange(3, device=dev)[None, :] == ph_now[:, None],
                                                           gm1[:, None], torch.full_like(gap_min_ph, float("inf"))))
        nan_seen |= not all(bool(torch.isfinite(x).all()) for x in (robot.data.joint_pos, dh, dk))
        if kt % 5 == 0:
            rock.append(torch.stack([torch.rad2deg(rr), torch.rad2deg(pp), gm1 / IN]).cpu())
            for key, val in (("t", torch.full((1,), t)), ("z", robot.data.root_pos_w[:, 2]), ("roll", rr), ("pitch", pp),
                             ("gap_mean", gmin.mean(dim=1)), ("h_lim", h_lim), ("duty_h", dh), ("duty_k", dk),
                             ("rod_h", term._hip_rod_len), ("rod_k", term._knee_rod_len), ("tgt_h", out["rod_h_tgt"]),
                             ("tgt_k", out["rod_k_tgt"]), ("read_h", read_h), ("read_k", read_k), ("f_h", f_h),
                             ("f_k", f_k), ("load_frac", lf)):
                tr[key].append(val.detach().float().cpu().numpy().copy())
    z_final = robot.data.root_pos_w[:, 2].clone()
    wall_s = time.time() - t_wall
    stall_h = stall_force(duty.laws["hip"].p, duty.duty_cap[:, 0:1]).cpu()
    stall_k = stall_force(duty.laws["knee"].p, duty.duty_cap[:, 1:2]).cpu()
    # each knee's shortest rod less where its lower limit really is
    knee_limit = (contract.cal[("knee", "limit_lo")] - contract.cal[("knee", "home_count")]) / contract.truth["cpm"]
    knee_margin_mm = 1000.0 * (knee_lowest - contract.sen["knee"]["window_m"][0]) - knee_limit - contract.truth["home_err"]

    # ---------------------------------------------------------------------------------------------- results
    PH = torch.stack([x[0] for x in ph_all])
    PFH, PFK = (torch.stack([x[j] for x in ph_all]) for j in (1, 2))
    PSH, PSK = (torch.stack([x[j] for x in ph_all]) for j in (3, 4))
    EH, EK = torch.stack(err_h_all), torch.stack(err_k_all)
    PHASES = ("rise", "powered_hold", "duty0")
    ROCK = torch.stack(rock).double().numpy()                   # (samples, 3, N)

    def qs(x):
        x = x[torch.isfinite(x)]
        if x.numel() == 0:
            return [None, None, None]
        return [float(torch.quantile(x, 0.5)), float(torch.quantile(x, 0.95)), float(x.max())]

    def by_phase(i):
        out = {}
        for k, name in enumerate(PHASES):
            m = PH[:, i] == k
            out[name] = {"ticks": int(m.sum()), "hip_force_n": qs(PFH[m, i].flatten()), "knee_force_n": qs(PFK[m, i].flatten()),
                         "hip_force_over_stall": qs((PFH[m, i] / stall_h[i]).flatten()),
                         "knee_force_over_stall": qs((PFK[m, i] / stall_k[i]).flatten()),
                         "hip_sat_frac": float(PSH[m, i].any(-1).float().mean()) if bool(m.any()) else None,
                         "knee_sat_frac": float(PSK[m, i].any(-1).float().mean()) if bool(m.any()) else None}
        return out

    STOP_NAMES = {v: k for k, v in co.STOP_BITS.items()}
    res_env = []
    for i, r in enumerate(rows):
        rise_gap = float(gapN[i] - gaps0[i]) / IN
        e = {**r, "env": i,
             "pins_offsets": {k: [round(float(v), 3) for v in pin_dr.offsets[i, a:b]] for k, (a, b) in hpd.DRAW_COLS.items()},
             "pin_refused": pin_refused.get(i),
             "rise_gap_in": rise_gap, "rise_root_in": float(z_end_N[i] - z0[i]) / IN,
             "rise_err_in": rise_gap - r["rise_in"],
             "sink_duty0_mm": 1000 * float(z_end_N[i] - z_final[i]),
             "lift_off_s": None if math.isnan(float(lift_t[i])) else float(lift_t[i]),
             "worst_abs_roll_pitch_deg": math.degrees(float(tilt_abs[i])),
             "tilt_change_deg": math.degrees(float(tilt_dev[i])),
             "corner_gap_min_in": float(gap_min[i]) / IN,
             "corner_gap_min_t_s": float(gap_min_t[i]),
             # env_flags reads these two and top_load_frac_min: unrounded, or a value just past a bar rounds onto it
             "corner_gap_start_in": [float(x) / IN for x in g_start[i]],
             "corner_gap_min_per_corner_in": [float(x) / IN for x in gap_min_c[i]],
             "corner_gap_min_by_phase_in": {n: (round(float(gap_min_ph[i, k]) / IN, 3)
                                                if math.isfinite(float(gap_min_ph[i, k])) else None)
                                            for k, n in enumerate(PHASES)},
             "legs_load_start": round(float(lf_start[i]), 3),
             "longest_unloaded_s": float(unl_max[i].max()),
             "longest_unloaded_leg": int(unl_max[i].argmax()),
             "longest_unloaded_after_liftoff_s": float(unl_max_lo[i].max()),
             "longest_unloaded_after_liftoff_leg": int(unl_max_lo[i].argmax()),
             "top_load_frac_min": [float(x) for x in top_lf_min[i]],
             "hold_reversals_per_s": float(reversals[i]) / float(hold[i]),
             "rocking": None if math.isnan(float(lift_t[i])) else rocking(*ROCK[:, :, i].T, float(lift_t[i]), float(t_end[i])),
             "teacher_i_h_mm": round(1000 * float(teacher.i_h[i]), 1),
             "t_touchdown_s": [None if not math.isfinite(float(x)) else round(float(x), 3) for x in teacher.t_td[i]],
             "f_leg_in": [round(float(x) / IN, 3) for x in f_leg[i]],
             "terrain_under_toes_vs_mean_in": [round(-float(x) / IN, 3) for x in f_leg[i]],
             "terrain_under_toes_spread_in": round(float(terr_toe[i].max() - terr_toe[i].min()) / IN, 3),
             "lowered_onto_terrain_mm": round(1000 * float(descent[i]), 1),
             "toe_xy_drift_mm_move_descent_settle": [round(1000 * float(x), 1) for x in toe_moved[i]],
             "toe0_above_terrain_in": [round(float(x) / IN, 3) for x in (toe0[i] - toe0_terr[i])],
             "hip_stall_n": round(float(stall_h[i].mean()), 1), "knee_stall_n": round(float(stall_k[i].mean()), 1),
             "knee_stall_min_n": round(float(stall_k[i].min()), 1),
             "knee_lower_limit_margin_mm": [round(float(x), 1) for x in knee_margin_mm[i]],
             "phases": by_phase(i),
             "read_err_mm": {"hip": qs((EH[:, i].abs() * 1000).flatten()), "knee": qs((EK[:, i].abs() * 1000).flatten()),
                             "hip_signed_mean": float(torch.nanmean(EH[:, i]) * 1000)},
             "stop_tick_frac": float(stop_ticks[i]) / max(1.0, float((PH[:, i] < 2).sum())),
             "contract_truth": {k: [round(float(x), 3) for x in contract.truth[k][i]] for k in ("pot_lo", "pot_hi", "play",
                                                                                              "drift", "dz", "cpm")},
             "stop_bits": sorted(STOP_NAMES[b] for b in STOP_NAMES if int(stop_bits_seen[i]) & b)}
        if SLOP:
            def per_leg(t, f=float, nd=2):
                return None if t is None else [round(f(x), nd) for x in t[i]]

            e["slop"] = {"kv": per_leg(slop.kv, nd=0), "ratio": per_leg(slop.ratio, nd=3), "toe_in": per_leg(slop.toe_in),
                         "home_knee_counts": per_leg(slop.home_counts[1], nd=1),
                         "sag_hip_deg": per_leg(slop.off[0], lambda x: math.degrees(float(x))),
                         "sag_knee_deg": per_leg(slop.off[1], lambda x: math.degrees(float(x)))}
        e.update(GATES.env_flags(e))
        res_env.append(e)
    return {"rows": res_env, "trace": tr, "teacher": teacher.cfg, "ground": ground,
            "toe_drop_netted": toe_drop_m is not None and args.teacher_rule == "from_start",
            "lowered_mm_p50_max": [round(1000 * float(descent.median()), 1), round(1000 * float(descent.max()), 1)],
            "wall_s": wall_s, "nan_seen": nan_seen}


# ---------------------------------------------------------------------------------------------- the scoring run
def scoring_driver():
    """``--servo``'s driver for :func:`rise`, and its settings for ``check.json``."""
    if args.servo == "net":
        net, ck = SN.load(args.ckpt, net_config(), dev, knee_bands_before_12_27=args.knee_bands_before_12_27,
                          hip_play_before_12_28=args.hip_play_before_12_28)

        @torch.no_grad()
        def drive_net(obs, s):
            return SN.capped(net(obs), s["cap_h"], s["cap_k"])

        return drive_net, {"ckpt": Path(args.ckpt).name, "round": ck["round"], "args": ck["args"]}
    if args.servo == "priv":
        cfg = {"kp_per_s": SERVO.kp, "force_ff": SERVO.force_ff, "rods": args.rods}
        if args.rods == "contract":
            return (lambda obs, s: s["priv"](s["read_h"], s["read_k"])), cfg
        return (lambda obs, s: s["label"]), cfg

    def posture(servo):
        return lambda obs, s: duties(servo.duty(s["heights"] if args.servo == "posture_floors" else s["h_lim"],
                                                s["read_h"], s["read_k"], s["cap_h"], s["cap_k"], mount=mount))

    if args.rowset == "sweep":
        cfgs = sorted({(r["gain"], r["band_mm"]) for r in ROWS})
        drivers = {c: posture(ds.PostureServo(lk, qmap, gain_per_m=c[0], dead_band_m=c[1] / 1000.0)) for c in cfgs}
        cfg_mask = {c: torch.tensor([(r["gain"], r["band_mm"]) == c for r in ROWS], device=dev)[:, None] for c in cfgs}

        def sweep(obs, s):
            dh, dk = torch.zeros_like(s["read_h"]), torch.zeros_like(s["read_k"])
            for c, drive in drivers.items():
                o = drive(obs, s)
                dh, dk = torch.where(cfg_mask[c], o[0], dh), torch.where(cfg_mask[c], o[1], dk)
            return dh, dk

        return sweep, {"sweep": [list(c) for c in cfgs]}
    servo = ds.PostureServo(lk, qmap, gain_per_m=ds.POSTURE_GAIN_PER_M if args.gain is None else args.gain,
                            dead_band_m=ds.POSTURE_DEAD_BAND_M if args.band_mm is None else args.band_mm / 1000.0)
    return posture(servo), {"gain_per_m": servo.gain, "dead_band_m": servo.band}


if __name__ == "__main__":
    drive, servo_cfg = scoring_driver()
    rnd = rise(args.seed, drive, hold_s=args.hold_s)
    rand = [e for e in rnd["rows"] if e["kind"] == "random"]
    cen = [e for e in rnd["rows"] if e["kind"] == "centre"]
    dead_zone = [e for e in rand if "hip_pot_dead_zone" in e["stop_bits"]]       # the real robot stops there
    res = {"what": "P6a2 PR D check: sn3's table rise on the duty robot; P6b PR 1: on SH's field terrain", "servo": args.servo, "servo_cfg": servo_cfg,
           "set": args.rowset, "knee_set": args.knee_set, "verdict": GATES.verdict(rand, rnd["rows"], cen),
           # a run that blew up has no score
           "bar": None if rnd["nan_seen"] else GATES.bar({args.seed: rnd["rows"]}),
           "dead_zone_robots": {**GATES.counts(dead_zone), "falls": sum(e["G4_fell"] for e in dead_zone)},
           "teacher_rule": args.teacher_rule, "repeats": args.repeats, "rows": rnd["rows"], "bands": [b[:2] + b[3:] for b in BANDS],
           "imported": imported, "env_vars": want, "compose_notes": notes, "front": front, "ground": rnd["ground"],
           "seed": args.seed, "num_envs": N, "step_dt": dt, "physics_dt": pdt, "wall_s": rnd["wall_s"], "nan_seen": rnd["nan_seen"],
           "pin_spec": pin_dr.spec, "pin_refused": pin_refused,
           "slop": {"env": SLOP_ENV, "spec": slop.spec, "centre": {k: v[0] for k, v in SLOP_BANDS.items()}} if SLOP else None,
           "teacher": rnd["teacher"] if args.servo in ("priv", "posture_floors") else None,
           "teacher_toe_drop_netted": rnd["toe_drop_netted"],
           "scenario": {"hover": "sn3_replay.HOVER + hover_d_counts through sn3_wrapper.CountMaps", "rate_m_s": RATE_M_S, "t_end_s": args.hold_s, "duty0_s": DUTY0_S,
                        "bands": SCENARIO,
                        "terrain": {"sh_env": str(SH_ENV.relative_to(REPO)), "sh_keys": SH_TERRAIN,
                                    "flat_columns_only": True, "coarse": want.get("KRABBY_FIELD_COARSE"),
                                    "coarse_mm_row9": args.coarse_mm, "levels": [LEVEL_LO, LEVEL_HI], "xy_half_m": XY_HALF_M,
                                    "generator": TERRAIN_CFG, "first_place_clear_m": FIRST_PLACE_CLEAR_M,
                                    "descent_clear_m": DESCENT_CLEAR_M, "descent_m_s": DESCENT_M_S,
                                    "post_descent_s": POST_DESCENT_S, "lowered_mm_p50_max": rnd["lowered_mm_p50_max"]}},
           "pre_lift_cap": args.pre_lift_cap,
           "pass_numbers": GATES.PASS_NUMBERS}
    (out_dir / "check.json").write_text(json.dumps(res, indent=1))
    sel = sorted(set([i for i, r in enumerate(ROWS) if r["kind"] != "random"] + list(range(min(32, N)))))
    np.savez_compressed(out_dir / "trace.npz", env_ids=np.array(sel),
                        **{k: (np.stack(v)[:, 0] if k == "t" else np.stack(v)[:, sel]) for k, v in rnd["trace"].items()})
    print("VERDICT", json.dumps(res["verdict"], indent=1), "wall", round(rnd["wall_s"]), flush=True)
    rocked = [(e["env"], e["rocking"]) for e in rand if e["rocking"]]
    print(f"ROCKING, {len(rocked)} lifted random robots, {args.hold_s:g} s hold: largest swing "
          f"{max((m['swing_deg'] for _, m in rocked), default=0.0):.1f} deg; over 5 deg "
          f"{[i for i, m in rocked if m['swing_deg'] > 5.0]}; a corner back on the table "
          f"{[i for i, m in rocked if m['corner_on_table']]}", flush=True)
    print("NICK'S BAR, this seed alone (it allows 9 falls over three seeds)", json.dumps(res["bar"]), flush=True)
    print("OF THEM, a hip pot in its dead zone", json.dumps(res["dead_zone_robots"]), flush=True)
    env.close()
    app.close()
