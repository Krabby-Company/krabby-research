#!/usr/bin/env python3
"""The stand network's golden check (gate G4): do this machine's observation builder and network give the simulator's
duties? Needs numpy, onnxruntime and this checkout's ``firmware`` package (python-can and cantools), nothing else.

  python check_export.py            # from anywhere; exit code 0 = PASS

``goldens.npz`` holds simulated table rises as the Orin would have received them: every 50 Hz tick, the newest decoded
TELEMETRY and STATUS signals of each board and sample of each IMU, with their times. Each tick goes the robot's own way:
those signals through ``firmware.stm.robot_state.robot_state``, the height command through the contract's posture map,
both through ``firmware.stm.obs_contract.ContractBuilder``, and its observation through ``stand_net.onnx``. The 12 duties
must be within :data:`DUTY_TOL` of those the simulator's torch builder and network gave, and the builder must stop and
start again on the simulator's ticks. A tick the bus owner missed builds nothing, there as here.

One thing the robot can't report yet: a yaw's ``homed_this_boot`` (P3d), so the check sets it.
"""
from __future__ import annotations

import hashlib
import json
import platform
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[6]))  # this checkout's firmware package, the builder under test

from firmware.stm import obs_contract as oc  # noqa: E402
from firmware.stm.imu_slots import ImuSlots  # noqa: E402
from firmware.stm.mcu_can import KneeHome, RxSnapshot, RxStamp  # noqa: E402
from firmware.stm.robot_state import robot_state  # noqa: E402

#: Fixed before the first run (P6-EXPORT-PLAN.md). The board's smallest duty step is 0.001.
DUTY_TOL, OBS_TOL = 1e-4, 1e-6
DUTY_STEP = 0.001


class RecordedSdk:
    """What ``robot_state()`` reads from the CAN SDK, at one recorded tick."""

    def __init__(self, contract: dict, calibration: dict, start: float):
        self.legs = contract["leg_ids"]
        self.frames = {slot: calibration["imu"][slot]["frame"] for slot in oc.IMU_SLOTS}
        self.imu = ImuSlots()
        # homed; the count (P3's, at the curl end) isn't read here: the calibration's own home_count is
        self.homes = {leg: KneeHome(count=int(calibration["joints"][str(leg)]["K"]["home_count"]), mono=start)
                      for leg in self.legs}

    def load(self, rec: dict, k: int) -> None:
        telemetry, status, stamps = {}, {}, {}
        for i, leg in enumerate(self.legs):
            f = dict(zip(rec["board_fields"], rec["board"][k, i].tolist()))
            telemetry[leg] = {"J1_HALL": f["hall_y"], "J2_HALL": 0, "J3_HALL": f["hall_k"],
                              "J1_POT": 0, "J2_POT": f["pot"], "J3_POT": 0,
                              "J1_DUTY": f["duty_y"] * DUTY_STEP, "J2_DUTY": f["duty_h"] * DUTY_STEP,
                              "J3_DUTY": f["duty_k"] * DUTY_STEP}
            status[leg] = {"J1_CURRENT_MA": 0, "J2_CURRENT_MA": f["ma_h"], "J3_CURRENT_MA": f["ma_k"],
                           "J1_LOWER": 0, "J2_LOWER": f["lo_h"], "J3_LOWER": f["lo_k"],
                           "J1_UPPER": 0, "J2_UPPER": f["hi_h"], "J3_UPPER": f["hi_k"], "READY": 1}
            at = float(rec["board_receive"][k, i])
            for kind in ("telemetry", "status"):
                stamps[(leg, kind)] = RxStamp(count=2, mono=at, prev_mono=at - 0.05, kernel=None, channel="can0")
        self.rx = RxSnapshot(telemetry=telemetry, status=status, board_info={}, stamps=stamps, uptime_resets={},
                             last_uptime_reset_mono={}, foreign_total=0, last_foreign=None, sent={}, channels=("can0",),
                             receive_alive={"can0": True}, error_frames={}, undecodable={}, knee_homes=self.homes)
        for i, slot in enumerate(oc.IMU_SLOTS):
            roll, pitch, *gyro = rec["imu"][k, i].tolist()
            self.imu.update(slot, valid=bool(rec["imu_valid"][k, i]), frame=self.frames[slot],
                            values={"roll_rad": roll, "pitch_rad": pitch, "gyro_rad_s": gyro, "accel_m_s2": None},
                            sample_time=float(rec["imu_sample"][k, i]), receive_time=float(rec["imu_receive"][k, i]))

    def rx_snapshot(self) -> RxSnapshot:
        return self.rx


def height_command(contract: dict, h_lim: float) -> list[float]:
    """The network's command for one height limit (m): ``(h_lim, the hip angle x 6, the knee angle x 6)``."""
    q = contract["command"]["posture_map"]
    hip, knee = (float(np.interp(h_lim, q["h_m"], q[key])) for key in ("hip_rad", "knee_left_rad"))
    return [h_lim] + [hip] * 6 + [knee] * 6


def load_goldens(path: Path = HERE / "goldens.npz") -> dict:
    """``{recording: its arrays, its calibration}``."""
    with np.load(path, allow_pickle=False) as z:
        fields, out = z["board_fields"].tolist(), {}
        for key in z.files:
            if "/" in key:
                name, array = key.split("/")
                out.setdefault(name, {"board_fields": fields})[array] = z[key]
    for rec in out.values():
        rec["calibration"] = json.loads(str(rec["calibration"]))
    return out


def load_network(path: Path = HERE / "stand_net.onnx"):
    """``obs (2635,) -> duty (12,)``, on one CPU thread."""
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
    return lambda obs: session.run(["duty"], {"obs": obs.astype(np.float32)[None]})[0][0]


def replay(contract: dict, network, rec: dict) -> dict:
    """One recording through this machine's builder and network, against what the simulator had."""
    sdk = RecordedSdk(contract, rec["calibration"], float(rec["board_receive"].min()) - 1.0)
    builder = oc.ContractBuilder(contract, rec["calibration"])  # refuses a calibration outside the trained ranges
    obs_row = {int(k): row for k, row in zip(rec["obs_tick"], rec["obs"])}
    res = {"built": 0, "missed": int(rec["missed"].sum()), "stops": 0, "stop_mismatch": 0, "compared": 0,
           "duty_err": 0.0, "obs_compared": 0, "obs_memory_full": 0, "obs_err": 0.0, "reasons": set(), "ms": []}
    memory = contract["layout"]["memory"]["stand"]
    fill, since_stop = int(memory["snapshots"]) * int(memory["every_ticks"]), 0
    for k in range(len(rec["now"])):
        if rec["missed"][k]:
            continue
        sdk.load(rec, k)
        t0 = time.perf_counter()
        state = robot_state(sdk, now=float(rec["now"][k]))
        for board in state["boards"]:
            for joint in board["joints"]:
                if joint["name"] == "Y":
                    joint["homed_this_boot"] = True
        built = builder.build(state, height_command(contract, float(rec["h_lim"][k])), kind="stand")
        duty = None if built.stop else network(built.obs)
        res["ms"].append(1000.0 * (time.perf_counter() - t0))
        res["built"] += 1
        res["stops"] += int(built.stop)
        res["reasons"] |= {r.split(":")[0] for r in built.reasons}
        res["stop_mismatch"] += int(built.stop != bool(rec["stop"][k]))
        since_stop = 0 if built.stop else since_stop + 1
        if built.stop or rec["stop"][k]:
            continue
        res["compared"] += 1
        res["duty_err"] = float(np.fmax(res["duty_err"], np.nan_to_num(np.abs(duty - rec["duty"][k]), nan=np.inf).max()))
        if k in obs_row:
            res["obs_compared"] += 1
            res["obs_memory_full"] += int(since_stop > fill)
            res["obs_err"] = float(np.fmax(res["obs_err"], np.abs(built.obs - obs_row[k]).max()))
    res["pass"] = bool(res["compared"] and res["obs_memory_full"] and not res["stop_mismatch"]
                       and res["duty_err"] <= DUTY_TOL and res["obs_err"] <= OBS_TOL)
    return res


def main(export: Path = HERE) -> int:
    """Check the export in this folder (P6c's own, unless another export's ``check_export.py`` names its folder)."""
    import onnxruntime

    contract = oc.load_contract(export / "contract.json")
    print(f"python {platform.python_version()} {platform.machine()}, numpy {np.__version__}, onnxruntime "
          f"{onnxruntime.__version__}, builder {oc.__file__}")
    sha = hashlib.sha256((export / "stand_net.onnx").read_bytes()).hexdigest()
    ok = sha == contract["network"]["onnx_sha256"]
    print(f"stand_net.onnx {sha[:16]} {'is' if ok else 'IS NOT'} the contract's")
    network = load_network(export / "stand_net.onnx")
    goldens = load_goldens(export / "goldens.npz")
    ok &= bool(goldens)
    for name, rec in goldens.items():
        r = replay(contract, network, rec)
        ok &= r["pass"]
        print(f"{'pass' if r['pass'] else 'FAIL'} {name}: {r['built']} ticks built, {r['missed']} missed; {r['stops']} stops "
              f"{sorted(r['reasons'])}, {r['stop_mismatch']} not the simulator's; worst duty error {r['duty_err']:.2e} over "
              f"{r['compared']} ticks (at most {DUTY_TOL:g}); worst observation error {r['obs_err']:.2e} over "
              f"{r['obs_compared']}, {r['obs_memory_full']} with the memory full (at most {OBS_TOL:g}); ms a tick: median {np.median(r['ms']):.2f}, "
              f"99 % {np.percentile(r['ms'], 99):.2f}, worst {max(r['ms']):.2f}")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
