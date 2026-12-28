#!/usr/bin/env python3
"""Makes an export's ``stand_net.onnx``, ``contract.json`` and ``goldens.npz`` from a checkpoint and what
``record_export.py`` read from the simulator. No simulator: torch, onnx and numpy.

  python build_export.py --ckpt CKPT --goldens DIR --ranges DIR --export DIR
"""
import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
Q_JSON = HERE.parents[1] / "2026-12-18_p6a2_duty_plant/results/q_sla08_nominal.json"
sys.path[:0] = [str(HERE.parents[6]), str(HERE)]

import stand_net  # noqa: E402
from firmware.stm import obs_contract as oc  # noqa: E402

DUTY_STEP = 0.001
MEMORY_TICKS = 2000
#: ``contract_obs``'s: a current limit (mA) for each mV of VREF, and the most the board can set
VREF_MA_PER_MV, VREF_MAX_MV = 3.3, 3000.0
#: ``contract_obs.BOARD_FIELDS`` (that module needs Isaac's package); the duties are stored in steps of 0.001
BOARD_FIELDS = ("pot", "hall_k", "hall_y", "duty_h", "duty_k", "duty_y", "ma_h", "ma_k", "lo_h", "hi_h", "lo_k", "hi_k")
SPREAD_FLOOR = 0.001  # ``train.py``'s ``standardise`` adds it to every spread


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_onnx(net, export: Path) -> Path:
    path = export / "stand_net.onnx"
    torch.onnx.export(net, torch.zeros(1, stand_net.N_OBS), str(path), input_names=["obs"], output_names=["duty"],
                      opset_version=17, dynamo=False)
    return path


# ---------------------------------------------------------------------------------------------- the contract
def trained_ranges(contract: dict, bands: dict, ranges: dict) -> dict:
    """The contract's slots, filled. A constant drawn straight from a band gets the band's ends (which training's draws
    come within 2 % of but never touch: a duty cap of exactly 1.0 or a pot end of exactly 0 is inside the band). One
    worked out from several draws gets the lowest and highest value training had."""
    sim, nominal = contract["sim"], contract["nominal_calibration"]
    cpm = nominal["knee"]["counts_per_mm"]
    rp, yaw = sim["imu"]["mount_rp_error_rad"], sim["imu"]["mount_yaw_error_rad"]
    band = {"hip.pot_lo": sim["hip_pot"]["pot_lo"], "hip.pot_hi": sim["hip_pot"]["pot_hi"],
            "yaw.period": sim["yaw_hall"]["period"]}
    band = {k: (b["lo"], b["hi"]) for k, b in band.items()}
    e = sim["knee_hall"]["counts_per_mm_error"]
    band["knee.counts_per_mm"] = (round(cpm * (1.0 + e["lo"]), 6), round(cpm * (1.0 + e["hi"]), 6))
    for typ in oc.TYPES:
        band[f"{typ}.duty_cap"] = tuple(bands["robot"]["duty_cap"][1:3])
        band[f"{typ}.vref_mv"] = tuple(round(min(1000.0 * amps / VREF_MA_PER_MV, VREF_MAX_MV), 3)
                                       for amps in bands["law"][typ]["i_lim"][1:3])
    for slot in oc.IMU_SLOTS:
        assert nominal["imu"][slot]["mount_rpy_rad"] == [0.0, 0.0, 0.0]
        band.update({f"imu.{slot}.mount_{axis}_rad": (b["lo"], b["hi"]) for axis, b in
                     (("roll", rp), ("pitch", rp), ("yaw", yaw))})
    out = {"note": contract["trained_ranges"]["note"]}
    for name, slot in contract["trained_ranges"].items():
        if name == "note":
            continue
        out[name] = dict(slot)
        if slot.get("origin"):
            continue
        lo, hi = ranges["drawn"][name]
        if name in band:
            b_lo, b_hi = band[name]
            width = b_hi - b_lo
            assert b_lo - 1e-6 * width <= lo <= b_lo + 0.02 * width, (name, lo, band[name])
            assert b_hi - 0.02 * width <= hi <= b_hi + 1e-6 * width, (name, hi, band[name])
            lo, hi = b_lo, b_hi
        out[name].update(lo=lo, hi=hi, source="the band it was drawn from" if name in band else "training's lowest and highest")
    return out


def inputs(contract: dict, net) -> dict:
    """Each reading's mean and spread in training's first round, which the network's input scaling is fixed to, and the
    readings that never changed. Those are certain: a weight on an input that is always at its mean gets no gradient, so
    it still is what the seed's initialisation gave it (P6c's full run's, which a fine-tune of it starts from). A switched
    off reading's weights are all 0."""
    torch.manual_seed(100_000)  # ``train.py``: the seed, then the network, nothing drawn between
    start = stand_net.StandNet().layers[0].weight.data
    untouched = (net.layers[0].weight.data == start).all(dim=0)
    off = (net.layers[0].weight.data == 0.0).all(dim=0)
    fields, n = [], 0
    lay = contract["layout"]
    for section, group in (("frame", lay["frame"]), ("limits", lay["limits"]), ("command", lay["command"]["stand"])):
        for f in group:
            ix = slice(n, n + int(f["n"]))
            std = (net.spread[ix].double() - SPREAD_FLOOR).clamp_min(0.0)
            fields.append({"name": f["name"], "section": section, "mean": net.mean[ix].tolist(), "std": std.tolist(),
                           "constant_in_round_1": (std < 1e-6).tolist(), "never_changed": untouched[ix].tolist(),
                           "switched_off": off[ix].tolist()})
            n += int(f["n"])
    width = sum(int(f["n"]) for f in lay["frame"])
    for t in range(contract["history_ticks"]):  # the past copies of a reading agree with it
        for flag in (untouched, off):
            assert torch.equal(flag[n + t * width:n + (t + 1) * width], flag[:width])
    return {"note": "in the contract's units (after each field's offset and scale). A reading is cut at mean +- "
                    f"{stand_net.INPUT_CLAMP:g} x (std + {SPREAD_FLOOR:g}); its past copies share its scaling. constant_in_round_1: a "
                    f"change of {stand_net.INPUT_CLAMP * SPREAD_FLOOR:g} or more reads as that cut. never_changed: in no training round, so the "
                    "network's weights on it are still random and its answer to a change means nothing. switched_off: the network's "
                    "weights on it are 0, now and in the past, so it never moves a duty",
            "fields": fields}


def build_contract(net, ck: dict, ckpt: Path, ranges: dict, onnx: Path) -> dict:
    contract = oc.load_contract()
    assert contract["version"] == ck["contract_version"]
    scenario = ck["bands"]["scenario"]
    q = [r for r in json.loads(Q_JSON.read_text())["rows"] if r.get("feasible")]
    assert ck["outputs"] == [f"{leg}_{joint}" for joint in ("hip", "knee") for leg in contract["legs"]]
    contract["trained_ranges"] = trained_ranges(contract, ck["bands"], ranges)
    contract["network"] = {
        "file": "stand_net.onnx", "onnx_sha256": sha256(onnx), "checkpoint": os.path.relpath(ckpt, onnx.parent),
        "checkpoint_sha256": sha256(ckpt), "kind": "stand", "input": "obs", "input_width": stand_net.N_OBS, "output": "duty",
        "dtype": "float32", "tick_s": contract["rates"]["tick_s"]}
    contract["outputs"] = {
        "note": "the network's 12 duties in order; + extends the actuator, as SET_DUTY's. The runtime cuts each to +- its "
                "joint's calibrated duty_cap, as the simulated robot did, and sends every yaw 0 on every tick",
        "joints": [{"name": name, "leg_id": contract["leg_ids"][contract["legs"].index(name.split("_")[0])],
                    "joint": oc.LETTER[name.split("_")[1]]} for name in ck["outputs"]],
        "yaw_duty": 0.0}
    contract["command"] = {
        "note": "h_lim is the body's height above the ground (m), h_start = table_in x 0.0254 + root_above_belly_m. The tick at time "
                "t (s) after the rise's start is given h_lim = min(h_start + rate_m_s x (t + tick_s), h_start + "
                "rise_in x 0.0254), and the posture map's hip and knee angles at h_lim (linear between rows, held at its "
                "ends), the same for all six legs, the knee's in the left legs' convention",
        "rate_m_s": 0.005, "root_above_belly_m": 0.15875, "table_in": scenario["table_in"][1:], "rise_in": scenario["rise_in"][1:],
        "posture_map": {"h_m": [r["h_m"] for r in q], "hip_rad": [r["hip_rad"] for r in q],
                        "knee_left_rad": [r["knee_left_rad"] for r in q]}}
    contract["inputs"] = inputs(contract, net)
    return contract


# ---------------------------------------------------------------------------------------------- the goldens
def pick(raw) -> dict:
    """Three robots: a rise with no stop, the most missed ticks of those with none, and one whose pot sits in the
    dead zone from the start, so the builder stops every tick until the hip has moved, then starts afresh: the latest
    such start that still leaves time for the 40 s memory to fill."""
    on = raw["phase"] < 2
    stop = (raw["bits"] != 0) & on & ~raw["missed"]
    stops, missed = stop.sum(0), (raw["missed"] & on).sum(0)
    clean = np.flatnonzero(stops == 0)
    most_missed = int(clean[np.argmax(missed[clean])])
    plain = int(next(i for i in clean if i != most_missed))
    last = {int(i): int(np.flatnonzero(stop[:, i]).max()) for i in np.flatnonzero(stops)}
    print(f"robots with a stop: {len(last)} of {stops.size}, the last one's tick {sorted(last.values())}")
    refills = {i: k for i, k in last.items() if int((on & ~raw["missed"])[k + 1:, i].sum()) > MEMORY_TICKS}
    return {"plain": plain, "missed_ticks": most_missed, "stop_and_restart": max(refills, key=refills.get)}


def build_goldens(folder: Path, export: Path) -> None:
    raw = np.load(folder / "goldens_raw.npz")
    raw = {k: raw[k] for k in raw.files}
    robots = json.loads((folder / "goldens_calibration.json").read_text())
    duty_cols = [i for i, name in enumerate(BOARD_FIELDS) if name.startswith("duty")]
    board = raw["board"].copy()
    board[..., duty_cols] /= DUTY_STEP
    whole = np.rint(board)
    assert np.abs(board - whole).max() < 1e-3, "a board value the wire can't carry"
    on = raw["phase"] < 2
    for name in ("hi_h", "lo_k", "hi_k", "lo_h", "duty_y"):
        print(f"{name}: not 0 in {float((whole[..., BOARD_FIELDS.index(name)] != 0)[on].mean()):.2e} of joint ticks")
    out = {"board_fields": np.array(BOARD_FIELDS)}
    for name, i in pick(raw).items():
        t = int(on[:, i].sum())
        assert on[:t, i].all()
        at = raw["obs_tick"] < t
        rec = {"now": raw["now"], "board": whole.astype(np.int32), "board_receive": raw["board_receive"], "imu": raw["imu"],
               "imu_sample": raw["imu_sample"], "imu_receive": raw["imu_receive"], "imu_valid": raw["imu_valid"],
               "h_lim": raw["h_lim"], "stop": raw["bits"] != 0, "missed": raw["missed"], "duty": raw["duty"]}
        out.update({f"{name}/{k}": v[:t, i] for k, v in rec.items()})
        out.update({f"{name}/obs_tick": raw["obs_tick"][at], f"{name}/obs": raw["obs"][at, i],
                    f"{name}/calibration": np.array(json.dumps(robots[i]))})
        print(f"{name}: robot {i}, {t} ticks, {int(rec['missed'][:t, i].sum())} missed, {int(rec['stop'][:t, i].sum())} stops")
    np.savez_compressed(export / "goldens.npz", **out)


def main() -> None:
    ap = argparse.ArgumentParser()
    for name in ("--ckpt", "--goldens", "--ranges", "--export"):
        ap.add_argument(name, required=True, type=lambda p: Path(p).resolve())
    args = ap.parse_args()
    ck = torch.load(args.ckpt, map_location="cpu", weights_only=True)
    net = stand_net.StandNet()
    net.load_state_dict(ck["net"])
    net.eval()
    onnx = export_onnx(net, args.export)
    contract = build_contract(net, ck, args.ckpt, json.loads((args.ranges / "ranges_drawn.json").read_text()), onnx)
    (args.export / "contract.json").write_text(json.dumps(contract, indent=1) + "\n")
    build_goldens(args.goldens, args.export)
    for name in ("stand_net.onnx", "contract.json", "goldens.npz"):
        print(name, (args.export / name).stat().st_size, sha256(args.export / name))


if __name__ == "__main__":
    main()
