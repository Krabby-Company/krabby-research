#!/usr/bin/env python3
"""The export's two reads of the simulator (``../export/README.md``); ``build_export.py`` turns them into its files.

``--what goldens``: one rise of 64 random robots on a seed no training or scoring used, with a 45 s hold, the network
driving. Every tick it keeps what each robot's Orin would hold (the newest arrived board frame of each leg and sample of
each IMU, with their times), the height command, the stop bits, whether the bus owner missed the tick, and the
network's 12 duties before the cap; every 250 ticks also the whole observation.

``--what ranges``: each constant's lowest and highest value over the robots of all the training rounds. A round's draws
are repeated from its own seed by the resets the simulator calls, without the rise. The first and last rounds are also
started as training started them (:func:`check_rise.rise`), and must give the same robots exactly.

  python record_export.py --what goldens|ranges --ckpt CKPT [--knee-set fr|all] --out DIR --headless

``--ckpt``: the network; its own settings say which rounds and seeds trained it. ``--knee-set`` (goldens): hold the front
right knee, or all six, to 94 mm from the curled end, as ``check_rise.py`` does.
"""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
GOLDEN_SEED, GOLDEN_ROBOTS, GOLDEN_HOLD_S, OBS_EVERY = 4250, 64, 45.0, 250


def load_train():
    spec = importlib.util.spec_from_file_location("p6c_train", HERE / "train.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Started(Exception):
    """The round's robots are drawn: nothing more is needed of it."""


def record_goldens(CR, ckpt: Path, out: Path) -> None:
    import numpy as np

    torch, contract, dev = CR.torch, CR.contract, CR.dev
    net, _ = CR.SN.load(ckpt, CR.net_config(), device=dev)
    ticks, obs_at, cal = [], {}, {}

    @torch.no_grad()
    def driver(obs, s):
        lt = contract.latest()
        duty = net(obs)
        k = len(ticks)
        if k == 0:
            cal["robots"] = [contract.calibration(i) for i in range(CR.N)]
        else:
            ticks[-1]["missed"] = contract.last_missed.cpu().numpy().copy()       # drawn after that tick's observation
        ticks.append({name: value.cpu().numpy().copy() for name, value in {
            "now": lt["now"], "board": lt["board"], "board_receive": lt["board_arrive"], "imu": lt["imu"][:, :, :5],
            "imu_sample": lt["imu_sample"], "imu_receive": lt["imu_receive"], "imu_valid": contract.imu_valid,
            "bits": s["bits"], "h_lim": s["h_lim"], "phase": s["phase"], "duty": duty}.items()})
        if k % OBS_EVERY == 0:
            obs_at[k] = obs.cpu().numpy().copy()
        return CR.SN.capped(duty, s["cap_h"], s["cap_k"])

    CR.rise(GOLDEN_SEED, driver, hold_s=GOLDEN_HOLD_S)
    ticks[-1]["missed"] = contract.last_missed.cpu().numpy().copy()
    np.savez(out / "goldens_raw.npz", obs_tick=np.array(sorted(obs_at)), obs=np.stack([obs_at[k] for k in sorted(obs_at)]),
             **{name: np.stack([t[name] for t in ticks]) for name in ticks[0]})
    (out / "goldens_calibration.json").write_text(json.dumps(cal["robots"]))
    print(f"[RECORD] {len(ticks)} ticks of {CR.N} robots", flush=True)


def record_ranges(CR, out: Path, first: int, last: int, seed0: int) -> None:
    torch, contract, term = CR.torch, CR.contract, CR.term
    everyone = torch.arange(CR.N, device=CR.dev)

    def drawn() -> dict:
        """Each constant over this round's robots: the calibration the contract gives the network, and, where that is
        always the nominal value, the robot's true one. Counts as ``obs_contract.calibration_values`` frames them."""
        tr, cal = contract.truth, contract.cal
        v = {f"{typ}.{key}": x.clone() for (typ, key), x in cal.items()}
        v.update({"hip.pot_lo": tr["pot_lo"].clone(), "hip.pot_hi": tr["pot_hi"].clone(),
                  "knee.counts_per_mm": tr["cpm"].clone(), "yaw.period": tr["period"].clone()})
        for key in ("limit_lo", "limit_hi"):
            v[f"knee.{key}"] -= cal[("knee", "home_count")]
        for key in ("arc_lo", "arc_hi"):
            v[f"yaw.{key}"] -= cal[("yaw", "centre")]           # the drawn period is positive: already the + sense
        m = contract.imu_mount_true                             # Rz Ry Rx; the nominal mount is 0
        for i, slot in enumerate(CR.co.IMU_SLOTS):
            r = m[:, i]
            v[f"imu.{slot}.mount_roll_rad"] = torch.atan2(r[:, 2, 1], r[:, 2, 2])
            v[f"imu.{slot}.mount_pitch_rad"] = torch.asin(-r[:, 2, 0])
            v[f"imu.{slot}.mount_yaw_rad"] = torch.atan2(r[:, 1, 0], r[:, 0, 0])
        return v

    def replay(seed: int) -> dict:
        CR.reseed(seed)
        CR.pin_dr.reset(everyone)                               # the action term's reset order
        CR.duty.reset(term, everyone)
        contract.reset(term, everyone)
        return drawn()

    def begin(_obs, _s):
        raise Started

    same = {}
    for r in (first, last):
        try:
            CR.rise(seed0 + r, begin)
        except Started:
            real = drawn()
        again = replay(seed0 + r)
        same[r] = {name: bool(torch.equal(real[name], again[name])) for name in real}
        assert all(same[r].values()), (r, [n for n, ok in same[r].items() if not ok])
    lo, hi = {}, {}
    for r in range(first, last + 1):
        for name, x in replay(seed0 + r).items():
            assert bool(torch.isfinite(x).all()), (r, name)
            lo[name] = min(lo.get(name, float("inf")), float(x.min()))
            hi[name] = max(hi.get(name, float("-inf")), float(x.max()))
    (out / "ranges_drawn.json").write_text(json.dumps({
        "rounds": last - first + 1, "robots_per_round": CR.N, "seeds": [seed0 + first, seed0 + last],
        "same_robots_as_the_rise_in_rounds": sorted(same), "drawn": {n: [lo[n], hi[n]] for n in sorted(lo)}}, indent=1))
    print(f"[RECORD] ranges of {last - first + 1} rounds x {CR.N} robots", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--what", choices=("goldens", "ranges"), required=True)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--ckpt", required=True, type=Path)
    ap.add_argument("--knee-set", choices=("fr", "all"), default=None)
    args, isaac = ap.parse_known_args()
    if args.what == "ranges" and args.knee_set:
        ap.error("--knee-set is for the goldens: training's robots had none")
    args.out.mkdir(parents=True, exist_ok=True)
    T = load_train()
    import torch
    trained = torch.load(args.ckpt, map_location="cpu", weights_only=True)["args"]
    first, last, seed0 = trained.get("first_round", 1), trained["rounds"], trained["seed"]
    seed, robots = (GOLDEN_SEED, GOLDEN_ROBOTS) if args.what == "goldens" else (seed0, T.ROBOTS)
    assert GOLDEN_SEED not in {T.SCORE_SEED, *T.BAR_SEEDS, *range(seed0, seed0 + last + 1)}
    sys.argv = [str(T.CHECK_RISE), "--out", str(args.out / "sim"), "--servo", "priv", "--slop", "--n-random", str(robots),
                "--repeats", "0", *T.LABEL, "--seed", str(seed), *(("--knee-set", args.knee_set) if args.knee_set else ()), *isaac]
    CR = T.load_module(T.CHECK_RISE, "check_rise")
    if args.what == "goldens":
        record_goldens(CR, args.ckpt, args.out)
    else:
        record_ranges(CR, args.out, first, last, seed0)
    print("[RECORD] done", flush=True)
    CR.env.close()
    CR.app.close()


if __name__ == "__main__":
    main()
