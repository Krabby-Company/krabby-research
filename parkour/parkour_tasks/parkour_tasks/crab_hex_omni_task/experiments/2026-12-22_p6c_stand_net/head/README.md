# P6c's stand network, round 150

`model_150.pt` (6.1 MB, sha256 `53074fa37f3465094b99a6810afb2306a6c55473eaf2bfcdb6fe6eb74c9a0088`): the last checkpoint of the
full run (`../RECORD.md`, PR 3), the one the bar judged. **It is not the stand network of record**, which is in `policy/`.

- **Input:** the contract's stand observation, version 2 (2,635 numbers). **Output:** 12 duties, hips then knees.
- **Exported** for the Orin in `../export/` (ONNX, contract with trained ranges, golden check).
- **Load it** with `../scripts/stand_net.py`'s `load`, which refuses a run whose contract, bands or label differ. `play.py` can't load it.
  Four of the knee's bands have widened since (12-27, `../../2026-12-27_p6c_knee_range`), so it loads only when told to
  allow that: `--knee-bands-before-12-27` below.
- **Score it** (from the repo's root, under Isaac's python; a whole seed takes about 3 min):

```bash
python parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-18_p6a2_servos_check/scripts/check_rise.py --out <dir> --headless --slop --repeats 4 --seed 4242 --kp 20 --unwind-s 4 --servo net --knee-bands-before-12-27 --ckpt parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-22_p6c_stand_net/head/model_150.pt
```
