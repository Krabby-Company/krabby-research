# P6c's stand network, fine-tuned for a restricted knee: round 150

`model_ft60.pt` (6.1 MB, sha256 `0c0d8bc8f8af74d70f5d43ebaf80f7ce53756418bf88f091eca9ade0a1d50c6f`): the last checkpoint of the 60-round fine-tune
(`../RECORD.md`), the one the bar judged. **It missed the bar by one robot, and Nick accepted it as an exception (12-28). It is not the stand
network of record**, which is in `policy/`.

- **Input:** the contract's stand observation, version 2 (2,635 numbers). 222 of them, the knee limits and three limit flags, have weight 0.
  **Output:** 12 duties, hips then knees.
- **Exported** for the Orin in `../export/`.
- **Load it** with `../../2026-12-22_p6c_stand_net/scripts/stand_net.py`'s `load`. `play.py` can't load it.
- **Score it** (from the repo's root, under Isaac's python; a whole seed takes about 3 min). `--knee-set all` holds all six knees to 94 mm,
  `fr` the front right alone:

```bash
python parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-18_p6a2_servos_check/scripts/check_rise.py --out <dir> --headless --slop --repeats 4 --seed 4242 --kp 20 --unwind-s 4 --servo net --knee-set all --ckpt parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-27_p6c_knee_range/head/model_ft60.pt
```
