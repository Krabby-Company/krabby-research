# P6c's stand network, fine-tuned for a restricted knee (2026-12-27)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6c-KNEE-RANGE-PLAN.md` (approved by Nick 12-27). Branch `p6c-knee-range` from
main @ `20973483`. All in simulation; nothing here ran on the robot.

**Why:** on 12-27 Nick held the front right knee to 1,000 counts (94 mm) from its curled end (P3b2). P6c's network
(`../2026-12-22_p6c_stand_net`, `model_150.pt`) reads each knee's limits as inputs, and it had only seen lower limits 5 to
20 mm from the uncurled end. This one is at 47 to 52 mm.

RESULT_PLACEHOLDER

## What P6c's network did with the restricted knee, untrained

Seed 4245, no training. Of the 256 random robots, those lifted off and within 1 in; the bar asks for 231.

| Robots | As it was | Limit inputs and flags off | The label's servo |
|---|---|---|---|
| Ranges before 12-27, no knee held | 242 | 241 | |
| Front right held to 94 mm | 239 | | |
| All six held | **214** | 235 | |
| New home and drag ranges, front right held | 231 | 233 | 244 |
| New home and drag ranges, all six held | **208** | 235 | |
| All four new ranges, all six held | | 235 | 244 |

- **The held limit itself is not in the way:** no knee of the 256 random robots uncurled more than 88 mm from its curled end in
  any of these runs. The network read a limit it had never seen.
- **The drag costs the most of the three:** with the front right held, the wider drag alone gives 234 and the wider home
  alone 242.
- These came from scratch scripts that changed the draws in place, before the ranges and the robot sets below were in the code.

## What changed

### Four ranges, drawn per knee (Nick 12-27)

| Range | Before | Now | Evidence on the robot (`plans/orin-stand-net/P3-calibration/P3b-RESULTS.md`) |
|---|---|---|---|
| Lower limit, from the uncurled end | 5 / 10 / 20 mm | 5 to 66 mm, even | 47 mm on the front right by its measured travel, 52 mm by the assumed one |
| Home position error | ±0.5 mm | ±10 mm, most likely 0 | the front right's travel is about 1,497 counts, not the 1,545 assumed: 4.5 mm. A curl at the homing current stopped 6 to 7 mm short of the next sitting's homes |
| Current lost to drag (`i_idle`) | 0.15 / 0.3 / 0.9 A | 0.15 / 0.3 / 3.3 A | 1.3 to 2.5 A over a stand's travel; up to 3.1 A further out |
| Load a knee's screw holds, motor off (`f_hold`) | 2,250 / 4,500 / 4,500 N | 400 / 800 / 4,500 N | the YH8-523D datasheet's self-locking load for this version is 800 N. The 4,500 N was another version's figure |

Three numbers are the lowest, the most likely and the highest. All four move the simulator toward the robot, and none is
fitted to this knee.

- **The home range covers one of the two errors on this knee, not both:** together they pass 10 mm. So each knee's travel has to
  be measured before the robot test.
- **The hold's shape is still a guess:** half the knees never slip, and the rest slip at most 2 mm/s for each 1,000 N too much.
- **No drawn knee is fully blocked by drag,** but 5 % of robots get one with under 300 N of push. They count like any other.
- **P6b's check of the bench logs (its G1), run again on these ranges: 52 of 54 judged rows inside, 1 known exception, 1
  outside** (53, 1 and none before). The YH8's current readings, 0.61 to 0.73 A, now sit at the 23rd to 30th percentile; they were at
  the 83rd to 93rd. The row outside is run 14's - leg at 300 mV: 262 counts/s against a 95th percentile of 261. At 200 to 300 mV most
  drawn knees now don't move at all, because the drag takes the whole current. Training draws 1,000 mV or more. P6b's own
  verdict file is left as it was.
- The even draw is new in `contract_obs.py` (a band's `"shape": "uniform"`). Every other draw is what it was for a seed.
- `../2026-12-20_p6b_bands/results/bands_final.md` is regenerated: only these four rows change.

### The network's limit inputs are off for good

`stand_net.switch_off` sets the weights to 0 on 222 of the 2,635 inputs, and training keeps them there: the 24 knee-limit
readings, and three of the limit flags (`hip_at_upper`, `knee_at_lower`, `knee_at_upper`) now and in the 10 ticks before. Those flags
never came on in P6c's first round, which fixed the input scaling, so one coming on read as the largest value an input can
have and moved the duties by up to 1.9 on average (1.0 is full throttle). Now it does nothing.

- **So the network can't steer clear of a limit.** Stopping when a joint pushes into its limit stays P6f's job.
- `hip_at_lower` stays: it was on in part of the first round, so its scaling is sound.

### The fine-tune

`train.py --start model_150.pt --first-round 91 --rounds 150`: P6c's rounds 91 to 150 again (the learning rates, the holds, the
network driving throughout) on new robots from the new ranges, with P6c's input scaling kept. P6c had 90 rounds of
data stored by then and this run starts with none, so the first 4 rounds only collect, until the buffer is full.

### The two robot sets

`check_rise.py --knee-set fr|all` scores robots whose front right knee, or all six, may uncurl to 94 mm from the curled end (a
true 52 mm from the uncurled end) and no further. The other knees' lower limits come from the range before 12-27. Home, drag
and hold come from the new ranges. Each seed draws the same robots as without the option.

## Before training: three drivers on the bar's robots (12-28)

`scripts/run_scores.sh` and `scripts/summarize.py`; `results/baselines.json`. Seeds 4242 / 4243 / 4244, 960 robots each. The bar
asks for at least 231 of 256 within 1 in and at most 9 with an unloaded leg in each seed, and at most 9 falls in all.

| Driver | Robot set | Within 1 in | Unloaded leg | Falls | Bar |
|---|---|---|---|---|---|
| The label's servo, which the network copies | both | 238 / 242 / 245 | 0 / 0 / 0 | 9 | passes, just |
| P6c's network as it was | front right held | 224 / 217 / 224 | 3 / 4 / 3 | 5 | misses |
| P6c's network as it was | all six held | 209 / 208 / 211 | 6 / 5 / 2 | 6 | misses |
| The same with its limit inputs off | both | 237 / 216 / 229 | 4 / 3 / 4 | 7 | misses |

- **The two sets are one test for a driver that can't see the limits.** The servo and the edited network score exactly the same on
  both, robot by robot: no knee ever reached its limit, so holding it changed nothing. Only P6c's network as it was tells
  them apart.
- **The bar is tight here even for the servo.** It passes with the most falls allowed, and 37 of the 768 random robots never lift
  under it.
- All the falls are in the random robots, none past 15°.
- **A weak knee is not what fails.** 38 of the 768 random robots have a knee with under 300 N of push: the edited network gets
  33 of them within 1 in, the servo 34.
