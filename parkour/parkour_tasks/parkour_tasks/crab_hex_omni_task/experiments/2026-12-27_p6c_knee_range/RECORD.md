# P6c's stand network, fine-tuned for a restricted knee (2026-12-27)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6c-KNEE-RANGE-PLAN.md` (approved by Nick 12-27). Branch `p6c-knee-range` from
main @ `20973483`. All in simulation; nothing here ran on the robot.

**Why:** on 12-27 Nick held the front right knee to 1,000 counts (94 mm) from its curled end (P3b2). P6c's network
(`../2026-12-22_p6c_stand_net`, `model_150.pt`) reads each knee's limits as inputs, and it had only seen lower limits 5 to
20 mm from the uncurled end. This one is at 47 to 52 mm.

**Result (12-28): it misses Nick's bar by one robot.** With 60 more rounds, 238 / 230 / 241 of 256 random robots finish within 1 in on
seeds 4242 / 4243 / 4244, and each needs 231. The rest of the bar passes: 5 falls in 2,880 rises (at most 9), none past 15°, and 4 / 0 / 4
with an unloaded leg (at most 9). Both robot sets give the same numbers. Not trained again, as the plan says.

**Nick accepted it as an exception to the bar (12-28).** It stays on record as a miss. Accepting it doesn't make it the stand network of record, and
its export still has to pass on an Orin (P6f) before it drives the robot.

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

`train.py --start model_150.pt --first-round 91 --rounds 150 --score-every 150 --seed 200000`, run at `4e27211f`: P6c's rounds 91 to 150 again (the learning rates, the holds, the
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

## The training (12-28)

60 rounds in 5.1 hours, no NaN, never stopped; 101 million ticks used. `results/train_log.jsonl` has a line a round. The share of the 960
new robots a round, with the network driving, that finish within 1 in:

| Rounds | 91-94 (no training yet) | 101-110 | 111-120 | 121-130 | 131-140 | 141-150 |
|---|---|---|---|---|---|---|
| Within 1 in | 90.2 % | 88.5 % | 90.1 % | 90.7 % | 92.0 % | 92.5 % |

- **The early check passed:** 1.7 points down at rounds 101 to 110, where 4 would have stopped the run.
- The learning rate falls to 0 by round 150, as in P6c, and part of the rise at the end comes from that.

## The trained network on the bar's robots (12-28)

Round 150, the last checkpoint, chosen before it was scored. `results/scores.json`.

| Driver | Within 1 in | Unloaded leg | Falls | Never lifted | Bar |
|---|---|---|---|---|---|
| Bar | at least 231 a seed | at most 9 a seed | at most 9 | | |
| Limit inputs off, not trained | 237 / 216 / 229 | 4 / 3 / 4 | 7 | 0 / 3 / 4 | misses |
| **Trained** | **238 / 230 / 241** | 4 / 0 / 4 | 5 | 1 / 2 / 4 | **misses by one** |
| The label's servo | 238 / 242 / 245 | 0 / 0 / 0 | 9 | 16 / 11 / 10 | passes, just |

- **Counted twice,** by `check_gates.bar` and from each robot's height error and lift-off. Same counts. A second run gives the same: the two robot sets are
  identical in all 2,880 rows, because no knee reached its limit.
- **Training gained 27 robots of 768** over the edit alone: 709 against 682. The servo gets 725.
- **The seed that misses, 4243:** 26 robots are out: 18 low, 6 high, 2 never lifted. The nearest are 0.01 in over the line.
- **It is as close to its teacher as P6c's network was to its own:** 5 robots a seed behind here, 6 there. What is lower is the teacher, 242 on average here and 249
  there. P6c's teacher ran a faster loop (35/s against 20/s) and its robots had less drag, so the two teachers don't compare exactly.
- **Luck:** a network that truly averages this one's 236 would pass the three seeds about 3 times in 4.
- The 38 robots with a knee under 300 N of push: 34 within 1 in (33 with the edit, 34 under the servo), none falls.
- The other 704 robots a seed: 691 / 687 / 691 within 1 in, against 685 / 684 / 684 with the edit.
- Its duties reverse 83 times a second (median), against 91 with the edit.

## Measured, not part of the bar (12-28, seed 4245, `results/checks.json`)

**A 60 s hold, all six knees held.** The servo here is P6c's teacher (35/s), not the 20/s servo this network copies, which wasn't given a 60 s hold:

| | Network | P6c's teacher, 35/s |
|---|---|---|
| Random robots within 1 in at the end, of 256 | 230 | 249 |
| Random robots with an unloaded leg | 4 | 1 |
| Random robots that swing over 5° (largest) | 9 (23.1°) | 1 (9.4°) |
| Falls, of 960 | 2 | 2 |
| Worst tilt | **15.6°** | **17.3°** |
| The other 704 within 1 in, at 5 / 15 / 40 / 60 s | 692 / 690 / 601 / **429** | 704 / 704 / 704 / 704 |
| Their median height error at 60 s | -0.95 in | 0.00 in |
| Reversals a second, median | 126 | 11 |
| Random robots with a motor at its duty cap for 1 s or longer | 104 | 226 |

- **The robots at the bands' centre and ends sink more than under P6c's network,** which had 550 of 704 within 1 in after 60 s. That was on seed
  4242 with the ranges before 12-27, and the edited network wasn't given a 60 s hold, so whether the training or the wider ranges did it isn't known.
- **One robot swings itself past 15°** (224: a 23° swing, still going at the end). P6c's teacher also tips one past 15°, a different one that ends with a corner on
  the table.
- No knee comes nearer than 7.9 mm to its limit.

**The nearest thing to the 12-27 robot:** the front right knee at 3.3 A, and held to 94 mm.

| Drag on that knee | Within 1 in, of 256 | Unloaded | Falls, of 960 | Worst tilt |
|---|---|---|---|---|
| 1.5 A | 236 | 0 | 3 | 13.7° |
| 2.3 A | 234 | 0 | 4 | 13.5° |

Before training the edited network had 234 and 237 here and the servo 242 and 239, on the hold range from before 12-27. So **training shows no gain on this case.**

## Export (12-28)

`export/`, built from `head/model_ft60.pt` by P6c's `record_export.py` and `build_export.py`. Its recordings are three rises with the front right
knee held (its lower limit at 498 to 520 counts). `export/check_export.py` passes on all three: worst duty error 1.3e-05, against 1e-4 allowed. It has not run on an Orin.

- **It accepts the front right's limits,** by its measured travel (498 and 1,448 counts) and by the assumed one (546 and 1,496), and refuses one
  just outside training's: lower limits from -48 to 803 counts, upper from 1,236 to 1,603.
- **It still refuses that knee's saved current limit:** 400 mV, where training had 1,000 to 3,000 mV.
- **It can't see a wrong home.** So each knee's travel has to be measured first.

## What it means

- **The held limit itself costs nothing.** What P6c's network got wrong was reading a limit it had never seen, and switching those inputs off fixes that.
- **Training bought margin over that edit, not a pass.** It closed about 60 % of the edit's gap to the servo (27 robots of 43).
- **Longer training has little room,** though it wasn't tried: the servo it copies is only 7 to 14 robots a seed above the bar.
- **Try instead:** a better teacher for weak, dragging knees, since that is the ceiling here (it never lifts 37 of the 768 random robots), and the sinking in
  long holds, which is this network's largest loss against P6c's.

The runs' raw outputs stay on the training desktop in `~/krabby/p6c-knee-range-runs`.
