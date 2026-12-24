# P6c: a stand network that drives the motors (2026-12-22)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6c-PLAN.md`. Each PR adds its own section.

**What P6c is:** a network that reads only what the Orin can read, sends duty to the 12 hips and knees (the yaws get
0), and lifts the simulated robot off the table with no position loop behind it. It is a plain feed-forward network,
trained by sn3's method: it drives while the privileged servo labels every tick with the duty it would have sent.
PR 1 makes the rise ready for it, PR 2 is the trainer and a pilot, PR 3 the result.

**The bar** (Nick 12-22), on seeds 4242-4244: at most 9 falls in all 2,880 rises and none past 15°; in each seed at
least 90 % of the 256 random robots lifted off and within 1 in, and at most 9 of 256 with an unloaded leg. A robot that
never lifts off is a height miss, and isn't also counted as an unloaded leg. `check_gates.bar` computes it.

## PR 1: the rise made ready for a network

Branch `p6c-stand-rise` from main @ `59687645`. Nothing is trained here.

### What changed

- **One rise loop** (`2026-12-18_p6a2_servos_check/scripts/check_rise.py`). `rise(seed, driver)` is one round: it draws
  new robots, table, tiles and spots from its seed, gives the driver each tick's stand observation and the simulator's
  state, and labels every tick with the privileged servo's duty for the state reached, whoever drives. Holds can be set
  per robot, at the top (`hold_s`) and at the start height (`start_hold_s`). `--servo`'s servos are drivers of it.
  - **The terrain mesh is built once per process,** from `--seed`. A round of another seed gets that seed's robots,
    tables, tiles and spots on this mesh's bumps. So a seed is scored in a process of its own.
- **The stand input has a 40 s memory** (`contract_obs.py`, `firmware/stm/obs_contract.py`, `obs_contract.json`, now
  version 2): 50 snapshots, 0.8 s to 40 s ago, of the rods, hip and knee currents, both IMUs' tilt and the commanded
  height, 29 numbers each. The input goes from 1,185 to 2,635 numbers. It follows the 10-tick history's rules: filled
  with the first reading at a start, counted in ticks actually built, reset after a stop. The walker's 1,175 numbers
  don't change, and the walker's sampler doesn't allocate it.
  - **The rise loop resets it after a stop too,** as the Orin's builder does (the PR's review found it didn't; the
    env's own reset on a stop is off in this scene). It matters for the robots that start with a hip pot in its dead
    zone, 12 to 27 of 256 a seed: their past starts when the pot leaves it.
- **The double-observe edge left from #50 is fixed.** Observing twice in a start's tick dropped the refill: after a
  missed tick, the history could hold a frame that was never built.
- **The gates** (`check_gates.py`): a robot whose belly never leaves the table misses the height check whatever its
  height reads. A leg that never touched down counts as unloaded, for robots that lifted, and so does one that hangs
  0.5 s or longer after lift-off before it first loads. A robot whose tilt isn't a number is a fall. `bar()` is the bar
  above, printed beside the script's own stricter verdict, whose pass numbers are unchanged. It answers only for the
  bar's own three seeds of 256 random robots.
- **`--hold-s`** sets the hold at the top, and every row carries P6b's two rocking measures (`rock_trace_report.md`'s
  definitions) and how often the duties reverse in the hold. **`--rods contract`** gives the privileged servo the
  contract's delayed rods.

### The memory test (12-22)

**Why the memory:** nothing on the robot tells it how high its body is. The height is known while the belly is on the
table, so a memory that reaches back to the lift-off can carry it.

**How it ran:** the teacher drove 3,840 random robots through the rise with a 15 s hold (four recordings, seeds
9001-9004). It held each body at the commanded height plus a slow random error, so that the height couldn't be read off
the command. The same small network was then trained on each choice of memory to predict every rod's correction and the
body's height error. Each row is the mean of three network seeds.

| memory | rod error, mm | knows its height, first 2 s at the top | same, 12-15 s into the hold | with a 10 mm height sensor: rod error, mm | height, top | height, late |
|---|---|---|---|---|---|---|
| now only | 3.75 | 79 % | 79 % | 2.73 | 98 % | 97 % |
| 0.2 s, every tick | 3.72 | 79 % | 79 % | 2.52 | 97 % | 98 % |
| 1 s, every tick | 3.68 | 80 % | 80 % | 2.50 | 97 % | 98 % |
| 5 s, 10 a second | 3.45 | 81 % | 82 % | 2.45 | 96 % | 97 % |
| 0.2 s every tick + 5 s, 10 a second | 3.49 | 82 % | 80 % | 2.42 | 97 % | 98 % |
| 0.2 s every tick + 10 s, 5 a second | 3.19 | 85 % | 83 % | 2.28 | 98 % | 98 % |
| 25 s, 2 a second | 2.57 | 96 % | 88 % | 2.03 | 99 % | 98 % |
| 0.2 s every tick + 25 s, 2 a second | 2.55 | 96 % | 88 % | 1.97 | 99 % | 98 % |
| 40 s, 1.25 a second | 2.50 | 96 % | 94 % | 1.94 | 99 % | 100 % |
| **0.2 s every tick + 40 s, 1.25 a second** | **2.44** | **96 %** | **95 %** | **1.85** | **100 %** | **100 %** |

"Knows its height" is the share of lifted robots whose mean predicted height error over that window is within 1 in.

**The choice (Nick 12-22): 0.2 s in full plus 40 s in snapshots.** The last 0.2 s alone is no better than the current
reading. A 25 s memory loses the lift-off late in a 15 s hold; 40 s keeps it.

**Its limits:**
- **The split:** 2,880 robots to train on, 480 to choose where training stops, 480 the network never saw for the scores.
- **It shows what the input carries, not how a network drives.** The recordings are the teacher's, with a wandering
  height, and no network drove.
- **The height sensor's error was assumed:** 10 mm of noise at 25 Hz, 60 ms late, plus a fixed offset per robot (12 mm
  and 5 mm sd). `memory_test.json` also has 3 mm.
- **No walking in it.** The plan tests memory again with depth and with walking.
- **Past duties were left out** of the memory in every row, or the network could have copied the driver.

### The gain test: 35/s stays

**Why:** the network will read rods up to about 50 ms old. With that delay, a copy of the teacher's 35/s sits about
where a loop starts to hunt. A gentler teacher might be easier to copy.

**The rule** (the plan's, fixed before any run): 35 stays unless a gentler gain passes both parts.
1. On the delayed rods, seed 4245: at least a third fewer duty reversals in the hold, and at most 2 more falls.
2. On the true rods, seeds 4242-4244: it meets the bar, with at most 5 fewer robots per seed lifted and within 1 in than
   35. In the 15 s hold no robot swings over 5°, and no more robots end with a corner on the table than at 35.

If both gains pass the first part, 20 is tried first, then 10.

**Reversals** (also fixed before any run): for each random robot that lifted, the sign changes of the commanded duty over
the hold, zeros skipped, summed over the 12 hips and knees, divided by the hold's length.

**First part, seed 4245, 5 s hold: both pass.** Over the robots that lifted at both gains, 20/s reverses 59 % less than
35/s on the delayed rods and 10/s 86 % less, with 3 and 6 fewer falls. Counts are of the 256 random robots; falls are of
all 960.

| rods | gain, 1/s | reversals a second, mean (median) | falls | lifted and within 1 in | never lifted | unloaded leg | swing over 5° | largest swing |
|---|---|---|---|---|---|---|---|---|
| delayed | 35 | 18.3 (17.2) | 9 | 253 | 3 | 23 | 6 | 10.4° |
| delayed | 20 | 7.5 (6.2) | 6 | 251 | 5 | 12 | 2 | 9.1° |
| delayed | 10 | 2.6 (0.4) | 3 | 243 | 13 | 4 | 2 | 7.8° |
| true | 35 | 3.5 (0.0) | 1 | 250 | 6 | 0 | 0 | 3.4° |
| true | 20 | 1.1 (0.0) | 1 | 249 | 7 | 0 | 0 | 4.3° |
| true | 10 | 0.2 (0.0) | 1 | 243 | 13 | 0 | 0 | 3.5° |

**Second part, true rods: both fail.**

- **20/s fails on the swing.** It meets the bar (5 falls, none past 15°, no unloaded leg) with 1, 1 and 2 fewer robots
  within 1 in, and none ends on a corner, against one of 748 at 35/s. But three robots swing over 5°: 4243/854 (9.5°, one of
  four copies of the lowest hip duty cap; the other three stay under 0.3°), 4244/104 (7.8°) and 4244/186 (9.9°). At
  35/s none does.
- **10/s fails on the height count:** 10, 9 and 10 fewer robots within 1 in than at 35/s. It also swings four robots
  over 5° and leaves two on a corner.

The 15 s hold's rows. The 5 s hold gives the same counts and swings; its one difference is a second robot on a corner
at 10/s (4242/31).

| seed | gain, 1/s | falls (random + other) | lifted and within 1 in | never lifted | unloaded leg | largest swing: random / corner rows / softest legs | corner back on the table |
|---|---|---|---|---|---|---|---|
| 4242 | 35 | 3 + 0 | 249 | 7 | 0 | 2.4° / 1.6° / 1.6° | 166 (random) |
| 4242 | 20 | 3 + 0 | 248 | 8 | 0 | 2.7° / 0.9° / 0.9° | none |
| 4242 | 10 | 1 + 0 | 239 | 17 | 0 | 2.8° / 2.3° / 2.3° | 95 (random) |
| 4243 | 35 | 1 + 0 | 248 | 8 | 0 | 2.3° / 1.6° / 1.6° | none |
| 4243 | 20 | 1 + 0 | 247 | 9 | 0 | 4.1° / 9.5° / 2.1° | none |
| 4243 | 10 | 1 + 0 | 239 | 17 | 0 | 8.3° / 1.1° / 0.2° | none |
| 4244 | 35 | 1 + 0 | 251 | 5 | 0 | 4.0° / 0.8° / 0.8° | none |
| 4244 | 20 | 1 + 0 | 249 | 7 | 0 | 9.9° / 1.1° / 1.1° | none |
| 4244 | 10 | 1 + 0 | 241 | 15 | 0 | 6.0° / 9.1° / 1.7° | 18 (random) |

**The swing limit can be read two ways, and 20/s fails both.** P6b's swing, which the rule was applied with, starts 2.5 s
after lift-off, so it includes the climb. Robots 104 and 186 pass 5° only on the climb. Inside the hold alone
(`scripts/gain_hold_only.py`, `results/gain_hold_only.json`), 4243/854 still swings 6.0°, and at 35/s no robot swings
more than 2.9°. So under that reading the miss rests on one corner robot of the 2,853 that lifted. (4242/124 shows 5.3°
there, but that is its lift-off, 0.1 s before the hold starts. From 2.5 s after it, it swings 1.2°.)

**What the delayed rods do to every gain:** at 35/s the servo leaves 23 of 256 robots with an unloaded leg, at 20/s 12
and at 10/s 4, where the bar allows 9 and the true rods give 0. A network that only copied the teacher's law on the
robot's readings would start from there. It has its memory to do better with, and the pilot will show whether it does.

### Checks

- **Nothing old moved.** Seed 4242, `--slop --repeats 4`, before this branch and on it, all 960 rows: the teacher and
  `posture_floors` give the same values everywhere, except that 3 and 6 robots that never lift no longer pass the height
  check. The teacher's per-tick trace is identical too. In `posture_floors`' trace only the hip target differs: the
  trace now holds the teacher's targets, whoever drives. The hanging leg's count came after these runs. With it, four of
  the teacher's robots show a longer unloaded time (0.22 s at most) and no flag changes.
- **Same-seed hashes:** 300 steps `0dfcff5c5f566837`, 500 steps (episode 4 s) `0d492c58fd3379f5`, duty mode 150 steps
  `742d02275365e2c4`: all three as before.
- **The walker's input:** 3,014 ticks of 16 robots through the old and the new sampler, 5,046 missed ticks among them:
  equal bit for bit.
- **The stand observation in the loop** was decoded back to physical values: its rods are the contract's rods leg by
  leg, its height the commanded one, its angles within a few degrees of the simulator's (the drawn sag and calibration
  errors), and its 50 snapshots the frames built 40 ticks apart. Across 512 robots each leg's rods, angles and duties
  follow that leg and no other.
- **The loop against the Orin's builder** (seed 4242, the teacher driving): 44 robots, each with its own
  `ContractBuilder` fed the same robot states, 61,376 builds. The largest difference is 6e-8, and the stop flags agree
  on every build. 21 of the 44 have stops; before the loop's reset after a stop, those 21 differed after their first.
  No unit test reaches the loop: it needs the simulator.
- **A later round** draws the same 960 robots as a fresh process of that seed. Its measurements differ slightly (the
  height by 0.0002 in at the median) and its bar comes out the same: 3 falls, 249 of 256.
- **The gates against P6b's counts:** the teacher's 249 / 248 / 251 within 1 in, 5 falls and no unloaded leg;
  `posture_floors`' 200 / 200 / 204, 58 falls (56 random robots, 2 corner rows), 7 past 15° and 51 / 56 / 52 unloaded.
  The never-touched rule moves none of them. It moves nine rows in P6b's rigid-leg runs. The hanging leg's rule moves
  none of them either: over these six runs one robot has a leg that first loads 0.5 s or more after lift-off (4242/10,
  `posture_floors`), and it was counted already. On seed 4245 it adds one to `posture_floors` (34), 43 instead of 42.
- **The rocking measures** against P6b's own code on its three saved 15 s runs (2,860 lifted robots): the same corner
  flags, and swings within 0.08°. The start of the window can fall one 0.1 s sample later here.
- **The reversals** were counted a second time outside the loop, from the duties the driver returned: 960 of 960 agree.
- **Tests:** four new. The two builders agree to 1e-6 on the stand input with its memory over 2,300 ticks a robot, with
  missed ticks and stops (`test_obs_contract.py`, the existing test's second case); a start's tick observed twice keeps
  the refill (same file); a robot that never lifts can't pass and isn't an unloaded leg (`test_p6a2_check_gates.py`);
  the bar's limits on falls, tilt and unloaded legs (same file).
- **Unit suite** (`tests/unit`, the CI command, before the review's fixes and main's #69; the battery test left out, it
  needs tkinter): 8,686 passed, 219
  skipped, 3 failed, the three known ones (the two task4 tests and the rod-speed test, recorded data missing).
  **Firmware tests:** 1,243 passed, 5 skipped, the battery test left out.
- **A 60 s hold** runs: the teacher on seed 4245 gives the same bar counts as with 5 s, with no swing over 5°.

### Not verified

- **Driving from the stand observation.** Only servos drive so far, and they don't read it.
- **The current reading's leg order** was checked in the code only: it takes the duty's own reordering.
- **The memory on the Orin.** Its builder matches the simulator's in the tests. No runner there uses the stand input.

### For PR 2

- **Load `check_rise.py` by path** with `sys.argv` set, and call `rise(seed, driver, hold_s, start_hold_s)` once a round.
  `--n-random N --repeats 0` makes every robot a random one.
- **Leave out ticks with `phase == 2`.** A robot whose hold is over sits at duty 0 until the round's longest hold ends,
  and every round ends with 3 s at duty 0.
- **Time a round takes** (960 robots): 2.4 min with a 5 s hold, 3.2 min with holds of 5-15 s, 6.4 min with 60 s.
- **Score 4245 in a process of its own:** the terrain mesh depends on `--seed`.
- **The label is 35/s on the true rods.** The driver also gets `priv(rod_h, rod_k)` for a label on other rods, and the
  `teacher`, whose height correction the plan wants logged.
- **A run's `nan_seen`** is in its `check.json` and nothing reads it. A network's score should be refused when it is set.

### Backing data

`results/memory_test.json` and `memory_test_40s.json` (`scripts/memory_probe.py` records, `scripts/memory_test.py`
trains). `results/gain_test.json` (`scripts/gain_test.py`): the runs' counts and the rule's two parts.
`results/gain_hold_only.json` (`scripts/gain_hold_only.py`): 20/s and 35/s, one
entry a gain and seed. The runs' per-robot `check.json`
and `trace.npz` aren't in the repo.

## PR 2: the trainer and a pilot

Branch `p6c-stand-trainer` from main @ `0c1d24f4`.

**The first pilot missed its rule, by the height count; the repeat on a fixed label met it** (215 of 256, 0 falls, 3 unloaded
legs), and still hunts. In the first, after 20 rounds the network lifts 199 of 256 robots to within 1 in,
where the rule asks for more than 202. It passes the other two easily: 1 fall (fewer than 19) and 6 unloaded legs (fewer
than 42). Nothing was tuned or rerun until Nick chose to fix the label and repeat it. The full run hasn't been started.

### What was built

- **The network and its checkpoint** (`scripts/stand_net.py`): 2,635 inputs, 512 / 256 / 128 ELU, 12 duties. Its input
  standardisation is part of the checkpoint. The checkpoint records the contract version, action mode, bands, label
  gain and output order, and loading refuses one that differs from the scoring run in any of them, naming the first
  difference.
- **The trainer** (`scripts/train.py`): sn3's method on `check_rise.py`'s own `rise()`, one call a round.
- **`check_rise.py --servo net --ckpt PATH`:** the network drives from the stand observation alone, its duties cut to the
  robot's duty cap. A run that saw a NaN gives no bar. `check.json` also shows the robots that had a hip pot in its dead
  zone on their own (`dead_zone_robots`).
- **`check_gates.bar` answers only for whole runs:** each seed needs its 256 random, 696 corner, 4 centre and 4 mount
  rows. Falls count over all 960, and before this a run without the other 704 could pass.

### The choices

- **Handover, per robot and round:** the teacher's share falls in a line from 1 in round 1 to 0 a third of the way in, so
  the network drives alone from round 7 of 20 (50 of 150).
- **Episodes:** a third of the robots wait 1-5 s at the start height; 5-15 s at the top; in rounds 2, 6, 10, ... every
  robot holds 45 s.
- **Rows:** every powered tick, a quarter of them stored. Left out: ticks after a robot's hold, and ticks with any stop
  bit but the dead-zone hip pot's. Two kinds stay in:
  - **a tick the bus owner then missed.** The miss is drawn after the observation, so the robot does read that input;
  - **rows of robots that have fallen,** as in sn3.
- **A past value is standardised with its own reading's current mean and spread.** In round 1 the oldest snapshots are
  mostly copies of the start, and their own spread would be far too small for later rounds.
- **A tenth of each round's robots is never trained on;** their loss is logged.
- **Learning: rate 3e-4, batch 8,192, 1,000 steps a round,** the rate falling on a cosine over the run. From the fit below.

### The offline fit

Two teacher-driven rounds: 943,400 rows to train on, 104,359 from robots held out. The loss is the squared duty error,
averaged over the four phases; the labels' own variance is 0.07 to 0.13 a phase. Held-out loss after so many steps, first
seed (`results/offline_fit.json` has every fit):

| rate | batch | 500 | 1,000 | 2,000 | 5,000 | 10,000 |
|---|---|---|---|---|---|---|
| **3e-4** | **8,192** | 0.0106 | 0.0096 | 0.0091 | 0.0088 | |
| 3e-4, over 10,000 | 8,192 | | 0.0095 | 0.0092 | 0.0091 | 0.0092 |
| 1e-3 | 8,192 | 0.0104 | 0.0097 | 0.0095 | 0.0093 | |
| 1e-3, over 10,000 | 8,192 | | 0.0094 | 0.0092 | 0.0097 | 0.0099 |
| 3e-3 | 8,192 | 0.0112 | 0.0101 | 0.0093 | 0.0093 | |
| 3e-4 | 2,048 | 0.0118 | 0.0101 | 0.0092 | 0.0084 | |
| 1e-3 | 2,048 | 0.0121 | 0.0101 | 0.0090 | 0.0082 | |

- **It levels off by about 2,000 steps,** and one round alone reaches 0.0124 in 1,000 against 0.0121 in 2,500. So 1,000 a
  round takes in what a round adds.
- **3e-4 overfits less** than 1e-3 when the steps run on.
- **Batch 2,048 is up to 12 % better at 5,000 steps.** 8,192 was kept: the pilot takes 20,000 steps.
- **The fit can't show how the network drives.** Every row in it is the teacher's. The pilot shows that this mattered.

### The pilot

20 rounds from process seed 100000, scored on seed 4245 (`results/pilot.json`, `results/pilot_train_log.jsonl`). Counts
are of the 256 random robots; falls are of all 960.

| seed 4245 | lifted and within 1 in | never lifted | falls | unloaded leg | reversals a second, mean (median) |
|---|---|---|---|---|---|
| network, round 10 | 181 | 6 | 2 | 10 | 85.9 (84.5) |
| **network, round 20** | **199** | **3** | **1** | **6** | **102.3 (106.0)** |
| the rule for round 20 | more than 202: **missed** | | fewer than 19: met | fewer than 42: met | |
| position-holding controller | 202 | 52 | 19 | 43 | 0.8 (0.0) |
| teacher, delayed rods | 253 | 3 | 9 | 23 | 18.3 (17.2) |
| teacher, true rods | 250 | 6 | 1 | 0 | 3.5 (0.0) |
| Nick's bar, a seed | at least 90 % (231): **missed**, 78 % | | (over three seeds) | at most 9: met | |

- **Falls by kind at round 20:** 1 random robot; no corner, centre or mount row. None went past 15°.
- **Dead-zone robots at round 20:** 17, of which 13 within 1 in, 1 never lifted, no falls, no unloaded leg. The
  position-holding controller has 16 within 1 in, 6 falls and 5 unloaded.
- **It was started twice.** The first start crashed in round 5: a full buffer that took no row of a tick stopped the run.
  That was fixed and the pilot began again from round 1 with the same seeds and settings. Its first four rounds gave the
  same numbers.

### Why the height misses

From the logs and traces of these runs, and one offline fit; no simulation was run to test it.

**What is shown:**
- **It lifts the robots but doesn't settle them at the right height.** Only 3 stay on the table, against the
  position-holding controller's 52. Of the 253 that lift, 26 end over 1 in high and 28 over 1 in low; the errors average
  zero with a spread (sd) of 0.82 in. The controller, which is given the true height, has 0.34 in.
- **Each robot's error is set early and stays.** In the 31 random robots with a trace that lifted, the error at 9 s
  correlates 0.83 with the error at the hold's end. Over the 248 that lifted in both scorings, the errors at rounds 10
  and 20 correlate 0.79.
- **It hunts, and more as training goes on.** The duties reverse 5 times a second for the network's robots in
  round 2, 62 in round 7 and 122 in round 20.
- **It doesn't predict the labels on robots it hasn't seen.** At round 20 the held-out loss is 0.49 to 0.86 a phase
  against 0.21 to 0.27 in training. In the hold it is 0.86, while answering 0 every time could cost at most about 0.82
  (the mean square of the drawn duty caps). Part of the gap is that the training rows still include the earlier rounds'.
- **The same network fitted the teacher's own rises to 0.009.** The labels got hard once the network drove.

**What the label asks for while the network drives** (checked afterwards on the scored run's trace, 735 lifted robots,
mostly the corner rows; motor numbers are the bands' centres):
- **It is nearly always full power.** In the hold a hip's label is at its cap 86 % of the time and a knee's 89 %. At 35/s
  a hip gets there at 3.6 mm of rod error and a knee at 1.1 mm.
- **It asks for about six times the height the body is off.** At the hold's end the body is 8 mm off at the median and
  the label's height term asks for 51 mm. The teacher's height correction is a running sum, and it keeps adding up while
  the network drives. It seldom points the wrong way: 4 % of the samples with the body over 5 mm off. So the label says
  which way, and hardly how far.
- **Sensor error isn't what hides the direction.** Against the true target, the readings put a hip rod on the wrong side
  in 7 % of the samples and a knee rod in 0.3 %. What the network can't read is the target itself: the floor under each
  foot and the body's height.

**It memorises its robots.** Scoring every stored row as each round's held-out robots were scored would give a training
loss of 0.66 in the hold at round 20; it is 0.25.

**What an offline fit says** (`scripts/label_fit.py`, `results/label_fit.json`; the memory test's four teacher-driven
recordings, the same network, 480 robots it never saw, one seed a fit):
- **More robots help:** 360, 720, 1,440 and 2,880 robots give the right direction on 90, 92, 94 and 95 % of the rods over
  2 mm off, with the 35/s label.
- **A graded label doesn't improve the direction, only the amount.** The 35/s duty, a 10/s duty and the plain error in mm
  all give 95-96 %. Their correlation with the error in mm is 0.81, 0.83 and 0.91.
- **It can't show how a network drives.** The errors in it are large and wander; the ones left when the network drives are
  those it couldn't see.

**Not shown:** that a label without the running sum, or a gentler one, would lift the height count.

**Longer holds are worse.** In round 18 (45 s) 592 of 960 robots end within 1 in and 125 have an unloaded leg; in round 19
(5-15 s) 726 and 33.

**It was still improving:** 616 of 960 within 1 in at round 7, 744 at round 20. Whether 150 rounds would pass isn't
known, and the hunting grew over the same rounds.

### The labels, fixed (Nick 12-23: "Fix and repeat")

**The fault is in both of the teacher's running sums, height and tilt.** Split over the legs, the round-20 label's rod error
in the hold is mostly the height sum (hips 13.9 mm rms, where the true height error is worth 3.0) and the tilt sum (5.8 mm,
on bodies tilted 0.2-0.4 deg at the median). The legs' own share is 1.1 mm.

**The fix, in the label only** (`duty_servo.TeacherRule`'s `unwind_s`, `check_rise.py --unwind-s T --kp 20`):
- Each goal tick both sums give back 0.109 s / T of the gap between the targets and the rods. Rods that follow leave them
  alone; rods that don't hold the height request at 0.5 T times the true error. A leg's own gap stays.
- The label's gain is 20/s. The teacher's defaults don't change.

**The rule, fixed before the runs** (the plan's), and what came out, seed 4245 (`results/label_checks.json`):

| who drives | must hold | T = 2 s | T = 4 s | today's teacher, 35/s |
|---|---|---|---|---|
| teacher, true rods: within 1 in | at least 245 | **243, missed** | 248 | 250 |
| falls; past 15 deg; unloaded | at most 3; 0; at most 9 | 1; 0; 0 | 1; 0; 0 | 1; 0; 0 |
| median height miss | within 0.25 in | **-0.48 in, missed** | -0.24 in | 0.00 in |
| teacher, delayed rods: within 1 in | at least 248 | **243, missed** | 250 | 253 |
| falls; unloaded; reversals a second | at most 9; 23; 12.2 | 6; 9; 5.7 | 6; 7; 5.7 | 9; 23; 18.3 |
| the first pilot's round-20 network: hip labels at full power | at most 43 % | 10 % | 30 % | 86 % |
| knee labels at full power | at most 45 % | 40 % | **45.6 %, missed** | 89 % |

**Neither passes, so nothing was trained on it.** 2 s stops low: a request that small stalls against the robot's weight.
4 s drives well and misses the last line by 0.6 points (resampling the robots, 43-48 %). In the 31 random robots with a
trace the drop is smaller: 55 % of the hip labels and 71 % of the knees' at 4 s, from 84 % and 95 %.

**Nick's call (12-23): repeat the pilot at 4 s despite the narrow miss.** Same rounds, seeds, learning settings and rule.

### The repeat pilot: it meets the rule, and still hunts

The same 20 rounds, seeds, learning settings and rule, at `5cf38929`, on the label above at 4 s (`results/pilot_repeat.json`,
`results/pilot_repeat_train_log.jsonl`). Counts as in the first pilot's table, seed 4245.

| | lifted and within 1 in | never lifted | falls | unloaded leg | reversals a second, mean (median) |
|---|---|---|---|---|---|
| round 10 (first pilot) | 207 (181) | 7 (6) | 2 (2) | 3 (10) | 71.8 (85.9) |
| **round 20 (first pilot)** | **215** (199) | 4 (3) | **0** (1) | **3** (6) | **82.0**, median 77.5 (102.3, 106.0) |
| the rule for round 20 | more than 202: met | | fewer than 19: met | fewer than 42: met | above 51: ask Nick before the full run |

- **It isn't at Nick's bar yet:** 215 is 84 %, and the bar asks for at least 231 (90 %) on seeds 4242-4244.
- **Against the first pilot,** 34 of the 256 robots came within 1 in and 18 fell out. One training run each, so part of the
  difference can be chance.
- **It stops low.** 30 of the 252 that lifted end over 1 in low and 7 over 1 in high; the mean is 0.20 in low. The label's own
  teacher stops 0.24 in low on the true rods. Moving every robot up by the median miss (0.13 in) would put 222 within 1 in.
- **The hunting grew with training again:** 43 reversals a second in round 7's robots, 101 in round 20's (62 and 122 in the
  first pilot).
- **Longer holds hurt less.** In round 18 (45 s) 757 of 960 end within 1 in with 40 unloaded; the first pilot had 592 and 125.
- **The labels are less often at full power on random robots only:** hips 41 % and knees 65 % of the hold in training round 20
  (all random). In the round-20 scoring the corner robots pull it back up: hips 81 % and knees 82 % over every traced robot,
  from 34 % and 50 % at round 10; the 31 random ones have 47 % and 67 %.
- **The corner robots sank between the two scorings:** 657 of 696 within 1 in at round 10 (median 0.46 in low), 556 at round 20
  (0.81 in low). None fell. The rule and the bar count height on random robots only, falls on all.
- **Held-out loss in the hold** is 0.54 at round 20 against 0.20 in training. It has been flat since round 7.

### Checks

- **Nothing old moved.** The teacher on seed 4242 (`--slop --repeats 4`): all 960 rows equal PR 1's, entry by entry. Again with the label's fix in the code and off.
- **Rows are aligned.** Two rounds were replayed and stored rows matched back to their robot and tick: the same rods,
  phase and label, no row from after a hold, and no robot both trained on and held out. Rows that matched two ticks are
  one robot whose observation didn't change between them: of 108 such pairs in one round, 83 follow a missed tick with no
  new board frame or IMU sample between, and the true rods, so the label, had moved.
- **Two bugs in the sample buffer, both fixed.** Two rows of one tick that drew the same slot were written together and
  could mix, about one row in 64 ticks at full size; now the later one is kept whole. That fix then caused the crash above.
  **sn3's own buffer still has the first bug.**
- **Output k drives the joint label k is for.** Pushing one joint at a time moved that joint's label by 0.55 to 1.39 and
  any other's by 0.07 at most.
- **The driver reads only the observation.** A driver given nothing but the observation and the duty caps gave 960 of 960
  identical rows. In training, round 2's duties equal the reloaded round-1 checkpoint's on every tick.
- **A reloaded checkpoint** gives identical outputs.
- **Main memory stays flat:** 25.6 GB from round 5, when the buffer was full, to round 20.
- **Tests:** one new (`test_p6c_stand_net.py`: a checkpoint that differs in any recorded field is refused, a matching one
  gives identical outputs), and the bar's test extended for whole runs.
- **Unit suite** (`tests/unit`, on the final code with main merged in): 8,714 passed, 219 skipped, 3 failed, the three known ones (the two task4
  tests and the rod-speed test, recorded data missing). The battery test can't be imported here: it needs tkinter.

### Not verified

- **Why it hunts.** The new label asks for full power less often, and the hunting is down by a fifth, not gone.
- **How much of the repeat's gain is the label.** Each label has one training run.
- **The trace's label numbers** come from scripts that aren't in the repo.
- **Seeds 4242-4244** weren't scored with the network.
- **Rows through the full buffer after its fix** were checked with made-up rows, not by replaying a round.
- **The stopping rule** (two scores in a row below the position-holding controller after one above) never triggered.

### For the full run, if it goes ahead

- **Command,** in a scope of its own because the machine has run out of main memory once on this work, and under the
  shared GPU lock:
  `systemd-run --user --scope -p MemoryMax=44G -p MemorySwapMax=0 flock <GPU lock> timeout 64800 python -B scripts/train.py --out <dir> --rounds 150 --score-every 25 --headless`
- **Time:** in the repeat a round took 4.5 min, a 45 s one 7.5 min, a scoring 3.3 min. That makes 13.6 hours (11.7 at the first
  pilot's pace), not the plan's 10.
- **Main memory:** 32.4 GB at the peak, trainer and scoring run together. **GPU memory:** 10.7 GB of 16.
- **It can't resume.** `model_last.pt` is written every round, but the buffer isn't saved.
- **Watch:** reversals a second, the held-out loss in the hold, `ever_at_clamp`, and `main_memory_gb` (flat once
  `buffer_rows` reaches 1,500,000).

### Backing data

`results/offline_fit.json` (every fit's curve), `results/label_fit.json`, `results/pilot.json` (the scores, the references and the trace's numbers)
and `results/pilot_train_log.jsonl` (a line a round); the same two for the repeat, `results/pilot_repeat*`; `results/label_checks.json`. The checkpoints, `check.json` and `trace.npz` aren't in the repo.

## PR 3: the result

Branch `p6c-stand-net` from main @ `42ef51d5`. Trained at `945b5083` (12-23), scored at `5b07ddd5` (12-24).

**The network passes Nick's bar on all three seeds, which scores a 5 s hold.** It is worse than the teacher in the hold, and it
gets worse the longer it stands: it hunts, some robots sway, and many sink towards 1 in low. Everything here is simulated.

### The bar

Round 150 of 150, the last checkpoint, picked before its scores were known. Seeds 4242-4244, 960 rises each
(`results/final.json`). The network never trained on them, and none of its
settings was picked on them.

| | bar | network | teacher, true rods | position-holding controller |
|---|---|---|---|---|
| falls, all 2,880 | at most 9 | **4** | 5 | 58 |
| past 15° | none | **none** (worst 9.7°) | none (worst 13.6°) | 7 |
| lifted and within 1 in, of 256 a seed | at least 231 | **247 / 240 / 242** | 249 / 248 / 251 | 200 / 200 / 204 |
| unloaded leg, of 256 a seed | at most 9 | **4 / 0 / 3** | 0 / 0 / 0 | 51 / 56 / 52 |
| never lifted (counted as height misses) | | 0 / 1 / 3 | 7 / 8 / 5 | |

- **Falls:** all four are random robots, a belly corner dropping back. Three (seed 4242, robots 44, 129 and 226) drop after the
  power is cut. The teacher drops the same three, 44 and 129 also after the cut. Robot 226 never lifts under the teacher and is
  already down while it drives. Seed 4244's robot 170 drops with the network driving, 0.5 s into the rise.
- **Height misses are different robots from the teacher's:** 39 in all, 4 of them also missed by the teacher. The teacher's
  are all robots that never lift. The network lifts 19 of those 20 and mostly ends low: 31 over 1 in low, 4 high, 4 never lifted.
- **All six legs loaded at the top:** 250 / 247 / 252 robots; the teacher has 256 / 256 / 255.
- **Robots that start with a hip pot in its dead zone:** 47 of 60 within 1 in (78 %), one never lifts, none falls. The teacher
  has 57.
- **The other 704 robots a seed** (696 with one band at its end, 8 at the centre or the measured mount): 693 / 684 / 690 within 1 in, median 0.47 in low. The teacher has all of them.

`results/rise_traces.png` shows four rises: one that hunts hard, the calmest, the lowest and one that sways.

### The full run

150 rounds, 13.6 hours, no NaN, never stopped. 253 million ticks used, a quarter of them stored; main memory peaked at
25.7 GB. `results/full_run_train_log.jsonl` has a line a round. Scored on seed 4245 every 25 rounds:

| round | within 1 in | never lifted | unloaded | falls (960) | past 15° | reversals a second |
|---|---|---|---|---|---|---|
| 25 (the teacher still drives half) | 200 | 6 | 7 | 4 | 0 | 68 |
| 50 | 222 | 4 | 1 | 2 | 1 | 108 |
| 75 | 236 | 3 | 5 | 1 | 1 | 126 |
| 100 | 243 | 2 | 2 | 1 | 0 | 127 |
| 125 | 241 | 5 | 1 | 1 | 0 | 127 |
| **150** | **242** | 3 | 1 | 1 | 0 | 117 |

It levels off from round 100.

### Measured, not part of the bar (`scripts/net_checks.py`)

**Longer holds, seed 4242, the same robots.** After 40 s the lift-off has left the network's memory. The teacher in this section
reads the true rods and height.

| a hold of | 5 s (the bar) | 15 s | 60 s | teacher, 60 s |
|---|---|---|---|---|
| random robots within 1 in at its end, of 256 | 247 | 241 | 240 | 249 |
| the other robots within 1 in at its end, of 704 | 693 | 667 | **550** | 704 |
| the other robots' median height error at its end | -0.47 in | -0.60 in | **-0.85 in** | 0.00 in |
| random robots with a leg unloaded for 0.5 s at any time | 4 | 5 | **12** | 0 |
| random robots that swing over 5° (largest) | 3 (11.6°) | 5 (12.6°) | **12** (23.7°) | 0 (2.4°) |
| random robots with all six legs loaded at the top | 250 | 247 | 234 | 256 |
| reversals a second | 117 | 130 | 155 | 12 |
| worst tilt, all 960 | 8.6° | 8.6° | **14.2°** | 8.4° |

- **The robots at the bands' centre and ends sink.** After 60 s, 154 of 704 are over 1 in low, and the four at the centre of every
  band are 0.8 to 1.0 in low. The sinking stops at about 40 s. The random robots don't sink as a group.
- **12 unloaded legs would miss the bar's 9.**
- **One robot was still swinging wider when the run ended:** robot 32, 12.0° in the 15 s hold and 23.7° in the last 4 s of this
  one, with its worst tilt 0.8° short of 15°. Three more still swing over 5° at the end. A stand longer than 60 s isn't tested.

| the 60 s run, 256 random robots | network | teacher |
|---|---|---|
| falls (of 960) | 1 | 3 |
| height change from 5 s to 60 s into the hold, median (10th to 90th percentile) | +0.16 in (-0.34 to +0.51) | 0.00 in (-0.02 to 0.00) |
| largest rod movement in the hold, median | **11.3 mm** | 0.3 mm |
| belly movement in the hold, median | **0.85 in** | 0.01 in |
| a motor at its duty cap for 1 s or longer, rise included | 84 | **207** |
| a motor at its current limit for 1 s or longer, rise included | 184 | **202** |
| share of joint-ticks at the current limit, median robot | 19 % | 9 % |
| tilt changes by over 4.0° from the first second | 30 | 27 |
| tilt from level over 4.0° (largest) | 5 (14.6°) | 8 (5.7°) |
| all six hips retract at the start (crouch) | 10 | 6 |

- **Decision 9 would stop both.** It stops the robot when a joint sits at the duty cap for over 1 s. In 176 of the teacher's 256
  robots a joint sits there for over a minute, mostly a knee. In an earlier trace of the teacher (P6b, a 5 s hold) those
  knees pull in at full power and sit about 5 mm short of their target. The rule or the way the teacher holds has to change before the robot; that is open.

**A 15 s hold, seeds 4242-4244:** 241 / 238 / 242 within 1 in, 5 / 3 / 4 unloaded, 5 falls in 2,880, none past 15°.

- **The softest legs stop low.** All 12 of those rows (the leg stiffness at its low end, four a seed) end 1.5 to 2.5 in low.
  None falls, and none swings over 4.4°. The teacher, reading the true height, is on target.
- **P6b's three rocking robots** (seed 4242 robot 32, 4243 robot 206, 4244 robot 18) swing 12.0°, 2.6° and 2.5°. Under the
  teacher robot 32 swings 0.1°.

**Sensor faults, seed 4242,** put on every robot; the table counts the 256 random ones. Nothing goes past 15° and at most 4 of 960
fall.

| | within 1 in | unloaded | reversals a second |
|---|---|---|---|
| none | 247 | 4 | 117 |
| current reads 0 | **196** (45 end over 1 in high) | 7 | 68 |
| current reads half | 232 | 6 | 73 |
| current reads double | 241 | 6 | 130 |
| missed ticks at the band's top | 243 | 4 | 113 |

### The hunting (`scripts/reversals.py`, `results/hunting.json`)

Seed 4245, a second of the 5 s hold, all 12 motors, lifted random robots. A rod turn counts from 0.1 mm of travel, read every 5 ms.

| | commanded | past the motor's dead band | rod turns | within 1 in | unloaded |
|---|---|---|---|---|---|
| network | 117 | 89 | 13.9 | 242 | 1 |
| its label on the same ticks | 2.1 | 2.1 | | | |
| teacher at the label's settings, delayed rods | 5.7 | 5.7 | 1.1 | 250 | 7 |
| network, memory still between snapshots | 61 | 35 | 6.3 | 233 | 4 |
| network, a reversal under 0.3 duty blocked | 24 | 24 | 12.1 | 240 | 4 |

- **About one reversal in eight turns a rod.** The rest are inside the dead band or too short to move it.
- **The label isn't what hunts.** It reverses 2 times where the network reverses 89.
- **The flips follow the currents and its own duty from tick to tick.** Holding a group of inputs for one tick undoes this share
  of them: all currents 53 %, its own duty readings 42 %, both 85 %, the whole 40 s memory 47 %, rods and angles of the last
  0.2 s 3 %. That is one tick at a time, not a run without them. With the current reading at 0 throughout (above), 68 of 117
  reversals a second are left; its own duty readings weren't tried that way.
- **A still memory halves the rod turns,** at 9 robots fewer within 1 in and a worst tilt of 14.3° (9.0° without it); none falls. It
  was tried on a network not trained with it.
- **Blocking weak reversals hides the hunting.** The commands drop by four fifths and the rod turns by an eighth.

The bar has no limit on reversals.

### Checks

- **The bar was counted twice:** by `check_gates.bar`, and again from each robot's height, tilt, touchdown and corner gaps. Same counts.
- **`reversals.py` counts what the scoring counts,** to 0.00002 a second, in all four runs, and reads the rods four times a tick.
- **The probe's rise equals the saved scoring** in all 960 rows.
- **`net_checks.py` without a fault** with a 15 s hold passes seed 4242 as the bar run does (241 within 1 in against 247, 5 unloaded
  against 4).
- **The checkpoint** `head/model_150.pt` is the run's last, by sha256.

### Not verified

- **Anything on the robot,** and every load or force on it.
- **What reversing commands do to the real drivers and gears.**
- **What a motor held at its current limit does to a real knee.** The simulation has no motor heating.
- **A second training seed.** There is one full run.
- **The probe's script and the figure's** aren't in the repo.

### Backing data

`results/final.json` (the bar, the recount, the details by seed, every `net_checks.py` run, the longer holds), `results/hunting.json`,
`results/full_run_train_log.jsonl`, `results/rise_traces.png`, `head/model_150.pt`. `check.json`, `checks.json` and `trace.npz` aren't in the repo.
