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
