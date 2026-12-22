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
- **The double-observe edge left from #50 is fixed.** Observing twice in a start's tick dropped the refill: after a
  missed tick, the history could hold a frame that was never built.
- **The gates** (`check_gates.py`): a robot whose belly never leaves the table misses the height check whatever its
  height reads. A leg that never touched down counts as unloaded, for robots that lifted. `bar()` is the bar above,
  printed beside the script's own stricter verdict, whose pass numbers are unchanged.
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

