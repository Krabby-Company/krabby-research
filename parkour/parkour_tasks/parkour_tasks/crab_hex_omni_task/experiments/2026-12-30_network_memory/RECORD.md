# Which memory for the stand and walking networks, once they see through the depth cameras? (2026-12-30)

Plan: [PLAN.md](PLAN.md), approved by Nick on 12-30. Branch `lit-review-network-memory` from main @ `7a64a2b8`. It rests on [the literature review](../lit-review-network-memory-with-depth.md).
All in simulation. No driving network was trained, and nothing ran on the robot.

**Outcome (12-31): worked for the stand, stopped early for the walker.**

- **The primary candidate is the longer GRU, by Nick's decision on 12-31.** It is today's walker memory trained through 6.4 s instead of 2.4 s, so it would keep the two networks alike. On the stand it knows its height to 1 inch on at least 99.7 % of robots in every case. **Nothing yet shows that it helps the walker.**
- **Short + record is second:** the last 1 s, plus four saved moments (the start of the rise, lift-off, the end of the rise, and the last good camera reading). It is the simplest design that passes the stand's test, so the plan's rule picked it. Nick put the GRU first because its stand results are clearly better, by 3.1 points on the worst case.
- **Today's stand memory fails, but only when both cameras are lost.** It then knows its height to 1 inch on 76.8 % of robots, against 97.5 % for Short + record and 99.8 % for the longer GRU. While the cameras work it does well enough to pass (93.7 %).
- **Seeing the ground is worth nothing we could count to either walking teacher.** So the walker's memory test (step 5) didn't run, by the plan's rule, and the walker's training (plan 3) waits for the duty walker.
- **The memory running out is part of the stand's slow drift at most:** keeping the rise removed 40 to 45 % of it, short of the half the plan asked for.

Not done: timing the picks on the Orin (step 6), which needs its own yes.

## Stand: does the memory running out cause the drift? (step 2)

**Undecided, by the plan's rule.** Keeping the snapshots of the rise removed 40 % and 45 % of the later drift on the two seeds. The rule needed at least half for "yes" and under a quarter for "no".

| 704 set-point robots, median drift from 30 to 60 s | seed 4245 | seed 4246 |
|---|---|---|
| as it is | 0.228 in | 0.233 in |
| snapshots refreshed every 0.8 s | 0.222 in | 0.220 in |
| the same, the rise kept | 0.133 in | 0.121 in |

- The constant sliding wasn't the cause: slow refresh alone still leaves 0.43 to 0.44 in from 5 to 60 s, where the plan's line was 0.15.
- The varied robots, the ones the bar counts, don't sink in any of the three.
- This network never trained with a kept memory, so a network that did could gain more.

## Stand: which memory knows the height? (step 3)

A small network with each memory tells the body's height error, on robots it never saw: 2,295 of them, three seeds each. Each number is the share told within 1 inch, 60 s into the hold. "Lost" means both cameras went out at a random time between lift-off and 15 s into the hold, so at 60 s they had been gone for at least 45 s, longer than today's memory reaches.

585 of the 2,880 test robots are left out, the same ones for every design: they never lifted, stopped or fell, or their belly was back on the table at one of the two times scored.

| Design, simplest first | Cameras as expected | Double the error | Cameras lost | Passes |
|---|---|---|---|---|
| Short | 94.2 % | 86.2 % | 76.3 % | no |
| **Short + record** | **98.0 %** | **96.6 %** | **97.5 %** | **yes, the simplest that does** |
| Today's stand memory | 93.7 % | 84.9 % | 76.8 % | no |
| Today's walker memory | 98.0 % | 96.5 % | 97.3 % | yes |
| Longer GRU | 99.8 % | 99.7 % | 99.8 % | yes, clearly better |
| Longer GRU + record | 99.2 % | 98.9 % | 98.9 % | yes, clearly better |
| Slow GRU | 99.8 % | 99.7 % | 99.7 % | yes, clearly better |
| DeltaNet + record | 99.0 % | 98.3 % | 98.8 % | yes |
| Attention + record | 97.1 % | 95.8 % | 96.5 % | yes |

- **The bar to pass:** no more than 2 points under today's memory without cameras, 15 s into the hold. That yardstick is 82.9 % here (82.5, 83.4 and 82.9 by seed). The plan expected 94 to 96 %. The likely reason is that the height error in the older recordings wandered and averaged out, but I didn't test that. It doesn't matter for the result: the same seven designs pass for any yardstick from 79 to 97 %. Each seed's figures are in `results/stand_pick.json`.
- **"Clearly better"** is the plan's line: at least 2 points above the simplest pass on its worst case.
- **The recordings don't leak.** With the cameras lost, today's memory beats the short one by 0.5 points, where 4 would have voided the step.
- **Simple guesses score far lower:** "no error" 55.9 %, "the error at lift-off, unchanged" 60.5 %. Of the robots truly more than 1 inch off, with the cameras lost, the longer GRU gets 99.8 % right, Short + record 97.1 % and today's memory 69.4 %.

Reported beside it, deciding nothing (cameras lost):

| Design | 290 s | Network driving, 110 s | Set-point robots, 60 s |
|---|---|---|---|
| Short | 74.6 % | 72.9 % | 97.6 % |
| Short + record | 97.5 % | 93.8 % | 99.4 % |
| Today's stand memory | 73.6 % | 78.9 % | 96.6 % |
| Today's walker memory | 97.3 % | 93.2 % | 99.3 % |
| Longer GRU | 99.8 % | 97.2 % | 100.0 % |
| Longer GRU + record | 99.4 % | 94.9 % | 99.9 % |
| Slow GRU | 99.9 % | 96.7 % | 99.9 % |
| DeltaNet + record | 98.4 % | 93.3 % | 99.5 % |
| Attention + record | 95.5 % | 92.9 % | 96.8 % |

- **With today's network driving, "no error" already scores 92.2 % at 110 s,** because only 66 of 848 robots are more than 1 inch off. That beats today's memory and is close to Short + record. On those 66 the longer GRU gets 88.4 % right, Short + record 80.8 % and today's memory 36.4 %.
- With that network driving, the errors also grow with time. The longer GRU's spread goes from 0.31 to 0.44 in between 15 and 110 s.
- **On the set-point robots every memory still gets 97 to 100 % with the cameras lost.** They are 660 near-copies of one robot, so their posture probably gives most of the height away.

## Walker: does seeing the ground matter? (step 4)

**No, not for either teacher.** Each walked every terrain 400 times with its true scan of the ground, and 400 times with a scan that says the ground is flat. "Success" is a walk that finishes and crosses the terrain. A row counts if the true scan is worth at least 0.15, with the lower bound above 0.07.

| Teacher | Terrain | True scan | Flat scan | Worth (95 % range) | Counts |
|---|---|---|---|---|---|
| Walker of record | drops | 0.755 | 0.748 | +0.007 (-0.052 to +0.067) | no |
| | slopes | 0.998 | 0.993 | +0.005 (-0.005 to +0.015) | no |
| | pits | 0.492 | 0.570 | -0.077 (-0.146 to -0.009) | no |
| Rough-terrain teacher | drops | 0.583 | 0.527 | +0.055 (-0.014 to +0.124) | no |
| | slopes | 0.940 | 0.922 | +0.017 (-0.018 to +0.053) | no |
| | pits | 0.535 | 0.565 | -0.030 (-0.099 to +0.039) | no |

- **It isn't for lack of walks.** Every range ends below 0.15.
- **The swap itself is harmless:** both teachers cross flat ground 400 times out of 400 either way.
- **The networks do use the scan.** On drops and pits, 116 to 166 of each 400 walks end differently without it. The gain is what's missing: the largest is 0.055, on drops, for the rough-terrain teacher.
- **On pits the walker of record did better with the flat scan,** by 0.077, and its range just excludes zero. The four seeds run from 0.17 better to 0.05 worse, so I don't read more into it.
- **The setup is November's.** Wherever the same teacher, terrain and seed had been run then, all 100 walks end the same way now: 500 of 500 for the walker of record, 400 of 400 for the rough-terrain one (`results/walk_november.json`).
- Slopes at this difficulty are nearly always crossed, so they had little room to show a gain.

**What it means:** a camera student copies its teacher. If the teacher walks as well when it's told the ground is flat, a better memory of the ground can't show up in the student's walking. It doesn't mean cameras are useless to a walker: these two teachers were never shown to need them, on terrain of difficulty 0.3 to 0.6.

## The pick

| | Stand, worst case | Walker | By the plan's rule | Nick's decision, 12-31 |
|---|---|---|---|---|
| **Longer GRU** | 99.7 % | not tested | shown beside the pick: better on the stand by 3.1 points | **primary, for both networks** |
| Short + record | 96.6 % | not tested | the shared candidate | second |

- **Why the order changed:** the plan's rule takes the simplest design that passes. Nick chose the one with the clearly better stand results. No number changed.
- Slow GRU (99.7 %) and Longer GRU + record (98.9 %) are clearly better on the stand too. The first is no better than the longer GRU, and the second is worse and more complex.
- **Both go on to training, on both networks, with today's network as the baseline,** also Nick's decisions of 12-31. This test can't say which one stands or walks better.

## Next: plan 2, the stand's training (a draft, not approved)

**Question:** does the stand hold its height longer with one of these memories than with today's, once it has the depth cameras?

1. **Fix the simulated cameras** where they're wrong today, then put in the ranges Nick approved on 12-30.
2. **Train** the longer GRU and Short + record, both with depth, against today's memory with depth: two seeds each, about 82 GPU hours if a run takes as long as today's.
   - Today's network as it is, without cameras, is scored beside them. That needs no training.
   - The record is written from what the Orin can read: the command's own start and end, and the lift-off seen in the legs' currents, with a random timing error.
   - Some robots lose their cameras after lift-off, and some never have them. This screen didn't cover the second.
   - The penalty against hunting is tried again here, as Nick asked on 12-25.
3. **Score** Nick's bar first (231 of 256 within 1 inch in every seed, at most 9 falls in 2,880, none past 15°). Then long holds, with the cameras working and with both lost. A design is better if both its seeds beat both of the other's by at least 2 points over 2,880 varied robots.
4. **Time the winner on the Orin,** with Nick's yes, and check the simulated cameras against real recordings.

## Next: plan 3, the walker's training (a draft, not approved)

**This draft waits for the duty walker,** by the plan's rule. On 12-31, after seeing these results, Nick asked for the walker's training to start as well, so its plan has to settle which walker it trains. The draft's order, each step deciding whether the next one runs:

1. **This ground test again,** on the duty walker's own teacher: about 2 GPU hours with these scripts.
2. **The memory test** (step 5 of this plan), if some terrain counts: about 14 hours. Its recorder isn't written yet.
3. **One student trained blind,** about 11 hours. If it comes within 0.07 of a sighted one, stop.
4. **The walker's memory today,** with its missing gradient clipping fixed, against the longer GRU and Short + record: two seeds each, about 64 hours. The winner then gets a longer run.

**My proposal if step 1 finds nothing again:** the walker takes whichever memory the stand ends up with, so that the two stay alike, and only has to walk no worse with it.

## What went wrong on the way

- **The rough-terrain teacher first walked on the wrong robot.** It was trained on a 158.8 kg body. On 2026-11-16 the main robot file's body was corrected to 88.0 kg, and the old one kept its own name, `A15+B_350lb`. The test script asked for the plain name, so its 32 runs of 100 walks were 71 kg light. The mistake showed because slopes scored 0.975 where the same seeds had scored 0.935 in November. All 32 were repeated on the right body, and `walk_read.py` now refuses a wrong body weight. The first ones are in `results/walk_rough_194lb.json` and decide nothing. The walker of record's runs came before the fix, which doesn't touch them.
- **One recording crashed while Isaac was starting** (`malloc(): unaligned tcache chunk detected`, seed 9008) and was run again with the same settings. The cause isn't known.

## Limits

- **Knowing the height isn't standing well.** This screen drops designs. Only training can choose a winner.
- **Every design had its cameras until lift-off.** So the test doesn't say whether they're needed at all, only that losing them afterwards costs the good memories almost nothing.
- **The camera is a height reading with a fixed offset and noise,** not an image. A memory can also learn the offset while the belly is still on the table.
- **The teacher drives, with a height error put in on purpose.** Today's network makes smaller errors.
- **The record is written up to 0.9 s before the lift-off detector could know,** because the detector's own delay isn't in it.
- **The three learning rates may be too few.** Nine of the ten fits chose the lowest or the highest one. The plain memories were at their best after 100 of 2,500 steps, and the longer GRU was still gaining at the highest rate. More tuning could move the scores, most likely the longer GRU's up.
- **The slow GRU was trained on fewer different questions** than the others, which mostly doesn't show.
- **The leak check compares two memories without a record,** so it can't see a leak through the record.

## Checked

A second model (fable · high) recomputed steps 2 to 4 and the pick from the raw files with its own code, and they match. It found three errors in the supporting text, all fixed: the set-point column also counted varied robots, the cameras were on until lift-off and not through the whole rise, and "32 walks" were 32 runs. It couldn't check the fitted networks themselves, because they weren't saved.

## Files

- `scripts/`: `drift.py` and `drift_read.py` (step 2); `stand_record.py`, `stand_fit.py`, `stand_pick.py` and `stand_beside.py` (step 3); `walk_scan.py`, `walk_read.py` and `walk_november.py` (step 4); `memory_designs.py`, the designs, written for both networks but so far used only for the stand; `queue.sh`, which runs them one after another.
- `results/`: `drift.json`, `stand_fits.json`, `stand_pick.json`, `stand_beside.json`, `walk.json`, `walk_november.json`, `walk_rough_194lb.json`.
- The recordings (13 GB) stay outside the repository, and are deleted once this is merged.
