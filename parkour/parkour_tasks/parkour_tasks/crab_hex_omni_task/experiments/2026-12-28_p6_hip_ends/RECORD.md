# The hips' own ends, and less play (2026-12-28)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6-HIP-ENDS-PLAN.md` (approved by Nick 12-28). Branch `p6-hip-ends` from main @ `3224d964`, merged as #86.
The run asked for 0.24 in more height came after it, on Nick's yes the same evening (branch `p6-hip-height`).
All in simulation and in tests; nothing here ran on the robot, and nothing was trained.

**Outcome: the runtime now accepts H2 and H3 with the exports as they are.** Of the two things tried on the current export's network:

- **Every hip as coarse as H2: it holds up.** 699 of 768 random robots within 1 in, where the plan asked for 693, and 6 falls (at most 9).
- **0 to 2 mm of play: it falls short, and asking for 0.24 in more height fixes it.** 686 of 768 as it is, 7 robots under. Asked for 0.24 in more: **723,
  5 falls, and at least 231 in every seed,** which is Nick's own bar.

**Corrected 12-28:** #86 said little play leaves the robot about 6 mm lower than *asked*. It is 6 mm lower than the same robots with training's play. Those already stand
0.24 in low, as the servo the network copied does. Against the height asked it is 0.47 in (12 mm).

## Question

The hip pot investigation (`plans/orin-stand-net/P3-calibration/P3a-RESULTS.md`, 12-28) measured three SLA08s:

| Hip | Counts fully in / fully out | Counts per mm | Play at mid-stroke, no load |
|---|---|---|---|
| H1 (the bench unit; stays off the robot) | 0 to 14 / 617 to 620 | 3.12 | 1.5 mm |
| H2 (front left; the 500 N, 80 mm/s model) | 2 to 3 / 427 | 2.14 | 0.4 mm |
| H3 (middle right) | 10 to 12 / 625 to 626 | 3.12 | 1.2 mm |

Later on 12-28 Nick swapped two hips and named every unit by its joint: H1 is now RLHL (and stays on the robot after all), H2 is MRHL, middle right, and
H3 is FLHL, front left. This page keeps the bench names.

Training's robots had 570 to 618 counts fully out and 2 to 8 mm of play. Two questions:

1. Can the runtime accept H2 and H3 without a new export, and still refuse a wrong calibration?
2. Does the current export's network (`../2026-12-27_p6c_knee_range/head/model_ft60.pt`) still stand the robot with so little play, or with every
   hip as coarse as H2?

## What changed

### The runtime's check (`firmware/stm/obs_contract.py`)

- **Limits:** a hip's travel limit is turned into the count a 2-to-594 pot has at the same mm from fully in, then compared with the export's range as
  before. That is exact, because training recorded the ranges on robots all calibrated to 2 and 594. The current export accepts 25.0 to 44.6 mm for the
  lower limit and 172.3 to 202.0 mm for the upper.
- **The upper limit must be inside the hip's own upper end.** Before, a pot ending at 570 with its limit at 600 passed, and that limit never trips.
- **Ends:** 0 to 20 counts fully in and 400 to 650 of travel, about 5 % past the units measured (424 to 618). They only catch a wrong entry.
- The network never sees a count, only rod lengths worked out from each hip's own ends, so the exports' files stay as they are.

What it can't catch: ends and limits both worked out from the same wrong counts. The error could reach 30 mm. P6f's list
(`../2026-12-22_p6c_stand_net/export/README.md`, item 8) has the two rules that cover it.

### The simulated play (`firmware/stm/obs_contract.json`)

0 / 5 / 8 mm instead of 2 / 5 / 8 (lowest, most likely, highest; Nick 12-28). The next training draws it. About 1 hip in 18 gets under 1.5 mm.
`../2026-12-20_p6b_bands/results/bands_final.md` is regenerated: only that row changes. `check_rise.py --hip-play-before-12-28` scores a network trained
before this.

## What ran

`scripts/score_hips.py` at `3bd1c539` (the higher run at `096f3c50`): `check_rise.py`'s bar runs with the front right knee held to 94 mm, the pots' ranges changed in place, so each
seed draws the same robots apart from the pots. 960 robots a run (256 random, the rest at the ranges' centres and ends), about 3 minutes each.

```bash
RUN 1200 OUT/<hips>_fr_<seed> score_hips.py --hips as_trained|play_0_2|h2_pot --ckpt model_ft60.pt --seed 4242|4243|4244
RUN 1200 OUT/play_0_2_higher_fr_<seed> score_hips.py --hips play_0_2 --higher-in 0.24 --ckpt model_ft60.pt --seed 4242|4243|4244
python ../2026-12-27_p6c_knee_range/scripts/summarize.py results/scores.json OUT
```

## Result

`results/scores.json` and `results/compared.json`. Seeds 4242 / 4243 / 4244, 256 random robots each.

| Hips | Within 1 in | In all (693 asked) | Falls (at most 9) | Unloaded leg (at most 9 a seed) | More than 1 in low / high | Mean height error | Stops in the dead zone |
|---|---|---|---|---|---|---|---|
| As trained (12-27's scores) | 238 / 230 / 241 | 709 | 5 | 4 / 0 / 4 | 44 / 8 | -0.24 in | 61 |
| Every hip with H2's pot | 232 / 227 / 240 | **699** | 6 | 6 / 0 / 2 | 49 / 11 | -0.24 in | 85 |
| Play 0 to 2 mm | 230 / 221 / 235 | **686** | 4 | 5 / 0 / 1 | 71 / 0 | -0.47 in | 47 |
| Play 0 to 2 mm, asked for 0.24 in more | 240 / 237 / 246 | **723** | 5 | 5 / 0 / 1 | 38 / 3 | -0.23 in | 47 |

The last row is still scored against the original height.

- **Nick's own bar is 231 in each seed,** and only the last row meets it. Of the others, seed 4243 has 230, 227 and 221, and little play also gives 230 on 4242. The network was already accepted as an exception for
  that seed. The plan judged these runs on the total.
- No fall passes 15°.
- **H2's pot:** 21 robots drop out of the 1 in and 11 come in, which could be chance. The robots stand no lower (0.006 in). 24 more of them would stop with a hip
  in its dead zone: 30 counts is 13 mm on that pot and 9.5 mm on the one trained with. The scorer notes such a stop and drives on; the robot wouldn't.
- **Little play:** 46 drop out and 23 come in. The same robots stand 0.245 in lower on average, and 80 % of them stand lower.
- **Little play, asked for 0.24 in more:** against the row above, 40 come in and 3 drop out. They stand 0.25 in higher on average, so the network follows the request.
- **Past what training asked for:** 92 of these 768 were asked to rise more than training's most, 4 in. 87 end within 1 in and none falls.

## How we know

- **The control repeats:** `as_trained` on seed 4242 gives all 256 random robots exactly as on 12-27, so the script changes nothing else.
- **The pots changed as meant:** the play drawn averages 5.0 mm in the control and with H2's pot, and 1.0 with little play. The full-out counts drawn with H2's pot are 410 to
  444, and the runtime's calibration says 427.
- **The offset fits the play:** 4 mm less play, 6 mm lower. The reading trails a rod that is extending by the play. A network trained at about 5 mm stops when the
  reading is about 5 mm short; at 1 mm of play the rod itself is then about 4 mm short. This is the likely cause; no run separates it from others.
- **The check:** `tests/unit/test_p6c_export.py` gives the current export 13 hips to judge, 4 right and 9 wrong. Both exports pass their own golden check.

## What it means

- **P6f can use the current export with H2 and H3 on the robot,** with the limits set as its list says. Only one of the
  three measured hips has such a pot, so a run with all six is harder on that point than the robot.
- **P6f should ask for 0.24 in more than the height it wants, whatever the hips' play is.** With little play it is the run above. With training's play it is
  arithmetic, not a run: 247 / 231 / 242 within 1 in, and 20 robots over 1 in high where 8 were.
- **Without it, a robot whose hips have little play stands about 0.47 in (12 mm) lower than asked.** That is an error in height, not in balance.
- **More than 0.24 in wasn't run.** The robots still stand 0.23 in low on average. By arithmetic, 0.48 in would give 735 with little play and 716 with training's,
  against 723 and 720. So it only pays once the robot's hips are known to have little play under load.
- **Lowering the play band's bottom to 0 doesn't fix it.** The average play drawn only goes from 5.0 to 4.3 mm, so the next training would learn nearly the same allowance.
- **The robot's own play under load isn't known.** The 0.4 to 1.5 mm were measured with no load.

## Don't repeat

- **Don't widen the simulated band of end counts to fit a new hip.** The simulator calibrates every robot to 2 and 594, so wider ends there train in a scale
  error the robot doesn't have.
- **Don't use P3's 50-count margin for a hip's lower limit.** It is 16 to 24 mm above fully in, and the export needs 25.

## Not done, for later

- **H2's speed only just fits.** The simulated hips start at 100 mm/s with no load; H2's label says 80 mm/s under load, and on the bench it ran as slowly as the
  slowest 2 to 5 % of simulated hips. Proposed to Nick, not approved: start that range at 80 at the next training.
- The calibration file doesn't name a hip's model. With it, the check could hold each hip to its own model's travel.

The runs' raw outputs stay on the training desktop in `~/krabby/p6-hip-ends-runs`.
