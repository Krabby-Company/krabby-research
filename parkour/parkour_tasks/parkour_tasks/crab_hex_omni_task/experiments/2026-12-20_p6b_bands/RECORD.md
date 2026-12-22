# P6b: the provisional bands (2026-12-20)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6b-PLAN.md`. Each PR adds its own section.

## PR 1: the table rise on the pipeline's terrain

Branch `p6b-terrain-rise` from main @ `6d8c9b9b`. **Done-when met:** the rigid privileged rise passes G2 (100 %) and
G4 (0 falls, corners measured from the start), with G3 of lifted robots 7 of 256 (the bar 9). Nick's three decisions in
this PR (12-20): keep blocks off the rise's ground, measure G4's belly corners from the start, keep the pre-lift cap on.

**These runs describe the old actuator model.** The pilot and the baselines ran before PR 3's actuator bands (#56) were
merged into this branch. PR 2 re-runs the baselines.

### What changed in the rise check (`2026-12-18_p6a2_servos_check/scripts/check_rise.py`)

- **sn3's floors are gone:** the six pads (`sn3_kit.compose(pads=False)`; sn3's own scripts keep them), the 0.25 m
  scene lift, the start assertion, and sn3's fitted clearances (`L1_CLEAR_IN`, `FIT_TABLE_IN`, the `clear_off_mm`
  band). `#54`'s random draws keep their sequence: the old per-leg clearance draw is drawn and discarded.
- **The ground is SH's own field generator**, its keys read from H19 `p2a.train.env` (the `P2__S1_s18` overlay:
  `field` geometry, light mode, flat fraction 0.5, difficulty 0.2-1.0 over 10 rows, the curriculum). Every robot
  stands on a **flat column** (Nick 12-20, "Keep blocks off", below): the fine +-2 cm roughness plus the coarse layer.
- **The coarse layer** (`omni_terrains.coarse_ground`, knob `KRABBY_FIELD_COARSE=AMP_M[:SPACING_M]`, field geometry
  only, off by default and byte-identical off): random knots 1 m apart over the whole tile, joined by
  smoothstep-weighted bilinear interpolation, amplitude 0 at the generator's lowest difficulty and `AMP` at its
  highest, added after the roughness so obstacles sit on top. A cubic spline through the knots (as the roughness
  uses) overshot them by up to 2x over 40 seeded tiles, so the layer uses value noise and stays within +-AMP. Here
  AMP is 45 mm (`--coarse-mm`), so 5 mm per row. One test: off leaves the field and flat bodies identical; on, points
  0.72-1.44 m apart differ by at least 0.6 AMP at p90 and the layer stays within the drawn amplitude.
- **Each robot's tile is pinned:** the curriculum is frozen (`freeze_terrain_levels`), and the random draws take a
  level from `--levels` (0-9) and a flat column; the centre, mount and corner rows sit on level 0. The robot and its
  table stand at a random spot within +-2.9 m of the tile centre, 2 m or more from a seam (`sn3_kit`'s optional
  `START["xy_off"]`).
- **The table:** its top is the drawn 22.5-24 in above the mean terrain under the six toes' start xy, and its start
  pitch is drawn over -3.5° to 3.5° (front-down through level to front-up, P6 DESIGN decision 4; was 1.5-3.5°).
- **The start:** a first placement high over the terrain gives the toes' xy; the terrain is probed there (footpad
  centre and four points 3 cm off it); the table and robot are moved to the table's height plus whatever keeps the
  lowest toe 1 cm clear of the terrain, the robot settles, then the table is lowered to its height at 0.05 m/s and
  the robot settles 0.5 s more. Rigid: lowered 34 mm at the median (92 mm at most); slop, whose toes hang lower:
  121 mm (219 mm). The toes move up to 34 mm (rigid) and 123 mm (slop) in xy from where the terrain was read.
- **The teacher:** `f_leg` is the mean of the terrain under the six toes minus each toe's terrain, net of slop's toe
  drop as before; `I_h`, the tilt integral and the pre-lift cap are unchanged (`--pre-lift-cap off` lifts the cap to
  `h_max_m` for the cap comparison).
- New row fields: tile, level, difficulty, coarse amplitude, spot, the terrain under the toes against its mean and
  its spread, how far the table was lowered, the toes' xy drift.

### The pilot and Nick's decision (rigid, privileged, 64 random draws, seed 4242, coarse 45 mm at row 9)

`results/pilot.json`. The first pilot put robots on all 20 columns, the field's spawn pad switched off so blocks
could sit under the toes. 64 draws over levels 0-9 left 4-11 per level, so each two-level band also ran 64. It ran
from the tree committed right after it as `e90a0be3`, the only commit with that no-pad knob (`KRABBY_FIELD_NO_PAD`,
since removed) and draws over all 20 columns; its six per-env `check.json` files aren't kept.

| levels | all: G2 | all: G4 falls | flat tiles: n / falls / G3 of lifted | block tiles: n / falls / G3 of lifted |
|---|---|---|---|---|
| 0-9 | 100 % | 2 | 36 / 0 / 0 | 28 / 2 / 3 |
| 0-1 | 100 % | 1 | 36 / 0 / 1 | 28 / 1 / 0 |
| 2-3 | 100 % | 2 | 36 / 0 / 1 | 28 / 2 / 2 |
| 4-5 | 100 % | 2 | 36 / 0 / 0 | 28 / 2 / 5 |
| 6-7 | 100 % | 3 | 36 / 0 / 0 | 28 / 3 / 4 |
| 8-9 | 100 % | 7 | 36 / 0 / 2 | 28 / 7 / 3 |

Scored with G4 as it was then (the plane rule). All 17 falls were on block tiles. 16 of them were start trips by this
record's definition (a belly corner already below -0.5 in at the start, by 1.12 in at most). The other, env 56 of the
8-9 band, started at -0.402 in and reached -0.509 in at 0.12 s. All 17 were at their lowest within the first 0.30 s,
tilt 9.1° at most (a toe propped on a bar, slab or pit edge rolls the 48 in belly on the 20.5 in table). The pilot's
JSONs carry no per-corner minima, so they can't be re-scored with the new G4 (below). No robot failed to lift off. The
stop-and-ask fired (the rigid teacher fails G4 even at levels 0-1).

**Nick (12-20): "Keep blocks off".** The rise stands on the flat columns only; the no-pad knob was removed. The top
from the pilot's flat rows: **level 9, coarse 45 mm** (0 falls in 216 flat draws at every band, G3 4 of 216 lifted).
No level was cut. Told on 12-21 that all 17 falls were start trips (it is 16, above), **Nick kept blocks off**, on G3
alone: 14 of 140 on block tiles against 4 of 180 on flat (the five band runs), cause untraced.

### G4 measured from the start (Nick 12-20; `2026-12-18_p6a2_servos_check/scripts/check_gates.py`)

On the ground, the first toe to touch props its side of the belly, so a robot can start with a corner up to 0.76 in
(rigid; 0.96 in with slop) into the table plane before the servo acts. The plane rule counted that start pose as a
fall: the first baseline run had the rigid privileged rise at 5 falls, all of them corners 0.50-0.76 in into the
plane at 0-0.02 s, tilt 3.5° at most, all lifting off. #54's pads, fitted under the hanging toes, never showed it: its
lowest start corner was -0.06 in over every run. **Nick chose "Measure from the start"** (over starting with every toe
hanging clear, or keeping G4 as written):
- A belly corner falls when its lowest gap is below `min(its start gap, 0) - 0.5 in`; exactly 0.5 in is no fall.
  The start is its gap at the rise's first sample, after the start placement has settled. Roll or pitch past 15°
  still falls, whatever the corners do.
- The `min(start, 0)` keeps the rule from counting what the plane rule would not: a corner that starts above the
  plane falls past -0.5 in as before. A pure drop from the start (any corner 0.5 in below its start) would count a
  tilted belly levelling out as a fall: 151 of 904 rigid privileged envs. In 68 of them the dropping corner goes
  below the plane, by 0.28 in at most; none reaches -0.5 in.
- check_rise records each corner's lowest gap (`corner_gap_min_per_corner_in`) beside its start
  (`corner_gap_start_in`). The baselines were re-run for it (the same seeds and K; every other number came out
  identical). Tests: `test_g4_measures_a_belly_corner_from_where_it_started` (the gate's edge cases).
- **It excuses more than start trips; Nick kept it as built (12-21).** A corner that starts a little below the plane
  and sinks past -0.5 in later in the run is excused too, as long as it sinks no more than 0.5 in from its start (the
  split is under the baselines). Shown the falls of two stricter rules, he left it:

  | falls over all envs, cap on | as built | excuse start trips only | 0.25 in buffer |
  |---|---|---|---|
  | rigid, privileged | 0 | 1 | 0 |
  | slop, privileged | 26 | 32 | 32 |
  | slop, posture + floors | 251 | 268 | 264 |
  | rigid, posture + floors | 49 | 68 | 66 |

  "Start trips only": a corner that starts below -0.5 in falls past its start - 0.5 in, any other past -0.5 in.
  "0.25 in buffer": a corner falls past `min(-0.5, start - 0.25)`. Nick was shown 48 / 66 / 65 in the last row: the
  gate then read gaps rounded to 0.001 in, which put envs 153 (-0.5001 in) and 182 (-0.5003 in) exactly on the limit.
  It now reads them unrounded, and the two rigid posture + floors runs were re-run for it (same seed and K). Only env
  182's fall and the unrounded fields changed.
- **P6c scores with this gate too.**

### The pre-lift cap (slop, privileged, K=4, seed 4242)

| run | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls | never lifted |
|---|---|---|---|---|---|---|
| cap on (0.05 m) | 98.4 % | 249 / 256 | 45 / 252 | 58 | 26 | 4 |
| cap off | 98.8 % | 249 / 256 | 45 / 252 | 59 | 26 | 4 |

The rule keeps the run with fewer never-lifted robots; both have 4, so it could not pick. On this ground the cap
hardly binds (4 never lift off either way, against 23 with the cap at #54), and the rigid privileged runs are identical
with it on and off. The rigid posture + floors runs are not (corrected 12-21; Nick was told all the rigid runs were):
never lifted 29 on and 23 off, G3 207 of 227 and 215 of 233, falls 49 and 50. **Nick (12-20): "Keep it on".**
check_rise's default stays on; the off runs are in `results/campaign.json`.

### Baselines beside #54 (K=4, seed 4242, cap on; `results/campaign.json`)

| run | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls | never lifted | corners passing all |
|---|---|---|---|---|---|---|---|
| **#54** slop, privileged | 93.0 % | 233 / 256 | 0 / 233 | 1 | 2 | 23 | 175 / 176 |
| **#54** rigid, privileged | 100 % | 256 / 256 | 8 / 256 | 0 | 0 | 0 | 162 / 162 |
| **#54** slop, posture + floors | 52.7 % | 82 / 256 | 45 / 84 | 190 | 123 | 172 | 173 / 176 |
| **#54** rigid, posture + floors | 96.9 % | 222 / 256 | 195 / 222 | 214 | 72-74 | 34 | 130 / 162 |
| slop, privileged | 98.4 % | 249 / 256 | 45 / 252 | 58 | 26 | 4 | 138 / 174 |
| **rigid, privileged** | **100 %** | 256 / 256 | **7 / 256** | 5 | **0** | 0 | 159 / 160 |
| slop, posture + floors | 94.5 % | 158 / 256 | 134 / 162 | 178 | 251 | 94 | 40 / 174 |
| rigid, posture + floors | 97.7 % | 225 / 256 | 207 / 227 | 218 | 49 | 29 | 41 / 160 |

The four runs' per-env files are `results/check_{rigid,slop}_{priv,posture_floors}.json` (the full `check.json`,
compact). Not kept: the four cap-off runs' files, the first pass of all eight (before each corner's lowest gap was
recorded) and the `trace.npz` files; `campaign.json`'s `dir` fields name the scratch folders they were in.

G4 is over every env (960 slop, 904 rigid here; 968 and 912 at #54, whose `clear_off_mm` corners are gone); the rest
over the 256 random draws. #54's rows are from `2026-12-18_p6a2_servos_check/results/teacher_rounds.json` (round 3),
its not-six-loaded counts the share times 256, its falls re-scored with the new G4 from its own check JSONs: they
carry each run's start corners but not each corner's lowest gap, so a fall is certain when its lowest corner is
below the most negative start corner minus 0.5 in. All of #54's are, except 2 of rigid posture + floors' 74 (envs 34
and 70, lowest -0.50 and -0.54 in against start corners of -0.05 in), hence 72-74. The centre tilt passes for the
privileged runs and fails for posture + floors, as at #54.

**G4's falls by cause, slop** (all envs, cap on), the ground slop now meets (PR 2's):

| run | falls (new G4) | tipped past 15° | a corner dropped > 0.5 in from its start, tilt under 15° | plane-rule falls not counted now: start trips / sank later | plane-rule falls |
|---|---|---|---|---|---|
| slop, privileged | 26 | 24 | 2 | 42: 36 / 6 | 68 |
| slop, posture + floors | 251 | 164 | 87 | 39: 24 / 15 | 290 |
| rigid, privileged | 0 | 0 | 0 | 5: 5 / 0 | 5 |
| rigid, posture + floors | 49 | 1 | 48 | 22: 4 / 18 | 71 |

The split is per robot. A start trip is a robot with a corner already below -0.5 in at the start; the others sank past
it later in the run. A start trip can also have a second corner that sank past -0.5 in later, and four do:

- **rigid, privileged (the done-when run), env 68:** one corner starts at -0.667 in and stays there; another goes from
  -0.4996 to -0.570 in.
- slop, posture + floors, envs 53 (-0.174 to -0.568 in) and 174 (-0.391 to -0.581 in).
- rigid, posture + floors, env 115 (-0.242 to -0.564 in).

So "excuse start trips only" adds to the falls as built each run's sank-later robots plus these: 0 + 1, 6 + 0, 15 + 2
and 18 + 1 in the table's order.

Over the random draws alone slop privileged has 17 falls. **Slop is still worse than at #54** (26 falls against 2, 24
of them tipped past 15°; G3 45 of 252 lifted robots against 0; not six-loaded 58 against 1), though 4 never lift off
against 23. **The cause was traced on 12-21 to the teacher's tilt gain** (`cl_gain` 0.3, too fast for soft legs, so
the body rocks); PR 2 changes it and records the evidence. The toe drop sets the start load, but the rest stays with
it off. Two control runs from PR #57's review (slop, privileged, cap on, K=4, seed 4242, one seed each, the other slop
bands unchanged; `check_rise.py --slop-env`, files not kept):

| toe drop | legs' load at the start, of 6 shares (p50) | G2 | G3 robots of lifted | not six-loaded | never lifted | G4 falls (all envs) |
|---|---|---|---|---|---|---|
| 0-5.5 in (this PR's run) | 3.89 | 98.4 % | 45 / 252 | 58 | 4 | 26 of 960 |
| 0-3 in | 2.05 | 98.8 % | 31 / 245 | 56 | 11 | 21 of 960 |
| off | 0.41 | 93.8 % | 35 / 227 | 50 | 29 | 18 of 952 |

All but the falls are over the 256 random draws, which are the same robots in the three runs (every recorded draw but
the toe drop is equal). The start load for comparison: rigid here 1.25; #54 with its lifted pads, slop 0.20 and rigid
2.37. The band's toe drop is still wider per leg than the construction supports (the construction check), but narrowing
it won't bring slop back by itself.

### The hand-off to P6c

SH's rise uses the same terrain draw (the field generator's flat columns with the coarse layer, `KRABBY_FIELD_COARSE`)
and the same table rule (top at the mean terrain under the six toes plus 22.5-24 in, pitch -3.5° to 3.5°), and scores
with the same gates, G4 measured from the start.

**G4 needs the start.** P6c has to record each corner's gap (`corner_gap_start_in`) once the start placement has
settled and before the student acts, and each corner's lowest gap (`corner_gap_min_per_corner_in`). A row without the
two fields raises `KeyError` in `check_gates.env_flags`, unless it already tipped past 15°.

**P6c has to set its G3 bar knowingly.** This PR's done-when allows G3 on 9 of 256 lifted robots (3.5 %, #52's known
limit), but `check_gates.py` holds G3 to 2 % (`G3_SHARE`). So the done-when run's own verdict reads G3 `pass: false`,
at 7 of 256 (2.7 %). The gate is unchanged here.

### Checks

- Same-seed hashes with the coarse layer off: 300 steps `0dfcff5c5f566837`, 500 steps (episode 4 s)
  `0d492c58fd3379f5`, duty mode 150 steps `eea0b74c42c2720c`; all 15 arrays match the references. After main (#56) was
  merged in, the first two are unchanged and duty is PR 3's `7c091493150093f6`.
- One check of the merged tree, not a new baseline (rigid, privileged, cap on, same seed and K): G2 100 %, G4 0 falls,
  G3 7 of 256, not six-loaded 4 (published: 100 %, 0, 7 of 256, 5). The done-when still holds.
- sn3's res0 check (P6a1, seeds 11, 12, 13): identical to main.

## PR 3: the actuator and sensor bands

Branch `p6b-actuator-bands` from main @ `6d8c9b9b`. Files: `crab_hex_forward_task/mdp/duty_actuator.py`, its tests,
`2026-12-18_p6a2_servos_check/scripts/band_table.py` and its regenerated `results/bands_draft.md`; replays under
`results/replay/` here; `contract_obs.py`'s `VREF_MAX_MV` (3266 to 3000 mV, "Decisions") and its test.

### The fixes

**F1, the rod's artificial inertia (#45's review). The read is fixed; the ramp target is left unmet (Nick 12-20).** The
law solves its speed against the load the joint PD puts back on the rod (`force_per_speed`, review round 1's D1).
That term acts as a mass of about `D dt / arm^2` on the rod, and the load read missed the implicit drive's
`D (w_new - w_old)`, which counted the PD's damping on the joint's own acceleration as load a second time: together
the reviewer's `2 D dt / arm^2`.

- **Changed:** the read now takes both differences out of Isaac's explicit `applied_torque`
  (`DutyActuator._drive_torques`): `k dt w_new` (D1's correction) and `D (w_new - w_old)`, with `w_old` the joint
  speed the applied torque was computed at (kept per joint; none on the first substep after a reset). The coupling
  is the next torque's rise with the joint held, `(D + k dt) / arm^2` (was `D / arm^2`; the position target's step
  was left out). Test:
  `test_the_rod_load_is_the_torque_the_implicit_drive_applied` (fails on main).
- **Not met:** 63 % of the speed within the drawn `t_ramp`. In the existing `_pd_plant` toy of Isaac's loop (SLA08
  centre, 117 mm lever, duty 0 to 1, no breakaway), an in-air rod now reaches 63 % in 45 ms (main 70 ms) against
  wake + ramp = 24 ms:

  | joint inertia (kg m^2) | t63 on main | t63 now | t63, measured follow (tried, dropped) | t63, follow capped at 0.5 (tried) |
  |---|---|---|---|---|
  | 0.05 | 70 ms | 45 ms | 20 ms | 30 ms |
  | 0.2 | 70 ms | 45 ms | 25 ms | 35 ms |
  | 1.0 | 80 ms | 55 ms | 35 ms | 40 ms |
  | 5.0 | 120 ms | 95 ms | 80 ms | 80 ms |

  The rest of the mass is the solve's: it assumes the joint does not follow the rod within a substep. The true
  coupling is `(D + k dt) / arm^2 x I / (I + g)` (`g = dt (D + k dt)`, `I` the joint's effective inertia, contacts
  included), from near 0 for a leg in the air to the full value for a blocked joint, and in a CPU toy of the loop
  stability needs at least about half of it, so no constant meets both the ramp and a blocked joint. A per-joint
  estimate of the follow, `g / (I + g)`, measured from two substeps in a row, met the ramp in the toy and stayed
  stable in 36 toy cases (levers 27-117 mm, inertia 0.2 to 1e5, stall 450-3000 N), but in Isaac it chattered: on the
  PR #45 reviewer's SLA08 rise probe (`review-evidence/pr45/review2/rise2.py`, `an_p2.py`; groups A, B, G) the
  rods' period-2 speed amplitude rose to 0.36-7.4 of their own speed at p90 (main 0.03-0.14) and the read load's to
  128-293 N (main 32-50 N). Capped at 0.5 it was back near main's (0.04-0.23, 34-51 N) but still misses the ramp
  (30-35 ms). Either is a new mechanism; Nick chose to leave it at 45 ms (see "Decisions"). As shipped the probe is at
  or under main's, the knees' in group A a little over:

  | rise probe, SLA08, p90 | main | now | measured follow |
  |---|---|---|---|
  | hip period-2 amplitude / own speed (A / B / G) | 0.117 / 0.034 / 0.089 | 0.089 / 0.025 / 0.077 | 2.003 / 0.360 / 0.962 |
  | knee, the same | 0.137 / 0.089 / 0.133 | 0.162 / 0.087 / 0.135 | 7.352 / 6.021 / 0.482 |
  | read-load amplitude, hip (N) | 40 / 50 / 32 | 32 / 42 / 32 | 156 / 293 / 128 |

  The coordinated rise itself is unchanged: groups A, C, F, G within 0.6 mm of main's end height; B (the 100 mm
  step) a little faster early.

**F2, the substep ripple in the current.** Left as a known sim artifact (Nick 12-20; see "Decisions").

**F3, the knee VREF band's name and the knee VREF for P3b.** `VREF_OF_RECORD_MV` is now `VREF_BAND_MV`, and its source
says the centre is the band's middle: the YH8's VREFs on record are 500 mV (commissioned and saved, P3a sitting 1) and
1000 mV (the sitting-1 strokes, P1's dose); the band stays 1000-3000 mV (Nick 12-18) until P3b's pair.
`band_table.py` reads the new name. The knee VREF for P3b, from a scratch copy of P6a2's
`pilot_rise.py` at this branch (sn3's table rise with the privileged servo on the SLA08 plant, every parameter at its
centre, nominal pins, sn3's four corners, one env each; only the knee's `I_lim` varied):

| knee VREF | knee cap (N) | knee load in the powered hold, p50 / p95 (N, worst env) | knee duty saturated: rise / powered hold / duty 0 (mean share of ticks) | rise error (in) |
|---|---|---|---|---|
| 2000 mV (the band's centre) | 1038 | 1044 / 1056 | 0.65 / 0.50 / 0 | -0.45 to -0.48 |
| 2500 mV | 1310 | 1149 / 1341 | 0.18 / 0 / 0 | -0.39 to -0.41 |
| 3000 mV (the firmware's top) | 1582 | 1136 / 1374 | 0.04 / 0 / 0 | -0.39 to -0.41 |
| no limit (50 A) | 3800 (stall) | 1145 / 1322 | 0.01 / 0 / 0 | -0.39 to -0.41 |

  4 robots per case (sn3's four corners), every parameter at its centre, nominal pins: one scenario, not the band.
  All 16 pass G2 and none falls, so G2 does not separate the settings. At 2000 mV the powered hold's 0.50 is two
  robots saturated throughout (1.0) and two not at all (0.0). At 2500 mV the powered-hold knee load's p95 is 1329 and
  1341 N in 2 of the 4 robots, over the 1310 N cap (the no-limit case reads the same loads, so the load is real):
  they hold only on the stand-in for the screw's self-lock (`f_hold`), not under the limit. 3000 mV (cap 1582 N,
  hold max 1387 N) is the only swept setting where the centre robot's knees hold under their limit, and it all but
  ends the rise's saturation. The stance's knee loads are 1.1-1.4 kN, which statically needs
  `(F / k_f + I_idle) / 3.3 mA/mV` = 2100-2600 mV at the YH8's centre (`k_f` 164.8 N/A, `I_idle` 0.3 A); at the
  band's weak corner (`k_f` 131.9 N/A, `I_idle` 0.6 A) a 1374 N hold needs 3339 mV, over the board's 3000 mV top, so
  there even 3000 mV is short. **For P3b: 3000 mV, the board's top**, against the 500-1000 mV on record; 2500 mV holds
  only on the self-lock in this scenario. 3000 mV is 9.9 A nominal against the label's 80 W / 24 V (3.3 A) full load
  and a 10 % duty cycle: whether the YH8 takes it is P3b's to check, not this sim's. The band itself is unchanged.

**F4, #45's 10.8 kN.** The figure is only in PR #45's body (not in `2026-12-18_p6a2_duty_plant/`'s RECORD or REPORT;
`P6a2-PLAN.md` calls it "the PR body's 10.8 kN"). The correction, for the record: in #45's hips-only no-cap control
on the hw1124 plant, the "rod loads around 10.8 kN (p95)" are the hip PD's effort clip, 1000 N m, read through the
hip's lever (1000 N m / 10.8 kN = 93 mm, the hw1124 hip's arm at about 27 deg, rod 287 mm; the arm runs 158-37 mm over
the window, so the clip reads 6.3-27 kN). It is what the joint could be asked for, not what a hips-only rise needs.
#45's review check 5 already replaced the hips-only check with a coordinated rise. The merged PR's body is left as is.

**F5, the hip breakaway.** `ROLE_PRIORS["hip"]["t_brk"]` is now 0.04 (0-0.35) s, was (0-0.23): P3a sitting 1's
commissioning pulses on the bench SLA08 (500 mV, ±0.3 duty) read about 1.75 A with the pot still for the first
~0.25 s (`robot-tests/2026-12-18-p3a-sitting1.md`, the Y11 re-run). With a top of 0.35 s the draw's p95 is 0.28 s, so
0.25 s sits inside p5-p95 (a top of 0.3 s would put it at p97). The source text now names it; it was "no v0.3 hip
measurement yet". Caveat in the source: one unloaded actuator at a low VREF near its current limit, through a pot that
lags by direction. The pinned value in `test_motor_priors_follow_the_labels` moves with it.

**The ADC clip.** The current limit is capped at what the board can set; `read_scale` is unchanged (Nick 12-20; see
"Decisions"). **Reversed 12-22 (Nick, PR 4):** `read_scale` is now 1 +-12 %.

**The yaw.** `_z5d120`'s `i_idle` low end is now 0.15 A, was 0.25 A (centre 0.5 A and top 1.0 A unchanged). The
12-17 pulses moved 8 and 10 counts at ±0.15 duty under VREF 99.7 mV (0.33 A nominal), so this motor's idle current is
under that limit. An ensemble of 1024 robots drawn from the yaw priors, at the log's VREF with the replay's VREF factor
drawn (2.64-3.96 mA/mV), through the 12-17 pulses:

| `i_idle` band (A) | robots that move | counts p5 / p50 / p95 | the log's percentile (8 / 10 counts) | reading p5 / p50 / p95 (mA) | the log's reading percentile (842 / 750 mA) |
|---|---|---|---|---|---|
| 0.25-1.0 (main) | 4.2 % | 0 / 0 / 0 | 96.0 / 96.2 (above p95) | 414 / 640 / 902 | 90.2 / 77.2 |
| 0.2-1.0 | 8.1 % | 0 / 0 / 21.8 | 92.2 / 92.4 | 409 / 635 / 898 | 90.8 / 77.7 |
| **0.15-1.0 (now)** | 11.1 % | 0 / 0 / 26.6 | 89.3 / 89.6 | 391 / 635 / 895 | 91.2 / 78.7 |

Both 0.2 A and 0.15 A hold the log inside p5-p95 of this ensemble, and at the nominal 3.3 mA/mV (the unit test,
`test_the_yaw_band_holds_the_12_17_pulses_inside_its_draws`, the 0.48 s pulse as 24 frames at 50 Hz: p95 28 counts at
0.15 A, 19 at 0.2 A, 0 at 0.25 A). 0.15 A is for G1's 256 robots: from the table, the share of draws at or above the
log's counts is 10.4-10.7 % at 0.15 A and 7.6-7.8 % at 0.2 A, so the log lands above a 256-robot ensemble's p95
(12 or fewer of 256 at or above it) in a few percent of ensembles at 0.2 A (about 3-7 %) and under 0.1 % at 0.15 A
(binomial; the review's own run read 10.8 % and 7.2 %, about 7 % of ensembles at 0.2 A; PR 4's second look: the
committed script at 8192 robots gives 7.3-7.4 % at 0.2 A, about 5.5-6 % of ensembles, and 10.7-10.9 % at 0.15 A).
The dead band was left alone. The count's sign (the log moved against the model's) is P3d's question. The one yaw
measurement says this motor idles under 0.33 A, below the band's 0.5 A centre; the centre is left for Nick.
**Corrected 12-22 (PR 4):** it doesn't: 0.33 A is the nominal limit, and the board read 0.62-0.99 A in those pulses.

**Creep.** Already covered: `test_at_duty_0_the_load_through_the_joint_pd_creeps_by_the_creep_law` (review round 1's
D2) loads a hip at duty 0 with 610 N against a 300 N hold through the joint PD and checks it creeps at the creep law's
speed, for creep 2e-5 and 5e-5 m/s/N. It passes unchanged with F1; no new test.

**The SLA08 stall force.** Stays provisional at 1000 (700-3000) N: `P6a2-FACTS.md` and `ROADMAP.md` record only that
Denny will measure it (Nick 12-18), no measurement.

**The IMU bands.** No P2b results exist under `~/krabby/plans/orin-stand-net/` (no P2b folder or results file). The
stand-ins stay, already flagged in `firmware/stm/obs_contract.json` ("a stand-in ... until P2b sets it").

### The replays

`tools/duty_replay.py` at this branch, the same commands as `2026-12-18_p6a2_servos_check/RECORD.md`'s "Replays", into
`results/replay/` here. P3a's run-log folders rebuilt by `p3a_strokes_runlog.py` from
`~/krabby/desk-e2e/p3a-s1-bench-20261218/`; each input's sha256 matches the committed replay's.

**The 12-17 yaw capture** (joint 2.1, z5d120, 981 counts a turn). The replay's corners are unchanged: centre and slow
corner predict no motion, the fast corner (low idle, top speed) ±60.4 counts; the fast corner's mean reading falls from
499 to 300 mA (its idle is the band's low end). Where the log sits in the drawn robots is the ensemble table above.

**P3a sitting 1's SLA08 strokes** (joint 1.1, pot, 1000 mV, ±0.5). The mid-stroke comparison is unchanged (the law's
steady no-load speed at duty 0.5 depends on `v_max` and the dead band, neither changed): logged 162-194 counts/s,
the law's centre 169 (2.96 counts/mm) and 171 (3.00), slow corner 122 / 124, fast 296 / 300. The end-to-end counts
(censored; read as such) move at the slow corner only, by the longer breakaway (F5): 13-15 counts less a leg. One
verdict changes: run 1's 34-count minus leg was below the slow corner (36.4) and now sits between the slow corner
(23.9) and the centre (38.3).

| stroke, leg | logged counts | slow corner before / now (2.96 counts/mm) | centre |
|---|---|---|---|
| run 11, - | 155 | 128.7 / 114.1 | 161.5 |
| run 11, + | 593 | 472.4 / 457.8 | 608.9 |
| run 1, - | 34 | 36.4 / 23.9 | 38.3 |
| run 1, + | 296 | 194.5 / 179.9 | 313.5 |
| run 2, - | 302 | 236.0 / 221.3 | 306.1 |
| run 2, + | 296 | 201.8 / 187.2 | 323.6 |
| run 3, - | 301 | 197.0 / 182.3 | 307.6 |

### The band table

`2026-12-18_p6a2_servos_check/results/bands_draft.md`, regenerated: the hip `t_brk` row (0-0.35 s), the yaw `i_idle`
row (0.15-1.0 A), and the knee VREF row's name and source.

### Same-seed checks

With every new knob unset. `Isaac-Crab-Hex-Omni-Walk-Play-v0`, `student_play_hw1124.env`, H19 TDR `model_31990.pt`,
seed 4242, 64 envs; every module imported from this worktree. Branch at `c9bcb852` (the final model code; the record
and the band table are not imported). Main is `6d8c9b9b` exported to a scratch folder; the two one-change variants
are that export with only `duty_actuator.py` replaced.

| run | branch | main | matches main |
|---|---|---|---|
| 300 steps | `0dfcff5c5f566837` | `0dfcff5c5f566837` | 15 of 15 arrays |
| 500 steps, `KRABBY_PLAY_EPISODE_S=4` | `0d492c58fd3379f5` | `0d492c58fd3379f5` | 15 of 15 |
| duty mode (`KRABBY_ACTION_MODE=duty`, 150 steps) | **`7c091493150093f6`**, 5 dones | `eea0b74c42c2720c`, 4 dones (re-run on the export: 15 of 15 equal) | 6 of 15 |
| duty mode, F1 only (the bands at main's) | `3389d5b01bcf92dc`, 6 dones | | 6 of 15 |
| duty mode, the bands only (F5's `t_brk`, the yaw's `i_idle`; F1 at main's) | `fce3cddd16dc5228`, 3 dones | | 6 of 15 |

The duty-mode hash moves by F1 (the read and the coupling) and by the two band changes, each on its own: a band's new
range moves every robot's draw of it. The plan expected only F1 to move it; the band moves are this PR's too. No NaNs
in any run.

### Decisions (Nick, 12-20)

- **F1: leave it at 45 ms** (over the follow estimator capped at 0.5, and over driving the joint by the rod's force).
  The shipped read stays. The band table (`2026-12-18_p6a2_servos_check/results/bands_draft.md`, "sim behaviour")
  now gives the sim's effective 63 % rise per actuator type beside the drawn `t_ramp`, so G1 compares logs with what
  the sim does. Measured in a CPU toy of Isaac's loop (the unit tests' `_pd_plant` and a single-joint copy of it,
  every parameter at its centre, no breakaway, joint inertia 0.05-1 kg m^2), not in Isaac. These are a leg in the
  air; the loaded case, in Isaac, is below the table:

  | actuator | drawn `t_ramp` (centre) | effective 63 % rise |
  |---|---|---|
  | SLA08 hip, PD 16000 / 600 | 20 ms (+ 4 ms wake) | in the air, the rod moving in the 450-650 mm window: 45 ms at a 117-120 mm lever (55 ms at 1 kg m^2); 45-75 ms at 94-120 mm; 85-110 ms at 77 mm; 120-160 ms at 66 mm. Extending from 640 mm (51 mm lever) the rod meets the window's end before 63 %; under 45 mm needs a rod past 643 mm, outside any feasible pose |
  | YH8 knee, PD 6000 / 200, 72 mm lever | 20 ms | 25 ms (the coupling is negligible at the YH8's slope) |
  | Z5D120 yaw at the cam | 50 ms | 40 ms (the law at no load; the cam has no PD coupling) |

  An earlier pass of this table (`dc2a4700`) held the lever fixed as the rod moved and read 80-115 ms at 66-81 mm and
  180 ms at 51 mm; the window figures above replace it. The SLA08 hip's levers on `hw_2026_11_24_sla08`, nominal
  pins: 117-120 mm in the table rise, 94-120 mm in the belly stand, 74-120 mm over the whole feasible map (rod
  450-623 mm); the pin-draw corners reach 55 mm. Main gave the hip 65-190 ms over the 66-120 mm levers (fixed lever).

  Loaded, in Isaac: on #45's rise probe (group B, the 100 mm step, centre parameters, 48 hip rods at full duty for
  at least 0.3 s), the time to 63 % of each rod's own settled speed (about 0.3 of no-load), net of the drawn 40 ms
  breakaway, is p50 85 ms on both main and this branch: p10 / p90 60 / 105 ms on main, 50 / 100 ms on the branch
  (gross p50 125 ms on both). F1's change does not move the loaded rise; the 45 ms above is the in-air toy figure.

  No robot log resolves a 63 % rise this short: P3a sitting 1's
  SLA08 start is about 0.25 s (its breakaway, F5), and the 12-17 yaw capture counts at 20 Hz.
- **F2: leave it.** The model samples current as the board does (1 ms ADC, the board's IIR filter at shift 3, the
  50 ms STATUS reading). The substep solve leaves a 100 Hz (period-2) ripple in the modelled current, which the
  filter passes at about a third of its size (time constant 8 ms). On #45's SLA08 rise probe at this branch the true
  current's period-2 amplitude is p99 100 mA on the hips and 130 mA on the knees, so about 32 / 41 mA in STATUS,
  beside readings of amps (main: 100 / 106 mA). The figures in the decision's question (hip p99 42 mA, knee max
  207 mA) were not re-derived here. A known sim artifact, noted in the band table; G1's statistics average over whole
  pulses and strokes.
- **The current-sense clip: cap the limit only.**
  - The board's top VREF is **3000 mV**: `leg_config_valid` (`firmware/stm/core/config.c`, the motor-page check
    `c[i][4] < 1 || c[i][4] > 3000`, field 4 = `LEG_CFG_CURRENT_VREF_MV`, `config.h`) refuses anything else on every
    load and write, and the config is the only path to the DAC (`set_current_limit` is called only from
    `config.c`'s apply). The DAC write itself (`board_pins_stm32.c` `stm32_set_current_limit`) would take up to
    3266 mV (code at most 4095) and 3300 mV as its argument bound; neither is reachable. `contract_obs.VREF_MAX_MV`
    said 3266 mV from the DAC write; it is now 3000 mV, the same as the new `duty_actuator.VREF_MAX_MV`, and the
    ceiling test (`test_the_calibrations_vref_is_one_the_board_can_set`) reads `config.c`'s bound (its pinned value
    moved with it).
  - Every drawn `i_lim` is capped at `I_LIM_MAX_A` = 3000 mV x 3.3 mA/mV = 9.9 A, in the draw itself. Only the SLA08
    is affected (its label band 8-12 A, centre 10 A, so about half its draws sit at 9.9 A); the YH8's band tops at
    9.9 A and the yaw's at 8.4 A. The band itself (centre 10 A) is unchanged. An undrawn robot's limit, the centre,
    is capped the same way (review round 1: it was the SLA08's 10 A, 3030 mV). Test: the draws test
    (`test_draws_are_private_seeded_bounded_and_only_for_the_reset_envs`) now checks every drawn limit is at or
    under 9.9 A, that the SLA08's reach it, and that an undrawn SLA08 hip sits at 9.9 A.
  - `read_scale` stays 1-3, centre 2 (Nick's rule: no recentring on one log). The clipping at read scale 2 is the
    board's real behaviour for such a robot: its stall current read at twice its true size passes the ADC's
    10,885 mA full scale (about 90 % of drawn hips, 70 % of knees, 83 % of yaws at stall). The contract's stall
    reading is taken through the same clip. **Nick reversed this on 12-22** ("yes, correct it in PR 4"): it isn't a
    recentring on one log. The driver's limiter and the board's ADC sense the same pin, so a reading at twice the true
    current isn't a robot that can exist (PR 4, "The corrected current reading").

### Same-seed checks after the decisions

At `dc2a4700` (the cap and the band-table notes), the same setup as above:

| run | hash | against |
|---|---|---|
| 300 steps | `0dfcff5c5f566837` | main's, 15 of 15 arrays |
| 500 steps, `KRABBY_PLAY_EPISODE_S=4` | `0d492c58fd3379f5` | main's, 15 of 15 |
| duty mode, 150 steps | `7c091493150093f6` | unchanged from `c9bcb852`, 15 of 15 |

The cap does not move the duty-mode hash: the play env's plant (`A15+B_hw1124`) has YH8 hips and knees, whose limit
band tops at 9.9 A already, and the yaw's at 8.4 A, so no draw there reaches the cap. It binds on the SLA08 plant.
So the duty-mode hash moved from `eea0b74c42c2720c` to `7c091493150093f6` by F1 and by the two band changes (F5's
hip `t_brk`, the yaw's `i_idle`), as in the table above, and by nothing since.

After review round 1, at `14eeddec` (the undrawn robot's limit capped): the duty-mode hash is still
`7c091493150093f6`, 15 of 15 arrays equal to `dc2a4700`'s (the play env's centre limits are the YH8's 6.6 A and the
yaw's, under the cap). **sn3's tag check** (the plan's Done-when): `sn3_res0.py --n-nominal 2 --n-spread 6 --seed
{11,12,13} --hold 10` through its own `kit_run.sh` under the GPU lock, every module from this worktree, against
P6a1 PR 2's reference runs (`/tmp/claude-1000/p6a1-pr2/main_s1{1,2,3}_a`, themselves identical to tag
`exp/sn3-run11-replay-2026-12-11`; PR 1 compared against the same): all three identical, 3141 of 3141 scalars in
`res0.json` and every array in `res0_series.npz`, NaN-aware `==`, no tolerance.

### Backing data

Under `scripts/` and `results/` here, `pr3_` files (the scratch scripts as run; paths made relative to the checkout,
except two: `pr3_yaw_ensemble.py` reads the 12-17 candump at its absolute path under `~/krabby/plans` and its usage line
still names its scratch name `yaw_ens2.py`, and `pr3_ripple.py` reads the probe's scratch folders relative to the
working directory, as its docstring says):

- **The knee VREF sweep:** `results/pr3_knee_vref_pilot.json`, the pilot's own output (16 rows, per-phase knee loads
  and saturation). Its script was a scratch copy of `2026-12-18_p6a2_servos_check/scripts/pilot_rise.py` with only
  the knee's `I_lim` varied per case; it was deleted after the run and is not kept. Run at `c9bcb852`'s model code,
  before the current-limit cap, so the SLA08 hips' centre limit was 10 A; not re-run. The actuator as built has capped
  it at 9.9 A since PR 3; `pilot_rise.py`, which writes the centre into the laws itself, caps it too since PR 4.
- **The yaw ensemble:** `scripts/pr3_yaw_ensemble.py`; `results/pr3_yaw_ensemble.json` holds the runs' printed
  output (main's 0.25 A band, and the 0.2 / 0.15 / 0.1 / 0.05 A low ends).
- **The in-air 63 % rise:** `scripts/pr3_t63_by_type.py` (with `pr3_t63_toy.py`) for the per-type table and the
  F1 inertia table's 0.05-1 kg m^2 rows (`results/pr3_t63_by_type.txt`); the 5 kg m^2 row and the follow-estimator
  columns came from the same toy's `est` / `est2` modes, run from scratch, outputs not kept.
  `scripts/pr3_t63_window_toy.py` for the hip's lever-by-lever figures (`results/pr3_t63_window_toy.txt`), and
  `scripts/pr3_hip_levers.py` for the levers (`results/pr3_hip_levers.txt`); both are review round 1's scripts.
- **The loaded rise in Isaac:** `scripts/pr3_t63_loaded_isaac.py` (review round 1's) on #45's rise probe outputs
  (`rise.npz`, ~50 MB each, not committed); `results/pr3_t63_loaded_isaac.txt`.
- **The ripple (F2):** `scripts/pr3_ripple.py`, `results/pr3_ripple.txt`, on the same probe's outputs.
- **The rise probe's period-2 table (F1):** `~/krabby/plans/orin-stand-net/P6-duty-retrain/review-evidence/pr45/review2/`
  `an_p2.py`, outside the repo.

### Still open

- The SLA08 stall force (no measurement by Denny yet) and the IMU bands (no P2b results), as above.

## PR 2: the leg's slop bands

Branch `p6b-slop-bands` from main @ `bce378ab`; #59 and #61 merged in since. PR 62. The teacher's tilt loop changes
twice: its integral's gain goes from 0.3 to 0.1 after the first trace, then to 0.05 with a new proportional term of 0.5
after the second (Part E). The slop bands follow the construction check. This is the third version of the bands: Nick
changed four things after the first, and the lash spread after the second ("Nick's decisions", below). The tables are
the third version's unless they say otherwise; Parts A and D are at gain 0.1.

- **With the teacher fix, the privileged slop rise meets Nick's bar on all three seeds** (Part E): 5 falls of the 9
  allowed, none past 15 degrees, G2 98.4-100 % and G3 0 of 256 in each seed. Nothing was adjusted to pass. At gain 0.1
  it missed on one clause: one robot (seed 4242, env 32) rocked fore and aft under power to 16.3 degrees (Part D).
- **The fix is the rock trace's option E** (Nick 12-21, "Apply the fix"): the tilt integral at 0.05 per goal tick and a
  proportional tilt term of 0.5. It changes the teacher only. No lifted robot pitches over 5 degrees peak to peak under
  power on any seed (8 of 748 at 0.1), and in a 15 s powered hold every one of the 748 lifted robots settles (3 never
  did at 0.1).
- **The sim tips and leans at duty 0, and nothing here was changed to stop it.** Of 1024 robots drawn from the bands and
  dropped 3-31 mm onto their feet, **92 (9 %) tip over within 14.5 s at duty 0**, at 159 kg on flat ground. The count
  was still rising when the runs ended, so it isn't a plateau. None tips with the hip rods held still, so it is the
  hips' creep, which has never been measured on the robot.

### Why the gain changed: the trace, in short

The full report is `slop_trace_report.md` here, with its patch in `results/slop_trace_check_rise.patch`. Its 14 runs
used PR #57's code.

- **Cause:** the teacher's tilt integral (`TEACHER["cl_gain"]` 0.3 per goal tick, sn3's number) corrects faster than a
  soft-legged body settles, so it feeds a fore-and-aft rock with a 2 s period, and a front or rear leg unloads.
- **Deciding runs:** the same 512 robots, ground and bands with only the gain changed. G3's misses go from 79 of 506
  lifted robots (0.3) to 1 of 506 (0.1) and 7 of 506 (0); the robots rocking over 1 degree go from 144 to 1 and 0. The
  springs alone still rock (95 of 491); without them 1 robot does.
- **Ruled out:** the floor reading under each toe, pre-load, the table rule, toe drop, lash, yaw backlash, knee home.
- **The real robot:** sn3's network made three powered lifts on the old boards (run 11, 12.9 s; run 14, 21 s; run 15, 22
  s), and none shows a 2 s rock. Run 11's IMU has about 0.16 degrees of pitch in the 1.5-3 s band, against more than 1
  degree for a rocking sim robot. Runs 14 and 15 are read from written notes only.

Nick, 12-21: "yes, 0.1". The default rule then had 0.1; the `sn3` rule keeps 0.3, so its past runs reproduce. The
second trace (Part E) took the default on to 0.05 with a proportional term.

### Part A: the baselines at gain 0.1, on PR 3's actuator bands

Two fixes in `check_rise.py` went in first. The rod-load read had missed the damping term PR 3 added to the actuator,
and the centre robots' SLA08 hips ran at 10 A, over the board's 9.9 A (`slop_load_loop.py` had the same). No gate used
either.

K=4, seed 4242, cap on. G4 is over every env, the rest over the 256 random draws:

| run | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls | never lifted | corners passing all |
|---|---|---|---|---|---|---|---|
| **rigid, privileged** | **100 %** | 256 / 256 | **4 / 256** | 4 | **0** | 0 | 159 / 160 |
| #57 (gain 0.3, old actuator) | 100 % | 256 / 256 | 7 / 256 | 5 | 0 | 0 | 159 / 160 |
| **slop, privileged** | 99.6 % | 251 / 256 | 1 / 251 | 0 | 1 | 5 | 174 / 174 |
| the same at gain 0.3 | 99.2 % | 250 / 256 | 45 / 251 | 66 | 23 | 5 | 133 / 174 |
| #57 (gain 0.3, old actuator) | 98.4 % | 249 / 256 | 45 / 252 | 58 | 26 | 4 | 138 / 174 |
| **rigid, posture + floors** | 96.1 % | 218 / 256 | 182 / 221 | 205 | 47 | 35 | 95 / 160 |
| #57 | 97.7 % | 225 / 256 | 207 / 227 | 218 | 49 | 29 | 41 / 160 |
| **slop, posture + floors** | 96.1 % | 162 / 256 | 119 / 164 | 163 | 107 | 92 | 171 / 174 |
| #57 | 94.5 % | 158 / 256 | 134 / 162 | 178 | 251 | 94 | 40 / 174 |

- **PR 1's done-when holds** (G2 at least 90 %, 0 falls, G3 at most 9 of 256). `check_gates.py`'s own 2 % G3 verdict now
  passes too, at 1.6 %.
- **The gain did it, not PR 3's actuator:** at 0.3 on today's actuator, slop's G3 is 45 of 251 and it falls 23 times, as
  at #57.
- **Slop's one fall** (env 183) never lifted. Its hips and knees sat at their stall limit for 88 % of the rise, on
  ground 2.2 in uneven under its toes; it had tilted to 11 degrees and dropped one corner 0.71 in by the end.
- Posture + floors still misses G3 on most lifted robots, rigid or slop. Its slop falls drop from 251 to 107 and more
  slop corners pass, but the gain and the actuator changed together there, so this doesn't say which did it.

### Nick's decisions (12-21)

His rule for all of it: "in general when proposing a fix that relies on changes to the simulation, those changes should
avoid moving the simulation further from reality. A "fix" that simply removes a real fault from the simulation is not an
acceptable one".

After the first version:

1. **Stiffness starts at 2.3 kN/m** (was 1.5).
2. **The knee / hip ratio is one value per robot with a per-leg spread, and the legs' stiffness spread is wider:** each
   leg x or / up to 1.5 for both (stiffness was 1.25).
3. **The load loop counts tipping and no longer fails on it.** Fixed duty with nobody correcting is harsher than the
   rise. It still fails on chatter, and on settling and the sag limit for robots that stay up. A corner with no duty-0
   robot left up is "not judged".
4. **A bar for the privileged slop rise** on seed 4242: at most 3 falls and none past 15 degrees. The second version met
   it, with 3.

After the review:

5. **Creep stays drawn per hip**, as the code always did it; the labels that said per robot are corrected. He chose this
   knowing what it means for a robot (Part B). Drawing it per robot was offered and dropped.
6. **Lash: each joint within +-2 mm of its robot's value** (was +-1).
7. **The bar is over three seeds,** 4242, 4243 and 4244, privileged slop with the cap on: at most 9 falls over the 2,880
   envs, none tilted past 15 degrees, and in each seed G2 at least 90 % and G3 at most 9 of the 256 random robots.
8. **Two load-loop corners that fail are accepted:** 2.3 kN/m, ratio 1/3, no lash (a soft robot that really keeps
   creeping and leaning), and 25 kN/m, ratio 1/3, no lash (0.5 mm over a 33.6 mm limit).
9. **The pre-lift cap stays on**, though PR 1's rule would pick off on seed 4242.

After the three-seed runs and the rock trace:

10. **The teacher's tilt loop takes the trace's option E:** the integral at 0.05 per goal tick and a proportional term
    of 0.5, in `TeacherRule` so both servos get it (Part E). "Apply the fix".

### Part B: the bands as drawn

Code: `slop_dr.py`, `hip_pin_dr.py`, `duty_actuator.py`; ranges in `band_table.py` (`SLOP_ENV`), table in
`2026-12-18_p6a2_servos_check/results/bands_draft.md`. "Common" is one value per robot; every draw is held inside its
band except toe drop. "The check" is the construction check: engineering estimates from the parts, not readings from the
robot.

| band | before | now | shape | evidence from the robot |
|---|---|---|---|---|
| stiffness, the elastic part | 2.5-10 kN/m, each leg alone | common 2.3-25 kN/m; each leg x or / up to 1.5 | common: triangular in log, peak 6; leg: log-uniform | **Low end:** the robot stood. The leg-slop campaign's stance model needs 2291 N/m at 159 kg and puts run 8's secant at 4494 (`2026-11-30_leg_slop/results/slop_centres.md`; 4494-5593 over 128-159 kg). **Per leg:** run 8's give was FL 3.0, FR 2.0 and the others 1.5 in: feet starting at different heights, or legs up to 2x apart. x or / 1.5 allows 2.25x. **High end:** none, the check's 25 |
| knee / hip ratio | 1/3-3, each leg alone | common 1/3-3; each leg x or / up to 1.5 | both log-uniform | **None: nobody has measured the split on any leg.** The parts are the same on all six, so a soft knee mount would show on all six; the 1.5 is stiffness's |
| lash | 0-7 mm, each joint alone | common 0-7 mm; each joint +-2 mm | both uniform | **None for how one robot's joints differ: the 2 mm is a stand-in**, as the 1 mm before it was. The 1 made a robot's legs more alike with no evidence for it. The check says 1-5 mm typical |
| damping (zeta) | 0.1-1 | 0.03-1, each joint alone | uniform | none; the check's 0.03-0.3, low confidence |
| toe drop | 0-5.5 in, each leg alone | common 0-3 in; each leg +-1.5 in | both uniform | the fits of runs 3-8 (toes 2-3 in low, legs up to 3 in apart), which the check puts partly down to the old angle map |
| hip pins | u +-1.25, d +-1.5, r +-0.5 in, phase +-5 deg, each leg alone | the same widths, common; each leg +-1/8 in more | both uniform | one leg's mount, measured 12-18: 1.06 in inboard, 0.38 in low, inside the band. The 1/8 in: plates cut from one file |
| SLA08 hold | 0-2000 N, peak 600 | 0-2000 N, centre 375, each hip alone | 70 % uniform in 150-600 N, 15 % below, 15 % above | **unmeasured.** The robot stood on these hips before 11-16, but whether powered or at rest isn't known |
| SLA08 creep | half the hips creep, each hip alone | unchanged; the labels said half the robots | chance 0.5 per hip | **unmeasured** |
| knee home | +-20 counts | the same, now named linkage error | magnitude uniform, random sign | the check: +-3-5 mm |
| yaw backlash | 15-40 counts | unchanged | uniform | - |

- **What creep per hip means for a robot:** at a 740 N stance load, 3.4 % of robots have no hip that gives way, 0.7 %
  have all six, and **96 % have some that do and some that don't**. So nearly every robot at duty 0 sinks unevenly. If
  the real hips are all alike, the sim leans more than the robot would.
- **Moving the soft end moves only the soft end.** The common stiffness's peak is fixed at 6 kN/m, the middle of the
  check's likely 4-9. Left at the band's middle it would have gone from 6.1 to 7.6 and stiffened every robot, with no
  evidence for that.
- **What is drawn** (`results/pr2_band_stats.json`, 20,000 robots): 55 % of robots and 52 % of legs in the likely 4-9
  kN/m; 56 % of joints with 1-5 mm of lash; 28 % with zeta under 0.3; 70 % of hips hold 150-600 N (was 28 %).
- **Legs of one robot:** its stiffest over its softest is 1.80 at the median and 2.25 at most (before this PR 2.77 and
  3.99). Its largest ratio over its smallest is 1.73 and 2.24. Toe drops span 2.2 in at the median (was 4.1). Lash, read
  at the toe, spans 0.44 in at the median and 0.69 at p95 (0.27 and 0.43 with +-1 mm; 0.82 and 1.20 before this PR).
- **Sitting at a bound:** 2.1 % of legs for stiffness, 9.3 % for the ratio; for lash 7.0 % of joints at 0 and 7.1 % at 7
  mm.
- **Every knee soft at once is now common.** 5.3 % of robots have all six ratios under 0.5. The first version's record
  said practically no drawn robot had all six near 1/3; that was true only while the ratio was drawn leg by leg.
- **Old runs:** a slop run without a per-leg spread draws exactly as before. Runs with the hip pins armed, or on the
  SLA08 plant (the hold), don't reproduce from here on.
- **Stand-ins, with no figure behind them:** the ratio's 1.5, lash's 2 mm, creep's half, the log-triangular shape and
  the hold's 70 %.

**The whole robot's standing sag** (the same draws on the CPU: a level body on flat ground, lash then springs; no toe
drop, creep or friction):

| 128-159 kg | p5 | p50 | p95 |
|---|---|---|---|
| **now** | **1.00 in** | **2.11 in** | **3.74 in** |
| of it, the springs | 0.54 | 1.33 | 2.87 |
| first version (1.5 kN/m, legs x or / 1.25) | 1.04 | 2.29 | 4.77 |
| before | 2.00 | 2.47 | 3.10 |

The 1.5 in per leg pooled from the old lowerings sits at about p20 now; it was below every drawn robot before. PR 4
tests it. No band was fitted to it.

### Part C: the load loop, and why robots tip

`slop_load_loop.py`, 159 kg, no offsets, 16 robots a corner: four driven for 3 s after 1.5 s at duty 0, twelve at duty 0
for 14.5 s. A corner gives all six legs the same extreme. Numbers: `results/pr2_load_loop.json`,
`results/pr2_soft_corner.json`.

- **Settled:** the body's rate, a straight line over the last 5 s, is under 1 mm/s plus the creep law's own mean rate
  over the same 5 s.
- **Sag limit:** the static sag plus the creep law's sink, +20 %. This replaces the 10 mm limit, as planned.
- **A pass means the sink is accounted for, not that the robot holds.** Both limits allow for the creep law's own
  motion, so a robot that keeps creeping down as the law says still passes.
- **Toppled:** ever tilted past 15 degrees.

**The readout changed after the review.** The settle rate was the difference between two points a second apart, which
reads the phase of a bounce still up to 9 mm at 14.5 s in the softest corners. Toppled was judged only at the end, so
robots that went past 15 degrees and came back were still judged as standing. A corner could pass with no duty-0 robot
judged. On the same traces, before any re-run, four verdicts moved:

| kN/m, ratio, lash | before | now | why |
|---|---|---|---|
| 2.3, 1/3, 7 mm | fail | not judged | its last robot had been past 15 degrees and come back |
| 2.3, 1, 0 mm | fail | pass | 1 robot read a bounce as sinking |
| 2.3, 1, 7 mm | fail | pass | 3 robots, the same |
| 2.3, 3, 7 mm | fail | pass | 1 robot, the same |

An earlier change was the hold's length: at 4.5 s all 20 robots standing at ratio 3 failed, bouncing by 25-50 mm. It has
been 14.5 s since the second version.

**By corner** (zeta 0.03, the band's floor; toppled of 16). The re-run on the final code gives the same verdicts and
counts as the re-scored traces:

| kN/m, ratio, lash | toppled, law live | toppled, hips frozen | verdict on the robots still up | why |
|---|---|---|---|---|
| 2.3, 1/3, 0 mm | 14 | 11 | **fail, accepted** | 1 of 2 sinks at 3.4 mm/s, 2.5 allowed, and leans 8 degrees |
| 2.3, 1/3, 7 mm | 16 | 13 | not judged | |
| 2.3, 1, 0 mm | 10 | 0 | pass | |
| 2.3, 1, 7 mm | 11 | 0 | pass | |
| 2.3, 3, 0 mm | 7 | 1 | pass | |
| 2.3, 3, 7 mm | 5 | 0 | pass | |
| 25, 1/3, 0 mm | 0 | 0 | **fail, accepted** | 1 of 12 is 0.5 mm over a 33.6 mm sag limit |
| 25, 1/3, 7 mm; 25, 3, 0 and 7 mm | 0 | 0 | pass | |

**No other corner fails.** At zeta 0.3 all six 2.3 kN/m corners pass, with 4 to 14 of 16 still toppling, and the 25
kN/m, 1/3, 0 mm corner fails with two robots 1.2 and 0.4 mm over.

**It isn't chatter.** Alternating load reads (#45's sign of a numerical loop) are at most 0.05 % of any corner's
standing substeps with the law live. The bar is 1 %.

**Two things tip a robot:**

- **The hips' creep.** Some loaded hips give way and others hold, so the body leans, the load moves to the low side, and
  that side gives way faster. Softer legs lean further for the same creep. This is what tips the corners at ratio 1 and
  3, and the drawn robots below. Under drive it is the same: the light end's rods run ahead while the loaded end's
  stall. At #54's collapse (2.5 kN/m, ratio 1/3, zeta 0.1) all 4 robots at full duty topple with the law live and none
  with the hips frozen, or pushed at a steady 10 mm/s. #54 read that as the knee folding; that is wrong.
- **Bounce, with soft legs and almost no damping.** With the hips frozen and zeta at 0.03, robots topple up to a ratio
  of 0.7 at 2.3 kN/m, 0.4 at 3.0 and 1/3 at 3.5 (`map_z003`), and one of 32 does at 2.3 and ratio 3. At zeta 0.1 one of
  128 does (2.3-3.0 kN/m), and at 0.3 two of 256, both at 2.3; those two came back.

**1.5 kN/m can't hold a stance; 2.3 mostly can.** With the hips frozen and zeta at 0.3, 39 of 48 robots topple at 1.5
and 2 of 64 at 2.3 (ratio 1/3 to 0.7). That agrees with the campaign's 2291 N/m. It is the sim checking itself, not
evidence from the robot.

**The share of drawn robots that topple with the hips frozen: none of 1024**, each at its own stiffness, ratio, damping
and lash. By stiffness and ratio alone, **1.2 % of robots sit where the map topples them**, a little over the 1 % mark
this was checked against. The map covers ratios up to 0.7. It mostly takes a damping few of them have: a robot's mean
zeta is 0.52 at the median and 0.33 at p1, and 0.005 % have both.

**The same 1024 with the law live, at duty 0.** Each is dropped from its spawn height, 3-31 mm above the floor per leg
(p5-p95). Robots tipped by:

| 2 s | 4.5 s | 6 s | 8 s | 10 s | 12 s | 14.5 s |
|---|---|---|---|---|---|---|
| 5 | 33 | 49 | 61 | 71 | 83 | **92 (9.0 %)** |

**It is still rising by about 4 a second when the run ends**, so a longer rest would tip more. In 81 of the robots no
hip creeps more than 0.5 mm from 0.5 to 4.5 s, and none of those tips.

| kN/m (robot mean) | 2.3-3 | 3-4 | 4-5 | 5-6 | 6-9 | 9-25 |
|---|---|---|---|---|---|---|
| toppled | 13 of 33 | 25 of 102 | 24 of 137 | 17 of 141 | 13 of 292 | 0 of 319 |

| knee / hip ratio (robot mean) | 1/3-0.6 | 0.6-1 | 1-1.7 | 1.7-3 |
|---|---|---|---|---|
| toppled | 52 of 272 | 26 of 237 | 10 of 234 | 4 of 281 |

54 of the 92 are in the likely 4-9 kN/m, so the soft end isn't the whole of it. These robots stand 159 kg, the heavy
end, in the spawn pose. In the rise, at drawn masses and after a powered hold, no robot of the 748 that lifted passed 15
degrees at duty 0 unless it was already rocking.

### Part D: the slop rise on the new bands, at gain 0.1

K=4, cap on. G4 is over all 960 envs a seed, the rest over the 256 random draws:

| privileged, slop | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls (past 15 deg) | never lifted | corners passing all |
|---|---|---|---|---|---|---|---|
| **seed 4242** | 98.4 % | 249 / 256 | 1 / 249 | 1 | 4 **(1)** | 7 | 174 / 174 |
| **seed 4243** | 98.8 % | 248 / 256 | 0 / 248 | 0 | 1 (0) | 8 | 174 / 174 |
| **seed 4244** | 100 % | 251 / 256 | 1 / 251 | 1 | 1 (0) | 5 | 174 / 174 |
| **the three together** | | 748 / 768 | 2 / 748 | 2 | **6 (1)** | 20 | |
| Nick's bar | at least 90 % each | | at most 9 each | | at most 9 **(0)** | | |
| Part A, seed 4242 | 99.6 % | 251 / 256 | 1 / 251 | 0 | 1 (0) | 5 | 174 / 174 |
| first version, seed 4242 | 94.1 % | 240 / 256 | 0 / 240 | 0 | 2 (0) | 16 | 173 / 174 |
| second version (lash +-1 mm), seed 4242 | 98.4 % | 249 / 256 | 0 / 249 | 0 | 3 (0) | 7 | 174 / 174 |

| posture + floors, slop, seed 4242 | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls (past 15 deg) | never lifted | corners passing all |
|---|---|---|---|---|---|---|---|
| **now** | 79.7 % | 203 / 256 | 63 / 203 | 96 | 29 (4) | 53 | 169 / 174 |
| Part A | 96.1 % | 162 / 256 | 119 / 164 | 163 | 107 (24) | 92 | 171 / 174 |
| second version | 78.9 % | 200 / 256 | 71 / 201 | 104 | 28 (7) | 55 | 171 / 174 |

**At 0.1 the bar fails on the tilt clause alone.** `check_gates.py`'s own verdicts: privileged, its 2 % G3 passes in every seed
(0.4 % at most) and its G4 fails in every seed, because it allows no fall. Posture + floors fails both.

**The six falls** (a fall is a tilt past 15 degrees, or a corner over 0.5 in below its start or the table):

- **Rocking under power: seed 4242, env 32** (2.4-4.5 kN/m, ratios 1.1-2.1, 145 kg). It lifts level, then pitches fore
  and aft with a period of about 4 s: 2.5 degrees at 16 s, 8 at 18, 13 at 20 and 16.3 at 21.8. Front and rear legs
  unload in turn, which is also this seed's G3 miss. With the +-1 mm lash the same robot, otherwise identical, stayed
  within 1.1 degrees.
- **Creep on one side at duty 0: seed 4242, envs 44 and 129; seed 4243, env 151** (2.8-7.6 kN/m). All three rise to
  within 0.005 in and hold level. Then three hips on one side creep back 20-27 mm while the other side holds, they lean
  2-3 degrees, and a corner ends 0.62-0.67 in below.
- **Never lift off: seed 4242, env 226** (2.3-3.3 kN/m) **and seed 4244, env 62** (5.4-8.6 kN/m). They stop 1.9 and 0.8
  in short at the pre-lift cap with a corner 0.94 and 0.68 in below.

**The rock isn't new, and the earlier record missed it.** Lifted random robots whose pitch swings over 5 degrees peak to
peak within 4 s, under power (`results/pr2_duty0_lean.json`): 1 of 249, 4 of 248 and 3 of 251 on the three seeds; 1 of
251 in Part A, 4 of 240 in the first version, 1 of 249 in the second. The earlier text said the teacher levels every
lifted robot, from a p95 that hides them. The eight have mean stiffness 2.4-5.1 kN/m. The largest tilt among the other
seven is 11.3 degrees. It looks like the trace's fore-and-aft rock, slower (2.4-4 s against 2 s) at the lower gain. The
second trace found its cause, and the fix removes it (Part E).

**By the robot's own stiffness** (the mean of its legs; privileged pooled over the three seeds, posture + floors on seed
4242):

| kN/m | robots | privileged: G2 | never lifted | falls | G3 | posture + floors: G3 |
|---|---|---|---|---|---|---|
| 2.3-4 | 96 | 94 % | 15 | 3 | 1 / 81 | 4 / 19 |
| 4-9 | 430 | 100 % (429) | 5 | 3 | 0 / 425 | 26 / 107 |
| 9-16 | 199 | 100 % | 0 | 0 | 0 / 199 | 24 / 61 |
| 16-25 | 43 | 100 % | 0 | 0 | 1 / 43 | 9 / 16 |

The stiff-end failure from the trace shows once with the privileged servo: seed 4244's env 12 (16-25 kN/m, ratio 1/3)
keeps its middle left leg unloaded for 2.4 s. With posture + floors, G3's misses grow with stiffness (21 %, 24 %, 39 %,
9 of 16). That cause isn't traced.

**Creep by side.** In seed 4242 more robots creep on the left alone than on the right alone. Counting a side when any of
its hips creeps back more than the threshold at duty 0, right-only against left-only:

| threshold | seed 4242 | seed 4243 | seed 4244 |
|---|---|---|---|
| 1 mm | 43 / 72 | 54 / 58 | 59 / 64 |
| 5 mm | 34 / 55 | 48 / 49 | 44 / 49 |
| 10 mm | 13 / 38 | 27 / 30 | 26 / 28 |
| 15 mm | 12 / 21 | 22 / 23 | 16 / 12 |

That is seed 4242's draw, not a bias in the sim. A hip can creep if it is drawn to and holds under 650 N: 43 % of hips
on either side over 200,000 robots, but 43 % of left and 40 % of right hips in this seed's 960. In its lifted robots the
draw alone gives 30 right-only and 58 left-only. Seed 4243's draw leans left too (32 right-only, 46 left-only), though its
measured creep comes out even; seed 4244's is even (40 / 37). An earlier version of this text gave 13 and 18 without its
threshold and didn't recount, and said both other seeds' draws were even.

### Part E: the teacher fix (the rock trace)

The full report is `rock_trace_report.md` here. Its patch to `check_rise.py` is `results/rock_trace_check_rise.patch`
and its per-robot numbers are `results/rock_trace_per_robot.json`; the report names both as files beside it. Its 22
runs used this branch at `2f888e4c` and changed nothing in the repository.

- **Cause:** at 0.1 a goal tick the tilt integral is still too fast for the softest robots. The deciding run is on seed
  4242, env 32. Holding the tilt integral at any of 16 times from 1 to 12.25 s after lift-off stopped the rock every
  time. Holding the height integral never did (swing 24-29 degrees). Seed 4243's env 206 and seed 4244's env 18 agree.
- **Why the soft ones (inferred):** on soft legs the body pitches about its toes with little stiffness left, and the
  integral's 90 degrees of lag leaves no phase margin above a gain that falls with stiffness. A linear model of this
  ranks the robots that rock near the top; it is used only as a ranking.
- **The trigger is the ground:** on flat ground none of the rockers swings, even at 0.3. On rough ground they lift off
  leaning 3-7 degrees, and the integral amplifies the correction.
- **Ruled out as the cause:** the height integral, lash, low damping, the motors' limits, breakaway / ramp / delay,
  creep, the servo's gain, the hold's length, and the integral stopping when a corner touches. Making the plant stiffer,
  better damped or quicker raised the threshold, but none of it removed the rock on the softest robot. Every one of
  those would also move the sim away from the robot (Nick's rule).
- **The gates under-count it:** the table stops a rocking robot's tilt at about 12 degrees for a 3 in gap, so the
  15 degree bar sees only robots with a large gap. In the PR's 5 s hold, two of the three rockers were still building
  up at power-off.

**The options it tested.** Each changes the teacher only. Cells are seeds 4242 / 4243 / 4244, 5 s hold. A-D ran side
by side in one 4800-env run a seed, with each option on its own copy of the 960 rows, so B-D compare with A, that run's
own gain 0.1. The bigger batch moves a few landings by float noise. A0 is Part D's own runs and E is option E in the
PR's own 960-env layout, whose landings match A0's, so E compares with A0. "Swing over 5 deg" and "corner rows" use the
trace's measures. "Corner rows" counts the check's soft-band corner rows (every joint at 2.3 kN/m) that swing over 5
degrees or end on a table corner.

| option | falls | past 15 deg | swing over 5 deg | corner rows | what it costs |
|---|---|---|---|---|---|
| A0. gain 0.1 | 4 / 1 / 1 | 1 / 0 / 0 | 1 / 3 / 3 | 3 / 3 / 1 | in a 15 s hold 3 of 748 never settle |
| A. gain 0.1, the 4800-env run | 3 / 1 / 0 | 0 / 0 / 0 | 1 / 3 / 3 | 2 / 3 / 0 | the control for B-D |
| B. gain 0.05 | 3 / 1 / 1 | 0 / 0 / 0 | 1 / 0 / 2 | 2 / 1 / 0 | soft corner rows still rock; 206 sits about 1.5x under its threshold |
| C. a rate term, Kd 0.2 s | 4 / 1 / 1 | 0 / 0 / 0 | 0 / 0 / 3 | 2 / 2 / 0 | the servo works 30x harder; low-damping corner rows dip 0.28-0.64 in into the table, and one falls; needs the gyro |
| D. Kp 0.5 + Kd 0.2 s | 3 / 1 / 1 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | the largest margin (2x), with C's costs |
| E. gain 0.05 + Kp 0.5 | 3 / 1 / 1 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | one new term; a 1.6x margin on the softest robot (206) |

**The falls don't separate the options.** A0 and A, the same teacher, differ by two falls. Against A, B and D have one
more fall (seed 4244), and so does E in the same run (the trace's report); C has two more. Against A0, E has one fewer:
4242/32, the robot that rocked. An earlier version of this table set B-D against A0, which read as one fewer fall. What
the options change is the swing and corner-row columns.

**Nick's choice (12-21): E, "Apply the fix".** `TEACHER["cl_gain"]` goes to 0.05, and a new `cl_kp` of 0.5 adds
`-0.5 e` to each leg's height target. `e` is the leg's hip-pivot tilt-induced height with the six legs' mean removed,
the same `e` the integral uses. The term is clamped to +-40 mm on its own, so with the integral's own +-40 mm the tilt
loop can move a leg up to 80 mm. It is on under the integral's conditions: the belly lifted and the leg touched down. It
is computed at every 50 Hz step from the current tilt, not only at the 0.109 s goal tick, and the same value goes into
the now and next-tick heights. That is how the trace tested it. It lives in `TeacherRule` (`duty_servo.py`), so
`heights()` carries it to both servos; the trace had put it in `check_rise.py`. The `sn3` rule keeps 0.3 and no
proportional term, and `pilot_rise.py` passes `cl_kp=0`, so their past runs reproduce. `check_rise.py --cl-gain 0.1
--cl-kp 0` runs the teacher as it was before the fix: on rigid seed 4244 it reproduces the gain 0.1 control below in
every field of all 904 rows (`--cl-gain` alone kept the new term until the second look found it).

**The acceptance check matched.** With the new defaults the PR's own three-seed runs reproduce the trace's option-E
runs (`X_s4242/3/4`, made with the patch's per-slot switches) row for row. Every field of every one of the 960 rows is
identical in each seed, the gates included.

| privileged, slop | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls (past 15 deg) | never lifted | corners passing all | swing over 5 deg |
|---|---|---|---|---|---|---|---|---|
| **seed 4242, the fix** | 98.4 % | 249 / 256 | 0 / 249 | 0 | 3 (0) | 7 | 174 / 174 | 0 |
| seed 4242, gain 0.1 | 98.4 % | 249 / 256 | 1 / 249 | 1 | 4 (1) | 7 | 174 / 174 | 1 |
| **seed 4243, the fix** | 98.8 % | 248 / 256 | 0 / 248 | 0 | 1 (0) | 8 | 174 / 174 | 0 |
| seed 4243, gain 0.1 | 98.8 % | 248 / 256 | 0 / 248 | 0 | 1 (0) | 8 | 174 / 174 | 4 |
| **seed 4244, the fix** | 100 % | 251 / 256 | 0 / 251 | 1 | 1 (0) | 5 | 174 / 174 | 0 |
| seed 4244, gain 0.1 | 100 % | 251 / 256 | 1 / 251 | 1 | 1 (0) | 5 | 174 / 174 | 3 |
| **the three, the fix** | | 748 / 768 | 0 / 748 | 1 | **5 (0)** | 20 | | 0 |
| the three, gain 0.1 | | 748 / 768 | 2 / 748 | 2 | 6 (1) | 20 | | 8 |
| Nick's bar | at least 90 % each | | at most 9 each | | at most 9 **(0)** | | | |

"Swing over 5 deg" here is `duty0_lean.py`'s measure: pitch over 5 degrees peak to peak in any 4 s window, from 2 s
after lift-off to power-off.

- **The bar holds on the fix.** `check_gates.py`'s own verdicts: its 2 % G3 passes in every seed. Its G4 fails in every
  seed, because it allows no fall.
- **The falls are Part D's, without env 32:** seed 4242's envs 44 and 129 and seed 4243's env 151 creep on one side at
  duty 0; seed 4242's env 226 and seed 4244's env 62 never lift off. Env 32's worst tilt goes from 16.3 to 1.0
  degrees.
- **The largest tilt of a random robot** is 8.3 / 9.6 / 13.7 degrees. The 13.7 is seed 4244's env 163, which never
  lifts and leans on the table, the same at 0.1.

**A 15 s powered hold** (`results/pr2_hold15.json`): the same three seeds with `check_rise.py`'s hold at 15 s in place of
5 s. Classes as the trace's report defines them, counted the same way on the trace's own 0.1 runs:

| over the 15 s hold, 748 lifted random robots | the fix | gain 0.1 |
|---|---|---|
| never settle (still growing, or a steady swing) | **0** | 3 (4242/32, 4243/206, 4244/18) |
| pass 15 degrees while powered | **0** | 1 (4242/32) |
| end leaning on a table corner | 1 (4242/166) | 1 (4242/166) |
| swing over 5 degrees | 0 | 7 |
| soft-band corner rows swinging over 5 degrees or leaning, of 12 | 0 | 8 |
| G4 falls, all 2,880 envs | 5 | 6 |

4242/166 lifts off only at 29 s and then leans on a corner, in either teacher: a lift failure, not a rock. Three
robots grow to a 2.2-2.4 degree swing and settle.

**Rigid, privileged**, now on all three seeds (the trace ran seed 4242 only):

| rigid, privileged | G2 | G3 robots | not six-loaded | G4 falls | corners passing all |
|---|---|---|---|---|---|
| seed 4242, the fix | 100 % | 5 / 256 | 6 | 0 | 160 / 160 |
| seed 4243, the fix | 100 % | 3 / 256 | 1 | 0 | 160 / 160 |
| **seed 4244, the fix** | 100 % | **12 / 256** | 7 | 0 | 160 / 160 |
| seed 4242, gain 0.1 | 100 % | 5 / 256 | 6 | 0 | 160 / 160 |
| seed 4243, gain 0.1 | 100 % | 2 / 256 | 2 | 0 | 160 / 160 |
| seed 4244, gain 0.1 | 100 % | 9 / 256 | 6 | 0 | 159 / 160 |

The gain 0.1 rows are a control: this branch's code before the fix (`548f438a`), the same seeds and rows
(`results/pr2_check_E_rigid_priv_gain0p1_s*.json`). An earlier version of this table compared with Part A, which ran
before Part B's band changes.

**Seed 4244 misses the rigid G3 bar (at most 9 of 256) with 12**, against 9 at 0.1, already at the bar. Eleven of the
twelve leave a middle leg unloaded, and six of the twelve stay unloaded under 1 s (0.54-0.98 s). Against the control the
fix keeps every robot that missed at 0.1 and adds four: 4243/206 (unloaded 2.48 s) and 4244/11, 112 and 212 (0.54, 1.46
and 1.78 s). No rigid robot falls either way. Rigid legs are stiffer than any drawn robot, and with the fix no drawn
robot misses G3, the stiffest band (16-25 kN/m) included. The trace's 4800-env run at seed 4242 gave 7 at 0.1 and 6 on
the fix. Nothing was changed for it.

**Posture + floors, seed 4242** (it gets the proportional term too; the trace didn't run it): G2 79.3 % (79.7 % at 0.1), G3 55 of 203 lifted robots (63),
not six-loaded 66 (96), 22 falls with 2 past 15 degrees (29 and 4), 53 never lifted (53), corners 172 of 174 (169). It
still misses G3 on a quarter of its lifted robots.

**Not re-run:** the load loop and the drawn duty-0 robots (`slop_load_loop.py`, Part C). They drive fixed duty and
never import the teacher, so the fix doesn't touch them.

**Not verified:**
- **The real robot.** Nothing here ran on hardware. Whether real soft legs rock under this teacher depends on the real
  damping and play, which the bands only bracket.
- **The proportional term at the goal tick only.** It was tested only as built, at every 50 Hz step.
- **The margin.** The softest robot traced (4243/206) settles up to a gain of 0.08 with the proportional term, against
  the 0.05 used: 1.6x. The trace's model says the margin falls with lag, so P6c's network, with its own lag and a noisy
  tilt, may use it up (inferred).
- Whether the fix or the seed gives seed 4244's 12 rigid G3 misses.
- Posture + floors on one seed.

### The pre-lift cap

Run on the second version (lash +-1 mm), seed 4242; not repeated on the third. All 7 robots that never lift there sit at
the 50 mm cap. The same run with `--pre-lift-cap off`:

| run | G2 | G2 and lifted | G3 robots of lifted | G4 falls | never lifted | corners passing all |
|---|---|---|---|---|---|---|
| cap on | 98.4 % | 249 / 256 | 0 / 249 | 3 | 7 | 174 / 174 |
| cap off | 100 % | 251 / 256 | 0 / 251 | 4 | 5 | 173 / 174 |

**By PR 1's rule, off wins:** fewer robots never lift, and its falls are worse by one, which the rule allows. **Nick
keeps it on** (12-20 and again 12-21, knowing this).

### What the gates don't see: the lean at duty 0

`results/pr2_duty0_lean.json`. At the end of the powered hold 95 % of lifted robots are within 0.1 degrees of level; the
few that rock aren't. After 3-13 s at duty 0:

| privileged | lean added, p50 / p95 / max | over 4 degrees | still leaning faster than 0.3 deg/s at the end |
|---|---|---|---|
| rigid | 0.0 / 0.2 / 0.4 deg | 0 of 256 | 0 |
| slop, Part A | 0.1 / 2.6 / 7.9 | 4 of 251 | 7 |
| slop, first version | 0.7 / 5.9 / 12.1 | 29 of 240 | 15 |
| slop, seed 4242, gain 0.1 | 0.6 / 5.1 / 8.3 | 22 of 249 | 8 |
| slop, seed 4243, gain 0.1 | 0.7 / 4.4 / 8.7 | 16 of 248 | 12 |
| slop, seed 4244, gain 0.1 | 0.7 / 4.0 / 10.6 | 13 of 251 | 8 |
| **slop, seed 4242, the fix** | 0.5 / 5.1 / 8.3 | **22 of 249** | 9 |
| **slop, seed 4243, the fix** | 0.7 / 4.5 / 8.7 | **19 of 248** | 13 |
| **slop, seed 4244, the fix** | 0.7 / 3.9 / 10.5 | **12 of 251** | 5 |

| three seeds, over 4 degrees by stiffness (kN/m) | 2.3-4 | 4-6 | 6-9 | 9-25 |
|---|---|---|---|---|
| the fix | 20 of 80 | 25 of 215 | 7 of 210 | 1 of 243 |
| gain 0.1 | 18 of 80 | 25 of 215 | 7 of 210 | 1 of 243 |

| three seeds, over 4 degrees by knee / hip ratio | 1/3-0.6 | 0.6-1 | 1-1.7 | 1.7-3 |
|---|---|---|---|---|
| the fix | 19 of 211 | 21 of 179 | 9 of 167 | 4 of 191 |
| gain 0.1 | 19 of 211 | 20 of 179 | 9 of 167 | 3 of 191 |

The teacher fix barely moves the lean: 53 of 748 lean over 4 degrees on the fix, 51 at 0.1. The lean is the hips'
creep at duty 0, after the teacher has stopped.

It follows how unevenly the hips creep: the rods' creep differs by 20-22 mm at the median in robots leaning over 4
degrees and 3-4 mm in those under 1. Soft legs and soft knees make it worse. The lower hold (centre 375 N, was 600) is
the likely reason there is more of it than in Part A; no run separates it from the softer legs.

### Checks

- **Same-seed hashes**, unchanged by this PR, 15 arrays each: 300 steps `0dfcff5c5f566837`, 500 steps
  `0d492c58fd3379f5`, duty mode 150 steps `7c091493150093f6`. Re-run on the
  teacher fix: all 45 arrays identical.
- **sn3's tag check**, seeds 11, 12, 13, against P6a1 PR 2's references: every array and every result identical; the 9
  fields that differ are folder paths. Run on the second version; of the library code, only `duty_actuator.py`'s labels
  have changed since, and the teacher fix. sn3's scripts keep their own tilt integral and don't use `TeacherRule`.
- **Unit suite**, on the fix: 8837 passed, 219 skipped, 3 failed: the two task4 tests and the rod-speed test that need
  recorded data missing here. The battery test needs tkinter and was left out.
- **The teacher fix's test:** the teacher test is extended, about one check each. The default is 0.05 with a
  proportional term of 0.5. A tilt gives opposing heights, clamped at 40 mm, at every step, and none on a leg not yet
  touched down or a robot not lifted. The `sn3` rule keeps 0.3 and no proportional term.
- **The fix's acceptance check:** the three seeds reproduce the rock trace's option-E runs field for field (Part E).
- **Tests:** the plan's one, extended (`test_ranges_are_honoured`: common and per-leg draws, the ratio's and the wider
  lash's included). Also extended: the pins' draws, the hold's share, the knob spellings and the gain's pinned line,
  because each pinned the old behaviour. The pins test's `hip_plate` case is dropped, as planned.
- **The load loop's readout** was checked by running its scoring functions on the saved traces: the old code reproduces
  the old verdicts exactly.
- **`pilot_rise.py`** passes the tilt gain 0.3 and no proportional term, as its recorded runs used. It takes the rule's
  default, so this PR had changed it.
- **One seed** for the load loop, the drawn robots and posture + floors.

### Hand-offs

- **P6c:** hold with power, and don't count on resting at duty 0. Record the tilt at duty 0 as well as G4's corners: the
  gates miss a slow lean. Posture + floors is no reference for a stand on these bands. From the rock trace (its section
  6):
  - **Train from a teacher that doesn't rock.** This one doesn't on these three seeds: none of 748 lifted robots
    swings over 5 degrees, in a 5 s or a 15 s hold. At 0.1 about 1 robot in 250, and 8 of the 12 soft-band corner rows,
    gave rocking demonstrations, some of them leaning on a table corner with the tilt loop off.
  - **Tilt control starts only once all four belly corners clear.** Robots lift off leaning 3-7 degrees, the first
    correction overshoots, and a robot that puts a corner back on the table loses tilt control for good. The network
    will see that regime, and the teacher's labels there are weak. Starting the tilt loop once the legs carry the
    weight is untested.
  - **Measure swing and "a corner back on the table after lift-off" directly**, in a 15 s hold, on the soft band edge
    (2.3 kN/m) and on clones of 4242/32, 4243/206 and 4244/18. The 15 degree bar and G4 miss most of it, because the
    table stops the tilt, and one run's count moves by a robot or two with the landing.
  - **The proportional term needs only the body's tilt**, which the contract gives the network as IMU roll and pitch.
    The network's own lag and its noisy tilt eat into the 1.6x margin (inferred); check the robots above if it adds a
    tick or two of delay.
- **PR 4:** the SLA08 hold and creep are unmeasured, and they decide the lean and the 9 % that tip. Any log of the robot
  resting at duty 0 tests them, and whether the hips give way alike or one by one. Test the sag (1.00 / 2.11 / 3.74 in)
  against the pooled 1.5 in. `band_table.py`'s scenario rows for table pitch and floor clearance still describe the rise
  before PR 1.

### Backing data

`results/pr2_campaign.json` (all the rise runs, by stiffness too; `E_` is the teacher fix, `E_hold15_` its 15 s hold,
`D_` the current bands at 0.1, `lash1_` the second version, `first_bands_` the first) and
`results/pr2_check_{A,D,E}_*.json` (per robot; rounded to five digits, without `phases`, `contract_truth`, `read_err_mm`
and `hover_d_counts`). `results/pr2_hold15.json` holds the 15 s hold's classes and the robots that aren't quiet, on the
fix and on the trace's 0.1 runs. The rock trace: `rock_trace_report.md`, `results/rock_trace_check_rise.patch` and
`results/rock_trace_per_robot.json`; its traces are not kept. The earlier versions' rises are there as summaries
only; their per-robot files are in this branch's history at `50e3cc68` and `f96b0f23`. In `pr2_load_loop.json` the
corners at zeta 0.03 and the drawn robots are the re-run; the maps and the corners at zeta 0.3 are the second version's
traces scored with the current readout (they set lash themselves, so its draw doesn't touch them). Scripts:
`summarize.py`, `band_stats.py`, `soft_corner.py`, `duty0_lean.py`. The `trace.npz` files are not kept. `check_rise.py`
traces only 32 random robots; the lean needs all of them, so these runs used a copy with that one line widened, which
changes no result. Part E's copy also traces the lowest belly corner (`gap_min`, as the trace's patch does) for the
"on a table corner" class, which changes no result, and its 15 s hold sets `T_END_S` to 15.

## PR 4: G1 and the band table

Branch `p6b-g1-bands` from main @ `351fa8e2`. Files: `tools/duty_replay.py` (the `--g1` mode) and its test;
`crab_hex_forward_task/mdp/duty_actuator.py` (`read_scale`, the YH8's `i_idle` top); `scripts/g1_inputs.py`,
`g1_seeds.py`, `g1_checks.py` and `g1_sag.py` here, with their outputs under `results/g1/`;
`2026-12-18_p6a2_servos_check/scripts/band_table.py` and its output, `results/bands_final.md` here; `pilot_rise.py`'s
current cap (#56's N2).

- **G1 on the final bands: 53 of 54 judged rows inside, 1 known exception, none outside. Six more rows, the yaw's, are
  shown and not judged (Nick 12-22).** 256 robots drawn by the training sampler, verdict seed 4242; 20 log entries, 27
  SLA08 rows, 27 YH8 and 6 yaw.
  - **One of the 53 is a close pass: the YH8's Y12b + pulse current reading.** 732 mA against p95 752 at the verdict
    seed (pct 93.0). With 256 robots it lands outside at 11 of 40 other seeds, from sampling alone; in one draw of
    20,000 it is inside (pct 93.2, p95 757 mA). No other judged row lands outside at any of the 40. They were run after
    the verdict; nothing was widened for them (`results/g1/g1_other_seeds.txt`).
- **The sim's motor-current reading is corrected** (Nick 12-22, "yes, correct it in PR 4"): a drawn robot now reads its
  true current within 12 %, where it read 1 to 3 times it. This reverses his 12-20 call to keep 1-3.
- **The YH8's idle current now goes up to 0.9 A**, was 0.6 A: the bench knee ran unloaded at 0.61-0.73 A, and with the
  reading corrected all seven of its current rows fall outside at 0.6 A.
- **The yaw's idle current is back at main's 0.15-1.0 A.** Its true current limit in the 12-17 pulses isn't known, so
  G1 can't be given the right input and its rows don't count either way ("The yaw: shown, not judged", below).
- **The known exception is run 14's + leg at VREF 200 mV** (188.2 counts/s; Nick 12-21). It now lands inside (pct 13.7),
  and stays an exception: it's inside only because 13 % of drawn knees can't move at a 0.66 A limit and count as 0
  counts/s. The stroke ran at its current limit (659 mA peak against 0.66 A nominal; P3a's results: "At 200 mV the
  current limit slowed it"), the law has no current-limited speed, and training draws knee VREFs from 1000 to 3000 mV.
- **The gate can fail, but not on main's bands.** Main's bands also put 53 of the 54 inside: their reading was drawn so
  wide (1-3 times) that the logs' currents fell inside it. The provisional bands have one row outside, and the
  corrected reading with the YH8's idle top left at 0.6 A has seven.
- **Counts are read whole, as the board counts them** (the review of #67): G1 first read the model's travel as a
  fraction from exactly 0.0. PS2's current also kept 10 STATUS readings twice (902.2 mA from 110 readings, was 903.3
  from 120).
- **The knee's widening was tried and undone** (Nick 12-21, "undo the knee, keep the yaw"). This branch first widened
  the YH8's speed band's low end to 34 mm/s for the exception's row; that held at the verdict seed but put the normal
  fast strokes outside at other seeds ("The knee widening, undone", below).
- **The logs are the desk reconstructions, not the run logs.** P3a's run-log folders `000007` and `000008` are on the
  bench Orin only (plan step 0 hasn't run). The P3a rows come from the sitting's printed extracts (20 Hz, 4 Hz, 2 Hz
  traces, the stroke tool's summaries or end counts); the 12-17 yaw pulses and P1's 12-14 G4 capture are real candumps.
- **The legs' give passes:** the pooled 1.5 in per leg sits at p20.2 of the slop bands' standing sag (p5 / p50 / p95
  1.00 / 2.11 / 3.74 in).
- **P6c's baseline on these bands meets Nick's bar.** The privileged slop rise is where it was: 5 falls over seeds
  4242-4244 (9 allowed), none past 15 degrees, G2 98.4-100 %, G3 0 of 256. Seed 4245, a repeat, reads the same as its
  first run. The other rises moved by a few robots.
- **The default same-seed hashes are main's.** The duty mode's moved, from the YH8's idle top alone ("Checks").

### The corrected current reading (Nick 12-22)

| band | main | now | why |
|---|---|---|---|
| `read_scale`, every motor | 2.0 (1.0-3.0) | 1.0 (0.88-1.12) | the reading can't be 2-3 times the limit; the width is the driver's mirror error |
| the YH8's `i_idle` | 0.3 A (0.15-0.6) | 0.3 A (0.15-0.9) | the bench YH8 ran unloaded at 0.61-0.73 A |
| the yaw's `i_idle` | 0.5 A (0.15-1.0) | the same | PR 4's 0.10 A low end is undone |

- **Why the old scale was wrong.** The DRV8262's limiter compares VREF with the voltage on its IPROPI pin, and the
  board's ADC reads that same pin (TI's datasheet, 6.5.2; `board_pins_stm32.c`, `stm32_read_current_ma`). An error in
  the mirror or the resistor moves the limit and the reading together, so it can't make a motor read 2-3 times its
  limit. The 1-3 band came from one log, the 12-17 yaw's, whose true limit isn't known.
- **The width** is the datasheet's current-mirror error: +-12 % at 10-20 % of the driver's rated current, +-7 % at
  20-40 %, +-4 % above that, and nothing stated below 10 %.
- **Two logs back it; it wasn't fitted to them.** At 500 mV (1.65 A nominal) the stalled SLA08 read 1.57-1.75 A. At 200
  mV (0.66 A nominal) the YH8 peaked at 0.659 and 0.874 A. The second peak is 32 % over, more than the band allows, at a
  current where the datasheet states no error; it's still far from 2-3 times.
- **What the model still leaves out.** On the board an error in the mirror moves the limit too, so a motor at its limit
  always reads the nominal limit. The sim draws the two apart, so a robot at its limit reads within 12 % of it.
- **What the network sees.** Its current input is the reading over the robot's own stall reading, for the hips and the
  knees (`contract_obs.py`); the yaw's current isn't an input. 20,000 robots at the current limits training draws
  (`g1_checks.txt`, B):

| | hips, before | hips, now | knees, before | knees, now | yaws, before | yaws, now |
|---|---|---|---|---|---|---|
| robots whose reading passes the ADC's top, 10.885 A, at their limit | 99.0 % | 0.9 % | 70.2 % | 0 % | 83.4 % | 0 % |
| robots whose input reads full early because of it | 89.4 % | 0.2 % | 69.7 % | 0 % | - | - |
| the share of the true limit where the input reads full (median) | 56 % | 100 % | 84 % | 100 % | - | - |

### G1: how it runs (`tools/duty_replay.py --g1`)

- **The robots:** `DutyActuator.redraw` draws 256 robots (seed 4242) exactly as training does: every band, the
  likely-range f_hold, the creep switch and the 9.9 A current cap. G1 takes one joint's column: the SLA08 as a hip,
  the YH8 as a knee, the Z5D120 as a yaw. The env's own draws (duty cap, command delay) don't apply: a log's SET_DUTY
  is already what the board received.
- **The current limit** is 3.3 mA/mV times the log's VREF, as training sets it, capped at 9.9 A.
- **The statistics:**
  - a pulse's count change (magnitude, read 0.4 s after its last frame), mean current reading (STATUS times from
    0.1 s in to the last frame) and breakaway (the first logged count sample that moved; the model is read at the same
    sample times). Both count statistics read the model as the board counts, in whole numbers: floor(travel + phase),
    each robot's start phase uniform in [0, 1) from a seeded generator, because no log records it;
  - a stroke leg's mid-stroke speed (10-90 % of the logged travel; the stroke tool's own `speed_cps` where it printed
    one, otherwise the tool's rule on the trace) and running current (the logged readings while the count was within
    10-90 %; for the model, its mean reading between its own crossings).
  - Legs that ended at an end or a count are driven at their duty for 3 times their logged length, stopping once
    every robot is past 90 %. STOP-ended and stick legs replay the logged duty stream.
- **Pass:** the log's value inside [p5, p95]. Percentiles count ties as half; a row on a tie also shows the shares of
  robots strictly below and at or below the log. A robot that never moves has an infinite breakaway. The logs
  validate; nothing was fitted to them.
- **Known exceptions** come with the inputs (a leg's `known_exception`, set in `g1_inputs.py`): the row stays in the
  table with its reason and is never counted as a pass, inside or not. There is one.
- **Shown, not judged** (an entry's `not_judged` reason, also in the inputs): the rows are in the table with their
  values and percentiles, and the summary counts them apart, neither inside nor outside. The six yaw rows.
- **Band sets:** `final` is this branch's `duty_actuator.py`; `main` is main's (`351fa8e2`, PR 1-3's bands, sha256
  `912341c6…`); `provisional` is P6a2's at `896aabee` (sha256 `e41a016f…`); `yh8_idle_top_0p6A` is `final` with the
  YH8's idle top put back to 0.6 A, that one number changed. The last three ran from scratch copies, so the JSON names
  them by file name and sha256 only.

### The logs

`scripts/g1_inputs.py` builds `results/g1/g1_inputs.json` from every v0.3 log on the desktop, one entry per joint per
log, each with its source file's sha256 and kind:

| log | motor | VREF (mV) | what's on file | rows |
|---|---|---|---|---|
| 12-17 yaw pulses (node 2, M1) | Z5D120 | 100 | candump, every frame | 6 |
| P3a sitting 1, commissioning Y11b | SLA08 | 500 | the routine's 20 Hz trace | 6 |
| P3a sitting 1, commissioning Y12b, Y12 (- pulse) | YH8 | 500 | the routine's 20 Hz trace | 9 |
| runs 8, 9, 10, 13 (strokes) | YH8 | 1000 | the stroke tool's leg summaries | 6 |
| run 14 (seek, split by VREF) | YH8 | 200, 300 | the routine_end event's legs | 4 |
| run 7 (stroke, STOP) | YH8 | 1000 | the sitting's 2 Hz trace | 2 |
| runs 11, 12 and `000008`'s runs 1-3 (strokes) | SLA08 | 1000 | summaries; traces for 11 (4 Hz), 12 (about 3.3 Hz) and run 3 (20 Hz, its last 0.5 s) | 12 |
| stick jogs PS2, PS4 | SLA08 | 500 | printed run-log extracts | 5 |
| P1's G4 (12-14) | SLA08, YH8 | 1000 | candump, every frame | 4, 6 |

Left out, with the reason in the inputs file: Y12's + pulse (already at its end switch), Y11 (motor power off), run
13's - leg (never left its start), PS3 (the printed pot list stops before the rod moved), the R1-R3 jogs (on the pot's
0 rail), P1's M3 (no motor), the other 12-17 and P1r captures (no nonzero duty), P3a sitting 2 and P3b (no logs here),
and the run logs themselves (on the Orin). Count scales: the YH8's 10.58 counts/mm (Y22), the SLA08's 2.96 counts/mm
(unverified), the yaw's 981 counts a turn.

### The verdict

`results/g1/g1_verdict.md` (and `.json`): every row, the four band sets side by side. In short, on the final bands:

| motor | statistic | logs | percentiles |
|---|---|---|---|
| SLA08 | mid-stroke speed, duty 0.5 at 1000 mV | 162-194 counts/s | 19-60 |
| SLA08 | mid-stroke speed, stick (~0.3 at 1000 mV; 0.27 at 500 mV) | 96-98; 87 | 47-54; 57-58 |
| SLA08 | running reading | 0.90-1.25 A | 49-72 |
| SLA08 | commissioning pulses: counts, reading, breakaway | 15 / 23; 1.17-1.42 A; 0.24 / 0.30 s | 10 / 31; 57-75; 58 / 79 |
| SLA08 | PS4's breakaway | 0.133 s | 14 |
| YH8 | mid-stroke speed at 1000 mV, duty 0.3 (runs 7-10) | 132-152 counts/s | 52-88 |
| YH8 | mid-stroke speed at duty 0.5: run 13 (1000 mV); run 14 at 300 mV | 261; 261-262 | 89; 90 |
| YH8 | mid-stroke speed, P1's stick | 123-139 | 57-75 |
| YH8 | run 14 at 200 mV: - leg; + leg | 220; 188 | 31; **14, the known exception** |
| YH8 | readings, strokes and pulses | 0.61-0.73 A | 83-93 |
| YH8 | commissioning pulses: counts, breakaway | 52-54; 0.08-0.10 s | 59-69; 23-41 |
| yaw, not judged | pulses at 100 mV: counts, reading, breakaway | 8 / 10; 0.75-0.84 A; 0.138 / 0.116 s | 91 / 91; 100 (outside); 3.5 / 1.4 (outside) |

Side by side, the 54 judged rows:

| band set | verdict | outside, apart from the exception |
|---|---|---|
| final | 53 inside, 1 known exception | none |
| main (PRs 1-3) | 53 inside, 1 known exception | none |
| provisional | 52 inside, 1 known exception, 1 outside | the SLA08's commissioning - pulse (15 counts, p5 19, pct 4.3; PR 3's hip `t_brk` band brought it in) |
| final with the YH8's idle top at 0.6 A | 46 inside, 1 known exception, 7 outside | all seven YH8 current rows (0.61-0.73 A against p95 0.52-0.53 A) |

Run 7's row (pct 52) understates its speed: 132.1 counts/s is the tool's rule on 2 Hz samples, about 9 % under the
samples' own slope (144.6). With every robot read by that rule at those times it sits at pct 76.

What the table says beyond pass and fail:

- **It doesn't tell this PR's bands from main's.** With the yaw not judged, main's bands fail none of the 54. The
  correction rests on how the board senses current, not on G1.
- **The SLA08's readings are now mid-band** (pct 49-75; they sat at pct 9-24 with the old reading, twice the
  true current at its centre).
- **The YH8's readings sit high** (pct 83-93, the largest 2 points under p95): the bench knee idles near the top of its
  band. Its centre, 0.3 A, is the desk rig's figure and wasn't moved.
- **The YH8 also runs fast for its band** at the VREFs training draws: pct 84-90 on the strokes at 300 and 1000 mV, and
  within 3 points of p95 at some other ensemble seeds ("How robust").
- **At 200 mV a slow YH8 stroke can't fail low:** 13 % of drawn knees don't move there, so p5 is 0 on both of run 14's
  200 mV rows.
- **No log loads a joint.** G1 doesn't test the stall force, k_f, the hold or the creep; the SLA08's stall force stays
  provisional at 700-3000 N, and no log of the robot resting at duty 0 exists for the hold and creep (PR 2's
  hand-off stands).

### The yaw: shown, not judged

**G1 can't be given the right current limit for the 12-17 pulses.** At VREF 99.7 mV the limit is nominally 0.33 A, but
during the pulses the board read 693-988 mA and 622-898 mA (`robot-tests/2026-12-17-yaw-m1-first-power.md`, "Don't rely
on 3.3 mA/mV"), on the pin the limiter trips on. Either the limiter didn't hold 0.33 A, or the reading is off for
another reason. The cause isn't known, so "it moved, therefore it idles under 0.33 A" isn't established. What the true
limit was decides the row that was in question, the + pulse's breakaway (20,000 robots; `g1_checks.txt`, A2):

| true limit | robots at or before the log, `i_idle` from 0.15 A | from 0.25 A (the provisional low end) |
|---|---|---|
| 0.329 A (nominal) | 5.0 % | - |
| 0.5 A | 19.6 % | - |
| 0.66 A | 34.7 % | 33.1 % |
| 0.84 A (about the reading) | 45.0 % | 44.6 % |
| 1.0 A | 47.9 % | 47.9 % |

- **At the nominal limit three of the six rows are outside:** both readings (0.84 and 0.75 A, over every drawn robot)
  and the + pulse's breakaway (0.1155 s against p5 0.1656 s).
- **The counts' pct 91 is not agreement.** At the nominal limit 89 % of drawn yaws can't move and count as 0 travel.
  Those that can go 26 counts at the median (p5-p95 9-38) against the log's 8 and 10. That mismatch doesn't depend on
  the limit: the median is 26-27 counts at every limit above.
- **The pulses are far from training.** They ran at 99.7 mV; training draws the yaw's limit at 5.6-8.4 A (1700-2550 mV
  at the nominal scale).
- **PR 4 had widened the yaw's idle current to 0.10 A for that breakaway, and that is undone.** It was margin at the
  nominal limit (6.8-6.9 % of robots at or before the log, against 5.0-5.1 % at 0.15 A, where 5 % is the line), and at
  a true limit near the reading the row needs no widening.

### The knee widening, undone

The first version of this branch (`3b13b6b5`) also widened the YH8's `v_max` low end from 40 to 34 mm/s, for run 14's
200 mV + leg: 0.038, 0.036 and 0.035 m/s still left it outside at the verdict seed, 0.034 brought it in (pct 5.5).
At other ensemble seeds (that commit's `results/g1/g1_other_seeds.txt`) it squeezed: seed 4244 put four of the fast
strokes over p95 (runs 9 and 13, run 14 at 300 mV), seed 2 two (runs 9 and 10), and seed 3 the 200 mV leg back under
p5. The law moves at full share speed whenever the current limit is over the idle current, so it can't slow at a low
limit; widening the speed band slows every robot at every VREF instead. Nick, 12-21: "undo the knee, keep the yaw";
the row became the known exception. The YH8's speed band is main's again.

### How robust: other ensemble seeds

`results/g1/g1_other_seeds.txt` (`scripts/g1_seeds.py`), run after the verdict, which stays seed 4242's:

- **At seeds 1-40** (256 robots each) 52 of the 53 judged rows never land outside. The other, the YH8's Y12b + pulse
  reading, does at 11 (pct 90.6-96.1), so all 53 are inside at 29. In 20,000 robots it's inside at pct 93.2: a close
  pass, which a 256-robot draw misses about one time in four.
- **At 4243, 4244, 1, 2 and 3 in detail:** rows within 3 points of an edge are that reading (pct 92.6-94.9) and the
  YH8's fast strokes (pct 92.2-93.8). Both yaw readings are outside at all five, and the yaw's + breakaway at 4243.

### Other differences between the logs and G1's reading

Left as they are: none takes a judged row in or out at the verdict seed, each applied alone to its 256 robots
(`g1_checks.txt`, D).

| what G1 leaves out | rows | largest move in percentile |
|---|---|---|
| commissioning traces are stamped with the routine's 20 ms tick, not the frame's own time | 15 | 41 to 29 (Y12b's + breakaway) |
| the pot filter's lag, 7 ms | 7 | 58 to 55 (Y11b's - breakaway) |
| the stroke tool's speeds sit on 20 ms ticks holding the newest 50 ms frame | 18 | 27 to 29 (run 1's + leg) |
| robots that never move are scored by their stall reading (PS2, PS4; 11 of 256) | 2 | 49 to 51; 53 to 56 |
| command and frame latency, 2 ms (5 ms) | 16 | 41 to 40 (37) (Y12b's + breakaway) |

### The legs' give (`scripts/g1_sag.py`, `results/g1/g1_sag.json`)

The slop bands' standing sag (PR 2's `band_stats.py` model: each leg's spring past its lash carries a sixth of
128-159.3 kg, 20,000 robots, seed 4242): p5 / p50 / p95 **1.00 / 2.11 / 3.74 in** (springs alone 0.54 / 1.33 / 2.87).
The lowerings are `stand_drive`'s step 6 on the old board (each toe's pin height, then the height where the belly's
paper came free; a leg's give is its pin less that height), from the run JSONs in `~/krabby/sn3-data/bundle/raw/runs/`;
all ten match the sha256 prefixes the script holds. The tool aborted 1.5 in under the lowest pin, so a lowering that
reached that line reads at least what it shows.

| lowering | mean give per leg (in) | percentile | at the abort line | as an interval, +-0.5 in / +-1 in (percentiles) |
|---|---|---|---|---|
| 11-30 14:30 (run 8) | 1.83 | 35.6 | yes | 14-61 / 2-79 |
| 11-30 21:37 | 1.04 | 5.8 | no | 0-22 / 0-47 |
| 11-30 22:08 | 1.00 | 5.0 | no | 0-20 / 0-45 |
| 12-02 13:48 | 2.29 | 58.8 | yes | 34-78 / 13-90 |
| 12-02 17:14, 12-05 11:56, 12-05 12:18, 12-06 14:57, 12-07 09:50 | 1.50 each | 20.2 | yes | 5-45 / 0-68 |

Run 7 (11-30 14:04) is left out, as planned: its belly came free 0-0.5 in under its pins. **Pass: the pooled 1.5 in
(mean of the nine, 1.52 in) sits at p20.2, inside p5-p95.** Seven of the nine are at the abort line, so the true give
there may be larger; the two evening lowerings without it sit at the p5 edge, and their intervals reach well inside.

### The band table (`results/bands_final.md`)

`band_table.py` now writes the final table, 93 rows, from the code that draws each part. New columns: **stand-in?**
(45 rows: the centre or a bound rests on no label figure or measurement, by its source's own words or the script's
`STAND_IN` list: the SLA08's k_f, hold and likely hold, and the IMU rows P2b will replace) and **today**: where today's
robot sits, as a measurement or G1's percentile, or "not measured". The scenario rows now describe PR 1's rise: the
table pitch is -3.5 to 3.5 degrees (centre 2.6, sn3's), and the floor-clearance row is replaced by the ground under
the toes, the coarse layer's amplitude 0-45 mm by terrain row. Both read `check_rise.py`'s `SCENARIO` and its pilot
top, so they follow the check. P6a2's `results/bands_draft.md` is left as it was, the provisional table of record.

### P6c's baseline: the rise on the final bands (`check_rise.py`, K=4, `results/pr4_baseline.json`)

Rigid and slop, privileged and posture + floors, PR 2's teacher (the defaults: tilt gain 0.05, proportional 0.5),
cap on, from an exported tree at `b7e6104d`, one run at a time (`G_` in the file). 256 random robots and 704 (rigid
648) corner robots per run. G3 counts lifted robots; falls are G4's over every env, with those tipped past 15 degrees.
The last set (`F_`, at `a5b66971`) had the old current reading, the YH8's idle top at 0.6 A and the yaw's low end at
0.10 A.

| run | seed | G2 | G3 (of 256) | falls (past 15 deg) | never lifted | not six-loaded | the last set, same columns |
|---|---|---|---|---|---|---|---|
| slop, privileged | 4242 | 98.4 % | 0 | 3 (0) | 7 | 0 | the same |
| slop, privileged | 4243 | 98.8 % | 0 | 1 (0) | 8 | 0 | the same |
| slop, privileged | 4244 | 100 % | 0 | 1 (0) | 5 | 1 | the same |
| slop, privileged | 4245 | 98.8 % | 0 | 1 (0) | 6 | 0 | the same |
| rigid, privileged | 4242 | 100 % | 6 | 0 | 0 | 6 | 100 % / 5 / 0 / 0 / 6 |
| rigid, privileged | 4243 | 100 % | 4 | 0 | 0 | 1 | 100 % / 3 / 0 / 0 / 1 |
| rigid, privileged | 4244 | 100 % | 9 | 0 | 0 | 5 | 100 % / 12 / 0 / 0 / 7 |
| rigid, privileged | 4245 | 99.6 % | 6 | 0 | 1 | 9 | 99.6 % / 5 / 0 / 1 / 9 |
| slop, posture + floors | 4242 | 79.3 % | 51 | 21 (4) | 54 | 67 | 79.3 % / 55 / 22 (2) / 53 / 66 |
| slop, posture + floors | 4243 | 80.9 % | 56 | 19 (3) | 54 | 76 | 80.5 % / 47 / 18 (1) / 55 / 78 |
| slop, posture + floors | 4244 | 81.2 % | 52 | 18 (0) | 52 | 72 | 81.2 % / 44 / 15 (1) / 52 / 68 |
| slop, posture + floors | 4245 | 80.5 % | 42 | 19 (2) | 52 | 77 | 80.9 % / 40 / 19 (3) / 51 / 70 |
| rigid, posture + floors | 4242 | 84.0 % | 111 | 2 (0) | 41 | 88 | 84.8 % / 120 / 3 (0) / 38 / 94 |
| rigid, posture + floors | 4243 | 84.0 % | 128 | 6 (0) | 40 | 103 | 84.8 % / 129 / 6 (0) / 39 / 102 |
| rigid, posture + floors | 4244 | 85.5 % | 125 | 1 (0) | 37 | 107 | 86.3 % / 122 / 2 (0) / 35 / 93 |
| rigid, posture + floors | 4245 | 88.3 % | 129 | 4 (0) | 29 | 98 | 89.1 % / 138 / 5 (0) / 28 / 105 |

- **Nick's bar holds on 4242-4244:** the privileged slop rise has 5 falls of the 9 allowed over the three seeds, none
  past 15 degrees (the worst tilt 13.6 degrees), G2 98.4-100 % and G3 0 of 256 on each.
- **Seed 4245 meets the reading fixed before its first run** (for the privileged slop rise: G2 at least 90 %, G3 at
  most 9 of 256, no robot past 15 degrees, more than 3 falls flagged): G2 98.8 %, G3 0, worst tilt 9.9 degrees, 1 fall.
  It's a repeat now: it had been run once, on `a5b66971`, and wasn't used to choose PR 2's fix.
- **What moved it.** The teacher doesn't use the current reading, and the yaw's idle current didn't reach the rise
  before (the last set matched PR 2's runs, which had 0.15 A), so the changes come from the YH8's idle top. The
  privileged rises keep their counts to within 3 robots of 256. Posture + floors moves by up to 9 robots in G3, 3
  falls and 2 more robots past 15 degrees in a run, both ways across the seeds.
- PR 2's hand-off stands: posture + floors is no reference for a stand on these bands.

### Hand-offs

- **P6c:**
  - Train on these bands: `duty_actuator.py` at this PR's head and PR 2's `SLOP_ENV`, as `results/bands_final.md`
    lists them.
  - **The terrain draw:** SH's field generator's flat columns plus the coarse layer (`KRABBY_FIELD_COARSE`, knots 1 m
    apart), 5 mm a terrain row up to 45 mm at row 9, the robot on a flat column within 2.9 m of the tile centre.
  - **The table rule:** the top at the mean terrain under the six toes plus 22.5-24 in, pitch -3.5 to 3.5 degrees,
    roll -1 to 1; a 2-4 in rise at 5 mm/s, a 5 s hold, then duty 0. Score with `check_gates.py`, G4 from the start
    (PR 1's hand-off: record `corner_gap_start_in` and `corner_gap_min_per_corner_in`).
  - **The baseline above is P6c's reference.**
  - **The network's current input now spans the motor's whole range** ("The corrected current reading").
  - PR 1's and PR 2's hand-offs stand: hold with power, set the G3 bar knowingly, record the tilt at duty 0, and the
    rocking checks.
  - **The knee's speed doesn't fall with its current limit in the sim.** A knee at a VREF under 1000 mV is outside
    what G1 supports (run 14 at 200 mV).
- **P3b:**
  - **The knee VREF the stance needs: 3000 mV**, the board's top (PR 3's sweep), against the 500-1000 mV on record.
    Whether the YH8 takes 9.9 A nominal at its 10 % duty cycle is P3b's to check.
  - **Log the knee's no-load speed at the VREF it sets**, and at 1000 mV, as run 14 did at 200 and 300 mV. At duty
    0.5 the YH8 ran 188-220 counts/s at 200 mV and 261 at 300 and 1000 mV. If it also slows at a stance VREF, the law
    needs a current-limited speed: G1's known exception is the same gap.
  - P3b's logs join G1: add them to `g1_inputs.py` and re-run `duty_replay.py --g1`.
- **P3d: the yaw.**
  - **The sign.** On 12-17 the yaw's count ran against its duty (node 2, M1). G1 compares magnitudes; the sign needs
    fixing at commissioning (count or motor direction) before any yaw loop closes on it.
  - **The current limit.** Compare the yaw's current reading with the VREF limit at 100 mV and at a higher VREF: on
    12-17 it read 0.62-0.99 A against a nominal 0.33 A, cause unknown.
  - **The speed.** Log the yaw's no-load speed at a VREF training uses (a 5.6-8.4 A limit, 1700-2550 mV nominal). The
    12-17 pulses went 8 and 10 counts where the median drawn yaw that can move goes 26. The band's 0.5 A idle centre
    is left for Nick. With the true limit known, the 12-17 pulses can be judged again.

### Checks

- **Same-seed hashes** at `b7e6104d` (the three band changes; an exported tree, every module loaded from it, no
  shared-checkout file), the observation array's:
  - 300 steps `0dfcff5c5f566837` and 500 steps (episode 4 s) `0d492c58fd3379f5`: main's.
  - **Duty mode, 150 steps: `742d02275365e2c4`, was `7c091493150093f6`.** The YH8's idle top alone moves it: a run with
    only that changed gives the new hash, and one with only the reading changed gives the old one, all 15 arrays
    identical. A higher idle current leaves a loaded knee less of its limit to push with. This run doesn't arm the
    network's sensor contract, so the reading isn't in its arrays. The rise runs do arm it.
  - On the way here: with the knee's speed widened (`3b13b6b5`) the duty hash was `71e7abeac9d9fc49`, and undoing that
    brought it back.
- **sn3's tag check** was not re-run: sn3's res0 runs the position path (`parkour_actions` builds the duty actuator
  only in duty mode), which the default-env hashes cover, and this PR changes no other library code.
- **Unit suite** (`tests/unit`, the CI command: `-n 2 --dist loadscope --timeout=60`; the battery test left out, it
  needs tkinter), in this worktree with main's `689324a3` merged in: 8683 passed, 219 skipped, 3 failed, the three known
  ones (the two task4 tests and the rod-speed test, recorded data missing). The merge took out 61 (it was 8744): main's
  test removals, #64-#68.
- **Tests:** one new (`test_g1_passes_a_log_the_bands_produce_and_fails_one_they_cannot`: G1 passes the law's own log
  and fails it with its counts tripled; a known exception is never a pass, inside or not; a log marked not judged counts
  neither way; a breakaway needs two whole counts). No existing test pinned the old scale or idle ends. The sag check
  and the band table are a script and a generated table: no tests. `test_duty_actuator.py` is main's.
- **The discarded baselines:** the runs on the widened knee (`3b13b6b5`) were stopped when the knee was undone; seven of
  the twelve had finished. None is used here.

### Not verified

- **The run logs.** G1 ran on the desk reconstructions; the P3a rows at 2-4 Hz and the stroke tool's summaries are
  coarser than the run logs' 20 Hz. Re-run G1 when `000007` / `000008` reach the desktop.
- **The count and current scales:** the SLA08's 2.96 counts/mm is unverified. The VREF limit's 3.3 mA/mV is the nominal
  figure; two bench logs agree with it at 0.66 and 1.65 A, and nothing on file checks it at the 3.3-9.9 A training
  draws.
- **The corrected reading in a policy that uses it.** The 16 rise runs arm the sensor contract, so the reading goes
  through the network's inputs in Isaac, but the teacher doesn't use it and no stop depends on it. What it does to a
  trained policy is P6c's to find.
- **The yaw's true current limit in the 12-17 pulses,** and so what its idle current is.
- **The verdict seed:** the verdict is at seed 4242. At other seeds one judged row, the current reading of the YH8's
  first Y12b pulse, lands outside about one time in four.
- **Loaded behaviour:** no log loads a joint (stall force, k_f, hold, creep).
- **The lowerings** are old-board runs read by tape, seven of nine censored at the abort line.

### Backing data

`results/g1/`: `g1_inputs.json` (`scripts/g1_inputs.py`), `g1_verdict.json` / `.md` (`tools/duty_replay.py --g1`, the
command in the file), `g1_other_seeds.txt` (`scripts/g1_seeds.py`), `g1_checks.txt` (`scripts/g1_checks.py`),
`g1_sag.json` (`scripts/g1_sag.py`).
`results/bands_final.md` (`band_table.py`). `results/pr4_baseline.json`: two sets of 16 runs, each from
`scripts/summarize.py` (`G_`, the final bands at `b7e6104d`; `F_`, before the current-reading correction at
`a5b66971`); per-robot `check.json` and `trace.npz` aren't in the repo.
