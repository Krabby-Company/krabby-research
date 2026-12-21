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
"Decisions").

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
`test_the_yaw_band_holds_the_12_17_pulses_inside_its_draws`, the 0.48 s pulse as 25 frames at 50 Hz: p95 28 counts at
0.15 A, 19 at 0.2 A, 0 at 0.25 A). 0.15 A is for G1's 256 robots: from the table, the share of draws at or above the
log's counts is 10.4-10.7 % at 0.15 A and 7.6-7.8 % at 0.2 A, so the log lands above a 256-robot ensemble's p95
(12 or fewer of 256 at or above it) in about 3-4 % of ensembles at 0.2 A and under 0.1 % at 0.15 A (binomial; the
review's own run read 10.8 % and 7.2 %, about 7 % of ensembles at 0.2 A). The dead band was left alone. The count's sign (the log moved against the model's) is P3d's question. The one yaw
measurement says this motor idles under 0.33 A, below the band's 0.5 A centre; the centre is left for Nick.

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
    reading is taken through the same clip.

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

Under `scripts/` and `results/` here, `pr3_` files (the scratch scripts as run; paths made relative to the checkout):

- **The knee VREF sweep:** `results/pr3_knee_vref_pilot.json`, the pilot's own output (16 rows, per-phase knee loads
  and saturation). Its script was a scratch copy of `2026-12-18_p6a2_servos_check/scripts/pilot_rise.py` with only
  the knee's `I_lim` varied per case; it was deleted after the run and is not kept. Run at `c9bcb852`'s model code,
  before the current-limit cap, so the SLA08 hips' centre limit was 10 A (now 9.9 A); not re-run.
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
