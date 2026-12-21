# P6b: the provisional bands (2026-12-20)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6b-PLAN.md`. Each PR adds its own section.

## PR 1: the table rise on the pipeline's terrain

Branch `p6b-terrain-rise` from main @ `6d8c9b9b`. **Done-when met:** the rigid privileged rise passes G2 (100 %) and
G4 (0 falls, corners measured from the start), with G3 of lifted robots 7 of 256 (the bar 9). Nick's three decisions in
this PR (12-20): keep blocks off the rise's ground, measure G4's belly corners from the start, keep the pre-lift cap on.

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
never lifted 29 on and 23 off, G3 207 of 227 and 215 of 233, falls 49 and 50. **Nick (12-20): "Keep it on".** check_rise's default stays on; the off runs are in `results/campaign.json`.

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
  `0d492c58fd3379f5`, duty mode 150 steps `eea0b74c42c2720c`; all 15 arrays match the references.
- sn3's res0 check (P6a1, seeds 11, 12, 13): identical to main.
