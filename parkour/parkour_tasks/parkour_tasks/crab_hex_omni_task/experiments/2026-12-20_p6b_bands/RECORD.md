# P6b: the provisional bands (2026-12-20)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6b-PLAN.md`. Each PR adds its own section.

## PR 1: the table rise on the pipeline's terrain

Branch `p6b-terrain-rise` from main @ `6d8c9b9b`. **Status: stopped at the done-when, for a decision (below).** The
rigid privileged rise passes G2 and G3 of lifted robots (7 of 256) but not G4: 5 falls, all of them the start pose's
belly corner below the table plane before the servo acts, on flat tiles.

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
could sit under the toes. 64 draws over levels 0-9 left 4-11 per level, so each two-level band also ran 64:

| levels | all: G2 | all: G4 falls | flat tiles: n / falls / G3 of lifted | block tiles: n / falls / G3 of lifted |
|---|---|---|---|---|
| 0-9 | 100 % | 2 | 36 / 0 / 0 | 28 / 2 / 3 |
| 0-1 | 100 % | 1 | 36 / 0 / 1 | 28 / 1 / 0 |
| 2-3 | 100 % | 2 | 36 / 0 / 1 | 28 / 2 / 2 |
| 4-5 | 100 % | 2 | 36 / 0 / 0 | 28 / 2 / 5 |
| 6-7 | 100 % | 3 | 36 / 0 / 0 | 28 / 3 / 4 |
| 8-9 | 100 % | 7 | 36 / 0 / 2 | 28 / 7 / 3 |

All 17 falls were on block tiles, every one a belly corner already 0.40-1.12 in below the table plane in the
rise's first 0.3 s (a toe propped on a bar, slab or pit edge rolls the 48 in belly on the 20.5 in table), worst
tilt 9.1°. No robot failed to lift off. The stop-and-ask fired (the rigid teacher fails G4 even at levels 0-1).

**Nick (12-20): "Keep blocks off".** The rise stands on the flat columns only; the no-pad knob was removed. The
top from the pilot's flat rows: **level 9, coarse 45 mm** (0 falls in 216 flat draws at every band, G3 4 of 216
lifted). No level was cut.

### The pre-lift cap (slop, privileged, K=4, seed 4242)

| run | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls | never lifted |
|---|---|---|---|---|---|---|
| cap on (0.05 m) | 98.4 % | 249 / 256 | 45 / 252 | 58 | 68 | 4 |
| cap off | 98.8 % | 249 / 256 | 45 / 252 | 59 | 68 | 4 |

**Not decided (flagged for Nick).** The rule keeps the run with fewer never-lifted robots; both have 4, so neither
clears it. On this ground the cap hardly binds: 4 robots never lift off either way, against 23 with the cap at #54.
Both runs are recorded; check_rise's default stays the cap on.

### Baselines beside #54 (K=4, seed 4242; `results/campaign.json`)

Each servo ran with the cap on and off; the rigid privileged runs are identical, the others differ by a robot or a
few. Cap on:

| run | G2 | G2 and lifted | G3 robots of lifted | not six-loaded | G4 falls | never lifted | corners passing all |
|---|---|---|---|---|---|---|---|
| **#54** slop, privileged | 93.0 % | 91.0 % | 0 / 233 | 1 | 2 | 23 | 175 / 176 |
| **#54** rigid, privileged | 100 % | 100 % | 8 / 256 | 0 | 0 | 0 | 162 / 162 |
| **#54** slop, posture + floors | 52.7 % | 82 / 256 | 45 / 84 | 190 | 123 | 172 | 173 / 176 |
| **#54** rigid, posture + floors | 96.9 % | 222 / 256 | 195 / 222 | 214 | 74 | 34 | 130 / 162 |
| slop, privileged | 98.4 % | 249 / 256 | 45 / 252 | 58 | 68 | 4 | 138 / 174 |
| rigid, privileged | 100 % | 256 / 256 | 7 / 256 | 5 | 5 | 0 | 159 / 160 |
| slop, posture + floors | 94.5 % | 158 / 256 | 134 / 162 | 178 | 290 | 94 | 40 / 174 |
| rigid, posture + floors | 97.7 % | 225 / 256 | 207 / 227 | 218 | 71 | 29 | 41 / 160 |

(#54's rows from `2026-12-18_p6a2_servos_check/results/teacher_rounds.json`, round 3; its not-six-loaded counts are
the share times 256. The corner count is 4 rows smaller per run here: the `clear_off_mm` band is gone.)

**The done-when is not met.** The rigid privileged rise passes G2 (100 %) and G3 of lifted robots (7 of 256, the
bar 9), but G4 has 5 falls (envs 68, 83, 103, 115, 226; levels 1, 4, 4, 9, 9): each a belly corner 0.50-0.76 in
below the table plane at 0-0.02 s, before the servo acts, tilt 3.5° at most, and each lifts off. The same start
trip the block tiles showed, rarer: on the ground a toe that reaches it first props that side, where #54's pads
were fitted to the hanging toes (#54's lowest start corner was -0.06 in over 256 draws; here -0.76 in, 9 under
-0.4 in). It happens at every level (1 fall at levels 0-3, 2 at 4-6, 2 at 7-9), so lowering the top does not clear
it. The pilot's 216 flat draws had none; 256 more did.

**Slop is far worse than at #54** (68 falls against 2, G3 45 of 252 lifted robots against 0, not six-loaded 58
against 1), though 4 never lift off against 23. 52 of the 68 falls start in the first 0.5 s and 23 tip past 15°.
Slop's toes hang up to 5.5 in lower, so on the ground the legs carry 4.3 of 6 shares of the weight at the start
(medians over the random draws; rigid here 1.2; #54 with its lifted pads: slop 0.2, rigid 2.4), and the belly rocks on the narrow table. Falls rise with the mean toe drop
(10 / 14 / 22 / 13 by quartile) but are there in the lowest quartile too. The bands' toe drop is wider per leg
than the construction supports (the construction check, PR 2's to change).

### For a decision

The start pose on real ground decides G4 here, for rigid and for slop. What would let PR 1 finish is Nick's to
choose; I picked none:
- G4 counts a belly corner only once it is lower than where it started (or after the first second): a gate change.
- A start whose toes all hang clear of the ground (table top at the highest terrain under a toe plus the hover,
  rather than the mean plus 22.5-24 in): breaks the table rule of the plan.
- Keep both and accept the start trips as the scene's (G4 as written fails).

### The hand-off to P6c

SH's rise uses the same terrain draw (the field generator's flat columns with the coarse layer, `KRABBY_FIELD_COARSE`)
and the same table rule (top at the mean terrain under the six toes plus 22.5-24 in, pitch -3.5° to 3.5°), once the
decision above settles the start.

### Checks

- Same-seed hashes with the coarse layer off: 300 steps `0dfcff5c5f566837`, 500 steps (episode 4 s)
  `0d492c58fd3379f5`, duty mode 150 steps `eea0b74c42c2720c`; all 15 arrays match the references.
- sn3's res0 check (P6a1, seeds 11, 12, 13): identical to main.
