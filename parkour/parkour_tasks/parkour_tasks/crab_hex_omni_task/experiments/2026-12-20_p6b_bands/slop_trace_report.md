# Why soft legs unload during the table rise on the pipeline's terrain (2026-12-21)

Diagnosis only; nothing in the repository changed. Code: PR #57's `044862e0`, exported to `tree/`.

## The cause

**The teacher's tilt integral is too fast for soft legs, and the robot rocks fore and aft.** The integral (`cl_gain` 0.3 per
0.109 s tick, sn3's number, `duty_servo.TEACHER`) levels the body once the belly is off the table. On soft legs it lags the
body, so it pushes the rocking up instead of damping it. The unloaded leg is a front or rear leg in the air at the end of a swing.
It is a fault in the teacher, not in the bands, the terrain or the leg.

**#54's pads hid it.** The sim's foot is a 6 cm square block. On a flat pad all six blocks stand flat and hold the robot still. On the
fine +-2 cm roughness they stand on points and edges, and the robot is free to rock about its toes.

## Evidence

1. **Misses are rocking.** In `base`, 119 of 512 robots miss G3 or six-loaded; 112 of them rock (pitch std over 1 deg in the
   hold's last 4.5 s, slow trend removed). Main period 2.1 s (p10-p90 1.7-2.7). G3's leg is FL 26, FR 22, RL 18, RR 12, ML 1,
   MR 0. 22 of the 24 tips past 15 deg rock too. The other 7 misses are one leg held short, as on rigid legs.
2. **It is the loop.** The integral lags pitch by 97 deg (median), as a pure integrator does. When duty goes to 0 the rocking dies out. Fitted free
   decay (110 robots): 2 zeta omega = 2.4 /s (p10-p90 1.7-3.9). The integral's rate is 0.3 / 0.109 = 2.75 /s; at 0.1 it is 0.92 /s.
   Rule of thumb: an integral faster than the body's decay rate feeds the rocking.
3. **Turning only the integral down stops it,** same robots, ground and bands: rocking 144 -> 0 (gain 0) and 144 -> 1 (gain 0.1).
4. **The ground part is the fine roughness.** Flat 2/511 and coarse only 7/511 are clean; fine only is 90/505, the same as both together.
5. **The foot's flat sole is the reason.** Flat ground with 2 cm ball toes instead of the square block gives 208/483, worse than the rough ground.
6. **Stiffness is the band that matters.** The spring knobs alone (kv, ratio, zeta) give 95/491 and 165 rocking. Without them,
   1 rocking. By the mean kv of the four corner legs, quartiles 2976-4550 / -5295 / -6068 / -8444 N/m rock 57 / 42 / 28 / 17 of 128.
   The corner legs matter because the toe rows are only +-0.41 m fore and aft, against +-1.05 m sideways.

## Ruled out

- **The floor reading.** `contact` gave the teacher each toe's true resting height (measured in `clgain0`: same robots and spots). The
  per-leg reading error fell from 0.19 to 0.08 in sd; misses stayed (76/505), 114 of the same 144 robots rocking. The 0.46 in is mostly
  common to all six toes, so it cancels. (`footprint`, the highest point under the foot instead of its centre, hardly improved the reading, 0.18 in, so it
  proves nothing by itself.)
- **Pre-load, the table rule and the start slopes.** `flat` keeps all three (start load 3.84 of 6) and is clean.
- **Toe drop, play, yaw backlash, knee home.** `kvonly` has none of them and still rocks. (Toe drop was already ruled out by the review's controls.)

## Options

1. **Recommended: slow the integral to 0.1 per tick before PR 2 changes any band.** One number in `duty_servo.TEACHER`, plus the
   test line that pins 0.3 (`test_p6a2_servos.py:339`). The `sn3` rule reads the same number, so keep 0.3 for it if its old runs must reproduce. G3 1/506, no tips past 15 deg, falls 36 -> 3
   of 688, and the body still levels (9 of 512 left tilted over 4 deg). Rigid legs: G3 7/512, 0 falls. It also holds on ball toes (5/483) and at PR 2's low
   damping, zeta 0.03-0.3 (6/508, 19 rocking). Cost: about 15 minutes of GPU to re-run #57's four baselines, plus the record.
2. **Keep 0.3 and add a term that opposes the tilt rate.** Levels faster, but it is new code to tune. Not tried.
3. **Turn the integral off.** Stops the rocking but leaves 105 of 512 robots tilted over 4 deg at the top.
4. **Do nothing.** The student would then learn from a teacher that rocks about a quarter of the soft robots. The misses come from the teacher's loop, so they are not honest leg behaviour.

## Runs

Rocking > 1 deg, not six-loaded, past 15 deg, never lifted and G2 are over the 512 random robots. "Falls" is every env, with G4 as in `044862e0` (being revised).

| run | G3 of lifted, robots 1-256 | 257-512 | both | not six-loaded | past 15° | never lifted | rocking > 1° | G2 | corner envs passing all | falls (044862e0 rule), all envs | tilt left at the top > 4° | start load |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 43/252 | 36/254 | 79/506 (15.6 %) | 112 | 24 | 6 | 144 | 509/512 | 154/176 | 36/688 | 76 | 3.95 |
| flat | 0/255 | 2/256 | 2/511 (0.4 %) | 2 | 0 | 1 | 7 | 512/512 | 176/176 | 3/688 | 2 | 3.84 |
| fine | 45/252 | 45/253 | 90/505 (17.8 %) | 127 | 26 | 7 | 161 | 510/512 | 156/176 | 36/688 | 86 | 3.94 |
| coarse | 2/255 | 5/256 | 7/511 (1.4 %) | 8 | 1 | 1 | 10 | 512/512 | 176/176 | 3/688 | 4 | 3.83 |
| clgain0 | 3/252 | 4/254 | 7/506 (1.4 %) | 8 | 4 | 6 | 0 | 511/512 | 176/176 | 7/688 | 105 | 3.95 |
| clgain0p1 | 1/252 | 0/254 | 1/506 (0.2 %) | 2 | 0 | 6 | 1 | 511/512 | 176/176 | 3/688 | 9 | 3.95 |
| contact | 38/250 | 38/255 | 76/505 (15.0 %) | 110 | 27 | 7 | 144 | 510/512 | 155/176 | 34/688 | 74 | 3.95 |
| footprint | 39/249 | 42/253 | 81/502 (16.1 %) | 128 | 22 | 10 | 148 | 511/512 | 158/176 | 35/688 | 89 | 3.58 |
| kvonly | 51/248 | 44/243 | 95/491 (19.3 %) | 138 | 15 | 21 | 165 | 505/512 | 73/168 | 23/680 | 67 | 0.47 |
| nokv | 66/256 | 65/256 | 131/512 (25.6 %) | 9 | 1 | 0 | 1 | 512/512 | 170/170 | 1/682 | 1 | 4.23 |
| flat_ball | 100/243 | 108/240 | 208/483 (43.1 %) | 271 | 63 | 29 | 311 | 506/512 | 10/176 | 91/688 | 223 | 3.49 |
| flat_ball_cl0p1 | 4/243 | 1/240 | 5/483 (1.0 %) | 12 | 2 | 29 | 17 | 509/512 | 176/176 | 10/688 | 36 | 3.49 |
| lowzeta_cl0p1 | 3/253 | 3/255 | 6/508 (1.2 %) | 6 | 2 | 4 | 19 | 512/512 | 176/176 | 5/688 | 9 | 3.99 |
| rigid_cl0p1 | 4/256 | 3/256 | 7/512 (1.4 %) | 7 | 0 | 0 | 0 | 512/512 | 162/162 | 0/674 | 2 | 1.25 |

Existing runs, same first 256 robots: #54 slop 0/233, not six-loaded 1; #57 slop 45/252, 58; #57 rigid 7/256, 5.

- `base` reproduces #57's slop run (43/252 against 45/252). Robots 257-512 are new draws from the same seed, so they repeat each result
  on other robots. One seed (4242) and one terrain field throughout.
- `nokv` is a different miss: rigid springs (about 64 kN/m per leg by my arithmetic) with the play, toe, home and yaw offsets. No rocking; a leg, most often a
  middle one, is short from about 0.3 s after lift-off, for 2.2 s at the median. Not traced further. A caution for PR 2's stiff end (25 kN/m).

## Commands

`an/run.sh NAME "SWITCHES" ARGS` runs, under `flock /tmp/claude-1000/p6-isaac.lock timeout 1800`:
`check_rise.py --out out/NAME --headless --servo priv --n-random 512 --repeats 1 ARGS` (seed 4242, cap on). Slop knobs below drop the
prefix `KRABBY_DR_SLOP_`. Every `check.json` lists its imports; all are from `tree/`.

| run | switches | args |
|---|---|---|
| `base` | `-` | `--slop` |
| `flat` | `ST_NOISE_OFF=1` | `--slop --coarse-mm 0` |
| `clgain0` | `ST_CL_GAIN=0` | `--slop` |
| `fine` | `-` | `--slop --coarse-mm 0` |
| `coarse` | `ST_NOISE_OFF=1` | `--slop` |
| `kvonly` | `-` | `--slop --slop-env KV=2500:10000,RATIO=1/3:3,ZETA=0.1:1` |
| `nokv` | `-` | `--slop --slop-env PLAY=0:7,YAW=15:40,HOME_KNEE=0:20,TOE=0:5.5` |
| `flat_ball` | `ST_NOISE_OFF=1 ST_USD_SUFFIX=_ballfoot` | `--slop --coarse-mm 0` |
| `footprint` | `ST_FLEG=footprint` | `--slop` |
| `clgain0p1` | `ST_CL_GAIN=0.1` | `--slop` |
| `contact` | `ST_FLEG=contact:…/an/contact_f.npy` | `--slop` |
| `rigid_cl0p1` | `ST_CL_GAIN=0.1` | `(rigid: no --slop)` |
| `lowzeta_cl0p1` | `ST_CL_GAIN=0.1` | `--slop --slop-env KV=2500:10000,RATIO=1/3:3,ZETA=0.03:0.3,PLAY=0:7,YAW=15:40,HOME_KNEE=0:20,TOE=0:5.5` |
| `flat_ball_cl0p1` | `ST_NOISE_OFF=1 ST_USD_SUFFIX=_ballfoot ST_CL_GAIN=0.1` | `--slop --coarse-mm 0` |

**Patches to my export** (`an/check_rise.patch`), all off unless named:
- `ST_NOISE_OFF`: the generator's `noise_range` set to 0. With `--coarse-mm 0` the ground is flat.
- `ST_CL_GAIN`: `TeacherRule(cl_gain=...)`.
- `ST_FLEG=footprint` / `contact:FILE`: another floor reading for `f_leg` (`an/mkcontact.py` makes the file). Footprint also moves the mean floor, so the table.
- `ST_USD_SUFFIX=_ballfoot`: a USD copy with each Footpad cube replaced by a 2 cm-radius sphere, same bottom height.
- `trace.npz` holds every env, plus body xy, the integrals, yaw, toes and belly corners.

Analysis: `an/table.py` (the table), `sc.py` (rocking), `phase.py`, `decay.py`, `a9.py`, `a11.py` (floor reading, kv quartiles), `b1.py` (`nokv`).

## Not verified

- The real robot. No robot log was read for rocking.
- The real toe: `crab_hex_dimensions.py` calls it a bare, tapered 1 in plywood plank; the sim's block is 2.4 in square. I expect the real one to hold less than the block, from size alone.
- Whether a student trained on this teacher would copy the rocking.
- Posture + floors at gain 0.1 (it uses the same integral), a second seed, and any gain other than 0, 0.1 and 0.3.
- Why the few remaining robots miss at gain 0.1.
