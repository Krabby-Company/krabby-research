# P6b: why some robots rock fore and aft during the powered table rise

Diagnosis for PR 62 (`p6b-slop-bands`, head `2f888e4c`). Nothing in the repository changed; the runs used an
uncommitted patch to the check script only (`check_rise.py.patch` beside this file), which with no new switch set
reproduces the plain check bit for bit. Run by a subagent on 2026-12-21, 22 GPU runs.

Words used below. **Swing**: fore-aft tilt peak to peak over the largest 4 s window from 2.5 s after lift-off, while
powered. **End swing**: the same over the hold's last 5 s. **Tilt left**: mean tilt over the hold's last second.
**Gain**: the teacher's tilt-integral gain `cl_gain`, per 0.109 s goal tick (0.1 is PR 62's). **Kp 0.5**: a
proportional tilt term added to the teacher, `-0.5 x` each hip pivot's tilt-induced height (mean removed), clamped
+-40 mm and on only while the integral is (belly lifted, leg touched down); evaluated every 50 Hz tick. **Kd**: a rate
term on the same signal, in seconds. "Clone" runs put copies of one robot (same draws, same ground, same landing) in
many envs, each with one switch changed. Measured and inferred are marked; when not marked, it was measured.

## 1. The cause

**The growing rock is the teacher's tilt integral: at gain 0.1 it is too fast for the softest robots.** Confidence:
high for 4242/32 and 4243/206 (and 4244/18), from direct interventions on the same robots, ground and landing.

The deciding run (c3, seed 4242, robot 32, 15 s hold, one copy per cell):

| intervention, at each of 16 times from 1 to 12.25 s after lift-off | rock after it |
|---|---|
| hold the tilt integral where it is (the one that should remove it) | dies every time: swing 0.1-3.7 deg, end swing 0.0 |
| hold the height integral where it is (the one that should not) | grows every time: swing 24-29 deg |
| hold both | dies every time |

The same robot in the 15 s hold with nothing changed swings 31 deg and strikes the table every cycle (it counts as a
G4 fall there). Robot 32's gain sweep: 0, 0.03 and 0.05 settle (swing <= 0.5 deg), 0.07 settles (2.1 then 0), 0.1 and
above grow. Its threshold is about 0.085.

4243/206 (clones, c1 and c4): gain 0 or 0.03 settle (0.8, 0.9 deg; at gain 0 it is left 7 deg tilted), 0.05 settles
(3.6 then 0), 0.07 swings 6.3 and keeps 3.5, 0.1 swings 22-23 deg and comes to rest leaning on a table corner (13 of
13 copies). Holding the height integral does not stop it (21 deg; all 13 copies still swinging or on the table). Holding the tilt integral
4 s after lift-off did not stop it either (18.6 deg, 13 of 13 on the table): by then the integral has already put a
lean in that takes a corner to the table, after which the integral is off and the lean stays (section 2). Held
earlier (c5, 5 copies per cell), the pair separates as on 32:

| 4243/206, hold at lift-off + | 0.5 | 0.75 | 1 | 1.25 | 1.5 | 2 | 2.5 | 3 s |
|---|---|---|---|---|---|---|---|---|
| tilt integral held: median swing (deg), copies still rocking or on the table | 0.8, 0 | 0.9, 0 | 1.9, 0 | 1.3, 0 | 2.4, 0 | 6.9, 0 | 9.3, 0 | 8.3, 0 |
| height integral held | 16.8, 5 | 17.2, 5 | 18.0, 5 | 18.3, 5 | 18.3, 5 | 18.7, 5 | 18.9, 5 | 19.2, 5 |

(Held from 2 s on, the first big cycle has already happened, then it dies.) The integral is also what levels the
robot: held early, 4243/152 is left leaning on a corner (4 or 5 of 5 copies), and gain 0 leaves 206 7 deg over.

4244/18 grows in the 15 s hold (18 deg end swing). Holding the tilt integral at lift-off + 4 s stops it (6.6 then 0);
holding the height integral does not (12.3 deg; all 13 copies still swinging or on the table).

**Why these robots (inferred, with a check).** On soft legs the body pitches about the front and rear toes (+-0.41 m)
like an inverted pendulum: gravity takes away part of the legs' pitch stiffness (the traces show 15.7 mm of sway per
degree, rotation about the toe plane). The integral adds 90 deg of lag; with little net stiffness left and modest
damping its loop has no phase margin above a gain that falls with stiffness. A linear model built from each robot's
drawn stiffness, damping and mass gives a threshold per robot: 4243/206 0.039, 4242/166 0.042, the soft-band corner
rows (every joint at kv 2.3 kN/m) 0.041, 4242/32 0.073, the median random robot 0.25. It ranks the robots that rock
near the top, and it predicted that the soft-band corner rows rock, which they do (section 2), but its damping is
crude (it says the low-damping corner rows rock at 0.012, and they don't), so use it only as a ranking.

### Candidates, and what ruled each in or out

| candidate | test (clones, same robot, ground and landing) | verdict |
|---|---|---|
| tilt integral too fast | gain sweep; hold it at 16 times; integral off | **the cause**: rock goes with it, every time |
| teacher's height integral | hold it at 16 times (32), at lift-off + 4 s (206, 18); h_ki 0.15 | ruled out: rock stays in every case |
| joint play in the loop | play 0, same play on every joint, +-1 mm | not the cause: on 206 every play variant still rocks onto the table; on 32 it moves the threshold (0.085 to 0.115-0.19) |
| low damping | damping x2, x0.5 | not the cause: moves 32's threshold (x2: 0.13, x0.5: 0.115); 206 still 4.9 deg steady at x2 |
| motors at current / force / duty limit | no current limit or duty cap; also infinite stall force | not the cause: 206 still 22 deg on the table with either; on 32 it moves the threshold to 0.115-0.125 |
| breakaway, ramp and bus delay | all three off | same: 206 still 21.5 deg; 32's threshold 0.13 |
| self-lock creep | off | ruled out: 32 and 206 rock the same |
| privileged servo's gain | kp 15, 70 (35 now) | not the cause: 206 rocks at both; 70 raises 32's threshold to 0.15 |
| square foot on rough ground | flat ground (no fine roughness, no coarse terrain, so every floor equal), 206, 144, 152, 202, 12 copies each, gains 0.1, 0.15, 0.3 | the trigger, not the cause: on flat ground none of them swings (<= 0.4 deg) even at gain 0.3, where on rough ground three of them rock and the fourth (152) ends leaning on a corner. Rough ground gives the robot a lean to correct; the integral then amplifies it. Inferred: the motors' dead band, breakaway and self-lock keep the loop still for small errors, so the rock needs a kick. This run can't tell the foot's contact on the roughness apart from the floors' different heights |
| how long the hold lasts | 15 s hold, the same check | not the cause, but 5 s hides it: section 2 |
| the integral stopping when a corner touches | let it run on after the first lift-off (`lo`) | ruled out as cause: 32 and 206 rock the same (32 slightly worse) |

Everything that makes the leg-and-motor plant stiffer, better damped or quicker raises the threshold, as the model
says it should; none of it removes the rock on the softest robot (206), and the task rules out using any of it as a
fix (narrowing a band, adding leg damping or removing play would make the simulation less like the robot).

## 2. How common a growing rock is (15 s powered hold)

The PR's own check, unchanged but for a 15 s hold in place of 5 s (runs L_s4242/3/4; up to power-off these are bit
for bit the PR's runs, same landings). 748 robots lifted off of 768 random draws.

| outcome over the 15 s hold | robots |
|---|---|
| grows to the end | 2: 4242/32 (31 deg swing, strikes the table every cycle, a G4 fall and G3 there), 4244/18 (18 deg, ends 7 deg over) |
| holds a steady swing | 1: 4243/206 (23.5 deg, +-12 deg, rattling between table corners) |
| grew, then settled | 4 (peak swing 2.4-5.2 deg) |
| settled | 740 |
| passes 15 deg while powered | 1 (32; the table stops the others: see below) |
| came to rest leaning on a table corner | 1 (4242/166, which lifts only at 29 s; not a rock) |

Count: **3 of 748 lifted robots (0.4 %) rock without settling in a 15 s hold**. In the PR's 5 s hold only 32 fails a
gate (past 15 deg); 206 and 18 are still building up at power-off.
The soft-band corner rows (every joint at the band's softest stiffness, 4 copies a seed) are worse: 8 of 12 end
leaning on a table corner after swinging 14-24 deg; they don't count in the random-robot gates.

**The 15 deg bar does not see this failure.** A belly corner is 14 in from the centre, so the table stops the tilt at
about asin(gap / 14 in): 12 deg for a 3 in gap, 16 deg for 3.9 in. Only a robot with a large gap can pass 15 deg; 206
can't, and rattles at 12 deg instead. And once a corner touches, the belly is not "lifted", the tilt integral stops, and
the robot can stay leaning. Swing and "a corner back on the table after lift-off" are the measures to watch.

**Counts are noisy by one or two robots a seed.** Robot 32 grows with the landing it gets in the PR's run (toe drift
at placement 17.8 mm) and settles with the one it gets in a bigger batch (27.7 mm), on the same draws and ground: it
sits at its threshold. Compare options on clones, not on one run's count.

## 3. The smaller swingers

4243/144, 4243/152, 4244/218 and 4244/186 swing 5-8 deg once and then settle within the hold (c4, 13 copies each:
none still swinging at the end, none on the table). They are not the same failure:
- Each lifts off already leaning 3-7 deg, a lean built while the belly was still on the table: the tilt integral
  (and the new terms) only start once all four belly corners clear. The swing is the first correction overshooting.
  On flat ground 144 and 152 lift level and don't swing (flat run); with no current limit 218 swings 0.1, 152 0.3,
  144 1.1. Inferred: uneven floors and legs stalled at their current limit build the lean.
- Lowering the gain to 0.05 doesn't remove it on 218 (7.1) or 186 (6.3) (144 1.9, 152 1.9), and holding the
  integral leaves 186 10 deg over.
- The same loop is near its edge on them: at gain 0.15 144, 218 and 186 rock steadily or grow. The linear model puts
  144 at 0.091 (it settles at 0.1 with little margin).
So: the same tilt loop and the same kind of kick (the growers lift off leaning too, and nothing rocks on flat
ground), but on these robots the loop at 0.1 has enough margin for the swing to die. A proportional term cuts them (Kp 0.5:
144 1.8, 152 0.7, 218 1.7, 186 4.8).

## 4. Fix options

Each option changes only the teacher (all leg, motor and servo draws as in PR 62). Options A-E ran side by side in
one 4800-env run per seed (5 s hold, the PR's rows and draws, each option on its own copy of the 960 rows). The
bigger batch changes a few landings by float noise, so row A is that run's own "leave it" and A0 is the PR's run;
compare B-E with A. E also ran alone in the PR's own 960-env layout (row "E, PR layout"), whose landings match
the PR's run, so it compares with A0 robot by robot. Cells are seed 4242 / 4243 / 4244.

| option (run) | G2 of 256 | G3 of lifted | falls of 960 | past 15 deg | never lifted | swing > 5 deg | swing > 2 deg | tilt left > 1 deg (max) | corner rows swinging or leaning |
|---|---|---|---|---|---|---|---|---|---|
| A0. PR 62's own run (J) | 252 / 253 / 256 | 1/249 / 0/248 / 1/251 | 4 / 1 / 1 | 1 / 0 / 0 | 7 / 8 / 5 | 1 / 3 / 3 | 6 / 11 / 10 | 2 (6.5) / 1 (4.6) / 2 (3.0) | 3 / 3 / 1 |
| A. leave it (gain 0.1), 4800-env run | 252 / 253 / 256 | 0/249 / 0/248 / 1/251 | 3 / 1 / 0 | 0 / 0 / 0 | 7 / 8 / 5 | 1 / 3 / 3 | 5 / 10 / 11 | 1 (7.1) / 1 (7.0) / 3 (1.7) | 2 / 3 / 0 |
| B. gain 0.05, 4800-env run | 252 / 253 / 256 | 0/249 / 0/248 / 0/251 | 3 / 1 / 1 | 0 / 0 / 0 | 7 / 8 / 5 | 1 / 0 / 2 | 6 / 4 / 11 | 1 (1.2) / 1 (1.5) / 0 (0.9) | 2 / 1 / 0 |
| C. add Kd 0.2 s, 4800-env run | 252 / 252 / 256 | 0/249 / 0/248 / 0/251 | 4 / 1 / 1 | 0 / 0 / 0 | 7 / 8 / 5 | 0 / 0 / 3 | 3 / 10 / 10 | 1 (6.6) / 1 (1.2) / 1 (1.0) | 2 / 2 / 0 |
| D. add Kp 0.5 + Kd 0.2 s, 4800-env run | 252 / 253 / 256 | 0/249 / 0/249 / 0/251 | 3 / 1 / 1 | 0 / 0 / 0 | 7 / 7 / 5 | 0 / 0 / 0 | 1 / 3 / 4 | 1 (6.2) / 0 (0.2) / 0 (0.5) | 0 / 0 / 0 |
| E. gain 0.05 + Kp 0.5, 4800-env run | 252 / 253 / 256 | 0/249 / 0/249 / 0/251 | 3 / 1 / 1 | 0 / 0 / 0 | 7 / 7 / 5 | 0 / 0 / 0 | 1 / 1 / 5 | 1 (6.2) / 1 (1.0) / 0 (0.7) | 0 / 0 / 0 |
| **E, PR layout** (960 envs, same landings as A0) | 252 / 253 / 256 | 0/249 / 0/248 / 0/251 | 3 / 1 / 1 | 0 / 0 / 0 | 7 / 8 / 5 | 0 / 0 / 0 | 1 / 3 / 4 | 1 (6.5) / 0 (1.0) / 0 (0.6) | 0 / 0 / 0 |
| rigid, A. leave it (gain 0.1) | 256 | 7/256 | 0 | 0 | 0 | 0 | 1 | 1 (12.8) | 0 |
| rigid, B. gain 0.05 | 256 | 5/256 | 0 | 0 | 0 | 0 | 1 | 1 (14.2) | 0 |
| rigid, D. add Kp 0.5 + Kd 0.2 s | 256 | 5/256 | 0 | 0 | 0 | 0 | 1 | 1 (11.5) | 0 |
| rigid, E. gain 0.05 + Kp 0.5 | 256 | 6/256 | 0 | 0 | 0 | 0 | 1 | 1 (11.5) | 0 |

E in the PR's layout against A0, robot by robot (all 960 rows land and lift off exactly as in the PR's run): the
worst tilt of 4242/32 goes from 16.3 to 1.0 deg, 4243/206 from 11.3 to 5.6 (its lift-off lean), 4244/218 from 9.9 to
7.5; the falls left are the PR's own (44, 129, 226; 151; 62).

"Tilt left > 1 deg": the max of 6-7 deg at 4242 is env 166 in every option (it lifts at 18-29 s and leans on a
corner; not a rock). The rigid robot left 11.5-14 deg over is env 93 in every option. "Corner rows swinging or
leaning": the check's corner rows (not in the gates' random 256) with a swing over 5 deg or ending on a table
corner, nearly all of them the softest-stiffness corner.

The same options on the rock robots, 15 s hold, clones (13 copies; median swing in deg, then copies still swinging
or leaning on a corner at the end):

| robot | A. gain 0.1 | B. gain 0.05 | C. Kd 0.2 | Kp 0.5 alone | D. Kp 0.5 + Kd 0.2 | E. gain 0.05 + Kp 0.5 |
|---|---|---|---|---|---|---|
| 4242/32 | 30.5, 13 | 0.4, 0 | 0.4, 0 | 0.2, 0 | 0.1, 0 | 0.1, 0 |
| 4243/206 | 22.8, 13 | 3.2, 0 | 5.0, 0 | 5.1, 13 | 0.2, 0 | 2.0, 0 |
| 4244/18 | 13.6, 13 | 5.7, 0 | 6.3, 0 | 2.9, 0 | 3.7, 0 | 2.2, 0 |
| 4243/144 | 6.4, 0 | 1.9, 0 | 2.9, 0 | 1.8, 0 | 0.1, 0 | 0.7, 0 |
| 4243/152 | 6.0, 1 | 1.9, 0 | 4.7, 0 | 0.7, 0 | 1.4, 0 | 1.1, 0 |
| 4244/218 | 6.5, 0 | 7.1, 0 | 10.5, 0 | 1.7, 0 | 0.7, 0 | 1.4, 0 |
| 4244/186 | 7.9, 0 | 6.3, 0 | 6.8, 0 | 4.8, 0 | 4.1, 0 | 3.4, 0 |

Margin (4243 clones, 5 copies per cell, 15 s hold): with Kp 0.5, 206 settles at every gain up to 0.08 and swings
steadily from 0.1; 144 and 202 settle up to 0.12. Without Kp, 206 rocks from 0.07-0.08. At gain 0.05, Kp 0.25, 0.5
and 1.0 all settle 206 (1.6-2.0 deg); Kp 2.0 leaves 2 of 5 copies leaning on a corner. For 4242/32 (c3), D held at
gain 0.2.

Servo activity over the hold (lifted robots, all three seeds): A, B and E change duty by a median 0.0001-0.0002 a
tick, with p95 reversals 0.1-0.6 per joint-second; C and D 0.0034-0.0039 a tick (30x) and 2.7-3.6 reversals.

| option | what it costs |
|---|---|
| A. leave it | Nothing to change. 4242/32 passes 15 deg in the PR's run (a G4 fall); 7 robots swing over 5 deg; in a 15 s hold 3 of 748 never settle and the soft-band corners lean on the table (8 of 12). P6c learns from these. |
| B. gain 0.05 | One number. Removes the growing rock on 32, 206 and 18 (clones), but not the soft-band corner rows (2 / 1 / 0) or the lift-off swings on 218 (7.1) and 186 (6.3), and 206 sits about 1.5x below its threshold. The table shows 1 / 0 / 2 over 5 deg. |
| C. Kd 0.2 s | A rate term: the servo works 30x harder; on the lowest-damping corner rows the lowest belly corner reaches 0.28-0.64 in below the table top during the rise (A: 0.01-0.14 in), and one of them (4242/950) falls; 218 gets worse (10.5). Still 3 over 5 deg at 4244. Needs tilt rate. |
| D. Kp 0.5 + Kd 0.2 s | Best on the clones and with the largest margin (2x); 0 over 5 deg on all seeds. Same rate-term costs as C (busy servo, low-damping corners dip 0.23-0.45 in), and two new terms. |
| E. gain 0.05 + Kp 0.5 | One new term and a halved gain. 0 over 5 deg on all seeds, no soft-band corner rocking; in the PR's layout G2 and never-lifted unchanged, G3 0 / 0 / 0 (A0 1 / 0 / 1), falls 3 / 1 / 1 (A0 4 / 1 / 1: 32 no longer falls); rigid within its bar (G3 6 of 256); servo as quiet as now. Less margin than D on 206 (1.6x). The P term steps in when the belly clears (too big a Kp, 2.0, overshoots onto the table). |

Not tested: reducing the lean the robots lift off with (tilt control from when the legs carry the weight rather than
from when the belly clears); a P term at the goal tick only.

## 5. Recommendation

**E: halve the tilt integral to 0.05 a tick and add a proportional tilt term of 0.5** (each leg's height target gets
`-0.5 x` its hip pivot's tilt-induced height, mean removed, +-40 mm, on under the same conditions as the integral).
It removes every growing rock and every swing over 5 deg on all three seeds, fixes the soft band edge, leaves G2, G3,
falls, never-lifted and the rigid baseline where they are, and keeps the servo quiet. It changes the teacher only,
nothing that makes the simulation less like the robot. D works as well or better on the worst robots but brings the
rate term's costs (busy servo, low-damping legs bouncing the belly into the table, and the gyro for P6c). B alone is
the cheapest change but leaves the soft band edge rocking and less margin.

How sure: the cause is measured. That E fixes it is measured on three seeds and 11 named robots. That it keeps
working under P6c's network (noisier tilt, more lag) is not known (section 6).

## 6. What P6c should know

- **Train from a teacher that doesn't rock.** With PR 62's teacher about 1 robot in 250, and 8 of the 12 soft-band-edge
  corner rows, give rocking demonstrations, including long stretches leaning on a table corner with the tilt integral
  off; DAgger would label those states "leave the tilt alone".
- **Tilt is only controlled once all four belly corners are clear.** Robots lift off leaning 3-7 deg, the first
  correction overshoots (section 3), and a robot that puts a corner back down loses tilt control for good. The network
  will see that regime; the teacher's labels in it are weak. Letting the tilt terms run once the legs carry the
  weight is untested here.
- **The proportional term needs only the body's tilt**, which the contract gives the network as IMU roll and pitch
  (`imu_*_rp`); a rate term would need the gyro too (inferred). The teacher reads true tilt; the network reads a
  noisy, biased, delayed one.
- **The network's own lag eats the margin (inferred).** The loop's threshold falls with lag; E holds the softest
  robot (206) up to gain 0.08 against 0.05 used, about 1.6x. If the network adds a tick or two of delay, check it on
  the soft band edge (kv 2.3 kN/m) and on 4243/206, 4242/32, 4244/18 in a 15 s hold, not only on the gates.
- **Measure rocking directly.** The 15 deg bar and G4 miss it (the table caps the tilt, section 2), a 5 s hold shows
  half of it, and one run's count moves by a robot or two with the landing. Use swing, end swing and "a corner back on
  the table after lift-off", in a 15 s hold, on clones of the robots above.

## 7. Not verified

- The real robot. Whether real soft legs rock under this teacher depends on the real damping and play, which the
  bands only bracket; nothing here was run on hardware.
- The proportional term as tested is evaluated every 50 Hz tick; the integral runs at the 0.109 s goal tick. A P term
  at the goal tick only was not tested.
- Only the privileged servo. The patch adds the P term on the posture + floors path too, but that servo was not run.
- The rigid baseline ran at seed 4242 only, as in the record.
- The flat-ground run removes both the fine roughness and the floors' different heights, so it doesn't say which of
  the two gives the kick, or whether the square foot's contact plays a part.
- 4242/32's hold-time pair (c3) is one copy per cell (16 times each way, all agreeing); 206's (c5) is 5 copies.
- 4242/166 (lifts at 18-29 s, then leans on a corner) is unchanged by every option; it is a lift failure, not a rock.
- Clone copies with `--rk-indep` are not independent: they fall into two or three distinct landings, so "13 copies"
  is 2-3 independent outcomes, each repeated.
- The linear model is a ranking aid only (its damping is off).

## Files

Beside this report:
- `check_rise.py.patch`: the uncommitted patch to `.../2026-12-18_p6a2_servos_check/scripts/check_rise.py` at
  `2f888e4c` that every run used. New switches: `--rk-plan` (env slots, each a robot of the seed's own rows with
  per-slot teacher, servo and motor switches; every draw is made for the plain 960 rows and picked by slot, so a slot
  is the same robot on the same ground), `--hold`, `--rk-indep`, `--rk-flat`; per-slot `cl_gain`, `kp_t`, `kd_t`,
  `freeze_cl_t`, `freeze_h_t`, `h_ki`, `kp`, `no_limit`, `strong`, `quick`, `no_creep`, `play_x`, `play_spread`,
  `zeta_x`, `kv_x`, `hold`, `lo`; and traces of every env. With no switch set it reproduced seed 4242 bit for bit
  (env 32 peak 16.285998679626783 deg; max difference over 960 rows 0.0).
- `per_robot.json`: per-robot swing, end swing, tilt left, class, lift-off and gates for the 15 s hold (all random
  robots and the soft-band corner rows), the not-quiet robots of every options run, and every clone cell.

Run outputs (traces, check.json, kit.log; temporary) are in
`/tmp/claude-1000/s/628106202735/scratchpad/p6b_rock/out/`, the analysis scripts in `.../p6b_rock/an/`
(`met.py` holds the swing and class definitions). Runs: repro_s4242; c1_s4242/3/4 (40 settings x 12 robots); c3_s4242
(hold times, gain grid, P/D grid); c4_s4242/3/4 (19 settings x 4 robots x 13 copies); c5_s4243 (hold times and
gain x Kp grid); flat_s4243; L_s4242/3/4 (the PR's check with a 15 s hold); popA_h15_s4242/3 (options, 15 s);
popA_h5_s4242/3/4 (options, 5 s); rigid_h5 (seed 4242); X_s4242/3/4 (E in the PR's layout).

Classes (`met.py`): never lifted; on the table (a belly corner within 0.15 in of the table and over 2 deg at the
end); grows (end swing over 1 deg and 1.5x the first window's); steady; decaying; grew then settled (end under 1 deg
after a peak 1.5x the first window's and over 2 deg); settled. In a 5 s hold the end window is the whole hold, so the
classes are only used for the 15 s runs.
