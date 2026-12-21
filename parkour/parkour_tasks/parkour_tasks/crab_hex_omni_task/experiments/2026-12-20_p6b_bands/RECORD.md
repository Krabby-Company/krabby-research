# P6b: the provisional bands (2026-12-20)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6b-PLAN.md`. Each PR adds its own section.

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
