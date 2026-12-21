# P6b: the provisional bands (2026-12-20)

Plan: `~/krabby/plans/orin-stand-net/P6-duty-retrain/P6b-PLAN.md`. Each PR adds its own section.

## PR 3: the actuator and sensor bands

Branch `p6b-actuator-bands` from main @ `6d8c9b9b`. Files: `crab_hex_forward_task/mdp/duty_actuator.py`, its tests,
`2026-12-18_p6a2_servos_check/scripts/band_table.py` and its regenerated `results/bands_draft.md`; replays under
`results/replay/` here. `contract_obs.py` is unchanged.

### The fixes

**F1, the rod's artificial inertia (#45's review). Partly done: the read is fixed; the ramp target is not met.** The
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
  (30-35 ms). Either is a new mechanism; which, if any, is a decision (see "Not done"). As shipped the probe is at
  or under main's, the knees' in group A a little over:

  | rise probe, SLA08, p90 | main | now | measured follow |
  |---|---|---|---|
  | hip period-2 amplitude / own speed (A / B / G) | 0.117 / 0.034 / 0.089 | 0.089 / 0.025 / 0.077 | 2.003 / 0.360 / 0.962 |
  | knee, the same | 0.137 / 0.089 / 0.133 | 0.162 / 0.087 / 0.135 | 7.352 / 6.021 / 0.482 |
  | read-load amplitude, hip (N) | 40 / 50 / 32 | 32 / 42 / 32 | 156 / 293 / 128 |

  The coordinated rise itself is unchanged: groups A, C, F, G within 0.6 mm of main's end height; B (the 100 mm
  step) a little faster early.

**F2, the substep ripple in the current.** Not changed; stopped for a decision (see "Not done").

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

  All 16 robots pass G2 and none falls in every case. At the centre the knees sit at their limit for half the powered
  hold and two thirds of the rise. From 2500 mV they hold the stance without saturating (the screw's self-lock
  carries what is over the cap while the servo's duty is small); 3000 mV also all but ends the rise's saturation. The
  stance's knee loads are 1.1-1.4 kN, which statically needs `(F / k_f + I_idle) / 3.3 mA/mV` = 2100-2600 mV at the
  YH8's centre (`k_f` 164.8 N/A, `I_idle` 0.3 A). **For P3b: at least 2500 mV, and 3000 mV for margin**, against the
  500-1000 mV on record. 3000 mV is 9.9 A nominal against the label's 80 W / 24 V (3.3 A) full load and a 10 % duty
  cycle: whether the YH8 takes it is P3b's to check, not this sim's. The band itself is unchanged.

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

**The ADC clip.** Not changed; stopped for a decision (see "Not done").

**The yaw.** `_z5d120`'s `i_idle` low end is now 0.15 A, was 0.25 A (centre 0.5 A and top 1.0 A unchanged). The
12-17 pulses moved 8 and 10 counts at ±0.15 duty under VREF 99.7 mV (0.33 A nominal), so this motor's idle current is
under that limit. An ensemble of 1024 robots drawn from the yaw priors, at the log's VREF with the replay's VREF factor
drawn (2.64-3.96 mA/mV), through the 12-17 pulses:

| `i_idle` band (A) | robots that move | counts p5 / p50 / p95 | the log's percentile (8 / 10 counts) | reading p5 / p50 / p95 (mA) | the log's reading percentile (842 / 750 mA) |
|---|---|---|---|---|---|
| 0.25-1.0 (main) | 4.2 % | 0 / 0 / 0 | 96.0 / 96.2 (above p95) | 414 / 640 / 902 | 90.2 / 77.2 |
| 0.2-1.0 | 8.1 % | 0 / 0 / 21.8 | 92.2 / 92.4 | 409 / 635 / 898 | 90.8 / 77.7 |
| **0.15-1.0 (now)** | 11.1 % | 0 / 0 / 26.6 | 89.3 / 89.6 | 391 / 635 / 895 | 91.2 / 78.7 |

0.2 A was enough with the VREF factor drawn; 0.15 A also holds the log inside at the nominal 3.3 mA/mV (the unit test,
`test_the_yaw_band_holds_the_12_17_pulses_inside_its_draws`: p95 13 counts at 0.15 A, 8 at 0.2 A, 0 at 0.25 A). The
dead band was left alone. The count's sign (the log moved against the model's) is P3d's question. The one yaw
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

### Not done, for a decision

- **F1's ramp.** Shipped: the exact read. Not met: 63 % within the drawn ramp (45 ms against 24 ms in the air on a
  117 mm lever; shorter levers are slower still: at 51 mm and 0.2 kg m^2 the leg's own inertia alone takes 34 ms).
  The options seen: (a) leave it, the rod's start 20-25 ms slower than drawn in the air; (b) the measured follow
  capped at 0.5 (30-35 ms, chatter near main's in the one probe), a new mechanism; (c) something other than a
  per-substep coupling (the joint PD driven to the rod's force rather than its speed), a larger change. The ripple
  results are from one probe (SLA08 rise, 64 envs) at the centre.
- **F2.** The model already samples current the way the board does: the ADC each 1 ms through the IIR filter (shift 3,
  `board_pins_stm32.c`) and the STATUS reading every 50 ms. The sim has no current finer than a substep, so each
  substep's mean is held over its five 1 ms ticks. A period-2 substep ripple (100 Hz) passes that filter at about a
  third of its size (time constant 8 ms), and a real 100 Hz ripple would pass the board's filter the same way, so
  filtering can't keep it out: it has to go at its source, the substep coupling. In the rise probe the rods' speed
  and load ripple are at or under main's with F1 (its table); the current reading's own ripple was not measured.
  Interpolating the current across a substep's ticks would roughly
  halve what is left, not remove it.
- **The ADC clip.** The model's current-sense range already is the firmware's (12-bit ADC, full scale 10,885 mA:
  3.3 V / (1430 ohm x 212 uA/A)), and the contract's stall reading (`stall_reading_ma`) is already taken through it the
  same way. The clip (about 90 % of hips, 70 % of knees, 83 % of yaws at stall) comes from `read_scale`, drawn 1-3
  with centre 2 from the yaw's 2-3x high reading at 100 mV; at a read scale of 1 it is 7 % of hips and none of the
  others. The evidence points to a read scale near 1 at higher VREFs: the DRV8262 regulates the same IPROPI voltage
  the ADC reads, and P3a's SLA08 at 500 mV read 1.75 A against 1.65 A nominal (1.06x). The yaw's 2-3x at 100 mV may be
  the driver's low-VREF regulation overshoot (true current, not a reading error). Recentring `read_scale`, or tying it
  to the VREF, changes the reading model and a band: a decision. Related: the SLA08's `i_lim` band (8-12 A, the
  label's 10 A) reaches past the board's 9.9 A at its 3000 mV top VREF, and `contract_obs.VREF_MAX_MV` is 3266 mV
  against the firmware's 3000.
