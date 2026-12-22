# 2026-12-18_p6a2_servos_check: experiment record

P6a2 PR D (branch `p6a2-servos-check`, cut from main @ `65168955`). No training. Phase 1: the servos and a pilot
(below). Phase 2, after Nick's 12-18 answers: the 256-draw table-rise check with both servos, the posture servo's
gains, and the replays ([The check](#the-check-phase-2), [Replays](#replays)). **The check runs without leg slop:**
slop's constants are the hw1124 leg's and refuse the SLA08 plant; SLA08 slop is its own PR after PR D (Nick 12-18).
After PR #52's first review and Nick's 12-18/19 decisions (the teacher's floor offsets from the start, G3 after
lift-off plus six legs loaded at the top, the posture servo's jump law kept, a posture servo with floors), [the final
check](#the-final-check-review-round-1-nicks-1218-19-decisions): the privileged servo passes G2 (99.6 %), six-loaded,
G4 and tilt and **misses G3 (3.1 % against 2 %)**, the rigid legs' known limit until the SLA08 slop PR (Nick); neither
posture servo passes.

- **Built** (PR D's first commit): duty mode takes the hip pin draws (rod window, load lever and damping arm read the
  drawn pins); the contract's calibration view carries the drawn pins; u's default half-width is 1.25 in, which covers
  the measured mount; `HipPinDR.set_offsets` sets a robot to given pins (`MEASURED_MOUNT_2026_12_18`: u -1.06 in,
  d +0.38 in); `mdp/duty_servo.py` holds the privileged servo (true rods, pins and law; the law inverted) and sn3's
  teacher rule, plus a posture-only stand-in that has not been run. Since round 2 the privileged servo has no
  force feed-forward and kp 35/s (`PRIV_FORCE_FF`, `PRIV_KP_PER_S`; `force_ff="measured"` keeps round 1's).
- **Pilot, round 1** (`scripts/pilot_rise.py` → `results/pilot_r1_measured_ff_kp5.json`): sn3's table rise on the SLA08 plant
  (`A15+B_hw1124_sla08`), duty mode, with the privileged servo following the teacher's heights. 24 envs: cases a, b,
  c and e at the 4 corners (table 22.5/24 in × rise 2/4 in), and d at 8 drawn robots over those corners. The table is
  pitched 2.6° front up; the floors are level pads (f_leg = 0); the robot starts 2 in over the table; the rise runs
  at 5 mm/s, holds 5 s, then duty 0 to the run's end (3-13 s). Every law parameter is at its prior centre, except
  b's hip creep (5e-5 m/s/N) and c's knee I_lim (3.3 A, from knee VREF 1000 mV, the sitting-1 strokes' VREF; P3 has no knee VREF of record yet). Nominal pins except d (drawn) and e
  (measured mount on all six legs). Seed 4242, 63 s of wall time.
- **Draft band table:** `scripts/band_table.py` → `results/bands_draft.md`, generated from the code that draws each
  part.

## Pilot, round 1: the servo fed forward the measured rod force (kp 5/s)

The yardstick is sn3's: G2 rise within ±1 in; G4 roll and pitch under 15° and no belly corner 0.5 in into the table;
G3 a leg unloaded (< 5 % load) for 0.5 s on at most 2 %; tilt change ≤ 4° on centre draws. Forces are the rod forces
the law reads; "stall" is each draw's force limit at the cap, min(F_stall share, k_f (I_lim - I_idle)): 1000 N for
the hip, and for the knee 1038 N at the centre (I_lim binds, not F_stall) or 494 N in case c.

| case | n | rise err at T_end (in) | worst roll/pitch (°) | min corner gap (in) | leg unloaded ≥ 0.5 s | tilt change (°) | hip F p50/p95/max (N) | hip F/stall p95, max | knee F p50/p95/max (N) | knee F/stall p95, max | duty saturated (ticks, longest s) | fell |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| a centre | 4 | -0.15 to -0.13 | 2.6 | -0.01 | 0/4 | 2.6 | 991/1034/1108 | 1.03, 1.11 | 486/1040/1295 | 1.00, 1.25 | 99 %, 25 | 0 |
| b high creep | 4 | -0.15 to -0.14 | 2.6 | -0.01 | 0/4 | 2.6 | 991/1040/1115 | 1.04, 1.11 | 490/1039/1274 | 1.00, 1.23 | 99 %, 21 | 0 |
| c knee VREF 1000 mV | 4 | -0.39 to -0.20 | 2.6 | -0.01 | 0/4 | 3.0 | 991/1018/1157 | 1.02, 1.16 | 495/516/658 | 1.04, 1.33 | 99 %, 25 | 0 |
| d drawn pins (u ±1.25) | 8 | -0.19 to -0.13 | 2.6 | -0.01 | 0/8 | 2.6 | 992/1032/1612 | 1.03, 1.61 | 583/1039/1281 | 1.00, 1.23 | 99 %, 25 | 0 |
| e measured mount | 4 | -0.15 to -0.14 | 2.6 | -0.01 | 0/4 | 2.6 | 992/1031/1092 | 1.03, 1.09 | 499/1039/1265 | 1.00, 1.22 | 99 %, 25 | 0 |

(Knee forces are magnitudes; the knee rods pull.) Lift-off came 4.6-4.9 s into the servo's run. At duty 0 the body
sank 4.6-5.9 mm in every case.

- **Every case passes G2, G3 and G4, and the tilt check.** The rise ends 0.13-0.19 in short, or up to 0.39 in for
  case c. The 2.6° tilt change is the body leaving the table's 2.6° pitch for level.
- **The duty saturates on 99 % of ticks.** The hips sit at their 1000 N stall, and in a, b, d and e the knees sit at
  their 1038 N current limit, through the whole rise and hold. This looks like the servo, not the stance's need. At
  duty 0 the same robots stand with the hips at their 600 N hold and the knees at 1000-1250 N. Six feet with friction
  form a closed chain, so the hip/knee split follows the toe shear the drive sets (PR A's REPORT: shear moves the hip
  force strongly). The servo feeds forward the rod force it reads, and that force is partly the motors' own push.
  Each joint then asks for the force it already has, plus kp, so the pair climbs until both are at their limits. The
  rise still tracks because the position term keeps the error under 1 mm. Round 2 drops the feed-forward and
  confirms it.
- **Case b (high creep):** no visible effect. At duty 0 the hip force drops to its 600 N hold and the knees take the
  rest, so little load passes the hold for creep to act on.
- **Case c (knee I_lim 3.3 A):** the knees cap at 494 N and the hips carry the stance. The rise falls up to 0.4 in
  short, still inside G2.
- **Case d (drawn pins):** hip force transients reach 1.6× stall. The p95 is unchanged.

## Pilot, round 2: no force feed-forward, kp 35/s (the servo's default now)

The coordinator's follow-up: drop the measured force feed-forward (position term only, its gain raised only if the
rise can't track), rerun a to e plus two corners of the SLA08 stall band, and report forces per phase. Cases added:

- **f:** F_stall at 450 N, the band's low end;
- **g:** F_stall at 3000 N with k_f at its centre, so the current limit's 1000 N binds;
- **g2:** F_stall at 3000 N with k_f following (F_stall / (10 A - I_idle), the prior's own relation).

Every case changes one thing from the centre. `scripts/pilot_table.py` makes the tables.

**The gain sweep** (no force feed-forward; rise error at T_end in inches; `results/pilot_r2_none_kp*.json`):

| kp (1/s) | a centre | c knee 1000 mV | f F_stall 450 | g2 F_stall 3000 | note |
|---|---|---|---|---|---|
| 5 | -2.83 to -2.00 | -4.00 to -2.00 | -4.00 to -2.00 | -1.04 to -1.02 | no lift-off in c and f |
| 15 | -0.97 to -0.94 | -1.97 to -1.28 | -4.00 to -1.99 | -0.44 to -0.43 | |
| 25 | -0.60 | -1.03 to -0.91 | -4.00 to -1.98 | -0.32 to -0.31 | c fails G2 at one corner |
| 35 | -0.47 to -0.46 | -0.78 to -0.68 | -4.00 to -1.98 | -0.26 | g2: one env's leg unloaded 0.50 s at lift-off |
| 50 | -0.38 to -0.36 | -0.58 to -0.50 | -4.00 to -1.97 | -0.22 to -0.21 | g2: all 4 envs unload a leg 0.60-0.68 s at lift-off |

35/s is the lowest tested gain that keeps every case that can rise inside ±1 in, so it is the default
(`duty_servo.PRIV_KP_PER_S`, with `PRIV_FORCE_FF = "none"`). No weight-share feed-forward was needed. The default
run (`results/pilot_r2_default_none_kp35.json`) is identical to the sweep's kp 35 run.

| case | n | rise err at T_end (in) | worst roll/pitch (°) | min corner gap (in) | leg unloaded ≥ 0.5 s | tilt change (°) | stall hip/knee (N) | sink at duty 0 (mm) | fell |
|---|---|---|---|---|---|---|---|---|---|
| a centre | 4 | -0.47 to -0.46 | 2.6 | -0.00 | 0/4 | 2.6 | 1000/1038 | 0.3-1.4 | 0 |
| b high creep | 4 | -0.47 to -0.46 | 2.6 | -0.00 | 0/4 | 2.6 | 1000/1038 | 0.4-1.4 | 0 |
| c knee VREF 1000 mV | 4 | -0.78 to -0.68 | 2.6 | -0.01 | 0/4 | 2.9 | 1000/494 | 4.6-5.4 | 0 |
| d drawn pins | 8 | -0.50 to -0.43 | 2.6 | -0.01 | 0/8 | 2.6 | 1000/1038 | 0.2-1.5 | 0 |
| e measured mount | 4 | -0.47 to -0.46 | 2.6 | -0.00 | 0/4 | 2.6 | 1000/1038 | 0.3-1.4 | 0 |
| f F_stall 450 N | 4 | -4.00 to -1.98 (never lifts off) | 2.6 | -0.00 | 0/4 | 0.1 | 450/1038 | -0.0-0.2 | 0 |
| g F_stall 3000 N, k_f centre | 4 | -0.26 to -0.25 | 2.6 | -0.00 | 0/4 | 2.6 | 1000/1038 | 1.2-2.3 | 0 |
| g2 F_stall 3000 N, k_f following | 4 | -0.26 | 2.6 | -0.00 | 1/4 (0.50 s) | 2.6 | 3000/1038 | 1.7-2.8 | 0 |

Rod forces per phase: the rise (h_lim ramping), the powered hold (5 s at h_cmd) and duty 0. Forces are magnitudes in
N, p50 (median over envs) / p95 / max (max over envs); saturation is the share of ticks either joint type's duty was
cut by the cap on any leg (max over envs).

| case | phase | hip F p50/p95/max | knee F p50/p95/max | hip duty saturated | knee duty saturated |
|---|---|---|---|---|---|
| a | rise | 672/1002/1249 | 1035/1072/1343 | 44 % | 35 % |
| a | powered hold | 652/732/746 | 1040/1048/1057 | 0 % | 0 % |
| a | duty 0 | 602/658/739 | 1106/1218/1221 | - | - |
| b | rise | 670/1000/1896 | 1035/1061/1313 | 44 % | 36 % |
| b | powered hold | 656/734/739 | 1039/1052/1056 | 0 % | 0 % |
| b | duty 0 | 596/615/731 | 1144/1223/1226 | - | - |
| c | rise | 961/1053/1283 | 495/542/799 | 99 % | 100 % |
| c | powered hold | 970/1009/1015 | 499/507/517 | 100 % | 100 % |
| c | duty 0 | 642/908/1005 | 1068/1114/1127 | - | - |
| d | rise | 662/1001/1346 | 1036/1074/1482 | 45 % | 35 % |
| d | powered hold | 655/742/751 | 1040/1056/1096 | 0 % | 0 % |
| d | duty 0 | 600/677/742 | 1114/1230/1238 | - | - |
| e | rise | 670/1001/1285 | 1035/1072/1347 | 44 % | 35 % |
| e | powered hold | 654/736/743 | 1039/1050/1054 | 0 % | 0 % |
| e | duty 0 | 602/659/725 | 1104/1219/1224 | - | - |
| f | rise | 457/818/1833 | 1049/1070/1471 | 100 % | 93 % |
| f | powered hold | 467/717/721 | 1051/1071/1072 | 100 % | 100 % |
| f | duty 0 | 473/626/718 | 1054/1103/1112 | - | - |
| g | rise | 787/1008/1923 | 899/1073/1899 | 29 % | 33 % |
| g | powered hold | 787/801/805 | 892/1050/1060 | 0 % | 0 % |
| g | duty 0 | 612/720/801 | 1018/1277/1279 | - | - |
| g2 | rise | 790/1376/1713 | 773/1069/1425 | 2 % | 8 % |
| g2 | powered hold | 797/840/843 | 789/1020/1030 | 0 % | 0 % |
| g2 | duty 0 | 617/745/841 | 1028/1272/1276 | - | - |

What round 2 shows:

- **The fight is gone at hold.** With no feed-forward, a powered hold at h_cmd saturates nothing in a, b, d, e, g
  and g2. In round 1 the hips were at stall on 100 % of hold ticks. The same cases rerun with round 1's servo
  (`results/pilot_r2_measured_ff_kp5.json`) confirm it: hip ~1010 N and knee ~470-600 N at hold, hip duty saturated
  on 99-100 % of ticks.
- **The stance needs, at the centre** (powered hold, then duty 0, a/b/d/e):
  - hip about 650 N (p95 730-750), settling to its 600 N hold at duty 0;
  - knee about 1040 N, rising to 1100-1220 N at duty 0.

  That is not PR A's zero-shear split (hip 731 N, knee about 530 N at these heights): Isaac's toe shear moves load
  onto the knees. The knee's hold need is at or past its centre current-limit force, k_f (I_lim - I_idle) =
  1038 N. The rise saturates the knees on 35 % of ticks and the hips on 44 %, and it ends 0.46 in short.
- **The rise is where the drive is spent.** Hip p95 reaches its 1000 N stall during the rise in every case that
  lifts. A stronger hip (g, g2) shortens the lag (-0.26 in) and offloads the knee.
- **f, F_stall 450 N: no lift-off in any env.** The hip saturates on 100 % of ticks; the hold carries the robot but
  the motor can't push it up. At the band's low end, this robot can't do the rise.
- **c, knee I_lim 3.3 A (VREF 1000 mV): the knees cap at 494 N.** Both joints saturate on 99-100 % of ticks and
  the hips carry about 970 N, at their stall. The rise passes, 0.68-0.78 in short, with little margin.
- **b, high creep: still no effect.** At duty 0 the hip sits at its 600 N hold, and the knees, which don't creep at
  the centre, carry the rest.
- **The duty-0 sink** is 0.3-1.5 mm (5 mm in c) against round 1's 5 mm. Round 1's hips were preloaded to stall and
  backed off to the hold.

## The check (phase 2)

**Nick's 12-18 answers** (after the pilot): keep sn3's pass numbers; the SLA08 stall band's low end goes from 450 to
700 N (`duty_actuator.STALL_FORCE["sla08"]` = 1000 / 700 / 3000 N; a 450 N hip never left the table in the pilot;
provisional until Denny measures it); the knee VREF band stays 1000-3000 mV; no slop in the check (its own PR after
this one). `results/bands_draft.md` is regenerated with the 700 N end and sn3's 23.0-in table as the scenario's centre.

**Setup** (`scripts/check_rise.py`; one env per draw, built once): sn3's scenario through `sn3_kit.compose` (its
table, start event and pads): the robot on its belly on the pitched table at **sn3's hover** (the real robot's hover
counts, `sn3_replay.HOVER`, plus sn3's U(-10, 10)-count draw per joint, through `sn3_wrapper.CountMaps` to joint
angles, set on the SLA08 plant as they are, without sn3's hanging-sag offsets since there is no slop); after 0.8 s
of settle, **sn3's floors**: pads at the hover toes minus `L1_CELL["clear"]` + U(-25, 25) mm, clamped at sn3's
`floor_clear_in` for the env's table, and the teacher's `f_leg` from them; then the rise at 5 mm/s to the drawn
rise, 5 s powered at the top, 3 s at duty 0. Plant `A15+B_hw1124_sla08` in duty mode with the hip pin draws and the
contract armed. Draws (seed 4242; both servos see the same 420 envs):

- 256 random draws from every provisional band (law, duty cap, delay, arc margin, pins, the contract's sensor and bus
  bands, and sn3's scenario: table 22.5-24 in, rise 2-4 in, pitch 1.5-3.5°, roll ±1°, clearance ±25 mm, mass
  128-159.3 kg, hover ±10 counts);
- the centre (every band at its centre; sn3's nominal scenario: 23.0-in table, 3-in rise, 2.6° pitch);
- 162 corners: the centre with one band at its low or high end, for each of the 81 drawn bands whose ends differ
  (`pins.d_in`'s low end is the window's own edge; the contract's board phase is uniform over a period and has no
  corner; creep's probability has no separate corner, its low end never creeps);
- the measured mount on all six legs.

The pass numbers (sn3's, `scripts/check_gates.py` since review round 1): **G2** the mean belly-corner gap's change
over the ramp and the powered top within ±1 in of the drawn rise on ≥ 90 % of the random draws; **G3** a leg below
5 % of its share of the load for ≥ 0.5 s on ≤ 2 % of the random draws, counted **once the belly has left the table**
(Nick 12-18, after PR #52's review; the run below counted from the leg's touchdown, as sn3 did, and that figure stays
in the output beside it); **six legs loaded at the top** (added beside G3, Nick 12-18): every leg at ≥ 5 % of its
share on every tick of the powered top's last 1 s, failing on ≤ 2 % of the random draws (G3's bar: Nick set none of
its own; G3 can't see a leg that never touches down); **G4** no env past 15° of roll or pitch, nor a belly corner
0.5 in into the table plane; **tilt** change ≤ 4° from the rise's start on the centre draw (every copy of it, with
`--repeats`).

**The posture servo's gain and dead band** (`results/posture_sweep.json`): the centre at the four table / rise
corners, gains 50-800 /m × bands 0.5-3 mm, on the same floors. No setting passed all four. 200 /m with a 3 mm band
(the sweep's widest) passed three, every rise within 1 in; the fourth (24-in table, 4-in rise) tilted 5.1° and
unloaded a leg 1.9 s. 50 /m stopped 1.2-1.8 in short; 400 /m and up unloaded legs at the 24-in table. Set in
`duty_servo.POSTURE_GAIN_PER_M` / `POSTURE_DEAD_BAND_M` (the servo's defaults). **Re-swept in review round 1, with a smoothed band edge that
was then dropped:** `results/posture_sweep_smooth.json` is the same sweep with duty = gain × (error - band) outside the
band (no jump at its edge), with G3 after lift-off and six-loaded. At these four centre cases it looked unchanged
(200 /m × 3 mm still passed three, the fourth tilting 6.4°), and the round's first write-up said the picture held.
**That was wrong on the random draws:** on the same 256 draws (K = 4), the smoothed law rose within 1 in on 40.2 %
and 124 draws never lifted off, against 64.1 % and 59 with the jump law (the legs near their targets pushed too
weakly to lift the body; adding the motor's nominal dead band at the edge did not help: 41.0 %, 123). Nick kept the
jump law (12-19); the sweep file stays as the record of the rejected law.

### The final check (review round 1, Nick's 12-18/19 decisions)

`results/check_summary.md`, from `results/check_{priv,posture,posture_floors}.json`: the teacher's floor offsets from
the start, the posture servo's jump law, G3 after lift-off plus six-loaded (`scripts/check_gates.py`); the 256 random
draws once, the centre, the mount and the 162 corners × 4 (912 envs, seed 4242). Corners count as passing when every
copy passes G2, G3, six-loaded and G4 (tilt is a pass number only at the centre; with tilt counted on corners too, in
brackets).

| pass number | privileged servo (kp 35/s, no force feed-forward) | posture servo with floors (200 /m, 3 mm) | posture-only servo (200 /m, 3 mm) |
|---|---|---|---|
| G2 rise within ±1 in, ≥ 90 % | yes: 99.6 % (one miss, -1.21 in) | **NO**: 62.5 % | **NO**: 64.1 % |
| G3 leg unloaded ≥ 0.5 s after lift-off, ≤ 2 % | **NO: 3.1 %** (8 of 256: ML 6, FR 2; 1.5-5.2 s) | **NO**: 60.9 % | **NO**: 58.2 % |
| six legs loaded at the top, failing on ≤ 2 % | yes: 0.0 % | **NO**: 87.1 % | **NO**: 85.5 % |
| G4 no fall | yes: 0 of 912 | **NO**: 59 of 912, all random draws | **NO**: 69 of 912 (68 random, 1 corner) |
| tilt change ≤ 4° at the centre (4 copies) | yes: 2.6° | yes: 2.6-2.8° | **NO**: 2.4-4.4° (2 of 4 over) |
| corners passing | 160 of 162 (160): knee I_lim low (-1.12 in) and clearance +25 mm (-1.29 in) miss G2 | 137 (107) | 103 (19) |
| never lifted off (random) | 0 | 66 | 59 |

**The privileged servo misses G3:** 3.1 % of the random draws leave a leg unloaded ≥ 0.5 s after lift-off, against a
2 % bar. It passes every other pass number. Nick set this miss aside on 12-18 as the rigid legs' known limit (no slop
on the SLA08 plant: a rigid six-legged stance doesn't share load), until the SLA08 slop PR; the miss stands until
that PR's check shows otherwise. Its copies are not bit-identical (GPU physics) but agree to 0.11 in of rise and
0.02° of tilt, with no pass flag differing between copies.

**Neither posture servo passes:** with or without the floor offsets, about 60 % of the draws rise within 1 in and a
quarter never lift off. The posture servo drives targets through the nominal calibration from the contract's 20 Hz
reads, with no integral; the hips of the legs that carry the load sit at their duty cap while legs near their
targets sit in the dead band. The floor offsets fix the centre (tilt 2.6-2.8°) and most corners, not the random draws.

The same-seed check at this head (300 steps, knobs unset) matches main (below).

### Results at `28ba2df1` (superseded; the run PR #52's first review read)

G3 here is counted from touchdown, with sn3's teacher rule and before the round-1 changes; the files were replaced by
the final check above.

| pass number | privileged servo (kp 35/s, no force feed-forward) | posture servo (200 /m, 3 mm) |
|---|---|---|
| G2 rise within ±1 in, ≥ 90 % | **NO**: 89.5 % (229 of 256; the 27 misses all short, 1.0-2.3 in) | **NO**: 67.2 % |
| G3 leg unloaded ≥ 0.5 s, ≤ 2 % | **NO**: 76.6 % (after lift-off only, not a gate: 12.9 %) | **NO**: 91.8 % (after lift-off: 59.4 %) |
| G4 no fall | yes: 0 of 420 | **NO**: 67 of 420, all random draws |
| tilt change ≤ 4° at the centre | yes: 2.6° | **NO**: 4.3° |
| corners passing every number | 2 of 162 | 71 of 162 |
| measured mount | misses G3 only (leg FL 2.7 s, before lift-off) | passes all |

**The privileged servo fails G2 by two draws and fails G3.** Its G3 failures are almost all one thing: the front-left
leg, whose floor sits highest (sn3's FL clearance is 0.235 in at the 23.5-in fit table, so at the centre's 23.0-in
table it clamps to 0: the hover toe rests on its pad). The servo's first ticks drive the legs from the hover to
q(h_start), which presses FL into its pad (load ≥ 15 % of its share at t = 0, so the teacher counts it touched down);
the teacher then ramps in FL's floor offset (-2.3 in at the centre) over 1 s and lifts the toe off, while the belly is
still on the pitched table. Lift-off (all four belly corners 0.1 in clear) takes 3.5 / 6.8 / 10.1 s (p10 / p50 /
p90): the rise is 5 mm/s, the tilt integral acts only once the belly is off, and the knees sit at their current limit
(at the centre the knee is saturated on every rise and hold tick, at about 1040 N, its 1038 N centre limit). So FL
waits 2.7 s unloaded at the centre and on the mount, and a leg (FL on all but one) waits 1.1-7.3 s on 160 of the 162
corners, all of it before lift-off. The two corners that pass are `pins.d_in` high and `scenario.clear_off_mm` low
(every floor 25 mm higher); why those two escape is not looked into here. Counted only once the belly is off the table,
12.9 % of the random draws still unload a leg ≥ 0.5 s (22 of the 33 on ML), which also fails 2 %. For scale, sn3's own
eval (`2026-12-09_sn3_real_stand/results/step5_eval_v2/gates.json`) also failed G3: 5.6 % of student episodes and
6.25 % of the control's. The G2 misses are all short, by 1.0-2.3 in, and no single band explains them (the corners'
only G2 misses: knee I_lim high, -1.36 in; clearance +25 mm, -1.11 in).

**The posture servo fails every pass number** except on the centre's rise (-0.33 in) and the measured mount (passes
all). It drives q(h_lim) on every leg whatever its floor, so on sn3's uneven floors (-1.4 to +2.4 in about the ground at the centre) the body
tilts and legs unload. Its 67 falls are all random draws: 64 with a belly corner 0.5-1.3 in below the table plane,
3 past 15° of roll or pitch; no corner falls. **The pot** (PR C's model, unchanged; decisions on it deferred, Nick
12-18): at the centre the hip rod reads 6.1 mm short on average (5 mm of play: going up reads 2 × play low), p95
7.4 mm; over the random draws the median env reads 5.0 mm short, p95 12.9 mm, worst 35 mm (drift ±12 mm and the
pot's end errors). The short reading keeps the hip outside its dead band, so the hips run at their cap through the
rise and the hold. 39 random envs raised a stop bit at some tick (`board_stale`, `hip_pot_dead_zone`); the posture
servo reports them and does not act on them.

**Superseded first run** (kept in the scratch evidence, not here): the first check run started every leg at a
uniform hover, q(h_start - 2 in). sn3's clearances were fitted from the real robot's per-leg hover toes, so with a
uniform hover the floors came out up to 2.7 in apart, and the robot rose 0.75 in too high at the centre (the mean
floor sat 1.13 in above the ground q's height is measured from); privileged: G2 85.9 %, G3 38.3 %, tilt 5.7° at the
centre. The runs above use sn3's hover.

## Review round 1 (PR #52): changes and Nick's decisions

The review (the PR body's "Review round 1"; its evidence in
`plans/orin-stand-net/P6-duty-retrain/review-evidence/prD/review1/`) found that the teacher's rule leaves a leg in
the air on this rigid, no-slop plant, that the posture-only verdicts sat inside their own noise, and two record
defects. Changes on this branch:

- **G3 after lift-off, plus six loaded at the top** (Nick 12-18): `scripts/check_gates.py`, used by `check_rise.py`
  and `check_table.py`, and `tests/unit/test_p6a2_check_gates.py`. The 2 % bar is unchanged; a miss is a known limit
  until the SLA08 slop PR (Nick).
- **The teacher's floor offsets apply from the start** (Nick 12-19; `duty_servo.TEACHER_RULE_DEFAULT = "from_start"`,
  pinned by a test). sn3's ramp from touchdown stays selectable (`TeacherRule(rule="sn3")`, `check_rise.py
  --teacher-rule sn3`) so the run at `28ba2df1` reproduces. What it implies: the teacher uses each floor's height
  before the leg touches it, which the robot can't sense until P6d's cameras, so P6c's student may copy it
  imperfectly before touchdown.
- **A posture servo with floors** (Nick 12-18: "add floors, keep posture-only too"): `check_rise.py --servo
  posture_floors` hands the posture servo the teacher's per-leg heights (`TeacherRule.heights`), so it follows the
  teacher's rule. Rods, read rate and gains are the posture-only servo's. `--servo posture` is unchanged.
- **The posture servo keeps its jump at the band edge** (Nick 12-19): the review asked for it to go; smoothed, the
  servo got worse on the random draws (above). The review's concern, verdicts inside their own noise, is met by the
  repeats.
- **Repeats** (`check_rise.py --repeats K`): the centre, the mount and every corner run K times, the contract's own
  draws (board phase, noise) differing between copies; the table reports a corner by how many copies miss. The
  privileged servo isn't bit-identical between copies either (GPU physics): over K = 4 its rise spread at most
  0.11 in and its tilt 0.02°, and no pass flag differed between copies.
- Defects 4 and 5: the same-seed table and the replay table (below).

**The rules Nick chose among** (scratch runs at `b0734ae4`, before the defaults changed; 256 random draws, the centre,
the mount and 162 corners, each × K; corners counted passing when every copy passes G2, G3, six-loaded and G4):

| servo | teacher rule | K | G2 (≥ 90 %) | G3 after lift-off (≤ 2 %) | not six-loaded (≤ 2 %) | G4 falls | centre tilt (≤ 4°) | corners passing | never lifted off |
|---|---|---|---|---|---|---|---|---|---|
| privileged | sn3 (the run at `28ba2df1`, G3 then from touchdown) | 1 | 89.5 % | 12.9 % | not measured (MR never touched down in 113 draws, the review) | 0/420 | 2.6° | 2 of 162 (old G3) | 1 |
| privileged | from the start | 4 | 99.6 % | 3.1 % | 0.0 % | 0/912 | 2.6° | 160 | 0 |
| privileged | contact search, 10 mm/s | 4 | 100 % | 11.7 % | 0.4 % | 0/912 | 2.6° | 161 | 0 |
| privileged | contact search, 30 mm/s | 4 | 100 % | 16.4 % | 0.0 % | 0/912 | 2.6° | 161 | 0 |
| posture with floors | from the start | 4 | 41.0 % | 17.6 % | 79.3 % | 43/912 | 2.6-3.2° | 156 | 121 |
| posture with floors | contact search, 10 mm/s | 4 | 39.5 % | 37.1 % | 78.1 % | 59/912 | 2.6-3.8° | 156 | 123 |

(The posture-with-floors rows used the smoothed band edge, since dropped.)

**The contact search, rejected:** a leg not yet touched down kept extending past q(h_lim), up to 100 mm, until it
touched; from there sn3's ramp blended to the floor offset. It failed G3 (11.7 %): in 25 of the 31 failing draws the
leg was ML, on a high floor (median offset -0.44 in), touched down at about 0.3 s and then lifted to its offset, while
MR, on a low floor (+1.9 in), was still searching (in 35 % of the failing draws it touched down only after
lift-off); the searching legs extend on top of the rise and lift the body early (lift-off median 2.6 s in the failing
draws). The 100 mm cap never bound: every leg touched down, the last at 5.9 s. A faster search (30 mm/s) lifted the
body earlier still (lift-off p10 0.84 s against 2.7 s) and G3 rose to 16.4 %, so no small change to its rate or cap
fixes it. The sketch is out of the code.

## Replays

PR B's `experiments/tools/duty_replay.py` (no load; not a fit), `results/replay/`:

- **The 12-17 yaw capture** (`2026-12-17-yaw-m1-pulses.candump`, joint 2.1, z5d120, `--counts-per-turn 981`): the
  same result as PR B's replay (identical pulses and priors): at duty ±0.15 the model's centre predicts no motion
  (under its dead band) and the log moved 8-10 counts, against the model's sign. The other three 12-17 captures have
  no SET_DUTY for joint 2.1 (the harness refuses them).
- **P3a sitting 1's SLA08 strokes** (joint 1.1, pot, VREF 1000 mV, duty ±0.5), at **2.96 and 3.00 counts/mm, marked
  measured and unverified** (P3a's record held the SLA08's scale): run 11 (`000007`, Y17), runs 1-3 (`000008`: Y18b,
  Y18c, PS1). The run logs stay on the bench Orin, which this PR's sessions don't reach, so
  `scripts/p3a_strokes_runlog.py` **reconstructs** run-log folders (`results/replay/p3a_runlogs/`) from the desktop's
  evidence (`~/krabby/desk-e2e/p3a-s1-bench-20261218/`; the folders' `frames.log` are git-ignored, so the script rebuilds
  them from that evidence; their manifests are kept): SET_DUTY from the stroke tool's leg windows, TELEMETRY and
  STATUS from the sitting's extracted traces (4 Hz for run 11, 20 Hz for PS1) or the legs' end counts only (Y18b,
  Y18c). The stroke ends are censored (each leg stops at a switch, a target count or a pot reading 0), so the record
  compares mid-stroke speeds (PR #52's review, defect 5): the stroke tool's own figure, counts per second between 10 %
  and 90 % of the leg's travel on the full 20 Hz telemetry, against the law's steady no-load speed at duty 0.5,
  v_max (0.5 - d0) / (1 - d0):

  | stroke | + leg (counts/s) | - leg (counts/s) |
  |---|---|---|
  | run 11 (Y17) | 163.6 | 176.0 |
  | run 1 (Y18b) | 169.1 | 194.3 (a 34-count leg) |
  | run 2 (Y18c) | 162.2 | 172.6 |
  | run 3 (PS1) | - | 172.0 |
  | **the law at 2.96 counts/mm** | centre 169, slow corner 122, fast corner 296 | the same |
  | at 3.00 counts/mm | centre 171, slow 124, fast 300 | the same |

  The unloaded SLA08 runs at the law's centre: extending within 4 % below it, retracting 2-4 % above it (15 % on the
  34-count leg). The replay JSON and plots (`results/replay/*.json`, `*.png`) still carry the end-to-end counts beside
  the model's; read those as censored. The current readings sit between the low read scale and the centre.
  3.00 counts/mm moves the model by under 1.5 %.
- **PR B's synthetic desk-rig SLA08** in `duty_replay.py` (16.5 counts/mm) is unchanged: P3a PR 4's desk rig (2-594
  counts over 200 mm, dead zone at the minus end) replaces it only once PR #49 merges, and #49 is still open.

## Same-seed checks

With every new knob unset. `Isaac-Crab-Hex-Omni-Walk-Play-v0`, `student_play_hw1124.env`, H19 TDR `model_31990.pt`,
seed 4242, 64 envs. Only what was run (PR #52's review, defect 4: an earlier version of this table filled in a main
column for rows main was not run on):

| run | branch @ `466328e4` (phase 1) | branch @ `2c44f0a5` (phase 2) | main |
|---|---|---|---|
| 300 steps | `0dfcff5c5f566837` | `0dfcff5c5f566837` (and at review round 1's final head: `0dfcff5c5f566837`, 15 of 15 equal to main's) | `0dfcff5c5f566837`, @ `65168955`, run by PR #52's reviewer; 15 of 15 array hashes equal to the branch's |
| 500 steps, `KRABBY_PLAY_EPISODE_S=4` (128 resets) | `0d492c58fd3379f5` | `0d492c58fd3379f5` | not run |
| duty mode, pins off (`KRABBY_ACTION_MODE=duty`, 150 steps) | `eea0b74c42c2720c` | `eea0b74c42c2720c` | `eea0b74c42c2720c`, @ `65168955`, run in phase 1; 15 of 15 equal |

Each branch run matches the other branch run on 15 of 15 array hashes, and every module was imported from this
worktree. Main @ `0f31dc3b` (merged in at phase 2) differs from `65168955` only in a CI workflow (#48).

## With SLA08 leg slop (the SLA08 slop PR, 2026-12-20)

Branch `p6a2-sla08-slop` (cut from main @ `b3517f01`, main @ `fe0ed672` merged in). Plan:
`~/krabby/plans/orin-stand-net/P6-duty-retrain/SLA08-SLOP-PLAN.md`. Leg slop now runs on the SLA08 plant with its own
constants and through the drawn hip pins; this section re-runs the final check above with slop drawn from the
provisional bands (`band_table.SLOP_ENV`, `results/bands_draft.md`'s "leg slop" rows): kv 2500-10000 N/m and ratio
1/3-3 log-uniform, zeta 0.1-1, play 0-7 mm, yaw 15-40 counts, knee home +-20 counts, toe drop 0-5.5 in; no hip home,
no slew gate. `check_rise.py --slop --repeats 4`: the same 256 random draws, plus the centre, mount and corners
(the slop bands add 14 corners: 968 envs). The random envs keep the slop module's draws; the others sit at the slop
centres (kv 5000, ratio 1, zeta 0.5, play 3.5 mm, yaw 27, knee home 0, toe 2.95 in). The hover start is sn3's with
its hanging sag (the hover counts are the encoder pose; the physical joints carry each env's hidden offsets), and sn3's
own hw1124 slop values are not used. Seed 4242.

**Before the teacher fix the privileged servo failed G2 and G4 with slop. With the fix (Nick 12-20: "Fix it here",
then "run the extra round") and the scene lifted clear of the terrain (Nick 12-20: "Fix the scenario so we dont
have buried legs") it passes G2 (93.0 %), G3 (0 of 233 robots that lifted off), six-loaded (0.4 %) and the centre
tilt (2.7°) with slop, and fails G4: 2 of 968 envs fall, both corner-gap trips in the rise (-0.64 and -0.55 in, at
3.0° or less), which then lift off.** These are this band set's and this scenario's numbers, not the SLA08 robot's
limits (the bands are provisional; P6b owns them). Files: `results/check_summary_slop.md` and
`results/check_slop_{priv,posture_floors,posture}.json` (with the fix and the lift, except posture-only: no teacher,
run before the lift), `results/check_slop_{priv,posture_floors}_before_fix.json`,
`results/check_{priv,posture_floors}_teacher_fix.json` and `results/check_summary_teacher_fix.md` (rigid, with the
fix and the lift), `results/teacher_rounds.json` (every run of the fix, the controls, the rejected variant and the
lift, with each fall and the lifted-only counts).

| servo | legs | run | G2 rise ±1 in (≥ 90 %) | G2 and lifted off | G3 after lift-off (≤ 2 %) | G3 robots of those lifted | not six-loaded (≤ 2 %) | G4 falls | centre tilt (≤ 4°) | corners passing all | random never lifted off |
|---|---|---|---|---|---|---|---|---|---|---|---|
| privileged | rigid | #52 | 99.6 % | 99.6 % | 3.1 % | 8 of 256 | 0.0 % | 0 of 912 | 2.6° | 160 of 162 | 0 |
| privileged | rigid | first fix | 100 % | 100 % | 3.5 % | 9 of 256 | 0.0 % | 0 of 912 | 2.6° | 162 of 162 | 0 |
| privileged | rigid | the fix (`e8019685`) | 100 % | 100 % | 3.5 % | 9 of 256 | 0.0 % | 0 of 912 | 2.6° | 162 of 162 | 0 |
| privileged | rigid | **the fix + lift** | **100 %** | **100 %** | **3.1 %** | **8 of 256** | **0.0 %** | **0 of 912** | **2.6°** | **162 of 162** | **0** |
| privileged | slop | before the fix | 4.3 % | 1.6 % | 3.5 % | 9 of 53 | 19.1 % | 46 of 968 | 2.1-2.4° | 0 of 176 | 203 |
| privileged | slop | first fix | 100 % | 97.3 % | 5.9 % | 15 of 249 | 8.2 % | 14 of 968 | 2.7° | 167 of 176 | 7 |
| privileged | slop | the fix (`e8019685`) | 97.7 % | 93.8 % | 4.7 % | 12 of 240 | 7.0 % | 14 of 968 | 2.7° | 166 of 176 | 16 |
| privileged | slop | **the fix + lift** | **93.0 %** | **91.0 %** | **0.0 %** | **0 of 233** | **0.4 %** | **2 of 968** | **2.7°** | **175 of 176** | **23** |
| posture + floors | rigid | #52 | 62.5 % | 51.6 % | 60.9 % | 156 of 190 | 87.1 % | 59 of 912 | 2.6-2.8° | 137 of 162 | 66 |
| posture + floors | rigid | the fix (`e8019685`) | 97.3 % | 85.5 % | 75.0 % | 192 of 220 | 84.8 % | 66 of 912 | 2.6-2.9° | 130 of 162 | 36 |
| posture + floors | rigid | the fix + lift | 96.9 % | 86.7 % | 76.2 % | 195 of 222 | 83.6 % | 74 of 912 | 2.6-2.9° | 130 of 162 | 34 |
| posture + floors | slop | before the fix | 25.4 % | 8.2 % | 12.1 % | 31 of 49 | 86.3 % | 124 of 968 | 2.6° | 3 of 176 | 207 |
| posture + floors | slop | the fix (`e8019685`) | 70.3 % | 38.7 % | 23.8 % | 61 of 105 | 70.7 % | 142 of 968 | 2.6-2.7° | 163 of 176 | 151 |
| posture + floors | slop | the fix + lift | 52.7 % | 32.0 % | 17.6 % | 45 of 84 | 74.2 % | 123 of 968 | 2.6° | 173 of 176 | 172 |
| posture only | rigid (#52) | none | 64.1 % | 57.0 % | 58.2 % | 149 of 197 | 85.5 % | 69 of 912 | 2.4-4.4° | 103 of 162 | 59 |
| posture only | slop (before the lift) | none | 20.7 % | 8.6 % | 8.2 % | 21 of 54 | 79.3 % | 120 of 968 | 1.8-3.1° | 1 of 176 | 202 |

"Corners passing all" counts G2, G3, six-loaded and G4 in every copy. The gates are `check_gates.py`'s, unchanged:
G2 counts a robot whose belly never left the table if its rise error is within 1 in, and G3's share is of all 256
draws, counting only robots that lifted off (check_gates defect 1, out of scope). Beside them, for reading only: "G2
and lifted off" requires lift-off too, and "G3 robots of those lifted" gives G3's real denominator. The first fix's
posture + floors runs were stopped once its privileged run had tripped the stop rule. Posture + floors takes the
teacher's heights, so it gets the height loop too (a privileged signal: the true body height), which is why its G2
rose; it is reported, not required to pass, and its verdicts sit in its own noise (the lift moved its rigid falls
from 66 to 74 and G3 by 3 robots, with nothing buried before or after).

The rigid result against #52: with the lift, every gate equals #52's or is better: G3 is 8 robots, as in #52 (7 of them the
same; 9 before the lift, env 12 the one that left: the lift moves the rigid physics by float noise, since nothing on
rigid legs was buried but one pad by 0.19 in), and the two corners #52 missed now pass. The rise now ends on h_cmd (random rise error p50 +0.01 in,
against #52's centre -0.62 in): the height loop takes out the servo's lag too, and lift-off comes earlier (p50 4.6 s
against 6.1 s).

### Before the teacher fix: three parts of slop, each real, none a setup defect

Control runs, privileged servo, 64 random draws plus the centre, mount and corners once (`check_rise.py --slop
--slop-env ...`; `results/slop_controls.json`), before the scene lift (so pads could sit under the terrain; below). "Stiff" is kv 100 000 N/m, ratio 1, zeta 0.5:

| run | slop | G2 | G3 | not six-loaded | G4 falls | never lifted off | random rise error p50 |
|---|---|---|---|---|---|---|---|
| c1 | stiff, no offsets | 98.4 % | 7.8 % (5 of 64) | 0 % | 0 | 0 | -0.39 in |
| c2b | stiff + knee home | 100 % | 7.8 % | 0 % | 0 | 0 | -0.39 in |
| c2c | stiff + play + yaw | 42.2 % | 0 % | 0 % | 0 | 2 | -1.06 in |
| c2a | stiff + toe drop | 84.4 % | 81.2 % | 73.4 % | 11 | 2 | -0.48 in |
| c2 | stiff + all four offsets | 62.5 % | 48.4 % | 51.6 % | 13 | 9 | -0.80 in |
| c3 | soft springs only (the bands' kv, ratio, zeta) | 1.6 % | 0 % | 0 % | 0 | 30 | -1.96 in |

- **Setup ruled out.** c1 (slop armed, stiff, pins drawn, the sag start, the duty law on slop's gains) matches the
  rigid check (G2 98.4 % against 99.6 %; c1's G3 is 5 of 64 against #52's 3 on the same 64 draws, 2 of them
  common: a paired 3 to 5). So slop's gains on the implicit drives, the start path and the pins x slop maps are
  sound; the maps also have a unit test (a re-sync round-trips through each env's drawn pins). Over the neutral pose
  +-20°, the hip's rod arm is 0.89-1.11x nominal at the pin corners (one knob at an end) and 0.81-1.18x with all
  four knobs at an end together (arm squared 0.66-1.40x), well inside kv's 4x band. The floors are placed from the settled hover toes, so they include the sag and
  the toe drop (that matters below).
- **Spring sag (G2).** The privileged servo tracks q(h) in rod (encoder) space. At the centre it holds every rod
  within 3 mm of its target, the legs carry about 96 % of the weight, and the body sits about 2 in low: the springs'
  compression under the robot's weight. Over the random draws of the full run, the rise error plus weight / sum of
  the six kv has median -0.21 in (p10 -0.92, p90 +0.39), and 91.4 % of draws would be within 1 in after that
  correction; in c3, 100 %. At kv 5000 the sag is 2.05 in; at 2500, 4.1 in, more than the 2-4 in rise.
- **Toe-drop spread (G3, six-loaded, falls).** The toe drop is drawn per leg (0-5.5 in). The floors follow the
  dropped toes, so a leg that hangs lower gets a lower floor and the teacher's floor offset tells it to reach
  further, on top of the drop it already has: the teacher counts the drop twice and the high-drop legs take the
  load. In c2a every draw with a toe-drop spread over 3 in misses G3, six-loaded or G4 (54 of 54); in the
  not-six-loaded robots the least-loaded leg has one of the two smallest drops in 28 of 47, one of the two largest
  in 2.
- **Pin play (about 1 in of rise).** c2c: the rise comes out about 1 in short (play's dead band under load);
  the play corner at 7 mm misses G2 by 1.24 in.

### The teacher fix

Both on the `from_start` teacher (`duty_servo.TeacherRule`); the `sn3` rule is unchanged, for the record, and
`duty_servo.py` is imported only by this campaign's scripts and its unit test, so no default path moves.
1. **Floor offsets net of each leg's drawn toe drop** (`reset(..., toe_drop_m=slop.toe_in)`): `f_leg - (drop - mean
   drop)`, the floors seen from where the rods put each toe, so the hidden drop is no longer counted twice. Privileged
   (the drawn drop), as the floors already are.
2. **A height loop on the true body height** (`step(..., h_err=h_lim - h)`, h = h_start plus the belly corners' mean
   gap gain, as G2 measures the rise): an integral `I_h` per robot added to every leg's height, 0.5 /s at the
   0.109 s goal ticks (a 2 s time constant against the duty law's 35 /s), clamped at +-0.15 m (the whole robot's sag
   at kv 2500 is 0.10 m). It reads no kv, so a per-robot stiffness factor (P6b) needs nothing new. It runs only once
   the belly is off the table or the legs carry at least half the weight (`h_load_share` 0.5), so nothing winds up
   while the belly carries most of it; and until the belly first leaves the table it adds at most 0.05 m
   (`h_max_pre_lift_m`, the extra round).

Choices along the way (`results/teacher_rounds.json`):
- **The gate: 0.9 of the weight, then 0.5.** At 0.9, G2 was 84.0 % with 48 robots never lifted off: in 41 of them the
  legs carried 80-88 % of the weight, the rest sat on the belly, and the loop never started. At 0.5: G2 100 %, 7
  never lifted off, 14 falls (10 at 0.9). Rigid at 0.9: G3 8 robots, at 0.5: 9.
- **Before lift-off (the extra round): the tilt loop with the height loop, rejected; a cap, kept.** The first fix's
  falls included robots whose belly never left the table while `I_h` wound up to 76-149 mm and drove them over
  (12-19° of tilt). Option 1, sn3's tilt integral running whenever the height loop runs, made it far worse: 50 of 968
  falls, centre tilt 4.7°, 124 of 176 corners passing, with 41 corners tipping 15-17° once lifted.
  On the table the body cannot level, so the integral (which also sees the table's own 2-3° pitch) winds to its
  +-40 mm clamp and levers the robot over once it lifts (our reading of the traces). The fallback, `I_h` capped at
  0.05 m until the first lift-off, keeps 14 falls, but different ones: envs 7 and 64 (driven over while belly-down)
  no longer fall, and 183 and 226 now stay on the table and trip G4's corner gap in the duty-0 settle (the cap's cost;
  env 51 also never lifts and trips, already in the rise, as it did in the first fix at -0.68 in). It also lowers
  G3 (5.9 % to 4.7 %) and six-loaded (8.2 % to 7.0 %), at the price of G2 (100 % to 97.7 %) and never-lifted (7 to
  16), including the kv-lo corner (all six legs at 2500 N/m: 4.1 in of sag plus the play, more than the ramp's 3 in
  plus the 2 in cap) in 3 of its 4 copies.

Controls of the first fix (gate 0.9; 64 random draws plus the centre, mount and corners once), privileged servo:

| run | before the fix: G2 / G3 / not six-loaded / falls / never lifted | first fix |
|---|---|---|
| c3, soft springs only (isolates the height loop) | 1.6 % / 0 % / 0 % / 0 of 234 / 30 | 98.4 % / 0 % / 0 % / 0 of 234 / 1 |
| c2a, stiff + toe drop 0-5.5 in (isolates the netting) | 84.4 % / 81.2 % / 73.4 % / 11 of 230 / 2 | 100 % / 37.5 % / 12.5 % / 9 of 230 / 0 |

The height loop takes out the sag; the netting fixes the rise with uneven toes, but load sharing across legs whose
drops differ by up to 5.5 in stays poor (c2a's G3 37.5 %), and 8 of c2a's 9 falls are corner-gap trips of 0.53-0.91
in at 4.4° or less.

### Buried pads and the scene lift (Nick 12-20: "Fix the scenario so we dont have buried legs")

Before the lift (run `round2_cap_slop_priv`, `e8019685`), most slop robots stood partly on the rough terrain, not on
their pads. `check_rise.py` records, diagnostic only, each phase's lowest belly corner and when, the corners and the
legs' load at the start, and the terrain under each toe at the floors' placement.
- **Why the pads were buried.** sn3's floors sit a per-leg clearance (0-2.5 in) below the hanging toes after the
  settle. Rigid, the hanging toes were at least 0.79 in above the terrain, and one pad of 912 envs landed under it, by
  0.19 in (env 226, a pass in #52). Slop's toe drop lowers every hanging toe by its drawn drop, so the drop's size
  against sn3's clearances put pads under the terrain: 943 of 968 envs (1755 legs, up to 4.2 in), among them 707 of
  the 712 centre, mount and corner envs, whose drop is a uniform 2.95 in (no spread at all). Those legs stood on the
  terrain, higher than the floor the teacher was given, by an amount it never saw. Over the random draws the buried
  legs, G3 and not-six-loaded rise with the mean drop's quartile (buried legs 72 / 112 / 142 / 173; G3 1 / 1 / 4 /
  6; not six-loaded 1 / 2 / 7 / 8), and not with the toe-drop spread's (falls 3 / 4 / 1 / 5 by spread quartile).
- **The lift.** `SCENE_LIFT_M` = 0.25 m on sn3_kit's ground reference (the highest terrain point + 0.06 m): the table,
  the robot's start and the pads all sit relative to it, so only the terrain moves out of reach. A runtime assertion
  stops the run if any pad top or settled toe is within 1 in of the terrain under it (corrected in P6b PR 1: it
  checked one ray under each toe's xy, not the terrain under the pad's footprint; P6b PR 1 removes the pads, the lift
  and the assertion with them); sn3's clearances (touching is not buried) and every gate are unchanged. With the lift: every pad top at least 4.5 in and every settled toe 5.2 in
  above the terrain with slop (9.6 and 10.6 in rigid).
- **The rocking belly.** The table is 20.5 in wide, the belly 48 in, so a belly side can dip below the table-top
  plane without touching anything; G4 counts a corner past -0.5 in as a fall. Before the lift, buried pads rolled
  the belly over the edge: 6 of the 14 falls (over all 968 envs) were rise-phase trips of -0.50 to -0.72 in at 3.2°
  or less, each with 1-3 buried pads, and 3 started tipped because the settle put toes on the terrain. With the lift
  the rise-phase lowest corner has median -0.01 in with slop over all 968 envs (-0.02 in rigid, all 912); over the
  256 random draws alone, -0.14 in with slop (-0.10 in rigid). (Population named in P6b PR 1; the earlier text gave
  the all-env medians without saying so.)
- **The falls, net** (P6b PR 1's correction; #54's description said the lift "removes 12 of the 14 falls"): 13 of
  the 14 falls at `e8019685` (envs 13, 32, 51, 81, 88, 135, 174, 181, 183, 186, 226, 229, 244, 439) are gone with the
  lift and 1 is new (env 249), so 14 became 2: env 81 stays, env 249 is new.

### What is left with slop (this band set and scenario)

From the lifted run (`round3_scene_lift_slop_priv` in `results/teacher_rounds.json`):
- **2 falls**, both rise-phase corner-gap trips with no pad near the terrain: env 81 (-0.64 in at 11.1 s, 2.6°) and
  env 249 (-0.55 in at 11.9 s, 3.0°); both then lift off (14.2 and 16.6 s). The narrow table and G4's corner gap;
  reported, not changed.
- **23 of 256 random robots never lift off**, `I_h` at the 0.05 m pre-lift cap in all 23 (the first fix, without the cap,
  had 7). One side of the belly stays on the table (the corners' mean gain p50 1.1 in against 3.1 in for the rest); they have more sag (weight / sum kv, p50 1.91 in against 1.73) and smaller rises (p50 2.4 in against 3.1).
  18 of them miss G2 by 1.0-1.9 in; the other 5 pass G2 without lifting. The kv-lo corner (all six legs at
  2500 N/m) is one of them in all 4 copies (-2.7 in) and is the only corner that misses. The cap's cost: 7 robots
  more than at `e8019685` (16), whose buried pads had held some robots higher. A run with the cap off is Nick's call.
- **G3 0 of 233 lifted robots; not six-loaded 1 robot** (env 34, after lifting off).
- Whether any of this would change #52: no (the rigid row above).

### The bands against the robot's construction (a fable·high check, 12-20; P6b owns the bands)

`~/krabby/plans/orin-stand-net/P6-duty-retrain/SLA08-SLOP-BANDS-CONSTRUCTION-CHECK.md`. The ranges mostly fit; the draw
structure does not. The give is in pins and bolts in plywood, the same hardware on all six legs, so there should be
a per-robot common factor (stiffness, lash, toe offset, pins), and the legs should differ from each other far less
than independent per-leg draws make them. Three findings bear on this check:
- **Toe drop is too wide per leg.** 0-5.5 in per leg against a common 0-3 in and about +-1.5 in leg to leg (the
  toe-drop spread is 4.1 in at the median draw); the 5.5 in corner is past the whole-robot range. The buried pads
  came from the drop's size against sn3's floor clearances, not from the spread (above), and the scene lift
  removed them.
- **Hip pins are too wide per leg** (+-1.5 in of `d` per leg against plates cut from one file to 1/8 in, and a
  common offset a calibration removes): more leg-to-leg spread on top of the toe drop.
- **Lash is counted twice.** The measured 1.5 in secant includes the lash, which play also draws: the centre robot
  sags 2.3-2.6 in against the 1.5 in measured, so the height loop and the never-lifted counts face more sag than
  the robot has.
So the bands probably inflate the never-lifted count here; the check runs them unchanged.

### The duty law on soft legs (#45's load-loop checks)

`scripts/slop_load_loop.py` → `results/slop_load_loop.json`. #45's acceptance runs on the SLA08 plant in duty mode
(no pins, no contract), 64 envs, every hip law call traced per substep, slop armed at the four stiffness corners
(kv 2500 / 10000 x ratio 1/3 / 3, zeta 0.1, no offsets).
Terminations are off (a 60 s time-out only, as in `check_rise.py`); the first run left them on, and 5 robots were
reset mid-trace (envs 0, 1, 18, 19, 27, all at kv 2500 x ratio 1/3), which hid what follows. No robot resets now.
- **(a) Load trace settles** in 7 of 8 groups (corner x hip duty 1 / 0.4): no sign flip, no assisting read, current
  steps over 3 A in 0.17-0.31 % of substeps, the last second's read steady (substep change median under 1 N, p99
  under 9 N) and the law's speed on its line (p90 deviation 0-1.6 % of v_max). **The eighth, kv 2500 x ratio 1/3 at
  duty 1, does not settle: both robots collapse** (the body 445 and 464 mm down, still moving 244-379 mm in the last
  second), with 1.5 % sign flips, 17.7 % assisting reads, a 4.6 kN load swing and #45's D1 signature (successive
  changes over 50 N with opposite signs) on 0.75 % of substeps, 0 in every other group. Our reading: the softest knee
  (ratio 1/3 puts the knee's rod stiffness at a third of the hip's) folds under the hips' push, and the load loop
  then sees a falling robot.
- **(b) Duty-0 hold:** no hip pegged above 5 kN and no hip chattering (law speed over 50 mm/s on more than half the
  last second's substeps) in any of the 8 groups. #45's third criterion, no robot sinking more than 10 mm from 0.5 s
  to the end, fails in 31 of 48 robots; it is #45's stiff-leg threshold and is left as is (Nick decides). By corner
  (median sink over the run; robots sinking more than 10 mm between 2.5 and 4.5 s, of 6):

  | corner | drawn creep | forced creep (2e-5..5e-5 m/s/N) |
  |---|---|---|
  | kv 10000 x ratio 3 | 2.7 mm; 0 | 2.2 mm; 0 |
  | kv 10000 x ratio 1/3 | 10.9 mm; 0 | 36.2 mm; 3 |
  | kv 2500 x ratio 3 | 39.7 mm; 0 | 43.6 mm; 0 |
  | kv 2500 x ratio 1/3 | 50.9 mm; 2 | 80.7 mm; 5 |

  At ratio 3 the sink is the springs settling (about weight / sum kv), done by 2.5 s to within 10 mm. At kv 10000 x ratio 1/3
  three of the six forced-creep robots still sink more than 10 mm between 2.5 and 4.5 s: hip creep under load, not
  spring settle. #45's cross-check (`creep_check_2p5_to_4p5s`): the law's traced hip speed equals the creep the law
  predicts at the read load, creep (|F| - hold), to 0.03 %, and the body sinks 3.8-5.4 times as fast as the hips creep
  at kv 10000, near the leg's lever from rod to body height (hip Jz / rod arm, 3.4-3.6 at the neutral pose). At kv
  2500 x ratio 1/3, three robots (envs 18, 19 and 27, the ones the first run reset) sink 195-285 mm late, at 16-32
  times their hips' creep: the legs folding, as in (a), not creep.

### Same-seed checks (this branch)

These ran before the teacher fix and the scene lift; `duty_servo.py` is imported only by this campaign's scripts and
its unit test, and `check_rise.py` and `slop_load_loop.py` are campaign scripts, so neither can move them.

`student_play_hw1124.env`, H19 TDR `model_31990.pt`, seed 4242, 64 envs, every module from this worktree:
- 300 steps: 15 of 15 arrays equal to main's (obs `0dfcff5c5f566837`);
- 500 steps, `KRABBY_PLAY_EPISODE_S=4`: 15 of 15 equal (obs `0d492c58fd3379f5`);
- duty mode, pins off, 150 steps: 15 of 15 equal (obs `eea0b74c42c2720c`);
- slop armed on hw1124 (every slop knob, gate and rod obs included; 500 steps with resets, 130 dones): 15 of 15
  equal to the same run on main @ `b3517f01` (obs `4f3e4a542c7270f0`).
