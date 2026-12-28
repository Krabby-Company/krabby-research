# P6c's stand network, exported (gate G4's desk half)

`../head/model_150.pt` in a form the robot's Orin can run, and a check that the Orin computes the simulator's duties.
**It has not run on an Orin, and it is not the stand network of record.**

| File | What it is |
|---|---|
| `stand_net.onnx` | The network, unchanged. 2,635 inputs (its scaling is inside), 12 duties before the cap, float32, opset 17. |
| `contract.json` | The observation contract, version 2 (`firmware/stm/obs_contract.json`), with this network's `trained_ranges` filled and four parts added: `network` (hashes), `outputs` (which joint each duty drives, the cap, yaws at 0), `command` (the height rule and its posture map) and `inputs` (each reading's training mean and spread). |
| `goldens.npz` | Three simulated table rises as the Orin would have received them, and what the simulator computed. |
| `check_export.py` | The check. |

## Run the check

```bash
python check_export.py
```

It needs numpy, onnxruntime, python-can and cantools, and uses the `firmware` package of the checkout it sits in. Exit code 0 is a
pass. Each tick goes the robot's way: decoded board signals and IMU samples, `robot_state()`, `ContractBuilder`, the network.

**On this desktop, 2026-12-25: pass** (Python 3.10, numpy 2.2.6, onnxruntime 1.23.2: the versions P1 ran on the bench Orin).

| Recording | Ticks built / missed | Stops | Worst duty error (at most 1e-4) | Worst observation error (at most 1e-6) |
|---|---|---|---|---|
| `plain` | 2,761 / 37 | 0 | 7.2e-06 | 6.8e-08 |
| `missed_ticks` | 2,699 / 121 | 0 | 6.9e-06 | 6.0e-08 |
| `stop_and_restart` | 3,218 / 37 | 628, all the simulator's | 7.8e-06 | 6.7e-08 |

The board's smallest duty step is 1e-3. A tick takes 0.4 ms here, builder and network together.

It fails, as it should, with two legs swapped (in the tests), and in one-off trials with the IMU slots swapped, missed ticks built, no
fresh start after a stop, memory snapshots 39 ticks apart instead of 40, and the height command 0.1 mm off.

**What it doesn't cover:**

- Decoding raw CAN bytes: it starts from decoded signals.
- A yaw's `homed_this_boot`, which the robot can't report until P3d: the check sets it.
- **A robot whose constants differ from nominal.** All three recordings have the nominal pot ends, counts/mm, yaw period, homes, yaw centres
  and IMU mounts, so a builder that ignored the calibration's own would still pass. `test_obs_contract_builder.py`
  covers those: it varies the pot ends, counts/mm and yaw period leg by leg, and the knee homes, the yaw centres and direction and an IMU mount.
- A yaw duty other than 0: it is 0 on every tick of the recordings. `test_obs_contract_builder.py` covers how it is read.
- **Stops other than the hip pot's dead zone**, such as a stale board or IMU: none was in any of the 64 rises.
- **A restart as the robot would have it.** The simulator kept driving through `stop_and_restart`'s stops, and that moved the hip out of its dead
  zone. On the robot a stop means no duties, so it stays stopped.
- A hip upper-limit or knee limit flag that is on: none was in any of the 64 recorded rises. `test_obs_contract_builder.py` covers how they are read.

## The trained ranges

The runtime refuses to start on a calibration outside them. They come from the draws of all 150 training rounds of 960 robots,
repeated from their seeds; rounds 1 and 150 gave exactly the robots the training's own start gives. A constant drawn straight from a
band has the band's ends; one worked out from several draws has the lowest and highest value training had (`source` says which).

| Per robot | Accepted |
|---|---|
| Hip limits, from fully in by the hip's own pot ends | 24.7 to 44.6, and 172.0 to 202.0 mm (75 to 134, and 511 to 600 counts of a 2 to 594 pot) |
| Knee scale | 10.547 to 10.653 counts/mm |
| Knee limits, from the uncurled end | 49 to 216, and 1,330 to 1,506 counts |
| VREF: hip, knee, yaw | 2,425 to 3,000; 1,000 to 3,000; 1,697 to 2,545 mV |
| Duty cap | 0.7 to 1.0 |
| Yaw period, and its arc's ends from the centre | 961 to 1,002; -312 to -261 and 262 to 312 counts |
| IMU mounts | within 1 deg in roll and pitch, 2 deg in yaw |

The rest (stall readings, hip pins, the crank ratio) are in `contract.json`. **A hip's pot ends aren't held to training's** (0 to 6 and
570 to 618 counts in `contract.json`): since 12-28 they only have to be ones an SLA08 can have, 0 to 20 counts fully in and 400 to 650 of
travel (`../../2026-12-28_p6_hip_ends`). The network never sees them, only the rod lengths worked out from them.

## For P6f

1. **Nick's open decision:** the planned stop for a joint at its duty cap for over 1 s. In the simulator it would stop 84 of 256 robots with
   this network (`../RECORD.md`).
2. **Decide what to do when a hip upper-limit or knee limit flag comes on.** They were off through training's first round, which fixed the input
   scaling, so one coming on reads as the largest value an input can have. In a test on average inputs, one such flag on for 11 ticks moved the
   12 duties by 0.4 to 1.9 on average (1.0 is full throttle). They did come on later in training, but how often wasn't logged, so whether that
   response is right isn't known. DESIGN's stop covers only a joint pushing into its limit.
3. **Stop when a `never_changed` input changes:** the yaw duties (always 0) and the RR hip's upper-limit flag. The network's weights on them are
   still random. In the same test they moved the duties by 0.03 or less on average.
4. **Knee limits 50 counts inside each end (P3b's) pass by one count at the uncurled end** (49 is the least). At the curled end they pass only if the
   knee's travel is at most 1,556 counts; P3b accepts 1,479 to 1,638 and expects about 1,545.
5. **The knee's home:** this contract counts from the uncurled end. P3's home is the curled end, so `home_count` is that count minus the travel.
6. **The IMUs** report in the frame `body` (P2b). The robot's calibration must name `body`, with the mounts at 0, not the contract's nominal names.
7. **Yaws near square before the start.** At the joint, training's readings had a spread of 0.4 deg.
8. **The hips' ends and limits** (`../../2026-12-28_p6_hip_ends`). Since 12-28 the runtime compares the limits in mm from each hip's own ends, and
   refuses an upper limit that isn't inside the hip's own upper end. What is left for P6f:
   - **Set each hip's limits in mm: about 30 above fully in and 10 below fully out.** P3's 50 counts inside each end would put the lower one 16 to
     24 mm above fully in, and the check would refuse it.
   - **Take the limits from what the board has saved,** not from the calibration file.
   - **Before the first stand, compare each hip's length on screen with a tape.** Ends and limits both worked out from the same wrong counts pass
     the check, and could be up to about 30 mm off.
9. **Run this check on the Orin,** on the onnxruntime build the HAL will use.

## How it was made

`../scripts/record_export.py` reads the simulator twice (seed 4250 for the rises: no training or scoring used it) and `../scripts/build_export.py`
makes the three files. `check_rise.py` refuses to run from a folder under the shared checkout, so use a worktree elsewhere.
