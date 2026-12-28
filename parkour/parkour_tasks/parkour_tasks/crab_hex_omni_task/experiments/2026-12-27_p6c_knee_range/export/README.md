# The fine-tuned stand network, exported

`../head/model_ft60.pt` for the robot's Orin, made and checked the way P6c's was. `../../2026-12-22_p6c_stand_net/export/README.md` says what each file is,
what the check covers and what it doesn't. This page has only what differs.
**It has not run on an Orin, and it is not the stand network of record.**

## Run the check

```bash
python check_export.py
```

**On this desktop, 2026-12-28: pass** (Python 3.10, numpy 2.2.6, onnxruntime 1.23.2). The front right knee is held in all three recordings: its lower limit
is at 498 to 520 counts from the uncurled end.

| Recording | Ticks built / missed | Stops | Worst duty error (at most 1e-4) | Worst observation error (at most 1e-6) |
|---|---|---|---|---|
| `plain` | 2,761 / 37 | 0 | 7.3e-06 | 5.9e-08 |
| `missed_ticks` | 2,699 / 121 | 0 | 8.1e-06 | 5.8e-08 |
| `stop_and_restart` | 3,218 / 37 | 832, all the simulator's | 1.3e-05 | 6.9e-08 |

## The trained ranges that changed

From the draws of all 60 rounds. The runtime refuses to start on a calibration outside them.

| Per robot | P6c's export | This one |
|---|---|---|
| Knee lower limit, from the uncurled end | 49 to 216 counts | **-48 to 803** |
| Knee upper limit, from the uncurled end | 1,330 to 1,506 counts | **1,236 to 1,603** |

The other ranges are the same to within a count or a few percent; `contract.json` has them all. The hips' limits are in mm from each hip's own ends: 25.0 to
44.6 for the lower and 172.3 to 202.0 for the upper (P6c's list, item 8).

- **The front right knee's limits (P3b2) pass,** by its measured travel (498 and 1,448 counts) and by the assumed one (546 and 1,496).
- **Its saved current limit doesn't:** 400 mV, where training had 1,000 to 3,000 mV.

## For P6f

P6c's list still holds, except:

1. **Its items 2 and 3, the flags:** a hip upper-limit or knee limit flag coming on now moves no duty, and neither do the knee limits. So the network can't steer
   clear of a limit, and stopping when a joint pushes into one is all P6f's. Only the yaw duties are still `never_changed`.
2. **Its item 4, the knee limits:** P3b's 50 counts inside each end now pass with room at both ends.
3. **Its item 5, the knee's home, matters more.** The check can't see a wrong home. Training had it up to 10 mm off, and the front right's two known errors add up to more than
   that. So measure each knee's travel first, and use it to work out `home_count`.
4. **Its item 1, a joint at its duty cap for over 1 s:** in a 60 s hold it would stop 104 of 256 robots with this network.

And two results on the robot's hips (`../../2026-12-28_p6_hip_ends/RECORD.md`):

5. **Ask for 0.24 in more height than you want: add it to `rise_in`.** With 0 to 2 mm of hip play the network stands about 0.47 in (12 mm) low, and 686 of 768 robots
   finish within 1 in, where 693 were asked. Asked for 0.24 in more, 723 do, with 5 falls, and every seed is over Nick's 231. Good hips show 0.4 to 1.5 mm of play
   with no load. If the robot's have more, up to training's 8 mm, the extra height still does no harm: 720, by arithmetic, not a run.
6. **With every hip as coarse as the middle right's (MRHL, 427 counts fully out; on the front left until 12-28) it holds up:** 699 of 768. But 24 more of the 768 robots would stop with a hip in its dead
   zone, since 30 counts is 13 mm on that pot.

## How it was made

`record_export.py --what goldens --knee-set fr` and `--what ranges`, then `build_export.py`, all in `../../2026-12-22_p6c_stand_net/scripts/`.
