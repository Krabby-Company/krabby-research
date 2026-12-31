# Literature review: network memory for policies with depth cameras (type, length, contents, refresh, training) -- mapped to the Krabby campaigns

*2026-12-30. Prepared after the stand network of record (P6c), its hunting pilots, the paused stand-with-depth draft
(P6d) and the walking student's Task 4, S81, fault-injection and HW1124 records, to choose memory designs to test in
simulation for the stand and the walker. Every external citation below was opened and checked against its claim: most
in a separate verification pass, the rest ([13], [61], [73] and the memory figures of [21]) after the text was written.
An independent check of the finished text then raised 18 findings, and all are settled here. Corrected the same day:
the raw 60 s hold shows the stand's drift is mostly not explained by its memory running out (§1, item 1). Claims that failed as first
worded are used only in corrected form (appendix). Many sources are 2026 preprints without peer review.
Everything recommended is simulation, plus inference timing on the Orin with no motors.*

## 1. The problems this review targets

Restated from the campaign ledgers so this document stands alone. "Memory" means anything a network uses that is not
in its current sensor reading. "Duty" is the raw motor command. A "rod" is one leg actuator.

1. **The stand's long memory works, but a sliding one forgets.** The stand network is a plain feed-forward network:
   2,635 inputs, 512/256/128 units, 12 duties, no cameras [62].
   - Its memory is the last 0.2 s in full plus 50 snapshots 0.8 s apart, reaching back 40 s, 29 numbers each [62].
   - Offline, 0.2 s of history knew the body height for 79 % of unseen robots. With 40 s added it was 96 %. With an
     assumed 10 mm height sensor, 0.2 s alone gave 97 % and 0.2 s + 40 s gave 100 % [62].
   - In closed loop, 704 robots at set points of the design range were held for 60 s. Within 1 inch, as one-second
     means inside that hold: 693 at 5 s, 675 at 20 s, 616 at 30 s, 565 at 40 s, 574 at 50 s, 552 at 60 s. The ledger's
     own end-of-hold count is 550. The teacher kept all 704 [62]. A later fine-tune on wider knee ranges, now the exported
     network, sinks more: 692 at 5 s and 429 at 60 s with all six knees held [74].
   - **The varied robots, which the bar counts, don't sink:** 247 of 256 within 1 inch after 5 s, 241 after 15 s, 240
     after 60 s [62]. The exported network's went from 240 at 5 s to 234 at 60 s [74]. The 704 are near-copies of one
     mid-range robot and drift down together, so a small shift moves many of them past 1 inch at once.
   - **Memory running out is at most part of that drift.** The 704 rise for about 15 s, so the rise starts leaving the
     40 s memory 25 s into the hold and the lift-off at about 31 s. In the exported network's raw hold the median
     drift is 0.53 inch between 5 and 60 s. 36 % of it is over by 20 s, before any of the rise has left, and it doesn't
     speed up afterwards [74]. An earlier version of this review blamed the memory for most of it.
2. **The stand's memory feeds hunting.** Hunting is rapid reversal of the duty. The network reverses 117 times a
   second; its teacher's label on the same ticks reverses 2.1 times [62].
   - Holding one input group still for one tick undoes part of it: all currents 53 %, the whole 40 s memory 47 %, own
     past duty 42 % [62].
   - Freezing the memory between snapshots, with no retraining, cut reversals to 61 a second. It cost 9 robots of 242
     within 1 inch, and worst tilt went from 9.0° to 14.3° [62].
   - A penalty on duty change under sensor-sized input noise cut reversals to 37 a second in a full run. That run
     missed the bar: two robots passed 15° [64].
3. **The stand must survive losing its cameras.** The project decision is a shorter memory with depth images in place
   of the 40 s memory, after real depth recordings. A short memory cannot look back to lift-off if both cameras drop
   out later [65].
4. **No walking test has yet shown a need for the cameras.** The walking student encodes four depth images at 10 Hz
   into a 512-unit GRU (a recurrent network with a fixed-size state) and trains through 24 encodes, 2.4 s [66].
   - Best depth, blind and scan-fed policies scored alike on every Task 4 row (for example 0.80/0.84/0.81 on hard
     field terrain). The depth gain was +0.015 against a required 0.069 [67].
   - On the current camera rig, camera use measured −0.007 with a standard error of 0.025 [68]. It has not been tested
     on the student of record [69].
   - Zeroed images cost 0.29–0.44 on ledges and pits; freezing the three small side and rear cameras cost at most
     0.09. A frozen front camera was never tested, so lost terrain information and unfamiliar input are not separated
     [70].
   - The student's input still includes the simulator's true body velocity, which the robot has no sensor for [66]. That
     makes it easier to line up old views with the body, so a memory result with it in may not carry over.
5. **The walker is slow.** At 0.22–0.25 m/s, 2.4 s covers about 0.6 m. Ground seen ahead reaches the rear feet 1.0–1.5
   m later, about 4–6 s (an estimate made for this review).
6. **Compute.** One stand network took 13.6 h [62]. The walking student costs 3.6 GPU-hours per 1,009 iterations and
   11.8 GB of a 16 GB card [68]. No ledger read for this review gives an Orin timing for either network.

**The short answer.** **STAND:** keep 0.2 s of dense history. Replace the sliding 40 s record with about 1 s of depth
from both side cameras, each with a valid flag and a frame age, plus a small *latched* record: values written at
lift-off and at the last good height reading, and unchanged between writes (§5, §7). **WALKER:** the evidence does not
pick a winner, so test two things against today's GRU. One is the same GRU with its gradients clipped, trained through
6.4 s instead of 2.4 s, with a training-only task of reconstructing the ground under the middle and rear feet (§3, §4).
The other is a different kind of memory, attention over a 10 s list of past encodes, in the same first round (§2).
Before any walker run, build a test that needs memory, because no current row is known to need the cameras (§11). No
source studies a slow, heavy hexapod, raw duty on self-locking rods, or a minutes-long loaded stand, so every transfer
below is an inference.

## 2. How far back each memory type really reaches

**Key papers:** Luo et al. [1]; Forget-Me-Not [2]; Bakija et al. [3]; Ságodi et al. [4]; Buitrago Ruiz & Gu [5]; Zhang
et al., inertial odometry [6]; Parkour in the Wild [7].

- **Fixed-size states fade with recall time.** A quadruped with only a front camera walked 10 s forward, then 10 s
  back over the same ground. Success at the easiest level was 90.1 % for DeltaNet (linear attention that overwrites
  old entries), 57.1 % for a size-matched LSTM and 28.9 % for a Transformer-XL. Doubling the recall dropped DeltaNet
  to 49.0 % and the LSTM to 20.6 % [1].
- **The authors blame the Transformer's short window:** 4.8 s against 6.4 s for the others, limited by GPU memory. They
  did not test that by changing it [1]. In Forget-Me-Not the order flips. With only the backbone swapped, at 10 remembered stones, a 20 s
  Transformer-XL kept ≈89 %, DeltaNet ≈74 %, Mamba-2 ≈64 %, a GRU ≈14 % (read from a plot) [2].
- **Pinned entries last longest.** Forget-Me-Not keeps chosen, pose-tagged past entries. It avoided a remembered
  obstacle in nearly 100 % of episodes over two minutes after last seeing it. With a plain 20 s window it fell to zero
  by 73.5 s, and without the selection or the pose tags also to zero. A GRU in the same place still avoided it in about
  53 % at 133.5 s, so a carried state outlasted a sliding window, and pinned entries outlasted both [2].
- **A recurrent hold is learned, not guaranteed.** Trained GRUs and LSTMs hold an analogue value only approximately,
  and equal error at the training length does not predict error beyond it [4]. In a 30-seed test of holding one cue,
  only a fraction of GRUs held indefinitely; a register with a "do not write" action holds by construction [3]. That
  cue was discrete, not a height.
- **A sliding window forgets at its edge.** An inertial odometer with 10 s of history stalled at 12.4 m of an 18.0 m
  lift ride; with 60 s it read 18.2 m. Hiding the onset of the motion cut its speed estimate by 74 % [6].
- **Aged starting states help, in language-type sequence models.** Starting training from real final states of other
  sequences extended how long they worked; plain noise failed on larger models. Simply carrying the state between
  training chunks, which the walking student already does, did about as well. No GRU, LSTM or robot policy was tested
  [5].
- **Updating every tick can erase.** One LSTM policy hit a box after standing near it for a few seconds; the authors
  blame the per-tick update, from one anecdote [7].

**What it means here.** The stand's record is a sliding window, and the event it needs is the lift-off. The inertial
result is the closest published match to a window losing its reference. A longer window moves the edge; a latched entry
removes it. Whether that also stops the set-point robots' drift isn't known (§1). The
walker needs about 4–6 s. In the closest study two memories trained on the same 6.4 s window still differed, 90.1
against 57.1 % [1], so window and type both have to be tested. These robots are light and fast.

## 3. The gradient window, not only the memory size

**Key papers:** Extreme Parkour [8,9]; WMP [10]; Bank et al. [11]; Miki et al. 2022 [12]; Agarwal et al. [13]; Ni et
al. 2022 [14].

The gradient window is how far back training sends the error signal. A GRU's state lasts longer than that, but nothing
teaches it what to keep.

- **The walker's 2.4 s is inherited.** The same 24 encodes, 512 units, learning rate 1e-3 and actor-only gradient
  clipping are in the public Extreme Parkour code [9], written for a much faster robot.
- **The only direct sweep favours longer, weakly.** WMP found 1 s segments sufficient, because what was seen 1 s ago
  is already underfoot. Return was flat from 1 to 3.2 s and best at 6.4 s (≈35.0 against 34.2), with no error bars
  [10]. That reasoning depends on speed; here 1 s is under 0.25 m.
- **Map error agrees.** At 10 Hz, a GRU trained on 3.2 s windows had about 30 % lower height error than on short ones,
  with little more at 6.4 s [11].
- **Good systems used short windows too:** 0.2 s [12] and 0.48 s [13]. The best length is task-specific [14].

**What it means here.** 24 encodes cover 0.6 m, 64 cover 1.5 m (the top of the estimated recall distance) and 120
cover 2.8 m. The image layers are what cost memory. Stop the gradient at the camera encoder and keep each frame's
32-number code, and 120 encodes should fit a 16 GB card. Run-time cost does not change.

## 4. Teaching the walker's memory what the ground looks like

**Key papers:** Yu et al. [15] and START [16] (one line of evidence); LoNG [17]; RPL [18]; SRU [19]; NVM [20]; SOLE
[21]; Zhang et al. [22]; Fankhauser et al. [23]; Plozza et al. [24].

- **Reconstruction helps in most tests.** Removing it from LoNG cost 3.5 points of success (95 % interval 1.3 to 5.8)
  and added 3.8 points of falls [17]. On a real quadruped, START passed 19 of 20 trials against 10 of 20 for an
  implicit GRU [16]. START's policy reads the map at run time; LoNG's result is the cleaner evidence for a training
  target.
- **The clearest contrary result is confounded.** In a second simulator, RPL's CNN + Transformer passed 10/10 and
  10/10, its CNN + RNN 5/10 and 5/10, and its U-Net with reconstruction 1/10 and 0/10. The last could not use the
  camera masking the others trained with [18].
- **Carried state sees behind the camera.** LoNG's height error on unseen cells was 5.8 cm with carried state and 14.8
  cm from a blank one [17]. SOLE's 2 s memory raised success from 84.2 % to 88.9 % with depth alone [21].
- **Plain recurrence is weak at moving old views with the body.** Adding a learned spatial transform raised a GRU from
  61.0 to 75.2 % and an LSTM from 63.5 to 76.5 %. The task was navigation, and failed GRU runs were left out [19].
  Warping past features by body motion gave 14.4 against 2.2 on stepping stones, but tied on stairs [20].
- **Explicit maps depend on odometry.** SRU beat a mapping baseline 78.3 to 60.4 % [19]. A map-fed policy fell from
  51.7 to 24.3 % as odometry noise grew [25]. The map under the robot grows uncertain while it steps in place [23].
  Rear and belly range sensors cut map error by about 29 % with poor odometry and not at all with perfect [24].
- **Map against recurrence on new terrain is unsettled.** On unseen terrain an attention map encoder scored 82.4 %
  against 15.5 % for a recurrent one, but it had been trained on extra, more varied terrain. With the same terrain the
  two had level map error (0.088 against 0.085). On sparse training terrain the recurrent one led 91.8 to 75.8 %. That
  recurrent unit had a spatial transform and true body motion, so it is not a plain GRU [22].

**What it means here.** The student has a natural target: the teacher's 108-point height scan, 9 × 12 at 0.3 m. Decode
it from the GRU in training only, weighted to the middle and rear feet. Compare with a flat-ground guess, since flat
ground makes any decoder look good. Keep an explicit map as an offline yardstick.

## 5. The stand: hold a height, or look at it

**Key papers:** Maravgakis et al. [26]; Hartley et al. [27]; Devaraj et al. [28]; Dhédin et al. [29]; PX4 estimator
[30]; Ji et al. [31]; Song et al. [32].

- **Height above the feet is recoverable from the legs.** With feet planted, leg geometry constrains body height even
  though absolute position is unobservable [27] (the first half is this review's reading). A standing humanoid's
  internal estimate drifted 267 mm a minute horizontally and at most 0.3 mm vertically [28]. That number is
  self-consistency, not ground truth.
- **Stored contact heights stop drift.** Feeding back the ground height stored at each touchdown cut vertical error
  from 0.518 to 0.017 m, against a weak baseline [26].
- **Good estimators update a reference by event.** One updates its height offset only after all legs have stood for
  several steps [29]. PX4's flight controller checks each range reading and re-anchors after 5 s of disagreement [30].
- **Explicit estimates can beat raw history.** A policy given estimated velocity, foot height and contact lasted 85.7
  s to a fall against 30.0 s with a 20-step history. Body height was not among them [31].
- **One downward depth frame was enough for a walking humanoid:** 2.64 cm error under the base at about 11 ms a frame,
  with no temporal memory [32].

**What it means here.** Rod lengths plus one latched offset nearly give body height, except for sag, slop and foot
settling. So the stand's memory can be small: the posture at lift-off, and what the cameras last said. The side-camera
study agrees: both cameras together had a typical error of 2 mm as change since start, 10 mm as an absolute reading
[71]. Those are simulated figures. The real sensor has never been read at the 55 cm or more it needs.

## 6. Losing cameras, late frames and irregular timing

**Key papers:** PROOF [33]; Rahem & Suleiman [34]; Trans-Percept [35]; STEP [36]; Imai et al. [37]; Liang et al. [38];
Chronos [39]; KiVi [73].

- **Training on camera loss is the most reliable fix, but not the only one.** Two cameras through a GRU scored 90.24 %.
  With 1.5 s dropouts it scored 28.23 % if never trained on them and 78.77 % if it was [34]. Against that, one
  quadruped kept walking with its camera covered in 5 of 5 real trials, with no camera-loss training described. Without
  its memory, or without its separate body-sensing path, it scored 0 of 5 [73].
- **Sources disagree on masking the teacher.** In PROOF, a student whose teacher never lost vision scored 0 % on all
  five blinded terrains; with a masked teacher it scored 73–96 % [33]. Trans-Percept masked only the student and went
  from 63.8 to 82.9 % in a 2 s blackout [35].
- **Bad frames linger in a recurrent state.** After 0.3 s of image noise a GRU took 0.8 s to recover and failed 3.2
  times as often [35].
- **A stale frame hurts even without a visual memory.** A policy that reads one depth image and 0.08 s of body sensing
  scored 0 % on gaps and stones with its last frame frozen, but 84.5–100 % on stairs and platforms [36].
- **Timing has to be handled, and a GRU may not use a time input.** A GRU trained at 10 Hz and tested at 5 Hz fell from
  92 to 4 %. Feeding it the interval did not help (5.3 %), while a memory whose decay depends on the interval kept 96.7
  % [38]. In an attention policy for manipulation time stamps did help: random frame timing without them cut success
  from 48.4 to 21.6 %, and with them it rose from 33.3 to 55.3 % [39]. Separately, training with random camera and
  body-sensor delays raised the distance a real quadruped covered from 445 to 860, in the paper's units [37].

**What it means here.** The stand's teacher needs no cameras, so masking only the student is sound. The walker's scan
teacher does see the ground, so a blinded student may copy moves it cannot justify; test both ways. Gate the memory
write on the valid flag. Give each camera a frame age, and also train on the real spread of frame timing, because a GRU
may ignore the age. Never pass an old height as current.

## 7. Memory, imitation and hunting

**Key papers:** Wen et al. [40]; Swamy et al. [41]; BPP [42]; Lipschitz-constrained policies [43]. The stand review
covers copying of past actions in depth [72].

- **History can teach copying.** Trained only on a teacher's recordings, a network with one extra past frame did worse
  than a method that hides the past action (592 against 1,296). Letting the student drive while the teacher labels
  (DAgger) reached 2,170 [40]. With such interaction the harm goes away, under assumptions [41]. None of these
  compares a long window with a shorter one, so they are no argument against 40 s.
- **Better prediction can mean worse control.** An added history target raised accuracy on unseen expert data from
  74.8 to 85.7 % and cut success from 55.5 to 19.0 %, on one simulated task [42].
- **Limiting sensitivity works, at a cost.** A gradient penalty over the whole input, history included, cut jitter
  from 42.19 to 3.21; over the current reading only, to 7.16. Return fell from 28.87 to 26.03 [43].

**What it means here.** The project's own pilots match. Hiding the sign of the currents did little (84.9 reversals a
second against 82.0). Hiding own duty as well gave 58.2 with fewer good rises; the sensitivity penalty gave 24.6, and
cost height and tilt [64]. A memory that does not change between writes attacks the same path without losing
information. Set the penalty's weight again with depth: offline, the sensor cut duty error from 0.135 to 0.072 and the
penalty put it back to 0.113 [64].

## 8. Training a recurrent or attention memory on one GPU

**Key papers:** RESeL [44]; LOAD [45]; Torne et al. [46]; Fan & Obst [47]; Parkour in the Wild [7]; Light-Loco-Parkour
[48].

- **Learning rate decides whether a recurrent memory trains.** One training step moved a recurrent network's outputs
  about ten times more after 250 steps of sequence than at the start. That was reinforcement learning, so imitation
  should be milder. RESeL's recurrent part worked best at 5e-6 to 1e-5 with 3e-4 elsewhere. Clipping prevented divergence but did not raise performance [44]. The walker's GRU trains at 1e-3,
  and its gradients are not clipped: the clip covers the actor, while the GRU sits in the camera module [66].
- **Freezing helps.** LOAD's distillation failed when inherited recurrent modules trained together with the depth
  encoder; freezing them worked [45]. A frozen image encoder with stored features trained over five times faster at no
  loss [46].
- **The student must drive.** Teacher-only data gave 67.1 %; one student-driven round gave 98.7 % [47].
- **Copying is not the end.** Reinforcement fine-tuning took a four-camera LSTM student from 85.8 to 99.1 % [7], and
  another GRU student from 34.6 to 99.9 % on stones [48]. Done naively it degrades the policy [7].

**What it means here.** Give every arm its own small learning-rate search, or the comparison ranks tuning. A frozen
encoder that was trained on a short window may lack what a long memory needs, so finish the leading arm and the control
with one joint fine-tune of encoder and memory. Reinforcement fine-tuning is for the winner only.

## 9. What runs live on the Orin

**Key papers:** SOLE [21]; REAL [49]; Luo et al. [1]; Echo in the Steps [50]; ONNX-TensorRT operator list [51].

- **Split rates are proven.** On an Orin NX, SOLE's 0.7 M-parameter recurrent encoder at 10 Hz took 10.7 ms median,
  15.3 ms at the 99th percentile (p99) and 35.8 ms at worst. Its 50 Hz policy step took 2.9, 13.5 and 21.5 ms [21].
- **Recomputing a stack is the danger.** With 10 frames on an unnamed Jetson, a Transformer took 23.07 ms and Mamba
  13.14 ms, against a 20 ms tick [49].
- **Gated memory of four depth frames ran at 50 Hz on an Orin NX** [50]. DeltaNet ran at 50 Hz on a different embedded
  board [1]; no source times it on an Orin NX.
- **Export is safe for GRUs.** TensorRT supports GRU and LSTM directly, and attention through its parts [51].

**What it means here.** Encode images at 10 Hz in their own loop and let the 50 Hz policy read the latest result.
Judge p99 and worst case at this robot's 40 W setting with cameras streaming.

## 10. Memory types compared

| Type | Evidence for | Evidence against | Training risk | Orin latency |
|---|---|---|---|---|
| Plain history (dense) | 1→3 s helped a biped [52]; 0.2 s + depth knows height on 97 % offline [62] | 20 ms-spaced frames beaten by gated wider spacing, 58.2 to 71.5 % [53]; cannot reach lift-off | Low; copying without DAgger [40] | Cheap for numbers; no timing found for this network |
| Sparse snapshots | 79→96 % height known offline [62] | Expires at 40 s; feeds hunting [62]; uniform frames 0/12 [54] | Low | No evidence found; same small network |
| GRU | Common in depth students [8,13]; best of 13 on POPGym [55] | ≈14 % at 10 stones [2]; only some seeds hold [3] | Medium: learning rate, gradient window, seeds [44] | 10.7 ms median, 15.3 p99 (convolutional GRU, 10 Hz) [21] |
| LSTM | Lowest map error of three [56]; converged where a GRU did not [57] | 57.1 % against 90.1 % [1]; per-tick erasure [7] | Medium, as GRU | Supported [51]; no timing found |
| Windowed Transformer | ≈89 % at 10 stones with a 20 s window [2]; near expert on unseen robots [61] | 28.9 % with a 4.8 s window [1]; zero past its window [2] | High: GPU memory sets the window | 23.07 ms for 10 frames, unnamed Jetson [49] |
| State-space / linear attention | 90.1 % [1]; matched a GRU over 0.4 s blackouts [47] | 49.0 % at double recall [1]; Mamba horizon finite [3] | Medium; new code here | 13.14 ms for 10 frames, unnamed Jetson [49]; none on Orin NX for DeltaNet |
| Explicit map or estimated state | Height by contact [26]; estimates beat history [31] | 51.7→24.3 % with odometry noise [25]; map lost to SRU [19] | Low to train; drift moves to run time | Mapping 6.9 ms on an older Xavier [58]; none found on Orin NX |

## 11. How to prove a memory is used

Good scores do not show use. Each check compares a trained network with itself.

- **Memory-required terrain or holds.** Walker: obstacles the front camera sees and the rear feet meet 4–6 s later,
  with belly and rear cameras off; and forward-then-back walks, as in [1]. Stand: holds of 60, 120 and 300 s with both
  cameras lost after lift-off, like the wait test in [2].
- **State reset.** Zero the GRU, or give it another robot's state, every 0.5, 1, 2, 4 and 8 s. The interval where
  scores fall is the memory really used. LoNG's blank-state test is the model [17].
- **Frozen or blanked cameras.** Run both. Blank images are unfamiliar input; frozen ones look normal but are wrong. A
  frozen front frame was never run here [70].
- **Context truncation.** For lists and windows, hide entries older than a set age, or remove just the pinned one.
  Forget-Me-Not dropped to zero when its long-term entries were removed [2].
- **Decode, but do not stop there.** Predict the scan or body height from the state. FootQuery found the next footfall
  in the current near view for 7.8 % of stair samples, and in 8 frames over ~1.4 s for 67.9 % [59]. That is
  visibility, not use.

## 12. Literature gaps

Each line means none was found, not that none exists.

- No hexapod study, and none under 0.3 m/s, compares memory designs. The nearest perceptive hexapod used a 64-unit
  LSTM and did not vary it [60].
- No study tests a minutes-long loaded stand, or explicit body height against long history.
- No source has a raw-duty policy on self-locking rods. Most control joint positions.
- Refresh rate and event-written height have only indirect evidence: a GRU tested off its trained rate [38], a two-clock
  memory that gained 0.9 points (95 % interval −1.2 to 3.0) [17], and an odometry filter that updates its height offset
  only when all feet are down [29]. None tests either inside a learned policy that has to hold a stand.
- No Orin NX timing for DeltaNet, nor for any memory at 40 W with four cameras streaming.

## 13. Ranked recommendations

**Cost basis.** A stand network is about 13.6 h and a 20-round pilot about 1.9 h [62]. A walker screen of 3,000
iterations is about 10.7 h, so five arms at two seeds are about 107 h; one 30,000-iteration run costs the same. Longer
windows and attention may cost more. A recurrent or attention stand memory needs a project decision first [65].

### 13.1 Measure first, before any training

0. **Stand pin test, evaluation only** (§2; [2,6]). With today's network, keep the snapshots that cover the rise
   when they would age out, and run 60 s. Judge the set-point robots' median drift in inches, not how many cross 1 inch.
   If most of the drift goes, expiry is the main cause. A null result is weaker evidence, since the network never trained with pinned
   entries; the next test then decides [62].
1. **Stand offline memory test, extended** (§5; [42] warns it is a screen only). Add rows: 0.2 s + latched record; 0.2
   s + 1 s of depth; both; a slow GRU; leg geometry minus a latched offset. Score 5, 60, 120 and 300 s holds, with
   cameras lost, and with student-driven recordings. To beat: 2.44 mm rod error and 96/95 % height known without a
   sensor; 1.85 mm and 100/100 % with one [62].
2. **Walker: is there anything to remember?** (§11; [59]). Log how long ago each foot's landing patch was last seen by
   any camera. Then find rows where the scan teacher beats a blind student by more than 0.069 [67]. Ledges and pits
   are the first candidates. If none exists, build one before training any arm.
3. **Walker probes on existing students** (§11; [17,36]). Frozen front frame, state reset at five intervals, and a
   scan decoder read from the GRU state against a flat guess.
4. **Orin timing, no motors** (§9; [21]). Export untrained copies of every arm. Time 10 minutes at 40 W with image
   load and record p99 and maximum. Drop any whose 50 Hz step exceeds 15 ms at p99, or whose encoder exceeds 50 ms
   (thresholds proposed here).

### 13.2 STAND: control and four arms

All arms keep 0.2 s of dense history and today's recipe, and use the sensitivity penalty with its weight set again.
All train with one or both cameras lost at lift-off or mid-hold (some to the end), late frames, and holds past 60 s.
Each side-camera image becomes a code of about 16 numbers with a valid flag and frame age, updated when a frame
arrives and held between.

- **S0, control.** Today's 40 s memory plus 1 s of depth. The existing no-depth network is the reference; it needs no
  new run. Expected: the offline ceiling, 1.85 mm [62].
- **S1, short plus depth.** 0.2 s dense plus 1 s of depth, no long memory: the project's stated direction. Expected:
  height known on 97–98 % while cameras work [62]; loss when they fail [34]. **Ruled out by** more than 9 falls in
  2,880, or any robot past 15°, with both cameras lost.
- **S2, short plus depth plus latched record (lead, for the case where both cameras fail late in a hold).** Add about 110 numbers, against 1,450 in today's snapshots. One
  entry each at the start of the rise, at lift-off and at the end of the rise: rods, tilt, commanded height, current
  sizes without sign, camera heights. One last-good-height slot, rewritten only while cameras are valid, with its age.
  Randomise the lift-off trigger's error. Expected: S1's height with cameras, better than S0 without them past 40 s
  [2,6], and fewer reversals (117 to 61 untrained, [62]). **Ruled out by** no gain over S1 with cameras lost or at 300
  s; then keep S1, which is simpler.
- **S3, pinned attention.** Today's snapshots as a list, 50 entries at 1.25 Hz on a fixed grid, plus a pinned lift-off
  entry; 2 layers, 64 wide, stored between updates. Expected: like S2, without hand-choosing what to keep [2]. **Ruled
  out by** less than 2 points over S2, or a timing miss.
- **S4, slow GRU.** 128 units, one update per 0.8 s, trained through 75 updates (60 s), body height as an added
  target, starting states copied from aged robots (untested on GRUs [5]). Three seeds. Expected: matches S2 to 60 s, uncertain beyond
  [2,3,4]. **Ruled out by** any seed losing more than 2 points between 60 and 300 s.

**Order and decision.** Pilot S0, S1 and S2, then run them in full at two seeds, about 82 h. Run S3 or S4 only if S2
misses the bar or still sinks. "Better" means both seeds above both of the other's, by at least 2 points over 2,880
robots, the margin the paused draft fixed [71]. The bar stays: 231 of 256 within 1 inch on each seed. Report reversals
at 5, 15, 60 and 300 s. Pilots end before the teacher has fully handed over, so they can reject an arm but not choose
one.

### 13.3 WALKER: control and four arms

All arms share one frozen camera encoder, 10 Hz encodes, a 50 Hz policy, equal simulated samples, a newly initialised
memory, clipping over every trained part (the control too), and learning rates 1e-4, 3e-4 and 1e-3 tried briefly. The
frozen encoder was trained on a 2.4 s window and may lack what longer recall needs. So no arm is final until the leader
and the control have had the same joint fine-tune of encoder and memory. Every arm reads an estimated body velocity, never
the true one the student reads today [66].

- **W0, control.** GRU, 512 units, 24 encodes (2.4 s).
- **W1, longer gradient.** Same GRU through 64 encodes (6.4 s); 120 (12 s) if 64 helps. Update every 24 encodes, as
  now, but send gradients back through stored codes. At episode start, sometimes copy another robot's state. No
  run-time cost. Expected: small. WMP gained 2 % of return at 6.4 s and nothing more at 12.8 s [10,11]; more is possible here because
  this robot is slower. **Ruled
  out by** no gain on memory-required rows and an unchanged state-reset curve.
- **W2, W1 plus a scan decoder (lead).** Predict the 108 heights in training only, middle and rear feet weighted up.
  Expected: about 3.5 points [17]. **Ruled out by** height error no better than a flat guess, or lower error with no
  completion gain, as happened in [42].
- **W3, W2 with body motion.** Add a spatial transform to the GRU and feed estimated leg odometry with realistic slip,
  never true motion. Expected: up to 14 points, most of it from stairs in its source [19]; a different motion-warped memory gained on
  stepping stones and tied on stairs [20]. Risk: a unit like this, given true motion, did badly on unseen terrain in one
  confounded comparison [22]. **Ruled out by** a
  gain that disappears with realistic odometry error.
- **W4, attention over encodes.** 100 entries at 10 Hz (10 s), 2 layers, 128 wide, each entry tagged with age and
  estimated motion, and a gate back to the current frame. That gate took one study from 88.1 to 98.3 % [50]. Expected:
  better than W2 only when recall exceeds the GRU's reach [1,2]. **Ruled out by** a tie with W2, or a timing miss. If
  its window will not fit in 16 GB, try DeltaNet.

**Order and decision.** W0, W1, W2 and W4 first, two seeds, about 86 h. W4 belongs in the first round because the
closest study found type matters at an equal window [1]. W3 only if the probes show recall is still failing.
Require a gain of at least 0.07 in completion on a memory-required row in both seeds; differences up to 0.04 are not
effects [68]. Report rear-foot collisions and edge contacts, since memory changed collisions but not success in [56].
Score held-out terrain, backward and sideways walking separately, and repeat with belly and rear cameras off.
Fine-tune the winner only. Today's walker commands positions, so repeat winner against control on the duty walker once
it exists.

### 13.4 Where the literature disagrees with itself or with this project

- *Recurrence:* GRUs lead POPGym [55], yet a GRU averaged 0.37 where a long Transformer worked on unseen bodies [61].
  Task, window and tuning probably explain part of it, but no study separates them, and at an equal window type still
  mattered [1].
- *Reconstruction* helps in LoNG and START and hurts in RPL, where masking is confounded [16,17,18].
- *Length:* 4 s hurt a biped [52]; this stand needed 25–40 s offline [62]. A window must reach the event that holds
  the answer, and here the event is far back.
- *Copying:* the literature blames past actions. Hiding them here helped less than limiting sensitivity [64].
- *Belly cameras:* added range sensors helped a small robot's map [24], but freezing this robot's three cost at most
  0.09 [70].
- *Robots:* nearly all evidence is from robots several times faster, with position-controlled joints that hold a pose
  by themselves. Reach in seconds should not be copied. Reach in metres, and the event that must be remembered, may
  carry over.

## References

Locators name the passage relied on. Titles and authors come from the arXiv or DOI record, or the
page itself; long author lists are cut to four names. Entries 62 to 72 and 74 are
this project's own ledgers and code; 73 is external. Both late entries were added after the check.

1. Luo, Li, Hao, Wang et al. *Look Forward to Walk Backward: Efficient Terrain Memory for Backward Locomotion with Forward Vision.* ICRA 2026 (per the arXiv comment); arXiv:2603.03138. https://arxiv.org/abs/2603.03138 — Table I: success by forward/backward time and difficulty; window lengths 6.4 s and 4.8 s.
2. Bohlinger, Peters, Sferrazza. *Forget-Me-Not: Long-horizon Visual Memory for Humanoid Control with Large-Scale Reinforcement Learning.* preprint 2026; arXiv:2612.12774. https://arxiv.org/abs/2612.12774 — Fig. 5(c) backbone swap (read from the plot); App. E, Fig. 15(c) object persistence, with the GRU and window swaps; Sec. IV-F ablations.
3. Bakija, De Geeter, Brandoit, Sacré et al. *Train Short, Act Long: Multistability and the Horizon Independence of Recurrent Policies.* preprint 2026 (v2); arXiv:2605.12206. https://arxiv.org/abs/2605.12206 — T-maze to 1,000,000 steps, 30 seeds; no-write register.
4. Ságodi, Martín-Sánchez, Sokół, Park. *Back to the Continuous Attractor.* NeurIPS 2024; arXiv:2408.00109. https://arxiv.org/abs/2408.00109 — approximate slow manifolds in trained RNN, LSTM and GRU.
5. Buitrago Ruiz, Gu. *Understanding and Improving Length Generalization in Recurrent Models.* preprint 2025; arXiv:2507.02782. https://arxiv.org/abs/2507.02782 — training from real final states.
6. Zhang, Wang, Qiao, Kuang et al. *Long-Horizon Causal Inertial Odometry in Multistory Buildings.* preprint 2026; arXiv:2611.19387. https://arxiv.org/abs/2611.19387 — lift and escalator tests by history length; onset masking 1.358 to 0.347 m/s; one training run.
7. Rudin, He, Aurand, Hutter. *Parkour in the Wild: Learning a General and Extensible Agile Locomotion Policy Using Multi-expert Distillation and RL Fine-tuning.* preprint 2025; arXiv:2505.11164. https://arxiv.org/abs/2505.11164 — Table 4 (85.8 to 99.1 %); limitations section (box anecdote); Sec. 2.3 (naive fine-tuning degrades).
8. Cheng, Shi, Agarwal, Pathak. *Extreme Parkour with Legged Robots.* preprint 2023; arXiv:2309.14341. https://arxiv.org/abs/2309.14341 — 10 Hz depth, 50 Hz policy, 58x87 images.
9. Cheng et al. *extreme-parkour* (source code). https://github.com/chengxuxin/extreme-parkour — GRU 512, 24 encodes at every fifth step, learning rate 1e-3, clip on the actor only.
10. Lai, Cao, Xu, Wu et al. *World Model-based Perception for Visual Legged Locomotion.* preprint 2024; arXiv:2409.16784. https://arxiv.org/abs/2409.16784 — training-length sweep, Fig. 4.
11. Bank, Cordes, Seel, Ehlers. *A Hybrid Autoencoder for Robust Heightmap Generation from Fused Lidar and Depth Data for Humanoid Robot Locomotion.* preprint 2026; arXiv:2602.05855. https://arxiv.org/abs/2602.05855 — GRU at 10 Hz, window 3.2 and 6.4 s; map error only.
12. Miki, Lee, Hwangbo, Wellhausen et al. *Learning robust perceptive locomotion for quadrupedal robots in the wild.* Science Robotics 2022; arXiv:2201.08117. https://arxiv.org/abs/2201.08117 — truncation of 10 steps; input was map samples, not depth.
13. Agarwal, Kumar, Malik, Pathak. *Legged Locomotion in Challenging Terrains using Egocentric Vision.* CoRL 2022; arXiv:2211.07638. https://arxiv.org/abs/2211.07638 — GRU student by DAgger, unrolled 24 steps at 50 Hz.
14. Ni, Eysenbach, Salakhutdinov. *Recurrent Model-Free RL Can Be a Strong Baseline for Many POMDPs.* ICML 2022; arXiv:2110.05038. https://arxiv.org/abs/2110.05038 — context-length study.
15. Yu, Wang, Wang, Wang et al. *Walking with Terrain Reconstruction: Learning to Traverse Risky Sparse Footholds.* preprint 2024; arXiv:2409.15692. https://arxiv.org/abs/2409.15692 — map error with and without GRU.
16. Yu, Wang, Li, Jun et al. *START: Traversing Sparse Footholds with Terrain Reconstruction.* preprint 2025; arXiv:2512.13153. https://arxiv.org/abs/2512.13153 — real-robot trials, 5 per terrain.
17. Yang, Hoeller, Alge, Vogel et al. *LoNG: Learning Unified Humanoid Locomotion, Navigation, and Gaze.* preprint 2026; arXiv:2612.15247. https://arxiv.org/abs/2612.15247 — ablations with 95 % intervals; unseen-cell height error.
18. Zhang, Seo, Chen, Yuan et al. *RPL: Learning Robust Humanoid Perceptive Locomotion on Challenging Terrains.* preprint 2026 (v3); arXiv:2602.03002. https://arxiv.org/abs/2602.03002 — MuJoCo sim-to-sim, 10 runs each way; not hardware.
19. Yang, Frivik, Hoeller, Wang et al. *Spatially-Enhanced Recurrent Memory for Long-Range Mapless Navigation via End-to-End Reinforcement Learning.* preprint 2025; arXiv:2506.05997. https://arxiv.org/abs/2506.05997 — GRU 61.0 to 75.2, LSTM 63.5 to 76.5; mapping baseline 60.4 against 78.3.
20. Yang, Yang, Wang. *Neural Volumetric Memory for Visual Locomotion Control.* CVPR 2023; arXiv:2304.01201. https://arxiv.org/abs/2304.01201 — stepping stones 14.4±6.0 against 2.2±1.5.
21. Sood, Rajesh, Kumar, Kwak et al. *SOLE Searching: Simulated Foot Drops for Perceptive Humanoid Locomotion.* preprint 2026; arXiv:2612.01397. https://arxiv.org/abs/2612.01397 — Table 1 (memory on and off), Table 13 (onboard timing).
22. Zhang, Klemm, Yang, Hutter. *Agile and Generalized Legged Locomotion via Attention-Based Neural Map Encoding.* preprint 2026; arXiv:2601.08485. https://arxiv.org/abs/2601.08485 — closed loop on unseen and sparse training terrain (Fig. 16, read from bar labels); map loss with matched terrain.
23. Fankhauser, Bloesch, Hutter. *Probabilistic Terrain Mapping for Mobile Robots With Uncertain Localization.* IEEE RA-L 3(4), 2018. https://doi.org/10.1109/LRA.2018.2849506 — map under the robot grows uncertain when stepping in place.
24. Plozza, Apostol, Joseph, Schläpfer et al. *Robust Reinforcement Learning-Based Locomotion for Resource-Constrained Quadrupeds with Exteroceptive Sensing.* ICRA 2025; arXiv:2505.12537. https://arxiv.org/abs/2505.12537 — map error with and without ToF, with and without visual odometry.
25. Fan, Flynn, Xu, He et al. *Learning Locomotion on Discrete Terrain via Minimal Proximity Sensing.* preprint 2026; arXiv:2606.31912. https://arxiv.org/abs/2606.31912 — odometry noise 0 to 400 %.
26. Maravgakis, Piperakis, Trahanias. *Proprioceptive Simultaneous Base and Terrain Elevation Estimation for Legged Robot Locomotion.* preprint 2026; arXiv:2611.24310. https://arxiv.org/abs/2611.24310 — vertical error on rough ground against a velocity-only filter.
27. Hartley, Ghaffari, Eustice, Grizzle. *Contact-Aided Invariant Extended Kalman Filtering for Robot State Estimation.* arXiv:1904.09251 (v2, 2019; commonly cited as IJRR 2020, not confirmed here). https://arxiv.org/abs/1904.09251 — observability analysis.
28. Devaraj, Xie, Correll. *Leaning Over to Reach Far-Away Objects.* preprint 2026; arXiv:2611.19100. https://arxiv.org/abs/2611.19100 — two-minute standing drift, internal residual.
29. Dhédin, Li, Khorshidi, Mack et al. *Visual-Inertial and Leg Odometry Fusion for Dynamic Locomotion.* preprint 2022; arXiv:2210.02127. https://arxiv.org/abs/2210.02127 — height bias updated after all legs stand; about 1 s to converge.
30. PX4 project. *Using PX4's Navigation Filter (EKF2)* (documentation). https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf — terrain estimator, range consistency check.
31. Ji, Mun, Kim, Hwangbo. *Concurrent Training of a Control Policy and a State Estimator for Dynamic and Robust Legged Locomotion.* IEEE RA-L 2022; arXiv:2202.05481. https://arxiv.org/abs/2202.05481 — time to fall 85.7 against 30.0 s.
32. Song, Zhu, Yu, Liu et al. *Gait-Adaptive Perceptive Humanoid Locomotion with Real-Time Under-Base Terrain Reconstruction.* preprint 2025; arXiv:2512.07464. https://arxiv.org/abs/2512.07464 — 2.64 cm error, about 11 ms per frame.
33. Wang, Zhu, Lu, Xu et al. *PROOF: Perceptive Robustness via Out-of-Distribution Fallback for Legged Locomotion.* preprint 2026; arXiv:2611.18305. https://arxiv.org/abs/2611.18305 — teacher masked against never masked, five terrains.
34. Rahem, Suleiman. *Beyond Egocentric Limits: Multi-View Depth-Based Learning for Robust Quadrupedal Locomotion.* preprint 2025; arXiv:2511.22744. https://arxiv.org/abs/2511.22744 — two cameras, trained with and without dropouts.
35. Zhang, Mo, Shu. *Trans-Percept: robust perceptive locomotion in the wild via spatiotemporal causal transformers.* Scientific Reports 2026. https://www.nature.com/articles/s41598-026-62543-x — noise burst, blackout, student-only masking.
36. Lyu, Sun, Ding, Zhang et al. *STEP: Spatiotemporal Training with Explicit Prediction for Perceptive Humanoid Locomotion.* preprint 2026; arXiv:2611.08097. https://arxiv.org/abs/2611.08097 — last frame frozen, by terrain.
37. Imai, Zhang, Zhang, Kierebinski et al. *Vision-Guided Quadrupedal Locomotion in the Wild with Multi-Modal Delay Randomization.* IROS 2022; arXiv:2109.14549. https://arxiv.org/abs/2109.14549 — Table V, real-world moving distance 444.7±115.0 to 859.9±271.4 (boxes).
38. Liang, Peng, Jin, Zhang et al. *Physical Time as a Missing Dimension of Robot Policy Memory Dynamics.* preprint 2026; arXiv:2610.20524. https://arxiv.org/abs/2610.20524 — GRU trained at 10 Hz, tested at 5 Hz, with and without the interval as input.
39. Wang, Clark, Song. *Chronos Policy: Learning Robot Policies on Physical Time.* preprint 2026; arXiv:2610.13929. https://arxiv.org/abs/2610.13929 — random timing with and without time stamps.
40. Wen, Lin, Darrell, Jayaraman et al. *Fighting Copycat Agents in Behavioral Cloning from Observation Histories.* NeurIPS 2020; arXiv:2010.14876. https://arxiv.org/abs/2010.14876 — partially observed Walker2d, one extra past frame.
41. Swamy, Choudhury, Bagnell, Wu. *Sequence Model Imitation Learning with Unobserved Contexts.* NeurIPS 2022; arXiv:2208.02225. https://arxiv.org/abs/2208.02225 — on-policy interaction removes the harm, under assumptions.
42. Sobol Mark, Liang, Attarian et al. *BPP: Long-Context Robot Imitation Learning by Focusing on Key History Frames.* preprint 2026; arXiv:2602.15010. https://arxiv.org/abs/2602.15010 — history-prediction loss on one offline simulated task.
43. Chen, He, Wang, Liao et al. *Learning Smooth Humanoid Locomotion through Lipschitz-Constrained Policies.* preprint 2024; arXiv:2410.11825. https://arxiv.org/abs/2410.11825 — jitter by which inputs the penalty covers.
44. Luo, Tu, Huang, Yu. *Efficient Recurrent Off-Policy RL Requires a Context-Encoder-Specific Learning Rate.* NeurIPS 2024; arXiv:2405.15384. https://arxiv.org/abs/2405.15384 — output change against length; learning rates; clipping.
45. Ren, Zhu, Xiong. *Locomotion with Online Awareness of Dynamics for Precision Footholds.* preprint 2026; arXiv:2610.17930. https://arxiv.org/abs/2610.17930 — joint updates failed, freezing worked.
46. Torne, Tang, Liu, Finn. *Learning Long-Context Diffusion Policies via Past-Token Prediction.* preprint 2025; arXiv:2505.09561. https://arxiv.org/abs/2505.09561 — feature caching, 2 to 16 frames.
47. Fan, Obst. *Linear Recurrent Memory Suffices to Distil a World-Model Policy for Robot Air Hockey.* preprint 2026 (v2); arXiv:2609.39151. https://arxiv.org/abs/2609.39151 — 0.4 s blackout; one student-driven round.
48. Chen, Li, Wang, Hu et al. *Light-Loco-Parkour: Versatile Perceptive Whole-Body Locomotion via Multi-Skill Distillation.* preprint 2026; arXiv:2608.02653. https://arxiv.org/abs/2608.02653 — ablation: no fine-tuning 34.6 %, full 99.9 % on stones.
49. Liu, Shen, Wen, Jiang et al. *REAL: Robust Extreme Agility via Spatio-Temporal Policy Learning and Physics-Guided Filtering.* preprint 2026; arXiv:2603.17653. https://arxiv.org/abs/2603.17653 — masking 1 m before obstacles; Jetson latency for 10 frames.
50. Lee, Wang, Zhu, Lou et al. *Echo in the Steps: Learning Perceptive Humanoid Parkour with Gated Memory.* preprint 2026; arXiv:2609.28960. https://arxiv.org/abs/2609.28960 — gated depth memory; 50 Hz on an Orin NX.
51. NVIDIA. *onnx-tensorrt 10.3 operator support.* https://github.com/onnx/onnx-tensorrt/blob/release/10.3-GA/docs/operators.md — GRU, LSTM and RNN rows; MatMul, Softmax and Einsum.
52. Li, Peng, Abbeel, Levine et al. *Reinforcement Learning for Versatile, Dynamic, and Robust Bipedal Locomotion Control.* IJRR 2024; doi:10.1177/02783649241285161; arXiv:2401.16889. https://arxiv.org/abs/2401.16889 — history of 1 to 4 s.
53. Zhang, Yan, Hong, Feng et al. *Beyond Fixed Visual History: Learning Motion-Adaptive Temporal Receptive Fields for Complex-Terrain Quadruped Locomotion.* preprint 2026; arXiv:2610.14753. https://arxiv.org/abs/2610.14753 — dense against gated multi-scale history; span and spacing change together.
54. Zeng, Ye, Chen, Shentu et al. *KEMO: Event-Driven Keyframe Memory for Long-Horizon Robot Manipulation with VLA Policies.* preprint 2026; arXiv:2606.23589. https://arxiv.org/abs/2606.23589 — one real two-arm task, 12 trials per arm.
55. Morad, Kortvelesy, Bettini, Liwicki et al. *POPGym: Benchmarking Partially Observable Reinforcement Learning.* ICLR 2023; arXiv:2303.01859. https://arxiv.org/abs/2303.01859 — 13 memory models over partially observed games.
56. Duan, Pandit, Gadde, Marum et al. *Learning Vision-Based Bipedal Locomotion for Challenging Terrain.* ICRA 2024; arXiv:2309.14594. https://arxiv.org/abs/2309.14594 — map error LSTM 2.8, Transformer 4.2, MLP 4.9 cm; collisions.
57. Weddington, Ölveczky, Baccus. *Reinforcement Learning on Cost-Constrained Quadrupedal Hardware.* preprint 2026; arXiv:2607.26434. https://arxiv.org/abs/2607.26434 — convergence with 76 ms delay.
58. Miki, Wellhausen, Grandia, Jenelten et al. *Elevation Mapping for Locomotion and Navigation using GPU.* IROS 2022; arXiv:2204.12876. https://arxiv.org/abs/2204.12876 — 6.857 ms for 43,017 points.
59. Dong, Yu, Fan, Zhao et al. *FootQuery: Future-Touchdown-Guided Retrieval from Depth History for Perceptive Humanoid Locomotion.* preprint 2026; arXiv:2609.21447. https://arxiv.org/abs/2609.21447 — visibility of the next touchdown, 79,537 stair samples.
60. Zang, Kawawa-Beaudan, Yu, Zhang et al. *Perceptive Hexapod Legged Locomotion for Climbing Joist Environments.* IROS 2023. http://www-video.eecs.berkeley.edu/papers/zixianzang/hexapod_IROS_2023_final.pdf — LSTM 64 at 25 Hz.
61. Liu, Pathak, Agarwal. *LocoFormer: Generalist Locomotion via Long-context Adaptation.* CoRL 2025; arXiv:2509.23745. https://arxiv.org/abs/2509.23745 — GRU baseline average 0.37 on unseen bodies; blind policies.
62. Krabby project. *P6c: a stand network that drives the motors.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-22_p6c_stand_net/RECORD.md` — with `results/final.json`, `results/hunting.json`, `results/memory_test*.json`.
63. Krabby project. *S03 full run, saved per-robot rows.* `plans/orin-stand-net/P6-duty-retrain/hunting-pilots/s03_full/hold60_checks.json` — outside the repository; seed 4242, 60 s hold.
64. Krabby project. *P6c plan and hunting pilots.* `plans/orin-stand-net/P6-duty-retrain/P6c-PLAN.md` — outside the repository.
65. Krabby project. *P6 plan: stand and walker retrain on duty.* `plans/orin-stand-net/P6-duty-retrain/PLAN.md` — outside the repository.
66. Krabby project. *Student camera encoder and distillation code.* `parkour/scripts/rsl_rl/modules/` — `feature_extractors/depth_backbone.py`, `distillation_with_extractor.py`.
67. Krabby project. *Task 4 pipeline charter and final report.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-10-16_task4_pipeline/CHARTER.md` — lines 318-337; `REPORT_baseline_vs_final.md` line 688.
68. Krabby project. *S81 student on the current camera rig.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-10-27_s81_student/RECORD.md`.
69. Krabby project. *HW1124 full retrain: the walking student of record.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-11-25_hw1124_full_retrain/REPORT.md`.
70. Krabby project. *Fault injection report.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-11-15_fault_injection/REPORT.md` — section 5.
71. Krabby project. *P6d draft: stand with a height reading (kept, not approved).* `plans/orin-stand-net/P6-duty-retrain/P6d-DRAFT.md` — outside the repository.
72. Krabby project. *Literature review: a separate stand network.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/lit-review-stand-network.md` — section 6.
73. Li, Li, Ma, Chang et al. *KiVi: Kinesthetic-Visuospatial Integration for Dynamic and Safe Egocentric Legged Locomotion.* preprint 2025 (v3, 2026); arXiv:2509.23650. https://arxiv.org/abs/2509.23650 — Table III, camera blocked, 5 real trials each; its GRU version needed 24,000 iterations to match (3/5, then 5/5).
74. Krabby project. *P6c's network fine-tuned for the restricted knee.* `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-27_p6c_knee_range/RECORD.md` — the 60 s hold table.

## Appendix: unverified or dropped

- **Dropped, primary not opened.** R2D2 (stored states and burn-in for recurrent replay): only course slides were
  read. Tennakoon et al., ICRA 2020 (hexapod foothold probing): the page returned HTTP 403.
- **Corrected wording used above.**
  - "Recurrent states always lose to attention on recall" did not hold. The order changes between studies, plausibly with
    window length and training setup, which neither study isolated. Forget-Me-Not's complete baselines also lack pose
    tags, added losses and critic memory [1,2].
  - "Camera loss must be trained for" became "is the most reliable fix": KiVi is a counterexample [73].
  - RPL's Transformer fuses camera views of the current moment, not past frames, so it is not counted as evidence for an
    attention memory [18].
  - "Reconstruction is needed" became "helps in most tests". START and the earlier paper by the same group count once
    [15,16]. RPL's 1/10 and 0/10 are a second simulator, not hardware [18].
  - "Longer history harms imitation" was dropped. The sources compare history with none, over one to a few frames.
  - The numbers often credited to de Haan et al. on driving with history come from an earlier paper by others, and are
    not used.
- **Read from plots or inconsistent at source.** Forget-Me-Not's backbone percentages are read by eye [2]. Luo et al.
  give one test's backward time as 30 s in the table and 20 s in the text; that row is not used [1].
- **Inferences of this review, not source statements.** The timing of the rise leaving the 40 s memory; the 4-6 s
  recall estimate; training through 120 encodes on 16 GB; body height from leg geometry; every arm size not credited
  to a source; the timing thresholds in §13.1; every transfer to this robot.
- **In-repository figures that must not be mixed.** The plan quotes 57 % (memory) and 41 % (knee currents) for an
  earlier pilot network. The 47, 53 and 42 % above belong to the network of record [62,64].
- **Unrefereed or informal.** Entries marked "preprint" had no venue confirmed here. Source code, the PX4 pages and
  the operator list are documentation, not studies.
- **Checked and supporting, left out for length.** Friction limit cycles, a possible mechanical share of the hunting
  (doi:10.1109/87.930974, doi:10.1109/tcst.2021.3063420); gradient window and standing in a torque policy
  (arXiv:2306.15793); per-cell reconstruction (arXiv:2608.26583); stale
  states (arXiv:2205.11104); flat context sweep (arXiv:2612.13867); Orin NX timing at maximum power
  (arXiv:2612.04842).
