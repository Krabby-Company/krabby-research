**Run on 2026-12-30 and 31. Results: [RECORD.md](RECORD.md).** The rule below picked Short + record. On 12-31 Nick made the longer GRU the primary candidate instead, for its clearly better stand results. Step 5 didn't run, by step 4's rule. Step 6 (timing on the Orin) hasn't been asked for yet.

**Approved by Nick, 2026-12-30:** "run the revised screen. run both tests before a PR and only open a single PR. prefer a solution that works for both to keep stand and walking networks structurally identical". The last two are new; they changed the designs, the pick rule and the approval section below.
- **Changed by Nick later that day:** plan 2 doesn't wait for real camera recordings. "Lets go with the simulated depth cameras for now and we can run a short follow up once we have the real recordings to check that they match within the simulated domain randomization bands". This replaces his 12-23 decision to wait for them. Nothing in this screen changes.
- Audited in two passes the same day (the cap): 12 blocking findings, all fixed. No later pass has read the last four fixes (step 2's time window, step 3's driver, step 4's flat-ground row, step 5's old spots) or the shared-design rule, so the check of the scripts reads those too.

# Which memory should the stand and walking networks use, once they see through the depth cameras?

2026-12-30. Built on [the literature review](../lit-review-network-memory-with-depth.md); numbers in brackets like [1] are its references.

## The short version

Three plans, in order, and a short check of the cameras. **This file is the first: a screen that trains no driving network.** It takes about 28 hours of GPU time and decides which memory designs are worth the roughly 100 to 150 hours of training that would follow.

I start with a screen for two reasons:
- **Stand:** we don't know that a different memory would help it. The varied robots, the ones your bar counts, hold their height for 60 s (240 of 256 within 1 inch at 5 s, 234 at 60 s). Only the 704 set-point robots, near-copies of one mid-range robot, drift down, by about half an inch. That starts before the rise leaves the 40 s memory, so the memory running out is at most part of the cause.
- **Walker:** no test of ours has shown that seeing the ground helps it walk. If its teacher ignores the ground, every memory design will look the same after training.

| Plan | What it does | Starts when |
|---|---|---|
| **1. Screen** (this one) | Picks at most two designs, the same for both networks, to train against today's | you approve it |
| **2. Stand training** | Today's memory plus depth against the picks, two training seeds each, driving in simulation | plan 1 is done, and you have approved the simulated cameras' ranges |
| **Camera check** (short) | Compares real recordings with the ranges plan 2 trained on | two of P4's stands are recorded |
| **3. Walker training** | The same for the walker | plan 1 finds a teacher and terrain where seeing the ground matters. If not, it waits for the duty walker |

## What "best" means

- **Stand:** a design must first meet your bar (231 of 256 within 1 inch in every seed, at most 9 falls in 2,880, none past 15°). Among those that do, the best is the one with the most robots still within 1 inch after long holds, with the cameras working and with both lost after lift-off. That counts the varied robots, the same ones your bar counts; the 704 set-point robots are reported beside them. Duty reversals are reported beside it.
- **Walker:** how often it completes terrain where seeing the ground matters, against the same network with its cameras blanked.
- **Both:** it has to run in time on the Orin (step 6).

## The designs being screened

**Every design is fitted in both tests, so any of them could serve both networks.** The modules, sizes and update rates are the same for the stand and the walker ([memory_designs.py](scripts/memory_designs.py)); only the readings that go in and the trained weights differ. All of them also get the last 0.2 s in full and the camera's current reading. From simplest to most complex, the order that settles "the simplest design that passes":

| Design | What it remembers |
|---|---|
| Short | the last 1 s |
| Short + record | that, plus a **latched record**: four saved moments that then don't change |
| Today's stand memory | the last 1 s and 50 snapshots over 40 s |
| Today's walker memory | a GRU, trained through 2.4 s |
| Longer GRU | the same GRU, trained through 6.4 s |
| Longer GRU + record | both |
| Slow GRU | the last 1 s, and a GRU that updates every 0.8 s |
| DeltaNet + record | linear attention, trained through 6.4 s, and the record |
| Attention + record | attention over the last 10 s and the record |

**The record's four moments.** Stand: the start of the rise, lift-off, the end of the rise, and the last good camera reading. Walker: when the body was 0.5, 1.0 and 1.5 m back, by its commanded speed, and the last good camera reading.

The review also likes teaching the walker's memory to redraw the ground under the rear feet. That can't be compared offline, because the offline test is that task. It can be added to any recurrent pick in plan 3.

## Steps

1. **Build the test scripts,** in this folder. The stand's reuse P6c's `check_rise.py` and `memory_test.py`; the walker's reuse the evaluation harness. No shared default changes. Every arm gets a short dry run before its long one.
   → opus · high — a mix-up between designs would be quiet
   ✓ fable · high — reads the scripts against this plan before the results are used

2. **Stand: does the memory running out cause the drift?** The exported network (`model_ft60.pt`) holds for 60 s, three ways, on seeds 4245 and 4246:
   - as it is (the 704 set-point robots drift down 0.53 in between 5 and 60 s, by the median, 0.23 in of it after 30 s);
   - with its snapshots refreshed only every 0.8 s, so the memory stops sliding every tick but still forgets the rise;
   - the same, but the snapshots that cover the rise are kept when they would age out.

   **Rule:** I compare the last two by the 704's median drift in inches from 30 to 60 s, because the two runs can't differ before the rise starts to leave, at about 25 s. I don't count how many cross 1 inch: they move together, so a few hundredths of an inch flips dozens of them. If keeping the rise removes at least half of that drift in both seeds, running out is the main cause of the later drift. Under a quarter in both, it isn't. Anything else is undecided. If slow refresh alone leaves less than 0.15 in from 5 to 60 s, the constant sliding was the cause, and I report that instead. "It isn't" is the weaker answer, since this network never trained with a kept memory. Step 3 runs either way; this tells plan 2 whether a saved record can also be expected to stop the drift. About 1 h.
   → main (opus) — the rule is fixed above

3. **Stand: which memory knows the height?** New recordings of varied robots on today's ranges, with 120 s holds and some of 300 s. The same small network is fitted with each memory to tell the body's height error, three seeds each.
   - **Driver.** The teacher drives with a 38 mm height error, as in the 12-22 test. Without one the robots stay at the right height, and answering "no error" every time would score over 90 %. This time 80 % of its variance is a fixed offset per robot. The old one only wandered, which averages out in a long hold, so a memory could work out the height without the lift-off or a camera. Recordings with the network driving, and one of the set-point robots, are reported but decide nothing.
   - **Cameras.** One fit per design, trained on three cases with a flag that says whether the reading is valid: the expected error, double that error, and both cameras lost at a random time after lift-off, so that at 60 s they have been gone for at least 45 s.
   - **Latched record.** It is triggered only by what the Orin can read, with a random timing error. The recorder's own lift-off flag is the simulator's truth.
   - **Check for that leak.** With both cameras lost, today's 40 s memory at 60 s has nothing left that the short memory lacks. If it still scores more than 4 points higher, the recordings leak and this step's result doesn't count.
   - **Tuning.** Every design tries the same three learning rates, chosen on separate robots.

   **Rule:** the yardstick is today's memory without depth, 15 s into the hold, on the same recordings (94 to 96 % within 1 inch on the 12-22 ones). A design passes if, at 60 s, its worst camera case is at most 2 points below the yardstick, compared robot by robot on at least 1,500 unseen robots. The designs that pass go to the shared pick below. If none passes, I bring you the table and no pick. I also report 300 s. About 8 h.
   → opus · high — a scoring mistake would pick the wrong design without anyone noticing

4. **Walker: could seeing the ground matter?** Two teachers (the walker of record and the rough-terrain one, each on the robot model it was trained on) walk drops, pits and slopes twice: with their true terrain scan, and with a scan that says the ground is flat. The bands are the ones the rough-terrain work was judged on (difficulty 0.3 to 0.6); one band harder, an older teacher crossed almost nothing. Four seeds, 400 walks per case, counting walks that finish **and** cross the terrain. The flat scan reads the average ground height within 0.6 m of the body's centre everywhere, so it follows the body as a real flat floor would and hides everything ahead. Close to an edge that average shifts a little.

   **Check first:** each teacher also walks flat ground both ways. If those differ by more than 0.05, the swap is broken and this step doesn't count.

   **Rule:** a teacher and terrain count if the true scan is worth at least 0.15, with the 95 % lower bound above 0.07. That bar is high because plan 3 needs a gap of 0.07 between designs to call one better. A row where even the true scan gets under 0.25 is too hard to say anything, and isn't a fail.
   - **If nothing counts,** plan 3 waits for the duty walker, and step 5 doesn't run.
   - **A pass is needed but isn't proof.** A teacher that trusts its scan can be misled by a false flat one, and so far our students trained blind have done as well as the sighted ones. Plan 3 would have to check that first (see its outline).

   About 5 h.
   → main (opus) — the rule is fixed above

5. **Walker: which memory remembers the ground?** Only if step 4 finds a teacher and terrain. Record the student that copied that teacher, walking there, with camera images and the true ground. All four cameras are used throughout; the front camera alone is reported beside it.
   - **First,** measure how long ago each middle and rear foot's landing spot was last seen. If 9 in 10 were seen within 2.4 s, a longer memory has nothing to add, and I skip the rest of this step.
   - **Then** fit each memory to predict the ground height at those spots, three seeds each, with the same three learning rates for every design. The networks don't get the simulator's true body speed, which today's student reads and the robot can't measure.

   **Rule:** only the spots last seen more than 2.4 s ago count, since a longer memory can't help with the rest. A design goes forward if its average height error there is at least 20 % below today's memory in all three seeds, by more than today's own seeds differ, and below that of guessing flat ground. Over all spots it must be no worse. The designs that pass go to the shared pick below. If none does, today's memory stays and plan 3 has nothing to compare. About 14 h, overnight.
   → opus · high — same reason as step 3

6. **Time the picks on the bench Orin.** Untrained copies, 10 minutes each, at 40 W, from a scratch folder. Today's networks are timed first, for comparison. **Limits I propose, as in the review:** 15 ms for the 50 Hz part and 50 ms for the camera part, both at the 99th percentile. A design that misses is dropped or shrunk. Cameras aren't on that Orin, so the final timing with them streaming comes later, on the robot's Orin.
   → you — power the bench Orin with motor power off. Its HAL starts at boot, so this needs your yes and one session you name
   → opus · high — runs the timing in that session

7. **Report:** one table per network, the picks, and drafts of plans 2 and 3.
   → main (opus)
   ✓ fable · high — recomputes the picks from the raw results

## The pick: one design for both networks

- **The simplest design that passes both tests goes forward for both networks.** A more complex one that also passes both joins it if it's clearly better on either: 2 points on the stand's worst case, or 10 % less error on the walker's old spots in all three seeds. At most two go forward.
- **A design that is better on one network only** is shown to you beside the shared pick, if it's better by those same margins. The shared one stays my recommendation.
- **If no design passes both,** there is no shared pick. You get both tables and the choice.
- **If the walker's tests stop early** (step 4 finds nothing, or step 5's first check), only the stand has evidence. The simplest design that passes there becomes the shared candidate, and the report says plainly that nothing yet shows it helps the walker.

## What the screen can't tell us

- **Knowing the height isn't the same as standing well.** In one study a memory that predicted better drove far worse (55.5 % to 19.0 % success [42]). So the screen drops designs; only plans 2 and 3 choose a winner.
- **Whether the simulated cameras match the real ones.** The reading in this test has a fixed offset and noise. Real ones may also drift or lose pixels. Plan 2 trains on simulated cameras (your 12-30 decision), and the camera check settles this afterwards.
- **The stand test uses a height reading, not images.** Images may carry more, such as slope. Plan 2 uses images, as you decided.
- **The walker of record commands positions, not motor duty.** Its winner has to be checked again on the duty walker.

## What your approval would cover

- About 28 h of GPU time on the desktop, one job at a time (14 h of it only if step 4 finds something), and up to 15 GB of recordings, deleted once the report is merged. The disk has 56 GB free.
- Commits and pushes on one short branch, and one PR after both screens: the literature review, this plan, the scripts and the results. **The merge needs its own yes.**
- Trying recurrent and attention memories on the stand network, offline only. P6c's plan says any such change comes to you first.
- Not covered: any training of a driving network, and anything on either Orin. Step 6 is asked for separately when it's due.

## Left out

- Training arms for either network (plans 2 and 3).
- The memory test without cameras that P6c2 already plans for the walker.
- The anti-hunting penalty with depth. It belongs in plan 2, as you asked on 12-25.

## To check while building (from the audit)

- Step 3: every design with a record gets the same trigger and timing error. "Passes" means on the average of the three seeds, with each seed shown.
- Step 3: the 12-22 recorder patches an old version of the scorer and has to be ported to today's ranges. Long recordings may not fit in the GPU's memory at once.
- Step 4: the construction-site teacher's flat-scan switch isn't on main, and used one fixed ground level, which is wrong on a slope. The test uses its own swap. The slice the network calls its scan holds other readings too, so the swap goes on the true scan columns.
- Step 6: time the 50 Hz part and the camera part running together, not only alone.
- Plan 2: "2 points over 2,880 robots" has to mean 2,880 varied robots.

## Later plans, in outline

- **Plan 2, stand:** today's memory plus depth, against the shared pick, or two. Two seeds each, 13.6 h a run, so 54 to 82 h. "Better" means both seeds beat both of the other's, by at least 2 points over 2,880 robots.
  - **It starts with the simulated cameras.** Today's have no randomization at all: perfect distances, always 0.1 s old, from placeholder mounts. Their ranges, with the source of each, are in `P6d-CAMERA-BANDS.md` in the P6 planning folder, approved 12-30 as plan 2's starting point. It also lists where today's simulated cameras are simply wrong, to fix before any range is used.
- **Camera check, after plan 2:** step 9 of P6d1, which you approved on 12-23. It uses two of P4's stands, recorded with taped heights.
  - Each quantity above is measured from the recordings and compared with its range.
  - **All inside:** the simulated cameras stand. Two stands on one robot can show that a range is wrong, not that it is wide enough.
  - **Any outside:** that range is widened, never fitted to the recording, and the winner is trained again on it (two seeds, about 27 h).
  - **My proposal:** the depth network doesn't drive the robot before this check.
- **Plan 3, walker:** today's GRU with its missing gradient clipping fixed, against the same one or two shared picks. Two seeds each at 10.7 h a screening run, so 43 to 64 h, plus a longer run for the winner. **To decide when it comes to you:** I'd train one student blind first (10.7 h), and stop if it comes within 0.07 of a sighted one. "Better" means at least 0.07 more completion in both seeds.

Routing: strong · roster ok (opus = Opus 5.6) · planned on opus · 4× opus·high, 3× main, 3× fable·high checks (scripts, picks, the PR's review), 1× you · fable retry on 2 fails · ultracode off
Effort enforcement: per call
