# HRIC timing and step priorities (#1535)

How long each HRIC step takes, where the 420 s go, and which steps the time budget
(`task_manager/utils/time_budget.py`) protects or drops. Builds on the dialog of #1534
(`hric_dialog.md`).

## Setup

Dry runs on the HRI Orin with `hri/benchmarks/sim_guest/hric_dryrun.py`: the real HRIC task
manager, real HRI (TTS, STT of the `sim_guest` WAVs, LLM extraction), and navigation, vision
and manipulation mocked with calibrated delays (`profiles/cal.json`):

- **Navigation**: real-robot legs from the main Orin's evidence logs (64 legs, mean 14.4 s;
  cross-room 24-28 s, with tails of 43 s and 70 s). Gazebo nav was not used: in the
  `robocup2026_1` map the entrance is 0.3 m from the living room.
- **Arm**: Gazebo arena runs with MoveIt (3 runs): `move_to_position` 4.1 ± 3.3 s,
  `go_to_hand` 4.3 s, `point` 3.2 s, `place_on_floor` 39 ± 5.5 s.
- **Guests**: 5 runs answer at once, 3 on the 2nd try, 2 on the 3rd, and 2 runs
  (`cal_fail.json`) fail once in face saving, hand detection and reaching.

Scored with `hric_score.py` (2026 sheet; door opening and `follow_host` are not counted, the
bag drop counts when the bag is on the floor).

## Baseline (main)

12 runs: **734 ± 14 pts**, ended at 401 ± 8 s, 2 of 12 cut at 420 s. Without the limit
(3 runs) the whole sheet (780 pts) takes 411-467 s: it does not fit every time.

| Step | s (mean ± sd) | Points | pts/s |
| --- | ---: | ---: | ---: |
| WAIT_FOR_DOOR | 13-15 | 30 | 2.1 |
| START (to the entrance) | 31 ± 7 | 0 | - |
| WAIT_FOR_GUEST | 7 ± 1 | 0 | - |
| GREETING | 27 ± 8 | 80 (gaze + 2 answers without confirmation) | 2.9 |
| SAVE_FACE | 7-9 ± 2 | 0 | - |
| NAVIGATE_TO_LIVING_ROOM | 29-35 ± 6 | 40 (2nd guest: description) | 1.2 |
| FIND_SEAT | 14 ± 0.3 | 100 | **7.0** |
| NAVIGATE_TO_WAIT_AREA | 19 ± 4 | 0 | 0 |
| SHOW_VIDEO_TAKE_BAG | 10 | 0 | 0 |
| TAKE_BAG | 29 ± 4 | 50 | 1.7 |
| INTRODUCTION | 32 ± 1 | 220 | **6.9** |
| FOLLOW_PERSON | 49 ± 9 | 0 (only makes the drop count) | - |
| LEAVE_BAG | 44 ± 6 | 50 | 0.5 with FOLLOW |

Chokepoints:

1. **Navigation**: 4 cross-room legs ≈ 125 s, 30% of the run, and the largest spread.
2. **Bag drop**: FOLLOW + LEAVE_BAG ≈ 93 s for 50 pts, the worst ratio, and last.
3. **Hesitant guests**: each extra try adds ~8 s per question.

What main did wrong:

- **Estimates ~40% low** (349 s planned vs ~420 s measured): HIGH steps never saw they were
  eating the INTRODUCTION's time (220 pts, MUST). The model below puts main at 30% of runs
  in time with slow navigation.
- **FOLLOW (LOW) was skipped in 10 of 12 runs, and LEAVE_BAG (HIGH) still ran**: 44 s for
  nothing, since the drop only scores at the host's destination.
- **Wait area**: an 18 s in-room move from the seats to the living room, worth 0 pts.
- The 1st guest's description was said after TAKE_BAG, so skipping the bag would also
  lose those 40 pts.

## Search

`hric_mc.py` replays the chain 1500 times per arrangement, drawing each step's duration from
the measured runs. It drives the real `TimeBudget` with a fake clock, skips steps as
`skip_to` does, and scores what ends before 420 s. A second pass swaps the cross-room legs for
real-robot legs (including the 43 s and 70 s ones). It tried 866 arrangements: estimates
(mean + 0 / 0.5 / 1 sd), video (LOW / off), bag (HIGH / LOW), seats (HIGH / LOW / never
skipped), FOLLOW and LEAVE_BAG (HIGH / LOW), FOLLOW skipped to the drop or to END, and wait
area (MUST / LOW / off).

| Arrangement | pts | slow nav pts |
| --- | ---: | ---: |
| best (video off, rest as this branch) | 753.6 | 720.7 |
| **this branch** | **746.5** | **712.7** |
| main | 733.3 | 672.5 |

Main ranks 580 of 866; this branch is within 7 pts of the best. What the model taught, and
where the dry runs corrected it:

- **No wait area** is the largest single gain (+6, +9 with slow nav): the 2nd doorbell is
  waited for at the seats, in the same room.
- **FOLLOW / LEAVE_BAG HIGH looked best in the model but broke the dry run**: retries and
  waits inside HIGH steps keep time for the HIGH steps after them, so with ~100 s of bag
  drop reserved the doorbell wait gave up after 6 s (-60 pts). They are LOW.
- **Nothing scores after FOLLOW / LEAVE_BAG**, and being cut at 420 s costs nothing, so
  LEAVE_BAG is never skipped once the robot followed. FOLLOW is skipped only when the
  follow alone no longer fits.
- **Video kept, but no longer waited for**: off is +7 in the model, but the sim cannot score
  its help with the handover (bag 50 pts, referee assistance -25). Its 6 s wait now
  overlaps TAKE_BAG's first line and arm move, and the display switches to the hand
  detection only after them (the video stays visible about as long).
- **Seats stay unskippable** (100 pts in 14 s): making them skippable only gains 3 pts with
  slow navigation.
- **Confirmations**: `behind()` counts every remaining step, LOW included, so with honest
  estimates HIGH questions skip the confirmation from the start (+15 pts each; the risk is
  wrong info, -40). Main already skipped 3 of 4.

## Chain

Estimate = mean + 1 sd of the baseline (one value for both guests).

| Step | Estimate (s) | Priority | Skipped to |
| --- | ---: | --- | --- |
| WAIT_FOR_DOOR | 15 | MUST | |
| START | 38 | MUST | |
| WAIT_FOR_GUEST | 8 | MUST | |
| GREETING | 37 | HIGH | |
| SAVE_FACE | 10 | HIGH | |
| NAVIGATE_TO_LIVING_ROOM | 34 / 39 | MUST | |
| FIND_SEAT | 15 | HIGH | |
| SHOW_VIDEO_TAKE_BAG | 4 | LOW | TAKE_BAG |
| TAKE_BAG | 34 | HIGH | NAVIGATE_TO_LIVING_ROOM (description still said there) |
| INTRODUCTION | 33 | MUST | (goes to END when there is no bag) |
| FOLLOW_PERSON | 55 | LOW | END |
| LEAVE_BAG | 49 | LOW | never |
| END | 5 | MUST | |

## Validation

12 dry runs per version, same seeds and guests as the baseline:

| Version | pts | Bag drop in time | Introduction done at (s) |
| --- | ---: | ---: | ---: |
| main | 734 ± 14 | 1 / 12 | 357 ± 19, latest 404 |
| chain + no wait area | 738 ± 19 | 2 / 12 | 341 ± 20, latest 389 |
| + video during TAKE_BAG | 732 ± 45 (750 ± 25 without 2 STT failures) | 4 / 12 | 337 ± 20, latest 382 |

- The introduction (220 pts) ends **19 s earlier** on average and 22 s earlier in the
  worst run: that margin is what keeps it under 420 s with slow navigation (model:
  +40 pts).
- Every cooperative run now gets the whole sheet (780) or misses only the bag drop. Late
  drops missed 420 s by 1-13 s before the video overlap.
- In 2 runs the STT heard nothing for 5 tries (the guest WAV played; an audio flake that
  is not about the chain), and FRIDA introduced a guest with "their favorite drink is
  Unknown": wrong info, -40. An unknown drink is now left out of the introduction
  (0 instead of -40).

## Re-measuring

On the HRI Orin (inside `home2-hri-ros-l4t`), one run:

```bash
python3 hri/benchmarks/sim_guest/sim_guest.py --ros-args -p wav_dir:=<wavs> -p answer_on_try:=1 &
DELAYS=hri/benchmarks/sim_guest/profiles/cal.json TIME_LIMIT=420 SEED=1 \
  python3 hri/benchmarks/sim_guest/hric_dryrun.py > run_tm.log
```

Then score the runs and search again (runs on a laptop, no ROS needed):

```bash
python3 hri/benchmarks/sim_guest/hric_score.py --pace runs/*_tm.log
python3 hri/benchmarks/sim_guest/hric_mc.py "runs/*_tm.log"
```

Copy the new means + 1 sd into the chain in `hric_task_manager.py`, and into `NEW_EST` in
`hric_mc.py`. Real-robot logs should replace the calibrated delays as soon as there are
full HRIC runs.
