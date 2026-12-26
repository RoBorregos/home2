# HRIC dialog: detail level (#1534)

c5719a91 shortened every HRIC line to save time. This page records which lines stay short,
which longer wording came back, and how repeated instructions are shortened.

Measured on the HRI Orin with the real TTS (Kokoro, speed 1.15, cached playback).
A line costs about **1.0 s + 0.05 s per character**: trimming an already short line saves
little, long blocking lines save a lot.

## Rules

1. **Blocking line (`wait=True`) with no extra information** → keep the short wording.
2. **Line said while FRIDA moves (`wait=False` before a navigation)** → its length is free,
   use the warmer wording.
3. **Line whose duration does work** (the arm settles on the guest while it talks) → a bit
   longer is fine.
4. **Same instruction said again to the same person** (retry loops) → `say(..., short=...)`:
   the second time FRIDA says the short form.
5. **Lines that score** keep what scores: "I heard someone at the door" proves the doorbell
   (30 pts) and stays for both guests.

## Decisions

| Line | old (s) | short (s) | Decision |
| --- | ---: | ---: | --- |
| Waiting for the door | 2.7 | 1.9 | short (rule 1) |
| Heard the door, referee open it | 4.8 | 3.3 | short, but keep "I heard someone at the door" (rule 5) |
| Did not hear the doorbell | 6.6 | 3.8 | short (rule 1) |
| Greeting ("Hi, I'm Frida...") | 7.8 | 3.6 | short: in-between wording (5.6 s) adds nothing the questions don't (rule 1) |
| Stand still, remember your face | 4.2 | 3.7 | short |
| Bag video ("I'll take your bag...") | 6.5 | 4.0 | short: the display shows how (rule 1) |
| Hold out the bag / reach for your hand | 3.9 / 5.4 | 2.5 / 4.0 | short, keeps the safety part ("I won't close my gripper yet") |
| Closing the gripper in 3 | 3.7 | 3.2 | short |
| Follow me to the living room + description | 10.1 | 7.6 | **old wording back**: said while navigating (rule 2) |
| Introductions | 5.8 / 4.2 | 3.2 / 3.7 | **in-between**: "{a}, let me introduce you to {b}, their favorite drink is {c}." (4.0 s, rule 3) |
| Follow person lines | 3.5-5.4 | 2.3-3.4 | short |

## Repeated instructions

| Loop | First time | Repeated |
| --- | --- | --- |
| SAVE_FACE retry | "Please come closer and look at my camera." (2.7 s) | "Look at my camera, please." |
| TAKE_BAG hand not seen | "I could not detect your hand. Please extend it." (2.9 s) | "Please extend your hand." (1.8 s) |
| TAKE_BAG hand not reached | "I can't reach your hand. Please come closer." (2.8 s) | "Closer, please." (1.6 s) |
| FOLLOW / re-lock, person not seen | "I cannot see you yet. Please stand right in front of me." (3.4 s) | "I still can't see you." (1.7 s) |
| Re-lock | "I lost you. Please come back and stand in front of me." | "I lost you again, please come back." |

`current_attempts` was reset on the first SAVE_FACE retry, so "Please stand still..." was
said twice before the retry line; attempts now restart only when the state changes.

Left as is: the greeting, face and seat lines for guest 2 (a new listener), "What is your
name?" on a retry (already short), and confirmations ("Did you say X? Yes or no?", only
asked on low STT confidence).

## Dry runs

HRI Orin, real TTS/STT/LLM, simulated guest (`hri/benchmarks/sim_guest`), vision/navigation/
manipulation mocked with `profiles/real.json` (navigation 20 s), 420 s budget. Start button
to END; points from the 2026 HRIC sheet (doorbell, seats, intros, bag; follow not scored).

| Dialog | Cooperative guest (3 runs) | Forced retries (2) | Hesitant guest (1) |
| --- | --- | --- | --- |
| old (before c5719a91) | 388.9 ± 10.3 s, one run lost FOLLOW to the budget (645 vs 765 pts) | | |
| in-between | 382.8 s | | |
| short (main) | 374.0 s | 380.5 s | 377.2 s |
| this branch | 373.8 s | 375.7 s | 376.8 s |

The old greeting alone costs 9 s per guest. This branch keeps main's pace on a cooperative
guest (the warmer lines are said while moving) and saves ~5 s when retries repeat.
