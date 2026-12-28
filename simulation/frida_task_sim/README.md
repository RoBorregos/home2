# frida_task_sim

Task-level regression harness on top of `frida_gz_sim`. It runs the **real** task
manager headless in Gazebo against a seeded rulebook scenario, scores the run from
ground truth against the rulebook scoresheet (PPC 2026, HRIC 2027) and saves a replayable report.

```bash
./run.sh simulation --build                 # once, and after pulling
./run.sh simulation --task ppc --seed 3     # one run (add --gui for the Gazebo window)
./run.sh simulation --task hric --seed 1     # HRI Challenge 2027, see below
./run.sh simulation --scenario docker/simulation/logs/runs/<run>/scenario.json   # replay
./run.sh simulation --suite --tasks ppc --seeds 1,2,3   # several seeds + summary.md
./run.sh simulation --task ppc --seed 3 --hold          # stack only, to drive it by hand
./run.sh simulation --task ppc --seed 3 --spec <spec.json>   # another PPC spec
./run.sh simulation --test                  # unit tests, no simulator
```

While it runs the terminal shows the task as a referee would see it:

```
[00:16] REACHED the dining table
          +15 pts  Navigate to the table   (score 15)
[00:32] FRIDA: "I see a sponge."
[00:32] RECOGNIZED  sponge at dinner_table
          +10 pts  Correctly recognize an object   (score 25)
```

## What a run does

1. `scenario.py` builds the scenario from `(task, seed, venue)`: which objects, where,
   which category is trash, what the cabinet shelves hold.
2. `world.py` writes the Gazebo world: the map walls, the venue furniture, the objects,
   an arena door and a top-view camera, all in map coordinates.
3. `run_scenario.py` starts Gazebo, manipulation, navigation and the harness nodes,
   then the task manager, presses the start button and stops everything at the time limit.
4. `referee.py` watches Gazebo poses, robot speech and task topics and emits events.
5. `scoring.py` turns events into scoresheet rows; `report.py` writes the report.

Harness nodes (`launch/task_sim.launch.py`):

| Node | Stands in for |
|---|---|
| `gt_object_detector.py` | The object detector: same `/vision/detection_handler` service and detections topic, fed from Gazebo poses with a field-of-view and occlusion check, plus seeded misses and mislabels |
| `fake_hri.py` | The speech stack in PPC: logs what the robot says and holds the call as long as a voice would |
| `hric_director.py` | HRIC only: the guests, the speech stack, face recognition and gesture detection |
| `referee.py` | The human referee, including opening the arena door after the start signal |
| `recorder.py` | Records the top view with clock, score, events and speech drawn on it |

Navigation, MoveIt, the pick and place pipeline and the task manager are the real ones.

## HRI Challenge 2027

Runs `hric_2027_task_manager.py` with its own `hric_2027.json`. The seed puts one of the four
scenarios in each room and picks the guests' places, cues (raised hand, waving or calling
"Frida") and questions. The robot starts outside the laundry entrance and the clock starts
when the door opens. The world is the navigation map as walls, with no PPC furniture.

```bash
./run.sh simulation --task hric --seed 1 --only s1,s3        # only some scenarios
./run.sh simulation --task hric --seed 1 --llm scripted      # known-good replies, no LLM, uncapped speed
./run.sh simulation --task hric --seed 1 --interruption stop   # guests interrupt by saying "stop"
./run.sh simulation --suite --tasks hric --seeds 1,2,3 --llm scripted
```

| Scenario | Rulebook name |
|---|---|
| `s1` | Social Information Assistant |
| `s2` | Missing Information |
| `s3` | Interrupted Conversation |
| `s4` | Multi-Person Conversation |

The default `--llm real` sends the task manager's prompt to the `frida-llm` model at
`http://localhost:11434/v1` (`HRIC_LLM_URL` changes it) and caps the sim at real time, because
the model answers in wall time. Requests and replies are saved in `llm.jsonl`.

| File | Content |
|---|---|
| `arena.py` | Ground truth: rooms, furniture, where objects are kept, lines of sight |
| `questions.py` | What the guests ask and the facts a correct answer has |
| `dialogue.py` | What a guest says next and which rows the robot's replies earn |
| `guest_speech.py` | Speak, STT, keyword and LLM servers |
| `hric_director.py` | People perception, guest movement, gaze and approach judgements |

Replies are judged by the facts they mention, not by another LLM, so the same text always gets
the same verdict. By default a guest interrupts with the new request, as in the rulebook, and does
not say it again unless the robot asks. The rulebook gives no numbers for distances, gaze or
reaction times: the harness's own limits are at the end of `config/scoresheets/hric.yaml`.

Not covered: the real gesture detector, face recognition, STT, echo and noise.

### What the robot still lacks

Seen in the sim runs of December 2026, with the task manager as it is:

| Gap | Effect | Issue |
|---|---|---|
| The arm turns to a new speaker at 0.15 rad/s, after about 2 s to notice them | It takes 3.4 to 6.4 s, so "follow speaker changes" is lost and usually "attention on speaker" too | #1612 |
| A second guest outside the camera view is not noticed when they talk | Their question joins the first guest's conversation and both follow-ups fail (seed 9) | #1608, #1612 |
| Only the word "stop" interrupts the robot | A guest who just starts talking is talked over and the new request is lost | #1606 |
| The path ignores the people in the room | It passed 0.39 m from a bystander and, in one run, 0.16 m from the requester | #1613 |
| After a failed goal the task manager waits 90 s | Two failed goals cost most of a room's points | #1651 |
| A guest who calls the robot must also raise a hand | The robot cannot find them by voice | #1611 |

"About 2 s to notice" is the delay the stand-in copies from the real talking detector.

## Run directory

`docker/simulation/logs/runs/<task>_seed<N>_<time>/`

| File | Content |
|---|---|
| `report.html`, `report.md` | Score table, timeline and video |
| `overview.mp4` | Top view with the live score |
| `score.json` | Scoresheet rows and totals |
| `events.jsonl`, `transcript.jsonl` | Referee events and speech, in task seconds |
| `scenario.json` | The scenario; pass it to `--scenario` to replay the same setup |
| `final.json` | Where every object ended |
| `llm.jsonl` | HRIC only: every LLM request, reply and latency |
| `tm.log`, `stack_logs/`, `bt/` | Task manager log, stack logs, behaviour tree leaf log and state snapshots |

Exit code 0 means the run was scored, 2 means the stack or the task manager failed.

## Scoring

`config/scoresheets/<task>.yaml` lists every row of the rulebook sheet. Rows marked
`simulated: false` (dishwasher door and rack, tab slot, pouring, opening the milk) are
shown in the report but never scored, and the report states the score reachable in sim.

To add a row: add it to the YAML and count it in the task's function in `scoring.py`.

## Adding things

- Object: add it to `OBJECTS` in `catalog.py` (it must exist in
  `frida_constants/data/objects.json` to have a category).
- Venue: add `config/venues/<map>.yaml` with the furniture in map coordinates, placed in
  front of the matching sublocations of `areas_<map>.json`.
- Task: a generator in `scenario.py`, a scoresheet, a counter in `scoring.py` and an
  entry in `TASK_MANAGERS` in `run_scenario.py`.

## Known limits

- Grasp assist welds a grasp that ends within 6 cm of the object (`GRASP_MAX_GAP` in
  `run_scenario.py`; 3.5 cm in the plain sim): task runs judge task logic, not grasp quality.
- The cabinet is a guess at the real one; the shelf viewing poses do not see levels 2 and 3
  from the docked pose, so shelf scans come back empty there.

- Objects are coloured primitives; perception fidelity is not what this tests.
- The base has no collisions (see `frida_gz_sim`), so driving through furniture is not caught.
- Time is sim time: a slow machine does not shorten the 7 minutes.
