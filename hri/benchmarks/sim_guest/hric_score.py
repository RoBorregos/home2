#!/usr/bin/env python3
"""Score an HRIC dry-run tm log against the RoboCup@Home 2026 HRIC sheet
(simulation/frida_task_sim/config/scoresheets/hric.yaml on sim/hric-harness).
Only what happens within 420 s of the start button counts (the referee stops the run).

Assumptions (dry run, nothing physical): gaze rows count when the line is said; the
description is worth 2 correct attributes; bag_drop_area needs the host's destination
(FOLLOW_PERSON) and the bag placed; follow_host is 0 (HRIC runs with should_follow_person off).
Expected answers come from the sim_guest WAVs: Charlie/lemonade and Jane/milk.

    python3 hric_score.py <tm.log>...            -> each run's score rows and total
    python3 hric_score.py --pace <tm.log>...     -> plus the pace: seconds per state, mean +- sd
"""

import re
import statistics as st
import sys
from collections import defaultdict

EXPECT = [("charlie", "lemonade"), ("jane", "milk")]


def events(path):
    t0 = None
    with open(path, errors="ignore") as f:
        lines = f.readlines()
    for line in lines:
        m = re.match(r"\[\w+\] \[(\d+\.\d+)\]", line)
        if not m:
            continue
        t = float(m[1])
        if "Start button pressed" in line:
            t0 = t
        if t0 is not None:
            yield t - t0, line.split("]: ", 1)[-1].strip()


def score(path, limit=420.0):
    rows, guest, info, ended = {}, 0, [], None

    def add(row, pts, cap):
        n, p = rows.get(row, (0, 0))
        if n < cap:
            rows[row] = (n + 1, p + pts)

    confirms = [0, 0]
    dest = False
    for t, msg in events(path):
        if t > limit:
            break
        said = (
            msg.split("Sending to saying service: ", 1)[1]
            if "Sending to saying service: " in msg
            else ""
        )
        if re.search(r"Heard a .* at the door", msg):
            add("doorbell", 30, 2)
        if (
            said.startswith("Did you say") and guest < 2
        ):  # later ones are FOLLOW's destination
            confirms[guest] += 1
        if m := re.search(r"Guest name: (.*), Guest drink: (.*)", msg):
            info.append((m[1].strip().lower(), m[2].strip().lower()))
            add("look_at_guest", 50, 2)
            guest += 1
        if said.startswith("Please take a seat where my arm points"):
            add("offer_seat", 100, 2)
        if said.startswith("Please follow me to the living room"):
            add("attribute_correct", 40, 1)  # 2 attributes x 20
        intro = re.search(
            r"(?:introduce you to|[Tt]his is) (.+?)(?:,? (?:and )?their favorite drink is (.+?))?\.?$",
            said,
        )
        if intro and len(info) == 2:
            name, drink = intro[1].strip().lower(), (intro[2] or "").strip().lower()
            idx = 0 if name == info[0][0] else 1  # who is being introduced
            for got, want in ((name, EXPECT[idx][0]), (drink, EXPECT[idx][1])):
                if got:  # a drink left out scores 0
                    add("intro_info", 30, 4) if want in got else add(
                        "wrong_info", -40, 4
                    )
            add("intro_gaze", 50, 2)
        if said.startswith("Please hand me the bag"):
            add("bag_handover", 50, 1)
        if said.startswith("Place the bag in my gripper"):
            add("bag_handover", 50, 1)
            add("bag_assistance", -25, 1)
        if said.startswith("Okay, I will navigate to"):
            dest = True
        # when the bag is down, not when announced
        if dest and "Bag placed on the floor" in msg:
            add("bag_drop_area", 50, 1)
        if "=== FINAL TIMING REPORT ===" in msg:
            ended = t
    for g in range(min(len(info), 2)):
        answered = sum(
            1 for v in info[g] if v and not v.startswith("guest") and v != "unknown"
        )
        for _ in range(max(answered - confirms[g], 0)):
            add("no_confirmation", 15, 4)
    total = sum(p for _, p in rows.values())
    return total, rows, ended


def pace(paths):
    """State -> seconds of each run (all occurrences of the state summed)."""
    per = defaultdict(list)
    for p in paths:
        run = defaultdict(float)
        with open(p, errors="ignore") as f:
            lines = f.readlines()
        for line in lines:
            if m := re.search(r"State '(\w+)' took ([\d.]+) seconds", line):
                run[m[1]] += float(m[2])
        for k, v in run.items():
            per[k].append(v)
    return per


if __name__ == "__main__":
    paths = [a for a in sys.argv[1:] if not a.startswith("--")]
    totals, scores = [], []
    for p in paths:
        total, rows, ended = score(p)
        print(
            f"{p}: {total} pts, "
            + (f"ended {ended:.0f} s" if ended else "cut at the limit")
        )
        for r, (n, pts) in sorted(rows.items()):
            print(f"  {r:18} x{n}  {pts:+d}")
        scores.append(total)
        totals.append(ended)
    if len(paths) > 1:
        ok = [t for t in totals if t]
        print(
            f"{len(paths)} runs: {st.mean(scores):.0f} +- {st.pstdev(scores):.0f} pts, "
            f"{len(ok)} ended in time"
            + (f", {st.mean(ok):.1f} +- {st.pstdev(ok):.1f} s" if ok else "")
        )
    if "--pace" in sys.argv:
        for state, v in sorted(pace(paths).items(), key=lambda kv: -st.mean(kv[1])):
            print(
                f"  {state:24} {st.mean(v):6.1f} +- {st.pstdev(v):5.1f} s  (n={len(v)})"
            )
