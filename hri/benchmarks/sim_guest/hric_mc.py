#!/usr/bin/env python3
"""Find the HRIC step priorities that score most in 420 s (#1535).

Replays HRIC's step chain thousands of times with step durations drawn from measured dry runs
(hric_dryrun.py logs), drives the real TimeBudget with a fake clock, skips steps the way
hric_task_manager.py does (skip_to + budget.affords) and scores the 2026 HRIC sheet: a step's
points count only if it ends before 420 s. A second pass replaces the ~25 s navigation legs
with real-robot legs (incl. 43 s and 70 s ones) to stress the arrangement.

    python3 hric_mc.py "runs/base_*_tm.log" [--top 15] [--n 1500]
"""

import argparse
import glob
import itertools
import random
import re
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "task_manager"))
from task_manager.utils.time_budget import Priority, Step, TimeBudget

M, H, L = Priority.MUST, Priority.HIGH, Priority.LOW
LIMIT = 420.0
ORDER = [
    "WAIT_FOR_DOOR", "START", "WAIT_FOR_GUEST", "GREETING", "SAVE_FACE",
    "NAVIGATE_TO_LIVING_ROOM", "FIND_SEAT", "NAVIGATE_TO_WAIT_AREA",
    "WAIT_FOR_DOOR", "START", "WAIT_FOR_GUEST", "GREETING", "SAVE_FACE",
    "SHOW_VIDEO_TAKE_BAG", "TAKE_BAG", "NAVIGATE_TO_LIVING_ROOM", "FIND_SEAT",
    "INTRODUCTION", "FOLLOW_PERSON", "LEAVE_BAG", "END",
]  # fmt: skip
END = len(ORDER) - 1
# Points of a step that ends before the limit (hric_score.py rows): doorbell 30; greeting =
# look at guest 50 + 2 answers without confirmation 30; seat 100; description 2 x 20; bag 50;
# introduction 2 x (name + drink 30 + gaze 50) = 220; bag drop 50 (needs destination + bag).
POINTS = {0: 30, 3: 80, 6: 100, 8: 30, 11: 80, 14: 50, 15: 40, 16: 100, 17: 220, 19: 50}
NEEDS = {19: (18, 14), 17: (4,), 16: (15,)}
# steps that are mostly one ~25 s cross-room leg in the profile
NAV_LEGS = (1, 5, 9, 15, 18)
REAL_NAV = [24.2, 43.2, 24.6, 24.8, 25.6, 28.1, 70.1]  # robot evidence logs, main Orin

# hric_task_manager.py on main
MAIN_PRIO = [M, M, M, H, H, M, H, M, M, M, M, H, H, L, H, M, H, M, L, H, M]
MAIN_EST = [12, 20, 5, 25, 8, 20, 12, 20, 12, 20, 5, 25, 8, 10, 25, 20, 12, 15, 60, 10, 5]  # fmt: skip
MAIN_SKIP = {13: 14, 18: 19}
# this branch: mean + 1 sd per state (one value for both guests), no wait area, bag/follow/drop
# skippable. FOLLOW is LOW (as HIGH every HIGH retry/wait would keep time for it). Nothing
# scores after it, so it runs whenever the follow itself fits: being cut at 420 s costs nothing.
NEW_PRIO = [M, M, M, H, H, M, H, L, M, M, M, H, H, L, H, M, H, M, L, L, M]
NEW_EST = [15, 38, 8, 37, 10, 34, 15, 0, 15, 38, 8, 37, 10, 4, 34, 39, 15, 33, 55, 49, 5]  # fmt: skip
NEW_SKIP = {13: 14, 14: 15, 18: END}


def steps_of(tm_log):
    """{ORDER index: seconds} of one run; retries of a state are merged, skipped steps missing."""
    seq = []
    with open(tm_log, errors="ignore") as f:
        for line in f:
            m = re.search(r"State '(\w+)' took ([\d.]+) seconds", line)
            if not m or m[1] in ("WAIT_FOR_BUTTON", "DEBUG"):
                continue
            if seq and seq[-1][0] == m[1]:
                seq[-1][1] += float(m[2])
            else:
                seq.append([m[1], float(m[2])])
    out, j = {}, 0
    for name, dur in seq:
        while j < len(ORDER) and ORDER[j] != name:
            j += 1
        if j < len(ORDER):
            out[j] = dur
            j += 1
    return out


def simulate(policy, durations):
    """One run with fixed step durations -> (points, end time)."""
    chain = [Step(n, policy["est"][i], policy["prio"][i]) for i, n in enumerate(ORDER)]
    t = [0.0]
    budget = TimeBudget(LIMIT, chain, clock=lambda: t[0])
    done, i = set(), 0
    while i < len(ORDER):
        target = policy["skip"].get(i)
        if target is not None and not budget.affords(ORDER[i]):
            i = target
            continue
        budget.enter(ORDER[i])
        t[0] += durations[i]
        if t[0] <= LIMIT:
            done.add(i)
        i += 1
    pts = sum(
        p
        for k, p in POINTS.items()
        if k in done and all(n in done for n in NEEDS.get(k, ()))
    )
    return pts, t[0]


def draws(pools, n, slow_nav, seed=1):
    """The same n sampled runs for every policy (common random numbers)."""
    rng = random.Random(seed)
    out = []
    for _ in range(n):
        d = [rng.choice(pools[i]) if pools[i] else 0.0 for i in range(len(ORDER))]
        if slow_nav:
            for k in NAV_LEGS:
                d[k] = max(d[k] + rng.choice(REAL_NAV) - 25.0, 1.0)
        out.append(d)
    return out


def grid(pools):
    """Estimates = measured mean + k sd; priorities and skip targets of the optional steps."""
    mean = [st.mean(v) if v else 0.0 for v in pools.values()]
    sd = [st.pstdev(v) if len(v) > 1 else 0.0 for v in pools.values()]
    yield "main", {"prio": MAIN_PRIO, "est": MAIN_EST, "skip": MAIN_SKIP}
    yield "branch", {"prio": NEW_PRIO, "est": NEW_EST, "skip": NEW_SKIP, "off": {7}}
    # optional steps: wait area 7, video 13, bag 14, seat 6/16, follow 18, drop 19
    for k, video, bag, seat, follow, drop, follow_to, wait_area in itertools.product(
        (0.0, 0.5, 1.0),
        (L, None),
        (H, L),
        (H, L, None),
        (H, L),
        (H, L),
        (19, END),
        (M, L, None),
    ):
        prio = list(MAIN_PRIO)
        prio[14], prio[6], prio[16], prio[18], prio[19] = (
            bag,
            seat or H,
            seat or H,
            follow,
            drop,
        )
        skip = {14: 15, 18: follow_to, 19: END}
        # LOW / None (off): wait for the 2nd doorbell at the seats instead
        prio[7] = wait_area or L
        if wait_area == L:
            skip[7] = 8
        if seat:  # None = HIGH but never skipped, as on main
            skip.update({6: 7, 16: 17})
        est = [round(m + k * s, 1) for m, s in zip(mean, sd)]
        off = {i for i, o in ((7, wait_area), (13, video)) if o is None}
        for i in off:  # never done
            est[i] = 0.0
        if video is not None:
            prio[13] = video
            skip[13] = 14
        name = (
            f"est+{k}sd video={'off' if video is None else 'L'} bag={bag.name[0]} "
            f"seat={seat.name[0] if seat else 'H-keep'} follow={follow.name[0]}->{'drop' if follow_to == 19 else 'end'} "
            f"drop={drop.name[0]} wait_area={wait_area.name[0] if wait_area else 'off'}"
        )
        yield name, {"prio": prio, "est": est, "skip": skip, "off": off}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--n", type=int, default=1500)
    ap.add_argument("--top", type=int, default=15)
    a = ap.parse_args()
    # self-check: with instant steps everything fits and scores the whole sheet
    assert simulate(
        {"prio": MAIN_PRIO, "est": MAIN_EST, "skip": MAIN_SKIP}, [0.0] * len(ORDER)
    ) == (sum(POINTS.values()), 0.0)
    runs = [steps_of(p) for g in a.logs for p in sorted(glob.glob(g))]
    pools = {i: [r[i] for r in runs if i in r] for i in range(len(ORDER))}
    print(f"{len(runs)} runs")
    for i, v in pools.items():
        if v:
            print(
                f"  {i:2} {ORDER[i]:24} n={len(v):2} {st.mean(v):6.1f} +- {st.pstdev(v):4.1f} s"
            )
    sets = {"base": draws(pools, a.n, False), "slow nav": draws(pools, a.n, True)}
    rows = []
    for name, pol in grid(pools):
        res = {}
        for label, ds in sets.items():
            off = pol.get("off", ())
            ds = [[0.0 if i in off else x for i, x in enumerate(d)] for d in ds]
            r = [simulate(pol, d) for d in ds]
            res[label] = (
                st.mean(p for p, _ in r),
                sum(t <= LIMIT for _, t in r) / len(r),
            )
        rows.append((name, res))
    # most points first; on a tie, the arrangement that ends in time more often
    rows.sort(
        key=lambda r: (
            -sum(v[0] for v in r[1].values()),
            -sum(v[1] for v in r[1].values()),
        )
    )
    print(
        f"\n{'arrangement':84} {'base pts':>8} {'in time':>7} {'slow pts':>8} {'in time':>7}"
    )
    shown = rows[: a.top] + [r for r in rows[a.top :] if r[0] in ("main", "branch")]
    for name, res in shown:
        (b, bt), (s, stt) = res["base"], res["slow nav"]
        print(f"{name:84} {b:8.1f} {bt:7.0%} {s:8.1f} {stt:7.0%}")
    names = [r[0] for r in rows]
    print(
        f"(main ranks {names.index('main') + 1}, branch {names.index('branch') + 1} of {len(rows)})"
    )


if __name__ == "__main__":
    main()
