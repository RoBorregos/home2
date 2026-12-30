---
name: unsupervised-session
description: Rules for night or unsupervised sessions, where the agent works alone for hours with no one to answer questions. Use whenever the user says they will be away, asks for overnight work, or says "work without supervision".
---

# Unsupervised sessions

No one will answer questions until the user comes back. The goal is to find the work finished, verified, and easy to review.

## 1. No plan, no work

Never start unsupervised work without a plan the user has approved. If there is none, write it, get it approved, and only then start. The plan must have:

- **Context**: the problem and why it matters.
- **Goal and success criteria**: measurable numbers, e.g. "≥ 90 % over the error matrix, 5/5 in the nominal case".
- **Workspace**: branch, worktree, and machine. Say whether to open a PR.
- **Steps**: each step ends with a check that proves it works, then a commit.
- **Fallbacks**: what to do if a step is blocked.
- **Limits**: run budget (sims, hours), what must not change, and which machines to use.
- **Verification**: how the final result is measured.

Save the plan in a file. Re-read it, and the status file, after every context compaction.

## 2. Never ask, decide

- Do not ask the user anything, and do not wait for an answer. Make the best decision with the code, the docs, and the data at hand.
- Choose the safest option that still meets the goal, and the one that is easiest to revert.
- Write each non-obvious decision and its reason in the status file, so the user can review it in the morning.

## 3. Keep going until the goals are met

- Do not stop at "good enough" or at the first result that passes. Stop only when every success criterion in the plan is met and verified, or every remaining item is blocked.
- Do not end the turn while work is pending. Run long jobs in the background with a timeout, and keep working on something else meanwhile.
- If a result is worse than the plan expected, find the cause, fix it, and measure again.

## 4. Blocked

- After about 3 different attempts at the same problem, write what was tried and what failed in the status file. Then move on to the parts of the plan that do not depend on it.
- A workaround must be minimal, documented, and must not hide the problem. Never weaken a test or a check to make it pass.

## 5. Workspace and git

- Work on your own branch, in a separate git worktree (e.g. `~/Documents/home2-<topic>`), never on `main` or on someone else's branch.
- Commit after each step passes its check. Use a single short English line, authored by the user, with no AI attribution. Push regularly so the work is not lost.
- Never force-push, rewrite pushed history, or delete branches.
- Open a PR only if the plan says so, and always as a draft.

## 6. Safety

- Do not use destructive or global commands: `./run.sh --stop|--down|--build|--clean`, `docker system prune`, `docker rmi`, `git reset --hard`, `git clean`, reboots.
- Do not touch other people's containers, screens, checkouts, or processes. Stop only processes you started, by PID. `pkill -f <pattern>` can kill its own shell when the pattern is in the same command line.
- Never move the real robot. Use the Orins or shared servers only if the plan says so, and then follow `docs/ai/orin.md`.
- Pass passwords and tokens only through environment variables (e.g. `SSHPASS` with `sshpass -e`). Never write them to files, logs, or commits.
- Do not change host config (`/etc`, drivers, the docker daemon).

## 7. Running simulations and tests

- Keep to the plan's run budget. Without one, run at most 10 simulations.
- Restart the sim between trials, so one trial cannot affect the next.
- Give every wait a timeout. A hung launch must fail the trial, not stall the night.
- Run the area's tests before each commit. After adding new files to a package, rebuild it, because `--symlink-install` only links files that already existed.
- Measure from ground truth (sim state, logs), not from the code's own success flag. Keep a baseline (before) next to every result (after).
- Keep the trial scripts, logs, and score files in the worktree's log folder so the runs can be repeated.

## 8. Code

- Follow the root instructions file, `docs/ai/`, and the README of every area you touch. Extend what exists, and keep the diff as small as possible.
- Keep real-robot behaviour unchanged unless the plan changes it on purpose. Put new behaviour behind a parameter or mode, and keep the old path available.
- Sim-only fixes stay in the simulation packages, never in robot code.

## 9. Status file

Keep `<TOPIC>_STATUS.md` at the worktree root, and update it after every step. It holds:

- Done steps, with the commit and the result numbers.
- The current step and what is running, including log paths.
- Decisions and their reasons.
- Blockers and what was tried.

It must let a fresh session, or the user, resume without the conversation.

## 10. Final report

When done, give the user a short report:

- Results against each success criterion, before and after.
- What changed from the plan, and why.
- What still needs checking on the real robot.
- Where the branch, commits, logs, and videos are.

Do not claim anything that was not measured.
