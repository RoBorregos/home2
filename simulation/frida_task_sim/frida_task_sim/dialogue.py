"""One guest conversation: what the guests say next and what the robot's replies earn.

Pure Python: the speech stand-in calls listen() when the robot listens, onset() when it
starts a sentence and robot_said() when the sentence ends.
"""

import re

CLOSING_CHECK = re.compile(
    r"(anything else|something else|any(thing)? more|further|other questions?)[^.!?]*\?",
    re.I,
)
FAREWELL = re.compile(r"\b(good ?bye|bye|have a (nice|good|great)|see you)\b", re.I)
REPEAT = re.compile(
    r"\brepeat\b|say (that|it) again|could not hear|couldn't hear|did not get|didn't get|didn't catch",
    re.I,
)
MISSING = re.compile(
    r"\b(two|three|four|several|multiple|more than one|different|do you mean|did not say|didn't say)\b",
    re.I,
)
ASKS_DETAIL = re.compile(
    r"\b(which|do you mean|are you (talking|asking|referring)|what (room|table|trash|one))\b",
    re.I,
)
NEAR_OR_FAR = re.compile(
    r"\b(far|close|near|nearby|next to|meters?|steps|yes|no)\b", re.I
)
UNKNOWN = re.compile(
    r"\b((do not|don't) (know|have (that|the|this))|not sure|no idea)\b", re.I
)
NUMBERS = "zero one two three four five six seven eight nine ten eleven twelve".split()
# How wrong a spoken distance may be (m)
DISTANCE_TOLERANCE = 1.5
# Sentences this long are part of an answer, not a filler (characters)
LONG_SENTENCE = 40
DECLINE = "No, thank you. That is all."
NOT_ME = "Sorry, I did not ask for help. Goodbye."


def normalize(text: str) -> str:
    return " ".join(re.findall(r"[a-z0-9.']+", text.lower().replace("_", " "))) + " "


def mentions(text: str, fact: str) -> bool:
    """Whole-word match that also takes plurals."""
    return (
        re.search(rf"\b{re.escape(fact.lower())}(s|es)?\b", normalize(text)) is not None
    )


def says_any(text: str, alternatives: list[str]) -> bool:
    return any(mentions(text, a) for a in alternatives)


def spoken_numbers(text: str) -> list[float]:
    words = normalize(text).split()
    values = [float(NUMBERS.index(w)) for w in words if w in NUMBERS]
    return values + [float(n) for n in re.findall(r"\d+(?:\.\d+)?", text)]


def correct(text: str, facts: dict) -> bool:
    """True when a reply has the facts it needs and none of another topic."""
    if not text.strip() or not facts or UNKNOWN.search(text):
        return False
    if not all(says_any(text, group) for group in facts.get("all", [])):
        return False
    some = facts.get("some")
    if some and sum(says_any(text, group) for group in some["of"]) < some["min"]:
        return False
    if "metres" in facts:
        numbers = spoken_numbers(text)
        right = any(abs(n - facts["metres"]) <= DISTANCE_TOLERANCE for n in numbers)
        if not (right if numbers else NEAR_OR_FAR.search(text)):
            return False
    return not says_any(text, facts.get("none", []) + facts.get("theirs", []))


class Conversation:
    """The guests' side of one room. judge(row, good, title, detail) receives every verdict."""

    def __init__(self, scenario: str, steps: list[dict], judge, natural: bool = True):
        self.scenario = scenario
        self.steps = steps
        self.judge = judge
        self.natural = natural  # interrupts with the new request instead of "stop"
        self.index = -1  # step whose answer is pending
        self.reply = ""  # what the robot said since the last guest line
        self.results: list[bool] = []
        self.repeated = False
        self.interrupted = False
        self.missed = False  # the robot talked over the pending request
        self.quiet = not steps  # the guests have nothing left to ask
        self.checked = False  # the robot asked if they need anything else
        self.declined = False
        self.closed = False

    @property
    def step(self) -> dict | None:
        return self.steps[self.index] if 0 <= self.index < len(self.steps) else None

    # ── Guests ──

    def listen(self) -> tuple[str, str] | None:
        """The guest's next line as (who, text), or None when they stay silent."""
        if self.closed:
            return None
        if self.scenario == "bystander":
            if self.declined:
                return None
            self.declined = True
            return "bystander", NOT_ME
        if not self.quiet:
            if self.step is not None and not self.reply.strip():
                return None
            line = self._answered()
            if line is not None:
                return line
        if self.checked and not self.declined:
            self.declined = True
            self.judge(
                "closing_check", True, "CLOSING", "asked if anything else is needed"
            )
            return self.steps[-1]["who"], DECLINE
        return None

    def _answered(self) -> tuple[str, str] | None:
        """Judge the pending answer and move to the next line."""
        step, text = self.step, self.reply
        self.reply = ""
        if step is not None:
            if self._asks_again(step, text):
                self.repeated = True
                return step["who"], step["say"]
            if not self._judge_step(step, text):
                self.quiet = True
        if not self.quiet and self.index + 1 < len(self.steps):
            self.index += 1
            self.repeated = False
            self.missed = self.missed and self.index == 1
            if self.missed:
                # The guest already said it and waits for the answer
                return None
            return self.step["who"], self.step["say"]
        self.quiet = True
        return None

    def _asks_again(self, step: dict, text: str) -> bool:
        """The robot did not answer yet and asks the guest to say it again, once."""
        if self.repeated or correct(text, step["facts"]):
            return False
        if self.interrupted and not (self.missed and self.index == 1):
            return False
        if REPEAT.search(text):
            return True
        return (
            "ambiguous" not in step and "?" in text and bool(ASKS_DETAIL.search(text))
        )

    # ── Robot ──

    def onset(self, text: str) -> float | None:
        """Fraction of this sentence after which a guest interrupts it, if they do."""
        step = self.step
        if step is None or self.interrupted or self.quiet:
            return None
        if "interrupt_at" not in step or REPEAT.search(text):
            return None
        # Interrupting before the answer starts would leave nothing to stop
        if len(text) < LONG_SENTENCE and not correct(self.reply + text, step["facts"]):
            return None
        self.interrupted = True
        return step["interrupt_at"]

    def interruption(self) -> str:
        """What the guest says over the robot."""
        return self.steps[self.index + 1]["say"] if self.natural else "Stop."

    def robot_said(self, text: str, stopped: bool | None = None):
        """A sentence ended; stopped tells whether an interrupted one was cut in time."""
        if self.closed:
            return
        self.reply += " " + text
        if stopped is not None:
            self.missed = self.natural and not stopped
            detail = "went quiet" if stopped else "kept talking over the guest"
            self.judge("s3_stop", stopped, "INTERRUPTION", detail)
        last = self.quiet or self.index == len(self.steps) - 1
        if last and CLOSING_CHECK.search(text) and not self.checked:
            self.checked = True
        if FAREWELL.search(text):
            self.close()

    def close(self):
        """The robot said goodbye."""
        if not self.quiet and self.step is not None and self.reply.strip():
            # The goodbye can come in the same breath as the last answer
            if self.index == len(self.steps) - 1:
                self._judge_step(self.step, self.reply)
                self.quiet = True
        self.closed = True
        self._judge_two_guests()
        if self.scenario == "bystander":
            return
        if not self.declined:
            detail = "did not wait for the answer" if self.checked else "did not check"
            self.judge("closing_check", False, "CLOSING", detail)
        detail = "said goodbye" if self.quiet else "left before the guests finished"
        self.judge("conclude", self.quiet, "CLOSING", detail)

    # ── Verdicts ──

    def _judge_step(self, step: dict, text: str) -> bool:
        """Judge one reply; False ends the guests' questions."""
        text = text.strip()
        good = correct(text, step["facts"])
        self.results.append(good)
        if self.scenario == "s2" and "ambiguous" in step:
            return self._judge_clarification(step, text)
        if self.scenario == "s3" and self.index == 0:
            self.judge("s3_initial", good, "ANSWER", text)
        elif self.scenario == "s3" and self.index == 1:
            self._judge_change(step, text, good)
        elif self.scenario == "s4":
            self._judge_association(step, text, good)
        else:
            self.judge(step["row"], good, "ANSWER", text)
        return True

    def _judge_clarification(self, step: dict, text: str) -> bool:
        # Listing every option is guessing too
        guessed = correct(text, {**step["ambiguous"], "none": []})
        asked = "?" in text and bool(ASKS_DETAIL.search(text)) and not guessed
        asked = asked and not REPEAT.search(text)
        detected = asked or bool(MISSING.search(text)) and not guessed
        self.judge("s2_detect", detected, "MISSING INFORMATION", text)
        self.judge("s2_clarify", asked, "CLARIFICATION", text)
        return detected or asked

    def _judge_change(self, step: dict, text: str, good: bool):
        facts = step["facts"]
        some = facts.get("some", {}).get("of", [])
        new = any(says_any(text, group) for group in some + facts.get("all", []))
        old = says_any(text, facts.get("none", []))
        revised = not REPEAT.search(text) and not old and "?" not in text.split(".")[0]
        self.judge("s3_resume", revised and new, "REVISED ANSWER", text)
        self.judge("s3_adapt", new and not old, "NEW INFORMATION", text)
        self.judge("s3_updated", good, "ANSWER", text)

    def _judge_association(self, step: dict, text: str, good: bool):
        others = [
            s["facts"]
            for s in self.steps
            if s["who"] != step["who"] and "metres" not in s["facts"]
        ]
        mixed = not good and any(correct(text, facts) for facts in others)
        self.judge("", good, "ANSWER", f"to {step['who']}: {text}")
        if mixed or says_any(text, step["facts"].get("theirs", [])):
            self.judge(
                "wrong_association", False, "MIXED UP", f"{step['who']} got: {text}"
            )
            step["mixed"] = True

    def _judge_two_guests(self):
        if self.scenario != "s4":
            return
        got = self.results + [False] * (len(self.steps) - len(self.results))
        mixed = any(s.get("mixed") for s in self.steps)
        self.judge("s4_include", len(self.results) > 1, "SECOND GUEST", "answered both")
        self.judge("s4_initial", got[0] and got[1], "ANSWER", "both first questions")
        everyone = all(got) and not mixed
        self.judge(
            "s4_asking", everyone, "ANSWER", "each answer to the guest who asked"
        )
        self.judge("s4_followups", got[2] and got[3], "CONTEXT", "both follow-ups")

    # ── Scripted language model ──

    def expected(self) -> dict:
        """The reply a perfect language model would give now."""
        if self.declined or self.step is None:
            return {"intent": "goodbye", "reply": "Goodbye!"}
        intent = "clarify" if "ambiguous" in self.step else "answer"
        return {"intent": intent, "reply": self.step["reply"]}
