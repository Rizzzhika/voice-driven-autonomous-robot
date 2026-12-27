"""Stage 3 — command parser.  (text, intent) -> structured robot command

Finds the destination (a place name the robot knows, e.g. "Table 2"), checks the
command is complete and valid, and returns the structured command the robot accepts:

    {"intent": "INSPECT", "destination": "Table 2"}

Spoken numbers are normalised ("table two" -> "table 2"), names written together or
spelled out match ("plc1", "P L C 1" -> "plc 1"), and near-misses are matched
("station too" -> "Station2"). A spoken number must match exactly ("plc 4" is not PLC1).
"""

from __future__ import annotations

import difflib
import re

NUMBER_WORDS = {
    "zero": "0", "one": "1", "two": "2", "three": "3", "four": "4",
    "five": "5", "six": "6", "seven": "7", "eight": "8", "nine": "9", "ten": "10",
}
DIGIT_WORDS = {v: k for k, v in NUMBER_WORDS.items()}
TASK_INTENTS = {"NAVIGATE", "INSPECT", "PATROL", "RETURN"}
MIN_INTENT_CONFIDENCE = 0.6


# Words the speech model may hear instead of a place word it does not know
# (Vosk's small English model has no "cobot").
SPOKEN_ALIASES = {
    "co bot": "cobot", "co bots": "cobot", "cobalt": "cobot", "cobots": "cobot",
}
NEVER_A_PLACE = {"robot", "rover"}   # "robot ..." must not fuzzy-match "Cobot"


def normalise(text: str) -> str:
    t = re.sub(r"[^a-z0-9 ]+", " ", text.lower())
    t = re.sub(r"([a-z])(\d)", r"\1 \2", t)                # "plc1" -> "plc 1"
    t = re.sub(r"(\d)([a-z])", r"\1 \2", t)
    t = re.sub(r"\b(?:[a-z] ){1,}[a-z]\b", lambda m: m.group(0).replace(" ", ""), t)  # "p l c" -> "plc"
    t = " ".join(NUMBER_WORDS.get(w, w) for w in t.split())
    for heard, word in SPOKEN_ALIASES.items():
        t = re.sub(rf"\b{heard}\b", word, t)
    return t.strip()


def find_place(text: str, places: list[str]):
    """Return (place, score) for the place mentioned in the text (same matching as mask_places)."""
    _, place, score = mask_places(text, places)
    return place, score


def mask_places(text: str, places: list[str]):
    """Replace the place mentioned in the text with the token "<place>".

    The intent network only ever sees "<place>", so it learns the sentence pattern
    ("inspect <place>") and works for any place name without retraining.
    Returns (masked_text, place, score).
    """
    tokens = normalise(text).split()
    best = None  # (score, length, start, place)
    for p in places:
        pt = normalise(p).split()
        spoken = " ".join(DIGIT_WORDS.get(w, w) for w in pt)   # "lab 2" -> "lab two"
        n = len(pt)
        if not n:
            continue
        for i in range(len(tokens) - n + 1):
            window = tokens[i:i + n]
            if any(w in NEVER_A_PLACE for w in window):
                continue
            # a number must match exactly: "plc 4" is not PLC1, "station 2" is not Station1
            if [w for w in window if w.isdigit()] and \
                    [w for w in window if w.isdigit()] != [w for w in pt if w.isdigit()]:
                continue
            joined = " ".join(window)
            score = 1.0 if window == pt else max(difflib.SequenceMatcher(None, joined, " ".join(pt)).ratio(),
                                                 difflib.SequenceMatcher(None, joined, spoken).ratio())
            if score >= 0.75 and (best is None or (score, n) > (best[0], best[1])):
                best = (score, n, i, p)
    if best is None:
        return " ".join(tokens), None, 0.0
    score, n, i, place = best
    masked = tokens[:i] + ["<place>"] + tokens[i + n:]
    return " ".join(masked), place, score


def parse(text: str, intent: str, intent_conf: float, places: list[str]) -> dict:
    """Returns {"valid", "intent", "destination", "confidence", "reason"}."""
    if intent not in TASK_INTENTS:
        if re.search(r"\b(stop|cancel|halt|abort)\b", normalise(text)):
            return _invalid("Stop/cancel by voice is not supported — use the Cancel Task or E-STOP button")
        return _invalid("Not a robot command")
    if intent_conf < MIN_INTENT_CONFIDENCE:
        return _invalid("Not sure what you meant — please repeat")

    place, pscore = find_place(text, places)
    home = next((p for p in places if p.lower() == "home"), "Home")

    if intent == "PATROL":
        return _valid("PATROL", None, intent_conf)
    if intent == "RETURN" or (intent == "NAVIGATE" and place == home):
        return _valid("RETURN", None, intent_conf)
    if intent == "NAVIGATE":
        if not place:
            return _invalid("No known destination in the command")
        return _valid("NAVIGATE", place, intent_conf * pscore)
    # INSPECT: destination optional (inspect where the robot is)
    if place == home:
        place = None
    return _valid("INSPECT", place, intent_conf * (pscore if place else 1.0))


def _valid(intent, destination, conf):
    return {"valid": True, "intent": intent, "destination": destination, "confidence": round(conf, 3), "reason": None}


def _invalid(reason):
    return {"valid": False, "intent": None, "destination": None, "confidence": 0.0, "reason": reason}
