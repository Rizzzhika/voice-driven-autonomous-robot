"""Stage 1 — streaming speech-to-text.

Audio arrives in ~100 ms chunks WHILE Push-to-Talk is held and is recognised as it
comes in, so when the button is released only the last fraction of a second is left
to finish — no file is saved and there is no fixed recording length.

    session = stt.start(places)        # on button press
    partial = session.feed(pcm16)      # for every chunk (16 kHz mono int16 bytes)
    text, conf = session.finish()      # on release — typically ~20–50 ms

Backends (STT_BACKEND):
    vosk  (default if voice_service/models/vosk-model exists) offline Kaldi recogniser,
          restricted to the command vocabulary + the robot's place names, which makes
          it faster and much more accurate for this job
    stub  no model; answers with demo phrases so the rest of the system can be tested

Audio front end (from the team's recording script): DC offset removal and RMS level,
used to report "no speech" instead of guessing.
"""

from __future__ import annotations

import itertools
import json
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VOSK_MODEL = os.environ.get("VOSK_MODEL", os.path.join(HERE, "models", "vosk-model"))
SAMPLE_RATE = 16000
SILENCE_RMS = 150.0          # int16 units; below this the recording is treated as silence
MAX_SECONDS = 15.0

NUMBER_WORDS = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten"]
DEMO_PHRASES = ["go to lab two", "inspect table a", "patrol the lab", "return to base", "go to reception"]


class SpeechToTextError(Exception):
    """Raised when audio can't be turned into text; shown as RECOGNITION ERROR."""


class AudioLevel:
    """Running DC offset and RMS of the recording (int16 scale)."""

    def __init__(self):
        self.n = 0
        self.sum = 0.0
        self.sum_sq = 0.0

    def add(self, pcm: np.ndarray):
        x = pcm.astype(np.float64)
        self.n += x.size
        self.sum += x.sum()
        self.sum_sq += (x * x).sum()

    @property
    def offset(self) -> float:
        return self.sum / self.n if self.n else 0.0

    @property
    def rms(self) -> float:
        """RMS after removing the DC offset: sqrt(mean(x²) − mean(x)²)."""
        if not self.n:
            return 0.0
        return float(np.sqrt(max(0.0, self.sum_sq / self.n - self.offset ** 2)))

    @property
    def seconds(self) -> float:
        return self.n / SAMPLE_RATE


def _remove_dc(pcm: np.ndarray, offset: float) -> bytes:
    return np.clip(pcm.astype(np.float64) - offset, -32768, 32767).astype("<i2").tobytes()


# ---------------------------------------------------------------- vosk
def command_vocabulary() -> set[str]:
    """Every word the robot's commands use (from the intent network's training sentences)."""
    import train_intent_net as T

    words = set()
    for label, templates in T.TEMPLATES.items():
        if label == "UNKNOWN":
            continue  # non-commands only add ways to mishear real commands ("no" vs "go")
        for t in templates:
            words.update(re.findall(r"[a-z]+", t.replace("<place>", "")))
    for s in T.PREFIX + T.SUFFIX + T.VERB_GO + T.VERB_INSPECT:
        words.update(re.findall(r"[a-z]+", s))
    words.update(["stop", "cancel", "halt", "abort"])   # recognised so we can say "use the button"
    words.update(["area", "room", "station", "point", "desk", "and", "then"])
    return words


def place_words(places: list[str]) -> set[str]:
    from command_parser import SPOKEN_ALIASES

    out = set()
    for p in places:
        for w in re.findall(r"[a-z]+|\d+", p.lower()):
            out.add(NUMBER_WORDS[int(w)] if w.isdigit() and int(w) <= 10 else w)
            # words the recogniser can hear in place of one it lacks ("co bot" for "cobot")
            for heard, word in SPOKEN_ALIASES.items():
                if word == w:
                    out.update(heard.split())
        # acronyms ("PLC1", "PID 2") can also be spelled out: "p l c one"
        for acro in re.findall(r"[A-Z]{2,}(?![a-z])", p):
            out.update(acro.lower())
    return out


class VoskSTT:
    name = "vosk"

    def __init__(self, path: str = VOSK_MODEL):
        import vosk

        vosk.SetLogLevel(-1)
        self.vosk = vosk
        self.model = vosk.Model(path)
        self.base_words = command_vocabulary()

    def start(self, places: list[str]) -> "VoskSession":
        words = sorted(self.base_words | place_words(places))
        grammar = json.dumps(words + ["[unk]"])
        rec = self.vosk.KaldiRecognizer(self.model, SAMPLE_RATE, grammar)
        rec.SetWords(True)
        return VoskSession(rec)


class VoskSession:
    def __init__(self, rec):
        self.rec = rec
        self.level = AudioLevel()
        self.parts: list[str] = []   # finished segments (Vosk splits on pauses)
        self.confs: list[float] = []

    def feed(self, data: bytes) -> str:
        pcm = np.frombuffer(data, dtype="<i2")
        self.level.add(pcm)
        if self.level.seconds > MAX_SECONDS:
            return self.text_so_far()
        if self.rec.AcceptWaveform(_remove_dc(pcm, self.level.offset)):
            self._take(json.loads(self.rec.Result()))
            return self.text_so_far()
        partial = json.loads(self.rec.PartialResult()).get("partial", "")
        return " ".join(self.parts + ([clean(partial)] if partial else [])).strip()

    def text_so_far(self) -> str:
        return " ".join(self.parts).strip()

    def _take(self, r: dict):
        text = clean(r.get("text", ""))
        if text:
            self.parts.append(text)
            self.confs += [w.get("conf", 1.0) for w in r.get("result", []) if w.get("word") != "[unk]"]

    def finish(self) -> tuple[str, float]:
        self._take(json.loads(self.rec.FinalResult()))
        if self.level.rms < SILENCE_RMS:
            raise SpeechToTextError("No speech detected — speak closer to the microphone")
        text = self.text_so_far()
        if not text:
            raise SpeechToTextError("Couldn't make out any command words")
        return text, float(np.mean(self.confs)) if self.confs else 0.5


def clean(text: str) -> str:
    return " ".join(w for w in text.split() if w != "[unk]")


# ---------------------------------------------------------------- stub
class StubSTT:
    name = "stub"

    def __init__(self):
        self._cycle = itertools.cycle(DEMO_PHRASES)

    def start(self, places: list[str]) -> "StubSession":
        return StubSession(self)


class StubSession:
    def __init__(self, owner: StubSTT):
        self.owner = owner
        self.level = AudioLevel()

    def feed(self, data: bytes) -> str:
        self.level.add(np.frombuffer(data, dtype="<i2"))
        return ""

    def finish(self) -> tuple[str, float]:
        if self.level.rms < SILENCE_RMS:
            raise SpeechToTextError("No speech detected (too quiet)")
        return next(self.owner._cycle), 0.95


def transcribe_pcm(engine, pcm16: np.ndarray, places: list[str]) -> tuple[str, float]:
    """Whole-recording helper (used by the WAV upload endpoint and tests)."""
    s = engine.start(places)
    data = pcm16.astype("<i2").tobytes()
    step = SAMPLE_RATE // 10 * 2
    for i in range(0, len(data), step):
        s.feed(data[i:i + step])
    return s.finish()


def load():
    backend = os.environ.get("STT_BACKEND", "").lower()
    if backend != "stub" and os.path.isdir(VOSK_MODEL):
        try:
            return VoskSTT()
        except ImportError:
            if backend == "vosk":
                raise
    return StubSTT()
