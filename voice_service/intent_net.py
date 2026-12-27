"""Stage 2 — the NumPy intent network.  text -> (intent, confidence)

A small multilayer perceptron, pure NumPy (no PyTorch/TensorFlow), ~30 k parameters,
well under a millisecond per command on a laptop CPU.

    text ──► mask the place name ("inspect table a" -> "inspect <place>")
         ──► bag of words + word pairs (bigrams), from a fixed vocabulary
         ──► Dense(32, ReLU) ──► Dense(5) ──► softmax
         ──► NAVIGATE | INSPECT | PATROL | RETURN | UNKNOWN

Masking the place first means the network learns sentence *patterns*, so new places
(added from AprilTags) work without retraining. The place itself is read by the
command parser (stage 3).

Train / retrain with:   python voice_service/train_intent_net.py
Weights live in voice_service/models/intent_net.npz:
    vocab (str[]), labels (str[]), W1, b1, W2, b2
If the file is missing, a keyword-rule fallback with the same interface is used.
"""

from __future__ import annotations

import os
import re

import numpy as np

import command_parser

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.environ.get("INTENT_MODEL", os.path.join(HERE, "models", "intent_net.npz"))
LABELS = ["NAVIGATE", "INSPECT", "PATROL", "RETURN", "UNKNOWN"]


def tokenize(text: str) -> list[str]:
    """Words of an (already masked) sentence; keeps the <place> token."""
    return re.findall(r"<place>|[a-z0-9]+", text.lower())


def ngrams(tokens: list[str]) -> list[str]:
    """Unigrams + bigrams ("go to", "look at") — word order matters for commands."""
    return tokens + [f"{a} {b}" for a, b in zip(tokens, tokens[1:])]


def prepare(text: str, places: list[str] | None) -> str:
    """Normalise spoken numbers and replace the place name with <place>."""
    masked, _, _ = command_parser.mask_places(text, places or [])
    return masked


def featurize(text: str, vocab: dict) -> np.ndarray:
    x = np.zeros(len(vocab), dtype=np.float32)
    for g in ngrams(tokenize(text)):
        i = vocab.get(g)
        if i is not None:
            x[i] = 1.0
    return x


def forward(X: np.ndarray, W1, b1, W2, b2):
    """Returns (probabilities, hidden activations). X: (n, features)."""
    h = np.maximum(0.0, X @ W1 + b1)
    z = h @ W2 + b2
    z = z - z.max(axis=1, keepdims=True)
    p = np.exp(z)
    return p / p.sum(axis=1, keepdims=True), h


class IntentNet:
    name = "numpy-mlp"

    def __init__(self, path: str = MODEL_PATH):
        d = np.load(path, allow_pickle=False)
        self.vocab = {w: i for i, w in enumerate(d["vocab"].tolist())}
        self.labels = d["labels"].tolist()
        self.W1, self.b1, self.W2, self.b2 = d["W1"], d["b1"], d["W2"], d["b2"]

    def predict(self, text: str, places: list[str] | None = None) -> tuple[str, float]:
        x = featurize(prepare(text, places), self.vocab)[None, :]
        if not x.any():
            return "UNKNOWN", 1.0  # no known words at all
        p, _ = forward(x, self.W1, self.b1, self.W2, self.b2)
        k = int(p[0].argmax())
        return self.labels[k], float(p[0, k])


class RuleIntentModel:
    """Fallback until intent_net.npz exists. Same interface as IntentNet."""

    name = "rules"
    RULES = [
        ("PATROL", ("patrol", "patrolling", "do a round", "make a round")),
        ("INSPECT", ("inspect", "inspection", "check", "look at", "examine")),
        ("RETURN", ("return", "go home", "come back", "go back", "base", "come home", "head home")),
        ("NAVIGATE", ("go to", "navigate", "move to", "head to", "drive to", "go")),
    ]
    UNSUPPORTED = ("stop", "cancel", "halt", "abort", "freeze")

    def predict(self, text: str, places: list[str] | None = None) -> tuple[str, float]:
        t = " ".join(tokenize(text))
        if any(re.search(rf"\b{w}\b", t) for w in self.UNSUPPORTED):
            return "UNKNOWN", 0.9
        for intent, words in self.RULES:
            if any(re.search(rf"\b{re.escape(w)}\b", t) for w in words):
                return intent, 0.9
        return "UNKNOWN", 0.5


def load():
    if os.path.exists(MODEL_PATH):
        return IntentNet(MODEL_PATH)
    return RuleIntentModel()
