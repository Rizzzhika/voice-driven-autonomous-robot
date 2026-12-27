"""Train the NumPy intent network (voice_service/intent_net.py). Takes a few seconds.

    python voice_service/train_intent_net.py

1. Generates a labelled dataset of robot commands from templates — synonyms, filler
   words ("please", "can you"), and speech-recognition-style noise (dropped words,
   [unk]) — plus "not a command" sentences (stop/cancel/chit-chat) labelled UNKNOWN.
2. Trains a 1-hidden-layer MLP with softmax cross-entropy, mini-batch Adam and L2,
   all in NumPy, with a held-out validation split.
3. Saves voice_service/models/intent_net.npz and prints accuracy + a confusion matrix.

Add your own phrasings to TEMPLATES and re-run to teach it new ways of speaking.
"""

from __future__ import annotations

import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from intent_net import LABELS, MODEL_PATH, featurize, forward, ngrams, tokenize  # noqa: E402

P = "<place>"  # the parser replaces place names with this before the network sees them

# ---------------------------------------------------------------- dataset templates
VERB_GO = ["go to", "go", "move to", "head to", "drive to", "navigate to", "travel to", "proceed to",
           "go over to", "head over to", "take me to", "get to", "move over to", "navigate"]
VERB_INSPECT = ["inspect", "check", "look at", "examine", "scan", "check on", "have a look at",
                "do an inspection of", "start inspection at", "start inspecting", "inspection of"]
TEMPLATES = {
    "NAVIGATE": [f"{v} {{the}}{P}" for v in VERB_GO] + [
        f"{P} please", f"can you go to {{the}}{P}", f"i want you to go to {{the}}{P}",
        f"go to {{the}}{P} now", f"please move to {{the}}{P}", f"next go to {{the}}{P}",
        f"go to {{the}}{P} and wait", f"drive over to {{the}}{P}", f"go and stand at {{the}}{P}",
        f"go to {{the}}{P} area", f"go to {{the}}{P} cell", f"go to {{the}}{P} machine",
        f"move to {{the}}{P} panel", f"go near {{the}}{P}", f"drive up to {{the}}{P}",
    ],
    "INSPECT": [f"{v} {{the}}{P}" for v in VERB_INSPECT] + [
        f"go to {{the}}{P} and inspect", f"go to {{the}}{P} and inspect it",
        f"go to {{the}}{P} and start inspection", f"go to {{the}}{P} and start the inspection",
        f"go to {{the}}{P} and check it", f"move to {{the}}{P} and inspect it",
        f"navigate to {{the}}{P} and start inspection", f"inspect {{the}}{P} please",
        f"can you inspect {{the}}{P}", f"check {{the}}{P} for me", f"start inspection",
        f"inspect {{the}}{P} panel", f"check {{the}}{P} machine", f"inspect {{the}}{P} cell",
        f"go to {{the}}{P} and check the panel", f"take a look at {{the}}{P}",
        "inspect", "inspect here", "start inspecting", "check this place", "inspect this area",
        "look around here", "start the inspection", "begin inspection",
    ],
    "PATROL": [
        "patrol", "start patrol", "start patrolling", "patrol the lab", "patrol the area",
        "do a patrol", "go on patrol", "begin patrol", "patrol around", "make a round",
        "do a round", "do a round of the lab", "patrol the room", "start a patrol",
        "patrol everywhere", "go patrolling", "patrol the building",
    ],
    "RETURN": [
        "return home", "go home", "go back home", "come back", "return to base", "go back to base",
        "head home", "return", "go back", "come home", "back to base", "return to the base",
        "return to home", "go back to home", "come back home", "head back", "head back home",
        "return to start", "go back to start", "return to your base", "back home",
    ],
    "UNKNOWN": [
        "stop", "stop now", "stop the robot", "cancel", "cancel task", "cancel that", "halt", "abort",
        "freeze", "hello", "hi robot", "how are you", "what time is it", "thank you", "yes", "no",
        "turn left", "turn right", "move forward", "go faster", "open the door", "close the door",
        "what is this", "never mind", "testing testing", "can you hear me", "good job", "okay",
        "the", "please", "a", "wait", "hold on", "one two three", "sing a song",
        "show me the map", "what is your name", "lights on", "lights off", "slow down", "speed up",
        # talk about the machines that is not a robot command (place names are masked to <place>)
        f"turn off {{the}}{P}", f"turn on {{the}}{P}", f"reset {{the}}{P}", f"restart {{the}}{P}",
        f"is {{the}}{P} running", f"{{the}}{P} is broken", f"start {{the}}{P}", f"stop {{the}}{P}",
        f"what is {{the}}{P}", f"program {{the}}{P}", "start the machine", "stop the machine",
        "station", "machine", "panel",
    ],
}
PREFIX = ["", "", "", "", "please ", "robot ", "hey robot ", "can you ", "could you ", "now ", "okay ", "ok robot "]
SUFFIX = ["", "", "", "", " please", " now", " thanks", " thank you", " right now"]


def expand(template: str, rng: random.Random) -> str:
    return template.replace("{the}", rng.choice(["", "", "the "]))


# words the speech recogniser typically confuses (heard -> possible mishearing)
SOUNDALIKES = {"go": ["no", "do", "so"], "to": ["two", "do", "too"], "the": ["a"],
               "inspect": ["inspecting", "expect"], "it": ["a"], "and": ["in", "an"]}


def noisy(words: list[str], rng: random.Random) -> list[str]:
    """Speech-recognition-style errors: a misheard word, a dropped word, an [unk], a repeat."""
    w = [rng.choice(SOUNDALIKES[x]) if x in SOUNDALIKES and rng.random() < 0.15 else x for x in words]
    if len(w) > 2 and rng.random() < 0.15:
        del w[rng.randrange(len(w))]
    if rng.random() < 0.1:
        w.insert(rng.randrange(len(w) + 1), "unk")
    if w and rng.random() < 0.05:
        i = rng.randrange(len(w))
        w.insert(i, w[i])
    return w


def make_dataset(n_per_template: int, seed: int):
    rng = random.Random(seed)
    data = []
    for label, templates in TEMPLATES.items():
        reps = n_per_template * (2 if label == "UNKNOWN" else 1)
        for t in templates:
            for _ in range(reps):
                s = rng.choice(PREFIX) + expand(t, rng) + rng.choice(SUFFIX)
                data.append((" ".join(noisy(tokenize(s), rng)), label))
    rng.shuffle(data)
    return data


# ---------------------------------------------------------------- training
def train(seed: int = 7, hidden: int = 32, epochs: int = 40, lr: float = 0.01, l2: float = 1e-4, batch: int = 64):
    t0 = time.perf_counter()
    data = make_dataset(12, seed)
    split = int(len(data) * 0.85)
    train_set, val_set = data[:split], data[split:]

    counts: dict[str, int] = {}
    for s, _ in train_set:
        for g in ngrams(tokenize(s)):
            counts[g] = counts.get(g, 0) + 1
    vocab_list = sorted(g for g, c in counts.items() if c >= 2)
    vocab = {g: i for i, g in enumerate(vocab_list)}

    def encode(rows):
        X = np.stack([featurize(s, vocab) for s, _ in rows])
        y = np.array([LABELS.index(l) for _, l in rows])
        return X, y

    Xtr, ytr = encode(train_set)
    Xva, yva = encode(val_set)
    rng = np.random.default_rng(seed)
    n_in, n_out = len(vocab), len(LABELS)
    params = {
        "W1": (rng.standard_normal((n_in, hidden)) * np.sqrt(2.0 / n_in)).astype(np.float32),
        "b1": np.zeros(hidden, np.float32),
        "W2": (rng.standard_normal((hidden, n_out)) * np.sqrt(1.0 / hidden)).astype(np.float32),
        "b2": np.zeros(n_out, np.float32),
    }
    m = {k: np.zeros_like(v) for k, v in params.items()}
    v_ = {k: np.zeros_like(v) for k, v in params.items()}
    b1_, b2_, eps, step = 0.9, 0.999, 1e-8, 0

    for epoch in range(epochs):
        order = rng.permutation(len(Xtr))
        for i in range(0, len(order), batch):
            idx = order[i:i + batch]
            X, y = Xtr[idx], ytr[idx]
            p, h = forward(X, params["W1"], params["b1"], params["W2"], params["b2"])
            # softmax cross-entropy gradient
            dz = p.copy()
            dz[np.arange(len(y)), y] -= 1.0
            dz /= len(y)
            grads = {"W2": h.T @ dz + l2 * params["W2"], "b2": dz.sum(0)}
            dh = (dz @ params["W2"].T) * (h > 0)
            grads["W1"] = X.T @ dh + l2 * params["W1"]
            grads["b1"] = dh.sum(0)
            step += 1
            for k in params:  # Adam
                m[k] = b1_ * m[k] + (1 - b1_) * grads[k]
                v_[k] = b2_ * v_[k] + (1 - b2_) * grads[k] ** 2
                mh = m[k] / (1 - b1_ ** step)
                vh = v_[k] / (1 - b2_ ** step)
                params[k] -= (lr * mh / (np.sqrt(vh) + eps)).astype(np.float32)
        if epoch % 10 == 9 or epoch == epochs - 1:
            pt, _ = forward(Xtr, **params)
            pv, _ = forward(Xva, **params)
            loss = -np.log(pt[np.arange(len(ytr)), ytr] + 1e-9).mean()
            print(f"epoch {epoch + 1:3d}  loss {loss:.4f}  train acc {(pt.argmax(1) == ytr).mean():.3f}"
                  f"  val acc {(pv.argmax(1) == yva).mean():.3f}")

    pv, _ = forward(Xva, **params)
    pred = pv.argmax(1)
    print("\nconfusion matrix (rows = true, cols = predicted):")
    print("            " + " ".join(f"{l[:8]:>8}" for l in LABELS))
    for i, l in enumerate(LABELS):
        print(f"{l:>10}  " + " ".join(f"{int(((yva == i) & (pred == j)).sum()):>8}" for j in range(len(LABELS))))

    os.makedirs(os.path.dirname(MODEL_PATH), exist_ok=True)
    np.savez(MODEL_PATH, vocab=np.array(vocab_list), labels=np.array(LABELS), **params)
    n_params = sum(v.size for v in params.values())
    print(f"\n{len(train_set)} train / {len(val_set)} validation sentences, vocabulary {len(vocab)}, "
          f"{n_params} parameters, trained in {time.perf_counter() - t0:.1f} s")
    print(f"saved {MODEL_PATH}")


if __name__ == "__main__":
    train()
