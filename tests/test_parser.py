"""Voice pipeline stages 2 + 3: text -> intent model -> command parser."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "voice_service"))
import command_parser  # noqa: E402
import intent_net  # noqa: E402

PLACES = ["Home", "Lab 2", "Table 1", "Table 2", "Reception"]
RULES = intent_net.RuleIntentModel()


def run(text):
    intent, conf = RULES.predict(text, PLACES)
    return command_parser.parse(text, intent, conf, PLACES)


def check(text, intent, dest=None):
    r = run(text)
    assert r["valid"], (text, r)
    assert (r["intent"], r["destination"]) == (intent, dest), (text, r)
    assert r["confidence"] >= 0.6, (text, r)


def test_valid_commands():
    check("Go to Lab 2", "NAVIGATE", "Lab 2")
    check("go to lab two", "NAVIGATE", "Lab 2")
    check("navigate to reception please", "NAVIGATE", "Reception")
    check("Inspect Table 2", "INSPECT", "Table 2")
    check("inspect table two", "INSPECT", "Table 2")
    check("Go to Lab 2 and start inspection", "INSPECT", "Lab 2")
    check("start patrolling", "PATROL")
    check("return to base", "RETURN")
    check("go home", "RETURN")
    check("go to home", "RETURN")


def test_invalid_commands():
    for text in ["stop", "cancel that", "what a nice day", "go to the kitchen", ""]:
        r = run(text)
        assert not r["valid"] and r["reason"], (text, r)
    assert "button" in run("stop")["reason"]


def test_numpy_intent_net_inference(tmp_path):
    """IntentNet loads an .npz and runs a forward pass (shape/format check)."""
    vocab = np.array(["go", "to", "inspect", "patrol", "return", "home"])
    labels = np.array(["NAVIGATE", "INSPECT", "PATROL", "RETURN", "UNKNOWN"])
    rng = np.random.default_rng(0)
    W1 = rng.normal(size=(len(vocab), 8)).astype(np.float32)
    W2 = np.zeros((8, len(labels)), dtype=np.float32)
    b1 = np.zeros(8, dtype=np.float32)
    b2 = np.array([0, 5, 0, 0, 0], dtype=np.float32)  # biased towards INSPECT
    path = tmp_path / "intent_net.npz"
    np.savez(path, vocab=vocab, labels=labels, W1=W1, b1=b1, W2=W2, b2=b2)
    net = intent_net.IntentNet(str(path))
    intent, conf = net.predict("inspect table 2")
    assert intent == "INSPECT" and 0.9 < conf <= 1.0


def test_trained_numpy_net_on_unseen_sentences():
    """The shipped model (voice_service/models/intent_net.npz) on phrasings not in its templates."""
    import os
    if not os.path.exists(intent_net.MODEL_PATH):
        pytest.skip("model not trained yet: python voice_service/train_intent_net.py")
    net = intent_net.IntentNet()
    places = ["Home", "Table A", "Table B", "Lab 2", "Reception"]
    cases = {
        "inspect table a": ("INSPECT", "Table A"),
        "could you please go and inspect table a": ("INSPECT", "Table A"),
        "head over to lab two": ("NAVIGATE", "Lab 2"),
        "go to lab do": ("NAVIGATE", "Lab 2"),                 # misheard "two"
        "please no do the reception": ("NAVIGATE", "Reception"),  # misheard "go to"
        "time to go home": ("RETURN", None),
        "start patrolling the lab please": ("PATROL", None),
        "go to table b and check it": ("INSPECT", "Table B"),
    }
    for text, expected in cases.items():
        intent, conf = net.predict(text, places)
        cmd = command_parser.parse(text, intent, conf, places)
        assert cmd["valid"] and (cmd["intent"], cmd["destination"]) == expected, (text, intent, conf, cmd)
    for text in ["stop the robot", "cancel", "what is the weather"]:
        intent, _ = net.predict(text, places)
        assert intent == "UNKNOWN", text


FACTORY = ["Home", "PLC1", "PLC2", "PLC3", "PID1", "PID2", "PID3", "Cobot",
           "Station1", "Station2", "Station3", "Station4"]


def test_factory_place_names():
    """The robot's real place names: as Vosk hears them, typed, and spelled out."""
    def go(text):
        intent, conf = RULES.predict(text, FACTORY)
        return command_parser.parse(text, intent, conf, FACTORY)

    cases = {
        "go to plc one": ("NAVIGATE", "PLC1"),
        "go to PLC2": ("NAVIGATE", "PLC2"),
        "go to p l c three": ("NAVIGATE", "PLC3"),
        "inspect pid two": ("INSPECT", "PID2"),
        "navigate to station four": ("NAVIGATE", "Station4"),
        "go to station1": ("NAVIGATE", "Station1"),
        "go to the cobot": ("NAVIGATE", "Cobot"),
        "go to the co bot": ("NAVIGATE", "Cobot"),
        "inspect the cobalt": ("INSPECT", "Cobot"),
        "go home": ("RETURN", None),
    }
    for text, expected in cases.items():
        r = go(text)
        assert r["valid"] and (r["intent"], r["destination"]) == expected, (text, r)
    # a number that is not a place must not snap to a neighbour
    for text in ["go to plc four", "go to station five", "robot go"]:
        r = go(text)
        assert not r["valid"] or r["destination"] is None, (text, r)


def test_stt_grammar_has_cobot_alias():
    import stt
    words = stt.place_words(FACTORY)
    assert {"plc", "pid", "station", "cobot", "co", "bot", "one", "four", "p", "l", "c", "i", "d"} <= words
    assert "h" not in words   # "Home" is a word, not an acronym


def test_trained_net_on_all_twelve_tag_names():
    """The shipped network + parser on every printed tag name, as Vosk writes them."""
    import os
    if not os.path.exists(intent_net.MODEL_PATH):
        pytest.skip("model not trained yet")
    net = intent_net.IntentNet()
    spoken = {"PLC1": "plc one", "PLC2": "p l c two", "PLC3": "plc three", "PID1": "pid one",
              "PID2": "p i d two", "PID3": "pid three", "Cobot": "co bot", "Station1": "station one",
              "Station2": "station two", "Station3": "station three", "Station4": "station four"}
    for name, w in spoken.items():
        for text, intent in [(f"go to {w}", "NAVIGATE"), (f"take me to the {w}", "NAVIGATE"),
                             (f"inspect the {w}", "INSPECT"), (f"go to {w} and start inspection", "INSPECT"),
                             (f"check the {w} machine", "INSPECT")]:
            i, c = net.predict(text, FACTORY)
            r = command_parser.parse(text, i, c, FACTORY)
            assert r["valid"] and (r["intent"], r["destination"]) == (intent, name), (text, r)
    for text in ["turn off the plc one", "reset the pid two", "is the cobot running", "go to plc five"]:
        i, c = net.predict(text, FACTORY)
        assert not command_parser.parse(text, i, c, FACTORY)["valid"], text
