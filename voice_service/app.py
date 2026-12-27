"""Voice service + dashboard web server (runs on the laptop).

    python voice_service/app.py                 # http://localhost:8000

Low-latency Push-to-Talk pipeline (WebSocket /api/voice/stream):

    press   ─► {"type":"start","places":[...]}            speech recogniser starts
    holding ─► binary 16 kHz mono int16 chunks (~100 ms)    recognised WHILE you speak;
                                                           live words sent back as "partial"
    release ─► {"type":"end"}                               finish (~20–50 ms)
            ─► text ─► NumPy intent network (<1 ms) ─► command parser ─► "result"

Nothing is written to disk and there is no fixed recording length: it records for
exactly as long as the button is held.

Result status (shown on the dashboard):
    COMMAND_RECOGNISED   valid structured command; the dashboard sends it to the robot
    INVALID_COMMAND      speech understood, but not a valid robot command
    RECOGNITION_ERROR    no speech / speech-to-text failed

If ROS 2 is sourced on the laptop, every result is also published on /voice/recognised.
Serves the built dashboard (frontend/dist) at / so page, mic and API share one
localhost origin (required for microphone access).
"""

from __future__ import annotations

import asyncio
import io
import json
import logging
import os
import sys
import time
import wave

import numpy as np
import uvicorn
from fastapi import FastAPI, File, Form, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import command_parser  # noqa: E402
import intent_net  # noqa: E402
import stt  # noqa: E402
import voice_ros  # noqa: E402

log = logging.getLogger("voice_service")
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

app = FastAPI(title="voice_service")
speech = stt.load()
intents = intent_net.load()
ros = voice_ros.start()
log.info("speech-to-text: %s · intent model: %s · ROS 2 publish: %s",
         speech.name, intents.name, "on" if ros else "off")


# The network must be sure of the intent (command_parser.MIN_INTENT_CONFIDENCE = 0.6);
# the speech recogniser's own word confidence only has to clear this lower bar.
MIN_STT_CONFIDENCE = 0.35


# ---------------------------------------------------------------- stages 2 + 3
def interpret(text: str, stt_conf: float, places: list[str]) -> dict:
    """text -> intent (NumPy net) -> structured command."""
    out = {"transcript": text, "engine": f"{speech.name}+{intents.name}"}
    t0 = time.perf_counter()
    try:
        intent, conf = intents.predict(text, places)
    except Exception as exc:
        log.exception("intent model failed")
        return {**out, "ok": False, "status": "RECOGNITION_ERROR", "intent": None, "destination": None,
                "confidence": 0.0, "reason": f"Intent model error: {exc}"}
    cmd = command_parser.parse(text, intent, conf, places)
    if cmd["valid"] and stt_conf < MIN_STT_CONFIDENCE:
        cmd = {**cmd, "valid": False, "intent": None, "destination": None,
               "reason": "Didn't hear that clearly — please repeat"}
    return {**out, "ok": cmd["valid"], "status": "COMMAND_RECOGNISED" if cmd["valid"] else "INVALID_COMMAND",
            "intent": cmd["intent"], "destination": cmd["destination"],
            "confidence": cmd["confidence"], "stt_confidence": round(stt_conf, 3), "reason": cmd["reason"],
            "nn_ms": round((time.perf_counter() - t0) * 1000, 2)}


def error(reason: str) -> dict:
    return {"ok": False, "status": "RECOGNITION_ERROR", "transcript": "", "intent": None, "destination": None,
            "confidence": 0.0, "engine": f"{speech.name}+{intents.name}", "reason": reason}


def publish(res: dict):
    if ros:
        ros.publish(res)


# ---------------------------------------------------------------- streaming Push-to-Talk
@app.websocket("/api/voice/stream")
async def voice_stream(ws: WebSocket):
    await ws.accept()
    session = None
    places: list[str] = []
    last_partial = ""
    try:
        while True:
            msg = await ws.receive()
            if msg["type"] == "websocket.disconnect":
                break
            data = msg.get("bytes")
            if data is not None:
                if session is None:
                    continue
                partial = await asyncio.to_thread(session.feed, data)
                if partial and partial != last_partial:
                    last_partial = partial
                    await ws.send_json({"type": "partial", "text": partial})
                continue
            try:
                cmd = json.loads(msg.get("text") or "{}")
            except ValueError:
                continue
            kind = cmd.get("type")
            if kind == "start":
                places = [str(p) for p in cmd.get("places", [])]
                session = await asyncio.to_thread(speech.start, places)
                last_partial = ""
                await ws.send_json({"type": "listening"})
            elif kind == "end" and session is not None:
                t_release = time.perf_counter()
                s, session = session, None
                try:
                    text, conf = await asyncio.to_thread(s.finish)
                    res = interpret(text, conf, places)
                except stt.SpeechToTextError as exc:
                    res = error(str(exc))
                except Exception as exc:
                    log.exception("speech-to-text failed")
                    res = error(f"Speech-to-text error: {exc}")
                res["audio_s"] = round(s.level.seconds, 2)
                res["after_release_ms"] = round((time.perf_counter() - t_release) * 1000, 1)
                log.info("%.1fs speech -> %r -> %s %s %s  (%.0f ms after release)", res["audio_s"],
                         res["transcript"], res["status"], res["intent"], res["destination"] or "",
                         res["after_release_ms"])
                publish(res)
                await ws.send_json({"type": "result", **res})
            elif kind == "cancel":
                session = None
    except WebSocketDisconnect:
        pass


# ---------------------------------------------------------------- plain HTTP (fallback / testing)
def read_wav(data: bytes) -> np.ndarray:
    with wave.open(io.BytesIO(data)) as w:
        if w.getsampwidth() != 2:
            raise ValueError("expected 16-bit PCM WAV")
        rate, ch = w.getframerate(), w.getnchannels()
        pcm = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2")
    if ch > 1:
        pcm = pcm.reshape(-1, ch).mean(axis=1).astype(np.int16)
    if rate != stt.SAMPLE_RATE:
        idx = np.arange(0, len(pcm), rate / stt.SAMPLE_RATE).astype(int)
        pcm = pcm[idx[idx < len(pcm)]]
    return pcm


def _places(raw) -> list[str]:
    try:
        v = json.loads(raw or "[]")
        return [str(p) for p in v] if isinstance(v, list) else []
    except ValueError:
        return []


@app.get("/api/health")
def health():
    return {"ok": True, "stt": speech.name, "intent_model": intents.name, "ros": bool(ros)}


@app.post("/api/recognise")
async def recognise(audio: UploadFile = File(...), places: str = Form("[]")):
    """Whole-recording upload (older path; the dashboard streams instead)."""
    try:
        pcm = read_wav(await audio.read())
    except Exception as exc:
        raise HTTPException(400, f"bad audio: {exc}")
    pl = _places(places)
    try:
        text, conf = await asyncio.to_thread(stt.transcribe_pcm, speech, pcm, pl)
    except stt.SpeechToTextError as exc:
        return error(str(exc))
    res = interpret(text, conf, pl)
    publish(res)
    return res


class TextIn(BaseModel):
    text: str
    places: list[str] = []


@app.post("/api/recognise_text")
def recognise_text(body: TextIn):
    """Dev helper (?dev=1 typing box): skip speech-to-text, run stages 2 + 3."""
    res = interpret(body.text, 1.0, body.places)
    publish(res)
    return res


DIST = os.path.join(HERE, "..", "frontend", "dist")
if os.path.isdir(DIST):
    app.mount("/assets", StaticFiles(directory=os.path.join(DIST, "assets")), name="assets")

    @app.get("/")
    def index():
        return FileResponse(os.path.join(DIST, "index.html"))
else:
    @app.get("/")
    def no_build():
        return {"message": "Dashboard not built yet. Run `npm run build` in frontend/, "
                           "or use the dev server at http://localhost:5173"}


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=int(os.environ.get("PORT", 8000)))
