"""WebSocket + HTTP server for the dashboard (see docs/protocol.md).

Backend-agnostic: the real ROS 2 gateway and the mock robot both pass in a backend
object with these members:

    state() -> dict                       # the `state` message body (without "type")
    map_msg() -> dict | None              # full `map` message incl. "version"
    places_msg() -> dict                  # full `places` message incl. "version"
    heartbeat() -> None
    async command(intent, destination, transcript) -> {"ok", "reason"}
    async cancel() -> {"ok", "reason"}
    async voice_activity(active) -> None
    async estop() -> {"ok", "latched", "motors_stopped", "reason"?}
    async estop_reset() -> {"ok", "reason"}
"""

from __future__ import annotations

import asyncio
import json
import logging
import time
from typing import Optional

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse

log = logging.getLogger("robot_gateway")

STATE_PERIOD_S = 0.05  # 20 Hz robot position / state updates
ESTOP_TIMEOUT_S = 0.4


def create_app(backend) -> FastAPI:
    app = FastAPI(title="robot_gateway")
    # The dashboard is served from the laptop, so it is always a different origin.
    app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

    async def do_estop(request_id: Optional[str]) -> dict:
        try:
            res = await asyncio.wait_for(backend.estop(), ESTOP_TIMEOUT_S)
        except asyncio.TimeoutError:
            res = {"ok": False, "latched": False, "motors_stopped": False,
                   "reason": "Safety supervisor did not respond"}
        except Exception as exc:  # never let an e-stop request crash silently
            log.exception("estop failed")
            res = {"ok": False, "latched": False, "motors_stopped": False, "reason": str(exc)}
        return {"type": "ack", "command": "estop", "request_id": request_id, **res}

    async def do_reset(request_id: Optional[str]) -> dict:
        try:
            res = await asyncio.wait_for(backend.estop_reset(), 2.0)
        except asyncio.TimeoutError:
            res = {"ok": False, "reason": "Safety supervisor did not respond"}
        return {"type": "ack", "command": "estop_reset", "request_id": request_id, **res}

    @app.get("/health")
    async def health():
        return {"ok": True}

    @app.post("/estop")
    async def estop_http(request: Request):
        body = await _json_body(request)
        return JSONResponse(await do_estop(body.get("request_id")))

    @app.post("/estop/reset")
    async def reset_http(request: Request):
        body = await _json_body(request)
        return JSONResponse(await do_reset(body.get("request_id")))

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        send_lock = asyncio.Lock()
        tasks: set = set()

        async def send(msg: dict):
            async with send_lock:
                await ws.send_text(json.dumps(msg, separators=(",", ":")))

        async def sender():
            map_version = places_version = None
            while True:
                m = backend.map_msg()
                if m is not None and m.get("version") != map_version:
                    map_version = m.get("version")
                    await send(m)
                p = backend.places_msg()
                if p.get("version") != places_version:
                    places_version = p.get("version")
                    await send(p)
                # server_time lets the dashboard turn the countdown deadline into
                # remaining seconds without trusting the laptop's clock.
                await send({"type": "state", **backend.state(), "server_time": round(time.time(), 3)})
                await asyncio.sleep(STATE_PERIOD_S)

        async def handle(msg: dict):
            try:
                await _handle(msg)
            except Exception:
                log.warning("request %r failed", msg.get("type"), exc_info=True)

        async def _handle(msg: dict):
            kind = msg.get("type")
            rid = msg.get("request_id")
            if kind == "estop":
                await send(await do_estop(rid))
            elif kind == "estop_reset":
                await send(await do_reset(rid))
            elif kind == "command":
                res = await backend.command(msg.get("intent"), msg.get("destination"), msg.get("transcript"))
                await send({"type": "ack", "command": "command", "request_id": rid, **res})
            elif kind == "cancel":
                res = await backend.cancel()
                await send({"type": "ack", "command": "cancel", "request_id": rid, **res})
            elif kind == "voice_activity":
                await backend.voice_activity(bool(msg.get("active")))
            elif kind == "teleop" and hasattr(backend, "teleop"):
                # keyboard driving (mapping mode): ~10 Hz while an arrow key is held; no ack
                backend.teleop(float(msg.get("forward", 0)), float(msg.get("turn", 0)),
                               float(msg.get("level", 0.5)), bool(msg.get("brake")))
            elif kind == "save_map" and hasattr(backend, "save_map"):
                res = await backend.save_map()
                await send({"type": "ack", "command": "save_map", "request_id": rid, **res})

        sender_task = asyncio.create_task(sender())
        try:
            while True:
                try:
                    msg = json.loads(await ws.receive_text())
                except (ValueError, TypeError):
                    continue
                backend.heartbeat()  # any message proves the dashboard is alive
                if msg.get("type") == "heartbeat":
                    continue
                # Handle each request in its own task so a slow command can never
                # delay an emergency stop arriving right after it.
                t = asyncio.create_task(handle(msg))
                tasks.add(t)
                t.add_done_callback(tasks.discard)
        except WebSocketDisconnect:
            pass
        except Exception:
            log.exception("websocket error")
        finally:
            # In-flight requests (an e-stop especially) are left to finish on purpose.
            sender_task.cancel()

    return app


async def _json_body(request: Request) -> dict:
    try:
        body = await request.json()
        return body if isinstance(body, dict) else {}
    except Exception:
        return {}
