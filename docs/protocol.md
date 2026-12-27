# Dashboard ⇄ Robot protocol

Every part of the system speaks this contract. The mock robot (`mock_robot/`) and the
real ROS 2 gateway (`robot_ws/src/robot_gateway`) share the same server code
(`robot_gateway/server.py`), so the dashboard cannot tell them apart.

## Endpoints

| What | Where | Served by |
|---|---|---|
| Robot state + commands | `ws://<robot>:8765/ws` | robot_gateway (Pi) / mock_robot |
| Emergency stop (HTTP path) | `POST http://<robot>:8765/estop` | robot_gateway / mock_robot |
| E-stop reset (HTTP path) | `POST http://<robot>:8765/estop/reset` | robot_gateway / mock_robot |
| Health | `GET http://<robot>:8765/health` | robot_gateway / mock_robot |
| Live camera (WebRTC WHEP) | `POST http://<robot>:8889/cam/whep` | MediaMTX (Pi) / mock_robot |
| Voice recognition | `POST http://localhost:8000/api/recognise` | voice_service (laptop) |
| Dashboard web page | `http://localhost:8000/` | voice_service (laptop) |

The dashboard is always opened from `localhost` on the laptop, because browsers only
allow microphone access from `localhost` or HTTPS.

## Robot → dashboard (WebSocket)

On (re)connect the gateway immediately sends `map`, `places` and `state`, so the dashboard
always shows the robot's current state, activity and countdown.

### `state` — 20 times per second

```json
{
  "type": "state",
  "mode": "navigation",                // "navigation" | "mapping"
  "robot_state": "EXECUTING",          // see states below
  "activity": "Navigating to PLC1",   // text for the Current Activity panel
  "task": {"intent": "NAVIGATE", "destination": "PLC1", "phase": "navigate", "automatic": false},  // or null
  "countdown": {"deadline": 1795381442.3, "remaining_s": 7.4, "total_s": 10, "paused": false},     // or null
  "server_time": 1795381435.0,         // robot clock, for turning the deadline into seconds left
  "pose": {"x": 1.2, "y": 3.4, "theta": 0.78},                                  // map frame, metres / radians; or null
  "velocity": {"linear": 0.31, "angular": 0.0},
  "stationary": false,
  "path": [[1.2, 3.4], [1.5, 3.6]],    // planned path, map frame (may be empty)
  "obstacles": [[2.0, 1.1]],           // live detected obstacles, map frame
  "estop": {
    "active": false,                   // latched EMERGENCY_STOP
    "source": null,                    // "dashboard" | "physical" | "comms_loss" | null
    "physical_engaged": false,         // hardware e-stop circuit is open right now
    "motors_stopped": true,            // confirmed by odometry, not assumed
    "reset_allowed": false,
    "reset_blocked_reason": null
  },
  "ptt_allowed": false,                // Push-to-Talk may be used
  "cancel_allowed": true,              // Cancel Task may be used
  "message": null                      // last notice, e.g. "Navigation failed"
}
```

`robot_state` is one of `IDLE`, `EXECUTING`, `WAITING`, `CANCELLING`, `ESTOPPED`, `TASK_FAILED`.
While `EXECUTING`, `task.intent` says what: `NAVIGATE`, `INSPECT`, `PATROL` or `RETURN`
(`task.automatic` is true for the Return Home started by the countdown).

Push-to-Talk is allowed in `IDLE`, `WAITING` and `TASK_FAILED` only (not while executing,
returning home, cancelling or e-stopped). Cancel is allowed while `EXECUTING`.
The robot enforces both rules; the dashboard only mirrors them.

The countdown runs on the robot. It is sent as a `deadline` in the robot's clock; the
dashboard shows `deadline − server_time` (corrected for transit), so a clock difference
between laptop and Pi doesn't matter and the value is right after a reconnect.
While Push-to-Talk is held, `paused` is true, `deadline` is null and `remaining_s` is frozen.

### `map` — on connect and whenever the map changes

```json
{
  "type": "map", "version": 3,
  "width": 240, "height": 160, "resolution": 0.05,
  "origin": {"x": -1.0, "y": -1.0},
  "encoding": "int8-zlib-base64",
  "data": "eJzt..."
}
```

`data` is the ROS `OccupancyGrid` cell array (row 0 = bottom, values -1 unknown,
0–100 occupancy) compressed with zlib and base64 encoded.

### `places` — on connect and whenever a place is added

```json
{"type": "places", "version": 2, "places": [{"name": "PLC1", "tag_id": 0, "x": 4.0, "y": 2.5, "theta": 1.57}]}
```

### `ack` — reply to every command, matched by `request_id`

```json
{"type": "ack", "request_id": "c-17", "command": "command", "ok": false, "reason": "Robot is busy"}
```

E-stop acks carry extra fields:

```json
{"type": "ack", "request_id": "e-3", "command": "estop", "ok": true, "latched": true, "motors_stopped": false}
```

`ok: true` on an e-stop ack means the Safety Supervisor has latched `EMERGENCY_STOP`
and blocked motor commands. `motors_stopped` says whether odometry already confirms
the wheels have stopped; the dashboard keeps showing "Stopping…" until it does.

## Dashboard → robot (WebSocket)

```json
{"type": "heartbeat"}                                                         // every 250 ms
{"type": "command", "request_id": "c-1", "intent": "NAVIGATE", "destination": "PLC1", "transcript": "go to plc one"}
{"type": "cancel", "request_id": "c-2"}
{"type": "voice_activity", "active": true}                                    // pauses the countdown
{"type": "estop", "request_id": "e-1"}
{"type": "estop_reset", "request_id": "r-1"}
```

`intent` is one of `NAVIGATE`, `INSPECT`, `PATROL`, `RETURN` (there is deliberately no
voice STOP/CANCEL — use the Cancel Task and E-STOP buttons).
`destination` is a place name (required for `NAVIGATE`, optional for `INSPECT`).

The emergency stop is sent **both** over the WebSocket and as `POST /estop` with body
`{"request_id": "e-1"}`, at the same time, and repeated every 500 ms until acknowledged
or for at most 10 s (then the dashboard reports a communication failure). The robot
treats repeats as harmless.

A reset succeeds only if the physical e-stop is released, no hardware fault is active,
the robot is stationary and (with `require_stm32_ack`) the STM32 confirms its latch is
cleared. The robot then becomes `IDLE`, stays still, and the old task never resumes.
`POST /estop` and `POST /estop/reset` reply with the same JSON as the `ack` message.

### Watchdog

If the robot is moving and no heartbeat has arrived for 1 second, the Safety
Supervisor latches `EMERGENCY_STOP` with source `comms_loss`.

## Voice service (laptop)

`POST /api/recognise` — multipart form:
- `audio`: 16 kHz mono 16-bit WAV
- `places`: JSON list of known place names, e.g. `["Home", "PLC1"]`

Pipeline: speech-to-text (`stt.py`) → your NumPy intent network (`intent_net.py`) →
command parser (`command_parser.py`) → structured command.

Reply:

```json
{"ok": true, "status": "COMMAND_RECOGNISED", "transcript": "inspect table two",
 "intent": "INSPECT", "destination": "Table 2", "confidence": 0.9, "engine": "stub+rules", "reason": null}
```

`status` is `COMMAND_RECOGNISED`, `INVALID_COMMAND` (heard, but not a valid robot
command) or `RECOGNITION_ERROR` (no speech / a stage failed). Only
`COMMAND_RECOGNISED` results are sent to the robot.

`POST /api/recognise_text` — JSON `{"text": "go to plc one", "places": [...]}`, same
reply. Used by the hidden typing box (`?dev=1`) for testing without a microphone.
