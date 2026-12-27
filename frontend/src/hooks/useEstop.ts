import { useCallback, useEffect, useRef, useState } from "react";
import { ESTOP_ACK_TIMEOUT_MS, ESTOP_RETRY_WINDOW_MS } from "../config";
import { newRequestId, type RobotLink } from "../lib/robotLink";
import type { Ack, RobotState } from "../types";

/**
 * Dashboard side of the emergency stop.
 *
 *   ready    – normal; the red button is shown
 *   sending  – STOP REQUEST SENT, waiting for the robot's acknowledgement (≤ 500 ms)
 *   unacked  – STOP REQUEST NOT ACKNOWLEDGED; still retrying every 500 ms
 *   failed   – STOP REQUEST NOT ACKNOWLEDGED for 10 s: communication failure, retries
 *              stopped (pressing the button again starts a new round)
 *   latched  – E-STOP ACKNOWLEDGED: the robot confirmed the latched ESTOPPED state
 *
 * The dashboard never claims a stop on its own: "acknowledged" only comes from the
 * robot, and "Robot stopped" only once the robot reports its wheels have stopped.
 * The request goes over the WebSocket AND a direct HTTP POST at the same time.
 */
export type EstopPhase = "ready" | "sending" | "unacked" | "failed" | "latched";

export function useEstop(link: RobotLink | null, state: RobotState | null) {
  const [phase, setPhase] = useState<EstopPhase>("ready");
  const [error, setError] = useState<string | null>(null);
  const [resetError, setResetError] = useState<string | null>(null);
  const [resetting, setResetting] = useState(false);
  const retry = useRef<number | undefined>();
  const latchedAt = useRef(0);
  const resetAt = useRef(-1e9);
  const phaseRef = useRef(phase);
  phaseRef.current = phase;

  const stopRetry = () => {
    window.clearInterval(retry.current);
    retry.current = undefined;
  };

  const latch = () => {
    stopRetry();
    latchedAt.current = performance.now();
    setError(null);
    setPhase("latched");
  };

  const onAck = useCallback((a: Ack | null) => {
    const p = phaseRef.current;
    if (!a || p === "latched" || p === "ready") return;
    if (a.ok && a.latched) latch();
    else if (!a.ok) setError(a.reason || "Robot refused the stop request");
  }, []);

  const fire = useCallback(() => {
    if (!link) return;
    const request_id = newRequestId("estop");
    link.request({ type: "estop", request_id }, ESTOP_ACK_TIMEOUT_MS * 4).then(onAck);
    link.post("/estop", { request_id }, ESTOP_ACK_TIMEOUT_MS * 4).then(onAck);
  }, [link, onAck]);

  const press = useCallback(() => {
    if (phaseRef.current === "latched") return;
    setError(null);
    setPhase("sending");
    phaseRef.current = "sending";
    fire();
    stopRetry();
    const started = performance.now();
    retry.current = window.setInterval(() => {
      const p = phaseRef.current;
      if (p === "latched" || p === "ready") return stopRetry();
      const elapsed = performance.now() - started;
      if (elapsed >= ESTOP_RETRY_WINDOW_MS) {
        stopRetry();
        setPhase("failed");
        return;
      }
      if (elapsed >= ESTOP_ACK_TIMEOUT_MS) setPhase("unacked");
      fire();
    }, ESTOP_ACK_TIMEOUT_MS);
  }, [fire]);

  // The robot may latch on its own (physical button, lost connection) — or a late
  // acknowledgement may arrive via the state stream.
  useEffect(() => {
    if (!state) return;
    const now = performance.now();
    if (state.estop.active && phaseRef.current !== "latched" && now - resetAt.current > 1500) latch();
    else if (!state.estop.active && phaseRef.current === "latched" && now - latchedAt.current > 1500) setPhase("ready");
  }, [state]);

  useEffect(() => stopRetry, []);

  const reset = useCallback(async () => {
    if (!link) return false;
    setResetting(true);
    setResetError(null);
    const request_id = newRequestId("reset");
    let a = await link.request({ type: "estop_reset", request_id }, 3000);
    if (!a) a = await link.post("/estop/reset", { request_id }, 3000);
    setResetting(false);
    if (!a) {
      setResetError("Reset request not acknowledged by the robot");
      return false;
    }
    if (!a.ok) {
      setResetError(a.reason || "Robot refused the reset");
      return false;
    }
    resetAt.current = performance.now();
    setPhase("ready");
    return true;
  }, [link]);

  return { phase, error, press, reset, resetting, resetError, clearResetError: () => setResetError(null) };
}
