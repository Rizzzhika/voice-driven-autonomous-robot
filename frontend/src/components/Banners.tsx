import type { EstopPhase } from "../hooks/useEstop";
import type { ConnStatus } from "../hooks/useRobot";
import type { RobotState } from "../types";

interface Props {
  phase: EstopPhase;
  error: string | null;
  state: RobotState | null;
  conn: ConnStatus;
}

const SOURCE: Record<string, string> = {
  dashboard: "Stopped from the dashboard",
  physical: "Physical E-stop pressed on the robot",
  comms_loss: "Dashboard connection was lost while the robot was moving",
};

/** Safety banners under the header. Never claims "stopped" without robot confirmation. */
export function Banners({ phase, error, state, conn }: Props) {
  const out = [];
  if (phase === "unacked" || phase === "failed") {
    out.push(
      <div key="unack" className={`banner banner--danger ${phase === "unacked" ? "banner--flash" : ""}`} role="alert">
        <strong>STOP REQUEST NOT ACKNOWLEDGED</strong>
        <span>
          {error ? `${error}. ` : ""}
          {phase === "unacked"
            ? "Retrying — the robot may still be moving. "
            : "No acknowledgement for 10 s — communication failure. Press EMERGENCY STOP to try again. "}
          Use the physical E-stop on the robot.
        </span>
      </div>,
    );
  }
  if (phase === "latched") {
    const e = state?.estop;
    const stopped = !!(e?.active && e.motors_stopped);
    out.push(
      <div key="active" className="banner banner--danger" role="alert">
        <strong>EMERGENCY STOP ACTIVE</strong>
        <span>
          {stopped ? "✓ Robot stopped (confirmed by robot)" : "Stop latched — waiting for the robot to confirm it has stopped…"}
          {e?.source ? ` · ${SOURCE[e.source] ?? e.source}` : ""}
          {" · Task cleared. Hold RESET & CLEAR to operate again."}
        </span>
      </div>,
    );
  }
  if (state?.estop.physical_engaged) {
    out.push(
      <div key="phys" className="banner banner--warn" role="status">
        <strong>PHYSICAL E-STOP ENGAGED</strong>
        <span>Release the button on the robot before resetting. The dashboard cannot override it.</span>
      </div>,
    );
  }
  if (conn !== "connected") {
    out.push(
      <div key="conn" className="banner banner--warn" role="alert">
        <strong>{conn === "disconnected" ? "ROBOT DISCONNECTED" : "RECONNECTING TO ROBOT"}</strong>
        <span>Remote stop may be unavailable — use the physical E-stop on the robot.</span>
      </div>,
    );
  }
  return out.length ? <div className="banners">{out}</div> : null;
}
