import { useEffect, useState } from "react";
import type { RobotState } from "../types";
import { Panel } from "./Panel";

const CHIP: Record<string, string> = {
  IDLE: "IDLE",
  EXECUTING: "EXECUTING",
  WAITING: "WAITING",
  CANCELLING: "CANCELLING",
  ESTOPPED: "ESTOPPED",
  TASK_FAILED: "TASK FAILED",
};

interface Props {
  state: RobotState | null;
  connected: boolean;
  robotNow: () => number;
}

/** Shows exactly what the Raspberry Pi's Task Manager reports — nothing is decided here. */
export function ActivityPanel({ state, connected, robotNow }: Props) {
  const s = state?.robot_state;
  const failed = s === "TASK_FAILED";
  return (
    <Panel title="Current Activity" className="panel--activity">
      <div className={`activity ${connected ? "" : "stale"}`}>
        {s && <span className={`chip chip--${s.toLowerCase()}`}>{CHIP[s] ?? s}</span>}
        <div className="activity__main">
          {s === "WAITING" && state?.countdown ? (
            <Countdown c={state.countdown} robotNow={robotNow} />
          ) : (
            <div key={state?.activity} className="activity__label">
              {!state ? "Waiting for robot…" : failed ? "Task failed" : state.activity}
            </div>
          )}
        </div>
        {failed && state?.message && <div className="activity__msg">{state.message}</div>}
        {s === "WAITING" && state?.message && <div className="activity__sub">{state.message}</div>}
      </div>
    </Panel>
  );
}

/**
 * Countdown display. The robot owns the timer and sends a deadline (robot clock); the
 * remaining time is deadline − robot "now", so it is correct after a reconnect too.
 * A 100 ms linear CSS transition keeps the ring moving smoothly.
 */
function Countdown({ c, robotNow }: { c: NonNullable<RobotState["countdown"]>; robotNow: () => number }) {
  const [, tick] = useState(0);
  useEffect(() => {
    const iv = window.setInterval(() => tick((n) => n + 1), 100);
    return () => window.clearInterval(iv);
  }, []);
  const remaining = Math.max(0, c.paused || c.deadline == null ? c.remaining_s : c.deadline - robotNow());
  const frac = Math.min(1, remaining / c.total_s);
  const R = 30;
  const C = 2 * Math.PI * R;
  return (
    <div className="countdown">
      <svg width="76" height="76" viewBox="0 0 76 76" aria-hidden>
        <circle cx="38" cy="38" r={R} className="countdown__track" />
        <circle
          cx="38"
          cy="38"
          r={R}
          className={`countdown__bar ${c.paused ? "paused" : ""}`}
          strokeDasharray={C}
          strokeDashoffset={C * (1 - frac)}
          transform="rotate(-90 38 38)"
        />
        <text x="38" y="44" textAnchor="middle" className="countdown__num">
          {Math.ceil(remaining)}
        </text>
      </svg>
      <div>
        <div className="activity__label">Waiting</div>
        <div className="activity__hint">
          {c.paused ? "Countdown paused while you speak" : `Returning Home in ${Math.ceil(remaining)} s`}
        </div>
      </div>
    </div>
  );
}
