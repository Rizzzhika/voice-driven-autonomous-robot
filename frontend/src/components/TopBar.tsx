import { useEffect, useRef, useState } from "react";
import { DEV, RESET_HOLD_MS, getRobotHost, setRobotHost } from "../config";
import type { EstopPhase } from "../hooks/useEstop";
import type { ConnStatus } from "../hooks/useRobot";
import type { RobotLink } from "../lib/robotLink";
import type { RobotState } from "../types";

interface Props {
  conn: ConnStatus;
  state: RobotState | null;
  phase: EstopPhase;
  onEstop: () => void;
  onResetHeld: () => void;
  link: RobotLink | null;
}

const CONN_LABEL: Record<ConnStatus, string> = {
  connected: "Connected",
  reconnecting: "Reconnecting",
  disconnected: "Disconnected",
};

const ESTOP_STATUS: Record<EstopPhase, string | null> = {
  ready: null,
  sending: "STOP REQUEST SENT",
  unacked: "STOP REQUEST NOT ACKNOWLEDGED — retrying",
  failed: "STOP REQUEST NOT ACKNOWLEDGED — no link",
  latched: "E-STOP ACKNOWLEDGED",
};

export function TopBar({ conn, state, phase, onEstop, onResetHeld, link }: Props) {
  const [showSettings, setShowSettings] = useState(false);
  const status = ESTOP_STATUS[phase];
  return (
    <header className="topbar">
      <div className="topbar__brand">
        <RobotIcon />
        <div>
          <h1>Voice-Driven Inspection Robot</h1>
          <div className="topbar__sub">Operator Dashboard</div>
        </div>
      </div>

      <div className="topbar__status">
        <span className={`conn conn--${conn}`} title={`Robot: ${getRobotHost()}`}>
          <span className="dot" />
          {CONN_LABEL[conn]}
        </span>
        <button className="icon-btn" title="Settings" aria-label="Settings" onClick={() => setShowSettings((s) => !s)}>
          <GearIcon />
        </button>
        {showSettings && <Settings link={link} onClose={() => setShowSettings(false)} />}
      </div>

      <div className="topbar__estop">
        <div className="estop-stack">
          {phase === "latched" ? (
            <div className="estop-latched">
              <div className="estop-active" role="status">
                <span className="estop-active__icon">■</span> ESTOPPED
              </div>
              <HoldButton
                label="RESET & CLEAR"
                holdMs={RESET_HOLD_MS}
                disabled={!state?.estop.active}
                onHeld={onResetHeld}
              />
            </div>
          ) : (
            <button
              className={`btn-estop ${phase !== "ready" ? "btn-estop--pending" : ""}`}
              onClick={onEstop}
              aria-label="Emergency stop"
            >
              <span className="btn-estop__icon">■</span>
              EMERGENCY STOP
            </button>
          )}
          <div className={`estop-status estop-status--${phase}`} aria-live="assertive">
            {status ?? "Remote software stop · physical E-stop on robot"}
          </div>
        </div>
      </div>
    </header>
  );
}

/** Button that must be held down for `holdMs` before it fires (shows a fill bar). */
function HoldButton({ label, holdMs, disabled, onHeld }: { label: string; holdMs: number; disabled?: boolean; onHeld: () => void }) {
  const [progress, setProgress] = useState(0);
  const start = useRef(0);
  const timer = useRef<number | undefined>();

  const stop = () => {
    window.clearInterval(timer.current);
    timer.current = undefined;
    setProgress(0);
  };
  const begin = (e: React.PointerEvent) => {
    if (disabled) return;
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    start.current = performance.now();
    timer.current = window.setInterval(() => {
      const p = Math.min(1, (performance.now() - start.current) / holdMs);
      setProgress(p);
      if (p >= 1) {
        stop();
        onHeld();
      }
    }, 30);
  };
  useEffect(() => stop, []);

  return (
    <button
      className="btn-reset btn-hold"
      disabled={disabled}
      onPointerDown={begin}
      onPointerUp={stop}
      onPointerCancel={stop}
      onPointerLeave={stop}
      onContextMenu={(e) => e.preventDefault()}
      aria-label={`${label} (hold for ${holdMs / 1000} seconds)`}
    >
      <span className="btn-hold__fill" style={{ transform: `scaleX(${progress})` }} />
      <span className="btn-hold__text">{progress > 0 ? `HOLD… ${Math.ceil(((1 - progress) * holdMs) / 1000)}s` : label}</span>
    </button>
  );
}

function Settings({ link, onClose }: { link: RobotLink | null; onClose: () => void }) {
  const [host, setHost] = useState(getRobotHost());
  const mock = async (path: string) => {
    if (link) await fetch(link.httpBase + path, { method: "POST" }).catch(() => {});
  };
  return (
    <div className="settings" role="dialog" aria-label="Settings">
      <form
        onSubmit={(e) => {
          e.preventDefault();
          setRobotHost(host);
          const u = new URL(location.href);
          u.searchParams.delete("robot");
          location.href = u.toString();
        }}
      >
        <label>
          Robot address
          <input value={host} onChange={(e) => setHost(e.target.value)} placeholder="raspberrypi.local or 192.168.x.x" />
        </label>
        <div className="settings__row">
          <button type="submit">Save &amp; reconnect</button>
          <button type="button" className="ghost" onClick={onClose}>
            Close
          </button>
        </div>
      </form>
      {DEV && (
        <div className="settings__dev">
          <div className="settings__title">Mock robot tools</div>
          <button onClick={() => mock("/mock/physical_estop?engaged=true")}>Press physical E-stop</button>
          <button onClick={() => mock("/mock/physical_estop?engaged=false")}>Release physical E-stop</button>
          <button onClick={() => mock("/mock/estop_fail?on=true")}>Make Pi ignore E-stop</button>
          <button onClick={() => mock("/mock/estop_fail?on=false")}>Pi answers E-stop again</button>
          <button onClick={() => mock("/mock/hw_fault?on=true")}>Raise hardware fault</button>
          <button onClick={() => mock("/mock/hw_fault?on=false")}>Clear hardware fault</button>
          <button onClick={() => mock("/mock/stm32_ack?on=false")}>STM32 refuses reset</button>
          <button onClick={() => mock("/mock/stm32_ack?on=true")}>STM32 confirms reset</button>
          <button onClick={() => mock("/mock/add_place")}>Robot sees new tag (Station2)</button>
        </div>
      )}
    </div>
  );
}

const RobotIcon = () => (
  <svg className="brand-icon" width="36" height="36" viewBox="0 0 32 32" fill="none" aria-hidden>
    <rect x="4.5" y="9" width="23" height="15" rx="4" stroke="currentColor" strokeWidth="1.6" />
    <circle cx="12" cy="16.5" r="2.2" fill="currentColor" />
    <circle cx="20" cy="16.5" r="2.2" fill="currentColor" />
    <path d="M16 4v5" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" />
    <circle cx="16" cy="3.6" r="1.7" fill="#ff4d6d" />
    <path d="M9 27h4M19 27h4" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" />
  </svg>
);

const GearIcon = () => (
  <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.8" aria-hidden>
    <circle cx="12" cy="12" r="3" />
    <path d="M19.4 15a1.7 1.7 0 0 0 .3 1.8l.1.1a2 2 0 1 1-2.8 2.8l-.1-.1a1.7 1.7 0 0 0-1.8-.3 1.7 1.7 0 0 0-1 1.5V21a2 2 0 1 1-4 0v-.1a1.7 1.7 0 0 0-1.1-1.5 1.7 1.7 0 0 0-1.8.3l-.1.1a2 2 0 1 1-2.8-2.8l.1-.1a1.7 1.7 0 0 0 .3-1.8 1.7 1.7 0 0 0-1.5-1H3a2 2 0 1 1 0-4h.1a1.7 1.7 0 0 0 1.5-1.1 1.7 1.7 0 0 0-.3-1.8l-.1-.1a2 2 0 1 1 2.8-2.8l.1.1a1.7 1.7 0 0 0 1.8.3H9a1.7 1.7 0 0 0 1-1.5V3a2 2 0 1 1 4 0v.1a1.7 1.7 0 0 0 1 1.5 1.7 1.7 0 0 0 1.8-.3l.1-.1a2 2 0 1 1 2.8 2.8l-.1.1a1.7 1.7 0 0 0-.3 1.8V9a1.7 1.7 0 0 0 1.5 1H21a2 2 0 1 1 0 4h-.1a1.7 1.7 0 0 0-1.5 1z" />
  </svg>
);
