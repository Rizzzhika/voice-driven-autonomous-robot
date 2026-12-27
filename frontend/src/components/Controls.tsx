import { useEffect, useRef, useState } from "react";
import type { VoiceStatus } from "../hooks/useVoice";
import type { RobotState } from "../types";
import { Panel } from "./Panel";

interface Props {
  state: RobotState | null;
  pttEnabled: boolean;
  cancelEnabled: boolean;
  pttDisabledReason: string | null;
  voiceStatus: VoiceStatus;
  level: () => number;
  onPress: () => void;
  onRelease: () => void;
  onCancel: () => Promise<string | null>;
}

export function Controls(p: Props) {
  const recording = p.voiceStatus === "listening";
  const holding = useRef(false);
  const [cancelErr, setCancelErr] = useState<string | null>(null);
  const [cancelBusy, setCancelBusy] = useState(false);
  const meter = useRef<HTMLDivElement>(null);

  const down = (e: React.PointerEvent) => {
    if (!p.pttEnabled) return;
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    holding.current = true;
    p.onPress();
  };
  const up = () => {
    if (!holding.current) return;
    holding.current = false;
    p.onRelease();
  };

  // Space bar also works as push-to-talk (hold).
  useEffect(() => {
    const isTyping = () => ["INPUT", "TEXTAREA"].includes(document.activeElement?.tagName ?? "");
    const kd = (e: KeyboardEvent) => {
      if (e.code !== "Space" || e.repeat || isTyping() || !p.pttEnabled) return;
      e.preventDefault();
      holding.current = true;
      p.onPress();
    };
    const ku = (e: KeyboardEvent) => {
      if (e.code !== "Space" || isTyping()) return;
      e.preventDefault();
      up();
    };
    window.addEventListener("keydown", kd);
    window.addEventListener("keyup", ku);
    return () => {
      window.removeEventListener("keydown", kd);
      window.removeEventListener("keyup", ku);
    };
  });

  // mic level meter
  useEffect(() => {
    if (!recording) return;
    let raf = 0;
    const tick = () => {
      if (meter.current) meter.current.style.transform = `scale(${1 + Math.min(1, p.level() * 3) * 0.35})`;
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => {
      cancelAnimationFrame(raf);
      if (meter.current) meter.current.style.transform = "";
    };
  }, [recording]);

  const cancel = async () => {
    setCancelBusy(true);
    setCancelErr(await p.onCancel());
    setCancelBusy(false);
  };
  useEffect(() => setCancelErr(null), [p.state?.robot_state]);

  const cancelling = p.state?.robot_state === "CANCELLING";

  return (
    <Panel title="Controls" className="panel--controls">
      <div className="controls">
        <div className="ptt-wrap">
          <div ref={meter} className={`ptt-ring ${recording ? "on" : ""}`} />
          <button
            className={`ptt ${recording ? "ptt--rec" : ""}`}
            disabled={!p.pttEnabled && !recording}
            onPointerDown={down}
            onPointerUp={up}
            onPointerCancel={up}
            onContextMenu={(e) => e.preventDefault()}
            aria-label="Hold to talk"
          >
            <MicIcon muted={!recording} />
            <span>{recording ? "Release to send" : "Push to talk"}</span>
          </button>
        </div>
        <div className="controls__hint">
          {recording ? "Recording…" : p.pttEnabled ? "Hold button or Space" : p.pttDisabledReason}
        </div>
        <button className="btn-cancel" disabled={!p.cancelEnabled || cancelBusy} onClick={cancel}>
          {cancelling ? "Cancelling…" : "Cancel Task"}
        </button>
        {cancelErr && <div className="controls__err">{cancelErr}</div>}
      </div>
    </Panel>
  );
}

const MicIcon = ({ muted }: { muted: boolean }) => (
  <svg width="26" height="26" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2" strokeLinecap="round">
    <rect x="9" y="2" width="6" height="12" rx="3" fill={muted ? "none" : "currentColor"} />
    <path d="M5 10a7 7 0 0 0 14 0M12 17v4M8 21h8" />
  </svg>
);
