import { useState } from "react";
import type { DriveState } from "../hooks/useDriveKeys";
import type { RobotLink } from "../lib/robotLink";
import type { RobotState } from "../types";
import { Panel } from "./Panel";

interface Props {
  drive: DriveState;
  state: RobotState | null;
  link: RobotLink | null;
  estopActive: boolean;
}

/** Mapping mode only: keyboard driving help, live key state, obstacle guard, and Save map. */
export function DrivePanel({ drive, state, link, estopActive }: Props) {
  const [saving, setSaving] = useState(false);
  const [saveMsg, setSaveMsg] = useState<string | null>(null);
  const blocked = state?.teleop?.blocked;
  const k = (key: string, label: string) => (
    <kbd className={`drive__key ${drive.held.has(key as never) ? "on" : ""}`}>{label}</kbd>
  );

  const save = async () => {
    if (!window.confirm("Save the map and the places now? (an existing map is kept as .bak)")) return;
    setSaving(true);
    setSaveMsg(null);
    const a = await link?.request({ type: "save_map" }, 70000);
    setSaving(false);
    setSaveMsg(!a ? "No answer from the robot" : a.ok ? "Saved. Restart the robot in navigation mode to drive by itself." : a.reason || "Saving failed");
  };

  return (
    <Panel title="Drive (mapping)" className="panel--drive">
      <div className="drive">
        <div className="drive__pad" aria-label="Arrow keys">
          <span />
          {k("ArrowUp", "↑")}
          <span />
          {k("ArrowLeft", "←")}
          {k("ArrowDown", "↓")}
          {k("ArrowRight", "→")}
        </div>
        <div className="drive__info">
          <div>
            <kbd className={`drive__key drive__key--wide ${drive.braked ? "on" : ""}`}>Enter</kbd> brake
          </div>
          <div className="drive__speed">
            speed
            {[0.25, 0.5, 0.75, 1].map((l) => (
              <button key={l} className={`drive__lvl ${drive.level === l ? "on" : ""}`} onClick={() => drive.setLevel(l)}>
                {l * 100}%
              </button>
            ))}
          </div>
          <div className={`drive__status ${blocked ? "warn" : ""}`}>
            {estopActive
              ? "Emergency stop active: reset first"
              : blocked
                ? `Blocked: ${blocked}`
                : drive.braked
                  ? "Braked: press an arrow to drive"
                  : drive.held.size
                    ? "Driving"
                    : "Hold an arrow key to drive"}
          </div>
        </div>
      </div>
      <button className="drive__save" disabled={saving || estopActive} onClick={save}>
        {saving ? "Saving map…" : "Save map & places"}
      </button>
      {saveMsg && <div className="drive__msg">{saveMsg}</div>}
    </Panel>
  );
}
