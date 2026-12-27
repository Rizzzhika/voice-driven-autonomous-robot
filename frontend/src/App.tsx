import { useEffect, useMemo, useState } from "react";
import { ActivityPanel } from "./components/ActivityPanel";
import { Banners } from "./components/Banners";
import { CameraPanel } from "./components/CameraPanel";
import { Controls } from "./components/Controls";
import { DrivePanel } from "./components/DrivePanel";
import { MapPanel } from "./components/MapPanel";
import { ResetDialog } from "./components/ResetDialog";
import { TopBar } from "./components/TopBar";
import { VoicePanel } from "./components/VoicePanel";
import { getRobotHost, urls } from "./config";
import { useEstop } from "./hooks/useEstop";
import { useRobot } from "./hooks/useRobot";
import { useDriveKeys } from "./hooks/useDriveKeys";
import { useVoice } from "./hooks/useVoice";

type Max = "camera" | "map" | null;

export default function App() {
  const host = getRobotHost();
  const { link, state, conn, connected, places, tagNames, robotNow } = useRobot(host);
  const estop = useEstop(link, state);
  const [max, setMax] = useState<Max>(null);
  const [showReset, setShowReset] = useState(false);

  const estopClear = estop.phase === "ready" && !state?.estop.active;
  const pttAllowed = connected && estopClear && !!state?.ptt_allowed;
  // Voice hears every tagged place, mapped or not; the robot answers "not mapped yet" for the latter.
  const placeNames = useMemo(
    () => Array.from(new Set([...places.map((p) => p.name), ...tagNames])),
    [places, tagNames],
  );
  const voice = useVoice(link, state, pttAllowed, placeNames);
  const voiceBusy = ["processing", "sending"].includes(voice.status);
  // Arrow keys drive the robot only while MAPPING; afterwards it drives itself.
  const drive = useDriveKeys(link, connected && state?.mode === "mapping");

  const rs = state?.robot_state;
  const pttDisabledReason = !connected
    ? "Disabled — robot not connected"
    : !estopClear
      ? "Disabled — emergency stop active"
      : voiceBusy
        ? "Disabled — processing command…"
        : rs === "CANCELLING"
          ? "Disabled while cancelling"
          : rs === "EXECUTING" && state?.task?.intent === "RETURN"
            ? "Disabled while returning home"
            : !state?.ptt_allowed
              ? "Disabled while a task is executing"
              : null;

  useEffect(() => {
    const k = (e: KeyboardEvent) => e.key === "Escape" && setMax(null);
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, []);

  const toggle = (p: Exclude<Max, null>) => setMax((m) => (m === p ? null : p));

  return (
    <div className={`app ${max ? `app--max-${max}` : ""}`}>
      <TopBar
        conn={conn}
        state={state}
        phase={estop.phase}
        onEstop={estop.press}
        onResetHeld={() => {
          estop.clearResetError();
          setShowReset(true);
        }}
        link={link}
      />
      <Banners phase={estop.phase} error={estop.error} state={state} conn={conn} />

      <main className="grid">
        <CameraPanel whepUrl={urls(host).whep} vision={state?.vision} maximized={max === "camera"} onToggleMax={() => toggle("camera")} />
        <MapPanel link={link} mode={state?.mode} maximized={max === "map"} onToggleMax={() => toggle("map")} />
        <aside className="sidebar">
        <ActivityPanel state={state} connected={connected} robotNow={robotNow} />
        {drive.enabled && <DrivePanel drive={drive} state={state} link={link} estopActive={!!state?.estop.active} />}
        <VoicePanel
          status={voice.status}
          result={voice.result}
          detail={voice.detail}
          fresh={voice.fresh}
          live={voice.live}
          latencyMs={voice.latencyMs}
          allowed={pttAllowed && !voiceBusy}
          onText={voice.submitText}
        />
        <Controls
          state={state}
          pttEnabled={pttAllowed && !voiceBusy}
          cancelEnabled={connected && estopClear && !!state?.cancel_allowed}
          pttDisabledReason={pttDisabledReason}
          voiceStatus={voice.status}
          level={voice.level}
          onPress={voice.press}
          onRelease={voice.release}
          onCancel={async () => {
            const a = await link?.request({ type: "cancel" }, 3000);
            if (!a) return "Robot did not acknowledge the cancel";
            return a.ok ? null : a.reason || "Cancel refused";
          }}
        />
        </aside>
      </main>

      {showReset && (
        <ResetDialog
          state={state}
          busy={estop.resetting}
          error={estop.resetError}
          onClose={() => setShowReset(false)}
          onConfirm={async () => {
            if (await estop.reset()) setShowReset(false);
          }}
        />
      )}
    </div>
  );
}
