import { useEffect, useRef, useState } from "react";
import { WhepClient } from "../lib/whep";
import type { Vision } from "../types";
import { Panel } from "./Panel";
import { TagOverlay } from "./TagOverlay";

interface Props {
  whepUrl: string;
  vision: Vision | undefined;
  maximized: boolean;
  onToggleMax: () => void;
}

type CamState = "connecting" | "live" | "offline";

/** Live WebRTC camera. "LIVE" only while frames are actually arriving. */
export function CameraPanel({ whepUrl, vision, maximized, onToggleMax }: Props) {
  const video = useRef<HTMLVideoElement>(null);
  const [cam, setCam] = useState<CamState>("connecting");
  const [info, setInfo] = useState("");

  useEffect(() => {
    let client: WhepClient | null = null;
    let stopped = false;
    let lastFrame = 0;
    let lastCount = 0;
    let lastStatsAt = performance.now();
    let startedAt = performance.now();
    let retryTimer: number | undefined;
    const v = video.current!;

    const start = async () => {
      if (stopped) return;
      setCam("connecting");
      client?.close();
      client = new WhepClient(whepUrl);
      lastFrame = 0;
      lastCount = 0;
      startedAt = performance.now();
      try {
        await client.connect(
          (stream) => {
            v.srcObject = stream;
            v.play().catch(() => {});
          },
          (s) => {
            if (s === "failed" || s === "closed" || s === "disconnected") scheduleRetry();
          },
        );
      } catch {
        scheduleRetry();
      }
    };

    const scheduleRetry = () => {
      if (stopped || retryTimer) return;
      setCam("offline");
      setInfo("");
      retryTimer = window.setTimeout(() => {
        retryTimer = undefined;
        start();
      }, 2000);
    };

    // Watchdog based on decoded-frame counts from WebRTC stats (reliable even when
    // the page is in the background). No new frames → OFFLINE, then reconnect.
    const iv = window.setInterval(async () => {
      const n = await client?.framesDecoded();
      const now = performance.now();
      if (n != null && n > lastCount) {
        const fps = ((n - lastCount) * 1000) / (now - lastStatsAt);
        lastFrame = now;
        setInfo(v.videoWidth ? `${v.videoWidth}×${v.videoHeight} · ${fps.toFixed(0)} fps` : "");
      }
      if (n != null) lastCount = n;
      lastStatsAt = now;
      if (retryTimer) return;
      if (lastFrame && now - lastFrame < 1500) setCam("live");
      else if (lastFrame && now - lastFrame > 4000) scheduleRetry();
      else if (lastFrame) setCam("offline");
      else if (now - startedAt > 8000) scheduleRetry(); // connected but no video ever arrived
    }, 500);

    start();
    return () => {
      stopped = true;
      window.clearInterval(iv);
      window.clearTimeout(retryTimer);
      client?.close();
      v.srcObject = null;
    };
  }, [whepUrl]);

  const badge =
    cam === "live" ? (
      <span className="badge badge--live">
        <span className="dot" /> LIVE
      </span>
    ) : cam === "connecting" ? (
      <span className="badge badge--muted">CONNECTING…</span>
    ) : (
      <span className="badge badge--off">OFFLINE</span>
    );

  return (
    <Panel
      title="Live Camera"
      badge={badge}
      tools={
        <>
          {vision?.camera?.error && (
            <span className="badge badge--off" title={vision.camera.error}>
              CAMERA ERROR
            </span>
          )}
          {vision?.camera && !vision.camera.calibrated && (
            <span className="badge badge--muted" title="Tag distances are estimates until the camera is calibrated">
              UNCALIBRATED
            </span>
          )}
          {!!vision?.tags.length && (
            <span className="badge badge--tag">
              ◆ {vision.tags.length} TAG{vision.tags.length > 1 ? "S" : ""}
            </span>
          )}
          {info && <span className="panel__info">{info}</span>}
        </>
      }
      maximized={maximized}
      onToggleMax={onToggleMax}
      className="panel--camera"
    >
      <div className="camera">
        <video ref={video} muted playsInline autoPlay />
        {cam === "live" && <TagOverlay video={video} tags={vision?.tags ?? []} />}
        {cam !== "live" && (
          <div className="camera__overlay">
            {cam === "connecting"
              ? "Connecting to camera…"
              : vision?.camera?.error
                ? `Camera error: ${vision.camera.error}`
                : "Camera offline — reconnecting…"}
          </div>
        )}
      </div>
    </Panel>
  );
}
