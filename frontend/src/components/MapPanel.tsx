import { useEffect, useRef, useState } from "react";
import type { RobotLink } from "../lib/robotLink";
import { MapRenderer } from "../map/renderer";
import { Panel } from "./Panel";

interface Props {
  link: RobotLink | null;
  mode: "navigation" | "mapping" | undefined;
  maximized: boolean;
  onToggleMax: () => void;
}

export function MapPanel({ link, mode, maximized, onToggleMax }: Props) {
  const staticCanvas = useRef<HTMLCanvasElement>(null);
  const canvas = useRef<HTMLCanvasElement>(null);
  const renderer = useRef<MapRenderer | null>(null);
  const [follow, setFollow] = useState(false);

  useEffect(() => {
    const r = new MapRenderer(staticCanvas.current!, canvas.current!);
    r.onFollowChange = setFollow;
    renderer.current = r;
    return () => r.destroy();
  }, []);

  // Feed the renderer directly from the link (no React re-render per update).
  useEffect(() => {
    const r = renderer.current;
    if (!link || !r) return;
    const offs = [
      link.onMap((m) => void r.setMap(m)),
      link.onPlaces((p) => r.setPlaces(p.places)),
      link.onState((s) => r.setState(s)),
    ];
    return () => offs.forEach((o) => o());
  }, [link]);

  const badge = mode && (
    <span className={`badge ${mode === "mapping" ? "badge--mapping" : "badge--nav"}`}>
      {mode === "mapping" ? "MAPPING" : "NAVIGATION"}
    </span>
  );

  const tools = (
    <>
      <button className="icon-btn" title="Zoom in" aria-label="Zoom in" onClick={() => renderer.current?.zoomBy(1.4)}>
        +
      </button>
      <button className="icon-btn" title="Zoom out" aria-label="Zoom out" onClick={() => renderer.current?.zoomBy(1 / 1.4)}>
        −
      </button>
      <button className="icon-btn" title="Show whole map" aria-label="Show whole map" onClick={() => renderer.current?.fit()}>
        <svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.6">
          <rect x="2.5" y="2.5" width="11" height="11" rx="1.5" />
        </svg>
      </button>
      <button
        className={`icon-btn ${follow ? "icon-btn--on" : ""}`}
        title="Follow robot"
        aria-label="Follow robot"
        aria-pressed={follow}
        onClick={() => renderer.current?.setFollow(!follow)}
      >
        <svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.6">
          <circle cx="8" cy="8" r="3" />
          <path d="M8 1v3M8 12v3M1 8h3M12 8h3" />
        </svg>
      </button>
    </>
  );

  return (
    <Panel title="Live Map" badge={badge} tools={tools} maximized={maximized} onToggleMax={onToggleMax} className="panel--map">
      <canvas ref={staticCanvas} className="map-canvas map-canvas--static" aria-hidden />
      <canvas ref={canvas} className="map-canvas" aria-label="Robot map" />
      <div className="map-legend">
        <span><i className="lg lg--robot" />Robot</span>
        <span><i className="lg lg--path" />Planned path</span>
        <span><i className="lg lg--obs" />Obstacle</span>
        <span><i className="lg lg--home" />Home</span>
        <span><i className="lg lg--pin" />Inspection point</span>
      </div>
    </Panel>
  );
}
