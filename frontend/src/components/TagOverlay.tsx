import { useEffect, useState, type RefObject } from "react";
import type { TagSighting } from "../types";

interface Props {
  video: RefObject<HTMLVideoElement>;
  tags: TagSighting[];
}

/**
 * Draws detected AprilTags over the live video: an outline on the tag and a label
 * ("TABLE 2 · 1.3 m"). Corners arrive normalised (0..1), so the overlay is placed on
 * the video's visible picture area (object-fit: contain leaves letterbox bars).
 */
export function TagOverlay({ video, tags }: Props) {
  const [box, setBox] = useState({ left: 0, top: 0, width: 0, height: 0 });

  useEffect(() => {
    const v = video.current;
    if (!v) return;
    const update = () => {
      const cw = v.clientWidth, ch = v.clientHeight;
      const vw = v.videoWidth || 4, vh = v.videoHeight || 3;
      const s = Math.min(cw / vw, ch / vh);
      const width = vw * s, height = vh * s;
      setBox({ left: (cw - width) / 2, top: (ch - height) / 2, width, height });
    };
    const ro = new ResizeObserver(update);
    ro.observe(v);
    v.addEventListener("loadedmetadata", update);
    v.addEventListener("resize", update);
    update();
    return () => {
      ro.disconnect();
      v.removeEventListener("loadedmetadata", update);
      v.removeEventListener("resize", update);
    };
  }, [video]);

  if (!tags.length || !box.width) return null;
  return (
    <div className="tag-overlay" style={box} aria-hidden>
      <svg viewBox="0 0 1000 1000" preserveAspectRatio="none">
        {tags.map((t) => (
          <polygon
            key={t.id}
            className={`tag-box ${t.name ? "" : "tag-box--unknown"}`}
            points={t.corners.map(([x, y]) => `${x * 1000},${y * 1000}`).join(" ")}
            vectorEffect="non-scaling-stroke"
          />
        ))}
      </svg>
      {tags.map((t) => {
        const top = Math.min(...t.corners.map((c) => c[1]));
        const cx = t.corners.reduce((a, c) => a + c[0], 0) / 4;
        return (
          <div key={t.id} className={`tag-label ${t.name ? "" : "tag-label--unknown"}`} style={{ left: `${cx * 100}%`, top: `${top * 100}%` }}>
            {(t.name ?? `TAG ${t.id}`).toUpperCase()}
            {t.distance != null && <span> · {t.distance.toFixed(1)} m</span>}
          </div>
        );
      })}
    </div>
  );
}
