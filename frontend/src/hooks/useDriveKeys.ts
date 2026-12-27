import { useEffect, useRef, useState } from "react";
import type { RobotLink } from "../lib/robotLink";

/** Keyboard driving for MAPPING mode only.
 *  ↑ ↓ drive, ← → turn (together = a curve), Enter = brake (stops and stays stopped until the
 *  next arrow press), + / − change the speed. Messages go out at 10 Hz while a key is held; the
 *  robot stops by itself 0.3 s after they stop (key released, tab hidden, connection lost). */
const ARROWS = ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"] as const;
type Arrow = (typeof ARROWS)[number];
const PERIOD_MS = 100;
const LEVELS = [0.25, 0.5, 0.75, 1.0];

export interface DriveState {
  enabled: boolean;
  held: Set<Arrow>;
  braked: boolean;
  level: number;
  setLevel: (l: number) => void;
  brake: () => void;
}

export function useDriveKeys(link: RobotLink | null, enabled: boolean): DriveState {
  const [held, setHeld] = useState<Set<Arrow>>(new Set());
  const [braked, setBraked] = useState(false);
  const [levelIdx, setLevelIdx] = useState(1);
  const heldRef = useRef(new Set<Arrow>());
  const brakedRef = useRef(false);
  const levelRef = useRef(LEVELS[1]);
  levelRef.current = LEVELS[levelIdx];

  const send = (brake = false) => {
    const h = heldRef.current;
    const forward = (h.has("ArrowUp") ? 1 : 0) - (h.has("ArrowDown") ? 1 : 0);
    const turn = (h.has("ArrowLeft") ? 1 : 0) - (h.has("ArrowRight") ? 1 : 0);
    link?.send({ type: "teleop", forward: brake ? 0 : forward, turn: brake ? 0 : turn, level: levelRef.current, brake });
  };

  const brake = () => {
    brakedRef.current = true;
    setBraked(true);
    heldRef.current = new Set();
    setHeld(new Set());
    send(true);
  };

  useEffect(() => {
    if (!enabled) {
      heldRef.current = new Set();
      setHeld(new Set());
      return;
    }
    const typing = () => ["INPUT", "TEXTAREA", "SELECT"].includes(document.activeElement?.tagName ?? "");
    const kd = (e: KeyboardEvent) => {
      if (typing()) return;
      if (e.key === "Enter") {
        e.preventDefault(); // never "click" the focused button
        brake();
        return;
      }
      if (e.key === "+" || e.key === "=") return setLevelIdx((i) => Math.min(LEVELS.length - 1, i + 1));
      if (e.key === "-" || e.key === "_") return setLevelIdx((i) => Math.max(0, i - 1));
      if (!(ARROWS as readonly string[]).includes(e.key)) return;
      e.preventDefault(); // no page scrolling
      if (e.repeat && heldRef.current.has(e.key as Arrow)) return;
      brakedRef.current = false;
      setBraked(false);
      heldRef.current = new Set(heldRef.current).add(e.key as Arrow);
      setHeld(new Set(heldRef.current));
      send();
    };
    const ku = (e: KeyboardEvent) => {
      if (!(ARROWS as readonly string[]).includes(e.key)) return;
      e.preventDefault();
      const h = new Set(heldRef.current);
      h.delete(e.key as Arrow);
      heldRef.current = h;
      setHeld(new Set(h));
      send(); // the new combination, or a stop when nothing is held
    };
    const clear = () => {
      if (heldRef.current.size) {
        heldRef.current = new Set();
        setHeld(new Set());
        send();
      }
    };
    const timer = window.setInterval(() => {
      if (heldRef.current.size && !brakedRef.current) send();
    }, PERIOD_MS);
    window.addEventListener("keydown", kd);
    window.addEventListener("keyup", ku);
    window.addEventListener("blur", clear);
    document.addEventListener("visibilitychange", clear);
    return () => {
      window.clearInterval(timer);
      window.removeEventListener("keydown", kd);
      window.removeEventListener("keyup", ku);
      window.removeEventListener("blur", clear);
      document.removeEventListener("visibilitychange", clear);
    };
  }, [enabled, link]);

  return {
    enabled,
    held,
    braked,
    level: LEVELS[levelIdx],
    setLevel: (l: number) => setLevelIdx(Math.max(0, LEVELS.indexOf(l))),
    brake,
  };
}
