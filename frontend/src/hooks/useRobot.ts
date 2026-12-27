import { useEffect, useRef, useState } from "react";
import { RobotLink } from "../lib/robotLink";
import type { PlaceInfo, RobotState } from "../types";

export type ConnStatus = "connected" | "reconnecting" | "disconnected";

/** After this long without the robot we stop saying "reconnecting" and say "disconnected". */
const DISCONNECTED_AFTER_MS = 8000;

/**
 * Owns the RobotLink and exposes the latest state to React.
 * Also estimates the robot-clock offset so countdown deadlines can be shown correctly
 * even if the laptop's clock differs from the Raspberry Pi's.
 */
export function useRobot(host: string) {
  const [link, setLink] = useState<RobotLink | null>(null);
  const [state, setState] = useState<RobotState | null>(null);
  const [places, setPlaces] = useState<PlaceInfo[]>([]);
  const [tagNames, setTagNames] = useState<string[]>([]);
  const [conn, setConn] = useState<ConnStatus>("reconnecting");
  const clockOffset = useRef<number | null>(null); // robot_time - laptop_time, seconds

  useEffect(() => {
    const l = new RobotLink();
    setLink(l);
    let lostSince = performance.now();
    const offs = [
      l.onState((s) => {
        const off = s.server_time - Date.now() / 1000;
        clockOffset.current = clockOffset.current == null ? off : clockOffset.current * 0.9 + off * 0.1;
        setState(s);
      }),
      l.onPlaces((p) => {
        setPlaces(p.places);
        setTagNames(Object.values(p.tags ?? {}));
      }),
    ];
    // "connected" = socket open AND state arriving; silence counts as lost.
    const iv = window.setInterval(() => {
      const now = performance.now();
      const fresh = l.connected && now - l.lastStateAt < 1500;
      if (fresh) {
        lostSince = 0;
        setConn("connected");
      } else {
        if (!lostSince) lostSince = now;
        setConn(now - lostSince > DISCONNECTED_AFTER_MS ? "disconnected" : "reconnecting");
      }
    }, 250);
    return () => {
      offs.forEach((o) => o());
      window.clearInterval(iv);
      l.close();
    };
  }, [host]);

  /** Current time on the robot's clock (seconds since epoch). */
  const robotNow = () => Date.now() / 1000 + (clockOffset.current ?? 0);

  return { link, state, conn, connected: conn === "connected", places, tagNames, robotNow };
}
