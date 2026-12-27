import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { MAX_RECORD_S, RELEASE_TAIL_MS, VOICE_API } from "../config";
import type { RobotLink } from "../lib/robotLink";
import { VoiceStreamer } from "../lib/voiceStream";
import type { RobotState, VoiceResult } from "../types";

/**
 *   idle        nothing in progress
 *   listening   Push-to-Talk held, recording
 *   processing  speech-to-text → NumPy net → parser, then delivery to the robot
 *   recognised  COMMAND RECOGNISED and accepted by the robot
 *   invalid     INVALID COMMAND (not a valid robot command, or refused by the robot)
 *   error       RECOGNITION ERROR (no speech, a stage failed, or no robot acknowledgement)
 */
export type VoiceStatus = "idle" | "listening" | "processing" | "recognised" | "invalid" | "error";

/** Robot states that start a fresh "no new command yet" period. */
function waitKey(s: RobotState | null): string | null {
  if (!s) return null;
  if (s.robot_state === "EXECUTING" && s.task?.intent === "RETURN" && s.task.automatic) return "AUTO_RETURN";
  return s.robot_state;
}
const FRESH_PERIOD = new Set(["WAITING", "IDLE", "ESTOPPED", "AUTO_RETURN"]);

export function useVoice(link: RobotLink | null, state: RobotState | null, allowed: boolean, placeNames: string[]) {
  const [status, setStatus] = useState<VoiceStatus>("idle");
  const [result, setResult] = useState<VoiceResult | null>(null);
  const [detail, setDetail] = useState<string | null>(null);
  const [live, setLive] = useState(""); // words recognised so far, while still holding
  const [latencyMs, setLatencyMs] = useState<number | null>(null); // release -> command sent
  const [fresh, setFresh] = useState(false); // false → "No voice command found"
  const statusRef = useRef(status);
  statusRef.current = status;
  const opening = useRef(false);
  const releasedEarly = useRef(false);
  const autoStop = useRef<number | undefined>();
  const prevKey = useRef<string | null>(null);
  const places = useRef(placeNames);
  places.current = placeNames;
  const waiter = useRef<((r: VoiceResult) => void) | null>(null);
  const releaseAt = useRef(0);

  const streamer = useMemo(
    () =>
      new VoiceStreamer({
        onPartial: (t) => setLive(t),
        onResult: (r) => {
          waiter.current?.(r);
          waiter.current = null;
        },
      }),
    [],
  );
  useEffect(() => {
    streamer.prewarm();
  }, [streamer]);

  const busy = () => opening.current || statusRef.current === "listening" || statusRef.current === "processing";
  const setVoiceActive = (active: boolean) => link?.send({ type: "voice_activity", active });
  const set = (s: VoiceStatus, d: string | null = null) => {
    statusRef.current = s;
    setStatus(s);
    setDetail(d);
  };

  // Entering WAITING / IDLE / automatic Return Home means there is no new command yet.
  const key = waitKey(state);
  useEffect(() => {
    if (key && key !== prevKey.current && FRESH_PERIOD.has(key) && !busy()) setFresh(false);
    prevKey.current = key;
  }, [key]);

  const deliver = useCallback(
    async (r: VoiceResult) => {
      setResult(r);
      setFresh(true);
      if (r.status === "RECOGNITION_ERROR") return set("error", r.reason || "Speech could not be recognised");
      if (r.status !== "COMMAND_RECOGNISED" || !r.intent) return set("invalid", r.reason || "Not a valid robot command");
      // Valid structured command → send to the robot, which has the final say.
      const ack = await link!.request(
        { type: "command", intent: r.intent, destination: r.destination, transcript: r.transcript },
        3000,
      );
      if (releaseAt.current) setLatencyMs(Math.round(performance.now() - releaseAt.current));
      if (!ack) set("error", "Robot did not acknowledge the command");
      else if (ack.ok) set("recognised", ack.reason ?? null);
      else set("invalid", `Robot refused: ${ack.reason || "not allowed now"}`);
    },
    [link],
  );

  const callApi = useCallback(async (path: string, init: RequestInit) => {
    const res = await fetch(VOICE_API + path, init);
    if (!res.ok) throw new Error(`voice service ${res.status}`);
    return (await res.json()) as VoiceResult;
  }, []);

  const release = useCallback(async () => {
    window.clearTimeout(autoStop.current);
    if (opening.current) {
      releasedEarly.current = true; // handled once the mic is live
      return;
    }
    if (statusRef.current !== "listening") return;
    releaseAt.current = performance.now();
    set("processing");
    try {
      // keep the mic open a moment so the last word isn't clipped, then mute + finish
      await new Promise((r) => setTimeout(r, RELEASE_TAIL_MS));
      const result = new Promise<VoiceResult>((resolve, reject) => {
        waiter.current = resolve;
        setTimeout(() => reject(new Error("no answer from the voice service")), 5000);
      });
      await streamer.stop();
      await deliver(await result);
    } catch (e) {
      setFresh(true);
      set("error", `Voice service problem (${(e as Error).message})`);
    } finally {
      setVoiceActive(false); // robot resumes the countdown unless a new task started
    }
  }, [deliver, streamer]);

  const press = useCallback(async () => {
    if (!allowed || busy() || !link) return;
    setResult(null);
    setLive("");
    setLatencyMs(null);
    releaseAt.current = 0;
    set("listening");
    opening.current = true;
    releasedEarly.current = false;
    setVoiceActive(true); // robot pauses the WAITING countdown
    try {
      await streamer.start(places.current);
    } catch (e) {
      opening.current = false;
      setFresh(true);
      const msg = (e as Error).name === "NotAllowedError"
        ? "Microphone blocked — allow mic access for this page"
        : `Voice service not reachable (${(e as Error).message})`;
      set("error", msg);
      setVoiceActive(false);
      return;
    }
    opening.current = false;
    if (statusRef.current !== "listening") {
      streamer.cancel(); // Push-to-Talk was disabled while the mic was opening
      return;
    }
    if (releasedEarly.current) return void release();
    autoStop.current = window.setTimeout(() => release(), MAX_RECORD_S * 1000);
  }, [allowed, link, release, streamer]);

  // If Push-to-Talk becomes disallowed mid-recording (e.g. emergency stop), drop it.
  useEffect(() => {
    if (!allowed && statusRef.current === "listening") {
      window.clearTimeout(autoStop.current);
      streamer.cancel();
      set("idle");
      setVoiceActive(false);
    }
  }, [allowed, streamer]);

  const submitText = useCallback(
    async (text: string) => {
      if (!allowed || busy()) return;
      set("processing");
      setLatencyMs(null);
      releaseAt.current = 0;
      setVoiceActive(true);
      try {
        await deliver(
          await callApi("/recognise_text", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ text, places: places.current }),
          }),
        );
      } catch (e) {
        setFresh(true);
        set("error", `Voice service unavailable (${(e as Error).message})`);
      } finally {
        setVoiceActive(false);
      }
    },
    [allowed, deliver, callApi],
  );

  return {
    status, result, detail, fresh, live, latencyMs,
    press, release, submitText, level: () => streamer.level,
  };
}
