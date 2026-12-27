import { useState } from "react";
import { DEV } from "../config";
import type { VoiceStatus } from "../hooks/useVoice";
import type { VoiceResult } from "../types";
import { Panel } from "./Panel";

interface Props {
  status: VoiceStatus;
  result: VoiceResult | null;
  detail: string | null;
  fresh: boolean;
  live: string;
  latencyMs: number | null;
  allowed: boolean;
  onText: (t: string) => void;
}

const STATUS_LABEL: Record<Exclude<VoiceStatus, "idle">, string> = {
  listening: "LISTENING",
  processing: "PROCESSING",
  recognised: "COMMAND RECOGNISED",
  invalid: "INVALID COMMAND",
  error: "RECOGNITION ERROR",
};

/** "Go to PLC1" from {intent, destination}, for a readable command line. */
function readable(r: VoiceResult | null) {
  if (!r?.intent) return null;
  const d = r.destination;
  switch (r.intent) {
    case "NAVIGATE":
      return `Go to ${d}`;
    case "INSPECT":
      return d ? `Inspect ${d}` : "Inspect here";
    case "PATROL":
      return "Patrol";
    case "RETURN":
      return "Return Home";
  }
}

export function VoicePanel({ status, result, detail, fresh, live, latencyMs, allowed, onText }: Props) {
  const [text, setText] = useState("");
  const inProgress = status === "listening" || status === "processing";
  const nothing = status === "idle" || (!fresh && !inProgress);
  const heard = result?.transcript;
  const command = readable(result);

  return (
    <Panel title="Recognised Voice Command" className="panel--voice">
      <div className="voice">
        {nothing ? (
          <div className="voice__empty">No voice command found</div>
        ) : (
          <div className="voice__body" key={status}>
            <div className="voice__row">
              <span className="voice__k">Command</span>
              <span className="voice__heard">
                {status === "listening" || (status === "processing" && !heard) ? (
                  live ? (
                    <span className="voice__partial">
                      “{live}”<span className="caret" />
                    </span>
                  ) : (
                    <span className="voice__live">
                      {status === "listening" ? <span className="rec-dot" /> : <span className="spinner" />}
                      {status === "listening" ? "Listening… release to send" : "Recognising…"}
                    </span>
                  )
                ) : heard ? (
                  `“${heard}”`
                ) : (
                  "—"
                )}
              </span>
            </div>
            {command && (
              <div className="voice__row">
                <span className="voice__k">Interpreted</span>
                <span className="voice__cmd">
                  <span className="tag tag--intent">{result!.intent}</span>
                  {command}
                </span>
              </div>
            )}
            <div className="voice__row">
              <span className="voice__k">Status</span>
              <span className={`voice__status voice__status--${status}`}>
                {STATUS_LABEL[status as Exclude<VoiceStatus, "idle">]}
                {status === "recognised" && latencyMs != null && (
                  <span className="voice__latency"> · sent to robot {latencyMs} ms after release</span>
                )}
              </span>
            </div>
            {detail && <div className={`voice__detail voice__detail--${status}`}>{detail}</div>}
          </div>
        )}
        {DEV && (
          <form
            className="voice__dev"
            onSubmit={(e) => {
              e.preventDefault();
              if (text.trim()) onText(text.trim());
            }}
          >
            <input
              value={text}
              onChange={(e) => setText(e.target.value)}
              placeholder="Test only: type a command, e.g. inspect table 2"
              disabled={!allowed}
            />
            <button disabled={!allowed}>Send</button>
          </form>
        )}
      </div>
    </Panel>
  );
}
