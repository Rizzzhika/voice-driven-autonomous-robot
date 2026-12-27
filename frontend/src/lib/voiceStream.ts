/**
 * Low-latency Push-to-Talk audio: the microphone is opened once and kept MUTED
 * (track disabled) between presses, so pressing the button starts capturing instantly.
 * While held, 16 kHz mono int16 audio is streamed in ~100 ms chunks over a persistent
 * WebSocket to the voice service, which recognises it as it arrives. Nothing is saved.
 */
import { VOICE_API } from "../config";
import type { VoiceResult } from "../types";

const RATE = 16000;
const CHUNK = 1600; // samples = 100 ms

// Runs on the audio thread: float -> int16, batched into 100 ms chunks.
const WORKLET = `
class PttChunker extends AudioWorkletProcessor {
  constructor() {
    super();
    this.buf = new Int16Array(${CHUNK});
    this.n = 0;
    this.on = false;
    this.port.onmessage = (e) => {
      if (e.data === "on") { this.on = true; this.n = 0; }
      if (e.data === "flush") {
        if (this.n) this.port.postMessage(this.buf.slice(0, this.n).buffer, []);
        this.n = 0; this.on = false;
        this.port.postMessage("flushed");
      }
    };
  }
  process(inputs) {
    const ch = inputs[0] && inputs[0][0];
    if (!ch || !this.on) return true;
    let peak = 0;
    for (let i = 0; i < ch.length; i++) {
      const s = Math.max(-1, Math.min(1, ch[i]));
      peak = Math.max(peak, Math.abs(s));
      this.buf[this.n++] = s < 0 ? s * 0x8000 : s * 0x7fff;
      if (this.n === this.buf.length) {
        const out = this.buf.slice().buffer;
        this.port.postMessage(out, [out]);
        this.n = 0;
      }
    }
    this.port.postMessage({ level: peak });
    return true;
  }
}
registerProcessor("ptt-chunker", PttChunker);
`;

type Handlers = {
  onPartial: (text: string) => void;
  onResult: (r: VoiceResult & { after_release_ms?: number; audio_s?: number }) => void;
};

export class VoiceStreamer {
  private ws: WebSocket | null = null;
  private wsReady: Promise<void> | null = null;
  private ctx: AudioContext | null = null;
  private node: AudioWorkletNode | null = null;
  private track: MediaStreamTrack | null = null;
  private flushed: (() => void) | null = null;
  level = 0;

  constructor(private h: Handlers) {}

  /** Opens the mic (muted) ahead of time if permission was already granted. */
  async prewarm() {
    try {
      const st = await navigator.permissions.query({ name: "microphone" as PermissionName });
      if (st.state === "granted") await this.ensureMic();
    } catch {
      /* permissions API not available — the mic opens on first press */
    }
    this.connect().catch(() => {});
  }

  private connect(): Promise<void> {
    if (this.ws && this.ws.readyState <= WebSocket.OPEN && this.wsReady) return this.wsReady;
    const url = `${location.protocol === "https:" ? "wss" : "ws"}://${location.host}${VOICE_API}/voice/stream`;
    const ws = new WebSocket(url);
    ws.binaryType = "arraybuffer";
    this.ws = ws;
    this.wsReady = new Promise((resolve, reject) => {
      ws.onopen = () => resolve();
      ws.onerror = () => reject(new Error("voice service not reachable"));
    });
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      if (m.type === "partial") this.h.onPartial(m.text);
      else if (m.type === "result") this.h.onResult(m);
    };
    ws.onclose = () => {
      this.ws = null;
      this.wsReady = null;
    };
    return this.wsReady;
  }

  private async ensureMic() {
    if (this.track && this.track.readyState === "live") return;
    const stream = await navigator.mediaDevices.getUserMedia({
      audio: { channelCount: 1, echoCancellation: true, noiseSuppression: true, autoGainControl: true },
    });
    this.track = stream.getAudioTracks()[0];
    this.track.enabled = false; // muted until Push-to-Talk is held
    this.ctx = new AudioContext({ sampleRate: RATE }); // browser resamples the mic to 16 kHz
    const url = URL.createObjectURL(new Blob([WORKLET], { type: "application/javascript" }));
    await this.ctx.audioWorklet.addModule(url);
    URL.revokeObjectURL(url);
    this.node = new AudioWorkletNode(this.ctx, "ptt-chunker");
    this.node.port.onmessage = (e) => {
      if (e.data === "flushed") {
        this.flushed?.();
        this.flushed = null;
      } else if (e.data instanceof ArrayBuffer) {
        if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(e.data);
      } else if (e.data?.level !== undefined) {
        this.level = this.level * 0.7 + e.data.level * 0.3;
      }
    };
    this.ctx.createMediaStreamSource(stream).connect(this.node);
  }

  /** Button pressed: unmute and start streaming. */
  async start(places: string[]) {
    await Promise.all([this.ensureMic(), this.connect()]);
    await this.ctx!.resume();
    this.ws!.send(JSON.stringify({ type: "start", places }));
    this.track!.enabled = true;
    this.node!.port.postMessage("on");
  }

  /** Button released: send the last bit of audio, mute, ask for the result. */
  async stop() {
    if (!this.node) return;
    const done = new Promise<void>((r) => (this.flushed = r));
    this.node.port.postMessage("flush");
    await done;
    if (this.track) this.track.enabled = false; // microphone muted
    this.level = 0;
    this.ws?.send(JSON.stringify({ type: "end" }));
  }

  /** Abandon the recording (e.g. emergency stop pressed while talking). */
  cancel() {
    this.node?.port.postMessage("flush");
    if (this.track) this.track.enabled = false;
    this.level = 0;
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify({ type: "cancel" }));
  }
}
