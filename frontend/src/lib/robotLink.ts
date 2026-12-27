import { HEARTBEAT_MS, urls } from "../config";
import type { Ack, MapMsg, PlacesMsg, RobotState } from "../types";

type Listener<T> = (v: T) => void;

let counter = 0;
export const newRequestId = (prefix: string) => `${prefix}-${Date.now().toString(36)}-${++counter}`;

/** WebSocket link to robot_gateway with auto-reconnect, heartbeat and request/ack matching. */
export class RobotLink {
  private ws: WebSocket | null = null;
  private closed = false;
  private retryMs = 500;
  private hb: number | undefined;
  private pending = new Map<string, (a: Ack) => void>();
  private stateL = new Set<Listener<RobotState>>();
  private mapL = new Set<Listener<MapMsg>>();
  private placesL = new Set<Listener<PlacesMsg>>();
  private connL = new Set<Listener<boolean>>();

  state: RobotState | null = null;
  map: MapMsg | null = null;
  places: PlacesMsg | null = null;
  lastStateAt = 0;
  connected = false;

  constructor(private u = urls()) {
    this.open();
  }

  get httpBase() {
    return this.u.http;
  }

  private open() {
    if (this.closed) return;
    const ws = new WebSocket(this.u.ws);
    this.ws = ws;
    ws.onopen = () => {
      this.retryMs = 500;
      this.setConnected(true);
      this.hb = window.setInterval(() => this.send({ type: "heartbeat" }), HEARTBEAT_MS);
    };
    ws.onmessage = (ev) => {
      let m: any;
      try {
        m = JSON.parse(ev.data);
      } catch {
        return;
      }
      switch (m.type) {
        case "state":
          this.state = m;
          this.lastStateAt = performance.now();
          this.stateL.forEach((f) => f(m));
          break;
        case "map":
          this.map = m;
          this.mapL.forEach((f) => f(m));
          break;
        case "places":
          this.places = m;
          this.placesL.forEach((f) => f(m));
          break;
        case "ack": {
          const cb = this.pending.get(m.request_id);
          if (cb) {
            this.pending.delete(m.request_id);
            cb(m);
          }
          break;
        }
      }
    };
    ws.onclose = () => {
      window.clearInterval(this.hb);
      this.setConnected(false);
      if (this.closed) return;
      setTimeout(() => this.open(), this.retryMs);
      this.retryMs = Math.min(this.retryMs * 1.6, 3000);
    };
    ws.onerror = () => ws.close();
  }

  private setConnected(c: boolean) {
    if (this.connected === c) return;
    this.connected = c;
    this.connL.forEach((f) => f(c));
  }

  send(msg: object): boolean {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(msg));
      return true;
    }
    return false;
  }

  /** Send a request and resolve with its ack, or null after `timeoutMs`. */
  request(msg: Record<string, unknown>, timeoutMs = 3000): Promise<Ack | null> {
    const request_id = (msg.request_id as string) || newRequestId(String(msg.type));
    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        this.pending.delete(request_id);
        resolve(null);
      }, timeoutMs);
      this.pending.set(request_id, (a) => {
        clearTimeout(timer);
        resolve(a);
      });
      if (!this.send({ ...msg, request_id })) {
        clearTimeout(timer);
        this.pending.delete(request_id);
        resolve(null);
      }
    });
  }

  /** POST to the gateway's HTTP side (second path for e-stop). */
  async post(path: string, body: object, timeoutMs: number): Promise<Ack | null> {
    const ctl = new AbortController();
    const t = setTimeout(() => ctl.abort(), timeoutMs);
    try {
      const r = await fetch(this.u.http + path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
        signal: ctl.signal,
      });
      return r.ok ? ((await r.json()) as Ack) : null;
    } catch {
      return null;
    } finally {
      clearTimeout(t);
    }
  }

  onState(f: Listener<RobotState>) {
    this.stateL.add(f);
    return () => this.stateL.delete(f);
  }
  onMap(f: Listener<MapMsg>) {
    this.mapL.add(f);
    if (this.map) f(this.map);
    return () => this.mapL.delete(f);
  }
  onPlaces(f: Listener<PlacesMsg>) {
    this.placesL.add(f);
    if (this.places) f(this.places);
    return () => this.placesL.delete(f);
  }
  onConnection(f: Listener<boolean>) {
    this.connL.add(f);
    return () => this.connL.delete(f);
  }

  close() {
    this.closed = true;
    window.clearInterval(this.hb);
    this.ws?.close();
  }
}
