// Where the robot is. Change it from the ⚙ menu in the dashboard (saved in this browser),
// with ?robot=192.168.1.50 in the URL, or with VITE_ROBOT_HOST at build time.

const STORAGE_KEY = "robotHost";

export function getRobotHost(): string {
  const fromUrl = new URLSearchParams(location.search).get("robot");
  if (fromUrl) return fromUrl;
  return localStorage.getItem(STORAGE_KEY) || import.meta.env.VITE_ROBOT_HOST || "raspberrypi.local";
}

export function setRobotHost(host: string) {
  localStorage.setItem(STORAGE_KEY, host.trim());
}

export const GATEWAY_PORT = 8765;
export const CAMERA_PORT = 8889; // MediaMTX WebRTC port

export function urls(host = getRobotHost()) {
  return {
    ws: `ws://${host}:${GATEWAY_PORT}/ws`,
    http: `http://${host}:${GATEWAY_PORT}`,
    whep: `http://${host}:${CAMERA_PORT}/cam/whep`,
  };
}

// Voice service is served from the same origin as this page (laptop, localhost).
export const VOICE_API = "/api";

export const DEV = new URLSearchParams(location.search).has("dev");

export const HEARTBEAT_MS = 250;
export const ESTOP_ACK_TIMEOUT_MS = 500; // no ack within this → "NOT ACKNOWLEDGED", keep retrying
export const ESTOP_RETRY_WINDOW_MS = 10000; // then: communication failure, stop retrying
export const RESET_HOLD_MS = 2000; // RESET & CLEAR must be held this long
export const MIN_CONFIDENCE = 0.6;
export const MAX_RECORD_S = 15; // safety limit; normally recording lasts exactly as long as the button is held
export const RELEASE_TAIL_MS = 150; // keep listening this long after release so the last word isn't clipped
