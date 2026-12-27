// Mirrors docs/protocol.md

export type RobotStateName = "IDLE" | "EXECUTING" | "WAITING" | "CANCELLING" | "ESTOPPED" | "TASK_FAILED";

export interface Pose {
  x: number;
  y: number;
  theta: number;
}

export interface EstopStatus {
  active: boolean;
  source: "dashboard" | "physical" | "comms_loss" | null;
  physical_engaged: boolean;
  motors_stopped: boolean;
  reset_allowed: boolean;
  reset_blocked_reason: string | null;
}

export interface TagSighting {
  id: number;
  name: string | null;
  /** four corners, normalised 0..1 of the camera image: TL, TR, BR, BL */
  corners: [number, number][];
  distance: number | null;
}

export interface Vision {
  camera: {
    streaming: boolean;
    source: string;
    encoder: string;
    resolution: [number, number];
    detect_fps: number;
    calibrated: boolean;
    error: string | null;
  } | null;
  tags: TagSighting[];
  detect_ms: number | null;
}

export interface RobotState {
  type: "state";
  mode: "navigation" | "mapping";
  vision?: Vision;
  robot_state: RobotStateName;
  activity: string;
  task: { intent: "NAVIGATE" | "INSPECT" | "PATROL" | "RETURN"; destination: string | null; phase: string; automatic: boolean } | null;
  /** deadline is in the robot's clock (seconds since epoch); null while paused */
  countdown: { deadline: number | null; remaining_s: number; total_s: number; paused: boolean } | null;
  server_time: number;
  pose: Pose | null;
  velocity: { linear: number; angular: number };
  stationary: boolean;
  path: [number, number][];
  obstacles: [number, number][];
  estop: EstopStatus;
  ptt_allowed: boolean;
  cancel_allowed: boolean;
  message: string | null;
  /** keyboard driving (mapping mode only) */
  teleop?: { enabled: boolean; blocked: string | null; moving: boolean };
}

export interface MapMsg {
  type: "map";
  version: number;
  width: number;
  height: number;
  resolution: number;
  origin: { x: number; y: number };
  encoding: "int8-zlib-base64";
  data: string;
}

export interface PlaceInfo {
  name: string;
  tag_id: number | null;
  x: number;
  y: number;
  theta: number;
}

export interface PlacesMsg {
  type: "places";
  version: number;
  places: PlaceInfo[];
  /** tag ID -> place name for every printed tag, including places not mapped yet */
  tags?: Record<string, string>;
}

export interface Ack {
  type: "ack";
  request_id: string;
  command: string;
  ok: boolean;
  reason?: string | null;
  latched?: boolean;
  motors_stopped?: boolean;
  detail?: string;
}

export type Intent = "NAVIGATE" | "INSPECT" | "PATROL" | "RETURN";

export interface VoiceResult {
  ok: boolean;
  status: "COMMAND_RECOGNISED" | "INVALID_COMMAND" | "RECOGNITION_ERROR";
  transcript: string;
  intent: Intent | null;
  destination: string | null;
  confidence: number;
  engine: string;
  reason: string | null;
}
