import type { MapMsg, PlaceInfo, Pose, RobotState } from "../types";

/**
 * Map renderer — a Google-Maps-style top-down 2D view, in two layers:
 *
 *  STATIC layer  (bottom canvas) occupancy grid (walls/boundaries), metre grid and the
 *                labelled places (Home, Table 1 …). Redrawn only when the map, the
 *                places or the view (pan/zoom) change.
 *  DYNAMIC layer (top canvas)    robot position + orientation, planned path, live
 *                obstacles. Redrawn every animation frame.
 *
 * Smoothness: the robot pose arrives ~20 Hz and is eased towards every frame (60 fps),
 * so the marker glides instead of jumping. Zoom and pan are animated as well.
 */

const COLORS = {
  unknown: [7, 11, 18],
  free: [16, 25, 39],
  occupied: [92, 124, 168],
  background: "#070b12",
  grid: "rgba(110,170,255,0.07)",
  gridMajor: "rgba(110,170,255,0.13)",
  path: "#22d3ee",
  robot: "#22d3ee",
  obstacle: "#ff3b5c",
  label: "#e6edf6",
  pin: "#a78bfa",
  home: "#34d399",
  dest: "#22d3ee",
  muted: "#7d8aa0",
};
const MONO = '"JetBrains Mono", "Fira Code", ui-monospace, Menlo, Consolas, monospace';

const ROBOT_RADIUS_M = 0.22;

export class MapRenderer {
  private ctx: CanvasRenderingContext2D; // dynamic layer
  private sctx: CanvasRenderingContext2D; // static layer
  private staticDirty = true;
  private lastView = "";
  private dpr = 1;
  private w = 0;
  private h = 0;
  private raf = 0;
  private lastFrame = 0;

  private mapCanvas: HTMLCanvasElement | null = null;
  private map: MapMsg | null = null;
  private places: PlaceInfo[] = [];
  private target: Pose | null = null;
  private shown: Pose | null = null;
  private path: [number, number][] = [];
  private obstacles: [number, number][] = [];
  private destination: string | null = null;

  // view: world point at canvas centre + pixels per metre
  private cx = 0;
  private cy = 0;
  private tcx = 0; // target centre (eased towards)
  private tcy = 0;
  private scale = 40;
  private targetScale = 40;
  private fitted = false;
  private autoFit = true; // keep fitting the known map until the user pans/zooms
  private known: [number, number, number, number] | null = null;
  follow = false; // start showing the whole map; the ⌖ button turns following on
  onFollowChange: ((f: boolean) => void) | null = null;

  private drag: { x: number; y: number; cx: number; cy: number } | null = null;
  private ro: ResizeObserver;

  constructor(private staticCanvas: HTMLCanvasElement, private canvas: HTMLCanvasElement) {
    this.ctx = canvas.getContext("2d")!;
    this.sctx = staticCanvas.getContext("2d")!;
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(canvas);
    this.resize();
    canvas.addEventListener("pointerdown", this.onDown);
    canvas.addEventListener("pointermove", this.onMove);
    canvas.addEventListener("pointerup", this.onUp);
    canvas.addEventListener("pointercancel", this.onUp);
    canvas.addEventListener("wheel", this.onWheel, { passive: false });
    this.raf = requestAnimationFrame(this.frame);
  }

  destroy() {
    cancelAnimationFrame(this.raf);
    this.ro.disconnect();
    this.canvas.removeEventListener("pointerdown", this.onDown);
    this.canvas.removeEventListener("pointermove", this.onMove);
    this.canvas.removeEventListener("pointerup", this.onUp);
    this.canvas.removeEventListener("pointercancel", this.onUp);
    this.canvas.removeEventListener("wheel", this.onWheel);
  }

  // ------------------------------------------------------------------ data in
  async setMap(m: MapMsg) {
    const cells = await decodeGrid(m.data);
    if (cells.length !== m.width * m.height) return;
    const off = document.createElement("canvas");
    off.width = m.width;
    off.height = m.height;
    const octx = off.getContext("2d")!;
    const img = octx.createImageData(m.width, m.height);
    let minX = m.width, minY = m.height, maxX = 0, maxY = 0;
    for (let row = 0; row < m.height; row++) {
      const flipped = m.height - 1 - row; // ROS row 0 is the bottom
      for (let col = 0; col < m.width; col++) {
        const v = cells[row * m.width + col];
        const c = v < 0 ? COLORS.unknown : v >= 65 ? COLORS.occupied : COLORS.free;
        const i = (flipped * m.width + col) * 4;
        img.data[i] = c[0];
        img.data[i + 1] = c[1];
        img.data[i + 2] = c[2];
        img.data[i + 3] = 255;
        if (v >= 0) {
          minX = Math.min(minX, col);
          maxX = Math.max(maxX, col);
          minY = Math.min(minY, row);
          maxY = Math.max(maxY, row);
        }
      }
    }
    octx.putImageData(img, 0, 0);
    this.mapCanvas = off;
    this.map = m;
    this.staticDirty = true;
    if (maxX > minX) {
      this.known = [
        m.origin.x + minX * m.resolution,
        m.origin.y + minY * m.resolution,
        m.origin.x + (maxX + 1) * m.resolution,
        m.origin.y + (maxY + 1) * m.resolution,
      ];
      // In mapping mode the known area grows; keep it in view (smoothly) until the
      // operator takes over the view.
      if (this.autoFit && !this.follow) this.fitBounds(...this.known, !this.fitted);
      this.fitted = true;
    }
  }

  setPlaces(p: PlaceInfo[]) {
    this.places = p;
    this.staticDirty = true;
  }

  setState(s: RobotState) {
    this.target = s.pose;
    if (s.pose && !this.shown) this.shown = { ...s.pose };
    this.path = s.path;
    this.obstacles = s.obstacles;
    const dest = s.robot_state === "EXECUTING" ? (s.task?.destination ?? null) : null;
    if (dest !== this.destination) this.staticDirty = true; // destination pin is highlighted
    this.destination = dest;
  }

  // ------------------------------------------------------------------ view controls
  fit() {
    if (!this.known) return;
    this.autoFit = true;
    this.setFollow(false);
    this.fitBounds(...this.known);
  }

  setFollow(f: boolean) {
    this.follow = f;
    this.onFollowChange?.(f);
  }

  zoomBy(f: number) {
    this.autoFit = false;
    this.targetScale = clamp(this.targetScale * f, 8, 400);
  }

  private fitBounds(x0: number, y0: number, x1: number, y1: number, immediate = false) {
    const pad = 0.92;
    const s = Math.min((this.w * pad) / (x1 - x0), (this.h * pad) / (y1 - y0));
    this.targetScale = clamp(s, 8, 400);
    this.tcx = (x0 + x1) / 2;
    this.tcy = (y0 + y1) / 2;
    if (immediate) {
      this.scale = this.targetScale;
      this.cx = this.tcx;
      this.cy = this.tcy;
    }
  }

  private resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.w = Math.max(1, r.width);
    this.h = Math.max(1, r.height);
    for (const cv of [this.canvas, this.staticCanvas]) {
      cv.width = Math.round(this.w * this.dpr);
      cv.height = Math.round(this.h * this.dpr);
    }
    this.staticDirty = true;
    if (this.autoFit && !this.follow && this.known) this.fitBounds(...this.known); // e.g. after maximize
  }

  // ------------------------------------------------------------------ input
  private onDown = (e: PointerEvent) => {
    this.canvas.setPointerCapture(e.pointerId);
    this.drag = { x: e.clientX, y: e.clientY, cx: this.cx, cy: this.cy };
  };
  private onMove = (e: PointerEvent) => {
    if (!this.drag) return;
    const dx = e.clientX - this.drag.x;
    const dy = e.clientY - this.drag.y;
    if (Math.abs(dx) + Math.abs(dy) <= 3) return;
    if (this.follow) this.setFollow(false);
    this.autoFit = false;
    this.cx = this.tcx = this.drag.cx - dx / this.scale;
    this.cy = this.tcy = this.drag.cy + dy / this.scale;
  };
  private onUp = () => {
    this.drag = null;
  };
  private onWheel = (e: WheelEvent) => {
    e.preventDefault();
    this.zoomBy(Math.exp(-e.deltaY * 0.0015));
  };

  // ------------------------------------------------------------------ drawing
  private sx = (x: number) => this.w / 2 + (x - this.cx) * this.scale;
  private sy = (y: number) => this.h / 2 - (y - this.cy) * this.scale;

  private frame = (t: number) => {
    const dt = this.lastFrame ? Math.min(0.1, (t - this.lastFrame) / 1000) : 0.016;
    this.lastFrame = t;
    this.animate(dt);
    this.draw(t);
    this.raf = requestAnimationFrame(this.frame);
  };

  private animate(dt: number) {
    const k = 1 - Math.exp(-dt / 0.12); // ~120 ms easing towards the reported pose
    if (this.target && this.shown) {
      const jump = Math.hypot(this.target.x - this.shown.x, this.target.y - this.shown.y);
      if (jump > 1.5) this.shown = { ...this.target };
      else {
        this.shown.x += (this.target.x - this.shown.x) * k;
        this.shown.y += (this.target.y - this.shown.y) * k;
        this.shown.theta += angleDiff(this.target.theta, this.shown.theta) * k;
      }
    }
    // zoom around the canvas centre
    this.scale += (this.targetScale - this.scale) * (1 - Math.exp(-dt / 0.1));
    if (this.follow && this.shown) {
      this.tcx = this.shown.x;
      this.tcy = this.shown.y;
    }
    if (!this.drag) {
      const f = 1 - Math.exp(-dt / 0.3);
      this.cx += (this.tcx - this.cx) * f;
      this.cy += (this.tcy - this.cy) * f;
    }
  }

  private draw(t: number) {
    // static layer: only when something it shows has changed
    const view = `${this.cx.toFixed(4)},${this.cy.toFixed(4)},${this.scale.toFixed(4)}`;
    if (this.staticDirty || view !== this.lastView) {
      this.drawStatic();
      this.staticDirty = false;
      this.lastView = view;
    }
    // dynamic layer: every frame
    const c = this.ctx;
    c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    c.clearRect(0, 0, this.w, this.h);
    this.drawPath(t);
    this.drawObstacles();
    this.drawRobot(t);
  }

  private drawStatic() {
    const c = this.sctx;
    c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    c.fillStyle = COLORS.background;
    c.fillRect(0, 0, this.w, this.h);
    if (this.map && this.mapCanvas) {
      const m = this.map;
      c.imageSmoothingEnabled = this.scale * m.resolution < 3; // soft when zoomed out, crisp walls up close
      c.imageSmoothingQuality = "high";
      c.drawImage(
        this.mapCanvas,
        this.sx(m.origin.x),
        this.sy(m.origin.y + m.height * m.resolution),
        m.width * m.resolution * this.scale,
        m.height * m.resolution * this.scale,
      );
    } else {
      c.fillStyle = COLORS.muted;
      c.font = `12px ${MONO}`;
      c.textAlign = "center";
      c.fillText("AWAITING MAP DATA…", this.w / 2, this.h / 2);
    }
    this.drawGrid(c);
    this.drawPlaces(c);
    this.drawScaleBar(c);
  }

  /** Faint 1 m grid (major line every 5 m) over the whole view. */
  private drawGrid(c: CanvasRenderingContext2D) {
    const step = this.scale < 14 ? 5 : 1;
    const x0 = this.cx - this.w / 2 / this.scale;
    const x1 = this.cx + this.w / 2 / this.scale;
    const y0 = this.cy - this.h / 2 / this.scale;
    const y1 = this.cy + this.h / 2 / this.scale;
    c.lineWidth = 1;
    for (const major of [false, true]) {
      c.strokeStyle = major ? COLORS.gridMajor : COLORS.grid;
      c.beginPath();
      for (let gx = Math.ceil(x0 / step) * step; gx <= x1; gx += step) {
        if ((Math.round(gx) % 5 === 0) !== major) continue;
        const sx = Math.round(this.sx(gx)) + 0.5;
        c.moveTo(sx, 0);
        c.lineTo(sx, this.h);
      }
      for (let gy = Math.ceil(y0 / step) * step; gy <= y1; gy += step) {
        if ((Math.round(gy) % 5 === 0) !== major) continue;
        const sy = Math.round(this.sy(gy)) + 0.5;
        c.moveTo(0, sy);
        c.lineTo(this.w, sy);
      }
      c.stroke();
    }
  }

  private drawPath(t: number) {
    const pts = this.path;
    if (pts.length < 2) return;
    const c = this.ctx;
    c.lineJoin = "round";
    c.lineCap = "round";
    c.beginPath();
    // start the drawn path at the smoothed robot position so it doesn't lag behind
    const first = this.shown ?? { x: pts[0][0], y: pts[0][1] };
    c.moveTo(this.sx(first.x), this.sy(first.y));
    for (let i = 1; i < pts.length; i++) c.lineTo(this.sx(pts[i][0]), this.sy(pts[i][1]));
    // glow
    c.save();
    c.shadowColor = COLORS.path;
    c.shadowBlur = 14;
    c.strokeStyle = "rgba(34,211,238,0.35)";
    c.lineWidth = 7;
    c.stroke();
    c.restore();
    // core line + moving dashes (direction of travel)
    c.strokeStyle = COLORS.path;
    c.lineWidth = 3;
    c.stroke();
    c.save();
    c.setLineDash([2, 14]);
    c.lineDashOffset = -t / 40;
    c.strokeStyle = "rgba(255,255,255,0.9)";
    c.lineWidth = 3;
    c.stroke();
    c.restore();
  }

  private drawObstacles() {
    const c = this.ctx;
    const r = Math.max(2.5, Math.min(4.5, 0.05 * this.scale));
    c.save();
    c.fillStyle = COLORS.obstacle;
    c.shadowColor = COLORS.obstacle;
    c.shadowBlur = 8;
    for (const [x, y] of this.obstacles) {
      c.beginPath();
      c.arc(this.sx(x), this.sy(y), r, 0, Math.PI * 2);
      c.fill();
    }
    c.restore();
  }

  private drawPlaces(c: CanvasRenderingContext2D) {
    c.font = `600 11px ${MONO}`;
    c.textAlign = "center";
    c.textBaseline = "middle";
    for (const p of this.places) {
      const x = this.sx(p.x);
      const y = this.sy(p.y);
      const isHome = p.name.toLowerCase() === "home";
      const isDest = this.destination === p.name;
      const color = isDest ? COLORS.dest : isHome ? COLORS.home : COLORS.pin;
      const s = isDest ? 1.2 : 1;
      drawPin(c, x, y, color, s);
      // label in a small dark pill
      const text = p.name.toUpperCase();
      const tw = c.measureText(text).width + 14;
      const ly = y - 34 * s;
      c.fillStyle = "rgba(5,8,13,0.85)";
      c.strokeStyle = color;
      c.lineWidth = 1;
      roundRect(c, x - tw / 2, ly - 9, tw, 18, 5);
      c.fill();
      c.globalAlpha = 0.7;
      c.stroke();
      c.globalAlpha = 1;
      c.fillStyle = isDest ? COLORS.dest : COLORS.label;
      c.fillText(text, x, ly + 0.5);
    }
  }

  private drawRobot(t: number) {
    const p = this.shown;
    if (!p) return;
    const c = this.ctx;
    const x = this.sx(p.x);
    const y = this.sy(p.y);
    const a = -p.theta; // screen y is flipped
    const r = Math.max(9, ROBOT_RADIUS_M * this.scale);

    // radar-style sensor cone
    const g = c.createRadialGradient(x, y, r * 0.5, x, y, r * 5);
    g.addColorStop(0, "rgba(34,211,238,0.38)");
    g.addColorStop(1, "rgba(34,211,238,0)");
    c.fillStyle = g;
    c.beginPath();
    c.moveTo(x, y);
    c.arc(x, y, r * 5, a - 0.55, a + 0.55);
    c.closePath();
    c.fill();

    // expanding ping ring
    const ping = (t % 1800) / 1800;
    c.strokeStyle = `rgba(34,211,238,${0.5 * (1 - ping)})`;
    c.lineWidth = 1.5;
    c.beginPath();
    c.arc(x, y, r * (1.2 + ping * 2.2), 0, Math.PI * 2);
    c.stroke();

    // body
    c.save();
    c.shadowColor = COLORS.robot;
    c.shadowBlur = 16;
    c.fillStyle = "#06222a";
    c.beginPath();
    c.arc(x, y, r + 2, 0, Math.PI * 2);
    c.fill();
    c.restore();
    c.strokeStyle = COLORS.robot;
    c.lineWidth = 2;
    c.beginPath();
    c.arc(x, y, r + 2, 0, Math.PI * 2);
    c.stroke();

    // arrow
    c.save();
    c.translate(x, y);
    c.rotate(a);
    c.fillStyle = COLORS.robot;
    c.beginPath();
    c.moveTo(r * 0.75, 0);
    c.lineTo(-r * 0.5, r * 0.55);
    c.lineTo(-r * 0.2, 0);
    c.lineTo(-r * 0.5, -r * 0.55);
    c.closePath();
    c.fill();
    c.restore();
  }

  private drawScaleBar(c: CanvasRenderingContext2D) {
    const target = 90 / this.scale;
    const nice = [0.5, 1, 2, 5, 10, 20].find((n) => n >= target) ?? 20;
    const px = nice * this.scale;
    const x = 14;
    const y = 26; // top-left, clear of the legend
    c.strokeStyle = COLORS.muted;
    c.lineWidth = 1.5;
    c.beginPath();
    c.moveTo(x, y - 5);
    c.lineTo(x, y);
    c.lineTo(x + px, y);
    c.lineTo(x + px, y - 5);
    c.stroke();
    c.fillStyle = COLORS.muted;
    c.font = `10px ${MONO}`;
    c.textAlign = "left";
    c.textBaseline = "bottom";
    c.fillText(`${nice} M`, x + 5, y - 4);
  }
}

function roundRect(c: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number) {
  c.beginPath();
  c.moveTo(x + r, y);
  c.arcTo(x + w, y, x + w, y + h, r);
  c.arcTo(x + w, y + h, x, y + h, r);
  c.arcTo(x, y + h, x, y, r);
  c.arcTo(x, y, x + w, y, r);
  c.closePath();
}

/** Location marker: glowing diamond on a short stem. */
function drawPin(c: CanvasRenderingContext2D, x: number, y: number, color: string, s: number) {
  c.save();
  c.translate(x, y);
  c.scale(s, s);
  c.strokeStyle = color;
  c.globalAlpha = 0.6;
  c.lineWidth = 1.5;
  c.beginPath();
  c.moveTo(0, 0);
  c.lineTo(0, -14);
  c.stroke();
  c.globalAlpha = 1;
  c.beginPath();
  c.ellipse(0, 0, 5, 2, 0, 0, Math.PI * 2);
  c.fillStyle = color;
  c.globalAlpha = 0.35;
  c.fill();
  c.globalAlpha = 1;
  c.shadowColor = color;
  c.shadowBlur = 12;
  c.fillStyle = color;
  c.beginPath();
  c.moveTo(0, -24);
  c.lineTo(6, -18);
  c.lineTo(0, -12);
  c.lineTo(-6, -18);
  c.closePath();
  c.fill();
  c.shadowBlur = 0;
  c.fillStyle = "#05080d";
  c.beginPath();
  c.arc(0, -18, 2, 0, Math.PI * 2);
  c.fill();
  c.restore();
}

async function decodeGrid(b64: string): Promise<Int8Array> {
  const bin = Uint8Array.from(atob(b64), (ch) => ch.charCodeAt(0));
  const stream = new Blob([bin]).stream().pipeThrough(new DecompressionStream("deflate"));
  const buf = await new Response(stream).arrayBuffer();
  return new Int8Array(buf);
}

const clamp = (v: number, a: number, b: number) => Math.max(a, Math.min(b, v));
const angleDiff = (a: number, b: number) => Math.atan2(Math.sin(a - b), Math.cos(a - b));
