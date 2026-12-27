/**
 * Minimal WHEP client (WebRTC playback), compatible with MediaMTX and the mock robot.
 * Waits for ICE gathering instead of trickling — simpler, and on a LAN it takes ~50 ms.
 */
export class WhepClient {
  private pc: RTCPeerConnection | null = null;
  private resource: string | null = null;

  constructor(private url: string) {}

  async connect(onTrack: (s: MediaStream) => void, onState: (s: RTCPeerConnectionState) => void) {
    const pc = new RTCPeerConnection({ bundlePolicy: "max-bundle" });
    this.pc = pc;
    pc.addTransceiver("video", { direction: "recvonly" });
    pc.ontrack = (e) => onTrack(e.streams[0] ?? new MediaStream([e.track]));
    pc.onconnectionstatechange = () => onState(pc.connectionState);

    await pc.setLocalDescription(await pc.createOffer());
    await waitForIce(pc, 2000);

    const res = await fetch(this.url, {
      method: "POST",
      headers: { "Content-Type": "application/sdp" },
      body: pc.localDescription!.sdp,
    });
    if (res.status !== 201 && res.status !== 200) throw new Error(`WHEP ${res.status}`);
    const loc = res.headers.get("Location");
    if (loc) this.resource = new URL(loc, this.url).toString();
    await pc.setRemoteDescription({ type: "answer", sdp: await res.text() });
  }

  /** Frames decoded so far (from WebRTC stats). Works even when the page is hidden. */
  async framesDecoded(): Promise<number | null> {
    if (!this.pc) return null;
    const stats = await this.pc.getStats();
    let n: number | null = null;
    stats.forEach((s) => {
      if (s.type === "inbound-rtp" && s.kind === "video") n = s.framesDecoded ?? 0;
    });
    return n;
  }

  close() {
    if (this.resource) fetch(this.resource, { method: "DELETE" }).catch(() => {});
    this.resource = null;
    this.pc?.close();
    this.pc = null;
  }
}

function waitForIce(pc: RTCPeerConnection, timeoutMs: number) {
  if (pc.iceGatheringState === "complete") return Promise.resolve();
  return new Promise<void>((resolve) => {
    const t = setTimeout(resolve, timeoutMs);
    pc.addEventListener("icegatheringstatechange", () => {
      if (pc.iceGatheringState === "complete") {
        clearTimeout(t);
        resolve();
      }
    });
  });
}
