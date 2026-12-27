"""WebRTC WHEP endpoint that imitates MediaMTX (POST /cam/whep), using aiortc.

The dashboard's camera code is the same for the mock and the real robot; only the
host changes. Video comes from a synthetic test pattern, or a webcam with --webcam.
"""

from __future__ import annotations

import asyncio
import math
import time
import uuid

import numpy as np
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription, VideoStreamTrack
from av import VideoFrame
from fastapi import FastAPI, Request, Response
from fastapi.middleware.cors import CORSMiddleware
from PIL import Image, ImageDraw, ImageFont

W, H = 640, 480


class SyntheticCamera(VideoStreamTrack):
    """A moving 'corridor' view with a clock, so frame drops and latency are visible."""

    def __init__(self, status_fn):
        super().__init__()
        self.status_fn = status_fn
        yy, xx = np.mgrid[0:H, 0:W]
        self.base = np.stack([60 + yy * 0.15, 70 + yy * 0.18, 85 + xx * 0.05], axis=-1).astype(np.uint8)
        try:
            self.font = ImageFont.truetype("DejaVuSans-Bold.ttf", 22)
            self.small = ImageFont.truetype("DejaVuSans.ttf", 16)
        except OSError:
            self.font = self.small = ImageFont.load_default()

    async def recv(self):
        pts, time_base = await self.next_timestamp()
        t = time.time()
        img = Image.fromarray(self.base.copy())
        d = ImageDraw.Draw(img)
        # floor lines that move, like driving forward
        for k in range(8):
            y = H // 2 + int(((k + (t * 0.8) % 1) / 8) ** 2 * H / 2)
            d.line([(0, y), (W, y)], fill=(95, 105, 120), width=1)
        d.line([(W // 2, H // 2), (40, H)], fill=(120, 130, 145), width=2)
        d.line([(W // 2, H // 2), (W - 40, H)], fill=(120, 130, 145), width=2)
        # a "table" with an AprilTag-like square that drifts
        cx = W // 2 + int(120 * math.sin(t * 0.4))
        d.rectangle([cx - 90, 250, cx + 90, 300], fill=(150, 120, 90))
        d.rectangle([cx - 28, 180, cx + 28, 236], fill=(255, 255, 255))
        d.rectangle([cx - 22, 186, cx + 22, 230], fill=(0, 0, 0))
        for i in range(4):
            for j in range(4):
                if (i * 7 + j * 3) % 3 == 0:
                    d.rectangle([cx - 16 + i * 8, 192 + j * 8, cx - 9 + i * 8, 199 + j * 8], fill=(255, 255, 255))
        d.text((16, 14), "MOCK CAMERA", font=self.font, fill=(255, 255, 255))
        d.text((16, 42), time.strftime("%H:%M:%S") + f".{int((t % 1) * 10)}", font=self.small, fill=(220, 230, 240))
        d.text((16, H - 30), self.status_fn(), font=self.small, fill=(220, 230, 240))
        frame = VideoFrame.from_ndarray(np.asarray(img), format="rgb24")
        frame.pts, frame.time_base = pts, time_base
        return frame


def create_camera_app(status_fn, webcam: str | None = None) -> FastAPI:
    app = FastAPI(title="mock camera (WHEP)")
    app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"],
                       expose_headers=["Location"])
    pcs: dict[str, RTCPeerConnection] = {}

    source = None
    if webcam:
        from aiortc.contrib.media import MediaPlayer, MediaRelay
        player = MediaPlayer(webcam, format="v4l2", options={"video_size": f"{W}x{H}", "framerate": "30"})
        relay = MediaRelay()
        source = lambda: relay.subscribe(player.video)  # noqa: E731
    else:
        source = lambda: SyntheticCamera(status_fn)  # noqa: E731

    @app.post("/cam/whep")
    async def whep(request: Request):
        offer = RTCSessionDescription(sdp=(await request.body()).decode(), type="offer")
        pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))  # LAN only: no STUN lookups
        sid = uuid.uuid4().hex
        pcs[sid] = pc

        @pc.on("connectionstatechange")
        async def _state():
            if pc.connectionState in ("failed", "closed"):
                await pc.close()
                pcs.pop(sid, None)

        await pc.setRemoteDescription(offer)
        for t in pc.getTransceivers():
            if t.kind == "video":
                t.direction = "sendonly"
                pc.addTrack(source())
                break
        await pc.setLocalDescription(await pc.createAnswer())
        return Response(pc.localDescription.sdp, status_code=201, media_type="application/sdp",
                        headers={"Location": f"/cam/whep/{sid}"})

    @app.delete("/cam/whep/{sid}")
    async def whep_delete(sid: str):
        pc = pcs.pop(sid, None)
        if pc:
            await pc.close()
        return Response(status_code=200)

    @app.on_event("shutdown")
    async def _close():
        await asyncio.gather(*(pc.close() for pc in pcs.values()))

    return app
