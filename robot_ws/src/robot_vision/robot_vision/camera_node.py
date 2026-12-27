"""camera_node — the ONE camera capture pipeline on the robot.

A single GStreamer pipeline opens the camera once and splits it:

    camera ─► convert/scale ─► tee ─┬─► H.264 encoder ─► RTSP ─► MediaMTX ─► WebRTC ─► dashboard
                                    └─► 10 fps grayscale ─► appsink ─► /camera/image_raw
                                                                        /camera/camera_info
                                                                        (AprilTag detector)

On the Raspberry Pi 4 the encoder is the hardware one (v4l2h264enc), so video costs
almost no CPU; only the 10 fps detection frames go through Python.

Sources (param `source`):
    picam      Raspberry Pi Camera Module (this project: OV5647 = Camera Module v1).
               `picam_backend` picks how it is read:
                 auto      libcamera if libcamerasrc is installed, otherwise legacy
                 libcamera libcamerasrc (needs Raspberry Pi's libcamera)
                 legacy    the legacy camera driver bcm2835-v4l2 (/dev/video0) —
                           simplest on Ubuntu 22.04: `start_x=1` in config.txt
    v4l2       USB webcam (or any /dev/videoN)
    libcamera  same as picam with picam_backend:=libcamera
    test       moving test pattern, no camera needed
    image      a still image file (param `image_path`), e.g. a printed tag for testing

Publishes
    /camera/image_raw    sensor_msgs/Image (mono8, or bgr8 with publish_color:=true)
    /camera/camera_info  sensor_msgs/CameraInfo (from the calibration file)
    /camera/status       std_msgs/String JSON, 1 Hz: streaming, fps, errors
Services
    /camera/set_camera_info  sensor_msgs/SetCameraInfo — lets the ROS camera_calibration
                             tool save its result straight to `calibration_file`

If the pipeline fails (camera unplugged, MediaMTX not running yet) it is rebuilt
every `retry_s` seconds.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs.srv import SetCameraInfo
from std_msgs.msg import String

GLib = Gst = None  # loaded in load_gstreamer()


def load_gstreamer():
    """Import and initialise GStreamer. Must run AFTER the rclpy Node is created:
    initialising GStreamer first makes rclpy's Node() abort on ROS 2 Humble."""
    global GLib, Gst
    if Gst is None:
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import GLib as _GLib, Gst as _Gst

        _Gst.init(None)
        GLib, Gst = _GLib, _Gst


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        load_gstreamer()
        p = self.declare_parameter
        self.source = p("source", "picam").value
        self.picam_backend = p("picam_backend", "auto").value     # auto | libcamera | legacy
        self.device = p("device", "/dev/video0").value
        self.input_format = p("input_format", "auto").value      # auto | mjpeg | yuyv (v4l2 only)
        self.image_path = p("image_path", "").value
        self.width = int(p("width", 640).value)
        self.height = int(p("height", 480).value)
        self.fps = int(p("fps", 30).value)
        self.encoder = p("encoder", "v4l2h264enc").value          # v4l2h264enc | x264enc | none
        self.bitrate = int(p("bitrate_kbps", 2000).value)
        self.stream_url = p("stream_url", "rtsp://127.0.0.1:8554/cam").value
        self.stream_sink = p("stream_sink", "").value              # full GStreamer sink override (testing)
        self.detect_fps = int(p("detect_fps", 10).value)
        self.publish_color = bool(p("publish_color", False).value)
        self.frame_id = p("frame_id", "camera_optical_frame").value
        self.calib_file = os.path.expanduser(p("calibration_file", "~/.ros/camera_info/robot_camera.yaml").value)
        self.hfov_deg = float(p("fallback_hfov_deg", 53.5).value)  # OV5647; used only without calibration
        self.retry_s = float(p("retry_s", 3.0).value)

        self.image_pub = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, "/camera/status", 10)
        self.create_service(SetCameraInfo, "/camera/set_camera_info", self.on_set_camera_info)

        self.camera_info = self.load_calibration()
        self.pipeline: Gst.Pipeline | None = None
        self.streaming = False
        self.last_error: str | None = None
        self.frames = 0
        self.last_frame_t = 0.0
        self.fps_measured = 0.0
        self._fps_t = time.monotonic()
        self._fps_n = 0
        self._restart_at: float | None = None
        self.started_t = time.monotonic()
        self.lock = threading.Lock()

        self.loop = GLib.MainLoop()
        threading.Thread(target=self.loop.run, daemon=True).start()
        self.start_pipeline()
        self.create_timer(1.0, self.housekeeping)

    # ------------------------------------------------------------------ pipeline
    def source_desc(self) -> str:
        w, h, f = self.width, self.height, self.fps
        if self.source == "picam":
            if self.picam_backend == "libcamera" or (
                self.picam_backend == "auto" and Gst.ElementFactory.find("libcamerasrc")
            ):
                return f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={f}/1"
            # legacy driver (bcm2835-v4l2): ask for I420, the encoder's own format. Left to choose,
            # GStreamer picks YUY2, and converting that for the H.264 branch holds the driver's few
            # capture buffers: the stream stalls after ~4 frames once rtspclientsink is attached.
            return (f"v4l2src device={self.device} io-mode=2 "
                    f"! video/x-raw,format=I420,width={w},height={h},framerate={f}/1")
        if self.source == "v4l2":
            src = f"v4l2src device={self.device} io-mode=2"
            if self.input_format == "mjpeg":
                return f"{src} ! image/jpeg,width={w},height={h},framerate={f}/1 ! jpegdec"
            if self.input_format == "yuyv":
                return f"{src} ! video/x-raw,format=YUY2,width={w},height={h},framerate={f}/1"
            return f"{src} ! video/x-raw,width={w},height={h}"
        if self.source == "libcamera":
            return f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={f}/1"
        if self.source == "test":
            return f"videotestsrc is-live=true pattern=ball ! video/x-raw,width={w},height={h},framerate={f}/1"
        if self.source == "image":
            return (f"filesrc location={self.image_path} ! decodebin ! videoconvert ! videoscale "
                    f"! imagefreeze is-live=true ! video/x-raw,framerate={f}/1")
        raise ValueError(f"unknown source '{self.source}'")

    def source_label(self) -> str:
        if self.source != "picam":
            return self.source
        return "picam (libcamera)" if "libcamerasrc" in self.source_desc() else "picam (legacy v4l2)"

    def encode_desc(self) -> str | None:
        f, kbps = self.fps, self.bitrate
        if self.encoder == "none":
            return None
        if self.encoder == "x264enc":
            enc = (f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={kbps} key-int-max={f} "
                   f"! video/x-h264,profile=baseline")
        else:  # Raspberry Pi 4 hardware encoder (bcm2835-codec, /dev/video11)
            enc = (f'v4l2h264enc extra-controls="controls,video_bitrate={kbps * 1000},'
                   f'h264_i_frame_period={f},repeat_sequence_header=1" '
                   f"! video/x-h264,level=(string)4,profile=(string)baseline")
        sink = self.stream_sink or (f"h264parse config-interval=-1 "
                                    f"! rtspclientsink location={self.stream_url} protocols=tcp latency=0")
        return (f"t. ! queue max-size-buffers=2 leaky=downstream ! videoconvert ! video/x-raw,format=I420 "
                f"! {enc} ! {sink}")

    def pipeline_desc(self) -> str:
        w, h = self.width, self.height
        fmt = "BGR" if self.publish_color else "GRAY8"
        parts = [
            f"{self.source_desc()} ! videoconvert ! videoscale ! video/x-raw,width={w},height={h} ! tee name=t",
            (f"t. ! queue max-size-buffers=1 leaky=downstream ! videorate drop-only=true "
             f"! video/x-raw,framerate={self.detect_fps}/1 ! videoconvert ! video/x-raw,format={fmt} "
             f"! appsink name=frames emit-signals=true max-buffers=1 drop=true sync=false"),
        ]
        enc = self.encode_desc()
        if enc:
            parts.append(enc)
        return "  ".join(parts)

    def start_pipeline(self):
        self.stop_pipeline()
        desc = self.pipeline_desc()
        self.get_logger().info(f"starting camera pipeline:\n  {desc}")
        try:
            pipe = Gst.parse_launch(desc)
        except GLib.Error as exc:
            self.fail(f"pipeline could not be built: {exc.message}")
            return
        pipe.get_by_name("frames").connect("new-sample", self.on_sample)
        bus = pipe.get_bus()
        bus.add_signal_watch()
        bus.connect("message::error", self.on_bus_error)
        bus.connect("message::eos", lambda *_: self.fail("end of stream"))
        with self.lock:
            self.pipeline = pipe
        if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            msg = "camera pipeline refused to start (camera busy or missing?)"
            if self.source == "picam" and not os.path.exists(self.device) and "libcamerasrc" not in self.source_desc():
                msg = (f"{self.device} does not exist — the Pi camera's legacy driver isn't loaded. "
                       f"Check the ribbon cable and run scripts/setup_pi.sh (start_x=1, bcm2835-v4l2), then reboot")
            self.fail(msg)
            return
        self.streaming = True
        self.started_t = time.monotonic()
        self.last_error = None

    def stop_pipeline(self):
        with self.lock:
            pipe, self.pipeline = self.pipeline, None
        if pipe is not None:
            pipe.set_state(Gst.State.NULL)
        self.streaming = False

    def fail(self, msg: str):
        self.get_logger().error(f"camera: {msg} — retrying in {self.retry_s:.0f} s")
        self.last_error = msg
        self.streaming = False
        self._restart_at = time.monotonic() + self.retry_s

    def on_bus_error(self, _bus, message):
        err, debug = message.parse_error()
        hint = ""
        src = message.src.get_name()
        if self.source == "picam" and src.startswith("v4l2src"):
            hint = (f" — is the Pi camera connected and the legacy driver enabled (start_x=1, "
                    f"bcm2835-v4l2 loaded, {self.device} present)? Run scripts/setup_pi.sh")
        elif src.startswith("libcamerasrc"):
            hint = " — is the Pi camera connected? Try picam_backend:=legacy"
        self.fail(f"{err.message} ({src}){hint}")
        self.get_logger().debug(str(debug))

    # ------------------------------------------------------------------ frames
    def on_sample(self, sink):
        sample = sink.emit("pull-sample")
        if sample is None:
            return Gst.FlowReturn.OK
        caps = sample.get_caps().get_structure(0)
        w, h = caps.get_value("width"), caps.get_value("height")
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.OK
        try:
            channels = 3 if self.publish_color else 1
            row = len(info.data) // h            # GStreamer may pad rows to 4 bytes
            frame = np.frombuffer(info.data, dtype=np.uint8).reshape(h, row)[:, : w * channels]
            data = frame.tobytes()
        finally:
            buf.unmap(info)

        stamp = self.get_clock().now().to_msg()
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = h, w
        msg.encoding = "bgr8" if self.publish_color else "mono8"
        msg.step = w * (3 if self.publish_color else 1)
        msg.data = data
        self.image_pub.publish(msg)

        info_msg = self.camera_info_for(w, h)
        info_msg.header.stamp = stamp
        self.info_pub.publish(info_msg)

        self.frames += 1
        self._fps_n += 1
        self.last_frame_t = time.monotonic()
        return Gst.FlowReturn.OK

    # ------------------------------------------------------------------ calibration
    def load_calibration(self) -> CameraInfo:
        ci = CameraInfo()
        ci.header.frame_id = self.frame_id
        if os.path.exists(self.calib_file):
            with open(self.calib_file) as f:
                c = yaml.safe_load(f)
            ci.width, ci.height = int(c["image_width"]), int(c["image_height"])
            ci.distortion_model = c.get("distortion_model", "plumb_bob")
            ci.k = [float(v) for v in c["camera_matrix"]["data"]]
            ci.d = [float(v) for v in c["distortion_coefficients"]["data"]]
            ci.r = [float(v) for v in c.get("rectification_matrix", {}).get("data", [1, 0, 0, 0, 1, 0, 0, 0, 1])]
            ci.p = [float(v) for v in c["projection_matrix"]["data"]]
            self.calibrated = True
            self.get_logger().info(f"camera calibration loaded from {self.calib_file}")
        else:
            w, h = self.width, self.height
            fx = (w / 2) / math.tan(math.radians(self.hfov_deg) / 2)
            ci.width, ci.height = w, h
            ci.distortion_model = "plumb_bob"
            ci.k = [fx, 0.0, w / 2, 0.0, fx, h / 2, 0.0, 0.0, 1.0]
            ci.d = [0.0] * 5
            ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            ci.p = [fx, 0.0, w / 2, 0.0, 0.0, fx, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.calibrated = False
            self.get_logger().warn(
                f"no calibration at {self.calib_file}: using an estimate from a {self.hfov_deg}° field of view. "
                "Tag distances will be approximate — calibrate the camera (see SETUP.md).")
        return ci

    def camera_info_for(self, w: int, h: int) -> CameraInfo:
        """Scale the calibration if it was made at a different resolution."""
        ci = self.camera_info
        if (ci.width, ci.height) == (w, h):
            return ci
        sx, sy = w / ci.width, h / ci.height
        out = CameraInfo()
        out.header.frame_id = ci.header.frame_id
        out.width, out.height = w, h
        out.distortion_model, out.d, out.r = ci.distortion_model, ci.d, ci.r
        k = list(ci.k)
        k[0] *= sx; k[2] *= sx; k[4] *= sy; k[5] *= sy  # noqa: E702
        p = list(ci.p)
        p[0] *= sx; p[2] *= sx; p[5] *= sy; p[6] *= sy  # noqa: E702
        out.k, out.p = k, p
        return out

    def on_set_camera_info(self, req, res):
        c = req.camera_info
        data = {
            "image_width": c.width, "image_height": c.height, "camera_name": "robot_camera",
            "camera_matrix": {"rows": 3, "cols": 3, "data": list(c.k)},
            "distortion_model": c.distortion_model,
            "distortion_coefficients": {"rows": 1, "cols": len(c.d), "data": list(c.d)},
            "rectification_matrix": {"rows": 3, "cols": 3, "data": list(c.r)},
            "projection_matrix": {"rows": 3, "cols": 4, "data": list(c.p)},
        }
        try:
            os.makedirs(os.path.dirname(self.calib_file), exist_ok=True)
            with open(self.calib_file, "w") as f:
                yaml.safe_dump(data, f, sort_keys=False)
        except OSError as exc:
            res.success, res.status_message = False, str(exc)
            return res
        self.camera_info = self.load_calibration()
        res.success, res.status_message = True, f"saved to {self.calib_file}"
        return res

    # ------------------------------------------------------------------ status
    def housekeeping(self):
        now = time.monotonic()
        self.fps_measured = self._fps_n / max(1e-3, now - self._fps_t)
        self._fps_n, self._fps_t = 0, now
        if self._restart_at is not None and now >= self._restart_at:
            self._restart_at = None
            self.start_pipeline()
        elif self.streaming and now - max(self.last_frame_t, self.started_t) > max(5.0, self.retry_s):
            self.fail("no frames from the camera")
        status = {
            "streaming": self.streaming and now - self.last_frame_t < 2.0,
            "source": self.source_label(), "encoder": self.encoder,
            "resolution": [self.width, self.height], "detect_fps": round(self.fps_measured, 1),
            "calibrated": self.calibrated, "error": self.last_error,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        self.stop_pipeline()
        self.loop.quit()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # second Ctrl+C during shutdown
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
