"""Turns AprilTag detections + camera status into the `vision` part of the dashboard state.

Shared by the ROS gateway and the mock robot (no ROS imports).
"""

from __future__ import annotations

DETECTION_MAX_AGE_S = 0.6   # older detections are not drawn on the video
CAMERA_STATUS_MAX_AGE_S = 3.0


def vision_summary(detections: dict | None, det_age: float, tag_names: dict,
                   camera: dict | None, camera_age: float) -> dict:
    """
    detections  last /apriltag/detections message (dict) or None
    tag_names   {"2": "Table 2", ...} from the place registry
    camera      last /camera/status message (dict) or None
    Returns {"camera": {...}|None, "tags": [{id, name, corners, distance}], "detect_ms"}.
    Corners are normalised to 0..1 of the image so the dashboard can draw them over the
    video at any size.
    """
    tags = []
    detect_ms = None
    if detections and det_age < DETECTION_MAX_AGE_S:
        w = float(detections.get("width") or 1)
        h = float(detections.get("height") or 1)
        detect_ms = detections.get("processing_ms")
        for t in detections.get("tags", []):
            tags.append({
                "id": t["id"],
                "name": tag_names.get(str(t["id"])),
                "corners": [[round(x / w, 4), round(y / h, 4)] for x, y in t["corners"]],
                "distance": t.get("distance"),
            })
    return {
        "camera": camera if camera and camera_age < CAMERA_STATUS_MAX_AGE_S else None,
        "tags": tags,
        "detect_ms": detect_ms,
    }
