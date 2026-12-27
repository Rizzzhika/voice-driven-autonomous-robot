"""AprilTag detection and pose maths, free of ROS (unit-testable)."""

from __future__ import annotations

import math

import cv2
import numpy as np

FAMILIES = {
    "16h5": "DICT_APRILTAG_16h5",
    "25h9": "DICT_APRILTAG_25h9",
    "36h10": "DICT_APRILTAG_36h10",
    "36h11": "DICT_APRILTAG_36h11",
}


class TagDetector:
    """Thin wrapper over cv2.aruco that works with OpenCV 4.5 (Pi) and 4.7+ / 5.x."""

    def __init__(self, family: str, quad_decimate: float):
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILIES[family]))
        params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create") \
            else cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        params.aprilTagQuadDecimate = float(quad_decimate)
        params.minMarkerPerimeterRate = 0.02          # allow small (far) tags
        params.errorCorrectionRate = 0.0              # exact codes only — no false IDs
        if hasattr(cv2.aruco, "ArucoDetector"):
            det = cv2.aruco.ArucoDetector(dictionary, params)
            self.detect = lambda img: det.detectMarkers(img)[:2]
        else:
            self.detect = lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)[:2]


def corner_object_points(tag_size: float) -> np.ndarray:
    """Tag corners in the tag frame (x right, y up, z out of the tag toward the viewer),
    in OpenCV's corner order: top-left, top-right, bottom-right, bottom-left."""
    s = tag_size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)


def measure(px: np.ndarray, obj_pts: np.ndarray, K: np.ndarray, D: np.ndarray):
    """Pose of the tag in the camera optical frame. Returns (tvec[3], R[3x3]) or None."""
    ok, rvec, tvec = cv2.solvePnP(obj_pts, px.astype(np.float64), K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return tvec.flatten(), R


def rot_to_quat(R: np.ndarray):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s
