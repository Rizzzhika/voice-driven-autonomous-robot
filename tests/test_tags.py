"""AprilTag detection + pose: render a tag at a known pose, detect it, check the measurement."""

import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot_ws", "src", "robot_vision"))
from robot_vision.tags import TagDetector, corner_object_points, measure  # noqa: E402

W, H = 640, 480
K = np.array([[520.0, 0, 320], [0, 520.0, 240], [0, 0, 1]])
D = np.zeros(5)
TAG_SIZE = 0.15


def marker(tag_id: int, px: int = 240) -> np.ndarray:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, tag_id, px)
    return cv2.aruco.drawMarker(d, tag_id, px)


def render(tag_id: int, tvec, yaw_deg: float = 0.0) -> np.ndarray:
    """Camera image (grey) of a tag at tvec (camera optical frame), turned yaw_deg about its vertical axis."""
    a = np.radians(yaw_deg)
    # tag facing the camera: tag z points to -z of the camera, then yaw about the camera's y axis
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]) @ np.diag([1, -1, -1])
    rvec, _ = cv2.Rodrigues(R)
    img_pts, _ = cv2.projectPoints(corner_object_points(TAG_SIZE), rvec, np.array(tvec, float), K, D)
    m = marker(tag_id)
    s = m.shape[0] - 1
    src = np.float32([[0, 0], [s, 0], [s, s], [0, s]])
    Hm = cv2.getPerspectiveTransform(src, img_pts.reshape(4, 2).astype(np.float32))
    scene = np.full((H, W), 255, np.uint8)
    warped = cv2.warpPerspective(m, Hm, (W, H), borderValue=255)
    mask = cv2.warpPerspective(np.full_like(m, 255), Hm, (W, H)) > 0
    scene[mask] = warped[mask]
    return cv2.GaussianBlur(scene, (3, 3), 0)


@pytest.mark.parametrize("tvec,yaw", [((0.0, 0.0, 1.0), 0), ((0.3, -0.1, 1.8), 25), ((-0.4, 0.05, 2.5), -15)])
def test_detects_id_and_distance(tvec, yaw):
    det = TagDetector("36h11", 1.0)
    corners, ids = det.detect(render(2, tvec, yaw))
    assert ids is not None and list(ids.flatten()) == [2]
    t, R = measure(corners[0].reshape(4, 2), corner_object_points(TAG_SIZE), K, D)
    true_dist = float(np.linalg.norm(tvec))
    assert abs(np.linalg.norm(t) - true_dist) / true_dist < 0.03      # within 3 %
    assert np.allclose(t, tvec, atol=0.05 * true_dist)
    assert R[2, 2] < -0.8                                               # tag faces the camera


def test_no_false_detection_on_blank_image():
    det = TagDetector("36h11", 1.0)
    _, ids = det.detect(np.full((H, W), 200, np.uint8))
    assert ids is None or len(ids) == 0
