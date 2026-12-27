"""robot_mock's world model (no ROS needed)."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "robot_ws", "src", "robot_mock"))
from robot_mock.world import default_world, empty_world, tag_quat  # noqa: E402

PDF_IDS = {0: "PLC1", 1: "PLC2", 2: "PLC3", 3: "PID1", 4: "PID2", 5: "PID3", 6: "Cobot",
           7: "Station1", 8: "Station2", 9: "Station3", 10: "Station4", 11: "Home"}


def test_world_tags_match_the_printed_sheet_and_places_yaml():
    import yaml
    w = default_world()
    assert {t.id: t.name for t in w.tags} == PDF_IDS
    cfg = os.path.join(os.path.dirname(__file__), "..", "robot_ws", "src", "robot_bringup", "config", "places.yaml")
    with open(cfg) as f:
        assert {int(k): v for k, v in yaml.safe_load(f)["tags"].items()} == PDF_IDS


def test_ray_cast_hits_walls_at_the_right_distance():
    w = default_world()
    r = w.cast(0.0, 0.0, np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]), 12.0)
    # +x: the 0.3 m box at (1.5, -0.9) is off-axis, the cobot box (3.6, 0) face is at x = 3.4
    assert abs(r[0] - 3.4) < 1e-6
    assert abs(r[1] - 2.0) < 1e-6 and abs(r[2] - 1.0) < 1e-6 and abs(r[3] - 2.0) < 1e-6
    assert np.isinf(empty_world().cast(0, 0, np.array([0.0]), 5.0)[0])


def test_tag_visibility_respects_fov_range_and_facing():
    w = default_world()
    seen = {t.name for t, *_ in w.visible_tags(-0.2, 0.0, math.pi, math.radians(53.5), 1.5)}
    assert seen == {"Home"}                                   # facing the west wall, 0.8 m away
    assert not list(w.visible_tags(-0.2, 0.0, 0.0, math.radians(53.5), 1.5))   # facing away
    assert not list(w.visible_tags(-0.2, 0.0, math.pi, math.radians(53.5), 0.5))  # too far
    seen = {t.name for t, *_ in w.visible_tags(0.5, 1.0, math.pi / 2, math.radians(53.5), 1.5)}
    assert "PLC1" in seen


def test_tag_quaternion_gives_place_registry_the_tag_normal():
    for nx, ny in [(1, 0), (-1, 0), (0, 1), (0, -1), (math.sqrt(0.5), math.sqrt(0.5))]:
        x, y, z, w = tag_quat(nx, ny)
        assert abs(x * x + y * y + z * z + w * w - 1) < 1e-9
        # place_registry.place_from_tag(): the tag's z axis in the map frame
        zx = 2 * (x * z + w * y)
        zy = 2 * (y * z - w * x)
        assert abs(zx - nx) < 1e-9 and abs(zy - ny) < 1e-9, (nx, ny, zx, zy)
