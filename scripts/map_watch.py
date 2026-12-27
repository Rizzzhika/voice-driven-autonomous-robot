#!/usr/bin/env python3
"""Live mapping-quality monitor (run on the Pi while mapping). One line every 5 s:

    python3 ~/dashboard_robotics/scripts/map_watch.py [minutes]

  fit    % of LiDAR hits (within 4 m) that land on an occupied map cell (+-1 cell).
         >= 60 % good; 40-60 % drifting; < 40 % the scan doesn't match the map (smearing).
  map    map size and known cells (grows while exploring)
  pose   robot position in the map; places found; E-stop; Pi under-voltage flag
"""
import json
import math
import subprocess
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 15
    rclpy.init()
    n = rclpy.create_node("map_watch")
    d = {}
    n.create_subscription(OccupancyGrid, "/map", lambda m: d.__setitem__("map", m), LATCHED)
    n.create_subscription(LaserScan, "/scan", lambda m: d.__setitem__("scan", m), qos_profile_sensor_data)
    n.create_subscription(String, "/places", lambda m: d.__setitem__("places", json.loads(m.data)), LATCHED)
    n.create_subscription(String, "/safety/state", lambda m: d.__setitem__("safety", json.loads(m.data)), 10)
    tf = Buffer()
    TransformListener(tf, n)
    end = time.time() + minutes * 60
    nxt = time.time() + 5
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() < nxt:
            continue
        nxt = time.time() + 5
        m, s = d.get("map"), d.get("scan")
        line = time.strftime("%H:%M:%S")
        fit = None
        if m is not None and s is not None:
            try:
                t = tf.lookup_transform("map", s.header.frame_id, rclpy.time.Time())
                tr = t.transform
                r = np.asarray(s.ranges, dtype=np.float32)
                a = s.angle_min + np.arange(len(r)) * s.angle_increment
                ok = np.isfinite(r) & (r > s.range_min) & (r < 4.0)
                r, a = r[ok], a[ok]
                ya = yaw(tr.rotation)
                xs = tr.translation.x + r * np.cos(a + ya)
                ys = tr.translation.y + r * np.sin(a + ya)
                res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
                grid = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
                occ = grid > 50
                # dilate by one cell
                occ2 = occ.copy()
                occ2[1:, :] |= occ[:-1, :]; occ2[:-1, :] |= occ[1:, :]
                occ2[:, 1:] |= occ[:, :-1]; occ2[:, :-1] |= occ[:, 1:]
                cx = ((xs - ox) / res).astype(int)
                cy = ((ys - oy) / res).astype(int)
                inside = (cx >= 0) & (cy >= 0) & (cx < m.info.width) & (cy < m.info.height)
                if inside.sum() > 50:
                    fit = 100.0 * occ2[cy[inside], cx[inside]].mean()
                rp = tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
                line += f"  pose ({rp.translation.x:+5.2f},{rp.translation.y:+5.2f}, {math.degrees(yaw(rp.rotation)):+4.0f} deg)"
            except Exception as e:
                line += f"  (tf: {type(e).__name__})"
        if fit is not None:
            tag = "GOOD" if fit >= 60 else ("DRIFTING" if fit >= 40 else "SMEARING")
            line += f"  fit {fit:4.0f}% {tag}"
        if m is not None:
            known = int(np.count_nonzero(np.asarray(m.data) >= 0))
            line += f"  map {m.info.width * m.info.resolution:.1f}x{m.info.height * m.info.resolution:.1f} m, {known} cells"
        pl = d.get("places", {}).get("places", [])
        line += f"  places {len(pl)} [{','.join(p['name'] for p in pl)}]"
        sf = d.get("safety", {})
        if sf.get("active"):
            line += f"  E-STOP({sf.get('source')})"
        try:
            th = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2).stdout.strip()
            if not th.endswith("=0x0"):
                line += f"  POWER {th}"
        except Exception:
            pass
        print(line, flush=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
