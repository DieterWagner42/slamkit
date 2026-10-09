#!/usr/bin/env python3
"""
obstacle_node — Lidar-Scan vom Slamkit holen (getlaserscan, 5 Hz) und als /mower/scan veröffentlichen.

sensor_msgs/LaserScan im Rahmen base_link (x vorn, y links, Winkel gegen den Uhrzeigersinn),
360 Fächer zu 1°, je Fach der kleinste Abstand (inf = nichts). getlaserscan liefert die Winkel
bereits gegen den Uhrzeigersinn relativ zur Blickrichtung (gegen die Karte geprüft: Punkte liegen
ohne Vorzeichenwechsel auf den Wänden; mit Vorzeichenwechsel wären links/rechts vertauscht).
mower_base_node prüft damit jeden Fahrbefehl (obstacle.free_distance). Schläft das Slamkit
(lidar_sleep_node), kommt nichts – dann sperrt ohnehin lidar_ready.

Andocken: die Station selbst ist ein Hindernis (der Roboter fährt vorwärts hinein). Deshalb
/mower/obstacle_enabled = False, solange der Roboter näher als `dock_zone` (1,0 m) am HomeDock des
Slamkit ist oder /mower/docked meldet. Der Pfadfolger kann zusätzlich /mower/obstacle_override
(True = Erkennung aus, z. B. für das Andock-Manöver) senden.
"""

import math
import os
import struct
import sys
import time

import rospy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

sys.path.insert(0, os.path.expanduser("~/slamkit/pathplanner"))
from slamkit import RpcSession, rle_decode  # noqa: E402

BINS = 360


def main():
    rospy.init_node("obstacle")
    host = rospy.get_param("~slamkit_host", "127.0.0.1")
    port = int(rospy.get_param("~slamkit_port", 1445))
    rate_hz = float(rospy.get_param("~rate", 5.0))
    frame = rospy.get_param("~frame_id", "base_link")
    pub = rospy.Publisher("/mower/scan", LaserScan, queue_size=1)
    pub_en = rospy.Publisher("/mower/obstacle_enabled", Bool, queue_size=1, latch=True)
    dock_zone = float(rospy.get_param("~dock_zone", 1.0))
    flags = {"docked": False, "override": False}
    rospy.Subscriber("/mower/docked", Bool, lambda m: flags.__setitem__("docked", m.data))
    rospy.Subscriber("/mower/obstacle_override", Bool, lambda m: flags.__setitem__("override", m.data))
    docks, docks_t, enabled = [], 0.0, None
    rate = rospy.Rate(rate_hz)
    sess = None
    while not rospy.is_shutdown():
        try:
            if sess is None:
                sess = RpcSession(host, port, timeout=2.0)
            s = sess.call("getlaserscan")
            if not isinstance(s, dict) or s.get("code") != 1 or not s.get("laser_points"):
                raise RuntimeError(f"getlaserscan: {str(s)[:80]}")
            if time.time() - docks_t > 30:              # HomeDock(s) gelegentlich neu holen
                d = sess.call("gethomedocks")
                docks = [(x["pose"]["x"], x["pose"]["y"]) for x in d] if isinstance(d, list) else []
                docks_t = time.time()
            near = any(math.hypot(s["x"] - dx, s["y"] - dy) < dock_zone for dx, dy in docks)
            en = not (near or flags["docked"] or flags["override"])
            if en != enabled:
                pub_en.publish(Bool(en))
                rospy.loginfo("Hinderniserkennung " + ("an" if en else "aus (Station)"))
                enabled = en
            raw = rle_decode(s["laser_points"])
            ranges = [math.inf] * BINS
            for o in range(0, len(raw) - 11, 12):
                dist, ang, valid = struct.unpack_from("<ffB", raw, o)
                if not valid or not (0.05 < dist < 40.0):
                    continue
                a = ang                                    # schon gegen den Uhrzeigersinn
                i = int(((a + math.pi) % (2 * math.pi)) / (2 * math.pi) * BINS) % BINS
                ranges[i] = min(ranges[i], dist)
            m = LaserScan()
            m.header.stamp = rospy.Time.now()
            m.header.frame_id = frame
            m.angle_min, m.angle_max = -math.pi, math.pi - 2 * math.pi / BINS
            m.angle_increment = 2 * math.pi / BINS
            m.scan_time = 1.0 / rate_hz
            m.range_min, m.range_max = 0.05, 40.0
            m.ranges = ranges
            pub.publish(m)
        except Exception as e:  # noqa: BLE001 – Slamkit aus/schläft: neu verbinden
            rospy.logwarn_throttle(30, f"Lidar-Scan nicht verfügbar: {e}")
            if sess is not None:
                try:
                    sess.__exit__()
                except OSError:
                    pass
            sess = None
            rospy.sleep(1.0)
            continue
        rate.sleep()


if __name__ == "__main__":
    main()
