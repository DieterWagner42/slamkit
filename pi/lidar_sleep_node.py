#!/usr/bin/env python3
"""
lidar_sleep_node — Lidar schonen: in der Station schläft das Slamkit samt Lidar.

Das Slamkit kann den Lidar (RPLIDAR A4M1 an /dev/rplidar) im Betrieb nicht zuverlässig anhalten
(hibernate wird von seinem eigenen Wachhund sofort rückgängig gemacht). Deshalb:
  schlafen   /mower/docked seit `sleep_after` s (30) → slamware-bridge und slamwared stoppen, dann
             Lidar-Motor über die DTR-Leitung aus (wie rplidar_sdk stopMotor bei den A-Modellen)
  aufwachen  /mower/lidar_wake (z. B. Controller-Taste, Mähstart) oder Roboter verlässt die Station
             → slamware-bridge starten; deren Start startet slamwared neu (Lidar läuft an),
             slamkit-autoload lädt Karte und Position (~40 s)
  bereit     /mower/lidar_ready (latched): True, wenn wach und Karte geladen. mower_base_node fährt
             erst dann los.
Zustand zusätzlich in ~/slamkit/pathplanner/projects/maps/.lidar_state.json (für den Planer).

systemctl braucht root – dafür gibt es eine enge sudo-Regel (pi/install_autostart.sh legt sie an):
    orangepi ALL=(root) NOPASSWD: /bin/systemctl start slamware-bridge, /bin/systemctl stop slamware-bridge,
                                  /bin/systemctl stop slamwared
"""

import fcntl
import json
import os
import struct
import subprocess
import termios
import threading
import time

import rospy
from std_msgs.msg import Bool, String

STATE_FILE = os.path.expanduser("~/slamkit/pathplanner/projects/maps/.lidar_state.json")


def sh(*cmd, timeout=60):
    r = subprocess.run(list(cmd), capture_output=True, text=True, timeout=timeout)
    return r.returncode, (r.stdout + r.stderr).strip()


def active(unit):
    return sh("systemctl", "is-active", unit, timeout=10)[1] == "active"


def lidar_dtr(stop, dev):
    """DTR gesetzt = Motor aus, gelöscht = an. HUPCL aus, damit der Zustand nach dem Schließen bleibt."""
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        a = termios.tcgetattr(fd)
        a[2] &= ~termios.HUPCL
        termios.tcsetattr(fd, termios.TCSANOW, a)
        fcntl.ioctl(fd, termios.TIOCMBIS if stop else termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR))
    finally:
        os.close(fd)


class LidarSleep:
    def __init__(self):
        self.sleep_after = float(rospy.get_param("~sleep_after", 30.0))
        self.lidar_dev = rospy.get_param("~lidar_device", "/dev/rplidar")
        self.enabled = bool(rospy.get_param("~enabled", True))
        self.docked, self.docked_since = False, None
        self.wake_req = False
        self.state = "wach"                     # wach | schlafen_gehen | schläft | aufwachen
        self.lock = threading.Lock()
        self.pub_ready = rospy.Publisher("/mower/lidar_ready", Bool, queue_size=1, latch=True)
        self.pub_state = rospy.Publisher("/mower/lidar_state", String, queue_size=1, latch=True)
        rospy.Subscriber("/mower/docked", Bool, self.on_docked)
        rospy.Subscriber("/mower/lidar_wake", Bool, self.on_wake)
        self.ready = None

    def on_docked(self, msg):
        with self.lock:
            if msg.data and not self.docked:
                self.docked_since = time.time()
            if not msg.data:
                self.docked_since = None
                if self.state in ("schläft", "schlafen_gehen"):
                    self.wake_req = True        # Roboter hat die Station verlassen
            self.docked = msg.data

    def on_wake(self, msg):
        if msg.data:
            with self.lock:
                self.wake_req = True
                self.docked_since = time.time() if self.docked else None   # 30 s neu zählen

    def set_state(self, s, ready):
        self.state = s
        if ready != self.ready:
            self.pub_ready.publish(Bool(ready))
            self.ready = ready
        self.pub_state.publish(String(s))
        try:
            os.makedirs(os.path.dirname(STATE_FILE), exist_ok=True)
            tmp = STATE_FILE + ".tmp"
            json.dump({"state": s, "ready": ready, "time": time.strftime("%Y-%m-%d %H:%M:%S")}, open(tmp, "w"))
            os.replace(tmp, STATE_FILE)
        except OSError:
            pass
        rospy.loginfo(f"Lidar/Slamkit: {s}")

    def go_sleep(self):
        self.set_state("schlafen_gehen", False)
        for unit in ("slamware-bridge", "slamwared"):
            rc, out = sh("sudo", "-n", "/bin/systemctl", "stop", unit)
            if rc:
                rospy.logerr(f"systemctl stop {unit}: {out}")
                self.set_state("wach", True)
                return
        time.sleep(1.0)
        try:
            lidar_dtr(True, self.lidar_dev)
        except OSError as e:
            rospy.logwarn(f"Lidar-Motor aus über DTR: {e}")
        self.set_state("schläft", False)

    def wake_up(self):
        self.set_state("aufwachen", False)
        try:
            lidar_dtr(False, self.lidar_dev)
        except OSError:
            pass
        rc, out = sh("sudo", "-n", "/bin/systemctl", "start", "slamware-bridge", timeout=120)
        if rc:
            rospy.logerr(f"systemctl start slamware-bridge: {out}")

    def loop(self):
        rate = rospy.Rate(1)
        # Startzustand: wach, sobald die Karte geladen ist
        self.set_state("aufwachen" if not active("slamkit-autoload") else "wach", active("slamkit-autoload"))
        while not rospy.is_shutdown():
            with self.lock:
                wake, self.wake_req = self.wake_req, False
                due = (self.enabled and self.docked and self.docked_since is not None
                       and time.time() - self.docked_since >= self.sleep_after)
            if self.state == "wach" and due:
                self.go_sleep()
            elif self.state == "schläft" and wake:
                self.wake_up()
            elif self.state == "aufwachen":
                # bereit, wenn slamwared läuft und slamkit-autoload (Karte + Position) fertig ist
                if active("slamwared") and active("slamkit-autoload"):
                    with self.lock:
                        self.docked_since = time.time() if self.docked else None
                    self.set_state("wach", True)
            rate.sleep()


def main():
    rospy.init_node("lidar_sleep")
    LidarSleep().loop()


if __name__ == "__main__":
    main()
