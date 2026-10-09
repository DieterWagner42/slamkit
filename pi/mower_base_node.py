#!/usr/bin/env python3
"""
mower_base_node — Brücke Teensy (UDP) ↔ ROS 1 (Noetic) auf dem Raspberry Pi.

Empfängt STAT vom Teensy (100 Hz) und veröffentlicht:
  /odom                    nav_msgs/Odometry     (odom → base_link) – für slamware_ros_bridge
  /mower/battery           sensor_msgs/BatteryState
  /mower/battery_low       std_msgs/Bool (latched) – Akku schwach → Plan abbrechen, zur Station
  /mower/battery_critical  std_msgs/Bool (latched) – Akku kritisch → angehalten
  /mower/charging          std_msgs/Bool (latched) – Ladestrom fließt (steht in der Station)
  /mower/status            std_msgs/String (Flags, Paketrate, Verluste – zur Diagnose)

Abonniert:
  /mower/cmd_vel           geometry_msgs/Twist  – Fahrbefehl der Pfadverfolgung
                           (bewusst nicht /cmd_vel: das gehört der slamware_ros_bridge)
  /mower/cmd_vel_teleop    geometry_msgs/Twist  – Handsteuerung (Controller), hat VORRANG
  /mower/reset_odom        std_msgs/Empty

Sendet CMD an den Teensy (50 Hz). Kommt länger als ~cmd_timeout kein /mower/cmd_vel, wird
STOP gesendet; der Teensy bremst zusätzlich selbst, wenn 250 ms kein CMD ankommt.
Bei "Akku kritisch" wird unabhängig vom Fahrbefehl STOP gesendet.

Zeitstempel: Empfangszeit auf dem Pi (Direktverbindung, Latenz < 1 ms).
"""

import json
import math
import os
import socket
import threading
import time

import rospy
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Empty, String

import mower_proto as mp
import obstacle


class MowerBase:
    def __init__(self):
        self.teensy = (rospy.get_param("~teensy_ip", "10.42.0.2"), int(rospy.get_param("~cmd_port", mp.CMD_PORT)))
        self.cmd_rate = float(rospy.get_param("~cmd_rate", 50.0))
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.3))
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", int(rospy.get_param("~stat_port", mp.STAT_PORT))))
        self.sock.settimeout(0.2)

        self.pub_odom = rospy.Publisher(rospy.get_param("~odom_topic", "/odom"), Odometry, queue_size=10)
        self.pub_batt = rospy.Publisher("/mower/battery", BatteryState, queue_size=2)
        self.pub_low = rospy.Publisher("/mower/battery_low", Bool, queue_size=1, latch=True)
        self.pub_crit = rospy.Publisher("/mower/battery_critical", Bool, queue_size=1, latch=True)
        self.pub_status = rospy.Publisher("/mower/status", String, queue_size=2)
        self.pub_chg = rospy.Publisher("/mower/charging", Bool, queue_size=1, latch=True)
        # In der Station = Ladespannung liegt an (auch wenn der volle Akku keinen Strom mehr zieht).
        # slamware_ros_bridge reicht das ans Slamkit weiter (Schlafmodus → Lidar steht still).
        self.pub_docked = rospy.Publisher("/mower/docked", Bool, queue_size=1, latch=True)
        self.dock_v = float(rospy.get_param("~dock_voltage", 15.0))
        self.batt_empty_v = float(rospy.get_param("~battery_empty_v", 16.0))   # 5S: 3,2 V/Zelle
        self.batt_full_v = float(rospy.get_param("~battery_full_v", 21.0))     # 5S: 4,2 V/Zelle
        self.last_docked = None
        rospy.Subscriber("/mower/cmd_vel", Twist, self.on_cmd, queue_size=1)
        rospy.Subscriber("/mower/cmd_vel_teleop", Twist, self.on_teleop, queue_size=1)
        rospy.Subscriber("/mower/reset_odom", Empty, self.on_reset, queue_size=1)
        # Lidar-Schlaf (lidar_sleep_node): erst fahren, wenn Slamkit wach und lokalisiert ist.
        # Ohne lidar_sleep_node (nie eine Nachricht) wird nicht blockiert.
        self.lidar_ready = None
        self.pub_wake = rospy.Publisher("/mower/lidar_wake", Bool, queue_size=1)
        self.last_wake = 0.0
        rospy.Subscriber("/mower/lidar_ready", Bool, self.on_lidar_ready, queue_size=1)
        # Hindernisse im Fahrschlauch (obstacle_node → /mower/scan): bremsen, unter stop anhalten.
        # Ohne Scan-Quelle (nie eine Nachricht) wird nicht eingegriffen; kommt sie, aber veraltet,
        # wird angehalten (fail-safe).
        self.obst = {k: float(rospy.get_param("~" + k, d)) for k, d in (
            ("obstacle_stop", 0.4), ("obstacle_slow", 1.2), ("robot_width", 0.5),
            ("lidar_front", 0.265), ("lidar_rear", 0.365), ("scan_timeout", 0.6))}
        self.scan_pts, self.scan_time, self.obst_free = None, 0.0, None
        self.obst_file = os.path.expanduser("~/slamkit/pathplanner/projects/maps/.obstacle.json")
        self.obst_written = 0.0
        rospy.Subscriber("/mower/scan", LaserScan, self.on_scan, queue_size=1)
        self.obst_enabled = True                           # aus beim Andocken (obstacle_node)
        rospy.Subscriber("/mower/obstacle_enabled", Bool, lambda m: setattr(self, "obst_enabled", m.data), queue_size=1)

        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)
        self.cmd_time = rospy.Time(0)
        self.tele = (0.0, 0.0)
        self.tele_time = rospy.Time(0)
        self.source = "keine"
        self.reset_pending = False
        self.seq = 0
        self.crit = False
        self.last_low = self.last_crit = self.last_chg = None
        self.rx = {"pkts": 0, "lost": 0, "bad": 0, "last_seq": None, "last": None}

    # ── ROS-Eingänge ─────────────────────────────────────────────────────────
    def on_cmd(self, msg):
        with self.lock:
            self.cmd = (msg.linear.x, msg.angular.z)
            self.cmd_time = rospy.Time.now()

    def on_teleop(self, msg):
        with self.lock:
            self.tele = (msg.linear.x, msg.angular.z)
            self.tele_time = rospy.Time.now()

    def on_scan(self, msg):
        pts = []
        a = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                pts.append((r * math.cos(a), r * math.sin(a)))
            a += msg.angle_increment
        self.scan_pts, self.scan_time = pts, time.time()

    def limit_for_obstacles(self, v, w):
        """Fahrbefehl an Hindernisse im Fahrschlauch anpassen (Bogen bleibt gleich)."""
        o = self.obst
        if self.scan_pts is None or abs(v) < 1e-3 or not self.obst_enabled:   # keine Quelle / Drehen / Andocken
            self.obst_free = None
            return v, w
        if time.time() - self.scan_time > o["scan_timeout"]:
            rospy.logwarn_throttle(5, "Lidar-Scan veraltet – angehalten")
            self.obst_free = 0.0
            return 0.0, 0.0
        free = obstacle.free_distance(self.scan_pts, v, w, o["robot_width"], o["lidar_front"], o["lidar_rear"],
                                      look=o["obstacle_slow"] + max(o["lidar_front"], o["lidar_rear"]) + 0.5)
        self.obst_free = free
        f = obstacle.speed_factor(free, o["obstacle_stop"], o["obstacle_slow"])
        if time.time() - self.obst_written > 0.2:          # für die Anzeige im Planer (5 Hz)
            self.obst_written = time.time()
            try:
                tmp = self.obst_file + ".tmp"
                with open(tmp, "w") as fh:
                    json.dump({"dir": "vor" if v > 0 else "rück", "free": None if free == math.inf else round(free, 2),
                               "factor": round(f, 2), "v": round(v, 2), "w": round(w, 2), "t": time.time()}, fh)
                os.replace(tmp, self.obst_file)
            except OSError:
                pass
        if f < 1.0:
            rospy.loginfo_throttle(2, f"Hindernis in {free:.2f} m – {'angehalten' if f == 0 else f'Tempo {f:.0%}'}")
        return v * f, w * f

    def on_lidar_ready(self, msg):
        self.lidar_ready = msg.data

    def on_reset(self, _):
        with self.lock:
            self.reset_pending = True

    # ── Senden an den Teensy ─────────────────────────────────────────────────
    def send_loop(self):
        rate = rospy.Rate(self.cmd_rate)
        while not rospy.is_shutdown():
            with self.lock:
                now = rospy.Time.now()
                tele_fresh = (now - self.tele_time).to_sec() < self.cmd_timeout
                fresh = tele_fresh or (now - self.cmd_time).to_sec() < self.cmd_timeout
                v, w = self.tele if tele_fresh else self.cmd          # Handsteuerung hat Vorrang
                self.source = "Controller" if tele_fresh else ("Pfad" if fresh else "keine")
                reset, self.reset_pending = self.reset_pending, False
            wants = fresh and (abs(v) > 1e-3 or abs(w) > 1e-3)
            if wants and time.time() - self.last_wake > 1.0:      # Fahrwunsch hält das Slamkit wach
                self.pub_wake.publish(Bool(True))
                self.last_wake = time.time()
            if reset:
                mode, v, w = mp.MODE_RESET_ODOM, 0.0, 0.0
            elif self.crit or not fresh:
                mode, v, w = mp.MODE_STOP, 0.0, 0.0
            elif self.lidar_ready is False:                        # Slamkit schläft / wacht auf
                mode, v, w = mp.MODE_STOP, 0.0, 0.0
                if wants:
                    rospy.logwarn_throttle(5, "Slamkit wacht auf – Fahren gesperrt, bis Karte und Position da sind")
            else:
                mode = mp.MODE_DRIVE
                v, w = self.limit_for_obstacles(v, w)
            self.seq = (self.seq + 1) & 0xFFFF
            try:
                self.sock.sendto(mp.pack_cmd(self.seq, mode, v, w), self.teensy)
            except OSError as e:
                rospy.logwarn_throttle(5, f"CMD an Teensy fehlgeschlagen: {e}")
            rate.sleep()

    # ── Empfang vom Teensy ───────────────────────────────────────────────────
    def recv_loop(self):
        while not rospy.is_shutdown():
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                rospy.logwarn_throttle(5, "Keine Daten vom Teensy (Kabel? IP 10.42.0.1 am Pi?)")
                continue
            except ConnectionResetError:
                continue
            st = mp.unpack_stat(data)
            if st is None:
                self.rx["bad"] += 1
                continue
            stamp = rospy.Time.now()
            r = self.rx
            if r["last_seq"] is not None:
                r["lost"] += max(0, ((st["seq"] - r["last_seq"]) & 0xFFFF) - 1)
            r["last_seq"], r["last"] = st["seq"], st
            r["pkts"] += 1
            self.publish(st, stamp)

    def publish(self, st, stamp):
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = st["x"]
        o.pose.pose.position.y = st["y"]
        o.pose.pose.orientation = Quaternion(0.0, 0.0, math.sin(st["th"] / 2), math.cos(st["th"] / 2))
        o.twist.twist.linear.x = st["v"]
        o.twist.twist.angular.z = st["w"]
        for i, c in enumerate((0.01, 0.01, 1e6, 1e6, 1e6, 0.03)):
            o.pose.covariance[i * 7] = c
            o.twist.covariance[i * 7] = c
        self.pub_odom.publish(o)

        low = bool(st["flags"] & mp.F_BATT_LOW)
        crit = bool(st["flags"] & mp.F_BATT_CRIT)
        self.crit = crit
        if low != self.last_low:
            self.pub_low.publish(Bool(low))
            if low:
                rospy.logwarn(f"Akku schwach ({st['batt_v']:.2f} V) – zurück zur Station")
            self.last_low = low
        if crit != self.last_crit:
            self.pub_crit.publish(Bool(crit))
            if crit:
                rospy.logerr(f"Akku kritisch ({st['batt_v']:.2f} V) – angehalten")
            self.last_crit = crit

        chg = bool(st["flags"] & mp.F_CHARGING)
        if chg != self.last_chg:
            self.pub_chg.publish(Bool(chg))
            rospy.loginfo(f"{'Lädt' if chg else 'Lädt nicht'} ({st['chg_v']:.2f} V, {st['chg_a']:.2f} A)")
            self.last_chg = chg
        docked = st["chg_v"] > self.dock_v
        if docked != self.last_docked:
            self.pub_docked.publish(Bool(docked))
            rospy.loginfo("In der Station" if docked else "Nicht in der Station")
            self.last_docked = docked

        if st["seq"] % 10 == 0:                     # 10 Hz reichen
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage = st["batt_v"]
            b.current = -st["batt_a"]
            b.present = bool(st["flags"] & mp.F_INA_OK)
            b.percentage = max(0.0, min(1.0, (st["batt_v"] - self.batt_empty_v) / (self.batt_full_v - self.batt_empty_v)))
            b.design_capacity = 37.0 / 18.5            # Ah (37 Wh, 5S)
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            b.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if chg else
                                     BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            b.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_DEAD if crit else
                                     BatteryState.POWER_SUPPLY_HEALTH_GOOD)
            self.pub_batt.publish(b)

    def status_loop(self):
        rate = rospy.Rate(1)
        prev = 0
        while not rospy.is_shutdown():
            r, st = self.rx, self.rx["last"]
            hz, prev = r["pkts"] - prev, r["pkts"]
            if st:
                f = st["flags"]
                names = [n for bit, n in ((mp.F_BRAKE, "BREMSE"), (mp.F_WATCHDOG, "WATCHDOG"),
                                          (mp.F_ENC_ERROR, "ENCODERFEHLER"), (mp.F_ESTOP, "NOTAUS"),
                                          (mp.F_BATT_LOW, "AKKU_SCHWACH"), (mp.F_BATT_CRIT, "AKKU_KRITISCH"),
                                          (mp.F_CHARGING, "LÄDT"))
                         if f & bit]
                self.pub_status.publish(String(
                    f"{hz} Hz, verloren {r['lost']}, defekt {r['bad']}, Steuerung {self.source}"
                    + (f", Hindernis {self.obst_free:.2f} m" if self.obst_free is not None and self.obst_free < 5 else "")
                    + f", Akku {st['batt_v']:.2f} V "
                    f"{st['batt_a']:.2f} A, Ladung {st['chg_v']:.2f} V {st['chg_a']:.2f} A, Encoderfehler {st['enc_err_l']}/{st['enc_err_r']}, "
                    f"Lichtschranke {st['lsr_count']} ({st['lsr_period_ms']} ms), {' '.join(names) or 'OK'}"))
            rate.sleep()


def main():
    rospy.init_node("mower_base")
    node = MowerBase()
    for fn in (node.recv_loop, node.send_loop, node.status_loop):
        threading.Thread(target=fn, daemon=True).start()
    rospy.loginfo(f"mower_base: Teensy {node.teensy[0]}, STAT-Port {mp.STAT_PORT}")
    rospy.spin()


if __name__ == "__main__":
    main()
