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

import math
import socket
import threading

import rospy
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Empty, String

import mower_proto as mp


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
        rospy.Subscriber("/mower/cmd_vel", Twist, self.on_cmd, queue_size=1)
        rospy.Subscriber("/mower/cmd_vel_teleop", Twist, self.on_teleop, queue_size=1)
        rospy.Subscriber("/mower/reset_odom", Empty, self.on_reset, queue_size=1)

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
            if reset:
                mode, v, w = mp.MODE_RESET_ODOM, 0.0, 0.0
            elif self.crit or not fresh:
                mode, v, w = mp.MODE_STOP, 0.0, 0.0
            else:
                mode = mp.MODE_DRIVE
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

        if st["seq"] % 10 == 0:                     # 10 Hz reichen
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage = st["batt_v"]
            b.current = -st["batt_a"]
            b.present = bool(st["flags"] & mp.F_INA_OK)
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
                    f"{hz} Hz, verloren {r['lost']}, defekt {r['bad']}, Steuerung {self.source}, Akku {st['batt_v']:.2f} V "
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
