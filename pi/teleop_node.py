#!/usr/bin/env python3
"""
teleop_node — Mähroboter mit Sony-Controller (PS3 Sixaxis/DualShock 3, DualShock 4, DualSense) fahren.

Liest den Controller über evdev (/dev/input/eventN) – per USB-Kabel oder Bluetooth, kein ROS-Paket
"joy" nötig. Der Kernel des Orange Pi 5 Pro hat KEIN joydev (/dev/input/js0 gibt es dort nicht).
Das Gerät wird über seinen Namen gefunden (Parameter ~device_name, regulärer Ausdruck); der
Bewegungssensor des Controllers ("... Motion Sensors") wird übersprungen. Veröffentlicht
/mower/cmd_vel_teleop; mower_base_node gibt der Handsteuerung Vorrang vor der Pfadverfolgung.

Bedienung (Belegung per Parameter änderbar, Codes aus linux/input-event-codes.h):
  L1 halten          Totmanntaste – nur dann fährt der Roboter; loslassen = Stopp
  linker Stick ↕     vor/zurück
  rechter Stick ↔    drehen
  Steuerkreuz ↑ / ↓  Geschwindigkeitsstufe (0,15 / 0,3 / 0,5 m/s)
  Kreis              sofort Stopp (wirkt auch ohne L1)

Verbindungsabbruch des Controllers = keine Befehle mehr = Stopp (Watchdogs im Knoten und Teensy).
"""

import fcntl
import glob
import os
import re
import struct
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

EVENT = struct.Struct("<qqHHi")          # struct input_event (64 bit): Zeit s, µs, Typ, Code, Wert
EV_KEY, EV_ABS = 0x01, 0x03
ABS_Y, ABS_RX, ABS_HAT0Y = 0x01, 0x03, 0x11
BTN_EAST, BTN_TL = 0x131, 0x136          # Kreis, L1
BTN_DPAD_UP, BTN_DPAD_DOWN = 0x220, 0x221  # PS3: Steuerkreuz als Tasten; PS4/PS5: als ABS_HAT0Y


def eviocgabs(code):
    return (2 << 30) | (24 << 16) | (ord("E") << 8) | (0x40 + code)


def parse_events(data):
    """Rohdaten aus /dev/input/eventN → Liste (typ, code, wert)."""
    return [EVENT.unpack_from(data, i)[2:] for i in range(0, len(data) - EVENT.size + 1, EVENT.size)]


def find_device(pattern):
    """Erstes /dev/input/eventN, dessen Name zum Muster passt (Bewegungssensor/Touchpad nicht)."""
    for path in sorted(glob.glob("/dev/input/event*"), key=lambda p: int(re.sub(r"\D", "", p) or 0)):
        try:
            name = open(f"/sys/class/input/{os.path.basename(path)}/device/name").read().strip()
        except OSError:
            continue
        if re.search(pattern, name, re.I) and not re.search(r"motion|touchpad", name, re.I):
            return path, name
    return None, None


class Teleop:
    def __init__(self):
        self.device_name = rospy.get_param("~device_name", r"PLAYSTATION|Wireless Controller|DualSense|Sony")
        self.ax_lin = int(rospy.get_param("~axis_linear", ABS_Y))       # linker Stick ↕
        self.ax_ang = int(rospy.get_param("~axis_angular", ABS_RX))     # rechter Stick ↔
        self.btn_deadman = int(rospy.get_param("~button_deadman", BTN_TL))
        self.btn_stop = int(rospy.get_param("~button_stop", BTN_EAST))
        self.speeds = list(rospy.get_param("~speeds", [0.15, 0.3, 0.5]))
        self.w_max = float(rospy.get_param("~angular_max", 1.2))
        self.deadzone = float(rospy.get_param("~deadzone", 0.08))
        self.level = 1
        self.axes, self.buttons, self.ranges = {}, {}, {}
        self.connected, self.name = False, ""
        self.lock = threading.Lock()
        self.pub = rospy.Publisher("/mower/cmd_vel_teleop", Twist, queue_size=1)
        self.pub_status = rospy.Publisher("/mower/teleop_status", String, queue_size=1, latch=True)

    def axis(self, code):
        """Achse auf -1..1, Mitte = 0 (PS3: 0..255, PS4/PS5: 0..255, andere: Bereich per ioctl)."""
        if code not in self.axes:
            return 0.0
        lo, hi = self.ranges.get(code, (-32768, 32767))
        v = (2.0 * (self.axes[code] - lo) / max(1, hi - lo)) - 1.0
        return 0.0 if abs(v) < self.deadzone else max(-1.0, min(1.0, v))

    def step(self, d):
        self.level = max(0, min(len(self.speeds) - 1, self.level + d))
        self.publish_status()

    def read_loop(self):
        while not rospy.is_shutdown():
            path, name = find_device(self.device_name)
            if not path:
                self.set_connected(False)
                time.sleep(1.0)
                continue
            try:
                with open(path, "rb", buffering=0) as dev:
                    for code in (self.ax_lin, self.ax_ang):
                        buf = bytearray(24)
                        fcntl.ioctl(dev, eviocgabs(code), buf)
                        _, lo, hi, *_ = struct.unpack("<6i", buf)
                        self.ranges[code] = (lo, hi)
                    self.name = name
                    self.set_connected(True)
                    while not rospy.is_shutdown():
                        data = dev.read(EVENT.size * 32)
                        if not data:
                            break
                        with self.lock:
                            for typ, code, val in parse_events(data):
                                if typ == EV_ABS:
                                    old = self.axes.get(code, 0)
                                    self.axes[code] = val
                                    if code == ABS_HAT0Y and old == 0 and val != 0:
                                        self.step(1 if val < 0 else -1)
                                elif typ == EV_KEY:
                                    self.buttons[code] = val
                                    if val == 1 and code == BTN_DPAD_UP:
                                        self.step(1)
                                    elif val == 1 and code == BTN_DPAD_DOWN:
                                        self.step(-1)
            except OSError as e:
                rospy.logwarn_throttle(5, f"Controller: {e}")
            self.set_connected(False)
            time.sleep(0.5)

    def set_connected(self, c):
        if c != self.connected:
            self.connected = c
            with self.lock:
                self.axes.clear()
                self.buttons.clear()
            rospy.loginfo(f"Controller {self.name} " + ("verbunden" if c else "getrennt"))
            self.publish_status()

    def publish_status(self):
        self.pub_status.publish(String(
            f"{'verbunden' if self.connected else 'getrennt'}, Stufe {self.level + 1}/{len(self.speeds)} "
            f"({self.speeds[self.level]:.2f} m/s)"))

    def send_loop(self):
        rate = rospy.Rate(50)
        was_active = False
        while not rospy.is_shutdown():
            with self.lock:
                stop = self.buttons.get(self.btn_stop, 0)
                active = self.connected and self.buttons.get(self.btn_deadman, 0) and not stop
                v = -self.axis(self.ax_lin) * self.speeds[self.level]     # Stick nach vorn = negativ
                w = -self.axis(self.ax_ang) * self.w_max                  # Stick nach rechts = rechts drehen
            if active:
                t = Twist()
                t.linear.x, t.angular.z = v, w
                self.pub.publish(t)
            elif was_active or stop:
                self.pub.publish(Twist())                                 # einmal Stopp, dann Ruhe
            was_active = active
            rate.sleep()


def main():
    rospy.init_node("mower_teleop")
    node = Teleop()
    node.publish_status()
    threading.Thread(target=node.read_loop, daemon=True).start()
    threading.Thread(target=node.send_loop, daemon=True).start()
    rospy.loginfo(f"Teleop: sucht Controller \"{node.device_name}\", Totmanntaste = Code {node.btn_deadman} (L1)")
    rospy.spin()


if __name__ == "__main__":
    main()
