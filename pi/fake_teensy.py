#!/usr/bin/env python3
"""
Test-Gegenstelle für den Teensy (mower_base): empfängt CMD, simuliert das Fahrwerk
(Rampe, Watchdog, Odometrie, Akku) und sendet STAT mit 100 Hz – zum Testen von
mower_base_node.py bzw. der Pfadverfolgung ohne Hardware.

  python fake_teensy.py [pi_ip] [--entladen]      (Standard: 127.0.0.1)

--entladen: Akku sinkt schnell, um die Warnstufen zu testen.
"""

import math
import socket
import sys
import time

import mower_proto as mp

TRACK, VMAX, ACCEL = 0.30, 0.5, 0.8


def main():
    pi = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else "127.0.0.1"
    drain = "--entladen" in sys.argv
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", mp.CMD_PORT))
    sock.setblocking(False)
    x = y = th = vl = vr = 0.0
    mode, a, b, cmd_seq, last_cmd = mp.MODE_STOP, 0.0, 0.0, 0, 0.0
    batt, low_since, crit_since, low, crit = 20.5, None, None, False, False
    seq, t0, last = 0, time.time(), time.time()
    print(f"Fake-Teensy: CMD auf Port {mp.CMD_PORT}, STAT an {pi}:{mp.STAT_PORT}")
    while True:
        while True:
            try:
                data, addr = sock.recvfrom(64)
            except BlockingIOError:
                break
            except ConnectionResetError:     # Windows: ICMP "Port nicht erreichbar" vom letzten sendto
                continue
            c = mp.unpack_cmd(data)
            if c:
                cmd_seq, last_cmd = c["seq"], time.time()
                if c["mode"] == mp.MODE_RESET_ODOM:
                    x = y = th = 0.0
                    mode = mp.MODE_STOP
                else:
                    mode, a, b = c["mode"], c["a"], c["b"]
        now = time.time()
        dt, last = now - last, now
        watchdog = now - last_cmd > 0.25
        sl = sr = 0.0
        if not watchdog and mode == mp.MODE_DRIVE:
            sl, sr = a - b * TRACK / 2, a + b * TRACK / 2
        elif not watchdog and mode == mp.MODE_WHEELS:
            sl, sr = a, b
        m = max(abs(sl), abs(sr))
        if m > VMAX:
            sl, sr = sl * VMAX / m, sr * VMAX / m
        if watchdog or mode == mp.MODE_STOP:
            vl = vr = 0.0
        vl += max(-ACCEL * dt, min(ACCEL * dt, sl - vl))
        vr += max(-ACCEL * dt, min(ACCEL * dt, sr - vr))
        ds, dth = (vl + vr) / 2 * dt, (vr - vl) / TRACK * dt
        x += ds * math.cos(th + dth / 2)
        y += ds * math.sin(th + dth / 2)
        th = math.atan2(math.sin(th + dth), math.cos(th + dth))
        batt -= (0.05 if drain else 0.0002) * dt * (1 + 3 * abs(vl + vr))
        low_since = (low_since or now) if batt < 17.0 else None
        crit_since = (crit_since or now) if batt < 16.0 else None
        low = low or (low_since is not None and now - low_since >= 10)
        crit = crit or (crit_since is not None and now - crit_since >= 5)
        flags = mp.F_INA_OK | (mp.F_WATCHDOG if watchdog else 0) | \
            (mp.F_BRAKE if vl == vr == 0 else 0) | (mp.F_BATT_LOW if low else 0) | (mp.F_BATT_CRIT if crit else 0)
        seq = (seq + 1) & 0xFFFF
        pkt = mp.pack_stat(flags=flags, seq=seq, t_us=int((now - t0) * 1e6) & 0xFFFFFFFF, x=x, y=y, th=th,
                           v=(vl + vr) / 2, w=(vr - vl) / TRACK, vl=vl, vr=vr, batt_v=batt, batt_a=1.5,
                           chg_v=0.0, chg_a=0.0,
                           cmd_seq=cmd_seq)
        try:
            sock.sendto(pkt, (pi, mp.STAT_PORT))
        except OSError:
            pass
        time.sleep(max(0.0, 0.01 - (time.time() - now)))


if __name__ == "__main__":
    main()
