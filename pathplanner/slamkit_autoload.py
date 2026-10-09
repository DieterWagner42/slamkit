#!/usr/bin/env python3
"""
Autostart: die zuletzt benutzte Karte ins Slamkit laden und dort relokalisieren.

Läuft als slamkit-autoload.service nach slamware-bridge.service (dessen Start slamwared neu startet –
danach ist das Slamkit leer). "Zuletzt benutzt" = zuletzt im Planer vom Slamkit gesichert oder
dorthin gesendet (projects/maps/.current.json). Relokalisiert wird an der letzten gut lokalisierten
Position (.lastpose.json, schreibt der Planer laufend) – meist die Ladestation.
"""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from slamkit import RpcSession, send_map  # noqa: E402

HOST = os.environ.get("SLAMKIT_HOST", "127.0.0.1")
PORT = int(os.environ.get("SLAMKIT_PORT", "1445"))
MAPS = os.path.join(HERE, "projects", "maps")


def log(msg):
    print(msg, flush=True)


def wait_for_slamkit(timeout=180):
    """Warten, bis slamwared (frisch neu gestartet) 5 s am Stück auf getpose antwortet."""
    t_end, ok_since = time.time() + timeout, None
    while time.time() < t_end:
        try:
            with RpcSession(HOST, PORT, timeout=3) as r:
                ok = isinstance(r.call("getpose"), dict)
        except Exception:  # noqa: BLE001
            ok = False
        if ok:
            ok_since = ok_since or time.time()
            if time.time() - ok_since >= 5:
                return True
        else:
            ok_since = None
        time.sleep(1)
    return False


def main():
    cur_file = os.path.join(MAPS, ".current.json")
    name = json.load(open(cur_file, encoding="utf-8")).get("name") if os.path.exists(cur_file) else None
    if not name:
        log("Keine zuletzt benutzte Karte – nichts zu laden (Slamkit kartiert neu).")
        return 0
    path = os.path.join(MAPS, name + ".json")
    if not os.path.exists(path):
        log(f"Karte „{name}“ fehlt ({path}) – nichts geladen.")
        return 1
    time.sleep(10)                     # slamware-bridge startet slamwared ~5 s nach sich selbst neu
    if not wait_for_slamkit():
        log("Slamkit antwortet nicht – Karte nicht geladen.")
        return 1
    m = json.load(open(path, encoding="utf-8"))
    pose_file = os.path.join(MAPS, ".lastpose.json")
    if os.path.exists(pose_file):
        p = json.load(open(pose_file, encoding="utf-8"))
        x, y, yaw, where = p["x"], p["y"], p.get("yaw", 0.0), f"letzter Position ({p['x']:.2f}, {p['y']:.2f}) vom {p.get('time')}"
    elif m.get("home_docks"):
        d = m["home_docks"][0]["pose"]
        x, y, yaw = d["x"], d["y"], d.get("yaw", 0.0)
        where = f"Ladestation ({x:.2f}, {y:.2f}) – keine gemerkte Position"
    else:
        x = m["real_x"] + m["dimension_x"] * m["resolution"] / 2
        y = m["real_y"] + m["dimension_y"] * m["resolution"] / 2
        yaw = 0.0
        where = f"Kartenmitte ({x:.2f}, {y:.2f}) – keine gemerkte Position"
    log(f"Lade Karte „{name}“, relokalisiere an {where} …")
    r = send_map(HOST, PORT, m, x, y, yaw=yaw)
    for line in r["log"]:
        log("  " + line)
    q = r["quality"]
    log(f"Fertig, Lokalisierungsqualität {q}" + ("" if isinstance(q, (int, float)) and q >= 50
                                                  else " – zu niedrig, Roboter bitte in die Station stellen"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
