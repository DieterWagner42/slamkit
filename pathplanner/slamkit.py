"""
Verbindung zum Slamkit (Slamware-RPC, JSON über TCP, Port 1445, Trennzeichen \\n\\r\\n\\r\\n).

SlamkitPoller fragt im Hintergrund regelmäßig die Position (getpose) und die Qualität der
Lokalisierung (getlocalizationquality) ab. "online" heißt: die letzte Antwort ist höchstens
ONLINE_TIMEOUT Sekunden alt. Nur lesende Befehle – am Slamkit wird nichts verändert.
"""

import json
import math
import os
import socket
import threading
import time

DELIM = b"\n\r\n\r\n"


def write_json(path, data):
    """Atomar schreiben (erst Hilfsdatei, dann umbenennen) – übersteht Stromausfall beim Schreiben."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f)
    os.replace(tmp, path)
ONLINE_TIMEOUT = 2.0


class SlamkitPoller:
    def __init__(self, host="127.0.0.1", port=1445, hz=5.0):
        self.host, self.port, self.period = host, port, 1.0 / hz
        self.lock = threading.Lock()
        self.pose = None              # {"x", "y", "yaw"} in Slamware-Kartenkoordinaten
        self.quality = None           # 0..100
        self.last_ok = 0.0
        self.error = "noch nicht verbunden"
        self.pose_file = None         # letzte gut lokalisierte Position hierhin (für den Autostart)
        self._saved = (None, 0.0)
        self._sock, self._buf, self._rid = None, b"", 0

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()
        return self

    def status(self):
        with self.lock:
            online = time.time() - self.last_ok < ONLINE_TIMEOUT
            return {"online": online, "host": f"{self.host}:{self.port}",
                    "pose": self.pose if online else None,
                    "quality": self.quality if online else None,
                    "age_s": round(time.time() - self.last_ok, 1) if self.last_ok else None,
                    "error": None if online else self.error}

    # ── intern ────────────────────────────────────────────────────────────────
    def _call(self, command):
        self._rid += 1
        msg = json.dumps({"args": None, "command": command, "request_id": self._rid}).encode()
        self._sock.sendall(msg + DELIM)
        while True:
            while DELIM not in self._buf:
                data = self._sock.recv(65536)
                if not data:
                    raise ConnectionError("Verbindung vom Slamkit geschlossen")
                self._buf += data
            raw, self._buf = self._buf.split(DELIM, 1)
            resp = json.loads(raw)
            if resp.get("request_id") == self._rid:
                return resp.get("result")

    def _remember_pose(self):
        """Position bei guter Lokalisierung (>= 50) merken: bei Bewegung > 5 cm, sonst alle 60 s."""
        p, q = self.pose, self.quality
        if not self.pose_file or not p or not isinstance(q, (int, float)) or q < 50:
            return
        last, t = self._saved
        moved = last is None or math.hypot(p["x"] - last["x"], p["y"] - last["y"]) > 0.05
        if not moved and time.time() - t < 60:
            return
        try:
            write_json(self.pose_file, dict(p, quality=q, time=time.strftime("%Y-%m-%d %H:%M:%S")))
            self._saved = (p, time.time())
        except OSError:
            pass

    def _run(self):
        while True:
            t0 = time.time()
            try:
                if self._sock is None:
                    self._sock = socket.create_connection((self.host, self.port), timeout=1.5)
                    self._sock.settimeout(1.5)
                    self._buf = b""
                r = self._call("getpose")
                if not isinstance(r, dict) or r.get("code") != 1:
                    raise RuntimeError(f"getpose: {r}")
                q = self._call("getlocalizationquality")
                with self.lock:
                    self.pose = {"x": r.get("x", 0.0), "y": r.get("y", 0.0), "yaw": r.get("yaw", 0.0)}
                    self.quality = q if isinstance(q, (int, float)) else None
                    self.last_ok = time.time()
                self._remember_pose()
            except Exception as e:  # noqa: BLE001 – jede Störung heißt: offline, später neu verbinden
                with self.lock:
                    self.error = f"{type(e).__name__}: {e}"
                if self._sock is not None:
                    try:
                        self._sock.close()
                    except OSError:
                        pass
                self._sock = None
                time.sleep(2.0)
                continue
            time.sleep(max(0.0, self.period - (time.time() - t0)))


# ── Karten ────────────────────────────────────────────────────────────────────
# Eigene, kurzlebige Verbindung je Aufruf (der Poller nutzt seine eigene).

class RpcSession:
    def __init__(self, host, port, timeout=15.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf, self.rid = b"", 0

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.sock.close()

    def call(self, command, args=None):
        self.rid += 1
        self.sock.sendall(json.dumps({"command": command, "args": args, "request_id": self.rid}).encode() + DELIM)
        while True:
            while DELIM not in self.buf:
                data = self.sock.recv(1 << 20)
                if not data:
                    raise ConnectionError("Verbindung vom Slamkit geschlossen")
                self.buf += data
            raw, self.buf = self.buf.split(DELIM, 1)
            resp = json.loads(raw)
            if resp.get("request_id") == self.rid:
                return resp.get("result")


def rle_decode(b64):
    """Slamtec-RLE (Base64) → Rohbytes. Format siehe CLAUDE.md / slamkit_viewer.py."""
    import base64
    import struct
    raw = base64.b64decode(b64)
    if raw[:3] != b"RLE":
        raise ValueError("Kartendaten ohne RLE-Kennung")
    # Token [s][n][v]: n > 0 → n-mal v; n == 0 → ab hier ist v das Sentinel (so wird ein
    # Datenbyte gleich s frei). raw[4] ist nur das Ersatz-Sentinel, keine Escape-Kennung.
    # Byte-genau gegen die SDK-Ausgabe geprüft (maps/sdk_sync.*).
    s = raw[3]
    target = struct.unpack_from("<I", raw, 5)[0]
    out, i = bytearray(), 9
    while i < len(raw) and len(out) < target:
        b = raw[i]
        if b == s:
            n, v = raw[i + 1], raw[i + 2]
            i += 3
            if n:
                out.extend(bytes([v]) * n)
            else:
                s = v
        else:
            out.append(b)
            i += 1
    return bytes(out[:target])


def rle_encode(data):
    """Rohbytes → Slamtec-RLE (Base64). Wie stcm_upload.py: wechselt das Sentinel nie, Bytes gleich
    0x81/0x7F und Folgen ab 4 gleichen Bytes werden als Lauf [0x81][n][v] geschrieben."""
    import base64
    import struct
    s1, s2 = 0x81, 0x7F
    out, i, n = bytearray(), 0, len(data)
    while i < n:
        v, j = data[i], i + 1
        while j < n and data[j] == v and j - i < 255:
            j += 1
        if v in (s1, s2) or j - i >= 4:
            out += bytes([s1, j - i, v])
        else:
            out += data[i:j]
        i = j
    return base64.b64encode(b"RLE" + bytes([s1, s2]) + struct.pack("<I", n) + bytes(out)).decode()


def fetch_map(host, port):
    """Aktuelle Belegungskarte holen (nur lesend). map_data bleibt im Originalformat
    (RLE + Base64, zeilenweise: Y außen, X innen) – so lässt sie sich unverändert zurückspielen."""
    with RpcSession(host, port) as r:
        a = r.call("getknownarea", {"kind": 0, "partially": False, "type": 0})
        if not isinstance(a, dict) or a.get("code") != 1:
            raise RuntimeError(f"getknownarea: {a}")
        m = r.call("getmapdata", {"area": {"x": a["min_x"], "y": a["min_y"],
                                           "width": a["max_x"] - a["min_x"],
                                           "height": a["max_y"] - a["min_y"]},
                                  "kind": 0, "partially": False, "type": 0})
        if not isinstance(m, dict) or m.get("code") != 1:
            raise RuntimeError(f"getmapdata: {m}")
        docks = r.call("gethomedocks")             # Ladestation(en), z. B. in SlamkitStudio gesetzt
        lines = {u: r.call("getlines", {"usage": u}) for u in ("virtual_wall", "virtual_track")}
        pois = r.call("getpois")
    out = {k: m[k] for k in ("dimension_x", "dimension_y", "real_x", "real_y", "resolution", "map_data")}
    out["home_docks"] = docks if isinstance(docks, list) else []
    for key, u in (("walls", "virtual_wall"), ("tracks", "virtual_track")):
        x = lines[u]
        out[key] = x.get("lines", "") if isinstance(x, dict) and x.get("code") == 1 else ""
    out["pois"] = (pois.get("payload") or {}) if isinstance(pois, dict) and pois.get("code") == 1 else {}
    return out


def restore_lines(r, m, log):
    """Virtuelle Wände/Spuren der Karte wiederherstellen (ersetzt die im Slamkit). Alte gesicherte
    Karten ohne diese Angaben lassen die Linien im Slamkit unverändert."""
    for key, u in (("walls", "virtual_wall"), ("tracks", "virtual_track")):
        if key not in m:
            continue
        log.append(f"clearlines {u}: {r.call('clearlines', {'usage': u})}")
        if m[key]:
            log.append(f"addlines {u}: {r.call('addlines', {'usage': u, 'lines': m[key]})}")


def restore_home_docks(r, docks, log):
    """Ladestationen wieder eintragen – setmapandpose überträgt nur das Raster. Nur ergänzen, was fehlt
    (gleiche Position ± 5 cm), nichts löschen."""
    have = r.call("gethomedocks")
    have = have if isinstance(have, list) else []
    for d in docks:
        p = d.get("pose", {})
        if any(abs(h.get("pose", {}).get("x", 1e9) - p.get("x", 0)) < 0.05 and
               abs(h.get("pose", {}).get("y", 1e9) - p.get("y", 0)) < 0.05 for h in have):
            log.append(f"Ladestation bei ({p.get('x')}, {p.get('y')}) schon vorhanden")
            continue
        log.append(f"addhomedock ({p.get('x')}, {p.get('y')}): {r.call('addhomedock', d)}")
    log.append(f"gethomedocks: {len(r.call('gethomedocks') or [])} Station(en)")


def send_map(host, port, m, loc_x, loc_y, wait_s=60, yaw=0.0, search=2.0):
    """Karte ins Slamkit laden (ÜBERSCHREIBT dessen Karte) und an (loc_x, loc_y, yaw) relokalisieren.
    setmapandpose setzt die Position gleich dorthin (sonst steht der Roboter auf (0, 0) und
    recoverlocalization mit Fläche 0 holt ihn nicht weg); recoverlocalization sucht dann in einem
    Quadrat von `search` m um diesen Punkt. Danach auf Qualität ≥ 50 warten."""
    log = []
    with RpcSession(host, port, timeout=30) as r:
        res = r.call("setmapandpose", [
            {"kind": 0, "map": {"dimension_x": m["dimension_x"], "dimension_y": m["dimension_y"],
                                "map_data": m["map_data"], "real_x": m["real_x"], "real_y": m["real_y"],
                                "resolution": m["resolution"], "timestamp": 0, "type": 0},
             "partially": False, "type": 0},
            {"pitch": 0, "roll": 0, "x": loc_x, "y": loc_y, "yaw": yaw, "z": 0}])
        log.append(f"setmapandpose: {res}")
        if not isinstance(res, dict) or res.get("code") != 1:
            raise RuntimeError("; ".join(log))
        if m.get("home_docks"):
            restore_home_docks(r, m["home_docks"], log)
        restore_lines(r, m, log)
        if "pois" in m:                                # POIs (Mähplaner-Eigenschaften) – ersetzt alle
            log.append(f"setpois ({len(m['pois'])}): {r.call('setpois', {'payload': m['pois']})}")
        log.append(f"setlocalization: {r.call('setlocalization', {'value': True})}")
        time.sleep(3)
        log.append(f"recoverlocalization: {r.call('recoverlocalization', {'area': {'height': search, 'width': search, 'x': loc_x - search / 2, 'y': loc_y - search / 2}, 'options': None})}")
        quality = None
        for _ in range(int(wait_s)):
            quality = r.call("getlocalizationquality")
            if isinstance(quality, (int, float)) and quality >= 50:
                break
            time.sleep(1)
        log.append(f"Lokalisierungsqualität: {quality}")
    return {"quality": quality, "log": log}


def clear_map(host, port):
    """Karte im Slamkit löschen und wieder kartieren lassen (setlocalization false = Karte wird
    weitergebaut, true = nur lokalisieren – so steht es nach setmapandpose)."""
    log = []
    with RpcSession(host, port) as r:
        res = r.call("clearmap")
        if not isinstance(res, dict) or res.get("code") != 1:
            log.append(f"clearmap ohne Argumente: {res}")
            res = r.call("clearmap", {"kind": 0})
        log.append(f"clearmap: {res}")
        if not isinstance(res, dict) or res.get("code") != 1:
            raise RuntimeError("; ".join(log))
        log.append(f"setlocalization false: {r.call('setlocalization', {'value': False})}")
    return {"ok": True, "log": log}
