#!/usr/bin/env python3
"""
Mähplaner – Web-Oberfläche + Planungs-Server.

  pip install shapely
  python server.py [port] [host]   → http://127.0.0.1:8080
                                     host 0.0.0.0 = im Heimnetz erreichbar (keine Anmeldung!)

Projekte werden als JSON unter projects/<name>.json gespeichert.
"""

import json
import os
import re
import sys
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from planner import DEFAULTS, best_order, plan_variants, split_area  # noqa: E402
from returns import build_return_graph, longest_return, return_path, robot_graph  # noqa: E402
from robotlink import RobotLink             # noqa: E402
from slamkit import (SlamkitPoller, clear_map, ensure_map_bounds, fetch_map, rle_decode, rle_encode,  # noqa: E402
                     send_map, set_mapping, write_json)
MAPPING = {"on": False}                     # Kartieren an? (Autostart schaltet auf "nur lokalisieren")

# Slamkit (Slamware-RPC): auf dem Orange Pi lokal; am PC z. B. SLAMKIT_HOST=192.168.178.182
SLAMKIT = SlamkitPoller(os.environ.get("SLAMKIT_HOST", "127.0.0.1"),
                        int(os.environ.get("SLAMKIT_PORT", "1445"))).start()
from sim import simulate                    # noqa: E402

STATIC = os.path.join(HERE, "static")
PROJECTS = os.path.join(HERE, "projects")
NAME_RE = re.compile(r"^[\w\- äöüÄÖÜß.]{1,64}$")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8", ".json": "application/json", ".svg": "image/svg+xml"}


def code_version():
    """Ändert sich, sobald eine Programmdatei (Oberfläche oder Planer) geändert wird."""
    files = [os.path.join(STATIC, f) for f in os.listdir(STATIC)]
    files += [os.path.join(HERE, f) for f in ("planner.py", "geom.py", "sim.py", "robotlink.py")]
    return str(int(max(os.path.getmtime(f) for f in files if os.path.isfile(f))))


MAPS = os.path.join(PROJECTS, "maps")    # gesicherte Slamkit-Karten (wie Projekte: nicht im Deploy)


CURRENT_MAP = os.path.join(MAPS, ".current.json")   # Karte, die gerade im Slamkit ist (Autostart lädt sie)
SLAMKIT.pose_file = os.path.join(MAPS, ".lastpose.json")


def update_current_lines(walls, tracks, pois=None):
    """Wände/Spuren auch in der Karte ablegen, die der Autostart lädt – sonst stellt der nächste
    Start den alten Stand wieder her."""
    if not os.path.exists(CURRENT_MAP):
        return None
    name = json.load(open(CURRENT_MAP, encoding="utf-8")).get("name")
    if not name or not os.path.exists(map_path(name)):
        return None
    m = json.load(open(map_path(name), encoding="utf-8"))
    m["walls"], m["tracks"] = walls, tracks
    if pois is not None:
        m["pois"] = pois
    write_json(map_path(name), m)
    return name


# Hindernis-Werte wie in pi/mower_base.launch (Stopp/Bremsen ab Front bzw. Heck)
OBST = {"stop": 0.4, "slow": 1.2, "width": 0.5, "front": 0.265, "rear": 0.365, "dock_zone": 1.0}


def scan_status():
    """Lidar-Punkte (Roboterrahmen: x vorn, y links) und freier Weg vorn/hinten – dieselbe Rechnung
    wie mower_base_node (pi/obstacle.py). Dazu, falls frisch, was mower_base_node gerade tut."""
    import math
    import struct
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "pi"))
    import obstacle
    from slamkit import RpcSession
    with RpcSession(SLAMKIT.host, SLAMKIT.port, timeout=2) as r:
        s = r.call("getlaserscan")
        docks = r.call("gethomedocks")
    if not isinstance(s, dict) or s.get("code") != 1 or not s.get("laser_points"):
        raise RuntimeError("kein Lidar-Scan (Slamkit schläft oder aus)")
    raw = rle_decode(s["laser_points"])
    pts = []
    for o in range(0, len(raw) - 11, 12):
        d, a, ok = struct.unpack_from("<ffB", raw, o)
        if ok and 0.05 < d < 40:
            pts.append((d * math.cos(a), d * math.sin(a)))      # Winkel gegen den Uhrzeigersinn
    out = {"pose": {k: s.get(k) for k in ("x", "y", "yaw")}, "points": [[round(x, 3), round(y, 3)] for x, y in pts],
           "params": OBST}
    near = [math.hypot(s["x"] - d["pose"]["x"], s["y"] - d["pose"]["y"]) for d in (docks if isinstance(docks, list) else [])]
    out["dock_dist"] = round(min(near), 2) if near else None
    out["enabled"] = not (near and min(near) < OBST["dock_zone"])     # wie obstacle_node
    look = OBST["slow"] + max(OBST["front"], OBST["rear"]) + 0.5
    for key, v in (("front", 0.3), ("rear", -0.3)):
        free = obstacle.free_distance(pts, v, 0.0, OBST["width"], OBST["front"], OBST["rear"], look=look)
        out[key] = {"free": None if free == math.inf else round(free, 2),
                    "factor": round(obstacle.speed_factor(free, OBST["stop"], OBST["slow"]), 2)}
    f = os.path.join(MAPS, ".obstacle.json")                   # aktueller Eingriff von mower_base_node
    if os.path.exists(f):
        try:
            a = json.load(open(f, encoding="utf-8"))
            if time.time() - a.get("t", 0) < 1.5:
                out["active"] = a
        except ValueError:
            pass
    return out


def project_bounds(proj):
    """Bereich (Kartenkoordinaten), den die Slamkit-Karte für dieses Projekt abdecken soll."""
    from planner import DEFAULTS
    d = proj.get("dock_in_map") or {"x": 0, "y": 0}
    pts = [(0.0, 0.0)] + [tuple(p) for a in proj.get("areas", []) for p in a["boundary"]] \
        + [tuple(p) for t in proj.get("transits", []) for p in t.get("points", [])]
    mg = (proj.get("settings") or {}).get("map_margin")
    mg = DEFAULTS["map_margin"] if mg is None else float(mg)
    xs, ys = [p[0] + d["x"] for p in pts], [p[1] + d["y"] for p in pts]
    return min(xs) - mg, min(ys) - mg, max(xs) + mg, max(ys) + mg


def save_current_from_slamkit():
    """Den ganzen Slamkit-Stand (Raster, Station, Wände, Spuren, POIs) in die Startkarte schreiben;
    gibt es keine, eine neue anlegen."""
    name = None
    if os.path.exists(CURRENT_MAP):
        name = json.load(open(CURRENT_MAP, encoding="utf-8")).get("name")
    if not name:
        name = "Karte " + time.strftime("%Y-%m-%d %H-%M")
    m = fetch_map(SLAMKIT.host, SLAMKIT.port)
    m["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
    write_json(map_path(name), m)
    set_current_map(name)
    return name


def set_current_map(name):
    write_json(CURRENT_MAP, {"name": name, "time": time.strftime("%Y-%m-%d %H:%M:%S")})


def map_path(name):
    if not NAME_RE.match(name) or name.startswith("."):
        raise ValueError("Ungültiger Kartenname")
    return os.path.join(MAPS, name + ".json")


def project_path(name):
    if not NAME_RE.match(name) or name.startswith("."):
        raise ValueError("Ungültiger Projektname (erlaubt: Buchstaben, Ziffern, Leerzeichen, - _ .)")
    return os.path.join(PROJECTS, name + ".json")


class Handler(BaseHTTPRequestHandler):
    server_version = "Maehplaner/1"

    def log_message(self, fmt, *args):
        if not self.path.startswith("/static"):
            sys.stderr.write("%s %s\n" % (time.strftime("%H:%M:%S"), fmt % args))

    # ── Hilfen ────────────────────────────────────────────────────────────────
    def send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def body(self):
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n) or b"null")

    def handle_api(self, method):
        try:
            path = unquote(urlparse(self.path).path)
            res = self.route(method, path)
            if res is None:
                return self.send(404, {"error": "nicht gefunden"})
            self.send(200, res)
        except (ValueError, KeyError, RuntimeError, ConnectionError, OSError) as e:
            print(f"FEHLER {self.path}: {type(e).__name__}: {e}", flush=True)
            self.send(400, {"error": str(e)})
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self.send(500, {"error": f"{type(e).__name__}: {e}"})

    # ── Routen ────────────────────────────────────────────────────────────────
    def route(self, method, path):
        if path == "/api/slamkit" and method == "GET":
            st = SLAMKIT.status()
            f = os.path.join(MAPS, ".lidar_state.json")            # lidar_sleep_node
            if os.path.exists(f):
                try:
                    st["lidar"] = json.load(open(f, encoding="utf-8"))
                except ValueError:
                    pass
            return st
        if path == "/api/slamkit/map" and method == "GET":          # Karte zum Anzeigen
            import base64
            m = fetch_map(SLAMKIT.host, SLAMKIT.port)
            cells = rle_decode(m.pop("map_data"))
            return dict(m, cells=base64.b64encode(cells).decode())
        if path == "/api/slamkit/maps" and method == "GET":         # gesicherte Karten
            os.makedirs(MAPS, exist_ok=True)
            return [{"name": f[:-5], "modified": time.strftime("%d.%m.%Y %H:%M", time.localtime(
                os.path.getmtime(os.path.join(MAPS, f))))} for f in sorted(os.listdir(MAPS))
                if f.endswith(".json") and not f.startswith(".")]
        if path == "/api/slamkit/current" and method == "GET":      # Karte im Slamkit + gemerkte Position
            cur = json.load(open(CURRENT_MAP, encoding="utf-8")) if os.path.exists(CURRENT_MAP) else {"name": None}
            pose = SLAMKIT.pose_file
            cur["last_pose"] = json.load(open(pose, encoding="utf-8")) if os.path.exists(pose) else None
            cur["mapping"] = MAPPING["on"]
            return cur
        if path == "/api/slamkit/lines/pull" and method == "POST":  # Wände/Spuren → Flächen/Wege
            import mapsync
            from slamkit import RpcSession
            b = self.body()
            proj, src = b["project"], b.get("source")
            if src:                                                 # aus gesicherter Karte
                m = json.load(open(map_path(src), encoding="utf-8"))
                if "walls" not in m:
                    raise ValueError(f"Karte „{src}“ enthält keine Wände/Spuren (vor dieser Funktion gesichert)")
                walls, tracks, pois, docks = m["walls"], m["tracks"], m.get("pois") or {}, m.get("home_docks") or []
            else:                                                   # live aus dem Slamkit
                with RpcSession(SLAMKIT.host, SLAMKIT.port) as r:
                    walls, tracks = mapsync.read_lines(r, mapsync.WALL), mapsync.read_lines(r, mapsync.TRACK)
                    pois = (r.call("getpois") or {}).get("payload") or {}
                    docks = r.call("gethomedocks") or []
                update_current_lines(walls, tracks, pois)
            pm = mapsync.read_mower_pois(pois)
            # Station: aus dem Projekt, sonst aus dem Mähplaner-POI, sonst HomeDock, sonst Kartenursprung
            d = proj.get("dock_in_map") or pm["project_pose"] or (docks[0]["pose"] if docks else None)                 or {"x": 0, "y": 0, "yaw": 0}
            d = {"x": d["x"], "y": d["y"], "yaw": d.get("yaw", 0)}
            areas, transits, warn = mapsync.shapes_from_lines(walls, tracks, d["x"], d["y"])
            new, rep = mapsync.apply_pois(proj, areas, transits, pm, d["x"], d["y"])
            new["dock_in_map"] = d
            return {"project": new, "report": rep, "warnings": warn}
        if path == "/api/slamkit/lines/push" and method == "POST":  # Flächen/Wege → Wände/Spuren (ersetzt!)
            import mapsync
            from slamkit import RpcSession
            proj = self.body()["project"]
            walls, tracks, nw, nt = mapsync.lines_from_project(proj)
            log = []
            grown = ensure_map_bounds(SLAMKIT.host, SLAMKIT.port, *project_bounds(proj), log)
            with RpcSession(SLAMKIT.host, SLAMKIT.port) as r:
                mapsync.write_lines(r, mapsync.WALL, walls)
                mapsync.write_lines(r, mapsync.TRACK, tracks)
                pois = mapsync.pois_from_project(proj, (r.call("getpois") or {}).get("payload") or {})
                res = r.call("setpois", {"payload": pois})
                if not isinstance(res, dict) or res.get("code") != 1:
                    raise RuntimeError(f"setpois: {res}")
            cur = save_current_from_slamkit()                       # Startkarte = genau dieser Stand
            ours = sum(1 for p in pois.values() if p["metadata"].get("group") == mapsync.GROUP)
            return {"ok": True, "walls": nw, "tracks": nt, "pois": ours, "map": cur, "grown": grown, "log": log}
        if path == "/api/slamkit/mapping" and method == "POST":     # Kartieren an/aus
            on = bool(self.body()["on"])
            set_mapping(SLAMKIT.host, SLAMKIT.port, on)
            MAPPING["on"] = on
            return {"on": on, "map": None if on else save_current_from_slamkit()}
        if path == "/api/stcm/import" and method == "POST":         # SlamkitStudio-Karte übernehmen
            import base64
            import mapsync
            b = self.body()
            p = map_path(b["name"])
            m, warn = mapsync.parse_stcm(base64.b64decode(b["data"]))
            m["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
            m["imported_from"] = b.get("filename")
            os.makedirs(MAPS, exist_ok=True)
            json.dump(m, open(p, "w", encoding="utf-8"))
            return {"ok": True, "name": b["name"], "warnings": warn, "docks": len(m["home_docks"]),
                    "walls": len(mapsync.segs_from_b64(m["walls"])), "tracks": len(mapsync.segs_from_b64(m["tracks"])), "pois": len(m["pois"]),
                    "size_m": [round(m["dimension_x"] * m["resolution"], 2), round(m["dimension_y"] * m["resolution"], 2)]}
        if path == "/api/slamkit/scan" and method == "GET":         # Lidar + Fahrschlauch vorn/hinten
            return scan_status()
        if path == "/api/slamkit/homedocks" and method == "GET":    # Ladestationen im Slamkit (nur lesen)
            from slamkit import RpcSession
            with RpcSession(SLAMKIT.host, SLAMKIT.port) as r:
                d = r.call("gethomedocks")
            return d if isinstance(d, list) else []
        if path == "/api/slamkit/map/clear" and method == "POST":   # Karte im Slamkit löschen, neu kartieren
            r = clear_map(SLAMKIT.host, SLAMKIT.port)
            set_current_map(None)
            return r
        if path == "/api/slamkit/map/save" and method == "POST":    # Karte vom Slamkit sichern
            name = self.body()["name"]
            p = map_path(name)
            m = fetch_map(SLAMKIT.host, SLAMKIT.port)
            m["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
            os.makedirs(MAPS, exist_ok=True)
            json.dump(m, open(p, "w", encoding="utf-8"))            # nur Sicherung – Startkarte bleibt
            return {"ok": True, "name": name, "size_m": [round(m["dimension_x"] * m["resolution"], 2),
                                                         round(m["dimension_y"] * m["resolution"], 2)]}
        if path.startswith("/api/slamkit/maps/"):                   # einzelne gesicherte Karte
            import base64
            p = map_path(path[len("/api/slamkit/maps/"):])
            if method == "GET":                                     # zum Bearbeiten: Zellen entpackt
                m = json.load(open(p, encoding="utf-8"))
                cells = rle_decode(m.pop("map_data"))
                return dict(m, cells=base64.b64encode(cells).decode())
            if method == "PUT":                                     # bearbeitete Karte speichern
                b = self.body()
                cells = base64.b64decode(b["cells"])
                if len(cells) != b["dimension_x"] * b["dimension_y"]:
                    raise ValueError("Kartengröße passt nicht zu den Zellen")
                m = {}
                src = b.get("edited_from")                          # Station, Wände, Spuren, POIs mitnehmen
                for f in (src, path[len("/api/slamkit/maps/"):]):
                    if f and os.path.exists(map_path(f)):
                        old = json.load(open(map_path(f), encoding="utf-8"))
                        m = {k: v for k, v in old.items() if k in ("home_docks", "walls", "tracks", "pois")}
                        break
                m.update({k: b[k] for k in ("dimension_x", "dimension_y", "real_x", "real_y", "resolution")})
                m["map_data"] = rle_encode(cells)
                m["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
                m["edited_from"] = b.get("edited_from")
                os.makedirs(MAPS, exist_ok=True)
                json.dump(m, open(p, "w", encoding="utf-8"))
                return {"ok": True}
        if path == "/api/slamkit/map/live" and method == "POST":    # bearbeitete Karte ins Slamkit
            import base64
            b = self.body()
            cells = base64.b64decode(b["cells"])
            if len(cells) != b["dimension_x"] * b["dimension_y"]:
                raise ValueError("Kartengröße passt nicht zu den Zellen")
            from slamkit import frame_map, put_map_keep_pose
            m = {k: b[k] for k in ("dimension_x", "dimension_y", "real_x", "real_y", "resolution")}
            m["map_data"] = rle_encode(cells)
            put_map_keep_pose(SLAMKIT.host, SLAMKIT.port, frame_map(m))    # Rahmen bleibt, Eckpunkte neu
            return {"ok": True, "map": save_current_from_slamkit()}
        if path == "/api/slamkit/map/send" and method == "POST":    # Karte ins Slamkit laden (überschreibt!)
            b = self.body()
            m = json.load(open(map_path(b["name"]), encoding="utf-8"))
            r = send_map(SLAMKIT.host, SLAMKIT.port, m, float(b.get("x", 0)), float(b.get("y", 0)),
                         yaw=float(b.get("yaw", 0)))
            set_current_map(b["name"])
            return r
        if path == "/api/version" and method == "GET":
            return {"version": code_version()}
        if path == "/api/defaults" and method == "GET":
            return DEFAULTS
        if path == "/api/sample" and method == "GET":
            return json.load(open(os.path.join(HERE, "sample_project.json"), encoding="utf-8"))
        if path == "/api/projects" and method == "GET":
            os.makedirs(PROJECTS, exist_ok=True)
            out = []
            for f in sorted(os.listdir(PROJECTS)):
                if f.endswith(".json"):
                    st = os.stat(os.path.join(PROJECTS, f))
                    out.append({"name": f[:-5], "modified": time.strftime("%d.%m.%Y %H:%M",
                                                                          time.localtime(st.st_mtime))})
            return out
        m = re.match(r"^/api/projects/(.+)$", path)
        if m:
            p = project_path(m.group(1))
            if method == "GET":
                if not os.path.exists(p):
                    return None
                return json.load(open(p, encoding="utf-8"))
            if method == "PUT":
                os.makedirs(PROJECTS, exist_ok=True)
                data = self.body()
                tmp = p + ".tmp"
                with open(tmp, "w", encoding="utf-8") as f:
                    json.dump(data, f, ensure_ascii=False, indent=1)
                os.replace(tmp, p)
                return {"ok": True}
            if method == "DELETE":
                if os.path.exists(p):
                    os.remove(p)
                return {"ok": True}
        if path == "/api/order" and method == "POST":
            return {"order": best_order(self.body())}
        if path == "/api/split" and method == "POST":
            b = self.body()
            return {"parts": split_area(b["boundary"], b.get("holes"), b["line"])}
        if path == "/api/plan" and method == "POST":
            t = time.perf_counter()
            project = self.body()
            plans = plan_variants(project)
            graph = build_return_graph(project)
            for p in plans:
                p["stats"]["return_max"] = longest_return(graph, p)   # Akku-Reserve abschätzen
                p["stats"]["compute_s"] = round(time.perf_counter() - t, 2)
            return {"variants": plans}
        if path == "/api/return" and method == "POST":
            b = self.body()
            return return_path(build_return_graph(b["project"]), b["point"])
        if path == "/api/simulate" and method == "POST":
            b = self.body()
            return simulate(b["plan"], b["area"], b.get("obstacles", []))
        if path == "/api/robot/recordings" and method == "POST":
            b = self.body()
            with RobotLink(b["host"], int(b["port"])) as r:
                return r.get_recordings()
        if path == "/api/robot/plan" and method == "POST":
            b = self.body()
            with RobotLink(b["host"], int(b["port"]), timeout=10) as r:
                plans = b.get("plans") or [b["plan"]]
                st = plans[0].get("settings", {})
                schedule = {k: int(st.get(k, DEFAULTS[k])) for k in
                            ('mow_every_days', 'turn_every_days', 'optional_every_days', 'optional_turn_every_days')}
                schedule.update({k: str(st.get(k, DEFAULTS[k])) for k in ("mow_time", "optional_time")})
                rg = robot_graph(build_return_graph(b["project"])) if b.get("project") else None
                return r.send_plans(plans, b.get("id") or time.strftime("%Y%m%d-%H%M%S"), schedule, rg)
        return None

    # ── HTTP ──────────────────────────────────────────────────────────────────
    def do_GET(self):
        path = urlparse(self.path).path
        if path.startswith("/api/"):
            return self.handle_api("GET")
        if path == "/":
            path = "/static/index.html"
        if path.startswith("/static/"):
            f = os.path.normpath(os.path.join(STATIC, path[len("/static/"):]))
            if f.startswith(STATIC) and os.path.isfile(f):
                ext = os.path.splitext(f)[1]
                return self.send(200, open(f, "rb").read(), TYPES.get(ext, "application/octet-stream"))
        self.send(404, {"error": "nicht gefunden"})

    def do_POST(self):
        self.handle_api("POST")

    def do_PUT(self):
        self.handle_api("PUT")

    def do_DELETE(self):
        self.handle_api("DELETE")


def main():
    sys.stdout.reconfigure(errors="replace")
    sys.stderr.reconfigure(errors="replace")
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
    host = sys.argv[2] if len(sys.argv) > 2 else "127.0.0.1"   # 0.0.0.0 = im ganzen Netz erreichbar
    srv = ThreadingHTTPServer((host, port), Handler)
    print(f"Mähplaner läuft: http://{host}:{port}  (Strg+C beendet)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
