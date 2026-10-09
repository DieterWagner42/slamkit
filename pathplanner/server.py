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
from slamkit import SlamkitPoller, clear_map, fetch_map, rle_decode, rle_encode, send_map, write_json  # noqa: E402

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
            self.send(400, {"error": str(e)})
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self.send(500, {"error": f"{type(e).__name__}: {e}"})

    # ── Routen ────────────────────────────────────────────────────────────────
    def route(self, method, path):
        if path == "/api/slamkit" and method == "GET":
            return SLAMKIT.status()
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
            with RpcSession(SLAMKIT.host, SLAMKIT.port) as r:
                mapsync.write_lines(r, mapsync.WALL, walls)
                mapsync.write_lines(r, mapsync.TRACK, tracks)
                pois = mapsync.pois_from_project(proj, (r.call("getpois") or {}).get("payload") or {})
                res = r.call("setpois", {"payload": pois})
                if not isinstance(res, dict) or res.get("code") != 1:
                    raise RuntimeError(f"setpois: {res}")
            cur = update_current_lines(walls, tracks, pois)
            ours = sum(1 for p in pois.values() if p["metadata"].get("group") == mapsync.GROUP)
            return {"ok": True, "walls": nw, "tracks": nt, "pois": ours, "map": cur}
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
            json.dump(m, open(p, "w", encoding="utf-8"))
            set_current_map(name)                                   # das ist jetzt die Karte im Slamkit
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
                m = {k: b[k] for k in ("dimension_x", "dimension_y", "real_x", "real_y", "resolution")}
                m["map_data"] = rle_encode(cells)
                m["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
                m["edited_from"] = b.get("edited_from")
                os.makedirs(MAPS, exist_ok=True)
                json.dump(m, open(p, "w", encoding="utf-8"))
                return {"ok": True}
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
