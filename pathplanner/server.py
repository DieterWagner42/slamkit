#!/usr/bin/env python3
"""
Mähplaner – Web-Oberfläche + Planungs-Server.

  pip install shapely
  python server.py [port]          → http://127.0.0.1:8080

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
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"Mähplaner läuft: http://127.0.0.1:{port}  (Strg+C beendet)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
