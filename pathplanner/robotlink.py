"""
Verbindung PC ↔ Mähroboter (Teensy) über TCP.

Gleiche Rahmung wie das Slamware-Protokoll: JSON-Nachricht + b"\\n\\r\\n\\r\\n".
Anfrage  {"command": ..., "args": ..., "request_id": n}
Antwort  {"request_id": n, "result": {"code": 1, ...}}   (code != 1 = Fehler, "msg" erklärt)

Befehle (Roboter-Seite ist noch zu implementieren, siehe README.md):
  getrecordings          → {"dock_in_map": {x,y,yaw}, "areas": [...], "transits": [...]}
                           Koordinaten = Kartenkoordinaten minus Stationsposition
  plan_begin {id, variant, segments, lanes}   Übertragung einer Variante beginnt
                         variant "A"/"B": wöchentlich, Mährichtung wechselt um 90° –
                         gerade Kalenderwoche A, ungerade B.
                         variant "MA"/"MB": optionale Flächen, einmal im Monat als eigene
                         Fahrt – gerader Monat MA, ungerader MB
  plan_chunk {index, segs: [...]}    bis CHUNK Segmente in Kompaktform (s. compact_seg)
  plan_lanes {index, lanes: [...]}   Bahntabelle (für das Ausweichverhalten)
  plan_end   {id, variant, crc}      CRC32 über alle Chunk-Nutzdaten → Roboter bestätigt
  setschedule {mow_every_days, turn_every_days, optional_every_days, optional_turn_every_days,
               mow_time, optional_time}   Startzeiten "HH:MM" Ortszeit
                         Zeitplan je Plangruppe: regelmäßig (A/B) alle mow_every_days Tage mähen,
                         Richtung A↔B alle turn_every_days Tage wechseln; optional (MA/MB) alle
                         optional_every_days Tage als eigene Fahrt, Richtung MA↔MB alle
                         optional_turn_every_days Tage. Start um mow_time bzw. optional_time;
                         läuft noch ein Plan, startet der nächste direkt im Anschluss
  rg_begin {nodes, areas, transits}  Rückweg-Netz (Akku leer → zur Station, nur in Flächen/auf Wegen)
  rg_area  {index, rings}            Ränder einer Fläche (für die Sichtprüfung)
  rg_transit {index, points}         Verbindungsweg
  rg_nodes {index, nodes: [[x, y, fläche, nächster, restweg], ...]}
  rg_end   {crc}                     siehe returns.py für den Algorithmus auf dem Roboter
"""

import json
import socket
import zlib

DELIM = b"\n\r\n\r\n"
CHUNK = 40
KINDS = ["lane", "turn", "headland", "transfer", "transit", "transit_unverified", "pivot", "fill"]


def compact_seg(s):
    """Segment → kurze Liste. Flags: Bit0 = mähen. Art als Index in KINDS."""
    k = KINDS.index(s["k"]) if s["k"] in KINDS else len(KINDS)
    f = 1 if s["mow"] else 0
    lane = s.get("lane", "")
    if s["t"] == "L":
        return ["L", k, f, s["x0"], s["y0"], s["x1"], s["y1"], lane]
    if s["t"] == "A":
        return ["A", k, f, s["cx"], s["cy"], s["r"], s["a0"], s["da"], lane]
    return ["P", k, f, s["x"], s["y"], s["h0"], s["h1"], lane]


def compact_lane(l):
    return [l["id"], l["area"], l["scan"], round(l["angle"], 6), round(l["y"], 4),
            round(l["xa"], 4), round(l["xb"], 4), l["order"], l["dir"]]


class RobotLink:
    def __init__(self, host, port, timeout=5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf = b""
        self.rid = 0

    def close(self):
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    def call(self, command, args=None):
        self.rid += 1
        msg = json.dumps({"command": command, "args": args, "request_id": self.rid},
                         separators=(",", ":")).encode()
        self.sock.sendall(msg + DELIM)
        while True:
            while DELIM not in self.buf:
                data = self.sock.recv(65536)
                if not data:
                    raise ConnectionError("Roboter hat die Verbindung geschlossen")
                self.buf += data
            raw, self.buf = self.buf.split(DELIM, 1)
            resp = json.loads(raw)
            if resp.get("request_id") != self.rid:
                continue
            res = resp.get("result") or {}
            if res.get("code") != 1:
                raise RuntimeError(f"{command}: Roboter meldet Fehler {res.get('code')}: {res.get('msg', '')}")
            return res

    def get_recordings(self):
        return self.call("getrecordings")

    def send_return_graph(self, rg):
        crc = 0

        def put(cmd, args, payload):
            nonlocal crc
            crc = zlib.crc32(json.dumps(payload, separators=(",", ":")).encode(), crc)
            self.call(cmd, args)

        self.call("rg_begin", {"nodes": len(rg["nodes"]), "areas": len(rg["areas"]), "transits": len(rg["transits"])})
        for i, rings in enumerate(rg["areas"]):
            put("rg_area", {"index": i, "rings": rings}, rings)
        for i, pts in enumerate(rg["transits"]):
            put("rg_transit", {"index": i, "points": pts}, pts)
        for i in range(0, len(rg["nodes"]), CHUNK):
            part = rg["nodes"][i:i + CHUNK]
            put("rg_nodes", {"index": i, "nodes": part}, part)
        return self.call("rg_end", {"crc": crc})

    def send_plans(self, plans, plan_id, schedule=None, return_graph=None):
        """Alle Varianten nacheinander übertragen, danach Zeitplan und Rückweg-Netz."""
        out = [self.send_plan(p, plan_id) for p in plans]
        res = out[-1]["robot"]
        if schedule:
            res = self.call("setschedule", schedule)
        if return_graph:
            self.send_return_graph(return_graph)
        return {"variants": [o["variant"] for o in out], "segments": sum(o["segments"] for o in out),
                "lanes": sum(o["lanes"] for o in out), "schedule": schedule, "robot": res}

    def send_plan(self, plan, plan_id):
        segs = [compact_seg(s) for s in plan["segments"]]
        lanes = [compact_lane(l) for l in plan["lanes"]]
        crc = 0
        variant = plan.get("variant", "A")
        self.call("plan_begin", {"id": plan_id, "variant": variant, "segments": len(segs), "lanes": len(lanes)})
        for i in range(0, len(segs), CHUNK):
            part = segs[i:i + CHUNK]
            crc = zlib.crc32(json.dumps(part, separators=(",", ":")).encode(), crc)
            self.call("plan_chunk", {"index": i, "segs": part})
        for i in range(0, len(lanes), CHUNK):
            part = lanes[i:i + CHUNK]
            crc = zlib.crc32(json.dumps(part, separators=(",", ":")).encode(), crc)
            self.call("plan_lanes", {"index": i, "lanes": part})
        res = self.call("plan_end", {"id": plan_id, "variant": variant, "crc": crc})
        return {"variant": variant, "segments": len(segs), "lanes": len(lanes), "crc": crc, "robot": res}
