#!/usr/bin/env python3
"""
Test-Gegenstelle: verhält sich wie der Mähroboter (robotlink-Protokoll), solange die
Teensy-Seite noch nicht existiert.

  python fake_robot.py [port] [projekt.json]

getrecordings liefert Flächen/Wege aus der Projektdatei (Standard: sample_project.json),
empfangene Pläne werden geprüft (Anzahl, CRC) und nach <temp>/fake_robot_plan.json geschrieben.
"""

import json
import os
import socket
import sys
import tempfile
import threading
import zlib

from robotlink import DELIM

HERE = os.path.dirname(os.path.abspath(__file__))


def serve(conn, project):
    buf = b""
    state, rg = {}, {}
    with conn:
        while True:
            data = conn.recv(65536)
            if not data:
                return
            buf += data
            while DELIM in buf:
                raw, buf = buf.split(DELIM, 1)
                req = json.loads(raw)
                cmd, args = req.get("command"), req.get("args") or {}
                res = {"code": 1}
                if cmd == "getrecordings":
                    res.update({"dock_in_map": project.get("dock", {"x": 0, "y": 0, "yaw": 0}),
                                "areas": [{k: a[k] for k in ("id", "name", "boundary", "holes") if k in a}
                                          for a in project.get("areas", [])],
                                "transits": project.get("transits", [])})
                elif cmd == "plan_begin":
                    state = {"id": args["id"], "variant": args.get("variant", "A"), "n": args["segments"],
                             "nl": args["lanes"], "segs": [], "lanes": [], "crc": 0}
                elif cmd == "plan_chunk":
                    state["segs"] += args["segs"]
                    state["crc"] = zlib.crc32(json.dumps(args["segs"], separators=(",", ":")).encode(), state["crc"])
                elif cmd == "plan_lanes":
                    state["lanes"] += args["lanes"]
                    state["crc"] = zlib.crc32(json.dumps(args["lanes"], separators=(",", ":")).encode(), state["crc"])
                elif cmd == "plan_end":
                    ok = (len(state["segs"]) == state["n"] and len(state["lanes"]) == state["nl"]
                          and state["crc"] == args["crc"])
                    if ok:
                        out = os.path.join(tempfile.gettempdir(), f"fake_robot_plan_{state['variant']}.json")
                        json.dump(state, open(out, "w", encoding="utf-8"))
                        res["msg"] = f"Plan {state['variant']} gespeichert ({len(state['segs'])} Segmente) -> {out}"
                        print(res["msg"])
                    else:
                        res = {"code": -2, "msg": "Anzahl oder CRC stimmt nicht"}
                elif cmd == "rg_begin":
                    rg = {"n": args, "areas": [], "transits": [], "nodes": [], "crc": 0}
                elif cmd in ("rg_area", "rg_transit", "rg_nodes"):
                    key, field = {"rg_area": ("areas", "rings"), "rg_transit": ("transits", "points"),
                                  "rg_nodes": ("nodes", "nodes")}[cmd]
                    if key == "nodes":
                        rg[key] += args[field]
                    else:
                        rg[key].append(args[field])
                    rg["crc"] = zlib.crc32(json.dumps(args[field], separators=(",", ":")).encode(), rg["crc"])
                elif cmd == "rg_end":
                    if rg["crc"] != args["crc"] or len(rg["nodes"]) != rg["n"]["nodes"]:
                        res = {"code": -2, "msg": "Rückweg-Netz: Anzahl oder CRC stimmt nicht"}
                    else:
                        out = os.path.join(tempfile.gettempdir(), "fake_robot_returns.json")
                        json.dump(rg, open(out, "w", encoding="utf-8"))
                        res["msg"] = f"Rückweg-Netz gespeichert ({len(rg['nodes'])} Knoten)"
                        print(res["msg"])
                elif cmd == "setschedule":
                    res["msg"] = (f"Zeitplan: regelmäßig alle {args['mow_every_days']} Tage um {args.get('mow_time', '?')} "
                                  f"(Richtung alle {args['turn_every_days']} Tage), optional alle "
                                  f"{args['optional_every_days']} Tage um {args.get('optional_time', '?')} "
                                  f"(Richtung alle {args.get('optional_turn_every_days', '?')} Tage)")
                    print(res["msg"])
                else:
                    res = {"code": -1, "msg": f"unbekannter Befehl {cmd}"}
                reply = json.dumps({"request_id": req.get("request_id"), "result": res}).encode()
                conn.sendall(reply + DELIM)


def main():
    sys.stdout.reconfigure(errors="replace")
    sys.stderr.reconfigure(errors="replace")
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 4500
    path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "sample_project.json")
    project = json.load(open(path, encoding="utf-8"))
    srv = socket.create_server(("127.0.0.1", port))
    print(f"Test-Roboter auf 127.0.0.1:{port} (Daten: {path})")
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=serve, args=(conn, project), daemon=True).start()


if __name__ == "__main__":
    main()
