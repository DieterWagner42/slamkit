"""
Rückweg zur Ladestation von jedem beliebigen Punkt aus (Akku leer).

Regel: Der Roboter fährt nur innerhalb der Flächen oder auf den Verbindungswegen.

Der PC baut ein Rückweg-Netz und überträgt es an den Roboter:
  - Knoten: Eckpunkte des Sichtbarkeitsgraphen jeder Fläche, Punkte der Verbindungswege,
    Übergabepunkte (Wege-Enden, gemeinsame Flächenkanten) und die Station.
  - Kanten: gerade Verbindungen innerhalb einer Fläche, die die Fläche nicht verlassen;
    Teilstücke der Verbindungswege; kurze Anschlüsse an Station und Wege-Enden.
  - Für jeden Knoten vorberechnet (Dijkstra ab Station): Restweg zur Station und nächster Knoten.

Auf dem Roboter (return_path): Fläche bestimmen, in der er steht → unter den Knoten dieser
Fläche, die er in gerader Linie innerhalb der Fläche erreicht, den mit kleinstem
(Abstand + Restweg) wählen → den "nächster Knoten"-Zeigern bis zur Station folgen.
Auf einem Verbindungsweg: zum günstigeren der beiden Nachbarpunkte des Wegs.
Die Sichtprüfung braucht nur Punkt-in-Polygon und Strecke-schneidet-Kante – das kann der Teensy.
"""

import heapq
import math

from shapely.geometry import LineString, Point
from shapely.ops import nearest_points

from planner import VisGraph, build_graph, clean_area, polys, settings_of

DOCK = 0


def build_return_graph(project):
    st = settings_of(project)
    tol = st["attach_tol"]
    areas = {a["id"]: a for a in project.get("areas", [])}
    areas_g = {aid: g for aid, a in areas.items() if (g := clean_area(a, st, [])) is not None}
    vis = {aid: VisGraph(g) for aid, g in areas_g.items()}

    nodes = [{"x": 0.0, "y": 0.0, "area": None, "transit": None}]       # 0 = Station
    adj = [[]]

    def add_node(pt, area=None, transit=None):
        nodes.append({"x": float(pt[0]), "y": float(pt[1]), "area": area, "transit": transit})
        adj.append([])
        return len(nodes) - 1

    def link(i, j):
        d = math.dist((nodes[i]["x"], nodes[i]["y"]), (nodes[j]["x"], nodes[j]["y"]))
        adj[i].append((j, d))
        adj[j].append((i, d))

    # Knoten je Fläche (Sichtbarkeitsgraph) + Kanten
    area_nodes = {}
    for aid, vg in vis.items():
        ids = [add_node(p, area=aid) for p in vg.nodes]
        area_nodes[aid] = ids
        for i, nbrs in enumerate(vg.adj):
            for j, _ in nbrs:
                if i < j:
                    link(ids[i], ids[j])

    def attach_in_area(aid, pt):
        """Neuen Knoten für pt in Fläche aid anlegen und mit allen sichtbaren Knoten verbinden."""
        vg = vis[aid]
        q = vg.pull(pt if vg.psafe.covers(Point(pt)) else nearest_points(areas_g[aid], Point(pt))[0].coords[0])
        k = add_node(q, area=aid)
        for n in area_nodes[aid]:
            if vg.visible(q, (nodes[n]["x"], nodes[n]["y"])):
                link(k, n)
        area_nodes[aid].append(k)
        return k

    # Verbindungen laut Flächengraph (Wege, Station direkt, angrenzende Flächen)
    for a, b, pts, L, kind in build_graph(project, areas_g, st, []):
        if kind == "direkt":                       # Station liegt an Fläche b
            link(DOCK, attach_in_area(b, (0.0, 0.0)))
        elif kind == "angrenzend":
            q = pts[0]
            link(attach_in_area(a, q), attach_in_area(b, q))
        else:                                      # Verbindungsweg a → b
            ids = [add_node(p, transit=kind) for p in pts]
            for i in range(len(ids) - 1):
                link(ids[i], ids[i + 1])
            for end, node in ((ids[0], a), (ids[-1], b)):
                if node == "dock":
                    link(DOCK, end)
                else:
                    link(end, attach_in_area(node, (nodes[end]["x"], nodes[end]["y"])))

    # Dijkstra ab Station: Restweg + nächster Knoten Richtung Station
    cost = [math.inf] * len(nodes)
    nxt = [-1] * len(nodes)
    cost[DOCK] = 0.0
    pq = [(0.0, DOCK)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > cost[u]:
            continue
        for v, w in adj[u]:
            if d + w < cost[v]:
                cost[v] = d + w
                nxt[v] = u
                heapq.heappush(pq, (d + w, v))
    for i, n in enumerate(nodes):
        n["cost"] = round(cost[i], 3) if cost[i] < math.inf else None
        n["next"] = nxt[i]
        n["x"], n["y"] = round(n["x"], 3), round(n["y"], 3)

    rings = {aid: [[[round(x, 3), round(y, 3)] for x, y in r.coords]
                   for p in polys(g) for r in [p.exterior, *p.interiors]]
             for aid, g in areas_g.items()}
    transits = [{"name": t.get("name") or t.get("id"), "points": t["points"]}
                for t in project.get("transits", []) or [] if len(t.get("points", [])) >= 2]
    yaw = float((project.get("dock") or {}).get("yaw") or 0.0)
    ud = float(st.get("undock_distance", 0.6))
    dock = {"approach": [round(ud * math.cos(yaw), 3), round(ud * math.sin(yaw), 3)],   # Vorplatz
            "heading_in": round(math.atan2(-math.sin(yaw), -math.cos(yaw)), 4)}       # vorwärts hinein
    return {"nodes": nodes, "areas": rings, "transits": transits, "attach_tol": tol, "dock": dock,
            "_vis": vis, "_areas_g": areas_g}


def return_path(graph, p, tol=0.3):
    """Rückweg von Punkt p zur Station. Rückgabe: {"path": [[x,y],...], "length": m} oder {"error"}."""
    nodes = graph["nodes"]
    p = (float(p[0]), float(p[1]))

    def chain(start):
        out, i = [], start
        while i != -1:
            out.append([nodes[i]["x"], nodes[i]["y"]])
            if i == DOCK:
                break
            i = nodes[i]["next"]
        return out

    best = None
    # 1) Fläche, in der der Roboter steht (oder knapp daneben)
    areas_g = graph["_areas_g"]
    here = [(g.distance(Point(p)), aid) for aid, g in areas_g.items() if g.distance(Point(p)) <= tol]
    for _, aid in sorted(here):
        vg = graph["_vis"][aid]
        q = vg.pull(p)
        for i, n in enumerate(nodes):
            if n["area"] != aid or n["cost"] is None:
                continue
            if vg.visible(q, (n["x"], n["y"])):
                c = math.dist(p, q) + math.dist(q, (n["x"], n["y"])) + n["cost"]
                if best is None or c < best[0]:
                    best = (c, i, [list(p)] + ([list(q)] if math.dist(p, q) > 1e-6 else []))
        if best:
            break
    # 2) auf einem Verbindungsweg: zum günstigeren Nachbarpunkt
    if best is None:
        for i, n in enumerate(nodes):
            if n["transit"] is None or n["cost"] is None or n["next"] == -1:
                continue
            j = n["next"]
            if nodes[j]["transit"] != n["transit"] and j != DOCK:
                continue
            seg = LineString([(n["x"], n["y"]), (nodes[j]["x"], nodes[j]["y"])])
            if seg.distance(Point(p)) <= tol:
                c = math.dist(p, (nodes[j]["x"], nodes[j]["y"])) + nodes[j]["cost"]
                if best is None or c < best[0]:
                    best = (c, j, [list(p)])
    if best is None:
        return {"error": "Punkt liegt weder in einer Fläche noch auf einem Verbindungsweg"}
    path = best[2] + chain(best[1])
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    return {"path": [[round(x, 3), round(y, 3)] for x, y in path], "length": round(length, 2)}


def robot_graph(graph):
    """Kompakte Form für den Roboter: Knoten [x, y, flächen_index, nächster, restweg] + Ränder."""
    ids = list(graph["areas"])
    idx = {aid: i for i, aid in enumerate(ids)}
    return {
        "areas": [graph["areas"][aid] for aid in ids],
        "nodes": [[n["x"], n["y"], idx.get(n["area"], -1), n["next"], n["cost"] if n["cost"] is not None else -1]
                  for n in graph["nodes"]],
        "transits": [t["points"] for t in graph["transits"]],
        # Andocken: zum Vorplatz, auf heading_in drehen, vorwärts nach (0, 0)
        "dock": graph.get("dock"),
    }


def longest_return(graph, plan, samples=120):
    """Längster Rückweg über Stichproben entlang des Plans (für die Akku-Reserve)."""
    from geom import seg_end_pose
    segs = [s for s in plan["segments"] if s["t"] != "P"]
    if not segs:
        return None
    step = max(1, len(segs) // samples)
    worst = None
    for s in segs[::step]:
        x, y, _ = seg_end_pose(s)
        r = return_path(graph, (x, y))
        if "length" in r and (worst is None or r["length"] > worst[0]):
            worst = (r["length"], [round(x, 2), round(y, 2)])
    return {"length_m": worst[0], "at": worst[1]} if worst else None
