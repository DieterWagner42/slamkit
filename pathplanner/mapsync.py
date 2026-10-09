"""
Flächen und Wege des Planers ↔ virtuelle Wände und Spuren im Slamkit (beide Richtungen),
dazu der Import von SlamkitStudio-Karten (.stcm).

Abbildung:
  Fläche (Außenrand)       geschlossene Kette virtueller Wände
  Sperrzone in der Fläche  geschlossene Wandkette INNERHALB einer Fläche (Verschachtelung ungerade)
  Verbindungsweg           Kette virtueller Spuren (jede Spur ist im Slamkit ein gerades Stück)
  Station                  HomeDock
Namen, Bahnwinkel, Streifen, Reihenfolge, Einstellungen und Zeitplan bleiben im Projekt. Beim
Übernehmen aus dem Slamkit werden sie über die Lage zugeordnet (Flächen: Überdeckung, Wege: Abstand).

Linien im Slamkit: getlines/addlines/clearlines {"usage": "virtual_wall" | "virtual_track"},
"lines" = Slamtec-RLE + Base64 von Sätzen zu 20 Byte <x1 y1 x2 y2 float32, id uint32>. Die IDs
vergibt das Slamkit selbst – Zusammengehörigkeit ergibt sich deshalb nur aus der Geometrie.

Planer-Koordinaten = Slamware-Karte minus Lage der Station (dock_in_map), Achsen parallel.
"""
import base64
import struct
import time

from shapely.geometry import LineString, Polygon
from shapely.validation import make_valid

from slamkit import rle_decode, rle_encode

WALL, TRACK = "virtual_wall", "virtual_track"
SNAP = 0.06          # Enden näher als 6 cm gelten als verbunden (Studio lässt 1–2 cm Lücken)
MIN_AREA = 0.05      # kleinere geschlossene Ketten sind keine Fläche (m²)


# ── Linien kodieren ───────────────────────────────────────────────────────────

def segs_from_b64(b64):
    if not b64:
        return []
    d = rle_decode(b64)
    return [struct.unpack_from("<ffff", d, i) for i in range(0, len(d) - 19, 20)]


def segs_to_b64(segs):
    return rle_encode(b"".join(struct.pack("<ffffI", *s, i) for i, s in enumerate(segs)))


def read_lines(r, usage):
    x = r.call("getlines", {"usage": usage})
    return x.get("lines", "") if isinstance(x, dict) and x.get("code") == 1 else ""


def write_lines(r, usage, b64):
    """Alle Linien dieser Art ersetzen."""
    res = r.call("clearlines", {"usage": usage})
    if not isinstance(res, dict) or res.get("code") != 1:
        raise RuntimeError(f"clearlines {usage}: {res}")
    if b64:
        res = r.call("addlines", {"usage": usage, "lines": b64})
        if not isinstance(res, dict) or res.get("code") != 1:
            raise RuntimeError(f"addlines {usage}: {res}")


# ── Ketten bilden ─────────────────────────────────────────────────────────────

def chains(segs, snap=SNAP):
    """Einzelstücke → (geschlossene Ringe, offene Linienzüge), jeweils Punktlisten."""
    pts, ids = [], []

    def node(p):
        for i, q in enumerate(pts):
            if (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 <= snap * snap:
                return i
        pts.append(p)
        return len(pts) - 1

    edges = []
    for x1, y1, x2, y2 in segs:
        a, b = node((x1, y1)), node((x2, y2))
        if a != b:
            edges.append((a, b))
    adj = {}
    for k, (a, b) in enumerate(edges):
        adj.setdefault(a, []).append(k)
        adj.setdefault(b, []).append(k)
    used = [False] * len(edges)

    def walk(start, k):
        path, cur = [start], start
        while True:
            used[k] = True
            a, b = edges[k]
            cur = b if a == cur else a
            path.append(cur)
            if len(adj[cur]) != 2:
                return path
            nxt = [e for e in adj[cur] if not used[e]]
            if not nxt:
                return path
            k = nxt[0]

    rings, lines = [], []
    for n, ks in adj.items():                 # offene Züge: an Enden/Verzweigungen beginnen
        if len(ks) != 2:
            for k in ks:
                if not used[k]:
                    lines.append(walk(n, k))
    for k in range(len(edges)):               # Rest sind geschlossene Ringe
        if not used[k]:
            p = walk(edges[k][0], k)
            (rings if p[0] == p[-1] else lines).append(p)
    rings = [[pts[i] for i in r[:-1]] for r in rings]
    lines = [[pts[i] for i in ln] for ln in lines]
    return rings, lines


def _clean(coords, closed):
    """Gerade Zwischenpunkte (z. B. Knoten an gemeinsamen Kanten) entfernen (2 mm), auf mm runden."""
    g = (Polygon(coords) if closed else LineString(coords)).simplify(0.002, preserve_topology=True)
    c = list(g.exterior.coords)[:-1] if closed else list(g.coords)
    return [[round(x, 3), round(y, 3)] for x, y in c]


# ── Slamkit → Planer ──────────────────────────────────────────────────────────

def snap_ends(segs, snap=SNAP):
    """Linienenden, die näher als `snap` beieinander liegen, auf einen gemeinsamen Punkt legen."""
    pts = []

    def rep(p):
        for q in pts:
            if (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 <= snap * snap:
                return q
        pts.append(p)
        return p
    out = []
    for x1, y1, x2, y2 in segs:
        a, b = rep((x1, y1)), rep((x2, y2))
        if a != b:
            out.append((a[0], a[1], b[0], b[1]))
    return out


def shapes_from_lines(walls_b64, tracks_b64, dx, dy):
    """Wände/Spuren (Kartenkoordinaten) → Flächen mit Sperrzonen und Wege (Planer-Koordinaten)."""
    warn = []
    sh = lambda s: (s[0] - dx, s[1] - dy, s[2] - dx, s[3] - dy)
    # Wandnetz → Flächen: Enden zusammenziehen, an Lücken bis SNAP an Linien heften, alle Kreuzungen
    # zu Knoten machen und die umschlossenen Flächen bilden (polygonize). So entstehen auch geteilte
    # Flächen mit gemeinsamen Kanten (1a/1b/1c) und Trennlinien quer durch eine Fläche.
    from shapely.geometry import MultiLineString
    from shapely.ops import polygonize_full, snap, unary_union
    segs = snap_ends([sh(s) for s in segs_from_b64(walls_b64)])
    faces, n_open = [], 0
    if segs:
        ml = MultiLineString([[(a, b), (c, d)] for a, b, c, d in segs])
        ml = snap(ml, ml, SNAP)
        polys, dangles, cuts, invalid = polygonize_full(unary_union(ml))
        faces = [f for f in polys.geoms if f.area >= MIN_AREA]
        n_open = len(dangles.geoms) + len(cuts.geoms) + len(invalid.geoms)
    if n_open:
        warn.append(f"{n_open} nicht geschlossene Wandstück(e) ignoriert")
    shells = [Polygon(f.exterior) for f in faces]
    out_areas = []
    for i, f in enumerate(faces):              # Tiefe = Anzahl umschließender Flächen: gerade = Fläche
        pt = f.representative_point()
        depth = sum(1 for j, sh_ in enumerate(shells) if j != i and sh_.contains(pt))
        if depth % 2 == 0:
            out_areas.append({"boundary": _clean(list(f.exterior.coords)[:-1], True),
                              "holes": [_clean(list(h.coords)[:-1], True) for h in f.interiors]})
    _, track_lines = chains([sh(s) for s in segs_from_b64(tracks_b64)])
    rings_t, _ = chains([sh(s) for s in segs_from_b64(tracks_b64)])
    if rings_t:
        warn.append(f"{len(rings_t)} geschlossene Spur-Kette(n) ignoriert")
    out_transits = [{"points": _clean(ln, False)} for ln in track_lines if len(ln) >= 2]
    return out_areas, out_transits, warn


def merge(project, areas, transits):
    """Neue Geometrie ins Projekt übernehmen, Eigenschaften über die Lage zuordnen."""
    rep = {"areas_kept": 0, "areas_new": 0, "areas_removed": [], "transits_kept": 0,
           "transits_new": 0, "transits_removed": [], "holes": 0}
    old = list(project.get("areas", []))
    old_polys = []
    for a in old:
        try:
            old_polys.append(make_valid(Polygon(a["boundary"], a.get("holes") or [])))
        except Exception:  # noqa: BLE001
            old_polys.append(None)
    used, new_areas = set(), []
    for a in areas:
        p = Polygon(a["boundary"])
        best, best_iou = None, 0.5
        for i, q in enumerate(old_polys):
            if i in used or q is None:
                continue
            inter = p.intersection(q).area
            iou = inter / max(1e-9, p.union(q).area)
            if iou > best_iou:
                best, best_iou = i, iou
        rep["holes"] += len(a["holes"])
        if best is not None:
            used.add(best)
            new_areas.append((best, dict(old[best], boundary=a["boundary"], holes=a["holes"])))
            rep["areas_kept"] += 1
        else:
            new_areas.append((len(old) + len(new_areas), {
                "id": "a" + format(int(time.time() * 1000) % 10 ** 9 + len(new_areas), "x"),
                "name": f"Fläche {len(old) + rep['areas_new'] + 1}", "boundary": a["boundary"],
                "holes": a["holes"], "lane_angle": None, "drawn": True}))
            rep["areas_new"] += 1
    rep["areas_removed"] = [old[i].get("name") or old[i].get("id") for i in range(len(old)) if i not in used]
    new_areas.sort(key=lambda t: t[0])                 # bisherige Reihenfolge beibehalten

    old_t = list(project.get("transits", []))
    used_t, new_t = set(), []
    for t in transits:
        ln = LineString(t["points"])
        best, best_d = None, 0.5
        for i, o in enumerate(old_t):
            if i in used_t or len(o.get("points", [])) < 2:
                continue
            d = ln.hausdorff_distance(LineString(o["points"]))
            if d < best_d:
                best, best_d = i, d
        pts = t["points"]
        if best is not None:
            used_t.add(best)
            o = old_t[best]["points"]                  # Richtung wie bisher
            if (pts[0][0] - o[0][0]) ** 2 + (pts[0][1] - o[0][1]) ** 2 > (pts[-1][0] - o[0][0]) ** 2 + (pts[-1][1] - o[0][1]) ** 2:
                pts = pts[::-1]
            new_t.append(dict(old_t[best], points=pts))
            rep["transits_kept"] += 1
        else:
            new_t.append({"id": "t" + format(int(time.time() * 1000) % 10 ** 9 + len(new_t), "x"),
                          "name": f"Weg {len(old_t) + rep['transits_new'] + 1}", "points": pts})
            rep["transits_new"] += 1
    rep["transits_removed"] = [old_t[i].get("name") or old_t[i].get("id") for i in range(len(old_t)) if i not in used_t]
    return dict(project, areas=[a for _, a in new_areas], transits=new_t), rep


# ── Planer → Slamkit ──────────────────────────────────────────────────────────

def lines_from_project(project):
    """Flächen (Rand + Sperrzonen) → Wände, Wege → Spuren; jeweils RLE/Base64 in Kartenkoordinaten."""
    d = project.get("dock_in_map") or {"x": 0, "y": 0}
    dx, dy = d["x"], d["y"]
    walls, tracks = [], []
    for a in project.get("areas", []):
        for ring in [a["boundary"]] + list(a.get("holes") or []):
            for i in range(len(ring)):
                p, q = ring[i], ring[(i + 1) % len(ring)]
                walls.append((p[0] + dx, p[1] + dy, q[0] + dx, q[1] + dy))
    for t in project.get("transits", []):
        pts = t.get("points", [])
        for p, q in zip(pts, pts[1:]):
            tracks.append((p[0] + dx, p[1] + dy, q[0] + dx, q[1] + dy))
    return segs_to_b64(walls), segs_to_b64(tracks), len(walls), len(tracks)


# ── SlamkitStudio-Karte (.stcm) ───────────────────────────────────────────────

def _pose_records(b, count):
    """pose-map: je Satz uint16+Name, 1 Byte, x y yaw (float32), 1 Byte, uint16 Anzahl Metadaten,
    je Eintrag uint16+Schlüssel, uint16+Wert (HomeDock und POIs gleich aufgebaut)."""
    k, out = 0, []
    for _ in range(count):
        nl = struct.unpack_from("<H", b, k)[0]
        name = b[k + 2:k + 2 + nl].decode(errors="replace")
        k += 2 + nl + 1
        x, y, yaw = struct.unpack_from("<fff", b, k)
        k += 12 + 1
        nm = struct.unpack_from("<H", b, k)[0]
        k += 2
        md = {}
        for _ in range(nm):
            kl = struct.unpack_from("<H", b, k)[0]
            key = b[k + 2:k + 2 + kl].decode(errors="replace")
            k += 2 + kl
            vl = struct.unpack_from("<H", b, k)[0]
            md[key] = b[k + 2:k + 2 + vl].decode(errors="replace")
            k += 2 + vl
        out.append((name, {"x": x, "y": y, "yaw": yaw, "z": 0, "pitch": 0, "roll": 0}, md))
    return out


def parse_stcm(data):
    """STCM → Karte im Format der gesicherten Karten (map_data RLE/Base64, home_docks, walls, tracks).
    Aufbau: 'STCM', 8 Byte Version, uint32 Ebenen, uint16 (0); je Ebene uint32 Größe (inkl. sich
    selbst), uint16 Anzahl Schlüssel/Wert (je uint16-Länge + Text), dann Binärteil."""
    if data[:4] != b"STCM":
        raise ValueError("Keine STCM-Datei")
    n_layers = struct.unpack_from("<I", data, 12)[0]
    i, layers = 18, []
    for _ in range(n_layers):
        size = struct.unpack_from("<I", data, i)[0]
        j = i + 4
        n = struct.unpack_from("<H", data, j)[0]
        j += 2
        kv = {}
        for _ in range(n):
            kl = struct.unpack_from("<H", data, j)[0]
            key = data[j + 2:j + 2 + kl].decode()
            j += 2 + kl
            vl = struct.unpack_from("<H", data, j)[0]
            kv[key] = data[j + 2:j + 2 + vl].decode(errors="replace")
            j += 2 + vl
        layers.append((kv, data[j:i + size]))
        i += size
    out, warn = {"home_docks": [], "walls": "", "tracks": "", "pois": {}}, []
    for kv, b in layers:
        usage, typ = kv.get("usage", ""), kv.get("type", "")
        if "grid-map" in typ and usage == "explore":
            w, h = int(kv["dimension_width"]), int(kv["dimension_height"])
            if len(b) != w * h:
                raise ValueError(f"Rasterkarte: {len(b)} Byte statt {w}×{h}")
            out.update(dimension_x=w, dimension_y=h, real_x=float(kv["origin_x"]), real_y=float(kv["origin_y"]),
                       resolution=float(kv["resolution_x"]), map_data=rle_encode(b))
        elif usage == "home_dock_pose":
            for name, pose, md in _pose_records(b, int(kv.get("count", 0))):
                out["home_docks"].append({"flags": 0, "metadata": md or {"display_name": name}, "name": name,
                                          "tags": [], "pose": pose})
        elif usage == "point_of_interest":
            out["pois"] = {name: {"flags": 0, "metadata": md, "name": name, "tags": [], "pose": pose}
                           for name, pose, md in _pose_records(b, int(kv.get("count", 0)))}
        elif usage in ("virtual_walls", "virtual_tracks"):
            segs, k = [], 0
            try:
                for _ in range(int(kv.get("count", 0))):
                    nl = struct.unpack_from("<H", b, k)[0]
                    segs.append(struct.unpack_from("<ffff", b, k + 2 + nl))
                    k += 2 + nl + 16 + 2
            except struct.error:
                warn.append(f"{usage}: Rest nicht lesbar (Kurven?), {len(segs)} Linien übernommen")
            out["walls" if usage == "virtual_walls" else "tracks"] = segs_to_b64(segs) if segs else ""
    if "map_data" not in out:
        raise ValueError("STCM ohne Rasterkarte (explore)")
    return out, warn


def b64_bytes(s):
    return base64.b64decode(s)


# ── POIs: Eigenschaften der Flächen/Wege und Projekt-Einstellungen ────────────
# Je Fläche ein POI im Inneren, je Weg einer in der Mitte, einer "Mähplaner" an der Station mit
# Einstellungen und Zeitplan. metadata: display_name, group="maehplaner", type, mower=<JSON>.
# Schreiben: setpois {"payload": {name: poi}} ERSETZT alle POIs – fremde werden mitgeschickt.
# (addpoi lehnt das Slamkit hier mit "operation_fail" ab.)
import json as _json
import uuid as _uuid

GROUP = "maehplaner"
_NS = _uuid.UUID("6f1d2c1e-4b7a-4d2e-9a51-6d61656870ff")
GEOM_AREA, GEOM_TRANSIT = ("boundary", "holes"), ("points",)
NOT_IN_PROJECT_POI = ("areas", "transits", "dock_in_map")


def _poi(key, label, typ, x, y, yaw, meta):
    name = str(_uuid.uuid5(_NS, key))
    return name, {"flags": 0, "name": name, "tags": [GROUP],
                  "pose": {"x": x, "y": y, "yaw": yaw, "z": 0, "pitch": 0, "roll": 0},
                  "metadata": {"display_name": label, "group": GROUP, "type": typ,
                               "mower": _json.dumps(meta, ensure_ascii=False)}}


def pois_from_project(project, existing):
    """POIs für das Projekt; fremde POIs (nicht group=maehplaner) bleiben erhalten."""
    d = project.get("dock_in_map") or {"x": 0, "y": 0, "yaw": 0}
    dx, dy = d["x"], d["y"]
    out = {k: v for k, v in (existing or {}).items() if v.get("metadata", {}).get("group") != GROUP}
    meta = {k: v for k, v in project.items() if k not in NOT_IN_PROJECT_POI}
    k, p = _poi("project", "Mähplaner", "MOWER_PROJECT", dx, dy, d.get("yaw", 0.0), dict(meta, kind="project"))
    out[k] = p
    for i, a in enumerate(project.get("areas", [])):
        poly = make_valid(Polygon(a["boundary"], a.get("holes") or []))
        pt = poly.representative_point()
        meta = {k: v for k, v in a.items() if k not in GEOM_AREA}
        k, p = _poi("area:" + str(a.get("id", i)), a.get("name") or f"Fläche {i + 1}", "ROOM",
                    pt.x + dx, pt.y + dy, 0.0, dict(meta, kind="area", order=i))
        out[k] = p
    for i, t in enumerate(project.get("transits", [])):
        ln = LineString(t["points"])
        pt = ln.interpolate(0.5, normalized=True)
        meta = {k: v for k, v in t.items() if k not in GEOM_TRANSIT}
        k, p = _poi("transit:" + str(t.get("id", i)), t.get("name") or f"Weg {i + 1}", "MOWER_TRANSIT",
                    pt.x + dx, pt.y + dy, 0.0, dict(meta, kind="transit", order=i))
        out[k] = p
    return out


def read_mower_pois(payload):
    """Unsere POIs → {"project": meta | None, "project_pose": pose | None, "areas": [(x, y, meta)], "transits": [...]}
    in KARTENkoordinaten."""
    res = {"project": None, "project_pose": None, "areas": [], "transits": []}
    for v in (payload or {}).values():
        md = v.get("metadata", {})
        if md.get("group") != GROUP or "mower" not in md:
            continue
        try:
            meta = _json.loads(md["mower"])
        except ValueError:
            continue
        kind, pose = meta.pop("kind", None), v.get("pose", {})
        if kind == "project":
            res["project"], res["project_pose"] = meta, pose
        elif kind in ("area", "transit"):
            res[kind + "s"].append((pose.get("x", 0), pose.get("y", 0), meta))
    return res


def apply_pois(project, areas, transits, pm, dx, dy):
    """Flächen/Wege (Planer-Koordinaten) mit den POI-Eigenschaften versehen. Gibt (Projekt, Bericht)
    zurück; Flächen/Wege ohne passenden POI werden wie bisher über die Lage zugeordnet (merge)."""
    from shapely.geometry import Point
    rep_p = {"areas_poi": 0, "transits_poi": 0, "settings": False}
    old_by_id = {a.get("id"): a for a in project.get("areas", [])}
    old_t_by_id = {t.get("id"): t for t in project.get("transits", [])}
    a_meta, rest_a = [], []
    for a in areas:
        poly = Polygon(a["boundary"], a["holes"])
        hit = next((m for x, y, m in pm["areas"] if poly.contains(Point(x - dx, y - dy))), None)
        if hit:
            pm["areas"] = [t for t in pm["areas"] if t[2] is not hit]
            order = hit.pop("order", 1e9)
            a_meta.append((order, dict(old_by_id.get(hit.get("id"), {}), **hit,
                                       boundary=a["boundary"], holes=a["holes"])))
        else:
            rest_a.append(a)
    t_meta, rest_t = [], []
    for t in transits:
        ln = LineString(t["points"])
        best = min(pm["transits"], key=lambda q: ln.distance(Point(q[0] - dx, q[1] - dy)), default=None)
        if best and ln.distance(Point(best[0] - dx, best[1] - dy)) < 0.3:
            pm["transits"].remove(best)
            m = best[2]
            order = m.pop("order", 1e9)
            t_meta.append((order, dict(old_t_by_id.get(m.get("id"), {}), **m, points=t["points"])))
        else:
            rest_t.append(t)
    rep_p["areas_poi"], rep_p["transits_poi"] = len(a_meta), len(t_meta)
    # Rest wie bisher über die Lage; die per POI erkannten vorher aus dem alten Projekt nehmen
    known_a = {m.get("id") for _, m in a_meta}
    known_t = {m.get("id") for _, m in t_meta}
    base = dict(project, areas=[a for a in project.get("areas", []) if a.get("id") not in known_a],
                transits=[t for t in project.get("transits", []) if t.get("id") not in known_t])
    merged, rep = merge(base, rest_a, rest_t)
    areas_out = [m for _, m in sorted(a_meta, key=lambda t: t[0])] + merged["areas"]
    transits_out = [m for _, m in sorted(t_meta, key=lambda t: t[0])] + merged["transits"]
    new = dict(merged, areas=areas_out, transits=transits_out)
    if pm["project"]:
        new.update({k: v for k, v in pm["project"].items() if k not in NOT_IN_PROJECT_POI})
        rep_p["settings"] = True
    rep.update(rep_p)
    rep["areas_kept"] += rep_p["areas_poi"]
    rep["transits_kept"] += rep_p["transits_poi"]
    return new, rep
