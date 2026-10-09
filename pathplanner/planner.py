"""
Pfadplanung für den Mähroboter.

Ablauf je Fläche:
  1. Aufgezeichnete Randspur bereinigen → Polygon (ggf. mit Löchern = Sperrzonen)
  2. Randrunden: N Runden parallel zum Rand (Abstand = Bahnabstand), außen beginnend.
     Sie mähen den Rand sauber und bilden den Wendebereich ("Vorgewende") für die Bahnen.
  3. Innenbereich (Rand um N·Bahnabstand nach innen versetzt) mit parallelen Bahnen füllen.
     Bahnwinkel automatisch (wenigste Bahnstücke = wenigste Wenden) oder fest.
  4. Bahnreihenfolge: Mäander (Boustrophedon); bei nicht-konvexen Flächen greedy zur
     nächstgelegenen offenen Bahn, Verbindung über Sichtbarkeitsgraph innerhalb der Fläche.
  5. Wenden zwischen Nachbarbahnen als Dubins-Kurve mit Mindestradius; passt keine
     Kurve in die Fläche, wird auf der Stelle gedreht.

Flächen werden in der vom Projekt (bzw. Benutzer) vorgegebenen Reihenfolge gemäht;
Wege zwischen Flächen und Ladestation laufen über die aufgezeichneten Verbindungswege.

Koordinatensystem: Ladestation = Ursprung (0, 0), Achsen parallel zur Slamware-Karte;
project["dock"]["yaw"] = Ausfahrrichtung. Der Roboter fährt VORWÄRTS in die Station (steht dort mit
Blick hinein, also entgegen dem Pfeil): Plan beginnt mit Rückwärtsfahrt um `undock_distance` entlang
des Pfeils zum Vorplatz, endet mit Drehen am Vorplatz und Vorwärtsfahrt in die Station.
"""

import heapq
import math

from shapely import affinity
from shapely.geometry import LineString, MultiPolygon, Point, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import nearest_points, substring, unary_union
from shapely.prepared import prep

from geom import (PathBuilder, dubins_segments, dubins_words, rotate_seg, seg_length,
                  seg_points, wrap)

DEFAULTS = {
    "cut_width": 0.30,        # m, Schnittbreite des Mähwerks
    "overlap_pct": 15.0,      # %, Überlappung benachbarter Bahnen in Prozent der Schnittbreite
    "turn_radius": 0.30,      # m, kleinster Kurvenradius bei Wenden
    "headland_laps": 1,       # Randrunden (Randpfade) – Wenden müssen dann eng ausfallen
    "angle_step_deg": 5.0,    # Schrittweite der automatischen Winkelsuche
    "undock_distance": 0.6,
    "dock_keepout": 0.45,     # m, Schutzkreis um die Station: wird nicht gemäht/befahren (außer An-/Abfahrt)   # m, rückwärts aus der Station bis zum Vorplatz (und von dort vorwärts hinein)
    "pivot_tol_deg": 15.0,    # Knicke darüber → auf der Stelle drehen (falls nicht abgerundet)
    "fillet_max_deg": 60.0,   # Knicke bis hierhin werden mit Wenderadius abgerundet
    "min_lane": 0.10,         # m, kürzere Bahnstücke werden verworfen
    "mow_every_days": 3,      # Zeitplan (führt der Roboter aus): Pläne A/B alle N Tage mähen
    "turn_every_days": 7,     #   Mährichtung (A ↔ B) alle N Tage wechseln
    "optional_every_days": 30,  # optionale Flächen (Pläne MA/MB) alle N Tage
    "optional_turn_every_days": 30,  # deren Mährichtung (MA ↔ MB) alle N Tage wechseln
    "mow_time": "10:00",      # Startzeit regelmäßige Pläne (Ortszeit)
    "optional_time": "14:00",  # Startzeit optionale Pläne; ist der Roboter noch unterwegs: danach
    "strip_width": 2.0,       # m, schmalere, lange Abschnitte einer Fläche werden immer längs gemäht (0 = aus)
    "unmowed_penalty": 4.0,   # Leerfahrt über ungemähtes Gras zählt so viel mal
    "fill_min_area": 0.02,    # m², kleinere ungemähte Reste werden nicht nachgemäht
    "smooth_tol": 0.06,      # m, Glättung der aufgezeichneten Randspur (Douglas-Peucker)
    "close_tol": 0.5,         # m, Randspur gilt als geschlossen, wenn Anfang–Ende < close_tol
    "map_margin": 2.0,        # m, Rand um Flächen/Wege/Station für die Slamkit-Kartengröße beim Upload
    "attach_tol": 1.0,        # m, Verbindungsweg-Endpunkt gehört zu Fläche/Station innerhalb dieses Abstands
    "speed_mow": 0.30,        # m/s, nur für Zeitschätzung
    "speed_travel": 0.40,     # m/s
    "pivot_rate_deg": 60.0,   # °/s
}


def settings_of(project):
    user = {k: v for k, v in (project.get("settings") or {}).items() if v is not None}
    st = dict(DEFAULTS)
    st.update(user)
    if "overlap_pct" not in user and "overlap" in user:      # alte Projekte: Überlappung in Metern
        st["overlap_pct"] = 100.0 * user["overlap"] / st["cut_width"]
    if not 0 <= st["overlap_pct"] <= 90:
        raise ValueError("Überlappung muss zwischen 0 und 90 % der Schnittbreite liegen")
    st["overlap"] = st["cut_width"] * st["overlap_pct"] / 100.0   # abgeleitet, in Metern
    return st


def polys(g):
    """Polygone einer Geometrie (Polygon/MultiPolygon/Collection) als Liste."""
    if g.is_empty:
        return []
    if isinstance(g, Polygon):
        return [g]
    if isinstance(g, MultiPolygon):
        return list(g.geoms)
    return [p for p in getattr(g, "geoms", []) if isinstance(p, Polygon)]


# ── Fläche aufbereiten ────────────────────────────────────────────────────────

def clean_area(area, st, warnings):
    """Randspur + Löcher → bereinigtes, gültiges (Multi-)Polygon, außen CCW."""
    name = area.get("name") or area["id"]
    pts = [tuple(p) for p in area.get("boundary", [])]
    if len(pts) < 3:
        warnings.append(f"{name}: Rand hat weniger als 3 Punkte – übersprungen")
        return None
    gap = math.dist(pts[0], pts[-1])
    # Lückenprüfung nur für Fahrspuren des Roboters (dichte Punkte); gezeichnete Vielecke
    # (Flag "drawn" oder große Punktabstände) schließen sich immer über die letzte Kante
    steps = sorted(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
    drawn = area.get("drawn") or steps[len(steps) // 2] > 0.3
    if gap > st["close_tol"] and not drawn:
        warnings.append(f"{name}: Randspur nicht geschlossen (Lücke {gap:.2f} m) – wurde geschlossen")
    g = Polygon(pts).buffer(0)
    for h in area.get("holes", []) or []:
        if len(h) >= 3:
            g = g.difference(Polygon(h).buffer(0))
    if st.get("dock_keepout", 0) > 0:                  # Station selbst nicht mähen/durchfahren
        g = g.difference(Point(0.0, 0.0).buffer(st["dock_keepout"], 24))
    g = g.simplify(st["smooth_tol"], preserve_topology=True)
    ps = [orient(p, 1.0) for p in polys(g) if p.area > 0.05]
    if not ps:
        warnings.append(f"{name}: Fläche ist leer – übersprungen")
        return None
    return ps[0] if len(ps) == 1 else MultiPolygon(ps)


class VisGraph:
    """Kürzeste Wege innerhalb einer Fläche über einen Sichtbarkeitsgraphen."""

    def __init__(self, safe):
        self.safe = safe
        self.psafe = prep(safe.buffer(1e-6))
        self.pull_zone = safe.buffer(-0.04)
        inner = safe.buffer(-0.03).simplify(0.05)
        self.nodes = []
        for p in polys(inner):
            for ring in [p.exterior, *p.interiors]:
                self.nodes.extend(list(ring.coords)[:-1])
        n = len(self.nodes)
        self.adj = [[] for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                if self.visible(self.nodes[i], self.nodes[j]):
                    d = math.dist(self.nodes[i], self.nodes[j])
                    self.adj[i].append((j, d))
                    self.adj[j].append((i, d))

    def visible(self, a, b):
        return math.dist(a, b) < 1e-9 or self.psafe.covers(LineString([a, b]))

    def pull(self, pt):
        """Punkt auf/knapp am Rand ein paar cm nach innen ziehen (von dort sind Knoten sichtbar)."""
        if self.pull_zone.is_empty or self.pull_zone.contains(Point(pt)):
            return tuple(pt)
        return nearest_points(self.pull_zone, Point(pt))[0].coords[0]

    def path(self, a, b, cost=None):
        """Punktliste von a nach b (ohne a). None, wenn nicht verbindbar.
        cost(p, q): Kosten einer Teilstrecke (Standard: Länge) – z. B. um Wege über
        ungemähtes Gras zu verteuern."""
        res = self._path(a, b, cost)
        if res is not None:
            return res
        # Start/Ziel liegen auf dem Rand und "sehen" keinen Knoten: nach innen ziehen
        a2, b2 = self.pull(a), self.pull(b)
        res = self._path(a2, b2, cost)
        if res is None:
            return None
        out = ([a2] if math.dist(a, a2) > 1e-6 else []) + res
        if math.dist(b2, b) > 1e-6:
            out.append(tuple(b))
        return out

    def _path(self, a, b, cost=None):
        direct = self.visible(a, b)
        if direct and cost is None:
            return [b]
        n = len(self.nodes)
        A, B = n, n + 1
        pts = self.nodes + [a, b]
        extra = {A: [(B, 0.0)] if direct else [], B: []}
        for i in range(n):
            if self.visible(a, self.nodes[i]):
                extra[A].append((i, 0.0))
            if self.visible(self.nodes[i], b):
                extra.setdefault(i, []).append((B, 0.0))
        memo = {}

        def w(u, v):
            key = (min(u, v), max(u, v))
            if key not in memo:
                memo[key] = cost(pts[u], pts[v]) if cost else math.dist(pts[u], pts[v])
            return memo[key]

        dist = {A: 0.0}
        prev = {}
        pq = [(0.0, A)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == B:
                break
            if d > dist.get(u, math.inf):
                continue
            nbrs = (self.adj[u] if u < n else []) + extra.get(u, [])
            for v, _ in nbrs:
                nd = d + w(u, v)
                if nd < dist.get(v, math.inf):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if B not in dist:
            return None
        out = []
        u = B
        while u != A:
            out.append(pts[u])
            u = prev[u]
        return out[::-1]


# ── Randrunden ────────────────────────────────────────────────────────────────

def ring_coords_from(ring_ls, pt):
    """Geschlossene Ringkoordinaten, beginnend am Punkt des Rings, der pt am nächsten liegt."""
    d = ring_ls.project(Point(pt))
    L = ring_ls.length
    a = substring(ring_ls, d, L)
    b = substring(ring_ls, 0, d)
    coords = list(a.coords) + list(b.coords)[1:]
    return coords


def headland_rings(area_g, s, laps):
    """Liste von Runden; jede Runde = Liste geschlossener Ringe (LineStrings)."""
    out = []
    # Ist der Innenbereich leer (kleine/schmale Fläche), wird mit Runden bis zur Mitte gefüllt
    fill_all = area_g.buffer(-laps * s).is_empty
    k = 0
    while True:
        g = area_g if k == 0 else area_g.buffer(-k * s, quad_segs=4)
        g = g.simplify(0.03, preserve_topology=True)
        ps = polys(g)
        if not ps or (k >= laps and not fill_all):
            break
        rings = []
        for p in ps:
            if p.area < 1e-4:
                continue
            rings.append(LineString(p.exterior.coords))
            rings.extend(LineString(i.coords) for i in p.interiors)
        if not rings:
            break
        out.append(rings)
        k += 1
    return out


# ── Bahnen ────────────────────────────────────────────────────────────────────

def scan_lanes(inner, angle, s, min_lane):
    """Parallele Bahnen im Winkel angle. Rückgabe: Liste von dicts
    (scan, xa, xb, y im gedrehten System; Bahn verläuft entlang +x des gedrehten Systems)."""
    rot = affinity.rotate(inner, -angle, origin=(0, 0), use_radians=True)
    minx, miny, maxx, maxy = rot.bounds
    H = maxy - miny
    e = min(0.002, H / 4)
    if H - 2 * e <= s:
        n = 1 if H - 2 * e <= 0 else 2
    else:
        n = math.ceil((H - 2 * e) / s) + 1
    ys = [(miny + maxy) / 2] if n == 1 else [miny + e + (H - 2 * e) * i / (n - 1) for i in range(n)]
    lanes = []
    prot = prep(rot)
    for i, y in enumerate(ys):
        line = LineString([(minx - 1, y), (maxx + 1, y)])
        if not prot.intersects(line):
            continue
        inter = rot.intersection(line)
        parts = [inter] if isinstance(inter, LineString) else [g for g in getattr(inter, "geoms", [])
                                                                 if isinstance(g, LineString)]
        segs = sorted((min(p.coords[0][0], p.coords[-1][0]), max(p.coords[0][0], p.coords[-1][0]))
                      for p in parts if p.length >= min_lane)
        for xa, xb in segs:
            lanes.append({"scan": i, "xa": xa, "xb": xb, "y": y})
    return lanes


def is_narrow(g, W):
    """Ganze Fläche schmaler als W und mindestens doppelt so lang wie breit?"""
    if not W or W <= 0:
        return False
    r = list(g.minimum_rotated_rectangle.exterior.coords)
    e1, e2 = math.dist(r[0], r[1]), math.dist(r[1], r[2])
    return min(e1, e2) <= W and max(e1, e2) >= 2 * min(e1, e2) and g.buffer(-W / 2).is_empty


def long_axis(g):
    """Richtung der Längsachse (rad, 0..pi) über das kleinste umschließende Rechteck."""
    r = list(g.minimum_rotated_rectangle.exterior.coords)
    e1 = (r[1][0] - r[0][0], r[1][1] - r[0][1])
    e2 = (r[2][0] - r[1][0], r[2][1] - r[1][1])
    ex, ey = e1 if math.hypot(*e1) >= math.hypot(*e2) else e2
    return math.atan2(ey, ex) % math.pi


def best_angle(inner, s, st):
    step = math.radians(st["angle_step_deg"])
    best = None
    a = 0.0
    while a < math.pi - 1e-9:
        lanes = scan_lanes(inner, a, s, st["min_lane"])
        if lanes:
            score = (len(lanes), -sum(l["xb"] - l["xa"] for l in lanes) / len(lanes))
            if best is None or score < best[0]:
                best = (score, a)
        a += step
    return best[1] if best else 0.0


def order_lanes(lanes, start_rot):
    """Mäander-Reihenfolge. Rückgabe: Liste von (lane_index, richtung ±1, sprung: bool)."""
    if not lanes:
        return []
    by_scan = {}
    for i, l in enumerate(lanes):
        by_scan.setdefault(l["scan"], []).append(i)
    remaining = set(range(len(lanes)))

    def nearest_end(pt):
        best = None
        for i in remaining:
            l = lanes[i]
            for x, d in ((l["xa"], +1), (l["xb"], -1)):
                dd = math.dist(pt, (x, l["y"]))
                if best is None or dd < best[0]:
                    best = (dd, i, d)
        return best[1], best[2]

    cur, d = nearest_end(start_rot)
    scans = sorted(by_scan)
    dirscan = +1 if lanes[cur]["scan"] <= scans[len(scans) // 2] else -1
    seq = [(cur, d, True)]
    remaining.discard(cur)
    while remaining:
        l = lanes[cur]
        end_x = l["xb"] if d > 0 else l["xa"]
        nxt = None
        for ds in (dirscan, -dirscan):
            cands = [m for m in by_scan.get(l["scan"] + ds, []) if m in remaining
                     and min(l["xb"], lanes[m]["xb"]) - max(l["xa"], lanes[m]["xa"]) > 0]
            if cands:
                key = (lambda m: abs(lanes[m]["xb"] - end_x)) if d > 0 else (lambda m: abs(lanes[m]["xa"] - end_x))
                m = min(cands, key=key)
                nxt = (m, -d, False)
                dirscan = ds
                break
        if nxt is None:
            m, dm = nearest_end((end_x, l["y"]))
            nxt = (m, dm, True)
        cur, d = nxt[0], nxt[1]
        seq.append(nxt)
        remaining.discard(cur)
    return seq


# ── Fläche planen ─────────────────────────────────────────────────────────────

class AreaPlanner:
    def __init__(self, area, g, st, warnings):
        self.area = area
        self.name = area.get("name") or area["id"]
        self.g = g
        self.st = st
        self.warn = warnings
        self.w = st["cut_width"]
        self.s = st["cut_width"] - st["overlap"]
        self.R = st["turn_radius"]
        self.safe = g.buffer(1e-3)
        self.psafe = prep(self.safe)
        self._vis = None
        self._mowed = None
        self._mowed_upto = 0
        self.lanes_out = []
        self.stats = {"turns": 0, "tight_turns": 0, "turn_fallbacks": 0, "jumps": 0, "fills": 0, "strips": 0}

    @property
    def vis(self):
        if self._vis is None:
            self._vis = VisGraph(self.g)
        return self._vis

    def inside(self, pt):
        """pt, oder der nächste Punkt knapp innerhalb der Fläche, falls pt außerhalb liegt
        (z. B. Ende eines Verbindungswegs am Rand)."""
        if self.psafe.covers(Point(pt)):
            return tuple(pt)
        return nearest_points(self.g.buffer(-0.02), Point(pt))[0].coords[0]

    def mowed_geom(self, pb):
        """Bisher in dieser Fläche gemähte Spur (Schnittbreite), inkrementell geführt."""
        new = [LineString(seg_points(s, 0.1)) for s in pb.segs[self._mowed_upto:]
               if s["mow"] and s["t"] != "P"]
        self._mowed_upto = len(pb.segs)
        if new:
            g = unary_union(new).buffer(self.w / 2, quad_segs=3)
            self._mowed = g if self._mowed is None else self._mowed.union(g)
        return self._mowed

    def travel_cost(self, pb):
        """Kostenfunktion für Leerfahrten: Meter über ungemähtem Gras zählen W-fach.
        Gemähte Bereiche sind bekannt hindernisfrei, und das Gras wird nicht plattgefahren."""
        mowed = self.mowed_geom(pb)
        if mowed is None:
            return None
        unm = prep(self.g.difference(mowed))
        W = self.st["unmowed_penalty"]

        def cost(p, q):
            L = math.dist(p, q)
            n = max(1, int(L / 0.25))
            bad = sum(1 for k in range(n)
                      if unm.contains(Point(p[0] + (q[0] - p[0]) * (k + .5) / n,
                                            p[1] + (q[1] - p[1]) * (k + .5) / n)))
            return L * (1 + (W - 1) * bad / n)
        return cost

    def goto(self, pb, pt, kind="transfer"):
        """Innerhalb der Fläche zu pt fahren (ohne Mähen), bevorzugt über Gemähtes."""
        a = self.inside((pb.x, pb.y))
        b = self.inside(pt)
        pb.line_to(a[0], a[1], kind, False)
        path = self.vis.path(a, b, self.travel_cost(pb))
        if path is None:
            self.warn.append(f"FEHLER: {self.name}: kein Weg innerhalb der Fläche von "
                             f"({a[0]:.2f}, {a[1]:.2f}) nach ({b[0]:.2f}, {b[1]:.2f}) – Fläche prüfen")
            path = [b]
        self.smooth(pb, path, kind, False)
        pb.line_to(pt[0], pt[1], kind, False)

    def smooth(self, pb, pts, kind, mow, **extra):
        pb.smooth_polyline(pts, kind, mow, self.R, math.radians(self.st["fillet_max_deg"]), **extra)

    def fits(self, segs):
        pts = [p for sg in segs for p in seg_points(sg, 0.03)]
        return len(pts) < 2 or self.psafe.covers(LineString(pts))

    def turn(self, pb, q1, kind="turn"):
        """Wende zur Pose q1: Dubins-Kurve, sonst Drehen auf der Stelle, sonst Umweg."""
        self.stats["turns"] += 1
        radii = [self.R]
        if self.s / 2 < self.R:
            radii.append(self.s / 2)            # enge Wende: Halbkreis zwischen Nachbarbahnen
        for k, R in enumerate(radii):
            for L, word, params in dubins_words(pb.pose, q1, R)[:4]:
                if L > 6 * (self.s + math.pi * R) + math.dist(pb.pose[:2], q1[:2]):
                    break
                segs, _ = dubins_segments(pb.pose, word, params, R)
                if self.fits(segs):
                    pb.extend(segs, kind, True)
                    pb.x, pb.y, pb.h = q1      # numerisches Rauschen entfernen
                    if k:
                        self.stats["tight_turns"] += 1
                    return
        self.stats["turn_fallbacks"] += 1
        self.goto(pb, q1[:2], kind)
        pb.pivot_to(q1[2])

    def plan(self, pb):
        st, s = self.st, self.s
        # Streifen ("nur längs"): keine Randrunde (die würde an den Stirnseiten quer fahren),
        # Bahnen bis an den Rand, Wenden an den Enden notfalls auf der Stelle
        self.strip = bool(self.area.get("strip"))
        self.auto_strip = not self.strip and is_narrow(self.g, st["strip_width"])
        if self.auto_strip:                     # ganze Fläche schmal und lang: wie Streifen, immer längs
            self.strip = True
        laps = 0 if self.strip else max(1, int(st["headland_laps"]))
        self.laps = laps
        self._mowed_upto = len(pb.segs)
        self.plan_rings_and_lanes(pb, laps)
        self.fill_missed(pb)

    def fill_missed(self, pb, rounds=2):
        """Ungemähte Reste (Keile an schrägen Rändern, Ecken) mit Zusatzspuren nachmähen:
        je Rest eine Spur entlang seiner Längsachse durch den Schwerpunkt."""
        for _ in range(rounds):
            mowed = self.mowed_geom(pb)
            if mowed is None:
                return
            todo = [p for p in polys(self.g.difference(mowed)) if p.area >= self.st["fill_min_area"]]
            added = 0
            while todo:
                p = min(todo, key=lambda q: q.distance(Point(pb.x, pb.y)))
                todo.remove(p)
                spine = self.spine(p)
                if spine is None:
                    continue
                a, b = spine
                if math.dist((pb.x, pb.y), b) < math.dist((pb.x, pb.y), a):
                    a, b = b, a
                self.goto(pb, a)
                pb.line_to(b[0], b[1], "fill", True)
                added += 1
            self.stats["fills"] += added
            if not added:
                return

    def spine(self, p):
        """Längste Strecke innerhalb von p entlang der Längsachse durch den Schwerpunkt."""
        rect = list(p.minimum_rotated_rectangle.exterior.coords)
        if len(rect) < 4:
            return None
        e1 = (rect[1][0] - rect[0][0], rect[1][1] - rect[0][1])
        e2 = (rect[2][0] - rect[1][0], rect[2][1] - rect[1][1])
        ux, uy = e1 if math.hypot(*e1) >= math.hypot(*e2) else e2
        L = math.hypot(ux, uy)
        if L < 1e-6:
            return None
        ux, uy = ux / L, uy / L
        c = p.centroid if p.contains(p.centroid) else p.representative_point()
        line = LineString([(c.x - ux * L, c.y - uy * L), (c.x + ux * L, c.y + uy * L)])
        inter = line.intersection(p)
        parts = [inter] if isinstance(inter, LineString) else [g for g in getattr(inter, "geoms", [])
                                                                 if isinstance(g, LineString)]
        parts = [g for g in parts if not g.is_empty]
        if not parts:
            return None
        best = max(parts, key=lambda g: g.length)
        a, b = best.coords[0], best.coords[-1]
        if best.length < 0.05:                    # winziger Rest: kurze Spur über die Mitte
            m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            a, b = (m[0] - ux * 0.05, m[1] - uy * 0.05), (m[0] + ux * 0.05, m[1] + uy * 0.05)
        if not self.psafe.covers(LineString([a, b])):
            return None
        return a, b

    def plan_rings_and_lanes(self, pb, laps):
        st, s = self.st, self.s

        # Randrunden
        for k, rings in enumerate(headland_rings(self.g, s, laps)):
            todo = list(rings)
            while todo:
                ring = min(todo, key=lambda r: r.distance(Point(pb.x, pb.y)))
                todo.remove(ring)
                coords = ring_coords_from(ring, (pb.x, pb.y))
                self.goto(pb, coords[0])
                self.smooth(pb, coords[1:], "headland", True, lap=k)

        # Bahnen
        inner = self.g.buffer(-laps * s)
        if inner.is_empty:
            return
        if self.strip:                          # ganze Fläche ist ein Streifen: fester Winkel oder Längsachse
            fixed = None if self.auto_strip else self.area.get("lane_angle")
            regions = [(inner, math.radians(fixed) if fixed is not None else long_axis(self.g))]
            self.angle = regions[0][1]
        else:
            strips, rest = self.split_strips(inner)
            angle = self.area.get("lane_angle")
            angle = math.radians(angle) if angle is not None else best_angle(rest if not rest.is_empty else inner, s, st)
            angle = (angle + st["angle_offset"]) % math.pi     # Woche B: 90° gedreht
            self.angle = angle
            # schmale Abschnitte innerhalb der Fläche: immer längs, egal welcher Bahnwinkel
            regions = ([(rest, angle)] if not rest.is_empty else []) + [(q, long_axis(q)) for q in strips]
            self.stats["strips"] = len(strips)
        while regions:
            here = Point(pb.x, pb.y)
            reg = min(regions, key=lambda r: r[0].distance(here))
            regions.remove(reg)
            self.mow_lanes(pb, reg[0], reg[1])

    def split_strips(self, inner):
        """Schmale, lange Abschnitte der Fläche finden (morphologisches Öffnen mit halber
        Streifenbreite: was dabei verschwindet, ist schmaler als strip_width).
        Rückgabe: (Liste Streifen-Polygone im Bahnbereich, übriger Bahnbereich)."""
        W = float(self.st["strip_width"] or 0)
        if W <= 0:
            return [], inner
        r = W / 2
        opened = self.g.buffer(-r, quad_segs=4).buffer(r, quad_segs=4)
        narrow = self.g.difference(opened.buffer(1e-3))
        strips = []
        for p in polys(narrow):
            if p.area < 0.3:
                continue
            rc = list(p.minimum_rotated_rectangle.exterior.coords)
            e1, e2 = math.dist(rc[0], rc[1]), math.dist(rc[1], rc[2])
            long_, short = max(e1, e2), min(e1, e2)
            if short > W + 0.05 or long_ < 2.0 * short:      # nicht schmal oder nicht langgezogen
                continue
            for q in polys(p.intersection(inner)):
                if q.area > 0.05:
                    strips.append(q)
        if not strips:
            return [], inner
        rest = inner.difference(unary_union(strips).buffer(1e-4))
        return strips, rest

    def mow_lanes(self, pb, region, angle):
        """Parallele Bahnen im Winkel angle über region, im Mäander abfahren."""
        lanes = scan_lanes(region, angle, self.s, self.st["min_lane"])
        if not lanes:
            return
        c, si = math.cos(angle), math.sin(angle)

        def world(x, y):
            return c * x - si * y, si * x + c * y

        start_rot = (c * pb.x + si * pb.y, -si * pb.x + c * pb.y)
        seq = order_lanes(lanes, start_rot)
        for n, (i, d, jump) in enumerate(seq):
            l = lanes[i]
            lane_id = f'{self.area["id"]}:{len(self.lanes_out)}'
            a, b = world(l["xa"], l["y"]), world(l["xb"], l["y"])
            self.lanes_out.append({"id": lane_id, "area": self.area["id"], "scan": l["scan"],
                                   "angle": angle, "y": l["y"], "xa": l["xa"], "xb": l["xb"],
                                   "order": len(self.lanes_out), "dir": d})
            p0, p1 = (a, b) if d > 0 else (b, a)
            h = angle if d > 0 else wrap(angle + math.pi)
            if n == 0 or jump:
                if self.lanes_out[:-1]:
                    self.stats["jumps"] += 1
                self.goto(pb, p0)
                pb.pivot_to(h)
            else:
                self.turn(pb, (p0[0], p0[1], h))
            pb.line_to(p1[0], p1[1], "lane", True, lane=lane_id)


# ── Verbindungswege zwischen Flächen ─────────────────────────────────────────

def node_of(pt, areas_g, st):
    if math.hypot(*pt) <= st["attach_tol"]:
        return "dock"
    best = None
    for aid, g in areas_g.items():
        d = g.distance(Point(pt))
        if d <= st["attach_tol"] and (best is None or d < best[0]):
            best = (d, aid)
    return best[1] if best else None


def best_order(project):
    """Mähreihenfolge: ab der Station jeweils die nächste erreichbare Fläche (Weglänge über
    Verbindungswege + Abstand innerhalb der Flächen). Unerreichbare Flächen kommen ans Ende."""
    st = settings_of(project)
    areas = {a["id"]: a for a in project.get("areas", [])}
    areas_g = {aid: g for aid, a in areas.items() if (g := clean_area(a, st, [])) is not None}
    edges = build_graph(project, areas_g, st, [])
    adj = {}
    for a, b, pts, L, _ in edges:
        adj.setdefault(a, []).append((b, pts[-1], L, pts[0]))
        adj.setdefault(b, []).append((a, pts[0], L, pts[-1]))

    def dists(src, pos):
        """Dijkstra: Kosten zu allen Knoten ab Position pos im Knoten src."""
        best = {src: (0.0, pos)}
        pq = [(0.0, src, pos)]
        while pq:
            d, u, p = heapq.heappop(pq)
            if d > best[u][0]:
                continue
            for v, q_out, L, q_in in adj.get(u, []):
                nd = d + math.dist(p, q_in) + L
                if nd < best.get(v, (math.inf,))[0]:
                    best[v] = (nd, q_out)
                    heapq.heappush(pq, (nd, v, q_out))
        return best

    order, node, pos = [], "dock", (0.0, 0.0)
    todo = set(areas_g)
    while todo:
        best = dists(node, pos)
        cand = [(best[a][0], a) for a in todo if a in best]
        if not cand:
            break
        _, nxt = min(cand)
        order.append(nxt)
        todo.discard(nxt)
        node, pos = nxt, areas_g[nxt].centroid.coords[0]
    rest = [a for a in areas if a not in order]          # unerreichbar oder leer
    return order + rest


def build_graph(project, areas_g, st, warnings):
    """Kanten: (knoten_a, knoten_b, punkte a→b, länge, name)."""
    edges = []
    for t in project.get("transits", []) or []:
        pts = [tuple(p) for p in t.get("points", [])]
        name = t.get("name") or t.get("id")
        if len(pts) < 2:
            continue
        a, b = node_of(pts[0], areas_g, st), node_of(pts[-1], areas_g, st)
        if a is None or b is None or a == b:
            warnings.append(f"Verbindungsweg {name}: Enden liegen nicht an zwei verschiedenen Flächen/Station")
            continue
        edges.append((a, b, pts, LineString(pts).length, name))
    for aid, g in areas_g.items():                      # Station liegt in/an einer Fläche
        if g.distance(Point(0, 0)) <= st["attach_tol"]:
            edges.append(("dock", aid, [(0.0, 0.0)], 0.0, "direkt"))
    ids = list(areas_g)
    for i, a in enumerate(ids):                         # aneinandergrenzende Flächen (z. B. geteilt)
        for b in ids[i + 1:]:
            ga, gb = areas_g[a], areas_g[b]
            if ga.distance(gb) > 0.05:
                continue
            shared = ga.buffer(0.05).intersection(gb.buffer(0.05))
            if shared.is_empty or shared.area < 0.01:   # berühren sich nur in einem Punkt
                continue
            q = shared.representative_point().coords[0]
            edges.append((a, b, [q, q], 0.0, "angrenzend"))
    return edges


def split_area(boundary, holes, line):
    """Fläche entlang einer Schnittlinie teilen. Rückgabe: Liste {boundary, holes}."""
    from shapely.ops import polygonize
    poly = Polygon(boundary, [h for h in (holes or []) if len(h) >= 3]).buffer(0)
    pts = [tuple(p) for p in line]
    if len(pts) < 2:
        raise ValueError("Schnittlinie braucht mindestens 2 Punkte")
    # Enden etwas verlängern, damit die Linie den Rand sicher durchquert
    def ext(a, b, d=0.5):
        L = math.dist(a, b) or 1.0
        return (b[0] + (b[0] - a[0]) / L * d, b[1] + (b[1] - a[1]) / L * d)
    pts = [ext(pts[1], pts[0])] + pts[1:-1] + [ext(pts[-2], pts[-1])] if len(pts) > 2 else \
          [ext(pts[1], pts[0]), ext(pts[0], pts[1])]
    # Rand + Schnittlinie zu Flächen zusammensetzen (robuster als shapely.ops.split, das bei
    # Linien nahe an Eckpunkten Teile verlieren kann); behalten, was in der Fläche liegt
    noded = unary_union([poly.boundary, LineString(pts)])
    parts = [q for q in polygonize(noded) if q.area > 0.05 and poly.contains(q.representative_point())]
    if abs(sum(q.area for q in parts) - poly.area) > 0.01 * poly.area + 0.01:
        raise ValueError("Teilen fehlgeschlagen (Teile ergeben nicht die ganze Fläche) – Linie etwas verschieben")
    if len(parts) < 2:
        raise ValueError("Die Schnittlinie muss die Fläche vollständig durchqueren "
                         "(Anfang und Ende außerhalb der Fläche setzen)")
    parts.sort(key=lambda p: -p.area)
    r3 = lambda c: [round(c[0], 3), round(c[1], 3)]
    return [{"boundary": [r3(c) for c in orient(p, 1.0).exterior.coords[:-1]],
             "holes": [[r3(c) for c in i.coords[:-1]] for i in orient(p, 1.0).interiors]} for p in parts]


def route(edges, src, dst):
    """Dijkstra über Verbindungswege. Rückgabe: Liste (von_knoten, punkte) je Kante oder None.
    Der Knoten wird mitgeliefert, weil ein Punkt auf einer gemeinsamen Flächengrenze nicht
    eindeutig einer Fläche zugeordnet werden kann."""
    if src == dst:
        return []
    adj = {}
    for a, b, pts, L, _ in edges:
        adj.setdefault(a, []).append((b, pts, L))
        adj.setdefault(b, []).append((a, pts[::-1], L))
    dist, prev = {src: 0.0}, {}
    pq = [(0.0, src)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == dst:
            break
        if d > dist.get(u, math.inf):
            continue
        for v, pts, L in adj.get(u, []):
            if d + L < dist.get(v, math.inf):
                dist[v] = d + L
                prev[v] = (u, pts)
                heapq.heappush(pq, (d + L, v))
    if dst not in dist:
        return None
    legs, u = [], dst
    while u != src:
        u, pts = prev[u][0], prev[u][1]
        legs.append((u, pts))
    return legs[::-1]


def travel(pb, legs, planners, st):
    """Verbindungswege abfahren; zwischen zwei Wegen innerhalb der durchquerten Fläche routen."""
    for node, pts in legs:
        ap = planners.get(node)
        if ap is not None:
            ap.goto(pb, pts[0])
        else:
            pb.line_to(pts[0][0], pts[0][1], "transit", False)
        pb.smooth_polyline(pts[1:], "transit", False, st["turn_radius"], math.radians(st["fillet_max_deg"]))


# ── Gesamtplan ────────────────────────────────────────────────────────────────

VARIANTS = ("A", "B")          # Woche A: Bahnwinkel wie eingestellt, Woche B: +90°


def plan_variants(project):
    """Alle Pläne für den Roboter:
      A, B   – wöchentlich (Mährichtung wechselt jede Woche um 90°), nur wöchentliche Flächen
      MA, MB – einmal im Monat (Richtung wechselt jeden Monat), nur optionale Flächen
    Optionale Flächen dürfen in den Wochenplänen durchfahren, aber nicht gemäht werden."""
    areas = project.get("areas", [])
    weekly = [a["id"] for a in areas if a.get("schedule", "weekly") != "monthly"]
    monthly = [a["id"] for a in areas if a.get("schedule") == "monthly"]
    out = []
    for prefix, group in (("", weekly), ("M", monthly)):
        if group:
            out += [plan_project(project, v, group, prefix) for v in range(len(VARIANTS))]
    return out


def plan_project(project, variant=0, mow_ids=None, prefix=""):
    st = settings_of(project)
    st["variant"] = prefix + VARIANTS[variant]
    st["schedule"] = "monthly" if prefix == "M" else "weekly"
    st["angle_offset"] = math.pi / 2 * variant     # Streifen werden nicht gedreht (nur längs möglich)
    warnings = []

    areas = {a["id"]: a for a in project.get("areas", [])}
    areas_g = {}
    for aid, a in areas.items():
        g = clean_area(a, st, warnings)
        if g is not None:
            areas_g[aid] = g
    planners = {aid: AreaPlanner(areas[aid], g, st, warnings) for aid, g in areas_g.items()}
    edges = build_graph(project, areas_g, st, warnings)

    order = [a for a in (st.get("order") or list(areas)) if a in areas_g]
    if mow_ids is not None:                            # nur diese Flächen mähen (andere nur durchfahren)
        order = [a for a in order if a in set(mow_ids)]
    dock_yaw = float((project.get("dock") or {}).get("yaw") or 0.0)   # Ausfahrrichtung der Station
    h_in = wrap(dock_yaw + math.pi)                    # Blickrichtung in der Station (vorwärts hinein)
    ud = max(0.0, float(st["undock_distance"]))
    apx, apy = ud * math.cos(dock_yaw), ud * math.sin(dock_yaw)      # Vorplatz
    pb = PathBuilder(0.0, 0.0, h_in, math.radians(st["pivot_tol_deg"]))
    pb.reverse_to(apx, apy, "undock")                  # rückwärts aus der Station
    node = "dock"

    def label(n):
        return "Station" if n == "dock" else planners[n].name

    def near_dock(p):                                  # Punkte bis zum Vorplatz überspringen
        return math.hypot(p[0], p[1]) <= ud + 0.05

    def go(src, dst):
        legs = route(edges, src, dst)
        if legs is None:
            return False
        legs = [(n, list(p)) for n, p in legs]
        if src == "dock" and legs:                     # Weg beginnt am Vorplatz, nicht in der Station
            n0, p0 = legs[0]
            while len(p0) > 1 and near_dock(p0[0]):
                p0.pop(0)
            if n0 == "dock" and len(p0) == 1 and near_dock(p0[0]):
                p0[0] = (apx, apy)
            legs[0] = (n0, p0)
        if dst == "dock" and legs:                     # zum Vorplatz statt in die Station
            n1, p1 = legs[-1]
            while p1 and near_dock(p1[-1]):
                p1.pop()
            legs[-1] = (n1, p1 + [(apx, apy)])
        travel(pb, legs, planners, st)
        return True

    area_stats = {}
    skipped = []
    for aid in order:
        ap = planners[aid]
        if not go(node, aid):
            # Niemals quer durchs Unbekannte (Haus, Beete…) fahren: Fläche auslassen
            warnings.append(f"FEHLER: {ap.name} ist von {label(node)} aus nicht erreichbar – "
                            f"Fläche wird NICHT gemäht. Bitte einen Verbindungsweg zeichnen, "
                            f"dessen Enden an beiden Flächen bzw. an der Station liegen.")
            skipped.append(aid)
            continue
        seg0 = len(pb.segs)
        ap.plan(pb)
        node = aid
        area_stats[aid] = {"name": ap.name, "area_m2": round(ap.g.area, 2), "headland_laps": ap.laps,
                           "strip": ap.strip, "auto_strip": ap.auto_strip, "strips": ap.stats["strips"],
                           "lane_angle_deg": round(math.degrees(getattr(ap, "angle", 0.0)), 1),
                           "lanes": len(ap.lanes_out), "segments": [seg0, len(pb.segs)], **ap.stats}
    if not go(node, "dock"):
        warnings.append(f"FEHLER: kein Verbindungsweg von {label(node)} zurück zur Station – "
                        f"der Plan endet in {label(node)}.")
    else:                                              # am Vorplatz zur Station drehen, vorwärts hinein
        pb.pivot_to(h_in, "dock")
        pb.line_to(0.0, 0.0, "dock", False)

    segs = pb.segs
    violations = check_routes(segs, project, areas_g, st, warnings)
    lanes = [l for ap in planners.values() for l in ap.lanes_out]
    stats = summarize(segs, st, {a: g for a, g in areas_g.items() if a in area_stats}, area_stats)
    return {
        "version": 1,
        "variant": st["variant"],
        "schedule": st["schedule"],
        "frame": "dock",
        "dock": {"approach": [round(apx, 3), round(apy, 3)], "heading_in": round(h_in, 4),
                 "undock_distance": ud},
        "settings": st,
        "spacing": st["cut_width"] - st["overlap"],
        "segments": [round_seg(sg) for sg in segs],
        "lanes": lanes,
        "areas": {aid: [[list(map(lambda v: round(v, 3), c)) for c in r]
                        for p in polys(g) for r in [p.exterior.coords, *[i.coords for i in p.interiors]]]
                  for aid, g in areas_g.items()},
        "stats": stats,
        "violations": violations,
        "warnings": warnings,
    }


def check_routes(segs, project, areas_g, st, warnings):
    """Regel: außerhalb der Flächen nur auf Verbindungswegen fahren. Erlaubt sind außerdem
    die kurzen Anschlüsse (≤ attach_tol) an Station und Wege-Enden. Verstöße → FEHLER."""
    tol = st["attach_tol"]
    allowed = list(areas_g.values()) + [Point(0, 0).buffer(tol)]
    for t in project.get("transits", []) or []:
        pts = [tuple(p) for p in t.get("points", [])]
        if len(pts) >= 2:
            allowed.append(LineString(pts).buffer(0.15))
            allowed += [Point(pts[0]).buffer(tol), Point(pts[-1]).buffer(tol)]
    ok = prep(unary_union(allowed).buffer(0.05))
    out = []
    for s in segs:
        if s["t"] == "P":
            continue
        pts = seg_points(s, 0.1)
        bad = [q for q in pts if not ok.contains(Point(q))]
        if bad:
            out.append([[round(x, 3), round(y, 3)] for x, y in pts])
            warnings.append(f"FEHLER: Fahrt außerhalb von Flächen und Wegen bei ({bad[0][0]:.1f}, {bad[0][1]:.1f}) "
                            f"– rot markiert. Verbindungsweg zeichnen oder Fläche korrigieren.")
    return out


def round_seg(sg):
    return {k: (round(v, 4) if isinstance(v, float) else v) for k, v in sg.items()}


def summarize(segs, st, areas_g, area_stats):
    mow = sum(seg_length(s) for s in segs if s["mow"])
    move = sum(seg_length(s) for s in segs if not s["mow"])
    piv = [s for s in segs if s["t"] == "P"]
    pivot_rad = sum(abs(wrap(s["h1"] - s["h0"])) for s in piv)
    t = mow / st["speed_mow"] + move / st["speed_travel"] + math.degrees(pivot_rad) / st["pivot_rate_deg"]

    # Abdeckung: gemähte Spur (Schnittbreite) ∩ Fläche
    lines = [LineString(seg_points(s, 0.1)) for s in segs if s["mow"] and s["t"] != "P"]
    cov, missed = {}, []
    if lines:
        swath = unary_union([ln.buffer(st["cut_width"] / 2, quad_segs=4) for ln in lines])
        for aid, g in areas_g.items():
            cov[aid] = round(100.0 * swath.intersection(g).area / g.area, 2)
            for p in polys(g.difference(swath)):
                if p.area >= 0.005:
                    missed.append([[round(x, 3), round(y, 3)] for x, y in p.exterior.coords])
    for aid, a in area_stats.items():
        a["coverage_pct"] = cov.get(aid)
    return {"mow_m": round(mow, 1), "travel_m": round(move, 1), "pivots": len(piv),
            "time_min": round(t / 60.0, 1), "segments": len(segs), "areas": area_stats,
            "missed": missed}
