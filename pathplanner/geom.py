"""
Pfad-Primitiven und Dubins-Kurven.

Ein Pfad ist eine Liste von Segmenten (dicts), die der Roboter nacheinander abfährt:

  Linie   {"t": "L", "x0", "y0", "x1", "y1"}
  Bogen   {"t": "A", "cx", "cy", "r", "a0", "da"}
            Mittelpunkt (cx, cy), Radius r, Startwinkel a0 des Startpunkts um den
            Mittelpunkt, Überstreichwinkel da (> 0 = Linkskurve/CCW, < 0 = rechts)
  Drehen  {"t": "P", "x", "y", "h0", "h1"}   auf der Stelle von Richtung h0 nach h1

Alle Winkel in Radiant, mathematisch positiv (CCW), Koordinaten in Metern.
"""

import math

TWO_PI = 2.0 * math.pi


def mod2pi(a: float) -> float:
    return a % TWO_PI


def wrap(a: float) -> float:
    """Winkel nach (-pi, pi]."""
    return (a + math.pi) % TWO_PI - math.pi


# ── Dubins ────────────────────────────────────────────────────────────────────
# Kürzeste Verbindung zweier Posen (x, y, h) nur vorwärts mit Mindestradius rho.
# Formeln nach Shkel & Lumelsky (2001), Umsetzung wie in A. Walkers "dubins"-Bibliothek.

def dubins_words(q0, q1, rho):
    """Alle gültigen Dubins-Pfade, kürzester zuerst.
    Rückgabe: Liste von (länge_m, wort, (t, p, q)) — t/p/q normiert auf rho."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    D = math.hypot(dx, dy)
    d = D / rho
    theta = mod2pi(math.atan2(dy, dx)) if D > 1e-12 else 0.0
    a = mod2pi(q0[2] - theta)
    b = mod2pi(q1[2] - theta)
    sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
    c_ab = math.cos(a - b)
    out = []

    p2 = 2 + d * d - 2 * c_ab + 2 * d * (sa - sb)                       # LSL
    if p2 >= 0:
        t1 = math.atan2(cb - ca, d + sa - sb)
        out.append(("LSL", (mod2pi(t1 - a), math.sqrt(p2), mod2pi(b - t1))))

    p2 = 2 + d * d - 2 * c_ab + 2 * d * (sb - sa)                       # RSR
    if p2 >= 0:
        t1 = math.atan2(ca - cb, d - sa + sb)
        out.append(("RSR", (mod2pi(a - t1), math.sqrt(p2), mod2pi(t1 - b))))

    p2 = -2 + d * d + 2 * c_ab + 2 * d * (sa + sb)                      # LSR
    if p2 >= 0:
        p = math.sqrt(p2)
        t2 = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append(("LSR", (mod2pi(t2 - a), p, mod2pi(t2 - b))))

    p2 = -2 + d * d + 2 * c_ab - 2 * d * (sa + sb)                      # RSL
    if p2 >= 0:
        p = math.sqrt(p2)
        t2 = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append(("RSL", (mod2pi(a - t2), p, mod2pi(b - t2))))

    tmp = (6 - d * d + 2 * c_ab + 2 * d * (sa - sb)) / 8                # RLR
    if abs(tmp) <= 1:
        p = mod2pi(TWO_PI - math.acos(tmp))
        t = mod2pi(a - math.atan2(ca - cb, d - sa + sb) + p / 2)
        out.append(("RLR", (t, p, mod2pi(a - b - t + p))))

    tmp = (6 - d * d + 2 * c_ab + 2 * d * (sb - sa)) / 8                # LRL
    if abs(tmp) <= 1:
        p = mod2pi(TWO_PI - math.acos(tmp))
        t = mod2pi(-a - math.atan2(ca - cb, d + sa - sb) + p / 2)
        out.append(("LRL", (t, p, mod2pi(b - a - t + p))))

    res = [(rho * sum(params), word, params) for word, params in out]
    res.sort(key=lambda r: r[0])
    return res


def dubins_segments(q0, word, params, rho, min_len=1e-6):
    """Wandelt ein Dubins-Wort in Segmente um. Rückgabe: (segmente, endpose)."""
    x, y, h = q0
    segs = []
    for ch, v in zip(word, params):
        if ch == "S":
            L = v * rho
            x1, y1 = x + L * math.cos(h), y + L * math.sin(h)
            if L > min_len:
                segs.append({"t": "L", "x0": x, "y0": y, "x1": x1, "y1": y1})
            x, y = x1, y1
        else:
            sgn = 1.0 if ch == "L" else -1.0
            cx = x - sgn * rho * math.sin(h)
            cy = y + sgn * rho * math.cos(h)
            a0 = h - sgn * math.pi / 2
            da = sgn * v
            if v * rho > min_len:
                segs.append({"t": "A", "cx": cx, "cy": cy, "r": rho, "a0": a0, "da": da})
            x = cx + rho * math.cos(a0 + da)
            y = cy + rho * math.sin(a0 + da)
            h = h + da
    return segs, (x, y, wrap(h))


# ── Segment-Hilfsfunktionen ───────────────────────────────────────────────────

def seg_length(s) -> float:
    if s["t"] == "L":
        return math.hypot(s["x1"] - s["x0"], s["y1"] - s["y0"])
    if s["t"] == "A":
        return abs(s["da"]) * s["r"]
    return 0.0


def seg_points(s, step=0.05):
    """Stützpunkte entlang eines Segments (inkl. Anfang und Ende)."""
    if s["t"] == "L":
        n = max(1, int(math.ceil(seg_length(s) / step)))
        return [(s["x0"] + (s["x1"] - s["x0"]) * i / n,
                 s["y0"] + (s["y1"] - s["y0"]) * i / n) for i in range(n + 1)]
    if s["t"] == "A":
        n = max(2, int(math.ceil(seg_length(s) / step)))
        return [(s["cx"] + s["r"] * math.cos(s["a0"] + s["da"] * i / n),
                 s["cy"] + s["r"] * math.sin(s["a0"] + s["da"] * i / n)) for i in range(n + 1)]
    return [(s["x"], s["y"])]


def seg_end_pose(s):
    if s["t"] == "L":                  # rev: rückwärts gefahren – Fahrzeug blickt entgegen der Linie
        h = math.atan2(s["y1"] - s["y0"], s["x1"] - s["x0"])
        return s["x1"], s["y1"], wrap(h + math.pi) if s.get("rev") else h
    if s["t"] == "A":
        a = s["a0"] + s["da"]
        sgn = 1.0 if s["da"] > 0 else -1.0
        return (s["cx"] + s["r"] * math.cos(a), s["cy"] + s["r"] * math.sin(a),
                wrap(a + sgn * math.pi / 2))
    return s["x"], s["y"], s["h1"]


def rotate_seg(s, ang):
    """Segment um den Ursprung drehen."""
    c, si = math.cos(ang), math.sin(ang)
    r = dict(s)

    def rot(x, y):
        return c * x - si * y, si * x + c * y

    if s["t"] == "L":
        r["x0"], r["y0"] = rot(s["x0"], s["y0"])
        r["x1"], r["y1"] = rot(s["x1"], s["y1"])
    elif s["t"] == "A":
        r["cx"], r["cy"] = rot(s["cx"], s["cy"])
        r["a0"] = s["a0"] + ang
    else:
        r["x"], r["y"] = rot(s["x"], s["y"])
        r["h0"], r["h1"] = wrap(s["h0"] + ang), wrap(s["h1"] + ang)
    return r


# ── Pfad-Bauer ────────────────────────────────────────────────────────────────

class PathBuilder:
    """Hängt Segmente aneinander und führt die aktuelle Pose mit.
    Knicke über pivot_tol werden als Drehen auf der Stelle eingefügt."""

    def __init__(self, x, y, h, pivot_tol):
        self.x, self.y, self.h = x, y, h
        self.pivot_tol = pivot_tol
        self.segs = []

    @property
    def pose(self):
        return self.x, self.y, self.h

    def add(self, seg, kind, mow, **extra):
        seg = dict(seg, k=kind, mow=bool(mow), **extra)
        self.segs.append(seg)
        self.x, self.y, self.h = seg_end_pose(seg)

    def pivot_to(self, h, kind="pivot"):
        if abs(wrap(h - self.h)) > 1e-3:
            self.add({"t": "P", "x": self.x, "y": self.y, "h0": self.h, "h1": wrap(h)}, kind, False)

    def line_to(self, x, y, kind, mow, **extra):
        if math.hypot(x - self.x, y - self.y) < 1e-4:
            return
        hh = math.atan2(y - self.y, x - self.x)
        if abs(wrap(hh - self.h)) > self.pivot_tol:
            self.pivot_to(hh)
        self.add({"t": "L", "x0": self.x, "y0": self.y, "x1": x, "y1": y}, kind, mow, **extra)

    def reverse_to(self, x, y, kind, mow=False, **extra):
        """Rückwärts gerade nach (x, y); Blickrichtung bleibt (vorher passend drehen)."""
        if math.hypot(x - self.x, y - self.y) < 1e-4:
            return
        back = wrap(math.atan2(y - self.y, x - self.x) + math.pi)
        if abs(wrap(back - self.h)) > 1e-3:
            self.pivot_to(back)
        self.add({"t": "L", "x0": self.x, "y0": self.y, "x1": x, "y1": y, "rev": True}, kind, mow, **extra)

    def polyline(self, pts, kind, mow, **extra):
        for x, y in pts:
            self.line_to(x, y, kind, mow, **extra)

    def smooth_polyline(self, pts, kind, mow, R, fillet_max, **extra):
        """Wie polyline, aber Knicke bis fillet_max (rad) werden mit einem Bogen vom
        Radius R abgerundet, sofern die angrenzenden Strecken lang genug sind.
        Schärfere Ecken: anhalten und auf der Stelle drehen."""
        P = [(self.x, self.y)] + [tuple(p) for p in pts]
        P = [p for i, p in enumerate(P) if i == 0 or math.dist(p, P[i - 1]) > 1e-4]
        n = len(P)
        if n < 2:
            return
        cut = [0.0] * n                      # Tangentenlänge der Abrundung je Eckpunkt
        turn = [0.0] * n
        for i in range(1, n - 1):
            hin = math.atan2(P[i][1] - P[i - 1][1], P[i][0] - P[i - 1][0])
            hout = math.atan2(P[i + 1][1] - P[i][1], P[i + 1][0] - P[i][0])
            th = wrap(hout - hin)
            turn[i] = th
            if math.radians(2) < abs(th) <= fillet_max:
                t = R * math.tan(abs(th) / 2)
                if t <= 0.5 * min(math.dist(P[i - 1], P[i]), math.dist(P[i], P[i + 1])):
                    cut[i] = t
        for i in range(1, n):
            ax, ay = P[i - 1]
            bx, by = P[i]
            L = math.dist(P[i - 1], P[i])
            ux, uy = (bx - ax) / L, (by - ay) / L
            if i == n - 1 or cut[i] == 0.0:
                self.line_to(bx, by, kind, mow, **extra)
                continue
            t = cut[i]
            self.line_to(bx - ux * t, by - uy * t, kind, mow, **extra)
            sgn = 1.0 if turn[i] > 0 else -1.0
            cx, cy = self.x - sgn * R * uy, self.y + sgn * R * ux
            a0 = math.atan2(self.y - cy, self.x - cx)
            self.add({"t": "A", "cx": cx, "cy": cy, "r": R, "a0": a0, "da": turn[i]}, kind, mow, **extra)

    def extend(self, segs, kind, mow, **extra):
        for s in segs:
            self.add(s, kind, mow, **extra)
