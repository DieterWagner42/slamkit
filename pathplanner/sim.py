"""
Simulation: Verhalten bei blockierten Bahnen (läuft später so auf dem Roboter).

Der Roboter kennt Hindernisse NICHT vorab, er bemerkt sie erst beim Anfahren. Er führt pro
Bahn eine Liste offener Intervalle [u0, u1] (Koordinate entlang der Bahn) mit der Info,
von welchem Ende aus sie angefahren werden dürfen. Regeln:

  - Bahnstück abfahren, bis Ende erreicht oder Hindernis bemerkt.
  - Hindernis bei u: [Start, u] ist gemäht; der Rest [u, u1] darf nur noch vom anderen
    Ende her angefahren werden (die Hindernis-Ausdehnung ist unbekannt).
  - Wird ein Rest von der anderen Seite her angefahren und trifft wieder aufs Hindernis,
    ist das verbleibende Stück zwischen beiden Treffpunkten das Hindernis selbst → verworfen.
  - Nächster Schritt = billigster Kandidat:
      a) offenes Intervall über ein erlaubtes Ende anfahren
         (Kosten: Weg + Richtungswechsel × Wenderadius)
      b) nach einem Hindernis ein Stück gerade zurücksetzen, quer auf eine der nächsten
         3 Bahnen wechseln und dort in gleicher
         Richtung weiterfahren (Kosten: Querabstand). Ist der Wechselweg blockiert, wird
         der nächste Kandidat genommen → Ergebnis: nächste freie Bahn.
    Ist ein Rest von beiden Enden her blockiert (zwei Hindernisse auf einer Bahn), fährt der
    Roboter seine Mitte seitlich an; ist auch die blockiert, gilt das Stück als Hindernis.
    Fahrwege (Wechsel, Leerfahrten) werden bevorzugt über bereits gemähte Bahnen gelegt:
    jeder Meter über ungemähtem Gras kostet unmowed_penalty-fach.
    Daraus ergibt sich: Bahn k blockiert → Nachbarbahn k+1 bis zum Ende → Wende in Bahn k
    von der anderen Seite bis zum Hindernis → zurück auf k+1 → normal weiter mit k+2.

Gerechnet wird im gedrehten System der Fläche (Bahnen parallel zur x-Achse).
"""

import bisect
import math

EPS = 1e-6


def simulate(plan, area_id, obstacles, clearance=0.05, max_steps=5000):
    lanes = [l for l in plan["lanes"] if l["area"] == area_id]
    if not lanes:
        return {"error": "Fläche hat keine Bahnen"}
    # Streifen-Abschnitte haben eigene Bahnrichtung – simuliert wird der Hauptbereich
    by_angle = {}
    for l in lanes:
        by_angle.setdefault(round(l["angle"], 6), []).append(l)
    lanes = max(by_angle.values(), key=len)
    st = plan["settings"]
    R = st["turn_radius"]
    s = plan["spacing"]
    reach = st["cut_width"] / 2 + clearance        # Abstand Mittelpunkt ↔ Hindernisrand beim Erkennen
    ang = lanes[0]["angle"]
    ca, sa = math.cos(ang), math.sin(ang)

    def to_rot(x, y):
        return ca * x + sa * y, -sa * x + ca * y

    def to_world(x, y):
        return [round(ca * x - sa * y, 3), round(sa * x + ca * y, 3)]

    obs = [(*to_rot(o["x"], o["y"]), o["r"] + reach) for o in obstacles]

    def blocked_ivs(y):
        out = []
        for ox, oy, rr in obs:
            dy = abs(y - oy)
            if dy < rr:
                h = math.sqrt(rr * rr - dy * dy)
                out.append((ox - h, ox + h))
        return out

    def is_blocked(x, y):
        return any(b0 < x < b1 for b0, b1 in blocked_ivs(y))

    def first_block_on(a, b, n=20):
        """Erster blockierter Punkt auf der Strecke a→b (oder None)."""
        for i in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            if any(math.hypot(q[0] - ox, q[1] - oy) < rr for ox, oy, rr in obs):
                return q
        return None

    # Bahnen in Planreihenfolge; offene Intervalle [u0, u1, lo_ok, hi_ok]
    lanes.sort(key=lambda l: l["order"])
    L = [{"scan": l["scan"], "y": l["y"], "iv": [[l["xa"], l["xb"], True, True]]} for l in lanes]

    log = []           # {"k": "mow"|"travel"|"shift", "p": [[x,y],[x,y]]} bzw. {"k": "hit", "p": [x,y]}
    lost = []          # nicht erreichbare Reststücke (= Hindernis), Weltkoordinaten
    first = lanes[0]
    x = first["xa"] if first["dir"] > 0 else first["xb"]
    pos = (x, first["y"])
    head = 0.0 if first["dir"] > 0 else math.pi
    cur = 0
    just_blocked = False

    def add(kind, a, b):
        if math.dist(a, b) > 1e-4:
            log.append({"k": kind, "p": [to_world(*a), to_world(*b)]})

    def cleanup(lane):
        keep = []
        for iv in lane["iv"]:
            if iv[1] - iv[0] < 0.05:
                continue
            keep.append(iv)      # beidseitig blockiert: bleibt für seitlichen Einstieg ("mid")
        lane["iv"] = keep

    def mow(li, iv, x0, d):
        """Ab x0 in Richtung d (±1) mähen bis Intervallende oder Hindernis."""
        nonlocal pos, head, cur, just_blocked
        lane = L[li]
        y = lane["y"]
        end = iv[1] if d > 0 else iv[0]
        hits = [b0 if d > 0 else b1 for b0, b1 in blocked_ivs(y)
                if (d > 0 and x0 - EPS <= b0 < end) or (d < 0 and end < b1 <= x0 + EPS)]
        stop = (min(hits) if d > 0 else max(hits)) if hits else end
        add("mow", (x0, y), (stop, y))
        lane["iv"].remove(iv)
        # Teil hinter dem Startpunkt (nur bei seitlichem Einstieg mitten in ein Intervall)
        if d > 0 and x0 - iv[0] > EPS:
            lane["iv"].append([iv[0], x0, iv[2], True])
        if d < 0 and iv[1] - x0 > EPS:
            lane["iv"].append([x0, iv[1], True, iv[3]])
        if hits:
            log.append({"k": "hit", "p": to_world(stop, y)})
            if d > 0:
                lane["iv"].append([stop, iv[1], False, iv[3]])
            else:
                lane["iv"].append([iv[0], stop, iv[2], False])
        cleanup(lane)
        pos, head, cur, just_blocked = (stop, y), (0.0 if d > 0 else math.pi), li, bool(hits)

    # ── Fahrkosten: Meter über ungemähtem Gras zählen W-fach ──────────────────
    # Gemähte Flächen sind bekannt hindernisfrei und werden nicht plattgefahren.
    W = st.get("unmowed_penalty", 4.0)
    by_scan = {}
    for li, lane in enumerate(L):
        by_scan.setdefault(lane["scan"], []).append(li)
    scan_y = sorted((L[v[0]]["y"], k) for k, v in by_scan.items())
    ys = [y for y, _ in scan_y]

    def unmowed_at(x, y):
        i = bisect.bisect_left(ys, y)
        for j in (i - 1, i):
            if 0 <= j < len(ys) and abs(ys[j] - y) < s / 2:
                for li in by_scan[scan_y[j][1]]:
                    if any(iv[0] < x < iv[1] for iv in L[li]["iv"]):
                        return True
        return False

    def route_cost(pts):
        cost = 0.0
        for a, b in zip(pts, pts[1:]):
            d = math.dist(a, b)
            n = max(1, int(d / (s / 2)))
            for k in range(n):
                t = (k + 0.5) / n
                q = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
                cost += d / n * (W if unmowed_at(*q) else 1.0)
        return cost

    def heading_cost(pts, h_end):
        h, c = head, 0.0
        for a, b in zip(pts, pts[1:]):
            if math.dist(a, b) > 1e-6:
                hh = math.atan2(b[1] - a[1], b[0] - a[0])
                c += abs(math.remainder(hh - h, 2 * math.pi))
                h = hh
        return R * (c + abs(math.remainder(h_end - h, 2 * math.pi)))

    def best_route(target, h_end):
        """Günstigster Anfahrweg: direkt, erst längs dann quer, oder erst quer dann längs.
        Wege durch (in der Simulation bekannte) Hindernisse werden ausgeschlossen –
        der echte Roboter würde dort ausweichen bzw. neu planen."""
        best = None
        for pts in ([pos, target], [pos, (target[0], pos[1]), target], [pos, (pos[0], target[1]), target]):
            pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-6]
            if any(first_block_on(a, b) for a, b in zip(pts, pts[1:])):
                continue
            c = route_cost(pts) + heading_cost(pts, h_end)
            if best is None or c < best[0]:
                best = (c, pts)
        if best is None:
            best = (route_cost([pos, target]) + 100.0, [pos, target])
        return best

    back = max(0.3, reach)          # m, Zurücksetzen vor dem Querwechsel
    rejected = set()
    for _ in range(max_steps):
        cands = []
        for li, lane in enumerate(L):
            for iv in lane["iv"]:
                if iv[2]:
                    cands.append((math.dist(pos, (iv[0], lane["y"])), "end", li, iv, iv[0], +1))
                if iv[3]:
                    cands.append((math.dist(pos, (iv[1], lane["y"])), "end", li, iv, iv[1], -1))
                if not iv[2] and not iv[3]:
                    # beidseitig blockiert (z. B. zwischen zwei Hindernissen): Mitte seitlich anfahren
                    xm = (iv[0] + iv[1]) / 2
                    cands.append((math.dist(pos, (xm, lane["y"])), "mid", li, iv, xm, +1))
                # seitlicher Wechsel nach einem Hindernis: zurücksetzen, quer auf Bahn 1..3 weiter
                ds = abs(lane["scan"] - L[cur]["scan"])
                if just_blocked and 1 <= ds <= 3:
                    d = 1 if head == 0.0 else -1
                    xs = pos[0] - d * back
                    if iv[0] + EPS < xs < iv[1] - EPS and (li, round(xs, 4)) not in rejected:
                        cands.append((abs(lane["y"] - pos[1]), "shift", li, iv, xs, d))
        if not cands:
            break
        # Nur die nächstgelegenen Kandidaten genau bewerten (Rechenzeit)
        cands.sort(key=lambda c: c[0])
        scored = []
        for _, kind, li, iv, x0, d in cands[:16]:
            tgt = (x0, L[li]["y"])
            if kind == "shift":
                pts = [pos, (x0, pos[1]), tgt]
                scored.append((route_cost(pts) + 0.1, kind, li, iv, x0, d, pts))
            else:
                rc, pts = best_route(tgt, 0.0 if d > 0 else math.pi)
                scored.append((rc, kind, li, iv, x0, d, pts))
        cost, kind, li, iv, x0, d, route_pts = min(scored, key=lambda c: c[0])
        target = (x0, L[li]["y"])
        via = (x0, pos[1])                       # Punkt nach dem Zurücksetzen
        if kind == "shift" and not is_blocked(*target):
            q = first_block_on(via, target)
            if q is not None:
                # Wechselweg führt durchs Hindernis → diesen Kandidaten verwerfen
                log.append({"k": "hit", "p": to_world(*q)})
                rejected.add((li, round(x0, 4)))
                continue
        if kind == "shift" and is_blocked(*target):
            # Nachbarbahn ist an dieser Stelle ebenfalls blockiert: Intervall dort teilen
            log.append({"k": "hit", "p": to_world(*target)})
            lane = L[li]
            lane["iv"].remove(iv)
            lane["iv"] += [[iv[0], x0, iv[2], False], [x0, iv[1], False, iv[3]]]
            cleanup(lane)
            continue
        if kind == "mid" and (is_blocked(*target) or
                              any(first_block_on(a, b) for a, b in zip(route_pts, route_pts[1:]))):
            # Mitte nicht erreichbar → das Stück ist das Hindernis selbst
            log.append({"k": "hit", "p": to_world(*target)})
            L[li]["iv"].remove(iv)
            lost.append([to_world(iv[0], L[li]["y"]), to_world(iv[1], L[li]["y"])])
            continue
        if kind == "end" and is_blocked(*target):
            log.append({"k": "hit", "p": to_world(*target)})
            iv[2 if d > 0 else 3] = False
            cleanup(L[li])
            continue
        for a, b in zip(route_pts, route_pts[1:]):
            add("shift" if kind == "shift" else "travel", a, b)
        mow(li, iv, x0, d)
        rejected.clear()

    mowed = sum(math.dist(*e["p"]) for e in log if e["k"] == "mow")
    total = sum(l["xb"] - l["xa"] for l in lanes)
    return {"log": log, "lost": lost,
            "obstacles": obstacles,
            "stats": {"lane_m": round(total, 1), "mowed_m": round(mowed, 1),
                      "lost_m": round(sum(math.dist(*p) for p in lost), 1),
                      "hits": sum(1 for e in log if e["k"] == "hit"),
                      "travel_m": round(sum(math.dist(*e["p"]) for e in log if e["k"] != "mow" and e["k"] != "hit"), 1)}}
