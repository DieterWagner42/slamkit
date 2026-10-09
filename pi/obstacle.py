"""
Hinderniserkennung im Fahrschlauch (reine Rechnung, ohne ROS – auch für den späteren Pfadfolger).

Roboterkoordinaten: x vorn, y links, Ursprung = Lidar (sitzt auf der Achsmitte, installation_pose 0).
Fahrschlauch = Bogen des Fahrbefehls (v, w) mit der Roboterbreite. Gemessen wird der freie Weg
von der Roboterfront (bzw. beim Rückwärtsfahren vom Heck) bis zum ersten Punkt im Schlauch.
"""

import math


def free_distance(points, v, w, width=0.5, front=0.265, rear=0.365, look=3.0):
    """Freier Weg (m) entlang des Fahrbogens bis zum nächsten Hindernis, gemessen ab Front/Heck.
    points: [(x, y), ...] im Roboterrahmen. Drehen auf der Stelle (v ≈ 0) → inf (wird nicht geprüft).
    look: so weit (Bogenlänge ab Lidar) wird geschaut."""
    if abs(v) < 1e-3:
        return math.inf
    sgn = 1.0 if v > 0 else -1.0
    off = front if v > 0 else rear
    half = width / 2.0
    best = math.inf
    if abs(w) < 1e-3 or abs(v / w) > 50.0:             # geradeaus
        for x, y in points:
            s = x * sgn
            if s > 0 and abs(y) <= half and s <= look:
                best = min(best, s)
    else:                                              # Bogen um den Mittelpunkt (0, R)
        R = v / w                                      # Vorzeichen: links (+) / rechts (−)
        aR = abs(R)
        for x, y in points:
            rho = math.hypot(x, y - R)
            if abs(rho - aR) > half:
                continue
            # Winkel vom Roboter zum Punkt um den Mittelpunkt, in Fahrtrichtung positiv
            a0 = math.atan2(-R, 0.0)                    # Roboter vom Mittelpunkt aus gesehen
            ap = math.atan2(y - R, x)
            d = ap - a0
            turn = 1.0 if w > 0 else -1.0               # Lage auf dem Kreis dreht sich mit w
            d = (d * turn) % (2 * math.pi)
            s = d * aR
            if s <= look:
                best = min(best, s)
    return max(0.0, best - off) if best < math.inf else math.inf


def speed_factor(free, stop=0.4, slow=1.2):
    """0 (stehen) … 1 (volle Fahrt) aus dem freien Weg: unter stop 0, über slow 1, dazwischen linear."""
    if free <= stop:
        return 0.0
    if free >= slow:
        return 1.0
    return (free - stop) / (slow - stop)
