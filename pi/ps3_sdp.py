#!/usr/bin/env python3
"""
HID-Dienstbeschreibung (SDP-Eintrag) eines PS3-Controllers abholen, solange er kurz verbunden ist.

BlueZ 5.53 scheitert am Orange Pi 5 Pro beim Abfragen des SDP-Eintrags ("error updating services:
Input/output error") und legt deshalb kein Eingabegerät an. Dieses Skript versucht es selbst, immer
wieder, während man die PS-Taste drückt, und schreibt die Zeile für den BlueZ-Cache:

    python3 ps3_sdp.py 00:19:C1:DE:DF:94 [Sekunden]   → ps3_sdp_<MAC>.txt
"""
import socket
import struct
import sys
import time

MAC = sys.argv[1].upper()
T_END = time.time() + (float(sys.argv[2]) if len(sys.argv) > 2 else 120)


def de_len(b, i):
    """Länge (Kopf, Inhalt) eines SDP-Datenelements an Position i."""
    d = b[i]
    t, s = d >> 3, d & 7
    if t == 0:
        return 1, 0
    if s < 5:
        return 1, [1, 2, 4, 8, 16][s]
    n = {5: 1, 6: 2, 7: 4}[s]
    return 1 + n, int.from_bytes(b[i + 1:i + 1 + n], "big")


def query(sock):
    tid, cont, data = 0, b"\x00", b""
    while True:
        tid += 1
        params = (bytes([0x35, 0x03, 0x19, 0x11, 0x24])        # Suche: UUID 0x1124 (HID)
                  + struct.pack(">H", 0xFFFF)
                  + bytes([0x35, 0x05, 0x0A, 0x00, 0x00, 0xFF, 0xFF])   # alle Attribute
                  + cont)
        sock.send(struct.pack(">BHH", 0x06, tid, len(params)) + params)
        r = sock.recv(4096)
        if r[0] != 0x07:
            raise RuntimeError(f"SDP-Antwort {r[:8].hex()}")
        n = struct.unpack(">H", r[5:7])[0]
        data += r[7:7 + n]
        cont = r[7 + n:]
        if cont[0] == 0:
            return data


while time.time() < T_END:
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
    s.settimeout(3)
    try:
        s.connect((MAC, 1))
        lists = query(s)
    except OSError:
        s.close()
        time.sleep(0.2)
        continue
    s.close()
    h, n = de_len(lists, 0)            # äußere Liste aller Einträge
    i, recs = h, []
    while i < h + n:
        hh, nn = de_len(lists, i)
        recs.append(lists[i:i + hh + nn])
        i += hh + nn
    if not recs:
        print("leere Antwort, nochmal …")
        continue
    rec = recs[0]
    out = f"ps3_sdp_{MAC.replace(':', '')}.txt"
    open(out, "w").write(f"0x00010000={rec.hex().upper()}\n")
    print(f"OK: SDP-Eintrag ({len(rec)} Bytes) in {out}")
    sys.exit(0)
print("Kein SDP-Eintrag bekommen")
sys.exit(1)
