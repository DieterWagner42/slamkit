"""
UDP-Protokoll Pi ↔ Teensy (mower_base). Gegenstück: mower_base/mower_base.ino.

Direktverbindung per Patchkabel: Pi 10.42.0.1, Teensy 10.42.0.2.
Alle Werte little-endian, Pakete fester Länge, CRC-16/CCITT-FALSE über alles vor dem CRC.

Teensy → Pi, Port STAT_PORT, 100 Hz:  STAT
Pi → Teensy, Port CMD_PORT, 50 Hz:    CMD  (kommt 250 ms kein gültiges CMD: Teensy bremst)

Ein verlorenes Paket ist egal – das nächste ersetzt es (kein Nachsenden, kein Stau).
"""

import struct

STAT_PORT = 5600          # auf dem Pi
CMD_PORT = 5601           # auf dem Teensy
VERSION = 2

# STAT: magic, ver, flags, seq, t_us,
#       x, y, th, v, w, vl, vr, batt_v, batt_a, chg_v, chg_a,
#       cmd_seq, enc_err_l, enc_err_r, lsr_count, lsr_period_ms, crc
STAT_FMT = "<4sBBHI11fHHHHHH"
STAT_SIZE = struct.calcsize(STAT_FMT)   # 68
STAT_MAGIC = b"MWST"

# Flags im STAT
F_BRAKE = 0x01            # Bremse aktiv
F_WATCHDOG = 0x02         # Stopp wegen fehlender Befehle
F_ENC_ERROR = 0x04        # Encoder-Lesefehler in letzter Zeit
F_INA_OK = 0x08           # Akkumessung gültig
F_ESTOP = 0x10            # Not-Aus (Eingang)
F_BATT_LOW = 0x20         # Akku schwach (Zeitfilter auf dem Teensy) → Plan abbrechen, zur Station
F_BATT_CRIT = 0x40        # Akku kritisch → sofort anhalten
F_CHARGING = 0x80         # Ladestrom fließt (steht in der Station)

# CMD: magic, ver, mode, seq, a, b, crc
CMD_FMT = "<4sBBHffH"
CMD_SIZE = struct.calcsize(CMD_FMT)     # 18
CMD_MAGIC = b"MWCM"

MODE_STOP = 0             # bremsen
MODE_DRIVE = 1            # a = v [m/s], b = w [rad/s]
MODE_WHEELS = 2           # a = v_links, b = v_rechts [m/s]
MODE_RESET_ODOM = 3       # Odometrie auf 0 setzen, dann bremsen
MODE_COAST = 4            # Motoren aus, ohne Bremse (z. B. zum Schieben)


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (Polynom 0x1021, Start 0xFFFF). Prüfwert "123456789" → 0x29B1."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


STAT_FIELDS = ("magic", "ver", "flags", "seq", "t_us", "x", "y", "th", "v", "w", "vl", "vr",
               "batt_v", "batt_a", "chg_v", "chg_a", "cmd_seq", "enc_err_l", "enc_err_r", "lsr_count",
               "lsr_period_ms", "crc")


def pack_cmd(seq: int, mode: int, a: float = 0.0, b: float = 0.0) -> bytes:
    body = struct.pack(CMD_FMT[:-1], CMD_MAGIC, VERSION, mode, seq & 0xFFFF, a, b)
    return body + struct.pack("<H", crc16(body))


def unpack_cmd(data: bytes):
    if len(data) != CMD_SIZE or data[:4] != CMD_MAGIC or crc16(data[:-2]) != struct.unpack("<H", data[-2:])[0]:
        return None
    _, ver, mode, seq, a, b, _ = struct.unpack(CMD_FMT, data)
    return {"ver": ver, "mode": mode, "seq": seq, "a": a, "b": b}


def pack_stat(**kw) -> bytes:
    vals = [STAT_MAGIC, VERSION] + [kw.get(f, 0) for f in STAT_FIELDS[2:-1]]
    body = struct.pack(STAT_FMT[:-1], *vals)
    return body + struct.pack("<H", crc16(body))


def unpack_stat(data: bytes):
    """dict oder None (falsche Länge/Kennung/CRC)."""
    if len(data) != STAT_SIZE or data[:4] != STAT_MAGIC:
        return None
    if crc16(data[:-2]) != struct.unpack("<H", data[-2:])[0]:
        return None
    return dict(zip(STAT_FIELDS, struct.unpack(STAT_FMT, data)))
