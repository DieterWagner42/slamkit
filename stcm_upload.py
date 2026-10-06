#!/usr/bin/env python3
"""
Slamware STCM Upload + Localization
  1. Read an STCM file and encode map data
  2. Upload via setmapandpose (JSON-RPC over TCP)
  3. Enable localization via setlocalization
  4. Poll current pose via getpose in a loop

Protocol: raw JSON-RPC, messages delimited by b"\n\r\n\r\n"
"""

import socket
import json
import base64
import struct
import time
import math
import random
import sys

HOST = "192.168.178.105"
PORT = 1445
DELIMITER = b"\n\r\n\r\n"
TIMEOUT = 60.0
RELOC_TIMEOUT = 90.0     # s to wait for localization quality; relocalization takes ~40 s
RELOC_QUALITY = 50

RLE_S1 = 0x81
RLE_S2 = 0x7F


# ── RLE encoder ───────────────────────────────────────────────────────────────

def rle_encode(data: bytes) -> bytes:
    """Slamtec RLE: 9-byte header (RLE + s1 + s2 + uint32_LE size) + body.
    Run: [s1][count][value].  Escape: [s2] emits literal s1.
    """
    s1, s2 = RLE_S1, RLE_S2
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        v = data[i]
        j = i + 1
        while j < n and data[j] == v and (j - i) < 255:
            j += 1
        run_len = j - i
        if v == s1 or v == s2 or run_len >= 4:
            out.extend([s1, run_len, v])
        else:
            out.extend(data[i:j])
        i = j
    header = b"RLE" + bytes([s1, s2]) + struct.pack("<I", n)
    return bytes(header) + bytes(out)


# ── STCM parser ────────────────────────────────────────────────────────────────

def _parse_kv_section(data: bytes, pos: int) -> tuple[dict, int]:
    """Read [uint16 count][kv pairs] from pos; return (props dict, new pos)."""
    count = struct.unpack_from("<H", data, pos)[0]; pos += 2
    props = {}
    for _ in range(count):
        klen = struct.unpack_from("<H", data, pos)[0]; pos += 2
        key = data[pos:pos + klen].decode("ascii"); pos += klen
        vlen = struct.unpack_from("<H", data, pos)[0]; pos += 2
        val = data[pos:pos + vlen].decode("ascii"); pos += vlen
        props[key] = val
    return props, pos


def load_stcm(path: str) -> dict:
    """Parse STCM file. Returns dict: dim_x, dim_y, origin_x, origin_y, resolution,
    map_bytes, and optionally pose_x/pose_y/pose_yaw from any embedded pose layer."""
    import re as _re
    with open(path, "rb") as f:
        data = f.read()
    assert data[:4] == b"STCM", f"Not an STCM file: {path}"

    # ── Occupancy grid layer ───────────────────────────────────────────────────
    # 'dimension_height' is always the first KV key in the grid layer section.
    # Layout: [uint16 kv_count][uint16 key_len]['dimension_height']...
    m = _re.search(b"dimension_height", data)
    assert m, f"No grid layer found in STCM: {path}"
    grid_props, grid_data_pos = _parse_kv_section(data, m.start() - 4)

    dim_x      = int(grid_props["dimension_width"])
    dim_y      = int(grid_props["dimension_height"])
    origin_x   = float(grid_props["origin_x"])
    origin_y   = float(grid_props["origin_y"])
    resolution = float(grid_props["resolution_x"])

    map_size = dim_x * dim_y
    assert grid_data_pos + map_size <= len(data), f"STCM too small for {dim_x}x{dim_y}"
    map_bytes = data[grid_data_pos:grid_data_pos + map_size]

    # ── Pose layer (optional) ──────────────────────────────────────────────────
    # Pose-map binary: [uint16 name_len][name bytes][0x00][float32 x][float32 y][float32 yaw]...
    pose_x = pose_y = pose_yaw = None
    m2 = _re.search(b"home_dock_pose", data)
    if m2:
        # 'home_dock_pose' is the value of the 'usage' KV — binary data starts
        # right after the pose-map KV section ends.
        # Find the KV section for this pose layer by locating its usage value.
        # The KV section end is at m2.end() (after the usage value string).
        pose_bin_pos = m2.end()
        # Parse: [uint16 name_len][name][0x00][float32 x][float32 y][float32 yaw]
        if pose_bin_pos + 2 < len(data):
            nlen = struct.unpack_from("<H", data, pose_bin_pos)[0]
            off = pose_bin_pos + 2 + nlen + 1  # skip name + null byte
            if off + 12 <= len(data):
                pose_x, pose_y, pose_yaw = struct.unpack_from("<fff", data, off)

    result = {
        "dim_x": dim_x, "dim_y": dim_y,
        "origin_x": origin_x, "origin_y": origin_y,
        "resolution": resolution,
        "map_bytes": map_bytes,
        "pose_x": pose_x, "pose_y": pose_y, "pose_yaw": pose_yaw,
    }
    return result


# ── JSON-RPC client ───────────────────────────────────────────────────────────

class RpcClient:
    def __init__(self, host: str, port: int):
        self._sock = socket.create_connection((host, port), timeout=TIMEOUT)
        self._sock.settimeout(TIMEOUT)
        self._buf = b""

    def _recv_msg(self) -> bytes:
        while DELIMITER not in self._buf:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise ConnectionError("Connection closed by robot")
            self._buf += chunk
        msg, self._buf = self._buf.split(DELIMITER, 1)
        return msg

    def call(self, command: str, args, request_id: int | None = None) -> dict:
        if request_id is None:
            request_id = random.randint(100_000_000, 999_999_999)
        msg = json.dumps(
            {"args": args, "command": command, "request_id": request_id},
            separators=(",", ":")
        ).encode() + DELIMITER
        self._sock.sendall(msg)
        resp_bytes = self._recv_msg()
        return json.loads(resp_bytes)

    def close(self):
        self._sock.close()


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    stcm_path = sys.argv[1] if len(sys.argv) > 1 else r"D:\KI\slamkit\maps\soll.stcm"

    # 1. Load STCM
    print(f"Loading {stcm_path} ...")
    stcm = load_stcm(stcm_path)
    print(f"  {stcm['dim_x']}x{stcm['dim_y']} cells  "
          f"origin=({stcm['origin_x']:.4f}, {stcm['origin_y']:.4f})  "
          f"res={stcm['resolution']}")

    rle_data = rle_encode(stcm["map_bytes"])
    map_b64 = base64.b64encode(rle_data).decode()
    ratio = len(rle_data) / len(stcm["map_bytes"]) * 100
    print(f"  Encoded: {len(stcm['map_bytes'])} B -> RLE {len(rle_data)} B ({ratio:.1f}%) -> B64 {len(map_b64)} chars")

    # 2. Connect
    print(f"\nConnecting to {HOST}:{PORT} ...")
    client = RpcClient(HOST, PORT)
    print("  Connected.")

    # 3. Upload map
    print("\nUploading map (setmapandpose) ...")
    resp = client.call("setmapandpose", args=[
        {
            "kind": 0,
            "map": {
                "dimension_x": stcm["dim_x"],
                "dimension_y": stcm["dim_y"],
                "map_data": map_b64,
                "real_x": stcm["origin_x"],
                "real_y": stcm["origin_y"],
                "resolution": stcm["resolution"],
                "timestamp": 0,
                "type": 0,
            },
            "partially": False,
            "type": 0,
        },
        {"pitch": 0, "roll": 0, "x": 0, "y": 0, "yaw": 0, "z": 0},
    ])
    code = resp.get("result", {}).get("code", "?")
    print(f"  code={code}  {'OK' if code == 1 else 'ERROR'}")
    if code != 1:
        print(f"  Response: {resp}")
        client.close()
        return

    # 4. Enable localization
    print("\nEnabling localization (setlocalization) ...")
    resp = client.call("setlocalization", args={"value": True})
    code = resp.get("result", {}).get("code", "?")
    print(f"  code={code}  {'OK' if code == 1 else 'ERROR'}")

    # 5. Recover localization — use CLI args, else STCM pose layer, else map center
    if len(sys.argv) > 3:
        loc_x, loc_y = float(sys.argv[2]), float(sys.argv[3])
        src = "CLI args"
    elif stcm["pose_x"] is not None:
        loc_x, loc_y = stcm["pose_x"], stcm["pose_y"]
        src = "STCM pose layer"
    else:
        loc_x = stcm["origin_x"] + (stcm["dim_x"] * stcm["resolution"]) / 2
        loc_y = stcm["origin_y"] + (stcm["dim_y"] * stcm["resolution"]) / 2
        src = "map center (fallback)"
    print(f"\nWaiting 3s for localization mode to initialize ...")
    time.sleep(3)
    print(f"Recovering localization at ({loc_x:.4f}, {loc_y:.4f})  [{src}] ...")
    resp = client.call("recoverlocalization", args={
        "area": {"height": 0, "width": 0, "x": loc_x, "y": loc_y},
        "options": None,
    })
    code = resp.get("result", {}).get("code", "?")
    print(f"  code={code}  {'OK' if code == 1 else 'ERROR'}  full={resp}")

    # 6. Poll localization quality until stable (max RELOC_TIMEOUT)
    print(f"\nWaiting for localization quality >= {RELOC_QUALITY} (max {RELOC_TIMEOUT:.0f}s) ...")
    deadline = time.monotonic() + RELOC_TIMEOUT
    while True:
        resp = client.call("getlocalizationquality", args=None)
        quality = resp.get("result", "?")
        print(f"  quality={quality}")
        if isinstance(quality, (int, float)) and quality >= RELOC_QUALITY:
            break
        if time.monotonic() >= deadline:
            print(f"  WARNING: quality did not reach {RELOC_QUALITY} within "
                  f"{RELOC_TIMEOUT:.0f}s - poses below may be unreliable")
            break
        time.sleep(1)

    # 6. Poll pose
    print("\nPolling pose (Ctrl+C to stop):\n  {'x':>8} {'y':>8} {'yaw_deg':>9}")
    print("  " + "-" * 30)
    try:
        while True:
            resp = client.call("getpose", args=None)
            r = resp.get("result", {})
            if isinstance(r, dict):
                x   = r.get("x", 0.0)
                y   = r.get("y", 0.0)
                yaw = r.get("yaw", 0.0)
                print(f"  {x:8.4f} {y:8.4f} {math.degrees(yaw):9.2f}°")
            else:
                print(f"  {resp}")
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nStopped.")

    client.close()


if __name__ == "__main__":
    main()
