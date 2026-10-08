#!/usr/bin/env python3
"""
Slamware Robot Visualizer
Connects via JSON-RPC over TCP to a Slamware robot (port 1445).
Displays: occupancy map, robot pose, laser scan, system info.

Protocol reverse-engineered from pcap analysis:
  - JSON messages delimited by \\n\\r\\n\\r\\n
  - Map data: RLE-compressed, Base64-encoded occupancy grid (uint8 per pixel)
    Values: 0=unknown, 1-127=free (brighter=more confident), 128-255=occupied
  - Laser scan: RLE-compressed, Base64-encoded array of 12-byte structs:
    [float32 dist_m][float32 angle_rad][uint8 valid][uint8 quality][uint8 pad x2]
"""

import socket
import json
import base64
import struct
import threading
import time
import sys
import math
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec

HOST = "192.168.178.182"
PORT = 1445
DELIMITER = b"\n\r\n\r\n"
TIMEOUT_S = 5.0
POLL_HZ = 4          # target polling rate
MAX_LASER_DIST = 15  # metres — clip farther points


# ── RLE codec ─────────────────────────────────────────────────────────────────

def rle_decode(b64_str: str) -> bytes:
    """Base64-decode then RLE-decompress a Slamtec blob."""
    raw = base64.b64decode(b64_str)
    # 9-byte header: 'RLE'(3) + sentinel1(1) + sentinel2(1) + uint32 size LE(4)
    assert raw[:3] == b"RLE", f"Bad signature: {raw[:3]!r}"
    s = raw[3]    # current sentinel, starts as 0x81; raw[4] (0x7F) is the alternate one
    target = struct.unpack_from("<I", raw, 5)[0]
    out = bytearray()
    i = 9
    data = raw
    while i < len(data) and len(out) < target:
        b = data[i]
        if b == s:                          # [s][count][value]
            count = data[i + 1]
            value = data[i + 2]
            i += 3
            if count:                       # run
                out.extend(bytes([value]) * count)
            else:                           # count 0: value becomes the new sentinel
                s = value
        else:
            out.append(b)
            i += 1
    return bytes(out[:target])  # clip: a run can overshoot target by up to 255 bytes


def decode_map(b64_str: str, dim_x: int, dim_y: int) -> np.ndarray:
    """RLE-decode map → float32 RGBA image (dim_y × dim_x × 4).

    Matches the official Slamtec map2bmp formula: pixel = (uint8_value + 128) % 256
      0   (unknown)  → 128 → mid-grey
      127 (free)     → 255 → white
      128 (occupied) →   0 → black
    """
    raw = np.frombuffer(rle_decode(b64_str), dtype=np.uint8)
    if len(raw) != dim_x * dim_y:
        raw = raw[: dim_x * dim_y]
    # Network protocol sends row-major (Y outer, X inner) → (dim_y, dim_x), row 0 = real_y
    grid = raw.reshape(dim_y, dim_x)

    # (uint8 + 128) mod 256  →  normalise to [0,1]
    pixel = ((grid.astype(np.int32) + 128) % 256).astype(np.float32) / 255.0

    rgba = np.ones((dim_y, dim_x, 4), dtype=np.float32)
    rgba[..., 0] = pixel
    rgba[..., 1] = pixel
    rgba[..., 2] = pixel
    return rgba


def decode_laser(b64_str: str):
    """RLE-decode laser scan → list of (dist_m, angle_rad, valid)."""
    raw = rle_decode(b64_str)
    stride = 12  # float32 dist + float32 angle + uint8 valid + uint8 qual + 2 pad
    n = len(raw) // stride
    points = []
    for i in range(n):
        off = i * stride
        dist, angle = struct.unpack_from("<ff", raw, off)
        valid = raw[off + 8]
        points.append((dist, angle, bool(valid)))
    return points


# ── JSON-RPC client ────────────────────────────────────────────────────────────

class SlamwareClient:
    def __init__(self, host: str, port: int):
        self._host = host
        self._port = port
        self._sock: socket.socket | None = None
        self._buf = b""
        self._next_id = 1
        self._lock = threading.Lock()

    def connect(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(TIMEOUT_S)
        s.connect((self._host, self._port))
        self._sock = s
        self._buf = b""

    def disconnect(self):
        if self._sock:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def call(self, command: str, args=None):
        with self._lock:
            rid = self._next_id
            self._next_id += 1
            msg = json.dumps({"command": command, "args": args, "request_id": rid})
            self._sock.sendall(msg.encode() + DELIMITER)
            while True:
                resp = self._recv_one()
                if resp.get("request_id") == rid:
                    return resp.get("result")

    def _recv_one(self) -> dict:
        while DELIMITER not in self._buf:
            chunk = self._sock.recv(131072)
            if not chunk:
                raise ConnectionError("Disconnected")
            self._buf += chunk
        idx = self._buf.index(DELIMITER)
        msg = self._buf[:idx]
        self._buf = self._buf[idx + len(DELIMITER):]
        return json.loads(msg)


# ── Shared state ───────────────────────────────────────────────────────────────

class RobotState:
    def __init__(self):
        self.lock = threading.Lock()
        self.map_rgba: np.ndarray | None = None
        self.map_extent = [-1.0, 1.0, -1.0, 1.0]   # [x0, x1, y0, y1] in metres
        self.laser_pts: list[tuple] = []             # (dist, angle_rad, valid)
        self.pose = (0.0, 0.0, 0.0)                 # x, y, yaw
        self.battery_pct = 0
        self.charging = False
        self.board_temp_c = 0.0
        self.sdp_version = ""
        self.error_msg = ""
        self.last_update = 0.0


# ── Polling thread ─────────────────────────────────────────────────────────────

def poll_loop(state: RobotState, stop_event: threading.Event):
    client = SlamwareClient(HOST, PORT)
    while not stop_event.is_set():
        try:
            if not client.connected:
                print(f"Connecting to {HOST}:{PORT}…")
                client.connect()
                client.call("heartbeat", {"operation": "synctime"})
                info = client.call("getsdpversion")
                if info:
                    with state.lock:
                        state.sdp_version = info.get("sdp_version", "?")
                print("Connected:", state.sdp_version)

            # ── system resource ──
            res = client.call("getsystemresource")
            if res and res.get("code") == 1:
                with state.lock:
                    state.battery_pct  = res.get("battery_percentage", 0)
                    state.charging     = bool(res.get("is_charging", 0))
                    state.board_temp_c = res.get("board_temperature10", 0) / 10.0

            # ── known area → map ──

            area = client.call("getknownarea", {"kind": 0, "partially": False, "type": 0})
            if area and area.get("code") == 1:
                x0, y0 = area["min_x"], area["min_y"]
                w  = area["max_x"] - x0
                h  = area["max_y"] - y0
                mres = client.call("getmapdata", {
                    "area": {"x": x0, "y": y0, "width": w, "height": h},
                    "kind": 0, "partially": False, "type": 0,
                })
                if mres and mres.get("code") == 1:
                    dx   = mres["dimension_x"]
                    dy   = mres["dimension_y"]
                    rx   = mres["real_x"]
                    ry   = mres["real_y"]
                    res_ = mres["resolution"]
                    rgba = decode_map(mres["map_data"], dx, dy)
                    extent = [rx, rx + dx * res_, ry, ry + dy * res_]
                    with state.lock:
                        state.map_rgba   = rgba
                        state.map_extent = extent

            # ── laser scan + pose ──
            scan = client.call("getlaserscan")
            if scan and scan.get("code") == 1:
                px   = scan.get("x", 0.0)
                py   = scan.get("y", 0.0)
                pyaw = scan.get("yaw", 0.0)
                pts  = decode_laser(scan["laser_points"])
                with state.lock:
                    state.pose      = (px, py, pyaw)
                    state.laser_pts = pts
                    state.last_update = time.time()
                    state.error_msg = ""

        except Exception as exc:
            with state.lock:
                state.error_msg = str(exc)
            print(f"[poll error] {exc}")
            client.disconnect()
            time.sleep(2)
            continue

        time.sleep(1.0 / POLL_HZ)


# ── Matplotlib visualizer ──────────────────────────────────────────────────────

def build_laser_xy(pts, pose):
    """Convert polar scan to world-frame XY arrays (valid points only)."""
    rx, ry, ryaw = pose
    xs, ys = [], []
    for dist, angle, valid in pts:
        if not valid or dist <= 0 or dist > MAX_LASER_DIST:
            continue
        # SDK header: "increase CCW in left-hand system" = CW in standard Y-up frame
        # → negate angle to convert from LHS-CW to RHS-CCW
        world_angle = ryaw - angle
        xs.append(rx + dist * math.cos(world_angle))
        ys.append(ry + dist * math.sin(world_angle))
    return np.array(xs), np.array(ys)


def run_viewer(state: RobotState, stop_event: threading.Event):
    fig = plt.figure(figsize=(13, 9), facecolor="#1a1a2e")
    gs  = GridSpec(1, 2, figure=fig, width_ratios=[4, 1], wspace=0.03)

    ax_map  = fig.add_subplot(gs[0])
    ax_info = fig.add_subplot(gs[1])

    for ax in (ax_map, ax_info):
        ax.set_facecolor("#1a1a2e")
        for spine in ax.spines.values():
            spine.set_color("#333355")

    ax_map.set_title("Slamware Live Map", color="white", fontsize=13, pad=8)
    ax_map.tick_params(colors="#888888")
    ax_map.set_xlabel("x  [m]", color="#888888")
    ax_map.set_ylabel("y  [m]", color="#888888")
    ax_map.set_aspect("equal")

    ax_info.axis("off")

    # Placeholder artists
    map_img  = ax_map.imshow(
        np.full((2, 2, 4), 0.33, dtype=np.float32),
        origin="lower", extent=[-1, 1, -1, 1], zorder=1,
    )
    scan_sc  = ax_map.scatter([], [], s=2.5, c="#00e5ff", zorder=3, alpha=0.85,
                               linewidths=0)
    robot_sc = ax_map.scatter([], [], s=120, c="#ff4444", zorder=5,
                               marker="o", linewidths=1.5, edgecolors="white")
    arrow    = ax_map.annotate(
        "", xy=(0, 0), xytext=(0, 0),
        arrowprops=dict(arrowstyle="->", color="#ff4444", lw=2.0),
        zorder=6,
    )
    info_txt = ax_info.text(
        0.05, 0.97, "", transform=ax_info.transAxes,
        color="white", fontsize=10, va="top", fontfamily="monospace",
        linespacing=1.7,
    )
    status_txt = ax_map.text(
        0.01, 0.01, "", transform=ax_map.transAxes,
        color="#ff4444", fontsize=9, va="bottom",
    )

    ARROW_LEN = 0.25  # metres

    def update(_frame):
        with state.lock:
            rgba      = state.map_rgba
            extent    = state.map_extent[:]
            pts       = state.laser_pts[:]
            pose      = state.pose
            bat       = state.battery_pct
            charging  = state.charging
            temp      = state.board_temp_c
            ver       = state.sdp_version
            err       = state.error_msg
            t_upd     = state.last_update

        # ── map ──
        if rgba is not None:
            map_img.set_data(rgba)
            map_img.set_extent(extent)
            ax_map.set_xlim(extent[0] - 0.1, extent[1] + 0.1)
            ax_map.set_ylim(extent[2] - 0.1, extent[3] + 0.1)

        # ── laser scan ──
        lx, ly = build_laser_xy(pts, pose)
        if lx.size > 0:
            scan_sc.set_offsets(np.column_stack([lx, ly]))
        else:
            scan_sc.set_offsets(np.empty((0, 2)))

        # ── robot pose ──
        rx, ry, ryaw = pose
        robot_sc.set_offsets([[rx, ry]])
        tip_x = rx + ARROW_LEN * math.cos(ryaw)
        tip_y = ry + ARROW_LEN * math.sin(ryaw)
        arrow.set_position((rx, ry))
        arrow.xy = (tip_x, tip_y)

        # ── info panel ──
        age = time.time() - t_upd if t_upd else 999
        bat_icon = "⚡" if charging else "🔋"
        info_lines = [
            f"SDP  {ver}",
            "",
            f"Pose  x = {rx:+.3f} m",
            f"      y = {ry:+.3f} m",
            f"    yaw = {math.degrees(ryaw):+.1f}°",
            "",
            f"Scan  {len(pts)} pts",
            f"Valid {sum(1 for _,_,v in pts if v)}",
            "",
            f"Bat   {bat} %  {bat_icon}",
            f"Temp  {temp:.1f} °C",
            "",
            f"Lag   {age*1000:.0f} ms",
        ]
        info_txt.set_text("\n".join(info_lines))

        status_txt.set_text(f"⚠ {err}" if err else "")

        return map_img, scan_sc, robot_sc, info_txt, status_txt

    ani = FuncAnimation(fig, update, interval=200, blit=False, cache_frame_data=False)

    plt.tight_layout(pad=1.2)
    fig.canvas.manager.set_window_title("Slamware Visualizer")

    try:
        plt.show()
    finally:
        stop_event.set()


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    global HOST, PORT
    if len(sys.argv) > 1:
        HOST = sys.argv[1]
    if len(sys.argv) > 2:
        PORT = int(sys.argv[2])

    state      = RobotState()
    stop_event = threading.Event()

    poll_thread = threading.Thread(
        target=poll_loop, args=(state, stop_event), daemon=True
    )
    poll_thread.start()

    run_viewer(state, stop_event)
    stop_event.set()
    poll_thread.join(timeout=3)
    print("Bye.")


if __name__ == "__main__":
    main()
