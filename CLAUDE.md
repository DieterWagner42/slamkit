# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Tools for talking directly to a SLAMTEC Slamware robot (Slamware SDP JSON-RPC over TCP, port
1445) without going through the vendor SDK. The wire protocol is reverse-engineered from pcap
captures of the official SDK/app talking to the robot — there is no public spec, so the protocol
details encoded in the Python scripts (RLE codec, STCM binary layout, map orientation/transpose,
angle convention) are the result of that reverse-engineering and should be treated as
load-bearing, not incidental.

Robot address is hardcoded as `192.168.178.105:1445` in each script (overridable via CLI args /
sketch constants).

## Components

- `slamkit_viewer.py` — live matplotlib viewer. Background thread polls the robot
  (`getsystemresource`, `getknownarea`, `getmapdata`, `getlaserscan`) at `POLL_HZ`, decodes the
  RLE/Base64 map and laser blobs, and a `FuncAnimation` redraws the occupancy grid, laser scan,
  and robot pose/info panel.
- `stcm_upload.py` — parses a `.stcm` map file, RLE/Base64-encodes it, and pushes it to the robot
  via `setmapandpose`, then drives the relocalization sequence: `setlocalization` →
  `recoverlocalization` → poll `getlocalizationquality` until it reaches 50, then poll `getpose`.
  The relocalization seed is chosen as: CLI `loc_x loc_y` → pose stored in the STCM → map
  center. Relocalization is slow (the robot-side `Upload.log` shows ~40 s); the quality poll waits up
  to `RELOC_TIMEOUT` (90 s), then warns and falls through to pose polling anyway. Default STCM path is the absolute `D:\KI\slamkit\maps\soll.stcm`.
- `esp32_pose/esp32_pose.ino` — Arduino sketch for an ESP32; connects to the same robot RPC port
  over WiFi and polls `getpose` every `POLL_MS`. Independent, minimal reimplementation of the
  RPC framing in C++ (no RLE/map handling). Contains hardcoded WiFi credentials — don't touch
  those beyond what's asked.
- `teensy_pose/teensy_pose.ino` — Teensy 4.1 port of the ESP32 sketch over wired Ethernet
  (QNEthernet, DHCP; Teensy has no WiFi). Unlike the ESP32 version it keeps only one `getpose`
  in flight: it sends the next request after the matching `request_id` reply arrives, or after
  `RESP_TIMEOUT_MS`.
- `motor_test/motor_test.ino` — Teensy 4.1 drive bring-up: MCP4728 DAC (`Wire`, ch A/B =
  left/right speed magnitude) + digital direction and stop pins per motor, two AS5600 encoders on `Wire1`/`Wire2`
  (fixed address 0x36, so one per bus). Serial command interface, ramping, command timeout.
  Step 1 toward the goal: Teensy follows a path using Slamware pose fused with wheel odometry.
- `pathplanner/` — lawn-mower coverage planner (the robot is becoming a mower): stdlib HTTP
  server (`server.py`) + vanilla-JS canvas UI (`static/`) for drawing/editing areas, no-go
  zones and transit paths; planning in `planner.py` (shapely: headland laps, boustrophedon
  lanes, Dubins turns via `geom.py`, weighted visibility-graph transfers that prefer mowed
  ground, fill passes for missed wedges). `returns.py` builds the return-to-dock graph
  (low battery: robot may only drive inside areas or on transits) and holds the reference
  lookup the robot will run. `sim.py` simulates the on-robot rule for lanes
  blocked by unknown obstacles; it is written to be ported to the Teensy. `robotlink.py`
  defines the proposed PC↔robot protocol (same framing as Slamware, port 4500).
  `fake_robot.py` stands in for the robot. Frame: dock = origin. `pathplanner/README.md`
  has the algorithm details and the protocol table.
- `maps/` — accumulated artifacts from reverse-engineering the map format (`.stcm` files, raw
  captures, pcaps, and many `.bmp`/`.png` renders comparing SDK output vs. live-decoded output
  vs. row/column-major and flip variants). These are debugging/comparison artifacts, not test
  fixtures — don't assume they need to stay in sync with the code.
- `slamware_sdk_windows_vs19/` — vendored official Slamtec C++ SDK (headers, prebuilt libs/DLLs,
  bundled Boost, and sample projects such as `samples/stcm_parser` and `samples/map2bmp`). This
  is reference material only, not built or invoked by anything else in the repo. When in doubt
  about map/STCM binary layout or RPC semantics, the SDK headers and the `stcm_parser`/`map2bmp`
  samples are the authoritative source to cross-check against.

`maps/`, `slamware_sdk_windows_vs19/` and `*.log` are gitignored — they exist only in the local
working copy, so a fresh clone does not contain them. Don't reference them from code
paths that must work elsewhere.

## Protocol notes (shared by the Python scripts and the ESP32 sketch)

- Transport: raw TCP JSON-RPC to port 1445. Request: `{"command", "args", "request_id"}`.
  Response correlates via `request_id`; check `result.code == 1` for success.
- Messages are delimited by the literal byte sequence `\n\r\n\r\n` — not newline-delimited JSON.
  Both the Python client (`_recv_one`/`_recv_msg`) and the Arduino sketch buffer bytes until they
  see this delimiter.
- Map and laser payloads are Slamtec's own RLE compression, Base64-encoded on top. The codec is
  split across the scripts: `slamkit_viewer.py` has only `rle_decode`, `stcm_upload.py` has only
  `rle_encode` (sentinels `0x81`/`0x7F`). Format: 9-byte header `RLE` + sentinel1 + sentinel2 +
  uint32 LE size; run-length triples `[s1][count][value]`, escape byte `s2` for literal `s1`.
  No shared module — keep both halves in sync if the format assumptions change.
- Occupancy grid pixel values: `0=unknown`, `1-127=free`, `128-255=occupied`; the map API returns
  data column-major (X outer, Y inner) and `decode_map` transposes it to `(dim_y, dim_x)`.
  Rendering matches the official `map2bmp` formula: `pixel = (uint8_value + 128) % 256`.
  If you touch map decoding, verify against `slamware_sdk_windows_vs19/samples/map2bmp`.
- Laser angle convention: the robot reports angle increasing CCW in a left-handed system, which
  is CW in a standard Y-up right-handed frame — `slamkit_viewer.py`'s `build_laser_xy` negates
  the angle to convert.
- `.stcm` files (`stcm_upload.py:load_stcm`) are parsed by locating known key names
  (`dimension_height`, `home_dock_pose`) via byte-pattern search rather than a full binary
  schema — see `slamware_sdk_windows_vs19/samples/stcm_parser` for the canonical format if
  extending this.

## Running

No build step, package manifest, or test suite in this repo.

```
pip install numpy matplotlib          # slamkit_viewer.py dependencies (stdlib otherwise)
python slamkit_viewer.py [host] [port]
python stcm_upload.py [stcm_path] [loc_x loc_y]

pip install shapely                   # pathplanner dependency
python pathplanner/server.py [port]   # http://127.0.0.1:8080, projects saved to pathplanner/projects/
python pathplanner/fake_robot.py      # test robot on 127.0.0.1:4500
```

There are no automated tests for the planner. Quick check: plan `pathplanner/sample_project.json`
via `planner.plan_project`, then look at `stats` (coverage %, warnings). Running it with
`sim.simulate(plan, "a1", [])` should report mowed_m == lane_m.

`esp32_pose.ino` is built/flashed via the Arduino IDE/CLI against an ESP32 target; requires the
`ArduinoJson` library (>= 6.x). `teensy_pose.ino` needs the Teensyduino board package (board
"Teensy 4.1"), plus the `QNEthernet` and `ArduinoJson` (>= 7, uses `JsonDocument`) libraries. Build check:
`arduino-cli compile --fqbn teensy:avr:teensy41 <sketch_dir>`.
