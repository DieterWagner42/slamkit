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
  Relocalization is slow (tens of seconds in practice — see `Upload.log`), so don't assume a
  quick round-trip when touching this flow.
- `esp32_pose/esp32_pose.ino` — Arduino sketch for an ESP32; connects to the same robot RPC port
  over WiFi and polls `getpose` every `POLL_MS`. Independent, minimal reimplementation of the
  RPC framing in C++ (no RLE/map handling). Contains hardcoded WiFi credentials — don't touch
  those beyond what's asked.
- `maps/` — accumulated artifacts from reverse-engineering the map format (`.stcm` files, raw
  captures, pcaps, and many `.bmp`/`.png` renders comparing SDK output vs. live-decoded output
  vs. row/column-major and flip variants). These are debugging/comparison artifacts, not test
  fixtures — don't assume they need to stay in sync with the code.
- `slamware_sdk_windows_vs19/` — vendored official Slamtec C++ SDK (headers, prebuilt libs/DLLs,
  bundled Boost, and sample projects such as `samples/stcm_parser` and `samples/map2bmp`). This
  is reference material only, not built or invoked by anything else in the repo. When in doubt
  about map/STCM binary layout or RPC semantics, the SDK headers and the `stcm_parser`/`map2bmp`
  samples are the authoritative source to cross-check against.

## Protocol notes (shared by the Python scripts and the ESP32 sketch)

- Transport: raw TCP JSON-RPC to port 1445. Request: `{"command", "args", "request_id"}`.
  Response correlates via `request_id`; check `result.code == 1` for success.
- Messages are delimited by the literal byte sequence `\n\r\n\r\n` — not newline-delimited JSON.
  Both the Python client (`_recv_one`/`_recv_msg`) and the Arduino sketch buffer bytes until they
  see this delimiter.
- Map and laser payloads are Slamtec's own RLE compression, Base64-encoded on top. `rle_decode`/
  `rle_encode` in the two Python scripts are independent implementations of the same format
  (9-byte header `RLE` + sentinel1 + sentinel2 + uint32 LE size; run-length triples `[s1][count]
  [value]`, escape byte `s2` for literal `s1`). Keep both in sync if the format assumptions
  change.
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
```

`esp32_pose.ino` is built/flashed via the Arduino IDE/CLI against an ESP32 target; requires the
`ArduinoJson` library (>= 6.x).
