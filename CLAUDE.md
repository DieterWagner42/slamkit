# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Tools for talking directly to a SLAMTEC Slamware robot (Slamware SDP JSON-RPC over TCP, port
1445) without going through the vendor SDK. The wire protocol is reverse-engineered from pcap
captures of the official SDK/app talking to the robot — there is no public spec, so the protocol
details encoded in the Python scripts (RLE codec, STCM binary layout, map orientation/transpose,
angle convention) are the result of that reverse-engineering and should be treated as
load-bearing, not incidental.

Robot address is hardcoded as `192.168.178.182:1445` in each script (overridable via CLI args /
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
- `mower_base/mower_base.ino` — Teensy 4.1 drive firmware (hard real-time part of the mower).
  AS5600 at 1 kHz on Wire1/Wire2 at 400 kHz (1 MHz measured 100 % errors with the robot's pull-ups;
  gear ratio ≈ 73: 300000 counts per wheel rev), wheel
  speed control (voltage-dependent `calcADC` feedforward from the old ESP32 sketch + PI on the
  measured speed), odometry, INA3221 battery with "low"/"critical" flags, light-barrier counter,
  250 ms command watchdog → brake. Talks UDP to the Pi over a patch cable (Teensy 10.42.0.2,
  Pi 10.42.0.1). Types must be declared before the first function (Arduino prototype issue).
- `pi/` — ROS Noetic side on the Orange Pi (Ubuntu, home LAN 192.168.178.182; SSH open). `mower_proto.py` is the UDP packet
  format (STAT 60 B Teensy→Pi at 100 Hz, CMD 18 B Pi→Teensy at 50 Hz, CRC-16/CCITT-FALSE). It
  must match the packed structs in `mower_base.ino`. `mower_base_node.py` publishes `/odom` for
  `slamware_ros_bridge` (the bridge uses only `pose.pose`), plus `/mower/battery*` and
  `/mower/status`. It takes drive commands on `/mower/cmd_vel`, not `/cmd_vel` (the bridge's
  `/cmd_vel` isn't supported). `fake_teensy.py` simulates the Teensy for tests without hardware.
  `teleop_node.py` reads a Sony controller (PS3/PS4/PS5) via evdev `/dev/input/event*`, found by name (the Pro kernel has no joydev, so no js0; L1 = deadman) →
  `/mower/cmd_vel_teleop`, which overrides `/mower/cmd_vel` in `mower_base_node`. The Orange Pi
  has no Bluetooth adapter: use a USB dongle or a USB cable.
  Architecture decision: path following runs on the Pi; the Teensy only does motors/encoders/safety.
- `SlamkitMower/` (gitignored, contains WiFi credentials) — the user's old ESP32 base sketch.
  It is the source of the wheel parameters and the `calcADC` voltage curve.
- `pathplanner/` — lawn-mower coverage planner (the robot is becoming a mower): stdlib HTTP
  server (`server.py`) + vanilla-JS canvas UI (`static/`) for drawing/editing areas, no-go
  zones and transit paths; planning in `planner.py` (shapely: headland laps, boustrophedon
  lanes, Dubins turns via `geom.py`, weighted visibility-graph transfers that prefer mowed
  ground, fill passes for missed wedges). `slamkit.py` polls Slamware getpose and localization
  quality read-only (host from env `SLAMKIT_HOST`, default 127.0.0.1) for the live robot marker;
  `dock_in_map` converts map → planner frame. The same module fetches/uploads the Slamkit
  occupancy map (`fetch_map`, `send_map`, own `rle_decode`/`rle_encode`); saved maps live in
  `pathplanner/projects/maps/` and can be hand-edited in the UI ("▦ Karte" mode: brush/line,
  wall 129 / free 127 / unknown 0). Uploading a map switches the Slamkit to localization-only,
  so edits persist. `mapsync.py` syncs planner areas/transits ↔ Slamkit virtual walls/tracks in both directions. RPC
  `getlines`/`addlines`/`clearlines {"usage": "virtual_wall"|"virtual_track"}`; `lines` = RLE/Base64 of
  20-byte records `<x1 y1 x2 y2 f32, id u32>`. The Slamkit reassigns IDs, so polygons are rebuilt
  from geometry: endpoints within 6 cm join; closed chains become areas, nested chains become holes
  by parity; track chains become transits. Metadata is matched by IoU / Hausdorff distance. It also
  parses SlamkitStudio `.stcm` files: 8 layers of `[u32 size incl. itself][u16 n KV][len-prefixed
  KV][binary]`; grid raw row-major; home dock = name + u8 + 3×f32 + 3 bytes; line = id string +
  4×f32 + u16. Saved maps carry `home_docks`, `walls`, `tracks` and `pois`, and `send_map` restores them.
  Areas are rebuilt from walls with `polygonize` (snapped and noded), so shared edges of split areas
  work; nesting parity marks holes. All non-geometry properties live in Slamkit **POIs**
  (`metadata.group = "maehplaner"`, JSON in `metadata.mower`): one POI per area (inside it), one per
  transit, and one "Mähplaner" POI at the station with settings, schedule and dock. So a Slamkit map
  is self-contained. POI RPC: `getpois` → `{"payload": {name: poi}}`. Write only with
  `setpois {"payload": {...}}`, which replaces ALL POIs, so foreign POIs are passed through. Careful:
  `setpois` with the bare dict returns code 1 but deletes all POIs. `addpoi` answers
  `operation_fail` here. Metadata of ≥ 30 kB round-trips. `returns.py` builds the return-to-dock graph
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
  `rle_encode` (sentinels `0x81`/`0x7F`); `pathplanner/slamkit.py` has its own `rle_decode`.
  Format: 9-byte header `RLE` + sentinel + alternate sentinel + uint32 LE size; tokens
  `[s][count][value]`: count > 0 = run, count == 0 = `value` becomes the new sentinel (that is
  how a literal byte equal to `s` is written). There is NO separate escape byte. This was verified
  byte-exact against SDK output (`maps/sdk_sync.net_response.json` vs. `sdk_sync.raw.bin`); an older
  "s2 = escape" decoder produced striped garbage. `rle_encode` never switches sentinels and
  encodes `0x81`/`0x7F` as runs, which is valid under this rule.
- Occupancy grid pixel values: `0=unknown`, `1-127=free`, `128-255=occupied`; the map API returns
  data row-major (Y outer from `real_y`, X inner from `real_x`) → `reshape(dim_y, dim_x)`, row 0
  at the bottom. (The old "column-major + transpose" claim was an artifact of the broken RLE decoder.)
  Rendering matches the official `map2bmp` formula: `pixel = (uint8_value + 128) % 256`.
  If you touch map decoding, verify against `slamware_sdk_windows_vs19/samples/map2bmp`.
- Laser angle convention: `getlaserscan` returns point angles **CCW relative to the robot heading**,
  the standard ROS convention. This was verified on 2026-10-09 against the map: without negation the
  points land on the walls at 0° offset, with negation left and right are swapped. The scan also
  carries the pose (x, y, yaw). `slamkit_viewer.py`'s `build_laser_xy` still negates the angle. That
  came from an older reverse-engineering note and is probably wrong; `pi/obstacle_node.py` and the
  planner do not negate.
- `.stcm` files (`stcm_upload.py:load_stcm`) are parsed by locating known key names
  (`dimension_height`, `home_dock_pose`) via byte-pattern search rather than a full binary
  schema — see `slamware_sdk_windows_vs19/samples/stcm_parser` for the canonical format if
  extending this.

## Orange Pi deployment

Main robot computer since 2026-10-08: **Orange Pi 5 Pro** (`ssh orangepi5pro`, user `orangepi`, Ethernet
`enP4p65s0` 192.168.178.183, WLAN `wlan0` 192.168.178.181; onboard Bluetooth). It runs Slamkit 5.1.1
(needed `libssl1.0.0` from Ubuntu bionic), the bridge in `~/slamware_ros_bridge`, the planner
(http://192.168.178.183:8080) and `~/mower_ws`. `./deploy_orangepi.sh` targets it by default.
Autostart on the Pro uses systemd units from `pi/systemd/`, installed by `sudo pi/install_autostart.sh`:
`ros-master` (roscore), `slamware-bridge` (roslaunch bridge, then `systemctl restart slamwared`),
`mower` (mower_base.launch) and `mower-planner` (:8080). The restart is needed because slamwared
crashes at boot (it starts before the Slamkit USB device exists, with "boost lock_error" SIGABRT) and
nothing works without it. This replaces the crontab `@reboot start_planner.sh`. **Lidar sleep** (`pi/lidar_sleep_node.py`, part of `mower_base.launch`): after 30 s of
`/mower/docked` it stops slamware-bridge and slamwared, then stops the RPLIDAR A4M1 motor by asserting
DTR on `/dev/rplidar` with HUPCL off. A drive request (`/mower/lidar_wake`, sent by `mower_base_node`
for any non-zero command) or leaving the dock starts the bridge again: about 36 s until the map is
reloaded and the robot localized (`/mower/lidar_ready`). `mower_base_node` refuses to drive while it
is not ready. Software lidar control inside slamwared does not work here. `hibernate` gets undone by
its own watchdog, and `lidar.hibernate_time` (set via RoboStudio's `robo.cube_cfg_dat`) never
triggered, even with on_dock + charging reported by the patched bridge (`pi/bridge_dock_status.py`).
`/etc/sudoers.d/mower-lidar-sleep` allows exactly start/stop slamware-bridge and stop slamwared.
Slamkit logs live in `/var/log/slamware/` (root), not in journald. Since 2026-10-09 this is a
**tmpfs** (fstab), because `slamware_agent` (`agent.service`: Slamtec cloud/MQTT/diagnostics) loops
on "log file name is empty", writing ~9 MB/s and burning 1.5 cores. The agent is stopped. Planner,
map, localization, HomeDock and POIs work without it (RPC port 1445 is slamwared). Whether
RoboStudio needs it is untested. `slamkit-autoload` (oneshot, PartOf the bridge) then runs
`pathplanner/slamkit_autoload.py`. It loads the "current" map (`projects/maps/.current.json`, set whenever the
planner saves a map from the Slamkit or sends one to it, cleared by "Neue Karte beginnen" → RPC
`clearmap` + `setlocalization false`) and relocalizes at `.lastpose.json`. The planner's SlamkitPoller
writes that file whenever quality ≥ 50. `setlocalization true` = localization only (map frozen),
`false` = keep mapping. Logs:
`journalctl -u <unit>`.
The user's PS3 controller (00:19:C1:DE:DF:94) pairs over the onboard Bluetooth without a USB slot.
Its master address was set on the PC with SixaxisPairTool. `pi/ps3_register.sh` (sudo) writes the
BlueZ device info and a hand-built SDP cache record containing the real DS3 report descriptor: BlueZ
5.53's own SDP query to the controller fails here ("error updating services: Input/output error"),
and hid-sony does not replace the descriptor over BT. It also sets `ClassicBondedOnly=false`.
An MHF4/IPEX4 antenna was fitted on 2026-10-09. WLAN went from −83 to −49 dBm (5 GHz, 325 Mbit/s),
and the PS3 controller now connects quickly at normal distance. Before that (no antenna) the BT link
quality was 0 and the controller only worked within a few cm, so when BT or WLAN act flaky, check the
antenna first. Teleop test without the robot: `~/turtle_test.sh` on the Pro (turtlesim on the
RDP display :10, relay `/mower/cmd_vel_teleop` → `/turtle1/cmd_vel`). In
the mower, its single Ethernet port goes to the Teensy (10.42.0.1) and home LAN is WLAN only.
The old Orange Pi 5 is described below.

The planner first ran on the old Orange Pi (`ssh orangepi`, user `dieter`, key `~/.ssh/id_ed25519_orangepi`;
`sudo` needs the user's password, so leave root-level steps to the user).
- Code lives in `~/slamkit/{pathplanner,pi}`. The planner web server is started by
  `~/slamkit/start_planner.sh` (crontab `@reboot`) at http://192.168.178.182:8080, log
  `~/slamkit/planner.log`. shapely 2.0.7 is installed via `pip --user` (Python 3.8).
- ROS package `mower` lives in a separate workspace `~/mower_ws`. Don't touch `~/slamkit_ws`:
  it holds the Slamkit/bridge setup. roscore and `slamware_ros_bridge` are started by the user.
- Update with `./deploy_orangepi.sh`. It never copies `pathplanner/projects/`: the projects on
  the Pi are the master copy now. It also strips CRLF, because Windows line endings broke the
  `#!/usr/bin/env python3` shebang.
- Don't `pkill -f <name>` inside an ssh command whose own command line contains that name: it
  kills the ssh session. Kill by PID instead (`pgrep -f "python3 .*name[.]py"`).
- When testing `mower_base_node` there, remap `_odom_topic:=/mower/odom_test`. Otherwise fake
  odometry reaches the live SLAM through the bridge's `/odom` subscription.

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
