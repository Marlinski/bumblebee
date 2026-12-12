---
name: bumblebee
description: Use when operating, testing or extending the bumblebee drone project (Rust): connecting to cheap WiFi toy drones (rcfpv / kyufo / kyufo-rtsp), viewing video, flying, missions, SLAM / 3D mapping and the scene viewer, camera calibration, the fake-drone simulator, or building/flashing the ESP32 USB<->WiFi bridge firmware.
---

# bumblebee: operating manual for agents

bumblebee controls cheap WiFi toy drones from a PC, either directly (the PC joins the drone's
WiFi) or through an ESP32 USB<->WiFi bridge, and does monocular SLAM, 3D scenes, camera
calibration and simulation. Pure Rust. Public GitHub repo.

Human-oriented quick reference: `./target/release/bumblebee cheat` (source: `src/cheat.rs`).
Always confirm a flag with `bumblebee <command> --help` before using it; do not invent options.

## Safety rules (non-negotiable)

- **Never send flight commands without the human present and explicitly confirming**, in this
  session, for this specific action. Flight commands: `fly`, `mission` (without `--dry-run`),
  anything that calls takeoff / calibrate / flip. A toy drone with spinning props can injure.
- Safe without confirmation (read-only or ground-only):
  - `probe`, `view`, `record`, `rtsp-probe`, `map --live`: video only, never a flight command.
  - `mission <file> --dry-run`: parse only, no connection.
  - `diag`: sends neutral control frames with NO takeoff flag (motors stay off); still ask the
    human that the drone sits on the ground, since it does talk to the flight controller.
  - Everything against the simulator (`--ip 127.0.0.2`), `scene`, `map <recording>`,
    `calibrate`, `calib-pattern`, `cheat`.
- Emergency stop: SPACE in the `fly` / `mission` window cuts the motors (the drone drops).
  ESC lands (fly) or aborts and lands (mission). Ctrl-C during a mission aborts and lands.
- The bridge has a failsafe: if the PC goes silent for 600 ms it sends LAND (or hover on
  optical-flow drones) for 3 s (RCFPV). With kyufo the drone applies its own link-loss behaviour.
- Do not touch the serial port (`/dev/ttyACM*`) or run `espflash` unless the human asks.

## Build and test

```sh
cargo build --release              # must stay warning-free
cargo test --release               # unit tests (2 are #[ignore]: vendor_headers, bench_extract)
./target/release/bumblebee --help
cargo run --release --example slam_sim [n_frames]          # SLAM accuracy on rendered frames
cargo run --release --example slam_dir -- <rec dir> [camera.txt]
cargo run --release --example detect_board -- <rec dir>    # checkerboard hit rate
```
Opt-in test against the vendor library (needs the APK's .so, never committed):
`KYUFO_GL_SO=path/to/libuav_gl.so cargo test --release -- --ignored vendor_headers`.

## Architecture map

| Path | Role |
|---|---|
| `src/main.rs` | CLI (clap): every subcommand, `fly` key handling, `HELP` key text |
| `src/protocol/mod.rs` | `DroneProtocol` trait (pure state machines, no I/O), `DroneKind`, `Sticks`, `VideoFrame`, `Ports` |
| `src/protocol/rcfpv.rs` | RCFPVPro family: UDP 7080, control frames, video XOR "encryption", reassembly |
| `src/protocol/kyufo.rs` | KY UFO BL60x: UDP 8800 fragments, selective ACKs carrying the fly command, MCU messages |
| `src/protocol/kyufo_rtsp.rs` | KY UFO legacy (K55): RTSP video, GL fly frames on UDP 7099 |
| `src/protocol/jpeg.rs` | JPEG header generator (BL60x strips headers) + small encoder for the sim |
| `src/drone.rs` | Protocol-independent driver: control loop, 1 s command pulses like the app, video thread, trim |
| `src/link.rs` | Transport: direct UDP or ESP32 bridge |
| `src/esp.rs` | Host side of the bridge (`EspLink`): scan, connect, ports, TCP tunnel (fw v3+), bench |
| `src/rtsp.rs` | Minimal RTSP client + RTP/JPEG (RFC 2435) depacketizer |
| `src/viewer.rs` | minifb video window (main thread), `flip` = display-only 180 deg rotation |
| `src/recorder.rs` | Raw JPEG recorder + `frames.csv` |
| `src/mission.rs` | Mission language parser and open-loop runner |
| `src/slam/` | Monocular SLAM: `features` (FAST + ORB-like), `geometry`, `map`, `tracker`, `eval` (ATE) |
| `src/scene.rs`, `src/scene_view.rs` | Scene folder save/load (points, keyframes, mesh) and CPU 3D viewer |
| `src/calib/` | Checkerboard `pattern`, `detect`, `solve` (Zhang + LM), `run` (`calibrate` command) |
| `src/camera.rs` | Pinhole + radial distortion model, `key = value` camera files (`cameras/*.txt`) |
| `src/sim.rs`, `src/sim_kyufo.rs`, `src/sim3d.rs` | Fake drones (rcfpv, kyufo) and the ray-cast living-room world with drift physics |
| `src/cheat.rs` | `bumblebee cheat` content (data) and renderer |
| `bridge-proto/` | PC <-> ESP32 wire format (COBS), `no_std` |
| `bridge-fw/` | ESP32-C6 bridge firmware (esp-hal + embassy), source of truth for `main.rs` |
| `bridge-fw-s3/` | Same firmware for ESP32-S3 (`src/bin/main.rs` is a symlink to bridge-fw's), `examples/alive.rs` StickS3 bring-up |
| `missions/*.txt` | Mission scripts (`test_square.txt`) |
| `cameras/*.txt` | Calibrated cameras (`broadream-foldable.txt`, raw upside-down 640x360) |

Docs: `README.md` (usage, bridge flashing), `PROTOCOL.md` (RCFPV wire format),
`PROTOCOL-KYUFO.md` (KY UFO BL60x + legacy family, bridge v2 notes).

## Drone families (`--drone`, global flag)

| `--drone` | Drones | WiFi name | Default IP |
|---|---|---|---|
| `rcfpv` (default) | Broadream mini foldable & RCFPVPro drones | `WiFiUFO_*` | 192.168.28.1 (also .25.1 / .24.1 via `--ip`) |
| `kyufo` | KY UFO app, Bouffalo BL60x | `FLOW-*` | 192.168.169.1 |
| `kyufo-rtsp` | KY UFO legacy family, e.g. Kavoid K55 | `FLOW_WIFI-*` | 192.168.1.1 |

Other global flags: `--ip <IP>`, `--esp <serial port>`, `--ssid <name>`, `--password <pw>`
(default empty: drones are open), `--flip`.

## Commands (exact syntax)

```sh
bumblebee probe [--seconds 5] [--snapshot f.jpg]        # read-only: model, opflow, fps
bumblebee view [--record DIR]                           # read-only window: R record, P snapshot, ESC
bumblebee record OUT [--seconds 60]                     # record only (human flies with the remote)
bumblebee rtsp-probe [--port 7070] [--path webcam] [--seconds 5] [--view] [--snapshot f.jpg]
bumblebee diag [--seconds 6]                            # fps with control off/on, motors stay off
bumblebee fly [--record DIR]                            # FLIGHT: human confirmation required
bumblebee mission FILE [--dry-run] [--record DIR] [--no-view]   # FLIGHT unless --dry-run
bumblebee esp-scan | esp-status | esp-bench [--bytes N] # need --esp PORT
bumblebee calib-pattern [OUT=checkerboard.svg]
bumblebee calibrate DIR [--square-mm 25] [--max-views 40] [--dist-coeffs 2] [--tilt-deg 15] [--out camera.txt]
bumblebee map [SOURCE] [--live] [--camera cameras/broadream-foldable.txt] [--out DIR] [--no-view]
bumblebee scene DIR [--snapshot f.jpg] [--kf N]
bumblebee fake-drone [--opflow] [--variant gl|tc] [--loss 0.0] [--model 7] [--fps 20] [--drift 0.15] [--truth f.csv]
bumblebee cheat [--width N]
```

`fly` keys (from `HELP` in `src/main.rs`): C gyro calibrate (on the ground, flat) | T takeoff |
L land | SPACE emergency stop | Z/W S Q/A D pitch/roll | Up/Down throttle | Left/Right yaw |
SHIFT + direction trim (saved in `bumblebee-trim.txt`), 0 reset trim | 1/2/3 speed (starts low) |
F flip | H headless | V switch camera | R record | P snapshot | ESC land and quit.

`scene` viewer keys: drag orbit, right-drag pan, wheel zoom, arrows orbit, W/S zoom,
M textured mesh, C cameras, I keyframe images, T trajectory, P points, N/B next/previous
keyframe viewpoint, +/- point size, R reset, ESC quit. Headless check: `scene DIR --snapshot out.jpg`.

### Mission files

```text
# comment (anything after '#')
calibrate                       # gyro calibration, then waits 1.5 s
takeoff                         # then waits 3 s
hover 2                         # neutral sticks for 2 s (alias: wait)
move pitch=50 yaw=-60 for 1.5   # axes roll pitch throttle|thr yaw, offsets in [-127, 127]
flip forward|back|left|right
repeat 4                        # block until 'end'
  move pitch=40 for 1
end
land
stop                            # emergency stop (motors off)
```
Open loop: no position feedback, the drone drifts. A mission refuses to fly if no video arrives
within 5 s (frame format unknown). Always validate with `--dry-run` first.

## Typical workflows

**First contact with a real drone** (human connects the WiFi or the bridge):
1. `bumblebee [--drone K] probe --snapshot first.jpg` -> check `video=true`, model, opflow, fps.
2. `bumblebee [--drone K] --flip view` -> visual check (Broadream: use `--flip`).
3. Drone on the ground: `bumblebee [--drone K] diag` -> fps with control off/on.
4. Only with the human present and confirming: `bumblebee [--drone K] --flip fly`.

**Through the bridge**: `bumblebee --esp /dev/ttyACM0 esp-scan`, then add
`--esp /dev/ttyACM0 --ssid <SSID>` to any command. Drone IP = DHCP gateway (`--ip` overrides).
Firmware requirements: rcfpv v1+, kyufo v2+, kyufo-rtsp v3+ (TCP tunnel); `esp-status` shows the version.

**Mapping**: `bumblebee view --record captures/run1` (or `fly --record`), then
`bumblebee map captures/run1 --no-view` -> `captures/run1/scene/`, then
`bumblebee scene captures/run1/scene --snapshot /tmp/x.jpg` to check without a window.
`map --live` maps the live video (read-only) into `captures/map_<unix time>`.

**Simulator end-to-end test** (no hardware; run the fake drone in the background):
```sh
./target/release/bumblebee --ip 127.0.0.2 fake-drone --truth truth.csv &      # rcfpv
./target/release/bumblebee --ip 127.0.0.2 probe --seconds 3
./target/release/bumblebee --ip 127.0.0.2 mission missions/test_square.txt --no-view --record /tmp/sim1
./target/release/bumblebee map /tmp/sim1 --no-view
./target/release/bumblebee --ip 127.0.0.2 --drone kyufo fake-drone --variant tc --loss 0.1 &   # kyufo
```
Use the same `--ip` and `--drone` on both sides. There is no fake drone for `kyufo-rtsp`.
Stop the fake drone afterwards (`kill %1` or `pkill -x bumblebee`).

**Camera calibration**: `calib-pattern` -> print at 100 % -> measure a square (the user's printed
board: 22.875 mm, not 25) -> `view --record captures/calib` while moving the board ->
`calibrate captures/calib --square-mm 22.875 --out cameras/<name>.txt` (needs >= 8 detections)
-> `map ... --camera cameras/<name>.txt`.

**Bridge firmware** (only when the human asks; flashing touches hardware):
- ESP32-C6: `cd bridge-fw && cargo run --release` (runner = `espflash flash --monitor --chip esp32c6`).
  Toolchain: stable + `riscv32imac-unknown-none-elf`.
- ESP32-S3 (XIAO ESP32S3, M5Stack StickS3): toolchain pinned to `esp195`
  (`espup install --targets esp32s3 --toolchain-version 1.95.0.0 --name esp195`, then
  `. ~/export-esp.sh`), `cd bridge-fw-s3 && cargo build --release`, then
  `espflash flash --chip esp32s3 target/xtensa-esp32s3-none-elf/release/bridge-fw-s3`.
- Edit firmware in `bridge-fw/src/bin/main.rs` (the S3 file is a symlink). Wire-format
  changes go in `bridge-proto/` and must stay compatible with `src/esp.rs`.

## Files

- Recording `captures/<dir>/`: `frames.csv` (`index,t_seconds,frame_id,roll,pitch,throttle,yaw,file`)
  + `images/frame_NNNNNN.jpg` (raw JPEGs as received). R in view/fly records to `captures/<unix time>`,
  P saves `captures/snap_<unix time>[_n].jpg`.
- Scene folder: `camera.txt points.ply keyframes.csv trajectory.csv mesh.obj mesh.mtl images/`.
- Camera file (`cameras/*.txt`): `key = value` lines `width height fx fy cx cy k1 k2 k3 tilt_deg`, `#` comments.
- `bumblebee-trim.txt` (cwd): `roll pitch yaw` trim written by `fly`.

## Known gotchas

- The Broadream camera is mounted upside down: `--flip` rotates the **display only**;
  recordings, snapshots and `cameras/broadream-foldable.txt` are the raw (upside-down) image.
- The S3 needs the `esp195` toolchain: the newer esp 1.100 toolchain builds binaries that hang
  before `main` on the ESP32-S3 (see `bridge-fw-s3/rust-toolchain.toml`).
- The StickS3 has no automatic download mode: hold the side button until the green LED blinks,
  flash, then one click to boot the new firmware.
- "Port busy" on `/dev/ttyACM0`: a previous bumblebee process holds it. Stop it with
  `pkill -x bumblebee`. Never `pkill -f bumblebee`: it matches and kills your own shell command.
- `ls` is aliased to `eza` in the user's shell: use `command ls` when parsing output.
- `minifb` windows must run on the main thread; commands with a window need a display.
  For headless checks use `--no-view`, `scene --snapshot`, `probe --snapshot`.
- `--drone kyufo` with `--esp` refuses bridge firmware v1; kyufo-rtsp needs v3+.
- KY UFO drones report no battery/altitude/IMU; the K55's IR obstacle avoidance runs on the
  drone itself and cannot be switched from bumblebee (PROTOCOL-KYUFO.md).

## Repository hygiene (public repo)

- Never commit `/apk`, `/download`, `/decompiled*`, `*.apk`, `/captures`, `/backups`, logs,
  trim files (all in `.gitignore`), nor real SSIDs, MAC addresses, personal names or emails.
  Use placeholders: `WiFiUFO_xxxxxx`, `FLOW-xxxx`, `FLOW_WIFI-xxxx`, `<DRONE SSID>`.
- Commit often with descriptive messages; no Co-Authored-By / AI attribution trailers.
- `cargo build --release` warning-free and `cargo test --release` green before committing.
- `.claude/` is ignored except `.claude/skills/` (this skill).
