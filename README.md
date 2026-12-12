# bumblebee

Control of cheap WiFi drones from a PC. Two app protocols are supported, selected with `--drone`:
- `--drone rcfpv` (default): RCFPVPro app drones (Broadream mini foldable & co.), see [PROTOCOL.md](PROTOCOL.md)
- `--drone kyufo`: KY UFO app drones (cooingdv, Bouffalo BL60x WiFi, e.g. Kavoid SHX K55), see [PROTOCOL-KYUFO.md](PROTOCOL-KYUFO.md)

`--ip` defaults to the family's address (192.168.28.1 / 192.168.169.1).

```
cargo build --release
bumblebee cheat                 # task-oriented cheat sheet (recipes, keys, files)
```

## Option A: the PC joins the drone's WiFi
```
bumblebee probe                 # video only, no flight commands
bumblebee fly                   # keyboard + video
bumblebee --drone kyufo probe   # same for a KY UFO drone
bumblebee --drone kyufo fly
```

Without hardware: `bumblebee --ip 127.0.0.2 [--drone kyufo] fake-drone` in one terminal, then the same
commands with `--ip 127.0.0.2` (e.g. `view`, `mission missions/test_square.txt`). The kyufo fake drone
takes `--variant gl|tc` and `--loss 0.1` (fragment loss, exercises retransmission).

## Option B: through the ESP32-C6 bridge (the PC keeps its own WiFi)
The ESP32 joins the drone's WiFi and relays everything over USB (~790 KB/s measured, enough for the video).
The ESP32 resends the control frame by itself at 25 Hz. If the PC stops responding for 600 ms,
it sends a failsafe frame (LAND for standard drones, hover for optical-flow ones) for 3 s, then stops.

```
# flash the firmware (once)
cd bridge-fw && cargo run --release        # or: espflash flash --chip esp32c6 target/.../bridge-fw

bumblebee --esp /dev/ttyACM0 esp-scan                       # find the drone's SSID
bumblebee --esp /dev/ttyACM0 --ssid "<DRONE SSID>" probe    # every command works with --esp
bumblebee --esp /dev/ttyACM0 --ssid "<DRONE SSID>" fly
bumblebee --esp /dev/ttyACM0 esp-bench                      # USB throughput
```
The drone's IP is taken from the DHCP gateway. Use `--ip` to force another one.
`--drone kyufo` needs bridge firmware v2 (drone port 8800, raw relay); RCFPV works with v1 and v2.

### ESP32-S3 boards (Seeed XIAO ESP32S3, M5Stack StickS3)
`bridge-fw-s3/` builds the same firmware (shared `main.rs`) for the S3. It needs the Xtensa
toolchain, **pinned to 1.95** (the esp 1.100 nightly produces binaries that hang before `main`):
```
cargo install espup --locked
espup install --targets esp32s3 --toolchain-version 1.95.0.0 --name esp195
. ~/export-esp.sh            # (or the export file printed by espup)
cd bridge-fw-s3 && cargo build --release
espflash flash --chip esp32s3 target/xtensa-esp32s3-none-elf/release/bridge-fw-s3
```
Measured with a XIAO ESP32S3 + external antenna: -31 dBm, 20 fps on a detailed scene
(USB-Serial-JTAG ~630 KB/s is the limit), vs 13 fps for an ESP32-C6 board without antenna.

Original ESP32 flash backup: `backups/esp32c6-original-flash.bin`
(to restore: `espflash write-bin --chip esp32c6 0 backups/esp32c6-original-flash.bin`).

## Layout
- `src/protocol/`: one module per drone family behind the `DroneProtocol` trait (tests against values from the APKs)
  - `rcfpv.rs`: frames, checksums, video decryption and reassembly
  - `kyufo.rs`: BL60x fragments, selective ACKs carrying the fly command, MCU messages
  - `jpeg.rs`: standard JPEG header generator (KY UFO drones strip it) and a small encoder for the simulator
- `src/drone.rs`: protocol-independent driver (control loop, 1 s pulses like the app, video thread)
- `src/link.rs`, `src/esp.rs`: UDP / ESP32 bridge transports
- `src/mission.rs`: mission scripts (`missions/`)
- `src/sim.rs`, `src/sim_kyufo.rs`: fake drones (`bumblebee --ip 127.0.0.2 [--drone kyufo] fake-drone`)
- `bridge-proto/`: PC <-> ESP32 wire format (COBS), `no_std`
- `bridge-fw/`: ESP32-C6 firmware (esp-hal + esp-radio + embassy)
- `bridge-fw-s3/`: same firmware for ESP32-S3 (symlinked sources), plus `examples/alive.rs` board bring-up probe
