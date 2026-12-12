# KY UFO drone protocol (Kavoid SHX K55 and other cooingdv / Bouffalo BL60x drones)

Reverse engineered from the Android app **KY UFO 1.8.0** (`com.cooingdv.kyufo`, versionCode 60).
Sources: the Java code (jadx) and the arm64 native libraries `libuav_gl.so` / `libuav_tc.so`
(Ghidra). Function names in `snake_case` are exported symbols of those libraries. Java
classes are under `com.cooingdv.kyufo` unless they start with `bl60xmjpeg` (`com.cooingdv.bl60xmjpeg`).
Implementation: [`src/protocol/kyufo.rs`](src/protocol/kyufo.rs), fake drone: [`src/sim_kyufo.rs`](src/sim_kyufo.rs).

```
bumblebee --drone kyufo probe          # video only, never sends flight commands
bumblebee --drone kyufo fly
bumblebee --ip 127.0.0.2 --drone kyufo fake-drone [--variant gl|tc] [--loss 0.1]
```

## Two transports, tried in parallel

`MainActivity.onCreate` starts `UAV.startServer()` (BL60x, below) **and** `SocketClient.start()`.
`MainApplication` starts `UdpClient`. The app uses whichever answers.

| | BL60x (`bl60xmjpeg`) — implemented | Legacy camera module — not implemented |
|---|---|---|
| Drone IP | `192.168.169.1` (`GLJni.nativeStart` → `mjpeg_ndk_start("192.168.169.1", "8800")`) | `192.168.1.1` |
| Video | UDP 8800, header-stripped MJPEG fragments with ACKs | RTSP `rtsp://192.168.1.1:7070/webcam` (`Config.PREVIEW_ADDRESS`), played by ijkplayer |
| Control | inside the video ACKs (same socket) | UDP `192.168.1.1:7099` (`UdpComm`) |
| SSID (hint) | `FLOW-xxxx` on optical-flow models (from a KY UFO manual) | `HD-720P-*`, `HD-FPV-*`, `HD720-*`, `FHD-*` (`IConstants.WIFI_PREFIX`, `WifiHelper.isGoodWifi`) |

The K55 is most likely a BL60x drone. `bumblebee --drone kyufo probe` will tell.

## BL60x transport

There are two native libraries with the same video transport. They differ in the ACK layout and the fly frame:
- **GL** (`UAV.GL = 2`, `GLJni`, `libuav_gl.so`): optical-flow models, 20-byte fly frame.
- **TC** (`UAV.TC = 10`, `TCJni`, `libuav_tc.so`): 8-byte fly frame.

The app starts with GL. In `handle_mcu_msg_frag`, a fragment whose bytes `+0x34`/`+0x35` are not
both `1` makes the GL library report device type 10, and `UAV` switches to TC.

Everything uses **one UDP socket**. The app binds an ephemeral port, while bumblebee uses
local 7070 so the ESP32 bridge can relay it. Integers are **little-endian**. Every datagram starts with
`magic, type, u16 total_length`, and `total_length` must equal the datagram size.

### App → drone

| Bytes | Meaning |
|---|---|
| `EF 00 04 00` | **start / keep-alive**: sent every 100 ms (timer thread) until the first fragment arrives. After 3 s without fragments, the libraries reset their state and send it again. |
| `EF 02 len ...` | **ACK + command**: sent when more than 24 ms have passed since the last one, while streaming (`build_send_ack`) |
| `EF 08 08 00 seq:u32` | TC only: ACK of an MCU message (`handle_mcu_msg_ctlmsg`) |
| `EF 04 len ...` | settings write (`nativeSetModify`, `FirmwareActivity`: SSID, channel, resolution, rotation, flow orientation; payload starts with a 16-byte constant). **Not implemented on purpose.** |
| `EF 10 08 00 u32` | TC "query info" (`mjpeg_ndk_query_info`, unused by the Java code) |

### Drone → app (`0x93` magic)

| Type | Meaning |
|---|---|
| `93 01` | JPEG fragment (max datagram 0x438 bytes) |
| `93 02` | TC: command ACK |
| `93 04` | message from the flight MCU ("ctlmsg") |
| `93 08` | TC: query-info response |

### Fragment (`93 01`), header 0x38 bytes

| Offset | Field |
|---|---|
| 0x08 | u64 frame sequence (starts at 1) |
| 0x18 | u64 drone "base": frames ≤ base are no longer acknowledged |
| 0x20 | u32 fragment index |
| 0x24 | u32 fragment count (≤ 1024) |
| 0x28 | u32 JPEG body length |
| 0x2c / 0x2e | u16 width / height |
| 0x30 | u8 JPEG quality: 5, 10, 25, 50, 75 or 100 |
| 0x34 / 0x35 | camera status (both 1 on GL devices) |
| 0x38 | payload: 1024 bytes, except for the last fragment (`body_len & 0x3ff`, or 1024) |

Fragment `i` is copied to offset `i * 1024`.

**JPEG reconstruction.** The drone sends only the entropy-coded scan. The app prepends one of six
605-byte headers (`jpeg_header_640x360_Q{5,10,25,50,75,100}`, identical in both libraries)
and patches height and width (big-endian) at header offsets 0x91/0x93. Finally it appends `FF D9`.
These headers are the plain IJG tables (`scale = q < 50 ? 5000/q : 200 - 2q`) and the Annex K
Huffman tables, with 3 components, **4:4:4**, and DQT 0 for luma, DQT 1 for both chroma components. bumblebee
generates them ([`src/protocol/jpeg.rs`](src/protocol/jpeg.rs)). An opt-in test checks them byte for byte against the library.
**No H.264 on this path**: frames go straight to `BitmapFactory`/the existing viewer.

**Reassembly** (`handle_mcu_msg_frag`) works over 4 slots indexed by `(seq-1) & 3`, each in one of these states:
empty, receiving, complete or delivered.
- A new frame may take a slot only if that slot is not receiving and its old sequence is
`seq - 4` (or the slot is unused and `seq ≤ 4`). This gives a window of 4 frames.
- Each fragment sets its bit in a bitmap. The bitmap starts all-ones, and the bits of the existing fragments are cleared.
- Frames are delivered **strictly in order** from `next = 1`.

**ACK entries** (`build_send_ack`, one per slot, except the slot receiving right now if its last
fragment is under 20 ms old):
- LOST `{u64 seq, u32 3, u32 16}`: for a slot whose frame never came (`max_seq - slot.seq > 4`,
  or empty slot `i` with `i + 1 < max_seq`). seq = `slot.seq + 4`, or `i + 1` for an empty slot.
- `{u64 seq, u32 status, u32 16 + 4*words, u32 bitmap[words]}`: for slots with `seq > base`.
  status is 0 while receiving and 1 once complete or delivered. The drone retransmits the missing fragments.
- When idle (no current slot) and everything is complete: an extra `{next, 3, 16}` entry
  ("send me the next one").

**ACK layout**

| Field | GL | TC |
|---|---|---|
| `EF 02 len:u16`, `02 02 00 01`, u8 entry count at 0x08 | ✓ | ✓ |
| u32 command sequence | 0x0c | 0x0c |
| command | u16 length at 0x10, ≤ 64 bytes at 0x12 | 8 bytes at 0x10 |
| QPara q1..q4 | 0x52..0x55 | 0x18..0x1b |
| camera index (0/1) | 0x56 | 0x1c |
| entries | 0x58 | 0x20 |
| length quirk | – | length and datagram are 8 bytes longer (trailing zeros) |

QPara (quality hints): GL starts with `25,50,35,75` (`create_instance`), and `MjpegThread` calls
`UAV.setQPara(50,50,25,50)` once a 640-wide GL frame is shown. TC uses 0.

### Commands

`UAV.sendCommand` → `mjpeg_ndk_command_send` stores the command, and **every following ACK repeats it**
with its sequence number until the next command. It is refused until the first fragment arrives.
Commands sent by the app:

| Command | When |
|---|---|
| `{100}` | first picture (`UAV` `picData`) |
| `{99}` | device code received (`picMessage`) |
| `{101}` | flight control off (`FlyController.setController(false)`) |
| fly frame | every 50 ms while flying (`FlyController.SEND_COMMAND_INTERVAL = 50`, `FlyControlTask`) |

**Fly frame, GL** (device type ≠ 10), 20 bytes:
`66 14 roll pitch throttle yaw F1 F2 00×10 xor(roll..F2) 99`
- F1: `01` takeoff/land (**one toggle bit**), `02` emergency stop, `04` gyro calibration, `08` flip, `10` light
- F2: `01` headless, `02` altitude hold (`initFixHeight`: always on)

**Fly frame, TC**, 8 bytes: `66 roll pitch throttle yaw F xor(roll..F) 99`
- F: `01` takeoff, `02` land, `04` emergency stop, `08` flip, `10` headless, `20` one-key return,
  `40` light, `80` gyro calibration

Sticks are centered at 128 (1..255; throttle 1 is sent as 0). Up/right/forward are > 128 (`RockerView`:
`y = center - touch`), the same convention as RCFPV. Takeoff/land/stop are held for 1 s, gyro
for 2 s (`setGyroCorrection`). Flip holds bit `08` for 12 × 50 ms with the right stick at 1 or 255
(`setCircleTurnEnd`).

bumblebee keeps one-byte commands in 3 ACKs before fly frames replace them. On GL it also
refuses a takeoff/land toggle that contradicts what it believes (e.g. `land` while on
the ground, which would take off). Repeating the same command forces it. Emergency stop is always sent.

**Camera switch** (`UAV.switchActiveCamera` → `nativeSetCameraIndex` / `setActiveCameraIndex`):
the camera index byte of the ACK (0/1). No dedicated packet.

## Telemetry (MCU messages `93 04`)

`+4` u32 seq, `+8` u16 payload length, `+0xc` payload. Decoded in `UAV.picMessage`,
`DeviceGLFragment` and `DeviceBLFragment` (`onReceiver`):
- **GL**: `payload[1]` = device code (resolution / model number). If `payload[1] == 0x66`, the message is a
  physical-remote frame instead:
  - `[2] == 0`: photo if `[3]==1 && [10]==1`, record if `[3]==2 && [10]==2`
  - `[2] == 42`: `[3]` 1 = photo, 2 = record
  - length 11 or 16: `[5]` 2 = photo, 4 = record
- **TC**: `payload[0]` = device code, except 77 (`'M'`) = photo button and 88 (`'X'`) = record button.
  Every message is ACKed (`EF 08`).

Device codes (`WifiIdUtils`): optical flow (`isGL`) = 85, 90–101, 103 (90 = 720p, 91 = 1080p,
92 = 4K, 93 = 8K). Others: 5, 9 (720p), 12, 19–21, 23, 24, 31, 45, 51, 63–67, 72. 100 = three cameras;
101, 103–106, 90, 91 = camera orientation; 106 = gesture control hidden.

**This is everything the drone reports.** Specifically, there is:
- **no** battery level, altitude, attitude, IMU, GPS or optical-flow data;
- **no SD card** status (photos and videos are taken by the phone from the stream; the legacy family has FTP/HTTP on 192.168.1.1).

bumblebee exposes what exists in `DroneInfo`/`Telemetry`: `device_code`, `mcu_messages`, the remote
photo presses and record state, and opflow (GL or flow device code).

### Obstacle avoidance

The K55 has IR obstacle sensors (sides and top). I found no trace of them in the app:
- no string containing obstacle/avoid/barrier/避障/障碍 in the resources, Java or native libraries
  (this split only has English resources);
- no flag in either fly frame, no settings field, and no MCU message that carries distances or
  avoidance state.

Conclusion: avoidance runs **autonomously on the drone's flight MCU**. It cannot be read or
switched on/off from the app or from bumblebee. Expect the drone to push itself away
from walls on its own, even when a mission does not ask it to.

## Legacy family (192.168.1.1), frame builders only (`kyufo::lw`)

- UDP to `192.168.1.1:7099` from an ephemeral port (`UdpComm`):
  - heartbeat `01 01` every 1 s
  - fly frames are `03` followed by the GL or TC frame above
  - camera `06 01` / `06 02`
  - screen orientation `09 01` / `09 02`
  - control off `08 01`
- Replies: `[device code, camera-reset mode, screen state]`.
- Video: RTSP on TCP 7070 (codec not visible statically; libijkffmpeg has both MJPEG and H.264).
  It is not supported by bumblebee or the ESP32 bridge (which relays UDP only). If a drone turns
  out to be on this family, the next step is an RTSP/RTP client (RTP/JPEG per RFC 2435 could reuse
  `jpeg.rs`; H.264 would need a decoder such as openh264).

## ESP32 bridge

Firmware v2 adds `H2D_SET_PORTS [drone_port u16][flags]` (see `bridge-proto`). bumblebee sends
`8800` + raw relay, so every datagram from the drone is forwarded as is, without the RCFPV per-frame
admission. ACKs and commands go through `H2D_SEND_VIDEO_PORT`, from local port 7070. The bridge's
control repetition and failsafe are not used with this protocol: the command lives in the ACKs,
so if the PC goes silent, the drone stops receiving ACKs and commands and applies its own
link-loss behavior. Firmware v1 still works for RCFPV; `--drone kyufo --esp` refuses v1.
