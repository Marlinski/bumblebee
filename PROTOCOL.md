# RCFPVPro drone protocol (Broadream mini foldable and similar)

Source: RCFPVPro 1.0.86 APK (`com.lg.rcfpvpro`, pgyer.com/NyeW), decompiled with jadx.
Code references point into `decompiled/sources/`.

(For KY UFO / Kavoid K55 drones, `--drone kyufo`, see [PROTOCOL-KYUFO.md](PROTOCOL-KYUFO.md).)

## Drone families (chosen by the app from the phone's WiFi IP)

| Phone IP     | Drone IP      | App screen           | Protocol                          | Supported here |
|--------------|---------------|----------------------|-----------------------------------|----------------|
| 192.168.28.x | 192.168.28.1  | MainActivityDecode   | UDP 7080, documented below        | yes            |
| 192.168.25.x | 192.168.25.1  | MainActivityDecode   | same                              | yes            |
| 192.168.24.x | 192.168.24.1  | MainActivityNew      | same (same Java classes)          | yes            |
| 192.168.27.x | 192.168.27.1  | TrinityActivity      | native `libtrinityprotocolparse`  | no (needs Ghidra/REA) |
| 172.16.11.x  | 172.16.11.1   | MainActivityRTSP     | RTSP `rtsp://172.16.11.1/live/ch00_1` + native lib | no |
| 192.168.23.x | 192.168.23.1  | MainActivityCar      | (RC car)                          | no             |

## Ports
- Drone: UDP **7080** (commands, control, video requests)
- Phone: control is sent **from 7060**, video arrives **on 7070**

## Control frame (standard, 14 bytes), sent every 40 ms (25 Hz)
```
CC 5A 01 83 09 | 66 ROLL PITCH THR YAW FLAGS X1 99 | X2
X1 = xor(bytes 6..=10)        X2 = xor(bytes 2..=12)
idle: CC 5A 01 83 09 66 80 80 80 80 00 00 99 74
```
Sticks are centred at 0x80. Roll >0x80 = right, pitch >0x80 = forward, throttle >0x80 = up
(the drone holds altitude at 0x80), yaw = rotation (sign still to be confirmed on real hardware).

FLAGS: `0x01` takeoff, `0x02` land, `0x04` emergency stop, `0x08` flip (with roll/pitch pushed to 0 or 255),
`0x10` headless (stays set), `0x80` gyro calibration. The app holds a pulse for 1 s (600 ms for flip), then clears it.
The app only starts sending control frames after the first takeoff or calibrate press.

## Optical-flow control frame (26 bytes)
Used when the video header has bit 3 set. Interval is 20 ms on model codes 2/7/9/11/14.
```
CC 5A 01 83 15 | 66 14 ROLL PITCH THR YAW FLAGS MODE 00*10 X1 99 | X2
X1 = xor(7..=22)   X2 = xor(2..=24)
FLAGS: 0x01 takeoff/land toggle, 0x02 stop, 0x04 calibrate, 0x08 flip
MODE : base 10 (models 2/7/9/11/14) or 0; bit0 = headless
```
Optical-flow settings: `CC 5A 01 86 04 x y sens xor` writes them, and `CC 5A 01 87 01 87` reads them back.
The reply arrives from port 7080 and starts with `5A CC`.

## Video
- Send `CC 5A 01 82 02 36 B7` from port 7070 to drone:7080 to start the stream (`…37 B6` stops it, `…38 B9` switches camera).
- The drone sends MJPEG cut into UDP packets of ≤1500 bytes: `[frame_id, is_last, seq(1..), flags, payload…]`.
- "Encryption": in each packet, the byte at `((frame_id*seq + 10)*6666) % (len-8) + 6` is XORed with 0xFF.
- Concatenating the payloads gives a JPEG (FFD8…FFD9). A frame with a missing packet is discarded.
- `flags`: bit0 = PHOTO button on the remote, bit1 = RECORD button on the remote, bit2 = ?,
  bit3 = optical flow present, bits 4-7 = model code.
  Resolutions the app handles: 640x480, 800x464, 1280x720 (some 320x240 models are rotated).

## Physical remote
The APK never talks to the remote. The remote talks to the drone directly, and the drone
relays the remote's PHOTO/RECORD buttons inside the video header (bits 0/1). That proves the
remote → drone link is separate from WiFi. On these toys it is almost always a 2.4 GHz radio
(XN297/XN297L, BK2423/BK2425, nRF24-compatible chips), not infrared. Check the chip on the
remote's PCB to confirm.

## Other app features (on the phone side, not in the drone)
- Voice control (PocketSphinx): words such as FORWARD, LEFT or LAND are simply translated into ±60 on the sticks.
- "Track" (drawn trajectory), gravity sensor and gestures (Caffe model `5objs`) are computed on the phone too.
  Everything "smart" can therefore be reimplemented on a computer.
