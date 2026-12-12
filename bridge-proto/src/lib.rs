//! Wire format between the PC (`bumblebee --esp`) and the ESP32 WiFi bridge firmware.
//!
//! Transport: USB serial. Each message is COBS-encoded and terminated by 0x00.
//! Message = `[type][payload...]`. Multi-byte integers are little-endian.
#![no_std]

/// 1: RCFPV only. 2: adds `H2D_SET_PORTS` (other drone families). 3: adds the TCP tunnel.
pub const VERSION: u8 = 3;

// ---- PC -> ESP32 ----
/// `[ssid_len][ssid][password]` — empty password = open network. Reconnects forever.
pub const H2D_CONNECT: u8 = 0x01;
/// Scan WiFi networks; answered by one `D2H_SCAN_RESULT` per AP then `D2H_SCAN_DONE`.
pub const H2D_SCAN: u8 = 0x02;
/// `[period_ms][frame_len][frame...][failsafe...]`
/// The ESP32 sends `frame` from port 7060 to drone:7080 every `period_ms`.
/// If the PC stays silent for `FAILSAFE_AFTER_MS`, it sends `failsafe` instead
/// for `FAILSAFE_FOR_MS`, then stops sending control. Empty frame = stop sending.
pub const H2D_CONTROL: u8 = 0x03;
/// Raw datagram sent once from local port 7070 to drone:7080 (video start/stop...).
pub const H2D_SEND_VIDEO_PORT: u8 = 0x05;
/// Raw datagram sent once from local port 7060 to drone:7080.
pub const H2D_SEND_CTRL_PORT: u8 = 0x06;
/// Keep-alive (any message counts as one).
pub const H2D_PING: u8 = 0x07;
/// `[u32 total_bytes]`: the ESP32 streams that many bytes in `D2H_BENCH` messages.
pub const H2D_BENCH: u8 = 0x08;
/// `[a][b][c][d]`: override drone IP (default: DHCP gateway). 0.0.0.0 = back to gateway.
pub const H2D_SET_TARGET: u8 = 0x09;
/// (v2) `[drone_port u16][flags]`: UDP port on the drone everything is sent to (default 7080),
/// and `SET_PORTS_RAW_VIDEO` = relay every datagram received on port 7070 as is (no RCFPV
/// per-frame admission; packets are only dropped when the USB queue is full). Sent by the
/// host before anything else; reset to RCFPV defaults at boot.
pub const H2D_SET_PORTS: u8 = 0x0A;
pub const SET_PORTS_RAW_VIDEO: u8 = 0x01;
/// (v3) `[port u16]`: open one TCP connection to target:port (closes any previous one).
/// Answered by `D2H_TCP_STATE`.
pub const H2D_TCP_OPEN: u8 = 0x0B;
/// (v3) `[data...]`: bytes to write on the TCP connection.
pub const H2D_TCP_SEND: u8 = 0x0C;
/// (v3) Close the TCP connection.
pub const H2D_TCP_CLOSE: u8 = 0x0D;

// ---- ESP32 -> PC ----
/// `[version]` sent at boot and in reply to PING.
pub const D2H_HELLO: u8 = 0x80;
/// `[local_port u16][src_port u16][datagram...]`
pub const D2H_UDP: u8 = 0x81;
/// `[state][rssi i8][ip 4][target 4][usb_dropped u32][udp_rx u32][usb_tx_bytes u32]`
pub const D2H_STATUS: u8 = 0x82;
/// `[rssi i8][channel][open 0/1][ssid...]`
pub const D2H_SCAN_RESULT: u8 = 0x83;
/// UTF-8 text.
pub const D2H_LOG: u8 = 0x84;
pub const D2H_SCAN_DONE: u8 = 0x85;
pub const D2H_BENCH: u8 = 0x88;
/// (v3) `[state]`: TCP_CLOSED / TCP_CONNECTED / TCP_FAILED.
pub const D2H_TCP_STATE: u8 = 0x89;
/// (v3) `[data...]`: bytes read from the TCP connection, in order.
pub const D2H_TCP_DATA: u8 = 0x8A;
pub const TCP_CLOSED: u8 = 0;
pub const TCP_CONNECTED: u8 = 1;
pub const TCP_FAILED: u8 = 2;

pub const STATE_IDLE: u8 = 0;
pub const STATE_CONNECTING: u8 = 1;
pub const STATE_ASSOCIATED: u8 = 2;
pub const STATE_READY: u8 = 3;

pub const FAILSAFE_AFTER_MS: u64 = 600;
pub const FAILSAFE_FOR_MS: u64 = 3000;

/// Worst-case encoded size, including the trailing 0x00.
pub const fn max_encoded_len(n: usize) -> usize {
    n + n / 254 + 2
}

/// COBS-encode `src` into `dst` and append the 0x00 delimiter. Returns bytes written.
/// Panics if `dst` is shorter than `max_encoded_len(src.len())`.
pub fn cobs_encode(src: &[u8], dst: &mut [u8]) -> usize {
    let mut code_idx = 0;
    let mut out = 1;
    let mut code: u8 = 1;
    for &b in src {
        if b == 0 {
            dst[code_idx] = code;
            code_idx = out;
            out += 1;
            code = 1;
        } else {
            dst[out] = b;
            out += 1;
            code += 1;
            if code == 0xFF {
                dst[code_idx] = code;
                code_idx = out;
                out += 1;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;
    dst[out] = 0;
    out + 1
}

/// Decode one COBS frame (without its 0x00 delimiter) in place. Returns decoded length.
pub fn cobs_decode_in_place(buf: &mut [u8]) -> Option<usize> {
    let n = buf.len();
    let (mut r, mut w) = (0, 0);
    while r < n {
        let code = buf[r] as usize;
        if code == 0 || r + code > n {
            return None;
        }
        r += 1;
        for _ in 1..code {
            buf[w] = buf[r];
            w += 1;
            r += 1;
        }
        if code != 0xFF && r < n {
            buf[w] = 0;
            w += 1;
        }
    }
    Some(w)
}

/// Streaming de-framer: feed bytes, get complete decoded messages.
pub struct Deframer<const N: usize> {
    buf: [u8; N],
    len: usize,
    overflow: bool,
}

impl<const N: usize> Default for Deframer<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Deframer<N> {
    pub const fn new() -> Self {
        Deframer { buf: [0; N], len: 0, overflow: false }
    }

    /// Feed one byte. When a frame completes, calls `f` with the decoded message.
    pub fn push(&mut self, b: u8, mut f: impl FnMut(&[u8])) {
        if b == 0 {
            if !self.overflow && self.len > 0 {
                if let Some(n) = cobs_decode_in_place(&mut self.buf[..self.len]) {
                    f(&self.buf[..n]);
                }
            }
            self.len = 0;
            self.overflow = false;
        } else if self.len < N {
            self.buf[self.len] = b;
            self.len += 1;
        } else {
            self.overflow = true;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn roundtrip(data: &[u8]) {
        let mut enc = std::vec![0u8; max_encoded_len(data.len())];
        let n = cobs_encode(data, &mut enc);
        assert_eq!(enc[n - 1], 0);
        assert!(!enc[..n - 1].contains(&0), "no zero inside frame");
        let mut d = Deframer::<4096>::new();
        let mut out: Vec<Vec<u8>> = Vec::new();
        for &b in &enc[..n] {
            d.push(b, |m| out.push(m.to_vec()));
        }
        assert_eq!(out.len(), if data.is_empty() { 1 } else { 1 });
        assert_eq!(out[0], data);
    }

    #[test]
    fn cobs_cases() {
        roundtrip(&[]);
        roundtrip(&[0]);
        roundtrip(&[0, 0]);
        roundtrip(&[1, 2, 3]);
        roundtrip(&[1, 0, 2, 0]);
        let long: Vec<u8> = (0..1500u32).map(|i| (i % 255 + 1) as u8).collect();
        roundtrip(&long);
        let mixed: Vec<u8> = (0..3000u32).map(|i| (i * 31 % 7) as u8).collect();
        roundtrip(&mixed);
        let exact: Vec<u8> = (0..254u32).map(|_| 9).collect();
        roundtrip(&exact);
    }

    #[test]
    fn garbage_is_ignored() {
        let mut d = Deframer::<64>::new();
        let mut n = 0;
        for b in [5u8, 1, 0, 0, 0] {
            d.push(b, |_| n += 1);
        }
        let mut enc = [0u8; 8];
        let k = cobs_encode(&[7, 7], &mut enc);
        let mut got = None;
        for &b in &enc[..k] {
            d.push(b, |m| got = Some(m.to_vec()));
        }
        assert_eq!(got.unwrap(), std::vec![7, 7]);
    }
}
