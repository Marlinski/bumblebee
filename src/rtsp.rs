//! Minimal RTSP client (RTP interleaved over the RTSP TCP connection, so a single TCP stream
//! carries everything: works directly or through the ESP32 bridge's TCP tunnel).

use crate::esp::EspLink;
use anyhow::{bail, Result};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// A byte stream to the drone.
pub enum Transport {
    Direct(TcpStream),
    Esp(Arc<EspLink>),
}

impl Transport {
    pub fn connect(esp: Option<Arc<EspLink>>, ip: &str, port: u16) -> Result<Self> {
        Ok(match esp {
            Some(e) => {
                e.tcp_open(port)?;
                Transport::Esp(e)
            }
            None => {
                let s = TcpStream::connect_timeout(&format!("{ip}:{port}").parse()?, Duration::from_secs(5))?;
                s.set_read_timeout(Some(Duration::from_millis(200)))?;
                Transport::Direct(s)
            }
        })
    }
    pub fn write(&mut self, d: &[u8]) -> Result<()> {
        match self {
            Transport::Direct(s) => Ok(s.write_all(d)?),
            Transport::Esp(e) => e.tcp_write(d),
        }
    }
    /// Some bytes, or empty on timeout.
    pub fn read(&mut self) -> Result<Vec<u8>> {
        match self {
            Transport::Direct(s) => {
                let mut b = vec![0u8; 16384];
                match s.read(&mut b) {
                    Ok(0) => bail!("connection closed"),
                    Ok(n) => {
                        b.truncate(n);
                        Ok(b)
                    }
                    Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => Ok(Vec::new()),
                    Err(e) => Err(e.into()),
                }
            }
            Transport::Esp(e) => Ok(e.tcp_read(Duration::from_millis(200))?.unwrap_or_default()),
        }
    }
    pub fn close(&mut self) {
        if let Transport::Esp(e) = self {
            let _ = e.tcp_close();
        }
    }
}

pub struct Rtsp {
    pub t: Transport,
    url: String,
    cseq: u32,
    session: Option<String>,
    /// Bytes received but not consumed yet (responses and interleaved RTP).
    pub buf: Vec<u8>,
}

pub struct Response {
    pub status: u32,
    pub headers: Vec<(String, String)>,
    pub body: String,
}

impl Response {
    pub fn header(&self, k: &str) -> Option<&str> {
        self.headers.iter().find(|(h, _)| h.eq_ignore_ascii_case(k)).map(|(_, v)| v.as_str())
    }
}

impl Rtsp {
    pub fn new(t: Transport, url: &str) -> Self {
        Rtsp { t, url: url.to_string(), cseq: 0, session: None, buf: Vec::new() }
    }

    /// Send a request and wait for its response (interleaved RTP bytes before it are kept in `buf`).
    pub fn request(&mut self, method: &str, url: Option<&str>, extra: &[(&str, &str)]) -> Result<Response> {
        self.cseq += 1;
        let mut req = format!("{method} {} RTSP/1.0\r\nCSeq: {}\r\nUser-Agent: bumblebee\r\n", url.unwrap_or(&self.url), self.cseq);
        if let Some(s) = &self.session {
            req += &format!("Session: {s}\r\n");
        }
        for (k, v) in extra {
            req += &format!("{k}: {v}\r\n");
        }
        req += "\r\n";
        self.t.write(req.as_bytes())?;
        let t0 = Instant::now();
        loop {
            if let Some(r) = self.parse_response()? {
                if let Some(s) = r.header("Session") {
                    self.session = Some(s.split(';').next().unwrap_or(s).trim().to_string());
                }
                return Ok(r);
            }
            if t0.elapsed() > Duration::from_secs(6) {
                bail!("no RTSP response to {method} (got {} bytes: {:?})", self.buf.len(), String::from_utf8_lossy(&self.buf[..self.buf.len().min(200)]));
            }
            let d = self.t.read()?;
            self.buf.extend_from_slice(&d);
        }
    }

    fn parse_response(&mut self) -> Result<Option<Response>> {
        // skip interleaved packets in front ($ ch len16 data)
        let Some(start) = find(&self.buf, b"RTSP/1.0 ") else { return Ok(None) };
        let Some(hend) = find(&self.buf[start..], b"\r\n\r\n").map(|i| start + i) else { return Ok(None) };
        let head = String::from_utf8_lossy(&self.buf[start..hend]).into_owned();
        let mut lines = head.split("\r\n");
        let status = lines.next().and_then(|l| l.split_whitespace().nth(1)).and_then(|s| s.parse().ok()).unwrap_or(0);
        let headers: Vec<(String, String)> = lines.filter_map(|l| l.split_once(':').map(|(k, v)| (k.trim().to_string(), v.trim().to_string()))).collect();
        let clen: usize = headers.iter().find(|(k, _)| k.eq_ignore_ascii_case("Content-Length")).and_then(|(_, v)| v.parse().ok()).unwrap_or(0);
        if self.buf.len() < hend + 4 + clen {
            return Ok(None);
        }
        let body = String::from_utf8_lossy(&self.buf[hend + 4..hend + 4 + clen]).into_owned();
        // keep what came before (RTP) and after
        let mut rest = self.buf[..start].to_vec();
        rest.extend_from_slice(&self.buf[hend + 4 + clen..]);
        self.buf = rest;
        Ok(Some(Response { status, headers, body }))
    }

    /// Next interleaved packet `(channel, payload)`, reading more data as needed. None on timeout.
    pub fn next_interleaved(&mut self, timeout: Duration) -> Result<Option<(u8, Vec<u8>)>> {
        let t0 = Instant::now();
        loop {
            // resync on '$'
            if let Some(i) = self.buf.iter().position(|&b| b == b'$') {
                if i > 0 {
                    self.buf.drain(..i);
                }
                if self.buf.len() >= 4 {
                    let len = u16::from_be_bytes([self.buf[2], self.buf[3]]) as usize;
                    if self.buf.len() >= 4 + len {
                        let ch = self.buf[1];
                        let data = self.buf[4..4 + len].to_vec();
                        self.buf.drain(..4 + len);
                        return Ok(Some((ch, data)));
                    }
                }
            } else {
                self.buf.clear();
            }
            if t0.elapsed() > timeout {
                return Ok(None);
            }
            let d = self.t.read()?;
            self.buf.extend_from_slice(&d);
        }
    }
}

fn find(h: &[u8], n: &[u8]) -> Option<usize> {
    h.windows(n.len()).position(|w| w == n)
}

/// RTP/JPEG (RFC 2435) depacketizer: rebuilds complete JPEG files from RTP packets.
#[derive(Default)]
pub struct RtpJpeg {
    data: Vec<u8>,
    ts: u32,
    ok: bool,
    /// (type, q, width, height, restart interval)
    params: (u8, u8, u16, u16, u16),
    /// In-band tables (natural order), cached for frames that do not repeat them.
    tables: Option<([u8; 64], [u8; 64])>,
    pub frames: u64,
    pub broken: u64,
}

impl RtpJpeg {
    /// Feed one RTP packet; returns a JPEG when a frame completes.
    pub fn push(&mut self, pkt: &[u8]) -> Option<Vec<u8>> {
        use crate::protocol::jpeg::{header_with_tables, scaled_table, Sampling, STD_CHROMA_Q, STD_LUMA_Q, ZIGZAG};
        if pkt.len() < 20 || pkt[0] >> 6 != 2 {
            return None;
        }
        let cc = (pkt[0] & 0x0f) as usize;
        let marker = pkt[1] & 0x80 != 0;
        let ts = u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
        let mut p = 12 + 4 * cc;
        if pkt[0] & 0x10 != 0 {
            if pkt.len() < p + 4 {
                return None;
            }
            p += 4 + 4 * u16::from_be_bytes([pkt[p + 2], pkt[p + 3]]) as usize;
        }
        if pkt.len() < p + 8 {
            return None;
        }
        let j = &pkt[p..p + 8];
        let frag = u32::from_be_bytes([0, j[1], j[2], j[3]]) as usize;
        let (typ, q, w, h) = (j[4], j[5], j[6] as u16 * 8, j[7] as u16 * 8);
        p += 8;
        let mut dri = 0u16;
        if (64..128).contains(&typ) {
            if pkt.len() < p + 4 {
                return None;
            }
            dri = u16::from_be_bytes([pkt[p], pkt[p + 1]]);
            p += 4;
        }
        if frag == 0 {
            if self.ok && !self.data.is_empty() {
                self.broken += 1; // previous frame never completed
            }
            self.data.clear();
            self.ts = ts;
            self.ok = true;
            self.params = (typ, q, w, h, dri);
            if q >= 128 {
                if pkt.len() < p + 4 {
                    return None;
                }
                let len = u16::from_be_bytes([pkt[p + 2], pkt[p + 3]]) as usize;
                let t = &pkt[p + 4..(p + 4 + len).min(pkt.len())];
                if t.len() >= 128 {
                    let (mut l, mut c) = ([0u8; 64], [0u8; 64]);
                    for i in 0..64 {
                        l[ZIGZAG[i]] = t[i];
                        c[ZIGZAG[i]] = t[64 + i];
                    }
                    self.tables = Some((l, c));
                }
                p += 4 + len;
            }
        } else if !self.ok || ts != self.ts || frag != self.data.len() {
            if self.ok {
                self.broken += 1;
            }
            self.ok = false;
            return None;
        }
        if p > pkt.len() {
            return None;
        }
        self.data.extend_from_slice(&pkt[p..]);
        if !marker {
            return None;
        }
        self.ok = false;
        let (typ, q, w, h, dri) = self.params;
        let (lq, cq) = if q >= 128 {
            self.tables?
        } else {
            (scaled_table(&STD_LUMA_Q, q.max(1)), scaled_table(&STD_CHROMA_Q, q.max(1)))
        };
        let sampling = if typ & 0x3f == 1 { Sampling::S420 } else { Sampling::S422 };
        let mut jpg = header_with_tables(&lq, &cq, w, h, sampling);
        if dri != 0 {
            // DRI segment right after SOI
            let seg = [0xFF, 0xDD, 0x00, 0x04, (dri >> 8) as u8, dri as u8];
            jpg.splice(2..2, seg);
        }
        jpg.extend_from_slice(&self.data);
        if !jpg.ends_with(&[0xFF, 0xD9]) {
            jpg.extend_from_slice(&[0xFF, 0xD9]);
        }
        self.frames += 1;
        Some(jpg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtp_jpeg_roundtrip_header() {
        // two fragments, type 1 (4:2:0), q 50, 64x48
        let mk = |off: u32, marker: bool, payload: &[u8]| {
            let mut p = vec![0x80, 26 | if marker { 0x80 } else { 0 }, 0, 1, 0, 0, 0, 9, 0, 0, 0, 1];
            p.extend_from_slice(&[0, (off >> 16) as u8, (off >> 8) as u8, off as u8, 1, 50, 8, 6]);
            p.extend_from_slice(payload);
            p
        };
        let mut d = RtpJpeg::default();
        assert!(d.push(&mk(0, false, &[1, 2, 3])).is_none());
        let j = d.push(&mk(3, true, &[4, 5])).unwrap();
        assert_eq!(&j[..2], &[0xFF, 0xD8]);
        assert!(j.ends_with(&[1, 2, 3, 4, 5, 0xFF, 0xD9]));
    }
}

/// Keep an RTSP session playing in the background (RTP/UDP to our port `client_port`):
/// SETUP/PLAY, keep-alive every 5 s, reconnect on failure. Stops when `running` goes false.
pub fn spawn_session(
    esp: Option<Arc<EspLink>>,
    ip: String,
    port: u16,
    path: String,
    client_port: u16,
    running: Arc<std::sync::atomic::AtomicBool>,
) -> std::thread::JoinHandle<()> {
    use std::sync::atomic::Ordering;
    std::thread::spawn(move || {
        let url = format!("rtsp://{ip}:{port}/{path}");
        let mut first = true;
        while running.load(Ordering::Relaxed) {
            let res = (|| -> Result<()> {
                let t = Transport::connect(esp.clone(), &ip, port)?;
                let mut r = Rtsp::new(t, &url);
                r.request("OPTIONS", None, &[])?;
                let d = r.request("DESCRIBE", None, &[("Accept", "application/sdp")])?;
                let base = d.header("Content-Base").unwrap_or(&url).trim_end_matches('/').to_string();
                let ctrl = d.body.lines().filter_map(|l| l.strip_prefix("a=control:")).map(|c| c.trim().to_string()).find(|c| c != "*");
                let track = match ctrl {
                    Some(c) if c.starts_with("rtsp://") => c,
                    Some(c) => format!("{base}/{c}"),
                    None => base,
                };
                let tr = format!("RTP/AVP;unicast;client_port={}-{}", client_port, client_port + 1);
                let su = r.request("SETUP", Some(&track), &[("Transport", &tr)])?;
                if su.status != 200 {
                    bail!("SETUP refused ({})", su.status);
                }
                let pl = r.request("PLAY", None, &[("Range", "npt=0.000-")])?;
                if pl.status != 200 {
                    bail!("PLAY refused ({})", pl.status);
                }
                if first {
                    eprintln!("[rtsp] playing {url}");
                    first = false;
                }
                while running.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(250));
                    if r.buf.len() > 65536 {
                        r.buf.clear();
                    }
                    // keep-alive every 5 s (the server stops ~15 s after PLAY otherwise)
                    static TICK: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                    if TICK.fetch_add(1, Ordering::Relaxed) % 20 == 19 {
                        let k = r.request("GET_PARAMETER", None, &[])?;
                        if k.status != 200 {
                            r.request("OPTIONS", None, &[])?;
                        }
                    }
                }
                let _ = r.request("TEARDOWN", None, &[]);
                r.t.close();
                Ok(())
            })();
            if let Err(e) = res {
                eprintln!("[rtsp] session error: {e:#}; retrying");
                std::thread::sleep(Duration::from_secs(1));
            }
        }
    })
}
