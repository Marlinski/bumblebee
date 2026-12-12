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
