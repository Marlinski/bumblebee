//! Host side of the ESP32 WiFi bridge (firmware in `bridge-fw/`, wire format in `bridge-proto/`).

use crate::link::Link;
use crate::protocol::Ports;
use anyhow::{bail, Context, Result};
use bridge_proto::*;
use serialport::SerialPort;
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy)]
pub struct EspStatus {
    pub state: u8,
    pub rssi: i8,
    pub ip: Ipv4Addr,
    pub target: Ipv4Addr,
    pub usb_dropped: u32,
    pub udp_rx: u32,
    pub usb_tx_bytes: u32,
    pub version: Option<u8>,
}

impl Default for EspStatus {
    fn default() -> Self {
        EspStatus {
            state: 0,
            rssi: 0,
            ip: Ipv4Addr::UNSPECIFIED,
            target: Ipv4Addr::UNSPECIFIED,
            usb_dropped: 0,
            udp_rx: 0,
            usb_tx_bytes: 0,
            version: None,
        }
    }
}

impl EspStatus {
    pub fn state_str(&self) -> &'static str {
        match self.state {
            STATE_IDLE => "idle",
            STATE_CONNECTING => "connecting",
            STATE_ASSOCIATED => "associated (waiting DHCP)",
            STATE_READY => "ready",
            _ => "?",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ScanEntry {
    pub ssid: String,
    pub rssi: i8,
    pub channel: u8,
    pub open: bool,
}

enum Event {
    Scan(ScanEntry),
    ScanDone,
}

/// TCP tunnel events (firmware v3+).
enum TcpEv {
    State(u8),
    Data(Vec<u8>),
}

pub struct EspLink {
    port_name: String,
    /// Last CONTROL message sent + when: the ESP32 repeats the frame by itself, so the PC only
    /// needs to resend on change or as a keep-alive (must stay well under FAILSAFE_AFTER_MS).
    last_ctrl: Mutex<(Vec<u8>, Instant)>,
    /// Keep-alive period for unchanged control frames.
    pub ctrl_keepalive: Mutex<Duration>,
    tx: Mutex<Box<dyn SerialPort>>,
    status: Arc<Mutex<EspStatus>>,
    udp_rx: Mutex<Receiver<Vec<u8>>>,
    events: Mutex<Receiver<Event>>,
    tcp_rx: Mutex<Receiver<TcpEv>>,
    bench_bytes: Arc<AtomicU64>,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
}

impl EspLink {
    pub fn open(port: &str) -> Result<Self> {
        let sp = serialport::new(port, 2_000_000)
            .timeout(Duration::from_millis(100))
            .open()
            .with_context(|| format!("open {port} (are you in the 'uucp' group? is espflash monitor running?)"))?;
        let rx_port = sp.try_clone()?;
        let status = Arc::new(Mutex::new(EspStatus::default()));
        let (udp_tx, udp_rx) = channel();
        let (ev_tx, ev_rx) = channel();
        let (tcp_tx, tcp_rx) = channel();
        let bench_bytes = Arc::new(AtomicU64::new(0));
        let running = Arc::new(AtomicBool::new(true));
        let verbose = Arc::new(AtomicBool::new(true));
        {
            let (status, bench_bytes, running, verbose) = (status.clone(), bench_bytes.clone(), running.clone(), verbose.clone());
            thread::spawn(move || reader(rx_port, status, udp_tx, ev_tx, tcp_tx, bench_bytes, running, verbose));
        }
        let link = EspLink {
            port_name: port.to_string(),
            last_ctrl: Mutex::new((Vec::new(), Instant::now())),
            ctrl_keepalive: Mutex::new(Duration::from_millis(200)),
            tx: Mutex::new(sp),
            status,
            udp_rx: Mutex::new(udp_rx),
            events: Mutex::new(ev_rx),
            tcp_rx: Mutex::new(tcp_rx),
            bench_bytes,
            running,
            verbose,
        };
        // Handshake
        let t0 = Instant::now();
        while link.status().version.is_none() {
            if t0.elapsed() > Duration::from_secs(3) {
                bail!("no answer from the ESP32 bridge on {port} — is the bridge firmware flashed? (cd bridge-fw && cargo run --release)");
            }
            link.send(&[H2D_PING])?;
            thread::sleep(Duration::from_millis(200));
        }
        Ok(link)
    }

    fn send(&self, msg: &[u8]) -> Result<()> {
        let mut enc = vec![0u8; max_encoded_len(msg.len())];
        let n = cobs_encode(msg, &mut enc);
        let mut p = self.tx.lock().unwrap();
        p.write_all(&enc[..n])?;
        Ok(())
    }

    pub fn status(&self) -> EspStatus {
        *self.status.lock().unwrap()
    }

    pub fn set_verbose(&self, v: bool) {
        self.verbose.store(v, Ordering::Relaxed);
    }

    pub fn connect_wifi(&self, ssid: &str, password: &str) -> Result<()> {
        if ssid.len() > 32 {
            bail!("SSID too long");
        }
        let mut m = vec![H2D_CONNECT, ssid.len() as u8];
        m.extend_from_slice(ssid.as_bytes());
        m.extend_from_slice(password.as_bytes());
        self.send(&m)
    }

    /// Open a TCP connection to the drone (target IP) through the bridge (firmware v3+).
    pub fn tcp_open(&self, port: u16) -> Result<()> {
        let v = self.status().version.unwrap_or(0);
        if v < 3 {
            bail!("TCP needs ESP32 bridge firmware v3+ (found v{v}): rebuild and flash the bridge");
        }
        let rx = self.tcp_rx.lock().unwrap();
        while rx.try_recv().is_ok() {}
        let mut m = vec![H2D_TCP_OPEN];
        m.extend_from_slice(&port.to_le_bytes());
        self.send(&m)?;
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(8) {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(TcpEv::State(TCP_CONNECTED)) => return Ok(()),
                Ok(TcpEv::State(TCP_FAILED)) => bail!("TCP connect to {}:{port} failed", self.status().target),
                _ => {}
            }
        }
        bail!("no answer to TCP open")
    }

    pub fn tcp_write(&self, data: &[u8]) -> Result<()> {
        for c in data.chunks(1024) {
            let mut m = Vec::with_capacity(c.len() + 1);
            m.push(H2D_TCP_SEND);
            m.extend_from_slice(c);
            self.send(&m)?;
        }
        Ok(())
    }

    /// Next chunk of TCP data; Ok(None) on timeout, Err when the connection closed.
    pub fn tcp_read(&self, timeout: Duration) -> Result<Option<Vec<u8>>> {
        match self.tcp_rx.lock().unwrap().recv_timeout(timeout) {
            Ok(TcpEv::Data(d)) => Ok(Some(d)),
            Ok(TcpEv::State(_)) => bail!("TCP connection closed"),
            Err(_) => Ok(None),
        }
    }

    /// One datagram from the bridge's local port 7060 to the drone (target:drone port).
    pub fn send_ctrl_port(&self, data: &[u8]) -> Result<()> {
        let mut m = vec![H2D_SEND_CTRL_PORT];
        m.extend_from_slice(data);
        self.send(&m)
    }

    pub fn tcp_close(&self) -> Result<()> {
        self.send(&[H2D_TCP_CLOSE])
    }

    pub fn set_target(&self, ip: Ipv4Addr) -> Result<()> {
        let mut m = vec![H2D_SET_TARGET];
        m.extend_from_slice(&ip.octets());
        self.send(&m)
    }

    /// Select the drone's UDP port / video relay mode (firmware v2+). RCFPV settings are the
    /// firmware defaults, so older firmware still works for RCFPV.
    pub fn set_ports(&self, ports: Ports) -> Result<()> {
        let rcfpv = ports == crate::protocol::rcfpv::PORTS;
        let version = self.status().version.unwrap_or(0);
        if version < 2 {
            if rcfpv {
                return Ok(());
            }
            bail!("this drone needs ESP32 bridge firmware v2+ (found v{version}): rebuild and flash bridge-fw");
        }
        if !ports.single_socket && (ports.local_control != 7060 || ports.local_video != 7070) {
            bail!("the ESP32 bridge only relays local ports 7060/7070");
        }
        let flags = if rcfpv { 0 } else { SET_PORTS_RAW_VIDEO };
        let mut m = vec![H2D_SET_PORTS];
        m.extend_from_slice(&ports.drone.to_le_bytes());
        m.push(flags);
        self.send(&m)
    }

    /// Wait until the ESP32 is associated and has a DHCP lease.
    pub fn wait_ready(&self, timeout: Duration) -> Result<EspStatus> {
        let t0 = Instant::now();
        let mut last = String::new();
        loop {
            let s = self.status();
            let line = format!("[esp] {} rssi={}dBm ip={} drone={}", s.state_str(), s.rssi, s.ip, s.target);
            if line != last {
                eprintln!("{line}");
                last = line;
            }
            if s.state == STATE_READY {
                return Ok(s);
            }
            if t0.elapsed() > timeout {
                bail!("ESP32 not connected to the drone WiFi after {:?} (state: {})", timeout, s.state_str());
            }
            thread::sleep(Duration::from_millis(200));
        }
    }

    pub fn scan(&self) -> Result<Vec<ScanEntry>> {
        let ev = self.events.lock().unwrap();
        while ev.try_recv().is_ok() {}
        self.send(&[H2D_SCAN])?;
        let mut out = Vec::new();
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(10) {
            match ev.recv_timeout(Duration::from_millis(200)) {
                Ok(Event::Scan(e)) => out.push(e),
                Ok(Event::ScanDone) => {
                    out.sort_by_key(|e| -(e.rssi as i32));
                    return Ok(out);
                }
                Err(_) => {}
            }
        }
        bail!("scan timed out")
    }

    /// Measures USB throughput ESP32 -> PC. Returns bytes/s.
    pub fn bench(&self, total: u32) -> Result<f64> {
        self.bench_bytes.store(0, Ordering::Relaxed);
        let mut m = vec![H2D_BENCH];
        m.extend_from_slice(&total.to_le_bytes());
        let t0 = Instant::now();
        self.send(&m)?;
        while self.bench_bytes.load(Ordering::Relaxed) < total as u64 {
            if t0.elapsed() > Duration::from_secs(60) {
                bail!("bench timed out after {} bytes", self.bench_bytes.load(Ordering::Relaxed));
            }
            thread::sleep(Duration::from_millis(5));
        }
        Ok(total as f64 / t0.elapsed().as_secs_f64())
    }

    pub fn port_name(&self) -> &str {
        &self.port_name
    }
}

impl Drop for EspLink {
    fn drop(&mut self) {
        // Stop control repetition immediately (empty frame).
        let _ = self.send(&[H2D_CONTROL, 40, 0]);
        self.running.store(false, Ordering::Relaxed);
    }
}

impl Link for EspLink {
    fn send_control(&self, frame: &[u8], period_ms: u8, failsafe: &[u8]) {
        let mut m = Vec::with_capacity(3 + frame.len() + failsafe.len());
        m.extend_from_slice(&[H2D_CONTROL, period_ms, frame.len() as u8]);
        m.extend_from_slice(frame);
        m.extend_from_slice(failsafe);
        let keepalive = *self.ctrl_keepalive.lock().unwrap();
        let mut last = self.last_ctrl.lock().unwrap();
        if last.0 != m || last.1.elapsed() >= keepalive {
            let _ = self.send(&m);
            *last = (m, Instant::now());
        }
    }
    fn send_video_port(&self, data: &[u8]) -> Result<()> {
        let mut m = vec![H2D_SEND_VIDEO_PORT];
        m.extend_from_slice(data);
        self.send(&m)
    }
    fn recv(&self, timeout: Duration) -> Option<Vec<u8>> {
        match self.udp_rx.lock().unwrap().recv_timeout(timeout) {
            Ok(v) => Some(v),
            Err(RecvTimeoutError::Timeout) | Err(RecvTimeoutError::Disconnected) => None,
        }
    }
    fn describe(&self) -> String {
        format!("esp32 bridge {} -> drone {}", self.port_name, self.status().target)
    }
}

fn reader(
    mut port: Box<dyn SerialPort>,
    status: Arc<Mutex<EspStatus>>,
    udp_tx: Sender<Vec<u8>>,
    ev_tx: Sender<Event>,
    tcp_tx: Sender<TcpEv>,
    bench_bytes: Arc<AtomicU64>,
    running: Arc<AtomicBool>,
    verbose: Arc<AtomicBool>,
) {
    let mut de = Box::new(Deframer::<4096>::new());
    let mut buf = [0u8; 8192];
    while running.load(Ordering::Relaxed) {
        let n = match port.read(&mut buf) {
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
            Err(e) => {
                eprintln!("[esp] serial error: {e}");
                thread::sleep(Duration::from_millis(500));
                continue;
            }
        };
        for &b in &buf[..n] {
            de.push(b, |m| {
                let Some((&ty, p)) = m.split_first() else { return };
                match ty {
                    D2H_HELLO if !p.is_empty() => status.lock().unwrap().version = Some(p[0]),
                    D2H_UDP if p.len() >= 4 => {
                        let _ = udp_tx.send(p[4..].to_vec());
                    }
                    D2H_STATUS if p.len() >= 18 => {
                        let mut s = status.lock().unwrap();
                        s.state = p[0];
                        s.rssi = p[1] as i8;
                        s.ip = Ipv4Addr::new(p[2], p[3], p[4], p[5]);
                        s.target = Ipv4Addr::new(p[6], p[7], p[8], p[9]);
                        s.usb_dropped = u32::from_le_bytes([p[10], p[11], p[12], p[13]]);
                        s.udp_rx = u32::from_le_bytes([p[14], p[15], p[16], p[17]]);
                        if p.len() >= 22 {
                            s.usb_tx_bytes = u32::from_le_bytes([p[18], p[19], p[20], p[21]]);
                        }
                    }
                    D2H_SCAN_RESULT if p.len() >= 3 => {
                        let _ = ev_tx.send(Event::Scan(ScanEntry {
                            rssi: p[0] as i8,
                            channel: p[1],
                            open: p[2] != 0,
                            ssid: String::from_utf8_lossy(&p[3..]).into_owned(),
                        }));
                    }
                    D2H_SCAN_DONE => {
                        let _ = ev_tx.send(Event::ScanDone);
                    }
                    D2H_LOG => {
                        if verbose.load(Ordering::Relaxed) {
                            eprintln!("[esp] {}", String::from_utf8_lossy(p));
                        }
                    }
                    D2H_TCP_STATE if !p.is_empty() => {
                        let _ = tcp_tx.send(TcpEv::State(p[0]));
                    }
                    D2H_TCP_DATA => {
                        let _ = tcp_tx.send(TcpEv::Data(p.to_vec()));
                    }
                    D2H_BENCH => {
                        bench_bytes.fetch_add(p.len() as u64, Ordering::Relaxed);
                    }
                    _ => {}
                }
            });
        }
    }
}
