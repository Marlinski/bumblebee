//! bumblebee WiFi bridge for ESP32-C6.
//!
//! Joins the drone's WiFi as a station and relays UDP <-> USB serial (COBS frames,
//! see `bridge-proto`). The control frame is repeated here at a steady rate, with a
//! failsafe if the PC goes silent.
#![no_std]
#![no_main]
#![deny(clippy::mem_forget)]

extern crate alloc;

use alloc::string::String;
use alloc::vec::Vec;
use bridge_proto::*;
use core::cell::RefCell;
use core::net::Ipv4Addr;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use embassy_executor::Spawner;
use embassy_futures::select::{select, select3, Either, Either3};
use embassy_net::tcp::TcpSocket;
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpEndpoint, Runner, Stack, StackResources};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Raw;
use embassy_sync::blocking_mutex::Mutex as BMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb::usb_serial_jtag::{UsbSerialJtag, UsbSerialJtagRx, UsbSerialJtagTx};
use esp_hal::Async;
use embedded_io_async::{Read, Write};
use esp_radio::wifi::sta::StationConfig;
use esp_radio::wifi::scan::{ScanConfig, ScanTypeConfig};
use esp_radio::wifi::{AuthenticationMethod, AuthenticationMethodConfig, Config, Interface, WifiController};

esp_bootloader_esp_idf::esp_app_desc!();

/// Default drone port (RCFPV); `H2D_SET_PORTS` changes it.
const DRONE_PORT: u16 = 7080;
const CTRL_PORT: u16 = 7060;
const VIDEO_PORT: u16 = 7070;
const DEFAULT_TARGET: Ipv4Addr = Ipv4Addr::new(192, 168, 28, 1);

macro_rules! mk_static {
    ($t:ty, $val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        STATIC_CELL.uninit().write($val)
    }};
}

// ---------- shared state ----------
static USB_TX: Channel<Raw, Vec<u8>, 64> = Channel::new();
static USB_TX_BYTES: AtomicU32 = AtomicU32::new(0);
static TO_VIDEO_PORT: Channel<Raw, Vec<u8>, 8> = Channel::new();
static TO_CTRL_PORT: Channel<Raw, Vec<u8>, 4> = Channel::new();
static CONNECT_REQ: Signal<Raw, (String, String)> = Signal::new();
static SCAN_REQ: Signal<Raw, ()> = Signal::new();
static BENCH_REQ: Signal<Raw, u32> = Signal::new();
static TCP_OPEN: Signal<Raw, u16> = Signal::new();
static TCP_CLOSE: Signal<Raw, ()> = Signal::new();
static TO_TCP: Channel<Raw, Vec<u8>, 8> = Channel::new();

static STATE: AtomicU8 = AtomicU8::new(STATE_IDLE);
static RSSI: AtomicU8 = AtomicU8::new(0);
static IP: AtomicU32 = AtomicU32::new(0);
static GATEWAY: AtomicU32 = AtomicU32::new(0);
static TARGET_OVERRIDE: AtomicU32 = AtomicU32::new(0);
static USB_DROPPED: AtomicU32 = AtomicU32::new(0);
static UDP_RX: AtomicU32 = AtomicU32::new(0);
static DRONE_PORT_CFG: AtomicU32 = AtomicU32::new(DRONE_PORT as u32);
/// Relay video-port datagrams as is (non-RCFPV drones), see `H2D_SET_PORTS`.
static RAW_VIDEO: AtomicBool = AtomicBool::new(false);

struct Ctrl {
    period_ms: u8,
    frame: Vec<u8>,
    failsafe: Vec<u8>,
    last_host: Instant,
}
static CTRL: BMutex<Raw, RefCell<Ctrl>> =
    BMutex::new(RefCell::new(Ctrl { period_ms: 40, frame: Vec::new(), failsafe: Vec::new(), last_host: Instant::MIN }));

/// Queue a message for the PC; never blocks (drops if the PC isn't reading).
fn emit(msg: Vec<u8>) {
    if USB_TX.try_send(msg).is_err() {
        USB_DROPPED.fetch_add(1, Ordering::Relaxed);
    }
}

fn log(s: &str) {
    let mut m = Vec::with_capacity(s.len() + 1);
    m.push(D2H_LOG);
    m.extend_from_slice(s.as_bytes());
    emit(m);
}

fn target() -> IpEndpoint {
    let o = TARGET_OVERRIDE.load(Ordering::Relaxed);
    let g = GATEWAY.load(Ordering::Relaxed);
    let ip = if o != 0 { Ipv4Addr::from(o) } else if g != 0 { Ipv4Addr::from(g) } else { DEFAULT_TARGET };
    IpEndpoint::new(ip.into(), DRONE_PORT_CFG.load(Ordering::Relaxed) as u16)
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 65536);
    esp_alloc::heap_allocator!(size: 120 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let (usb_rx, usb_tx) = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async().split();
    spawner.spawn(usb_tx_task(usb_tx).unwrap());
    spawner.spawn(usb_rx_task(usb_rx).unwrap());
    emit(alloc::vec![D2H_HELLO, VERSION]);
    // Give the host a window to connect before the radio comes up, so boot problems in the
    // Wi-Fi init are reported over USB (see the reset reason in the PING reply).
    Timer::after(Duration::from_millis(1500)).await;
    log(&alloc::format!("boot step: wifi controller init (last reset: {:?})", esp_hal::system::reset_reason()));
    Timer::after(Duration::from_millis(50)).await;

    let mut controller = WifiController::new(peripherals.WIFI, Default::default()).expect("wifi init");
    log("boot step: set_config station");
    Timer::after(Duration::from_millis(50)).await;
    // Start station mode right away so scanning works before any connect.
    let boot_cfg = controller.set_config(&Config::Station(StationConfig::default()));
    log("boot step: station started");
    Timer::after(Duration::from_millis(50)).await;
    let _ = controller.set_power_saving(esp_radio::wifi::PowerSaveMode::None);
    // Limit TX power (units of 0.25 dBm). Full power (20 dBm) TX bursts can brown out boards
    // with a weak supply path (e.g. M5Stack StickS3 PMIC). 13 dBm is plenty at room scale.
    let _ = controller.set_max_tx_power(52);
    let iface = Interface::station();

    let rng = esp_hal::rng::Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;
    let (stack, runner) = embassy_net::new(
        iface,
        embassy_net::Config::dhcpv4(Default::default()),
        mk_static!(StackResources<6>, StackResources::<6>::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(wifi_task(controller, stack).unwrap());
    spawner.spawn(ctrl_sock_task(stack).unwrap());
    spawner.spawn(video_sock_task(stack).unwrap());
    spawner.spawn(bench_task().unwrap());
    spawner.spawn(tcp_task(stack).unwrap());

    log("bumblebee bridge up");
    log(&alloc::format!("boot set_config: {:?}", boot_cfg));
    loop {
        // status every 500 ms
        let up = stack.config_v4();
        if let Some(c) = &up {
            IP.store(u32::from(c.address.address()), Ordering::Relaxed);
            GATEWAY.store(c.gateway.map(u32::from).unwrap_or(0), Ordering::Relaxed);
            if STATE.load(Ordering::Relaxed) == STATE_ASSOCIATED {
                STATE.store(STATE_READY, Ordering::Relaxed);
            }
        } else {
            IP.store(0, Ordering::Relaxed);
            GATEWAY.store(0, Ordering::Relaxed);
            if STATE.load(Ordering::Relaxed) == STATE_READY {
                STATE.store(STATE_ASSOCIATED, Ordering::Relaxed);
            }
        }
        let mut m = Vec::with_capacity(20);
        m.push(D2H_STATUS);
        m.push(STATE.load(Ordering::Relaxed));
        m.push(RSSI.load(Ordering::Relaxed));
        m.extend_from_slice(&IP.load(Ordering::Relaxed).to_be_bytes());
        let t = match target().addr {
            embassy_net::IpAddress::Ipv4(a) => a.octets(),
        };
        m.extend_from_slice(&t);
        m.extend_from_slice(&USB_DROPPED.load(Ordering::Relaxed).to_le_bytes());
        m.extend_from_slice(&UDP_RX.load(Ordering::Relaxed).to_le_bytes());
        m.extend_from_slice(&USB_TX_BYTES.load(Ordering::Relaxed).to_le_bytes());
        emit(m);
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}

// ---------- USB ----------
#[embassy_executor::task]
async fn usb_tx_task(mut tx: UsbSerialJtagTx<'static, Async>) {
    let mut enc: Vec<u8> = Vec::new();
    loop {
        let msg = USB_TX.receive().await;
        enc.resize(max_encoded_len(msg.len()), 0);
        let n = cobs_encode(&msg, &mut enc);
        let _ = tx.write_all(&enc[..n]).await;
        USB_TX_BYTES.fetch_add(n as u32, Ordering::Relaxed);
    }
}

#[embassy_executor::task]
async fn usb_rx_task(mut rx: UsbSerialJtagRx<'static, Async>) {
    let mut de = Deframer::<2048>::new();
    let mut buf = [0u8; 256];
    loop {
        let n = match rx.read(&mut buf).await {
            Ok(n) => n,
            Err(_) => continue,
        };
        for &b in &buf[..n] {
            de.push(b, handle_host_msg);
        }
    }
}

fn handle_host_msg(m: &[u8]) {
    let Some((&ty, p)) = m.split_first() else { return };
    match ty {
        H2D_CONNECT => {
            let Some((&l, rest)) = p.split_first() else { return };
            let l = l as usize;
            if rest.len() < l {
                return;
            }
            let ssid = String::from_utf8_lossy(&rest[..l]).into_owned();
            let pass = String::from_utf8_lossy(&rest[l..]).into_owned();
            CONNECT_REQ.signal((ssid, pass));
        }
        H2D_SCAN => SCAN_REQ.signal(()),
        H2D_CONTROL => {
            if p.len() < 2 || p.len() < 2 + p[1] as usize {
                return;
            }
            let (period, flen) = (p[0].max(10), p[1] as usize);
            CTRL.lock(|c| {
                let mut c = c.borrow_mut();
                c.period_ms = period;
                c.frame.clear();
                c.frame.extend_from_slice(&p[2..2 + flen]);
                c.failsafe.clear();
                c.failsafe.extend_from_slice(&p[2 + flen..]);
                c.last_host = Instant::now();
            });
        }
        H2D_SEND_VIDEO_PORT => {
            let _ = TO_VIDEO_PORT.try_send(p.to_vec());
        }
        H2D_SEND_CTRL_PORT => {
            let _ = TO_CTRL_PORT.try_send(p.to_vec());
        }
        H2D_PING => {
            emit(alloc::vec![D2H_HELLO, VERSION]);
            let mut m = alloc::string::String::new();
            let _ = core::fmt::write(
                &mut m,
                format_args!(
                    "boot: reset reason {:?}, up {} ms",
                    esp_hal::system::reset_reason(),
                    embassy_time::Instant::now().as_millis()
                ),
            );
            log(&m);
        }
        H2D_BENCH if p.len() >= 4 => BENCH_REQ.signal(u32::from_le_bytes([p[0], p[1], p[2], p[3]])),
        H2D_SET_TARGET if p.len() >= 4 => {
            TARGET_OVERRIDE.store(u32::from_be_bytes([p[0], p[1], p[2], p[3]]), Ordering::Relaxed)
        }
        H2D_TCP_OPEN if p.len() >= 2 => TCP_OPEN.signal(u16::from_le_bytes([p[0], p[1]])),
        H2D_TCP_SEND => {
            let _ = TO_TCP.try_send(p.to_vec());
        }
        H2D_TCP_CLOSE => TCP_CLOSE.signal(()),
        H2D_SET_PORTS if p.len() >= 3 => {
            let port = u16::from_le_bytes([p[0], p[1]]);
            DRONE_PORT_CFG.store(if port == 0 { DRONE_PORT } else { port } as u32, Ordering::Relaxed);
            RAW_VIDEO.store(p[2] & SET_PORTS_RAW_VIDEO != 0, Ordering::Relaxed);
        }
        _ => {}
    }
}

#[embassy_executor::task]
async fn bench_task() {
    loop {
        let total = BENCH_REQ.wait().await as usize;
        let mut sent = 0;
        let mut seq: u32 = 0;
        while sent < total {
            let n = (total - sent).min(1400);
            let mut m = alloc::vec![0x5Au8; n + 1];
            m[0] = D2H_BENCH;
            m[1..5.min(n + 1)].copy_from_slice(&seq.to_le_bytes()[..4.min(n)]);
            USB_TX.send(m).await; // blocking on purpose: measures real USB throughput
            sent += n;
            seq += 1;
        }
    }
}

// ---------- WiFi ----------
#[embassy_executor::task]
async fn wifi_task(mut controller: WifiController<'static>, stack: Stack<'static>) {
    let mut cfg: Option<(String, String)> = None;
    let mut last_rssi = Instant::MIN;
    let mut assoc_at = Instant::MIN;
    let mut static_applied = false;
    loop {
        if SCAN_REQ.signaled() {
            SCAN_REQ.reset();
            do_scan(&mut controller).await;
        }
        if let Some(new) = CONNECT_REQ.try_take() {
            if controller.is_connected() {
                let _ = controller.disconnect_async().await;
            }
            log("connect request");
            cfg = Some(new);
        }
        let Some((ssid, pass)) = &cfg else {
            STATE.store(STATE_IDLE, Ordering::Relaxed);
            Timer::after(Duration::from_millis(100)).await;
            continue;
        };
        if !controller.is_connected() {
            STATE.store(STATE_CONNECTING, Ordering::Relaxed);
            RSSI.store(0, Ordering::Relaxed);
            let auth = if pass.is_empty() {
                AuthenticationMethodConfig::Open
            } else {
                match pass.as_str().try_into() {
                    Ok(p) => AuthenticationMethodConfig::WpaWpa2Personal(p),
                    Err(_) => {
                        log("bad password");
                        cfg = None;
                        continue;
                    }
                }
            };
            let Ok(ssid_v) = ssid.as_str().try_into() else {
                log("bad ssid");
                cfg = None;
                continue;
            };
            let conf = Config::Station(StationConfig::default().with_ssid(ssid_v).with_authentication(auth));
            if let Err(e) = controller.set_config(&conf) {
                log(&alloc::format!("set_config failed: {:?}", e));
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
            match with_timeout(Duration::from_secs(10), controller.connect_async()).await {
                Ok(Ok(_)) => {
                    STATE.store(STATE_ASSOCIATED, Ordering::Relaxed);
                    // Fresh association (e.g. the drone rebooted): restart DHCP from scratch.
                    stack.set_config_v4(embassy_net::ConfigV4::Dhcp(Default::default()));
                    assoc_at = Instant::now();
                    static_applied = false;
                    log("wifi associated, DHCP restarted");
                }
                _ => {
                    log("wifi connect failed, retrying");
                    Timer::after(Duration::from_secs(1)).await;
                }
            }
            continue;
        }
        // DHCP fallback: these drones accept any address in their /24.
        if !static_applied && !stack.is_config_up() && assoc_at.elapsed() > Duration::from_secs(6) {
            let gw = match TARGET_OVERRIDE.load(Ordering::Relaxed) {
                0 => DEFAULT_TARGET,
                o => Ipv4Addr::from(o),
            };
            let o = gw.octets();
            let me = Ipv4Addr::new(o[0], o[1], o[2], 100);
            stack.set_config_v4(embassy_net::ConfigV4::Static(embassy_net::StaticConfigV4 {
                address: embassy_net::Ipv4Cidr::new(me, 24),
                gateway: Some(gw),
                dns_servers: Default::default(),
            }));
            static_applied = true;
            log(&alloc::format!("DHCP timeout -> static {me}/24 gw {gw}"));
        }
        if last_rssi.elapsed() > Duration::from_secs(1) {
            if let Ok(r) = controller.rssi() {
                RSSI.store(r as i8 as u8, Ordering::Relaxed);
            }
            last_rssi = Instant::now();
        }
        // connected: wake up on disconnect, or periodically to check requests
        if let Either::First(_) =
            select(controller.wait_for_disconnect_async(), Timer::after(Duration::from_millis(200))).await
        {
            log("wifi disconnected");
            STATE.store(STATE_CONNECTING, Ordering::Relaxed);
        }
    }
}

async fn do_scan(controller: &mut WifiController<'static>) {
    let scan_type = ScanTypeConfig::Active {
        min: esp_hal::time::Duration::from_millis(60),
        max: esp_hal::time::Duration::from_millis(150),
    };
    match controller.scan_async(&ScanConfig::default().with_max(40).with_scan_type(scan_type)).await {
        Ok(aps) => {
            log(&alloc::format!("scan: {} APs", aps.len()));
            for ap in aps {
                let mut m = Vec::with_capacity(36);
                m.push(D2H_SCAN_RESULT);
                m.push(ap.signal_strength as u8);
                m.push(ap.channel);
                m.push(matches!(ap.auth_method, None | Some(AuthenticationMethod::None)) as u8);
                m.extend_from_slice(ap.ssid.as_str().as_bytes());
                USB_TX.send(m).await; // don't drop scan results
            }
        }
        Err(e) => log(&alloc::format!("scan failed: {:?}", e)),
    }
    USB_TX.send(alloc::vec![D2H_SCAN_DONE]).await;
}

// ---------- UDP ----------
fn emit_udp(local: u16, src_port: u16, data: &[u8]) {
    UDP_RX.fetch_add(1, Ordering::Relaxed);
    let mut m = Vec::with_capacity(data.len() + 5);
    m.push(D2H_UDP);
    m.extend_from_slice(&local.to_le_bytes());
    m.extend_from_slice(&src_port.to_le_bytes());
    m.extend_from_slice(data);
    emit(m);
}

#[embassy_executor::task]
async fn ctrl_sock_task(stack: Stack<'static>) {
    let rx_meta = mk_static!([PacketMetadata; 8], [PacketMetadata::EMPTY; 8]);
    let rx_buf = mk_static!([u8; 4096], [0; 4096]);
    let tx_meta = mk_static!([PacketMetadata; 8], [PacketMetadata::EMPTY; 8]);
    let tx_buf = mk_static!([u8; 2048], [0; 2048]);
    let mut sock = UdpSocket::new(stack, rx_meta, rx_buf, tx_meta, tx_buf);
    sock.bind(CTRL_PORT).unwrap();
    let mut buf = [0u8; 1500];
    let mut next = Instant::now();
    loop {
        match select3(sock.recv_from(&mut buf), TO_CTRL_PORT.receive(), Timer::at(next)).await {
            Either3::First(Ok((n, meta))) => emit_udp(CTRL_PORT, meta.endpoint.port, &buf[..n]),
            Either3::First(Err(_)) => {}
            Either3::Second(pkt) => {
                let _ = sock.send_to(&pkt, target()).await;
            }
            Either3::Third(()) => {
                let (frame, period) = CTRL.lock(|c| {
                    let mut c = c.borrow_mut();
                    let since = c.last_host.elapsed().as_millis();
                    let period = c.period_ms as u64;
                    if c.frame.is_empty() {
                        (None, period)
                    } else if since < FAILSAFE_AFTER_MS {
                        (Some(c.frame.clone()), period)
                    } else if since < FAILSAFE_AFTER_MS + FAILSAFE_FOR_MS && !c.failsafe.is_empty() {
                        (Some(c.failsafe.clone()), period)
                    } else {
                        // PC gone for good: stop sending, the drone applies its own link-loss behaviour
                        c.frame.clear();
                        (None, period)
                    }
                });
                if let Some(f) = frame {
                    if stack.is_config_up() {
                        let _ = sock.send_to(&f, target()).await;
                    }
                }
                next += Duration::from_millis(period);
                if next < Instant::now() {
                    next = Instant::now() + Duration::from_millis(period);
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn video_sock_task(stack: Stack<'static>) {
    // Video arrives in bursts of ~20-30 packets per frame: big RX buffer.
    let rx_meta = mk_static!([PacketMetadata; 48], [PacketMetadata::EMPTY; 48]);
    let rx_buf = mk_static!([u8; 48 * 1024], [0; 48 * 1024]);
    // KY UFO fragment ACKs (~40/s) can reach ~1 KB on big frames.
    let tx_meta = mk_static!([PacketMetadata; 8], [PacketMetadata::EMPTY; 8]);
    let tx_buf = mk_static!([u8; 4096], [0; 4096]);
    let mut sock = UdpSocket::new(stack, rx_meta, rx_buf, tx_meta, tx_buf);
    sock.bind(VIDEO_PORT).unwrap();
    let mut buf = [0u8; 1500];
    let mut dropping: Option<u8> = None;
    let mut frame_pkts: usize = 20; // packets per frame, learned from the stream
    let mut cur_pkts: usize = 0;
    loop {
        match select(sock.recv_from(&mut buf), TO_VIDEO_PORT.receive()).await {
            Either::First(Ok((n, meta))) => {
                // Video packet = [frame_id, is_last, seq, flags, ...]. The USB link (~600-800 KB/s)
                // can be slower than the video (up to ~1 MB/s on detailed scenes), and one
                // missing packet ruins a whole JPEG. So admission is decided per *frame*, at its
                // first packet: forward it only if the queue can hold the whole frame,
                // otherwise drop the whole frame. Result: fewer fps, but every frame intact.
                if RAW_VIDEO.load(Ordering::Relaxed) {
                    // Other protocols retransmit lost fragments themselves: just don't block.
                    if USB_TX.is_full() {
                        USB_DROPPED.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                } else if n >= 4 {
                    let (fid, last, seq) = (buf[0], buf[1] == 1, buf[2]);
                    if seq == 1 {
                        dropping = if USB_TX.free_capacity() < frame_pkts + 2 { Some(fid) } else { None };
                        cur_pkts = 0;
                    }
                    cur_pkts += 1;
                    if last {
                        frame_pkts = cur_pkts.clamp(4, 60);
                    }
                    if dropping == Some(fid) || USB_TX.is_full() {
                        dropping = Some(fid);
                        USB_DROPPED.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                }
                emit_udp(VIDEO_PORT, meta.endpoint.port, &buf[..n])
            }
            Either::First(Err(_)) => {}
            Either::Second(pkt) => {
                if stack.is_config_up() {
                    let _ = sock.send_to(&pkt, target()).await;
                }
            }
        }
    }
}

/// One TCP connection to the drone (e.g. RTSP video), tunnelled over USB. Data from the drone
/// waits for USB queue space (TCP flow control does the rest), so nothing is lost.
#[embassy_executor::task]
async fn tcp_task(stack: Stack<'static>) {
    let rx = mk_static!([u8; 16384], [0; 16384]);
    let tx = mk_static!([u8; 4096], [0; 4096]);
    let mut pending: Option<u16> = None;
    loop {
        let port = match pending.take() {
            Some(p) => p,
            None => TCP_OPEN.wait().await,
        };
        TCP_CLOSE.reset();
        while TO_TCP.try_receive().is_ok() {}
        let mut s = TcpSocket::new(stack, &mut rx[..], &mut tx[..]);
        s.set_timeout(Some(Duration::from_secs(15)));
        let ep = target();
        let ep = IpEndpoint::new(ep.addr, port);
        let ok = matches!(with_timeout(Duration::from_secs(5), s.connect(ep)).await, Ok(Ok(())));
        emit(alloc::vec![D2H_TCP_STATE, if ok { TCP_CONNECTED } else { TCP_FAILED }]);
        if !ok {
            s.abort();
            continue;
        }
        let mut buf = [0u8; 1024];
        loop {
            match select3(s.read(&mut buf), TO_TCP.receive(), select(TCP_CLOSE.wait(), TCP_OPEN.wait())).await {
                Either3::First(Ok(0)) | Either3::First(Err(_)) => break,
                Either3::First(Ok(n)) => {
                    let mut m = Vec::with_capacity(n + 1);
                    m.push(D2H_TCP_DATA);
                    m.extend_from_slice(&buf[..n]);
                    USB_TX.send(m).await;
                }
                Either3::Second(d) => {
                    if s.write_all(&d).await.is_err() {
                        break;
                    }
                }
                Either3::Third(Either::First(())) => break,
                Either3::Third(Either::Second(p)) => {
                    pending = Some(p);
                    break;
                }
            }
        }
        s.close();
        let _ = with_timeout(Duration::from_millis(500), s.flush()).await;
        s.abort();
        emit(alloc::vec![D2H_TCP_STATE, TCP_CLOSED]);
    }
}
