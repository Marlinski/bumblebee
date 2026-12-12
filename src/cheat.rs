//! `bumblebee cheat`: a task-oriented cheat sheet for the terminal.
//!
//! The content is plain data ([`SECTIONS`]); the renderer lays the sections out as boxes in
//! 1 to 3 columns depending on the width, with ANSI colors when stdout is a terminal and
//! `NO_COLOR` is not set. Only use single-width characters in the content.

use std::io::IsTerminal;

/// One entry of a section.
pub enum Item {
    /// Copy-pasteable command line, with a short note (rendered as a shell comment).
    Cmd(&'static str, &'static str),
    /// Key (or short token) and what it does.
    Key(&'static str, &'static str),
    /// Bullet text.
    Text(&'static str),
    /// Safety / gotcha line.
    Warn(&'static str),
    /// Sub-heading.
    Sub(&'static str),
    /// Literal line (file syntax, layouts).
    Code(&'static str),
}

#[derive(Clone, Copy)]
pub enum Tone {
    Cyan,
    Green,
    Yellow,
    Magenta,
    Blue,
    Red,
}

pub struct Section {
    pub title: &'static str,
    pub tone: Tone,
    pub items: &'static [Item],
}

use Item::*;

pub static SECTIONS: &[Section] = &[
    Section {
        title: "CONNECT",
        tone: Tone::Cyan,
        items: &[
            Text("Pick the drone family with --drone (default rcfpv):"),
            Key("rcfpv", "Broadream foldable & RCFPVPro drones, WiFiUFO_* network, 192.168.28.1 (also .25.1 / .24.1)"),
            Key("kyufo", "KY UFO, Bouffalo BL60x, FLOW-* network, 192.168.169.1"),
            Key("kyufo-rtsp", "Kavoid K55 (KY UFO legacy), FLOW_WIFI-* network, 192.168.1.1, RTSP video"),
            Sub("A. the PC joins the drone's WiFi"),
            Cmd("bumblebee probe", "video only, never a flight command"),
            Cmd("bumblebee --drone kyufo-rtsp probe", "same for a K55"),
            Sub("B. through the ESP32 USB bridge (PC keeps its WiFi)"),
            Cmd("bumblebee --esp /dev/ttyACM0 esp-scan", "find the drone's SSID"),
            Cmd("bumblebee --esp /dev/ttyACM0 --ssid WiFiUFO_xxxxxx esp-status", "join, show bridge state"),
            Cmd("bumblebee --esp /dev/ttyACM0 --ssid WiFiUFO_xxxxxx probe", "every command takes --esp/--ssid"),
            Cmd("bumblebee --esp /dev/ttyACM0 esp-bench", "USB throughput"),
            Text("Via the bridge the drone IP is the DHCP gateway; --ip forces one. --password if the WiFi is not open."),
            Text("Bridge firmware: --drone kyufo needs v2+, kyufo-rtsp needs v3+ (TCP tunnel)."),
            Warn("Port busy? An old bumblebee holds it: pkill -x bumblebee"),
        ],
    },
    Section {
        title: "LOOK (read-only)",
        tone: Tone::Blue,
        items: &[
            Cmd("bumblebee probe --snapshot first.jpg", "model, opflow, fps (--seconds 5)"),
            Cmd("bumblebee --flip view", "video window"),
            Key("R / P", "record toggle (captures/<time>) / snapshot"),
            Key("ESC", "quit"),
            Cmd("bumblebee view --record captures/run1", "record from the start"),
            Cmd("bumblebee record captures/run2 --seconds 60", "fly with the physical remote meanwhile"),
            Cmd("bumblebee --drone kyufo-rtsp rtsp-probe --view", "RTSP check, --snapshot f.jpg"),
            Text("--flip rotates the display 180 deg only (Broadream camera is upside down): recordings stay raw."),
        ],
    },
    Section {
        title: "FLY",
        tone: Tone::Red,
        items: &[
            Warn("Props clear, open space, people away. SPACE = emergency stop: motors off, the drone drops."),
            Cmd("bumblebee diag", "ground test: neutral frames, NO takeoff flag, motors stay off"),
            Cmd("bumblebee --flip fly", "keyboard + video (AZERTY or QWERTY)"),
            Cmd("bumblebee fly --record captures/flight1", ""),
            Key("SPACE", "EMERGENCY STOP (motors off)"),
            Key("C", "gyro calibrate: on the ground, flat, before T"),
            Key("T / L", "takeoff / land"),
            Key("Z/W  S", "forward / back (pitch)"),
            Key("Q/A  D", "left / right (roll)"),
            Key("Up / Down", "throttle"),
            Key("Left / Right", "yaw"),
            Key("1 2 3", "speed low / mid / high (starts low)"),
            Key("SHIFT + dir", "trim against drift (bumblebee-trim.txt), 0 = reset trim"),
            Key("F", "flip in the direction held (default forward)"),
            Key("H", "headless toggle"),
            Key("V", "switch camera"),
            Key("R / P", "record toggle / snapshot"),
            Key("ESC", "land and quit"),
        ],
    },
    Section {
        title: "MISSIONS",
        tone: Tone::Magenta,
        items: &[
            Cmd("bumblebee mission missions/test_square.txt --dry-run", "parse and print only"),
            Cmd("bumblebee --flip mission missions/test_square.txt --record captures/m1", "--no-view: no window"),
            Key("ESC / Ctrl-C", "abort and land"),
            Key("SPACE", "emergency stop"),
            Sub("file syntax (one step per line)"),
            Code("# comment"),
            Code("calibrate | takeoff | land | stop"),
            Code("hover 2          # or: wait 2 (seconds)"),
            Code("move pitch=50 yaw=-60 for 1.5"),
            Code("flip forward|back|left|right"),
            Code("repeat 4 ... end"),
            Text("move axes: roll pitch throttle|thr yaw, offsets in -127..127. stop = emergency stop."),
            Warn("Open loop: the drone WILL drift. No video within 5 s = refuses to fly."),
        ],
    },
    Section {
        title: "MAP / 3D",
        tone: Tone::Green,
        items: &[
            Cmd("bumblebee map captures/run1", "SLAM -> captures/run1/scene, then viewer"),
            Cmd("bumblebee map --live", "live video -> captures/map_<time>, ESC saves"),
            Cmd("bumblebee map jpgs/ --camera cameras/broadream-foldable.txt --out scenes/a --no-view", ""),
            Cmd("bumblebee scene captures/run1/scene", "open the 3D viewer"),
            Cmd("bumblebee scene captures/run1/scene --kf 12", "start at keyframe 12's viewpoint"),
            Cmd("bumblebee scene captures/run1/scene --snapshot view.jpg", "render, no window"),
            Sub("viewer keys"),
            Key("drag / right-drag", "orbit / pan, wheel = zoom"),
            Key("arrows  W/S", "orbit / zoom"),
            Key("M", "textured mesh"),
            Key("C / I", "cameras / keyframe images"),
            Key("T / P", "trajectory / points"),
            Key("N / B", "next / previous keyframe viewpoint"),
            Key("+ / -", "point size"),
            Key("R / ESC", "reset view / quit"),
        ],
    },
    Section {
        title: "CALIBRATION",
        tone: Tone::Yellow,
        items: &[
            Cmd("bumblebee calib-pattern", "checkerboard.svg (+ .pdf with rsvg-convert)"),
            Text("Print at 100%, check the 50 mm ruler, keep it flat, MEASURE a square."),
            Cmd("bumblebee view --record captures/calib", "film the board: many angles, distances, corners"),
            Cmd("bumblebee calibrate captures/calib --square-mm 22.875 --out cameras/mycam.txt", ""),
            Text("Options: --dist-coeffs 2, --max-views 40, --tilt-deg 15 (camera pitch, stored). Needs >= 8 views."),
            Cmd("bumblebee map captures/run1 --camera cameras/mycam.txt", "use it"),
        ],
    },
    Section {
        title: "SIMULATOR",
        tone: Tone::Cyan,
        items: &[
            Text("Same --ip (and --drone) on both sides:"),
            Cmd("bumblebee --ip 127.0.0.2 fake-drone", "terminal 1"),
            Cmd("bumblebee --ip 127.0.0.2 view", "terminal 2 (or fly, mission ...)"),
            Cmd("bumblebee --ip 127.0.0.2 mission missions/test_square.txt", ""),
            Cmd("bumblebee --ip 127.0.0.2 --drone kyufo fake-drone --variant tc --loss 0.1", ""),
            Text("fake-drone: --opflow, --model 7, --fps 20, --drift 0.15 (0 = calibrated), --truth truth.csv"),
            Text("No fake drone for kyufo-rtsp yet."),
        ],
    },
    Section {
        title: "BRIDGE FIRMWARE",
        tone: Tone::Magenta,
        items: &[
            Sub("ESP32-C6 (bridge-fw)"),
            Cmd("cd bridge-fw && cargo run --release", "build, flash, monitor (espflash)"),
            Sub("ESP32-S3: XIAO, M5Stack StickS3 (bridge-fw-s3)"),
            Cmd("espup install --targets esp32s3 --toolchain-version 1.95.0.0 --name esp195", "once"),
            Cmd(". ~/export-esp.sh", ""),
            Cmd("cd bridge-fw-s3 && cargo build --release", ""),
            Cmd("espflash flash --chip esp32s3 target/xtensa-esp32s3-none-elf/release/bridge-fw-s3", ""),
            Warn("Stay on esp195: newer esp toolchains build S3 binaries that hang before main."),
            Text("StickS3 download mode by hand: hold the side button until the green LED blinks, flash, then one click to boot."),
        ],
    },
    Section {
        title: "FILES",
        tone: Tone::Blue,
        items: &[
            Sub("recording: captures/<dir>/"),
            Code("frames.csv   index,t_seconds,frame_id,roll,pitch,throttle,yaw,file"),
            Code("images/frame_000000.jpg ...   raw JPEGs (COLMAP-ready)"),
            Code("captures/snap_<time>.jpg      P snapshots"),
            Sub("scene: <dir>/scene/"),
            Code("camera.txt  points.ply  keyframes.csv  trajectory.csv"),
            Code("mesh.obj  mesh.mtl  images/"),
            Sub("camera: cameras/*.txt (key = value)"),
            Code("width height fx fy cx cy k1 k2 k3 tilt_deg"),
            Text("bumblebee-trim.txt: fly trim (roll pitch yaw). missions/*.txt: mission scripts."),
            Warn("captures/ is personal data: git-ignored, never commit it."),
        ],
    },
];

// ---------------------------------------------------------------------------------------------
// rendering

const RESET: &str = "\x1b[0m";
const BOLD: &str = "\x1b[1m";
const DIM: &str = "\x1b[2m";
const CMD: &str = "\x1b[1;97m";
const KEYCAP: &str = "\x1b[1;30;43m";
const WARN: &str = "\x1b[1;31m";
const CODE: &str = "\x1b[36m";
const PLAIN: &str = "";

impl Tone {
    fn fg(self) -> &'static str {
        match self {
            Tone::Cyan => "\x1b[1;36m",
            Tone::Green => "\x1b[1;32m",
            Tone::Yellow => "\x1b[1;33m",
            Tone::Magenta => "\x1b[1;35m",
            Tone::Blue => "\x1b[1;34m",
            Tone::Red => "\x1b[1;31m",
        }
    }
}

/// A line made of styled spans. The width is the number of chars (all content is single-width).
#[derive(Default, Clone)]
struct Line(Vec<(&'static str, String)>);

impl Line {
    fn push(&mut self, style: &'static str, s: impl Into<String>) -> &mut Self {
        self.0.push((style, s.into()));
        self
    }
    fn width(&self) -> usize {
        self.0.iter().map(|(_, s)| s.chars().count()).sum()
    }
    fn pad_to(&mut self, w: usize) {
        let n = w.saturating_sub(self.width());
        if n > 0 {
            self.push(PLAIN, " ".repeat(n));
        }
    }
    fn render(&self, color: bool) -> String {
        let mut out = String::new();
        for (style, s) in &self.0 {
            if color && !style.is_empty() {
                out.push_str(style);
                out.push_str(s);
                out.push_str(RESET);
            } else {
                out.push_str(s);
            }
        }
        out
    }
}

/// Word-wrap `text` to `width` chars per line (words longer than that are split).
fn wrap(text: &str, width: usize) -> Vec<String> {
    let width = width.max(1);
    let mut lines = Vec::new();
    let mut cur = String::new();
    for word in text.split_whitespace() {
        let mut word: Vec<char> = word.chars().collect();
        loop {
            let cur_len = cur.chars().count();
            let sep = usize::from(cur_len > 0);
            if cur_len + sep + word.len() <= width {
                if sep == 1 {
                    cur.push(' ');
                }
                cur.extend(word.iter());
                break;
            }
            if cur_len > 0 {
                lines.push(std::mem::take(&mut cur));
                continue;
            }
            // word alone is too long: hard split
            let rest = word.split_off(width);
            lines.push(word.iter().collect());
            word = rest;
            if word.is_empty() {
                break;
            }
        }
    }
    if !cur.is_empty() || lines.is_empty() {
        lines.push(cur);
    }
    lines
}

/// Render one section as a box `w` chars wide.
fn render_section(sec: &Section, w: usize) -> Vec<Line> {
    let iw = w - 4; // "│ " + content + " │"
    let tone = sec.tone.fg();
    let mut body: Vec<Line> = Vec::new();
    let keyw = sec
        .items
        .iter()
        .filter_map(|it| if let Key(k, _) = it { Some(k.chars().count() + 2) } else { None })
        .max()
        .unwrap_or(0)
        .min(iw / 3);
    for (i, it) in sec.items.iter().enumerate() {
        match it {
            Cmd(cmd, note) => {
                let one = 2 + cmd.chars().count();
                let note_len = note.chars().count();
                if one <= iw {
                    let mut l = Line::default();
                    l.push(tone, "$ ").push(CMD, *cmd);
                    let rest = iw - one;
                    let same_line = !note.is_empty() && note_len + 4 <= rest;
                    if same_line {
                        l.push(DIM, format!("  # {note}"));
                    }
                    body.push(l);
                    if !note.is_empty() && !same_line {
                        for n in wrap(note, iw - 4) {
                            body.push(Line(vec![(PLAIN, "  ".into()), (DIM, format!("# {n}"))]));
                        }
                    }
                } else {
                    // long command: shell continuation lines, still copy-pasteable
                    let parts = wrap(cmd, iw - 6);
                    let last = parts.len() - 1;
                    for (j, p) in parts.into_iter().enumerate() {
                        let mut l = Line::default();
                        l.push(tone, if j == 0 { "$ " } else { "    " }).push(CMD, p);
                        if j != last {
                            l.push(DIM, " \\");
                        }
                        body.push(l);
                    }
                    if !note.is_empty() {
                        for n in wrap(note, iw - 4) {
                            body.push(Line(vec![(PLAIN, "  ".into()), (DIM, format!("# {n}"))]));
                        }
                    }
                }
            }
            Key(k, desc) => {
                let cap = format!(" {k} ");
                let capw = cap.chars().count();
                let indent = keyw.max(1) + 1;
                if capw <= keyw {
                    let descs = wrap(desc, iw - indent);
                    for (j, d) in descs.into_iter().enumerate() {
                        let mut l = Line::default();
                        if j == 0 {
                            l.push(KEYCAP, cap.clone()).push(PLAIN, " ".repeat(indent - capw));
                        } else {
                            l.push(PLAIN, " ".repeat(indent));
                        }
                        l.push(PLAIN, d);
                        body.push(l);
                    }
                } else {
                    // key wider than the key column: key on its own line(s)
                    for c in wrap(k, iw - 2) {
                        body.push(Line(vec![(KEYCAP, format!(" {c} "))]));
                    }
                    for d in wrap(desc, iw - indent) {
                        body.push(Line(vec![(PLAIN, " ".repeat(indent)), (PLAIN, d)]));
                    }
                }
            }
            Text(t) => {
                for (j, s) in wrap(t, iw - 2).into_iter().enumerate() {
                    let mut l = Line::default();
                    l.push(tone, if j == 0 { "• " } else { "  " }).push(PLAIN, s);
                    body.push(l);
                }
            }
            Warn(t) => {
                for (j, s) in wrap(t, iw - 2).into_iter().enumerate() {
                    let mut l = Line::default();
                    l.push(WARN, if j == 0 { "! " } else { "  " }).push(WARN, s);
                    body.push(l);
                }
            }
            Sub(t) => {
                if i > 0 {
                    body.push(Line::default());
                }
                for (j, s) in wrap(t, iw - 2).into_iter().enumerate() {
                    let mut l = Line::default();
                    l.push(tone, if j == 0 { "▸ " } else { "  " }).push(BOLD, s);
                    body.push(l);
                }
            }
            Code(t) => {
                let chars: Vec<char> = t.chars().collect();
                for chunk in chars.chunks(iw - 2) {
                    body.push(Line(vec![(PLAIN, "  ".into()), (CODE, chunk.iter().collect())]));
                }
            }
        }
    }

    let title: String = sec.title.chars().take(w - 6).collect();
    let fill = w - 5 - title.chars().count();
    let mut out = Vec::with_capacity(body.len() + 2);
    let mut top = Line::default();
    top.push(tone, "╭─ ").push(tone, title).push(tone, format!(" {}╮", "─".repeat(fill)));
    out.push(top);
    for mut l in body {
        l.pad_to(iw);
        let mut row = Line::default();
        row.push(tone, "│ ");
        row.0.extend(l.0);
        row.push(tone, " │");
        out.push(row);
    }
    let mut bottom = Line::default();
    bottom.push(tone, format!("╰{}╯", "─".repeat(w - 2)));
    out.push(bottom);
    out
}

fn centered(text: &str, w: usize, style: &'static str) -> Line {
    let t: String = text.chars().take(w).collect();
    let n = t.chars().count();
    let left = (w - n) / 2;
    let mut l = Line::default();
    l.push(PLAIN, " ".repeat(left)).push(style, t).push(PLAIN, " ".repeat(w - n - left));
    l
}

/// Number of columns for a terminal `width` chars wide.
pub fn columns_for(width: usize) -> usize {
    match width {
        0..100 => 1,
        100..170 => 2,
        _ => 3,
    }
}

/// Render the whole cheat sheet for a terminal `width` chars wide.
pub fn render(width: usize, color: bool) -> String {
    let width = width.max(40);
    let gap = 2;
    let ncols = columns_for(width);
    let colw = (width - gap * (ncols - 1)) / ncols;

    // banner
    let yellow = "\x1b[1;33m";
    let mut lines: Vec<Line> = Vec::new();
    let inner = width - 2;
    lines.push(Line(vec![(yellow, format!("╔{}╗", "═".repeat(inner)))]));
    for (text, style) in [
        ("B U M B L E B E E   ·   cheat sheet", yellow),
        ("cheap WiFi drones from a PC: connect, look, fly, map, simulate", DIM),
    ] {
        for t in wrap(text, inner - 2) {
            let mut l = Line(vec![(yellow, "║".into())]);
            l.0.extend(centered(&t, inner, style).0);
            l.push(yellow, "║");
            lines.push(l);
        }
    }
    lines.push(Line(vec![(yellow, format!("╚{}╝", "═".repeat(inner)))]));
    lines.push(Line::default());

    // masonry: each section goes to the currently shortest column, in order
    let mut cols: Vec<Vec<Line>> = vec![Vec::new(); ncols];
    for sec in SECTIONS {
        let c = (0..ncols).min_by_key(|&c| cols[c].len()).unwrap();
        if !cols[c].is_empty() {
            cols[c].push(Line::default());
        }
        cols[c].extend(render_section(sec, colw));
    }
    let rows = cols.iter().map(Vec::len).max().unwrap_or(0);
    for r in 0..rows {
        let mut l = Line::default();
        for (c, col) in cols.iter().enumerate() {
            if c > 0 {
                l.push(PLAIN, " ".repeat(gap));
            }
            let mut cell = col.get(r).cloned().unwrap_or_default();
            cell.pad_to(colw);
            l.0.extend(cell.0);
        }
        lines.push(l);
    }

    lines.push(Line::default());
    let foot = "Every option: bumblebee <command> --help  ·  docs: README.md, PROTOCOL.md, PROTOCOL-KYUFO.md";
    for s in wrap(foot, width) {
        lines.push(Line(vec![(DIM, s)]));
    }

    let mut out = String::new();
    for l in lines {
        out.push_str(l.render(color).trim_end());
        out.push('\n');
    }
    out
}

/// Terminal width: `COLUMNS`, else the size of the terminal on stdout, else 80.
pub fn terminal_width() -> usize {
    if let Some(w) = std::env::var("COLUMNS").ok().and_then(|v| v.trim().parse::<usize>().ok()).filter(|&w| w > 0) {
        return w;
    }
    terminal_size::terminal_size().map(|(terminal_size::Width(w), _)| w as usize).unwrap_or(80)
}

/// Colors only on a terminal, and never when `NO_COLOR` is set (non-empty).
pub fn use_color() -> bool {
    let no_color = std::env::var_os("NO_COLOR").is_some_and(|v| !v.is_empty());
    !no_color && std::io::stdout().is_terminal()
}

/// Entry point of `bumblebee cheat`. A closed pipe (`| head`) is not an error.
pub fn print(width: Option<usize>) -> std::io::Result<()> {
    use std::io::Write;
    let text = render(width.unwrap_or_else(terminal_width), use_color());
    match std::io::stdout().lock().write_all(text.as_bytes()) {
        Err(e) if e.kind() != std::io::ErrorKind::BrokenPipe => Err(e),
        _ => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn visible_width(s: &str) -> usize {
        let mut n = 0;
        let mut esc = false;
        for c in s.chars() {
            if esc {
                esc = c != 'm';
            } else if c == '\x1b' {
                esc = true;
            } else {
                n += 1;
            }
        }
        n
    }

    #[test]
    fn fits_width() {
        for w in [40, 60, 80, 99, 100, 120, 160, 169, 170, 240] {
            for color in [false, true] {
                let out = render(w, color);
                assert!(out.lines().count() > 20);
                for l in out.lines() {
                    assert!(visible_width(l) <= w, "width {w}: {} > {w}: {l:?}", visible_width(l));
                }
                assert_eq!(out.contains('\x1b'), color);
            }
        }
    }

    #[test]
    fn layout() {
        assert_eq!(columns_for(80), 1);
        assert_eq!(columns_for(160), 2);
        assert_eq!(columns_for(200), 3);
        // every section title shows up
        let out = render(160, false);
        for s in SECTIONS {
            assert!(out.contains(s.title), "{}", s.title);
        }
    }

    #[test]
    fn wrap_words() {
        assert_eq!(wrap("a bb ccc", 4), vec!["a bb", "ccc"]);
        assert_eq!(wrap("abcdefgh", 3), vec!["abc", "def", "gh"]);
        assert_eq!(wrap("", 5), vec![""]);
    }
}
