//! Baseline JPEG helpers shared by the drone protocols.
//!
//! Some drones (KY UFO / BL60x family) strip the JPEG header from every frame to save
//! bandwidth and only send the entropy-coded scan plus a quality number. The receiver
//! rebuilds a standard header: IJG ("libjpeg") quantisation tables scaled for that quality,
//! the standard Huffman tables of the JPEG spec (Annex K), YCbCr 4:4:4 (no subsampling).
//! [`header`] reproduces that header byte for byte (605 bytes; checked against the
//! `jpeg_header_640x360_Q*` tables of libuav_gl.so / libuav_tc.so, see `vendor_headers`).
//!
//! [`encode_444`] is a small baseline encoder producing scans compatible with that header,
//! used by the simulator (the `image` crate writes its own header and tables).

/// IJG luminance table (Annex K.1), natural order.
pub const STD_LUMA_Q: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, //
    12, 12, 14, 19, 26, 58, 60, 55, //
    14, 13, 16, 24, 40, 57, 69, 56, //
    14, 17, 22, 29, 51, 87, 80, 62, //
    18, 22, 37, 56, 68, 109, 103, 77, //
    24, 35, 55, 64, 81, 104, 113, 92, //
    49, 64, 78, 87, 103, 121, 120, 101, //
    72, 92, 95, 98, 112, 100, 103, 99,
];

/// IJG chrominance table (Annex K.2), natural order.
pub const STD_CHROMA_Q: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, //
    18, 21, 26, 66, 99, 99, 99, 99, //
    24, 26, 56, 99, 99, 99, 99, 99, //
    47, 66, 99, 99, 99, 99, 99, 99, //
    99, 99, 99, 99, 99, 99, 99, 99, //
    99, 99, 99, 99, 99, 99, 99, 99, //
    99, 99, 99, 99, 99, 99, 99, 99, //
    99, 99, 99, 99, 99, 99, 99, 99,
];

/// Zigzag index -> natural index.
pub const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21,
    28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61,
    54, 47, 55, 62, 63,
];

// Standard Huffman tables (Annex K.3): BITS (16 counts) then HUFFVAL.
const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14,
    0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09,
    0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a,
    0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65,
    0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9,
    0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca,
    0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
    0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];
const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32,
    0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16,
    0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64,
    0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86,
    0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8,
    0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
    0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];

/// Length of the header produced by [`header`].
pub const HEADER_LEN: usize = 605;

/// Scale a base table with the IJG quality formula (quality 1..=100), natural order.
pub fn scaled_table(base: &[u8; 64], quality: u8) -> [u8; 64] {
    let q = quality.clamp(1, 100) as u32;
    let scale = if q < 50 { 5000 / q } else { 200 - q * 2 };
    let mut t = [0u8; 64];
    for (o, &b) in t.iter_mut().zip(base) {
        *o = ((b as u32 * scale + 50) / 100).clamp(1, 255) as u8;
    }
    t
}

/// Sampling layout of the luma component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sampling {
    /// No subsampling (MCU 8x8). Used by the BL60x drones.
    S444,
    /// Y 2x1, Cb/Cr 1x1 (MCU 16x8). RTP/JPEG type 0.
    S422,
    /// Y 2x2, Cb/Cr 1x1 (MCU 16x16). RTP/JPEG type 1.
    S420,
}

fn push_segment(out: &mut Vec<u8>, marker: u8, body: &[u8]) {
    out.extend_from_slice(&[0xFF, marker]);
    out.extend_from_slice(&((body.len() + 2) as u16).to_be_bytes());
    out.extend_from_slice(body);
}

fn push_dht(out: &mut Vec<u8>, class_id: u8, bits: &[u8; 16], vals: &[u8]) {
    let mut b = vec![class_id];
    b.extend_from_slice(bits);
    b.extend_from_slice(vals);
    push_segment(out, 0xC4, &b);
}

/// Full JPEG header (SOI .. SOS) for explicit tables in natural order.
pub fn header_with_tables(luma: &[u8; 64], chroma: &[u8; 64], width: u16, height: u16, sampling: Sampling) -> Vec<u8> {
    let mut out = Vec::with_capacity(HEADER_LEN);
    out.extend_from_slice(&[0xFF, 0xD8]);
    for (id, t) in [(0u8, luma), (1u8, chroma)] {
        let mut b = vec![id];
        b.extend(ZIGZAG.iter().map(|&i| t[i]));
        push_segment(&mut out, 0xDB, &b);
    }
    let y_samp = match sampling {
        Sampling::S444 => 0x11,
        Sampling::S422 => 0x21,
        Sampling::S420 => 0x22,
    };
    let mut sof = vec![8];
    sof.extend_from_slice(&height.to_be_bytes());
    sof.extend_from_slice(&width.to_be_bytes());
    sof.extend_from_slice(&[3, 1, y_samp, 0, 2, 0x11, 1, 3, 0x11, 1]);
    push_segment(&mut out, 0xC0, &sof);
    push_dht(&mut out, 0x00, &DC_LUMA_BITS, &DC_VALS);
    push_dht(&mut out, 0x10, &AC_LUMA_BITS, &AC_LUMA_VALS);
    push_dht(&mut out, 0x01, &DC_CHROMA_BITS, &DC_VALS);
    push_dht(&mut out, 0x11, &AC_CHROMA_BITS, &AC_CHROMA_VALS);
    push_segment(&mut out, 0xDA, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 0x3F, 0]);
    out
}

/// The header the BL60x drones strip from each frame: IJG tables for `quality`, 4:4:4.
pub fn header(quality: u8, width: u16, height: u16) -> Vec<u8> {
    header_with_tables(&scaled_table(&STD_LUMA_Q, quality), &scaled_table(&STD_CHROMA_Q, quality), width, height, Sampling::S444)
}

// ---------------------------------------------------------------------------------------
// Minimal baseline encoder (simulator only).

struct HuffCode {
    code: [u16; 256],
    len: [u8; 256],
}

fn huff_codes(bits: &[u8; 16], vals: &[u8]) -> HuffCode {
    let mut h = HuffCode { code: [0; 256], len: [0; 256] };
    let mut code = 0u16;
    let mut k = 0;
    for (l, &n) in bits.iter().enumerate() {
        for _ in 0..n {
            h.code[vals[k] as usize] = code;
            h.len[vals[k] as usize] = l as u8 + 1;
            code += 1;
            k += 1;
        }
        code <<= 1;
    }
    h
}

struct BitWriter {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl BitWriter {
    fn put(&mut self, bits: u16, len: u8) {
        if len == 0 {
            return;
        }
        self.acc = (self.acc << len) | (bits as u32 & ((1u32 << len) - 1));
        self.n += len as u32;
        while self.n >= 8 {
            let b = (self.acc >> (self.n - 8)) as u8;
            self.out.push(b);
            if b == 0xFF {
                self.out.push(0);
            }
            self.n -= 8;
        }
    }
    fn flush(&mut self) {
        if self.n > 0 {
            let pad = 8 - self.n as u8;
            self.put((1 << pad) - 1, pad);
        }
    }
}

fn category(v: i32) -> u8 {
    (32 - v.unsigned_abs().leading_zeros()) as u8
}

fn encode_block(w: &mut BitWriter, coefs: &[i32; 64], prev_dc: &mut i32, dc: &HuffCode, ac: &HuffCode) {
    let diff = coefs[0] - *prev_dc;
    *prev_dc = coefs[0];
    let c = category(diff);
    w.put(dc.code[c as usize], dc.len[c as usize]);
    let bits = if diff < 0 { diff - 1 } else { diff };
    w.put(bits as u16, c);
    let mut run = 0;
    for &zz in &ZIGZAG[1..] {
        let v = coefs[zz];
        if v == 0 {
            run += 1;
            continue;
        }
        while run > 15 {
            w.put(ac.code[0xF0], ac.len[0xF0]);
            run -= 16;
        }
        let c = category(v);
        let sym = (run << 4) as usize | c as usize;
        w.put(ac.code[sym], ac.len[sym]);
        let bits = if v < 0 { v - 1 } else { v };
        w.put(bits as u16, c);
        run = 0;
    }
    if run > 0 {
        w.put(ac.code[0], ac.len[0]);
    }
}

fn fdct_quantize(block: &[f32; 64], q: &[u8; 64]) -> [i32; 64] {
    // separable 2-D DCT-II with JPEG normalisation
    // k[u][x] = C(u)/2 * cos((2x+1) u pi / 16)
    static K: std::sync::OnceLock<[[f32; 8]; 8]> = std::sync::OnceLock::new();
    let k = K.get_or_init(|| {
        let mut k = [[0f32; 8]; 8];
        for (u, row) in k.iter_mut().enumerate() {
            let c = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
            for (x, v) in row.iter_mut().enumerate() {
                *v = c / 2.0 * (((2 * x + 1) * u) as f32 * std::f32::consts::PI / 16.0).cos();
            }
        }
        k
    });
    let mut tmp = [0f32; 64];
    for y in 0..8 {
        for u in 0..8 {
            tmp[y * 8 + u] = (0..8).map(|x| block[y * 8 + x] * k[u][x]).sum();
        }
    }
    let mut out = [0i32; 64];
    for u in 0..8 {
        for v in 0..8 {
            let coef: f32 = (0..8).map(|y| tmp[y * 8 + u] * k[v][y]).sum();
            out[v * 8 + u] = (coef / q[v * 8 + u] as f32).round() as i32;
        }
    }
    out
}

/// Encode RGB8 pixels as a 4:4:4 baseline JPEG with the standard tables at `quality`.
/// The result starts with exactly [`header`]`(quality, width, height)`.
pub fn encode_444(rgb: &[u8], width: u16, height: u16, quality: u8) -> Vec<u8> {
    let (w, h) = (width as usize, height as usize);
    let lq = scaled_table(&STD_LUMA_Q, quality);
    let cq = scaled_table(&STD_CHROMA_Q, quality);
    let (dcl, acl) = (huff_codes(&DC_LUMA_BITS, &DC_VALS), huff_codes(&AC_LUMA_BITS, &AC_LUMA_VALS));
    let (dcc, acc) = (huff_codes(&DC_CHROMA_BITS, &DC_VALS), huff_codes(&AC_CHROMA_BITS, &AC_CHROMA_VALS));
    let mut wr = BitWriter { out: header(quality, width, height), acc: 0, n: 0 };
    let (mut py, mut pcb, mut pcr) = (0, 0, 0);
    let mut blk = [[0f32; 64]; 3];
    for my in (0..h).step_by(8) {
        for mx in (0..w).step_by(8) {
            for y in 0..8 {
                for x in 0..8 {
                    let i = ((my + y).min(h - 1) * w + (mx + x).min(w - 1)) * 3;
                    let (r, g, b) = (rgb[i] as f32, rgb[i + 1] as f32, rgb[i + 2] as f32);
                    blk[0][y * 8 + x] = 0.299 * r + 0.587 * g + 0.114 * b - 128.0;
                    blk[1][y * 8 + x] = -0.168_736 * r - 0.331_264 * g + 0.5 * b;
                    blk[2][y * 8 + x] = 0.5 * r - 0.418_688 * g - 0.081_312 * b;
                }
            }
            encode_block(&mut wr, &fdct_quantize(&blk[0], &lq), &mut py, &dcl, &acl);
            encode_block(&mut wr, &fdct_quantize(&blk[1], &cq), &mut pcb, &dcc, &acc);
            encode_block(&mut wr, &fdct_quantize(&blk[2], &cq), &mut pcr, &dcc, &acc);
        }
    }
    wr.flush();
    wr.out.extend_from_slice(&[0xFF, 0xD9]);
    wr.out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_layout_matches_drone_header() {
        // Facts checked against the headers embedded in libuav_gl.so (KY UFO 1.8.0):
        // 605 bytes, Q5 luma DQT starts a0 6e 78 8c 78 64, Q50 luma DQT starts 10 0b 0c 0e,
        // SOF0 at offset 0x8c = FF C0 00 11 08 01 68 02 80 03 01 11 00 (640x360, Y 1x1),
        // ends with the SOS FF DA 00 0C 03 01 00 02 11 03 11 00 3F 00.
        let h = header(5, 640, 360);
        assert_eq!(h.len(), HEADER_LEN);
        assert_eq!(&h[..4], &[0xFF, 0xD8, 0xFF, 0xDB]);
        assert_eq!(&h[7..13], &[0xa0, 0x6e, 0x78, 0x8c, 0x78, 0x64]);
        assert_eq!(&header(50, 640, 360)[7..11], &[0x10, 0x0b, 0x0c, 0x0e]);
        assert_eq!(&h[0x8c..0x99], &[0xFF, 0xC0, 0x00, 0x11, 0x08, 0x01, 0x68, 0x02, 0x80, 0x03, 0x01, 0x11, 0x00]);
        assert_eq!(&h[HEADER_LEN - 14..], &[0xFF, 0xDA, 0, 0x0C, 3, 1, 0, 2, 0x11, 3, 0x11, 0, 0x3F, 0]);
        // Q100: every table entry is 1
        assert!(header(100, 640, 360)[7..7 + 64].iter().all(|&v| v == 1));
    }

    /// Byte-exact check against the vendor library (not in the repo):
    /// `KYUFO_GL_SO=path/to/libuav_gl.so cargo test --release -- --ignored vendor_headers`
    #[test]
    #[ignore]
    fn vendor_headers() {
        let Ok(path) = std::env::var("KYUFO_GL_SO") else { return };
        let so = std::fs::read(path).unwrap();
        // KY UFO 1.8.0 arm64 libuav_gl.so: 6 headers of 605 bytes from file offset 0x2330, 640x360
        for (i, q) in [5u8, 10, 25, 50, 75, 100].into_iter().enumerate() {
            let off = 0x2330 + i * HEADER_LEN;
            assert_eq!(&so[off..off + HEADER_LEN], &header(q, 640, 360)[..], "quality {q}");
        }
    }

    #[test]
    fn encoder_roundtrip_decodes() {
        let (w, h) = (64u16, 24u16);
        let mut rgb = vec![0u8; w as usize * h as usize * 3];
        for y in 0..h as usize {
            for x in 0..w as usize {
                let i = (y * w as usize + x) * 3;
                rgb[i] = (x * 4) as u8;
                rgb[i + 1] = (y * 10) as u8;
                rgb[i + 2] = 128;
            }
        }
        let jpeg = encode_444(&rgb, w, h, 90);
        assert_eq!(&jpeg[..HEADER_LEN], &header(90, w, h)[..]);
        let img = image::load_from_memory_with_format(&jpeg, image::ImageFormat::Jpeg).unwrap().to_rgb8();
        assert_eq!((img.width(), img.height()), (w as u32, h as u32));
        let err: f64 = img.as_raw().iter().zip(&rgb).map(|(a, b)| (*a as f64 - *b as f64).abs()).sum::<f64>() / rgb.len() as f64;
        assert!(err < 6.0, "mean abs error {err}");
    }
}
