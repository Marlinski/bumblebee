//! Video window (minifb). Must live on the main thread.

use crate::protocol::VideoFrame;
use anyhow::Result;
use minifb::{Key, KeyRepeat, ScaleMode, Window, WindowOptions};

pub struct Viewer {
    pub win: Window,
    buf: Vec<u32>,
    w: usize,
    h: usize,
    /// Rotate the displayed image by 180 degrees (camera mounted upside down).
    pub flip: bool,
}

impl Viewer {
    pub fn new(title: &str) -> Result<Self> {
        let mut win = Window::new(
            title,
            640,
            480,
            WindowOptions { resize: true, scale_mode: ScaleMode::AspectRatioStretch, ..Default::default() },
        )?;
        win.set_target_fps(60);
        Ok(Viewer { win, buf: vec![0; 640 * 480], w: 640, h: 480, flip: false })
    }

    /// Decode a JPEG frame into the window buffer (shown at the next `update`).
    pub fn set_frame(&mut self, f: &VideoFrame) {
        self.set_jpeg(&f.jpeg);
    }

    /// Decode a JPEG image into the window buffer (shown at the next `update`).
    pub fn set_jpeg(&mut self, jpeg: &[u8]) {
        if let Ok(img) = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg) {
            let img = img.to_rgb8();
            (self.w, self.h) = (img.width() as usize, img.height() as usize);
            self.buf.resize(self.w * self.h, 0);
            for (d, p) in self.buf.iter_mut().zip(img.pixels()) {
                *d = (p[0] as u32) << 16 | (p[1] as u32) << 8 | p[2] as u32;
            }
            if self.flip {
                self.buf.reverse(); // reversing row-major pixels == 180 degree rotation
            }
        }
    }

    /// Redraw and pump window events (also refreshes keyboard state).
    pub fn update(&mut self) -> Result<()> {
        self.win.update_with_buffer(&self.buf, self.w, self.h)?;
        Ok(())
    }

    pub fn is_open(&self) -> bool {
        self.win.is_open()
    }

    pub fn pressed(&self, k: Key) -> bool {
        self.win.is_key_pressed(k, KeyRepeat::No)
    }
}
